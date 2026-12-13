"""FabFlow 관제 상태를 fab_practice_fabmover.usda 장면에 반영하는 Isaac Sim 테스트."""
import json
import sys
from pathlib import Path
from time import monotonic

from isaacsim import SimulationApp

# Isaac 확장과 USD 모듈을 사용할 수 있도록 시뮬레이션 앱을 먼저 초기화합니다.
app = SimulationApp({"headless": "--headless" in sys.argv})

import numpy as np
from isaacsim.core.api import World
from isaacsim.core.utils.extensions import enable_extension
from isaacsim.core.utils.stage import get_current_stage, open_stage
from isaacsim.core.utils.viewports import set_camera_view
from pxr import Gf, Usd, UsdGeom, UsdPhysics

enable_extension("isaacsim.ros2.bridge")
app.update()

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Empty, String


USD_PATH = Path(__file__).resolve().parents[1] / "fab_scene/fab_practice_fabmover.usda"
ROBOT = "/World/FABMOVER_01"
SOURCE_PODS = [f"/World/FOUPs/E2_L1_{index}" for index in range(4)]
TEST_ROOT = "/World/FabFlowTest"
GOALS_FILE = Path(__file__).resolve().parents[2] / "app/navigation/maps/fabmover_map_named_goals.json"


def position(cache, prim):
    return np.array(cache.GetLocalToWorldTransform(prim).ExtractTranslation())


def require_prim(stage, path):
    prim = stage.GetPrimAtPath(path)
    if not prim or not prim.IsValid():
        raise ValueError(f"fab_practice_fabmover.usda에서 프림을 찾을 수 없습니다: {path}")
    return prim


class ScenePose:
    """USD에서 만든 회전·스케일을 보존하면서 관제용 위치 오프셋을 적용합니다."""

    def __init__(self, cache, prim):
        self.prim = prim
        # 물리가 관제 위치를 덮어쓰지 않도록 이 시각화 대상의 강체를 세션에서만 비활성화합니다.
        for part in Usd.PrimRange(prim):
            if part.HasAPI(UsdPhysics.RigidBodyAPI):
                UsdPhysics.RigidBodyAPI(part).CreateRigidBodyEnabledAttr(False)
        parent_transform = cache.GetParentToWorldTransform(prim)
        self.world_to_parent = parent_transform.GetInverse()
        self.origin = position(cache, prim)

        xform = UsdGeom.Xformable(prim)
        original_ops = xform.GetOrderedXformOps()
        reset = xform.GetResetXformStack()
        self.translate = xform.AddTranslateOp(opSuffix="fabflow")
        # 기존 로컬 변환보다 바깥에 이동을 적용해 작성된 모델 방향과 크기를 보존합니다.
        xform.SetXformOpOrder([self.translate, *original_ops], reset)
        if reset:
            self.world_to_parent = Gf.Matrix4d(1)

    def move(self, destination):
        delta = Gf.Vec3d(*(destination - self.origin))
        self.translate.Set(self.world_to_parent.TransformDir(delta))


class Scene(Node):
    def __init__(self, stage):
        super().__init__("isaac_scene", namespace="fabflow")
        self.stage = stage
        cache = UsdGeom.XformCache()
        self.robot = ScenePose(cache, require_prim(stage, ROBOT))
        # 정차 좌표는 내비게이션의 이름 기반 목표 파일을 공유합니다.
        goals = json.loads(GOALS_FILE.read_text())["goals"]
        self.stops = {name: np.array((goals[name]["x"], goals[name]["y"], self.robot.origin[2]))
                      for name in ("s3", "tool1")}
        self.stock_positions = []
        for path in SOURCE_PODS:
            prim = require_prim(stage, path)
            self.stock_positions.append(position(cache, prim))
            # 관제 Pod만 표시하기 위해 s3의 기본 FOUP는 세션 레이어에서 숨깁니다.
            UsdGeom.Imageable(prim).MakeInvisible()
        self.trays = {
            slot: require_prim(stage, f"{ROBOT}/links/base_link/current_rack/visual/{slot}_tray")
            for slot in ("S3", "S4")
        }
        self.pods = {}
        self.last_phase = None
        UsdGeom.Xform.Define(stage, TEST_ROOT)
        self.create_subscription(String, "state", self.update, 10)
        self.beat = self.create_publisher(Empty, "isaac/heartbeat", 10)

    def sync_pods(self, current):
        for name in self.pods.keys() - current.keys():
            self.stage.RemovePrim(f"{TEST_ROOT}/{name}")
            del self.pods[name]
        for name in sorted(current.keys() - self.pods.keys()):
            prim = UsdGeom.Xform.Define(self.stage, f"{TEST_ROOT}/{name}").GetPrim()
            prim.GetReferences().AddReference(str(USD_PATH), SOURCE_PODS[0])
            self.pods[name] = ScenePose(UsdGeom.XformCache(), prim)

    def update(self, message):
        state = json.loads(message.data)
        device = state.get("devices", {}).get("amr_1", {})
        phase = device.get("phase", "idle")
        loaded = device.get("load_result", {})
        rack = dict(zip(loaded.get("loaded_pods", []), loaded.get("loaded_slots", [])))
        self.sync_pods(state["pods"])
        # 이동과 적재는 관제 결과로 시각화합니다. 실제 Nav2나 픽앤플레이스 제어기는 별도 실행입니다.
        s3, tool = self.stops["s3"], self.stops["tool1"]
        if phase == "to_stocker":
            self.robot.move(self.robot.origin + (s3 - self.robot.origin) * device["progress"])
        elif phase in {"loading", "load_failed"}:
            self.robot.move(s3)
        elif phase == "to_tool":
            self.robot.move(s3 + (tool - s3) * device["progress"])
        elif phase == "arrived_loaded":
            self.robot.move(tool)

        cache = UsdGeom.XformCache()
        stock_index = 0
        for name, location in sorted(state["pods"].items()):
            if name in rack:
                point = position(cache, self.trays[rack[name]]) + np.array((0, 0, .02))
            elif location == "stocker" and stock_index < len(self.stock_positions):
                point = self.stock_positions[stock_index]
                stock_index += 1
            else:
                point = tool + np.array((.7, 0, .9))
            self.pods[name].move(point)
        if phase != self.last_phase:
            self.get_logger().info(f"연습 팹 관제 단계 반영: {phase}")
            self.last_phase = phase


def main():
    scene = None
    try:
        if not open_stage(str(USD_PATH)):
            raise RuntimeError(f"USD 장면을 열 수 없습니다: {USD_PATH}")
        stage = get_current_stage()
        # 장비 표시, AMR 이동, FOUP 참조는 메모리의 세션에만 남깁니다. USD 파일은 저장하지 않습니다.
        stage.SetEditTarget(stage.GetSessionLayer())
        world = World(physics_prim_path="/physicsScene", stage_units_in_meters=1.0)
        set_camera_view(eye=np.array((18, -12, 22)), target=np.array((1, 8, 0)))
        rclpy.init(args=[])
        scene = Scene(stage)
        world.reset()
        world.play()
        scene.get_logger().info(f"관제 USD 장면 로드: {USD_PATH}")
        last_beat = float("-inf")
        while app.is_running() and rclpy.ok():
            world.step(render=True)
            # ROS 메시지 수신 때문에 Isaac 프레임이 대기하지 않도록 합니다.
            rclpy.spin_once(scene, timeout_sec=0.0)
            now = monotonic()
            if world.is_playing() and now - last_beat >= 0.25:
                scene.beat.publish(Empty())
                last_beat = now
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if scene is not None:
            scene.destroy_node()
        rclpy.try_shutdown()
        app.close()


if __name__ == "__main__":
    main()
