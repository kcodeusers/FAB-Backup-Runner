"""FabFlow 관제 상태를 fab_nnfc.usd 장면에 반영하는 Isaac Sim 테스트."""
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


USD_PATH = Path(__file__).resolve().parents[1] / "fab_scene/fab_nnfc.usd"
AMR_PATHS = {"amr_1": "/World/AMR1", "amr_2": "/World/AMR2"}
TOOL_PATHS = {
    "tool_1": "/World/Tools/Z_CMOS/NPE30",
    "tool_2": "/World/Tools/Z_CMOS/NPE40",
    "tool_3": "/World/Tools/Z_CMOS/DWS41",
}
STATION_PATHS = {
    "stocker": "/World/Stockers/STK_CMOS",
    **TOOL_PATHS,
    "shipping": "/World/Conveyor/Out/Seg1",
}
OHT_PATH = "/World/OHT/V00"
POD_TEMPLATE = "/World/Conveyor/FOUP_In0"
TEST_ROOT = "/World/FabFlowTest"


def position(cache, prim):
    return np.array(cache.GetLocalToWorldTransform(prim).ExtractTranslation())


def bounds(cache, prim):
    extent = cache.ComputeWorldBound(prim).ComputeAlignedRange()
    if extent.IsEmpty():
        raise ValueError(f"USD 프림의 크기를 읽을 수 없습니다: {prim.GetPath()}")
    return np.array(extent.GetMin()), np.array(extent.GetMax())


def require_prim(stage, path):
    prim = stage.GetPrimAtPath(path)
    if not prim or not prim.IsValid():
        raise ValueError(f"fab_nnfc.usd에서 프림을 찾을 수 없습니다: {path}")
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
        transforms = UsdGeom.XformCache()
        boxes = UsdGeom.BBoxCache(0, [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])
        self.stations = {
            name: bounds(boxes, require_prim(stage, path))
            for name, path in STATION_PATHS.items()
        }
        self.robots = {}
        self.tray_offsets = {}
        for name, path in AMR_PATHS.items():
            prim = require_prim(stage, path)
            tray = require_prim(stage, f"{path}/TrayAnchor")
            self.tray_offsets[name] = position(transforms, tray) - position(transforms, prim)
            self.robots[name] = ScenePose(transforms, prim)

        UsdGeom.Xform.Define(stage, TEST_ROOT)
        self.stage = stage
        self.pods = {}
        self.oht = ScenePose(transforms, require_prim(stage, OHT_PATH))
        self.logged_oht_motion = False
        self.last_oht_point = None

        self.indicators = {}
        for name in TOOL_PATHS:
            lower, upper = self.stations[name]
            point = (lower + upper) / 2
            point[2] = upper[2] + 0.38
            marker = UsdGeom.Sphere.Define(stage, f"{TEST_ROOT}/{name}_status")
            marker.CreateRadiusAttr(0.12)
            marker.AddTranslateOp().Set(Gf.Vec3d(*point))
            self.indicators[name] = marker.CreateDisplayColorAttr()

        lane_low, lane_high = bounds(boxes, require_prim(stage, "/World/AMRLanes/MAIN/Floor"))
        self.main_lane_y = (lane_low[1] + lane_high[1]) / 2
        self.last_robot_points = {}
        self.logged_state = False
        self.logged_motion = False
        self.create_subscription(String, "state", self.update, 10)
        self.beat = self.create_publisher(Empty, "isaac/heartbeat", 10)

    def sync_pods(self, current):
        # 서버의 ID 목록을 기준으로 세션의 복제본만 생성하거나 제거합니다. 원본 FOUP와 USD 파일은 보존합니다.
        for name in self.pods.keys() - current.keys():
            self.stage.RemovePrim(f"{TEST_ROOT}/{name}")
            del self.pods[name]
            self.get_logger().info(f"관제 재고 반영 · USD Pod 제거: {name}")
        for name in sorted(current.keys() - self.pods.keys()):
            prim = UsdGeom.Xform.Define(self.stage, f"{TEST_ROOT}/{name}").GetPrim()
            if not prim.GetReferences().AddReference(str(USD_PATH), POD_TEMPLATE):
                raise RuntimeError(f"FOUP 참조를 추가할 수 없습니다: {name}")
            self.pods[name] = ScenePose(UsdGeom.XformCache(), prim)
            self.get_logger().info(f"관제 재고 반영 · USD Pod 추가: {name}")

    def slot(self, location, index):
        """모델의 표면 높이를 기준으로 Pod의 보관 위치를 계산합니다."""
        lower, upper = self.stations[location]
        center = (lower + upper) / 2
        center[2] = upper[2] + 0.005
        if location == "stocker":
            center[0] += (index % 4 - 1.5) * 0.4
            center[1] += (index // 4 - 0.5) * 0.4
        if location in TOOL_PATHS:
            center[0] += (index % 2 - 0.5) * 0.4
            center[1] += (index // 2 - 0.5) * 0.4
        if location == "shipping":
            center[1] = lower[1] + 0.35 + index * 0.45
        return center

    def robot_point(self, source, destination, progress):
        """주 통로와 물류 통로의 관제용 경유점을 이동 거리 비율로 보간합니다."""
        def dock(location):
            if location == "shipping":
                return np.array((-16.8, 21.46, 0.006))
            lower, upper = self.stations[location]
            return np.array(((lower[0] + upper[0]) / 2, self.main_lane_y, 0.006))

        start, end = dock(source), dock(destination)
        points = [start, end]
        if destination == "shipping":
            # 창고 쪽 통로를 통해 북쪽 출하 컨베이어에 접근하는 테스트 경로입니다.
            points[1:1] = [np.array((-12.712, self.main_lane_y, 0.006)),
                           np.array((-12.712, 21.46, 0.006))]
        lengths = [np.linalg.norm(b - a) for a, b in zip(points, points[1:])]
        remaining = sum(lengths) * min(max(progress, 0), 1)
        for a, b, length in zip(points, points[1:], lengths):
            if length and remaining < length:
                return a + (b - a) * (remaining / length)
            remaining -= length
        return end

    def update(self, message):
        state = json.loads(message.data)
        self.sync_pods(state["pods"])
        # 운반 중인 Pod는 보관 위치에 중복 표시하지 않고 AMR 적재 위치에만 배치합니다.
        carrying = {}
        for name, robot in self.robots.items():
            job = state["devices"][name]
            if job["pod"]:
                point = self.robot_point(job["source"], job["destination"], job["progress"])
                robot.move(point)
                carrying[job["pod"]] = point + self.tray_offsets[name]
                previous = self.last_robot_points.get(name)
                if previous is not None and not self.logged_motion and not np.allclose(previous, point):
                    # 요청값만 확인하지 않고 USD 프림에서 최종 월드 좌표를 다시 읽습니다.
                    actual = position(UsdGeom.XformCache(), robot.prim)
                    if np.allclose(actual, point):
                        self.get_logger().info(f"USD AMR 이동 확인: {name}, {job['job_id']}")
                        self.logged_motion = True
                self.last_robot_points[name] = point

        # OHT는 선택한 USD 차량을 사용해 장비 상공에서 보간합니다. 레일 제어기 대신 관제 진행률을 표시합니다.
        oht_job = state["devices"].get("oht_1")
        if oht_job and oht_job["pod"]:
            points = []
            for location in (oht_job["source"], oht_job["destination"]):
                lower, upper = self.stations[location]
                point = (lower + upper) / 2
                point[2] = 3.05
                points.append(point)
            point = points[0] + (points[1] - points[0]) * oht_job["progress"]
            self.oht.move(point)
            carrying[oht_job["pod"]] = point + np.array((0.0, 0.0, -0.38))
            if self.last_oht_point is not None and not self.logged_oht_motion:
                actual = position(UsdGeom.XformCache(), self.oht.prim)
                if not np.allclose(self.last_oht_point, actual) and np.allclose(point, actual):
                    self.get_logger().info(f"USD OHT 이동 확인: {oht_job['job_id']}")
                    self.logged_oht_motion = True
            self.last_oht_point = point

        slots = dict.fromkeys(self.stations, 0)
        for name, location in sorted(state["pods"].items()):
            if name in carrying:
                self.pods[name].move(carrying[name])
            else:
                self.pods[name].move(self.slot(location, slots[location]))
                slots[location] += 1

        for name, color in self.indicators.items():
            device = state["devices"][name]
            if device["fault"] or not device["online"]:
                rgb = (0.9, 0.08, 0.08)
            elif device["enabled"]:
                rgb = (0.08, 0.9, 0.24)
            else:
                rgb = (0.65, 0.65, 0.65)
            color.Set([Gf.Vec3f(*rgb)])
        if not self.logged_state:
            self.get_logger().info("fab_nnfc.usd에 첫 관제 스냅샷 반영")
            self.logged_state = True


def main():
    scene = None
    try:
        if not open_stage(str(USD_PATH)):
            raise RuntimeError(f"USD 장면을 열 수 없습니다: {USD_PATH}")
        stage = get_current_stage()
        # 장비 표시, AMR 이동, FOUP 참조는 메모리의 세션에만 남깁니다. USD 파일은 저장하지 않습니다.
        stage.SetEditTarget(stage.GetSessionLayer())
        world = World(physics_prim_path="/physicsScene", stage_units_in_meters=1.0)
        set_camera_view(eye=np.array((23, -28, 31)), target=np.array((0, 6, 0)))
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
