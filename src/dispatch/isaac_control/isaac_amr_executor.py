"""Isaac Sim 실행기: 관제 명령(/fabflow/amr_cmd)을 받아 실습 섹터의 FABMOVER를 움직이고 상태를 돌려준다.

    # Isaac Sim 5.1 파이썬으로 실행 (저장소 루트 기준)
    ~/isaacsim/python.sh src/dispatch/isaac_control/isaac_amr_executor.py --robots 2

1차 통합 범위 (로봇 동작 중심, 작은 실습 섹터)
  - 장면: isaacpjt/fab_scene/fab_practice_fabmover.usda (팀 USD를 열기만 하고 파일은 저장하지 않음, 세션 레이어만 수정)
  - 주행: 관제가 준 경로를 따라 '제자리 회전 → 직진' 키네마틱 이동 (물리 주행·Nav2 아님)
  - PICK/PLACE: 팔 제어기가 아직 없어서 FOUP를 포트 ↔ POD 칸 사이로 들어 옮기는 표시만 한다.
    팔 담당 코드가 생기면 ArmHook.run() 자리에 UR16e 궤적을 넣으면 된다.
  - 물리(timeline play)는 돌리지 않는다. 표시용 이동이 물리와 싸우지 않게 하기 위해서다.
  - --avoid lidar|vision|fusion: MOVE 를 고정 경로 대신 fbr_nav(감지 → 재계획 → 지역 회피 → 2대 교통 조정)로 주행.
    관제 명령·상태 형식은 같고, 상태에 nav 필드(주행 단계·계획 경로·양보 상대)가 붙는다. isaac_nav.py 참고.
"""
from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path
from time import monotonic

HERE = Path(__file__).resolve()
DISPATCH = HERE.parents[1]
REPO = HERE.parents[3]

ap = argparse.ArgumentParser()
ap.add_argument("--scene", default=str(REPO / "isaacpjt/fab_scene/fab_practice_fabmover.usda"))
ap.add_argument("--robot-usd", default=str(REPO / "isaacpjt/amr_arm/robot.usd"))
ap.add_argument("--robots", type=int, default=2, help="AMR 대수 (1이면 장면의 FABMOVER_01만)")
ap.add_argument("--speed", type=float, default=1.0, help="시간 배속 (2.0 = 두 배 빠르게)")
ap.add_argument("--arm-time", type=float, default=20.0, help="PICK/PLACE 1회 시간 (s)")
ap.add_argument("--headless", action="store_true")
ap.add_argument("--avoid", default="off", choices=["off", "lidar", "vision", "fusion"],
                help="장애물 감지·회피 주행 (off = 기존 키네마틱 경로 그대로)")
ap.add_argument("--sensors", default="raycast", choices=["raycast", "ros"],
                help="raycast: 장착 위치 기준 광선 계산 / ros: 에셋 런타임의 실제 LiDAR·D455 토픽")
ap.add_argument("--obstacles", default="none", choices=["none", "demo", "workers"],
                help="demo: 카트·바닥 트레이·테이블·횡단 작업자 / workers: 규칙 기반 작업자 2명(걷기↔점검) + 가끔 "
                     "카트·트레이 (연속 운반 시험용). /World/NavObstacles 아래 큐브는 언제나 장애물")
ap.add_argument("--seed", type=int, default=1, help="--obstacles workers / --workers 의 작업자·카트 시드")
ap.add_argument("--workers", type=int, default=0,
                help="1차 통합 조건: --obstacles none 과 함께 규칙 기반 작업자 N 명만 (카트·트레이·데모 상자 없음)")
args, _ = ap.parse_known_args()

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({"headless": args.headless})

from isaacsim.core.utils.extensions import enable_extension  # noqa: E402
from isaacsim.core.utils.stage import get_current_stage, open_stage  # noqa: E402
from isaacsim.core.utils.viewports import set_camera_view  # noqa: E402
from pxr import Gf, Usd, UsdGeom  # noqa: E402

enable_extension("isaacsim.ros2.bridge")
app.update()

import rclpy  # noqa: E402
from rclpy.node import Node  # noqa: E402
from std_msgs.msg import String  # noqa: E402

sys.path.insert(0, str(DISPATCH))
from isaac_control.motion import Trajectory, slot_world  # noqa: E402
from isaac_control.practice_map import DEFAULT_START, PracticeMap  # noqa: E402
from isaac_control.protocol import (CANCEL, DONE, FAILED, IDLE, MOVE, MOVING, PICK, PICKING,  # noqa: E402
                                    PLACING, TOPIC_CMD, TOPIC_STATUS, Command, Status)


def world_box(cache, prim):
    r = cache.ComputeWorldBound(prim).ComputeAlignedRange()
    return Gf.Vec3d(r.GetMin()), Gf.Vec3d(r.GetMax())


class PrimMover:
    """기존 변환(회전·스케일)은 그대로 두고 바깥에 세션 전용 이동/회전을 얹는다."""

    def __init__(self, prim, keep_ops=True):
        self.prim = prim
        xf = UsdGeom.Xformable(prim)
        ops = xf.GetOrderedXformOps() if keep_ops else []
        reset = xf.GetResetXformStack()
        self.t = xf.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble, "fabctl")
        self.r = xf.AddRotateZOp(UsdGeom.XformOp.PrecisionDouble, "fabctl")
        xf.SetXformOpOrder([self.t, self.r, *ops], reset)

    def set(self, x, y, z=0.0, yaw=0.0):
        self.t.Set(Gf.Vec3d(x, y, z))
        self.r.Set(float(yaw))


class Robot:
    def __init__(self, name, prim, pose):
        # 로봇은 원래 xform(정차 방향 회전 포함)을 버리고 관제 좌표(x, y, yaw)로 직접 놓는다.
        # robot.usd 자체는 X 전방이므로 yaw = 월드 기준 진행 방향.
        self.name, self.mover = name, PrimMover(prim, keep_ops=False)
        self.pose = tuple(pose)
        self.cmd: Command | None = None
        self.t0 = 0.0
        self.traj: Trajectory | None = None
        self.rack: dict[str, str] = {}
        self.mover.set(pose[0], pose[1], 0.003, pose[2])


class Foup:
    def __init__(self, bbox, cache, prim):
        lo, hi = world_box(bbox, prim)
        self.base = Gf.Vec3d((lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, lo[2])   # 바닥 중심 (원래 위치)
        parent = cache.GetParentToWorldTransform(prim)
        self.to_parent = parent.GetInverse()
        xf = UsdGeom.Xformable(prim)
        ops = xf.GetOrderedXformOps()
        self.t = xf.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble, "fabctl")
        xf.SetXformOpOrder([self.t, *ops], xf.GetResetXformStack())

    def place(self, xyz):
        delta = Gf.Vec3d(*xyz) - self.base
        self.t.Set(self.to_parent.TransformDir(delta))


class ArmHook:
    """PICK/PLACE 표시. 팔 담당 코드가 생기면 run()에서 UR16e 관절 궤적을 돌리고 progress를 돌려주면 된다."""

    def __init__(self, duration):
        self.duration = duration

    def run(self, robot: Robot, cmd: Command, el: float, foup: Foup, map_: PracticeMap) -> float:
        u = min(1.0, el / self.duration)
        port = cmd.port_xyz
        slot = slot_world(robot.pose, map_.rack_slots[cmd.slot])
        a, b = (port, slot) if cmd.type == PICK else (slot, port)
        lift = 0.25 * math.sin(math.pi * u)                 # 들어 올렸다 내려놓는 호
        foup.place((a[0] + (b[0] - a[0]) * u, a[1] + (b[1] - a[1]) * u, a[2] + (b[2] - a[2]) * u + lift))
        return u


class Executor(Node):
    def __init__(self, stage, pmap: PracticeMap):
        super().__init__("isaac_amr_executor")
        self.map, self.stage = pmap, stage
        cache = UsdGeom.XformCache()
        bbox = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])
        self.robots: dict[str, Robot] = {}
        names = sorted(DEFAULT_START)[: args.robots]
        for i, name in enumerate(names):
            path = f"/World/FABMOVER_{i + 1:02d}"
            prim = stage.GetPrimAtPath(path)
            if not prim or not prim.IsValid():
                prim = UsdGeom.Xform.Define(stage, path).GetPrim()
                prim.GetReferences().AddReference(args.robot_usd)
                self.get_logger().info(f"{name}: {path} 추가 (robot.usd 참조, 세션 레이어)")
            self.robots[name] = Robot(name, prim, DEFAULT_START[name])
        self.foups: dict[str, Foup] = {}
        for name in pmap.foups:
            prim = stage.GetPrimAtPath(f"/World/FOUPs/{name}")
            if prim and prim.IsValid():
                self.foups[name] = Foup(bbox, cache, prim)
        self.foup_at = dict(pmap.foups)
        self.arm = ArmHook(args.arm_time)
        self.pub = self.create_publisher(String, TOPIC_STATUS, 50)
        self.create_subscription(String, TOPIC_CMD, self.on_cmd, 50)
        self.start = monotonic()
        self.last_pub = 0.0
        self.fleet = self.spawner = self.debug = self.ros_sensors = None
        if args.avoid != "off":
            from isaac_control.isaac_nav import (DebugDraw, NavFleet, ObstacleSpawner, RosSensorBridge, demo_movers,
                                                 worker_movers)
            movers = demo_movers() if args.obstacles == "demo" else \
                worker_movers(args.seed) if args.obstacles == "workers" else \
                worker_movers(args.seed, args.workers, clutter=False) if args.workers > 0 else []
            self.fleet = NavFleet(list(self.robots), args.avoid, args.sensors, movers)
            self.spawner = ObstacleSpawner(stage, movers)
            self.debug = DebugDraw(stage, list(self.robots))
            if args.sensors == "ros":
                self.ros_sensors = RosSensorBridge(self, self.fleet, self.now)
            self.last_scan_boxes = -1.0
            self.get_logger().info(f"장애물 회피 주행 ON: 센서 {args.avoid} ({args.sensors}), 장애물 {args.obstacles}, 작업자 {args.workers}")
        self.get_logger().info(f"AMR {len(self.robots)}대 준비: {list(self.robots)}  명령 토픽 {TOPIC_CMD}")

    def now(self) -> float:
        return (monotonic() - self.start) * args.speed

    # ---- 명령 수신 ------------------------------------------------------------
    def on_cmd(self, msg):
        try:
            cmd = Command.from_json(msg.data)
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f"명령 해석 실패: {e}: {msg.data}")
            return
        r = self.robots.get(cmd.robot)
        if r is None:
            return
        now = self.now()
        if cmd.type == CANCEL:
            r.cmd, r.traj = None, None
            if self.fleet:
                self.fleet.navs[r.name].state = "IDLE"
            self.get_logger().info(f"{r.name}: CANCEL → 그 자리 대기")
            return
        if cmd.type == MOVE:
            target = cmd.stop
            pose = cmd.pose or dict(zip(("x", "y", "yaw"), self.map.pose(target)))
            path = [tuple(p) for p in cmd.path] if cmd.path else self.map.path(r.pose[:2], target)
            path[0] = r.pose[:2]                     # 지금 위치에서 시작
            r.traj = Trajectory(path, r.pose[2], pose["yaw"])
            if self.fleet:                           # 회피 주행: 경로는 참고만, 목표 자세로 직접 계획
                self.fleet.set_goal(r.name, pose["x"], pose["y"], pose["yaw"],
                                    hot=cmd.priority == "HOT", loaded=bool(r.rack) or bool(cmd.payload_kg),
                                    payload_kg=cmd.payload_kg if cmd.payload_kg is not None else (
                                        5.0 * len(r.rack) if r.rack else None))
        else:
            cmd.port_xyz = cmd.port_xyz or self.map.ports[cmd.port]["xyz"]
            if cmd.type == PICK:
                cmd.foup = cmd.foup or next((f for f, p in self.foup_at.items() if p == cmd.port), None)
                cmd.slot = cmd.slot or next((s for s in sorted(self.map.rack_slots) if s not in r.rack), None)
                if cmd.foup is None or cmd.slot is None or cmd.foup not in self.foups:
                    self._emit(r, FAILED, now, cmd.cmd_id, reason="포트에 FOUP 없음 또는 POD 칸 없음")
                    return
            else:
                cmd.slot = cmd.slot or next((s for s, f in r.rack.items() if f == cmd.foup), None) \
                    or next(iter(r.rack), None)
                cmd.foup = cmd.foup or r.rack.get(cmd.slot)
                if cmd.foup is None:
                    self._emit(r, FAILED, now, cmd.cmd_id, reason="POD에 내려놓을 FOUP 없음")
                    return
        r.cmd, r.t0 = cmd, now
        self.get_logger().info(f"{r.name}: {cmd.type} {cmd.stop or ''} {cmd.foup or ''} {cmd.port or ''}")

    # ---- 매 프레임 ------------------------------------------------------------
    def update(self):
        now = self.now()
        publish = now - self.last_pub >= 0.2 * args.speed
        nav_pose = {}
        if self.fleet:
            self.spawner.update(now)
            if now - self.last_scan_boxes > 0.5:          # 사용자가 끌어다 놓은 장애물 반영
                self.fleet.extra_boxes = self.spawner.user_boxes()
                self.last_scan_boxes = now
            moving = {n for n, r in self.robots.items() if r.cmd is not None and r.cmd.type == MOVE}
            if self.ros_sensors:
                for n, r in self.robots.items():
                    self.ros_sensors.set_pose(n, r.pose)
            nav_pose = self.fleet.tick(now, {n: r.pose for n, r in self.robots.items()}, moving)
            for e in self.fleet.safety_check(now, nav_pose):
                self.get_logger().warn(e)
            if publish:
                self.debug.update(self.fleet)
        for r in self.robots.values():
            c = r.cmd
            state, prog = IDLE, 0.0
            if c is not None:
                el = now - r.t0
                if c.type == MOVE and self.fleet:
                    r.pose = nav_pose[r.name]
                    r.mover.set(r.pose[0], r.pose[1], 0.003, r.pose[2])
                    prog = 1.0 if self.fleet.arrived(r.name) else self.fleet.progress(r.name, r.pose)
                    state = MOVING
                elif c.type == MOVE:
                    r.pose = r.traj.sample(el)
                    r.mover.set(r.pose[0], r.pose[1], 0.003, r.pose[2])
                    prog = min(1.0, el / r.traj.duration) if r.traj.duration else 1.0
                    state = MOVING
                else:
                    prog = self.arm.run(r, c, el, self.foups[c.foup], self.map)
                    state = PICKING if c.type == PICK else PLACING
                if prog >= 1.0:
                    if c.type == PICK:
                        r.rack[c.slot] = c.foup
                        self.foup_at.pop(c.foup, None)
                    elif c.type != MOVE:
                        r.rack.pop(c.slot, None)
                        self.foup_at[c.foup] = c.port
                    r.cmd = None
                    self._emit(r, DONE, now, c.cmd_id, 1.0)
                    self.get_logger().info(f"{r.name}: {c.type} 완료")
                    continue
            # 실린 FOUP는 POD 칸을 따라간다
            for slot, f in r.rack.items():
                if f in self.foups and not (c and c.type != MOVE and c.foup == f):
                    self.foups[f].place(slot_world(r.pose, self.map.rack_slots[slot]))
            if publish:
                self._emit(r, state, now, c.cmd_id if c else None, prog)
        if publish:
            self.last_pub = now

    def _emit(self, r, state, now, cmd_id=None, progress=0.0, reason=None):
        st = Status(r.name, state, round(r.pose[0], 3), round(r.pose[1], 3), round(r.pose[2], 1), round(now, 2),
                    cmd_id, round(progress, 3), dict(r.rack), reason,
                    self.fleet.nav_status(r.name, r.pose) if self.fleet else None)
        self.pub.publish(String(data=st.to_json()))


def main():
    node = None
    try:
        if not open_stage(args.scene):
            raise RuntimeError(f"USD 장면을 열 수 없습니다: {args.scene}")
        stage = get_current_stage()
        stage.SetEditTarget(stage.GetSessionLayer())   # 팀 USD 파일은 건드리지 않음
        set_camera_view(eye=[0.0, -9.0, 16.0], target=[0.0, 8.0, 0.0])
        rclpy.init(args=[])
        node = Executor(stage, PracticeMap())
        while app.is_running() and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.0)
            node.update()
            app.update()
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
        app.close()


if __name__ == "__main__":
    main()
