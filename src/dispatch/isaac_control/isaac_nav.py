"""Isaac 실행기용 장애물 감지·회피 연결부 (fbr_nav 를 isaac_amr_executor 에 붙이는 부분).

    ~/isaacsim/python.sh src/dispatch/isaac_control/isaac_amr_executor.py --robots 2 --avoid fusion --obstacles demo

센서 값을 어디서 받나 (--sensors)
  raycast (기본) 같은 장착 위치(sensors.json)에서 광선 계산. 장면 정적 상자(nav_map.json) + 데모 장애물 +
                 /World/NavObstacles 아래에 사용자가 놓은 물체(뷰포트에서 큐브 만들어 끌어다 놓기) + 다른 AMR.
                 Isaac 타임라인을 돌리지 않는 지금 키네마틱 실행기와 바로 맞물린다.
  ros            팀 에셋 런타임(src/navigation/scripts/run_asset.py --simulate --ros2)이 내보내는 실제 RTX 센서 토픽
                 /{ns}/lidar_front/scan · lidar_rear/scan (LaserScan), /{ns}/camera_*/depth/image_raw (32FC1) 를 구독.
                 (ros2_contract.json 기준. 그 런타임은 아직 실행 검증 전이라 기본값은 raycast)

Isaac/ROS 없이도 import 되도록 pxr·rclpy 는 각 클래스 안에서만 가져온다.
"""
from __future__ import annotations

import math
import os

import numpy as np

from fbr_nav.navigator import Navigator
from fbr_nav.robot_model import load_robot
from fbr_nav.traffic import TrafficManager


class NavFleet:
    """AMR 여러 대의 Navigator + 교통 조정 + (raycast 모드) 가상 센서 세계."""

    def __init__(self, names, mode="fusion", sensors="raycast", movers=()):
        self.robot = load_robot()
        self.tm = TrafficManager(self.robot)
        self.navs = {n: Navigator(n, mode, self.robot, self.tm) for n in names}
        for nv in self.navs.values():
            nv.lateral_cmd = os.environ.get("FBR_HOLO", "1") == "1"   # 아래 적분이 차체 옆 속도(vy)까지 반영 → 병진 사용 가능 (FBR_HOLO=0 이면 끔)
        self.vel = {n: (0.0, 0.0) for n in names}
        self.sensors = sensors
        self.actors = [m for m in movers if hasattr(m, "update")]
        self.world = None
        if sensors == "raycast":
            import sys
            from pathlib import Path
            sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
            from sim.avoid_world import World
            self.world = World(self.robot, list(movers))
        self.extra_boxes = []          # /World/NavObstacles 에서 읽은 상자
        self.next_ctrl = 0.0
        self.next_sensor: dict[str, float] = {}     # 센서 이름 → 다음 측정 시각
        self.start_len = {}
        # 안전 감시 (시뮬·Isaac 공용): AMR ↔ 사람·물체 충돌/접촉, AMR 끼리 간격
        self.safety = {"collisions": 0, "contacts": 0, "gap_viol": 0, "min_gap": 9.0, "min_person": 9.0}
        self._touch = {n: set() for n in names}
        self._in_viol = False
        self.next_safety = 0.0

    # ---- 목표 -----------------------------------------------------------------
    def set_goal(self, name, x, y, yaw_deg, hot=False, loaded=False, payload_kg=None):
        nav = self.navs[name]
        nav.set_goal((x, y, math.radians(yaw_deg)), hot, loaded, payload_kg)
        self.start_len[name] = None

    def arrived(self, name):
        return self.navs[name].state == "ARRIVED"

    def progress(self, name, pose):
        nav = self.navs[name]
        rem = nav.shared(pose, 0).remaining + (math.dist(pose[:2], nav.goal[:2]) if nav.state != "DRIVE" else 0)
        if self.start_len.get(name) is None and rem > 0:
            self.start_len[name] = rem
        L = self.start_len.get(name) or 1.0
        return 0.99 if nav.state == "ARRIVED" else max(0.0, min(0.98, 1 - rem / L))

    # ---- 매 프레임 -------------------------------------------------------------
    def tick(self, t, poses_deg: dict, moving: set, sense: set | None = None):
        """poses_deg: {name: (x, y, yaw°)}. moving: MOVE 중인 로봇. 반환 {name: (x, y, yaw°)} 새 자세.
        sense: 주행은 안 해도 센서·추적은 돌릴 로봇 (도킹 · 작업 중). 실제 로봇은 센서가 늘 돈다 → 도킹에서 빠져나와
        주행을 시작하는 순간 추적이 비어 있어 걸어오는 작업자를 사람으로 못 보던 문제 (dual 시뮬 2026-12-15)."""
        poses = {n: (p[0], p[1], math.radians(p[2])) for n, p in poses_deg.items()}
        for m in self.actors:                       # 작업자·카트 관리자 (규칙 기반, AMR 자세를 본다)
            m.update(t, poses)
        if self.world is not None:
            self.world.static_extra = self.extra_boxes
            # 센서마다 자기 주기로 (robot_model: 라이다 20 Hz, D455 15 Hz = isaacpjt/amr_arm/config/sensors.json).
            # 프레임(시뮬 30 Hz, Isaac 렌더 주기)마다 '주기가 돌아온 센서'만 측정한다.
            due = {}
            for S in list(self.robot.lidars) + list(self.robot.cams):
                nt = self.next_sensor.get(S.name, 0.0)
                due[S.name] = t >= nt - 1e-9
                if due[S.name]:
                    nt += 1.0 / S.hz
                    self.next_sensor[S.name] = nt if nt > t else t + 1.0 / S.hz   # 프레임이 느리면 밀린 만큼 건너뜀
            for n in set(moving) | set(sense or ()):
                nav = self.navs[n]
                for L in self.robot.lidars:
                    if due[L.name]:
                        r, a0, da = self.world.lidar_scan(L.name, poses[n], t, poses, n)
                        nav.perception.lidar(L, poses[n], r, a0, da, t)
                for C in self.robot.cams:
                    if due[C.name]:
                        z, K = self.world.depth_image(C.name, poses[n], t, poses, n)
                        nav.perception.depth(C, poses[n], z, t, K)
        out = dict(poses_deg)
        if t >= self.next_ctrl:
            dt = 0.1 if self.next_ctrl == 0 else max(0.02, t - (self.next_ctrl - 0.1))
            self.next_ctrl = t + 0.1
            for n, nav in self.navs.items():
                v, w = self.vel[n]
                s = nav.shared(poses[n], v)
                if n not in moving:
                    s.state = "WORK"
                self.tm.update_robot(s, t)
            self.tm.step(t)
            for n in moving:
                v, w = self.vel[n]
                self.vel[n] = self.navs[n].step(t, poses[n], v, w)
            for n in set(sense or ()) - set(moving):
                self.navs[n].perception.update(t)          # 추적만 이어 감 (속도 추정 · 사람 기억)
                self.navs[n].t_last = t
                self.navs[n].movers()
            self._dt = dt
        dt = getattr(self, "_last_t", None)
        dt = 0.0 if dt is None else max(0.0, min(0.1, t - dt))
        self._last_t = t
        for n in moving:
            v, w = self.vel[n]
            x, y, th = poses[n]
            mid = th + w * dt / 2
            vy = getattr(self.navs[n], "vy", 0.0)                 # 메카넘 병진 모드(FBR_HOLO)면 차체 옆 속도
            x = x + (v * math.cos(mid) - vy * math.sin(mid)) * dt
            y = y + (v * math.sin(mid) + vy * math.cos(mid)) * dt
            th = th + w * dt
            out[n] = (x, y, math.degrees((th + math.pi) % (2 * math.pi) - math.pi))
        for n in set(self.navs) - set(moving):
            self.vel[n] = (0.0, 0.0)
            self.navs[n].vy = 0.0
        return out

    def safety_check(self, t, poses_deg):
        """10 Hz. 새 사건 문자열 목록. 충돌 = 로봇 잘못(0.1 m/s 넘게 진행 쪽 물체에 닿음 또는 회전 중),
        접촉 = 그 밖(서 있는 로봇에 사람이 걸어와 닿음 등)."""
        if self.world is None or t < self.next_safety:
            return []
        self.next_safety = t + 0.1
        from isaac_control.avoid_test import gap
        from sim.avoid_world import World
        ev = []
        names = list(self.navs)
        st = {n: {"x": p[0], "y": p[1], "yaw": p[2]} for n, p in poses_deg.items()}
        if len(names) >= 2:
            g = gap(st[names[0]], st[names[1]])
            self.safety["min_gap"] = min(self.safety["min_gap"], g)
            if g < 0.3 and not self._in_viol:
                self.safety["gap_viol"] += 1
                ev.append(f"[간격] AMR 간격 {g:.2f} m " + " ".join(
                    f"{n}:{self.navs[n].state}@({st[n]['x']:.2f},{st[n]['y']:.2f},{st[n]['yaw']:.0f})" for n in names))
            self._in_viol = g < 0.3
        r = self.robot
        cxl = 0.5 * (r.x_min + r.x_max)
        for n in names:
            x, y, yd = poses_deg[n]
            th = math.radians(yd)
            rb = self.world.robot_box_at((x, y, th), n)
            v, w = self.vel[n]
            now, boxes = set(), {}
            for m in self.world.movers:
                for b in m.boxes(t):
                    if abs(b.cx - rb.cx) > 3 or abs(b.cy - rb.cy) > 3:
                        continue
                    if World.overlap(rb, b):
                        now.add(b.name)
                        boxes[b.name] = b
                    elif b.name.startswith(("worker", "person")):
                        self.safety["min_person"] = min(self.safety["min_person"], self.world.clearance(rb, b))
            for name in now - self._touch[n]:
                b = boxes[name]
                lx = math.cos(th) * (b.cx - x) + math.sin(th) * (b.cy - y)
                ly = -math.sin(th) * (b.cx - x) + math.cos(th) * (b.cy - y)
                vy = getattr(self.navs[n], "vy", 0.0)                   # 병진(옆) 이동으로 닿은 것도 AMR 잘못
                fault = (v > 0.1 and lx > cxl + 0.2) or (v < -0.1 and lx < cxl - 0.2) or abs(w) > 0.1 \
                    or (vy > 0.1 and ly > 0.1) or (vy < -0.1 and ly < -0.1)
                self.safety["contacts"] += 1
                self.safety["collisions"] += fault
                ev.append(f"[{'충돌' if fault else '접촉'}] {n} ↔ {name} v={v:.2f} w={w:.2f} 상태 {self.navs[n].state} "
                          f"자세 ({x:.2f},{y:.2f},{yd:.0f})")
            self._touch[n] = now
        return ev

    def nav_status(self, name, pose_deg):
        nav = self.navs[name]
        pose = (pose_deg[0], pose_deg[1], math.radians(pose_deg[2]))
        plan = [[round(p[0], 2), round(p[1], 2)] for p in nav.shared(pose, 0).plan[:12]]
        st = nav.stats
        return {"state": nav.state, "plan": plan, "yield_to": self.tm.yield_to.get(name),
                "obstacles": len(nav.perception.tracks), "estops": st["estops"], "replans": st["replans"],
                "estop_ev": st["estop_ev"], "stops": st["stops"], "stop_s": round(st["stop_s"], 1),
                "yield_s": round(st["yield_s"], 1), "dist": round(st["dist"], 2), "drive_s": round(st["drive_s"], 1),
                "payload_kg": nav.payload_kg, "safety": {k: (round(v, 2) if isinstance(v, float) else v)
                                                         for k, v in self.safety.items()},
                "plan_ms": round(st["plan_ms"][-1], 1) if st["plan_ms"] else None}


# ---------------------------------------------------------------------------
class ObstacleSpawner:
    """데모 장애물을 세션 레이어에 큐브로 만들고(움직이는 작업자 포함), /World/NavObstacles 아래 물체를 읽는다."""

    ROOT = "/World/NavObstacles"

    def __init__(self, stage, movers):
        from pxr import Gf, UsdGeom
        self.stage, self.movers, self.Gf, self.UsdGeom = stage, movers, Gf, UsdGeom
        UsdGeom.Xform.Define(stage, self.ROOT)
        self.prims = []
        colors = {"cart": (0.85, 0.2, 0.2), "tray": (1.0, 0.55, 0.1), "table": (0.95, 0.8, 0.45), "person": (0.2, 0.6, 0.3),
                  "worker": (0.2, 0.6, 0.3)}
        suit = os.environ.get("FBR_SUIT", "1") == "1"
        for m in movers:
            parts = []
            if suit and m.name.startswith("worker") and len(m.parts) == 1:
                b = m.parts[0]
                root = UsdGeom.Xform.Define(stage, f"{self.ROOT}/demo_{m.name}_suit")
                xf = UsdGeom.Xformable(root)
                t = xf.AddTranslateOp()
                r = xf.AddRotateZOp()
                self._cleanroom_suit(root.GetPath(), (b.z0 + b.z1) / 2)
                parts.append((root.GetPrim(), t, r, b))
                self.prims.append((m, parts))
                continue
            for k, b in enumerate(m.parts):
                path = f"{self.ROOT}/demo_{m.name}_{k}"
                cube = UsdGeom.Cube.Define(stage, path)
                cube.CreateSizeAttr(1.0)
                kind = next((k for k in colors if m.name.startswith(k)), "")
                cube.CreateDisplayColorAttr([Gf.Vec3f(*colors.get(kind, (0.6, 0.6, 0.6)))])
                xf = UsdGeom.Xformable(cube)
                t = xf.AddTranslateOp()
                r = xf.AddRotateZOp()
                s = xf.AddScaleOp()
                s.Set(Gf.Vec3f(2 * b.hx, 2 * b.hy, b.z1 - b.z0))
                parts.append((cube.GetPrim(), t, r, b))
            self.prims.append((m, parts))
        self.demo_paths = {p.GetPath() for _, parts in self.prims for p, *_ in parts}

    def _cleanroom_suit(self, root, zc):
        """방진복(클린룸 버니 수트) 입은 작업자 모양 — 충돌 상자(0.5 × 0.4 × 1.75 m) 안에 들어가게.
        흰 수트 · 후드, 파란 고글 · 장갑 · 덧신, 위에서도 잘 보이게 주황 반사띠와 바닥 주황 원판."""
        Gf, UsdGeom = self.Gf, self.UsdGeom
        WHITE, BLUE, DARK, ORANGE = (0.96, 0.97, 1.0), (0.45, 0.7, 1.0), (0.08, 0.15, 0.4), (1.0, 0.42, 0.0)

        def put(kind, name, xyz, col, **kw):
            g = getattr(UsdGeom, kind).Define(self.stage, f"{root}/{name}")
            for k_, v_ in kw.items():
                getattr(g, f"Create{k_}Attr")(v_)
            g.CreateDisplayColorAttr([Gf.Vec3f(*col)])
            x_ = UsdGeom.Xformable(g)
            x_.AddTranslateOp().Set(Gf.Vec3d(xyz[0], xyz[1], xyz[2] - zc))
            return x_

        for sy in (-1, 1):
            put("Capsule", f"leg{sy + 1}", (0, 0.09 * sy, 0.45), WHITE, Radius=0.08, Height=0.6, Axis="Z")
            put("Cube", f"boot{sy + 1}", (0.03, 0.09 * sy, 0.05), BLUE, Size=0.1).AddScaleOp().Set(Gf.Vec3f(2.2, 1.1, 1.0))
            put("Capsule", f"arm{sy + 1}", (0, 0.2 * sy, 1.05), WHITE, Radius=0.055, Height=0.42, Axis="Z")
            put("Sphere", f"glove{sy + 1}", (0.02, 0.2 * sy, 0.76), BLUE, Radius=0.06)
        put("Capsule", "torso", (0, 0, 1.08), WHITE, Radius=0.15, Height=0.36, Axis="Z")
        put("Cylinder", "belt", (0, 0, 1.0), ORANGE, Radius=0.16, Height=0.07, Axis="Z")
        put("Sphere", "hood", (0, 0, 1.55), WHITE, Radius=0.15)
        put("Cube", "goggle", (0.12, 0, 1.57), DARK, Size=0.1).AddScaleOp().Set(Gf.Vec3f(0.5, 1.9, 0.8))
        put("Cylinder", "floor_ring", (0, 0, 0.006), ORANGE, Radius=0.4, Height=0.012, Axis="Z")
        put("Sphere", "top_marker", (0, 0, 1.73), ORANGE, Radius=0.035)

    def update(self, t):
        for m, parts in self.prims:
            on = m.t_on <= t < m.t_off
            ox, oy = m.origin(t)
            for prim, tr, rot, b in parts:
                self.UsdGeom.Imageable(prim).MakeVisible() if on else self.UsdGeom.Imageable(prim).MakeInvisible()
                tr.Set(self.Gf.Vec3d(ox + b.cx, oy + b.cy, (b.z0 + b.z1) / 2))
                rot.Set(math.degrees(b.yaw))

    def user_boxes(self):
        """사용자가 /World/NavObstacles 아래에 놓은 물체 (데모 장애물 제외) → 축 정렬 상자."""
        from pxr import Usd
        from sim.avoid_world import Box
        root = self.stage.GetPrimAtPath(self.ROOT)
        if not root:
            return []
        bb = self.UsdGeom.BBoxCache(Usd.TimeCode.Default(), [self.UsdGeom.Tokens.default_])
        out = []
        for p in root.GetChildren():
            if p.GetPath() in self.demo_paths:
                continue
            r = bb.ComputeWorldBound(p).ComputeAlignedRange()
            if r.IsEmpty():
                continue
            lo, hi = r.GetMin(), r.GetMax()
            out.append(Box((lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, 0.0, (hi[0] - lo[0]) / 2, (hi[1] - lo[1]) / 2,
                           max(lo[2], 0.0), hi[2], p.GetName(), "user"))
        return out


class DebugDraw:
    """계획 경로(선)와 감지된 장애물 칸(점)을 세션 레이어에 그린다."""

    def __init__(self, stage, names):
        from pxr import Gf, UsdGeom, Vt
        self.Gf, self.Vt = Gf, Vt
        UsdGeom.Xform.Define(stage, "/World/NavDebug")
        cols = [(0.1, 0.5, 1.0), (0.7, 0.3, 1.0), (0.1, 0.8, 0.5)]
        self.curves, self.points = {}, {}
        for i, n in enumerate(names):
            c = UsdGeom.BasisCurves.Define(stage, f"/World/NavDebug/{n}_plan")
            c.CreateTypeAttr("linear")
            c.CreateWidthsAttr([0.04])
            c.CreateDisplayColorAttr([Gf.Vec3f(*cols[i % 3])])
            self.curves[n] = c
            p = UsdGeom.Points.Define(stage, f"/World/NavDebug/{n}_obstacles")
            p.CreateDisplayColorAttr([Gf.Vec3f(1.0, 0.15, 0.1)])
            self.points[n] = p

    def update(self, fleet: NavFleet):
        for n, nav in fleet.navs.items():
            pts = list(nav.plan) or []
            if nav.goal and nav.state in ("APPROACH", "ALIGN", "DOCK"):
                pts = [nav.approach[:2], nav.goal[:2]]
            v = [self.Gf.Vec3f(float(x), float(y), 0.05) for x, y in pts] or [self.Gf.Vec3f(0, 0, -1)] * 2
            if len(v) == 1:
                v = v * 2
            self.curves[n].GetPointsAttr().Set(self.Vt.Vec3fArray(v))
            self.curves[n].GetCurveVertexCountsAttr().Set([len(v)])
            dyn = getattr(nav.cm, "dyn", None)
            if dyn is not None and dyn.any():
                di, dj = np.nonzero(dyn)
                if len(di) > 3000:
                    k = np.linspace(0, len(di) - 1, 3000).astype(int)
                    di, dj = di[k], dj[k]
                cx, cy = nav.cm.g.center(di, dj)
                arr = [self.Gf.Vec3f(float(a), float(b), 0.03) for a, b in zip(cx, cy)]
            else:
                arr = []
            self.points[n].GetPointsAttr().Set(self.Vt.Vec3fArray(arr))
            self.points[n].GetWidthsAttr().Set([0.05] * len(arr))


class RosSensorBridge:
    """--sensors ros: 팀 에셋 런타임이 내보내는 실제 센서 토픽 → Navigator.perception."""

    def __init__(self, node, fleet: NavFleet, now):
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import Image, LaserScan
        self.fleet, self.now = fleet, now
        self.pose = {}
        rob = fleet.robot
        for n in fleet.navs:
            for L in rob.lidars:
                node.create_subscription(LaserScan, f"/{n}/{L.name}/scan",
                                         lambda m, n=n, L=L: self._scan(n, L, m), qos_profile_sensor_data)
            for C in rob.cams:
                node.create_subscription(Image, f"/{n}/{C.name}/depth/image_raw",
                                         lambda m, n=n, C=C: self._depth(n, C, m), qos_profile_sensor_data)

    def set_pose(self, name, pose_deg):
        self.pose[name] = (pose_deg[0], pose_deg[1], math.radians(pose_deg[2]))

    def _scan(self, n, L, m):
        if n in self.pose:
            self.fleet.navs[n].perception.lidar(L, self.pose[n], np.asarray(m.ranges, float), m.angle_min,
                                                m.angle_increment, self.now())

    def _depth(self, n, C, m):
        if n in self.pose and m.encoding == "32FC1":
            img = np.frombuffer(bytes(m.data), np.float32).reshape(m.height, m.width)
            K = None
            if (m.width, m.height) != (C.width, C.height):     # 축소 영상(Isaac nav_cameras 320x180): 같은 화각 → K 비례 축소
                K = C.K.copy()
                K[0] *= m.width / C.width
                K[1] *= m.height / C.height
            self.fleet.navs[n].perception.depth(C, self.pose[n], img, self.now(), K)


def worker_movers(seed=0, n=2, clutter=True):
    """규칙 기반 작업자 2명(걷기↔점검) + 가끔 놓였다 치워지는 카트·트레이 (sim/workers.py)."""
    import sys
    from pathlib import Path
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    from sim.workers import make_workers
    return make_workers(seed, n, clutter)


def demo_movers():
    """실습 섹터 데모 장애물: 가운데 통로 카트, 바닥 트레이, 테이블, 통로를 가로지르는 작업자."""
    import sys
    from pathlib import Path
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    from sim.avoid_world import cart, person, table, tray
    return [cart(1.0, 6.0, 0.3, "cart"), tray(2.4, 9.6, "tray"), table(-0.6, 11.6, 0.0, name="table"),
            person([(-0.8, 4.6), (3.8, 4.6)], 0.9, 0.0, "person")]
