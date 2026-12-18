"""fbr_nav ROS 노드: 로봇 실행기(src/navigation/tests/nav_profile/executor.py, navigation_backend=fbr)의 주행을 맡는다.

--mode executor (최종 통합, src/fab_run/nav.py 가 지정):
  /<ns>/fbr_nav/goto            FbrGoto 작업 서버 (fab_interfaces 작업 전송, 관제 DeviceJob 과 같은 방식) — 목표(approach 자세)까지
                                경로·회피·교통을 fbr_nav 가 맡고, 그 방향으로 서면 성공. 피드백 distance_remaining_m · estimated_time_remaining_s.
                                실행기의 준비 확인은 이 작업 서버가 보이는지로 함
  /<ns>/cmd_vel_nav             fbr_nav 속도 명령 (실행기가 안전 검사 뒤 cmd_vel 로 냄. 실행기가 유일한 cmd_vel 발행자)
  /<ns>/local_costmap/costmap_raw  fbr_nav 감지 지도 (실행기 도킹 장애물 검사용, nav2_msgs/Costmap 메시지 형식)
  도킹(approach→dock), ARM_HOLD, 출발 허가, 안전 검사, motion_limiter 는 실행기 그대로.

--mode nav2 (기본값, 이전 통합의 독립 · 분리 시험용): 같은 일을 Nav2 NavigateToPose 액션 · 가짜 lifecycle get_state 로.

--mode direct (팀 실행기 없이 혼자 시험할 때):

로봇마다 (ns = amr_01, amr_02 …)
  입력  /<ns>/odom                      위치(시뮬 정답 자세, 팀 런타임과 같은 기준) · 실제 속도
        /<ns>/<lidar>/scan              실제 RTX LiDAR (팀 native_lidar)
        /<ns>/<cam>/depth/image_raw     실제 깊이 카메라 (있으면)
        /<ns>/fbr_nav/goal   String JSON {"station": 관제 station_id 또는 팔 정차 이름 | "pose": [x, y, yaw°],
                                          "payload_kg": 20, "id": "..."}  /  {"cancel": true}
  출력  /<ns>/cmd_vel                   Twist (팀 런타임 안 motion_limiter 를 거쳐 바퀴로)
        /<ns>/state                     String JSON {"state": NAVIGATING|DOCKING|DOCKED|IDLE} — 팀 런타임은
                                        NAVIGATING/DOCKING/UNDOCKING 일 때만 cmd_vel 을 받고, DOCKED 면 주차 유지
        /<ns>/fbr_nav/status            String JSON {id, state, nav_state, station, pose, err, plan}

로봇 자세를 쓰거나 덮어쓰지 않는다. 교통(2대 서로 피하기)은 한 노드 안 TrafficManager 가 맡는다.
실행: source /opt/ros/jazzy/setup.bash; python3 -m integ.fbr_nav_node --robots amr_01 amr_02   (src/dispatch 에서)
"""
from __future__ import annotations

import os

# numpy(OpenBLAS) 스레드가 ROS 다중 스레드 실행기와 다투면 제어 한 번이 수 초 걸림 (2026-12-14 오프라인 시험) → 1개로
for _k in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_k, "1")

import argparse  # noqa: E402
import functools  # noqa: E402
import json  # noqa: E402
import threading  # noqa: E402
import math
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import rclpy  # noqa: E402
from geometry_msgs.msg import Twist  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from rclpy.action import ActionServer, CancelResponse, GoalResponse  # noqa: E402
from rclpy.callback_groups import ReentrantCallbackGroup  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from std_msgs.msg import Float32, String  # noqa: E402

from isaac_control.isaac_nav import NavFleet, RosSensorBridge  # noqa: E402
from isaac_control.station_table import StationTable  # noqa: E402

DOCK_STATES = ("APPROACH", "ALIGN", "DOCK")


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class FbrNavNode(Node):
    def __init__(self, robots, hz=10.0, sensors=True, mode="nav2"):
        super().__init__("fbr_nav", parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)])
        self.robots = list(robots)
        self.mode = mode
        self.cbg = ReentrantCallbackGroup()
        self.fleet = NavFleet(self.robots, "fusion", "ros")
        self.table = StationTable()
        self.pose: dict[str, tuple] = {}            # (x, y, yaw rad)
        self.meas: dict[str, tuple] = {}            # 실제 (v, w)
        self.cmd = {n: (0.0, 0.0) for n in self.robots}
        self.job: dict[str, dict | None] = {n: None for n in self.robots}
        self.gen: dict[str, int] = {}
        self.wait: dict[str, tuple] = {}            # FbrGoto 기다리는 목표 (작업 handle, Future)
        self.payload: dict[str, float] = {}         # /<ns>/fbr_nav/payload_kg (실은 무게 → 가감속)
        self.lock = threading.Lock()
        self.pub_cmd, self.pub_state, self.pub_status = {}, {}, {}
        for n in self.robots:
            self.create_subscription(Odometry, f"/{n}/odom", lambda m, n=n: self._odom(n, m), 20)
            self.create_subscription(String, f"/{n}/fbr_nav/goal", lambda m, n=n: self._goal(n, m), 10)
            self.create_subscription(Float32, f"/{n}/fbr_nav/payload_kg",
                                     lambda m, n=n: self.payload.__setitem__(n, float(m.data)), 10)
            self.pub_cmd[n] = self.create_publisher(Twist, f"/{n}/cmd_vel" if self.mode == "direct" else f"/{n}/cmd_vel_nav", 10)
            if self.mode == "direct":
                self.pub_state[n] = self.create_publisher(String, f"/{n}/state", 10)
            elif self.mode == "nav2":
                self._nav2_iface(n)
            else:
                self._executor_iface(n)
            self.pub_status[n] = self.create_publisher(String, f"/{n}/fbr_nav/status", 10)
            self.pub_people = getattr(self, "pub_people", {})
            self.pub_people[n] = self.create_publisher(String, f"/{n}/fbr_nav/people", 10)   # 실행기의 blocked_by_person 판단용
        self.sens = RosSensorBridge(self, self.fleet, self.sim_t) if sensors else None
        self.dt = 1.0 / hz
        self.last_t = None
        # 타이머는 벽시계로 돌리고(시뮬 시각 타이머는 다중 스레드 실행기에서 띄엄띄엄 불림) 판단은 시뮬 시각으로.
        # 시뮬이 실시간보다 느리면 같은 시뮬 시각에 두 번 부르지 않는다 (tick 안 0.5 dt 검사)
        from rclpy.clock import Clock as RClock, ClockType
        self.create_timer(self.dt / 2, self.tick, callback_group=self.cbg, clock=RClock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info(f"fbr_nav 준비: {self.robots}, 정차 {len(self.table.stops)}곳")
        try:                                   # 관제 배차용 예상 시간 표 (integ/eta_table.py, FAB_ETA=0 으로 끔)
            from integ import eta_table
            self.eta = eta_table.attach(self)
        except Exception as e:                 # noqa: BLE001 - 표가 없어도 주행은 그대로
            self.get_logger().warning(f"[예상 시간] 붙이지 못함: {e!r}")

    def sim_t(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # ---- 입력 ------------------------------------------------------------------
    def _odom(self, n, m):
        p = m.pose.pose
        self.pose[n] = (p.position.x, p.position.y, yaw_of(p.orientation))
        self.meas[n] = (m.twist.twist.linear.x, m.twist.twist.angular.z)
        if self.sens:
            self.sens.set_pose(n, (p.position.x, p.position.y, math.degrees(self.pose[n][2])))

    def _goal(self, n, m):
        try:
            g = json.loads(m.data)
        except ValueError:
            self.get_logger().error(f"{n} 목표 해석 실패: {m.data[:80]}")
            return
        if g.get("cancel"):
            self.job[n] = None
            self.fleet.navs[n].state = "IDLE"
            self.get_logger().info(f"{n} 취소")
            return
        if "station" in g:
            if g["station"] not in self.table:
                self._status(n, {"id": g.get("id"), "state": "FAILED", "err": f"모르는 정차 {g['station']}"})
                return
            x, y, yaw = self.table.dock(g["station"])
        else:
            x, y, yaw = g["pose"]
        self.fleet.set_goal(n, x, y, yaw, payload_kg=g.get("payload_kg"))
        self.job[n] = {"id": g.get("id"), "station": g.get("station"), "goal": (x, y, yaw), "t0": self.sim_t()}
        self.get_logger().info(f"{n} → {g.get('station') or (x, y, yaw)} ({x:.3f}, {y:.3f}, {yaw:.1f}°)")

    # ---- 10 Hz ----------------------------------------------------------------
    def tick(self):
        w0 = time.perf_counter()
        w1 = w0
        self._tick()
        if self.mode != "direct" and len(self.pose) == len(self.robots):
            for n in self.robots:
                self._goto_poll(n) if self.mode == "executor" else self._ntp_poll(n)
            t = self.sim_t()
            if t - getattr(self, "_cost_t", -1e9) >= 0.2:          # 5 Hz
                self._cost_t = t
                for n in self.robots:
                    self._costmap(n, t)
        w2 = time.perf_counter()
        self._prof = getattr(self, "_prof", [])
        self._prof.append((w1 - w0, w2 - w1))
        if w2 - w0 > 0.15:
            self.get_logger().warn(f"느린 tick {1e3 * (w1 - w0):.0f}+{1e3 * (w2 - w1):.0f} ms")
        gap = w0 - getattr(self, "_w_prev", w0)
        self._w_prev = w0
        if gap > 0.3:
            self.get_logger().warn(f"tick 간격 {gap:.2f} s")
        if len(self._prof) >= 50:
            import numpy as _np
            a_ = _np.array(self._prof) * 1e3
            self.get_logger().info(f"tick ms: lock wait avg {a_[:, 0].mean():.1f} max {a_[:, 0].max():.0f}, "
                                   f"step avg {a_[:, 1].mean():.1f} max {a_[:, 1].max():.0f}")
            self._prof = []

    def _why_text(self, n):
        """상태 줄에 붙이는 멈춤 이유 (2026-12-16): 주행 중인데 명령이 0 일 때 양보 · 막힘 · 보호정지 중 무엇인지"""
        nav = self.fleet.navs[n]
        if nav.state in ("IDLE", "ARRIVED"):
            return ""
        inf = getattr(nav, "info", None) or {}
        why = [k for k in ("estop", "guard", "yield", "blocked", "escape") if inf.get(k)]
        tr = nav.traffic
        if tr is not None:
            if n in getattr(tr, "yield_to", {}):
                why.append("yield_to=" + str(tr.yield_to[n]))
            if n in getattr(tr, "retreat", {}):
                why.append("retreat")
        return " [" + ",".join(why) + " plan=" + str(len(getattr(nav, "plan", None) or [])) + "]"

    def _tick(self):
        t = self.sim_t()
        if t <= 0 or len(self.pose) < len(self.robots):
            return
        if self.last_t is not None and t - self.last_t < 0.9 * self.dt:
            return
        self.last_t = t
        if t - getattr(self, "_log_t", -1e9) > 5.0:
            self._log_t = t
            self.get_logger().info(" | ".join(
                f"{n} {self.fleet.navs[n].state} ({self.pose[n][0]:.2f},{self.pose[n][1]:.2f},{math.degrees(self.pose[n][2]):.0f}) "
                f"cmd ({self.cmd[n][0]:.2f},{self.cmd[n][1]:.2f}) vy {getattr(self, 'vy_out', {}).get(n, 0.0):+.2f}"
                f"{self._why_text(n)}" for n in self.robots) + f" t={t:.1f}")
        tm = self.fleet.tm
        moving = {n for n in self.robots if self.job[n] and self.fleet.navs[n].state not in ("ARRIVED", "FAILED", "IDLE")}
        self._moving = moving
        for n in self.robots:
            nav = self.fleet.navs[n]
            s = nav.shared(self.pose[n], self.cmd[n][0])
            if n not in moving:
                s.state = "WORK"
            tm.update_robot(s, t)
        tm.step(t)
        for n in self.robots:
            nav = self.fleet.navs[n]
            if n in moving:
                v, w = nav.step(t, self.pose[n], *self.cmd[n])
            else:
                v, w = 0.0, 0.0
            self.cmd[n] = (v, w)
            tw = Twist()
            tw.linear.x, tw.angular.z = float(v), float(w)
            # semi_fab 얹음본 (2026-12-15): 병진 혼합(fbr_nav/holonomic.py)이 정한 차체 옆 속도도 내보냄.
            # 팀 노드는 앞 속도 · 회전만 보내 병진 모드가 계산한 nav.vy 가 로봇에 안 갔음. 주행 중이 아니면 0
            if n in moving:
                tw.linear.y = float(getattr(nav, "vy", 0.0))
            else:
                nav.vy = 0.0
            self.vy_out = getattr(self, "vy_out", {})
            self.vy_out[n] = tw.linear.y
            self.pub_cmd[n].publish(tw)
            if n in self.pub_state:
                st = ("DOCKING" if nav.state in DOCK_STATES else "NAVIGATING") if n in moving else \
                    ("DOCKED" if nav.state == "ARRIVED" and self.job[n] else "IDLE")
                self.pub_state[n].publish(String(data=json.dumps({"state": st})))
            j = self.job[n]
            if j:
                x, y, th = self.pose[n]
                gx, gy, gyaw = j["goal"]
                c, s_ = math.cos(math.radians(gyaw)), math.sin(math.radians(gyaw))
                err = {"along_mm": round(1000 * ((gx - x) * c + (gy - y) * s_), 1),
                       "cross_mm": round(1000 * (-(gx - x) * s_ + (gy - y) * c), 1),
                       "yaw_deg": round(math.degrees(math.atan2(math.sin(th - math.radians(gyaw)), math.cos(th - math.radians(gyaw)))), 2)}
                state = {"ARRIVED": "SUCCEEDED", "FAILED": "FAILED"}.get(nav.state, "ACTIVE")
                self._status(n, {"id": j["id"], "station": j["station"], "state": state, "nav_state": nav.state,
                                 "t": round(t - j["t0"], 1), "pose": [round(x, 3), round(y, 3), round(math.degrees(th), 2)],
                                 "meas_v": round(self.meas.get(n, (0, 0))[0], 3), "err": err})

    # ---- 실행기 연결 (FbrGoto 작업 + 도킹 검사용 감지 지도) ----------------------------
    def _executor_iface(self, n):
        from fab_interfaces.action import FbrGoto
        from fab_interfaces.transport import JobServer
        self.Goto = FbrGoto
        # 실행기 도킹 장애물 검사(dock_obstacle_guard)가 읽는 local_costmap/costmap_raw 를 fbr_nav 감지 지도로 낸다
        from nav2_msgs.msg import Costmap
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        self.Costmap = Costmap
        self.pub_cost = getattr(self, "pub_cost", {})
        self.pub_cost[n] = self.create_publisher(Costmap, f"/{n}/local_costmap/costmap_raw", QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.goto_servers = getattr(self, "goto_servers", {})
        self.goto_servers[n] = JobServer(self, FbrGoto, f"/{n}/fbr_nav/goto",
                                         functools.partial(self._goto_execute, n),     # 비동기 함수 그대로 (lambda 면 await 안 됨)
                                         goal_callback=lambda g: GoalResponse.ACCEPT,
                                         cancel_callback=lambda gh: CancelResponse.ACCEPT)

    async def _goto_execute(self, n, gh):
        """단일 스레드 실행기 + 비동기: 결과는 tick 이 미래(Future)에 채운다.
        (다중 스레드로 기다리면 numpy 와 GIL 다툼으로 제어 한 번이 11 s 까지 밀림, 2026-12-14)"""
        from rclpy.task import Future
        g = gh.request
        goal = (g.x, g.y, math.degrees(g.yaw))
        gen = self.gen[n] = self.gen.get(n, 0) + 1
        old = self.wait.get(n)
        if old and not old[1].done():
            old[1].set_result("replaced")
        self.fleet.navs[n].set_goal((goal[0], goal[1], math.radians(goal[2])), payload_kg=self.payload.get(n),
                                    approach_only=True)
        self.job[n] = {"id": f"goto{gen}", "station": None, "goal": goal, "t0": self.sim_t()}
        fut = Future()
        self.wait[n] = (gh, fut)
        self.get_logger().info(f"{n} FbrGoto → ({goal[0]:.3f}, {goal[1]:.3f}, {goal[2]:.1f}°)")
        outcome = await fut
        res = self.Goto.Result()
        if self.gen[n] == gen:
            self.job[n] = None
            self.cmd[n] = (0.0, 0.0)
        if outcome == "succeeded":
            gh.succeed()
        elif outcome == "canceled":
            self.fleet.navs[n].state = "IDLE"
            gh.canceled()
        else:
            res.error_code, res.error_msg = 106, f"fbr_nav {outcome}"
            gh.abort()
        self.get_logger().info(f"{n} FbrGoto {outcome}")
        return res

    # ---- 예전 Nav2 자리 (--mode nav2: 이전 통합의 독립 · 분리 시험 tools/run_fleet_trial.py 등. 최종 통합은 --mode executor) ---------------------------------------------------
    def _nav2_iface(self, n):
        from lifecycle_msgs.srv import GetState
        from nav2_msgs.action import NavigateToPose
        self.NTP = NavigateToPose

        def get_state(req, res):
            res.current_state.id, res.current_state.label = 3, "active"
            return res
        # 팀 Nav2 준비 확인(wait_for_nav2.py)이 보는 서버들 — fbr_nav 하나가 모두 맡는다
        for srv in ("bt_navigator", "map_server", "planner_server", "controller_server", "behavior_server"):
            self.create_service(GetState, f"/{n}/{srv}/get_state", get_state, callback_group=self.cbg)
        # 팀 도킹 장애물 검사(dock_obstacle_guard)가 읽는 local_costmap/costmap_raw 를 fbr_nav 감지 지도로 낸다
        from nav2_msgs.msg import Costmap
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        self.Costmap = Costmap
        self.pub_cost = getattr(self, "pub_cost", {})
        self.pub_cost[n] = self.create_publisher(Costmap, f"/{n}/local_costmap/costmap_raw", QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        ActionServer(self, NavigateToPose, f"/{n}/navigate_to_pose",
                     execute_callback=functools.partial(self._ntp_execute, n),     # 비동기 함수 그대로 (lambda 면 await 안 됨)
                     goal_callback=lambda g: GoalResponse.ACCEPT,
                     cancel_callback=lambda gh: CancelResponse.ACCEPT,
                     callback_group=self.cbg)

    async def _ntp_execute(self, n, gh):
        """단일 스레드 실행기 + 비동기: 결과는 tick 이 미래(Future)에 채운다.
        (다중 스레드로 기다리면 numpy 와 GIL 다툼으로 제어 한 번이 11 s 까지 밀림, 2026-12-14)"""
        from rclpy.task import Future
        p = gh.request.pose.pose
        goal = (p.position.x, p.position.y, math.degrees(yaw_of(p.orientation)))
        gen = self.gen[n] = self.gen.get(n, 0) + 1
        old = self.wait.get(n)
        if old and not old[1].done():
            old[1].set_result("replaced")
        self.fleet.navs[n].set_goal((goal[0], goal[1], math.radians(goal[2])), payload_kg=self.payload.get(n),
                                    approach_only=True)
        self.job[n] = {"id": f"ntp{gen}", "station": None, "goal": goal, "t0": self.sim_t()}
        fut = Future()
        self.wait[n] = (gh, fut)
        self.get_logger().info(f"{n} NavigateToPose → ({goal[0]:.3f}, {goal[1]:.3f}, {goal[2]:.1f}°)")
        outcome = await fut
        res = self.NTP.Result()
        if self.gen[n] == gen:
            self.job[n] = None
            self.cmd[n] = (0.0, 0.0)
        if outcome == "succeeded":
            gh.succeed()
        elif outcome == "canceled":
            self.fleet.navs[n].state = "IDLE"
            gh.canceled()
        else:
            res.error_code, res.error_msg = 106, f"fbr_nav {outcome}"
            gh.abort()
        self.get_logger().info(f"{n} NavigateToPose {outcome}")
        return res

    def _costmap(self, n, t, half=4.0):
        """로봇 둘레 8×8 m: fbr_nav 가 감지한 장애물 칸 + 다른 AMR 몸 → 254. frame <ns>/odom (= map, 팀 런타임과 같음)."""
        import numpy as np
        nav = self.fleet.navs[n]
        cm = nav.cm
        res = cm.g.res
        x, y, _ = self.pose[n]
        ox, oy = round((x - half) / res) * res, round((y - half) / res) * res
        N = int(round(2 * half / res))
        xs = ox + (np.arange(N) + 0.5) * res
        X, Y = np.meshgrid(xs, oy + (np.arange(N) + 0.5) * res)
        i, j = cm.g.idx(X, Y)
        ok = (i >= 0) & (i < cm.g.nx) & (j >= 0) & (j < cm.g.ny)
        occ = np.zeros_like(X, bool)
        dyn = cm.dyn if getattr(cm, "dyn", None) is not None else None
        if dyn is not None:
            occ[ok] = dyn[i[ok], j[ok]]
        for m in nav.movers():                         # 걷는 사람(추적)은 거리장에서 빠져 있으니 원으로 더한다
            occ |= np.hypot(X - m.x, Y - m.y) < m.r - nav.MOVER_PAD
        # 사람 여유: 팀 도킹 검사는 쓸고 지나갈 차체 자리만 봄 → 도킹 줄 옆에 서 있는 작업자를 4 cm 로 지나감
        # (연속 6회차 tool3, 2026-12-14). 한 번이라도 움직인 추적(= 사람)은 멈춰 있어도 person_pad 만큼 넓혀 도킹을 기다리게 함.
        pad = getattr(self, "person_pad", 0.0)
        if n not in getattr(self, "_moving", ()):
            # fbr_nav 가 주행하지 않는 동안(팀 도킹 · 정차)은 nav.step 이 안 불려 추적이 멈춰 있었음 → 떠난 사람이
            # 옛 자리에 계속 남아 도킹 검사 · blocked_by_person 이 풀리지 않음 (12 · 14 · 19회차). 여기서 새로 고침
            if nav.traffic:
                nav.cm.set_mask([nav.robot.corners(s_.pose) for k, s_ in nav.traffic.shared.items() if k != nav.name])
            nav.cm.clear_own(nav.robot.corners(self.pose[n]))
            nav.perception.update(t)
        people = [tr for tr in nav.perception.tracks if tr.moving] + nav.standing_people(t)
        if t - self.__dict__.setdefault("_diag_t", {}).get(n, -1e9) >= 5.0 and people:
            # 진단: 움직이거나 서 있는 물체(사람 · 다른 로봇 · 세워 둔 로봇 등)로 본 자리의 감지 칸 (센서 · 높이 · 마지막 본 시각) — 사람이 떠난 뒤 남는 '유령' 원인 찾기 (17회차)
            self._diag_t[n] = t
            ai, aj = cm.active()
            info = []
            for tr in people:
                xs_, ys_ = cm.g.center(ai, aj)
                k = np.hypot(np.asarray(xs_) - tr.x, np.asarray(ys_) - tr.y) < tr.r + 0.1
                if k.any():
                    ii, jj = ai[k], aj[k]
                    info.append(f"({tr.x:.2f},{tr.y:.2f}) mv={int(tr.moving)} cells={int(k.sum())} src={sorted(set(cm.src[ii, jj].tolist()))} "
                                f"z={float(cm.zmax[ii, jj].max()):.2f} age={t - float(cm.last[ii, jj].max()):.1f}s hits={int(cm.hits[ii, jj].max())}")
            self.get_logger().info(f"{n} 물체 감지 t={t:.1f}: " + "; ".join(info))
        self.pub_people[n].publish(String(data=json.dumps([[round(tr.x, 3), round(tr.y, 3), round(tr.r, 3)] for tr in people])))
        if pad > 0:                                    # 사람 = 움직이는 추적 + 움직이던 자리에 멈춘 추적 (Navigator.standing_people)
            for tr in people:
                occ |= np.hypot(X - tr.x, Y - tr.y) < tr.r + pad
        for o in self.fleet.tm.others_now_all(n) if self.fleet.tm else []:
            for cx, cy in nav.lp.circles_world(np.array(o)):
                occ |= np.hypot(X - cx, Y - cy) < nav.lp.cr
        msg = self.Costmap()
        msg.header.frame_id = f"{n}/odom"
        msg.header.stamp.sec, msg.header.stamp.nanosec = int(t), int((t % 1) * 1e9)
        md = msg.metadata
        md.resolution, md.size_x, md.size_y = float(res), N, N
        md.origin.position.x, md.origin.position.y = float(ox), float(oy)
        md.origin.orientation.w = 1.0
        msg.data = (occ.astype(np.uint8) * 254).ravel().tolist()
        self.pub_cost[n].publish(msg)

    def _goto_poll(self, n):
        """tick 마다: 취소·도착·실패 확인, 피드백."""
        w = self.wait.get(n)
        if not w or w[1].done():
            return
        gh, fut = w
        nav = self.fleet.navs[n]
        if gh.is_cancel_requested:
            fut.set_result("canceled")
        elif nav.state == "ARRIVED":
            fut.set_result("succeeded")
        elif nav.state == "FAILED":
            fut.set_result("failed")
        else:
            x, y, _ = self.pose[n]
            goal = self.job[n]["goal"] if self.job[n] else (x, y)
            rem = math.dist((x, y), goal[:2])
            gh.publish_feedback(self.Goto.Feedback(distance_remaining_m=float(rem), estimated_time_remaining_s=float(rem / 0.4)))

    def _ntp_poll(self, n):
        """tick 마다: 취소·도착·실패 확인, 피드백."""
        w = self.wait.get(n)
        if not w or w[1].done():
            return
        gh, fut = w
        nav = self.fleet.navs[n]
        if gh.is_cancel_requested:
            fut.set_result("canceled")
        elif nav.state == "ARRIVED":
            fut.set_result("succeeded")
        elif nav.state == "FAILED":
            fut.set_result("failed")
        else:
            fb = self.NTP.Feedback()
            x, y, _ = self.pose[n]
            goal = self.job[n]["goal"] if self.job[n] else (x, y)
            rem = math.dist((x, y), goal[:2])
            fb.distance_remaining = float(rem)
            eta = rem / 0.4
            fb.estimated_time_remaining.sec, fb.estimated_time_remaining.nanosec = int(eta), int((eta % 1) * 1e9)
            fb.current_pose.pose.position.x, fb.current_pose.pose.position.y = float(x), float(y)
            gh.publish_feedback(fb)

    def _status(self, n, d):
        self.pub_status[n].publish(String(data=json.dumps(d, ensure_ascii=False)))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--robots", nargs="+", default=["amr_01", "amr_02"])
    ap.add_argument("--no-sensors", action="store_true")
    ap.add_argument("--mode", choices=["executor", "nav2", "direct"], default="nav2",
                    help="executor: 최종 통합 (FbrGoto 작업, src/fab_run/nav.py 가 줌) / nav2: 예전 Nav2 호환 (이전 통합 시험) / direct: 혼자")
    ap.add_argument("--person-pad", type=float, default=0.2,
                    help="costmap_raw(팀 도킹 장애물 검사용)에서 한 번이라도 움직인 물체(사람)를 이만큼 넓힘 m. 0 = 끔")
    a = ap.parse_args()
    rclpy.init()
    node = FbrNavNode(a.robots, sensors=not a.no_sensors, mode=a.mode)
    node.person_pad = a.person_pad
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        try:
            for n in node.robots:
                node.pub_cmd[n].publish(Twist())
            node.destroy_node()
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == "__main__":
    main()
