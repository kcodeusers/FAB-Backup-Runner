"""팀 주행 실행기에 내 통합(2차)의 보정을 얹는 조각 (2026-12-16). 관제 운전은 팀 실행기(executor.py --backend)를 그대로 띄우므로
독립 실행의 내 실행기(executor_load.py)에 있던 보정이 빠져 있었음:
  - 옆걸음 미세 도킹(FineCmd): 없으면 도킹 목표 14 mm 앞에서 제자리 회전을 되풀이하며 30 s 넘게 못 끝냄 (ctl_four1 amr_01)
  - 느린 시뮬에서 마지막 명령 다시 보내기
tools/run_control_trial.py 가 실행 폴더로 복사되는 실행기 사본에 install() 호출 한 줄을 넣음. 팀 원본은 건드리지 않음.
FineCmd 는 executor_load.py 의 것과 같은 코드 (고칠 때 두 곳 같이)
"""
import math
import os

E = None      # 팀 실행기 모듈 (install 에서 채움; FineCmd 가 E.angle 을 씀)


# 도킹 · 이탈 전체를 '빠르게 가다 끝에서만 정밀하게' (12-17, FAB_DOCK_PROFILE=1).
# 팀 실행기의 도킹은 방향이 조금 틀어지면 멈춰서 돌리고 다시 가기를 반복한다. 속도 한도만 0.12 -> 0.30 으로 올리면 더 자주 멈춰 오히려 느려짐
# (dock_fast1: 도킹 24 -> 33 s, 이탈 15 -> 36 s). 메카넘이므로 가면서 옆 · 방향 오차를 같이 줄이면 멈출 일이 없다
# -> 목표까지 남은 거리 d 로 속도를 정함: min(상한, sqrt(2·감속·d)). 마지막 4 cm 는 예전 미세 조정(1.5·d)과 같음
DOCK_PROFILE = os.environ.get("FAB_DOCK_PROFILE", "0") == "1"
DOCK_VMAX = float(os.environ.get("FAB_DOCK_VMAX", "0.30"))     # 도킹 · 이탈 직선 구간 속도 상한 m/s
DOCK_DEC = float(os.environ.get("FAB_DOCK_DEC", "0.07"))       # 계획 감속 m/s² (로봇 한도 0.21 의 1/3: 명령 다듬기가 늦게 따라와도 안 지나치게)
# 이탈은 끝(통로 쪽 접근점)에서 정밀할 필요가 없음 -> 감속을 따로 (기본은 도킹과 같음). FAB_UNDOCK_DEC
UNDOCK_DEC = float(os.environ.get("FAB_UNDOCK_DEC", "0") or 0) or DOCK_DEC
# 로봇이 명령보다 늦게 줄어드는 만큼 미리 줄이기: 남은 거리에서 (직전 명령 속도 x 이 시간)을 빼고 계획. 0 = 끔 (dock_prof3 까지는 0 으로 시험)
DOCK_LAG = float(os.environ.get("FAB_DOCK_LAG", "0") or 0)
DOCK_R = float(os.environ.get("FAB_DOCK_R", "2.0"))            # 목표에서 이 거리 안이면 이 방식으로
SIDE_MAX = float(os.environ.get("FAB_SIDE_MAX", "0.9"))        # 옆 칸으로 바로 옮기는 최대 옆 거리 m
FINE_V = float(os.environ.get("FAB_FINE_V", "0.03"))      # 미세 도킹(마지막 5 cm) 속도 상한 m/s. 12-17 도킹 시간 줄이기 시험: 0.06


class FineCmd:
    """속도 명령 발행 대리: 메카넘 로봇이 도킹 · 이탈 목표 가까이(FINE_R 안)에 있으면 팀 실행기의 '목표점 쪽으로 방향 맞춘 뒤 직진' 대신
    목표 방향(yaw)을 유지한 채 옆걸음으로 바로 맞춤. 팀 방식은 목표 15 mm 앞에서 atan2(몇 mm, 몇 mm) 로 방향을 잡아 제자리에서 최대 60° 까지
    돌았다 돌아오길 반복 (cmd_1215_011458 tool8 도킹 123 s 중 70 s, 이탈마다 40 ~ 59 s). 멈춤 판정(dock_ok · hold)은 팀 코드 그대로.
    팀 명령이 0 이면(도착 · 허가 없음 · 막힘) 그대로 0 을 보냄. FAB_HOLO_FINE=0 이면 끔"""
    FINE_R = 0.05

    def __init__(self, pub, ex):
        self.pub, self.ex, self.n = pub, ex, 0
        self.last, self.last_t, self.resent = None, -1e9, 0

    def resend(self):
        """느린 시뮬 대응 (FBR-final_1215 인계 5절에서 가져옴, 팀 코드로 확인: navigation_base.py 419줄 · peer_robot_io.py 27줄).
        팀 실행기는 시뮬 시계 0.05 s 마다 명령을 내는데 Isaac 쪽은 '실제 시간 0.3 s 안에 받은 명령'만 유효로 봄
        -> 시뮬이 실시간의 0.17배 밑으로 내려가면 명령 사이가 0.3 s 를 넘어 바퀴가 끊김. 마지막 명령을 실제 시간 20 Hz 로 다시 보냄.
        시뮬 시간으로 0.3 s 안에 낸 명령만: 실행기가 명령을 그만 내면 재전송도 시뮬 0.3 s 뒤에 끝남 (1.0 m/s 에서 최대 0.3 m). FAB_CMD_RESEND=0 이면 끔"""
        if self.last is not None and 0.0 <= self.ex.now_s() - self.last_t <= 0.3:
            self.pub.publish(self.last)
            self.resent += 1

    def __getattr__(self, k):
        return getattr(self.pub, k)

    def publish(self, msg):
        ex = self.ex
        try:
            if (os.environ.get("FAB_HOLO_FINE", "1") != "0" and getattr(ex, "holonomic", False) and ex.state in ("DOCKING", "UNDOCKING")
                    and ex.pose and (msg.linear.x or msg.linear.y or msg.angular.z)):
                st = ex.cfg["stations"][min(ex.leg, len(ex.cfg["stations"]) - 1)]
                ctl = ex.cfg.get("dock_control", {})
                if ex.state == "UNDOCKING" or (ctl.get("refine_approach_pose", False) and not ex.dock_approach_refined):
                    tg = st["approach"]
                else:
                    tg = st["dock"]
                ex_, ey_ = tg[0] - ex.pose[0], tg[1] - ex.pose[1]
                if math.hypot(ex_, ey_) < (DOCK_R if DOCK_PROFILE else self.FINE_R):
                    c, s_ = math.cos(ex.pose[2]), math.sin(ex.pose[2])
                    bx, by = c * ex_ + s_ * ey_, -s_ * ex_ + c * ey_
                    d = math.hypot(bx, by)
                    ts = float(os.environ.get("FAB_TIME_SCALE", "1") or 1)      # 보여 주기용 빠른 재생: 미세 조정 속도도 같은 배율
                    if DOCK_PROFILE:
                        # 끝 5 cm 는 예전 미세 조정 그대로(최고 FINE_V), 그 바깥은 '5 cm 지점에 FINE_V 로 도착'하도록 줄임.
                        # (dock_prof1: 5 cm 지점에 0.08 m/s 로 들어가 로봇이 늦게 따라오며 ±5 cm 를 250 s 넘게 왔다 갔다 함)
                        fine = min(FINE_V, max(0.008, 1.5 * d))
                        dec = UNDOCK_DEC if ex.state == "UNDOCKING" else DOCK_DEC
                        de = max(d - 0.05 - DOCK_LAG * getattr(self, "v_prev", 0.0), 0.0)
                        v = min(DOCK_VMAX, fine + math.sqrt(2 * dec * de)) * ts if d > 0.003 else 0.0
                        self.v_prev = v / ts
                    else:
                        v = min(FINE_V * ts, max(0.008 * ts, 1.5 * ts * d)) if d > 0.003 else 0.0
                    yaw = E.angle(tg[2] - ex.pose[2])
                    msg.linear.x, msg.linear.y = (v * bx / d, v * by / d) if d > 1e-6 else (0.0, 0.0)
                    msg.angular.z = max(-0.2, min(0.2, 1.2 * yaw)) if abs(yaw) > 0.004 else 0.0
                    self.n += 1
                    if self.n % 100 == 1:
                        ex.get_logger().info(f"fine_holo {ex.state} d={d * 1000:.1f}mm yaw={math.degrees(yaw):.2f}deg")
        except Exception as e:      # 보정이 실패해도 팀 명령은 그대로 나가게
            if self.n >= 0:
                ex.get_logger().warn(f"fine_holo 끔: {e!r}")
                self.n = -10 ** 9
        self.last, self.last_t = msg, ex.now_s()
        self.pub.publish(msg)


# 같은 선반의 옆 칸으로 옮길 때는 통로로 물러났다 다시 들어가지 않고 옆걸음으로 바로 감 (2026-12-17, FAB_SIDE_SHIFT=0 이면 끔).
# demo_1217_170104 amr_1: s4 의 C2 칸(5.065, 10.5)에서 하나 싣고 C1 칸(5.065, 10.9)으로 갈 때 1.2 m 물러남 -> 0.4 m 옆 이동 -> 1.2 m 재진입.
# 조건: 메카넘, 방금 선 자리와 다음 자리의 방향 · 들어가는 방향이 같고, 깊이 차 2 cm 이하, 옆 거리 SIDE_MAX 이하.
# 하는 일: 물러나기 · 주행 지시를 건너뛰고 바로 도킹 마지막 단계로 넘김 (움직임은 위 FineCmd 의 미세 도킹이 옆걸음으로 처리).
def side_shift(self, module, send_goal):
    try:
        st, prev = self.cfg["stations"], self.leg - 1
        if (os.environ.get("FAB_SIDE_SHIFT", "1") != "0" and getattr(self, "holonomic", False) and self.pose
                and self.cfg.get("egress_to_approach", False) and 0 <= prev != self.egress_completed_leg and self.leg < len(st)
                and self.runtime_permit("travel_permit", self.now_s())):
            a, b = st[prev], st[self.leg]
            da, db = a["dock"], b["dock"]
            ex_, ey_ = db[0] - da[0], db[1] - da[1]
            depth = abs(math.cos(da[2]) * ex_ + math.sin(da[2]) * ey_)
            side = math.hypot(ex_, ey_)
            if (b.get("role") != "egress_only" and a.get("dock_direction", 1) == b.get("dock_direction", 1)
                    and abs(module.angle(db[2] - da[2])) < 0.02 and depth <= 0.02 and 0.02 < side <= SIDE_MAX
                    and math.hypot(da[0] - self.pose[0], da[1] - self.pose[1]) < 0.05):
                payload = dict(job_id="mock_transport", robot_id=self.cfg["robot_id"], station_id=b["station_id"],
                               carrier_id="mock_carrier", frame_id="map")
                if not self.ledger.accept(f"smoke_{self.leg}", payload):
                    return
                nxt, self.leg = self.leg, prev                 # 물러나기 알림은 원래처럼 앞 자리 번호로 냄
                self.event("amr_egress_started")
                self.event("amr_egress_complete")
                self.egress_completed_leg, self.leg = prev, nxt
                if getattr(self, "right_preference", None):
                    self.right_preference.reset()
                self.nav_stamp, self.nav_cmd = -100.0, (0.0, 0.0)
                self.event("move_accepted")
                self.event("approach_arrived")
                self.state = "DOCKING"
                self.dock_line_aligned, self.dock_approach_refined = False, True
                self.hold = module.DockHold()
                self.get_logger().info(f"side_shift {a['station_id']} -> {b['station_id']} 옆 {side * 1000:.0f} mm (물러나기 건너뜀)")
                return
    except Exception as e:
        self.get_logger().warn(f"side_shift 못 함, 원래 방식으로: {e!r}")
    send_goal()


def install(module):
    """팀 Executor 의 생성자를 감싸 명령 발행기를 FineCmd 로 바꾸고 실제 시간 20 Hz 재전송 타이머를 붙임"""
    global E
    E = module
    cls = module.Executor
    if getattr(cls, "_fab_fine", False):
        return
    init = cls.__init__

    def __init__(self, *a, **k):
        init(self, *a, **k)
        try:
            self.cmd_pub = FineCmd(self.cmd_pub, self)
            if os.environ.get("FAB_CMD_RESEND", "1") != "0":
                from rclpy.clock import Clock, ClockType
                self.create_timer(0.05, self.cmd_pub.resend, clock=Clock(clock_type=ClockType.STEADY_TIME))
            self.get_logger().info("fab_fine_installed")
        except Exception as e:
            self.get_logger().warn(f"fab_fine 못 넣음: {e!r}")
    cls.__init__, cls._fab_fine = __init__, True
    cls.send_goal = lambda self, _orig=cls.send_goal: side_shift(self, module, lambda: _orig(self))
