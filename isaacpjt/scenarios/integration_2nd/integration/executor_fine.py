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
                if math.hypot(ex_, ey_) < self.FINE_R:
                    c, s_ = math.cos(ex.pose[2]), math.sin(ex.pose[2])
                    bx, by = c * ex_ + s_ * ey_, -s_ * ex_ + c * ey_
                    d = math.hypot(bx, by)
                    ts = float(os.environ.get("FAB_TIME_SCALE", "1") or 1)      # 보여 주기용 빠른 재생: 미세 조정 속도도 같은 배율
                    v = min(0.03 * ts, max(0.008 * ts, 1.5 * ts * d)) if d > 0.003 else 0.0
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
