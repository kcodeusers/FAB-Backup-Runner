"""관제 운전용 주행 실행기 (2차 통합, 2026-12-16).

팀 주행 실행기(src/navigation/tests/nav_profile/executor.py)를 상속해서 관제와 일을 주고받는 통로(--backend: DeviceJob 서버, 도착 보고)는
그대로 쓰고, 주행 쪽은 독립 실행의 내 실행기(executor_load.py)와 같은 보정을 얹음:
  - 옆걸음 미세 도킹 · 느린 시뮬에서 명령 다시 보내기 (executor_fine.FineCmd)
  - 작업 · 주행 허가 판정의 시각 여유 1 ms (/clock 은 ns 로 잘리고 상태 stamp 는 실수라 -5e-10 s 가 '미래 값'으로 판정되던 문제)
  - 정지 관측 표본이 잠깐 빠져도 직전 값을 FAB_DOCK_MOTION_HOLD(기본 1 s)까지 씀. 팀은 표본 하나만 빠져도 고장 처리
  - Isaac 이 잠깐 멈춰도(위치 신호 끊김) FAB_ODOM_STALL(기본 5 s)까지는 정지 명령만 내고 기다림. 팀은 1 s 에 고장 처리
팔에 일을 시키는 것은 관제(브릿지 -> 팔 서버)가 하므로 executor_load.py 의 LoadPods 호출 부분은 넣지 않음.

src/fab_run/fleet.py (ros2 launch launch/fab.launch.py) 가 실행 폴더에 팀 실행기를 team_executor.py 로, 이 파일을 executor.py 로 복사함 (팀 원본은 그대로).
    python3 executor.py --run-dir RUN --backend
"""
import argparse
import math
import os
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
if os.environ.get("FAB_INTEGRATION_DIR"):
    sys.path.insert(0, os.environ["FAB_INTEGRATION_DIR"])

import rclpy  # noqa: E402
from geometry_msgs.msg import Twist  # noqa: E402
from std_msgs.msg import Bool  # noqa: E402

import team_executor as E  # noqa: E402  (팀 파일을 실행 폴더에 복사한 것)
import executor_fine  # noqa: E402

ODOM_STALL = max(1.0, float(os.environ.get("FAB_ODOM_STALL", "5")))
# 정지 관측(에셋이 보내는 차체 속도 표본)이 한 번 빠지면 팀 실행기는 속도를 '무한대'로 보고, 작업 허가를 기다리던 로봇을 바로 고장 처리함
# (ctl_v3four3: 도킹 오차 5.7 mm · 속도 2.6 mm/s 로 서 있던 amr_01 이 stop_lost_waiting_work_permit). 표본이 빠진 동안 직전 값을 이 시간(시뮬 s)까지 씀
DOCK_MOTION_HOLD = float(os.environ.get("FAB_DOCK_MOTION_HOLD", "1.0"))
SETTLE_K = float(os.environ.get("FAB_DOCK_SETTLE_K", "3"))
SETTLE_S = float(os.environ.get("FAB_DOCK_SETTLE_S", "2.0"))


class ControlExecutor(E.Executor):
    def __init__(self, out, backend=True):
        super().__init__(out, backend=backend)
        executor_fine.E = E
        self.cmd_pub = executor_fine.FineCmd(self.cmd_pub, self)
        if os.environ.get("FAB_CMD_RESEND", "1") != "0":
            from rclpy.clock import Clock, ClockType
            self.create_timer(0.05, self.cmd_pub.resend, clock=Clock(clock_type=ClockType.STEADY_TIME))    # 실제 시간 타이머 (노드 시계는 시뮬 시간)
        self.get_logger().info("fab_control_executor (2차 통합 보정: 미세 도킹 · 명령 재전송 · 허가 시각 여유 · 멈칫 허용)")

    def send_goal(self):
        # 같은 선반의 옆 칸으로는 물러나지 않고 옆걸음으로 (executor_fine.side_shift, 2026-12-17). 조건이 안 맞으면 팀 방식 그대로
        executor_fine.side_shift(self, E, super().send_goal)

    def dock_motion(self, now):
        v, w = super().dock_motion(now)
        if math.isfinite(v) and math.isfinite(w):
            self._dock_motion_last = (now, v, w)
            # 도킹 직후 차체가 아직 가라앉는 중이면 정지 기준(5 mm/s · 0.01 rad/s)을 잠깐 넘음. 팀은 작업 허가를 기다리는 동안 한 표본만 넘어도 고장.
            # ctl_v3four3: 4.9 mm/s 로 겨우 통과해 대기에 들어간 뒤 다음 표본이 넘어 FAULT (다른 실행은 최대 2.6 mm/s).
            # -> 대기 중에는 기준의 SETTLE_K 배 안의 넘침을 SETTLE_S(시뮬 s) 동안은 기준값으로 봄. 그보다 크거나 오래가면 팀 판정 그대로
            if self.state == "WAIT_WORK_PERMIT":
                e = self.cfg.get("dock_entry", self.cfg["dock"])
                over = v > e["linear_mps"] or w > e["angular_rps"]
                if over and v <= SETTLE_K * e["linear_mps"] and w <= SETTLE_K * e["angular_rps"]:
                    t0 = getattr(self, "_settle_t0", None)
                    if t0 is None:
                        self._settle_t0 = t0 = now
                    if now - t0 <= SETTLE_S:
                        self.settle_held = getattr(self, "settle_held", 0) + 1
                        return min(v, e["linear_mps"]), min(w, e["angular_rps"])
                elif not over:
                    self._settle_t0 = None
            else:
                self._settle_t0 = None
            return v, w
        last = getattr(self, "_dock_motion_last", None)
        if last is not None and 0.0 <= now - last[0] <= DOCK_MOTION_HOLD:
            self.dock_motion_held = getattr(self, "dock_motion_held", 0) + 1
            return last[1], last[2]
        return v, w

    def runtime_permit(self, key, now):
        if not getattr(self, "holonomic", False):
            return True
        st = self.drive_status
        return bool(st and st.get(key) is True and -1e-3 <= now - st["stamp"] <= self.cfg["max_pose_age_s"])


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--run-dir", type=Path, required=True)
    p.add_argument("--backend", action="store_true")
    args = p.parse_args()
    rclpy.init()
    node = ControlExecutor(args.run_dir, backend=args.backend)
    interrupted, stall = False, 0.0
    try:
        while rclpy.ok() and not node.finished and time.monotonic() - node.wall_start < node.cfg.get("wall_watchdog_s", 230):
            rclpy.spin_once(node, timeout_sec=0.1)
            gap = time.monotonic() - node.pose_wall if node.pose is not None else 0.0
            if gap > 1:
                node.cmd_pub.pub.publish(Twist())
                node.cmd_pub.last = None
                stall = max(stall, gap)
            elif stall:
                node.get_logger().warning(f"odom_stall_wall_s={stall:.1f}")
                stall = 0.0
            if gap > ODOM_STALL:
                node.fail("wall_watchdog_no_odom")
                node.tick()
        node.get_logger().info(f"dock_motion_held={getattr(node, 'dock_motion_held', 0)} settle_held={getattr(node, 'settle_held', 0)}")
        if rclpy.ok():
            if not node.finished:
                node.fail("wall_watchdog_timeout")
                node.tick()
            for _ in range(10):
                node.cmd_pub.publish(Twist())
                node.done_pub.publish(Bool(data=True))
                rclpy.spin_once(node, timeout_sec=0.02)
        else:
            interrupted = True
    except (KeyboardInterrupt, E.ExternalShutdownException):
        interrupted = True
    finally:
        node.log.close()
        node.destroy_node()
        rclpy.try_shutdown()
    return 130 if interrupted else 0 if node.state == "COMPLETE" else 1


if __name__ == "__main__":
    raise SystemExit(main())
