"""관제 모드 AMR 실행기 (2차 통합): 팀 실행기(src/navigation/tests/nav_profile/executor.py)를 --backend 로 그대로 쓰고,
팀이 '계약 미정'으로 막아 둔 한 가지만 채운다 — 도킹(DOCKED) 뒤 다음 이동(DeviceJob) 출발 허가.

팀 DeviceJobServer.accept 는 DOCKED 에서 새 이동을 거부한다 (팔 작업 끝 · 주행 자세 · 적재 확인 계약이 없어서,
docs/backend_integration_20261213.md). 여기서는 그 계약을 팔 쪽 상태로 정한다:
  - 이 정차에서 팔 명령(/fabflow/<팔>/arm/cmd: load_one · unload_one …)이 나갔으면, 팔이 주행 자세로 접었다는
    stow 성공(/fabflow/<팔>/arm/status {"id": "…:stow", "done": true, "ok": true})을 받은 뒤에만 출발
  - 팔 명령이 하나도 없었으면 (팔은 처음부터 주행 자세) 바로 출발
  - 팔이 일하는 중(명령 뒤 끝 소식 전)이면 거부
그 밖의 이동 · 도킹 · 이탈 · 안전 검사 · 상태 기록은 팀 코드 그대로. Nav2 자리는 fbr_nav(integ/fbr_nav_node.py).

    python3 executor_backend_2amr.py --run-dir RUN --profile PROFILE --amr amr_1
"""
import argparse
import json
import sys
import time
from pathlib import Path

ap = argparse.ArgumentParser()
ap.add_argument("--run-dir", type=Path, required=True)
ap.add_argument("--profile", type=Path, required=True)
ap.add_argument("--amr", required=True, help="팔 · 관제 이름 (amr_1, amr_2)")
ap.add_argument("--odom-stall-s", type=float, default=10.0, help="odom 이 이만큼(실시간 s) 끊기면 FAULT (팀 기본 1 s)")
args = ap.parse_args()
sys.path.insert(0, str(args.profile))

import rclpy  # noqa: E402
from geometry_msgs.msg import Twist  # noqa: E402
from std_msgs.msg import Bool, String  # noqa: E402

import executor as E  # noqa: E402  (팀 파일을 profile 폴더에 복사한 것)


class BackendExecutor(E.Executor):
    def __init__(self, out):
        super().__init__(out, backend=True)
        self.arm_busy = False          # 팔 명령을 보냈고 아직 끝 소식이 없음
        self.need_stow = False         # 이 정차에서 팔이 움직였음 → 접기 성공 전에는 출발 금지
        self._dock_seen = None
        self.create_subscription(String, f"/fabflow/{args.amr}/arm/cmd", self._arm_cmd, 10)
        self.create_subscription(String, f"/fabflow/{args.amr}/arm/status", self._arm_status, 10)
        # 사람 때문에 오래 막힘 → 관제 · 운영자에게 알림 (여유는 줄이지 않고 계속 안전하게 기다림)
        self.people, self.block_since, self.alert, self.alert_t = [], None, None, -1e9
        self.create_subscription(String, "fbr_nav/people", self._people, 10)
        self.alert_pub = self.create_publisher(String, f"/fabflow/{args.amr}/alert", 10)
        orig = self.backend.accept

        def accept(goal):
            b = self.cfg["backend"]
            ok = self.state == "DOCKED" and not self.arm_busy and not self.need_stow
            prev = b.get("empty_robot_trial", False)
            b["empty_robot_trial"] = prev or ok          # 팀 검사의 출발 막기만 팔 상태로 풂 (나머지 거부 조건은 그대로)
            try:
                res = orig(goal)
            finally:
                b["empty_robot_trial"] = prev
            if self.state == "DOCKED" and not ok:
                self.event(f"departure_held_arm busy={self.arm_busy} need_stow={self.need_stow}")
            return res
        self.backend.accept = accept
        self.backend.server.register_goal_callback(accept)

    def _arm_cmd(self, msg):
        try:
            c = json.loads(msg.data)
        except ValueError:
            return
        self.arm_busy = True
        if c.get("op") != "stow":
            self.need_stow = True

    def _arm_status(self, msg):
        try:
            s = json.loads(msg.data)
        except ValueError:
            return
        if not s.get("done"):
            return
        self.arm_busy = False
        if str(s.get("id", "")).endswith(":stow") or s.get("op") == "stow":
            if s.get("ok"):
                self.need_stow = False
                self.event("arm_stowed_departure_allowed")
            else:
                self.event("arm_stow_failed_departure_held")

    def _people(self, msg):
        try:
            self.people = json.loads(msg.data)
        except ValueError:
            self.people = []

    BLOCKED_BY_PERSON_S = 30.0

    def _check_person_block(self):
        w = self.obstacle_wait if isinstance(self.obstacle_wait, dict) else None
        now = self.now_s()
        near = None
        if w and w.get("blocked") and self.pose is not None:
            pc = w.get("predicted_collision_pose") or list(self.pose[:2])
            for x, y, r in self.people:
                if ((x - pc[0]) ** 2 + (y - pc[1]) ** 2) ** 0.5 < 1.6 + r:      # 차체 길이 1.8 m 안팎에 사람
                    near = [x, y]
                    break
        if near is None:
            if self.alert:
                self.event(f"blocked_by_person_cleared after={now - self.block_since:.0f}s")
                self.alert_pub.publish(String(data=json.dumps({"status": "clear", "amr": args.amr})))
            self.block_since, self.alert = None, None
            return
        if self.block_since is None:
            self.block_since = now
        if now - self.block_since >= self.BLOCKED_BY_PERSON_S and now - self.alert_t >= 30.0:
            self.alert_t = now
            self.alert = dict(status="blocked_by_person", amr=args.amr, robot_state=self.state,
                              station=getattr(self, "station_id", None), since_s=round(now - self.block_since, 1),
                              person=[round(v, 2) for v in near])
            self.event(f"blocked_by_person waiting={now - self.block_since:.0f}s person={self.alert['person']}")
            self.alert_pub.publish(String(data=json.dumps(self.alert, ensure_ascii=False)))

    def tick(self):
        self._check_person_block()
        if self.state != "DOCKED":
            self._dock_seen = None
        elif self._dock_seen is None:
            self._dock_seen = self.now_s()
        super().tick()

    def state_fields_extra(self):
        return dict(arm_busy=self.arm_busy, need_stow=self.need_stow, alert=self.alert)


def main():
    rclpy.init()
    node = BackendExecutor(args.run_dir)
    stall = 0.0
    try:
        while rclpy.ok() and not node.finished and time.monotonic() - node.wall_start < node.cfg.get("wall_watchdog_s", 230):
            rclpy.spin_once(node, timeout_sec=0.1)
            gap = time.monotonic() - node.pose_wall if node.pose is not None else 0.0
            if gap > 1:
                # 팀은 odom 1 s 끊기면 바로 FAULT. Isaac(2대+팔+비전, 실시간 0.3배)은 가끔 1 s 넘게 멈춤
                # (연속 3회차 시뮬 439 s 에 두 대 동시 FAULT, 2026-12-14) -> 1 s 부터는 정지 명령, args.odom_stall_s 넘으면 FAULT
                node.cmd_pub.publish(Twist())
                stall = max(stall, gap)
            elif stall:
                node.get_logger().warning(f"odom_stall_wall_s={stall:.1f}")
                stall = 0.0
            if gap > args.odom_stall_s:
                node.fail("wall_watchdog_no_odom")
                node.tick()
        for _ in range(10):
            node.cmd_pub.publish(Twist())
            node.done_pub.publish(Bool(data=True))
            rclpy.spin_once(node, timeout_sec=0.02)
    finally:
        node.log.close()
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
