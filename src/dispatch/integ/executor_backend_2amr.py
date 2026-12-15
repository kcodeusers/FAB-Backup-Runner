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
import os
import sys
import time
from pathlib import Path

ap = argparse.ArgumentParser()
ap.add_argument("--run-dir", type=Path, required=True)
ap.add_argument("--profile", type=Path, required=True)
ap.add_argument("--amr", required=True, help="팔 · 관제 이름 (amr_1, amr_2)")
ap.add_argument("--dock-person-guard", type=int, default=1,
                help="1: 도킹 칸(로봇 ↔ 도킹 자리)에 사람이 있으면 그쪽으로 움직이지 않음 (팀 검사는 제동 거리만 봄)")
ap.add_argument("--dock-retreat", type=int, default=int(os.environ.get("FBR_DOCK_RETREAT", "1")),
                help="기본 1 (2026-12-15 결정). 1: 도킹 칸에 사람이 10 s 넘게 있으면 도킹 취소 → 앞으로 접근점까지 빠짐 → 칸이 비면 다시 도킹")
ap.add_argument("--dock-retreat-extra-m", type=float, default=float(os.environ.get("FBR_DOCK_RETREAT_EXTRA_M", "1.2")),
                help="빠져나갈 때 접근점에서 도킹 반대쪽으로 더 가는 거리 (접근점에 서 있으면 차체가 칸 출구를 막아 사람이 못 나감, 18회차)")
ap.add_argument("--odom-stall-s", type=float, default=10.0, help="odom 이 이만큼(실시간 s) 끊기면 FAULT (팀 기본 1 s)")
args = ap.parse_args()
sys.path.insert(0, str(args.profile))

import rclpy  # noqa: E402
from geometry_msgs.msg import Twist  # noqa: E402
from std_msgs.msg import Bool, String  # noqa: E402

import executor as E  # noqa: E402  (팀 파일을 profile 폴더에 복사한 것)
sys.path.insert(0, str(Path(__file__).resolve().parent))
import dock_lane  # noqa: E402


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
        # 도킹 칸 사람 검사 (팀 obstacle_guard.check 를 감쌈) · 빠져나가기
        self.lane_since, self.retreat, self.clear_since, self.lane_info = None, None, None, None
        if self.obstacle_guard is not None and args.dock_person_guard:
            orig_check = self.obstacle_guard.check

            def check(output, now):
                w = orig_check(output, now)
                if w.get("blocked"):
                    return w
                why = self._person_block(output)
                if why:
                    w = dict(w, blocked=True, reason=why, person=self.lane_info)
                return w
            self.obstacle_guard.check = check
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

    def _station(self):
        return self.cfg["stations"][min(self.leg, len(self.cfg["stations"]) - 1)]

    def _lane(self):
        st = self._station()
        return dock_lane.lane_people(self.pose, st["dock"], st.get("dock_direction", 1), self.people)

    def _person_block(self, output):
        """도킹 중 사람 쪽으로 가는 움직임이면 막는 이유, 아니면 None."""
        if self.state != "DOCKING" or self.pose is None:
            return None
        v, w = (output[0], output[-1]) if len(output) in (2, 3) else (0.0, 0.0)   # 메카넘은 (x, y, w) — 옆 성분 0 (fbr_nav 는 전진 · 회전만)
        if len(output) == 3 and abs(output[1]) > 1e-6 and self._lane():
            return "person_in_dock_lane_lateral"
        st = self._station()
        lane = self._lane()
        self.lane_info = [[round(a, 2) for a in p[:2]] + [round(p[3], 2)] for p in lane] or None
        if self.retreat == "wait_clear" and (v or w):
            return "person_in_dock_lane_wait_clear"
        if lane and v and (v > 0) == (st.get("dock_direction", 1) > 0) and self.retreat != "out":
            return "person_in_dock_lane"
        if w and dock_lane.near_people(self.pose, self.people):
            return "person_near_rotation"
        return None

    def _dock_retreat(self):
        if not args.dock_retreat:
            return
        now = self.now_s()
        st = self._station()
        if self.state != "DOCKING":
            if self.retreat:
                self.cfg.setdefault("dock_control", {})["refine_approach_pose"] = self.retreat_saved
                if self.retreat == "out":
                    st["approach"] = self.approach_saved
            self.retreat, self.lane_since = None, None
            return
        lane = self._lane()
        self.lane_info = [[round(a, 2) for a in p[:2]] + [round(p[3], 2)] for p in lane] or None
        if self.retreat is None:
            if not lane:
                self.lane_since = None
                return
            self.lane_since = self.lane_since or now
            if now - self.lane_since < 10.0:
                return
            # 도킹 취소: 팀 도킹 제어의 '접근점 다듬기'(앞으로 접근점까지, 안전 검사 그대로)를 다시 씀
            ctrl = self.cfg.setdefault("dock_control", {})
            self.retreat_saved = ctrl.get("refine_approach_pose", False)
            ap_, dk = st["approach"], st["dock"]
            ux, uy = ap_[0] - dk[0], ap_[1] - dk[1]
            n_ = max((ux * ux + uy * uy) ** 0.5, 1e-6)
            self.approach_saved = list(ap_)
            st["approach"] = [ap_[0] + ux / n_ * args.dock_retreat_extra_m, ap_[1] + uy / n_ * args.dock_retreat_extra_m] + list(ap_[2:])
            ctrl["refine_approach_pose"] = True
            self.dock_approach_refined, self.dock_line_aligned, self.hold = False, False, E.DockHold()
            self.retreat = "out"
            self.event(f"dock_retreat_for_person person={self.lane_info} to={st.get('approach')}")
            self.alert_pub.publish(String(data=json.dumps(dict(status="dock_retreat_for_person", amr=args.amr,
                                                                station=st.get("station_id"), person=self.lane_info))))
        elif self.retreat == "out" and self.dock_approach_refined:
            st["approach"] = self.approach_saved
            self.retreat, self.clear_since = "wait_clear", None
            self.event("dock_retreat_at_approach_waiting_clear")
        elif self.retreat == "wait_clear":
            if lane:
                self.clear_since = None
                return
            self.clear_since = self.clear_since or now
            if now - self.clear_since >= 3.0:
                self.cfg["dock_control"]["refine_approach_pose"] = self.retreat_saved
                self.retreat, self.lane_since = None, None
                self.event("dock_retry_lane_clear")
                self.alert_pub.publish(String(data=json.dumps(dict(status="clear", amr=args.amr))))

    def tick(self):
        self._check_person_block()
        self._dock_retreat()
        if self.state != "DOCKED":
            self._dock_seen = None
        elif self._dock_seen is None:
            self._dock_seen = self.now_s()
        super().tick()

    def state_fields_extra(self):
        return dict(arm_busy=self.arm_busy, need_stow=self.need_stow, alert=self.alert, dock_retreat=self.retreat)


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
