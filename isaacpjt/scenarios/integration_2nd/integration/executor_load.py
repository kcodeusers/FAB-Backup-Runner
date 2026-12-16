"""팀 주행 실행기(src/navigation/tests/nav_profile/executor.py)를 상속: ARM_HOLD 의 가짜 팔(정해진 시간 대기)만
LoadPods Action(/fabflow/amr_1/load) 호출로 바꿈. Nav2 접근 · 도킹 · 이탈 · 다음 목적지 · 안전 검사는 팀 코드 그대로.

정차 설정(smoke.json stations[k])에 "arm": {"op": "load", "station": 실행기 정차 이름, "pods": [...]} 가 있으면 적재,
없으면 팔 없이 바로 출발 허가 (예: 장비 도착만 확인)
    python3 executor_load.py --run-dir RUN --profile PROFILE     (tools/run_integrated_trial.py 가 띄움)
"""
import argparse
import json
import math
import os
import sys
import time
from pathlib import Path

ap = argparse.ArgumentParser()
ap.add_argument("--run-dir", type=Path, required=True)
ap.add_argument("--profile", type=Path, required=True)
ap.add_argument("--amr", default="amr_1", help="팔 쪽 로봇 이름 (/fabflow/<amr>/load ...). 2대일 때 로봇마다 다르게")
args = ap.parse_args()
sys.path.insert(0, str(args.profile))

import rclpy  # noqa: E402
from geometry_msgs.msg import Twist  # noqa: E402
from rclpy.action import ActionClient  # noqa: E402
try:                                   # 팀 #45 (2026-12-15): Action 대신 ROS 2 서비스 + 토픽(fab_interfaces.transport). 같은 호출 방식이라 클래스만 바꿈
    from fab_interfaces.transport import JobClient as ActionClient  # noqa: E402,F811
    JOB_TRANSPORT = True
except ImportError:                    # 옛 인터페이스 빌드
    JOB_TRANSPORT = False
from std_msgs.msg import Bool, String  # noqa: E402

import executor as E  # noqa: E402  (팀 파일을 run 폴더에 복사한 것)
from fab_interfaces.action import LoadPods  # noqa: E402
try:
    from fab_interfaces.action import UnloadPods
except ImportError:                    # 인터페이스 빌드가 UnloadPods 추가(2026-12-14) 전
    UnloadPods = None


ODOM_STALL = max(1.0, float(os.environ.get("FAB_ODOM_STALL", "5")))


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


class LoadExecutor(E.Executor):
    def __init__(self, out):
        super().__init__(out)
        self.cmd_pub = FineCmd(self.cmd_pub, self)
        if os.environ.get("FAB_CMD_RESEND", "1") != "0":
            from rclpy.clock import Clock, ClockType
            self.create_timer(0.05, self.cmd_pub.resend, clock=Clock(clock_type=ClockType.STEADY_TIME))    # 실제 시간 타이머 (노드 시계는 시뮬 시간)
        self.load = ActionClient(self, LoadPods, f"/fabflow/{args.amr}/load")
        self._arm_for = None
        self._pending_arm_result=None
        self.loads = []
        self._phase = ""
        # 하역: 팀 UnloadPods Action (2026-12-14 추가). 인터페이스가 옛 빌드라 없으면 예전처럼 팔 실행기 JSON 토픽으로 바로
        self.unload_ac = ActionClient(self, UnloadPods, f"/fabflow/{args.amr}/unload") if UnloadPods else None
        self.arm_pub = self.create_publisher(String, f"/fabflow/{args.amr}/arm/cmd", 10)
        self.create_subscription(String, f"/fabflow/{args.amr}/arm/status", self.arm_status, 10)
        self.unload = None

    def runtime_permit(self, key, now):
        """팀 판정은 0 <= now - stamp 인데, /clock 은 ns 로 잘린 값이고 상태 stamp 는 자르지 않은 실수라서
        같은 발행분을 읽으면 now - stamp = -6e-10 s 로 '미래 값' 판정 -> work_permit_lost (cmd_1214_233616, 팔 동작 6 s 만에 실패).
        1 ms 여유만 둠 (오래된 값 기준 max_pose_age_s 는 그대로)"""
        if not getattr(self, "holonomic", False):
            return True
        st = self.drive_status
        return bool(st and st.get(key) is True and -1e-3 <= now - st["stamp"] <= self.cfg["max_pose_age_s"])

    def tick(self):
        self.finish_pending_arm_result()
        if self.state == "ARM_HOLD" and self.arm_started != self._arm_for:
            self._arm_for = self.arm_started
            st = self.cfg["stations"][self.leg]
            self._then_started = False
            self.start_arm(st.get("arm") or {})
        super().tick()

    def start_arm(self, arm):
        """정차 한 곳의 팔 작업 하나 시작. arm["then"] 이 있으면 끝난 뒤 같은 자리에서 이어서 (예: LP1 에 놓고 LP0 에서 집기, 2026-12-15)"""
        tag = "_b" if getattr(self, "_then_started", False) else ""
        if arm.get("op") == "unload" and self.unload_ac is not None:
            if not self.unload_ac.server_is_ready():
                self.fail("unload_server_not_ready")
            else:
                n = int(arm.get("count", 1))
                g = UnloadPods.Goal(job_id=f"{self.out.parent.name}_leg{self.leg}{tag}", station=arm["station"],
                                    rack_slots=list(arm.get("rack_slots", []))[:n], ports=list(arm.get("ports", []))[:n])
                self.event("arm_unload_requested")
                try:
                    fut = self.unload_ac.send_goal_async(g, feedback_callback=self.unload_fb)
                except (RuntimeError, ValueError) as e:      # 팀 #45 와 같은 처리: 보내기 실패는 바로 FAULT
                    self.fail(f"unload_goal_send_failed: {e}")
                else:
                    fut.add_done_callback(self.unload_accepted)
        elif arm.get("op") == "unload":
            n = int(arm.get("count", 1))
            ports = list(arm.get("ports", []))
            cmds = [dict(op="unload_one", station=arm["station"], port=ports[i] if i < len(ports) else "") for i in range(n)]
            cmds.append(dict(op="stow", station=""))
            self.unload = dict(cmds=cmds, i=-1, want="", results=[], station=arm["station"])
            self.event("arm_unload_requested")
            self.unload_next()
        elif arm.get("op") == "load":
            if not self.load.server_is_ready():
                self.fail("load_server_not_ready")
            else:
                g = LoadPods.Goal(job_id=f"{self.out.parent.name}_leg{self.leg}{tag}", station=arm["station"],
                                  pods=list(arm["pods"]), rack_slots=list(arm.get("rack_slots", [])))
                self.event("arm_load_requested")
                try:
                    fut = self.load.send_goal_async(g, feedback_callback=self.load_fb)
                except (RuntimeError, ValueError) as e:      # 팀 #45 와 같은 처리: 보내기 실패는 바로 FAULT
                    self.fail(f"load_goal_send_failed: {e}")
                else:
                    fut.add_done_callback(self.load_accepted)
        else:
            self.arm_done(dict(op="none"))

    def unload_next(self):
        u = self.unload
        u["i"] += 1
        if u["i"] >= len(u["cmds"]):
            ok = [r for r in u["results"] if r.get("op") == "unload_one" and r.get("ok")]
            self.unload = None
            self.arm_done(dict(op="unload", unloaded=len(ok), success=len(ok) == len(u["cmds"]) - 1,
                               unloaded_pods=[r.get("unload") for r in ok], ports=[r.get("port") for r in ok],
                               reasons=[r.get("reason", "") for r in u["results"] if not r.get("ok")]))
            return
        c = dict(u["cmds"][u["i"]], id=f"{self.out.parent.name}_leg{self.leg}_u{u['i']}")
        u["want"] = c["id"]
        self.arm_pub.publish(String(data=json.dumps(c, ensure_ascii=False)))

    def arm_status(self, msg):
        u = self.unload
        if u is None:
            return
        try:
            s = json.loads(msg.data)
        except ValueError:
            return
        if s.get("id") != u["want"] or not s.get("done"):
            return
        op = u["cmds"][u["i"]]["op"]
        u["results"].append(dict(s, op=op))
        self.event(f"arm_{op}_{'ok' if s.get('ok') else 'fail'}")
        if op == "unload_one" and not s.get("ok"):          # 하나 실패하면 나머지는 건너뛰고 접기
            u["i"] = len(u["cmds"]) - 2
        self.unload_next()

    def unload_accepted(self, f):
        h = f.result()
        if not h.accepted:
            self.fail("unload_goal_rejected")
            return
        h.get_result_async().add_done_callback(self.unload_result)

    def unload_fb(self, m):
        k = f"u:{m.feedback.phase}:{m.feedback.unloaded}"
        if k != self._phase:
            self._phase = k
            self.event(f"arm_{m.feedback.phase}_unloaded{m.feedback.unloaded}")

    def unload_result(self, f):
        r = f.result().result
        self.arm_done(dict(op="unload", via="UnloadPods", unloaded=len(r.unloaded_slots), success=r.success, unloaded_slots=list(r.unloaded_slots),
                           ports=list(r.ports), reasons=list(r.reasons), stowed=r.stowed))

    def load_accepted(self, f):
        h = f.result()
        if not h.accepted:
            self.fail("load_goal_rejected")
            return
        h.get_result_async().add_done_callback(self.load_result)

    def load_fb(self, m):
        k = f"{m.feedback.current_pod}:{m.feedback.phase}:{m.feedback.loaded}"
        if k != self._phase:
            self._phase = k
            self.event(f"arm_{m.feedback.phase}_{m.feedback.current_pod}_loaded{m.feedback.loaded}")

    def load_result(self, f):
        r = f.result().result
        self.arm_done(dict(op="load", loaded=r.loaded, success=r.success, loaded_pods=list(r.loaded_pods),
                           loaded_slots=list(r.loaded_slots), failed_pods=list(r.failed_pods), reasons=list(r.reasons)))

    def arm_done(self, info):
        if self.state!='ARM_HOLD':return
        nxt = (self.cfg["stations"][self.leg].get("arm") or {}).get("then")
        if nxt and not getattr(self, "_then_started", False) and info.get("success") is True and info.get("stowed") is not False:
            self._then_started = True                       # 첫 작업 성공 -> 기록하고 같은 정차에서 다음 작업
            self.loads.append(dict(leg=self.leg, station=self.cfg["stations"][self.leg]["station_id"], **info))
            (self.out / "arm_results.json").write_text(json.dumps(self.loads, ensure_ascii=False, indent=2))
            self.event("arm_first_done_next_" + str(nxt.get("op")))
            return self.start_arm(nxt)
        if self.holonomic:
            if info.get('op')!='none' and (info.get('success') is not True or info.get('stowed') is False):
                self.fail('external_arm_work_or_stow_failed');return
            self._pending_arm_result=info
            self.finish_pending_arm_result()
        else:self.record_arm_done(info)

    def finish_pending_arm_result(self):
        info=getattr(self,'_pending_arm_result',None)
        if info is None or self.state!='ARM_HOLD':return
        status=self.drive_status or {}
        completed=info.get('op')=='none' or (status.get('work_cycle_active') is False and status.get('work_phase')=='cycle_complete')
        if completed and self.runtime_permit('arm_work_permit',self.now_s()):
            self._pending_arm_result=None;self.record_arm_done(info)

    def record_arm_done(self,info):
        self.loads.append(dict(leg=self.leg, station=self.cfg["stations"][self.leg]["station_id"], **info))
        (self.out / "arm_results.json").write_text(json.dumps(self.loads, ensure_ascii=False, indent=2))
        self.arm_reply = dict(done=True, travel_posture=True, load_valid=True)
        self.event("arm_finished")
        self.state = "WAIT_DEPARTURE"
        self.departure_time = self.now_s() + 0.5


def main():
    rclpy.init()
    node = LoadExecutor(args.run_dir)
    stall = 0.0
    try:
        while rclpy.ok() and not node.finished and time.monotonic() - node.wall_start < node.cfg.get("wall_watchdog_s", 230):
            rclpy.spin_once(node, timeout_sec=0.1)
            # 팀은 odom 이 실제 시간 1 s 끊기면 바로 FAULT. 로봇 · 카메라가 늘면 Isaac 이 가끔 1 s 넘게 멈춤 (FBR-final_1215: 12-14 두 대 동시 FAULT)
            # -> 1 s 부터는 정지 명령만 내고, FAB_ODOM_STALL(기본 5 s) 을 넘어야 FAULT. 가장 길었던 끊김은 로그에 남김. 팀 동작 그대로는 FAB_ODOM_STALL=1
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
        node.get_logger().info(f"cmd_resent={node.cmd_pub.resent}")
        if not node.finished:
            node.fail("wall_watchdog_timeout")
            node.tick()
        for _ in range(10):
            node.cmd_pub.publish(Twist())
            node.done_pub.publish(Bool(data=True))
            rclpy.spin_once(node, timeout_sec=0.02)
    finally:
        node.log.close()
        node.destroy_node()
        rclpy.shutdown()
    return 0 if node.state == "COMPLETE" else 1


if __name__ == "__main__":
    raise SystemExit(main())
