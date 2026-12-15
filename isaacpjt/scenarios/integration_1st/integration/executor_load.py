"""팀 주행 실행기(src/navigation/tests/nav_profile/executor.py)를 상속: ARM_HOLD 의 가짜 팔(정해진 시간 대기)만
LoadPods Action(/fabflow/amr_1/load) 호출로 바꿈. Nav2 접근 · 도킹 · 이탈 · 다음 목적지 · 안전 검사는 팀 코드 그대로.

정차 설정(smoke.json stations[k])에 "arm": {"op": "load", "station": 실행기 정차 이름, "pods": [...]} 가 있으면 적재,
없으면 팔 없이 바로 출발 허가 (예: 장비 도착만 확인)
    python3 executor_load.py --run-dir RUN --profile PROFILE     (tools/run_integrated_trial.py 가 띄움)
"""
import argparse
import json
import sys
import time
from pathlib import Path

ap = argparse.ArgumentParser()
ap.add_argument("--run-dir", type=Path, required=True)
ap.add_argument("--profile", type=Path, required=True)
args = ap.parse_args()
sys.path.insert(0, str(args.profile))

import rclpy  # noqa: E402
from geometry_msgs.msg import Twist  # noqa: E402
from fab_interfaces.transport import JobClient  # noqa: E402
from std_msgs.msg import Bool, String  # noqa: E402

import executor as E  # noqa: E402  (팀 파일을 run 폴더에 복사한 것)
from fab_interfaces.action import LoadPods  # noqa: E402
try:
    from fab_interfaces.action import UnloadPods
except ImportError:                    # 인터페이스 빌드가 UnloadPods 추가(2026-12-14) 전
    UnloadPods = None


class LoadExecutor(E.Executor):
    def __init__(self, out):
        super().__init__(out)
        self.load = JobClient(self, LoadPods, "/fabflow/amr_1/load")
        self._arm_for = None
        self._pending_arm_result=None
        self.loads = []
        self._phase = ""
        # 하역: 팀 UnloadPods Action (2026-12-14 추가). 인터페이스가 옛 빌드라 없으면 예전처럼 팔 실행기 JSON 토픽으로 바로
        self.unload_ac = JobClient(self, UnloadPods, "/fabflow/amr_1/unload") if UnloadPods else None
        self.arm_pub = self.create_publisher(String, "/fabflow/amr_1/arm/cmd", 10)
        self.create_subscription(String, "/fabflow/amr_1/arm/status", self.arm_status, 10)
        self.unload = None

    def tick(self):
        self.finish_pending_arm_result()
        if self.state == "ARM_HOLD" and self.arm_started != self._arm_for:
            self._arm_for = self.arm_started
            st = self.cfg["stations"][self.leg]
            arm = st.get("arm") or {}
            if arm.get("op") == "unload" and self.unload_ac is not None:
                if not self.unload_ac.server_is_ready():
                    self.fail("unload_server_not_ready")
                else:
                    n = int(arm.get("count", 1))
                    g = UnloadPods.Goal(job_id=f"{self.out.parent.name}_leg{self.leg}", station=arm["station"],
                                        rack_slots=list(arm.get("rack_slots", []))[:n], ports=list(arm.get("ports", []))[:n])
                    self.event("arm_unload_requested")
                    try:
                        future = self.unload_ac.send_goal_async(g, feedback_callback=self.unload_fb)
                    except (RuntimeError, ValueError) as error:
                        self.fail(f"unload_goal_send_failed: {error}")
                    else:
                        future.add_done_callback(self.unload_accepted)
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
                    g = LoadPods.Goal(job_id=f"{self.out.parent.name}_leg{self.leg}", station=arm["station"],
                                      pods=list(arm["pods"]), rack_slots=list(arm.get("rack_slots", [])))
                    self.event("arm_load_requested")
                    try:
                        future = self.load.send_goal_async(g, feedback_callback=self.load_fb)
                    except (RuntimeError, ValueError) as error:
                        self.fail(f"load_goal_send_failed: {error}")
                    else:
                        future.add_done_callback(self.load_accepted)
            else:
                self.arm_done(dict(op="none"))
        super().tick()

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
        try:
            h = f.result()
        except Exception as error:
            self.fail(f"unload_goal_response_failed: {error}")
            return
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
        try:
            h = f.result()
        except Exception as error:
            self.fail(f"load_goal_response_failed: {error}")
            return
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
    try:
        while rclpy.ok() and not node.finished and time.monotonic() - node.wall_start < node.cfg.get("wall_watchdog_s", 230):
            rclpy.spin_once(node, timeout_sec=0.1)
            if node.pose is not None and time.monotonic() - node.pose_wall > 1:
                node.fail("wall_watchdog_no_odom")
                node.tick()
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
