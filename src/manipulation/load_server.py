"""AMR 팔 Action 서버: 적재 /fabflow/{amr}/load (LoadPods) + 하역 /fabflow/{amr}/unload (UnloadPods).

관제가 적재를 지시하면 Pod 마다 팔 실행기에 '한 개 싣기' 를 시키고, 실은 개수 · 실패 이유를 결과로 돌려준다.
하역도 같다: 랙 칸마다 '한 개 내리기' 를 시키고, 내린 랙 칸 · 포트 · 실패 이유 · 주행 자세 복귀 여부를 돌려준다.
팔이 하나라 두 Action 은 한 노드에서 한 번에 하나만 받는다 (랙에 무엇이 실렸는지도 같이 기억).

팔 실행기는 Isaac Sim 안에서 돈다. Isaac 5.1 Python(3.11)에서는 fab_interfaces 같은 사용자 타입을
불러오기 어려워서, 실행기와는 std_msgs/String(JSON) 토픽 두 개로만 주고받는다.
  명령  /fabflow/{amr}/arm/cmd     {"id", "op": "load_one", "station", "pod", "slot"}
                                   {"id", "op": "unload_one", "station", "rack", "port"}   rack · port 가 "" 이면 팔 실행기가 고름
                                   {"id", "op": "stow"}                                     팔을 주행 자세로
  상태  /fabflow/{amr}/arm/status  {"id", "phase", "done", "ok", "slot", "reason"}  (하역은 "rack": "RACK_S4", "port" 도 옴)

--mock 이면 실행기 없이 정해진 시간 뒤 성공으로 답한다 (관제 · bridge 흐름 시험용).
"""
import argparse
import json
from threading import Event, Lock
from time import monotonic, sleep

import rclpy
from fab_interfaces.action import LoadPods

try:
    from fab_interfaces.action import UnloadPods
except ImportError:            # 인터페이스 빌드가 UnloadPods 추가(2026-12-14) 전이면 적재만 제공
    UnloadPods = None
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String

# 장비 포트 · 스토커에서 집으면 위층(S3 · S4)만 확인됨. 아래층은 뒤에 둔다
RACK_ORDER = ("S4", "S3", "S1", "S2")      # 모사에서만 씀. 실제 칸은 팔 실행기가 고름
POD_TIMEOUT_S = 3600.0     # Pod 하나 전체 상한. CPU 전력 제한(25 W)으로 Isaac 이 4배 느릴 때 1310 s 걸려 실제 성공을 실패로 보고 (2026-12-14). 멈춤은 아래 60 s 무응답으로 잡음
SILENT_TIMEOUT_S = 60.0    # 팔 실행기는 작업 중 5 s 마다 상태를 보냄 -> 이만큼 아무 메시지도 없으면 응답 없음


class ArmLink:
    """팔 실행기와 JSON 토픽으로 주고받기. 한 번에 명령 하나."""

    def __init__(self, node, amr, group):
        self.pub = node.create_publisher(String, f"{amr}/arm/cmd", 10)
        node.create_subscription(String, f"{amr}/arm/status", self.on_status, 10, callback_group=group)
        self.lock = Lock()
        self.want = ""
        self.last = {}
        self.done = Event()
        self.heard = 0.0

    def on_status(self, msg):
        try:
            s = json.loads(msg.data)
        except ValueError:
            return
        with self.lock:
            if s.get("id") != self.want:
                return
            self.last = s
            self.heard = monotonic()
        if s.get("done"):
            self.done.set()

    def run(self, cmd, on_phase, stop):
        """명령 하나를 보내고 끝날 때까지 기다린다 -> (ok, slot, reason)."""
        with self.lock:
            self.want, self.last = cmd["id"], {}
        self.done.clear()
        self.pub.publish(String(data=json.dumps(cmd, ensure_ascii=False)))
        t0, phase = monotonic(), ""
        self.heard = t0
        while not self.done.wait(0.1):
            if stop.is_set():
                return False, "", "서버 종료"
            now = monotonic()
            if now - t0 > POD_TIMEOUT_S or now - self.heard > SILENT_TIMEOUT_S:
                # 시간 초과면 팔이 나중에 실어도 여기선 실패로 보고됨 -> 랙 상태가 어긋날 수 있어 이유에 남김
                return False, "", (f"팔 응답 없음 ({now - self.heard:.0f} s 동안 메시지 없음)" if now - self.heard > SILENT_TIMEOUT_S
                                   else f"팔 시간 초과 ({POD_TIMEOUT_S:.0f} s, 랙 상태 확인 필요)")
            with self.lock:
                p = self.last.get("phase", "")
            if p and p != phase:
                phase = p
                on_phase(p)
        s = self.last
        return bool(s.get("ok")), s.get("slot", cmd.get("slot", "")), s.get("reason", "")


class MockArm:
    """실행기 없이 단계마다 시간만 흘려 성공으로 답한다. 칸을 안 정했으면 RACK_ORDER 의 빈 칸"""

    def __init__(self, seconds, rack):
        self.seconds, self.rack = seconds, rack

    def run(self, cmd, on_phase, stop):
        self.last = {}
        if cmd.get("op") == "stow":
            return True, "", ""
        if cmd.get("op") == "unload_one":
            rack = cmd.get("rack") or next((s for s in ("S4", "S3", "S2", "S1") if s in self.rack), "")
            if rack not in self.rack:
                return False, "", f"랙 칸 {rack or '?'} 에 Pod 없음"
            for phase in ("꺼내기", "내리기"):
                on_phase(phase)
                if stop.wait(self.seconds / 2):
                    return False, "", "서버 종료"
            self.last = dict(rack=f"RACK_{rack}", port=cmd.get("port") or "PORT")
            return True, "", ""
        slot = cmd["slot"] or next((s for s in RACK_ORDER if s not in self.rack), "")
        if not slot:
            return False, "", "랙 빈 칸 없음"
        for phase in ("관찰", "집기", "싣기"):
            on_phase(phase)
            if stop.wait(self.seconds / 3):
                return False, "", "서버 종료"
        return True, slot, ""


class LoadServer(Node):
    def __init__(self, amr, mock_s):
        super().__init__(f"{amr}_load_server", namespace="/fabflow")
        self.stop = Event()
        self.lock = Lock()
        self.busy = False
        group = ReentrantCallbackGroup()
        self.rack = {}                      # 칸 -> Pod. 내려놓기가 아직 없어서 이 노드가 실은 것만 기억
        self.arm = MockArm(mock_s, self.rack) if mock_s > 0 else ArmLink(self, amr, group)
        ActionServer(self, LoadPods, f"{amr}/load", self.execute,
                     goal_callback=self.accept, cancel_callback=lambda _: CancelResponse.ACCEPT,
                     callback_group=group)
        if UnloadPods is not None:
            ActionServer(self, UnloadPods, f"{amr}/unload", self.execute_unload,
                         goal_callback=self.accept_unload, cancel_callback=lambda _: CancelResponse.ACCEPT,
                         callback_group=group)
        self.get_logger().info(f"적재 서버 준비: /fabflow/{amr}/load ({'모사' if mock_s > 0 else 'Isaac 실행기'})")
        self.get_logger().info(f"하역 서버 준비: /fabflow/{amr}/unload" if UnloadPods is not None
                               else "하역 서버 없음: fab_interfaces 에 UnloadPods 가 없음 (colcon build 다시)")

    def accept(self, goal):
        with self.lock:
            if self.busy or not goal.job_id or not goal.pods:
                return GoalResponse.REJECT
            if goal.rack_slots and len(goal.rack_slots) != len(goal.pods):
                return GoalResponse.REJECT
            self.busy = True
            return GoalResponse.ACCEPT

    def pick_slot(self, asked, i):
        """관제가 칸을 정했으면 그 칸 (이미 찼으면 None), 아니면 '' = 팔 실행기가 고름
        (집는 곳마다 넣을 수 있는 칸이 달라서: 장비 포트 · 스토커는 위층 S4 · S3, 선반은 S1 부터)"""
        if asked:
            return asked[i] if asked[i] not in self.rack else None
        return ""

    def execute(self, goal):
        try:
            return self._execute(goal)
        finally:
            with self.lock:
                self.busy = False

    def _execute(self, goal):
        job = goal.request
        res = LoadPods.Result()
        fb = LoadPods.Feedback()
        for i, pod in enumerate(job.pods):
            # 취소(라인 보류)는 Pod 사이에서만 받는다. 손에 Pod 를 든 채로는 멈추지 않는다
            if goal.is_cancel_requested:
                res.failed_pods += list(job.pods[i:])
                res.reasons += ["취소됨"] * (len(job.pods) - i)
                stowed = self._stow(job.job_id)
                goal.canceled()
                return self._finish(res, stowed)
            slot = self.pick_slot(list(job.rack_slots), i)
            if slot is None:
                res.failed_pods.append(pod)
                res.reasons.append("랙 빈 칸 없음")
                continue
            fb.current_pod = pod

            def on_phase(p):
                fb.phase = p
                goal.publish_feedback(fb)

            cmd = {"id": f"{job.job_id}:{i}", "op": "load_one", "station": job.station,
                   "pod": pod, "slot": slot}
            ok, slot, why = self.arm.run(cmd, on_phase, self.stop)
            if ok:
                self.rack[slot] = pod
                res.loaded_pods.append(pod)
                res.loaded_slots.append(slot)
                fb.loaded = len(res.loaded_pods)
                goal.publish_feedback(fb)
            else:
                res.failed_pods.append(pod)
                res.reasons.append(why or "실패")
            self.get_logger().info(f"{job.job_id} {pod} -> {slot if ok else '실패'} {why}")
        stowed = self._stow(job.job_id)
        goal.succeed()                       # 일부 실패도 '작업은 끝남'. 성공 여부는 결과의 success 로
        return self._finish(res, stowed)

    def _stow(self, job_id):
        """다 실은(내린) 뒤 팔을 주행 자세로 접음 (팔을 편 채 차체가 움직이지 않게) -> 접혔는지"""
        ok, _, why = self.arm.run({"id": f"{job_id}:stow", "op": "stow", "station": "", "pod": "", "slot": ""},
                                  lambda p: None, self.stop)
        if not ok:
            self.get_logger().warning(f"{job_id} 주행 자세 접기 실패: {why}")
        return ok

    # ---------- 하역 (UnloadPods) ----------
    def accept_unload(self, goal):
        """랙 칸 · 포트는 같은 인덱스끼리 한 쌍. 한쪽을 비우면(또는 "" 이면) 팔 실행기가 고름: 랙은 위 칸부터, 포트는 빈 곳"""
        with self.lock:
            if self.busy or not goal.job_id or not (goal.rack_slots or goal.ports):
                return GoalResponse.REJECT
            if goal.rack_slots and goal.ports and len(goal.rack_slots) != len(goal.ports):
                return GoalResponse.REJECT
            self.busy = True
            return GoalResponse.ACCEPT

    def execute_unload(self, goal):
        try:
            return self._execute_unload(goal)
        finally:
            with self.lock:
                self.busy = False

    def _execute_unload(self, goal):
        job = goal.request
        res = UnloadPods.Result()
        fb = UnloadPods.Feedback()
        racks, ports = list(job.rack_slots), list(job.ports)
        n = max(len(racks), len(ports))
        racks += [""] * (n - len(racks))
        ports += [""] * (n - len(ports))

        def on_phase(p):
            fb.phase = p
            goal.publish_feedback(fb)

        canceled = False
        for i, (rack, port) in enumerate(zip(racks, ports)):
            what = f"{rack or '랙 자동'} -> {port or '포트 자동'}"
            # 취소는 Pod 사이에서만 받는다. 손에 Pod 를 든 채로는 멈추지 않는다
            if goal.is_cancel_requested:
                res.reasons += [f"{r or '랙 자동'} -> {p or '포트 자동'}: 취소됨" for r, p in zip(racks[i:], ports[i:])]
                canceled = True
                break
            cmd = {"id": f"{job.job_id}:u{i}", "op": "unload_one", "station": job.station,
                   "rack": rack.replace("RACK_", ""), "port": port}
            ok, _, why = self.arm.run(cmd, on_phase, self.stop)
            last = dict(self.arm.last)
            if ok:
                done_rack = str(last.get("rack") or rack).replace("RACK_", "")
                self.rack.pop(done_rack, None)
                res.unloaded_slots.append(done_rack)
                res.ports.append(str(last.get("port") or port))
                fb.unloaded = len(res.unloaded_slots)
                goal.publish_feedback(fb)
            else:
                res.reasons.append(f"{what}: {why or '실패'}")
            self.get_logger().info(f"{job.job_id} 하역 {what}: {'내림 ' + res.ports[-1] if ok else '실패 ' + why}")
            if not ok and not rack:
                # 랙 칸을 안 정했으면 다음 명령도 같은 Pod 를 고름 -> 나머지는 건너뜀
                res.reasons += [f"{r or '랙 자동'} -> {p or '포트 자동'}: 앞 Pod 실패로 건너뜀" for r, p in zip(racks[i + 1:], ports[i + 1:])]
                break
        res.stowed = bool(self._stow(job.job_id))
        res.success = not res.reasons and len(res.unloaded_slots) == n
        if canceled:
            goal.canceled()
        else:
            goal.succeed()                   # 일부 실패도 '작업은 끝남'. 성공 여부는 결과의 success 로
        return res

    @staticmethod
    def _finish(res, stowed):
        res.loaded = len(res.loaded_pods)
        if not stowed:
            res.reasons.append("주행 자세 복귀 미확인")
        res.success = stowed and not res.failed_pods
        return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--amr", default="amr_1")
    ap.add_argument("--mock", type=float, default=0.0, help="Pod 한 개 모사 시간 s (0 이면 Isaac 실행기 사용)")
    args, _ = ap.parse_known_args()
    rclpy.init()
    node = LoadServer(args.amr, args.mock)
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.stop.set()
        sleep(0.2)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
