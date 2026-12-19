"""HTTP 작업 조회와 ROS 2 Action 실행 사이의 브리지."""
from concurrent.futures import ThreadPoolExecutor
from http.client import HTTPException
import json
import math
import os
from time import monotonic
from urllib.request import Request, urlopen
from uuid import uuid4

import rclpy
from fab_interfaces.action import DeviceJob, LoadPods
from action_msgs.msg import GoalStatus
from fab_interfaces.transport import JobClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Empty, String

from amr_ids import bridge_amr, configured_amrs

DEVICES = configured_amrs()
CONTROL_RESPONSE_TIMEOUT_S = 0.75
CONTROL_LEASE_S = 2.0


# 장치별 ROS Action 목표, 피드백, 결과를 추적합니다. 서버 작업 ID와 현재 ROS 목표를 장치 단위로 대응시킵니다.
class Execution:
    def __init__(self, client, load_client, logger=None, unload_client=None, unload_type=None):
        self.logger = logger
        self.last_error = None
        self.generation = 0
        self.cancel_requested = False
        self.client = client
        self.load_client = load_client
        self.loading = False
        self.unloading = False
        self.unload_client = unload_client
        self.unload_type = unload_type
        self.unload_result = None
        self.load_result = None
        self.load_feedback = None
        self.job_id = ""
        self.progress = 0.0
        self.finished = False
        self.active = False
        self.handle = None
        self.canceling = False

    # 액션 서버 준비 여부와 마지막 작업 결과를 묶어 HTTP 요청으로 되돌려 보냅니다.
    def report(self):
        return {
            "online": self.last_error is None and self.client.server_is_ready() and self.load_client.server_is_ready(), "job_id": self.job_id,
            "progress": self.progress, "finished": self.finished,
            "load_result": self.load_result, "load_feedback": self.load_feedback,
            "unload_ready": self.unload_client is not None and self.unload_client.server_is_ready(),
            "unload_result": self.unload_result,
        }

    def update(self, job):
        # 진행 중인 목표가 있으면 중복 실행을 막습니다. 서버가 보류했거나 배정이 달라지면 기존 목표 취소를 요청합니다.
        if self.active:
            keep_running = job["enabled"] and self.job_id == job["job_id"]
            if not keep_running:
                self.hold()
            return
        # 완료가 서버에 반영되기 전 같은 작업이 다시 내려와도 다시 실행하지 않습니다.
        if self.job_id == job["job_id"] and self.finished:
            return
        if self.last_error is not None:
            return  # 결과 불명 상태에서 중복 목표를 보내지 않습니다.
        loading = job.get("phase") == "loading"
        unloading = job.get("phase") == "unloading"
        client = self.unload_client if unloading else self.load_client if loading else self.client
        if job["enabled"] and client is not None and client.server_is_ready():
            self.job_id = job["job_id"]
            self.progress = job["progress"]
            self.finished = False
            self.generation += 1
            generation = self.generation
            self.active = True
            self.cancel_requested = False
            self.canceling = False
            self.loading = loading
            self.unloading = unloading
            self.load_feedback = self.load_result = self.unload_result = None
            try:
                # 모사 모드는 기존 목표 형식을 유지합니다. 팀 지도 모드는 관제가 확인한 물리 칸을 전달합니다.
                if loading:
                    fields = job.get("load_goal") or {
                        "station": job["station"], "pods": [job["pod"]], "rack_slots": [],
                    }
                    goal = LoadPods.Goal(job_id=self.job_id, **fields)
                elif unloading:
                    goal = self.unload_type.Goal(job_id=self.job_id, **job["unload_goal"])
                else:
                    goal = DeviceJob.Goal(job_id=self.job_id, pod=job["pod"], source=job["source"],
                                          destination=job["station"], seconds=job["seconds"])
                client.send_goal_async(goal, feedback_callback=lambda msg: self.feedback(msg, generation)).add_done_callback(lambda f: self.accepted(f, generation))
            except Exception as error:
                self.execution_error("send_goal", error)

    def execution_error(self, operation, error):
        # 목표가 원격에서 실행 중일 수 있으므로 완료·비점유·재시도를 추정하지 않습니다.
        self.last_error = f"{operation}: {error}"
        if self.logger:
            self.logger.error(self.last_error)
        self.hold()

    def hold(self):
        self.cancel_requested = True
        if self.handle is not None and not self.canceling:
            self.canceling = True
            try:
                generation = self.generation
                self.handle.cancel_goal_async().add_done_callback(lambda f: self.cancel_response(f, generation))
            except Exception as error:
                self.canceling = False
                self.last_error = f"cancel_goal: {error}"

    def cancel_response(self, future, generation=None):
        if generation is not None and generation != self.generation: return
        try:
            # 응답은 물리 정차나 Action 종료가 아닙니다. 최종 결과를 계속 기다립니다.
            if not future.result().goals_canceling:
                self.canceling = False
        except Exception as error:
            self.canceling = False
            self.last_error = f"cancel_response: {error}"

    def accepted(self, future, generation=None):
        if generation is not None and generation != self.generation: return
        try:
            handle = future.result()
            if handle.accepted:
                self.handle = handle
                handle.get_result_async().add_done_callback(lambda f: self.result(f, generation))
                if self.cancel_requested:
                    self.hold()
            else:
                self.active = False
                self.cancel_requested = False
        except Exception as error:
            self.execution_error("goal_response", error)

    def feedback(self, message, generation=None):
        if generation is not None and generation != self.generation: return
        feedback = message.feedback
        if self.loading:
            self.load_feedback = {
                "loaded": feedback.loaded, "current_pod": feedback.current_pod, "phase": feedback.phase,
            }
        elif self.unloading:
            self.load_feedback = {"loaded": feedback.unloaded, "current_pod": "", "phase": feedback.phase}
        else:
            if math.isfinite(feedback.progress) and 0 <= feedback.progress <= 1:
                self.progress = feedback.progress

    # 완료 여부는 Action 결과에서만 결정합니다. 취소가 끝나면 같은 배정으로 새 목표를 보낼 수 있습니다.
    def result(self, future, generation=None):
        if generation is not None and generation != self.generation: return
        try:
            response = future.result()
        except Exception as error:
            self.execution_error("action_result", error)
            return
        result = response.result
        if self.loading:
            self.load_result = {field: list(getattr(result, field)) for field in
                                ("loaded_pods", "loaded_slots", "failed_pods", "reasons")}
            self.load_result.update(loaded=result.loaded, success=result.success)
            # 손에 든 Pod를 랙에 올린 뒤 취소했다면 적재 결과를 보존합니다. 빈 취소만 같은 단계로 재개합니다.
            self.finished = response.status != GoalStatus.STATUS_CANCELED or bool(
                result.loaded or result.failed_pods)
        elif self.unloading:
            # 취소도 실제 놓은 칸이 있을 수 있습니다. 관제가 결과를 판정하도록 그대로 보고합니다.
            self.unload_result = dict(success=result.success and response.status == GoalStatus.STATUS_SUCCEEDED,
                                      unloaded_slots=list(result.unloaded_slots), ports=list(result.ports),
                                      reasons=list(result.reasons), stowed=result.stowed)
            self.finished = True
        else:
            self.finished = response.status == GoalStatus.STATUS_SUCCEEDED and result.completed
        if self.finished:
            self.progress = 1.0
        self.handle = None
        self.canceling = False
        self.cancel_requested = False
        self.active = False


class Bridge(Node):
    def __init__(self):
        fleet = os.getenv("FAB_FLEET") == "1"
        amr = bridge_amr(DEVICES, fleet)
        super().__init__(f"http_bridge_{amr}" if fleet else "http_bridge", namespace="/fabflow")
        self.url = os.environ.get("FAB_URL", "http://127.0.0.1:8000")
        self.bridge_id = uuid4().hex
        self.publish_state = os.getenv("FAB_PUBLISH_STATE", "1") == "1"
        unload_type = None
        self.headers = {"Content-Type": "application/json"}
        if os.getenv("FAB_TEAM_ROUTE") or fleet:
            token = os.getenv("FAB_BRIDGE_TOKEN")
            if token:
                self.headers["Authorization"] = f"Bearer {token}"
            # 모사 운전은 이전 ROS 인터페이스 빌드로도 실행할 수 있습니다.
            from fab_interfaces.action import UnloadPods
            unload_type = UnloadPods
        self.devices = {
            amr: Execution(JobClient(self, DeviceJob, f"{amr}/run_job"),
                           JobClient(self, LoadPods, f"{amr}/load"), self.get_logger(),
                           JobClient(self, unload_type, f"{amr}/unload") if unload_type else None, unload_type)
        }
        self.isaac_seen = float("-inf")
        self.scene_id, self.scene_seen = None, float("-inf")
        self.last_response = float("-inf")
        self.retry_hold_at = float("-inf")
        self.failed = False
        self.http = ThreadPoolExecutor(max_workers=1, thread_name_prefix="fabflow-http")
        self.pending_poll = None
        self.create_subscription(Empty, "isaac/heartbeat", self.isaac_heartbeat, 10)
        if fleet:
            self.create_subscription(String, "isaac/scene_id", self.isaac_scene, 10)
        # 배차용 주행 정보 (Isaac PC 의 주행 노드가 계산): 로봇 위치 · 정차별 예상 시간 · 정차 간 시간
        self.nav, self.nav_seen, self.legs, self.polls = {}, {}, None, 0
        for name in self.devices:
            self.create_subscription(String, f"{name}/nav_eta", lambda m, name=name: self.nav_eta(name, m), 5)
        self.create_subscription(String, "nav_legs", self.nav_legs, 2)
        self.snapshot = self.create_publisher(String, "state", 10) if self.publish_state else None
        # 네트워크 대기 중에도 ROS 콜백과 실행 허가 만료 검사를 처리합니다.
        self.create_timer(0.5, self.poll)
        self.create_timer(0.05, self.service_poll)

    def nav_eta(self, name, message):
        try:
            self.nav[name], self.nav_seen[name] = json.loads(message.data), monotonic()
        except ValueError:
            pass

    def nav_legs(self, message):
        try:
            self.legs = json.loads(message.data)
        except ValueError:
            pass

    def isaac_heartbeat(self, _message):
        self.isaac_seen = monotonic()

    def isaac_scene(self, message):
        self.scene_id, self.scene_seen = message.data, monotonic()

    def poll(self):
        if self.pending_poll is not None:
            return
        payload = {
            "bridge_id": self.bridge_id,
            "devices": {name: device.report() for name, device in self.devices.items()},
            "isaac_online": monotonic() - self.isaac_seen < 2,
        }
        if monotonic() - self.scene_seen < 2:
            payload["scene_id"] = self.scene_id
        self.polls += 1
        for name, report in payload["devices"].items():
            if monotonic() - self.nav_seen.get(name, float("-inf")) < 6:
                report["nav"] = dict(self.nav[name])
                if self.legs and self.polls % 30 == 1:      # 정차 간 시간은 고정이라 15초에 한 번만
                    report["nav"]["legs"] = self.legs
        # 최근 장치 보고를 먼저 전송하고 같은 HTTP 응답에서 장치별 다음 작업과 실행 허가를 받습니다.
        request = Request(self.url + "/api/device-bridge/task-exchange", json.dumps(payload).encode(),
                          self.headers, method="POST")
        self.pending_poll = (monotonic(), self.http.submit(self.request_state, request))

    @staticmethod
    def request_state(request):
        with urlopen(request, timeout=CONTROL_RESPONSE_TIMEOUT_S) as response:
            return json.load(response)

    def service_poll(self):
        now = monotonic()
        if now - self.last_response >= CONTROL_LEASE_S and now >= self.retry_hold_at:
            self.retry_hold_at = now + 0.5
            for device in self.devices.values():
                device.hold()
        if self.pending_poll is None or not self.pending_poll[1].done():
            return
        started, future = self.pending_poll
        self.pending_poll = None
        try:
            if now - started >= CONTROL_LEASE_S:
                raise TimeoutError("만료된 관제 응답")
            state = future.result()
        except (OSError, HTTPException, ValueError) as error:
            if not self.failed:
                self.get_logger().warning(f"백엔드 응답 없음: {error}")
                self.failed = True
            return
        self.failed = False
        self.last_response = now
        for name, device in self.devices.items():
            device.update(state["devices"][name])
        # 웹 백엔드의 관제 상태를 ROS 토픽으로도 내보내 선택형 Isaac 장면에서 같은 작업을 표시합니다.
        if self.snapshot is not None:
            self.snapshot.publish(String(data=json.dumps(state)))


def main():
    rclpy.init()
    node = Bridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.http.shutdown(wait=False, cancel_futures=True)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
