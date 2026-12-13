"""HTTP 작업 조회와 ROS 2 Action 실행 사이의 브리지."""
import json
import os
from time import monotonic
from urllib.error import URLError
from urllib.request import Request, urlopen

import rclpy
from fab_interfaces.action import DeviceJob, LoadPods
from action_msgs.msg import GoalStatus
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Empty, String

DEVICES = ("amr_1",)


# 장치별 ROS Action 목표, 피드백, 결과를 추적합니다. 서버 작업 ID와 현재 ROS 목표를 장치 단위로 대응시킵니다.
class Execution:
    def __init__(self, client, load_client):
        self.client = client
        self.load_client = load_client
        self.loading = False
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
            "online": self.client.server_is_ready() and self.load_client.server_is_ready(), "job_id": self.job_id,
            "progress": self.progress, "finished": self.finished,
            "load_result": self.load_result, "load_feedback": self.load_feedback,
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
        loading = job.get("phase") == "loading"
        client = self.load_client if loading else self.client
        if job["enabled"] and client.server_is_ready():
            self.job_id = job["job_id"]
            self.progress = job["progress"]
            self.finished = False
            self.active = True
            self.loading = loading
            self.load_feedback = self.load_result = None
            # 이동 목적지는 시뮬레이션 박스 이름이 아닌 Nav2와 공유하는 정차 지점 키입니다.
            if loading:
                goal = LoadPods.Goal(job_id=self.job_id, station=job["station"], pods=[job["pod"]],
                                     rack_slots=[])
            else:
                goal = DeviceJob.Goal(job_id=self.job_id, pod=job["pod"], source=job["source"],
                                      destination=job["station"], seconds=job["seconds"])
            client.send_goal_async(goal, feedback_callback=self.feedback).add_done_callback(self.accepted)

    def hold(self):
        # 목표 수락 이후에만 취소할 수 있습니다. 취소 처리 중에는 중복 요청을 보내지 않습니다.
        if self.handle is not None and not self.canceling:
            self.canceling = True
            self.handle.cancel_goal_async()

    def accepted(self, future):
        handle = future.result()
        # 서버가 목표를 수락해야 결과를 기다립니다. 거절된 경우 다음 폴링에서 재시도할 수 있도록 실행 상태를 해제합니다.
        if handle.accepted:
            self.handle = handle
            handle.get_result_async().add_done_callback(self.result)
        else:
            self.active = False

    def feedback(self, message):
        feedback = message.feedback
        if self.loading:
            self.load_feedback = {
                "loaded": feedback.loaded, "current_pod": feedback.current_pod, "phase": feedback.phase,
            }
        else:
            self.progress = feedback.progress

    # 완료 여부는 Action 결과에서만 결정합니다. 취소가 끝나면 같은 배정으로 새 목표를 보낼 수 있습니다.
    def result(self, future):
        response = future.result()
        result = response.result
        if self.loading:
            self.load_result = {field: list(getattr(result, field)) for field in
                                ("loaded_pods", "loaded_slots", "failed_pods", "reasons")}
            self.load_result.update(loaded=result.loaded, success=result.success)
            # 손에 든 Pod를 랙에 올린 뒤 취소했다면 적재 결과를 보존합니다. 빈 취소만 같은 단계로 재개합니다.
            self.finished = response.status != GoalStatus.STATUS_CANCELED or bool(
                result.loaded or result.failed_pods)
        else:
            self.finished = result.completed
        if self.finished:
            self.progress = 1.0
        self.handle = None
        self.canceling = False
        self.active = False


class Bridge(Node):
    def __init__(self):
        super().__init__("http_bridge", namespace="/fabflow")
        self.url = os.environ.get("FAB_URL", "http://127.0.0.1:8000")
        self.devices = {
            name: Execution(ActionClient(self, DeviceJob, f"{name}/run_job"),
                            ActionClient(self, LoadPods, f"{name}/load"))
            for name in DEVICES
        }
        self.isaac_seen = float("-inf")
        self.last_response = float("-inf")
        self.failed = False
        self.create_subscription(Empty, "isaac/heartbeat", self.isaac_heartbeat, 10)
        self.snapshot = self.create_publisher(String, "state", 10)
        # HTTP 폴링 주기는 0.5초입니다. 응답 대기 제한은 이 주기보다 짧게 두어 ROS 콜백이 오래 밀리는 것을 줄입니다.
        self.create_timer(0.5, self.poll)

    def isaac_heartbeat(self, _message):
        self.isaac_seen = monotonic()

    def poll(self):
        payload = {
            "devices": {name: device.report() for name, device in self.devices.items()},
            "isaac_online": monotonic() - self.isaac_seen < 2,
        }
        # 최근 장치 보고를 먼저 전송하고 같은 HTTP 응답에서 장치별 다음 작업과 실행 허가를 받습니다.
        request = Request(self.url + "/api/device-bridge/task-exchange", json.dumps(payload).encode(),
                          {"Content-Type": "application/json"}, method="POST")
        try:
            with urlopen(request, timeout=0.35) as response:
                state = json.load(response)
        except (URLError, TimeoutError, OSError, ValueError) as error:
            if not self.failed:
                self.get_logger().warning(f"백엔드 응답 없음: {error}")
                self.failed = True
            # 일시적인 HTTP 오류에서는 마지막 허가를 유지합니다. 응답이 2초 이상 끊기면 모사 장치 목표에 취소를 요청합니다.
            if monotonic() - self.last_response >= 2:
                for device in self.devices.values():
                    device.hold()
            return
        self.failed = False
        self.last_response = monotonic()
        for name, device in self.devices.items():
            device.update(state["devices"][name])
        # 웹 백엔드의 관제 상태를 ROS 토픽으로도 내보내 선택형 Isaac 장면에서 같은 작업을 표시합니다.
        self.snapshot.publish(String(data=json.dumps(state)))


def main():
    rclpy.init()
    node = Bridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
