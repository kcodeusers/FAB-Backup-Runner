"""표준 ROS 2 서비스로 작업·취소를 요청하고 토픽에서 피드백과 결과를 받습니다."""

from collections import deque
from dataclasses import asdict, fields
from inspect import isawaitable
import json
from math import isfinite
from time import monotonic, sleep
from types import SimpleNamespace
from uuid import UUID, uuid4

from action_msgs.msg import GoalStatus
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParametersAtomically
from rclpy.action import CancelResponse, GoalResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.task import Future
from std_msgs.msg import String


def status_topic(name):
    return f"{name}/_fab_job/status"


def service_name(name, operation):
    return f"{name}/_fab_job/{operation}"


def request_message(payload):
    value = ParameterValue(type=ParameterType.PARAMETER_STRING, string_value=json.dumps(payload, allow_nan=False))
    return SetParametersAtomically.Request(parameters=[Parameter(name="fab_job", value=value)])


def read_request(request):
    if len(request.parameters) != 1:
        raise ValueError("작업 서비스에는 한 개의 fab_job 요청이 필요합니다.")
    param = request.parameters[0]
    if param.name != "fab_job" or param.value.type != ParameterType.PARAMETER_STRING:
        raise ValueError("fab_job은 JSON 문자열이어야 합니다.")
    payload = json.loads(param.value.string_value)
    if not isinstance(payload, dict):
        raise ValueError("fab_job은 JSON 객체여야 합니다.")
    goal_id = payload["goal_id"]
    if not isinstance(goal_id, str) or UUID(hex=goal_id).hex != goal_id:
        raise ValueError("잘못된 작업 요청 ID입니다.")
    return goal_id, payload


def valid_field(value, kind):
    if kind == list[str]:
        return isinstance(value, list) and all(isinstance(item, str) for item in value)
    if kind is float:
        return type(value) in (int, float) and isfinite(value)
    return type(value) is kind


def decode(message_type, data):
    if not isinstance(data, dict):
        raise ValueError("작업 데이터는 JSON 객체여야 합니다.")
    definitions = {field.name: field.type for field in fields(message_type)}
    if data.keys() != definitions.keys() or any(not valid_field(value, definitions[key]) for key, value in data.items()):
        raise ValueError(f"{message_type.__qualname__} 필드 또는 타입이 일치하지 않습니다.")
    return message_type(**data)


class ClientJob:
    def __init__(self, client, goal_id, feedback_callback):
        self.client = client
        self.id = goal_id
        self.accepted = False
        self.feedback_callback = feedback_callback
        self.result = Future()

    def get_result_async(self):
        return self.result

    def cancel_goal_async(self):
        return self.client.cancel(self.id)


class JobClient:
    def __init__(self, node, job_type, name, *, callback_group=None):
        self.node = node
        self.job_type = job_type
        self.jobs = {}
        self.goal_client = node.create_client(SetParametersAtomically, service_name(name, "goal"), callback_group=callback_group)
        self.cancel_client = node.create_client(SetParametersAtomically, service_name(name, "cancel"), callback_group=callback_group)
        self.status = node.create_subscription(String, status_topic(name), self.receive, 50, callback_group=callback_group)

    def server_is_ready(self):
        return (self.goal_client.service_is_ready() and self.cancel_client.service_is_ready()
                and self.status.get_publisher_count() == 1)

    def wait_for_server(self, timeout_sec=None):
        deadline = monotonic() + timeout_sec if timeout_sec is not None else float("inf")
        while self.node.context.ok() and not self.server_is_ready():
            if monotonic() >= deadline:
                return False
            sleep(.02)
        return self.server_is_ready()

    def send_goal_async(self, goal, feedback_callback=None):
        if not self.server_is_ready():
            raise RuntimeError("FabFlow 작업 서버가 없거나 중복 연결되었습니다.")
        job = ClientJob(self, uuid4().hex, feedback_callback)
        request = request_message(dict(goal_id=job.id, goal=asdict(goal)))
        accepted = Future()
        self.jobs[job.id] = job
        try:
            pending = self.goal_client.call_async(request)
        except Exception:
            self.jobs.pop(job.id, None)
            raise
        pending.add_done_callback(lambda future: self.acceptance(future, job, accepted))
        return accepted

    def acceptance(self, future, job, accepted):
        try:
            job.accepted = future.result().result.successful
        except Exception as error:
            self.jobs.pop(job.id, None)
            accepted.set_exception(error)
            return
        if not job.accepted:
            self.jobs.pop(job.id, None)
        accepted.set_result(job)

    def cancel(self, goal_id):
        request = request_message(dict(goal_id=goal_id))
        result = Future()

        def done(future):
            try:
                accepted = future.result().result.successful
                result.set_result(SimpleNamespace(goals_canceling=[goal_id] if accepted else []))
            except Exception as error:
                result.set_exception(error)

        self.cancel_client.call_async(request).add_done_callback(done)
        return result

    def receive(self, message):
        try:
            event = json.loads(message.data)
            if not isinstance(event, dict) or not isinstance(event.get("goal_id"), str):
                return
            job = self.jobs.get(event["goal_id"])
            if job is None:
                return
            if event.get("kind") == "result":
                status = event["status"]
                if status not in (GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_ABORTED):
                    raise ValueError("잘못된 작업 종료 상태입니다.")
                value = decode(self.job_type.Result, event["data"])
                self.jobs.pop(job.id, None)
                job.result.set_result(SimpleNamespace(status=status, result=value))
            elif event.get("kind") == "feedback" and job.feedback_callback is not None:
                value = decode(self.job_type.Feedback, event["data"])
                job.feedback_callback(SimpleNamespace(feedback=value))
        except (KeyError, OverflowError, ValueError) as error:
            self.node.get_logger().warning(f"FabFlow 작업 메시지 처리 실패: {error}")


class ServerJob:
    def __init__(self, server, goal_id, request):
        self.server = server
        self.id = goal_id
        self.goal_id = SimpleNamespace(uuid=UUID(hex=goal_id).bytes)
        self.request = request
        self.status = GoalStatus.STATUS_EXECUTING
        self.is_cancel_requested = False

    def publish_feedback(self, feedback):
        self.server.publish(self.id, "feedback", feedback)

    def succeed(self):
        self.status = GoalStatus.STATUS_SUCCEEDED

    def canceled(self):
        self.status = GoalStatus.STATUS_CANCELED

    def abort(self):
        self.status = GoalStatus.STATUS_ABORTED


class JobServer:
    def __init__(self, node, job_type, name, execute_callback, *, goal_callback=None, cancel_callback=None):
        self.node = node
        self.job_type = job_type
        self.execute_callback = execute_callback
        self.goal_callback = goal_callback
        self.cancel_callback = cancel_callback
        self.jobs = {}
        self.finished_ids = deque(maxlen=256)
        self.topic = status_topic(name)
        if node.count_publishers(self.topic):
            raise ValueError(f"FabFlow 작업 서버가 이미 있습니다: {name}")
        self.status = node.create_publisher(String, self.topic, 50)
        # 검증과 예약은 직렬로 수행하고 실행은 기존 executor에 맡겨 취소가 계속 들어올 수 있게 합니다.
        self.requests = MutuallyExclusiveCallbackGroup()
        self.goal_service = node.create_service(SetParametersAtomically, service_name(name, "goal"), self.goal, callback_group=self.requests)
        self.cancel_service = node.create_service(SetParametersAtomically, service_name(name, "cancel"), self.cancel, callback_group=self.requests)

    def goal(self, request, response):
        try:
            goal_id, payload = read_request(request)
            job = decode(self.job_type.Goal, payload["goal"])
        except (KeyError, OverflowError, ValueError) as error:
            response.result.reason = str(error)
            return response
        executor = self.node.executor
        if (executor is None or self.node.count_publishers(self.topic) != 1
                or goal_id in self.jobs or goal_id in self.finished_ids):
            response.result.reason = "작업 서버 또는 요청 ID를 확인하세요."
            return response
        if self.goal_callback and self.goal_callback(job) != GoalResponse.ACCEPT:
            return response
        handle = ServerJob(self, goal_id, job)
        self.jobs[goal_id] = handle
        executor.create_task(self.execute, handle)
        response.result.successful = True
        return response

    def cancel(self, request, response):
        try:
            goal_id, _ = read_request(request)
        except (KeyError, ValueError) as error:
            response.result.reason = str(error)
            return response
        job = self.jobs.get(goal_id)
        if job is None or job.status != GoalStatus.STATUS_EXECUTING:
            return response
        if not job.is_cancel_requested:
            if self.cancel_callback is None or self.cancel_callback(job) != CancelResponse.ACCEPT:
                return response
            job.is_cancel_requested = True
        response.result.successful = True
        return response

    async def execute(self, job):
        try:
            result = self.execute_callback(job)
            if isawaitable(result):
                result = await result
            if job.status == GoalStatus.STATUS_EXECUTING:
                job.abort()
            self.publish(job.id, "result", result, status=job.status)
        except Exception as error:
            self.node.get_logger().error(f"FabFlow 작업 실행 실패: {error}")
            self.publish(job.id, "result", self.job_type.Result(), status=GoalStatus.STATUS_ABORTED)
        finally:
            # 같은 전송 요청을 다시 받아도 이미 실행한 물류 동작을 반복하지 않습니다.
            self.finished_ids.append(job.id)
            self.jobs.pop(job.id, None)

    def publish(self, goal_id, kind, data, **fields):
        self.status.publish(String(data=json.dumps(dict(goal_id=goal_id, kind=kind, data=asdict(data), **fields),
                                                 allow_nan=False)))
