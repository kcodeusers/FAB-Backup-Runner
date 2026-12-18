"""표준 ROS 2 서비스로 작업·취소·종료 결과를 처리하고 진행률을 토픽으로 보냅니다."""

from collections import OrderedDict
from dataclasses import asdict, fields
from hmac import compare_digest, digest
from inspect import isawaitable
import json
from math import isfinite
from secrets import token_bytes
from time import monotonic, sleep
from types import SimpleNamespace
from uuid import UUID, uuid4

from action_msgs.msg import GoalStatus
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParametersAtomically
from rclpy.action import CancelResponse, GoalResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.clock import Clock, ClockType
from rclpy.task import Future
from std_msgs.msg import String

RESULT_POLL_SECONDS = .25
RESULT_REQUEST_TIMEOUT = 2.0
RESULT_HISTORY_SIZE = 256


def status_topic(name):
    return f"{name}/_fab_job/status"


def service_name(name, operation):
    return f"{name}/_fab_job/{operation}"


def request_message(payload):
    value = ParameterValue(type=ParameterType.PARAMETER_STRING, string_value=json.dumps(payload, allow_nan=False))
    return SetParametersAtomically.Request(parameters=[Parameter(name="fab_job", value=value)])


def read_json(data):
    try:
        return json.loads(data)
    except RecursionError as error:
        raise ValueError("JSON 중첩 한도를 넘었습니다.") from error


def result_signature(key, record):
    data = json.dumps(record, sort_keys=True, separators=(",", ":"), allow_nan=False).encode()
    return digest(key, data, "sha256")


def read_request(request):
    if len(request.parameters) != 1:
        raise ValueError("작업 서비스에는 한 개의 fab_job 요청이 필요합니다.")
    param = request.parameters[0]
    if param.name != "fab_job" or param.value.type != ParameterType.PARAMETER_STRING:
        raise ValueError("fab_job은 JSON 문자열이어야 합니다.")
    payload = read_json(param.value.string_value)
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
        self.result_key = None
        self.result_request = None
        self.requested_at = 0.0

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
        self.result_client = node.create_client(SetParametersAtomically, service_name(name, "result"), callback_group=callback_group)
        self.status = node.create_subscription(String, status_topic(name), self.receive, 50, callback_group=callback_group)
        # 시뮬레이션 시계가 멈춰도 종료 결과는 계속 조회합니다.
        self.result_timer = node.create_timer(RESULT_POLL_SECONDS, self.poll_results, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def server_is_ready(self):
        return (self.goal_client.service_is_ready() and self.cancel_client.service_is_ready()
                and self.result_client.service_is_ready() and self.status.get_publisher_count() == 1)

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
            reply = future.result().result
            if reply.successful:
                key = bytes.fromhex(reply.reason)
                if len(key) != 32:
                    raise ValueError("작업 수락 응답에 올바른 결과 확인 키가 없습니다.")
                job.result_key = key
                job.accepted = True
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

    def poll_results(self):
        now = monotonic()
        for job in tuple(self.jobs.values()):
            if job.result_key is None:
                continue
            pending = job.result_request
            if pending is not None:
                if pending.done():
                    job.result_request = None
                    self.read_result(job, pending)
                elif now - job.requested_at >= RESULT_REQUEST_TIMEOUT:
                    self.result_client.remove_pending_request(pending)
                    job.result_request = None
                continue
            if self.result_client.service_is_ready():
                try:
                    job.result_request = self.result_client.call_async(request_message(dict(goal_id=job.id)))
                    job.requested_at = now
                except RuntimeError as error:
                    self.node.get_logger().warning(f"FabFlow 결과 조회 재시도: {error}")

    def read_result(self, job, future):
        try:
            reply = future.result().result
            if not reply.successful:
                return  # 서버가 아직 실행 중이면 같은 ID의 결과만 다시 조회합니다.
            record = read_json(reply.reason)
            if not isinstance(record, dict) or record.get("goal_id") != job.id:
                raise ValueError("다른 작업의 종료 결과입니다.")
            signature = bytes.fromhex(record.pop("signature"))
            if not compare_digest(signature, result_signature(job.result_key, record)):
                raise ValueError("이 작업을 수락한 서버의 결과 서명이 아닙니다.")
            status = record["status"]
            if status not in (GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_ABORTED):
                raise ValueError("잘못된 작업 종료 상태입니다.")
            value = decode(self.job_type.Result, record["data"])
        except (KeyError, TypeError, RuntimeError, OverflowError, ValueError) as error:
            self.node.get_logger().warning(f"FabFlow 종료 결과 확인 실패: {error}")
            return
        self.jobs.pop(job.id, None)
        job.result.set_result(SimpleNamespace(status=status, result=value))

    def receive(self, message):
        try:
            event = read_json(message.data)
            if not isinstance(event, dict) or not isinstance(event.get("goal_id"), str):
                return
            job = self.jobs.get(event["goal_id"])
            # 상태 토픽은 화면의 진행 정보에만 사용합니다. 재고를 확정하는 결과는 별도로 조회합니다.
            if job is not None and event.get("kind") == "feedback" and job.feedback_callback is not None:
                value = decode(self.job_type.Feedback, event["data"])
                job.feedback_callback(SimpleNamespace(feedback=value))
            elif job is not None and event.get("kind") == "done":
                # 종료 알림: 주기를 기다리지 않고 바로 결과를 조회합니다 (결과 확정은 여전히 서명된 조회 결과로만).
                self.poll_results()
        except (KeyError, OverflowError, ValueError) as error:
            self.node.get_logger().warning(f"FabFlow 작업 메시지 처리 실패: {error}")


class ServerJob:
    def __init__(self, server, goal_id, request):
        self.server = server
        self.id = goal_id
        self.goal_id = SimpleNamespace(uuid=UUID(hex=goal_id).bytes)
        self.request = request
        self.status = GoalStatus.STATUS_EXECUTING
        self.result_key = token_bytes(32)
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
        self.results = OrderedDict()
        self.topic = status_topic(name)
        if node.count_publishers(self.topic):
            raise ValueError(f"FabFlow 작업 서버가 이미 있습니다: {name}")
        self.status = node.create_publisher(String, self.topic, 50)
        # 검증과 예약은 직렬로 수행하고 실행은 기존 executor에 맡겨 취소가 계속 들어올 수 있게 합니다.
        self.requests = MutuallyExclusiveCallbackGroup()
        self.goal_service = node.create_service(SetParametersAtomically, service_name(name, "goal"), self.goal, callback_group=self.requests)
        self.cancel_service = node.create_service(SetParametersAtomically, service_name(name, "cancel"), self.cancel, callback_group=self.requests)
        self.result_service = node.create_service(SetParametersAtomically, service_name(name, "result"), self.result, callback_group=self.requests)

    def register_goal_callback(self, goal_callback):
        self.goal_callback = goal_callback

    def goal(self, request, response):
        try:
            goal_id, payload = read_request(request)
            job = decode(self.job_type.Goal, payload["goal"])
        except (KeyError, OverflowError, ValueError) as error:
            response.result.reason = str(error)
            return response
        executor = self.node.executor
        if (executor is None or self.node.count_publishers(self.topic) != 1
                or goal_id in self.jobs or goal_id in self.results):
            response.result.reason = "작업 서버 또는 요청 ID를 확인하세요."
            return response
        if self.goal_callback and self.goal_callback(job) != GoalResponse.ACCEPT:
            return response
        handle = ServerJob(self, goal_id, job)
        self.jobs[goal_id] = handle
        executor.create_task(self.execute, handle)
        response.result.successful = True
        response.result.reason = handle.result_key.hex()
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

    def result(self, request, response):
        try:
            goal_id, _ = read_request(request)
        except (KeyError, ValueError) as error:
            response.result.reason = str(error)
            return response
        record = self.results.get(goal_id)
        if record is not None:
            response.result.successful = True
            response.result.reason = record
        return response

    async def execute(self, job):
        try:
            result = self.execute_callback(job)
            if isawaitable(result):
                result = await result
            if job.status == GoalStatus.STATUS_EXECUTING:
                job.abort()
            self.store_result(job, result)
            self.publish(job.id, "done", result)
        except Exception as error:
            self.node.get_logger().error(f"FabFlow 작업 실행 실패: {error}")
            job.abort()
            self.store_result(job, self.job_type.Result())
        finally:
            self.jobs.pop(job.id, None)

    def store_result(self, job, result):
        # 결과 조회 요청이 유실돼도 물류 동작을 다시 실행하지 않고 이 기록을 반환합니다.
        record = dict(goal_id=job.id, status=job.status, data=asdict(result))
        signature = result_signature(job.result_key, record).hex()
        self.results[job.id] = json.dumps(dict(record, signature=signature), allow_nan=False)
        if len(self.results) > RESULT_HISTORY_SIZE:
            self.results.popitem(last=False)

    def publish(self, goal_id, kind, data):
        self.status.publish(String(data=json.dumps(dict(goal_id=goal_id, kind=kind, data=asdict(data)),
                                                 allow_nan=False)))
