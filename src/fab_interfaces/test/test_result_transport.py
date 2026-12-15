"""FabFlow 작업 결과 조회와 신뢰 경계의 DDS 회귀 검사."""

import json
from time import monotonic, sleep
from threading import Event, Thread
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import rclpy
from action_msgs.msg import GoalStatus
from rclpy.action import GoalResponse
from rclpy.executors import MultiThreadedExecutor
from rclpy.task import Future
from std_msgs.msg import String

from fab_interfaces.action import DeviceJob
from fab_interfaces.transport import JobClient, JobServer, read_request, request_message


class ResultTransportTest(unittest.TestCase):
    def test_deep_json_cannot_escape_request_parser(self):
        request = request_message({})
        request.parameters[0].value.string_value = "[" * 2000 + "0" + "]" * 2000
        # Python 버전에 따라 JSON 파서 자체의 중첩 한도가 다릅니다.
        with patch("fab_interfaces.transport.json.loads", side_effect=RecursionError):
            with self.assertRaisesRegex(ValueError, "중첩"):
                read_request(request)

    def test_result_recovers_without_executing_again(self):
        rclpy.init()
        server_node = rclpy.create_node("fab_result_test_server")
        client_node = rclpy.create_node("fab_result_test_client")
        finish = Event()
        executions = []
        rejected = []

        def execute(handle):
            executions.append(handle.request.job_id)
            if not finish.wait(4):
                handle.abort()
                return DeviceJob.Result()
            handle.succeed()
            return DeviceJob.Result(completed=True)

        def filter_goal(goal):
            if goal.job_id == "held":
                rejected.append(goal.job_id)
                return GoalResponse.REJECT
            return GoalResponse.ACCEPT

        server = JobServer(server_node, DeviceJob, "/fab_result_test/run_job", execute)
        server.register_goal_callback(filter_goal)
        client = JobClient(client_node, DeviceJob, "/fab_result_test/run_job")
        executor = MultiThreadedExecutor(num_threads=4)
        executor.add_node(server_node)
        executor.add_node(client_node)
        thread = Thread(target=executor.spin)
        thread.start()

        def resolve(future, timeout=6):
            deadline = monotonic() + timeout
            while not future.done() and monotonic() < deadline:
                sleep(.01)
            self.assertTrue(future.done())
            return future.result()

        send_query = client.result_client.call_async
        queries = []

        def drop_first_query(request):
            queries.append(request)
            if len(queries) == 1:
                return Future()  # 응답 유실을 재현하되 모사 로봇 동작은 한 번만 실행합니다.
            return send_query(request)

        try:
            self.assertTrue(client.wait_for_server(timeout_sec=6))
            self.assertFalse(resolve(client.send_goal_async(DeviceJob.Goal(job_id="held"))).accepted)
            self.assertEqual(rejected, ["held"])
            with patch.object(client.result_client, "call_async", side_effect=drop_first_query):
                job = resolve(client.send_goal_async(DeviceJob.Goal(job_id="actual")))
                self.assertTrue(job.accepted)
                # 토픽의 종료 메시지, 서명 없는 서비스 응답, 과도하게 깊은 JSON을 모두 무시합니다.
                final = dict(goal_id=job.id, status=GoalStatus.STATUS_SUCCEEDED, data={"completed": True})
                client.receive(String(data=json.dumps(dict(final, kind="result"))))
                with patch("fab_interfaces.transport.json.loads", side_effect=RecursionError):
                    client.receive(String(data="[" * 2000 + "0" + "]" * 2000))
                forged = Future()
                forged.set_result(SimpleNamespace(result=SimpleNamespace(
                    successful=True, reason=json.dumps(dict(final, signature="00" * 32)))))
                client.read_result(job, forged)
                self.assertFalse(job.get_result_async().done())
                finish.set()
                result = resolve(job.get_result_async())
                self.assertTrue(result.result.completed)
                self.assertEqual(result.status, GoalStatus.STATUS_SUCCEEDED)
                self.assertGreaterEqual(len(queries), 2)
                self.assertEqual(executions, ["actual"])
        finally:
            finish.set()
            executor.shutdown(timeout_sec=6)
            thread.join(timeout=6)
            client_node.destroy_node()
            server_node.destroy_node()
            rclpy.try_shutdown()


if __name__ == "__main__":
    unittest.main()
