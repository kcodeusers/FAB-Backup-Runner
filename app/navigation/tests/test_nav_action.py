"""실제 ROS 전송 + 가짜 Nav2 서버로 목표/결과/취소를 확인한다. 로봇은 움직이지 않는다."""
from pathlib import Path
import sys
import threading
import time
import unittest
import uuid

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
try:
    import rclpy
except ImportError:
    raise unittest.SkipTest("ROS Action 검증은 /opt/ros/jazzy/setup.bash를 source한 환경에서 실행하세요.")
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from nav_client import NamedNavigator
from stations import load_stations


class ActionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.try_shutdown()

    def setUp(self):
        self.mode = "succeed"
        self.request = None
        self.stop = threading.Event()
        self.action_name = "/test_named_" + uuid.uuid4().hex
        self.server_node = Node("fake_nav2")
        self.server = ActionServer(self.server_node, NavigateToPose, self.action_name, self.execute,
            goal_callback=lambda _: GoalResponse.REJECT if self.mode == "reject" else GoalResponse.ACCEPT,
            cancel_callback=lambda _: CancelResponse.ACCEPT, callback_group=ReentrantCallbackGroup())
        self.executor = MultiThreadedExecutor(num_threads=2)
        self.executor.add_node(self.server_node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()
        self.client = NamedNavigator(self.action_name)
        self.assertTrue(self.client.client.wait_for_server(timeout_sec=5))

    def tearDown(self):
        self.stop.set()
        self.client.destroy_node()
        self.executor.shutdown(timeout_sec=5)
        self.thread.join(timeout=5)
        self.server.destroy()
        self.server_node.destroy_node()

    def execute(self, handle):
        self.request = handle.request
        if self.mode == "wait_cancel":
            deadline = time.monotonic() + 5
            while not self.stop.is_set() and time.monotonic() < deadline:
                if handle.is_cancel_requested:
                    handle.canceled()
                    return NavigateToPose.Result()
                time.sleep(.01)
            handle.abort()
            return NavigateToPose.Result()
        handle.publish_feedback(NavigateToPose.Feedback(distance_remaining=1.5))
        result = NavigateToPose.Result()
        if self.mode == "abort":
            result.error_code = 200
            handle.abort()
        else:
            handle.succeed()
        return result

    def test_success_delivers_saved_position_and_heading(self):
        self.client.start(load_stations()["tool2"])
        self.assertTrue(self.client.wait(5))
        self.assertTrue(self.client.succeeded)
        pose = self.request.pose
        self.assertEqual(pose.header.frame_id, "map")
        self.assertAlmostEqual(pose.pose.position.x, -3.05)
        self.assertAlmostEqual(pose.pose.position.y, 13.225)
        self.assertAlmostEqual(pose.pose.orientation.z, 1)

    def test_rejected_goal_is_not_arrival(self):
        self.mode = "reject"
        self.client.start(load_stations()["s1"])
        self.assertTrue(self.client.wait(5))
        self.assertFalse(self.client.succeeded)

    def test_aborted_goal_is_not_arrival(self):
        self.mode = "abort"
        self.client.start(load_stations()["s1"])
        self.assertTrue(self.client.wait(5))
        self.assertFalse(self.client.succeeded)

    def test_cancel_requested_before_acceptance_is_forwarded(self):
        self.mode = "wait_cancel"
        self.client.start(load_stations()["s6"])
        self.client.cancel()
        self.assertTrue(self.client.wait(5))
        self.assertTrue(self.client.cancel_requested)
        self.assertFalse(self.client.succeeded)


if __name__ == "__main__":
    unittest.main()
