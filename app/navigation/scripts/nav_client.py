"""기물 접근 위치를 Nav2 NavigateToPose Action으로 전달한다."""
import time

import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node


class NamedNavigator(Node):
    def __init__(self, action_name="/navigate_to_pose"):
        super().__init__("fabflow_named_navigation")
        self.client = ActionClient(self, NavigateToPose, action_name)
        self.goal_handle = None
        self.done = False
        self.succeeded = False
        self.cancel_requested = False
        self.last_feedback = 0.0
        self.target = None

    def start(self, station):
        self.target = station
        self.done = self.succeeded = self.cancel_requested = False
        self.goal_handle = None
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = station.frame_id
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = station.x
        goal.pose.pose.position.y = station.y
        orientation = station.as_dict()["orientation"]
        for key, value in orientation.items():
            setattr(goal.pose.pose.orientation, key, value)
        self.get_logger().info(
            f"{station.name} 앞 이동 요청: x={station.x:.3f}, y={station.y:.3f}, "
            f"yaw={station.yaw:.3f} rad ({station.frame_id})")
        self.client.send_goal_async(goal, feedback_callback=self.feedback).add_done_callback(self.accepted)

    def accepted(self, future):
        try:
            self.goal_handle = future.result()
            if not self.goal_handle.accepted:
                self.get_logger().error("Nav2가 이동 목표를 거절했습니다.")
                self.done = True
                return
            self.goal_handle.get_result_async().add_done_callback(self.result)
            if self.cancel_requested:
                self.goal_handle.cancel_goal_async()
        except Exception as error:
            self.get_logger().error(f"이동 목표 전달 실패: {error}")
            self.done = True

    def feedback(self, message):
        if time.monotonic() - self.last_feedback >= 2.0:
            self.get_logger().info(f"{self.target.name}까지 남은 경로: {message.feedback.distance_remaining:.2f}m")
            self.last_feedback = time.monotonic()

    def result(self, future):
        try:
            response = future.result()
            code = getattr(response.result, "error_code", 0)
            self.succeeded = response.status == GoalStatus.STATUS_SUCCEEDED and code == 0
            if self.succeeded:
                self.get_logger().info(f"{self.target.name} 앞 도착 완료")
            elif response.status == GoalStatus.STATUS_CANCELED:
                self.get_logger().warning("이동이 취소되었습니다.")
            else:
                detail = getattr(response.result, "error_msg", "")
                self.get_logger().error(
                    f"이동 실패: status={response.status}, error_code={code} {detail}. "
                    "기물 앞 0.8m 목표가 기존 Nav2 안전 반경 1.4m 안에 있어 경로가 거절될 수 있습니다.")
        except Exception as error:
            self.get_logger().error(f"이동 결과 수신 실패: {error}")
        finally:
            self.done = True

    def cancel(self):
        self.cancel_requested = True
        if self.goal_handle is not None and self.goal_handle.accepted and not self.done:
            self.goal_handle.cancel_goal_async()

    def wait(self, timeout):
        deadline = time.monotonic() + timeout
        while rclpy.ok() and not self.done and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
        return self.done
