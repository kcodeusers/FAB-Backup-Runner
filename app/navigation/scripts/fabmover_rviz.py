"""Isaac의 센서·오도메트리를 ROS 2에 발행하고 Nav2 속도 명령을 받는다."""

import math
from time import monotonic

import numpy as np
import rclpy
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Point, TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import Image, LaserScan
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
from visualization_msgs.msg import Marker


def transform(parent, child, translation, quaternion, stamp):
    """TF의 좌표와 쿼터니언을 메시지에 옮긴다. ROS 순서는 x, y, z, w이다."""
    message = TransformStamped()
    message.header.frame_id = parent
    message.header.stamp = stamp
    message.child_frame_id = child
    t, r = message.transform.translation, message.transform.rotation
    t.x, t.y, t.z = map(float, translation)
    r.x, r.y, r.z, r.w = map(float, quaternion)
    return message


class RvizPublisher:
    """시뮬레이션의 TF·센서 데이터를 Nav2에 전달한다."""

    def __init__(self, namespace, lidars, cameras):
        rclpy.init()
        self.node = rclpy.create_node("fabmover_sim_navigation")
        self.dynamic_tf = TransformBroadcaster(self.node)
        self.static_tf = StaticTransformBroadcaster(self.node)
        self.clock = self.node.create_publisher(Clock, "/clock", qos_profile_sensor_data)
        self.odom = self.node.create_publisher(Odometry, "/odom", 10)
        self.publishers = {}
        self.fov_publisher = self.node.create_publisher(Marker, f"/{namespace}/lidar_fov", 10)
        self.next_fov_stamp = {}
        self.command = (0.0, 0.0)
        self.last_command_at = -math.inf
        self.subscription = self.node.create_subscription(Twist, f"/{namespace}/cmd_vel", self.receive_command, 10)

        # 실습용 위치는 USD 월드 좌표를 그대로 사용한다.
        # map과 odom 원점이 일치하고, odom → base_link는 Isaac의 실제 차체 포즈를 사용한다.
        frames = [transform("map", "odom", (0, 0, 0), (0, 0, 0, 1), Time())]
        for _, setting in lidars:
            self.publishers[(namespace, setting["id"])] = self.node.create_publisher(
                LaserScan, f"/{namespace}/{setting['id']}/scan", qos_profile_sensor_data)
            matrix = np.asarray(setting["base_T_sensor"])
            frames.append(transform(
                "base_link", f"{namespace}/{setting['frame']}", matrix[:3, 3],
                Rotation.from_matrix(matrix[:3, :3]).as_quat(), Time()))
        for device, kind, _, setting in cameras:
            self.publishers[(namespace, device, kind)] = self.node.create_publisher(
                Image, f"/{namespace}/{device}/{kind}/image_raw", 5)
            matrix = np.asarray(setting["base_T_optical"])
            frames.append(transform(
                "base_link", f"{namespace}/{setting['frame']}", matrix[:3, 3],
                Rotation.from_matrix(matrix[:3, :3]).as_quat(), Time()))
        self.static_tf.sendTransform(frames)

    def poll(self):
        rclpy.spin_once(self.node, timeout_sec=0.0)

    def receive_command(self, command):
        self.command = (command.linear.x, command.angular.z)
        self.last_command_at = monotonic()

    def get_command(self, limits):
        """Nav2 발행이 끊기면 마지막 속도를 유지하지 않고 정지한다."""
        if monotonic() - self.last_command_at > limits["command_timeout_s"]:
            return 0.0, 0.0
        v, w = self.command
        if not math.isfinite(v) or not math.isfinite(w):
            return 0.0, 0.0
        v_limit, w_limit = limits["linear_m_s"], limits["angular_rad_s"]
        return float(np.clip(v, -v_limit, v_limit)), float(np.clip(w, -w_limit, w_limit))

    def publish_clock(self, now):
        seconds, nanos = divmod(round(now * 1_000_000_000), 1_000_000_000)
        stamp = Time(sec=seconds, nanosec=nanos)
        self.clock.publish(Clock(clock=stamp))
        return stamp

    def publish_pose(self, stamp, position, orientation, linear, angular):
        # TF와 Odometry에서는 같은 차체 포즈를 전달한다. 속도만 휠 각속도에서 계산한다.
        w, x, y, z = orientation
        pose = transform("odom", "base_link", position, (x, y, z, w), stamp)
        self.dynamic_tf.sendTransform(pose)
        message = Odometry()
        message.header = pose.header
        message.child_frame_id = pose.child_frame_id
        message.pose.pose.position.x, message.pose.pose.position.y, message.pose.pose.position.z = map(float, position)
        message.pose.pose.orientation = pose.transform.rotation
        message.twist.twist.linear.x = linear
        message.twist.twist.angular.z = angular
        self.odom.publish(message)

    def publish_scan(self, namespace, setting, ranges, limits, stamp):
        scan = LaserScan()
        scan.header.frame_id = f"{namespace}/{setting['frame']}"
        scan.header.stamp = stamp
        scan.angle_min, scan.angle_max = map(float, limits)
        scan.angle_increment = float((limits[1] - limits[0]) / (len(ranges) - 1))
        authored = setting["native_authored_values"]
        scan.range_min, scan.range_max = authored["nearRangeM"], authored["farRangeM"]
        scan.scan_time = 1.0 / authored["scanRateBaseHz"]
        scan.ranges = ranges.tolist()
        self.publishers[(namespace, setting["id"])].publish(scan)
        self.publish_fov(scan.header.frame_id, setting["id"], limits, stamp)

    def publish_fov(self, frame, sensor_id, limits, stamp):
        """수신된 스캔의 각도 범위를 RViz에 3 m 부채꼴 윤곽으로 표시한다."""
        # 시야 외곽선은 각도만 나타낸다. 장애물 반사점과 자유 공간은 따로 해석한다.
        time_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        if time_ns < self.next_fov_stamp.get(sensor_id, 0):
            return
        self.next_fov_stamp[sensor_id] = time_ns + 200_000_000

        marker = Marker()
        marker.header.frame_id = frame
        marker.header.stamp = stamp
        marker.ns = sensor_id
        marker.type = Marker.LINE_STRIP
        marker.action = Marker.ADD
        marker.frame_locked = True
        marker.pose.orientation.w = 1.0
        marker.scale.x = 0.035
        color = (0.10, 0.85, 1.0) if sensor_id == "lidar_front" else (1.0, 0.60, 0.12)
        marker.color.r, marker.color.g, marker.color.b = color
        marker.color.a = 0.85
        marker.lifetime.nanosec = 700_000_000
        marker.points.append(Point())
        for angle in np.linspace(limits[0], limits[1], 65):
            marker.points.append(Point(x=3.0 * math.cos(angle), y=3.0 * math.sin(angle)))
        marker.points.append(Point())
        self.fov_publisher.publish(marker)

    def publish_image(self, namespace, device, kind, setting, data, stamp):
        image = Image()
        image.header.frame_id = f"{namespace}/{setting['frame']}"
        image.header.stamp = stamp
        if kind == "depth":
            pixels = np.ascontiguousarray(data, dtype="<f4")
            image.encoding = "32FC1"
        else:
            pixels = np.ascontiguousarray(data[:, :, :3], dtype=np.uint8)
            image.encoding = "rgb8"
        image.height, image.width = pixels.shape[:2]
        image.step = pixels.strides[0]
        image.data = pixels.tobytes()
        self.publishers[(namespace, device, kind)].publish(image)

    def close(self):
        self.node.destroy_node()
        rclpy.try_shutdown()
