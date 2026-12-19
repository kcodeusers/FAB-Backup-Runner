"""Read live AMR odometry, joint states and Isaac Pod poses from ROS 2."""
from functools import partial
import json
import math
import re
import threading
import time


TOPIC = re.compile(r"/amr_0*([1-9]\d*)/(odom|joint_states)")
POD_TOPIC = "/fabflow/pods/poses"
POD_FRAME_TIMEOUT = 2.0
WORKER_TOPIC = "/fabflow/workers/poses"
PARKED_TOPIC = "/fabflow/parked/poses"
PARKED_FRAME_TIMEOUT = 10.0  # 시뮬 시각 1 Hz 발행이라 시뮬이 느리면 실제 간격이 몇 초가 됨
ARM_JOINTS = (
    "arm_shoulder_pan_joint", "arm_shoulder_lift_joint", "arm_elbow_joint",
    "arm_wrist_1_joint", "arm_wrist_2_joint", "arm_wrist_3_joint", "gripper_stroke_joint",
)


class Poses:
    def __init__(self):
        self.values = {}
        self.arm = {}
        self.pod_frame = None
        self.worker_frame = None
        self.parked_frame = None
        self.lock = threading.Lock()

    def receive_pose(self, robot, message):
        point = message.pose.pose.position
        q = message.pose.pose.orientation
        coordinates = point.x, point.y, point.z
        orientation = q.w, q.x, q.y, q.z
        if not all(map(math.isfinite, (*coordinates, *orientation))):
            return
        magnitude = math.hypot(*orientation)
        if magnitude < 1e-8:
            return
        w, x, y, z = (component / magnitude for component in orientation)
        yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        with self.lock:
            self.values[robot] = (time.monotonic(), dict(id=robot,x=point.x,y=point.y,z=point.z,
                                                         yaw=yaw,quaternion=[w,x,y,z]))

    def receive_joints(self, robot, message):
        angles = dict(zip(message.name,message.position))
        if not all(name in angles for name in ARM_JOINTS):
            return
        measured = [angles[name] for name in ARM_JOINTS]
        if all(map(math.isfinite, measured)):
            with self.lock:
                self.arm[robot] = (time.monotonic(), measured)

    def receive_pods(self, message):
        try:
            packet = json.loads(message.data)
            if not isinstance(packet, dict) or packet.get("frame_id") != "world":
                return
            stamp = packet["stamp"]
            scene_id = packet["scene_id"]
            samples = packet["pods"]
            if not finite_number(stamp) or not isinstance(samples, list):
                return
            if scene_id is not None and not isinstance(scene_id, str):
                return
            pods = {}
            for pod in samples:
                if not isinstance(pod, dict):
                    continue
                pod_id, asset = pod.get("id"), pod.get("asset")
                position = pod.get("position")
                orientation = pod.get("orientation")
                where, holder = pod.get("where"), pod.get("holder")
                visible = pod.get("visible")
                if (not isinstance(pod_id, str) or not pod_id or not isinstance(asset, str) or not asset
                        or not finite_vector(position, 3) or not finite_vector(orientation, 4)
                        or where not in ("hand", "rack", "scene") or not isinstance(visible, bool)
                        or (holder is not None and not isinstance(holder, str))):
                    continue
                magnitude = math.hypot(*orientation)
                if not math.isfinite(magnitude) or magnitude < 1e-8:
                    continue
                pods[asset] = dict(id=pod_id, asset=asset, position=position,
                                   orientation=[value / magnitude for value in orientation],
                                   where=where, holder=holder, visible=visible)
        except (KeyError, ValueError, OverflowError):
            return
        if samples and not pods:
            return
        frame = dict(stamp=stamp, frame_id="world", scene_id=scene_id, pods=list(pods.values()))
        with self.lock:
            self.pod_frame = time.monotonic(), frame

    def receive_workers(self, message):
        """Isaac 작업자 자세 (2026-12-17): {stamp, frame_id: world, scene_id, workers: [{id, position, yaw, state}]}"""
        try:
            packet = json.loads(message.data)
            if not isinstance(packet, dict) or packet.get("frame_id") != "world" or not finite_number(packet.get("stamp")):
                return
            workers = []
            for worker in packet.get("workers") or []:
                if (isinstance(worker, dict) and isinstance(worker.get("id"), str) and finite_vector(worker.get("position"), 3)
                        and finite_number(worker.get("yaw")) and worker.get("state") in ("walking", "yielding", "idle")):
                    workers.append(dict(id=worker["id"], position=worker["position"], yaw=worker["yaw"], state=worker["state"]))
        except (ValueError, TypeError):
            return
        frame = dict(stamp=packet["stamp"], frame_id="world", scene_id=packet.get("scene_id"), workers=workers)
        with self.lock:
            self.worker_frame = time.monotonic(), frame

    def receive_parked(self, message):
        try:
            frame = parse_parked_frame(json.loads(message.data))
        except ValueError:
            return
        if frame is not None:
            with self.lock:
                self.parked_frame = time.monotonic(), frame

    def snapshot(self):
        now = time.monotonic()
        with self.lock:
            poses = []
            for robot, (stamp, pose) in self.values.items():
                if now - stamp >= 3.0:
                    continue
                arm_received = self.arm.get(robot)
                if arm_received and now - arm_received[0] < 1.0:
                    pose = {**pose, "arm": arm_received[1]}
                poses.append(pose)
            pod_frame = None
            if self.pod_frame and now - self.pod_frame[0] < POD_FRAME_TIMEOUT:
                pod_frame = self.pod_frame[1]
            worker_frame = None
            if self.worker_frame and now - self.worker_frame[0] < POD_FRAME_TIMEOUT:
                worker_frame = self.worker_frame[1]
            parked_frame = None
            if self.parked_frame and now - self.parked_frame[0] < PARKED_FRAME_TIMEOUT:
                parked_frame = self.parked_frame[1]
            return {"poses": poses, "pod_frame": pod_frame, "worker_frame": worker_frame, "parked_frame": parked_frame}


def finite_number(value):
    return type(value) in (int, float) and math.isfinite(value)


def finite_vector(value, size):
    return isinstance(value, list) and len(value) == size and all(map(finite_number, value))


def parse_parked_frame(packet):
    """Validate the same Isaac pose frame for ROS and the HTTP relay."""
    if not isinstance(packet, dict) or packet.get("frame_id") != "world":
        return None
    stamp, scene_id, samples = packet.get("stamp"), packet.get("scene_id"), packet.get("robots")
    if not isinstance(samples, list) or (scene_id is not None and not isinstance(scene_id, str)):
        return None
    robots = {}
    try:
        if not finite_number(stamp):
            return None
        for robot in samples:
            if not isinstance(robot, dict):
                continue
            robot_id, charger = robot.get("id"), robot.get("charger")
            position, yaw = robot.get("position"), robot.get("yaw")
            if (isinstance(robot_id, str) and robot_id and charger in (None, "c1", "c2", "c3", "c4")
                    and finite_vector(position, 3) and finite_number(yaw)):
                robots[robot_id] = dict(id=robot_id, charger=charger, position=position, yaw=yaw)
    except OverflowError:
        return None
    if samples and not robots:
        return None
    return dict(stamp=stamp, frame_id="world", scene_id=scene_id, robots=list(robots.values()))


def start_ros(poses):
    try:
        import rclpy
        from nav_msgs.msg import Odometry
        from rclpy.executors import ExternalShutdownException
        from rclpy.qos import qos_profile_sensor_data
        from rclpy.signals import SignalHandlerOptions
        from sensor_msgs.msg import JointState
        from std_msgs.msg import String
    except ImportError as error:
        raise SystemExit("--ros를 사용하려면 ROS 2 환경을 source 한 뒤 python3로 실행하세요.") from error
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("fabflow_3dx_pose_reader")
    topics = {
        POD_TOPIC: node.create_subscription(String, POD_TOPIC, poses.receive_pods, qos_profile_sensor_data),
        WORKER_TOPIC: node.create_subscription(String, WORKER_TOPIC, poses.receive_workers, qos_profile_sensor_data),
        PARKED_TOPIC: node.create_subscription(String, PARKED_TOPIC, poses.receive_parked, qos_profile_sensor_data),
    }
    sources = {
        "odom": ("nav_msgs/msg/Odometry", Odometry, poses.receive_pose),
        "joint_states": ("sensor_msgs/msg/JointState", JointState, poses.receive_joints),
    }

    def discover():
        for topic, types in node.get_topic_names_and_types():
            match = TOPIC.fullmatch(topic)
            if not match or topic in topics:
                continue
            type_name, message, receive = sources[match[2]]
            if type_name not in types:
                continue
            robot = "amr_" + match[1]
            topics[topic] = node.create_subscription(
                message,topic,partial(receive,robot),qos_profile_sensor_data
            )

    discover()
    node.create_timer(2.0,discover)
    def spin():
        try:
            rclpy.spin(node)
        except ExternalShutdownException:
            pass

    worker = threading.Thread(target=spin, daemon=True)
    worker.start()

    def stop():
        rclpy.try_shutdown()
        worker.join(timeout=2)
        node.destroy_node()

    return stop
