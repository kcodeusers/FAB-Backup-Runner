import json, math, time
import rclpy
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from tf2_msgs.msg import TFMessage
from std_msgs.msg import Bool, Empty
class AmrBridge:
    """Reused ROS I/O. Callbacks cache input; the main loop applies actions."""
    def __init__(self, cfg, out):
        self.ns = cfg['robot_id']
        self.parking_enabled = bool(cfg.get('parking_hold',{}).get('enabled',False))
        self.node = rclpy.create_node('isaac_fabmover_base', namespace=self.ns)
        self.odom_pub = self.node.create_publisher(Odometry, 'odom', 10)
        self.heartbeat_pub = self.node.create_publisher(Empty, '/fabflow/isaac/heartbeat', 10) if cfg.get('backend') and cfg.get('publish_clock',True) else None
        self.clock_pub = self.node.create_publisher(Clock, '/clock', 10) if cfg.get('publish_clock',True) else None
        self.tf_pub = self.node.create_publisher(TFMessage, '/tf', 10)
        self.node.create_subscription(Twist, 'cmd_vel', self.command, 10)
        self.node.create_subscription(Bool, 'smoke_finished', self.finish, 10)
        self.log = (out/'physics.jsonl').open('w')
        self.lifecycle = (out/'lifecycle.jsonl').open('w')
        self.latest = [0.0, 0.0, -100.0]
        self.finished = False
        self.reset_inhibit = False
        self.epoch = 0

    def command(self, msg):
        if not self.reset_inhibit:
            self.latest = [msg.linear.x, msg.angular.z, time.monotonic()]

    def finish(self, msg):
        if not self.reset_inhibit:
            self.finished = msg.data

    def parking_permitted(self):
        # Ordinary explicit stop only; stale moving commands, faults and reset
        # retain the previous immediate zero request. COMPLETE is latched locally
        # after its terminal signal so the motor can hold without a second sender.
        if not self.parking_enabled or self.reset_inhibit:
            return False
        mode = getattr(self, 'external_mode', 'STARTING')
        if mode == 'COMPLETE':
            return self.finished
        return (not self.finished and mode in ('DOCKING', 'DOCKED', 'ARM_HOLD', 'WAIT_DEPARTURE')
                and 0 <= time.monotonic() - self.latest[2] <= .3)

    def invalidate(self, event):
        self.latest = [0.0, 0.0, -100.0]
        self.finished = False
        self.reset_inhibit = True
        if event == 'reset':
            self.epoch += 1
        self.lifecycle.write(json.dumps(dict(event=event,epoch=self.epoch,
            fresh_external_session_required=True,late_commands_inhibited=True))+'\n')
        self.lifecycle.flush()

    def publish(self, t, o, command, frame):
        stamp = Clock().clock
        stamp.sec, stamp.nanosec = int(t), int((t-int(t))*1e9)
        if self.clock_pub:self.clock_pub.publish(Clock(clock=stamp))
        if self.heartbeat_pub and frame % 24 == 0:
            self.heartbeat_pub.publish(Empty())
        pos,q,vel,ang = (o[k] for k in ('position','orientation','linear_velocity','angular_velocity'))
        yaw = math.atan2(2*(q[0]*q[3]+q[1]*q[2]),1-2*(q[2]**2+q[3]**2))
        od = Odometry()
        od.header.stamp = stamp
        od.header.frame_id = f'{self.ns}/odom'
        od.child_frame_id = f'{self.ns}/base_link'
        od.pose.pose.position.x, od.pose.pose.position.y, od.pose.pose.position.z = map(float,pos)
        od.pose.pose.orientation.w,od.pose.pose.orientation.x,od.pose.pose.orientation.y,od.pose.pose.orientation.z = map(float,q)
        od.twist.twist.linear.x = float(math.cos(yaw)*vel[0]+math.sin(yaw)*vel[1])
        od.twist.twist.linear.y = float(-math.sin(yaw)*vel[0]+math.cos(yaw)*vel[1])
        od.twist.twist.angular.z = float(ang[2])
        self.odom_pub.publish(od)
        tf = TransformStamped()
        tf.header, tf.child_frame_id = od.header, od.child_frame_id
        tf.transform.translation.x,tf.transform.translation.y,tf.transform.translation.z = map(float,pos)
        tf.transform.rotation = od.pose.pose.orientation
        map_tf = TransformStamped()
        map_tf.header.stamp = stamp
        map_tf.header.frame_id = 'map'
        map_tf.child_frame_id = f'{self.ns}/odom'
        map_tf.transform.rotation.w = 1.0
        self.tf_pub.publish(TFMessage(transforms=[map_tf,tf]))
        if frame % 12 == 0:
            self.log.write(json.dumps(dict(stamp=t,pose=[float(pos[0]),float(pos[1]),yaw],
                actual_v=od.twist.twist.linear.x,actual_w=float(ang[2]),command=command,
                wheel_velocity=list(map(float,o['wheel_velocity'])),height=float(pos[2]),
                world_position=list(map(float,o['source_world_position'])),epoch=self.epoch))+'\n')

    def close(self):
        self.log.close()
        self.lifecycle.close()
        self.node.destroy_node()
