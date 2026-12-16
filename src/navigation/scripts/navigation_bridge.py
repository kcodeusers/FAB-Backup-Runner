import json, math, time
import rclpy
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from tf2_msgs.msg import TFMessage
from std_msgs.msg import Bool, Empty, String
from drive_contract import twist3,pack_twist,work_reference
class AmrBridge:
    """Reused ROS I/O. Callbacks cache input; the main loop applies actions."""
    def __init__(self, cfg, out):
        self.ns = cfg['robot_id']
        self.holonomic=cfg.get('drive_model')=='mecanum_4wd'
        self.drive_status=None;self.payload_feedback=None;self.travel_posture=None;self.work_requested=False
        self.station_id=None;self.work_references=dict(cfg.get("work_references",{}));self.reference_inputs={}
        self.travel_joint_names=cfg.get("asset_runtime",{}).get("arm_joint_names")
        agreed=cfg.get("agreed_travel_posture")
        if agreed:self.travel_posture=(agreed["joint_names"],agreed["positions_rad"])
        self.feedback_age_s=float(cfg.get('work_feedback_max_wall_age_s',cfg.get('asset_runtime',{}).get('command_timeout_s',.5)))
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
        self.latest = ([0.,0.,0.] if self.holonomic else [0.,0.])+[-100.]
        self.finished = False
        self.reset_inhibit = False
        self.epoch = 0
        if self.holonomic:
            self.status_pub=self.node.create_publisher(String,'drive_status',10)
            self.travel_pub=self.node.create_publisher(Bool,'travel_permit',10)
            self.arm_permit_pub=self.node.create_publisher(Bool,'arm_work_permit',10)
            self.node.create_subscription(Bool,'payload_supported',self.payload,10)
            self.node.create_subscription(String,'travel_posture',self.posture,10)
            self.node.create_subscription(String,'work_mode',self.mode,10)
            self.node.create_subscription(String,'work_reference',self.reference,10)

    def command(self, msg):
        if not self.reset_inhibit:
            try:
                values=pack_twist((msg.linear.x,msg.linear.y,msg.angular.z),getattr(self,'holonomic',False))
                self.latest=list(values)+[time.monotonic()]
            except (ValueError,TypeError):
                self.latest=([0.,0.,0.] if getattr(self,'holonomic',False) else [0.,0.])+[-100.]

    def payload(self,msg):
        self.payload_feedback=(bool(msg.data),time.monotonic())
    def current_payload_feedback(self):
        if self.payload_feedback is None:return None
        value,stamp=self.payload_feedback
        return value if 0<=time.monotonic()-stamp<=self.feedback_age_s else False
    def posture(self,msg):
        try:
            value=json.loads(msg.data);names=value['joint_names'];angles=value['positions_rad']
            if len(names)!=6 or len(angles)!=6 or not all(math.isfinite(float(v)) for v in angles):return
            if self.travel_joint_names is not None and names!=self.travel_joint_names:return
            self.travel_posture=(names,angles)
        except (ValueError,TypeError,KeyError):return
    def mode(self,msg):
        if msg.data not in ('travel','work'):return
        self.work_requested=msg.data=='work'
    def receive_state(self,msg):
        try:
            value=json.loads(msg.data)
            self.external_mode=value['state'];self.station_id=value.get('station_id')
            target=value.get('current_target')
            self.exit_complete=(self.external_mode=='COMPLETE' and isinstance(target,dict)
                                and target.get('role')=='egress_only')
        except (ValueError,TypeError,KeyError):return
    def reference(self,msg):
        try:
            value=json.loads(msg.data);sid=value['station_id'];value=work_reference(value,sid)
            self.reference_inputs[sid]=value
        except (ValueError,TypeError,KeyError,OverflowError):return
    def current_work_reference(self):
        sid=self.station_id
        if sid is None or self.reset_inhibit:return None
        return self.reference_inputs.get(sid,self.work_references.get(sid))
    def requested_mode(self):
        state=getattr(self,'external_mode','STARTING')
        if state in ('FAULT','CANCELING','CANCELLED') and self.drive_status:
            return getattr(self,'last_mode','travel')
        work=(self.work_requested or state in ('WAIT_WORK_PERMIT','DOCKED','ARM_HOLD','WAIT_DEPARTURE')
              or (state=='COMPLETE' and not getattr(self,'exit_complete',False)))
        if work and getattr(self,'last_mode',None)!='work':self.payload_feedback=None
        mode='work' if work else 'travel'
        if getattr(self,'last_mode',mode)!=mode:self.latest=([0.,0.,0.] if self.holonomic else [0.,0.])+[-100.]
        self.last_mode='work' if work else 'travel'
        return self.last_mode

    def arm_work_permitted(self,now):
        status=self.drive_status
        return bool(status and status.get('arm_work_permit') is True and 0<=now-status['time_s']<=.2 and not self.reset_inhibit)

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
                and 0 <= time.monotonic() - self.latest[-1] <= .3)

    def invalidate(self, event):
        self.latest=([0.,0.,0.] if getattr(self,'holonomic',False) else [0.,0.])+[-100.]
        self.drive_status=None;self.payload_feedback=None;self.travel_posture=None;self.work_requested=False
        self.station_id=None;self.reference_inputs={};self.exit_complete=False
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
        if self.holonomic and self.drive_status is not None:
            # Use the same nanosecond sample as ROS /clock for the permit age check.
            clock_seconds = (stamp.sec * 1_000_000_000 + stamp.nanosec) / 1_000_000_000
            status=dict(self.drive_status,stamp=clock_seconds,robot_id=self.ns)
            if self.reset_inhibit:status.update(travel_permit=False,arm_work_permit=False,reset_inhibit=True)
            self.status_pub.publish(String(data=json.dumps(status)))
            self.travel_pub.publish(Bool(data=bool(status['travel_permit'])))
            self.arm_permit_pub.publish(Bool(data=bool(status['arm_work_permit'])))
        if frame % 12 == 0:
            self.log.write(json.dumps(dict(stamp=t,pose=[float(pos[0]),float(pos[1]),yaw],
                actual_v=od.twist.twist.linear.x,actual_vy=od.twist.twist.linear.y,actual_w=float(ang[2]),command=command,
                wheel_velocity=list(map(float,o['wheel_velocity'])),height=float(pos[2]),
                world_position=list(map(float,o['source_world_position'])),epoch=self.epoch))+'\n')

    def close(self):
        self.log.close()
        self.lifecycle.close()
        self.node.destroy_node()
