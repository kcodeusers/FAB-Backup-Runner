"""Optional namespaced standard ROS2 IO;shared navigation configuration unchanged."""
import json,math
import rclpy
from geometry_msgs.msg import Twist
from std_msgs.msg import String,Bool
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
class RuntimeROS:
 def __init__(self,units):
  rclpy.init();self.units=units;self.node=rclpy.create_node('mecanum_asset_runtime');self.pubs=[]
  for i,u in enumerate(units,1):
   ns=f'/fabmover_{i:02d}';self.node.create_subscription(Twist,ns+'/cmd_vel',lambda m,u=u:u.command(m.linear.x,m.linear.y,m.angular.z,u.now),10);self.node.create_subscription(String,ns+'/mode',lambda m,u=u:u.request_mode(m.data),10);self.node.create_subscription(Bool,ns+'/payload_supported',lambda m,u=u:setattr(u,'payload_supported',bool(m.data)),10)
   self.pubs.append({key:self.node.create_publisher(typ,ns+'/'+key,10) for key,typ in [('odom',Odometry),('joint_states',JointState),('arm_work_permit',Bool),('work_state',String)]})
 def spin(self):rclpy.spin_once(self.node,timeout_sec=0.)
 def publish(self,t):
  for i,(u,p) in enumerate(zip(self.units,self.pubs),1):
   if u.last is None:continue
   ns=f'fabmover_{i:02d}';o=Odometry();o.header.stamp.sec=int(t);o.header.stamp.nanosec=int((t-int(t))*1e9);o.header.frame_id=ns+'/odom';o.child_frame_id=ns+'/base_link';x,y,yaw=u.odom;o.pose.pose.position.x=float(x);o.pose.pose.position.y=float(y);o.pose.pose.orientation.z=math.sin(yaw/2);o.pose.pose.orientation.w=math.cos(yaw/2);vx,vy,w=u.last['wheel_twist_estimate_SI'];o.twist.twist.linear.x=vx;o.twist.twist.linear.y=vy;o.twist.twist.angular.z=w;p['odom'].publish(o)
   j=JointState();j.header=o.header;j.name=u.names;j.position=list(map(float,u.robot.get_joint_positions()));j.velocity=list(map(float,u.robot.get_joint_velocities()));p['joint_states'].publish(j);b=Bool();b.data=u.io.arm;p['arm_work_permit'].publish(b);m=String();state=dict(u.last['decision']);state.update(work_pose_hold=u.work_fixture.report(u.robot),physical_stability_validated=False,work_cycle_active=u.work_cycle_active,work_phase=u.work_phase,mode_request_rejected=u.mode_request_rejected,clamp_feedback=u.io.snapshot(),work_support_model=u.last.get('work_support_model'));m.data=json.dumps(state);p['work_state'].publish(m)
 def close(self):self.node.destroy_node();rclpy.shutdown()
