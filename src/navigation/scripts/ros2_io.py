"""ROS2 adapters for real future Isaac output. Authored, not runtime verified.
Planar points are derived from actual flat-scan distances/angles, never fabricated.
"""
import math,time
import numpy as np
from scipy.spatial.transform import Rotation
import rclpy
from rclpy.qos import qos_profile_sensor_data
from builtin_interfaces.msg import Time
from rosgraph_msgs.msg import Clock
from geometry_msgs.msg import Twist,TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image,CameraInfo,LaserScan,PointCloud2,PointField,JointState
from tf2_ros import TransformBroadcaster,StaticTransformBroadcaster
from pxr import UsdGeom
class ROS2IO:
    def __init__(self,namespace,config,sensors):
        if config['base'].get('drive')=='mecanum_4wd':raise RuntimeError('Legacy two-axis ROS2IO cannot control mecanum; use the existing navigation Bridge with 3-axis runtime')
        rclpy.init();self.ns=namespace.strip('/');self.config=config;self.sensors=sensors
        self.node=rclpy.create_node(self.ns+'_asset_io');self.pub={};self.v=0.;self.w=0.;self.last_wall=-1.;self.sim_time=0.;self.last_command_sim=-1.;self.last_command_valid=False
        self.node.create_subscription(Twist,'/'+self.ns+'/cmd_vel',self.cmd,10)
        self.pub['clock']=self.node.create_publisher(Clock,'/clock',10)
        self.pub['odom']=self.node.create_publisher(Odometry,'/'+self.ns+'/odom',10)
        self.pub['joints']=self.node.create_publisher(JointState,'/'+self.ns+'/joint_states',10)
        self.tf=TransformBroadcaster(self.node);self.static=StaticTransformBroadcaster(self.node)
        for c in sensors['cameras']:
            if not c.get('enabled_in_legacy_bridge',True):continue
            for stream in c['streams']:
                for suffix,typ in [('image_raw',Image),('camera_info',CameraInfo)]:
                    key=(c['id'],stream,suffix);self.pub[key]=self.node.create_publisher(typ,f'/{self.ns}/{c["id"]}/{stream}/{suffix}',qos_profile_sensor_data)
        for c in sensors['lidars']:
            self.pub[(c['id'],'scan')]=self.node.create_publisher(LaserScan,f'/{self.ns}/{c["id"]}/scan',qos_profile_sensor_data)
            self.pub[(c['id'],'points')]=self.node.create_publisher(PointCloud2,f'/{self.ns}/{c["id"]}/points',qos_profile_sensor_data)
        transforms=[]
        for c in sensors['cameras']:
            if not c.get('enabled_in_legacy_bridge',True):continue
            for stream,setting in c['streams'].items():transforms.append(self.transform(0.,'base_link',setting['frame'],np.array(setting['base_T_optical'])))
        for c in sensors['lidars']:
            transforms.append(self.transform(0.,'base_link',c['frame'],np.asarray(c['base_T_sensor'])))
        self.static.sendTransform(transforms)
    def cmd(self,message):self.v=message.linear.x;self.w=message.angular.z;self.last_wall=time.monotonic();self.last_command_sim=self.sim_time
    def command(self,sim_time):
        self.sim_time=sim_time
        cap=self.config['base']['cmd_vel_limits_proposal']
        self.last_command_valid=(self.last_command_sim>=0
            and 0<=sim_time-self.last_command_sim<cap['command_timeout_s']
            and 0<=time.monotonic()-self.last_wall<cap['wall_command_timeout_s']
            and math.isfinite(self.v) and math.isfinite(self.w))
        return (self.v,self.w) if self.last_command_valid else (0.,0.)
    def spin(self):rclpy.spin_once(self.node,timeout_sec=0.)
    def stamp(self,t):
        value=Time();value.sec=int(t);value.nanosec=int((t-int(t))*1e9);return value
    def frame(self,name):return self.ns+'/'+name
    def transform(self,t,parent,child,T):
        m=TransformStamped();m.header.stamp=self.stamp(t);m.header.frame_id=self.frame(parent);m.child_frame_id=self.frame(child)
        m.transform.translation.x=float(T[0,3]);m.transform.translation.y=float(T[1,3]);m.transform.translation.z=float(T[2,3]);q=Rotation.from_matrix(T[:3,:3]).as_quat()
        m.transform.rotation.x=float(q[0]);m.transform.rotation.y=float(q[1]);m.transform.rotation.z=float(q[2]);m.transform.rotation.w=float(q[3]);return m
    def state(self,t,pose,v,w,names,positions,velocities,stage):
        clock=Clock();clock.clock=self.stamp(t);self.pub['clock'].publish(clock)
        odom=Odometry();odom.header.stamp=self.stamp(t);odom.header.frame_id=self.frame('odom');odom.child_frame_id=self.frame('base_link')
        odom.pose.pose.position.x=float(pose[0]);odom.pose.pose.position.y=float(pose[1]);odom.pose.pose.orientation.z=math.sin(pose[2]/2);odom.pose.pose.orientation.w=math.cos(pose[2]/2)
        odom.twist.twist.linear.x=v;odom.twist.twist.angular.z=w
        # Explicit assumed covariance; wheel integration is not localization GT.
        for i in [0,7,14,21,28,35]:odom.pose.covariance[i]=.01;odom.twist.covariance[i]=.01
        self.pub['odom'].publish(odom)
        js=JointState();js.header.stamp=self.stamp(t);js.name=names;js.position=list(map(float,positions));js.velocity=list(map(float,velocities));self.pub['joints'].publish(js)
        T=np.eye(4);T[:3,:3]=Rotation.from_euler('z',pose[2]).as_matrix();T[:2,3]=pose[:2];transforms=[self.transform(t,'odom','base_link',T)]
        cache=UsdGeom.XformCache()
        for j in self.config['_joint_contract']:
            joint=stage.GetPrimAtPath(j['prim_path'].replace('/FABMOVER','/World/fabmover_01',1))
            parent=stage.GetPrimAtPath(joint.GetRelationship('physics:body0').GetTargets()[0]);child=stage.GetPrimAtPath(joint.GetRelationship('physics:body1').GetTargets()[0])
            P=np.asarray(cache.GetLocalToWorldTransform(parent)).T;C=np.asarray(cache.GetLocalToWorldTransform(child)).T
            transforms.append(self.transform(t,j['parent'],j['child'],np.linalg.inv(P)@C))
        self.tf.sendTransform(transforms)
    def image(self,camera,stream,t,data,setting):
        if stream=='color':data=np.ascontiguousarray(data[:,:,:3],dtype=np.uint8)
        else:
            data=np.asarray(data,dtype=np.float32).reshape(360,640).copy();data[~np.isfinite(data)|(data<=0)]=np.nan
        message=Image();message.header.stamp=self.stamp(t);message.header.frame_id=self.frame(setting['frame']);message.height=data.shape[0];message.width=data.shape[1]
        message.encoding=setting['encoding'];message.is_bigendian=False;message.step=int(data.strides[0]);message.data=data.tobytes()
        self.pub[(camera,stream,'image_raw')].publish(message)
        info=CameraInfo();info.header=message.header;info.height=message.height;info.width=message.width;info.distortion_model=setting['distortion_model'];info.d=setting['D'];info.k=np.array(setting['K']).ravel().tolist();info.r=np.eye(3).ravel().tolist()
        K=np.array(setting['K']);P=np.zeros((3,4));P[:3,:3]=K;info.p=P.ravel().tolist();self.pub[(camera,stream,'camera_info')].publish(info)
    def lidar(self,name,t,data,setting):
        distances=np.asarray(data['linearDepthData'],dtype=float).ravel();limits=data.get('azimuthRange',[-137.5,137.5]);a0,a1=np.radians(np.asarray(limits,dtype=float))
        if a1<a0:a0,a1=a1,a0;distances=distances[::-1]
        angles=np.linspace(a0,a1,len(distances));valid=np.isfinite(distances)&(distances>=.05)&(distances<=64.)
        message=LaserScan();message.header.stamp=self.stamp(t);message.header.frame_id=self.frame(setting['frame']);message.angle_min=float(a0);message.angle_max=float(a1)
        message.angle_increment=float((a1-a0)/max(1,len(distances)-1));message.scan_time=.05;message.time_increment=.05/max(1,len(distances));message.range_min=.05;message.range_max=64.;message.ranges=np.where(valid,distances,np.inf).tolist()
        self.pub[(name,'scan')].publish(message)
        points=np.column_stack([distances[valid]*np.cos(angles[valid]),distances[valid]*np.sin(angles[valid]),np.zeros(valid.sum())]).astype('<f4')
        cloud=PointCloud2();cloud.header=message.header;cloud.height=1;cloud.width=len(points);cloud.fields=[PointField(name=n,offset=i*4,datatype=PointField.FLOAT32,count=1) for i,n in enumerate(['x','y','z'])]
        cloud.is_bigendian=False;cloud.point_step=12;cloud.row_step=12*len(points);cloud.is_dense=True;cloud.data=points.tobytes();self.pub[(name,'points')].publish(cloud)
    def close(self):self.node.destroy_node();rclpy.shutdown()
