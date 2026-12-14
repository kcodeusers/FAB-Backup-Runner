"""Read-only ROS scan/costmap/TF measurement; no drive or obstacle input.
Only SENSOR_VIEW uses the existing finish Bool to end a stationary test.
"""
import sys,json,time,math
from pathlib import Path
from collections import defaultdict
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from rclpy.duration import Duration
from rclpy.qos import qos_profile_sensor_data,QoSProfile,DurabilityPolicy
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import OccupancyGrid,Odometry
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool
from tf2_ros import Buffer,TransformListener

def stamp(s):return s.sec+s.nanosec/1e9
class Probe(Node):
 def __init__(self,out):
  self.cfg=json.loads((out.parent/'profile/config/smoke.json').read_text());self.ns=self.cfg['robot_id']
  super().__init__('lidar_integration_probe',namespace=self.ns,parameter_overrides=[Parameter('use_sim_time',value=True)])
  self.out=out;self.f=(out/'lidar_ros_measurements.jsonl').open('w');self.raw=(out/'scan_raw.jsonl').open('w');self.count=defaultdict(list);self.pending=[];self.ended=False
  self.buffer=Buffer(cache_time=Duration(seconds=30.));self.listener=TransformListener(self.buffer,self)
  for label in ['front','rear']:self.create_subscription(LaserScan,'lidar_'+label+'/scan',lambda m,l=label:self.scan(l,m),qos_profile_sensor_data)
  qos=QoSProfile(depth=5,durability=DurabilityPolicy.TRANSIENT_LOCAL)
  for label in ['local','global']:self.create_subscription(OccupancyGrid,label+'_costmap/costmap',lambda m,l=label:self.costmap(l,m),qos)
  for name in ['cmd_vel_nav','cmd_vel']:self.create_subscription(Twist,name,lambda m,n=name:self.command(n,m),10)
  self.done=self.create_publisher(Bool,'smoke_finished',10);self.create_timer(.05,self.tick)
 def command(self,name,m):
  self.write(dict(kind=name,v=m.linear.x,w=m.angular.z))
 def now_s(self):return self.get_clock().now().nanoseconds/1e9
 def write(self,row):row.update(rx_sim=self.now_s(),rx_wall=time.monotonic());self.f.write(json.dumps(row)+'\n');self.f.flush()
 def scan(self,label,m):
  t=stamp(m.header.stamp);ranges=np.asarray(m.ranges);valid=np.isfinite(ranges)&(ranges>=m.range_min)&(ranges<=m.range_max)
  self.count[label].append(t);self.write(dict(kind='scan',sensor=label,stamp=t,frame=m.header.frame_id,count=len(ranges),finite_count=int(valid.sum()),angle_min=m.angle_min,angle_max=m.angle_max,angle_increment=m.angle_increment,range_min=m.range_min,range_max=m.range_max,scan_time=m.scan_time,time_increment=m.time_increment,age_sim_s=self.now_s()-t))
  self.raw.write(json.dumps(dict(sensor=label,stamp=t,frame=m.header.frame_id,ranges=list(m.ranges),angle_min=m.angle_min,angle_increment=m.angle_increment))+'\n');self.raw.flush()
  self.pending.append((label,m));self.pending=self.pending[-200:]
 def costmap(self,label,m):
  samples=[];res=m.info.resolution;ox,oy=m.info.origin.position.x,m.info.origin.position.y
  for fixture in self.cfg.get('test_fixtures',[]):
   x,y,_=fixture['position'];i=int(math.floor((x-ox)/res));j=int(math.floor((y-oy)/res));value=int(m.data[j*m.info.width+i]) if 0<=i<m.info.width and 0<=j<m.info.height else None
   hx,hy=np.array(fixture['size'][:2])/2
   x0=max(0,int(math.floor((x-hx-ox)/res)));x1=min(m.info.width,int(math.ceil((x+hx-ox)/res)))
   y0=max(0,int(math.floor((y-hy-oy)/res)));y1=min(m.info.height,int(math.ceil((y+hy-oy)/res)))
   roi=np.asarray(m.data).reshape(m.info.height,m.info.width)[y0:y1,x0:x1]
   samples.append(dict(fixture=fixture['id'],xy=[x,y],occupancy=value,roi_max=int(roi.max()) if roi.size else None,roi_lethal_cells=int(np.count_nonzero(roi==100)),roi_known_cells=int(np.count_nonzero(roi>=0))))
  self.write(dict(kind='costmap',map=label,stamp=stamp(m.header.stamp),frame=m.header.frame_id,fixture_cells=samples,nonzero_cells=int(np.count_nonzero(np.asarray(m.data)>0)),time_scope='published map observation bounds internal update latency; not exact t_map'))
 def tick(self):
  keep=[]
  for label,m in self.pending:
   try:t=self.buffer.lookup_transform('map',m.header.frame_id,Time.from_msg(m.header.stamp))
   except Exception:keep.append((label,m));continue
   q=t.transform.rotation;p=t.transform.translation
   yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
   a=m.angle_min+np.arange(len(m.ranges))*m.angle_increment;r=np.array(m.ranges);mask=np.isfinite(r)&(r>=m.range_min)&(r<=m.range_max)
   # Rotate the complete 3-D beam direction, including roll/pitch of the base.
   d=np.column_stack([np.cos(a),np.sin(a),np.zeros(len(a))]);v=np.array([q.x,q.y,q.z]);d=d+2*np.cross(v,np.cross(v,d)+q.w*d);origin=np.array([p.x,p.y,p.z]);hits=[]
   with np.errstate(divide='ignore',invalid='ignore'):
    for f in self.cfg.get('test_fixtures',[]):
     c=np.array(f['position']);h=np.array(f['size'])/2
     t1=(c-h-origin)/d;t2=(c+h-origin)/d;lo=np.max(np.minimum(t1,t2),axis=1);hi=np.min(np.maximum(t1,t2),axis=1)
     intersects=(hi>=np.maximum(lo,0))&(lo>=m.range_min)&(lo<=m.range_max)
     residual=r-lo;matches=intersects&mask&(np.abs(residual)<=.035);e=residual[matches]
     hits.append(dict(fixture=f['id'],surface_points=int(matches.sum()),expected_rays=int(intersects.sum()),nearer_return_rays=int(np.count_nonzero(intersects&mask&(residual<-.035))),range_residual_mean_m=float(e.mean()) if e.size else None,range_abs_residual_p95_m=float(np.percentile(np.abs(e),95)) if e.size else None,range_abs_residual_max_m=float(np.abs(e).max()) if e.size else None))
   peers=[];points=origin+r[mask,None]*d[mask]
   for peer in self.cfg.get('peer_robot_ids',[]):
    try:other=self.buffer.lookup_transform('map',peer+'/base_link',Time.from_msg(m.header.stamp))
    except Exception:peers.append(dict(robot_id=peer,tf_available=False));continue
    pp=other.transform.translation;qq=other.transform.rotation;yy=math.atan2(2*(qq.w*qq.z+qq.x*qq.y),1-2*(qq.y*qq.y+qq.z*qq.z))
    dx=points[:,0]-pp.x;dy=points[:,1]-pp.y;local=np.column_stack([math.cos(yy)*dx+math.sin(yy)*dy,-math.sin(yy)*dx+math.cos(yy)*dy])
    inside=np.all(np.abs(local)<np.array([.619,.384])+.035,axis=1)&(points[:,2]>pp.z)&(points[:,2]<pp.z+.35)
    peers.append(dict(robot_id=peer,tf_available=True,native_points_in_peer_base_envelope=int(inside.sum()),min_native_range_m=float(r[mask][inside].min()) if np.any(inside) else None,qualified_within_proposed_obstacle_7m=int(np.count_nonzero(inside&(r[mask]<=7.))),peer_gt_xy=[pp.x,pp.y],peer_gt_yaw=yy,scope='GT envelope classifies real native returns for evaluation only; no obstacle points injected'))
   self.write(dict(kind='scan_tf',sensor=label,stamp=stamp(m.header.stamp),tf_available_sim=self.now_s(),sensor_world_xy=[p.x,p.y],sensor_world_yaw=yaw,fixture_surface_matches=hits,peer_returns=peers,geometry_scope='actual native return vs anonymous test USD box slab intersection; GT used for evaluation only'))
  self.pending=keep
  if self.cfg.get('test_mode')=='sensor_view' and self.now_s()>=self.cfg.get('sensor_view_sim_s',20.) and not self.ended:
   self.done.publish(Bool(data=True));self.ended=True;self.write(dict(kind='sensor_view_finished'))
 def close(self):
  results={}
  for label,ts in self.count.items():
   d=np.diff(ts);positive=d[d>1e-8];results[label]=dict(count=len(ts),unique_stamp_count=len(set(ts)),fresh_hz=float(1/np.mean(positive)) if len(positive) else None,duplicate_or_backward=int(np.count_nonzero(d<=0)),period_min=float(positive.min()) if len(positive) else None,period_max=float(positive.max()) if len(positive) else None)
  (self.out/'lidar_probe_summary.json').write_text(json.dumps(dict(scans=results,pending_tf=len(self.pending),scope='normal native scan delivery; no new health/fault gate; map publication is not internal update timestamp'),indent=2)+'\n');self.f.close();self.raw.close()
rclpy.init();node=Probe(Path(sys.argv[1]))
try:rclpy.spin(node)
except KeyboardInterrupt:pass
finally:node.close();node.destroy_node();rclpy.try_shutdown()
