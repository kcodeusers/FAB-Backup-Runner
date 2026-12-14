import json,time
from pathlib import Path
from collections import Counter
import sys
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from nav_msgs.msg import Path as NavPath
from dwb_msgs.msg import LocalPlanEvaluation
class Trace(Node):
 def __init__(self,out):
  super().__init__('amr_nav_trace',namespace=json.loads((out.parent/'profile/config/smoke.json').read_text())['robot_id'],parameter_overrides=[Parameter('use_sim_time',value=True)])
  self.f=(out/'nav_trace.jsonl').open('w');self.last=-10.;self.last_candidates=-10.;self.trace_candidates=json.loads((out.parent/'profile/config/smoke.json').read_text()).get('trace_candidates',False)
  self.create_subscription(NavPath,'plan',self.plan,10)
  self.create_subscription(LocalPlanEvaluation,'evaluation',self.evaluate,10)
 def write(self,d):
  d['t']=self.get_clock().now().nanoseconds/1e9;self.f.write(json.dumps(d)+'\n');self.f.flush()
 def plan(self,m):self.write(dict(kind='path',frame=m.header.frame_id,poses=[[p.pose.position.x,p.pose.position.y] for p in m.poses]))
 def evaluate(self,m):
  now=time.monotonic()
  if now-self.last<.1:return
  self.last=now
  fail=Counter(s.name for t in m.twists for s in t.scores if s.raw_score<0)
  b=m.twists[m.best_index] if m.twists and m.best_index<len(m.twists) else None
  self.write(dict(kind='evaluation',count=len(m.twists),rejected=dict(fail),best=None if b is None else dict(total=b.total,score={s.name:s.raw_score for s in b.scores},effective_scale={s.name:s.scale for s in b.scores},velocity=[b.traj.velocity.x,b.traj.velocity.y,b.traj.velocity.theta],start=[b.traj.poses[0].x,b.traj.poses[0].y,b.traj.poses[0].theta] if b.traj.poses else None)))
  if self.trace_candidates and b is not None and abs(b.traj.velocity.x)<.06 and now-self.last_candidates>=1.:
   self.last_candidates=now
   self.write(dict(kind='candidate_snapshot',frame=m.header.frame_id,best_index=m.best_index,candidates=[dict(velocity=[z.traj.velocity.x,z.traj.velocity.y,z.traj.velocity.theta],total=z.total,scores=[dict(name=s.name,raw=s.raw_score,scale=s.scale) for s in z.scores],start=[z.traj.poses[0].x,z.traj.poses[0].y,z.traj.poses[0].theta] if z.traj.poses else None,end=[z.traj.poses[-1].x,z.traj.poses[-1].y,z.traj.poses[-1].theta] if z.traj.poses else None) for z in m.twists]))
rclpy.init();n=Trace(Path(sys.argv[1]))
try:rclpy.spin(n)
except KeyboardInterrupt:pass
finally:n.f.close();n.destroy_node();rclpy.try_shutdown()
