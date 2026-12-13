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
  super().__init__('amr_nav_trace',namespace='amr_01',parameter_overrides=[Parameter('use_sim_time',value=True)])
  self.f=(out/'nav_trace.jsonl').open('w');self.last=-10.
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
  self.write(dict(kind='evaluation',count=len(m.twists),rejected=dict(fail),best=None if b is None else dict(total=b.total,score={s.name:s.raw_score for s in b.scores})))
rclpy.init();n=Trace(Path(sys.argv[1]))
try:rclpy.spin(n)
except KeyboardInterrupt:pass
finally:n.f.close();n.destroy_node();rclpy.try_shutdown()
