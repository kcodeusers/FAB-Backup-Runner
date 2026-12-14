"""Execute actual trial launcher with mock child statuses; never start Isaac."""
import importlib.util,json,os,sys,tempfile,unittest
from pathlib import Path
from unittest.mock import patch
@unittest.skipUnless(os.environ.get('MECANUM_CANDIDATE_ROOT'),'Explicit reviewed PR33 runtime root required')
class ProcessOutcome(unittest.TestCase):
 def check(self,sim_exit,nav_exit,peer_exit=None):
  p=Path(__file__).with_name('run_navigation_trial.py');spec=importlib.util.spec_from_file_location('launcher_outcome',p);m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
  with tempfile.TemporaryDirectory() as d:
   root=Path(d);cfg=json.loads((p.parent/'config/mecanum_local_ports.json').read_text());cfg['post_completion_observe_sim_s']=20.;cfg['test_robot_peers']=[dict(robot_id='amr_02',robot_prim='/World/FABMOVER_02',initial_pose=[0.,1.,0.],stations=cfg['stations'])];inp=root/'input.json';inp.write_text(json.dumps(cfg));out=root/'trial';children=[]
   class Proc:
    def __init__(self,cmd,**kw):
     self.role=Path(kw['stdout'].name).stem;self.run=Path(kw['env']['AMR_RUN_DIR']);self.pid=900000+len(children);self.returncode=0 if self.role.endswith('executor') else nav_exit if self.role=='nav2' else peer_exit if self.role=='amr_02_nav2' else None;children.append(self)
     if self.role=='isaac':(self.run/'asset_physics.jsonl').write_text('{"t":1}\n')
    def poll(self):return self.returncode
    def wait(self,timeout=None):
     if self.role=='isaac':self.returncode=sim_exit;(self.run/'post_completion_observation_done.json').write_text('{"start_sim":1,"end_sim":21}')
     elif self.returncode is None:self.returncode=0
     return self.returncode
   args=['launcher','--output',str(out),'--trial-profile',str(inp),'--runtime-candidate',os.environ['MECANUM_CANDIDATE_ROOT']]
   with patch.object(sys,'argv',args),patch.object(m.subprocess,'Popen',side_effect=Proc),patch.object(m.os,'killpg'),patch.object(m.signal,'signal'):return m.main()
 def test_normal_completion_passes(self):self.assertEqual(self.check(0,None),0)
 def test_isaac_abnormal_exit_fails_even_after_marker(self):self.assertEqual(self.check(-11,None),1)
 def test_nav2_abnormal_exit_fails(self):self.assertEqual(self.check(0,1),1)
 def test_peer_nav2_abnormal_exit_fails(self):self.assertEqual(self.check(0,None,1),1)
if __name__=='__main__':unittest.main(verbosity=2)
