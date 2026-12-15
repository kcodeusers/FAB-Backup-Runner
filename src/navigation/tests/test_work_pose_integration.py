"""v4 navigation glue checks. Explicit mock station, no Isaac/arm/physics trial."""
import ast,copy,importlib,io,json,math,sys,unittest
from pathlib import Path
from types import SimpleNamespace as N
from unittest.mock import patch
NAV=Path(__file__).resolve().parents[1];ASSET=NAV.parents[1]/'isaacpjt/amr_arm'
sys.path[:0]=[str(NAV/'scripts'),str(ASSET/'runtime/tests'),str(ASSET/'runtime')]
from drive_contract import effective_configuration,load_runtime,work_reference
from navigation_bridge import AmrBridge
from mecanum_runtime_adapter import MecanumRuntimeAdapter
REFERENCE=dict(station_id='mock_station',position_m=[1.,2.,0.],orientation_wxyz=[1.,0.,0.,0.],frame_id='world',body_frame='root_body',source='software_test_fixture:explicit_mock_station')

class WorkInputs(unittest.TestCase):
 def test_reference_contract_rejects_arm_frame_missing_source_and_wrong_station(self):
  self.assertEqual(work_reference(REFERENCE,'mock_station'),REFERENCE)
  for update in [dict(body_frame='arm_base'),dict(frame_id='map'),dict(source=''),dict(station_id='other'),dict(position_m=[1,2]),dict(orientation_wxyz=[0,0,0,0])]:
   with self.assertRaises((ValueError,KeyError)):work_reference(dict(REFERENCE,**update),'mock_station')
 def test_reference_requires_current_station_and_is_reset_invalidated(self):
  b=object.__new__(AmrBridge);b.station_id=None;b.reset_inhibit=False;b.work_references={};b.reference_inputs={}
  b.reference(N(data=json.dumps(REFERENCE)));self.assertIsNone(b.current_work_reference())
  b.receive_state(N(data=json.dumps(dict(state='WAIT_WORK_PERMIT',station_id='mock_station'))));self.assertEqual(b.current_work_reference(),REFERENCE)
  b.holonomic=True;b.epoch=0;b.lifecycle=io.StringIO();b.invalidate('reset');self.assertIsNone(b.current_work_reference());self.assertEqual(b.reference_inputs,{})
 def test_mode_change_discards_cached_velocity(self):
  b=object.__new__(AmrBridge);b.holonomic=True;b.external_mode='WAIT_WORK_PERMIT';b.last_mode='travel';b.work_requested=False;b.drive_status=None;b.latest=[.1,.2,.1,100.];b.payload_feedback=(True,100.)
  self.assertEqual(b.requested_mode(),'work');self.assertEqual(b.latest,[0.,0.,0.,-100.]);self.assertIsNone(b.payload_feedback)
 def test_profile_reference_is_explicit_and_old_candidate_is_rejected(self):
  _,cfg=effective_configuration(ASSET,dict(work_references={'mock_station':REFERENCE}));self.assertEqual(cfg['work_references']['mock_station'],REFERENCE)
  old=Path('/home/rokey/Codex/Cobot3/output/mecanum_navigation_local_20261214/review_input')
  if old.exists():
   with self.assertRaisesRegex(ValueError,'superseded'):effective_configuration(ASSET,{},old)

class RuntimeGlue(unittest.TestCase):
 def adapter(self):
  import test_work_pose as fixtures
  Drive,Runtime=load_runtime(ASSET);core=sys.modules[Runtime.__module__];cfg,profile=effective_configuration(ASSET,dict(initial_empty=True,floor_z_m=0.));robot=fixtures.PoseRobot();timeline=N(is_playing=lambda:True)
  with patch.object(core,'IsaacWorkHoldAdapter',fixtures.DecisionAdapter):adapter=MecanumRuntimeAdapter.__new__(MecanumRuntimeAdapter);adapter.runtime=Runtime(robot,None,'/Robot',cfg,fixtures.Contacts(),timeline)
  adapter.robot=robot;adapter.profile=profile;adapter.cfg=cfg;adapter.drive=Drive(cfg['base']);adapter.applied_command=[0.,0.,0.];adapter.last=None;adapter.posture_generation=None;adapter.failed=False
  bridge=N(mode='travel',requested_mode=lambda:bridge.mode,current_payload_feedback=lambda:None,travel_posture=None,drive_status=None,current_work_reference=lambda:REFERENCE)
  return adapter,robot,bridge,fixtures
 def test_travel_is_open_and_never_writes_pose_then_work_reference_is_enforced(self):
  a,r,b,f=self.adapter()
  with f.FixtureRuntimeTests.action_module(self):
   a.forward((0.,0.,0.),0.,True,b);self.assertFalse(a.last['travel_permit'])
   ready=round(.25/a.runtime.dt)
   for i in range(1,ready+1):a.forward((0.,0.,0.),i*a.runtime.dt,True,b)
   self.assertTrue(a.last['travel_permit']);a.enforce_work_pose(b);self.assertEqual(r.pose_writes,0)
   b.mode='work'
   for i in range(ready+1,272):
    a.enforce_work_pose(b);a.forward((0.,0.,0.),i*a.runtime.dt,True,b);a.enforce_work_pose(b)
   self.assertTrue(a.last['arm_work_permit']);self.assertTrue(a.runtime.work_fixture.active)
   r.p[2]-=.0007;a.enforce_work_pose(b);self.assertEqual(r.p.tolist(),[1.,2.,0.]);self.assertEqual(b.drive_status['work_pose_hold']['source'],REFERENCE['source']);self.assertFalse(b.drive_status['physical_stability_validation_eligible'])
 def test_missing_reference_blocks_work_without_pose_capture(self):
  a,r,b,f=self.adapter();b.mode='work';b.current_work_reference=lambda:None
  with f.FixtureRuntimeTests.action_module(self):a.forward((0.,0.,0.),0.,True,b)
  self.assertEqual(a.last['decision']['state'],'WAIT_WORK_REFERENCE');self.assertFalse(a.last['arm_work_permit']);self.assertEqual(r.pose_writes,0)
 def test_failed_tick_is_not_reused_as_success(self):
  a,r,b,f=self.adapter()
  with f.FixtureRuntimeTests.action_module(self):
   a.forward((.1,0.,0.),0.,True,b)
   with self.assertRaises(ValueError):a.forward((.1,0.,0.),0.,True,b)
  self.assertTrue(a.failed);self.assertFalse(b.drive_status['travel_permit']);self.assertEqual(a.runtime.last['decision']['state'],'FAULT')
 def test_main_has_post_physics_enforce_before_render_and_observation(self):
  s=(NAV/'tests/navigation_base.py').read_text();ast.parse(s)
  start=s.index('                world.step(render=False)\n                controller.enforce_work_pose')
  enforced=s.index('controller.enforce_work_pose',start);render=s.index('world.render()',enforced);observed=s.index("o=world.get_observations()",enforced)
  self.assertLess(enforced,render);self.assertLess(render,observed)
  self.assertIn("step_hook.prepare_frame(world,task,controller,bridge)",s);self.assertIn("step_hook.step_frame(world,task,controller,bridge,t)",s);self.assertIn('not runtime_failed and world.is_playing()',s)

if __name__=='__main__':unittest.main(verbosity=2)
