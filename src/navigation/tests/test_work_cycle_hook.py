"""Actual ArmHook class with SDK/CV init omitted; no arm plan or physics execution."""
import ast,importlib.util,json,sys,time,unittest,tempfile
from pathlib import Path
from types import SimpleNamespace as N
from unittest.mock import patch
import numpy as np
NAV=Path(__file__).resolve().parents[1];REPO=NAV.parents[1]
sys.path[:0]=[str(NAV/'scripts'),str(NAV/'tests')]
import test_work_pose_integration as pose_tests
from scene_contract import resolve_scene


def hook_class():
 source=REPO/'isaacpjt/scenarios/integration_1st/isaac/integrated_main.py';tree=ast.parse(source.read_text());cls=next(n for n in tree.body if isinstance(n,ast.ClassDef)and n.name=='ArmHook')
 env=dict(NB=N(MECANUM=True),A=N(survey=''),np=np,time=time,json=json,log=lambda *a:None)
 exec(compile(ast.Module(body=[cls],type_ignores=[]),str(source),'exec'),env)
 return env['ArmHook']

class HookGuard(unittest.TestCase):
 def ready(self):
  adapter,robot,bridge,fixture=pose_tests.RuntimeGlue().adapter();bridge.mode='work'
  # A fresh window is also needed after the fixture moves to the reference.
  ready_tick=round((2*adapter.runtime.stationary_window.span+.5)/adapter.runtime.dt)+8
  with fixture.FixtureRuntimeTests.action_module(self):
   for i in range(1,ready_tick):adapter.forward((0.,0.,0.),i*adapter.runtime.dt,True,bridge)
  self.assertTrue(adapter.runtime.io.arm)
  bridge.arm_work_permitted=lambda now:adapter.runtime.io.arm
  hook=hook_class()();hook.ready=True;hook.adapter=adapter;hook.runtime=adapter.runtime;hook.bridge=bridge;hook.travel_pose_confirmed=True;hook.q_drive=adapter.runtime.travel_posture.copy();hook.send=lambda *a,**k:None
  return hook,adapter,robot,bridge,fixture,ready_tick
 def frame(self,hook,a,b,f,i):
  now=i*a.runtime.dt
  with f.FixtureRuntimeTests.action_module(self):a.forward((0.,0.,0.),now,True,b);hook.step_frame(None,None,None,b,now)
 def test_every_phase_and_intermediate_idle_retain_cycle_and_reject_departure(self):
  h,a,r,b,f,i=self.ready();seen=[]
  phases=['observe','plan_move','wait_move','move','hold_move','wait_vision','wait_plan','play:approach','play:insert','play:grasp','play:lift','play:withdraw','play:transfer','play:shelf_insert','play:lower','play:release','play:hand_out','stow','future_phase']
  def start(cmd):h.require_work_guard();h.job=dict(cid='job',op='load',stage='observe')
  def step():h.require_work_guard();seen.append(h.job['stage']);r.p[2]-=.0005
  h.start=start;h.step=step;h.queue=[dict(id='job',op='load_one')]
  for offset,phase in enumerate(phases):
   if h.job is not None:h.job['stage']=phase
   self.frame(h,a,b,f,i+offset);self.assertTrue(a.runtime.work_cycle_active);self.assertFalse(a.runtime.request_mode('travel'));self.assertTrue(a.runtime.work_fixture.active);np.testing.assert_array_equal(r.p,[1.,2.,0.])
  h.job=None;h.idle_since=time.time()-1000;self.frame(h,a,b,f,i+len(phases));self.assertTrue(a.runtime.work_cycle_active);self.assertTrue(a.runtime.work_fixture.active)
  self.assertEqual(len(seen),len(phases))
 def test_stow_reply_waits_for_support_and_explicit_completion(self):
  h,a,r,b,f,i=self.ready();replies=[];h.reply=lambda cid,**kw:replies.append((cid,kw));h.job=dict(cid='stow1',op='stow',info={});a.begin_work_cycle(a.runtime.last['time_s'],b)
  a.execute_arm_step('stow',lambda:h.finish(ok=True),a.runtime.last['time_s'],b)
  self.assertEqual(replies,[]);self.assertIsNotNone(h.pending_cycle_completion);self.assertFalse(a.runtime.request_mode('travel'))
  self.frame(h,a,b,f,i);self.assertEqual(replies,[]);self.assertTrue(a.runtime.work_cycle_active)
  b.current_payload_feedback=lambda:True
  self.frame(h,a,b,f,i+1);self.assertEqual(replies,[('stow1',dict(ok=True))]);self.assertFalse(a.runtime.work_cycle_active)
 def test_direct_arm_and_attachment_updates_are_rejected(self):
  h,a,r,b,f,i=self.ready()
  for call in [lambda:h.apply(np.zeros(6),0.),lambda:h.start({}),lambda:h.step(),lambda:h.play(),lambda:h.kinematic('pod',True),lambda:h.on_attach('pod')]:
   with self.assertRaisesRegex(RuntimeError,'outside execute_arm_step'):call()
 def test_legacy_body_capture_and_idle_path_are_unreachable(self):
  h=hook_class()();h.robot=N(get_world_pose=lambda:self.fail('captured root pose'));h.braked=True
  h.brake(True);h.hold_base()
  with self.assertRaisesRegex(RuntimeError,'v5 hook requires'):h(None,None,None,None)
 def test_io_heartbeat_is_serviced_without_arm_permission(self):
  h=hook_class()();h.ready=True;h.node=object();h.job=dict(cid='job',stage='wait_plan');sent=[];h.send=lambda *a,**k:sent.append((a,k));h.beat=0.;calls=[]
  world=N(is_playing=lambda:True);unit=N(io=N(arm=False));bridge=N(travel_posture=None);controller=N(runtime_adapter=N(runtime=unit))
  with patch.dict(sys.modules,{'rclpy':N(spin_once=lambda *a,**k:calls.append('spin'))}):h.prepare_frame(world,None,controller,bridge)
  self.assertEqual(calls,['spin']);self.assertEqual(sent[0][0],('job',));self.assertEqual(sent[0][1],dict(alive='wait_plan'))
 def test_failed_callback_latches_fault_and_retains_fixture(self):
  h,a,r,b,f,i=self.ready();h.queue=[dict(id='bad',op='load_one')];h.start=lambda cmd:(_ for _ in ()).throw(ValueError('arm callback failed'))
  with self.assertRaisesRegex(ValueError,'arm callback failed'):self.frame(h,a,b,f,i)
  self.assertTrue(a.runtime.work_fixture.active);self.assertFalse(a.runtime.io.arm);self.assertIsNotNone(a.runtime.runtime_fault)

class ExternalArmResult(unittest.TestCase):
 def executor(self):
  source=REPO/'isaacpjt/scenarios/integration_1st/integration/executor_load.py';tree=ast.parse(source.read_text());cl=next(n for n in tree.body if isinstance(n,ast.ClassDef)and n.name=='LoadExecutor');env=dict(E=N(Executor=object),json=json)
  exec(compile(ast.Module(body=[cl],type_ignores=[]),str(source),'exec'),env)
  n=object.__new__(env['LoadExecutor']);n.state='ARM_HOLD';n.holonomic=True;n.drive_status=dict(work_cycle_active=True,work_phase='play');n.now_s=lambda:1.;n.runtime_permit=lambda *args:True;n.fail=lambda reason:setattr(n,'failure',reason);n.record_arm_done=lambda info:setattr(n,'recorded',info);return n
 def test_action_success_alone_cannot_release_active_work_cycle(self):
  n=self.executor();n.arm_done(dict(op='load',success=True));self.assertFalse(hasattr(n,'recorded'));n.drive_status.update(work_cycle_active=False,work_phase='cycle_complete');n.runtime_permit=lambda *args:False;n.finish_pending_arm_result();self.assertFalse(hasattr(n,'recorded'));n.runtime_permit=lambda *args:True;n.finish_pending_arm_result();self.assertEqual(n.recorded,dict(op='load',success=True))
 def test_stow_failure_does_not_produce_departure_reply(self):
  n=self.executor();n.arm_done(dict(op='unload',success=True,stowed=False));self.assertEqual(n.failure,'external_arm_work_or_stow_failed');self.assertFalse(hasattr(n,'recorded'))

class ScenePairing(unittest.TestCase):
 def test_dual_pair_preserves_team_markers_without_work_pose_inference(self):
  cfg=json.loads((NAV/'tests/config/mecanum_dual_startup.json').read_text());scene=resolve_scene(REPO,cfg)
  self.assertTrue(scene['wrapper'].endswith('fab_practice_fabmover_dual.usda'));self.assertTrue(scene['map_yaml'].endswith('fabmover_map_dual.yaml'));self.assertEqual(cfg['work_references'],{});self.assertEqual(cfg['test_mode'],'startup_only');self.assertEqual(cfg['stations'][0]['role'],'startup_observation_only_not_a_work_port')
 def test_integration_prepare_reuses_local_mecanum_and_never_starts_children(self):
  path=REPO/'isaacpjt/scenarios/integration_1st/tools/run_integrated_trial.py';spec=importlib.util.spec_from_file_location('prepare_v5',path);m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
  with tempfile.TemporaryDirectory() as d:
   out=Path(d)/'prepared';args=['launcher','--trial',str(path.parents[1]/'integration/check_LST10.json'),'--output',str(out),'--prepare-only']
   with patch.object(sys,'argv',args),patch.object(m.subprocess,'Popen',side_effect=AssertionError('Unexpected child in preparation')):self.assertEqual(m.main(),0)
   cfg=json.loads((out/'profile/config/smoke.json').read_text());readiness=json.loads((out/'integration_readiness.json').read_text());self.assertEqual(cfg['drive_model'],'mecanum_4wd');self.assertIsNone(cfg['physics_candidate']);self.assertTrue(cfg['asset_runtime']['source_snapshot']);self.assertTrue((out/'profile/drive_contract.py').is_file());self.assertEqual(readiness['missing_work_references'],['tool3_LST10']);self.assertFalse(readiness['agreed_travel_posture'])
 def test_integration_launch_is_blocked_before_children_when_references_are_missing(self):
  path=REPO/'isaacpjt/scenarios/integration_1st/tools/run_integrated_trial.py';spec=importlib.util.spec_from_file_location('blocked_v5',path);m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
  with tempfile.TemporaryDirectory() as d:
   args=['launcher','--trial',str(path.parents[1]/'integration/check_LST10.json'),'--output',str(Path(d)/'trial')]
   with patch.object(sys,'argv',args),patch.object(m.subprocess,'Popen',side_effect=AssertionError('Unexpected child before reference approval')):
    with self.assertRaises(SystemExit)as error:m.main()
   self.assertEqual(error.exception.code,2)
 def test_explicit_missing_scene_and_conflicting_floor_rejected(self):
  with self.assertRaises(ValueError):resolve_scene(REPO,dict(scene=dict(wrapper='missing.usda')))
  with self.assertRaises(ValueError):resolve_scene(REPO,dict(floor_prim='/World/OtherFloor'))

if __name__=='__main__':unittest.main(verbosity=2)
