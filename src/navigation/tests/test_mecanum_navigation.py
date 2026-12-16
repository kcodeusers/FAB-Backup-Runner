"""Local software contracts only. No physics stepping, arm or camera control."""
import ast,copy,importlib.util,json,math,os,sys,tempfile,unittest
from pathlib import Path
from types import SimpleNamespace as N
from unittest.mock import patch
import numpy as np
NAV=Path(__file__).resolve().parents[1];ASSET=NAV.parents[1]/'isaacpjt/amr_arm'
sys.path[:0]=[str(NAV/'scripts'),str(NAV/'tests/nav_profile')]
from drive_contract import effective_configuration,load_runtime
CANDIDATE=os.environ.get('MECANUM_CANDIDATE_ROOT') or str(ASSET)
def configuration():
 p=json.loads((NAV/'tests/nav_profile/config/smoke.json').read_text());p.update(json.loads((NAV/'tests/config/mecanum_local_ports.json').read_text()))
 return effective_configuration(ASSET,p,CANDIDATE)

class Configuration(unittest.TestCase):
 def test_main_configuration_works_without_legacy_keys(self):
  cfg,p=effective_configuration(ASSET,{})
  self.assertNotIn('command_smoothing',cfg['base'])
  self.assertEqual(cfg['base']['drive_joint_names'],['FL_wheel_joint','FR_wheel_joint','RL_wheel_joint','RR_wheel_joint'])
  self.assertEqual(cfg['runtime']['physics_dt_s'],1/120)
  self.assertEqual(p['isaac_command_profile']['command_smoothing']['control_period_s'],1/120)
  self.assertEqual(p['dock_obstacle_guard']['limiter_period_s'],1/120)
  limits = p['isaac_command_profile']['cmd_vel_limits']
  self.assertAlmostEqual(limits['forward_only_m_s'], 1.5)
  self.assertAlmostEqual(limits['linear_m_s'], 1.5)
  self.assertAlmostEqual(limits['lateral_m_s'], 1.0)
  self.assertAlmostEqual(limits['translation_m_s'], 1.0)
  self.assertEqual(p['translation_speed_policy'],'vector_norm')
 def test_local_v4_api_is_available_without_old_pr33(self):
  _,p=effective_configuration(ASSET,{})
  self.assertFalse(p['asset_runtime']['candidate'])
  Drive,Runtime=load_runtime(p['asset_runtime']['root']);self.assertTrue(callable(Drive));self.assertTrue(hasattr(Runtime,'set_work_reference'))
 def test_old_contact_candidate_rejected_and_limits_cannot_increase(self):
  with self.assertRaises(ValueError):effective_configuration(ASSET,{'physics_candidate':'cylinder_mesh_d500'})
  with self.assertRaises(ValueError):effective_configuration(ASSET,{'mecanum_limits':{'translation_speed_m_s':1.5}})
  with self.assertRaises(ValueError):effective_configuration(ASSET,{'mecanum_limits':{'forward_only_speed_m_s':1.6}})
 def test_dual_foup_profile_keeps_lower_forward_and_maneuver_limits(self):
  base = json.loads((NAV/'tests/config/mecanum_local_ports.json').read_text())
  base.update(json.loads((NAV/'tests/config/dual_tool3_s1_one_foup.json').read_text()))
  _, profile = effective_configuration(ASSET, base)
  self.assertEqual(profile['isaac_command_profile']['cmd_vel_limits']['linear_m_s'], .2)
  self.assertEqual(profile['isaac_command_profile']['cmd_vel_limits']['translation_m_s'], .2)
  self.assertEqual(profile['navigation']['controller']['max_vel_x'], .2)
  self.assertEqual(profile['navigation']['local_costmap']['width'], 6)
  self.assertEqual(profile['dock_control']['max_linear_mps'], .04)
 def test_lateral_dwb_and_effective_limits(self):
  _,p=configuration();c=p['navigation']['controller'];self.assertLess(c['min_vel_y'],0);self.assertGreater(c['max_vel_y'],0);self.assertGreater(c['acc_lim_y'],0);self.assertLess(c['decel_lim_y'],0);self.assertGreater(c['vy_samples'],1);self.assertLessEqual(c['max_vel_theta'],.35)
 @unittest.skipUnless(CANDIDATE,'Set MECANUM_CANDIDATE_ROOT to explicitly review PR33 source')
 def test_shared_four_wheel_signs_and_inverse(self):
  cfg,p=configuration();Drive,_=load_runtime(p['asset_runtime']['root']);drive=Drive(cfg['base'])
  np.testing.assert_array_equal(np.sign(drive.wheel_rates((0,.1,0))),[-1,1,1,-1])
  for v in [(0,0,0),(.1,0,0),(0,.1,0),(.1,.1,0),(.1,-.1,.1),(0,0,-.1)]:np.testing.assert_allclose(drive.body_twist(drive.wheel_rates(v)),v,atol=1e-12)

class HolonomicContracts(unittest.TestCase):
 @classmethod
 def setUpClass(cls):
  import rclpy
  cls.rclpy=rclpy;rclpy.init()
 @classmethod
 def tearDownClass(cls):cls.rclpy.try_shutdown()
 def node(self):
  from executor import Executor
  root=tempfile.TemporaryDirectory();self.addCleanup(root.cleanup);path=Path(root.name);_,cfg=configuration();p=path/'config.json';p.write_text(json.dumps(cfg));n=Executor(path,config_path=p);self.addCleanup(n.destroy_node);self.addCleanup(n.log.close);self.clock=[1.];n.now_s=lambda:self.clock[0];n.cmd_pub=N(publish=lambda m:setattr(self,'last_cmd',(m.linear.x,m.linear.y,m.angular.z)));n.obstacle_guard=N(check=lambda *a:dict(blocked=False));n.navigation_speed_guard=None
  return n
 def observe(self,n,t,pose=None,vx=0.,vy=0.,w=0.,travel=False,work=False):
  self.clock[0]=t;n.odom_buffer.append((t,pose or [0.,0.,0.],math.hypot(vx,vy),w,vx,vy));n.drive_status=dict(stamp=t,robot_id=n.cfg['robot_id'],travel_permit=travel,arm_work_permit=work)
  n.stationary_buffer.append((t,dict(valid=True,frame_id='world',sample_end_s=t,
                                     linear_speed_m_s=math.hypot(vx,vy),angular_speed_rad_s=abs(w))))
  n.tick()
 def test_docking_uses_current_window_sample_not_instantaneous_odom(self):
  n=self.node(); n.v,n.w=.1,.05
  n.stationary_buffer.append((1.,dict(valid=True,frame_id='world',sample_end_s=1.,
                                      linear_speed_m_s=.001,angular_speed_rad_s=.001)))
  n.stationary_buffer.append((1.1,dict(valid=False,frame_id='world',sample_end_s=1.1)))
  self.assertEqual(n.dock_motion(1.05),(.001,.001))
  self.assertEqual(n.dock_motion(1.1),(math.inf,math.inf))
  self.assertEqual(n.dock_motion(10.),(math.inf,math.inf))
 def test_linear_y_bridge_and_executor_are_preserved(self):
  from navigation_bridge import AmrBridge
  from executor import Executor
  msg=N(linear=N(x=.1,y=-.2),angular=N(z=.05));b=N(reset_inhibit=False,holonomic=True);AmrBridge.command(b,msg);self.assertEqual(b.latest[:3],[.1,-.2,.05])
  n=N(holonomic=True,now_s=lambda:1.,fail=lambda *a:self.fail('valid command rejected'));Executor.nav_command(n,msg);self.assertEqual(n.nav_cmd,(.1,-.2,.05))
 def test_nonfinite_command_is_not_clamped_to_maximum(self):
  from navigation_speed_guard import NavigationSpeedGuard
  n=self.node();g=NavigationSpeedGuard(n,N(settings={'additional_latency_s':.5},grid=None))
  for c in [(float('nan'),0,0),(0,float('nan'),0),(0,0,float('nan'))]:self.assertEqual(g.forward(c,1.),(0.,0.,0.))
 def test_final_publisher_and_cancel_zero_have_three_axes(self):
  n=self.node();n.state='NAVIGATING';n.nav_cmd=(.1,.2,.05);n.nav_stamp=1.;self.observe(n,1.,travel=True);self.assertEqual(self.last_cmd,(.1,.2,.05))
  n.cancel_move('test');self.observe(n,1.05,travel=True);self.assertEqual(self.last_cmd,(0.,0.,0.))
 def test_missing_travel_permit_blocks_motion(self):
  n=self.node();n.state='NAVIGATING';n.nav_cmd=(.1,.2,.05);n.nav_stamp=1.;self.observe(n,1.);self.assertEqual(self.last_cmd,(0.,0.,0.))

 def test_dock_and_egress_correction_pass_through_obstacle_and_travel_checks(self):
  n = self.node()
  n.cfg['dock_control']['fine_position_m'] = .05
  n.dock_approach_refined = True
  checked = []
  blocked = True

  def check(command, now):
   checked.append(command)
   return dict(blocked=blocked)

  n.obstacle_guard = N(check=check)
  station = n.cfg['stations'][0]
  for i, (state, key) in enumerate((('DOCKING', 'dock'), ('UNDOCKING', 'approach'))):
   with self.subTest(state=state):
    n.state = state
    x, y, yaw = station[key]
    pose = [x + .03 * math.sin(yaw), y - .03 * math.cos(yaw), yaw]
    blocked = True
    self.observe(n, 1. + i, pose, travel=True)
    self.assertGreater(checked[-1][1], 0.)
    self.assertEqual(self.last_cmd, (0., 0., 0.))
    blocked = False
    self.observe(n, 1.05 + i, pose, travel=True)
    self.assertEqual(self.last_cmd, checked[-1])
    self.observe(n, 1.1 + i, pose, travel=False)
    self.assertEqual(self.last_cmd, (0., 0., 0.))

 def test_drive_permit_stamp_uses_published_clock_nanoseconds(self):
  from navigation_bridge import AmrBridge

  clock, status = [], []
  unused = N(publish=lambda message: None)
  bridge = N(ns='amr_01', heartbeat_pub=None, holonomic=True, reset_inhibit=False,
             clock_pub=N(publish=clock.append), status_pub=N(publish=status.append),
             odom_pub=unused, tf_pub=unused, travel_pub=unused, arm_permit_pub=unused,
             drive_status=dict(travel_permit=True, arm_work_permit=False))
  observation = dict(position=[0, 0, 0], orientation=[1, 0, 0, 0],
                     linear_velocity=[0, 0, 0], angular_velocity=[0, 0, 0])
  AmrBridge.publish(bridge, 1.0000000005, observation, (0., 0., 0.), 1)
  stamp = clock[0].clock
  published = json.loads(status[0].data)['stamp']
  self.assertEqual(published, (stamp.sec * 1_000_000_000 + stamp.nanosec) / 1_000_000_000)
 def test_docking_waits_for_fresh_work_permission_before_mock_arm(self):
  n=self.node();n.state='DOCKING';n.dock_approach_refined=True;target=n.cfg['stations'][0]['dock'];hold=n.cfg.get('dock_entry',n.cfg['dock'])['hold_s']
  self.observe(n,1.,target,travel=True);self.observe(n,1.+hold+.1,target,travel=True)
  self.assertEqual(n.state,'WAIT_WORK_PERMIT');self.assertIsNone(n.arm_started);self.assertNotIn('amr_arrived_docked',[e['event']for e in n.events])
  self.observe(n,2.+hold,target,work=True);self.assertEqual(n.state,'ARM_HOLD');self.assertIsNotNone(n.arm_started)
  self.observe(n,2.1+hold,target,work=False);self.assertEqual(n.state,'FAULT');self.assertEqual(self.last_cmd,(0.,0.,0.))
 def test_work_hold_alignment_keeps_dock_waiting_for_permit(self):
  from test_work_pose_integration import REFERENCE, RuntimeGlue

  node = self.node()
  adapter, robot, bridge, fixtures = RuntimeGlue().adapter()
  robot.p = np.asarray(REFERENCE['position_m']) + [.007, 0., 0.]
  bridge.mode = 'work'
  node.state = 'WAIT_WORK_PERMIT'
  node.cfg['stations'][0]['dock'] = [*REFERENCE['position_m'][:2], 0.]
  dt = adapter.runtime.dt
  window_steps = round(adapter.runtime.stationary_window.span / dt)

  def tick_with_runtime_status(now):
   status = dict(bridge.drive_status, stamp=now, robot_id=node.cfg['robot_id'])
   node.runtime_status(N(data=json.dumps(status)))
   node.odom_buffer.append((now, [*robot.p[:2], 0.], 0., 0., 0., 0.))
   self.clock[0] = now
   node.tick()

  with fixtures.FixtureRuntimeTests.action_module(self):
   for frame in range(window_steps + 2):
    now = 1. + frame * dt
    adapter.forward((0., 0., 0.), now, True, bridge)
   self.assertTrue(adapter.runtime.work_fixture.active)
   self.assertFalse(bridge.drive_status['arm_work_permit'])
   tick_with_runtime_status(now)
   self.assertEqual(node.state, 'WAIT_WORK_PERMIT')
   self.assertEqual(self.last_cmd, (0., 0., 0.))

   settle_steps = math.ceil(adapter.cfg['work_hold_candidate']['pose_gate_initial_proposals']['settle_s'] / dt)
   for frame in range(window_steps + 2, window_steps + settle_steps + 3):
    now = 1. + frame * dt
    adapter.forward((0., 0., 0.), now, True, bridge)
   self.assertTrue(bridge.drive_status['arm_work_permit'])
   tick_with_runtime_status(now)
   self.assertEqual(node.state, 'ARM_HOLD')
   self.assertEqual(self.last_cmd, (0., 0., 0.))

 def test_backend_goal_waits_for_travel_permit_without_advancing_leg(self):
  n=self.node();n.cfg['egress_to_approach']=False;sent=[];n.send_navigation_pose=lambda *args:sent.append(args)
  n.send_goal();self.assertEqual(n.state,'WAIT_TRAVEL_PERMIT');self.assertEqual(sent,[])
  self.observe(n,1.,travel=True);self.assertEqual(n.state,'NAVIGATING');self.assertEqual(n.leg,0);self.assertEqual(len(sent),1)
 def test_mock_departure_waits_then_advances_once(self):
  n=self.node();n.cfg['egress_to_approach']=False;n.state='WAIT_DEPARTURE';n.arm_reply=dict(done=True,travel_posture=True,load_valid=True);n.departure_time=0.;target=n.cfg['stations'][0]['dock'];sent=[];n.send_navigation_pose=lambda *args:sent.append(args)
  self.observe(n,1.,target,work=True);self.assertEqual(n.state,'WAIT_TRAVEL_PERMIT');self.assertEqual(n.leg,0)
  self.observe(n,1.1,target,travel=True);self.assertEqual(n.leg,1);self.assertEqual(n.state,'NAVIGATING');self.assertEqual(len(sent),1)
 def test_lateral_measured_speed_prevents_docking(self):
  n=self.node();n.state='DOCKING';n.dock_approach_refined=True;target=n.cfg['stations'][0]['dock']
  self.observe(n,1.,target,vy=.1,travel=True);self.observe(n,5.,target,vy=.1,travel=True);self.assertEqual(n.state,'DOCKING');self.assertIsNone(n.arm_started)
 def test_actual_dwb_launch_contains_lateral_parameters(self):
  import yaml,shutil
  with tempfile.TemporaryDirectory() as d:
   root=Path(d);(root/'config').mkdir();run=root/'run';run.mkdir();_,cfg=configuration();(root/'config/smoke.json').write_text(json.dumps(cfg));shutil.copy2(NAV/'tests/nav_profile/navigation.launch.py',root/'navigation.launch.py');sp=importlib.util.spec_from_file_location('mecanum_launch',root/'navigation.launch.py');m=importlib.util.module_from_spec(sp);sp.loader.exec_module(m)
   with patch.dict(os.environ,{'AMR_RUN_DIR':str(run)}):m.generate_launch_description()
   server=yaml.safe_load((run/'nav2.yaml').read_text())[cfg['robot_id']]['controller_server']['ros__parameters'];self.assertEqual(server['min_y_velocity_threshold'],server['min_x_velocity_threshold']);actual=server['FollowPath'];self.assertLess(actual['min_vel_y'],0);self.assertGreater(actual['max_vel_y'],0);self.assertGreater(actual['vy_samples'],1)

class SweptFootprint(unittest.TestCase):
 def guard(self,obstacle,measured=(0,0,0)):
  from dock_obstacle_guard import DockObstacleGuard,Grid
  _,cfg=configuration();cfg['footprint_m']=[[-.2,-.2],[.2,-.2],[.2,.2],[-.2,.2]];n=N(cfg=cfg,pose=[0.,0.,0.],forward_v=measured[0],lateral_v=measured[1],w=measured[2]);g=object.__new__(DockObstacleGuard);g.node=n;g.settings=cfg['dock_obstacle_guard'];g.base=cfg['isaac_command_profile'];g.period=g.settings['limiter_period_s'];g.footprint=cfg['footprint_m'];g.input_error=None
  size=120;res=.05;data=[0]*(size*size)
  if obstacle is not None:
   x,y=obstacle;i=int((x+3)/res);j=int((y+3)/res);data[j*size+i]=254
  g.grid=Grid(N(header=N(frame_id=cfg['robot_id']+'/odom',stamp=N(sec=1,nanosec=0)),metadata=N(resolution=res,size_x=size,size_y=size,origin=N(position=N(x=-3.,y=-3.),orientation=N(x=0.,y=0.,z=0.,w=1.))),data=data));return g
 def test_side_braking_request_detected(self):
  g=self.guard((0,.5));self.assertFalse(g.check((0,0,0),1.)['blocked']);self.assertTrue(g.check((0,.25,0),1.)['blocked'])
 def test_measured_sideways_momentum_is_checked_even_with_zero_request(self):self.assertTrue(self.guard((0,.5),(0,.25,0)).check((0,0,0),1.)['blocked'])
 def test_diagonal_and_opposite_side_detected(self):
  self.assertTrue(self.guard((.4,.4)).check((.25,.25,0),1.)['blocked']);self.assertTrue(self.guard((0,-.5)).check((0,-.25,0),1.)['blocked'])
 def test_clear_diagonal_and_invalid_command(self):
  self.assertFalse(self.guard(None).check((.1,.1,.05),1.)['blocked']);self.assertTrue(self.guard(None).check((0,float('nan'),0),1.)['blocked'])

class AdditionalBoundaries(unittest.TestCase):
 def test_payload_feedback_expires_and_work_entry_discards_previous_reply(self):
  from navigation_bridge import AmrBridge
  import time
  b=object.__new__(AmrBridge);b.payload_feedback=(True,time.monotonic());b.feedback_age_s=.5
  self.assertTrue(b.current_payload_feedback());b.payload_feedback=(True,time.monotonic()-1.);self.assertFalse(b.current_payload_feedback())
  b.payload_feedback=(True,time.monotonic());b.work_requested=False;b.external_mode='WAIT_WORK_PERMIT';b.drive_status=None
  self.assertEqual(b.requested_mode(),'work');self.assertIsNone(b.payload_feedback)
 def test_arm_work_permission_freshness_and_reset(self):
  from navigation_bridge import AmrBridge
  b=object.__new__(AmrBridge);b.drive_status=dict(arm_work_permit=True,time_s=1.);b.reset_inhibit=False
  self.assertTrue(b.arm_work_permitted(1.1));self.assertFalse(b.arm_work_permitted(1.3));b.reset_inhibit=True;self.assertFalse(b.arm_work_permitted(1.1))
 def test_reset_inhibit_revokes_published_permissions(self):
  from navigation_bridge import AmrBridge
  b=object.__new__(AmrBridge);b.ns='amr_01';b.holonomic=True;b.reset_inhibit=True;b.drive_status=dict(travel_permit=True,arm_work_permit=True,time_s=1.);b.clock_pub=None;b.heartbeat_pub=None
  values={}
  for key in ('odom_pub','tf_pub','status_pub','travel_pub','arm_permit_pub'):setattr(b,key,N(publish=lambda msg,key=key:values.update({key:msg})))
  o=dict(position=[0.,0.,0.],orientation=[1.,0.,0.,0.],linear_velocity=[0.,0.,0.],angular_velocity=[0.,0.,0.])
  b.publish(1.,o,[0.,0.,0.],1);self.assertFalse(values['travel_pub'].data);self.assertFalse(values['arm_permit_pub'].data);self.assertTrue(json.loads(values['status_pub'].data)['reset_inhibit'])
 def test_dispatch_geometry_reader_uses_runtime_without_policy_changes(self):
  sys.path.insert(0,str(NAV.parents[0]/'dispatch'))
  from fbr_nav.robot_model import load_robot
  m = load_robot()
  limits = json.loads((ASSET/'config/robot.json').read_text())['runtime']['limits']
  self.assertLessEqual(m.v_max, limits['translation_speed_m_s'])
  self.assertEqual(m.w_max, .35);self.assertEqual(m.acc_w, .2)
 def test_legacy_arm_hook_is_blocked_before_stage_or_arm_init(self):
  tree=ast.parse((NAV/'tests/navigation_base.py').read_text());fn=next(x for x in tree.body if isinstance(x,ast.FunctionDef) and x.name=='run')
  with tempfile.TemporaryDirectory() as d:
   ns=dict(MECANUM=True,a=N(run_dir=Path(d)))
   exec(compile(ast.Module(body=[fn],type_ignores=[]),'<actual run>','exec'),ns)
   with self.assertRaisesRegex(RuntimeError,'Legacy arm'):ns['run'](object())
 def test_controller_reset_discards_runtime_before_rebinding(self):
  tree=ast.parse((NAV/'tests/navigation_base.py').read_text());cl=next(x for x in tree.body if isinstance(x,ast.ClassDef) and x.name=='PracticeController')
  class Base:
   def __init__(self,*a):pass
  ns=dict(MECANUM=True,BaseController=Base,trial_profile={});exec(compile(ast.Module(body=[cl],type_ignores=[]),'<actual Controller>','exec'),ns)
  c=ns['PracticeController']([4,5,6,7]);old=object();c.runtime_adapter=old;c.reset();self.assertIsNone(c.runtime_adapter);self.assertEqual(c.applied_command,[0.,0.,0.])

class EvidenceAudit(unittest.TestCase):
 def test_all_three_command_axes_and_vector_are_audited(self):
  spec=importlib.util.spec_from_file_location('verify_mecanum',NAV/'tests/verify_empty_trial.py');m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m);_,cfg=configuration();profile=cfg['isaac_command_profile']
  def check(command):return m.command_envelope([dict(t=1+i/240,valid=True,shaped=list(command)) for i in range(5)],profile,True)
  metrics,ok=check((0.,.1,0.));self.assertTrue(ok);self.assertEqual(len(metrics['max_normal_command_acceleration']),3)
  self.assertTrue(check((0.,1.,0.))[1])
  self.assertTrue(check((1.5,0.,0.))[1])
  for command in [(0.,0.,.4),(0.,1.01,0.),(.8,.8,0.),(1.5,0.,.01),(-1.1,0.,0.),(0.,0.),(0.,float('nan'),0.)]:self.assertFalse(check(command)[1])

class OuterAction(unittest.TestCase):
 def test_selected_runtime_defers_wheel_action_and_fault_zero(self):
  import mecanum_runtime_adapter as m
  class Runtime:
   def __init__(self,*a,**kw):self.requested=np.zeros(3);self.shaper=N(step=lambda *a,**kw:setattr(self,'zeroed',kw.get('fault')));self.last_action=object();self.calls=[]
   def request_mode(self,mode):self.mode=mode
   def invalidate_command(self,reason,reset_shaper=True):self.requested=np.zeros(3);self.shaper.step((0.,0.,0.),fault=reset_shaper)
   def command(self,*args):self.requested=np.array(args[:3])
   def step(self,now,apply_action=True):self.calls.append((now,apply_action));return {'command_twist_SI':self.requested.tolist()}
  robot=N(applied=0,apply_action=lambda action:setattr(robot,'applied',robot.applied+1));bridge=N(requested_mode=lambda:'travel',current_payload_feedback=lambda:None,travel_posture=None,drive_status=None)
  with patch.object(m,'load_runtime',return_value=(lambda *a:object(),Runtime)):
   a=m.MecanumRuntimeAdapter(robot,None,'robot',{'base':{}},{'asset_runtime':{'root':'explicit'},'floor_z_m':0},None,None);act=a.forward((.1,.2,.03),1.,True,bridge);self.assertEqual(a.runtime.calls,[(1.,False)]);self.assertEqual(robot.applied,0);robot.apply_action(act);self.assertEqual(robot.applied,1)
   a.forward((1,1,1),2.,False,bridge);self.assertTrue(a.runtime.zeroed);self.assertEqual(a.applied_command,[0.,0.,0.])

if __name__=='__main__':unittest.main(verbosity=2)
