"""Safety and Action boundaries for opt-in right passing; no physics claims."""
from concurrent.futures import Future
from pathlib import Path
from types import SimpleNamespace as N
import sys,copy,math,unittest
sys.path[:0]=[str(Path(__file__).resolve().parents[1]/'nav_profile'),str(Path(__file__).resolve().parents[2]/'scripts')]
from right_hand_preference import RightHandPreference,ScanVisibility
from dock_obstacle_guard import Grid
from executor import Executor


def done(value):
 f=Future();f.set_result(value);return f

class RightHandTests(unittest.TestCase):
 def make(self,yaw=0.,obstacles=(),visible=True):
  data=[0]*(400*400);resolution=.1
  for x,y in obstacles:data[int((y+20)/resolution)*400+int((x+20)/resolution)]=254
  origin=N(position=N(x=-20.,y=-20.),orientation=N(x=0.,y=0.,z=0.,w=1.))
  grid=Grid(N(header=N(frame_id='amr_01/odom',stamp=N(sec=10,nanosec=0)),metadata=N(origin=origin,resolution=resolution,size_x=400,size_y=400),data=data))
  cfg={'robot_id':'amr_01','position_source':'simulator_ground_truth','max_pose_age_s':.3,'stations':[{'approach':[20*math.cos(yaw),20*math.sin(yaw),yaw]}],'footprint_m':[[.619,.384],[.619,-.384],[-1.192,-.384],[-1.192,.384]],'reservation':{'center_bounds_m':[-18,18,-18,18]},'navigation':{'local_costmap':{'footprint_padding':.3}},'right_hand_preference':{'global_map_resolution_m':.15,'entry_body_lengths':2.,'goal_buffer_body_lengths':2.,'visibility_sample_m':.5,'recheck_sim_s':.5}}
  node=N(cfg=cfg,pose=[0.,0.,yaw],leg=0)
  visibility=N(details={'actual_scan':10.},snapshots=lambda now:[1],point_clear=lambda *a:visible)
  helper=RightHandPreference(node,N(grid=grid),visibility);return helper,node,grid
 def test_right_is_robot_relative_for_opposing_headings(self):
  a,na,_=self.make(math.pi/2);b,nb,_=self.make(-math.pi/2)
  aa=a.choose(10.,8.);bb=b.choose(10.,8.)
  self.assertGreater(aa[0],0.);self.assertLess(bb[0],0.)
  self.assertEqual(na.cfg['stations'][0]['approach'],[20*math.cos(math.pi/2),20.,math.pi/2])
  self.assertTrue(a.details['candidate_sides']['left']['clear'])
 def test_right_obstacle_falls_back_even_when_left_is_clear(self):
  h,n,g=self.make(obstacles=[(5.,-1.3)]);original=copy.deepcopy(n.cfg['stations']);self.assertIsNone(h.choose(10.,8.))
  self.assertTrue(h.details['candidate_sides']['left']['clear']);self.assertFalse(h.details['candidate_sides']['right']['collision_free']);self.assertFalse(h.active);self.assertEqual(n.cfg['stations'],original)
 def test_missing_lidar_evidence_is_not_free_space(self):
  h,_,_=self.make(visible=False);self.assertIsNone(h.choose(10.,8.));self.assertTrue(h.attempted)
 def test_old_or_future_grid_cannot_select_right(self):
  for stamp in [9.,10.1]:
   h,_,g=self.make();g.stamp=stamp;self.assertIsNone(h.choose(10.,8.))
 def test_insufficient_distance_keeps_original_goal(self):
  h,n,_=self.make();n.cfg['stations'][0]['approach']=[4.,0.,0.];self.assertIsNone(h.choose(10.,3.))
 def test_new_obstacle_abandons_right_route(self):
  h,n,g=self.make();self.assertIsNotNone(h.choose(10.,8.));g.blocked[187].append(250);g.blocked[187].sort()
  self.assertFalse(h.remaining_clear(10.1));self.assertEqual(h.abandon('occupied'),n.cfg['stations'][0]['approach']);self.assertFalse(h.active)
 def test_nan_is_never_converted_to_free_ray(self):
  m=N(angle_min=-math.pi,angle_increment=math.pi/180,ranges=[math.nan]*361,range_min=.05,range_max=64.)
  self.assertFalse(ScanVisibility.point_clear([1.,0.],[(m,0.,0.,0.)],.05));m.ranges[180]=2.;self.assertTrue(ScanVisibility.point_clear([1.,0.],[(m,0.,0.,0.)],.05));m.ranges[180]=.5;self.assertFalse(ScanVisibility.point_clear([1.,0.],[(m,0.,0.,0.)],.05))
 def test_local_segment_does_not_extend_to_distant_facility(self):
  h,n,_=self.make(obstacles=[(7.,-1.3)]);h.settings['max_passing_body_lengths']=3.
  self.assertIsNotNone(h.choose(10.,8.));self.assertLessEqual(h.targets[-1][0],3*1.811+1e-6)
 def test_invalid_geometry_settings_rejected(self):
  h,n,g=self.make();n.cfg['right_hand_preference']['max_passing_body_lengths']=2.
  with self.assertRaises(ValueError):RightHandPreference(n,N(grid=g),h.visibility)
 def harness(self):
  h,n,_=self.make();h.choose(10.,8.)
  node=N(right_preference=h,goal_generation=2,state='NAVIGATING',goal_handle=None,nav_pending=False,nav_terminal=False,cancel_info={},nav_goal_purpose='RIGHT',events=[],sent=[])
  node.event=node.events.append;node.send_navigation_pose=lambda pose,purpose:node.sent.append((pose,purpose));node.fail=lambda why:setattr(node,'state','FAULT');return node,h
 def test_redirect_waits_for_action_terminal_not_cancel_ack(self):
  n,h=self.harness();h.pending={'pose':h.targets[0][:],'purpose':'RIGHT'};n.now_s=lambda:10.
  Executor.canceled_response(n,done(N(goals_canceling=[1])),2);self.assertEqual(n.sent,[])
  Executor.arrived(n,done(N(status=5,result=N(error_code=0,error_msg=''))),2);self.assertEqual(n.sent,[])
  from safety import DockHold
  n.redirect_hold=DockHold();n.v=.2;n.w=0.;n.cfg={'dock_entry':{'linear_mps':.003,'angular_rps':.005},'dock':{'hold_s':.6}}
  Executor.continue_navigation_redirect(n,10.);self.assertEqual(n.sent,[])
  n.v=0.;Executor.continue_navigation_redirect(n,11.);self.assertEqual(n.sent,[])
  Executor.continue_navigation_redirect(n,11.7);self.assertEqual(len(n.sent),1);self.assertEqual(n.state,'NAVIGATING');self.assertNotIn('approach_arrived',n.events)
 def test_intermediate_success_does_not_dock_and_restores_original(self):
  n,h=self.harness();ok=done(N(status=4,result=N(error_code=0,error_msg='')))
  Executor.arrived(n,ok,2);self.assertEqual(n.sent[-1][1],'RIGHT');self.assertEqual(n.state,'NAVIGATING')
  Executor.arrived(n,ok,2);self.assertEqual(n.sent[-1],(h.node.cfg['stations'][0]['approach'],'ORIGINAL'));self.assertNotIn('amr_arrived_docked',n.events)
  n.nav_goal_purpose='ORIGINAL';Executor.arrived(n,ok,2);self.assertEqual(n.state,'DOCKING')
 def test_external_cancel_blocks_late_detour_resend(self):
  n,h=self.harness();h.pending={'pose':h.targets[0][:],'purpose':'RIGHT'};n.now_s=lambda:10.;n.nav_cmd=(.2,0.);n.request_nav_cancel=lambda:None
  Executor.cancel_move(n,'external');Executor.arrived(n,done(N(status=5,result=N(error_code=0,error_msg=''))),2);self.assertEqual(n.sent,[]);self.assertIsNone(h.pending);self.assertFalse(h.active);self.assertEqual(n.state,'CANCELING')
 def test_old_result_cannot_advance_right_route(self):
  n,h=self.harness();Executor.arrived(n,done(N(status=4,result=N(error_code=0,error_msg=''))),1);self.assertEqual(n.sent,[]);self.assertEqual(h.index,0)
 def test_failed_local_waypoint_returns_to_original_only_after_measured_stop(self):
  n,h=self.harness();n.now_s=lambda:10.;n.request_nav_cancel=lambda:None
  n.redirect_navigation=lambda pose,purpose:Executor.redirect_navigation(n,pose,purpose)
  n.v=.2;n.w=0.;n.cfg={'dock_entry':{'linear_mps':.003,'angular_rps':.005},'dock':{'hold_s':.6}}
  Executor.arrived(n,done(N(status=6,result=N(error_code=208,error_msg='blocked'))),2)
  self.assertEqual(n.sent,[]);self.assertEqual(h.pending['purpose'],'ORIGINAL');self.assertFalse(h.active)
  Executor.continue_navigation_redirect(n,10.);self.assertEqual(n.sent,[])
  n.v=0.;Executor.continue_navigation_redirect(n,11.);self.assertEqual(n.sent,[])
  Executor.continue_navigation_redirect(n,11.7);self.assertEqual(n.sent[-1][1],'ORIGINAL');self.assertEqual(n.state,'NAVIGATING')

 def test_pending_redirect_cannot_swallow_aborted_original_goal(self):
  n,h=self.harness();h.pending={'pose':h.targets[0][:],'purpose':'RIGHT'}
  Executor.arrived(n,done(N(status=6,result=N(error_code=208,error_msg='original failed'))),2)
  self.assertEqual(n.sent,[]);self.assertEqual(n.state,'FAULT')
 def test_waypoint_tf_error_keeps_fault_and_does_not_restart(self):
  n,h=self.harness();Executor.arrived(n,done(N(status=6,result=N(error_code=102,error_msg='TF unavailable'))),2)
  self.assertEqual(n.sent,[]);self.assertEqual(n.state,'FAULT')
 def test_unsolicited_waypoint_cancel_cannot_restart_original_goal(self):
  n,h=self.harness();Executor.arrived(n,done(N(status=5,result=N(error_code=0,error_msg=''))),2)
  self.assertEqual(n.sent,[]);self.assertEqual(n.state,'FAULT')

if __name__=='__main__':unittest.main()
