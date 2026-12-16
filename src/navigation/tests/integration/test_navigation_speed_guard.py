import sys,unittest
from pathlib import Path
from types import SimpleNamespace as N
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'nav_profile'))
from navigation_speed_guard import NavigationSpeedGuard

class SpeedControl(unittest.TestCase):
    def setup_guard(self):
        self.clock=[0.];self.events=[];self.published=[]
        profile={'cmd_vel_limits':{'linear_m_s':1.5,'angular_rad_s':.6981317008},'command_smoothing':{'linear_accel_decel_m_s2':.3,'linear_jerk_m_s3':1.2}}
        cfg={'position_source':'simulator_ground_truth','navigation_speed_control':{'stage_cruise_mps':1.5,'near_obstacle_mps':.2,'turn_linear_mps':.2,'turn_angular_rps':.4,'turn_threshold_rps':.001,'clearance_margin_m':.3},'isaac_command_profile':profile,'footprint_m':[[.619,.384],[-1.192,-.384]],'stations':[{'approach':[0,20,0]}],'dock_entry':{'linear_mps':.003,'angular_rps':.005},'dock':{'hold_s':.6},'lidar':{'obstacle_range_m':{'value':7.}}}
        node=N(cfg=cfg,pose=[0,0,0],leg=0,v=.2,w=0.,goal_generation=1,event=self.events.append,create_subscription=lambda *a:None,create_publisher=lambda *a:N(publish=self.published.append),get_clock=lambda:N(now=lambda:N(to_msg=lambda:__import__('builtin_interfaces.msg',fromlist=['Time']).Time())))
        grid=N(stamp=0.,blocked={},resolution=.05,origin=[-10,-10])
        guard=N(grid=grid,settings={'additional_latency_s':.5},check=lambda *a:{'blocked':False,'reason':'clear'})
        g=NavigationSpeedGuard(node,guard);return g,node,guard
    def test_physical_stop_and_new_plan_are_both_required(self):
        g,n,guard=self.setup_guard();g.corridor_distance=lambda _:3.
        self.assertEqual(g.forward((1.5,0.),0.),(0.,0.));self.assertEqual(g.phase,'STOPPING')
        g.plan_stamp=100.;self.assertEqual(g.forward((1.5,0.),1.),(0.,0.))
        n.v=0.;g.forward((1.5,0.),2.);g.forward((1.5,0.),2.7)
        self.assertEqual(g.phase,'WAIT_REPLAN')
        g.plan_stamp=2.;self.assertEqual(g.forward((1.5,0.),2.8),(0.,0.))
        g.plan_stamp=100.;self.assertEqual(g.forward((1.5,0.),3.),(0.,0.))
        g.plan_stamp=2.9;self.assertEqual(g.forward((1.5,0.),3.),(.2,0.));self.assertEqual(g.phase,'AVOIDING')
        self.assertEqual(self.events,['normal_obstacle_stop_requested','normal_obstacle_measured_stop','normal_obstacle_fresh_plan_resume'])

    def test_fbr_resumes_without_plan_only_with_fresh_permitted_motion(self):
        _, node, braking = self.setup_guard()
        node.cfg['drive_model'] = 'mecanum_4wd'
        node.cfg['navigation_speed_control']['resume_source'] = 'fbr'
        node.create_subscription = lambda *args: self.fail('FBR subscribed to Nav2 plan')
        node.create_publisher = lambda *args: self.fail('FBR created Nav2 speed limit publisher')
        node.nav_stamp = 0.
        node.runtime_permit = lambda *args: False
        guard = NavigationSpeedGuard(node, braking)
        guard.corridor_distance = lambda _: 3.
        motion = (0., .2, 0.)
        zero = (0., 0., 0.)

        self.assertEqual(guard.forward(motion, 0.), zero)
        self.assertEqual(guard.phase, 'STOPPING')
        self.assertEqual(guard.forward(motion, 1.), zero)
        node.v = 0.
        guard.forward(motion, 2.)
        self.assertEqual(guard.forward(motion, 2.7), zero)
        self.assertEqual(guard.phase, 'WAIT_FBR')

        node.nav_stamp = 2.6
        self.assertEqual(guard.forward(motion, 2.75), zero)  # issued before confirmed stop
        node.nav_stamp = 2.8
        self.assertEqual(guard.forward(motion, 3.1), zero)  # expired
        node.nav_stamp = 3.2
        self.assertEqual(guard.forward(motion, 3.15), zero)  # future stamped
        self.assertEqual(guard.forward(motion, 3.2), zero)  # travel permit withheld
        node.runtime_permit = lambda *args: True
        self.assertEqual(guard.forward(zero, 3.2), zero)  # FBR waiting/yielding
        self.assertEqual(guard.phase, 'WAIT_FBR')

        braking.check = lambda *args: {'blocked': True, 'reason': 'occupied_braking_sweep'}
        self.assertEqual(guard.forward(motion, 3.2), zero)
        braking.check = lambda *args: {'blocked': False, 'reason': 'clear'}
        node.v = .1
        self.assertEqual(guard.forward(motion, 3.2), zero)  # still rolling
        node.v = 0.
        self.assertEqual(guard.forward(motion, 3.2), motion)
        self.assertEqual(guard.phase, 'AVOIDING')
        self.assertEqual(guard.plan_stamp, -1.)
        self.assertEqual(self.events, ['normal_obstacle_stop_requested', 'normal_obstacle_measured_stop',
                                       'normal_obstacle_fresh_fbr_command_resume'])

    def test_speed_limit_zero_is_never_used_to_request_stop(self):
        g,n,guard=self.setup_guard();g.forward((2.,1.),0.)
        self.assertTrue(all(0<m.speed_limit<=100 and m.percentage for m in self.published))
        self.assertEqual(g.details['output'],[.2,.4])
    def test_braking_collision_blocks_even_after_detour_started(self):
        g,n,guard=self.setup_guard();g.forward((1.,0.),0.);g.phase='AVOIDING'
        guard.check=lambda *a:{'blocked':True,'reason':'occupied_braking_sweep'}
        self.assertEqual(g.forward((.2,.1),1.),(0.,0.));self.assertEqual(g.phase,'STOPPING')
    def test_approach_deceleration_and_new_command_reset(self):
        g,n,guard=self.setup_guard();n.pose=[0,19,0]
        self.assertEqual(g.forward((1.5,0.),0.),(.2,0.))
        g.phase='WAIT_REPLAN';n.goal_generation+=1;n.pose=[0,0,0]
        self.assertEqual(g.forward((2.,0.),1.),(1.5,0.));self.assertEqual(g.phase,'CRUISE')
    def test_commissioning_profiles_share_caps_and_preserve_actual_station(self):
        import json,math
        root=Path(__file__).resolve().parents[1]/'config'
        for filename in ['design_cap_low_clear','design_cap_low_obstacle','design_cap_medium_obstacle','design_cap_full_obstacle']:
            c=json.loads((root/(filename+'.json')).read_text())
            drive=c['isaac_command_profile']['cmd_vel_limits'];nav=c['navigation']['controller']
            self.assertEqual(drive['linear_m_s'],1.5);self.assertAlmostEqual(drive['angular_rad_s'],math.radians(40))
            self.assertEqual(nav['max_vel_x'],drive['linear_m_s']);self.assertEqual(nav['max_vel_theta'],drive['angular_rad_s'])
            self.assertEqual(c['stations'][0]['reference_prim'],'/World/Shelves/N0/Slot_4')
            self.assertEqual(c['stations'][0]['dock'],[-1.8,15.8,-math.pi/2])
            self.assertTrue(c['dock_obstacle_guard']['enabled']);self.assertTrue(c['lidar']['enabled'])
            self.assertEqual(c['navigation']['local_costmap']['width'],20)
    def test_startup_map_wait_is_not_a_permanent_detour(self):
        g,n,guard=self.setup_guard();ready_grid=guard.grid;guard.grid=None
        guard.check=lambda *a:{'blocked':True,'reason':'map_not_available'}
        self.assertEqual(g.forward((1.5,0.),0.),(0.,0.));self.assertEqual(g.phase,'CRUISE');self.assertEqual(self.events,[])
        guard.grid=ready_grid;guard.check=lambda *a:{'blocked':False,'reason':'clear'}
        self.assertEqual(g.forward((1.5,0.),1.),(1.5,0.));self.assertEqual(g.phase,'CRUISE')
    def test_reduced_limit_can_restore_configured_ceiling_on_jazzy(self):
        # Actual installed C++ KinematicsHandler probe reproduces the absolute
        # equal-base restore trap; percentages avoid that branch.
        g,n,guard=self.setup_guard();g.publish_limit(.2,0.);g.publish_limit(1.5,1.)
        self.assertTrue(all(x.percentage for x in self.published))
        self.assertAlmostEqual(self.published[0].speed_limit,100*.2/1.5)
        self.assertEqual(self.published[-1].speed_limit,100.)
    def faster_detour(self):
        g,n,guard=self.setup_guard();n.cfg['navigation_speed_control'].update(avoidance_cruise_mps=.5,turn_threshold_rps=.1)
        g=NavigationSpeedGuard(n,guard);g.generation=n.goal_generation;g.phase='AVOIDING'
        return g,n,guard
    def test_clear_detour_uses_its_ceiling_and_stopping_distance(self):
        g,n,guard=self.faster_detour();g.corridor_distance=lambda _:2.8
        checked=[];guard.check=lambda cmd,now: checked.append(cmd) or {'blocked':False}
        self.assertEqual(g.forward((1.5,0),0),(.5,0.))
        self.assertLess(g.details['context_lookahead_m'],2.8)
        self.assertEqual(checked,[(.5,0.)])
        self.assertAlmostEqual(self.published[-1].speed_limit,100*.5/1.5)
    def test_near_obstacle_turn_and_goal_keep_original_slow_caps(self):
        g,n,guard=self.faster_detour();g.corridor_distance=lambda _: .7
        self.assertEqual(g.forward((1.,0),0),(.2,0.))
        g.corridor_distance=lambda _:20.
        self.assertEqual(g.forward((1.,.2),0),(.2,.2))
        n.pose=[0,19.5,0]
        self.assertEqual(g.forward((1.,0),0),(.2,0.))
    def test_faster_detour_still_stops_on_braking_collision_or_missing_map(self):
        for reason in ['occupied_braking_sweep','map_not_available']:
            g,n,guard=self.faster_detour();guard.check=lambda *a:{'blocked':True,'reason':reason}
            self.assertEqual(g.forward((1.,0),0),(0.,0.))
    def test_avoidance_ceiling_survives_internal_goal_generation(self):
        g,n,guard=self.faster_detour();n.right_preference=N(attempted=True);n.goal_generation+=1
        self.assertEqual(g.forward((1.,0),0),(.5,0.));self.assertEqual(g.phase,'AVOIDING')
    def test_avoidance_ceiling_requires_finite_value_within_existing_caps(self):
        for value in [float('nan'),float('inf'),-.1,.1,1.6]:
            g,n,guard=self.setup_guard();n.cfg['navigation_speed_control']['avoidance_cruise_mps']=value
            with self.assertRaises(ValueError):NavigationSpeedGuard(n,guard)
    def test_forward_only_maximum_keeps_lateral_turn_and_near_obstacle_caps(self):
        _, node, braking_guard = self.setup_guard()
        node.cfg['drive_model'] = 'mecanum_4wd'
        node.cfg['isaac_command_profile']['cmd_vel_limits'].update(
            translation_m_s=1., lateral_m_s=1., forward_only_m_s=1.5
        )
        guard = NavigationSpeedGuard(node, braking_guard)
        guard.corridor_distance = lambda _: 20.
        self.assertEqual(guard.forward((1.5, 0., 0.), 0.), (1.5, 0., 0.))
        self.assertEqual(guard.forward((0., 1.5, 0.), 0.), (0., 1., 0.))
        self.assertEqual(guard.forward((1.5, 0., .1), 0.), (.2, 0., .1))
        node.pose = [0., 19.9, 0.]
        self.assertEqual(guard.forward((1.5, 0., 0.), 0.), (.2, 0., 0.))

    def test_invalid_caps_rejected(self):
        g,n,guard=self.setup_guard();n.cfg['navigation_speed_control']['stage_cruise_mps']=-1
        with self.assertRaises(ValueError):NavigationSpeedGuard(n,guard)

if __name__=='__main__':unittest.main()
