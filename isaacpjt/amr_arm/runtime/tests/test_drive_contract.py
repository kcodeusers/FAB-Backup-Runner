"""Small software regression checks; no Isaac execution or physical validation."""
import copy
import json
import math
from pathlib import Path
import sys
from types import SimpleNamespace as N, ModuleType
import unittest
from unittest.mock import patch
import numpy as np
A=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(A/'runtime'))
from drive_config import DriveModel,twist3
from mecanum_contract import wheel_rates,body_twist
from core import RobotRuntime,StationaryWindow,VectorShaper
CFG=json.loads((A/'config/robot.json').read_text())

class Controller:
    def __init__(self,n):self.kp=np.zeros(n);self.kd=np.full(n,5.);self.max=np.full(n,22.9)
    def get_gains(self):return self.kp.copy(),self.kd.copy()
    def set_gains(self,kps,kds,save_to_usd=False):
        assert not save_to_usd
        self.kp=np.array(kps);self.kd=np.array(kds)
    def set_max_efforts(self,values,joint_indices):self.max[joint_indices]=values

class Robot:
    def __init__(self):
        self.dof_names=CFG['base']['drive_joint_names']+[n+'_suspension' for n in ('FL','FR','RL','RR')]+CFG['arm']['joint_names']
        self.control=Controller(len(self.dof_names));self.q=np.zeros(len(self.dof_names));self.q[-6:]=CFG['arm']['travel_candidate_rad'];self.dq=np.zeros_like(self.q)
        self.velocity=np.zeros(3);self.actions=[]
    def get_articulation_controller(self):return self.control
    def get_joint_positions(self):return self.q.copy()
    def get_joint_velocities(self):return self.dq.copy()
    def get_linear_velocity(self):return self.velocity.copy()
    def get_angular_velocity(self):return np.zeros(3)
    def get_world_pose(self):return np.array([0.,0.,.1]),np.array([1.,0.,0.,0.])
    def apply_action(self,action):self.actions.append(action)

class Force:
    def __init__(self,robot,timeline,stage,path,provider,outputs,cfg):self.provider=provider;self.io=outputs;self.travel=True;self.arm=False;self.state='TRAVEL';self.ticks=0
    def activate(self,physics_authorised):assert physics_authorised
    def tick(self,mode):
        self.provider.read_observation()
        self.ticks+=1;self.io.travel=self.travel;self.io.arm=self.arm
        return {'decision':{'state':self.state}}

class ContractTests(unittest.TestCase):
    def runtime(self):
        r=Robot()
        cfg=copy.deepcopy(CFG);cfg['base']['ride_height_policy']['travel_suspension_clamps_closed_required']=False;cfg['work_pose_hold']['enabled']=False
        with patch('core.IsaacWorkHoldAdapter',Force):u=RobotRuntime(r,None,'/Robot',cfg,None,None,floor_z_m=.1)
        return u,r
    def action_module(self):
        m=ModuleType('isaacsim.core.utils.types');m.ArticulationAction=lambda **kw:N(**kw)
        return patch.dict(sys.modules,{'isaacsim.core.utils.types':m})
    def test_joint_order_and_forward_lateral_yaw_signs(self):
        m=DriveModel(CFG['base'])
        for v,sign in [((.1,0,0),(1,1,1,1)),((0,.1,0),(-1,1,1,-1)),((0,0,.1),(-1,1,-1,1))]:
            np.testing.assert_array_equal(np.sign(m.wheel_rates(v)),sign)
            np.testing.assert_allclose(m.body_twist(m.wheel_rates(v)),v,atol=1e-12)
        self.assertAlmostEqual(m.radius,.1016);self.assertAlmostEqual((m.track+m.wheelbase)/2,.615)
    def test_old_public_functions_and_runtime_matrix_agree(self):
        m=DriveModel(CFG['base'])
        for v in ((.1,-.2,.3),(0.,0.,0.),(-.1,.2,-.3)):
            np.testing.assert_allclose(wheel_rates(*v),m.wheel_rates(v))
            np.testing.assert_allclose(body_twist(wheel_rates(*v)),v,atol=1e-12)
    def test_invalid_geometry_order_or_feedback_rejected(self):
        for key,value in [('wheel_radius_m',0),('track_m',float('nan')),('wheelbase_m',float('inf')),('drive_joint_names',CFG['base']['drive_joint_names'][::-1])]:
            b=copy.deepcopy(CFG['base']);b[key]=value
            with self.assertRaises(ValueError):DriveModel(b)
        m=DriveModel(CFG['base'])
        with self.assertRaises(ValueError):m.body_twist([1.,2.])
        with self.assertRaises(ValueError):m.wheel_rates((0.,float('nan'),0.))
        self.assertEqual(twist3((.2,.3)),(.2,0.,.3))
    def test_vector_shaper_bounds_and_malformed_input(self):
        s=VectorShaper(CFG['runtime'],CFG['runtime']['physics_dt_s']);last=np.zeros(3)
        for _ in range(700):
            v=s.step((10.,10.,10.));self.assertLessEqual(np.linalg.norm(v[:2]),CFG['runtime']['limits']['translation_speed_m_s']+1e-9)
            acc=np.array([a.acceleration for a in s.axes]);self.assertLessEqual(np.linalg.norm(acc[:2]),.3+1e-9)
            self.assertLessEqual(np.linalg.norm((acc-last)[:2])/CFG['runtime']['physics_dt_s'],.3+1e-9);last=acc
        with self.assertRaises(ValueError):s.step((1.,2.))
        np.testing.assert_array_equal(s.step((0.,0.,0.),fault=True),np.zeros(3))
    def test_outer_loop_can_apply_exactly_one_action(self):
        u,r=self.runtime();u.command(0.,.1,0.,0.)
        with self.action_module():result=u.step(0.,apply_action=False)
        self.assertEqual(u.force.ticks,1);self.assertEqual(r.actions,[])
        self.assertEqual(len(u.last_action.joint_velocities),4)
        self.assertGreater(result['command_twist_SI'][1],0.)
        r.apply_action(u.last_action);self.assertEqual(len(r.actions),1)
    def test_denied_travel_does_not_accumulate_a_hidden_ramp(self):
        u,r=self.runtime();u.force.travel=False
        with self.action_module():
            for i in range(120):u.command(.5,0.,0.,i*u.dt);result=u.step(i*u.dt)
            np.testing.assert_array_equal(result['command_twist_SI'],[0.,0.,0.])
            u.force.travel=True;u.command(.5,0.,0.,120*u.dt);result=u.step(120*u.dt)
        self.assertLess(result['command_twist_SI'][0],1e-5)
    def test_work_brake_retained_during_disturbance_fault_and_unlocking(self):
        u,r=self.runtime();u.request_mode('work');u.force.travel=False
        with self.action_module():
            u.step(0.);self.assertFalse(u.braked)
            n=round(.25/u.dt)
            for i in range(1,n+1):
                u.step(i*u.dt)
            self.assertTrue(u.braked)
            anchor=u.brake_positions.copy();r.velocity[0]=.02;u.force.state='FAULT';u.step((n+1)*u.dt)
            self.assertTrue(u.braked);np.testing.assert_array_equal(u.brake_positions,anchor)
            u.request_mode('travel');u.force.state='UNLOCKING';u.step((n+2)*u.dt);self.assertTrue(u.braked)
            r.velocity[0]=0.;u.force.state='TRAVEL';u.force.travel=True;u.step((n+3)*u.dt)
        self.assertFalse(u.braked)
        np.testing.assert_array_equal(r.control.get_gains()[0][u.wi],0.)
        np.testing.assert_array_equal(r.control.get_gains()[1][u.wi], CFG['runtime']['wheel_drive_gains']['travel'][1])

    def test_vector_norm_reaches_cardinal_limit_and_preserves_envelope_at_direction_changes(self):
        dt = CFG['runtime']['physics_dt_s']
        runtime = copy.deepcopy(CFG['runtime'])
        runtime['limits'].pop('forward_only_speed_m_s', None)
        runtime['limits']['translation_speed_m_s'] = .5
        shaper = VectorShaper(runtime, dt)
        last_acc = np.zeros(2)
        for target, expected in (((.5, 0., 0.), (.5, 0.)),
                                 ((0., .5, .35), (0., .5)),
                                 ((.5, .5, -.35), (.5/math.sqrt(2),)*2),
                                 ((-.5, 0., 0.), (-.5, 0.)), ((0., 0., 0.), (0., 0.))):
            for _ in range(1600):
                velocity = shaper.step(target)
                acc = np.array([axis.acceleration for axis in shaper.axes[:2]])
                self.assertLessEqual(np.linalg.norm(velocity[:2]), .5+1e-9)
                self.assertLessEqual(np.linalg.norm(acc), .3+1e-9)
                self.assertLessEqual(np.linalg.norm(acc-last_acc)/dt, .3+1e-9)
                last_acc = acc
            np.testing.assert_allclose(velocity[:2], expected, atol=1e-7)

    def test_forward_speed_and_maneuver_limit_survive_direction_changes(self):
        dt = CFG['runtime']['physics_dt_s']
        shaper = VectorShaper(CFG['runtime'], dt)
        drive = DriveModel(CFG['base'])
        last_acceleration = np.zeros(3)
        diagonal = 1. / math.sqrt(2)
        for request, expected in (
            ((1.5, 0., 0.), (1.5, 0., 0.)),
            ((1., 1., 0.), (diagonal, diagonal, 0.)),
            ((1.5, 0., 0.), (1.5, 0., 0.)),
            ((1.5, 0., .35), (1., 0., .35)),
            ((0., -1.5, 0.), (0., -1., 0.)),
            ((-1.5, 0., 0.), (-1., 0., 0.)),
            ((0., 0., 0.), (0., 0., 0.)),
        ):
            for _ in range(4000):
                output = shaper.step(request)
                vx, vy, yaw = output
                maximum = 1.5 if vx > 0. and vy == 0. and yaw == 0. else 1.
                self.assertLessEqual(math.hypot(vx, vy), maximum + 1e-9)
                self.assertLessEqual(max(abs(drive.wheel_rates(output))), CFG['runtime']['wheel_max_rad_s'])
                acceleration = np.array([axis.acceleration for axis in shaper.axes])
                self.assertLessEqual(np.linalg.norm(acceleration[:2]), .3 + 1e-9)
                self.assertLessEqual(np.linalg.norm(acceleration[:2] - last_acceleration[:2]) / dt, .3 + 1e-9)
                last_acceleration = acceleration
            np.testing.assert_allclose(output, expected, atol=1e-7)

    def test_stationary_window_rejects_returning_motion_and_expires_on_gap(self):
        dt = 1/240
        window = StationaryWindow(.25, dt)
        for i in range(61):
            x = .01 * math.sin(math.pi*i/60)
            window.observe(i*dt, np.array([x, 0., 0.]), np.array([1., 0., 0., 0.]),
                           np.zeros(6), (0., 0., 0.))
            if i < 60:
                self.assertFalse(window.latest['valid'])
        self.assertTrue(window.latest['valid'])
        self.assertGreater(window.latest['linear_speed_m_s'], .005)
        window.observe(.3, np.zeros(3), np.array([1., 0., 0., 0.]), np.zeros(6), (0., 0., 0.))
        self.assertFalse(window.latest['valid'])
    def test_posture_contract_and_height_do_not_move_the_robot(self):
        u,r=self.runtime();q=r.q.copy();u.set_travel_posture(CFG['arm']['joint_names'],q[-6:])
        self.assertTrue(u.read_observation().arm_stowed);self.assertAlmostEqual(u.read_observation().z_error_m,0.)
        with self.assertRaises(ValueError):u.set_travel_posture(CFG['arm']['joint_names'][::-1],q[-6:])
        np.testing.assert_array_equal(r.q,q);self.assertEqual(r.actions,[])
    def test_duplicate_step_rejected_without_second_force_write(self):
        u,r=self.runtime()
        with self.action_module():
            u.step(0.)
            with self.assertRaises(ValueError):u.step(0.)
        self.assertEqual(u.force.ticks,1);self.assertFalse(u.io.travel);self.assertFalse(u.io.arm)

class HeightHoldTests(unittest.TestCase):
    def observation(self,t=0.,**changes):
        from work_modes import Observation
        fields=dict(time_s=t,stamp_s=t,linear_speed_m_s=0.,angular_speed_rad_s=0.,z_error_m=0.,roll_rad=0.,pitch_rad=0.,
          support_contact=(True,)*4,clamp_open=(True,)*4,clamp_closed=(False,)*4,clamp_error=(False,)*4,suspension_slip=(False,)*4,
          power_ok=True,vehicle_restraint_confirmed=True,arm_active=False,arm_stowed=True,pose_valid=True,
          tool_and_payload_supported=True,simulation_model=True,allow_unvalidated_simulation=True)
        fields.update(changes);return Observation(**fields)
    def acquired(self):
        from work_modes import WorkMode
        m=WorkMode(hold_travel=True)
        self.assertFalse(m.step('travel',self.observation()).travel_permit)
        self.assertEqual(m.step('travel',self.observation(.6)).clamp_command,'close')
        d=m.step('travel',self.observation(.7,clamp_open=(False,)*4,clamp_closed=(True,)*4))
        self.assertEqual(d.state,'TRAVEL_HOLD');self.assertTrue(d.travel_permit);self.assertFalse(d.arm_work_permit)
        return m
    def test_travel_keeps_clamps_closed_after_acquisition(self):
        m=self.acquired();d=m.step('travel',self.observation(.8,linear_speed_m_s=.1,vehicle_restraint_confirmed=False,clamp_open=(False,)*4,clamp_closed=(True,)*4))
        self.assertTrue(d.travel_permit);self.assertEqual(d.clamp_command,'close');self.assertFalse(d.arm_work_permit)
    def test_sagged_initial_pose_is_not_accepted_as_nominal(self):
        from work_modes import WorkMode
        m=WorkMode(hold_travel=True)
        for t in (0.,.6,1.2):
            d=m.step('travel',self.observation(t,z_error_m=-.002))
            self.assertFalse(d.travel_permit);self.assertFalse(d.arm_work_permit);self.assertNotEqual(d.clamp_command,'open')
    def test_lost_closure_during_travel_faults_and_retains(self):
        m=self.acquired();d=m.step('travel',self.observation(.8,clamp_open=(False,)*4,clamp_closed=(True,True,False,True)))
        self.assertEqual(d.state,'FAULT');self.assertFalse(d.travel_permit);self.assertEqual(d.clamp_command,'retain')
    def test_arm_operation_still_requires_work_mode(self):
        m=self.acquired();d=m.step('work',self.observation(.8,clamp_open=(False,)*4,clamp_closed=(True,)*4))
        self.assertFalse(d.travel_permit)
        for t in (1.4,1.5):d=m.step('work',self.observation(t,clamp_open=(False,)*4,clamp_closed=(True,)*4))
        self.assertTrue(d.arm_work_permit);self.assertFalse(d.travel_permit)
    def test_payload_mass_does_not_change_height_reference(self):
        from work_modes import FiniteClampForce
        f=FiniteClampForce();f.compute([0.]*4,[0.]*4,[True]*4,True)
        result=f.compute([-.000025]*4,[0.]*4,[True]*4,True)
        self.assertEqual(result['reference_q_m'],[0.]*4)
        self.assertTrue(all(v>0 for v in result['joint_effort_N']))
        self.assertFalse(any(result['holding_force_cap_exceeded']))

class IntegrationEdgeTests(unittest.TestCase):
    runtime=ContractTests.runtime
    action_module=ContractTests.action_module

    def moving(self):
        u,r=self.runtime()
        with self.action_module():
            for i in range(24):u.command(.2,.1,.1,i*u.dt);u.step(i*u.dt)
        self.assertGreater(max(abs(u.last_action.joint_velocities)),0.)
        return u,r

    def test_mode_change_discards_previous_motion_and_requires_fresh_input(self):
        u,r=self.moving();u.request_mode('work');u.request_mode('travel')
        self.assertFalse(u.io.travel);self.assertFalse(u.io.arm)
        with self.action_module():result=u.step(24*u.dt)
        self.assertFalse(result['command_valid']);np.testing.assert_array_equal(u.last_action.joint_velocities,np.zeros(4))
        u.command(0.,.1,0.,25*u.dt)
        with self.action_module():result=u.step(25*u.dt)
        self.assertTrue(result['command_valid']);self.assertGreater(result['command_twist_SI'][1],0.)

    def test_timeout_clears_shaper_and_wheel_request(self):
        u,r=self.moving()
        with self.action_module():result=u.step(u.last_command+CFG['runtime']['cmd_timeout_s']+u.dt)
        self.assertFalse(result['command_valid']);np.testing.assert_array_equal(result['command_twist_SI'],[0.,0.,0.])
        self.assertTrue(all(a.velocity==0. and a.acceleration==0. for a in u.shaper.axes))
        self.assertFalse(math.isfinite(u.last_command))

    def test_invalid_command_and_future_stamp_cannot_revive(self):
        for values in [(float('nan'),0.,0.,0.),(0.,0.,0.,float('inf')),('bad',0.,0.,0.)]:
            u,r=self.moving();self.assertFalse(u.command(*values))
            with self.action_module():result=u.step(24*u.dt)
            np.testing.assert_array_equal(result['command_twist_SI'],[0.,0.,0.])
        u,r=self.runtime();u.command(.1,0.,0.,10.)
        with self.action_module():
            u.step(0.);result=u.step(10.)
        self.assertFalse(result['command_valid']);np.testing.assert_array_equal(u.last_action.joint_velocities,np.zeros(4))

    def test_provider_exception_replaces_old_action_and_latches_runtime_fault(self):
        u,r=self.moving()
        with self.action_module(),patch.object(u.force,'tick',side_effect=RuntimeError('contact read failed')):
            with self.assertRaisesRegex(RuntimeError,'contact read failed'):u.step(24*u.dt,apply_action=False)
        np.testing.assert_array_equal(u.last_action.joint_velocities,np.zeros(4))
        self.assertEqual(u.last['decision']['state'],'FAULT');self.assertFalse(u.io.travel);self.assertFalse(u.io.arm)
        with self.action_module():
            with self.assertRaisesRegex(RuntimeError,'fault latched'):u.step(25*u.dt)

    def test_wheel_apply_failure_attempts_zero_action_with_live_handles(self):
        u,r=self.runtime();u.timeline=N(is_playing=lambda:True);r.handles_initialized=True
        calls=[]
        def apply(action):
            calls.append(action)
            if len(calls)==1:raise RuntimeError('wheel action failed')
        r.apply_action=apply;u.command(.1,0.,0.,0.)
        with self.action_module():
            with self.assertRaisesRegex(RuntimeError,'wheel action failed'):u.step(0.)
        self.assertEqual(len(calls),2);np.testing.assert_array_equal(calls[-1].joint_velocities,np.zeros(4))
        self.assertFalse(u.last['travel_permit'])

    def test_failed_tick_preserves_existing_finite_brake_anchor(self):
        u,r=self.runtime();u.force.travel=False;u.request_mode('work')
        n=round(.25/u.dt)
        with self.action_module():
            for i in range(n+1):
                u.step(i*u.dt)
        anchor=u.brake_positions.copy()
        with self.action_module(),patch.object(u.force,'tick',side_effect=RuntimeError('failure')):
            with self.assertRaises(RuntimeError):u.step((n+1)*u.dt,apply_action=False)
        self.assertTrue(u.braked);np.testing.assert_array_equal(u.last_action.joint_positions,anchor)
        np.testing.assert_array_equal(u.last_action.joint_velocities,np.zeros(4))

    def test_clamp_and_pose_settings_reach_the_model(self):
        from isaac_force_adapter import IsaacWorkHoldAdapter
        cfg=copy.deepcopy(CFG);cfg['work_pose_hold']['work_support_model']='physical_clamps';settings=cfg['work_hold_candidate']
        settings['finite_force_model_sensitivity'].update(stiffness_N_m=1e6,damping_Ns_m=1000.,max_force_N=900.)
        settings['pose_gate_initial_proposals'].update(settle_s=.7,z_error_m=.0001,body_linear_speed_m_s=.002)
        adapter=IsaacWorkHoldAdapter(None,None,None,'/Robot',None,None,cfg)
        self.assertEqual((adapter.clamp.k,adapter.clamp.c,adapter.clamp.cap),(1e6,1000.,900.))
        o=HeightHoldTests().observation(linear_speed_m_s=.003)
        self.assertEqual(adapter.mode.step('work',o).state,'STOPPING')
        self.assertEqual(adapter.mode.z_limit,.0001);self.assertEqual(adapter.mode.settle_s,.7)

    def test_invalid_physics_assumptions_rejected_before_activation(self):
        from work_modes import FiniteClampForce,WorkMode
        from isaac_force_adapter import IsaacWorkHoldAdapter
        for value in (0.,-1.,float('nan'),float('inf')):
            with self.assertRaises(ValueError):FiniteClampForce(k=value)
            with self.assertRaises(ValueError):WorkMode(z_limit=value)
        cfg=copy.deepcopy(CFG);cfg['work_hold_candidate']['finite_force_model_sensitivity']['max_force_N']=1801.
        with self.assertRaises(ValueError):IsaacWorkHoldAdapter(None,None,None,'/Robot',None,None,cfg)

if __name__=='__main__':unittest.main(verbosity=2)
