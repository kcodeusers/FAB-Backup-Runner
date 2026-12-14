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
from core import RobotRuntime,VectorShaper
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
        cfg=copy.deepcopy(CFG);cfg['base']['ride_height_policy']['travel_suspension_clamps_closed_required']=False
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
            v=s.step((10.,10.,10.));self.assertLessEqual(np.linalg.norm(v[:2]),.5+1e-9)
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
            u.step(0.);self.assertTrue(u.braked)
            anchor=u.brake_positions.copy();r.velocity[0]=.02;u.force.state='FAULT';u.step(u.dt)
            self.assertTrue(u.braked);np.testing.assert_array_equal(u.brake_positions,anchor)
            u.request_mode('travel');u.force.state='UNLOCKING';u.step(2*u.dt);self.assertTrue(u.braked)
            r.velocity[0]=0.;u.force.state='TRAVEL';u.force.travel=True;u.step(3*u.dt)
        self.assertFalse(u.braked)
        np.testing.assert_array_equal(r.control.get_gains()[0][u.wi],0.)
        np.testing.assert_array_equal(r.control.get_gains()[1][u.wi],5.)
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

if __name__=='__main__':unittest.main(verbosity=2)
