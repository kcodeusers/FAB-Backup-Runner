"""Software-only ideal-fixture contract tests; no actual load/PhysX validation."""
import copy
from dataclasses import asdict
import sys
import unittest
from unittest.mock import patch
from pathlib import Path
import numpy as np
A=Path(__file__).resolve().parents[2];sys.path.insert(0,str(A/'runtime'))
from work_pose import WorkPoseFixture
from work_modes import WorkMode
from core import RobotRuntime
import test_drive_contract as legacy_cases
CFG=legacy_cases.CFG
Robot=legacy_cases.Robot

class PoseRobot(Robot):
    def __init__(self):
        super().__init__();self.p=np.array([1.001,2.001,-.0007]);self.orientation=np.array([1.,0.,0.,0.]);self.pose_writes=0
    def get_world_pose(self):return self.p.copy(),self.orientation.copy()
    def set_world_pose(self,position,orientation):self.p=np.asarray(position).copy();self.orientation=np.asarray(orientation).copy();self.pose_writes+=1
    def set_joint_positions(self,values,joint_indices):self.q[joint_indices]=values
    def set_joint_velocities(self,values,joint_indices):self.dq[joint_indices]=values
    def set_linear_velocity(self,value):self.velocity=np.array(value)
    def set_angular_velocity(self,value):pass

class Contacts:
    prim_paths=['/Robot/links/'+n+'_roller_0' for n in ('FL','FR','RL','RR')]
    def get_contact_force_matrix(self,dt):return np.array([[[0.,0.,200.]]]*4)

class DecisionAdapter:
    def __init__(self,robot,timeline,stage,path,provider,outputs,cfg):
        self.provider=provider;self.io=outputs;self.mode=WorkMode(require_work_pose=True,work_support_model=cfg['work_pose_hold']['work_support_model'])
    def activate(self,physics_authorised):assert physics_authorised
    def tick(self,request):
        d=self.mode.step(request,self.provider.read_observation())
        self.io.set_travel_permit(d.travel_permit);self.io.set_arm_work_permit(d.arm_work_permit)
        if d.clamp_command in ('open','close'):self.io.request_clamps(d.clamp_command)
        return {'decision':asdict(d)}

class FixtureTests(unittest.TestCase):
    def fixture(self):return WorkPoseFixture(copy.deepcopy(CFG['work_pose_hold']))
    def reference(self,f):return f.set_reference('existing_station',[1.,2.,0.],[1.,0.,0.,0.],'team_station_file:entry')
    def test_reference_required_and_never_captured_from_current_pose(self):
        f=self.fixture();r=PoseRobot();before=r.p.copy()
        report=f.align_when_stopped(r,.005,.005,True,False)
        self.assertEqual(report['state'],'WAIT_WORK_REFERENCE');self.assertFalse(f.active)
        np.testing.assert_array_equal(r.p,before);self.assertEqual(r.pose_writes,0)
    def test_large_docking_error_does_not_teleport_the_robot(self):
        f=self.fixture();self.reference(f);r=PoseRobot();r.p[0]=3.
        report=f.align_when_stopped(r,.005,.005,True,False)
        self.assertEqual(report['state'],'WAIT_DOCK_ALIGNMENT');self.assertEqual(r.pose_writes,0)
    def test_alignment_waits_for_stop_and_stowed_arm(self):
        f=self.fixture();self.reference(f);r=PoseRobot();r.velocity[0]=.1
        self.assertEqual(f.align_when_stopped(r,.005,.005,True,False)['state'],'WAIT_STOP')
        r.velocity[:]=0.
        self.assertEqual(f.align_when_stopped(r,.005,.005,False,False)['state'],'WAIT_ARM_STOWED');self.assertEqual(r.pose_writes,0)
    def test_stopped_alignment_uses_explicit_reference_and_preserves_arm(self):
        f=self.fixture();self.reference(f);r=PoseRobot();q=r.q.copy();dq=r.dq.copy()
        report=f.align_when_stopped(r,.005,.005,True,False)
        self.assertTrue(report['active']);self.assertTrue(report['verified'])
        np.testing.assert_array_equal(r.p,[1.,2.,0.]);np.testing.assert_array_equal(r.orientation,[1.,0.,0.,0.])
        np.testing.assert_array_equal(r.q,q);np.testing.assert_array_equal(r.dq,dq)
    def test_imposed_one_and_four_carrier_like_offsets_share_same_target(self):
        f=self.fixture();self.reference(f);r=PoseRobot();f.align_when_stopped(r,.005,.005,True,False)
        for imposed_sag in (.000175,.000701):
            r.p+=np.array([.001,-.001,-imposed_sag]);r.velocity[0]=.001
            self.assertFalse(f.report(r)['verified']);f.enforce(r)
            np.testing.assert_array_equal(r.p,[1.,2.,0.]);np.testing.assert_array_equal(r.velocity,[0.,0.,0.])
        self.assertFalse(f.report(r)['physical_stability_validated'])
    def test_active_reference_cannot_be_retargeted(self):
        f=self.fixture();self.reference(f);r=PoseRobot();f.align_when_stopped(r,.005,.005,True,False)
        self.assertFalse(self.reference(f))
        with self.assertRaises(RuntimeError):f.set_reference('other',[1.01,2.,0.],[1.,0.,0.,0.],'team_other')
        np.testing.assert_array_equal(f.reference['position'],[1.,2.,0.])
    def test_release_clears_reference_and_does_not_reposition_travelling_base(self):
        f=self.fixture();self.reference(f);r=PoseRobot();f.align_when_stopped(r,.005,.005,True,False);f.release()
        r.p[2]=-.0007;writes=r.pose_writes;f.enforce(r)
        self.assertIsNone(f.reference);self.assertEqual(r.pose_writes,writes);self.assertEqual(r.p[2],-.0007)
    def test_failed_readback_cannot_claim_work_hold(self):
        f=self.fixture();self.reference(f);r=PoseRobot();r.set_world_pose=lambda **kw:None
        with self.assertRaises(RuntimeError):f.align_when_stopped(r,.005,.005,True,False)
        self.assertFalse(f.verified)

class FixtureRuntimeTests(unittest.TestCase):
    action_module=legacy_cases.ContractTests.action_module
    def runtime(self):
        cfg=copy.deepcopy(CFG);r=PoseRobot()
        with patch('core.IsaacWorkHoldAdapter',DecisionAdapter):u=RobotRuntime(r,None,'/Robot',cfg,Contacts(),None)
        return u,r
    def test_work_is_blocked_without_reference(self):
        u,r=self.runtime();u.request_mode('work')
        with self.action_module():result=u.step(0.)
        self.assertFalse(result['arm_work_permit']);self.assertEqual(result['decision']['state'],'WAIT_WORK_REFERENCE');self.assertEqual(r.pose_writes,0)
    def test_first_work_alignment_rebases_only_chassis_history(self):
        runtime, robot = self.runtime()
        target = np.array([1., 2., 0.])
        robot.p = target + np.array([.007, 0., 0.])
        robot.orientation = np.array([np.cos(.004), 0., 0., np.sin(.004)])
        runtime.set_work_reference('existing_station', target, [1., 0., 0., 0.], 'software regression')
        runtime.request_mode('work')
        window = runtime.stationary_window
        window_steps = round(window.span / runtime.dt)
        arm_index = runtime.ai[0]
        arm_drift = .001

        with self.action_module():
            for frame in range(window_steps + 1):
                robot.q[arm_index] = runtime.travel_posture[0] + arm_drift * frame / window_steps
                result = runtime.step(frame * runtime.dt)
            self.assertTrue(runtime.work_fixture.active)
            self.assertTrue(runtime.work_fixture.verified)
            first_window = result['stationary_observation']

            result = runtime.step((window_steps + 1) * runtime.dt)
            observed = result['stationary_observation']
            self.assertTrue(observed['valid'])
            self.assertEqual(observed['sample_count'], first_window['sample_count'])
            self.assertAlmostEqual(observed['sample_start_s'], runtime.dt)
            self.assertAlmostEqual(observed['linear_speed_m_s'], 0.)
            self.assertAlmostEqual(observed['angular_speed_rad_s'], 0.)
            self.assertAlmostEqual(observed['arm_speed_rad_s'], arm_drift * (window_steps - 1) / window_steps / window.span)

            robot.p[0] += .007
            result = runtime.step((window_steps + 2) * runtime.dt)
            observed = result['stationary_observation']
            self.assertAlmostEqual(observed['linear_speed_m_s'], .007 / window.span)
            self.assertFalse(observed['stationary'])

    def ready(self):
        u,r=self.runtime();u.set_work_reference('existing_station',[1.,2.,0.],[1.,0.,0.,0.],'team_station_file:entry');u.request_mode('work')
        with self.action_module():
            for i in range(270):result=u.step(i*u.dt)
        self.assertTrue(result['arm_work_permit']);self.assertTrue(u.work_fixture.active)
        return u,r,270
    def test_entry_hold_post_physics_restore_and_guarded_departure(self):
        u,r,i=self.ready();r.p[2]-=.0007;r.p[0]+=.001
        u.enforce_work_pose();np.testing.assert_array_equal(r.p,[1.,2.,0.])
        u.request_mode('travel')
        with self.action_module():result=u.step(i*u.dt)
        self.assertFalse(result['travel_permit']);self.assertTrue(u.work_fixture.active) # supported feedback still false
        u.payload_supported=True
        with self.action_module():
            for j in range(i+1,i+150):result=u.step(j*u.dt)
        self.assertTrue(result['travel_permit']);self.assertEqual(u.io.state,['open']*4)
        self.assertFalse(u.work_fixture.active);self.assertIsNone(u.work_fixture.reference)
        r.p[2]=-.0007;u.enforce_work_pose();self.assertEqual(r.p[2],-.0007)
    def test_fault_on_fixture_loss_before_arm_work_can_continue(self):
        u,r,i=self.ready();u.work_fixture.release()
        with self.action_module():result=u.step(i*u.dt)
        self.assertFalse(result['arm_work_permit']);self.assertEqual(result['decision']['state'],'FAULT')

if __name__=='__main__':unittest.main(verbosity=2)
