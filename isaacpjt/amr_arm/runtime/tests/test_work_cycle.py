"""Software gates for all arm phases;not real grasp/dynamics validation."""
import unittest
import numpy as np
import test_work_pose as fixture_tests
import test_drive_contract as drive_tests
from work_modes import WorkMode
from core import SimClampIO

class WorkCycleTests(unittest.TestCase):
    runtime=fixture_tests.FixtureRuntimeTests.runtime
    ready=fixture_tests.FixtureRuntimeTests.ready
    action_module=drive_tests.ContractTests.action_module
    def frame(self):
        u,r,i=self.ready()
        with self.action_module():u.step(i*u.dt)
        return u,r,i*u.dt
    def test_actuator_does_not_forge_closed_feedback_above_speed_limit(self):
        io=SimClampIO();io.request_clamps('close');io.advance(.6,[0.]*4,[.01,0.,0.,0.])
        self.assertEqual(io.state,['open']*4);self.assertIsNotNone(io.snapshot()['blocked_reason'])
        io.advance(.7,[0.]*4,[0.]*4)
        self.assertEqual(io.state,['closed']*4);self.assertIsNone(io.blocked_reason)
    def test_physical_mode_still_requires_closure_even_with_fixture_flags(self):
        m=WorkMode(settle_s=.1,work_support_model='physical_clamps')
        obs=drive_tests.HeightHoldTests().observation
        def o(t):return obs(t,work_reference_configured=True,work_pose_hold_active=True,work_pose_verified=True)
        m.step('work',o(0.));self.assertEqual(m.step('work',o(.2)).state,'LOCKING')
        self.assertFalse(m.step('work',o(.3)).arm_work_permit)
        self.assertEqual(m.step('work',o(1.8)).state,'FAULT')
    def test_ideal_mode_requires_explicit_simulation_and_verified_pose(self):
        obs=drive_tests.HeightHoldTests().observation
        for changes in ({'simulation_model':False},{'work_pose_verified':False}):
            m=WorkMode(work_support_model='ideal_station_fixture',require_work_pose=True)
            values=dict(work_reference_configured=True,work_pose_hold_active=True,work_pose_verified=True);values.update(changes)
            self.assertFalse(m.step('work',obs(0.,**values)).arm_work_permit)
        with self.assertRaises(ValueError):WorkMode(work_support_model='ideal_station_fixture')
    def test_all_phase_labels_use_same_pose_guard_and_cycle_lock(self):
        u,r,t=self.frame()
        phases=['관찰','다가가기','넣기','잡기','들기','빼기','옮기기','선반 넣기','내리기','놓기','손 빼기','수납']
        for phase in phases:
            def update():r.p+=np.array([.001,-.001,-.0007])
            u.execute_arm_step(phase,update,t)
            np.testing.assert_array_equal(r.p,[1.,2.,0.]);self.assertTrue(u.work_cycle_active)
            self.assertFalse(u.request_mode('travel'));self.assertEqual(u.mode,'work')
        with self.action_module():u.step(40.)
        self.assertFalse(u.request_mode('travel'));self.assertTrue(u.work_fixture.active)
    def test_callback_failure_holds_pose_revokes_permission_and_retains_cycle(self):
        u,r,t=self.frame()
        def failed():r.p[2]-=.001;raise RuntimeError('arm callback error')
        with self.assertRaisesRegex(RuntimeError,'arm callback error'):u.execute_arm_step('잡기',failed,t)
        np.testing.assert_array_equal(r.p,[1.,2.,0.]);self.assertTrue(u.work_fixture.active)
        self.assertFalse(u.io.arm);self.assertFalse(u.last['decision']['arm_work_permit']);self.assertTrue(u.work_cycle_active);self.assertFalse(u.request_mode('travel'))
    def test_stale_or_missing_permission_never_runs_arm_callback(self):
        u,r,t=self.frame();called=[]
        with self.assertRaises(RuntimeError):u.execute_arm_step('놓기',lambda:called.append(True),t+u.dt)
        self.assertEqual(called,[]);self.assertFalse(u.work_cycle_active)
        u.io.arm=False
        with self.assertRaises(RuntimeError):u.execute_arm_step('잡기',lambda:called.append(True),t)
        self.assertEqual(called,[])
    def test_only_explicit_safe_cycle_completion_allows_departure(self):
        u,r,t=self.frame();u.execute_arm_step('내리기',lambda:None,t)
        with self.assertRaises(RuntimeError):u.complete_work_cycle(t)
        u.payload_supported=True;r.q[u.ai[0]]+=.2
        with self.assertRaises(RuntimeError):u.complete_work_cycle(t)
        r.q[u.ai]=u.travel_posture;r.dq[u.ai]=0.
        self.assertTrue(u.complete_work_cycle(t));self.assertTrue(u.request_mode('travel'))
        with self.action_module():result=u.step(t+u.dt)
        self.assertTrue(result['travel_permit']);self.assertFalse(u.work_fixture.active)
    def test_callback_cannot_release_work_mid_operation(self):
        u,r,t=self.frame()
        with self.assertRaises(RuntimeError):u.execute_arm_step('옮기기',lambda:u.request_mode('travel'),t)
        self.assertTrue(u.work_fixture.active);self.assertEqual(u.mode,'work');self.assertFalse(u.io.arm)
    def test_job_hold_starts_before_first_arm_motion(self):
        u,r,t=self.frame();self.assertTrue(u.begin_work_cycle(t));self.assertFalse(u.begin_work_cycle(t))
        self.assertTrue(u.work_cycle_active);self.assertFalse(u.request_mode('travel'))

    def test_travel_pose_agreement_is_immutable_during_work(self):
        u,r,t=self.frame()
        with self.assertRaises(RuntimeError):u.set_travel_posture(u.cfg['arm']['joint_names'],u.travel_posture)

if __name__=='__main__':unittest.main(verbosity=2)
