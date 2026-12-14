"""Feedback units and stop/arbitration guards, without starting Isaac."""
import ast,copy,math,sys,time,unittest
from pathlib import Path
from types import SimpleNamespace
import numpy as np
NAV=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(NAV/'scripts'))
from wheel_angle_hold import WheelAngleHold
from motion_limiter import MotionLimiter
OPTIONS=dict(enabled=True,gain_s_inv=4.,max_linear_mps=.002,max_angular_rps=.004)
BASE=dict(wheel_radius_assumption_m=.1,wheel_track_assumption_m=.48,cmd_vel_limits_proposal=dict(linear_m_s=.2,angular_rad_s=.4),command_smoothing=dict(control_period_s=1/120,linear_accel_decel_m_s2=.3,linear_jerk_m_s3=1.2,angular_accel_decel_rad_s2=.8,angular_jerk_rad_s3=3.2))
def controller(enabled=True):
    tree=ast.parse((NAV/'tests/navigation_base.py').read_text());node=next(x for x in tree.body if isinstance(x,ast.ClassDef) and x.name=='PracticeController')
    class Base:
        def __init__(self,name):pass
    ns=dict(MECANUM=False,BaseController=Base,MotionLimiter=MotionLimiter,WheelAngleHold=WheelAngleHold,np=np,ArticulationAction=lambda **kw:SimpleNamespace(**kw),cfg=dict(base=copy.deepcopy(BASE)),trial_profile=dict(parking_hold=OPTIONS if enabled else {}))
    exec(compile(ast.Module(body=[node],type_ignores=[]),'<actual PracticeController>','exec'),ns)
    return ns['PracticeController'](np.array([1,0]))
class WheelHoldTests(unittest.TestCase):
    def test_radius_track_sign_and_bounded_velocity(self):
        h=WheelAngleHold(OPTIONS,.1,.48);self.assertEqual(h.command([10.,20.]),[0.,0.]);v,w=h.command([10.001,20.001]);self.assertAlmostEqual(v,-.0004);self.assertAlmostEqual(w,0.)
        v,w=h.command([11.,19.]);self.assertEqual(v,0.);self.assertAlmostEqual(w,.004)
        self.assertEqual(h.command([11.,21.])[0],-.002)
    def test_rejects_invalid_parameters_and_samples(self):
        with self.assertRaises(ValueError):WheelAngleHold(dict(OPTIONS,gain_s_inv=float('nan')),.1,.48)
        h=WheelAngleHold(OPTIONS,.1,.48)
        with self.assertRaises(ValueError):h.command([0.,float('inf')])
    def test_feedback_rejects_constant_creep_without_pose_input(self):
        h=WheelAngleHold(OPTIONS,.1,.48);q=np.array([0.,0.]);h.command(q)
        for _ in range(120*120):
            v,w=h.command(q);q+=(.0033+np.array([(v-w*.48/2)/.1,(v+w*.48/2)/.1]))/120
        self.assertLess(float(np.max(np.abs(q))*.1),.0001)
    def test_fault_invalid_and_moving_command_do_not_activate_hold(self):
        c=controller();c.forward([0.,0.],False,mode='COMPLETE',wheel_positions=[0.,0.],parking_permitted=True);self.assertIsNotNone(c.parking.anchor)
        a=c.forward([0.,0.],False,mode='FAULT',wheel_positions=[.1,.1],parking_permitted=True);self.assertIsNone(c.parking.anchor);np.testing.assert_array_equal(a.joint_velocities,[0.,0.])
        a=c.forward([.1,0.],False,mode='COMPLETE',wheel_positions=[.1,.1],parking_permitted=True);np.testing.assert_array_equal(a.joint_velocities,[0.,0.]);self.assertIsNone(c.parking.anchor)
    def test_reset_and_navigation_clear_anchor(self):
        c=controller();c.forward([0.,0.],False,mode='ARM_HOLD',wheel_positions=[1.,1.],parking_permitted=True);c.reset();self.assertIsNone(c.parking.anchor)
        c.forward([0.,0.],False,mode='COMPLETE',wheel_positions=[2.,2.],parking_permitted=True);c.forward([.1,0.],True,mode='NAVIGATING',wheel_positions=[2.,2.]);self.assertIsNone(c.parking.anchor)
    def test_default_off_and_unsettled_stop_keep_previous_zero(self):
        c=controller(False);a=c.forward([0.,0.],False,mode='COMPLETE',wheel_positions=[1.,1.],parking_permitted=True);self.assertIsNone(c.parking);np.testing.assert_array_equal(a.joint_velocities,[0.,0.])
        c=controller();c.forward([0.,0.],False,measured_v=.1,mode='COMPLETE',wheel_positions=[1.,1.],parking_permitted=True);self.assertIsNone(c.parking.anchor)
    def test_docking_zero_dwell_holds_and_nonzero_releases(self):
        c=controller();c.forward([0.,0.],True,mode='DOCKING',wheel_positions=[1.,1.],parking_permitted=True);self.assertIsNotNone(c.parking.anchor)
        c.forward([0.,0.],True,mode='DOCKING',wheel_positions=[1.001,1.001],parking_permitted=True);self.assertLess(c.applied_command[0],0.)
        c.forward([.01,0.],True,mode='DOCKING',wheel_positions=[1.001,1.001],parking_permitted=True);self.assertIsNone(c.parking.anchor)
        c.forward([0.,0.],False,mode='DOCKING',wheel_positions=[1.001,1.001],parking_permitted=False);np.testing.assert_array_equal(c.applied_command,[0.,0.]);self.assertIsNone(c.parking.anchor)
    def test_bridge_timeout_reset_and_terminal_latch(self):
        tree=ast.parse((NAV/'scripts/navigation_bridge.py').read_text());cl=next(x for x in tree.body if isinstance(x,ast.ClassDef));fn=next(x for x in cl.body if isinstance(x,ast.FunctionDef) and x.name=='parking_permitted');ns=dict(time=time);exec(compile(ast.Module(body=[fn],type_ignores=[]),'<actual Bridge guard>','exec'),ns);allowed=ns['parking_permitted']
        b=SimpleNamespace(parking_enabled=True,reset_inhibit=False,finished=False,external_mode='ARM_HOLD',latest=[0.,0.,time.monotonic()-1.]);self.assertFalse(allowed(b));b.external_mode='NAVIGATING';self.assertFalse(allowed(b));b.external_mode='COMPLETE';b.finished=True;self.assertTrue(allowed(b));b.reset_inhibit=True;self.assertFalse(allowed(b))
    def test_external_docked_hold_uses_same_motor_loop(self):
        c=controller();c.forward([0.,0.],False,mode='DOCKED',wheel_positions=[1.,1.],parking_permitted=True)
        self.assertIsNotNone(c.parking.anchor)
        c.forward([0.,0.],False,mode='DOCKED',wheel_positions=[1.001,1.001],parking_permitted=True)
        self.assertLess(c.applied_command[0],0.)
        c.forward([0.,0.],False,mode='DOCKED',wheel_positions=[1.001,1.001],parking_permitted=False)
        self.assertIsNone(c.parking.anchor);self.assertEqual(c.applied_command,[0.,0.])
    def test_bridge_external_docked_requires_fresh_commands(self):
        tree=ast.parse((NAV/'scripts/navigation_bridge.py').read_text());cl=next(x for x in tree.body if isinstance(x,ast.ClassDef));fn=next(x for x in cl.body if isinstance(x,ast.FunctionDef) and x.name=='parking_permitted');ns=dict(time=time);exec(compile(ast.Module(body=[fn],type_ignores=[]),'<actual Bridge guard>','exec'),ns)
        b=SimpleNamespace(parking_enabled=True,reset_inhibit=False,finished=False,external_mode='DOCKED',latest=[0.,0.,time.monotonic()])
        self.assertTrue(ns['parking_permitted'](b));b.latest[2]-=1.;self.assertFalse(ns['parking_permitted'](b))
if __name__=='__main__':unittest.main()
