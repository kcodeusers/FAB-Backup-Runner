import sys
from pathlib import Path
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parent/'nav_profile'))
from safety import fresh, dock_ok, departure_ok, CommandLedger, DockHold, within, sample_at_clock


class SafetyTest(unittest.TestCase):
    def test_clock_and_odometry_cross_topic_reordering(self):
        self.assertEqual(sample_at_clock([(1.0,'old'),(1.02,'future')],1.01),(1.0,'old'))
        self.assertIsNone(sample_at_clock([(1.02,'future')],1.01))

    def test_stale_and_future_pose_are_invalid(self):
        self.assertFalse(fresh(9,10,0.3))
        self.assertFalse(fresh(11,10,0.3))
        self.assertTrue(fresh(9.9,10,0.3))

    def test_docking_requires_actual_stop_permission_and_continuous_hold(self):
        cfg=dict(position_m=.025,yaw_rad=.04,linear_mps=.015,angular_rps=.025)
        self.assertFalse(dock_ok([0,0,0],[0,0,0],.1,0,True,cfg))
        self.assertFalse(dock_ok([0,0,0],[0,0,0],0,0,False,cfg))
        h=DockHold()
        self.assertFalse(h.update(True,0,.6))
        self.assertFalse(h.update(False,.5,.6))
        self.assertFalse(h.update(True,.6,.6))
        self.assertTrue(h.update(True,1.3,.6))

    def test_arm_completion_does_not_authorize_departure(self):
        for args in [(True,False,True,True),(True,True,False,True),(True,True,True,False)]:
            self.assertFalse(departure_ok(*args))
        self.assertTrue(departure_ok(True,True,True,True))

    def test_retransmission_and_conflict(self):
        l=CommandLedger()
        self.assertTrue(l.accept('c',dict(station='t1')))
        self.assertFalse(l.accept('c',dict(station='t1')))
        with self.assertRaises(ValueError): l.accept('c',dict(station='t2'))

    def test_corridor_gate(self):
        self.assertTrue(within([0,0,0],[-1,1,-1,1]))
        self.assertFalse(within([0,2,0],[-1,1,-1,1]))

if __name__=='__main__': unittest.main()
