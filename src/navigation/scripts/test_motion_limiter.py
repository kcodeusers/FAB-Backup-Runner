"""Command-number unit checks only: no robot, Isaac, ROS, or physics engine."""
from pathlib import Path
import ast,json,math,random,sys,unittest
from types import SimpleNamespace
sys.dont_write_bytecode=True
from motion_limiter import AxisLimits,JerkLimitedAxis,MotionLimiter

ROOT=Path(__file__).resolve().parents[1]
ASSET_BASE=json.loads((ROOT.parents[1]/'isaacpjt/amr_arm/config/robot.json').read_text())['base']
# Regression of the preserved two-axis limiter only; never enabled mecanum limits.
BASE=ASSET_BASE.get('legacy_differential_reference',ASSET_BASE)


class CommandChecks(unittest.TestCase):
    def sample(self, axis, target):
        v,a=axis.velocity,axis.acceleration
        out=axis.step(target)
        self.assertLessEqual(abs(out),axis.limits.speed+1e-9)
        self.assertLessEqual(abs(axis.acceleration),axis.limits.acceleration+1e-9)
        self.assertLessEqual(abs(axis.acceleration-a)/axis.period,axis.limits.jerk+1e-9)
        self.assertAlmostEqual((out-v)/axis.period,(a+axis.acceleration)/2,places=10)
        return out

    def test_manual_ceiling_and_no_legacy_hardcoded_clip(self):
        limiter=MotionLimiter(BASE)
        self.assertEqual(limiter.linear.limits.speed,1.5)
        self.assertAlmostEqual(limiter.angular.limits.speed,math.radians(40))
        runner=(ROOT/'scripts/run_asset.py').read_text()
        self.assertNotIn('np.clip(v',runner)
        self.assertIn('limiter.step(requested_v,requested_w)',runner)
        self.assertIn('physics_dt=physics_dt',runner)

    def test_steps_settle_stop_and_reverse_without_velocity_jump(self):
        for limits in [AxisLimits(1.5,.3,.3),AxisLimits(math.radians(40),.2,.4)]:
            axis=JerkLimitedAxis(limits,1/120)
            for target in [limits.speed,0,-limits.speed,0]:
                for _ in range(2400):self.sample(axis,target)
                self.assertAlmostEqual(axis.velocity,target,places=7)
                self.assertAlmostEqual(axis.acceleration,0,places=7)

    def test_retarget_during_acceleration_and_command_saturation(self):
        axis=JerkLimitedAxis(AxisLimits(1.5,.3,.3),1/120)
        for target,count in [(10,80),(.03,80),(-10,140),(0,300),(10,400),(-.01,300),(0,2000)]:
            for _ in range(count):self.sample(axis,target)
        self.assertAlmostEqual(axis.velocity,0,places=7)

    def test_seeded_command_changes_at_multiple_fixed_periods(self):
        for period in [1/60,1/120,1/240]:
            rng=random.Random(20261212);axis=JerkLimitedAxis(AxisLimits(1.5,.3,.3),period)
            for _ in range(400):
                target=rng.uniform(-4,4)
                for _ in range(rng.randrange(1,31)):self.sample(axis,target)

    def test_invalid_inputs_and_fault_zero_are_separate(self):
        for value in [0,-1,float('inf'),float('nan')]:
            with self.assertRaises(ValueError):AxisLimits(value,.3,.3)
            with self.assertRaises(ValueError):JerkLimitedAxis(AxisLimits(1.5,.3,.3),value)
        limiter=MotionLimiter(BASE)
        for _ in range(900):limiter.step(1.5,.5)
        self.assertEqual(limiter.fault_zero_request(),(0,0))
        self.assertEqual(limiter.linear.acceleration,0)
        for _ in range(400):self.sample(limiter.linear,float('nan'))

    def test_actual_ROS_watchdog_methods_without_loading_ROS(self):
        tree=ast.parse((ROOT/'scripts/ros2_io.py').read_text())
        cls=next(x for x in tree.body if isinstance(x,ast.ClassDef) and x.name=='ROS2IO')
        clock=SimpleNamespace(now=100.)
        methods=[x for x in cls.body if isinstance(x,ast.FunctionDef) and x.name in ['cmd','command']]
        env={'math':math,'time':SimpleNamespace(monotonic=lambda:clock.now)}
        exec(compile(ast.Module(body=methods,type_ignores=[]),'ROS_watchdog_methods','exec'),env)
        io=SimpleNamespace(config={'base':BASE},last_command_sim=-1.,last_wall=-1.,sim_time=0.,v=0.,w=0.,last_command_valid=False)
        self.assertEqual(env['command'](io,0.),(0,0));self.assertFalse(io.last_command_valid)
        msg=SimpleNamespace(linear=SimpleNamespace(x=1.5),angular=SimpleNamespace(z=.4))
        env['cmd'](io,msg)
        self.assertEqual(env['command'](io,.49),(1.5,.4));self.assertTrue(io.last_command_valid)
        self.assertEqual(env['command'](io,.5),(0,0));self.assertFalse(io.last_command_valid)
        io.sim_time=1.;env['cmd'](io,msg);clock.now+=2.
        self.assertEqual(env['command'](io,1.1),(0,0));self.assertFalse(io.last_command_valid)
        env['cmd'](io,msg);io.v=float('nan')
        self.assertEqual(env['command'](io,1.1),(0,0));self.assertFalse(io.last_command_valid)


if __name__=='__main__':
    suite=unittest.defaultTestLoader.loadTestsFromTestCase(CommandChecks)
    result=unittest.TextTestRunner(verbosity=2).run(suite)
    sys.exit(not result.wasSuccessful())
