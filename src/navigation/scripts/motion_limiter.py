"""Fixed-period velocity-command shaping; independent of Isaac and ROS.

Limits apply to commands, not measured chassis/FOUP acceleration. Fault zero
requests intentionally bypass this comfort filter in the runner.
"""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class AxisLimits:
    speed: float
    acceleration: float
    jerk: float

    def __post_init__(self):
        if not all(math.isfinite(x) and x > 0 for x in
                   (self.speed, self.acceleration, self.jerk)):
            raise ValueError("Motion limits must be finite and positive")


class JerkLimitedAxis:
    def __init__(self, limits, period):
        if not math.isfinite(period) or period <= 0:
            raise ValueError("Control period must be finite and positive")
        self.limits = limits
        self.period = period
        self.reset_command_state()

    def reset_command_state(self):
        """Reset requested state only; this is not a measured physical stop."""
        self.velocity = 0.0
        self.acceleration = 0.0

    def _velocity_to_unwind_acceleration(self, acceleration):
        """Exact future delta-v for discrete maximum-jerk reduction to a=0.

        The final tick uses less than maximum jerk. Its extra trapezoid area
        matters near a speed ceiling and is included rather than rounded away.
        """
        change = self.limits.jerk * self.period
        count = math.floor(acceleration / change)
        remainder = acceleration - count * change
        return self.period * (
            count * acceleration - change * count * count / 2 + remainder / 2)

    def step(self, requested_velocity):
        requested_velocity = float(requested_velocity)
        if not math.isfinite(requested_velocity):
            requested_velocity = 0.0
        target = max(-self.limits.speed,
                     min(self.limits.speed, requested_velocity))
        error = target - self.velocity
        if error == 0 and self.acceleration == 0:
            return self.velocity
        direction = math.copysign(1.0, error) if error else -math.copysign(
            1.0, self.acceleration)
        current = direction * self.acceleration
        increment = self.limits.jerk * self.period
        if current < 0:
            # A changed target can oppose existing acceleration. Unwind that
            # acceleration first; never reset it abruptly at a new setpoint.
            following = min(0.0, current + increment)
        else:
            lower = max(0.0, current - increment)
            upper = min(self.limits.acceleration, current + increment)

            def fits(acceleration):
                delta = (current + acceleration) * self.period / 2
                return delta + self._velocity_to_unwind_acceleration(
                    acceleration) <= abs(error)

            if fits(upper):
                following = upper
            elif not fits(lower):
                # The target moved inside the current stopping envelope.
                # Fastest allowed unwind may pass that target, but preserves
                # acceleration/jerk and the previously reserved speed margin.
                following = lower
            else:
                for _ in range(48):
                    middle = (lower + upper) / 2
                    if fits(middle):
                        lower = middle
                    else:
                        upper = middle
                following = lower
        next_acceleration = direction * following
        self.velocity += (self.acceleration + next_acceleration) * self.period / 2
        self.acceleration = next_acceleration
        return self.velocity


class MotionLimiter:
    def __init__(self, base):
        cap = base['cmd_vel_limits_proposal']
        shaping = base['command_smoothing']
        self.period = shaping['control_period_s']
        self.linear = JerkLimitedAxis(AxisLimits(
            cap['linear_m_s'], shaping['linear_accel_decel_m_s2'],
            shaping['linear_jerk_m_s3']), self.period)
        self.angular = JerkLimitedAxis(AxisLimits(
            cap['angular_rad_s'], shaping['angular_accel_decel_rad_s2'],
            shaping['angular_jerk_rad_s3']), self.period)

    def step(self, linear, angular):
        return self.linear.step(linear), self.angular.step(angular)

    def fault_zero_request(self):
        """Preserve existing fault behavior; no comfort-jerk guarantee here."""
        self.linear.reset_command_state()
        self.angular.reset_command_state()
        return 0.0, 0.0
