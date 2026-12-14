"""Optional stationary wheel-angle feedback, using the existing velocity drive.

No chassis pose writes, ROS publishers, gain/torque changes or arm commands.
Joint positions are simulator articulation observations, not hardware encoders.
"""
import math


class WheelAngleHold:
    def __init__(self, options, radius, track):
        self.gain = float(options['gain_s_inv'])
        self.max_v = float(options['max_linear_mps'])
        self.max_w = float(options['max_angular_rps'])
        self.radius, self.track = float(radius), float(track)
        if not all(math.isfinite(x) and x > 0 for x in
                   (self.gain, self.max_v, self.max_w, self.radius, self.track)):
            raise ValueError('Wheel hold parameters must be finite and positive')
        self.reset()

    def reset(self):
        self.anchor = None
        self.error = [0.0, 0.0]
        self.request = [0.0, 0.0]

    def command(self, positions):
        q = [float(x) for x in positions]
        if len(q) != 2 or not all(math.isfinite(x) for x in q):
            raise ValueError('Two finite wheel joint positions required')
        if self.anchor is None:
            self.anchor = q[:]
        self.error = [q[i] - self.anchor[i] for i in range(2)]
        left, right = [-self.gain * e * self.radius for e in self.error]
        v, w = (left + right) / 2, (right - left) / self.track
        self.request = [max(-self.max_v, min(self.max_v, v)),
                        max(-self.max_w, min(self.max_w, w))]
        return self.request[:]

    def snapshot(self):
        return dict(active=self.anchor is not None, anchor_joint_rad=self.anchor,
                    error_joint_rad=self.error, correction_request=self.request)
