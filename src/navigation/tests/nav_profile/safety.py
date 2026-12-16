"""Transport independent gates. Names/values are a local test proposal."""
from math import atan2, sin, cos, hypot, isfinite


NAV_COMMAND_MAX_AGE_S = 0.2


def angle(value):
    return atan2(sin(value), cos(value))


def fresh(stamp, now, max_age):
    return isfinite(stamp) and isfinite(now) and 0 <= now - stamp <= max_age


def sample_at_clock(samples, now):
    eligible = [sample for sample in samples if sample[0] <= now]
    return max(eligible, key=lambda x:x[0]) if eligible else None


def stopped(v, w, cfg):
    return abs(v) <= cfg['linear_mps'] and abs(w) <= cfg['angular_rps']


def dock_ok(pose, target, v, w, permission, cfg):
    return (permission and hypot(pose[0]-target[0], pose[1]-target[1]) <= cfg['position_m']
            and abs(angle(pose[2]-target[2])) <= cfg['yaw_rad'] and stopped(v, w, cfg))


def fine_dock_twist(pose, target, entry, control):
    """Body-frame correction near the target, before the obstacle sweep."""
    dx, dy = target[0] - pose[0], target[1] - pose[1]
    distance = hypot(dx, dy)
    if distance >= control.get('fine_position_m', 0.):
        return None
    yaw = angle(target[2] - pose[2])
    angular = max(-.2, min(.2, 1.2 * yaw)) if abs(yaw) > entry['yaw_rad'] else 0.
    if distance <= entry['position_m']:
        return 0., 0., angular
    scale = min(.03, control.get('max_linear_mps', .08), 1.5 * distance) / distance
    c, s = cos(pose[2]), sin(pose[2])
    return scale * (c * dx + s * dy), scale * (-s * dx + c * dy), angular


def departure_ok(done, travel_posture, load_valid, permission):
    return all((done, travel_posture, load_valid, permission))


def within(pose, bounds):
    return bounds[0] <= pose[0] <= bounds[1] and bounds[2] <= pose[1] <= bounds[3]


class CommandLedger:
    """Reject conflicting reuse and suppress identical retransmission per run."""
    def __init__(self):
        self.commands = {}

    def accept(self, command_id, payload):
        if command_id in self.commands:
            if self.commands[command_id] != payload:
                raise ValueError('command_id_conflict')
            return False
        self.commands[command_id] = payload.copy()
        return True


class DockHold:
    def __init__(self):
        self.since = None

    def update(self, valid, now, duration):
        if not valid or (self.since is not None and now < self.since):
            self.since = None
        if valid and self.since is None:
            self.since = now
        return valid and now - self.since >= duration
