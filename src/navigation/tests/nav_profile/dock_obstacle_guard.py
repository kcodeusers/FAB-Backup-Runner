"""Opt-in commissioning guard using live Nav2 raw costmap, never GT obstacles.

Reuses Isaac command shaping for candidate braking sweeps. This is conservative
normal-obstacle waiting, not a safety certified stop or sensor fault detector.
Latency margin must be provided with its provenance; no fabricated default.
"""
import math
from bisect import bisect_left,bisect_right
import sys
from pathlib import Path

# Production checkout or the copied trial profile (runner sets helper path).
if 'motion_limiter' not in sys.modules:
    for root in [Path(__file__).resolve().parents[2]/'scripts']:
        if root.is_dir(): sys.path.insert(0, str(root))
from motion_limiter import AxisLimits, JerkLimitedAxis


def polygon_hits_box(polygon, lo, hi):
    """SAT with touching treated as occupied; includes cell edges/corners."""
    axes = [(1.,0.), (0.,1.)]
    axes += [(-(b[1]-a[1]), b[0]-a[0]) for a,b in zip(polygon, polygon[1:]+polygon[:1])]
    box = [(lo[0],lo[1]),(lo[0],hi[1]),(hi[0],lo[1]),(hi[0],hi[1])]
    for x,y in axes:
        a = [p[0]*x+p[1]*y for p in polygon]
        b = [p[0]*x+p[1]*y for p in box]
        if max(a)<min(b) or max(b)<min(a): return False
    return True


class Grid:
    def __init__(self, msg):
        self.frame = msg.header.frame_id
        self.stamp = msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
        meta = msg.metadata
        q = meta.origin.orientation
        if abs(q.x)+abs(q.y)+abs(q.z)>1e-8 or abs(q.w-1)>1e-8:
            raise ValueError('Rotated costmap origin is unsupported')
        self.origin = [meta.origin.position.x, meta.origin.position.y]
        self.resolution = meta.resolution
        self.width, self.height = meta.size_x, meta.size_y
        if self.resolution<=0 or len(msg.data)!=self.width*self.height:
            raise ValueError('Invalid raw costmap dimensions')
        self.blocked = {}
        for j in range(self.height):
            # 253 is inflation, not an occupied obstacle; avoid double-inflating footprint.
            self.blocked[j] = [i for i in range(self.width) if msg.data[j*self.width+i] in (254,255)]

    def collides(self, polygon, margin=0.):
        r = self.resolution; ox,oy = self.origin
        xs,ys = zip(*polygon)
        imin = math.floor((min(xs)-margin-ox)/r); imax = math.floor((max(xs)+margin-ox)/r)
        jmin = math.floor((min(ys)-margin-oy)/r); jmax = math.floor((max(ys)+margin-oy)/r)
        if imin<0 or jmin<0 or imax>=self.width or jmax>=self.height: return True
        for j in range(jmin,jmax+1):
            columns=self.blocked[j]
            for i in columns[bisect_left(columns,imin):bisect_right(columns,imax)]:
                if polygon_hits_box(polygon,
                    (ox+i*r-margin,oy+j*r-margin), (ox+(i+1)*r+margin,oy+(j+1)*r+margin)):
                    return True
        return False


class DockObstacleGuard:
    def __init__(self, node):
        from nav2_msgs.msg import Costmap
        from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
        self.node = node; self.grid = None; self.input_error = None
        self.settings = node.cfg['dock_obstacle_guard']
        margin = self.settings['additional_latency_s']
        if not math.isfinite(margin) or margin<0 or not self.settings.get('latency_basis'):
            raise ValueError('Explicit latency margin and provenance required')
        self.base = node.cfg['isaac_command_profile']
        self.period = self.settings['limiter_period_s']
        if self.period != 1/120: raise ValueError('Guard period must match the current Isaac 120 Hz controller')
        self.footprint = node.cfg['footprint_m']
        qos = QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.subscription = node.create_subscription(Costmap, 'local_costmap/costmap_raw', self.receive, qos)

    def receive(self, msg):
        try:
            self.grid = Grid(msg); self.input_error = None
        except ValueError as error:
            self.grid = None; self.input_error = str(error)

    def check(self, requested, now):
        node = self.node
        if self.grid is None: return dict(blocked=True, reason='map_not_available', detail=self.input_error)
        if self.grid.frame!=f'{node.cfg["robot_id"]}/odom':
            return dict(blocked=True, reason='map_frame_not_odometry')
        if self.grid.stamp>now: return dict(blocked=True,reason='await_current_clock_map')
        # Actual stamp age + executor period + commissioned extra delay. No new stale-sensor watchdog.
        delay = now-self.grid.stamp+.05+self.period+self.settings['additional_latency_s']
        cap = self.base['cmd_vel_limits']; shape = self.base['command_smoothing']
        limits = [AxisLimits(cap['linear_m_s'],shape['linear_accel_decel_m_s2'],shape['linear_jerk_m_s3']),
                  AxisLimits(cap['angular_rad_s'],shape['angular_accel_decel_rad_s2'],shape['angular_jerk_rad_s3'])]
        radius = max(math.hypot(x,y) for x,y in self.footprint)
        # Include measured and requested directions, and both acceleration signs.
        starts = {(node.forward_v,node.w), tuple(requested)}
        steps = 0
        for v,w in starts:
            for av in (-1,1):
                for aw in (-1,1):
                    axes = [JerkLimitedAxis(l,self.period) for l in limits]
                    axes[0].velocity=v; axes[1].velocity=w
                    axes[0].acceleration=av*limits[0].acceleration
                    axes[1].acceleration=aw*limits[1].acceleration
                    x,y,yaw = node.pose
                    t = 0.
                    # Analytic conservative upper budget; exceeding it blocks rather than truncates a sweep.
                    horizon = delay+sum(4*l.speed/l.acceleration+4*l.acceleration/l.jerk for l in limits)
                    while t<=horizon:
                        co,si = math.cos(yaw),math.sin(yaw)
                        polygon = [[x+co*px-si*py,y+si*px+co*py] for px,py in self.footprint]
                        continuous_margin = (abs(axes[0].velocity)+radius*abs(axes[1].velocity))*self.period
                        if self.grid.collides(polygon,continuous_margin):
                            return dict(blocked=True,reason='occupied_braking_sweep',map_stamp=self.grid.stamp,delay_s=delay,
                                predicted_collision_pose=[x,y,yaw],sweep_elapsed_s=t,initial_motion=[v,w],initial_acceleration_signs=[av,aw])
                        targets = requested if t<delay else (0.,0.)
                        nv,nw = [axis.step(target) for axis,target in zip(axes,targets)]
                        x += nv*math.cos(yaw+nw*self.period/2)*self.period
                        y += nv*math.sin(yaw+nw*self.period/2)*self.period
                        yaw += nw*self.period; t+=self.period; steps+=1
                        if t>=delay and all(abs(a.velocity)<1e-8 and abs(a.acceleration)<1e-8 for a in axes): break
                    else: return dict(blocked=True,reason='braking_sweep_not_settled')
        return dict(blocked=False,map_stamp=self.grid.stamp,delay_s=delay,sweep_steps=steps,
                    latency_basis=self.settings['latency_basis'])
