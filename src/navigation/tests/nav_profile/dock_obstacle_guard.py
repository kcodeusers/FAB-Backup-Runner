"""Opt-in commissioning guard using live Nav2 raw costmap, never GT obstacles.

Reuses Isaac command shaping for candidate braking sweeps. This is conservative
normal-obstacle waiting, not a safety certified stop or sensor fault detector.
Latency margin must be provided with its provenance; no fabricated default.
"""
import math
import itertools
from bisect import bisect_left,bisect_right
import sys
from pathlib import Path

# Production checkout or the copied trial profile (runner sets helper path).
if 'motion_limiter' not in sys.modules:
    for root in [Path(__file__).resolve().parents[2]/'scripts']:
        if root.is_dir(): sys.path.insert(0, str(root))
from motion_limiter import AxisLimits, JerkLimitedAxis
from drive_contract import twist3, load_runtime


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
        expected=self.base['command_smoothing'].get('control_period_s',1/120)
        if not math.isclose(self.period,expected,abs_tol=1e-12): raise ValueError('Guard period must match selected Isaac runtime')
        self.footprint = node.cfg['footprint_m']
        self.vector_shaper = None
        if node.cfg.get('translation_speed_policy') == 'vector_norm':
            _, runtime = load_runtime(node.cfg['asset_runtime']['root'])
            axis_limits = self.base['cmd_vel_limits']
            shaping = self.base['command_smoothing']
            limits = dict(translation_speed_m_s=axis_limits['translation_m_s'],
                          translation_accel_m_s2=shaping['linear_accel_decel_m_s2'] * math.sqrt(2),
                          translation_jerk_m_s3=shaping['linear_jerk_m_s3'] * math.sqrt(2),
                          yaw_speed_rad_s=axis_limits['angular_rad_s'],
                          yaw_accel_rad_s2=shaping['angular_accel_decel_rad_s2'],
                          yaw_jerk_rad_s3=shaping['angular_jerk_rad_s3'])
            if 'forward_only_m_s' in axis_limits:
                limits['forward_only_speed_m_s'] = axis_limits['forward_only_m_s']
            self.vector_shaper = lambda: runtime.command_shaper_type(
                {'translation_speed_policy': 'vector_norm', 'limits': limits}, self.period)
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
        try:
            requested3=twist3(requested)
            measured=twist3((node.forward_v,getattr(node,'lateral_v',0.),node.w))
        except (ValueError,TypeError):return dict(blocked=True,reason='invalid_motion_command_or_observation')
        holo=node.cfg.get('drive_model')=='mecanum_4wd'
        if not holo and abs(requested3[1])>1e-12:return dict(blocked=True,reason='unsupported_lateral_command')
        limits=[AxisLimits(cap['linear_m_s'],shape['linear_accel_decel_m_s2'],shape['linear_jerk_m_s3']),
                AxisLimits(cap.get('lateral_m_s',cap['linear_m_s']),shape.get('lateral_accel_decel_m_s2',shape['linear_accel_decel_m_s2']),shape.get('lateral_jerk_m_s3',shape['linear_jerk_m_s3'])),
                AxisLimits(cap['angular_rad_s'],shape['angular_accel_decel_rad_s2'],shape['angular_jerk_rad_s3'])]
        radius=max(math.hypot(x,y) for x,y in self.footprint);steps=0
        starts={measured,requested3}
        vector_shaper = getattr(self, 'vector_shaper', None)
        vectors = (False, True) if vector_shaper else (False,)
        for initial in starts:
            signs_all = itertools.product((-1,1),(-1,1) if holo else (0,),(-1,1))
            for signs, use_vector in itertools.product(signs_all, vectors):
                shaper = vector_shaper() if use_vector else None
                axes=[JerkLimitedAxis(l,self.period) for l in limits]
                motion, directions = initial, signs
                if shaper is not None:
                    axes = shaper.axes
                    if shaper.split_limit and initial[0] > shaper.planar.max_speed:
                        # Also sweep the realizable high-speed straight state, which
                        # delays turning. Independent axes still cover measured drift.
                        if signs[1:] != (1, 1):
                            continue
                        motion, directions = (initial[0], 0., 0.), (signs[0], 0, 0)
                for axis,v,sign in zip(axes,motion,directions):axis.velocity=v;axis.acceleration=sign*axis.limits.acceleration
                if shaper is not None and not shaper.can_unwind():
                    continue  # this synthetic starting state is covered by the independent-axis sweep
                x,y,yaw=node.pose;t=0.
                horizon=delay+sum(4*l.speed/l.acceleration+4*l.acceleration/l.jerk for l in limits)
                while t<=horizon:
                    co,si=math.cos(yaw),math.sin(yaw)
                    polygon=[[x+co*px-si*py,y+si*px+co*py] for px,py in self.footprint]
                    margin=(math.hypot(axes[0].velocity,axes[1].velocity)+radius*abs(axes[2].velocity))*self.period
                    if self.grid.collides(polygon,margin):
                        return dict(blocked=True,reason='occupied_braking_sweep',map_stamp=self.grid.stamp,delay_s=delay,predicted_collision_pose=[x,y,yaw],sweep_elapsed_s=t,initial_motion=list(initial),initial_acceleration_signs=list(signs))
                    target=requested3 if t<delay else (0.,0.,0.)
                    vx,vy,w=shaper.step(target) if shaper else [axis.step(v) for axis,v in zip(axes,target)]
                    mid=yaw+w*self.period/2;c,z=math.cos(mid),math.sin(mid)
                    x+=(vx*c-vy*z)*self.period;y+=(vx*z+vy*c)*self.period;yaw+=w*self.period;t+=self.period;steps+=1
                    if t>=delay and all(abs(a.velocity)<1e-8 and abs(a.acceleration)<1e-8 for a in axes):break
                else:return dict(blocked=True,reason='braking_sweep_not_settled')
        return dict(blocked=False,map_stamp=self.grid.stamp,delay_s=delay,sweep_steps=steps,latency_basis=self.settings['latency_basis'])
