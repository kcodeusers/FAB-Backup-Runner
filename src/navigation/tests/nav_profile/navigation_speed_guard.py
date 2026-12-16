"""Optional speed/normal-obstacle arbitration inside the existing Executor.

Reuses the raw-costmap DockObstacleGuard. Nav2 resumes with a fresh plan;
FBR resumes with fresh velocity commands through the same braking check.
"""
import math
import time
from nav_msgs.msg import Path
from nav2_msgs.msg import SpeedLimit
from safety import NAV_COMMAND_MAX_AGE_S, DockHold, fresh, stopped
import sys
from pathlib import Path as FilePath
_helpers=FilePath(__file__).resolve().parents[2]/'scripts'
if _helpers.is_dir():sys.path.insert(0,str(_helpers))
from drive_contract import twist3,pack_twist


class NavigationSpeedGuard:
    def __init__(self, node, guard):
        if node.cfg.get('position_source')!='simulator_ground_truth':
            raise ValueError('This commissioning guard requires the existing GT map-to-odom identity bridge; AMCL transform support is not validated')
        self.node, self.guard = node, guard
        self.settings=node.cfg['navigation_speed_control']
        self.resume_source = self.settings.get('resume_source', 'nav2')
        if self.resume_source not in ('nav2', 'fbr'):
            raise ValueError('Obstacle resume source must be nav2 or fbr')
        limits=node.cfg['isaac_command_profile']['cmd_vel_limits']
        self.maneuver_maximum = float(limits.get('translation_m_s', limits['linear_m_s']))
        self.maximum = float(limits.get('forward_only_m_s', self.maneuver_maximum))
        self.axis_caps=(float(limits['linear_m_s']),float(limits.get('lateral_m_s',limits['linear_m_s'])))
        self.angular_maximum=float(limits['angular_rad_s'])
        self.stage=min(float(self.settings['stage_cruise_mps']),self.maximum)
        self.slow=float(self.settings['near_obstacle_mps'])
        self.avoidance=float(self.settings.get('avoidance_cruise_mps',self.slow))
        self.turn=float(self.settings['turn_linear_mps'])
        self.turn_w=float(self.settings['turn_angular_rps'])
        if (not all(math.isfinite(x) for x in [self.maximum,self.angular_maximum,self.stage,self.slow,self.avoidance,self.turn,self.turn_w])
                or not 0 < self.maneuver_maximum <= self.maximum
                or not 0<self.slow<=self.stage<=self.maximum
                or not self.slow<=self.avoidance<=self.stage
                or not 0<self.turn<=self.maximum or not 0<self.turn_w<=self.angular_maximum):
            raise ValueError('Invalid commissioned speed limits')
        if self.resume_source == 'nav2':
            self.publisher=node.create_publisher(SpeedLimit,'speed_limit',10)
            node.create_subscription(Path,'plan',self.plan,10)
        self.plan_stamp=-1.;self.plan_points=0;self.generation=-1
        self.hold=DockHold();self.phase='CRUISE';self.stopped_at=None
        self.last_limit=None;self.last_publish=-1.;self.details={}

    def plan(self,msg):
        if msg.header.frame_id!='map' or not msg.poses:return
        self.plan_stamp=msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
        self.plan_points=len(msg.poses)

    def stopping_bound(self,v):
        # Conservative distance allowance for +a initial acceleration, unwind,
        # deceleration and jerk. Actual collision sweep uses the existing shaper.
        shape=self.node.cfg['isaac_command_profile']['command_smoothing']
        a=shape['linear_accel_decel_m_s2'];j=shape['linear_jerk_m_s3']
        return v*v/(2*a)+2*v*a/j+2*a*a*a/(j*j)

    def corridor_distance(self,maximum):
        grid=self.guard.grid
        if grid is None:return 0.
        x,y,yaw=self.node.pose;co,si=math.cos(yaw),math.sin(yaw)
        fp=self.node.cfg['footprint_m'];dx,dy=getattr(self,'direction',(1.,0.))
        front=max(px*dx+py*dy for px,py in fp)
        width=max(abs(-px*dy+py*dx) for px,py in fp)+self.settings['clearance_margin_m']
        found=maximum
        for row,columns in grid.blocked.items():
            wy=grid.origin[1]+(row+.5)*grid.resolution-y
            for col in columns:
                wx=grid.origin[0]+(col+.5)*grid.resolution-x
                bx,by=co*wx+si*wy,-si*wx+co*wy
                lx,ly=bx*dx+by*dy,-bx*dy+by*dx
                if front<lx<front+found and abs(ly)<=width+grid.resolution:
                    found=max(0.,lx-front-grid.resolution)
        return found

    def publish_limit(self,cap,now):
        # Jazzy DWB ignores absolute values equal to its base maximum after a
        # reduction. Positive percentages restore correctly at100%. Never use
        # SpeedLimit0 as a stop; final cmd_vel still owns stopping.
        if self.last_limit is None or abs(cap-self.last_limit)>1e-6 or now-self.last_publish>=.5:
            msg=SpeedLimit();msg.header.stamp=self.node.get_clock().now().to_msg()
            msg.header.frame_id='map';msg.percentage=True;msg.speed_limit=100.*float(cap)/self.maximum
            self.publisher.publish(msg);self.last_limit=cap;self.last_publish=now

    def forward(self,requested,now):
        started=time.monotonic()
        n=self.node
        holo=n.cfg.get('drive_model')=='mecanum_4wd'
        try:rx,ry,rw=twist3(requested)
        except (ValueError,TypeError):
            self.details=dict(phase=self.phase,blocked=True,reason='invalid_velocity_zeroed',output=[0.,0.,0.] if holo else [0.,0.])
            return pack_twist((0.,0.,0.),holo)
        if not holo and abs(ry)>1e-12:return (0.,0.)
        norm=math.hypot(rx,ry)
        self.direction=(rx/norm,ry/norm) if norm>1e-8 else (1.,0.)
        if self.generation!=n.goal_generation:
            self.generation=n.goal_generation
            right=getattr(n,'right_preference',None)
            self.phase='AVOIDING' if right and right.attempted else 'CRUISE'
            self.stopped_at=None;self.hold=DockHold();self.last_limit=None
        grid=self.guard.grid
        delay=max(0.,now-grid.stamp) if grid else 0.
        delay+=self.guard.settings['additional_latency_s']+.05+n.cfg['isaac_command_profile']['command_smoothing'].get('control_period_s',1/120)
        # Clear detour cruise is optional; legacy profiles retain slow speed.
        # Compute context distance at that actual permitted ceiling, while the
        # independent guard still sweeps measured AND requested motion.
        cruise=min(self.stage,self.avoidance) if self.phase=='AVOIDING' else self.stage
        lookahead_speed = cruise
        if self.maximum > self.maneuver_maximum:
            if rx <= 0. or ry != 0. or rw != 0.:
                cruise = min(cruise, self.maneuver_maximum)
            lookahead_speed = max(cruise, n.v)
        lookahead=self.stopping_bound(lookahead_speed)+delay*lookahead_speed+self.settings['clearance_margin_m']
        target=n.cfg['stations'][n.leg]['approach']
        distance=math.hypot(target[0]-n.pose[0],target[1]-n.pose[1])
        sensor_range=n.cfg['lidar']['obstacle_range_m']['value']
        detection_range=min(sensor_range,distance)
        obstacle=self.corridor_distance(max(lookahead,detection_range))
        relevant_obstacle=obstacle<detection_range
        cap=cruise
        if obstacle<lookahead or distance<lookahead:cap=min(cap,self.slow)
        if abs(rw)>self.settings['turn_threshold_rps']:cap=min(cap,self.turn)
        waiting_for_resume = self.phase in ('STOPPING', 'WAIT_REPLAN', 'WAIT_FBR')
        if waiting_for_resume:cap=min(cap,self.slow)
        if self.resume_source == 'nav2':self.publish_limit(cap,now)
        vx=max(-self.axis_caps[0],min(self.axis_caps[0],rx));vy=max(-self.axis_caps[1],min(self.axis_caps[1],ry))
        length=math.hypot(vx,vy)
        if length>cap:vx*=cap/length;vy*=cap/length
        w=max(-self.turn_w,min(self.turn_w,rw)) if abs(rw)>self.settings['turn_threshold_rps'] else rw
        w=max(-self.angular_maximum,min(self.angular_maximum,w))
        command=pack_twist((vx,vy,w),holo);zero=pack_twist((0.,0.,0.),holo)
        check=self.guard.check(command,now)
        geometry_ready=(not check['blocked'] or check.get('reason')=='occupied_braking_sweep')
        if ((self.phase=='CRUISE' and geometry_ready and relevant_obstacle) or
                (check['blocked'] and check.get('reason')=='occupied_braking_sweep'
                 and not waiting_for_resume)):
            self.phase='STOPPING';self.hold=DockHold();self.stopped_at=None
            n.event('normal_obstacle_stop_requested')
        if self.phase=='STOPPING':
            if self.hold.update(stopped(n.v, n.w, n.cfg['dock_entry']), now, n.cfg['dock']['hold_s']):
                self.phase = 'WAIT_FBR' if self.resume_source == 'fbr' else 'WAIT_REPLAN'
                self.stopped_at=now
                n.event('normal_obstacle_measured_stop')
            output=zero
        elif self.phase == 'WAIT_FBR':
            ready = (any(command) and self.stopped_at < n.nav_stamp
                     and fresh(n.nav_stamp, now, NAV_COMMAND_MAX_AGE_S) and not check['blocked']
                     and stopped(n.v, n.w, n.cfg['dock_entry'])
                     and (not holo or n.runtime_permit('travel_permit', now)))
            output = command if ready else zero
            if ready:
                self.phase = 'AVOIDING'
                n.event('normal_obstacle_fresh_fbr_command_resume')
        elif self.phase=='WAIT_REPLAN':
            if self.stopped_at<=self.plan_stamp<=now and not check['blocked']:
                right=getattr(n,'right_preference',None)
                target=right.choose(now,obstacle) if right and not right.attempted else None
                self.phase='AVOIDING'
                if target:
                    n.redirect_navigation(target,'RIGHT')
                    n.event('right_preference_selected');output=zero
                else:
                    if right and right.details.get('decision')=='fallback':n.event('right_preference_fallback_original_plan')
                    n.event('normal_obstacle_fresh_plan_resume');output=command
            else:output=zero
        else:
            output=zero if check['blocked'] else command
            # Near-obstacle/turn caps and the independent braking sweep remain
            # active at the explicitly configured clear-detour ceiling.
        self.details=dict(phase=self.phase,resume_source=self.resume_source,design_maximum_mps=self.maximum,
            design_maximum_rps=self.angular_maximum,stage_mps=self.stage,avoidance_cruise_mps=self.avoidance,context_mps=cap,
            obstacle_corridor_distance_m=obstacle,context_lookahead_m=lookahead,
            approach_distance_m=distance,relevant_corridor_obstacle=relevant_obstacle,plan_stamp=self.plan_stamp,plan_points=self.plan_points,
            measured_stop_sim_s=self.stopped_at,braking_check=check,requested=list(requested),output=list(output))
        self.details['computation_wall_s']=time.monotonic()-started
        return output
