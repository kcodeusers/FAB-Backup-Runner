"""Opt-in LiDAR-confirmed right passing waypoints for the EXISTING Nav2 client.
No cmd_vel publisher, peer GT input, learner, arm or fleet coordination.
"""
import math
from safety import angle, within


def footprint_at(pose, footprint):
    x,y,yaw=pose;c,s=math.cos(yaw),math.sin(yaw)
    return [(x+c*a-s*b,y+s*a+c*b) for a,b in footprint]


def interpolate_path(start, targets, footprint, step, bounds, grid, margin):
    """Conservative pose samples including rotation at each segment endpoint."""
    points=[];previous=list(start)
    for target in targets:
        dx,dy=target[0]-previous[0],target[1]-previous[1]
        length=math.hypot(dx,dy);heading=math.atan2(dy,dx) if length else previous[2]
        for origin,a,b in [(previous,previous[2],heading),(target,heading,target[2])]:
            count=max(1,math.ceil(abs(angle(b-a))*max(math.hypot(*p) for p in footprint)/step))
            for i in range(count+1):
                pose=[origin[0],origin[1],a+angle(b-a)*i/count]
                if not within(pose,bounds) or grid.collides(footprint_at(pose,footprint),margin):return None
        for i in range(max(1,math.ceil(length/step))+1):
            u=i/max(1,math.ceil(length/step));pose=[previous[0]+dx*u,previous[1]+dy*u,heading]
            if not within(pose,bounds) or grid.collides(footprint_at(pose,footprint),margin):return None
            points.append(pose[:2])
        previous=list(target)
    return points


class ScanVisibility:
    """Samples are real finite native LaserScan beams; NaN never means clear."""
    def __init__(self,node):
        from sensor_msgs.msg import LaserScan
        from rclpy.qos import qos_profile_sensor_data
        from tf2_ros import Buffer,TransformListener
        from rclpy.duration import Duration
        self.node=node;self.scans={};self.buffer=Buffer(cache_time=Duration(seconds=10.))
        self.listener=TransformListener(self.buffer,node)
        self.subscriptions=[node.create_subscription(LaserScan,'lidar_'+s+'/scan',lambda m,s=s:self.scans.__setitem__(s,m),qos_profile_sensor_data) for s in ['front','rear']]
        self.details={}
    def snapshots(self,now):
        from rclpy.time import Time
        out=[];self.details={}
        for label,m in self.scans.items():
            stamp=m.header.stamp.sec+m.header.stamp.nanosec/1e9
            if not 0<=now-stamp<=self.node.cfg['max_pose_age_s']:continue
            try:t=self.buffer.lookup_transform('map',m.header.frame_id,Time.from_msg(m.header.stamp))
            except Exception:continue
            q=t.transform.rotation;p=t.transform.translation
            yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
            out.append((m,p.x,p.y,yaw));self.details[label]=dict(stamp=stamp,frame=m.header.frame_id)
        return out
    @staticmethod
    def point_clear(point,snapshots,resolution):
        for m,x,y,yaw in snapshots:
            dx,dy=point[0]-x,point[1]-y;distance=math.hypot(dx,dy)
            theta=angle(math.atan2(dy,dx)-yaw);index=round((theta-m.angle_min)/m.angle_increment)
            if not 0<=index<len(m.ranges):continue
            # A directly measured beam within half a cell of this sample.
            # Full robot/padding collision is checked separately on the raw grid.
            count=max(0,math.floor(math.atan2(resolution/2,max(distance,.05))/m.angle_increment))
            for i in range(max(0,index-count),min(len(m.ranges),index+count+1)):
                r=m.ranges[i]
                if math.isfinite(r) and m.range_min<=r<=m.range_max and r>=distance+resolution:
                    return True
        return False


class RightHandPreference:
    def __init__(self,node,guard,visibility=None):
        self.node=node;self.guard=guard;self.settings=node.cfg['right_hand_preference']
        if node.cfg.get('position_source')!='simulator_ground_truth':raise ValueError('Current map/odom identity commissioning only; AMCL transform support unvalidated')
        keys=['global_map_resolution_m','entry_body_lengths','goal_buffer_body_lengths','visibility_sample_m','recheck_sim_s']
        if any(not math.isfinite(self.settings[k]) or self.settings[k]<=0 for k in keys):raise ValueError('Finite positive right preference geometry settings required')
        if 'max_passing_body_lengths' in self.settings and (not math.isfinite(self.settings['max_passing_body_lengths']) or self.settings['max_passing_body_lengths']<self.settings['entry_body_lengths']+.5):raise ValueError('Passing segment must extend beyond entry')
        self.visibility=visibility or ScanVisibility(node)
        self.reset()
    def reset(self):
        self.attempted=False;self.active=False;self.pending=None;self.targets=[];self.index=0;self.last_check=-1.;self.details={}
    def choose(self,now,obstacle_distance):
        self.attempted=True;n=self.node;g=self.guard.grid
        if g is None or g.frame!=n.cfg['robot_id']+'/odom' or not 0<=now-g.stamp<=n.cfg['max_pose_age_s']:
            self.details=dict(decision='fallback',reason='current_costmap_unavailable');return None
        start=n.pose[:];yaw=start[2];forward=(math.cos(yaw),math.sin(yaw));right=(math.sin(yaw),-math.cos(yaw))
        fp=n.cfg['footprint_m'];length=max(p[0] for p in fp)-min(p[0] for p in fp);width=max(p[1] for p in fp)-min(p[1] for p in fp)
        margin=n.cfg['navigation']['local_costmap']['footprint_padding']
        # One stationary equal-width obstacle can also be passed. Add the
        # supplied global map cell size; round outward to local-grid cells.
        offset=math.ceil((width+margin+self.settings['global_map_resolution_m'])/g.resolution)*g.resolution
        goal=n.cfg['stations'][n.leg]['approach'];remaining=(goal[0]-start[0])*forward[0]+(goal[1]-start[1])*forward[1]
        entry=self.settings['entry_body_lengths']*length
        exit=min(obstacle_distance+length,remaining-self.settings['goal_buffer_body_lengths']*length,
            self.settings.get('max_passing_body_lengths',math.inf)*length)
        self.details=dict(anchor=start,forward_xy=forward,right_xy=right,right_offset_m=offset,entry_forward_m=entry,exit_forward_m=exit,map_stamp=g.stamp,original_approach=goal[:],candidate_sides={})
        if exit<entry+length/2:
            self.details.update(decision='fallback',reason='insufficient_route_before_original_goal');return None
        snapshots=self.visibility.snapshots(now)
        self.details['scan_proof']=dict(self.visibility.details)
        for sign,name in [(1,'right'),(-1,'left')]:
            route=[[start[0]+forward[0]*s+sign*right[0]*offset,start[1]+forward[1]*s+sign*right[1]*offset,yaw] for s in [entry,exit]]
            samples=interpolate_path(start,route,fp,g.resolution,n.cfg['reservation']['center_bounds_m'],g,margin)
            valid=0;required=[]
            if samples:
                # Direct LiDAR evidence at route centers; the entire padded
                # shape is checked independently on the live obstacle grid.
                # A no-return beam is never converted into a clear ray.
                for point in samples[::max(1,round(self.settings['visibility_sample_m']/g.resolution))]:
                    dx,dy=point[0]-start[0],point[1]-start[1];lx=forward[0]*dx+forward[1]*dy;ly=-forward[1]*dx+forward[0]*dy
                    if min(p[0] for p in fp)-margin<=lx<=max(p[0] for p in fp)+margin and abs(ly)<=width/2+margin:continue
                    required.append(point)
                valid=sum(self.visibility.point_clear(point,snapshots,g.resolution) for point in required)
            clear=bool(samples is not None and snapshots and required and valid==len(required))
            self.details['candidate_sides'][name]=dict(clear=clear,collision_free=samples is not None,visible_samples=valid,required_samples=len(required),waypoints=route)
        chosen=self.details['candidate_sides']['right']
        if not chosen['clear']:
            self.details.update(decision='fallback',reason='right_obstructed_or_not_lidar_confirmed');return None
        self.targets=chosen['waypoints'];self.index=0;self.active=True
        self.details.update(decision='right',phase='CANCEL_ORIGINAL_THEN_ENTRY')
        return self.targets[0][:]
    def remaining_clear(self,now):
        if not self.active or self.pending or now-self.last_check<self.settings['recheck_sim_s']:return True
        self.last_check=now;g=self.guard.grid;n=self.node
        # Existing guard retains map/pose age handling. This only relinquishes
        # the preference on a newly occupied right route, never clears a cell.
        if g is None:return True
        margin=n.cfg['navigation']['local_costmap']['footprint_padding']
        route=self.targets[self.index:]
        clear=interpolate_path(n.pose,route,n.cfg['footprint_m'],g.resolution,n.cfg['reservation']['center_bounds_m'],g,margin) is not None
        if not clear:self.details.update(phase='FALLBACK',fallback_reason='right_route_newly_occupied')
        return clear
    def subgoal_arrived(self):
        self.index+=1
        if self.index<len(self.targets):
            self.details['phase']='RIGHT_EXIT';return self.targets[self.index][:]
        self.active=False;self.details['phase']='ORIGINAL_GOAL';return self.node.cfg['stations'][self.node.leg]['approach'][:]
    def abandon(self,reason):
        self.active=False;self.details.update(phase='FALLBACK',fallback_reason=reason)
        return self.node.cfg['stations'][self.node.leg]['approach'][:]
