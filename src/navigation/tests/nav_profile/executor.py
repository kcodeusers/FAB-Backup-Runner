"""External Jazzy smoke executor; sole final cmd_vel publisher; mock fleet and arm."""
import argparse
import json
import math
import time
from collections import deque
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.parameter import Parameter
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from nav2_msgs.action import NavigateToPose
from std_msgs.msg import String, Bool
from action_msgs.msg import GoalStatus
from lifecycle_msgs.srv import GetState
from safety import angle, fresh, dock_ok, departure_ok, within, CommandLedger, DockHold, sample_at_clock


class Executor(Node):
    def __init__(self, out):
        self.cfg = json.loads((Path(__file__).parent/'config/smoke.json').read_text())
        super().__init__('amr_smoke_executor', namespace=self.cfg['robot_id'],
            parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.out = out
        self.log = (out/'state.jsonl').open('w')
        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.state_pub = self.create_publisher(String, 'state', 10)
        self.done_pub = self.create_publisher(Bool, 'smoke_finished', 10)
        self.create_subscription(Odometry, 'odom', self.odom, 10)
        self.create_subscription(Twist, 'cmd_vel_nav', self.nav_command, 10)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.nav_lifecycle = self.create_client(GetState, 'bt_navigator/get_state')
        self.nav_active = False
        self.query_pending = False
        self.pose = None
        self.pose_stamp = -100.0
        self.pose_wall = -100.0
        self.odom_buffer = deque(maxlen=32)
        self.v = self.w = 0.0
        self.nav_cmd = (0.0,0.0)
        self.nav_stamp = -100.0
        self.state = 'STARTING'
        self.failure = None
        self.leg = 0
        self.events = []
        self.timing = {'travel_s':0.0,'wait_s':0.0,'dock_s':0.0}
        self.last = None
        self.hold = DockHold()
        self.dock_line_aligned=False
        self.egress_completed_leg=-1
        self.arm_started = None
        self.arm_reply = dict(done=False,travel_posture=True,load_valid=True)
        self.hold_anchor = None
        self.max_arm_drift = 0.0
        self.goal_handle = None
        self.ledger = CommandLedger()
        self.wall_start = time.monotonic()
        self.finished = False
        self.create_timer(0.05, self.tick)

    def now_s(self): return self.get_clock().now().nanoseconds/1e9

    def lifecycle_reply(self, future):
        self.query_pending = False
        self.nav_active = future.result().current_state.id == 3

    def odom(self, msg):
        q = msg.pose.pose.orientation
        p = msg.pose.pose.position
        if msg.header.frame_id != f"{self.cfg['robot_id']}/odom" or msg.child_frame_id != f"{self.cfg['robot_id']}/base_link":
            self.fail('odometry_frame_mismatch'); return
        pose = [p.x,p.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))]
        stamp = msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
        self.pose_wall = time.monotonic()
        self.odom_buffer.append((stamp,pose,math.hypot(msg.twist.twist.linear.x,msg.twist.twist.linear.y),msg.twist.twist.angular.z))

    def nav_command(self,msg):
        self.nav_cmd = (msg.linear.x,msg.angular.z)
        self.nav_stamp = self.now_s()

    def event(self, name):
        e = dict(event=name,stamp=self.now_s(),run_id=self.out.name,
                 command_id=f'smoke_{min(self.leg,len(self.cfg["stations"])-1)}',leg=self.leg)
        self.events.append(e)
        self.log.write(json.dumps(e)+'\n')
        self.get_logger().info(name+f' leg={self.leg}')

    def fail(self,reason):
        if self.state=='FAULT': return
        self.failure = reason
        self.state = 'FAULT'
        self.event('move_failed:'+reason)
        if self.goal_handle: self.goal_handle.cancel_goal_async()

    def send_goal(self):
        previous=self.leg-1
        if self.cfg.get('egress_to_approach',False) and previous>=0 and previous!=self.egress_completed_leg:
            self.leg=previous
            self.state='UNDOCKING'
            self.dock_line_aligned=False
            self.hold=DockHold()
            self.event('amr_egress_started')
            return
        station = self.cfg['stations'][self.leg]
        payload = dict(job_id='mock_transport',robot_id=self.cfg['robot_id'],
            station_id=station['station_id'],carrier_id='mock_carrier',frame_id='map')
        if not self.ledger.accept(f'smoke_{self.leg}',payload): return
        self.state = 'NAVIGATING'
        self.nav_stamp = -100
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id='map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x,goal.pose.pose.position.y = station['approach'][:2]
        goal.pose.pose.orientation.z = math.sin(station['approach'][2]/2)
        goal.pose.pose.orientation.w = math.cos(station['approach'][2]/2)
        future = self.nav.send_goal_async(goal)
        future.add_done_callback(self.accepted)
        self.event('move_accepted')

    def accepted(self,future):
        self.goal_handle = future.result()
        if not self.goal_handle.accepted:
            self.fail('nav_goal_rejected'); return
        if self.state!='NAVIGATING':
            self.goal_handle.cancel_goal_async(); return
        self.goal_handle.get_result_async().add_done_callback(self.arrived)

    def arrived(self,future):
        result = future.result()
        self.goal_handle = None
        if self.state!='NAVIGATING': return
        if result.status!=GoalStatus.STATUS_SUCCEEDED:
            self.fail(f'nav_result_{result.status}'); return
        self.event('approach_arrived')
        # Action terminal result is the handover barrier. Old Nav2 output is gated.
        self.state='DOCKING'
        self.dock_line_aligned=False

    def tick(self):
        now = self.now_s()
        if self.last is not None and now < self.last:
            self.fail('clock_reset_new_run_required')
        dt = max(0,now-(self.last if self.last is not None else now))
        self.last = now
        # DDS does not order /clock and odom across topics. Use a sample at or
        # before the current clock rather than treating a newer sample as stale.
        sample=sample_at_clock(self.odom_buffer,now)
        if sample:
            self.pose_stamp,self.pose,self.v,self.w=sample
        if self.state in ('NAVIGATING','UNDOCKING'): self.timing['travel_s'] += dt
        elif self.state=='DOCKING': self.timing['dock_s'] += dt
        elif self.state in ('STARTING','WAIT_DEPARTURE'): self.timing['wait_s'] += dt
        valid = self.pose is not None and fresh(self.pose_stamp,now,self.cfg['max_pose_age_s'])
        reservation = now <= self.cfg['reservation']['valid_until_sim_s']
        if self.state!='STARTING' and (not valid or not reservation):
            self.fail('pose_stale' if not valid else 'reservation_expired_occupancy_retained')
        if self.pose and not within(self.pose,self.cfg['reservation']['center_bounds_m']):
            self.fail('outside_reserved_corridor')
        if now>self.cfg['timeout_sim_s']: self.fail('timeout')
        output = (0.0,0.0)
        station = self.cfg['stations'][min(self.leg,len(self.cfg['stations'])-1)]
        target = station['dock']
        if self.state=='STARTING' and not self.nav_active and not self.query_pending and self.nav_lifecycle.service_is_ready():
            self.query_pending=True
            self.nav_lifecycle.call_async(GetState.Request()).add_done_callback(self.lifecycle_reply)
        if self.state=='STARTING' and valid and self.nav_active and self.nav.server_is_ready(): self.send_goal()
        if self.state=='NAVIGATING' and valid and reservation:
            if fresh(self.nav_stamp,now,0.2): output=self.nav_cmd
        elif self.state=='DOCKING' and valid and reservation:
            entry=self.cfg.get('dock_entry',self.cfg['dock'])
            control=self.cfg.get('dock_control',{})
            direction=station.get('dock_direction',1)
            dx,dy=target[0]-self.pose[0],target[1]-self.pose[1]
            distance=math.hypot(dx,dy)
            heading=angle(math.atan2(dy,dx)-self.pose[2]+(math.pi if direction<0 else 0.))
            if distance>entry['position_m']:
                output=(direction*min(control.get('max_linear_mps',.08),.5*distance) if abs(heading)<0.25 else 0.0,
                        max(-0.25,min(0.25,1.2*heading)))
                if control.get('align_before_translation',False):
                    if self.dock_line_aligned and abs(heading)>2*entry['yaw_rad']: self.dock_line_aligned=False
                    if not self.dock_line_aligned and abs(heading)<=entry['yaw_rad']: self.dock_line_aligned=True
                    output=(output[0],0.) if self.dock_line_aligned else (0.,output[1])
            elif abs(angle(target[2]-self.pose[2]))>entry['yaw_rad']:
                output=(0.0,max(-0.2,min(0.2,1.2*angle(target[2]-self.pose[2]))))
            if output[1]!=0:
                output=(output[0],math.copysign(max(control.get('min_angular_rps',0.),abs(output[1])),output[1]))
            if self.hold.update(dock_ok(self.pose,target,self.v,self.w,reservation,entry),now,entry['hold_s']):
                self.state='ARM_HOLD'
                self.arm_started=now
                self.arm_reply = dict(done=False,travel_posture=False,load_valid=True)
                self.hold_anchor=self.pose[:]
                self.event('amr_arrived_docked')
                self.event('mock_arm_started')
                output=(0.0,0.0)
        elif self.state=='UNDOCKING' and valid and reservation:
            # Departure permission was consumed before entering this AMR-only phase.
            # No Nav2 goal is active until the robot has left the close work area.
            entry=self.cfg.get('dock_entry',self.cfg['dock'])
            control=self.cfg.get('dock_control',{})
            exit_target=station['approach']
            direction=-station.get('dock_direction',1)
            dx,dy=exit_target[0]-self.pose[0],exit_target[1]-self.pose[1]
            distance=math.hypot(dx,dy)
            heading=angle(math.atan2(dy,dx)-self.pose[2]+(math.pi if direction<0 else 0.))
            if distance>entry['position_m']:
                if self.dock_line_aligned and abs(heading)>2*entry['yaw_rad']: self.dock_line_aligned=False
                if not self.dock_line_aligned and abs(heading)<=entry['yaw_rad']: self.dock_line_aligned=True
                output=(direction*min(control.get('max_linear_mps',.08),.5*distance),0.) if self.dock_line_aligned else (0.,max(-.25,min(.25,1.2*heading)))
            elif abs(angle(exit_target[2]-self.pose[2]))>entry['yaw_rad']:
                output=(0.,max(-.2,min(.2,1.2*angle(exit_target[2]-self.pose[2]))))
            if output[1]!=0:
                output=(output[0],math.copysign(max(control.get('min_angular_rps',0.),abs(output[1])),output[1]))
            if self.hold.update(dock_ok(self.pose,exit_target,self.v,self.w,reservation,entry),now,entry['hold_s']):
                self.event('amr_egress_complete')
                self.egress_completed_leg=self.leg
                self.leg+=1
                self.hold=DockHold()
                self.send_goal()
                output=(0.,0.)
        elif self.state=='ARM_HOLD':
            drift=math.hypot(self.pose[0]-self.hold_anchor[0],self.pose[1]-self.hold_anchor[1])
            self.max_arm_drift=max(self.max_arm_drift,drift)
            if not dock_ok(self.pose,target,self.v,self.w,reservation,self.cfg['dock']):
                self.fail('stop_lost_during_mock_arm')
            elif now-self.arm_started>=self.cfg['mock_arm_duration_s']:
                self.arm_reply = dict(done=True,travel_posture=True,load_valid=True)
                self.event('mock_arm_finished')
                self.state='WAIT_DEPARTURE'
                self.departure_time=now+0.5
        elif self.state=='WAIT_DEPARTURE':
            # Explicitly synthetic replies. Completion alone is insufficient.
            if not dock_ok(self.pose,target,self.v,self.w,reservation,self.cfg['dock']):
                self.fail('stop_lost_waiting_departure')
            elif departure_ok(self.arm_reply['done'],self.arm_reply['travel_posture'],
                              self.arm_reply['load_valid'],reservation and now>=self.departure_time):
                self.event('mock_fleet_departure_permitted')
                self.leg+=1
                if self.leg==len(self.cfg['stations']):
                    self.state='COMPLETE'
                    self.event('amr_smoke_complete')
                else:
                    self.hold=DockHold()
                    self.send_goal()
        if self.state in ('FAULT','COMPLETE'): output=(0.0,0.0)
        msg=Twist()
        msg.linear.x,msg.angular.z=output
        self.cmd_pub.publish(msg)
        station=self.cfg['stations'][min(self.leg,len(self.cfg['stations'])-1)]
        target=station['dock']
        row=dict(stamp=now,run_id=self.out.name,frame_id='map',robot_id=self.cfg['robot_id'],job_id='mock_transport',
            command_id=f'smoke_{min(self.leg,len(self.cfg["stations"])-1)}',station_id=station['station_id'],carrier_id='mock_carrier',
            state=self.state,pose=self.pose,actual_speed=[self.v,self.w],position_valid=valid,
            position_source=self.cfg['position_source'],occupied_segment='smoke_lane',
            occupancy_clearance='not_inferred_from_timeout',dock_error_m=None if not self.pose else math.hypot(target[0]-self.pose[0],target[1]-self.pose[1]),
            failure=self.failure,timing=self.timing.copy(),final_command=output,
            arm_integration='mock',arm_reply=self.arm_reply.copy(),fleet_integration='mock',move_allowed=self.state=='NAVIGATING')
        self.state_pub.publish(String(data=json.dumps(row)))
        self.log.write(json.dumps(row)+'\n')
        if self.state in ('FAULT','COMPLETE') and not self.finished:
            self.finished=True
            result=dict(status=self.state,failure=self.failure,events=self.events,timing=self.timing,
                mock_arm_max_drift_m=self.max_arm_drift,isaac_physics=True,nav2=True,
                localization='ground_truth_not_AMCL',robot=self.cfg['base'],arm='mock',fleet='mock',
                transport_complete_claimed=False)
            (self.out/'result.json').write_text(json.dumps(result,indent=2))


def main():
    p=argparse.ArgumentParser();p.add_argument('--run-dir',type=Path,required=True);args=p.parse_args()
    rclpy.init(); node=Executor(args.run_dir)
    try:
        while rclpy.ok() and not node.finished and time.monotonic()-node.wall_start<node.cfg.get('wall_watchdog_s',230):
            rclpy.spin_once(node,timeout_sec=0.1)
            if node.pose is not None and time.monotonic()-node.pose_wall>1:
                node.fail('wall_watchdog_no_odom')
                node.tick()  # simulation-time timer can stop with /clock
        if not node.finished:
            node.fail('wall_watchdog_timeout');node.tick()
        for _ in range(10):
            node.cmd_pub.publish(Twist())
            node.done_pub.publish(Bool(data=True))
            rclpy.spin_once(node,timeout_sec=0.02)
    finally:
        node.log.close();node.destroy_node();rclpy.shutdown()
    return 0 if node.state=='COMPLETE' else 1

if __name__=='__main__': raise SystemExit(main())
