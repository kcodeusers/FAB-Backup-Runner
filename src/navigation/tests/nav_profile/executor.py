"""External Jazzy smoke executor; sole final cmd_vel publisher; mock fleet and arm."""
import argparse
import json
import math
import time
from collections import deque
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.parameter import Parameter
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import String, Bool
from action_msgs.msg import GoalStatus
import sys
from pathlib import Path
_helpers=Path(__file__).resolve().parents[2]/'scripts'
if _helpers.is_dir():sys.path.insert(0,str(_helpers))
from drive_contract import twist3,pack_twist
from safety import (NAV_COMMAND_MAX_AGE_S, angle, fresh, dock_ok, departure_ok, within,
                    CommandLedger, DockHold, sample_at_clock, fine_dock_twist)


def navigation_client(node, backend):
    """주행 목표를 보낼 곳. fbr = FBR 주행 노드의 FbrGoto 작업 (최종 통합), nav2 = Nav2 NavigateToPose (예전 시험 경로).
    둘 다 같은 꼴(send_goal_async · server_is_ready · 결과 status/error_code)이라 아래 실행기 코드는 같다."""
    if backend == 'fbr':
        from fab_interfaces.action import FbrGoto
        from fab_interfaces.transport import JobClient
        return JobClient(node, FbrGoto, 'fbr_nav/goto'), None
    from rclpy.action import ActionClient
    from nav2_msgs.action import NavigateToPose
    from lifecycle_msgs.srv import GetState
    return ActionClient(node, NavigateToPose, 'navigate_to_pose'), node.create_client(GetState, 'bt_navigator/get_state')


def nav_retry_codes():
    """우측 우회(right_hand_preference) 중 Nav2 가 경로를 못 찾았을 때의 오류 번호 (FBR 은 106 만 냄)."""
    try:
        from nav2_msgs.action import ComputePathToPose, FollowPath
    except ImportError:
        return ()
    return (ComputePathToPose.Result.NO_VALID_PATH, ComputePathToPose.Result.GOAL_OCCUPIED,
            ComputePathToPose.Result.START_OCCUPIED, FollowPath.Result.NO_VALID_CONTROL,
            FollowPath.Result.FAILED_TO_MAKE_PROGRESS, FollowPath.Result.PATIENCE_EXCEEDED)


class Executor(Node):
    def __init__(self, out, backend=False, config_path=None):
        self.cfg = json.loads((config_path or Path(__file__).parent/'config/smoke.json').read_text())
        super().__init__('amr_smoke_executor', namespace=self.cfg['robot_id'],
            parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.holonomic=self.cfg.get('drive_model')=='mecanum_4wd'
        self.drive_status=None
        self.stationary_buffer = deque(maxlen=32)
        if self.holonomic:self.create_subscription(String,'drive_status',self.runtime_status,10)
        self.out = out
        self.log = (out/'state.jsonl').open('w')
        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.state_pub = self.create_publisher(String, 'state', 10)
        self.done_pub = self.create_publisher(Bool, 'smoke_finished', 10)
        self.create_subscription(Odometry, 'odom', self.odom, 10)
        self.create_subscription(Twist, 'cmd_vel_nav', self.nav_command, 10)
        self.nav_backend = self.cfg.get('navigation_backend', 'nav2')
        self.nav, self.nav_lifecycle = navigation_client(self, self.nav_backend)
        self.nav_active = False
        self.query_pending = False
        self.pose = None
        self.pose_stamp = -100.0
        self.pose_wall = -100.0
        self.odom_buffer = deque(maxlen=32)
        self.v = self.w = self.forward_v = self.lateral_v = 0.0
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
        self.dock_approach_refined=False
        self.egress_completed_leg=-1
        self.arm_started = None
        self.departure_advance_pending=False
        self.arm_reply = dict(done=False,travel_posture=True,load_valid=True)
        self.hold_anchor = None
        self.max_arm_drift = 0.0
        self.goal_handle = None
        self.nav_pending = False
        self.nav_terminal = True
        self.goal_generation = 0
        self.nav_feedback = None
        self.cancel_info = {}
        self.cancel_hold = DockHold()
        self.obstacle_guard = None
        self.obstacle_wait = None
        self.navigation_speed_guard = None
        self.right_preference = None
        self.nav_goal_purpose = 'ORIGINAL'
        self.nav_goal_sent_sim = -100.
        self.backend_job = None
        self.backend = None
        self.ledger = CommandLedger()
        self.wall_start = time.monotonic()
        self.finished = False
        if self.cfg.get('dock_obstacle_guard',{}).get('enabled'):
            from dock_obstacle_guard import DockObstacleGuard
            self.obstacle_guard = DockObstacleGuard(self)
        if self.cfg.get('navigation_speed_control',{}).get('enabled'):
            if self.obstacle_guard is None:raise ValueError('Navigation speed control requires existing raw-costmap guard')
            from navigation_speed_guard import NavigationSpeedGuard
            self.navigation_speed_guard=NavigationSpeedGuard(self,self.obstacle_guard)
        if self.cfg.get('right_hand_preference',{}).get('enabled'):
            if self.navigation_speed_guard is None:raise ValueError('Right preference requires the existing navigation/costmap guards')
            from right_hand_preference import RightHandPreference
            self.right_preference=RightHandPreference(self,self.obstacle_guard)
        if backend:
            from device_job_server import DeviceJobServer
            self.backend = DeviceJobServer(self)
        self.create_timer(0.05, self.tick)

    def now_s(self): return self.get_clock().now().nanoseconds/1e9

    def lifecycle_reply(self, future):
        self.query_pending = False
        try:
            self.nav_active = future.result().current_state.id == 3
        except Exception as error:
            self.fail(f"nav_lifecycle_exception:{error}")

    def odom(self, msg):
        q = msg.pose.pose.orientation
        p = msg.pose.pose.position
        if msg.header.frame_id != f"{self.cfg['robot_id']}/odom" or msg.child_frame_id != f"{self.cfg['robot_id']}/base_link":
            self.fail('odometry_frame_mismatch'); return
        pose = [p.x,p.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))]
        stamp = msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
        self.pose_wall = time.monotonic()
        self.odom_buffer.append((stamp,pose,math.hypot(msg.twist.twist.linear.x,msg.twist.twist.linear.y),msg.twist.twist.angular.z,msg.twist.twist.linear.x,msg.twist.twist.linear.y))

    def runtime_status(self,msg):
        try:
            status=json.loads(msg.data)
            if status.get('robot_id')!=self.cfg['robot_id'] or not math.isfinite(status['stamp']):return
            if type(status.get('travel_permit')) is not bool or type(status.get('arm_work_permit')) is not bool:return
            self.drive_status=status
            sample = status.get('stationary_observation')
            if isinstance(sample, dict):
                stamp = sample.get('sample_end_s', status['stamp'])
                if isinstance(stamp, (float, int)) and math.isfinite(stamp):
                    self.stationary_buffer.append((stamp, sample))
        except (ValueError,TypeError,KeyError):return
    def runtime_permit(self,key,now):
        if not getattr(self,'holonomic',False):return True
        status=self.drive_status
        return bool(status and fresh(status['stamp'],now,self.cfg['max_pose_age_s']) and status.get(key) is True)

    def dock_motion(self, now):
        if not self.cfg.get('shared_stationary_observation', False):
            return self.v, self.w
        current = sample_at_clock(self.stationary_buffer, now)
        sample = current[1] if current else {}
        try:
            stamp = float(sample['sample_end_s'])
            linear = float(sample['linear_speed_m_s'])
            angular = float(sample['angular_speed_rad_s'])
            if (sample.get('valid') is True and sample.get('frame_id') == 'world'
                and fresh(stamp, now, self.cfg['max_pose_age_s'])
                and math.isfinite(linear) and linear >= 0.
                and math.isfinite(angular) and angular >= 0.):
                return linear, angular
        except (KeyError, TypeError, ValueError):
            pass
        return math.inf, math.inf

    def nav_command(self,msg):
        try:self.nav_cmd=pack_twist((msg.linear.x,msg.linear.y,msg.angular.z),getattr(self,'holonomic',False))
        except (ValueError,TypeError):self.fail('invalid_nav_velocity');return
        self.nav_stamp = self.now_s()

    def event(self, name):
        e = dict(event=name,stamp=self.now_s(),run_id=self.out.name,
                 command_id=f'smoke_{min(self.leg,len(self.cfg["stations"])-1)}',leg=self.leg)
        if self.backend_job: e.update(command_id=self.backend_job.job_id, job_id=self.backend_job.job_id)
        self.events.append(e)
        self.log.write(json.dumps(e)+'\n')
        self.get_logger().info(name+f' leg={self.leg}')

    def fail(self,reason):
        if self.state=='FAULT': return
        self.failure = reason
        right=getattr(self,'right_preference',None)
        if right:right.pending=None;right.active=False
        self.state = 'FAULT'
        self.event('move_failed:'+reason)
        self.request_nav_cancel()

    def send_goal(self):
        if getattr(self,'holonomic',False) and not self.runtime_permit('travel_permit',self.now_s()):
            self.state='WAIT_TRAVEL_PERMIT';self.departure_advance_pending=False
            return
        previous=self.leg-1
        if self.cfg.get('egress_to_approach',False) and previous>=0 and previous!=self.egress_completed_leg:
            self.leg=previous
            self.state='UNDOCKING'
            self.dock_line_aligned=False
            self.dock_approach_refined=False
            self.hold=DockHold()
            self.event('amr_egress_started')
            return
        station = self.cfg['stations'][self.leg]
        if station.get('role') == 'egress_only':
            # Arrival is measured by the preceding UNDOCKING branch.
            if (previous < 0 or self.egress_completed_leg != previous
                or self.leg != len(self.cfg['stations']) - 1
                or station.get('arm')
                or station['approach'] != self.cfg['stations'][previous]['approach']
                or station['dock'] != station['approach']):
                self.fail('invalid_terminal_egress')
                return
            self.state = 'COMPLETE'
            self.event('amr_smoke_complete')
            return
        payload = dict(job_id='mock_transport',robot_id=self.cfg['robot_id'],
            station_id=station['station_id'],carrier_id='mock_carrier',frame_id='map')
        if not self.ledger.accept(f'smoke_{self.leg}',payload): return
        self.state = 'NAVIGATING'
        if self.right_preference:self.right_preference.reset()
        self.send_navigation_pose(station['approach'],'ORIGINAL')
        self.event('move_accepted')

    def send_navigation_pose(self, pose, purpose):
        # One existing ActionClient, one live goal. Local waypoints never
        # change the assigned station, ledger, job, docking or arm state.
        self.nav_stamp=-100.;self.nav_cmd=(0.,0.)
        self.nav_goal_purpose=purpose;self.nav_goal_sent_sim=self.now_s()
        if self.nav_backend == 'fbr':
            goal = self.nav.job_type.Goal(x=float(pose[0]), y=float(pose[1]), yaw=float(pose[2]), purpose=str(purpose))
        else:
            from nav2_msgs.action import NavigateToPose
            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id='map'
            goal.pose.header.stamp = self.get_clock().now().to_msg()
            goal.pose.pose.position.x,goal.pose.pose.position.y = pose[:2]
            goal.pose.pose.orientation.z = math.sin(pose[2]/2)
            goal.pose.pose.orientation.w = math.cos(pose[2]/2)
        self.nav_feedback = None
        self.cancel_info = {}
        self.goal_generation += 1
        generation = self.goal_generation
        self.nav_pending = True
        self.nav_terminal = False
        try:
            future = self.nav.send_goal_async(goal, feedback_callback=lambda msg: self.feedback(msg, generation))
            future.add_done_callback(lambda f: self.accepted(f, generation))
        except Exception as error:
            self.nav_pending = False
            self.fail(f'nav_send_exception:{error}')

    def redirect_navigation(self, pose, purpose):
        right=self.right_preference
        if self.state!='NAVIGATING' or right.pending:return
        right.pending=dict(pose=list(pose),purpose=purpose)
        self.redirect_hold=DockHold()
        self.nav_cmd=(0.,0.);self.nav_stamp=-100.;self.cancel_info={}
        self.request_nav_cancel()

    def continue_navigation_redirect(self, now):
        right=self.right_preference
        if self.state!='NAVIGATING' or not right.pending:return
        stopped=(self.nav_terminal and not self.nav_pending and
            self.v<=self.cfg['dock_entry']['linear_mps'] and abs(self.w)<=self.cfg['dock_entry']['angular_rps'])
        if self.redirect_hold.update(stopped,now,self.cfg['dock']['hold_s']):
            pending=right.pending;right.pending=None
            if pending['purpose']=='RIGHT':right.details['phase']='RIGHT_ENTRY'
            self.send_navigation_pose(pending['pose'],pending['purpose'])
            self.event('right_preference_redirect_after_terminal_and_measured_stop')


    def feedback(self, message, generation):
        if generation != self.goal_generation or self.state!='NAVIGATING': return
        f = message.feedback
        if self.nav_backend == 'fbr':
            remaining, eta = float(f.distance_remaining_m), float(f.estimated_time_remaining_s)
        else:
            remaining = float(f.distance_remaining)
            eta = f.estimated_time_remaining.sec+f.estimated_time_remaining.nanosec/1e9
        if not math.isfinite(remaining) or not math.isfinite(eta): return
        self.nav_feedback = dict(distance_remaining_m=remaining, estimated_time_remaining_s=eta,
            received_sim_s=self.now_s(), pose_scope=('FBR' if self.nav_backend == 'fbr' else 'Nav2')+' feedback; not final stopped pose',
            target_purpose=getattr(self,'nav_goal_purpose','ORIGINAL'))

    def accepted(self, future, generation):
        try:
            handle = future.result()
        except Exception as error:
            if generation == self.goal_generation:
                self.nav_pending = False
                self.fail(f'nav_accept_exception:{error}')
            return
        if generation != self.goal_generation:
            if handle.accepted:
                try: handle.cancel_goal_async()
                except Exception as error: self.get_logger().error(f'old_goal_cancel_exception:{error}')
            return
        self.nav_pending = False
        if not handle.accepted:
            self.nav_terminal = True
            if self.state!='CANCELING': self.fail('nav_goal_rejected')
            return
        self.goal_handle = handle
        try:
            handle.get_result_async().add_done_callback(lambda f: self.arrived(f, generation))
        except Exception as error:
            self.fail(f'nav_result_request_exception:{error}')
        if self.state!='NAVIGATING' or (getattr(self,'right_preference',None) and self.right_preference.pending): self.request_nav_cancel()

    def arrived(self, future, generation):
        if generation != self.goal_generation: return
        try:
            response = future.result()
        except Exception as error:
            self.fail(f'nav_result_exception:{error}')
            return
        self.goal_handle = None
        self.nav_terminal = True
        result = response.result
        self.cancel_info['action_terminal_status'] = response.status
        self.cancel_info['nav_error_code'] = int(result.error_code)
        self.cancel_info['nav_error_msg'] = result.error_msg
        if self.state!='NAVIGATING': return
        right=getattr(self,'right_preference',None)
        if right and right.pending:
            if response.status not in (GoalStatus.STATUS_CANCELED,GoalStatus.STATUS_SUCCEEDED) or result.error_code!=0:
                self.fail(f'nav_redirect_terminal_error:status={response.status},code={result.error_code},message={result.error_msg}')
                return
            self.event('right_preference_old_action_terminal')
            return
        if right and getattr(self,'nav_goal_purpose','ORIGINAL')!='ORIGINAL':
            if response.status==GoalStatus.STATUS_SUCCEEDED and result.error_code==0:
                pose=right.subgoal_arrived();self.event('right_preference_waypoint_reached')
            elif response.status==GoalStatus.STATUS_ABORTED and result.error_code in nav_retry_codes():
                pose=right.abandon(f'nav_status={response.status},code={result.error_code}')
                self.redirect_navigation(pose,'ORIGINAL')
                self.event('right_preference_fallback_nav_result')
                return
            else:
                # TF, plugin/configuration, timeout or unsolicited cancel must
                # retain the existing fault/stop boundary, never restart motion.
                self.fail(f'nav_waypoint_terminal_error:status={response.status},code={result.error_code},message={result.error_msg}')
                return
            self.send_navigation_pose(pose,'RIGHT' if right.active else 'ORIGINAL')
            return
        if response.status!=GoalStatus.STATUS_SUCCEEDED or result.error_code!=0:
            self.fail(f'nav_result_status={response.status},code={result.error_code},message={result.error_msg}')
            return
        self.event('approach_arrived')
        self.state='DOCKING'
        self.dock_line_aligned=False
        self.dock_approach_refined=False

    def request_nav_cancel(self):
        if not self.goal_handle or self.cancel_info.get('request_sent'): return
        self.cancel_info['request_sent'] = True
        self.cancel_info['requested_sim_s'] = self.now_s()
        try:
            generation=self.goal_generation
            self.goal_handle.cancel_goal_async().add_done_callback(lambda f: self.canceled_response(f,generation))
        except Exception as error:
            self.cancel_info['error'] = str(error)

    def canceled_response(self, future, generation=None):
        if generation is not None and generation != self.goal_generation: return
        try:
            self.cancel_info['acknowledged'] = bool(future.result().goals_canceling)
            self.cancel_info['ack_sim_s'] = self.now_s()
        except Exception as error:
            self.cancel_info['error'] = str(error)
        self.event('nav_cancel_response')

    def cancel_move(self, reason):
        if self.state in ('CANCELING','CANCELLED','FAULT'): return
        previous_state=self.state
        right=getattr(self,'right_preference',None)
        if right:right.pending=None;right.active=False
        self.state='CANCELING'
        self.cancel_info = dict(reason=reason, from_state=previous_state, requested_sim_s=self.now_s())
        self.nav_cmd = (0.,0.)
        self.nav_stamp = -100.
        self.cancel_hold = DockHold()
        self.request_nav_cancel()
        self.event('move_cancel_requested')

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
            self.pose_stamp,self.pose,self.v,self.w=sample[:4]
            self.forward_v=sample[4]
            self.lateral_v=sample[5] if len(sample)>5 else 0.
        if self.backend: self.backend.check_cancel()
        if self.state in ('NAVIGATING','UNDOCKING'): self.timing['travel_s'] += dt
        elif self.state=='DOCKING': self.timing['dock_s'] += dt
        elif self.state in ('STARTING','WAIT_DEPARTURE','WAIT_WORK_PERMIT','WAIT_TRAVEL_PERMIT'): self.timing['wait_s'] += dt
        valid = self.pose is not None and fresh(self.pose_stamp,now,self.cfg['max_pose_age_s'])
        dock_v, dock_w = self.dock_motion(now)
        reservation = now <= self.cfg['reservation']['valid_until_sim_s']
        if self.state not in ('STARTING','IDLE') and (not valid or not reservation):
            self.fail('pose_stale' if not valid else 'reservation_expired_occupancy_retained')
        if self.pose and not within(self.pose,self.cfg['reservation']['center_bounds_m']):
            self.fail('outside_reserved_corridor')
        if now>self.cfg['timeout_sim_s']: self.fail('timeout')
        output = (0.0,0.0)
        station = self.cfg['stations'][min(self.leg,len(self.cfg['stations'])-1)]
        target = station['dock']
        if self.nav_lifecycle is None:                    # FBR: 이동 목표 작업 서버가 보이면 준비됨
            if self.state in ('STARTING','IDLE') and not self.nav_active: self.nav_active = self.nav.server_is_ready()
        elif self.state in ('STARTING','IDLE') and not self.nav_active and not self.query_pending and self.nav_lifecycle.service_is_ready():
            from lifecycle_msgs.srv import GetState
            self.query_pending=True
            self.nav_lifecycle.call_async(GetState.Request()).add_done_callback(self.lifecycle_reply)
        if self.state=='STARTING' and valid and self.nav_active and self.nav.server_is_ready() and self.runtime_permit('travel_permit',now): self.send_goal()
        if self.state=='NAVIGATING' and valid and reservation:
            right=self.right_preference
            if right and right.pending:self.continue_navigation_redirect(now)
            if right and right.active and not right.remaining_clear(now):
                self.redirect_navigation(right.abandon('right_route_newly_occupied'),'ORIGINAL')
                self.event('right_preference_fallback_new_obstacle')
            waiting=right and (right.pending or self.nav_pending or self.navigation_speed_guard.plan_stamp<self.nav_goal_sent_sim)
            if not waiting:
                if fresh(self.nav_stamp, now, NAV_COMMAND_MAX_AGE_S): output=self.nav_cmd
                if self.navigation_speed_guard:
                    output=self.navigation_speed_guard.forward(output,now)
        elif self.state=='DOCKING' and valid and reservation:
            entry=self.cfg.get('dock_entry',self.cfg['dock'])
            control=self.cfg.get('dock_control',{})
            refining=control.get('refine_approach_pose',False) and not self.dock_approach_refined
            dock_target=station['approach'] if refining else target
            direction=1 if refining else station.get('dock_direction',1)
            dx,dy=dock_target[0]-self.pose[0],dock_target[1]-self.pose[1]
            distance=math.hypot(dx,dy)
            heading=angle(math.atan2(dy,dx)-self.pose[2]+(math.pi if direction<0 else 0.))
            if distance>entry['position_m']:
                output=(direction*min(control.get('max_linear_mps',.08),.5*distance) if abs(heading)<0.25 else 0.0,
                        max(-0.25,min(0.25,1.2*heading)))
                if control.get('align_before_translation',False):
                    if self.dock_line_aligned and abs(heading)>2*entry['yaw_rad']: self.dock_line_aligned=False
                    if not self.dock_line_aligned and abs(heading)<=entry['yaw_rad']: self.dock_line_aligned=True
                    output=(output[0],0.) if self.dock_line_aligned else (0.,output[1])
            elif abs(angle(dock_target[2]-self.pose[2]))>entry['yaw_rad']:
                output=(0.0,max(-0.2,min(0.2,1.2*angle(dock_target[2]-self.pose[2]))))
            if output[1]!=0:
                output=(output[0],math.copysign(max(control.get('min_angular_rps',0.),abs(output[1])),output[1]))
            if self.holonomic:
                correction = fine_dock_twist(self.pose, dock_target, entry, control)
                if correction is not None:
                    output = correction
            clear = True
            if self.obstacle_guard:
                self.obstacle_wait = self.obstacle_guard.check(pack_twist(output,getattr(self,'holonomic',False)),now)
                clear = not self.obstacle_wait['blocked']
                if not clear: output=(0.,0.)
            if self.hold.update(clear and dock_ok(self.pose,dock_target,dock_v,dock_w,reservation,entry),now,entry['hold_s']):
                if refining:
                    # Reuse this controller in the existing approach buffer.
                    # Only the final pose may emit AMR arrival/arm permission.
                    self.dock_approach_refined=True
                    self.dock_line_aligned=False
                    self.hold=DockHold()
                    self.event('approach_pose_refined_stopped')
                else:
                    if getattr(self,'holonomic',False):
                        self.state='WAIT_WORK_PERMIT'
                        self.event('dock_pose_stopped_waiting_work_permit')
                    else:
                        self.state='DOCKED' if self.backend else 'ARM_HOLD'
                        self.arm_started=now
                        self.arm_reply = dict(done=False,travel_posture=False,load_valid=True)
                        self.hold_anchor=self.pose[:]
                        self.event('amr_arrived_docked')
                        if not self.backend: self.event('mock_arm_started')
                output=(0.0,0.0)
        elif self.state=='WAIT_WORK_PERMIT':
            if not dock_ok(self.pose,target,dock_v,dock_w,reservation,self.cfg.get('dock_entry',self.cfg['dock'])):
                self.fail('stop_lost_waiting_work_permit')
            elif self.runtime_permit('arm_work_permit',now):
                self.state='DOCKED' if self.backend else 'ARM_HOLD';self.arm_started=now
                self.arm_reply=dict(done=False,travel_posture=False,load_valid=True);self.hold_anchor=self.pose[:]
                self.event('amr_arrived_docked')
                if not self.backend:self.event('mock_arm_started')
        elif self.state=='WAIT_TRAVEL_PERMIT':
            if self.runtime_permit('travel_permit',now):
                if self.departure_advance_pending:self.leg+=1
                self.departure_advance_pending=False;self.hold=DockHold();self.send_goal()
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
            if self.holonomic:
                correction = fine_dock_twist(self.pose, exit_target, entry, control)
                if correction is not None:
                    output = correction
            clear = True
            if self.obstacle_guard:
                self.obstacle_wait = self.obstacle_guard.check(pack_twist(output,getattr(self,'holonomic',False)),now)
                clear = not self.obstacle_wait['blocked']
                if not clear: output=(0.,0.)
            if self.hold.update(clear and dock_ok(self.pose,exit_target,dock_v,dock_w,reservation,entry),now,entry['hold_s']):
                self.event('amr_egress_complete')
                self.egress_completed_leg=self.leg
                self.leg+=1
                self.hold=DockHold()
                self.send_goal()
                output=(0.,0.)
        elif self.state=='CANCELING':
            # A cancel response, Action terminal result and measured stop are separate.
            stopped = valid and abs(self.v)<=self.cfg['dock']['linear_mps'] and abs(self.w)<=self.cfg['dock']['angular_rps']
            if self.cancel_hold.update(stopped and self.nav_terminal and not self.nav_pending,
                                       now, self.cfg['dock']['hold_s']):
                self.state='CANCELLED'
                self.cancel_info['measured_stop_sim_s'] = now
                self.event('move_cancelled_stopped')
        elif self.state=='DOCKED':
            if not dock_ok(self.pose,target,dock_v,dock_w,reservation,self.cfg['dock']):
                self.fail('stop_lost_waiting_external_work')
        elif self.state=='ARM_HOLD':
            drift=math.hypot(self.pose[0]-self.hold_anchor[0],self.pose[1]-self.hold_anchor[1])
            self.max_arm_drift=max(self.max_arm_drift,drift)
            if not dock_ok(self.pose,target,dock_v,dock_w,reservation,self.cfg['dock']):
                self.fail('stop_lost_during_mock_arm')
            elif now-self.arm_started>=self.cfg['mock_arm_duration_s']:
                self.arm_reply = dict(done=True,travel_posture=True,load_valid=True)
                self.event('mock_arm_finished')
                self.state='WAIT_DEPARTURE'
                self.departure_time=now+0.5
        elif self.state=='WAIT_DEPARTURE':
            # Explicitly synthetic replies. Completion alone is insufficient.
            if not dock_ok(self.pose,target,dock_v,dock_w,reservation,self.cfg['dock']):
                self.fail('stop_lost_waiting_departure')
            elif departure_ok(self.arm_reply['done'],self.arm_reply['travel_posture'],
                              self.arm_reply['load_valid'],reservation and now>=self.departure_time):
                self.event('mock_fleet_departure_permitted')
                if getattr(self,'holonomic',False) and self.leg+1<len(self.cfg['stations']):
                    self.state='WAIT_TRAVEL_PERMIT';self.departure_advance_pending=True
                else:self.leg+=1
                if self.leg==len(self.cfg['stations']):
                    self.state='COMPLETE'
                    self.event('amr_smoke_complete')
                elif self.state!='WAIT_TRAVEL_PERMIT':
                    self.hold=DockHold()
                    self.send_goal()
        if self.state in ('DOCKED','ARM_HOLD','WAIT_DEPARTURE') and not self.runtime_permit('arm_work_permit',now):
            self.fail('work_permit_lost')
        if self.state not in ('DOCKING','UNDOCKING'): self.obstacle_wait = None
        if self.state in ('FAULT','COMPLETE'): output=(0.0,0.0)
        holo=getattr(self,'holonomic',False)
        if holo and self.state in ('NAVIGATING','DOCKING','UNDOCKING') and not self.runtime_permit('travel_permit',now):output=(0.,0.,0.)
        output=pack_twist(output,holo)
        msg=Twist()
        msg.linear.x,msg.linear.y,msg.angular.z=twist3(output)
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
        row.update(body_forward_mps=self.forward_v,body_lateral_mps=getattr(self,'lateral_v',0.),drive_status=getattr(self,'drive_status',None),nav_feedback=self.nav_feedback, cancel=self.cancel_info.copy(), obstacle_wait=self.obstacle_wait,
            current_target=station, pose_stamp=self.pose_stamp,
            navigation_control=self.navigation_speed_guard.details if self.navigation_speed_guard else None,
            right_preference=dict(self.right_preference.details,active=self.right_preference.active,pending=self.right_preference.pending,nav_goal_purpose=self.nav_goal_purpose) if self.right_preference else None,
            dock_phase=('FINAL' if self.dock_approach_refined else 'APPROACH_REFINEMENT') if self.state=='DOCKING' and self.cfg.get('dock_control',{}).get('refine_approach_pose',False) else None)
        if self.backend:
            row.update(self.backend.state_fields())
            self.backend.tick()
        self.state_pub.publish(String(data=json.dumps(row)))
        self.log.write(json.dumps(row)+'\n')
        if not self.backend and self.state in ('FAULT','COMPLETE') and not self.finished:
            self.finished=True
            result=dict(status=self.state,failure=self.failure,events=self.events,timing=self.timing,
                mock_arm_max_drift_m=self.max_arm_drift,isaac_physics=True,nav2=True,
                localization='ground_truth_not_AMCL',robot=self.cfg['base'],arm='mock',fleet='mock',
                transport_complete_claimed=False)
            (self.out/'result.json').write_text(json.dumps(result,indent=2))


def main():
    p=argparse.ArgumentParser();p.add_argument('--run-dir',type=Path,required=True);p.add_argument('--backend',action='store_true');args=p.parse_args()
    rclpy.init(); node=Executor(args.run_dir, backend=args.backend)
    interrupted=False
    try:
        while rclpy.ok() and not node.finished and time.monotonic()-node.wall_start<node.cfg.get('wall_watchdog_s',230):
            rclpy.spin_once(node,timeout_sec=0.1)
            if node.pose is not None and time.monotonic()-node.pose_wall>1:
                node.fail('wall_watchdog_no_odom')
                node.tick()  # simulation-time timer can stop with /clock
        if rclpy.ok():
            if not node.finished:
                node.fail('wall_watchdog_timeout');node.tick()
            for _ in range(10):
                node.cmd_pub.publish(Twist())
                node.done_pub.publish(Bool(data=True))
                rclpy.spin_once(node,timeout_sec=0.02)
        else:
            interrupted=True
    except (KeyboardInterrupt, ExternalShutdownException):
        interrupted=True
    finally:
        node.log.close();node.destroy_node();rclpy.try_shutdown()
    # Process interruption is not a successful movement result.
    return 130 if interrupted else 0 if node.state=='COMPLETE' else 1

if __name__=='__main__': raise SystemExit(main())
