"""Mecanum asset runtime;simulation device model is explicitly separate from hardware."""
import math,copy
import numpy as np
from scipy.spatial.transform import Rotation
from axis_limiter import JerkLimitedAxis,AxisLimits
from drive_config import DriveModel
from work_modes import Observation
from work_pose import WorkPoseFixture
from isaac_force_adapter import IsaacWorkHoldAdapter

class VectorShaper:
    def __init__(self,settings,dt):
        l=settings['limits'];self.axes=[JerkLimitedAxis(AxisLimits(l['translation_speed_m_s']/math.sqrt(2),l['translation_accel_m_s2']/math.sqrt(2),l['translation_jerk_m_s3']/math.sqrt(2)),dt) for _ in range(2)]+[JerkLimitedAxis(AxisLimits(l['yaw_speed_rad_s'],l['yaw_accel_rad_s2'],l['yaw_jerk_rad_s3']),dt)]
    def step(self,command,fault=False):
        command=np.asarray(command,float)
        if command.shape!=(3,) or not np.all(np.isfinite(command)):
            for a in self.axes:a.reset_command_state()
            raise ValueError('three finite SI twist components required')
        if fault:
            for a in self.axes:a.reset_command_state()
            return np.zeros(3)
        return np.array([a.step(v) for a,v in zip(self.axes,command)])

class SimClampIO:
    """Timed bistable actuator model,not real PLC feedback. No command==feedback shortcut."""
    def __init__(self):self.state=['open']*4;self.pending=None;self.due=None;self.travel=False;self.arm=False;self.power=True;self.now=0;self.blocked_reason=None;self.last_q=None;self.last_dq=None
    def advance(self,now,q,dq):
        q=np.asarray(q,float);dq=np.asarray(dq,float)
        if q.shape!=(4,) or dq.shape!=(4,) or not np.all(np.isfinite(q)) or not np.all(np.isfinite(dq)):raise ValueError('four finite suspension observations required')
        self.now=now;self.last_q=q.tolist();self.last_dq=dq.tolist();self.blocked_reason=None
        if self.power and self.due is not None and now>=self.due:
            if self.pending=='closed' and max(abs(dq))>.005:
                self.blocked_reason='suspension_velocity_above_0.005m_s';return
            self.state=[self.pending]*4;self.due=None
    def set_travel_permit(self,x):self.travel=x
    def set_arm_work_permit(self,x):self.arm=x
    def request_clamps(self,command):
        target='closed' if command=='close' else 'open'
        if self.power and self.due is None and not all(s==target for s in self.state):self.pending=target;self.due=self.now+.5
    def retain_clamps(self):pass
    def snapshot(self):
        return dict(state=list(self.state),pending=self.pending,due_sim_s=self.due,now_sim_s=self.now,
                    blocked_reason=self.blocked_reason,suspension_q_m=self.last_q,suspension_dq_m_s=self.last_dq,
                    feedback_source='timed simulation actuator;not hardware PLC feedback')

class RobotRuntime:
    def __init__(self,robot,stage,path,cfg,contact_view,timeline,initial_empty=True,floor_z_m=0.):
        self.robot=robot;self.stage=stage;self.path=path;self.cfg=cfg;self.contacts=contact_view;self.timeline=timeline;self.dt=cfg['runtime']['physics_dt_s'];self.drive=DriveModel(cfg['base']);self.travel_posture=np.asarray(cfg['arm']['travel_candidate_rad']);self.now=0.;self.mode='travel';self.requested=np.zeros(3);self.last_command=-math.inf;self.payload_supported=initial_empty;self.braked=False;self.brake_positions=None;self.odom=np.zeros(3);self.last=None
        names=list(robot.dof_names);self.names=names;self.wi=np.array([names.index(n) for n in cfg['base']['drive_joint_names']]);self.si=np.array([names.index(n+'_suspension') for n in ('FL','FR','RL','RR')]);self.ai=np.array([names.index(n) for n in cfg['arm']['joint_names']]);self.io=SimClampIO();self.shaper=VectorShaper(cfg['runtime'],self.dt);self.controller=robot.get_articulation_controller()
        self.nominal_base_z_m=float(floor_z_m)+float(cfg['base'].get('ride_height_policy',{}).get('nominal_base_z_above_floor_m',0.))
        if not math.isfinite(self.nominal_base_z_m):raise ValueError('finite floor/base height required')
        self.work_fixture=WorkPoseFixture(cfg.get('work_pose_hold',{}))
        self.work_cycle_active=False
        self.mode_request_rejected=None
        self.arm_step_active=False
        self.work_phase=None
        self.last_arm_step=None
        self.last_action=None
        self.runtime_fault=None
        self.last_command_error="no command"
        self.last_step_time=None
        kp,kd=self.controller.get_gains()
        self.travel_wheel_gains=(np.asarray(kp)[self.wi].copy(),np.asarray(kd)[self.wi].copy())
        self.contact_names=list(contact_view.prim_paths) if contact_view is not None else [];self.force=IsaacWorkHoldAdapter(robot,timeline,stage,path,self,self.io,cfg);self.force.activate(physics_authorised=True)
    def invalidate_command(self,reason='external command invalidated',reset_shaper=True):
        """Discard cached input; never writes chassis pose or clears a runtime fault."""
        self.requested=np.zeros(3);self.last_command=-math.inf;self.last_command_error=str(reason)
        if reset_shaper:self.shaper.step((0.,0.,0.),fault=True)

    def command(self,vx,vy,wz,stamp):
        try:
            v=np.asarray([vx,vy,wz],float);stamp=float(stamp)
            if not np.all(np.isfinite(v)) or not math.isfinite(stamp):raise ValueError('nonfinite input')
        except (TypeError,ValueError,OverflowError):
            self.invalidate_command('invalid command or simulation stamp')
            return False
        self.requested=v;self.last_command=stamp;self.last_command_error=None
        return True
    def set_travel_posture(self,joint_names,positions_rad):
        # Explicit arm-owner agreement; this changes a gate, never moves the arm.
        if self.work_cycle_active or self.work_fixture.active:raise RuntimeError('cannot change travel posture agreement during work hold')
        q=np.asarray(positions_rad,float)
        if list(joint_names)!=self.cfg['arm']['joint_names'] or q.shape!=(6,) or not np.all(np.isfinite(q)):
            raise ValueError('configured six arm joints and finite SI angles required')
        self.travel_posture=q.copy()
        self.io.set_travel_permit(False);self.io.set_arm_work_permit(False)
        self.invalidate_command("travel posture agreement changed")

    def set_work_reference(self,station_id,position_m,orientation_wxyz,source):
        changed=self.work_fixture.set_reference(station_id,position_m,orientation_wxyz,source)
        if changed:
            self.io.set_travel_permit(False);self.io.set_arm_work_permit(False)
            self.invalidate_command('new explicit team work reference')
        return changed

    def enforce_work_pose(self):
        """Ideal simulation constraint; call also after arm writes and after physics."""
        try:return self.work_fixture.enforce(self.robot)
        except Exception as error:
            self.runtime_fault='work fixture failed: '+str(error)
            self.io.set_travel_permit(False);self.io.set_arm_work_permit(False)
            self.invalidate_command(self.runtime_fault)
            raise

    def execute_arm_step(self,phase,callback,now):
        """Guard ONE existing arm/controller update in the current physics frame.
        Runs for any pick/place phase;does not plan or control the arm itself.
        """
        if not isinstance(phase,str) or not phase.strip() or not callable(callback):raise ValueError('phase label and existing arm callback required')
        if self.arm_step_active:raise RuntimeError('nested arm step is not permitted')
        if (self.runtime_fault is not None or self.mode!='work' or not self.io.arm or self.last is None
            or not math.isfinite(float(now)) or abs(float(now)-self.last.get('time_s',-1e10))>1e-6):
            raise RuntimeError('fresh current-frame work permission required before every arm step')
        if not (self.work_fixture.active and self.work_fixture.report(self.robot)['verified']):
            self.io.set_arm_work_permit(False);raise RuntimeError('verified explicit work pose required')
        self.enforce_work_pose();self.work_cycle_active=True;self.arm_step_active=True;self.work_phase=phase
        try:
            value=callback()
            self.last_arm_step=dict(phase=phase,time_s=float(now),before_restore=self.work_fixture.report(self.robot))
            self.enforce_work_pose()
            self.last_arm_step['after_restore']=self.work_fixture.report(self.robot)
            return value
        except Exception as error:
            self.runtime_fault='arm step/hold failure: '+str(error)
            if self.last is not None:
                self.last.update(travel_permit=False,arm_work_permit=False,work_phase=phase,work_cycle_active=True)
                self.last['decision']=dict(state='FAULT',clamp_command='retain',travel_permit=False,arm_work_permit=False,
                                           reason=self.runtime_fault,stop_request=True)
            self.io.set_travel_permit(False);self.io.set_arm_work_permit(False)
            self.invalidate_command(self.runtime_fault)
            try:self.enforce_work_pose()
            except Exception:pass
            raise
        finally:self.arm_step_active=False

    def begin_work_cycle(self,now):
        """Acquire the whole-job hold before planning/vision/first motion."""
        if self.work_cycle_active:return False
        self.execute_arm_step('cycle_begin',lambda:None,now)
        return True

    def complete_work_cycle(self,now):
        """Explicit end of ALL pick/place phases. No timeout or interim idle release."""
        if not self.work_cycle_active:return False
        if self.arm_step_active or self.runtime_fault is not None or self.last is None or not math.isfinite(float(now)) or abs(float(now)-self.last.get('time_s',-1e10))>1e-6:
            raise RuntimeError('fresh completed arm frame required')
        q=np.asarray(self.robot.get_joint_positions())[self.ai];dq=np.asarray(self.robot.get_joint_velocities())[self.ai]
        if not (self.mode=='work' and self.io.arm and self.work_fixture.active and self.work_fixture.report(self.robot)['verified']
                and self.payload_supported and np.max(abs(q-self.travel_posture))<.08 and np.max(abs(dq))<=.01):
            raise RuntimeError('stowed still arm and supported payload required to complete work cycle')
        self.work_cycle_active=False;self.work_phase='cycle_complete'
        return True

    def request_mode(self,mode):
        if mode not in ('travel','work'):raise ValueError('mode must be travel or work')
        if self.arm_step_active and mode!='work':raise RuntimeError('cannot leave work mode inside an arm operation')
        if mode=='travel' and self.work_cycle_active:
            self.mode_request_rejected='work cycle incomplete;retain fixture between all phases'
            self.io.set_travel_permit(False)
            return False
        self.mode_request_rejected=None
        if mode!=self.mode:
            if mode=='work':self.payload_supported=False
            self.invalidate_command('mode changed;fresh command required',reset_shaper=(mode=='travel'))
            self.io.set_travel_permit(False);self.io.set_arm_work_permit(False)
        self.mode=mode
        return True
    def read_observation(self):
        p,q=self.robot.get_world_pose();p=np.asarray(p);q=np.asarray(q);rpy=Rotation.from_quat([q[1],q[2],q[3],q[0]]).as_euler('xyz');v=np.asarray(self.robot.get_linear_velocity());w=np.asarray(self.robot.get_angular_velocity());positions=self.robot.get_joint_positions();velocities=self.robot.get_joint_velocities();supports=[False]*4;self.contact_force_N=[0.]*4
        if self.contacts is not None:
            forces=np.asarray(self.contacts.get_contact_force_matrix(dt=self.dt)).reshape(len(self.contact_names),-1,3).sum(axis=1)
            for i,name in enumerate(('FL','FR','RL','RR')):
                total=sum(float(max(0,f[2])) for n,f in zip(self.contact_names,forces) if '/'+name+'_roller_' in n);self.contact_force_N[i]=total;supports[i]=total>10
        arm_active=np.max(abs(np.asarray(velocities)[self.ai]))>.01;arm_stowed=np.max(abs(np.asarray(positions)[self.ai]-self.travel_posture))<.08
        self.io.advance(self.now,np.asarray(positions)[self.si],np.asarray(velocities)[self.si]);state=self.io.state
        work_error=self.work_fixture.errors(self.robot) if self.work_fixture.active else None
        z_error=float(work_error['position'][2]) if work_error is not None else float(p[2]-self.nominal_base_z_m)
        tilt=work_error['angles'] if work_error is not None else rpy
        self.work_fixture.report(self.robot)  # refresh readback verification without pose writes
        return Observation(work_reference_configured=self.work_fixture.reference is not None,work_pose_hold_active=self.work_fixture.active,
                           work_pose_verified=self.work_fixture.verified,time_s=self.now,stamp_s=self.now,linear_speed_m_s=float(np.linalg.norm(v)),angular_speed_rad_s=float(np.linalg.norm(w)),z_error_m=z_error,roll_rad=float(tilt[0]),pitch_rad=float(tilt[1]),support_contact=tuple(supports),clamp_open=tuple(s=='open' for s in state),clamp_closed=tuple(s=='closed' for s in state),clamp_error=(False,)*4,suspension_slip=(False,)*4,power_ok=self.io.power,vehicle_restraint_confirmed=self.braked,arm_active=bool(arm_active),arm_stowed=bool(arm_stowed),pose_valid=bool(np.all(np.isfinite(p)) and np.all(np.isfinite(q))),engineering_capacity_approved=False,rail_compatibility_approved=False,tool_and_payload_supported=self.payload_supported,simulation_model=True,allow_unvalidated_simulation=True)
    def _brake(self,enabled):
        if enabled==self.braked:return
        kp,kd=self.controller.get_gains();kp=np.array(kp,copy=True);kd=np.array(kd,copy=True);kp[self.wi]=250. if enabled else self.travel_wheel_gains[0];kd[self.wi]=10. if enabled else self.travel_wheel_gains[1];self.controller.set_gains(kps=kp,kds=kd,save_to_usd=False);self.controller.set_max_efforts(np.full(4,self.cfg["runtime"]["drive_torque_cap_Nm"]),joint_indices=self.wi)
        self.brake_positions=np.asarray(self.robot.get_joint_positions())[self.wi].copy() if enabled else None;self.braked=enabled
    def _safe_wheel_action(self):
        from isaacsim.core.utils.types import ArticulationAction
        if self.braked:
            return ArticulationAction(joint_positions=self.brake_positions.copy(),joint_velocities=np.zeros(4),joint_indices=self.wi)
        return ArticulationAction(joint_velocities=np.zeros(4),joint_indices=self.wi)

    def step(self,now,apply_action=True):
        """One physics tick. False defers only the wheel action, not spring forces.
        The outer loop applies last_action once and must stop its loop on exceptions.
        A failed tick leaves zero velocity / existing finite holding as last_action.
        """
        self.last_action=self._safe_wheel_action()
        try:
            if self.runtime_fault is not None:raise RuntimeError('runtime fault latched;stop/reset and recreate: '+self.runtime_fault)
            result=self._step(now)
            if apply_action:self.robot.apply_action(self.last_action)
            self.last=result
            return result
        except Exception as error:
            self.runtime_fault=self.runtime_fault or str(error)
            self.invalidate_command('runtime tick failed')
            self.io.set_travel_permit(False);self.io.set_arm_work_permit(False);self.io.retain_clamps()
            self.last_action=self._safe_wheel_action()
            self.last={'decision':{'state':'FAULT','clamp_command':'retain','travel_permit':False,'arm_work_permit':False,
                                   'reason':self.runtime_fault,'stop_request':True},
                       'command_twist_SI':[0.,0.,0.],'command_valid':False,'travel_permit':False,'arm_work_permit':False,
                       'feedback_source':'runtime exception;last valid clamp state retained'}
            if apply_action and self.timeline is not None and self.timeline.is_playing() and getattr(self.robot,'handles_initialized',False):
                try:self.robot.apply_action(self.last_action)
                except Exception as stop_error:self.last['wheel_stop_error']=str(stop_error)
            raise

    def _step(self,now):
        from isaacsim.core.utils.types import ArticulationAction
        now=float(now)
        if not math.isfinite(now) or (self.last_step_time is not None and now<=self.last_step_time):
            raise ValueError('step must run once per increasing physics time; recreate runtime after reset')
        self.last_step_time=now
        self.now=now
        valid=0<=now-self.last_command<=self.cfg['runtime']['cmd_timeout_s']
        desired=self.requested.copy() if valid and self.mode=='travel' else np.zeros(3)
        if not valid:
            # Stale/future/nonfinite input cannot later become a fresh cached command.
            reason=self.last_command_error or 'command timeout or future stamp'
            self.invalidate_command(reason,reset_shaper=(self.mode=='travel'))
        if self.mode=='work' and self.work_fixture.enabled:
            q=np.asarray(self.robot.get_joint_positions());dq=np.asarray(self.robot.get_joint_velocities())
            self.work_fixture.align_when_stopped(self.robot,
                self.cfg['work_hold_candidate']['pose_gate_initial_proposals']['body_linear_speed_m_s'],
                self.cfg['work_hold_candidate']['pose_gate_initial_proposals']['body_angular_speed_rad_s'],
                bool(np.max(abs(q[self.ai]-self.travel_posture))<.08),bool(np.max(abs(dq[self.ai]))>.01))
        elif self.work_fixture.active:self.enforce_work_pose()
        measured_speed=np.linalg.norm(self.robot.get_linear_velocity())+np.linalg.norm(self.robot.get_angular_velocity())
        needs_height_lock=self.cfg['base'].get('ride_height_policy',{}).get('travel_suspension_clamps_closed_required',False) and (not all(s=='closed' for s in self.io.state) or not self.io.travel)
        if (self.mode=='work' or needs_height_lock) and measured_speed<.005:self._brake(True)
        result=self.force.tick(self.mode)
        # Held-travel keeps suspension clamps closed; release only the wheel brake
        # after the configured mode's independent travel permission is confirmed.
        if self.mode=='travel' and self.io.travel:
            if self.work_fixture.active:self.work_fixture.release()
            self._brake(False)
        fault=result['decision']['state']=='FAULT'
        v=self.shaper.step(desired,fault=fault or (not valid and self.mode=='travel'))
        if not self.io.travel and self.mode=='travel':v=self.shaper.step((0.,0.,0.),fault=True)
        if self.braked:self.last_action=self._safe_wheel_action()
        else:
            rates=self.drive.wheel_rates(v);cap=self.cfg['runtime']['wheel_max_rad_s']
            if max(abs(rates))>cap+1e-6:raise RuntimeError('configured command envelope exceeded wheel speed cap')
            self.last_action=ArticulationAction(joint_velocities=rates,joint_indices=self.wi)
        tw=self.drive.body_twist(np.asarray(self.robot.get_joint_velocities())[self.wi])
        yaw=self.odom[2]+tw[2]*self.dt/2
        self.odom+=np.array([math.cos(yaw)*tw[0]-math.sin(yaw)*tw[1],math.sin(yaw)*tw[0]+math.cos(yaw)*tw[1],tw[2]])*self.dt
        result.update({'time_s':now,'command_twist_SI':v.tolist(),'command_valid':bool(valid),'command_invalid_reason':self.last_command_error,
                       'wheel_twist_estimate_SI':tw.tolist(),'odom_wheel_estimate':self.odom.tolist(),
                       'ground_contact_force_N':self.contact_force_N,
                       'feedback_source':'independent timed simulated actuator +PhysX joint/contact/root state,NOT real hardware',
                       'brake_model':'finite motor position holding;configured torque cap,not world anchor',
                       'travel_permit':self.io.travel,'arm_work_permit':self.io.arm,
                       'work_pose_hold':self.work_fixture.report(self.robot),'clamp_feedback':self.io.snapshot(),
                       'work_phase':self.work_phase,'last_arm_step':self.last_arm_step,
                       'work_cycle_active':self.work_cycle_active,'mode_request_rejected':self.mode_request_rejected,
                       'physical_stability_validation_eligible':not self.work_fixture.active})
        return result
