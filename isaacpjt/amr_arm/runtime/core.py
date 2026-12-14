"""Mecanum asset runtime;simulation device model is explicitly separate from hardware."""
import math,copy
import numpy as np
from scipy.spatial.transform import Rotation
from axis_limiter import JerkLimitedAxis,AxisLimits
from drive_config import DriveModel
from work_modes import Observation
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
    def __init__(self):self.state=['open']*4;self.pending=None;self.due=None;self.travel=False;self.arm=False;self.power=True;self.now=0
    def advance(self,now,q,dq):
        self.now=now
        if self.power and self.due is not None and now>=self.due:
            if self.pending=='closed' and max(abs(np.asarray(dq)))>.005:return
            self.state=[self.pending]*4;self.due=None
    def set_travel_permit(self,x):self.travel=x
    def set_arm_work_permit(self,x):self.arm=x
    def request_clamps(self,command):
        target='closed' if command=='close' else 'open'
        if self.power and self.due is None and not all(s==target for s in self.state):self.pending=target;self.due=self.now+.5
    def retain_clamps(self):pass

class RobotRuntime:
    def __init__(self,robot,stage,path,cfg,contact_view,timeline,initial_empty=True,floor_z_m=0.):
        self.robot=robot;self.stage=stage;self.path=path;self.cfg=cfg;self.contacts=contact_view;self.timeline=timeline;self.dt=cfg['runtime']['physics_dt_s'];self.drive=DriveModel(cfg['base']);self.travel_posture=np.asarray(cfg['arm']['travel_candidate_rad']);self.now=0.;self.mode='travel';self.requested=np.zeros(3);self.last_command=-math.inf;self.payload_supported=initial_empty;self.braked=False;self.brake_positions=None;self.odom=np.zeros(3);self.last=None
        names=list(robot.dof_names);self.names=names;self.wi=np.array([names.index(n) for n in cfg['base']['drive_joint_names']]);self.si=np.array([names.index(n+'_suspension') for n in ('FL','FR','RL','RR')]);self.ai=np.array([names.index(n) for n in cfg['arm']['joint_names']]);self.io=SimClampIO();self.shaper=VectorShaper(cfg['runtime'],self.dt);self.controller=robot.get_articulation_controller()
        self.nominal_base_z_m=float(floor_z_m)+float(cfg['base'].get('ride_height_policy',{}).get('nominal_base_z_above_floor_m',0.))
        if not math.isfinite(self.nominal_base_z_m):raise ValueError('finite floor/base height required')
        self.last_action=None
        self.last_step_time=None
        kp,kd=self.controller.get_gains()
        self.travel_wheel_gains=(np.asarray(kp)[self.wi].copy(),np.asarray(kd)[self.wi].copy())
        self.contact_names=list(contact_view.prim_paths) if contact_view is not None else [];self.force=IsaacWorkHoldAdapter(robot,timeline,stage,path,self,self.io,cfg);self.force.activate(physics_authorised=True)
    def command(self,vx,vy,wz,stamp):
        v=np.asarray([vx,vy,wz],float)
        if not np.all(np.isfinite(v)):self.last_command=-math.inf;return
        self.requested=v;self.last_command=stamp
    def set_travel_posture(self,joint_names,positions_rad):
        # Explicit arm-owner agreement; this changes a gate, never moves the arm.
        q=np.asarray(positions_rad,float)
        if list(joint_names)!=self.cfg['arm']['joint_names'] or q.shape!=(6,) or not np.all(np.isfinite(q)):
            raise ValueError('configured six arm joints and finite SI angles required')
        self.travel_posture=q.copy()

    def request_mode(self,mode):
        if mode not in ('travel','work'):raise ValueError('mode must be travel or work')
        if mode=='work' and self.mode!='work':self.payload_supported=False
        self.mode=mode
    def read_observation(self):
        p,q=self.robot.get_world_pose();p=np.asarray(p);q=np.asarray(q);rpy=Rotation.from_quat([q[1],q[2],q[3],q[0]]).as_euler('xyz');v=np.asarray(self.robot.get_linear_velocity());w=np.asarray(self.robot.get_angular_velocity());positions=self.robot.get_joint_positions();velocities=self.robot.get_joint_velocities();supports=[False]*4;self.contact_force_N=[0.]*4
        if self.contacts is not None:
            forces=np.asarray(self.contacts.get_contact_force_matrix(dt=self.dt)).reshape(len(self.contact_names),-1,3).sum(axis=1)
            for i,name in enumerate(('FL','FR','RL','RR')):
                total=sum(float(max(0,f[2])) for n,f in zip(self.contact_names,forces) if '/'+name+'_roller_' in n);self.contact_force_N[i]=total;supports[i]=total>10
        arm_active=np.max(abs(np.asarray(velocities)[self.ai]))>.01;arm_stowed=np.max(abs(np.asarray(positions)[self.ai]-self.travel_posture))<.08
        self.io.advance(self.now,np.asarray(positions)[self.si],np.asarray(velocities)[self.si]);state=self.io.state
        return Observation(time_s=self.now,stamp_s=self.now,linear_speed_m_s=float(np.linalg.norm(v)),angular_speed_rad_s=float(np.linalg.norm(w)),z_error_m=float(p[2]-self.nominal_base_z_m),roll_rad=float(rpy[0]),pitch_rad=float(rpy[1]),support_contact=tuple(supports),clamp_open=tuple(s=='open' for s in state),clamp_closed=tuple(s=='closed' for s in state),clamp_error=(False,)*4,suspension_slip=(False,)*4,power_ok=self.io.power,vehicle_restraint_confirmed=self.braked,arm_active=bool(arm_active),arm_stowed=bool(arm_stowed),pose_valid=bool(np.all(np.isfinite(p)) and np.all(np.isfinite(q))),engineering_capacity_approved=False,rail_compatibility_approved=False,tool_and_payload_supported=self.payload_supported,simulation_model=True,allow_unvalidated_simulation=True)
    def _brake(self,enabled):
        if enabled==self.braked:return
        kp,kd=self.controller.get_gains();kp=np.array(kp,copy=True);kd=np.array(kd,copy=True);kp[self.wi]=250. if enabled else self.travel_wheel_gains[0];kd[self.wi]=10. if enabled else self.travel_wheel_gains[1];self.controller.set_gains(kps=kp,kds=kd,save_to_usd=False);self.controller.set_max_efforts(np.full(4,self.cfg["runtime"]["drive_torque_cap_Nm"]),joint_indices=self.wi)
        self.brake_positions=np.asarray(self.robot.get_joint_positions())[self.wi].copy() if enabled else None;self.braked=enabled
    def step(self,now,apply_action=True):
        """One physics tick. apply_action=False defers only the wheel action.
        Suspension forces and finite-brake gain changes still occur here.
        The outer loop must apply last_action exactly once; never run two runtimes.
        """
        from isaacsim.core.utils.types import ArticulationAction
        now=float(now)
        if not math.isfinite(now) or (self.last_step_time is not None and now<=self.last_step_time):
            self.io.set_travel_permit(False);self.io.set_arm_work_permit(False)
            raise ValueError('step must run once per increasing physics time; recreate runtime after reset')
        self.last_step_time=now
        self.now=now;valid=0<=now-self.last_command<=self.cfg['runtime']['cmd_timeout_s'];desired=self.requested if valid and self.mode=='travel' else np.zeros(3)
        measured_speed=np.linalg.norm(self.robot.get_linear_velocity())+np.linalg.norm(self.robot.get_angular_velocity())
        needs_height_lock=self.cfg['base'].get('ride_height_policy',{}).get('travel_suspension_clamps_closed_required',False) and (not all(s=='closed' for s in self.io.state) or not self.io.travel)
        if (self.mode=='work' or needs_height_lock) and measured_speed<.005:self._brake(True)
        result=self.force.tick(self.mode)
        # Retain finite wheel restraint through disturbance/fault/unlocking;
        # release only after four-open feedback and travel permission.
        if self.mode=='travel' and self.io.travel:self._brake(False)
        fault=result['decision']['state']=='FAULT';v=self.shaper.step(desired,fault=fault)
        if not self.io.travel and self.mode=='travel':v=self.shaper.step((0.,0.,0.),fault=True)
        if self.braked:self.last_action=ArticulationAction(joint_positions=self.brake_positions,joint_velocities=np.zeros(4),joint_indices=self.wi)
        else:
            rates=self.drive.wheel_rates(v);cap=self.cfg['runtime']['wheel_max_rad_s'];peak=max(abs(rates));assert peak<=cap+1e-6,'configured conservative command envelope exceeded wheel speed cap';self.last_action=ArticulationAction(joint_velocities=rates,joint_indices=self.wi)
        if apply_action:self.robot.apply_action(self.last_action)
        tw=self.drive.body_twist(np.asarray(self.robot.get_joint_velocities())[self.wi]);yaw=self.odom[2]+tw[2]*self.dt/2;self.odom+=np.array([math.cos(yaw)*tw[0]-math.sin(yaw)*tw[1],math.sin(yaw)*tw[0]+math.cos(yaw)*tw[1],tw[2]])*self.dt
        result.update({'time_s':now,'command_twist_SI':v.tolist(),'wheel_twist_estimate_SI':tw.tolist(),'odom_wheel_estimate':self.odom.tolist(),'ground_contact_force_N':self.contact_force_N,'feedback_source':'independent timed simulated actuator +PhysX joint/contact/root state,NOT real hardware','brake_model':'finite motor position holding,22.9Nm cap;not world anchor','travel_permit':self.io.travel,'arm_work_permit':self.io.arm})
        self.last=result;return result
