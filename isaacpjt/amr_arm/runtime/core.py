"""Mecanum asset runtime;simulation device model is explicitly separate from hardware."""
import math,copy
import numpy as np
from scipy.spatial.transform import Rotation
from axis_limiter import JerkLimitedAxis,AxisLimits
from mecanum_contract import wheel_rates,body_twist
from work_modes import Observation
from isaac_force_adapter import IsaacWorkHoldAdapter

class VectorShaper:
    def __init__(self,settings,dt):
        l=settings['limits'];self.axes=[JerkLimitedAxis(AxisLimits(l['translation_speed_m_s']/math.sqrt(2),l['translation_accel_m_s2']/math.sqrt(2),l['translation_jerk_m_s3']/math.sqrt(2)),dt) for _ in range(2)]+[JerkLimitedAxis(AxisLimits(l['yaw_speed_rad_s'],l['yaw_accel_rad_s2'],l['yaw_jerk_rad_s3']),dt)]
    def step(self,command,fault=False):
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
    def __init__(self,robot,stage,path,cfg,contact_view,timeline,initial_empty=True):
        self.robot=robot;self.stage=stage;self.path=path;self.cfg=cfg;self.contacts=contact_view;self.timeline=timeline;self.dt=cfg['runtime']['physics_dt_s'];self.now=0.;self.mode='travel';self.requested=np.zeros(3);self.last_command=-math.inf;self.payload_supported=initial_empty;self.braked=False;self.brake_positions=None;self.odom=np.zeros(3);self.last=None
        names=list(robot.dof_names);self.names=names;self.wi=np.array([names.index(n) for n in cfg['base']['drive_joint_names']]);self.si=np.array([names.index(n+'_suspension') for n in ('FL','FR','RL','RR')]);self.ai=np.array([names.index(n) for n in cfg['arm']['joint_names']]);self.io=SimClampIO();self.shaper=VectorShaper(cfg['runtime'],self.dt);self.controller=robot.get_articulation_controller()
        self.contact_names=list(contact_view.prim_paths) if contact_view is not None else [];self.force=IsaacWorkHoldAdapter(robot,timeline,stage,path,self,self.io,cfg);self.force.activate(physics_authorised=True)
    def command(self,vx,vy,wz,stamp):
        v=np.asarray([vx,vy,wz],float)
        if not np.all(np.isfinite(v)):self.last_command=-math.inf;return
        self.requested=v;self.last_command=stamp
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
        arm_active=np.max(abs(np.asarray(velocities)[self.ai]))>.01;arm_stowed=np.max(abs(np.asarray(positions)[self.ai]-np.asarray(self.cfg['arm']['travel_candidate_rad'])))<.08
        self.io.advance(self.now,np.asarray(positions)[self.si],np.asarray(velocities)[self.si]);state=self.io.state
        return Observation(time_s=self.now,stamp_s=self.now,linear_speed_m_s=float(np.linalg.norm(v)),angular_speed_rad_s=float(np.linalg.norm(w)),z_error_m=float(p[2]),roll_rad=float(rpy[0]),pitch_rad=float(rpy[1]),support_contact=tuple(supports),clamp_open=tuple(s=='open' for s in state),clamp_closed=tuple(s=='closed' for s in state),clamp_error=(False,)*4,suspension_slip=(False,)*4,power_ok=self.io.power,vehicle_restraint_confirmed=self.braked,arm_active=bool(arm_active),arm_stowed=bool(arm_stowed),pose_valid=bool(np.all(np.isfinite(p)) and np.all(np.isfinite(q))),engineering_capacity_approved=False,rail_compatibility_approved=False,tool_and_payload_supported=self.payload_supported,simulation_model=True,allow_unvalidated_simulation=True)
    def _brake(self,enabled):
        if enabled==self.braked:return
        kp,kd=self.controller.get_gains();kp=np.array(kp,copy=True);kd=np.array(kd,copy=True);kp[self.wi]=250. if enabled else 0.;kd[self.wi]=10.;self.controller.set_gains(kps=kp,kds=kd,save_to_usd=False);self.controller.set_max_efforts(np.full(4,22.9),joint_indices=self.wi)
        self.brake_positions=np.asarray(self.robot.get_joint_positions())[self.wi].copy() if enabled else None;self.braked=enabled
    def step(self,now):
        from isaacsim.core.utils.types import ArticulationAction
        self.now=now;valid=0<=now-self.last_command<=self.cfg['runtime']['cmd_timeout_s'];desired=self.requested if valid and self.mode=='travel' else np.zeros(3)
        measured_speed=np.linalg.norm(self.robot.get_linear_velocity())+np.linalg.norm(self.robot.get_angular_velocity());self._brake(self.mode=='work' and measured_speed<.005)
        result=self.force.tick(self.mode);fault=result['decision']['state']=='FAULT';v=self.shaper.step(desired,fault=fault)
        if not self.io.travel and self.mode=='travel':v=np.zeros(3)
        if self.braked:self.robot.apply_action(ArticulationAction(joint_positions=self.brake_positions,joint_velocities=np.zeros(4),joint_indices=self.wi))
        else:
            rates=wheel_rates(*v);cap=self.cfg['runtime']['wheel_max_rad_s'];peak=max(abs(rates));assert peak<=cap+1e-6,'configured conservative command envelope exceeded wheel speed cap';self.robot.apply_action(ArticulationAction(joint_velocities=rates,joint_indices=self.wi))
        tw=body_twist(np.asarray(self.robot.get_joint_velocities())[self.wi]);yaw=self.odom[2]+tw[2]*self.dt/2;self.odom+=np.array([math.cos(yaw)*tw[0]-math.sin(yaw)*tw[1],math.sin(yaw)*tw[0]+math.cos(yaw)*tw[1],tw[2]])*self.dt
        result.update({'time_s':now,'command_twist_SI':v.tolist(),'wheel_twist_estimate_SI':tw.tolist(),'odom_wheel_estimate':self.odom.tolist(),'ground_contact_force_N':self.contact_force_N,'feedback_source':'independent timed simulated actuator +PhysX joint/contact/root state,NOT real hardware','brake_model':'finite motor position holding,22.9Nm cap;not world anchor','travel_permit':self.io.travel,'arm_work_permit':self.io.arm})
        self.last=result;return result
