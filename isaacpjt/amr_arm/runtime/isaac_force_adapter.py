"""Inactive-by-default adapter for a future authorised Isaac5.1 physics runner.
No SimulationApp,timeline play,world reset/step,callback registration,ROS or PLC calls.
Uses the SingleArticulation effort API; previous basic PhysX smoke is not stability validation.
On activation only four suspension drives switch to explicit force control in memory.
K/C spring and finite clamp contributions are each evaluated once;not double-driven.
"""
from dataclasses import asdict,replace
import math
import numpy as np
from work_modes import WorkMode,FiniteClampForce

class IsaacWorkHoldAdapter:
    ORDER=('FL','FR','RL','RR')
    def __init__(self,articulation,timeline,stage,robot_path,feedback_provider,outputs,cfg):
        self.robot=articulation;self.timeline=timeline;self.stage=stage;self.root=robot_path
        self.feedback_provider=feedback_provider;self.outputs=outputs;self.cfg=cfg
        settings=cfg['work_hold_candidate'];pose=settings['pose_gate_initial_proposals']
        self.mode=WorkMode(work_support_model=cfg.get('work_pose_hold',{}).get('work_support_model','physical_clamps'),require_work_pose=cfg.get('work_pose_hold',{}).get('enabled',False),hold_travel=cfg.get('base',{}).get('ride_height_policy',{}).get('travel_suspension_clamps_closed_required',False),
                           settle_s=pose['settle_s'],linear_speed_limit=pose['body_linear_speed_m_s'],
                           angular_speed_limit=pose['body_angular_speed_rad_s'],z_limit=pose['z_error_m'],roll_pitch_limit=pose['roll_pitch_rad'])
        force=settings['finite_force_model_sensitivity']
        self.clamp=FiniteClampForce(k=force['stiffness_N_m'],c=force['damping_Ns_m'],cap=force['max_force_N'])
        if self.clamp.cap>min(float(m['holding_force_reference_N']) for m in settings['modules']):
            raise ValueError('simulation clamp cap exceeds declared product reference')
        self.active=False;self.gains_changed=False
        self.i=None;self.saved=None;self.physics_calls=0
    def activate(self,*,physics_authorised=False):
        if not physics_authorised:raise RuntimeError('Physics is paused/not authorised;adapter remains inactive')
        if not self.timeline.is_playing():raise RuntimeError('Valid running physics handles are required;do not initialise while paused')
        if not self.robot.handles_initialized:raise RuntimeError('Physics handles missing;no gain/effort mutation allowed')
        if self.active:raise RuntimeError('adapter already active')
        names=list(self.robot.dof_names);self.i=np.array([names.index(x+'_suspension') for x in self.ORDER],int)
        from pxr import UsdPhysics
        spring=[]
        for name in self.ORDER:
            p=self.stage.GetPrimAtPath(self.root+'/joints/'+name+'_suspension');d=UsdPhysics.DriveAPI.Get(p,'linear')
            if d.GetTypeAttr().Get()!='force':raise RuntimeError('authored spring drive must already be force mode')
            spring.append((d.GetStiffnessAttr().Get(),d.GetDampingAttr().Get(),d.GetTargetPositionAttr().Get(),d.GetMaxForceAttr().Get()))
        self.spring=np.array(spring,float)
        if not np.all(np.isfinite(self.spring)) or np.any(self.spring[:,[0,1,3]]<0):raise ValueError('invalid spring settings')
        self.control=self.robot.get_articulation_controller();kp,kd=self.control.get_gains();maxf=self.control.get_max_efforts()
        if kp is None or kd is None or maxf is None:raise RuntimeError('articulation not initialised')
        self.saved=(np.array(kp,copy=True),np.array(kd,copy=True),np.array(maxf,copy=True));k0=np.array(kp,copy=True);d0=np.array(kd,copy=True);k0[self.i]=0;d0[self.i]=0
        # API save_to_usd=False and running handles:runtime values only. Other joint gains unchanged.
        self.control.set_gains(kps=k0,kds=d0,save_to_usd=False);self.gains_changed=True
        # Do not reauthor drive:type at runtime:the SDK method writes USD and can reset live gains.
        self.control.set_max_efforts(self.spring[:,3]+self.clamp.cap,joint_indices=self.i)
        readk,readd=self.control.get_gains()
        if not np.allclose(np.asarray(readk)[self.i],0) or not np.allclose(np.asarray(readd)[self.i],0):raise RuntimeError('could not disable implicit suspension drives;actual gains='+str(np.asarray(readk)[self.i].tolist())+','+str(np.asarray(readd)[self.i].tolist()))
        self.active=True
    def _gate(self,decision):
        # External adapters must supply actual actuators/feedback;never make USD metadata into feedback.
        self.outputs.set_travel_permit(bool(decision.travel_permit))
        self.outputs.set_arm_work_permit(bool(decision.arm_work_permit))
        if decision.clamp_command in ('open','close'):self.outputs.request_clamps(decision.clamp_command)
        elif decision.clamp_command=='retain':self.outputs.retain_clamps()
    def tick(self,request_mode):
        try:return self._tick(request_mode)
        except Exception:
            self.mode._fault('runtime/provider/actuator failure')
            self.outputs.set_travel_permit(False);self.outputs.set_arm_work_permit(False);self.outputs.retain_clamps()
            raise
    def _tick(self,request_mode):
        if not self.active:raise RuntimeError('adapter inactive')
        if not self.timeline.is_playing() or not self.robot.handles_initialized:raise RuntimeError('physics stopped/paused or handles invalid;do not apply forces or change USD')
        q=np.asarray(self.robot.get_joint_positions(joint_indices=self.i),float);dq=np.asarray(self.robot.get_joint_velocities(joint_indices=self.i),float)
        if q.shape!=(4,) or dq.shape!=(4,) or not np.all(np.isfinite(q)) or not np.all(np.isfinite(dq)):
            self.outputs.set_travel_permit(False);self.outputs.set_arm_work_permit(False);self.outputs.retain_clamps();raise RuntimeError('invalid physics measurements;external runner must stop safely')
        o=self.feedback_provider.read_observation()
        # Product open/closed/error signals must originate at provider,not last command.
        observed=[None if not o.power_ok or a==b or e else bool(b) for a,b,e in zip(o.clamp_open,o.clamp_closed,o.clamp_error)]
        cl=self.clamp.compute(q.tolist(),dq.tolist(),observed,o.power_ok)
        o=replace(o,engineering_capacity_approved=bool(o.engineering_capacity_approved and self.cfg['work_hold_candidate']['capacity_engineering_approved']),rail_compatibility_approved=bool(o.rail_compatibility_approved and self.cfg['work_hold_candidate']['profile_rail_compatibility_approved']),suspension_slip=tuple(a or b for a,b in zip(o.suspension_slip,cl['holding_force_cap_exceeded'])))
        decision=self.mode.step(request_mode,o)
        ks,cs,rest,caps=self.spring.T;spring=np.clip(ks*(rest-q)-cs*dq,-caps,caps);effort=spring+np.array(cl['joint_effort_N'])
        if not np.all(np.isfinite(effort)):raise RuntimeError('nonfinite combined force')
        self.robot.set_joint_efforts(effort,joint_indices=self.i);self.physics_calls+=1;self._gate(decision)
        return {'decision':asdict(decision),'work_support_model':self.mode.work_support_model,
                'physical_clamp_closed_required':self.mode.work_support_model=='physical_clamps','suspension_q_m':q.tolist(),'spring_N':spring.tolist(),'clamp_N':cl['joint_effort_N'],'combined_joint_force_N':effort.tolist(),'scope':'authoring candidate;not physical stability evidence'}
    def deactivate(self):
        self.outputs.set_travel_permit(False);self.outputs.set_arm_work_permit(False);self.outputs.retain_clamps()
        if self.timeline.is_playing() and any(self.clamp.closed):raise RuntimeError('mechanical closure still observed;do not remove holding model before confirmed release')
        if self.saved is not None and self.timeline.is_playing() and self.robot.handles_initialized:
            # Restore spring drive after clearing extra forces;do not touch arm/gripper/roller drives.
            self.robot.set_joint_efforts(np.zeros(4),joint_indices=self.i)
            kp,kd,mf=self.saved;self.control.set_gains(kps=kp,kds=kd,save_to_usd=False);self.control.set_max_efforts(mf[self.i],joint_indices=self.i)
        # After a timeline stop/reset,discard this adapter and recreate against newly initialised handles.
        self.active=False
