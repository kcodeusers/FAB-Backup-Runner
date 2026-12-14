"""Pure work/travel decision logic,not a safety-rated controller or ROS runtime.
Feedback must be measured externally;commanded closure is never substituted.
Initial tolerances are design proposals,not a process acceptance certificate.
"""
from dataclasses import dataclass,field
import math

@dataclass
class Observation:
    time_s:float
    stamp_s:float
    linear_speed_m_s:float
    angular_speed_rad_s:float
    z_error_m:float
    roll_rad:float
    pitch_rad:float
    support_contact:tuple
    clamp_open:tuple
    clamp_closed:tuple
    clamp_error:tuple
    suspension_slip:tuple
    power_ok:bool
    vehicle_restraint_confirmed:bool
    arm_active:bool
    arm_stowed:bool
    pose_valid:bool
    engineering_capacity_approved:bool=False
    rail_compatibility_approved:bool=False
    tool_and_payload_supported:bool=False
    work_reference_configured:bool=False
    work_pose_hold_active:bool=False
    work_pose_verified:bool=False
    simulation_model:bool=False
    allow_unvalidated_simulation:bool=False

@dataclass
class Decision:
    state:str
    clamp_command:str
    travel_permit:bool
    arm_work_permit:bool
    reason:str
    stop_request:bool=True

class WorkMode:
    def __init__(self,settle_s=.5,timeout_s=1.5,max_age_s=.2,hold_travel=False,linear_speed_limit=.005,angular_speed_limit=.005,z_limit=.0005,roll_pitch_limit=math.radians(.05),require_work_pose=False,work_support_model="physical_clamps"):
        values=(settle_s,timeout_s,max_age_s,linear_speed_limit,angular_speed_limit,z_limit,roll_pitch_limit)
        if not all(math.isfinite(v) and v>0 for v in values):raise ValueError('finite positive work-mode limits required')
        self.linear_speed_limit=linear_speed_limit;self.angular_speed_limit=angular_speed_limit
        self.z_limit=z_limit;self.roll_pitch_limit=roll_pitch_limit
        if work_support_model not in ('physical_clamps','ideal_station_fixture'):raise ValueError('unknown work support model')
        if work_support_model=='ideal_station_fixture' and (not require_work_pose or hold_travel):raise ValueError('ideal work fixture requires explicit reference and passive travel')
        self.work_support_model=work_support_model
        self.require_work_pose=bool(require_work_pose)
        self.hold_travel=bool(hold_travel)
        self.state='UNCONFIRMED';self.since=None;self.lock_since=None;self.settle_s=settle_s;self.timeout_s=timeout_s;self.max_age_s=max_age_s;self.last_time=None
    def _fault(self,why):
        self.state='FAULT';return Decision(self.state,'retain',False,False,why)
    def step(self,request:str,o:Observation):
        if request not in ('travel','work'):return self._fault('unsupported mode request')
        held_travel=self.hold_travel and request=='travel'
        decision=self._step('held_travel' if held_travel else request,o)
        if held_travel and decision.arm_work_permit:
            self.state='TRAVEL_HOLD'
            return Decision(self.state,'close',True,False,'four clamps remain closed at accepted nominal pose;finite height hold',False)
        return decision

    def _step(self,request:str,o:Observation):
        if self.state=='FAULT':return Decision('FAULT','retain',False,False,'manual recovery required;never auto-unlock')
        vals=[o.time_s,o.stamp_s,o.linear_speed_m_s,o.angular_speed_rad_s,o.z_error_m,o.roll_rad,o.pitch_rad]
        if not all(math.isfinite(v) for v in vals):return self._fault('invalid observation')
        if not (0<=o.time_s-o.stamp_s<=self.max_age_s):return self._fault('stale or future feedback')
        if self.last_time is not None and o.time_s<self.last_time:return self._fault('time moved backwards')
        self.last_time=o.time_s
        if not o.power_ok:return self._fault('power loss;clamp bistable state cannot be inferred from unpowered status pins')
        arrays=[o.clamp_open,o.clamp_closed,o.clamp_error,o.support_contact,o.suspension_slip]
        if any(len(x)!=4 for x in arrays):return self._fault('four corner observations required')
        if any(o.clamp_error) or any(a and b for a,b in zip(o.clamp_open,o.clamp_closed)):return self._fault('clamp status error or contradictory signals')
        if any(o.suspension_slip):return self._fault('suspension motion/slip or holding-capacity alarm')
        if request not in ['travel','work','held_travel']:return self._fault('unsupported mode request')
        still=abs(o.linear_speed_m_s)<=self.linear_speed_limit and abs(o.angular_speed_rad_s)<=self.angular_speed_limit
        pose=o.pose_valid and abs(o.z_error_m)<=self.z_limit and max(abs(o.roll_rad),abs(o.pitch_rad))<=self.roll_pitch_limit
        contacts=all(o.support_contact)
        certified=(o.engineering_capacity_approved and o.rail_compatibility_approved) or (o.simulation_model and o.allow_unvalidated_simulation)
        closed=all(o.clamp_closed);opened=all(o.clamp_open)
        if request=='held_travel':
            if o.arm_active or not o.arm_stowed or not o.tool_and_payload_supported:
                self.state='WAIT_ARM_SAFE';return Decision(self.state,'retain',False,False,'arm stowed and payload supported required;retain height clamps')
            if self.state=='TRAVEL_HOLD':
                if not (closed and contacts and pose and certified):return self._fault('travel height hold posture/contact/closure/capacity lost')
                return Decision('TRAVEL_HOLD','close',True,False,'travel with finite height clamps retained',False)
            # Acquire through the existing stopped/pose/settle/feedback work gate.
            # The public wrapper converts readiness to travel, never arm permission.
            request='work'
        if request=='travel':
            self.since=None
            if o.arm_active or not o.arm_stowed or not o.tool_and_payload_supported:
                self.state='WAIT_ARM_SAFE';return Decision(self.state,'retain',False,False,'arm stowed and payload supported required before release')
            if self.state=='TRAVEL' and opened:return Decision('TRAVEL','open',True,False,'travel permitted',False)
            if not still:return Decision('STOPPING','retain',False,False,'stop before any clamp release')
            if opened:
                self.state='TRAVEL';self.lock_since=None;return Decision(self.state,'open',True,False,'all four open confirmed',False)
            if self.state!='UNLOCKING':self.state='UNLOCKING';self.lock_since=o.time_s
            if o.time_s-self.lock_since>self.timeout_s:return self._fault('unlock confirmation timeout')
            return Decision('UNLOCKING','open',False,False,'waiting for real open feedback')
        # Explicit coordinate-only mode has its own verified fixture admission.
        # Physical contacts/clamp closure stay visible as diagnostics,NOT forged.
        if self.work_support_model=='ideal_station_fixture':
            entered=self.state in ('READY_WORK_FIXTURE','WORKING_FIXTURE')
            valid=(o.simulation_model and o.allow_unvalidated_simulation and still and pose
                   and o.work_reference_configured and o.work_pose_hold_active and o.work_pose_verified)
            if not valid:
                if entered:return self._fault('verified simulation work fixture lost')
                self.since=None
                self.state='WAIT_WORK_REFERENCE' if not o.work_reference_configured else 'WAIT_WORK_ALIGNMENT'
                return Decision(self.state,'retain',False,False,'explicit verified simulation fixture required;not physical clamp permission')
            if self.since is None:self.since=o.time_s
            if o.time_s-self.since<self.settle_s:
                self.state='WAIT_FIXTURE_SETTLE';return Decision(self.state,'retain',False,False,'verified fixture settling;physical clamps not asserted closed')
            self.state='WORKING_FIXTURE' if o.arm_active else 'READY_WORK_FIXTURE'
            return Decision(self.state,'retain',False,True,'ideal simulation station fixture confirmed;NOT physical support approval')
        # Physical model mode retains the original contact/clamp feedback gate.
        if not still:
            if o.arm_active or self.state in ['READY_WORK','WORKING','READY_WORK_FIXTURE','WORKING_FIXTURE']:return self._fault('motion detected during arm work/locked state')
            self.state='STOPPING';self.since=None;return Decision(self.state,'retain',False,False,'waiting for vehicle stop')
        if self.require_work_pose and not (o.work_reference_configured and o.work_pose_hold_active and o.work_pose_verified):
            if self.state in ['READY_WORK','WORKING','READY_WORK_FIXTURE','WORKING_FIXTURE']:return self._fault('explicit station work pose hold lost')
            self.state='WAIT_WORK_REFERENCE' if not o.work_reference_configured else 'WAIT_WORK_ALIGNMENT'
            self.since=None
            return Decision(self.state,'retain',False,False,'explicit team station pose and verified simulation hold required')
        if not (pose and contacts and o.vehicle_restraint_confirmed and certified):
            if o.arm_active or self.state in ['READY_WORK','WORKING','READY_WORK_FIXTURE','WORKING_FIXTURE']:return self._fault('work posture/support/restraint/capacity condition lost')
            self.state='WAIT_SETTLE';self.since=None;return Decision(self.state,'retain',False,False,'pose/contact/restraint and engineering approvals required')
        if self.state in ['READY_WORK','WORKING','READY_WORK_FIXTURE','WORKING_FIXTURE']:
            if not closed:return self._fault('closed confirmation lost')
            self.state='WORKING' if o.arm_active else 'READY_WORK';return Decision(self.state,'close',False,True,'work conditions continuously monitored')
        if self.state=='LOCKING':
            if closed:self.state='READY_WORK';return Decision(self.state,'close',False,True,'four closed confirmations and posture accepted')
            if o.time_s-self.lock_since>self.timeout_s:return self._fault('lock confirmation timeout')
            return Decision(self.state,'close',False,False,'waiting for actual closure')
        if self.since is None:self.since=o.time_s
        self.state='WAIT_SETTLE'
        if o.time_s-self.since<self.settle_s:return Decision(self.state,'retain',False,False,'settling time not reached')
        self.state='LOCKING';self.lock_since=o.time_s
        return Decision(self.state,'close',False,False,'request closure;feedback is still required')

class FiniteClampForce:
    """Simulation force proposal only. Never changes joint limits or creates a fixed joint.
    K,C assumptions;1800N cap from product axial holding force,not force-deflection data.
    No simulator callback is registered here. The asset runtime integrates this finite-force model.
    """
    def __init__(self,k=2e6,c=2000.,cap=1800.):
        if not all(math.isfinite(v) and v>0 for v in (k,c,cap)):raise ValueError('finite positive clamp properties required')
        self.k=k;self.c=c;self.cap=cap;self.reference=[None]*4;self.closed=[False]*4
    def compute(self,q_m,dq_m_s,observed_closed,power_ok):
        if any(len(x)!=4 for x in [q_m,dq_m_s,observed_closed]):raise ValueError('four corner values required')
        force=[];saturated=[]
        for i,(q,dq,fb) in enumerate(zip(q_m,dq_m_s,observed_closed)):
            if not math.isfinite(q) or not math.isfinite(dq):raise ValueError('nonfinite suspension measurement')
            # Unpowered pins are unknown,not proof of opening. Preserve last known mechanical state.
            if power_ok and fb is not None:
                if fb and not self.closed[i]:self.reference[i]=q
                if not fb:self.reference[i]=None
                self.closed[i]=bool(fb)
            raw=0. if self.reference[i] is None else -self.k*(q-self.reference[i])-self.c*dq
            force.append(max(-self.cap,min(self.cap,raw)));saturated.append(abs(raw)>self.cap)
        return {'joint_effort_N':force,'holding_force_cap_exceeded':saturated,'mechanical_state_assumed':list(self.closed),'reference_q_m':list(self.reference),'scope':'finite force proposal only,not runtime validated'}
