"""L6 Controller-side asset adapter. Outer loop owns physics and wheel application."""
from drive_contract import load_runtime,twist3

class MecanumRuntimeAdapter:
    def __init__(self,robot,stage,path,cfg,profile,contact,timeline):
        DriveModel,Runtime=load_runtime(profile['asset_runtime']['root'])
        self.drive=DriveModel(cfg['base']);self.robot=robot;self.profile=profile;self.cfg=cfg
        self.runtime=Runtime(robot,stage,path,cfg,contact,timeline,initial_empty=bool(profile.get('initial_empty',False)),floor_z_m=float(profile['floor_z_m']))
        self.applied_command=[0.,0.,0.];self.last=None;self.posture_generation=None;self.failed=False
    def forward(self,request,now,valid,bridge):
        unit=self.runtime
        mode=bridge.requested_mode();changed=mode!=getattr(unit,'mode',mode)
        accepted=unit.request_mode(mode)
        if accepted is False:valid=False  # incomplete cycle: retain actual work mode/fixture
        mode=unit.mode
        if changed:valid=False  # pre-transition cached ROS input cannot become a fresh command
        feedback=bridge.current_payload_feedback()
        if feedback is not None:unit.payload_supported=feedback
        if bridge.travel_posture is not None and bridge.travel_posture!=self.posture_generation:
            names,angles=bridge.travel_posture;unit.set_travel_posture(names,angles);self.posture_generation=bridge.travel_posture;valid=False
        reference=bridge.current_work_reference() if hasattr(bridge,'current_work_reference') else None
        if mode=='work' and reference is not None:
            if unit.set_work_reference(reference['station_id'],reference['position_m'],reference['orientation_wxyz'],reference['source']):valid=False
        try:command=twist3(request) if valid else (0.,0.,0.)
        except (ValueError,TypeError):command=(0.,0.,0.);valid=False
        if valid:unit.command(*command,now)
        else:unit.invalidate_command('external command missing, stale, reset or mode transition',reset_shaper=(mode=='travel'))
        try:self.last=unit.step(now,apply_action=False)
        except Exception:
            self.failed=True;self.last=unit.last;bridge.drive_status=self.last
            raise  # caller may apply safe last_action once, then stops; no retry loop
        self.applied_command=list(self.last['command_twist_SI']);bridge.drive_status=self.last
        return unit.last_action
    def begin_work_cycle(self,now,bridge):
        result=self.runtime.begin_work_cycle(now);self.refresh_status(bridge);return result
    def execute_arm_step(self,phase,callback,now,bridge):
        try:return self.runtime.execute_arm_step(phase,callback,now)
        finally:self.refresh_status(bridge)
    def complete_work_cycle(self,now,bridge):
        result=self.runtime.complete_work_cycle(now);self.refresh_status(bridge);return result
    def refresh_status(self,bridge):
        unit=self.runtime
        if unit.last is not None:
            self.last=dict(unit.last,travel_permit=unit.io.travel,arm_work_permit=unit.io.arm,
                           work_cycle_active=unit.work_cycle_active,work_phase=unit.work_phase,
                           mode_request_rejected=unit.mode_request_rejected,last_arm_step=unit.last_arm_step)
            bridge.drive_status=self.last
    def enforce_work_pose(self,bridge):
        try:report=self.runtime.enforce_work_pose()
        except Exception:
            self.failed=True
            raise
        if self.last is not None:
            self.last=dict(self.last,work_pose_hold=report,physical_stability_validation_eligible=not report['active'])
            if report['active'] and not report['verified']:self.last.update(travel_permit=False,arm_work_permit=False)
            bridge.drive_status=self.last
        return report
    def fault_action(self,reason,bridge):
        """Only an exception path; caller applies the returned safe action and aborts."""
        unit=self.runtime;self.failed=True;unit.runtime_fault=unit.runtime_fault or str(reason)
        unit.invalidate_command(str(reason));unit.io.set_travel_permit(False);unit.io.set_arm_work_permit(False)
        unit.last_action=unit._safe_wheel_action()
        self.last=dict(decision=dict(state='FAULT',reason=str(reason)),time_s=unit.now,travel_permit=False,arm_work_permit=False,command_twist_SI=[0.,0.,0.])
        bridge.drive_status=self.last;self.applied_command=[0.,0.,0.]
        return unit.last_action
    def snapshot(self):
        return {'source':'local_asset_runtime','last':self.last,'applied_twist':self.applied_command}
