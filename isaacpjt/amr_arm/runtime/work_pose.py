"""Explicit ideal station fixture for deterministic Isaac pick/place coordinates.
This is a simulation scene constraint, NOT a physical stabiliser or vibration model.
Only an explicit team station reference can be held; current pose is never captured.
Caller enforces before arm updates and after physics, before sensors/TF/rendering.
"""
import math
import numpy as np
from scipy.spatial.transform import Rotation

class WorkPoseFixture:
    def __init__(self,settings):
        self.enabled=bool(settings.get('enabled',False));self.settings=settings
        self.reference=None;self.active=False;self.verified=False;self.state='IDLE';self.writes=0
        if self.enabled:
            if settings.get('mode')!='simulation_station_pose_fixture':raise ValueError('unsupported work pose mode')
            for group in ('entry_limits','verification_limits'):
                if not all(math.isfinite(v) and v>0 for v in settings[group].values()):raise ValueError('positive finite pose limits required')
    @staticmethod
    def pose(position,orientation):
        p=np.asarray(position,float);q=np.asarray(orientation,float)
        if p.shape!=(3,) or q.shape!=(4,) or not np.all(np.isfinite(p)) or not np.all(np.isfinite(q)) or np.linalg.norm(q)<1e-12:
            raise ValueError('finite xyz and nonzero wxyz quaternion required')
        return p.copy(),q/np.linalg.norm(q)
    def set_reference(self,station_id,position_m,orientation_wxyz,source):
        if not self.enabled:raise RuntimeError('simulation work fixture disabled')
        if not isinstance(station_id,str) or not station_id.strip() or not isinstance(source,str) or not source.strip():raise ValueError('explicit station id and team reference source required')
        p,q=self.pose(position_m,orientation_wxyz)
        same=(self.reference is not None and self.reference['station_id']==station_id and self.reference['source']==source
              and np.array_equal(p,self.reference['position']) and abs(float(np.dot(q,self.reference['orientation'])))>1.-1e-14)
        if same:return False
        if self.active:raise RuntimeError('cannot change station reference during an active work hold')
        self.reference=dict(station_id=station_id,position=p,orientation=q,source=source)
        self.state='REFERENCE_SET';self.verified=False
        return True
    def errors(self,robot):
        if self.reference is None:return None
        p,q=self.pose(*robot.get_world_pose());r=self.reference
        target=Rotation.from_quat(r['orientation'][[1,2,3,0]])
        measured=Rotation.from_quat(q[[1,2,3,0]])
        delta=(target.inv()*measured);angles=delta.as_euler('xyz')
        return dict(position=p-r['position'],angles=angles,angle=float(delta.magnitude()))
    def align_when_stopped(self,robot,linear_limit,angular_limit,arm_stowed,arm_active,*,measured_stationary=None):
        if not self.enabled:return self.report(robot)
        if self.active:return self.enforce(robot)
        if self.reference is None:self.state='WAIT_WORK_REFERENCE';return self.report(robot)
        if measured_stationary is None:
            v=np.asarray(robot.get_linear_velocity(),float);w=np.asarray(robot.get_angular_velocity(),float)
            if not np.all(np.isfinite(v)) or not np.all(np.isfinite(w)):raise RuntimeError('invalid base motion observation')
            measured_stationary = np.linalg.norm(v) <= linear_limit and np.linalg.norm(w) <= angular_limit
        if not measured_stationary:self.state='WAIT_STOP';return self.report(robot)
        if arm_active or not arm_stowed:self.state='WAIT_ARM_STOWED';return self.report(robot)
        e=self.errors(robot);lim=self.settings['entry_limits']
        if (np.linalg.norm(e['position'][:2])>lim['xy_m'] or abs(e['position'][2])>lim['z_m']
            or max(abs(e['angles'][:2]))>lim['tilt_rad'] or abs(e['angles'][2])>lim['yaw_rad']):
            self.state='WAIT_DOCK_ALIGNMENT';return self.report(robot)
        self.entry_error=dict(position_m=e['position'].tolist(),rotation_error_rad=e['angle'])
        self.active=True;self.state='SIMULATION_WORK_HOLD'
        return self.enforce(robot)
    def enforce(self,robot):
        if not self.active:return self.report(robot)
        r=self.reference
        robot.set_world_pose(position=r['position'].copy(),orientation=r['orientation'].copy())
        robot.set_linear_velocity(np.zeros(3));robot.set_angular_velocity(np.zeros(3));self.writes+=1
        e=self.errors(robot);limits=self.settings['verification_limits']
        self.verified=bool(np.max(abs(e['position']))<=limits['position_m'] and e['angle']<=limits['angle_rad'])
        if not self.verified:
            self.state='WORK_HOLD_FAILED';raise RuntimeError('work fixture pose readback differs from explicit station reference')
        self.state='SIMULATION_WORK_HOLD'
        return self.report(robot)
    def release(self):
        self.active=False;self.verified=False;self.reference=None;self.state='RELEASED'
    def report(self,robot=None):
        e=self.errors(robot) if robot is not None and self.reference is not None else None
        r=self.reference
        if self.active and e is not None:
            limits=self.settings['verification_limits']
            self.verified=bool(np.max(abs(e['position']))<=limits['position_m'] and e['angle']<=limits['angle_rad'])
        return dict(enabled=self.enabled,active=self.active,verified=self.verified,state=self.state,
                    station_id=None if r is None else r['station_id'],source=None if r is None else r['source'],
                    target_position_m=None if r is None else r['position'].tolist(),
                    target_orientation_wxyz=None if r is None else r['orientation'].tolist(),
                    error_position_m=None if e is None else e['position'].tolist(),
                    error_angle_rad=None if e is None else e['angle'],entry_error=getattr(self,'entry_error',None),
                    enforce_count=self.writes,physical_stability_validated=False,
                    scope='ideal simulation station fixture;not real docking/levelling/wafer-protection performance')
