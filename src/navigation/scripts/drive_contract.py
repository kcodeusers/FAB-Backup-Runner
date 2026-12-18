"""Navigation adapter for main geometry and explicitly selected asset runtime.
Never edits the asset or imports its standalone ROS/Isaac runner.
"""
import copy,hashlib,importlib.util,inspect,json,math,sys
from pathlib import Path


def twist3(command):
    values=tuple(float(v) for v in command)
    if len(values)==2:values=(values[0],0.,values[1])
    if len(values)!=3 or not all(math.isfinite(v) for v in values):raise ValueError('Three finite body twist components required')
    return values


def pack_twist(command,holonomic):
    x,y,w=twist3(command)
    if not holonomic and abs(y)>1e-12:raise ValueError('Lateral command on differential robot')
    return (x,y,w) if holonomic else (x,w)


def work_reference(value, station_id):
    """Validate explicit team root/world reference; never infer Z or capture pose."""
    if not isinstance(value,dict) or value.get('station_id')!=station_id:raise ValueError('Work reference station mismatch')
    if value.get('frame_id')!='world' or value.get('body_frame')!='root_body':raise ValueError('Work reference requires world/root_body frame')
    if not isinstance(value.get('source'),str) or not value['source'].strip():raise ValueError('Explicit team reference source required')
    position=tuple(float(v) for v in value['position_m']);orientation=tuple(float(v) for v in value['orientation_wxyz'])
    if len(position)!=3 or len(orientation)!=4 or not all(math.isfinite(v) for v in position+orientation):raise ValueError('Finite xyz/wxyz required')
    norm=math.sqrt(sum(v*v for v in orientation))
    if norm<1e-12:raise ValueError('Nonzero orientation required')
    return dict(station_id=station_id,position_m=list(position),orientation_wxyz=[v/norm for v in orientation],source=value['source'],frame_id='world',body_frame='root_body')


def effective_configuration(asset,profile=None,candidate_root=None):
    """Return copies; main geometry wins, explicit candidate supplies runtime policy.
    Profile limits may only lower asset runtime limits. Historical configs remain intact.
    """
    source=Path(asset)/'config/robot.json';cfg=json.loads(source.read_text());p=copy.deepcopy(profile or {})
    if cfg['base']['drive']!='mecanum_4wd':return cfg,p
    runtime_root=Path(candidate_root).resolve() if candidate_root else Path(asset).resolve()
    selected=json.loads((runtime_root/'config/robot.json').read_text())
    for key in ['drive','drive_joint_names','wheel_radius_m','track_m','wheelbase_m']:
        if cfg['base'][key]!=selected['base'][key]:raise ValueError('Candidate/main geometry mismatch: '+key)
    if cfg['arm']['joint_names']!=selected['arm']['joint_names']:raise ValueError('Candidate arm joint contract differs')
    cfg['runtime']=copy.deepcopy(selected['runtime'])
    if cfg.get('work_pose_hold',{}).get('work_support_model')=='ideal_station_fixture' and selected.get('work_pose_hold',{}).get('work_support_model')!='ideal_station_fixture':raise ValueError('v5 work cycle contract required;older candidate is superseded')
    if cfg.get('work_pose_hold',{}).get('enabled') and not selected.get('work_pose_hold',{}).get('enabled'):raise ValueError('v4 work pose contract required; old PR33 candidate is superseded')
    if candidate_root:
        cfg['base']['ride_height_policy']=copy.deepcopy(selected['base']['ride_height_policy'])
        cfg['work_pose_hold']=copy.deepcopy(selected.get('work_pose_hold',{}))
    limits=cfg['runtime']['limits'];requested=p.get('mecanum_limits',{})
    if set(requested)-set(limits):raise ValueError('Unknown mecanum limit')
    for key,value in requested.items():
        if not math.isfinite(value) or not 0<value<=limits[key]:raise ValueError('Profile cannot raise runtime limit: '+key)
        limits[key]=float(value)
    if 'translation_speed_m_s' in requested and 'forward_only_speed_m_s' in limits and 'forward_only_speed_m_s' not in requested:
        # Existing profiles that lower the overall speed must still lower straight travel.
        limits['forward_only_speed_m_s'] = limits['translation_speed_m_s']
    dt=float(cfg['runtime']['physics_dt_s'])
    if not math.isclose(dt,1/120,abs_tol=1e-12):raise ValueError('Reviewed mecanum runtime requires 120 Hz')
    v=limits['translation_speed_m_s'];a=limits['translation_accel_m_s2'];j=limits['translation_jerk_m_s3'];w=limits['yaw_speed_rad_s'];wa=limits['yaw_accel_rad_s2'];wj=limits['yaw_jerk_rad_s3']
    if not all(math.isfinite(x) and x>0 for x in (v,a,j,w,wa,wj)):raise ValueError('Invalid runtime limits')
    axis_v,axis_a,axis_j=v/math.sqrt(2),a/math.sqrt(2),j/math.sqrt(2)
    speed_policy = cfg['runtime'].get('translation_speed_policy', 'axis_budget')
    if speed_policy not in ('axis_budget', 'vector_norm'):
        raise ValueError('unknown runtime translation speed policy')
    if speed_policy == 'vector_norm':
        axis_v = v
    forward = limits.get('forward_only_speed_m_s', v)
    if not math.isfinite(forward) or forward < v or (forward > v and speed_policy != 'vector_norm'):
        raise ValueError('Invalid forward-only speed limit')
    axis_x = forward if forward > v else axis_v
    p['translation_speed_policy'] = speed_policy
    p['shared_stationary_observation'] = cfg['runtime'].get('stationary_window_s') is not None
    p['drive_model']='mecanum_4wd';p['require_work_permit']=True;p['require_travel_permit']=True
    p['work_references']={key:work_reference(value,key) for key,value in p.get('work_references',{}).items()}
    agreed=p.get('agreed_travel_posture')
    if agreed and (agreed.get('joint_names')!=cfg['arm']['joint_names'] or len(agreed.get('positions_rad',[]))!=6 or not all(math.isfinite(float(v)) for v in agreed['positions_rad']) or not agreed.get('source')):raise ValueError('Agreed travel posture requires configured six joints,finite SI angles and source')
    p['isaac_command_profile']={'status':'derived_from_selected_mecanum_runtime_not_hardware_validation','cmd_vel_limits':{'linear_m_s':axis_x,'lateral_m_s':axis_v,'translation_m_s':v,'angular_rad_s':w},'command_smoothing':{'control_period_s':dt,'linear_accel_decel_m_s2':axis_a,'linear_jerk_m_s3':axis_j,'lateral_accel_decel_m_s2':axis_a,'lateral_jerk_m_s3':axis_j,'angular_accel_decel_rad_s2':wa,'angular_jerk_rad_s3':wj}}
    if forward > v:
        p['isaac_command_profile']['cmd_vel_limits']['forward_only_m_s'] = forward
    nav=p.setdefault('navigation',{}).setdefault('controller',{})
    nav.update(min_vel_y=-axis_v,max_vel_y=axis_v,acc_lim_y=axis_a,decel_lim_y=-axis_a,vy_samples=max(5,int(nav.get('vy_samples',5))))
    for key,value in {'max_vel_x':axis_x,'max_speed_xy':forward,'max_vel_theta':w,'acc_lim_x':axis_a,'decel_lim_x':-axis_a,'acc_lim_theta':wa,'decel_lim_theta':-wa}.items():
        old=nav.get(key,value)
        nav[key]=max(float(old),value) if key.startswith('decel') else min(float(old),value)
    guard=p.setdefault('dock_obstacle_guard',{});guard['limiter_period_s']=dt
    speed=p.get('navigation_speed_control')
    if speed:
        if 'stage_cruise_mps' in speed:
            speed['stage_cruise_mps'] = min(float(speed['stage_cruise_mps']), forward)
            if speed['stage_cruise_mps'] > v and 'straight_costmap_size_m' in speed:
                size = speed['straight_costmap_size_m']
                if not math.isfinite(size) or size <= 0:
                    raise ValueError('High-speed braking costmap size must be finite and positive')
                costmap = p['navigation'].setdefault('local_costmap', {})
                costmap.update(width=size, height=size)
        for key in ['near_obstacle_mps','avoidance_cruise_mps','turn_linear_mps']:
            if key in speed:speed[key]=min(float(speed[key]),v)
        if 'turn_angular_rps' in speed:speed['turn_angular_rps']=min(float(speed['turn_angular_rps']),w)
    if p.get('physics_candidate'):raise ValueError('cylinder_mesh_d500 is differential-only; select a mecanum profile')
    p['asset_runtime']={'root':str(runtime_root),'candidate':bool(candidate_root),'source_config_sha256':hashlib.sha256((runtime_root/'config/robot.json').read_bytes()).hexdigest(),'geometry_source':str(source),'physics_dt_s':dt,'command_timeout_s':float(cfg['runtime']['cmd_timeout_s']),'arm_joint_names':cfg['arm']['joint_names'],'limits':copy.deepcopy(limits),'translation_axis_budget_mps':axis_v,'status':'explicit_local_unmerged_candidate' if candidate_root else 'local_asset_v5_work_cycle' if cfg.get('work_pose_hold',{}).get('enabled') else 'main_runtime_API_must_be_checked'}
    return cfg,p


def load_runtime(root):
    """Isolated source modules; no standalone run.py, ROS publisher or second clock."""
    root=Path(root);folder=root/'runtime';aliases={};loaded={}
    settings=json.loads((root/'config/robot.json').read_text())
    needs_fixture=settings.get('work_pose_hold',{}).get('enabled',False) or (folder/'work_pose.py').is_file()
    try:
        for name in ['axis_limiter','drive_config','work_modes']+(['work_pose'] if needs_fixture else [])+['isaac_force_adapter','core']:
            path=folder/(name+'.py')
            if not path.is_file():raise ValueError('Runtime contract missing '+str(path)+'; PR33 is not merged. Select reviewed local candidate explicitly.')
            spec=importlib.util.spec_from_file_location('_navigation_asset_'+name,path);m=importlib.util.module_from_spec(spec)
            aliases[name]=sys.modules.get(name);sys.modules[name]=m;sys.modules[spec.name]=m;spec.loader.exec_module(m);loaded[name]=m
        cls=loaded['core'].RobotRuntime
        if 'apply_action' not in inspect.signature(cls.step).parameters:raise ValueError('External single-action runtime API unavailable; PR33 remains unmerged')
        if settings.get('work_pose_hold',{}).get('work_support_model')=='ideal_station_fixture' and not all(hasattr(cls,name) for name in ('begin_work_cycle','execute_arm_step','complete_work_cycle')):raise ValueError('v5 work cycle API incomplete')
        return loaded['drive_config'].DriveModel,cls
    finally:
        for name,old in aliases.items():
            if old is None:sys.modules.pop(name,None)
            else:sys.modules[name]=old
