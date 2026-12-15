"""Isolated real-asset integration trial, preserving external-node source bytes.

Creates a reviewable test profile; no asset edits or baseline config edits.
"""
import argparse
import ast
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import signal
import subprocess
import time
import sys

NAV = Path(__file__).resolve().parents[1]
ASSET = NAV.parents[1]/'isaacpjt/amr_arm'
ROOT = NAV/'tests/nav_profile'
JOB_ROS = ['bash', str(NAV.parents[1] / 'run/job_ros.sh')]
ISAAC = Path(os.getenv('FAB_ISAAC_SIM', Path.home() / 'isaacsim'))


def executor_command(profile, run, backend=False):
    if backend:
        return [*JOB_ROS, '/usr/bin/python3', '-B', str(profile/'executor.py'), '--run-dir', str(run), '--backend']
    return ['bash','-c','source /opt/ros/jazzy/setup.bash\nexec python3 -B "$1" --run-dir "$2"',
            'practice',str(profile/'executor.py'),str(run)]


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--output', type=Path)
    p.add_argument('--list',action='store_true')
    p.add_argument('--dry-run',action='store_true')
    p.add_argument('--map-yaml',type=Path,help='Use the team Nav2 map YAML and its referenced image')
    p.add_argument('--backend-bindings',type=Path)
    p.add_argument('--domain-id', type=int, default=157)
    p.add_argument('--team-root', type=Path, default=ASSET.parents[1])
    p.add_argument('--gui', action='store_true')
    p.add_argument('--runtime-candidate',type=Path,help='Explicit local unmerged asset runtime root; never auto-select PR33')
    p.add_argument('--trial-profile',type=Path)
    p.add_argument('--contacts',action='store_true')
    p.add_argument('--physics-candidate', choices=['cylinder_mesh_d500'])
    p.add_argument('--low-speed-minimum', action='store_true')
    a = p.parse_args()
    sys.path.insert(0,str(NAV/'scripts'))
    from stations import load_profile, describe
    from drive_contract import effective_configuration
    from scene_contract import resolve_scene
    checked=load_profile(a.trial_profile or NAV/'tests/config/empty_robot_ports.json',a.backend_bindings)
    original_view=describe(checked)
    if original_view['unconfirmed_backend_ports']:
        if a.list or a.dry_run:
            print(json.dumps(original_view,indent=2));return 2
        p.error('Unconfirmed backend ports: '+', '.join(original_view['unconfirmed_backend_ports']))
    try:
        checked['scene']=resolve_scene(a.team_root,checked)
        if a.map_yaml:checked['scene']['map_yaml']=str(a.map_yaml.resolve(strict=True))
        _,effective=effective_configuration(ASSET,checked,a.runtime_candidate)
    except (ValueError,KeyError,TypeError) as error:p.error(str(error))
    if a.list or a.dry_run:
        print(json.dumps(describe(effective),indent=2));return 0
    if effective.get('drive_model')=='mecanum_4wd':
        from drive_contract import load_runtime
        try:load_runtime(effective['asset_runtime']['root'])
        except (ValueError,ImportError) as error:p.error(str(error))
        if a.low_speed_minimum:p.error('Historical differential minimum profile is unavailable for mecanum')
    if effective.get('test_mode')=='startup_only':p.error('Startup-only scene profile has no reviewed work stations; use the bounded navigation_base startup check')
    if not a.output:p.error('--output is required for execution')
    if a.backend_bindings and subprocess.run([*JOB_ROS, '--check']).returncode:
        p.error('Python fab_interfaces overlay를 확인하세요.')
    if not (ISAAC / 'python.sh').is_file():
        p.error('FAB_ISAAC_SIM에 Isaac Sim 경로를 지정하세요: ' + str(ISAAC))
    if a.trial_profile and a.low_speed_minimum: p.error('Select one trial profile')
    supplied=json.loads(a.trial_profile.read_text()) if a.trial_profile else {}
    if a.backend_bindings:
        supplied['backend']=checked['backend']
        if supplied.get('test_robot_peers'):p.error('Commission one backend robot before enabling multi-robot control')
    if not a.physics_candidate: a.physics_candidate=supplied.get('physics_candidate')
    out = a.output.resolve()
    out.mkdir(parents=True, exist_ok=False)
    profile = out/'profile'
    run = out/'run'
    (profile/'config').mkdir(parents=True)
    run.mkdir()
    hashes = {}
    for name in ['executor.py', 'safety.py', 'device_job_server.py', 'dock_obstacle_guard.py', 'navigation_speed_guard.py', 'right_hand_preference.py', 'observe.py', 'navigation.launch.py', 'config/navigation.xml','config/navigation_wait.xml']:
        shutil.copyfile(ROOT/name, profile/name)
        hashes[name] = hashlib.sha256((ROOT/name).read_bytes()).hexdigest()
    if a.low_speed_minimum:
        path=profile/'navigation.launch.py';text=path.read_text()
        for before,after in [('max_vel_x=0.35','max_vel_x=0.1'),('max_speed_xy=0.35','max_speed_xy=0.1'),('max_vel_theta=0.6','max_vel_theta=0.1')]:
            assert before in text
            text=text.replace(before,after)
        path.write_text(text)
        (out/'low_speed_comparison.json').write_text(json.dumps(dict(status='two_forward_workpoints_only_not_round_trip',max_linear_mps=.1,max_angular_rps=.1,actual_profile_sha256=hashlib.sha256(path.read_bytes()).hexdigest()),indent=2))
    shutil.copyfile(NAV/'scripts/navigation_bridge.py',profile/'bridge.py')
    shutil.copyfile(NAV/'scripts/motion_limiter.py',profile/'motion_limiter.py')
    shutil.copyfile(NAV/'scripts/drive_contract.py',profile/'drive_contract.py')
    cfg = json.loads((ROOT/'config/smoke.json').read_text())
    cfg.update(status='actual_FABMOVER_practice_trial_not_team_contract',
        base='actual_FABMOVER_empty_pod_authored_candidate_pose',
        wheel_separation_m=.48,
        footprint_m=[[.587,.370],[.587,-.370],[-1.192,-.370],[-1.192,.370]],
        timeout_sim_s=180.)
    cfg['stations'] = [dict(station_id=f'test_{i}', frame_id='map', approach=[0., y, math.pi/2],
                           dock=[0., y+.35, math.pi/2]) for i,y in [(1,1.2),(2,3.6),(1,1.2)]]
    if a.low_speed_minimum: cfg['stations']=cfg['stations'][:2]
    cfg['reservation'].update(center_bounds_m=[-.6,.6,-.6,4.5], valid_until_sim_s=240.)
    cfg.update(supplied);cfg['scene']=resolve_scene(a.team_root,cfg)
    if a.map_yaml:cfg['scene']['map_yaml']=str(a.map_yaml.resolve(strict=True))
    asset_cfg,cfg=effective_configuration(ASSET,cfg,a.runtime_candidate)
    if cfg.get('drive_model')=='mecanum_4wd':
        root=Path(cfg['asset_runtime']['root']);frozen=out/'runtime_source_snapshot';(frozen/'runtime').mkdir(parents=True);(frozen/'config').mkdir()
        for file in (root/'runtime').glob('*.py'):shutil.copyfile(file,frozen/'runtime'/file.name)
        shutil.copyfile(root/'config/robot.json',frozen/'config/robot.json')
        runtime_hashes={str(f.relative_to(frozen)):hashlib.sha256(f.read_bytes()).hexdigest() for f in frozen.rglob('*') if f.is_file()}
        (out/'runtime_source_hashes.json').write_text(json.dumps(runtime_hashes,indent=2))
        cfg['asset_runtime']['upstream_root']=str(root);cfg['asset_runtime']['root']=str(frozen);cfg['asset_runtime']['source_snapshot']=True
    # Validate the actual merged profile before creating runtime processes.
    validation=out/'validated_input.json';validation.write_text(json.dumps(cfg))
    load_profile(validation)
    if cfg.get('station_catalog'):
        catalog=Path(cfg['station_catalog'])
        if catalog.name!=str(catalog): raise ValueError('Catalog must be a config basename')
        shutil.copyfile(NAV/'tests/config'/catalog,profile/'config'/catalog)
    if supplied: cfg['wall_watchdog_s']=float(supplied.get('wall_watchdog_s',cfg['timeout_sim_s']*2+60))
    for station in cfg['stations']:
        if station.get('dock_direction',1) not in [-1,1]: raise ValueError('dock_direction must be -1 or 1')
        for key in ['approach','dock']:
            if len(station[key])!=3 or not all(math.isfinite(v) for v in station[key]): raise ValueError('Invalid station pose')
            station[key]=[float(v) for v in station[key]]  # ROS geometry_msgs requires Python float scalars.
    if cfg.get('isaac_command_profile'):
        (profile/'control.json').write_text(json.dumps(cfg['isaac_command_profile'],indent=2))
    (profile/'config/smoke.json').write_text(json.dumps(cfg, indent=2))
    inputs = ASSET.parent/'fab_scene/maps'
    if a.map_yaml or Path(cfg['scene']['map_yaml']).resolve()!=(inputs/'fabmover_map.yaml').resolve():
        import yaml
        map_yaml = (a.map_yaml or Path(cfg['scene']['map_yaml'])).absolute()
        map_spec = yaml.safe_load(map_yaml.read_text())
        image = (map_yaml.parent / map_spec['image']).resolve(strict=True)
        # YAML을 실행 폴더로 옮겨도 팀이 사용한 원본 PGM을 그대로 읽도록 절대 경로를 유지합니다.
        map_spec['image'] = str(image)
        (run/'map.yaml').write_text(yaml.safe_dump(map_spec))
    else:
        shutil.copyfile(inputs/'fabmover_map.pgm', run/'fabmover_map.pgm')
        shutil.copyfile(inputs/'fabmover_map.yaml', run/'map.yaml')
    peer_trials=[]
    if cfg.get('test_robot_peers'):
        import re
        ids=[cfg['robot_id']]+[x['robot_id'] for x in cfg['test_robot_peers']]
        if len(ids)!=len(set(ids)) or any(not re.fullmatch(r'amr_[0-9]{2}',x) for x in ids):raise ValueError('Unique trial robot IDs required')
        cfg['peer_robot_ids']=ids[1:]
        for spec in cfg['test_robot_peers']:
            ns=spec['robot_id'];pcfg=json.loads(json.dumps(cfg));pcfg.update(spec);pcfg['test_robot_peers']=[];pcfg['peer_robot_ids']=[x for x in ids if x!=ns];pcfg['publish_clock']=False
            for st in pcfg['stations']:
                for key in ['approach','dock']:st[key]=[float(x) for x in st[key]]
            if pcfg.get('isaac_command_profile')!=cfg.get('isaac_command_profile'):raise ValueError('This trial reuses identical per-robot drive limits')
            base=out/'peers'/ns;ppr=base/'profile';prun=base/'run';shutil.copytree(profile,ppr);prun.mkdir()
            (ppr/'config/smoke.json').write_text(json.dumps(pcfg,indent=2))
            shutil.copyfile(run/'map.yaml',prun/'map.yaml')
            if (run/'fabmover_map.pgm').exists():
                shutil.copyfile(run/'fabmover_map.pgm',prun/'fabmover_map.pgm')
            peer_trials.append(dict(robot_id=ns,cfg=pcfg,profile=ppr,run=prun))
        (profile/'config/smoke.json').write_text(json.dumps(cfg,indent=2))
    sources=['tests/navigation_base.py','scripts/navigation_bridge.py','scripts/motion_limiter.py','scripts/wheel_angle_hold.py','scripts/drive_contract.py','scripts/mecanum_runtime_adapter.py','scripts/scene_contract.py','tests/cylinder_contact_candidate.py','config/robot.json','tests/station_catalog.py','tests/docking_pose_check.py','scripts/native_lidar.py','scripts/native_scan_adapter.py','tests/lidar_probe.py','tests/run_navigation_trial.py','config/sensors.json','config/lidar_integration.rviz','tests/peer_robot_io.py','tests/trace_navigation.py','tests/runtime_envelope.py','tests/wait_for_nav2.py','scripts/stations.py']
    hashes.update({name:hashlib.sha256(((ASSET if name in ['config/robot.json','config/sensors.json'] else NAV)/name).read_bytes()).hexdigest() for name in sources})
    for name in sources:
        source=(ASSET if name in ['config/robot.json','config/sensors.json'] else NAV)/name
        dest=out/'source_snapshot'/('asset' if source.is_relative_to(ASSET) else 'navigation')/name
        dest.parent.mkdir(parents=True,exist_ok=True);shutil.copyfile(source,dest)
    (out/'external_source_hashes.json').write_text(json.dumps(hashes, indent=2))
    env = os.environ.copy()
    env.update(ROS_DOMAIN_ID=str(a.domain_id), ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
               RMW_IMPLEMENTATION='rmw_fastrtps_cpp', AMR_RUN_DIR=str(run), PYTHONUNBUFFERED='1',
               PYTHONDONTWRITEBYTECODE='1', ROS_LOG_DIR=str(run/'ros_logs'),
               FASTDDS_BUILTIN_TRANSPORTS='UDPv4')
    simenv = env.copy()
    for key in ['AMENT_PREFIX_PATH','CMAKE_PREFIX_PATH','COLCON_PREFIX_PATH','PYTHONPATH','LD_LIBRARY_PATH']:
        simenv.pop(key,None)
    simenv.update(ROS_DISTRO='jazzy', LD_LIBRARY_PATH=str(ISAAC / 'exts/isaacsim.ros2.bridge/jazzy/lib'))
    processes = []; handles = []
    def start(name, command, childenv):
        h = (run/f'{name}.log').open('w'); handles.append(h)
        proc = subprocess.Popen(command, env=childenv, stdout=h, stderr=subprocess.STDOUT, start_new_session=True)
        processes.append(proc)
        with (out/'processes.jsonl').open('a') as record:record.write(json.dumps(dict(role=name,pid=proc.pid,command=command,ros_domain_id=a.domain_id,log=str(run/f'{name}.log')))+'\n')
        return proc
    def requested_shutdown(signum, frame):
        raise KeyboardInterrupt(f'launcher signal {signum}')
    signal.signal(signal.SIGTERM, requested_shutdown)
    try:
        sim_args=[str(ISAAC / 'python.sh'), '-B', str(NAV/'tests/navigation_base.py'),
                  '--ros','--team-root',str(a.team_root.resolve()),'--run-dir',str(run)]
        if a.gui:
            sim_args += ['--gui']
            if cfg.get('test_mode')!='sensor_view':sim_args += ['--follow-camera']
        if a.contacts: sim_args += ['--contacts']
        if cfg.get('isaac_command_profile'): sim_args += ['--control-profile',str(profile/'control.json')]
        if a.physics_candidate: sim_args += ['--physics-candidate',a.physics_candidate]
        sim = start('isaac', sim_args, simenv)
        ready_deadline=time.monotonic()+60
        observed=run/'asset_physics.jsonl'
        while time.monotonic()<ready_deadline:
            if sim.poll() is not None: raise RuntimeError('Isaac exited before first observation')
            if observed.exists() and observed.stat().st_size>0: break
            time.sleep(.1)
        else: raise RuntimeError('Isaac observation startup timeout')
        nav = start('nav2', ['bash','-c','source /opt/ros/jazzy/setup.bash\nexec ros2 launch "$1"',
                             'practice',str(profile/'navigation.launch.py')], env)
        observer = start('observer',['bash','-c','source /opt/ros/jazzy/setup.bash\nexec python3 -B "$1" --run-dir "$2" "${@:3}"',
                                     'practice',str(profile/'observe.py'),str(run)],env)
        trace=start('nav_trace',['bash','-c','source /opt/ros/jazzy/setup.bash\nexec python3 -B "$1" "$2"',
            'practice',str(NAV/'tests/trace_navigation.py'),str(run)],env)
        check=start('tf_readiness',['bash','-c','source /opt/ros/jazzy/setup.bash\nexec python3 -B "$1" "$2"',
            'practice',str(NAV/'tests/wait_for_tf.py'),cfg['robot_id']],env)
        if check.wait(timeout=15)!=0: raise RuntimeError('TF not ready before any movement goal')
        if cfg.get('lidar',{}).get('enabled',False):
            probe=start('lidar_probe',['bash','-c','source /opt/ros/jazzy/setup.bash\nexec python3 -B "$1" "$2"','practice',str(NAV/'tests/lidar_probe.py'),str(run)],env)
        for peer in peer_trials:
            ns=peer['robot_id'];penv=env.copy();penv.update(AMR_RUN_DIR=str(peer['run']),ROS_LOG_DIR=str(peer['run']/'ros_logs'));peer['env']=penv
            peer['nav']=start(ns+'_nav2',['bash','-c','source /opt/ros/jazzy/setup.bash\nexec ros2 launch "$1"','practice',str(peer['profile']/'navigation.launch.py')],penv)
            start(ns+'_observer',['bash','-c','source /opt/ros/jazzy/setup.bash\nexec python3 -B "$1" --run-dir "$2" "${@:3}"','practice',str(peer['profile']/'observe.py'),str(peer['run'])],penv)
            start(ns+'_trace',['bash','-c','source /opt/ros/jazzy/setup.bash\nexec python3 -B "$1" "$2"','practice',str(NAV/'tests/trace_navigation.py'),str(peer['run'])],penv)
            check=start(ns+'_tf',['bash','-c','source /opt/ros/jazzy/setup.bash\nexec python3 -B "$1" "$2"','practice',str(NAV/'tests/wait_for_tf.py'),ns],penv)
            if check.wait(timeout=15)!=0:raise RuntimeError('Peer TF not ready')
            start(ns+'_probe',['bash','-c','source /opt/ros/jazzy/setup.bash\nexec python3 -B "$1" "$2"','practice',str(NAV/'tests/lidar_probe.py'),str(peer['run'])],penv)
        rviz_config=NAV/'config/lidar_integration.rviz'
        if peer_trials:
            import yaml
            rviz=yaml.safe_load(rviz_config.read_text());displays=rviz['Visualization Manager']['Displays'];copies=[]
            for peer in peer_trials:
                for d in list(displays):
                    if 'amr_01' in str(d) or d.get('Name','').startswith('Full stowed'):
                        clone=yaml.safe_load(yaml.safe_dump(d).replace('amr_01',peer['robot_id']));clone['Name']=clone['Name']+' '+peer['robot_id'];copies.append(clone)
            displays.extend(copies);rviz_config=profile/'lidar_integration.rviz';rviz_config.write_text(yaml.safe_dump(rviz))
        if cfg.get('rviz',False):
            start('rviz',['bash','-c','source /opt/ros/jazzy/setup.bash\nexec rviz2 -d "$1" --ros-args -p use_sim_time:=true','practice',str(rviz_config)],env)
        if cfg.get('record_bag',False):
            topics=['/clock','/tf','/tf_static']+[f'/{ns}/'+name for ns in [cfg['robot_id']]+[p['robot_id'] for p in peer_trials] for name in ['lidar_front/scan','lidar_rear/scan','odom','joint_states','cmd_vel_nav','cmd_vel','local_costmap/costmap','global_costmap/costmap','plan','state','speed_limit']]
            start('rosbag',['bash','-c','source /opt/ros/jazzy/setup.bash\nexec ros2 bag record -s sqlite3 -o "$1" "${@:2}"','practice',str(run/'rosbag')]+topics,env)
        if cfg.get('test_mode')=='sensor_view':
            sim.wait(timeout=cfg.get('wall_watchdog_s',180))
            summary=dict(output=str(out),mode='SENSOR_VIEW',isaac_exit=sim.returncode,nav2_exit=nav.poll())
            (out/'process_result.json').write_text(json.dumps(summary,indent=2));print(json.dumps(summary))
            return sim.returncode
        # Hold all trial goals until every robot's existing stack is active.
        # This is a read-only startup prerequisite, not a fleet or motion policy.
        ready=start('nav2_readiness',['bash','-c','source /opt/ros/jazzy/setup.bash\nexec python3 -B "$1" "${@:2}"',
                    'practice',str(NAV/'tests/wait_for_nav2.py')]+(['--with-wait'] if cfg.get('normal_planner_wait',{}).get('enabled',False) else [])+[cfg['robot_id']]+[p['robot_id'] for p in peer_trials],env)
        if ready.wait(timeout=30)!=0:raise RuntimeError('Nav2 servers not active before trial goals; inspect lifecycle/DDS logs')
        exe = start('executor', executor_command(profile, run, bool(a.backend_bindings)), env)
        executors=[(exe,run)]
        for peer in peer_trials:
            if peer['cfg'].get('test_role')=='stationary':continue
            px=start(peer['robot_id']+'_executor',executor_command(peer['profile'],peer['run']),peer['env']);executors.append((px,peer['run']))
        deadline = time.monotonic()+cfg.get('wall_watchdog_s',300)
        startup_deadline=time.monotonic()+30
        goal_started=set()
        backend_stop=out/'backend_trial_stop.json'
        backend_verdict=None
        while any(x.poll() is None for x,_ in executors) and time.monotonic()<deadline:
            if sim.poll() is not None or nav.poll() is not None or any(p['nav'].poll() is not None for p in peer_trials): break
            if a.backend_bindings and backend_stop.exists():
                backend_verdict=json.loads(backend_stop.read_text());break
            for child,childrun in executors:
                if childrun not in goal_started and child.poll() is None:
                    state_log=childrun/'state.jsonl'
                    if state_log.exists() and 'move_accepted' in state_log.read_text():goal_started.add(childrun)
                    if not a.backend_bindings and childrun not in goal_started and time.monotonic()>startup_deadline:raise RuntimeError('Nav2 activation timeout before movement; inspect lifecycle/DDS logs')
            time.sleep(.5)
        if a.backend_bindings:
            summary=dict(output=str(out),termination_reason='backend_trial_completed' if backend_verdict else 'backend_trial_incomplete',backend_verdict=backend_verdict,executor_exit=exe.poll(),isaac_exit=sim.poll())
            (out/'process_result.json').write_text(json.dumps(summary,indent=2));print(json.dumps(summary,indent=2))
            return 0 if backend_verdict and backend_verdict.get('passed') and exe.poll() is None and sim.poll() is None else 1
        # Allow Isaac to record the post-fault physical zero-command response.
        if all(x.poll() is not None for x,_ in executors):
            try: sim.wait(timeout=max(10,deadline-time.monotonic()) if cfg.get('post_completion_observe_sim_s',0)>0 else 10)
            except subprocess.TimeoutExpired: pass
        post_incomplete=cfg.get('post_completion_observe_sim_s',0)>0 and not (run/'post_completion_observation_done.json').exists()
        termination_reason=('post_completion_observation_incomplete' if post_incomplete else 'wall_watchdog_expired' if any(x.poll() is None for x,_ in executors) and time.monotonic()>=deadline else 'executors_terminal' if all(x.poll() is not None for x,_ in executors) else 'runtime_process_exited')
        summary = dict(output=str(out),executor_exit=exe.poll(),isaac_exit=sim.poll(),nav2_exit=nav.poll(),peer_results={str(p):x.poll() for x,p in executors[1:]},termination_reason=termination_reason)
        (out/'process_result.json').write_text(json.dumps(summary,indent=2))
        print(json.dumps(summary,indent=2))
        return 0 if all(x.poll()==0 for x,_ in executors) and not post_incomplete and sim.poll()==0 and nav.poll() in (None,0) and all(peer['nav'].poll() in (None,0) for peer in peer_trials) else 1
    except (Exception,KeyboardInterrupt) as exc:
        (out/'test_interruption.json').write_text(json.dumps(dict(status='test_run_incomplete',error_type=type(exc).__name__,reason=str(exc),sensor_fault_classified=False),indent=2))
        raise
    finally:
        for proc in reversed(processes):
            if proc.poll() is None:
                try: os.killpg(proc.pid,signal.SIGINT)
                except ProcessLookupError: pass
        for proc in processes:
            try: proc.wait(timeout=15)
            except subprocess.TimeoutExpired:
                try: os.killpg(proc.pid,signal.SIGKILL)
                except ProcessLookupError: pass
                proc.wait()
        for h in handles: h.close()


if __name__ == '__main__': raise SystemExit(main())
