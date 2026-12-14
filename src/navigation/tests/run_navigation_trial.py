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


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--output', type=Path)
    p.add_argument('--list', action='store_true')
    p.add_argument('--dry-run', action='store_true')
    p.add_argument('--map-yaml', type=Path, help='Use the team Nav2 map YAML and its referenced image')
    p.add_argument('--backend-bindings', type=Path)
    p.add_argument('--domain-id', type=int, default=157)
    p.add_argument('--team-root', type=Path, default=ASSET.parents[1])
    p.add_argument('--gui', action='store_true')
    p.add_argument('--trial-profile',type=Path)
    p.add_argument('--contacts',action='store_true')
    p.add_argument('--physics-candidate', choices=['cylinder_mesh_d500'])
    p.add_argument('--low-speed-minimum', action='store_true')
    a = p.parse_args()
    sys.path.insert(0, str(NAV/'scripts'))
    from stations import load_profile, describe
    if a.list or a.dry_run:
        cfg = load_profile(a.trial_profile or NAV/'tests/config/empty_robot_ports.json', a.backend_bindings)
        view = describe(cfg)
        print(json.dumps(view, indent=2))
        return 2 if view['unconfirmed_backend_ports'] else 0
    if not a.output: p.error('--output is required for execution')
    if a.backend_bindings:
        cfg = load_profile(a.trial_profile or NAV/'tests/config/empty_robot_ports.json', a.backend_bindings)
        missing = describe(cfg)['unconfirmed_backend_ports']
        if missing: p.error('Unconfirmed backend ports: '+', '.join(missing))
    if a.trial_profile and a.low_speed_minimum: p.error('Select one trial profile')
    supplied=json.loads(a.trial_profile.read_text()) if a.trial_profile else {}
    if a.backend_bindings: supplied['backend']=json.loads(a.backend_bindings.read_text())['backend']
    if not a.physics_candidate: a.physics_candidate=supplied.get('physics_candidate')
    out = a.output.resolve()
    out.mkdir(parents=True, exist_ok=False)
    profile = out/'profile'
    run = out/'run'
    (profile/'config').mkdir(parents=True)
    run.mkdir()
    hashes = {}
    for name in ['executor.py', 'safety.py', 'device_job_server.py', 'dock_obstacle_guard.py', 'observe.py', 'navigation.launch.py', 'config/navigation.xml']:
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
    cfg.update(supplied)
    load_profile(a.trial_profile or ROOT/'config/smoke.json', a.backend_bindings)
    if cfg.get('station_catalog'):
        catalog=Path(cfg['station_catalog'])
        if catalog.name!=str(catalog): raise ValueError('Catalog must be a config basename')
        shutil.copyfile(NAV/'tests/config'/catalog,profile/'config'/catalog)
    if supplied: cfg['wall_watchdog_s']=cfg['timeout_sim_s']*2+60
    for station in cfg['stations']:
        if station.get('dock_direction',1) not in [-1,1]: raise ValueError('dock_direction must be -1 or 1')
        for key in ['approach','dock']:
            if len(station[key])!=3 or not all(math.isfinite(v) for v in station[key]): raise ValueError('Invalid station pose')
    if cfg.get('isaac_command_profile'):
        (profile/'control.json').write_text(json.dumps(cfg['isaac_command_profile'],indent=2))
    (profile/'config/smoke.json').write_text(json.dumps(cfg, indent=2))
    inputs = ASSET.parent/'fab_scene/maps'
    if a.map_yaml:
        import yaml
        map_yaml = a.map_yaml.resolve(strict=True)
        map_spec = yaml.safe_load(map_yaml.read_text())
        image = (map_yaml.parent / map_spec['image']).resolve(strict=True)
        # YAML을 실행 폴더로 옮겨도 팀이 사용한 원본 PGM을 그대로 읽도록 절대 경로를 유지합니다.
        map_spec['image'] = str(image)
        (run/'map.yaml').write_text(yaml.safe_dump(map_spec))
    else:
        shutil.copyfile(inputs/'fabmover_map.pgm', run/'fabmover_map.pgm')
        shutil.copyfile(inputs/'fabmover_map.yaml', run/'map.yaml')
    sources=['tests/navigation_base.py','scripts/navigation_bridge.py','scripts/motion_limiter.py','tests/cylinder_contact_candidate.py','config/robot.json','tests/station_catalog.py','tests/docking_pose_check.py']
    hashes.update({name:hashlib.sha256(((ASSET if name=='config/robot.json' else NAV)/name).read_bytes()).hexdigest() for name in sources})
    (out/'external_source_hashes.json').write_text(json.dumps(hashes, indent=2))
    env = os.environ.copy()
    env.update(ROS_DOMAIN_ID=str(a.domain_id), ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
               RMW_IMPLEMENTATION='rmw_fastrtps_cpp', AMR_RUN_DIR=str(run), PYTHONUNBUFFERED='1',
               PYTHONDONTWRITEBYTECODE='1', ROS_LOG_DIR=str(run/'ros_logs'),
               FASTDDS_BUILTIN_TRANSPORTS='UDPv4')
    simenv = env.copy()
    for key in ['AMENT_PREFIX_PATH','CMAKE_PREFIX_PATH','COLCON_PREFIX_PATH','PYTHONPATH','LD_LIBRARY_PATH']:
        simenv.pop(key,None)
    simenv.update(ROS_DISTRO='jazzy', LD_LIBRARY_PATH='/home/rokey/isaacsim/exts/isaacsim.ros2.bridge/jazzy/lib')
    processes = []; handles = []
    def start(name, command, childenv):
        h = (run/f'{name}.log').open('w'); handles.append(h)
        proc = subprocess.Popen(command, env=childenv, stdout=h, stderr=subprocess.STDOUT, start_new_session=True)
        processes.append(proc)
        return proc
    try:
        sim_args=['/home/rokey/isaacsim/python.sh', '-B', str(NAV/'tests/navigation_base.py'),
                  '--ros','--team-root',str(a.team_root.resolve()),'--run-dir',str(run)]
        if a.gui: sim_args += ['--gui','--follow-camera']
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
        observer = start('observer',['bash','-c','source /opt/ros/jazzy/setup.bash\nexec python3 -B "$1" --run-dir "$2"',
                                     'practice',str(profile/'observe.py'),str(run)],env)
        trace=start('nav_trace',['bash','-c','source /opt/ros/jazzy/setup.bash\nexec python3 -B "$1" "$2"',
            'practice',str(NAV/'tests/trace_navigation.py'),str(run)],env)
        check=start('tf_readiness',['bash','-c','source /opt/ros/jazzy/setup.bash\nexec python3 -B "$1" "$2"',
            'practice',str(NAV/'tests/wait_for_tf.py'),cfg['robot_id']],env)
        if check.wait(timeout=15)!=0: raise RuntimeError('TF not ready before any movement goal')
        exe = start('executor',['bash','-c','source /opt/ros/jazzy/setup.bash\nexec python3 -B "$1" --run-dir "$2"',
                                'practice',str(profile/'executor.py'),str(run)]+(['--backend'] if a.backend_bindings else []),env)
        deadline = time.monotonic()+cfg.get('wall_watchdog_s',300)
        startup_deadline=time.monotonic()+30
        goal_started=False
        while exe.poll() is None and time.monotonic()<deadline:
            if sim.poll() is not None or nav.poll() is not None: break
            if not goal_started:
                state_log=run/'state.jsonl'
                goal_started=state_log.exists() and 'move_accepted' in state_log.read_text()
                if not goal_started and time.monotonic()>startup_deadline:
                    raise RuntimeError('Nav2 activation timeout before any movement goal; inspect lifecycle/DDS logs')
            time.sleep(.5)
        # Allow Isaac to record the post-fault physical zero-command response.
        if exe.poll() is not None:
            try: sim.wait(timeout=10)
            except subprocess.TimeoutExpired: pass
        summary = dict(output=str(out),executor_exit=exe.poll(),isaac_exit=sim.poll(),nav2_exit=nav.poll())
        (out/'process_result.json').write_text(json.dumps(summary,indent=2))
        print(json.dumps(summary,indent=2))
        return exe.returncode if exe.poll() is not None else 1
    finally:
        for proc in reversed(processes):
            if proc.poll() is None: os.killpg(proc.pid,signal.SIGINT)
        for proc in processes:
            try: proc.wait(timeout=15)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid,signal.SIGKILL);proc.wait()
        for h in handles: h.close()


if __name__ == '__main__': raise SystemExit(main())
