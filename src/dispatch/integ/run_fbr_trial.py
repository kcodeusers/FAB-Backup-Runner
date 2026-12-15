"""팀 run_navigation_trial.py 복사본 (2차 통합): Nav2 대신 fbr_nav 노드 하나가 모든 로봇의 Nav2 자리를 맡는다.

바뀐 곳만: NAV 경로(src/navigation), nav2 launch → integ.fbr_nav_node (로봇 전부 한 프로세스).
Isaac 바퀴 물리 런타임 · 팀 실행기 · 관측 · TF/Nav2 준비 확인은 팀 것 그대로.
예) python3 integ/run_fbr_trial.py --output ~/fbr_runs/smoke1 --trial-profile integ/config/fbr_two_smoke.json --domain-id 171 --gui --contacts

2차 통합 추가 (팀 런처에 없는 것):
  --fleet        관제 모드: 로봇마다 integ/executor_backend_2amr.py (팀 실행기 --backend + 팔 접기 뒤 출발 허가),
                 정차 = 관제 station_table.json 36곳 전부, DeviceJob /fabflow/amr_N/run_job (amr_01 ↔ amr_1, amr_02 ↔ amr_2)
  --integrated   Isaac = integ/isaac/integrated_main_2amr.py (로봇마다 팔 · 카메라), 로봇마다 비전 서버 · load_server(LoadPods/UnloadPods)
  --arm-stops    팔 계획 입력을 읽을 정차 (관제 station_id 또는 팀 이름 s1 · tool1, 쉼표) — 36곳 전부 읽으면 Isaac 시작이 느림
  --bridges URL  로봇마다 관제 bridge (FAB_FLEET=1). 토큰은 --bridge-tokens 파일(JSON {amr_1: …})에서 — 저장소 밖 파일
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

NAV = Path(__file__).resolve().parents[2]/'navigation'
DISPATCH = Path(__file__).resolve().parents[1]
REPO = DISPATCH.parents[1]
INTEG = Path(__file__).resolve().parent
IFACE = REPO/'install'                       # colcon build (fab_interfaces: DeviceJob · LoadPods · UnloadPods)
VISION = REPO/'src/vision/pod_vision'


def arm_name(robot_id):
    """팀 실행기 이름 amr_01 ↔ 관제 · 팔 이름 amr_1 (팀은 amr_[0-9]{2}, 관제는 amr_[1-9][0-9]* 만 받음)"""
    return 'amr_'+str(int(robot_id.split('_')[1]))


RESERVATION_BOUNDS={'practice':[-5.8,6.8,-0.6,16.6],'dual':[-20.4,6.4,-0.6,16.9]}   # 로봇 중심이 다닐 수 있는 바닥 (벽 안쪽)


def map_profile():
    """FBR_MAP=practice(1 섹터) | dual(최종 두 섹터, 2026-12-15). fbr_nav · 정차표 · 팀 장면이 같은 지도를 본다."""
    return os.environ.get('FBR_MAP','practice')


def station_table():
    if map_profile()=='dual':
        sys.path.insert(0,str(DISPATCH))
        from isaac_control.dual_site import DualSite
        return DualSite().table_json()
    return json.loads((REPO/'app/backend/app/services/station_table.json').read_text())


def work_references(stations):
    """메카넘 작업 고정 기준(팀 drive_contract: world/root_body). 팀 dual_tool3_s1_one_foup.json 과 같은 방법:
    팔 계획 입력(runs/stations/<팔 정차>_tb.pkl)의 robot_pose XY · yaw, 바닥 Z=0. 팔 계획이 없는 자리는 도킹 자세 (임시)."""
    import pickle
    table={x['station_id']:x for v in station_table().values() for x in v['stops']}
    out={}
    for st in stations:
        sid=st['station_id'];row=table.get(sid,{});arm=row.get('arm_station')
        f=REPO/'src/manipulation/arm_planner/runs/stations'/f'{arm}_tb.pkl' if arm else None
        if f is not None and f.exists():
            x,y,yaw=[float(v) for v in pickle.load(open(f,'rb'))['robot_pose']];src=f'temporary: {f.name} robot_pose XY/yaw; dual floor nominal root Z=0'
        else:
            x,y,yaw=st['dock'];src='temporary: dual dock pose (no arm plan for this stop); floor nominal root Z=0'
        out[sid]=dict(station_id=sid,frame_id='world',body_frame='root_body',position_m=[x,y,0.0],
                      orientation_wxyz=[math.cos(yaw/2),0.0,0.0,math.sin(yaw/2)],source=src)
    return out


def fleet_stations():
    table=station_table()
    out=[dict(station_id=s['station_id'],frame_id='map',approach=s['approach'],dock=s['dock'],dock_direction=s['dock_direction'])
         for team in table.values() for s in team['stops']]
    if map_profile()=='dual':      # 충전 패드 c1–c4 도 주행 목적지 (팔 작업 없음) — 3대 운행 + 1대 충전 교대 (integ/tools/dual_driver.py)
        from isaac_control.dual_site import DualSite
        for c in DualSite().chargers():
            out.append(dict(station_id=c.station_id,frame_id='map',approach=[c.approach[0],c.approach[1],math.radians(c.approach[2])],
                            dock=[c.dock[0],c.dock[1],math.radians(c.dock[2])],dock_direction=c.dock_direction))
    return out, table


def backend_cfg(robot_id, stations):
    ids=[s['station_id'] for s in stations]
    return dict(action_name=f'/fabflow/{arm_name(robot_id)}/run_job',required_destinations=ids,station_bindings={i:i for i in ids},
                status='fbr_nav 2nd integration: identity binding to 관제 station_table stops',empty_robot_trial=False,
                load_action_owner='src/manipulation/load_server.py per robot',
                departure_contract_status='integ/executor_backend_2amr.py: depart after arm stow ok (or no arm work at this dock)')


def arm_stations_json(table, stops):
    """integrated_main 이 읽는 팔 정차 표 {arm_station: {pkl, templates}} — 1차 run_integrated_trial.py 규칙 그대로, 경로만 저장소"""
    SEMI=REPO/'src/manipulation/arm_planner'
    want=set()
    for name in stops:
        for team,v in table.items():
            for s in v['stops']:
                if name in (team,s['station_id'],s['arm_station']):want.add(s['arm_station'])
    stations={}
    for st in sorted(want):
        tp={}
        tb=(SEMI/f'runs/stations/{st}_tb_grid.pkl').exists() and (SEMI/f'runs/stations/{st}_S3s4_tb_grid.pkl').exists()
        for d,sufs in (('RACK_S4',('_tb',) if tb else ('',)),('RACK_S3',('_S3s4_tb',) if tb else ('_S3s4','_S3'))):
            f=next((f'runs/stations/{st}{x}_grid.pkl' for x in sufs if (SEMI/f'runs/stations/{st}{x}_grid.pkl').exists()),None)
            if f:tp[d]=f
        for d,x in (('RACK_S2','_S2s43_tb'),('RACK_S1','_S1s432_tb')):
            if tb and (SEMI/f'runs/stations/{st}{x}_grid.pkl').exists():tp[d]=f'runs/stations/{st}{x}_grid.pkl'
        pkl=f"runs/stations/{st}{'_tb' if tb else ''}.pkl"
        if not (SEMI/pkl).exists():raise FileNotFoundError(f'팔 계획 입력 없음: {SEMI/pkl}')
        stations[st]={'pkl':pkl,'templates':tp}
        kind=next(v['kind'] for v in table.values() for s in v['stops'] if s['arm_station']==st)
        if kind=='process_tool':          # 관제는 장비 포트를 빈 채로 시작 (Pod 는 관제에 등록한 스토커 칸에만) → Isaac 도 비움
            stations[st]['empty']=[p['pick'] for v in table.values() for s in v['stops'] if s['arm_station']==st for p in s['picks']]
    return stations
ASSET = NAV.parents[1]/'isaacpjt/amr_arm'
ROOT = NAV/'tests/nav_profile'


def executor_command(profile, run, backend=False):
    # Pass trailing mode switches through bash positional parameters intact.
    return ['bash','-c','source /opt/ros/jazzy/setup.bash\nexec python3 -B "$1" --run-dir "$2" "${@:3}"',
            'practice',str(profile/'executor.py'),str(run)]+(['--backend'] if backend else [])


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
    p.add_argument('--prepare-only',action='store_true',help='프로필 · 정차표 · 팔 정차 · 작업 기준만 만들고 끝 (Isaac · ROS 안 띄움)')
    p.add_argument('--map',choices=['practice','dual'],help='지도 (기본: 환경 변수 FBR_MAP, 없으면 practice)')
    p.add_argument('--contacts',action='store_true')
    p.add_argument('--physics-candidate', choices=['cylinder_mesh_d500'])
    p.add_argument('--low-speed-minimum', action='store_true')
    p.add_argument('--fleet', action='store_true')
    p.add_argument('--integrated', action='store_true')
    p.add_argument('--arm-stops', default=None, help='기본: practice s1,s2,s3,tool1–4 / dual 동·서 장비 6대 + s1–s3 + d1 (tool4 는 새 자리 팔 계획 없음)')
    p.add_argument('--method', default='H2G:yolo11s_pose')
    p.add_argument('--workers', type=int, default=0, help='--integrated: 작업자 수 (Isaac 장면에 움직이는 사람)')
    p.add_argument('--worker-seed', type=int, default=1)
    p.add_argument('--grip-margin', type=float, default=None)
    p.add_argument('--shots', type=int, default=None, help='비전 다시 찍기 포함 최대 장수 (integrated_main 기본 3)')
    p.add_argument('--worker-block-prob', type=float, default=None)
    p.add_argument('--vision-python', type=Path, default=VISION/'.venv_vision/bin/python')
    p.add_argument('--mock-arm', type=float, default=0.0, help='팔 없이 load_server --mock (Pod 하나 s). 관제 흐름만 시험')
    p.add_argument('--bridges', default='', help='관제 주소 (예: http://127.0.0.1:8000). 비우면 bridge 안 띄움')
    p.add_argument('--bridge-tokens', type=Path, help='JSON {amr_1: 토큰, amr_2: 토큰} (저장소 밖)')
    a = p.parse_args()
    if a.arm_stops is None:
        a.arm_stops = ('tool1,tool2,tool3,tool5,tool6,tool7,tool8,s1,s2,s3,d1' if (a.map or os.environ.get('FBR_MAP')) == 'dual'
                       else 's1,s2,s3,tool1,tool2,tool3,tool4')
    if a.map:os.environ['FBR_MAP']=a.map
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
    cfg.update(supplied)
    if a.fleet:
        stations,table=fleet_stations()
        cfg['stations']=stations
        cfg['backend']=backend_cfg(cfg['robot_id'],stations)
        cfg['timeout_sim_s']=1e7;cfg['wall_watchdog_s']=1e7
        cfg['reservation']=dict(center_bounds_m=RESERVATION_BOUNDS[map_profile()],valid_until_sim_s=1e7)
        for spec in cfg.get('test_robot_peers',[]):
            spec['stations']=stations;spec['backend']=backend_cfg(spec['robot_id'],stations)
    if map_profile()=='dual' and cfg.get('drive_model','mecanum_4wd')=='mecanum_4wd':
        allst={x['station_id']:x for x in cfg['stations']+[y for sp in cfg.get('test_robot_peers',[]) for y in sp.get('stations',[])]}
        cfg['work_references']={**work_references(list(allst.values())),**cfg.get('work_references',{})}
    cfg['scene']=resolve_scene(a.team_root,cfg)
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
    if a.fleet: cfg['wall_watchdog_s']=1e7      # 관제 모드는 끝이 없음 (2026-12-14 연속 2회차가 설정 파일의 3000 s 에 걸려 시뮬 861 s 에서 꺼짐)
    for station in cfg['stations']:
        if station.get('dock_direction',1) not in [-1,1]: raise ValueError('dock_direction must be -1 or 1')
        for key in ['approach','dock']:
            if len(station[key])!=3 or not all(math.isfinite(v) for v in station[key]): raise ValueError('Invalid station pose')
            station[key]=[float(v) for v in station[key]]  # ROS geometry_msgs requires Python float scalars.
    if cfg.get('isaac_command_profile'):
        (profile/'control.json').write_text(json.dumps(cfg['isaac_command_profile'],indent=2))
    if a.integrated:
        _,table=fleet_stations()
        (profile/'arm_stations.json').write_text(json.dumps(arm_stations_json(table,[x for x in a.arm_stops.split(',') if x]),indent=2))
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
    if cfg.get('drive_model')=='mecanum_4wd':          # fbr_nav 예측 속도 = 에셋 런타임이 실제로 내는 상한
        os.environ['FBR_VMAX']=str(cfg['asset_runtime']['limits']['translation_speed_m_s'])
    if a.prepare_only:
        print(json.dumps(dict(output=str(out),map=map_profile(),robots=[cfg['robot_id']]+[p['robot_id'] for p in peer_trials],
                              stations=len(cfg['stations']),work_references=len(cfg.get('work_references',{})),
                              drive_model=cfg.get('drive_model'),scene=cfg['scene'].get('environment')),indent=2,ensure_ascii=False))
        return 0
    env = os.environ.copy()
    env.update(ROS_DOMAIN_ID=str(a.domain_id), ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
               RMW_IMPLEMENTATION='rmw_fastrtps_cpp', AMR_RUN_DIR=str(run), PYTHONUNBUFFERED='1',
               PYTHONDONTWRITEBYTECODE='1', ROS_LOG_DIR=str(run/'ros_logs'),
               FASTDDS_BUILTIN_TRANSPORTS='UDPv4')
    simenv = env.copy()
    for key in ['AMENT_PREFIX_PATH','CMAKE_PREFIX_PATH','COLCON_PREFIX_PATH','PYTHONPATH','LD_LIBRARY_PATH']:
        simenv.pop(key,None)
    simenv.update(ROS_DISTRO='jazzy', LD_LIBRARY_PATH='/home/rokey/isaacsim/exts/isaacsim.ros2.bridge/jazzy/lib', PYTHONUTF8='1')   # 비전 결과 JSON 한글 (Isaac 기본 ascii)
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
        ids=[cfg['robot_id']]+[p['robot_id'] for p in peer_trials]
        prims={cfg['robot_id']:'/World/FABMOVER_01',**{p['robot_id']:p['cfg']['robot_prim'] for p in peer_trials}}
        rosx=f'source /opt/ros/jazzy/setup.bash\nsource {IFACE}/setup.bash\n'
        if a.integrated:
            vdirs={}
            for n in ids:                                     # 로봇마다 비전 서버 (요청 폴더 따로)
                vd=run/f'vision_{n}';vd.mkdir();vdirs[n]=vd
                start(f'vision_{n}',['bash','-c','cd "$1"\nexec "$2" tools/pod_bench/vision_server.py --weights runs/bench_v2 --dir "$3" --warm "$4"',
                                     'x',str(VISION),str(a.vision_python),str(vd),a.method],env)
            for n in ids:                                     # 로봇마다 팔 Action 서버 (LoadPods · UnloadPods)
                start(f'load_server_{n}',['bash','-c',rosx+'exec python3 -B "$1" --amr "$2"','x',str(REPO/'src/manipulation/load_server.py'),arm_name(n)],env)
            sim_args=['/home/rokey/isaacsim/python.sh','-B',str(INTEG/'isaac/integrated_main_2amr.py'),
                      '--ros','--team-root',str(a.team_root.resolve()),'--run-dir',str(run),
                      '--robots',','.join(f'{n}:{prims[n]}:{arm_name(n)}:{vdirs[n]}' for n in ids),
                      '--arm-stations',str(profile/'arm_stations.json'),'--arm-log',str(run/'arm.log'),'--method',a.method,
                      '--workers',str(a.workers),'--worker-seed',str(a.worker_seed)]+(['--grip-margin',str(a.grip_margin)] if a.grip_margin is not None else [])+(['--worker-block-prob',str(a.worker_block_prob)] if a.worker_block_prob is not None else [])+(['--shots',str(a.shots)] if a.shots is not None else [])
        else:
            if a.mock_arm>0:
                for n in ids:
                    start(f'load_server_{n}',['bash','-c',rosx+'exec python3 -B "$1" --amr "$2" --mock "$3"','x',str(REPO/'src/manipulation/load_server.py'),arm_name(n),str(a.mock_arm)],env)
            sim_args=['/home/rokey/isaacsim/python.sh', '-B', str(NAV/'tests/navigation_base.py'),
                      '--ros','--team-root',str(a.team_root.resolve()),'--run-dir',str(run)]
        if a.gui:
            sim_args += ['--gui']
            if cfg.get('test_mode')!='sensor_view':sim_args += ['--follow-camera']
        if a.contacts: sim_args += ['--contacts']
        if cfg.get('isaac_command_profile'): sim_args += ['--control-profile',str(profile/'control.json')]
        if a.physics_candidate: sim_args += ['--physics-candidate',a.physics_candidate]
        sim = start('isaac', sim_args, simenv)
        ready_deadline=time.monotonic()+(300 if a.integrated else 60)   # 팔 계획 입력 읽기가 오래 걸림
        observed=run/'asset_physics.jsonl'
        while time.monotonic()<ready_deadline:
            if sim.poll() is not None: raise RuntimeError('Isaac exited before first observation')
            if observed.exists() and observed.stat().st_size>0: break
            time.sleep(.1)
        else: raise RuntimeError('Isaac observation startup timeout')
        ids=[cfg['robot_id']]+[p['robot_id'] for p in peer_trials]
        nav = start('fbr_nav', ['bash','-c','source /opt/ros/jazzy/setup.bash\ncd "$1"\nexec python3 -m integ.fbr_nav_node --robots "${@:2}"',
                                'practice',str(DISPATCH)]+ids, env)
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
            peer['nav']=nav   # fbr_nav 하나가 모든 로봇 담당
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
        def fleet_exe(prof,rn,rid):
            return ['bash','-c',rosx+'exec python3 -B "$1" --run-dir "$2" --profile "$3" --amr "$4"','x',
                    str(INTEG/'executor_backend_2amr.py'),str(rn),str(prof),arm_name(rid)]
        if a.fleet:
            exe = start('executor',fleet_exe(profile,run,cfg['robot_id']),env)
        else:
            exe = start('executor',executor_command(profile,run,bool(a.backend_bindings)),env)
        executors=[(exe,run)]
        for peer in peer_trials:
            if peer['cfg'].get('test_role')=='stationary':continue
            cmd=fleet_exe(peer['profile'],peer['run'],peer['robot_id']) if a.fleet else executor_command(peer['profile'],peer['run'])
            px=start(peer['robot_id']+'_executor',cmd,peer['env']);executors.append((px,peer['run']))
        if a.bridges:                                         # 로봇마다 관제 bridge (1:1)
            tokens=json.loads(a.bridge_tokens.read_text()) if a.bridge_tokens else {}
            for i,n in enumerate(ids):
                benv=env.copy();benv.update(FAB_FLEET='1',FAB_BRIDGE_AMRS=arm_name(n),FAB_AMRS=','.join(arm_name(x) for x in ids),
                                            FAB_URL=a.bridges,FAB_PUBLISH_STATE='1' if i==0 else '0',FAB_BRIDGE_TOKEN=tokens.get(arm_name(n),''))
                start(f'bridge_{arm_name(n)}',['bash','-c',rosx+'cd "$1"\nexec python3 -B bridge.py','x',str(REPO/'app/backend')],benv)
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
                    if not a.backend_bindings and not a.fleet and childrun not in goal_started and time.monotonic()>startup_deadline:raise RuntimeError('Nav2 activation timeout before movement; inspect lifecycle/DDS logs')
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
