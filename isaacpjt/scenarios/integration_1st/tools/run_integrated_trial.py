"""1차 통합 시험 런처: 주행(팀 Nav2 + 바퀴 물리) + 적재(비전 + 팔) + LoadPods
팀 src/navigation/tests/run_navigation_trial.py 와 같은 순서로 띄우되, Isaac 은 내 integrated_main.py(팀 navigation_base 위에 팔),
실행기는 integration/executor_load.py(팀 실행기 상속, ARM_HOLD = LoadPods). 팀 파일은 run 폴더로 복사만 함

    python3 tools/run_integrated_trial.py --output runs/integrated/run1 [--gui]
결과: OUT/run/result.json (팀 형식), OUT/run/arm_results.json (적재), OUT/run/arm.log, OUT/run/*.log
"""
import argparse
import json
import math
import hashlib
import pickle
import sys
import os
import signal
import shutil
import subprocess
import time
from pathlib import Path

SEMI = Path(__file__).resolve().parents[1]
HOME = Path.home()
TEAM = SEMI.parents[2]  # same checkout as this launcher
NAV = TEAM / "src/navigation"
PROFILE_SRC = NAV / "tests/nav_profile"
PLAN = TEAM / "src/manipulation/arm_planner"
VISION = TEAM / "src/vision/pod_vision"
sys.path.insert(0,str(NAV / "scripts"))
from drive_contract import effective_configuration,load_runtime
from scene_contract import resolve_scene
from fleet_integration import configure_fleet, validate_fleet_inputs
ISAAC = Path(os.getenv("FAB_ISAAC_SIM", HOME / "isaacsim"))
JOB_ROS = ["bash", str(TEAM / "run/job_ros.sh")]
SECOND_TRAVEL_DEG = (-180., -90., -90., 90., -90., 0.)


def second_arm_plans(arm_file, plan_dir):
    arms = json.loads(arm_file.read_text())
    retained = []
    for name, arm in arms.items():
        original = Path(arm["pkl"])
        updated = (plan_dir / original.name).resolve(strict=True)
        original_pose = pickle.loads(original.read_bytes())["robot_pose"]
        updated_pose = pickle.loads(updated.read_bytes())["robot_pose"]
        if not all(math.isclose(a, b, rel_tol=0., abs_tol=1e-6)
                   for a, b in zip(original_pose, updated_pose, strict=True)):
            # The API and navigation still use the original dock. The arm plans
            # travel to/from the new joint posture from measured joints there.
            retained.append(name)
            continue
        arm["pkl"] = str(updated)
        arm["templates"] = {slot: str((plan_dir / Path(path).name).resolve(strict=True))
                            for slot, path in arm.get("templates", {}).items()}
    return arms, retained


def main(scenario=SEMI):
    second_integration = scenario != SEMI
    p = argparse.ArgumentParser()
    p.add_argument("--output", type=Path, required=True)
    p.add_argument("--domain-id", type=int, default=178)
    p.add_argument("--trial", type=Path, default=SEMI / "integration/stocker_to_eox10.json")
    p.add_argument("--gui", action="store_true")
    p.add_argument("--shared-vision", action="store_true", help="Share one vision model across AMRs")
    p.add_argument("--wrist-on-demand", action="store_true", help="Render wrist cameras only for captures")
    p.add_argument("--with-bridges", action="store_true", help="Start one control bridge per AMR")
    p.add_argument("--survey", default="", help="관찰 자세 조사 json (integrated_main --survey)")
    p.add_argument("--shot-poses", default="", help="칸별 따로 찍는 자세 json (integrated_main --shot-poses)")
    p.add_argument("--follow", action="store_true", help="GUI 카메라가 로봇을 계속 따라감 (마우스로 시점 못 바꿈)")
    p.add_argument("--slot-check", action="store_true", help="하역 전 빈 칸 AI 자리 확인 (integrated_main --slot-check)")
    p.add_argument("--method", default="H2G:yolo11s_pose", help="비전 방식 (H2G: 의심이면 다시 찍기, H2C: + 명목 ICP 교차 확인)")
    p.add_argument("--weights", default="runs/bench_v2", help="Pod 모델 가중치 폴더 (그 아래 weights/yolo/weights/best.pt)")
    p.add_argument("--prepare-only",action="store_true",help="Write the existing integration profile only;no children,arm or CV")
    p.add_argument("--travel-posture-file",type=Path,help="Agreed six-joint posture JSON with source")
    p.add_argument("--vision-python",type=Path,default=Path(os.getenv("FAB_VISION_PYTHON", VISION / ".venv_vision/bin/python")))
    p.add_argument("--scene", type=Path, help="Optional future combined scene wrapper")
    p.add_argument("--environment", type=Path, help="Environment USD; fleet default is fab_practice_sector_dual.usd")
    p.add_argument("--map-yaml", type=Path)
    p.add_argument("--arm-stations", type=Path)
    p.add_argument("--fleet-stations", type=Path, default=os.getenv("FAB_STATIONS") or os.getenv("FAB_MIRROR_STATIONS"), help="Same verified station table as fleet API")
    p.add_argument("--fab-tool-ports", type=Path, help="Verified dual equipment/arm port bindings JSON")
    a = p.parse_args()
    if a.scene and a.environment:p.error("Use --scene or --environment, not both")
    fleet_runtime = a.fab_tool_ports is not None
    if second_integration and not fleet_runtime:
        p.error("2차 통합 관제 실행에는 fleet 정차표가 필요합니다.")
    if a.with_bridges and not fleet_runtime:
        p.error("--with-bridges requires a fleet profile")
    if fleet_runtime and not a.arm_stations:
        p.error("Fleet operation requires --arm-stations")
    for selected in (a.scene, a.environment, a.map_yaml, a.arm_stations, a.fab_tool_ports, a.fleet_stations):
        if selected and not selected.is_file():p.error("Input file missing: " + str(selected))
    if not a.trial.is_file():p.error("Trial file missing: "+str(a.trial))
    out = a.output.resolve()
    out.mkdir(parents=True, exist_ok=False)
    profile, run = out / "profile", out / "run"
    (profile / "config").mkdir(parents=True)
    run.mkdir()
    # 팀 run_navigation_trial.py 와 같은 목록 (c40b4df: device_job_server · dock_obstacle_guard · motion_limiter 추가)
    for name in ["executor.py", "safety.py", "device_job_server.py", "dock_obstacle_guard.py", "observe.py",
                 "navigation.launch.py", "navigation_speed_guard.py", "right_hand_preference.py", "config/navigation.xml", "config/navigation_wait.xml"]:
        if (PROFILE_SRC / name).exists():
            shutil.copyfile(PROFILE_SRC / name, profile / name)
    shutil.copyfile(NAV / "scripts/navigation_bridge.py", profile / "bridge.py")
    if (NAV / "scripts/motion_limiter.py").exists():
        shutil.copyfile(NAV / "scripts/motion_limiter.py", profile / "motion_limiter.py")
    shutil.copyfile(NAV / "scripts/drive_contract.py",profile / "drive_contract.py")
    cfg = json.loads((PROFILE_SRC / "config/smoke.json").read_text())
    cfg.update(status="integrated_arm_load_trial", base="actual_FABMOVER_with_arm_executor", wheel_separation_m=.48,
               footprint_m=[[.587, .370], [.587, -.370], [-1.192, -.370], [-1.192, .370]])
    model=json.loads((TEAM / "isaacpjt/amr_arm/config/robot.json").read_text())
    base_profile="mecanum_local_ports.json" if model["base"]["drive"]=="mecanum_4wd" else "empty_robot_ports.json"
    team = json.loads((NAV / "tests/config" / base_profile).read_text())       # 팀 최신 정면 도킹 설정 (정차 목록 · 정차 대조표만 뺌)
    for k in ("stations", "station_catalog", "status", "docking_scope"):
        team.pop(k, None)
    cfg.update(team)
    cfg.update({k: v for k, v in json.loads(a.trial.read_text()).items() if not k.startswith("_")})
    cfg = configure_fleet(TEAM, cfg, a, fleet_runtime)
    if second_integration:
        cfg.setdefault("dock_control", {}).setdefault("fine_position_m", .05)
        cfg.setdefault("navigation_speed_control", {})["resume_source"] = "fbr"
        cfg["right_hand_preference"] = {}
    peers = cfg.get("test_robot_peers", [])
    if peers and (not fleet_runtime or model["base"]["drive"] != "mecanum_4wd"):
        p.error("다중 AMR 팔 실행은 메카넘 fleet 프로필에서 지원합니다.")
    if peers:
        if cfg["robot_id"] != "amr_01":
            p.error("메카넘 fleet의 첫 AMR ID는 amr_01이어야 합니다.")
        for index, peer in enumerate(peers, start=2):
            if (set(peer) != {"robot_id", "robot_prim", "initial_pose"}
                    or peer["robot_id"] != f"amr_{index:02d}"
                    or peer["robot_prim"] != f"/World/FABMOVER_{index:02d}"):
                p.error(f"AMR {index}의 로봇 ID와 Isaac 프림을 확인하세요.")
            pose = peer["initial_pose"]
            if len(pose) != 3 or not all(math.isfinite(value) for value in pose):
                p.error(f"AMR {index} initial_pose에 유효한 x, y, yaw를 지정하세요.")
        cfg["peer_robot_ids"] = [peer["robot_id"] for peer in peers]
        cfg["publish_clock"] = True
    second_default_posture = second_integration and a.travel_posture_file is None
    if a.travel_posture_file:cfg['agreed_travel_posture']=json.loads(a.travel_posture_file.read_text())
    if second_default_posture:
        cfg["agreed_travel_posture"] = dict(joint_names=model["arm"]["joint_names"],
                                             positions_rad=[math.radians(q) for q in SECOND_TRAVEL_DEG],
                                             source="integration_2nd stations_dual_home")
    _,cfg=effective_configuration(TEAM / 'isaacpjt/amr_arm',cfg)
    cfg['scene']=resolve_scene(TEAM,cfg)
    load_runtime(cfg['asset_runtime']['root'])
    frozen=out/'runtime_source_snapshot';(frozen/'runtime').mkdir(parents=True);(frozen/'config').mkdir()
    source=Path(cfg['asset_runtime']['root'])
    for file in (source/'runtime').glob('*.py'):shutil.copyfile(file,frozen/'runtime'/file.name)
    shutil.copyfile(source/'config/robot.json',frozen/'config/robot.json')
    cfg['asset_runtime'].update(upstream_root=str(source),root=str(frozen),source_snapshot=True)
    (out/'runtime_source_hashes.json').write_text(json.dumps({str(f.relative_to(frozen)):hashlib.sha256(f.read_bytes()).hexdigest()for f in frozen.rglob('*')if f.is_file()},indent=2))
    cfg["wall_watchdog_s"] = cfg["timeout_sim_s"] * 2 + 60
    (profile / "control.json").write_text(json.dumps(cfg["isaac_command_profile"], indent=2))
    (profile / "config/smoke.json").write_text(json.dumps(cfg, indent=2, ensure_ascii=False))
    import yaml
    map_path=Path(cfg['scene']['map_yaml']);map_spec=yaml.safe_load(map_path.read_text());map_spec['image']=str((map_path.parent/map_spec['image']).resolve(strict=True));(run/'map.yaml').write_text(yaml.safe_dump(map_spec))
    arm_file = profile / "arm_stations.json"
    retained_arm_plans = []
    if second_default_posture:
        arms, retained_arm_plans = second_arm_plans(a.arm_stations, scenario / "runs/stations_dual_home")
        arm_file.write_text(json.dumps(arms, indent=2))
    elif a.arm_stations:
        shutil.copyfile(a.arm_stations, arm_file)
    else:
        stations = {}                                                     # 팔 정차 위치: 스토커 + 장비 4개 (격자 있는 랙 칸만)
        trial_arm = [x["arm"]["station"] for x in json.loads(a.trial.read_text())["stations"] if x.get("arm")]
        names = ["stocker", "tool_EOX10", "tool_DOX10", "tool_EPR10", "tool_LST10"]
        names += [n for n in trial_arm if n not in names and (PLAN / f"runs/stations/{n}_tb.pkl").exists()]   # 선반 칸 정차 등 (shelf_N0_L1_0 ...)
        for st in names:
            tp = {}                                                       # S3 는 S4 에 Pod 가 실린 상태로 만든 격자(_S3s4) 우선 (장비 점검 EOX10 LP1 349 s, 2026-12-13)
            tb = (PLAN / f"runs/stations/{st}_tb_grid.pkl").exists() and (PLAN / f"runs/stations/{st}_S3s4_tb_grid.pkl").exists()
            for d, sufs in (("RACK_S4", ("_tb",) if tb else ("",)), ("RACK_S3", ("_S3s4_tb",) if tb else ("_S3s4", "_S3"))):
                f = next((f"runs/stations/{st}{x}_grid.pkl" for x in sufs if (PLAN / f"runs/stations/{st}{x}_grid.pkl").exists()), None)
                if f:
                    tp[d] = str(PLAN / f)
            for d, x in (("RACK_S2", "_S2s43_tb"), ("RACK_S1", "_S1s432_tb")):   # 랙 아래층: 위층이 찬 상태로 만든 격자 (적재 순서 S4 -> S3 -> S2 -> S1, 2026-12-14)
                if tb and (PLAN / f"runs/stations/{st}{x}_grid.pkl").exists():
                    tp[d] = str(PLAN / f"runs/stations/{st}{x}_grid.pkl")
            # 팀 로봇 팔 받침(z -5.4 mm, pitch 0.29°)으로 만든 입력 · 격자가 다 있으면 그것 (격자 맞춤이 옆 Pod 8 mm 차이로 실패, 2026-12-13)
            stations[st] = {"pkl": str(PLAN / f"runs/stations/{st}{'_tb' if tb else ''}.pkl"), "templates": tp}
        trial = json.loads(a.trial.read_text())
        for st, names in trial.get("_arm_empty", {}).items():            # 하역 시험: 처음부터 비워 둘 포트 {정차: [Pod 이름]}
            stations[st]["empty"] = names
        arm_file.write_text(json.dumps(stations, indent=2))
    robots = [(cfg["robot_id"], "amr_1", profile, run)]
    all_robot_ids = [cfg["robot_id"], *cfg.get("peer_robot_ids", [])]
    for index, spec in enumerate(peers, start=2):
        robot_id = spec["robot_id"]
        amr = f"amr_{index}"
        base = out / "peers" / robot_id
        peer_profile, peer_run = base / "profile", base / "run"
        shutil.copytree(profile, peer_profile)
        peer_run.mkdir()
        shutil.copyfile(run / "map.yaml", peer_run / "map.yaml")
        # 지도·도킹·자세 기준은 공유하고, 상태 토픽과 작업 서버, 시간 발행 책임만 로봇별로 구분합니다.
        peer_cfg = dict(cfg, **spec, test_robot_peers=[], publish_clock=False,
                        peer_robot_ids=[other for other in all_robot_ids if other != robot_id])
        peer_cfg["backend"] = dict(cfg["backend"], action_name=f"/fabflow/{amr}/run_job",
                                   arm_stow_status_topic=f"/fabflow/{amr}/arm/status")
        (peer_profile / "config/smoke.json").write_text(json.dumps(peer_cfg, indent=2, ensure_ascii=False))
        robots.append((robot_id, amr, peer_profile, peer_run))
    fleet_readiness = validate_fleet_inputs(TEAM, cfg, arm_file, a.fab_tool_ports, a.fleet_stations) if fleet_runtime else {}
    readiness=dict(scope='preparation_only_no_arm_or_CV',scene=cfg['scene'],missing_work_references=[s['station_id']for s in cfg['stations']if s.get('arm') and s['station_id']not in cfg.get('work_references',{})],agreed_travel_posture=bool(cfg.get('agreed_travel_posture')))
    readiness.update(fleet_readiness)
    readiness['robots'] = [amr for _, amr, _, _ in robots]
    readiness['control_bridges'] = readiness['robots'] if a.with_bridges else []
    readiness['vision_workers'] = 1 if a.shared_vision else len(robots)
    readiness['vision_method'] = a.method
    readiness['gui'] = a.gui
    readiness['wrist_on_demand'] = a.wrist_on_demand
    readiness["integration"] = scenario.name
    readiness["navigation"] = "fbr_nav" if second_integration else "nav2"
    if second_default_posture:
        readiness["arm_plans_retained_for_dock_geometry"] = retained_arm_plans
    isaac_entrypoint = scenario / "isaac/integrated_main.py"
    readiness["isaac_entrypoint"] = str(isaac_entrypoint)
    (out/'integration_readiness.json').write_text(json.dumps(readiness,indent=2))
    if a.prepare_only:
        print(json.dumps(readiness,indent=2));return 0
    if readiness['missing_work_references'] or not readiness['agreed_travel_posture']:p.error('Confirmed root work references and agreed travel posture required;see integration_readiness.json')
    if not (ISAAC / "python.sh").is_file():p.error("Isaac Sim missing; set FAB_ISAAC_SIM to its installation")
    if not a.vision_python.is_file():p.error('Existing vision Python missing;provide --vision-python from CV owner')
    if subprocess.run([*JOB_ROS, "--check"]).returncode:
        p.error("Python fab_interfaces overlay를 확인하세요.")
    vdir = run / "vision"
    vision_dirs = [vdir if a.shared_vision or amr == "amr_1" else run / f"vision_{robot_id}"
                   for robot_id, amr, _, _ in robots]
    for directory in dict.fromkeys(vision_dirs):
        directory.mkdir()

    env = os.environ.copy()
    env.pop("ROS_DISCOVERY_SERVER", None)
    # 주행 판단을 다른 노트북에서 (semi_fab 2026-12-17): FAB_SPLIT_NAV=remote 이면 주행 프로그램을 여기서 안 띄우고, ROS 를 같은 망까지 엶.
    # 다른 노트북에서는 distributed/laptop_nav.sh 를 먼저 켜 둠 (docs/노트북_분리_안내.md)
    split_nav = os.environ.get("FAB_SPLIT_NAV", "local") == "remote"
    dds_range = os.environ.get("FAB_DDS_RANGE") or ("SUBNET" if split_nav else "LOCALHOST")
    env.update(ROS_DOMAIN_ID=str(a.domain_id), ROS_AUTOMATIC_DISCOVERY_RANGE=dds_range, RMW_IMPLEMENTATION="rmw_fastrtps_cpp",
               AMR_RUN_DIR=str(run), PYTHONUNBUFFERED="1", PYTHONDONTWRITEBYTECODE="1", ROS_LOG_DIR=str(run / "ros_logs"),
               FASTDDS_BUILTIN_TRANSPORTS="UDPv4")
    simenv = env.copy()
    for k in ["AMENT_PREFIX_PATH", "CMAKE_PREFIX_PATH", "COLCON_PREFIX_PATH", "PYTHONPATH", "LD_LIBRARY_PATH", "PYTHONHOME"]:
        simenv.pop(k, None)
    simenv.update(ROS_DISTRO="jazzy", LD_LIBRARY_PATH=str(ISAAC / "exts/isaacsim.ros2.bridge/jazzy/lib"))
    if fleet_runtime:
        simenv["FAB_STATION_TABLE_SHA256"] = hashlib.sha256(a.fleet_stations.read_bytes()).hexdigest()
    if second_integration and a.gui and a.follow:
        simenv["FAB_FOLLOW"] = "1"
    procs, handles = [], []

    def start(name, cmd, e, cwd=None, log_dir=run):
        h = (log_dir / f"{name}.log").open("w")
        handles.append(h)
        pr = subprocess.Popen(cmd, env=e, stdout=h, stderr=subprocess.STDOUT, start_new_session=True, cwd=cwd)
        procs.append(pr)
        return pr

    try:
        vision_workers = []
        vision_robots = robots[:1] if a.shared_vision else robots
        for (_, _, _, robot_run), directory in zip(vision_robots, vision_dirs):
            vision_workers.append(start("vision", [str(a.vision_python), str(VISION / "tools/pod_bench/vision_server.py"),
                                                   "--weights", str(VISION / a.weights), "--dir", str(directory), "--warm", a.method],
                                        dict(env, ROS_LOG_DIR=str(robot_run / "ros_logs")), cwd=SEMI, log_dir=robot_run))
        load_servers = []
        for _, amr, _, robot_run in robots:
            robot_env = dict(env, ROS_LOG_DIR=str(robot_run / "ros_logs"))
            load_servers.append(start("load_server", [*JOB_ROS, "/usr/bin/python3", "-B",
                                                       str(TEAM / "src/manipulation/load_server.py"), "--amr", amr],
                                      robot_env, log_dir=robot_run))
        sim_args = [str(ISAAC / "python.sh"), "-B", str(isaac_entrypoint), "--ros", "--team-root", str(TEAM),
                    "--run-dir", str(run), "--control-profile", str(profile / "control.json"),
                    "--arm-stations", str(profile / "arm_stations.json"), "--vision-dir", str(vdir), "--arm-log", str(run / "arm.log"), "--method", a.method]
        for arg, path in (("--scene", a.scene), ("--fab-tool-ports", a.fab_tool_ports),
                          ("--fab-fleet-stations", a.fleet_stations if fleet_runtime else None)):
            if path:
                sim_args += [arg, str(path.resolve())]
        if a.slot_check:
            sim_args.append("--slot-check")
        if second_integration:
            peer_args = [
                f"{robot_id}:{spec['robot_prim']}:{amr}:{directory}"
                for spec, (robot_id, amr, _, _), directory in zip(peers, robots[1:], vision_dirs[1:], strict=True)
            ]
            sim_args.extend(("--peers", ";".join(peer_args)))
        elif a.shared_vision:
            sim_args.append("--shared-vision")
        if a.wrist_on_demand:
            sim_args.append("--wrist-on-demand")
        for k, v in (("--survey", a.survey), ("--shot-poses", a.shot_poses)):
            if v:
                sim_args += [k, str(Path(v).resolve())]
        if cfg.get("physics_candidate"):
            sim_args += ["--physics-candidate", cfg["physics_candidate"]]
        if a.gui:
            sim_args += ["--gui"] + (["--follow-camera"] if a.follow else [])   # 따라가기 카메라는 화면을 매 프레임 덮어써서 기본 끔
        sim = start("isaac", sim_args, simenv, cwd=scenario)
        observed = run / "asset_physics.jsonl"
        deadline = time.monotonic() + 240
        while time.monotonic() < deadline:
            if sim.poll() is not None:
                raise RuntimeError("Isaac 이 첫 관측 전에 끝남 (run/isaac.log)")
            if observed.exists() and observed.stat().st_size > 0:
                break
            time.sleep(0.2)
        else:
            raise RuntimeError("Isaac 첫 관측 시간 초과")
        navigators = []
        executors = []
        ros_command = ["bash", "-c", 'source /opt/ros/jazzy/setup.bash\nexec "$@"', "ros"]
        if second_integration:
            fbr = scenario / "integration/fbr_nav_dual.py"
            nav_map = scenario / "integration/fleet/nav_map_dual.json"
            if split_nav:
                (run / "nav_remote.json").write_text(json.dumps({
                    "run": run.parent.name + "@" + str(int(time.time())), "domain": a.domain_id, "range": dds_range, "robots": list(all_robot_ids),
                    "switches": {k: v for k, v in sorted(env.items()) if k.startswith(("FAB_", "FBR_")) and "/" not in v}}, ensure_ascii=False, indent=1))
                # 설정을 토픽(/fabflow/nav_config)으로 알림 -> 주행 노트북의 nav_remote_runner.py 가 같은 스위치로 주행 프로그램을 띄움
                navigators.append(start("fbr_nav", [*ros_command, "/usr/bin/python3", "-B", str(scenario / "distributed/nav_config_pub.py"),
                                                    "--file", str(run / "nav_remote.json")], env))
            else:
                navigators.append(start(
                    "fbr_nav", [*ros_command, "/usr/bin/python3", "-B", str(fbr),
                                "--team-root", str(TEAM), "--map", str(nav_map),
                                "--robots", *all_robot_ids], env,
                ))
        for robot_id, amr, robot_profile, robot_run in robots:
            robot_env = dict(env, AMR_RUN_DIR=str(robot_run), ROS_LOG_DIR=str(robot_run / "ros_logs"))
            if not second_integration:
                navigators.append(start("nav2", [*ros_command, "ros2", "launch", str(robot_profile / "navigation.launch.py")],
                                        robot_env, log_dir=robot_run))
            start("observer", [*ros_command, "python3", "-B", str(robot_profile / "observe.py"),
                                     "--run-dir", str(robot_run)], robot_env, log_dir=robot_run)
            start("nav_trace", [*ros_command, "python3", "-B", str(NAV / "tests/trace_navigation.py"),
                                      str(robot_run)], robot_env, log_dir=robot_run)
            check = start("tf_readiness", [*ros_command, "python3", "-B",
                                                  str(NAV / "tests/wait_for_tf.py"), robot_id], robot_env, log_dir=robot_run)
            if check.wait(timeout=30) != 0:
                raise RuntimeError(f"{amr} TF 준비 안 됨")
            if fleet_runtime:
                command = [str(robot_profile / "executor.py"), "--run-dir", str(robot_run), "--backend"]
            else:
                command = [str(SEMI / "integration/executor_load.py"), "--run-dir", str(robot_run),
                           "--profile", str(robot_profile)]
            executors.append(start("executor", [*JOB_ROS, "/usr/bin/python3", "-B", *command], robot_env, log_dir=robot_run))
        bridges = []
        if a.with_bridges:
            wait_flags = ["--with-wait"] if cfg.get("normal_planner_wait", {}).get("enabled") else []
            readiness_cmd = [*ros_command, "python3", "-B", str(NAV / "tests/wait_for_nav2.py"),
                             *wait_flags, *all_robot_ids]
            if start("nav2_readiness", readiness_cmd, env).wait(timeout=30) != 0:
                raise RuntimeError("주행 서버가 준비되지 않아 관제 브리지를 시작하지 못했습니다.")
            configured_amrs = ",".join(amr for _, amr, _, _ in robots)
            for _, amr, _, robot_run in robots:
                bridge_env = dict(env, FAB_FLEET="1", FAB_AMRS=configured_amrs, FAB_BRIDGE_AMRS=amr,
                                  FAB_PUBLISH_STATE="1" if amr == "amr_1" else "0",
                                  ROS_LOG_DIR=str(robot_run / "ros_logs"))
                bridges.append(start("bridge", ["bash", str(TEAM / "run/bridge.sh")], bridge_env, log_dir=robot_run))
        deadline = time.monotonic() + cfg["wall_watchdog_s"]
        while all(exe.poll() is None for exe in executors) and time.monotonic() < deadline:
            if sim.poll() is not None or any(child.poll() is not None
                                              for child in navigators + bridges + vision_workers + load_servers):
                break
            time.sleep(0.5)
        if all(exe.poll() is not None for exe in executors):
            try:
                sim.wait(timeout=15)
            except subprocess.TimeoutExpired:
                pass
        summary = dict(output=str(out), isaac_exit=sim.poll(),
                       executor_exit=executors[0].poll(), nav2_exit=navigators[0].poll(),
                       robots={amr: dict(executor_exit=exe.poll(),
                                         nav2_exit=navigators[0 if second_integration else index].poll())
                               for index, ((_, amr, _, _), exe) in enumerate(zip(robots, executors, strict=True))})
        (out / "process_result.json").write_text(json.dumps(summary, indent=2))
        print(json.dumps(summary, indent=2))
        return 0 if all(exe.poll() == 0 for exe in executors) and sim.poll() == 0 and all(
            nav.poll() in (None, 0) for nav in navigators) else 1
    finally:
        for directory in dict.fromkeys(vision_dirs):
            (directory / "stop").write_text("stop")
        for pr in reversed(procs):
            if pr.poll() is None:
                os.killpg(pr.pid, signal.SIGINT)
        for pr in procs:
            try:
                pr.wait(timeout=15)
            except subprocess.TimeoutExpired:
                os.killpg(pr.pid, signal.SIGKILL)
                pr.wait()
        for h in handles:
            h.close()


if __name__ == "__main__":
    raise SystemExit(main())
