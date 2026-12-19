"""최종 통합 Isaac 쪽 실행: Isaac + 팔 적재 서버 + 비전 + FBR 주행 + 로봇별 실행기 + AMR 관제 브리지.

예전 isaacpjt/scenarios/integration_2nd/tools/run_control_trial.py (관제 운전 기본값) 가
integration_1st/tools/run_integrated_trial.py (1차 통합 런처) 를 불러 쓰던 것을 한곳으로 합침.
1차 통합 전용 분기(Nav2 실행, executor_load 시험)는 뺐고, 2차 통합 관제 운전에서 하던 일은 순서 · 값 그대로.

    python3 -B src/fab_run/fleet.py --output DIR --trial T --arm-stations A --fab-tool-ports P --fleet-stations S [--gui] ...
(보통은 ros2 launch launch/fab.launch.py role:=isaac 가 src/fab_run/cli.py 를 거쳐 부름)
"""

import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import pickle
import shutil
import signal
import subprocess
import sys
import tempfile
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from fab_run import env as fenv  # noqa: E402

TEAM = fenv.REPO
SCENARIO = TEAM / "isaacpjt/scenarios/integration_2nd"
NAV = TEAM / "src/navigation"
PROFILE_SRC = NAV / "tests/nav_profile"
VISION = TEAM / "src/vision/pod_vision"
from fab_run.trial import PLANS as STATIONS_HOME  # noqa: E402  관제와 같은 팔 계획 폴더
ISAAC = Path(os.getenv("FAB_ISAAC_SIM", Path.home() / "isaacsim"))
sys.path.insert(0, str(NAV / "scripts"))
from drive_contract import effective_configuration, load_runtime  # noqa: E402
from scene_contract import resolve_scene  # noqa: E402
from fleet_integration import configure_fleet, validate_fleet_inputs  # noqa: E402

NEW_POSTURE_DEG = [-180.0, -90.0, -90.0, 90.0, -90.0, 0.0]
SECOND_TRAVEL_DEG = (-180., -90., -90., 90., -90., 0.)
ARM_JOINTS = ["arm_shoulder_pan_joint", "arm_shoulder_lift_joint", "arm_elbow_joint",
              "arm_wrist_1_joint", "arm_wrist_2_joint", "arm_wrist_3_joint"]
# 관제 운전 기본값 (예전 run_control_trial.py DEFAULTS). 이미 환경 변수로 준 값은 그대로 둠.
# PYTHONUTF8: 터미널 언어 설정이 없는 곳에서 Isaac 파이썬이 한글 결과 파일을 ASCII 로 읽어 싣기가 실패함 (ctl_four3, 2026-12-16)
# FAB_EST_Z=nominal: 비전 높이가 4.8 mm 낮게 나와 넣는 길이 선반에 닿는 것으로 판정됨 (ctl_four5 ~ 7)
# FAB_ARM_STILL_K=2: 1.5 m/s 주행 중 접어 둔 팔 관절 속도 0.0101 ~ 0.0104 로 주행 허가가 꺼짐 -> 주행 중 판정 0.02
# FAB_HOLO_CLEAR · CURVE · PLAN_BODY: 12-17 demo_1217_011306 amr_2 가 tool3 모서리에 받음 -> 미리 줄이기 + 차체 길 검사
# FAB_COLOR: Pod 를 미완 주황 · 완성 초록으로 (가중치 pod_color_v1 이 이 색으로 학습됨)
DEFAULTS = dict(PYTHONUTF8="1", FAB_EST_Z="nominal", FAB_ARM_STILL_K="2",
                FAB_FABRIC="1", FAB_RENDER_HZ="30", FAB_CAM_SHOT_ONLY="1", FAB_NAV_HOLO="1", FAB_CARRY_LAZY="1",
                FAB_SPIN_TAKE="16", FAB_AMR_CAM_GATE="0", FAB_RENDER_NEED="1",
                FAB_AMR_CAMS="all", FAB_AMR_CAM_STREAMS="depth", FAB_AMR_CAM_RES="320x180", FAB_AMR_CAM_HZ="10", FAB_AMR_CAM_PUB="1",
                FAB_HOLO_BRAKE="1", FAB_HOLO_PRETURN="1", FBR_HOLO_TURN_NEAR="7",
                FAB_HOLO_CLEAR="1", FAB_HOLO_CURVE="1", FAB_PLAN_BODY="1",
                FAB_COLOR="1")


def parser():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--output", type=Path, required=True)
    p.add_argument("--domain-id", type=int, default=178)
    p.add_argument("--trial", type=Path, required=True)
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
    p.add_argument("--prepare-only", action="store_true", help="Write the existing integration profile only;no children,arm or CV")
    p.add_argument("--travel-posture-file", type=Path, help="Agreed six-joint posture JSON with source")
    p.add_argument("--vision-python", type=Path, default=Path(os.getenv("FAB_VISION_PYTHON", VISION / ".venv_vision/bin/python")))
    p.add_argument("--scene", type=Path, help="Optional future combined scene wrapper")
    p.add_argument("--environment", type=Path, help="Environment USD; fleet default is fab_practice_sector_dual.usd")
    p.add_argument("--map-yaml", type=Path)
    p.add_argument("--arm-stations", type=Path, required=True)
    p.add_argument("--fleet-stations", type=Path, default=os.getenv("FAB_STATIONS") or os.getenv("FAB_MIRROR_STATIONS"),
                   help="Same verified station table as fleet API")
    p.add_argument("--fab-tool-ports", type=Path, required=True, help="Verified dual equipment/arm port bindings JSON")
    return p


# ---------------------------------------------------------------- 관제 운전 입력 다듬기 (예전 run_control_trial.py)

def scratch_dir(prefix):
    return Path(tempfile.mkdtemp(prefix=prefix))


def check_stations(data):
    """정차 좌표와 팔 계획(robot_pose)이 같은지 확인만 한다 (예전 realign_stations 는 여기서 좌표를 고쳐 썼음).
    관제와 Isaac 이 같은 시험표(src/fab_run/trial.py PLANS)를 쓰므로 다르면 시험표를 잘못 만든 것 -> 멈춤."""
    wrong = []
    for st in data.get("stations", []):
        file = STATIONS_HOME / f"{(st.get('arm') or {}).get('station', '')}_tb.pkl"
        if not file.is_file() or "dock" not in st:
            continue
        x, y, yaw = (float(v) for v in pickle.loads(file.read_bytes())["robot_pose"][:3])
        old = st["dock"]
        if math.dist((x, y), old[:2]) >= 1e-3 or abs((yaw - old[2] + math.pi) % (2 * math.pi) - math.pi) >= 1e-3:
            wrong.append(f"{st['station_id']}: 시험표 {[round(v, 3) for v in old]} / 팔 계획 {file.name} {[round(v, 3) for v in (x, y, yaw)]}")
    if wrong:
        raise SystemExit("정차 좌표가 팔 계획과 다릅니다 (관제 · Isaac 같은 정차표 필요):\n  " + "\n  ".join(wrong))


def control_trial(a):
    """시험표 사본: 위치 나이 한도(FAB_POSE_AGE) · 운전 시간(FAB_CTL_RUN_S) · 속도 감시 끄기(FAB_CTL_SPEED) · 정차 맞춤."""
    age = float(os.environ.get("FAB_POSE_AGE", "1.0") or 0)
    data = json.loads(Path(a.trial).read_text())
    if age > 0:
        data["max_pose_age_s"] = max(age, float(data.get("max_pose_age_s", 0) or 0))
    run_s = float(os.environ.get("FAB_CTL_RUN_S", "36000") or 0)
    if run_s > 0:
        was = (data.get("timeout_sim_s"), (data.get("reservation") or {}).get("valid_until_sim_s"))
        data["timeout_sim_s"] = max(run_s, float(data.get("timeout_sim_s", 0) or 0))
        if isinstance(data.get("reservation"), dict):
            data["reservation"]["valid_until_sim_s"] = max(run_s + 50, float(data["reservation"].get("valid_until_sim_s", 0) or 0))
        print(f"[2차 통합] 운전 시간 한도 {was} -> {data['timeout_sim_s']} s", flush=True)
    # FBR 이 감속 · 회피를 직접 하므로 시운전용 속도 한도 · Nav2 재계획 기다리는 속도 감시를 빼고 에셋 한도로 (ctl_auto2 · 3). FAB_CTL_SPEED=0 이면 그대로
    if os.environ.get("FAB_CTL_SPEED", "1") != "0":
        data.pop("mecanum_limits", None)
        data["navigation_speed_control"] = {}
        data["right_hand_preference"] = {}
        dock = data.setdefault("dock_control", {})
        dock["max_linear_mps"] = float(os.environ.get("FAB_DOCK_V", "0.12"))
    check_stations(data)
    file = scratch_dir("fab-second-trial-") / Path(a.trial).name
    file.write_text(json.dumps(data, indent=2))
    a.trial = file


def control_inputs(a):
    """예전 apply_second_integration_defaults(): 기본 환경 변수 · 시험표 사본 · 새 주행 자세 · 팔 계획 경로(stations_dual_home)."""
    for key, value in DEFAULTS.items():
        os.environ.setdefault(key, value)
    control_trial(a)
    if os.environ.get("FAB_Q_DRIVE", "") == "old":
        os.environ.pop("FAB_Q_DRIVE")
        return
    os.environ.setdefault("FAB_Q_DRIVE", ",".join(f"{v:g}" for v in NEW_POSTURE_DEG))
    posture = [float(v) for v in os.environ["FAB_Q_DRIVE"].split(",")]
    scratch = scratch_dir("fab-second-control-")
    if a.travel_posture_file is None:
        file = scratch / "travel_posture.json"
        file.write_text(json.dumps(dict(joint_names=ARM_JOINTS, positions_rad=[math.radians(v) for v in posture],
                                        source="integration_2nd new travel posture (FAB_Q_DRIVE)")))
        a.travel_posture_file = file
    if STATIONS_HOME.is_dir():
        # 시험표를 직접 준 실행(--given-inputs, 예전 정차표를 준 run/auto_fleet.sh)은 팔 계획 경로가 다른 폴더일 수 있어
        # 같은 이름의 2차 통합 계획으로 바꿔 끼움. 새로 만든 시험표(trial.py)는 이미 이 폴더라 바뀌는 것이 없음
        def remap(value):
            if isinstance(value, dict):
                return {k: remap(v) for k, v in value.items()}
            if isinstance(value, list):
                return [remap(v) for v in value]
            if isinstance(value, str) and value.endswith(".pkl") and (STATIONS_HOME / Path(value).name).is_file():
                return str(STATIONS_HOME / Path(value).name)
            return value
        file = scratch / "arm_stations.json"
        file.write_text(json.dumps(remap(json.loads(Path(a.arm_stations).read_text())), indent=2))
        a.arm_stations = file
        print(f"[2차 통합] 관제 운전: 새 주행 자세 {posture}, 팔 계획 {STATIONS_HOME}", flush=True)


def control_executor():
    """관제 운전 주행 실행기: 2차 통합 것(integration/executor_ctl.py, 팀 실행기 상속). FAB_CTL_EXECUTOR=team 이면 팀 실행기 그대로."""
    if os.environ.get("FAB_CTL_EXECUTOR", "mine") == "team":
        return None
    os.environ["FAB_INTEGRATION_DIR"] = str(SCENARIO / "integration")
    return SCENARIO / "integration/executor_ctl.py"


# ---------------------------------------------------------------- 실행 폴더 · 설정 (예전 run_integrated_trial.py, 2차 통합 분기)

def write_profile(profile, executor):
    """팀 주행 실행기 파일을 실행 폴더로 복사. 관제 운전 실행기를 쓰면 팀 것은 team_executor.py, 그 자리에 executor_ctl.py."""
    for name in ["executor.py", "safety.py", "device_job_server.py", "dock_obstacle_guard.py", "observe.py",
                 "navigation.launch.py", "navigation_speed_guard.py", "right_hand_preference.py", "config/navigation.xml", "config/navigation_wait.xml"]:
        if (PROFILE_SRC / name).exists():
            if name == "executor.py" and executor is not None:
                shutil.copyfile(PROFILE_SRC / name, profile / "team_executor.py")
                print(f"[2차 통합] 관제용 주행 실행기: {executor}", flush=True)
                shutil.copyfile(executor, profile / name)
            else:
                shutil.copyfile(PROFILE_SRC / name, profile / name)
    shutil.copyfile(NAV / "scripts/navigation_bridge.py", profile / "bridge.py")
    if (NAV / "scripts/motion_limiter.py").exists():
        shutil.copyfile(NAV / "scripts/motion_limiter.py", profile / "motion_limiter.py")
    shutil.copyfile(NAV / "scripts/drive_contract.py", profile / "drive_contract.py")


def second_arm_plans(arm_file, plan_dir):
    arms = json.loads(arm_file.read_text())
    retained = []
    for name, arm in arms.items():
        original = Path(arm["pkl"])
        updated = (plan_dir / original.name).resolve(strict=True)
        original_pose = pickle.loads(original.read_bytes())["robot_pose"]
        updated_pose = pickle.loads(updated.read_bytes())["robot_pose"]
        if not all(math.isclose(x, y, rel_tol=0., abs_tol=1e-6) for x, y in zip(original_pose, updated_pose, strict=True)):
            retained.append(name)       # 관제 · 주행은 원래 도킹을 쓰고, 팔 계획이 측정 관절에서 새 자세로 오감
            continue
        arm["pkl"] = str(updated)
        arm["templates"] = {slot: str((plan_dir / Path(path).name).resolve(strict=True))
                            for slot, path in arm.get("templates", {}).items()}
    return arms, retained


def main(argv=None):
    p = parser()
    a = p.parse_args(argv)
    if a.scene and a.environment:
        p.error("Use --scene or --environment, not both")
    executor = control_executor()
    control_inputs(a)
    for selected in (a.scene, a.environment, a.map_yaml, a.arm_stations, a.fab_tool_ports, a.fleet_stations):
        if selected and not Path(selected).is_file():
            p.error("Input file missing: " + str(selected))
    if not Path(a.trial).is_file():
        p.error("Trial file missing: " + str(a.trial))
    out = a.output.resolve()
    out.mkdir(parents=True, exist_ok=False)
    profile, run = out / "profile", out / "run"
    (profile / "config").mkdir(parents=True)
    run.mkdir()
    write_profile(profile, executor)
    cfg = json.loads((PROFILE_SRC / "config/smoke.json").read_text())
    cfg.update(status="integrated_arm_load_trial", base="actual_FABMOVER_with_arm_executor", wheel_separation_m=.48,
               footprint_m=[[.587, .370], [.587, -.370], [-1.192, -.370], [-1.192, .370]])
    model = json.loads((TEAM / "isaacpjt/amr_arm/config/robot.json").read_text())
    base_profile = "mecanum_local_ports.json" if model["base"]["drive"] == "mecanum_4wd" else "empty_robot_ports.json"
    team = json.loads((NAV / "tests/config" / base_profile).read_text())       # 팀 최신 정면 도킹 설정 (정차 목록 · 정차 대조표만 뺌)
    for k in ("stations", "station_catalog", "status", "docking_scope"):
        team.pop(k, None)
    cfg.update(team)
    cfg.update({k: v for k, v in json.loads(Path(a.trial).read_text()).items() if not k.startswith("_")})
    cfg = configure_fleet(TEAM, cfg, a, True)
    cfg.setdefault("dock_control", {}).setdefault("fine_position_m", .05)
    cfg.setdefault("navigation_speed_control", {})["resume_source"] = "fbr"
    cfg["navigation_backend"] = "fbr"          # 실행기는 FBR 주행 노드의 FbrGoto 작업으로 이동 목표 · 취소를 보냄 (Nav2 액션 아님)
    cfg["right_hand_preference"] = {}
    peers = cfg.get("test_robot_peers", [])
    if peers and model["base"]["drive"] != "mecanum_4wd":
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
    second_default_posture = a.travel_posture_file is None
    if a.travel_posture_file:
        cfg["agreed_travel_posture"] = json.loads(Path(a.travel_posture_file).read_text())
    if second_default_posture:
        cfg["agreed_travel_posture"] = dict(joint_names=model["arm"]["joint_names"],
                                             positions_rad=[math.radians(q) for q in SECOND_TRAVEL_DEG],
                                             source="integration_2nd stations_dual_home")
    _, cfg = effective_configuration(TEAM / "isaacpjt/amr_arm", cfg)
    cfg["scene"] = resolve_scene(TEAM, cfg)
    load_runtime(cfg["asset_runtime"]["root"])
    frozen = out / "runtime_source_snapshot"
    (frozen / "runtime").mkdir(parents=True)
    (frozen / "config").mkdir()
    source = Path(cfg["asset_runtime"]["root"])
    for file in (source / "runtime").glob("*.py"):
        shutil.copyfile(file, frozen / "runtime" / file.name)
    shutil.copyfile(source / "config/robot.json", frozen / "config/robot.json")
    cfg["asset_runtime"].update(upstream_root=str(source), root=str(frozen), source_snapshot=True)
    (out / "runtime_source_hashes.json").write_text(json.dumps({str(f.relative_to(frozen)): hashlib.sha256(f.read_bytes()).hexdigest()
                                                               for f in frozen.rglob("*") if f.is_file()}, indent=2))
    cfg["wall_watchdog_s"] = cfg["timeout_sim_s"] * 2 + 60
    (profile / "control.json").write_text(json.dumps(cfg["isaac_command_profile"], indent=2))
    (profile / "config/smoke.json").write_text(json.dumps(cfg, indent=2, ensure_ascii=False))
    import yaml
    map_path = Path(cfg["scene"]["map_yaml"])
    map_spec = yaml.safe_load(map_path.read_text())
    map_spec["image"] = str((map_path.parent / map_spec["image"]).resolve(strict=True))
    (run / "map.yaml").write_text(yaml.safe_dump(map_spec))
    arm_file = profile / "arm_stations.json"
    retained_arm_plans = []
    if second_default_posture:
        arms, retained_arm_plans = second_arm_plans(Path(a.arm_stations), STATIONS_HOME)
        arm_file.write_text(json.dumps(arms, indent=2))
    else:
        shutil.copyfile(a.arm_stations, arm_file)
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
    fleet_stations = Path(a.fleet_stations)
    fleet_readiness = validate_fleet_inputs(TEAM, cfg, arm_file, a.fab_tool_ports, fleet_stations)
    readiness = dict(scope="preparation_only_no_arm_or_CV", scene=cfg["scene"],
                     missing_work_references=[s["station_id"] for s in cfg["stations"]
                                              if s.get("arm") and s["station_id"] not in cfg.get("work_references", {})],
                     agreed_travel_posture=bool(cfg.get("agreed_travel_posture")))
    readiness.update(fleet_readiness)
    readiness["robots"] = [amr for _, amr, _, _ in robots]
    readiness["control_bridges"] = readiness["robots"] if a.with_bridges else []
    readiness["vision_workers"] = 1 if a.shared_vision else len(robots)
    readiness["vision_method"] = a.method
    readiness["gui"] = a.gui
    readiness["wrist_on_demand"] = a.wrist_on_demand
    readiness["integration"] = SCENARIO.name
    readiness["navigation"] = "fbr_nav"
    readiness["arm_plans_retained_for_dock_geometry"] = retained_arm_plans if second_default_posture else []
    if not second_default_posture:
        readiness.pop("arm_plans_retained_for_dock_geometry")
    isaac_entrypoint = SCENARIO / "isaac/integrated_main.py"
    readiness["isaac_entrypoint"] = str(isaac_entrypoint)
    (out / "integration_readiness.json").write_text(json.dumps(readiness, indent=2))
    if a.prepare_only:
        print(json.dumps(readiness, indent=2))
        return 0
    if readiness["missing_work_references"] or not readiness["agreed_travel_posture"]:
        p.error("Confirmed root work references and agreed travel posture required;see integration_readiness.json")
    if not (ISAAC / "python.sh").is_file():
        p.error("Isaac Sim missing; set FAB_ISAAC_SIM to its installation")
    if not a.vision_python.is_file():
        p.error("Existing vision Python missing;provide --vision-python from CV owner")
    job_env = fenv.overlay_env()           # 예전 run/job_ros.sh (--check 포함)
    return run_children(a, out, run, cfg, robots, peers, all_robot_ids, isaac_entrypoint, fleet_stations, job_env)


def run_children(a, out, run, cfg, robots, peers, all_robot_ids, isaac_entrypoint, fleet_stations, job_env):
    vdir = run / "vision"
    vision_dirs = [vdir if a.shared_vision or amr == "amr_1" else run / f"vision_{robot_id}" for robot_id, amr, _, _ in robots]
    for directory in dict.fromkeys(vision_dirs):
        directory.mkdir()
    env = os.environ.copy()
    env.pop("ROS_DISCOVERY_SERVER", None)
    # 주행 판단을 다른 노트북에서: FAB_SPLIT_NAV=remote 이면 주행을 여기서 안 띄우고 ROS 를 같은 망까지 엶 (AI 노트북은 role:=ai)
    split_nav = os.environ.get("FAB_SPLIT_NAV", "local") == "remote"
    dds_range = os.environ.get("FAB_DDS_RANGE") or ("SUBNET" if split_nav else "LOCALHOST")
    common = dict(ROS_DOMAIN_ID=str(a.domain_id), ROS_AUTOMATIC_DISCOVERY_RANGE=dds_range, RMW_IMPLEMENTATION="rmw_fastrtps_cpp",
                  AMR_RUN_DIR=str(run), PYTHONUNBUFFERED="1", PYTHONDONTWRITEBYTECODE="1", ROS_LOG_DIR=str(run / "ros_logs"),
                  FASTDDS_BUILTIN_TRANSPORTS="UDPv4")
    env.update(common)
    job_env = {k: v for k, v in job_env.items() if k != "ROS_DISCOVERY_SERVER"}
    job_env.update({k: v for k, v in env.items() if k.startswith(("FAB_", "FBR_")) or k in common or k == "PYTHONUTF8"})
    ros = {k: v for k, v in fenv.ros_env(env).items() if k != "ROS_DISCOVERY_SERVER"}
    ros.update(common)
    # FBR 주행 노드 · 준비 확인은 FbrGoto 작업(fab_interfaces)을 쓰므로 overlay 를 읽은 환경 + 이 실행의 스위치
    nav_env = {k: v for k, v in fenv.overlay_env(env, check=False).items() if k != "ROS_DISCOVERY_SERVER"}
    nav_env.update(common)
    simenv = env.copy()
    for k in ["AMENT_PREFIX_PATH", "CMAKE_PREFIX_PATH", "COLCON_PREFIX_PATH", "PYTHONPATH", "LD_LIBRARY_PATH", "PYTHONHOME"]:
        simenv.pop(k, None)
    simenv.update(ROS_DISTRO="jazzy", LD_LIBRARY_PATH=str(ISAAC / "exts/isaacsim.ros2.bridge/jazzy/lib"))
    simenv["FAB_STATION_TABLE_SHA256"] = hashlib.sha256(fleet_stations.read_bytes()).hexdigest()
    if a.gui and a.follow:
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
                                        dict(env, ROS_LOG_DIR=str(robot_run / "ros_logs")), cwd=TEAM / "isaacpjt/scenarios/integration_1st",
                                        log_dir=robot_run))
        load_servers = []
        for _, amr, _, robot_run in robots:
            load_servers.append(start("load_server", ["/usr/bin/python3", "-B", str(TEAM / "src/manipulation/load_server.py"), "--amr", amr],
                                      dict(job_env, ROS_LOG_DIR=str(robot_run / "ros_logs")), log_dir=robot_run))
        sim_args = [str(ISAAC / "python.sh"), "-B", str(isaac_entrypoint), "--ros", "--team-root", str(TEAM),
                    "--run-dir", str(run), "--control-profile", str(robots[0][2] / "control.json"),
                    "--arm-stations", str(robots[0][2] / "arm_stations.json"), "--vision-dir", str(vdir), "--arm-log", str(run / "arm.log"),
                    "--method", a.method]
        for arg, path in (("--scene", a.scene), ("--fab-tool-ports", a.fab_tool_ports), ("--fab-fleet-stations", fleet_stations)):
            if path:
                sim_args += [arg, str(Path(path).resolve())]
        if a.slot_check:
            sim_args.append("--slot-check")
        sim_args.extend(("--peers", ";".join(f"{robot_id}:{spec['robot_prim']}:{amr}:{directory}"
                                             for spec, (robot_id, amr, _, _), directory in zip(peers, robots[1:], vision_dirs[1:], strict=True))))
        if a.wrist_on_demand:
            sim_args.append("--wrist-on-demand")
        for k, v in (("--survey", a.survey), ("--shot-poses", a.shot_poses)):
            if v:
                sim_args += [k, str(Path(v).resolve())]
        if cfg.get("physics_candidate"):
            sim_args += ["--physics-candidate", cfg["physics_candidate"]]
        if a.gui:
            sim_args += ["--gui"] + (["--follow-camera"] if a.follow else [])   # 따라가기 카메라는 화면을 매 프레임 덮어써서 기본 끔
        sim = start("isaac", sim_args, simenv, cwd=SCENARIO)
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
        if split_nav:
            (run / "nav_remote.json").write_text(json.dumps({
                "run": run.parent.name + "@" + str(int(time.time())), "domain": a.domain_id, "range": dds_range, "robots": list(all_robot_ids),
                "switches": {k: v for k, v in sorted(env.items()) if k.startswith(("FAB_", "FBR_")) and "/" not in v}}, ensure_ascii=False, indent=1))
            # 설정을 토픽(/fabflow/nav_config)으로 알림 -> AI 노트북(role:=ai)의 nav_remote_runner.py 가 같은 스위치로 주행을 띄움
            navigators.append(start("fbr_nav", ["/usr/bin/python3", "-B", str(SCENARIO / "distributed/nav_config_pub.py"),
                                                "--file", str(run / "nav_remote.json")], ros))
        else:
            navigators.append(start("fbr_nav", ["/usr/bin/python3", "-B", str(TEAM / "src/fab_run/nav.py"),
                                                "--map", str(SCENARIO / "integration/fleet/nav_map_dual.json"),
                                                "--robots", *all_robot_ids], nav_env))
        for robot_id, amr, robot_profile, robot_run in robots:
            robot_env = dict(ros, AMR_RUN_DIR=str(robot_run), ROS_LOG_DIR=str(robot_run / "ros_logs"))
            start("observer", ["python3", "-B", str(robot_profile / "observe.py"), "--run-dir", str(robot_run)], robot_env, log_dir=robot_run)
            start("nav_trace", ["python3", "-B", str(NAV / "tests/trace_navigation.py"), str(robot_run)], robot_env, log_dir=robot_run)
            check = start("tf_readiness", ["python3", "-B", str(NAV / "tests/wait_for_tf.py"), robot_id], robot_env, log_dir=robot_run)
            if check.wait(timeout=30) != 0:
                raise RuntimeError(f"{amr} TF 준비 안 됨")
            executors.append(start("executor", ["/usr/bin/python3", "-B", str(robot_profile / "executor.py"), "--run-dir", str(robot_run), "--backend"],
                                   dict(job_env, AMR_RUN_DIR=str(robot_run), ROS_LOG_DIR=str(robot_run / "ros_logs")), log_dir=robot_run))
        bridges = []
        if a.with_bridges:
            # 예전 Nav2 lifecycle 확인(wait_for_nav2.py) 자리: FBR 이동 목표 작업 서버가 모두 보이는지
            if start("fbr_readiness", ["/usr/bin/python3", "-B", str(TEAM / "src/fab_run/wait_fbr.py"), *all_robot_ids], nav_env).wait(timeout=30) != 0:
                raise RuntimeError("주행 서버가 준비되지 않아 관제 브리지를 시작하지 못했습니다.")
            sys.path.insert(0, str(TEAM / "src"))
            from fab_run.cli import bridge_command
            configured_amrs = ",".join(amr for _, amr, _, _ in robots)
            for _, amr, _, robot_run in robots:
                bridge_env = dict(env, FAB_FLEET="1", FAB_AMRS=configured_amrs, FAB_BRIDGE_AMRS=amr,
                                  FAB_PUBLISH_STATE="1" if amr == "amr_1" else "0", ROS_LOG_DIR=str(robot_run / "ros_logs"))
                cwd, command = bridge_command(bridge_env)
                bridges.append(start("bridge", command, bridge_env, cwd=cwd, log_dir=robot_run))
        deadline = time.monotonic() + cfg["wall_watchdog_s"]
        while all(exe.poll() is None for exe in executors) and time.monotonic() < deadline:
            if sim.poll() is not None or any(child.poll() is not None for child in navigators + bridges + vision_workers + load_servers):
                break
            time.sleep(0.5)
        if all(exe.poll() is not None for exe in executors):
            try:
                sim.wait(timeout=15)
            except subprocess.TimeoutExpired:
                pass
        summary = dict(output=str(out), isaac_exit=sim.poll(), executor_exit=executors[0].poll(), nav2_exit=navigators[0].poll(),
                       robots={amr: dict(executor_exit=exe.poll(), nav2_exit=navigators[0].poll())
                               for (_, amr, _, _), exe in zip(robots, executors, strict=True)})
        (out / "process_result.json").write_text(json.dumps(summary, indent=2))
        print(json.dumps(summary, indent=2))
        return 0 if all(exe.poll() == 0 for exe in executors) and sim.poll() == 0 and all(
            nav.poll() in (None, 0) for nav in navigators) else 1
    except KeyboardInterrupt:
        print("Isaac 실행을 종료합니다.", flush=True)
        return 0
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


def interrupt_once(signum, _frame):
    # A terminal interrupt can reach both this process and ROS launch, which
    # also forwards SIGINT to its children. Let the first signal start cleanup.
    signal.signal(signum, signal.SIG_IGN)
    raise KeyboardInterrupt


if __name__ == "__main__":
    signal.signal(signal.SIGINT, interrupt_once)
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        raise SystemExit(0) from None
