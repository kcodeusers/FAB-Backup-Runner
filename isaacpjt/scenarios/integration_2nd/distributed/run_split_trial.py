"""로봇 2대 병렬 시험 런처: 새 메카넘 로봇 + 두 섹터 맵 + 색 비전(내 통합) 위에, 팀 2차 통합(PR #36)의 fbr_nav 를 Nav2 자리에 넣음

무엇을 어디서 가져왔나
  - 로봇 · 맵 · 팔 · 비전 · 놓고 집기      내 통합 (tools/run_integrated_trial.py, isaac/integrated_main.py, integration/executor_load.py)
  - 둘째 로봇 만들기 · 로봇별 입출력        팀 주행 코드 (navigation_base.py 의 test_robot_peers, peer_robot_io.py) 그대로
  - 경로 · 2대 서로 피하기 (Nav2 자리)     팀 2차 통합 src/dispatch/integ/fbr_nav_node.py (integration/fbr_nav_dual.py 로 두 섹터 지도만 바꿔 끼움)
  - 도킹 · 작업 허가 · 고정                 팀 실행기 (로봇마다 내 executor_load.py 하나씩)
팀 저장소 파일은 실행 폴더로 복사만 함.

    cd ~/workspace/semi_fab
    export FAB_COLOR=1 FAB_LAYOUT=dual FAB_SLOT_WEIGHTS=$PWD/runs/slot_color_v1/weights/yolo/weights/best.pt
    python3 tools/run_fleet_trial.py --output runs/fleet/two_1 --fleet integration/fleet/two_exchange.json --weights runs/pod_color_v1 --slot-check [--gui] [--follow]
    python3 tools/run_fleet_trial.py ... --nav nav2      (비교용: 로봇마다 팀 Nav2. LiDAR 를 안 켜면 서로를 못 봄)

결과: OUT/run (첫 로봇), OUT/peers/<로봇>/run (둘째부터) 에 각각 state.jsonl · executor.log, 팔 기록은 OUT/run/arm.log 한 곳(둘째 로봇 줄은 [amr_2] 표시)
아직 한 번도 돌려 보지 않은 코드 (2026-12-15 작성). 메카넘 전용
"""
import argparse
import json
import math
import os
import pickle
import shutil
import signal
import subprocess
import sys
import time
from pathlib import Path

SEMI = Path(__file__).resolve().parents[1]
# 노트북별로 실제로 나눠 띄우기 (2026-12-16). 기본값은 예전처럼 한 PC 에서 다 띄움
#   FAB_SPLIT_VISION=remote   손목 비전(서버 + 노드)은 다른 곳에서 distributed/laptop_vision.sh 로
#   FAB_SPLIT_SENSORS=remote  센서 받는 쪽은 다른 곳에서 distributed/laptop_sensors.sh 로
#   FAB_DDS_RANGE=SUBNET      같은 유선망의 다른 노트북과 ROS 통신 (기본 LOCALHOST = 이 PC 안에서만)
REMOTE_VISION = os.environ.get("FAB_SPLIT_VISION", "local") == "remote"
REMOTE_SENSORS = os.environ.get("FAB_SPLIT_SENSORS", "local") == "remote"
DDS_RANGE = os.environ.get("FAB_DDS_RANGE", "LOCALHOST")
HOME = Path.home()
TEAM = HOME / "workspace/FAB-Backup-Runner"
NAV = TEAM / "src/navigation"
PROFILE_SRC = NAV / "tests/nav_profile"
ISAAC = HOME / "isaacsim"
IFACE = Path(os.environ.get("FAB_IFACE", TEAM / "install"))
MODEL = json.loads((TEAM / "isaacpjt/amr_arm/config/robot.json").read_text())
COLOR = os.environ.get("FAB_COLOR", "") not in ("", "0")
# 주행 자세 기본값 = 새 자세 (2026-12-16 부터. 그전에는 tools/run_base.env 를 넣어야만 새 자세였음). 예전 자세로 돌리려면 FAB_Q_DRIVE=old
if os.environ.get("FAB_Q_DRIVE", "") == "old":
    os.environ.pop("FAB_Q_DRIVE")                           # 통합 메인은 이 값이 있으면 새 자세용 손목 표현을 씀 -> 예전 자세에서는 없어야 함
else:
    os.environ.setdefault("FAB_Q_DRIVE", "-180,-90,-90,90,-90,0")
Q_DRIVE_DEG = [125.0, -100.0, 70.1, -100.0, -90.0, 0.0]
if os.environ.get("FAB_Q_DRIVE"):                          # 주행 자세를 바꿔 보는 스위치 (도, 쉼표 6개). 예: -180,-90,-90,90,-90,0
    Q_DRIVE_DEG = [float(v) for v in os.environ["FAB_Q_DRIVE"].split(",")]


def work_reference(st, stn):
    """정류장 고정 기준 자세: 팔 계획을 만들 때 쓴 차체 자리 (run_integrated_trial.py 와 같은 계산)"""
    n = st["arm"]["station"]
    f = next((SEMI / f"{stn}/{n}{x}.pkl" for x in ("_tb", "") if (SEMI / f"{stn}/{n}{x}.pkl").exists()), None)
    if f is None:
        return None
    x, y, yaw = (float(v) for v in pickle.load(open(f, "rb"))["robot_pose"])
    pt = math.radians(float(os.environ.get("FAB_REF_PITCH_DEG", "-0.21")))
    cy, sy, cp, sp = math.cos(yaw / 2), math.sin(yaw / 2), math.cos(pt / 2), math.sin(pt / 2)
    bx = -0.435 * math.sin(pt)
    x, y = x + bx * math.cos(yaw), y + bx * math.sin(yaw)
    return dict(station_id=st["station_id"], frame_id="world", body_frame="root_body",
                position_m=[x, y, float(os.environ.get("FAB_REF_Z", "-0.0007"))],
                orientation_wxyz=[cy * cp, -sy * sp, cy * sp, sy * cp], source=f"semi_fab {f.relative_to(SEMI)} robot_pose")


def arm_stations(names, stn, empty):
    """팔 정차 표 {정차: {pkl, templates, empty}} (run_integrated_trial.py 와 같은 규칙)"""
    out = {}
    for st in names:
        tp = {}
        tb = (SEMI / f"{stn}/{st}_tb_grid.pkl").exists() and (SEMI / f"{stn}/{st}_S3s4_tb_grid.pkl").exists()
        for d, sufs in (("RACK_S4", ("_tb",) if tb else ("",)), ("RACK_S3", ("_S3s4_tb",) if tb else ("_S3s4", "_S3"))):
            f = next((f"{stn}/{st}{x}_grid.pkl" for x in sufs if (SEMI / f"{stn}/{st}{x}_grid.pkl").exists()), None)
            if f:
                tp[d] = f
        for d, x in (("RACK_S2", "_S2s43_tb"), ("RACK_S1", "_S1s432_tb")):
            if tb and (SEMI / f"{stn}/{st}{x}_grid.pkl").exists():
                tp[d] = f"{stn}/{st}{x}_grid.pkl"
        out[st] = {"pkl": f"{stn}/{st}{'_tb' if tb else ''}.pkl", "templates": tp}
        if empty.get(st):
            out[st]["empty"] = empty[st]
    return out


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--output", type=Path, required=True)
    p.add_argument("--fleet", type=Path, default=SEMI / "integration/fleet/two_exchange.json", help="로봇별 시험 파일 목록")
    p.add_argument("--domain-id", type=int, default=179)
    p.add_argument("--nav", choices=["fbr", "nav2"], default="fbr", help="fbr: 팀 2차 통합 fbr_nav 하나가 모든 로봇 주행 / nav2: 로봇마다 팀 Nav2")
    p.add_argument("--gui", action="store_true")
    p.add_argument("--follow", action="store_true", help="화면이 첫 로봇을 따라감")
    p.add_argument("--slot-check", action="store_true")
    p.add_argument("--method", default="H2G:yolo11s_pose")
    p.add_argument("--weights", default="runs/pod_color_v1")
    p.add_argument("--dry-run", action="store_true", help="설정 파일만 만들고 끝 (프로그램은 안 띄움)")
    a = p.parse_args()
    if MODEL["base"]["drive"] != "mecanum_4wd":
        raise SystemExit("메카넘 로봇 전용")
    # 2026-12-16 밤샘 측정으로 확정한 프레임 설정을 기본값으로 (4대 전체 42분 -> 28.5분, 품질 같음. 트러블 61).
    # 환경 변수로 이미 준 값은 그대로 둠 -> 끄려면 FAB_FABRIC=0 처럼 0 을 주면 됨 (FAB_SPIN_TAKE=0, FAB_AMR_CAM_GATE=1, FAB_RENDER_HZ=0)
    # FAB_PHYS_HZ=120: 2026-12-16 사용자 결정 (spread_hz120 에서 3대 완주 · 도킹 6~9 mm · 놓기 0.0~0.3 mm 로 240 Hz 와 같음). 240 으로 되돌리기: FAB_PHYS_HZ=0
    # FAB_COLL_EXP=pockets,rollers16: 2026-12-16 사용자 결정 (롤러 접촉 구 31 -> 16 · 선반 Pod 자리 충돌 끔). 120 Hz 와 함께 4대 전체 실행 2번
    #   (stick_fix1_r16p 893 s · spread_fix2_r16p 954 s) 3대 완주 · 놓기 0.0~0.4 mm. 되돌리기: FAB_COLL_EXP=
    # 2026-12-16 오후: 팀 에셋이 120 Hz · 롤러 접촉 구 16개로 바뀜 (팀 #55, 3a9ad39). FAB_PHYS_HZ=120 은 에셋과 같은 값이라 덮어써도 달라지는 것 없음.
    #   FAB_COLL_EXP 기본값은 비움: 롤러는 에셋이 이미 16개이고, 'pockets'(차체 겉 충돌 460개)를 끄던 것은 그만둠 (끄면 2 % 빨라질 뿐, 차체 옆면 충돌이 사라짐)
    for k, v in dict(FAB_PHYS_HZ="120", FAB_COLL_EXP="", FAB_FABRIC="1", FAB_RENDER_HZ="30", FAB_CAM_SHOT_ONLY="1", FAB_NAV_HOLO="1", FAB_NO_VIEWPORT="1", FAB_PARKED_STATIC="1",
                     FAB_CARRY_LAZY="1", FAB_SPIN_TAKE="16", FAB_AMR_CAM_GATE="0").items():
        os.environ.setdefault(k, v)
    layout = os.environ.get("FAB_LAYOUT", "dual")
    mp, stn = f"fabmover_map_{layout}", f"runs/stations_{layout}"
    if layout == "dual" and os.environ.get("FAB_Q_DRIVE") and (SEMI / "runs/stations_dual_home").is_dir():
        stn = "runs/stations_dual_home"                              # 새 주행 자세용 팔 계획 (기본)
    stn = os.environ.get("FAB_STATIONS", stn)                        # 정차 계획 폴더를 바꿔 보는 스위치
    fleet = json.loads(a.fleet.read_text())
    robots = fleet["robots"]
    # "parked": true 인 로봇은 그 자리에 세워 두기만 함 (충전소 대기): 정차 · 팔 · 비전 · 실행기 없음. 다른 로봇은 이 로봇을 odom 으로 보고 피함
    def trial_of(r):
        if not r.get("parked"):
            return json.loads((SEMI / r["trial"]).read_text())
        if r is robots[0] or not r.get("initial_pose"):
            raise SystemExit(f"{r['robot_id']}: 세워 둘 로봇은 첫 로봇이 아니어야 하고 initial_pose 가 필요")
        ps = [float(v) for v in r["initial_pose"]]
        return dict(stations=[dict(station_id=f"park_{r['robot_id']}", frame_id="map", approach=ps, dock=ps, dock_direction=-1)], timeout_sim_s=1.0)
    trials = [trial_of(r) for r in robots]
    parked = [r["robot_id"] for r in robots if r.get("parked")]
    ids = [r["robot_id"] for r in robots]
    if len(set(ids)) != len(ids) or len(robots) < 2 or robots[0].get("parked"):
        raise SystemExit("로봇 2대 이상, 이름이 서로 달라야 함")

    # 주행 노드가 비켜 설 자리를 고를 때 쓸 허용 구역: 모든 로봇 작업표의 reservation 이 겹치는 범위 (2026-12-16)
    _b = [t["reservation"]["center_bounds_m"] for t in trials if t.get("reservation", {}).get("center_bounds_m")]
    if _b:
        os.environ.setdefault("FAB_NAV_BOUNDS", ",".join(str(v) for v in (max(b[0] for b in _b), min(b[1] for b in _b), max(b[2] for b in _b), min(b[3] for b in _b))))
    out = a.output.resolve()
    out.mkdir(parents=True, exist_ok=False)
    profile, run = out / "profile", out / "run"
    (profile / "config").mkdir(parents=True)
    run.mkdir()
    for name in ["executor.py", "safety.py", "device_job_server.py", "dock_obstacle_guard.py", "observe.py", "navigation.launch.py",
                 "navigation_speed_guard.py", "right_hand_preference.py", "config/navigation.xml", "config/navigation_wait.xml"]:
        if (PROFILE_SRC / name).exists():
            shutil.copyfile(PROFILE_SRC / name, profile / name)
    tol = float(os.environ.get("FAB_NAV_FAIL_TOL", "3.0"))             # Nav2 를 쓸 때만 의미 (run_integrated_trial.py 와 같은 덮어쓰기)
    lp = profile / "navigation.launch.py"
    key = "c['FollowPath'].update(navigation.get('controller',{}))"
    if tol > 0 and key in lp.read_text():
        lp.write_text(lp.read_text().replace(key, key + f";c['failure_tolerance']={tol}", 1))
    # 새 에셋(PR #37)부터 팀 실행기는 도킹 정지를 에셋의 0.25 s 누적 이동량으로 판정함. 그런데 작업 고정이 차체를 기준 자리로 옮기는 순간의
    # 자리 맞춤(newasset_1: 7 mm)도 이동으로 세어져 0.028 m/s > 허용 0.015 m/s -> 'stop_lost_waiting_work_permit'. 복사본에서만 예전 판정(순간 속도)으로. FAB_SHARED_STILL=1 이면 팀 방식 그대로
    ep = profile / "executor.py"
    key2 = "if not self.cfg.get('shared_stationary_observation', False):"
    if os.environ.get("FAB_SHARED_STILL", "1") == "0" and key2 in ep.read_text():   # 팀 PR #40 (12-15 13:30) 에서 고쳐져 기본은 팀 방식. 0 일 때만 옛 우회
        ep.write_text(ep.read_text().replace(key2, "if True:  # semi_fab: 고정 자리 맞춤을 이동으로 세지 않게 순간 속도 사용", 1))
    shutil.copyfile(NAV / "scripts/navigation_bridge.py", profile / "bridge.py")
    for n in ("drive_contract.py", "motion_limiter.py"):
        if (NAV / "scripts" / n).exists():
            shutil.copyfile(NAV / "scripts" / n, profile / n)

    # ---- 첫 로봇 설정 (run_integrated_trial.py 와 같은 순서) ----
    cfg = json.loads((PROFILE_SRC / "config/smoke.json").read_text())
    cfg.update(status="fleet_arm_trial_semi_fab", base="actual_FABMOVER_with_arm_executor", wheel_separation_m=.48,
               footprint_m=[[.587, .370], [.587, -.370], [-1.192, -.370], [-1.192, .370]])
    team = json.loads((NAV / "tests/config/mecanum_local_ports.json").read_text())
    for k in ("stations", "station_catalog", "status", "docking_scope"):
        team.pop(k, None)
    cfg.update(team)
    lidar = os.environ.get("FAB_LIDAR", "0") == "1"
    if not lidar:
        # 내 통합과 같게 LiDAR · 도킹 장애물 가드를 끔 (켜면 도킹할 설비를 장애물로 봄, 트러블 54). 이 상태에서 fbr_nav 는 고정 지도 + 서로의 위치(odom)만으로 피함:
        # 사람 · 놓인 물체는 못 봄. FAB_LIDAR=1 이면 켜고 fbr_nav 가 LiDAR 토픽을 받음 (미검증)
        for k in ("lidar", "dock_obstacle_guard", "navigation_speed_control", "right_hand_preference"):
            cfg.pop(k, None)
    if a.nav == "fbr":
        for k in ("navigation_speed_control", "right_hand_preference"):   # Nav2 의 경로 서비스가 필요한 팀 선택 기능 (팀 2차 통합도 끔)
            cfg.pop(k, None)
    cfg.update({k: v for k, v in trials[0].items() if not k.startswith("_")})
    cfg["robot_id"] = ids[0]
    if robots[0].get("initial_pose"):
        cfg["initial_pose"] = robots[0]["initial_pose"]
    sys.path.insert(0, str(NAV / "scripts"))
    from drive_contract import effective_configuration, load_runtime
    hz = float(os.environ.get("FAB_PHYS_HZ", "0"))            # 실험 전용 (2026-12-16, 사용자 승인): 물리 걸음 240 Hz -> 120 Hz 등
    if hz > 0:
        sys.path.insert(0, str(SEMI / "integration"))
        import phys_hz_bypass
        phys_hz_bypass.apply()
    from scene_contract import resolve_scene
    plain = "_plain" if layout == "dual" and not COLOR else ""
    cfg["scene"] = dict(wrapper=f"isaacpjt/fab_scene/fab_practice_fabmover_{layout}{plain}.usda",
                        environment=f"isaacpjt/fab_scene/fab_practice_sector_{layout}{plain}.usd",
                        map_yaml=f"isaacpjt/fab_scene/maps/{mp}.yaml", robot_prim="/World/FABMOVER_01",
                        floor_prim="/World/Floor/Slab", map_world_transform="identity_GT_development")
    if not (TEAM / cfg["scene"]["environment"]).exists():
        cfg["scene"]["environment"] = f"isaacpjt/fab_scene/fab_practice_sector_{layout}.usd"
    cfg["agreed_travel_posture"] = dict(joint_names=MODEL["arm"]["joint_names"], positions_rad=[math.radians(v) for v in Q_DRIVE_DEG],
                                        source="semi_fab integrated_main q_drive (팔 계획 시작 자세)")
    refs = {}                                                          # 고정 기준은 모든 로봇의 정차를 한 표에 (둘째 로봇 설정은 이 표를 그대로 복사해 씀)
    for t in trials:
        for st in t["stations"]:
            if st.get("arm"):
                r = work_reference(st, stn)
                if r:
                    refs[st["station_id"]] = r
    cfg["work_references"] = refs
    # 속도 한도 시험 (FAB_SPEED_LIMIT, m/s): 팀 에셋의 한도(robot.json runtime.limits, 지금 0.5)는 프로필로 낮출 수만 있음.
    # 팀 코드가 지원하는 '후보 에셋 폴더'(effective_configuration 의 candidate_root)를 실행 폴더에 만들어 한도만 바꾼 설정을 읽게 함.
    # 팀 저장소는 안 건드림: runtime/ 은 그대로 연결, config/ 는 robot.json · drive_contract.json 만 고친 사본
    cand, vlim = None, float(os.environ.get("FAB_SPEED_LIMIT", "0"))
    if vlim > 0 and abs(vlim - float(MODEL["runtime"]["limits"]["translation_speed_m_s"])) < 1e-9:
        print(f"[속도] 에셋 한도가 이미 {vlim} m/s (팀 #46, 2026-12-15) - 사본을 안 만듦")
        vlim = 0.0
    if vlim > 0 or hz > 0:
        vlim = vlim or float(MODEL["runtime"]["limits"]["translation_speed_m_s"])
        src, cand = TEAM / "isaacpjt/amr_arm", out / "asset_candidate"
        (cand / "config").mkdir(parents=True)
        (cand / "runtime").symlink_to(src / "runtime", target_is_directory=True)
        for f in (src / "config").iterdir():
            if f.name == "robot.json":
                d = json.loads(f.read_text())
                d["runtime"]["limits"]["translation_speed_m_s"] = vlim
                if hz > 0:
                    d["runtime"]["physics_dt_s"] = 1.0 / hz
                (cand / "config" / f.name).write_text(json.dumps(d, indent=2))
            elif f.name == "drive_contract.json":
                d = json.loads(f.read_text())
                d["limits"]["translation_speed_m_s"] = vlim
                if hz > 0 and "physics_dt_s" in d:
                    d["physics_dt_s"] = 1.0 / hz
                (cand / "config" / f.name).write_text(json.dumps(d, indent=2))
            else:
                (cand / "config" / f.name).symlink_to(f)
        print(f"[속도] 에셋 한도 {MODEL['runtime']['limits']['translation_speed_m_s']} -> {vlim} m/s (후보 폴더 {cand})")
    _, cfg = effective_configuration(TEAM / "isaacpjt/amr_arm", cfg, cand)
    cfg["scene"] = resolve_scene(TEAM, cfg)
    sp = float(os.environ.get("FAB_NAV_SPEED", "0"))
    if sp > 0:
        ar = cfg["asset_runtime"]
        sp = min(sp, float(ar["limits"]["translation_speed_m_s"]))
        cfg.setdefault("navigation", {}).setdefault("controller", {}).update(max_speed_xy=sp, max_vel_x=min(sp, float(ar["translation_axis_budget_mps"])))
    load_runtime(cfg["asset_runtime"]["root"])
    cfg["wall_watchdog_s"] = cfg["timeout_sim_s"] * 2 + 60

    # ---- 둘째 로봇부터: 팀 run_navigation_trial.py 의 peer 규칙 (설정 복사 + 자기 정차 · 시작 자리, /clock 은 첫 로봇만) ----
    # FAB_PARKED_STATIC=1 (2026-12-15): 세워 둔 로봇을 물리 계산에서 뺌. 팀 peer 로 안 넣고(관절 50개 · 바퀴 롤러 32개 계산이 사라짐),
    # Isaac 에는 움직이지 않는 물체로만 놓고(integrated_main.prepare_stage), 자리는 tools/parked_odom.py 가 대신 알림
    static = [r for r in robots if r.get("parked")] if os.environ.get("FAB_PARKED_STATIC", "0") == "1" else []
    cfg["test_robot_peers"] = []
    for r, t in zip(robots[1:], trials[1:]):
        if r in static:
            continue
        if not r.get("initial_pose") or not r.get("robot_prim"):
            raise SystemExit(f"{r['robot_id']}: initial_pose · robot_prim 이 필요")
        cfg["test_robot_peers"].append(dict(robot_id=r["robot_id"], robot_prim=r["robot_prim"], initial_pose=[float(v) for v in r["initial_pose"]],
                                            stations=t["stations"], **{k: v for k, v in t.items() if k in ("timeout_sim_s", "reservation", "egress_to_approach", "mock_arm_duration_s")}))
    cfg["peer_robot_ids"] = ids[1:]
    for st in cfg["stations"]:
        for k in ("approach", "dock"):
            st[k] = [float(v) for v in st[k]]
    (profile / "control.json").write_text(json.dumps(cfg["isaac_command_profile"], indent=2))
    # 도킹 진입 속도 한도 (FAB_DOCK_V, m/s, 2026-12-16): 팀 설정은 0.04 라 접근점 -> 도킹 1.24 m 에 시뮬 38~42 s. 주면 그 값으로 (팀 실행기가 남은 거리의 0.5 배로 스스로 줄임)
    if os.environ.get("FAB_DOCK_V"):
        cfg.setdefault("dock_control", {})["max_linear_mps"] = float(os.environ["FAB_DOCK_V"])
    (profile / "config/smoke.json").write_text(json.dumps(cfg, indent=2, ensure_ascii=False))
    import yaml
    mpath = Path(cfg["scene"]["map_yaml"])
    spec = yaml.safe_load(mpath.read_text())
    spec["image"] = str((mpath.parent / spec["image"]).resolve(strict=True))
    (run / "map.yaml").write_text(yaml.safe_dump(spec))
    peers = []
    for sp_ in cfg["test_robot_peers"]:
        ns = sp_["robot_id"]
        pcfg = json.loads(json.dumps(cfg))
        pcfg.update(sp_)
        pcfg.update(test_robot_peers=[], peer_robot_ids=[x for x in ids if x != ns], publish_clock=False)
        pcfg["wall_watchdog_s"] = pcfg["timeout_sim_s"] * 2 + 60
        pcfg.setdefault("lidar", {"enabled": False})                   # 팀 peer_robot_io 는 이 칸을 바로 읽음 (two_2: KeyError 'lidar'). 첫 로봇 쪽은 없어도 됨
        for st in pcfg["stations"]:
            for k in ("approach", "dock"):
                st[k] = [float(v) for v in st[k]]
        base = out / "peers" / ns
        shutil.copytree(profile, base / "profile")
        (base / "run").mkdir()
        (base / "profile/config/smoke.json").write_text(json.dumps(pcfg, indent=2, ensure_ascii=False))
        shutil.copyfile(run / "map.yaml", base / "run/map.yaml")
        peers.append(dict(robot_id=ns, cfg=pcfg, profile=base / "profile", run=base / "run", prim=sp_["robot_prim"]))

    # ---- 팔 정차 표: 모든 로봇이 가는 정차를 한 표에 (Isaac 은 로봇마다 이 표를 따로 읽어 계획 입력을 만듦) ----
    names, empty = [], {}
    for t in trials:
        names += [x["arm"]["station"] for x in t["stations"] if x.get("arm") and x["arm"]["station"] not in names]
        for st, v in t.get("_arm_empty", {}).items():
            empty[st] = empty.get(st, []) + [n for n in v if n not in empty.get(st, [])]
    names = [n for n in names if (SEMI / f"{stn}/{n}_tb.pkl").exists() or (SEMI / f"{stn}/{n}.pkl").exists()]
    (profile / "arm_stations.json").write_text(json.dumps(arm_stations(names, stn, empty), indent=2))

    if a.dry_run:
        for x in [dict(robot_id=ids[0], cfg=cfg)] + peers:
            print(x["robot_id"], "시작", x["cfg"].get("initial_pose"), "정차", [s_["station_id"] for s_ in x["cfg"]["stations"]])
        print("팔 정차", names, "고정 기준", sorted(refs), "출력", out)
        return 0
    env = os.environ.copy()
    env.pop("ROS_DISCOVERY_SERVER", None)
    env.update(ROS_DOMAIN_ID=str(a.domain_id), ROS_AUTOMATIC_DISCOVERY_RANGE=DDS_RANGE, RMW_IMPLEMENTATION="rmw_fastrtps_cpp",
               AMR_RUN_DIR=str(run), PYTHONUNBUFFERED="1", PYTHONDONTWRITEBYTECODE="1", ROS_LOG_DIR=str(run / "ros_logs"),
               FASTDDS_BUILTIN_TRANSPORTS="UDPv4")
    simenv = env.copy()
    for k in ["AMENT_PREFIX_PATH", "CMAKE_PREFIX_PATH", "COLCON_PREFIX_PATH", "PYTHONPATH", "LD_LIBRARY_PATH", "PYTHONHOME"]:
        simenv.pop(k, None)
    simenv.update(ROS_DISTRO="jazzy", LD_LIBRARY_PATH=str(ISAAC / "exts/isaacsim.ros2.bridge/jazzy/lib"), PYTHONUTF8="1")
    # Isaac 안의 수치 계산 라이브러리가 일꾼 스레드 3개를 계속 100 % 로 돌림(two_3 에서 관찰: 주 스레드와 같은 시간만큼 CPU 를 씀).
    # 계산은 작은 행렬뿐이라 여러 스레드가 필요 없고, 전력 한도 안에서 주 스레드 속도만 깎음 -> 1개로. FAB_SIM_THREADS 로 바꿈
    nt = os.environ.get("FAB_SIM_THREADS", "1")
    if nt != "0":
        simenv.update(OMP_NUM_THREADS=nt, OPENBLAS_NUM_THREADS=nt, MKL_NUM_THREADS=nt, NUMEXPR_NUM_THREADS=nt)
    ros = "source /opt/ros/jazzy/setup.bash\n"
    rosx = ros + f"source {IFACE}/setup.bash\n"
    if (TEAM / "src/fab_interfaces/fab_interfaces/transport.py").exists():
        # 팀 #45 (2026-12-15): fab_interfaces 가 순수 파이썬 꾸러미(서비스 + 토픽 통신)로 바뀜. install/ 이 옛 빌드(Action 형식)여도 돌도록 소스 폴더를 앞에 둠
        rosx += f"export PYTHONPATH={TEAM / 'src/fab_interfaces'}:$PYTHONPATH\n"
    procs, handles = [], []

    def start(name, cmd, e, cwd=None, logdir=run):
        h = (logdir / f"{name}.log").open("w")
        handles.append(h)
        pr = subprocess.Popen(cmd, env=e, stdout=h, stderr=subprocess.STDOUT, start_new_session=True, cwd=cwd)
        procs.append(pr)
        return pr

    amr = {r["robot_id"]: r.get("amr") or "amr_" + str(int(r["robot_id"].split("_")[1])) for r in robots}   # 팀 주행 이름 amr_01 <-> 팔 · 관제 이름 amr_1
    vdirs, wdirs = {}, {}
    lv, ls = out / "laptop_vision", out / "laptop_sensors"
    lv.mkdir(parents=True, exist_ok=True)
    ls.mkdir(parents=True, exist_ok=True)
    try:
        for n in [i for i in ids if i not in parked]:                  # 로봇마다 비전 서버(요청 폴더 따로) · 팔 Action 서버
            vdirs[n] = run / f"vision_{n}"
            vdirs[n].mkdir()
            # ---- 나눠 돌리기 (2026-12-16): 손목 비전을 '다른 노트북'으로. Isaac 쪽에는 창구만 두고, 영상 묶음은 찍었을 때 ROS 토픽으로 한 번 나감
            wdirs[n] = out / "laptop_vision" / n                    # 비전 노트북의 작업 폴더 (Isaac 쪽 폴더와 따로)
            wdirs[n].mkdir(parents=True)
            # FAB_SPLIT_VISION=remote (2026-12-16): 비전 서버 · 비전 노드를 여기서 안 띄움 -> 다른 노트북(또는 다른 터미널)에서 distributed/laptop_vision.sh 가 띄움
            if REMOTE_VISION:
                pass
            else:
                start(f"vision_{n}", [str(SEMI / ".venv_vision/bin/python"), str(SEMI / "tools/pod_bench/vision_server.py"), "--weights",
                                      str(SEMI / a.weights), "--dir", str(wdirs[n]), "--warm", a.method], env, cwd=SEMI, logdir=lv)
                start(f"vision_node_{n}", ["bash", "-c", ros + 'exec python3 -B "$1" --amr "$2" --dir "$3"', "x",
                                           str(SEMI / "distributed/vision_node.py"), amr[n], str(wdirs[n])], env, logdir=lv)
            start(f"vision_gateway_{n}", ["bash", "-c", ros + 'exec python3 -B "$1" --amr "$2" --dir "$3"', "x",
                                          str(SEMI / "distributed/vision_gateway.py"), amr[n], str(vdirs[n])], env)
            start(f"load_server_{n}", ["bash", "-c", rosx + 'exec python3 -B "$1" --amr "$2"', "x", str(TEAM / "src/manipulation/load_server.py"), amr[n]], env)
        sim_args = [str(ISAAC / "python.sh"), "-B", str(SEMI / "isaac/integrated_main.py"), "--ros", "--team-root", str(TEAM),
                    "--run-dir", str(run), "--control-profile", str(profile / "control.json"), "--arm-stations", str(profile / "arm_stations.json"),
                    "--vision-dir", str(vdirs[ids[0]]), "--amr", amr[ids[0]], "--arm-log", str(run / "arm.log"), "--method", a.method,
                    "--peers", ";".join(f"{x['robot_id']}:{x['prim']}:{amr[x['robot_id']]}:{vdirs[x['robot_id']]}" for x in peers if x["robot_id"] not in parked)]
        if parked:
            simenv["FAB_PARKED"] = ",".join(x["prim"] for x in peers if x["robot_id"] in parked)
        if static:
            simenv["FAB_PARKED_STATIC"] = ";".join(":".join([r["robot_prim"]] + [str(float(v)) for v in r["initial_pose"]]) for r in static)
            start("parked_odom", ["bash", "-c", ros + 'exec python3 -B "$@"', "x", str(SEMI / "tools/parked_odom.py")]
                  + [":".join([r["robot_id"]] + [str(float(v)) for v in r["initial_pose"]]) for r in static], env)
        if a.slot_check:
            sim_args.append("--slot-check")
        if cfg.get("physics_candidate"):
            sim_args += ["--physics-candidate", cfg["physics_candidate"]]
        if a.gui:
            sim_args += ["--gui"]
            if a.follow:
                simenv["FAB_FOLLOW"] = "1"
        sim = start("isaac", sim_args, simenv, cwd=SEMI)
        observed = run / "asset_physics.jsonl"
        deadline = time.monotonic() + 420                              # 로봇 2대 + 정차 계획 입력을 로봇마다 읽어 1대 때보다 오래 걸림
        while time.monotonic() < deadline:
            if sim.poll() is not None:
                raise RuntimeError("Isaac 이 첫 관측 전에 끝남 (run/isaac.log)")
            if observed.exists() and observed.stat().st_size > 0:
                break
            time.sleep(0.2)
        else:
            raise RuntimeError("Isaac 첫 관측 시간 초과")

        # 센서 노트북 대역: 라이다 · 로봇 카메라 토픽을 실제로 받아 주기 · 크기 · 지연을 잼 (처리 담당 노드 자리)
        if os.environ.get("FAB_SPLIT_PROBE", "1") == "1" and not REMOTE_SENSORS:
          start("sensor_probe", ["bash", "-c", ros + 'exec python3 -B "$1" --out "$2" --robots "${@:3}"', "x",
                               str(SEMI / "distributed/sensor_probe.py"), str(ls / "sensor_probe.json")] + ids, env, logdir=ls)
        navs = []
        if a.nav == "fbr":
            navmap = SEMI / f"integration/fleet/nav_map_{layout}.json"
            if not navmap.exists():
                raise RuntimeError(f"fbr_nav 고정 지도 없음: {navmap} (integration/fbr_nav_dual.py 머리말의 명령으로 만듦)")
            navs.append(start("fbr_nav", ["bash", "-c", ros + 'exec python3 -B "$1" --team-root "$2" --map "$3" --robots "${@:4}"', "x",
                                          str(SEMI / "integration/fbr_nav_dual.py"), str(TEAM), str(navmap)] + ids + ([] if lidar else ["--no-sensors"])
                              + (["--v-max", str(vlim)] if vlim > 0 else []), env))
        else:
            navs.append(start("nav2", ["bash", "-c", ros + 'exec ros2 launch "$1"', "x", str(profile / "navigation.launch.py")], env))
        for x in [dict(robot_id=ids[0], profile=profile, run=run)] + peers:
            e = env.copy()
            e.update(AMR_RUN_DIR=str(x["run"]), ROS_LOG_DIR=str(x["run"] / "ros_logs"))
            x["env"] = e
            ns = x["robot_id"]
            if a.nav == "nav2" and ns != ids[0]:
                navs.append(start("nav2", ["bash", "-c", ros + 'exec ros2 launch "$1"', "x", str(x["profile"] / "navigation.launch.py")], e, logdir=x["run"]))
            start("observer", ["bash", "-c", ros + 'exec python3 -B "$1" --run-dir "$2"', "x", str(x["profile"] / "observe.py"), str(x["run"])], e, logdir=x["run"])
            start("nav_trace", ["bash", "-c", ros + 'exec python3 -B "$1" "$2"', "x", str(NAV / "tests/trace_navigation.py"), str(x["run"])], e, logdir=x["run"])
            chk = start("tf_readiness", ["bash", "-c", ros + 'exec python3 -B "$1" "$2"', "x", str(NAV / "tests/wait_for_tf.py"), ns], e, logdir=x["run"])
            if chk.wait(timeout=30) != 0:
                raise RuntimeError(f"{ns} TF 준비 안 됨")
        ready = start("nav_readiness", ["bash", "-c", ros + 'exec python3 -B "$1" "${@:2}"', "x", str(NAV / "tests/wait_for_nav2.py")] + ids, env)
        if ready.wait(timeout=60) != 0:
            raise RuntimeError("주행 서버(Nav2 또는 fbr_nav)가 준비 안 됨 (run/nav_readiness.log)")
        exes = []
        for x in [dict(robot_id=ids[0], profile=profile, run=run, env=env)] + [x for x in peers if x["robot_id"] not in parked]:
            wait_s = float(next((r.get("start_delay_s", 0) for r in robots if r["robot_id"] == x["robot_id"]), 0))   # 출발을 늦춤(실제 초): 옆 칸에 동시 도착 방지
            exes.append((x["robot_id"], start("executor", ["bash", "-c", rosx + f'sleep {wait_s:.0f}; ' + 'exec python3 -B "$1" --run-dir "$2" --profile "$3" --amr "$4"', "x",
                                                           str(SEMI / "integration/executor_load.py"), str(x["run"]), str(x["profile"]), amr[x["robot_id"]]],
                                              x["env"], logdir=x["run"])))
        deadline = time.monotonic() + max(c["wall_watchdog_s"] for c in [cfg] + [x["cfg"] for x in peers])
        while any(e.poll() is None for _, e in exes) and time.monotonic() < deadline:
            if sim.poll() is not None or any(n.poll() is not None for n in navs):
                break
            time.sleep(0.5)
        if all(e.poll() is not None for _, e in exes):
            try:
                sim.wait(timeout=15)
            except subprocess.TimeoutExpired:
                pass
        summary = dict(output=str(out), nav=a.nav, executor_exit={n: e.poll() for n, e in exes}, isaac_exit=sim.poll(), nav_exit=[n.poll() for n in navs])
        (out / "process_result.json").write_text(json.dumps(summary, indent=2))
        print(json.dumps(summary, indent=2))
        return 0 if all(e.poll() == 0 for _, e in exes) else 1
    finally:
        for d in list(vdirs.values()) + list(wdirs.values()):
            (d / "stop").write_text("stop")
        for pr in reversed(procs):
            if pr.poll() is None:
                try:
                    os.killpg(pr.pid, signal.SIGINT)
                except ProcessLookupError:
                    pass
        for pr in procs:
            try:
                pr.wait(timeout=15)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(pr.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                pr.wait()
        for h in handles:
            h.close()


if __name__ == "__main__":
    raise SystemExit(main())
