"""Run the second integration's Isaac and FBR nodes with live fleet dispatch.

관제 운전도 독립 실행(tools/run_fleet_trial.py + tools/run_base.env)과 같은 조건으로 돌게 맞춤 (2026-12-16):
  - 주행 자세 = 새 자세 (-180,-90,-90,90,-90,0). 예전 자세로 돌리려면 FAB_Q_DRIVE=old
  - 팔 계획 = 이 폴더의 runs/stations_dual_home (새 자세용). 관제가 준 정차표의 계획 경로를 같은 이름의 새 자세 파일로 바꿈
  - 프레임 · 주행 설정 = run_fleet_trial.py 의 기본값 + run_base.env + 표준 명령의 주행 스위치
이미 환경 변수로 준 값은 그대로 둠.
"""

import json
import math
import os
from pathlib import Path
import sys
import tempfile


SCENARIO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SCENARIO.parent / "integration_1st/tools"))
from run_integrated_trial import main

NEW_POSTURE_DEG = [-180.0, -90.0, -90.0, 90.0, -90.0, 0.0]
ARM_JOINTS = ["arm_shoulder_pan_joint", "arm_shoulder_lift_joint", "arm_elbow_joint",
              "arm_wrist_1_joint", "arm_wrist_2_joint", "arm_wrist_3_joint"]
# run_fleet_trial.py 가 넣는 기본값 (FAB_PARKED_STATIC 은 세워 둔 로봇이 있을 때만 쓰므로 뺌, FAB_STATIONS 는 관제 정차표 이름과 겹쳐 뺌)
# PYTHONUTF8: 터미널 언어 설정이 없는 곳(원격 접속 · 백그라운드)에서 띄우면 Isaac 파이썬이 파일을 ASCII 로 읽어, 한글이 든 결과 파일(비전 서버 응답)에서
# 싣기가 UnicodeDecodeError 로 실패함 (ctl_four3, 2026-12-16)
# FAB_EST_Z=nominal: 비전 높이가 실제보다 4.8 mm 낮게 나와 넣는 길이 선반에 닿는 것으로 판정돼 싣기가 실패 -> 받침이 정하는 명목 높이를 씀 (ctl_four5 ~ 7). 원인(높이 치우침)은 미해결
# FAB_ARM_STILL_K=2: 에셋은 주행 중 접어 둔 팔 관절 속도가 0.01 rad/s 를 넘으면 주행 허가를 거둠. 1.5 m/s 로 달릴 때 0.0101 ~ 0.0104 로 아슬하게 넘어
# 싣기 전 주행에서도 가끔 섬 (ctl_one1 진단, 27 표본) -> 주행 중 판정 0.02 로
DEFAULTS = dict(PYTHONUTF8="1", FAB_EST_Z="nominal", FAB_ARM_STILL_K="2", 
    FAB_FABRIC="1", FAB_RENDER_HZ="30", FAB_CAM_SHOT_ONLY="1", FAB_NAV_HOLO="1", FAB_CARRY_LAZY="1",
    FAB_SPIN_TAKE="16", FAB_AMR_CAM_GATE="0", FAB_RENDER_NEED="1",
    FAB_AMR_CAMS="all", FAB_AMR_CAM_STREAMS="depth", FAB_AMR_CAM_RES="320x180", FAB_AMR_CAM_HZ="10", FAB_AMR_CAM_PUB="1",
    FAB_HOLO_BRAKE="1", FAB_HOLO_PRETURN="1", FBR_HOLO_TURN_NEAR="7",
    # 12-17 demo_1217_011306: amr_2 가 tool3(LST10) 모서리에 받음 (옆 속도가 1 s 넘게 늦게 줄어 계획선에서 0.4 m 밀림).
    # 좁은 곳 · 굽은 길 앞에서 미리 줄이기 + 길 펼 때 차체(앞 0.59 · 뒤 1.19 · 폭 0.74) 검사를 관제 경로에서도 켬
    FAB_HOLO_CLEAR="1", FAB_HOLO_CURVE="1", FAB_PLAN_BODY="1",
    FAB_COLOR="1",          # Pod 를 미완 주황 · 완성 초록으로 (관제가 쓰는 가중치 pod_color_v1 이 이 색으로 학습됨)
)


def option(name):
    return sys.argv[sys.argv.index(name) + 1] if name in sys.argv[:-1] else None


def use_control_executor():
    """관제 운전의 주행 실행기를 2차 통합 것(integration/executor_ctl.py)으로 바꿈. 팀 실행 도구는 실행 폴더에 팀 실행기를 executor.py 로 복사해 띄우므로,
    그 복사 때 팀 것은 team_executor.py 로 두고 executor.py 자리에 내 것을 놓음 (팀 원본 · 팀 실행 도구는 그대로).
    내 실행기는 팀 실행기를 상속: 관제 통로(--backend)는 그대로, 주행 보정(미세 도킹 · 명령 재전송 · 허가 시각 여유 · Isaac 멈칫 5 s 허용)만 얹음.
    팀 실행기 그대로 쓰려면 FAB_CTL_EXECUTOR=team"""
    if os.environ.get("FAB_CTL_EXECUTOR", "mine") == "team":
        return
    import shutil
    mine = SCENARIO / "integration/executor_ctl.py"
    os.environ["FAB_INTEGRATION_DIR"] = str(SCENARIO / "integration")
    copy = shutil.copyfile

    def copyfile(src, dst, *a, **k):
        if Path(dst).name == "executor.py" and Path(src).name == "executor.py" and "nav_profile" in str(src):
            copy(src, Path(dst).with_name("team_executor.py"), *a, **k)
            print(f"[2차 통합] 관제용 주행 실행기: {mine}", flush=True)
            return copy(mine, dst, *a, **k)
        return copy(src, dst, *a, **k)
    shutil.copyfile = copyfile


def realign_stations(data):
    """정차 좌표를 2차 통합의 팔 계획(runs/stations_dual_home)에 맞춤. 관제 실행 도구(run/dual_trial.py)는 도킹 좌표를 팀 팔 계획
    (src/manipulation/arm_planner/runs/stations)의 robot_pose 에서 읽는데, 그 안의 tool_DOX10 은 옛 한 섹터 위치(-0.975, 3.25)임.
    두 섹터 장면의 DOX10 은 x 2.0 ~ 6.5, y -1.5 ~ 0.0 이라 정차는 (0.975, -0.775, 180°). 그대로 두면 로봇이 장비가 없는 곳에 도킹해 허공에
    내려놓고, 포트 확인(25 mm)에서 6.4 m 어긋나 공정이 시작되지 않음 (ctl_v3four1 · 4: pod_04 가 tool4 에 남음). FAB_CTL_REALIGN=0 이면 끔"""
    plans = SCENARIO / "runs/stations_dual_home"
    if os.environ.get("FAB_CTL_REALIGN", "1") == "0" or not plans.is_dir():
        return
    import pickle
    moved = {}
    refs = data.get("work_references", {})
    for st in data.get("stations", []):
        file = plans / f"{(st.get('arm') or {}).get('station', '')}_tb.pkl"
        if not file.is_file() or "dock" not in st:
            continue
        try:
            x, y, yaw = (float(v) for v in pickle.loads(file.read_bytes())["robot_pose"][:3])
        except Exception as error:
            print(f"[2차 통합] 정차 좌표 확인 실패 {file.name}: {error!r}", flush=True)
            continue
        old = st["dock"]
        turn = abs((yaw - old[2] + math.pi) % (2 * math.pi) - math.pi)
        if math.dist((x, y), old[:2]) < 1e-3 and turn < 1e-3:
            continue
        reach = math.dist(st["approach"][:2], old[:2]) if "approach" in st else 1.2
        st["dock"] = [x, y, yaw]
        st["approach"] = [x + reach * math.cos(yaw), y + reach * math.sin(yaw), yaw]
        ref = refs.get(st["station_id"])
        if ref:
            ref["position_m"] = [x, y, ref["position_m"][2]]
            ref["orientation_wxyz"] = [math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)]
            ref["source"] = f"integration_2nd: {file.name} robot_pose"
        moved[st["station_id"]] = (st["dock"], st["approach"])
        print(f"[2차 통합] 정차 {st['station_id']}: 도킹 {[round(v, 3) for v in old]} -> {[round(v, 3) for v in st['dock']]} (2차 통합 팔 계획 기준)", flush=True)
    # 관제용 정차표(--fleet-stations)도 같은 값이어야 시작 검사(API and navigation station definitions differ)를 통과함 -> 이 실행의 사본만 고침
    table = option("--fleet-stations")
    if moved and table:
        content = json.loads(Path(table).read_text())
        for entry in content.get("facilities", {}).values():
            for stop in entry.get("stops", []):
                if stop.get("station_id") in moved:
                    stop["dock"], stop["approach"] = moved[stop["station_id"]]
        file = Path(tempfile.mkdtemp(prefix="fab-second-stations-")) / Path(table).name
        file.write_text(json.dumps(content, indent=2, ensure_ascii=False))
        sys.argv[sys.argv.index("--fleet-stations") + 1] = str(file)


def relax_pose_age():
    """실행기는 위치 정보가 시뮬 0.3 s 보다 오래되면 고장 정지(pose_stale). 로봇 4대 + LiDAR 를 켠 관제 운전에서는
    위치 메시지가 0.27 s 까지 늦게 도착해(ctl_auto1, 2026-12-16) 주행 중 정지함 -> 이 실행의 시험표 사본에서만 한도를 늘림.
    FAB_POSE_AGE 로 바꿀 수 있고(초), 0 이면 팀 값 그대로"""
    age = float(os.environ.get("FAB_POSE_AGE", "1.0") or 0)
    trial = option("--trial")
    if not trial:
        return
    data = json.loads(Path(trial).read_text())
    if age > 0:
        data["max_pose_age_s"] = max(age, float(data.get("max_pose_age_s", 0) or 0))
    # 운전 시간: 관제 시험표는 시뮬 650 s 에 실행기가 'timeout' 으로 고장 정지하고 구역 예약도 700 s 에 끝남
    # (multi_one2 · multi_one4: 일은 정상인데 652 s 에 FAULT). 계속 도는 운전이므로 한도를 늘림. FAB_CTL_RUN_S (초, 0 = 팀 값 그대로)
    run_s = float(os.environ.get("FAB_CTL_RUN_S", "36000") or 0)
    if run_s > 0:
        was = (data.get("timeout_sim_s"), (data.get("reservation") or {}).get("valid_until_sim_s"))
        data["timeout_sim_s"] = max(run_s, float(data.get("timeout_sim_s", 0) or 0))
        if isinstance(data.get("reservation"), dict):
            data["reservation"]["valid_until_sim_s"] = max(run_s + 50, float(data["reservation"].get("valid_until_sim_s", 0) or 0))
        print(f"[2차 통합] 운전 시간 한도 {was} -> {data['timeout_sim_s']} s", flush=True)
    # 속도: 관제 시험표는 시운전용 0.2 m/s 한도(mecanum_limits)와 팀 실행기의 속도 감시(navigation_speed_control, 0.1 ~ 0.2 m/s)를 넣음.
    # 2차 통합은 fbr_nav 가 감속 · 회피를 직접 하므로 독립 실행처럼 둘 다 빼고 에셋 한도(병진 1.0, 직진 1.5 m/s)로 달림 (ctl_auto2: 명령 1.5 인데 실제 0.2).
    # 도킹 진입 속도도 독립 실행에서 확인한 0.12 m/s. 관제 값 그대로 쓰려면 FAB_CTL_SPEED=0
    if os.environ.get("FAB_CTL_SPEED", "1") != "0":
        data.pop("mecanum_limits", None)
        # 빼기만 하면 팀 기본 프로필의 속도 감시(Nav2 재계획을 기다림)가 되살아나 출발 직후 멈춘 채 안 움직임(ctl_auto3) -> 빈 값으로 덮어 끔
        data["navigation_speed_control"] = {}
        data["right_hand_preference"] = {}
        dock = data.setdefault("dock_control", {})
        dock["max_linear_mps"] = float(os.environ.get("FAB_DOCK_V", "0.12"))
    realign_stations(data)
    file = Path(tempfile.mkdtemp(prefix="fab-second-trial-")) / Path(trial).name
    file.write_text(json.dumps(data, indent=2))
    sys.argv[sys.argv.index("--trial") + 1] = str(file)


def apply_second_integration_defaults():
    for key, value in DEFAULTS.items():
        os.environ.setdefault(key, value)
    relax_pose_age()
    use_control_executor()
    if os.environ.get("FAB_Q_DRIVE", "") == "old":
        os.environ.pop("FAB_Q_DRIVE")
        return
    os.environ.setdefault("FAB_Q_DRIVE", ",".join(f"{v:g}" for v in NEW_POSTURE_DEG))
    posture = [float(v) for v in os.environ["FAB_Q_DRIVE"].split(",")]
    scratch = Path(tempfile.mkdtemp(prefix="fab-second-control-"))
    if option("--travel-posture-file") is None:
        file = scratch / "travel_posture.json"
        file.write_text(json.dumps(dict(joint_names=ARM_JOINTS, positions_rad=[math.radians(v) for v in posture],
                                        source="integration_2nd new travel posture (FAB_Q_DRIVE)")))
        sys.argv += ["--travel-posture-file", str(file)]
    plans = SCENARIO / "runs/stations_dual_home"
    stations = option("--arm-stations")
    if stations and plans.is_dir():
        def remap(value):
            if isinstance(value, dict):
                return {k: remap(v) for k, v in value.items()}
            if isinstance(value, list):
                return [remap(v) for v in value]
            if isinstance(value, str) and value.endswith(".pkl") and (plans / Path(value).name).is_file():
                return str(plans / Path(value).name)
            return value
        file = scratch / "arm_stations.json"
        file.write_text(json.dumps(remap(json.loads(Path(stations).read_text())), indent=2))
        sys.argv[sys.argv.index("--arm-stations") + 1] = str(file)
        print(f"[2차 통합] 관제 운전: 새 주행 자세 {posture}, 팔 계획 {plans}", flush=True)


if __name__ == "__main__":
    apply_second_integration_defaults()
    raise SystemExit(main(scenario=SCENARIO))
