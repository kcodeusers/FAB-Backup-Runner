"""팀 fbr_nav 노드(src/dispatch/integ/fbr_nav_node.py, Nav2 자리를 대신함)를 내 맵으로 띄우는 덮개. 팀 파일은 안 고침.

팀 fbr_nav 는 고정 지도를 fbr_nav/nav_map.json(옛 한 섹터, 14 x 20 m) 하나로 박아 둠 -> 두 섹터 맵에서는 서쪽 절반이 '지도 밖 = 벽'.
여기서 지도 경로만 바꿔 끼운 뒤 팀 노드를 그대로 실행.
지도 만들기: .venv_vision/bin/python <팀>/src/dispatch/tools/extract_nav_map.py <팀>/isaacpjt/fab_scene/fab_practice_sector_dual.usd integration/fleet/nav_map_dual.json

    python3 integration/fbr_nav_dual.py --team-root ~/workspace/FAB-Backup-Runner --map integration/fleet/nav_map_dual.json --robots amr_01 amr_02 [--no-sensors]
(tools/run_fleet_trial.py 가 띄움. ROS 환경을 source 한 셸에서)
"""
import argparse
import os
import inspect
import runpy
import sys
from pathlib import Path

ap = argparse.ArgumentParser()
ap.add_argument("--team-root", type=Path, required=True)
ap.add_argument("--map", type=Path, required=True)
ap.add_argument("--v-max", type=float, default=0.0, help="운용 속도 (m/s). 0 = 팀 값 그대로 (에셋 한도와 1.0 중 작은 쪽)")
ap.add_argument("--acc-w", type=float, default=float(os.environ.get("FAB_NAV_ACC_W", "0") or 0),
                help="주행 쪽 각가속 (rad/s²). 0 = 팀 값 그대로 (기본). 낮추면 주행 중 선회가 둔해져 크게 돎 (four_fabric_2 에서 구역 이탈) -> 쓰지 말 것, 기록용")
a, rest = ap.parse_known_args()
sys.path.insert(0, str(a.team_root / "src/dispatch"))

# fbr_nav v2 얹음본 (integration/fbr_nav_v2/README.md): 팀 저장소는 그대로 두고 바뀐 주행 파일만 먼저 불러옴. FAB_NAV_V2=0 이면 팀 파일 그대로
if os.environ.get("FAB_NAV_V2", "1") == "1":
    import importlib
    import importlib.util
    V2 = Path(__file__).resolve().parent / "fbr_nav_v2"
    os.environ["FBR_REPO"] = str(a.team_root)
    # 병진 혼합(옆 · 대각 주행): 팀 노드는 옆 속도를 안 내보내므로, 켜면 옆 속도를 내보내도록 고친 노드 사본으로 실행 (아래)
    HOLO_ON = os.environ.get("FAB_NAV_HOLO", "0") == "1"
    os.environ["FBR_HOLO"] = "1" if HOLO_ON else "0"
    os.environ.setdefault("FBR_SPLIT", "1")       # 곧은 길 직진 1.5 m/s
    os.environ.setdefault("FBR_AXIS_ACC", "1")    # 감속 계획을 팀 런타임 축 가속(0.3/√2)에 맞춤 (v2 실행 안내와 같음)
    # fbr_nav v3 (팀 #65, 2026-12-16 합침): 통로 전환(corr_time) · 사람 옆으로 비키기 · 양보하며 비켜서기 · 서 있는 사람 판정.
    # 이 기능들의 기본값은 FBR_MAP=dual 일 때 켜짐. FAB_NAV_V3=0 이면 v2 동작 (파일은 합친 것 그대로, 새 기능만 꺼짐)
    V3_ON = os.environ.get("FAB_NAV_V3", "1") == "1"
    if V3_ON:
        os.environ.setdefault("FBR_MAP", "dual")
    else:
        os.environ.update(FBR_CORR_TIME="0", FBR_SIDESTEP="0", FBR_YIELD_ASIDE="0")

    def _overlay(name):
        f = V2 / (name.replace(".", "/") + ".py")
        spec = importlib.util.spec_from_file_location(name, f)
        m = importlib.util.module_from_spec(spec)
        sys.modules[name] = m
        pkg, _, leaf = name.rpartition(".")
        spec.loader.exec_module(m)
        setattr(importlib.import_module(pkg), leaf, m)
        return m
    for _n in ("fbr_nav.robot_model", "fbr_nav.local_planner", "fbr_nav.goal_brake", "fbr_nav.split_speed", "fbr_nav.traffic", "fbr_nav.corr_time", "fbr_nav.holonomic",
               "fbr_nav.navigator", "isaac_control.isaac_nav"):
        _overlay(_n)
    # v3: 옆 속도(nav.vy)를 실제로 내보내는 소비자에서만 병진을 씀. 내 노드 사본(fbr_nav_v2/integ)은 linear.y 를 내보냄
    sys.modules["fbr_nav.navigator"].Navigator.lateral_cmd = HOLO_ON
    print(f"[fbr_nav_dual] fbr_nav v2+v3 얹음 (v3 새 기능 {'켬' if V3_ON else '끔'}, 직진 1.5 {'켬' if os.environ['FBR_SPLIT'] == '1' else '끔'}, 병진 혼합 {'켬' if HOLO_ON else '끔'}, 축 가속 {os.environ['FBR_AXIS_ACC']})", flush=True)

import fbr_nav.costmap as C  # noqa: E402

MAP = a.map.resolve(strict=True)
C.MAP_PATH = MAP
C.load_static.__defaults__ = (MAP,)                                   # def load_static(path=MAP_PATH) 의 기본값
names = list(inspect.signature(C.CostMap.__init__).parameters)[1:]    # (res, robot_height, map_path, mem_s)
d = list(C.CostMap.__init__.__defaults__)
d[names.index("map_path") - (len(names) - len(d))] = MAP
C.CostMap.__init__.__defaults__ = tuple(d)
print(f"[fbr_nav_dual] 고정 지도 {MAP}", flush=True)

if a.v_max > 0:                                                      # 속도 한도 시험: 팀 robot_model 은 에셋 한도(robot.json)로 깎음 -> 깎은 뒤 값을 바꿔 끼움
    import fbr_nav.robot_model as RM  # noqa: E402
    _load_robot = RM.load_robot

    def load_robot():
        m = _load_robot()
        m.v_max = float(a.v_max)
        if hasattr(m, "v_fwd"):
            m.v_fwd = min(m.v_fwd, m.v_max)      # 속도를 따로 정한 시험에서는 직진 1.5 를 쓰지 않음
        m.v_rev = min(m.v_rev, m.v_max)
        return m
    RM.load_robot = load_robot
    print(f"[fbr_nav_dual] 운용 속도 {a.v_max} m/s", flush=True)

if a.acc_w > 0:
    # 제자리 방향 맞추기가 끝없이 흔들림 (four_fabric_1 amr_02, tool7 앞 ±9° · 5 s 주기 · 280 s, 2026-12-15)
    # 주행 쪽은 각가속 0.2 로 감속을 계획하는데, 로봇 쪽 명령 다듬기(가속 0.2 + 저크 0.4)가 그만큼 못 따라가 0.6 s 늦음 -> 지나침 반복
    # 책상 재현: 처음 조건 420 가지 중 0.2 는 177 가지가 흔들림, 0.15 이하는 0 가지. 여유를 두어 0.12
    import fbr_nav.robot_model as RM2  # noqa: E402
    _load_robot2 = RM2.load_robot

    def load_robot_w():
        m = _load_robot2()
        old, m.acc_w = m.acc_w, min(m.acc_w, float(a.acc_w))
        print(f"[fbr_nav_dual] 회전 각가속 {old} -> {m.acc_w}", flush=True)
        return m
    RM2.load_robot = load_robot_w

sys.argv = ["fbr_nav_node"] + rest
if os.environ.get("FAB_NAV_V2", "1") == "1" and os.environ.get("FBR_HOLO") == "1":
    runpy.run_path(str(Path(__file__).resolve().parent / "fbr_nav_v2/integ/fbr_nav_node.py"), run_name="__main__")
else:
    runpy.run_module("integ.fbr_nav_node", run_name="__main__")
