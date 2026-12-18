"""최종 통합 FBR 주행 노드 실행 (예전 isaacpjt/scenarios/integration_2nd/integration/fbr_nav_dual.py).

예전에는 팀 주행 파일 위에 fbr_nav_v2 사본을 실행 중에 바꿔 끼우고(setattr) 지도 기본값을 덮어썼다.
지금은 사본을 src/dispatch 에 합쳤으므로 환경 변수로 설정만 정하고 팀 노드(src/dispatch/integ/fbr_nav_node.py)를 그대로 띄운다.

    python3 -B src/fab_run/nav.py --robots amr_01 amr_02 [--map 지도.json] [--v-max 0.5] [--no-sensors]

설정 (예전과 같은 기본값)
  FAB_NAV_HOLO=1   병진(옆 · 대각) 혼합. 관제 운전 기본 켬 (fleet.py DEFAULTS). 0 이면 앞 속도 · 회전만
  FAB_NAV_V3=1     v3 기능(통로 예상 시간 · 사람 옆으로 비키기 · 양보하며 비켜서기). 0 이면 끔
  FBR_SPLIT=1      곧은 길 직진 1.5 m/s     FBR_AXIS_ACC=1  감속 계획을 런타임 축 가속(0.3/√2)에 맞춤
  FAB_NAV_ACC_W    회전 각가속 상한 (rad/s², 0 = 그대로)
지도: --map (기본 isaacpjt/scenarios/integration_2nd/integration/fleet/nav_map_dual.json = 관제 운전 지도)
"""

import argparse
import os
from pathlib import Path
import runpy
import sys

REPO = Path(__file__).resolve().parents[2]
DISPATCH = REPO / "src/dispatch"
MAP = REPO / "isaacpjt/scenarios/integration_2nd/integration/fleet/nav_map_dual.json"


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--map", type=Path, default=MAP)
    ap.add_argument("--v-max", type=float, default=0.0, help="운용 속도 상한 (m/s). 0 = 에셋 한도 그대로")
    ap.add_argument("--acc-w", type=float, default=float(os.environ.get("FAB_NAV_ACC_W", "0") or 0),
                    help="회전 각가속 상한 (rad/s²). 0 = 그대로 (기본). 낮추면 크게 돎 (four_fabric_2 구역 이탈) -> 쓰지 말 것, 기록용")
    ap.add_argument("--team-root", type=Path, help="(예전 인자, 무시: 이 저장소를 씀)")
    a, rest = ap.parse_known_args(argv)
    holo = os.environ.get("FAB_NAV_HOLO", "0") == "1"
    os.environ["FBR_REPO"] = str(REPO)
    os.environ["FBR_HOLO"] = "1" if holo else "0"
    os.environ.setdefault("FBR_SPLIT", "1")
    os.environ.setdefault("FBR_AXIS_ACC", "1")
    v3 = os.environ.get("FAB_NAV_V3", "1") == "1"
    if v3:
        os.environ.setdefault("FBR_MAP", "dual")
    else:
        os.environ.update(FBR_CORR_TIME="0", FBR_SIDESTEP="0", FBR_YIELD_ASIDE="0")
    os.environ["FBR_MAP_FILE"] = str(a.map.resolve(strict=True))
    if a.v_max > 0:
        os.environ["FBR_VMAX"] = str(a.v_max)
    if a.acc_w > 0:
        os.environ["FBR_ACC_W"] = str(a.acc_w)
    print(f"[fbr_nav] v3 {'켬' if v3 else '끔'}, 직진 1.5 {'켬' if os.environ['FBR_SPLIT'] == '1' else '끔'}, 병진 혼합 {'켬' if holo else '끔'}, "
          f"축 가속 {os.environ['FBR_AXIS_ACC']}, 지도 {os.environ['FBR_MAP_FILE']}", flush=True)
    sys.path.insert(0, str(DISPATCH))
    sys.argv = ["fbr_nav_node", "--mode", "executor"] + rest     # 실행기와 FbrGoto 작업으로 직접 연결 (Nav2 액션 아님)
    runpy.run_path(str(DISPATCH / "integ/fbr_nav_node.py"), run_name="__main__")


if __name__ == "__main__":
    main()
