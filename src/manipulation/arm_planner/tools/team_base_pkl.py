"""계획 입력을 팀 로봇 팔 받침에 맞춤 (통합 시험 arm.log '팔 받침' 로그, 2026-12-13)

- 높이: 팔 받침 -5.4 mm -> base z 에 그대로
- 기울기 0.29°: 계획기는 팔 받침이 수평이라고 가정(세운 자세 묶음 fam, 4차원 탐색)해서 팔을 기울이면 IK 가 끊김
  -> 팔은 수평으로 두고, 차체 밖 물체(장비 · 포트 · 스토커 충돌 상자, 포트 Pod)를 팔 받침 중심으로 반대로 기울임.
     팔 기준 상대 위치는 실제와 같음. 차체에 붙은 것(FABMOVER_*, RACK_* 칸, LOADED_* Pod)은 팔과 같이 기울어 있으므로 그대로
  부호: 통합 로그에서 포트 Pod 가 명목보다 +2.8 mm 높게 보임 -> 차체 뒤 물체가 올라가는 쪽

    python3 tools/team_base_pkl.py            # 기울기 0.21° (check3 로그의 포트 Pod +2.85 mm 에 맞춘 값; 팔 받침 로그 0.29°)
    python3 tools/team_base_pkl.py 0          # 높이만
    python3 tools/team_base_pkl.py 0.21 shelf_N0_L1_0 shelf_N0_L1_0_S3s4   # 이 입력들만 (runs/stations/<이름>.pkl -> <이름>_tb.pkl)
"""
import os
import pickle
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import plan_sweep  # noqa: F401,E402
from common import fabmover2 as G  # noqa: E402

DZ = 0.4326 - 0.438
POD_ONLY = os.environ.get("TB_POD_ONLY") == "1"   # 1: Pod 만 기울이고 장비 받침대 · 선반 판 같은 바닥 고정물은 그대로 (check4 LP1 받침대 닿음, 2026-12-14)
OUT_SUF = os.environ.get("TB_SUFFIX", "_tb")
TILT = np.radians(float(sys.argv[1]) if len(sys.argv) > 1 else 0.21)
D0 = os.path.expanduser("~/workspace/semi_fab/runs/stations/")


def rot(axis, a):
    c, s = np.cos(a), np.sin(a)
    x, y, z = axis
    K = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + s * K + (1 - c) * K @ K


def robot_side(name):
    return name.startswith("FABMOVER") or name.startswith("RACK_") or name.startswith("LOADED_")


NAMES = sys.argv[2:] or [st + suf for st in ("stocker", "tool_EOX10", "tool_DOX10", "tool_EPR10", "tool_LST10") for suf in ("", "_S3s4")]
for st in NAMES:
    for suf in ("",):
        D = pickle.load(open(f"{D0}{st}{suf}.pkl", "rb"))
        bp, bq = D["base"]
        a = np.asarray(bp, float) + [0, 0, DZ]
        D["base"] = (a, bq)                                  # 팔은 수평 그대로
        yaw = D["robot_pose"][2]
        side = np.array([-np.sin(yaw), np.cos(yaw), 0.0])     # 차체 옆 방향 = 앞뒤로 기울이는 축
        # 차체 뒤(팔 받침보다 -x_robot) 물체가 올라가는 부호를 고름
        back = a - 0.78 * np.array([np.cos(yaw), np.sin(yaw), 0.0])
        R = rot(side, TILT)
        if (R @ (back - a))[2] < 0:
            R = rot(side, -TILT)

        def P(p):
            return a + R @ (np.asarray(p, float) - a)

        D["foups"] = {n: (p if robot_side(n) else P(p), y) for n, (p, y) in D["foups"].items()}
        D["slots"] = {n: (p if robot_side(n) else P(p), y) for n, (p, y) in D["slots"].items()}
        if not POD_ONLY:
            for k in ("obst", "arm_obst"):
                D[k] = [(n, o if robot_side(n) else (P(o[0]), R @ o[1], o[2])) for n, o in D[k]]
        D["_team_base"] = f"팀 로봇 팔 받침: 높이 {DZ * 1000:+.1f} mm, 기울기 {np.degrees(TILT):.2f}° 는 차체 밖 물체를 반대로 돌려 반영"
        pickle.dump(D, open(f"{D0}{st}{suf}{OUT_SUF}.pkl", "wb"))
        p0 = [n for n in D["picks"]][0]
        D1 = pickle.load(open(f"{D0}{st}{suf}.pkl", "rb"))
        print(st + suf, p0, "Pod 높이 변화 %+.1f mm" % ((D["foups"][p0][0][2] - D1["foups"][p0][0][2]) * 1000))
