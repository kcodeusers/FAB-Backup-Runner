"""스토커(선반) 열마다 정차 위치 계획 입력 만들기 (오프라인): 차체를 그 열 옆 +0.20 m(차체 왼쪽)에 세우면 위 · 아래 두 칸이 닿음

    python3 tools/shelf_col_stations.py N0 N1 ...        (runs/stations/shelf_<선반>.pkl 필요)
    -> runs/stations/shelf_<선반>_C<k>_tb.pkl            picks = [위층 칸, 아래층 칸], dst = RACK_S4, 랙 빈 상태
       shelf_<선반>_C<k>_{S3s4,S2s43,S1s432}_tb.pkl      랙에 이미 실린 상태별 (적재 순서 S4 -> S3 -> S2 -> S1)
근거 (2026-12-14 shelf_reach2, 올바른 방식): 열 옆 +0.2 m 에서 그 열의 L0 · L1 둘 다 계획 OK, 옆 열은 안 닿음.
    12-13 의 "정면 IK 없음 · 아래층 40가지 실패"는 plan_sweep.run_case(dx) 가 랙 칸을 안 옮긴 시험이라 무효.
팔 받침: 팀 로봇 기준 z -5.4 mm, 팔은 수평, 세상(선반 · Pod)을 팔 받침 기준 0.21° 기울임 (tools/team_base_pkl.py 와 같은 처리)
"""
import pickle
import subprocess
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import plan_sweep as PS  # noqa: E402

D0 = Path(__file__).resolve().parents[1] / "runs/stations"
SIDE = 0.20
STATES = (("", "RACK_S4", ()), ("_S3s4", "RACK_S3", ("S4",)), ("_S2s43", "RACK_S2", ("S4", "S3")), ("_S1s432", "RACK_S1", ("S4", "S3", "S2")))

made = []
for shelf in sys.argv[1:]:
    D = pickle.load(open(D0 / f"shelf_{shelf}.pkl", "rb"))
    r0 = np.array(D["robot_pose"][:2], float)
    yaw = float(D["robot_pose"][2])
    left = np.array([-np.sin(yaw), np.cos(yaw)])            # 차체 왼쪽 (세계)
    cols = sorted({n.rsplit("_", 1)[1] for n in D["foups"] if n.startswith(f"{shelf}_L")})
    for k in cols:
        picks = [n for n in (f"{shelf}_L1_{k}", f"{shelf}_L0_{k}") if n in D["foups"]]
        if not picks:
            continue
        along = float(np.dot(np.asarray(D["foups"][picks[0]][0], float)[:2] - r0, left)) + SIDE
        dx, dy = along * left
        base, _, obst, arm_obst, _ = PS.move_robot(D, dx, dy, 0)
        E = dict(D)
        E.update(base=base, obst=obst, arm_obst=arm_obst, robot_pose=(r0[0] + dx, r0[1] + dy, yaw),
                 slots={s: (np.asarray(p, float) + [dx, dy, 0], y) for s, (p, y) in D["slots"].items()}, picks=picks, dst="RACK_S4",
                 _note=f"shelf_{shelf} 열 {k}: 차체를 열 옆 +{SIDE} m (tools/shelf_col_stations.py)")
        name = f"shelf_{shelf}_C{k}"
        pickle.dump(E, open(D0 / f"{name}.pkl", "wb"))
        made.append(name)
        print(name, "차체", np.round(E["robot_pose"], 3).tolist(), "칸", picks)
if not made:
    raise SystemExit("만든 것 없음")
# 팀 로봇 팔 받침 높이 · 기울기 반영 -> _tb.pkl
subprocess.run([sys.executable, str(Path(__file__).with_name("team_base_pkl.py")), "0.21", *made], check=True, stdout=subprocess.DEVNULL)
for name in made:
    T = pickle.load(open(D0 / f"{name}_tb.pkl", "rb"))
    for suf, dst, loaded in STATES[1:]:
        F = dict(T)
        F["foups"] = dict(T["foups"])
        for s in loaded:
            p, y = T["slots"][f"RACK_{s}"][:2]
            F["foups"][f"LOADED_{s}"] = (np.array(p, float).copy(), float(y))
        F["dst"] = dst
        pickle.dump(F, open(D0 / f"{name}{suf}_tb.pkl", "wb"))
print("끝:", len(made), "개 정차 x 랙 상태 4")
