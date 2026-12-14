"""선반 칸마다 정차 위치 계획 입력 만들기 (오프라인): 차체를 칸 옆으로 비켜 세움

    python3 tools/shelf_slot_stations.py runs/stations/shelf_N0.pkl --level L1 --side 0.20
    -> runs/stations/shelf_N0_L1_<k>.pkl (+ _S3s4) : picks = [그 칸], dst = RACK_S4 / RACK_S3(S4 찬 상태)
왜: 선반 가운데 한 자리(-1.2, 16.065)에서는 N0 8칸 중 1칸만 계획됨. 칸 정면(옆 0)은 IK 없음,
    옆 +0.20 · +0.32 m 에서 위층(L1, 0.96 m) 계획 OK, -0.2 · -0.32 는 자기충돌 · 관절 튐 (2026-12-13 시험)
    아래층(L0, 0.56 m)은 옆 · 거리 40가지 모두 관절 튐 -> 따로 해결 필요
"""
import argparse
import pickle
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import plan_sweep as PS  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("input")
ap.add_argument("--level", default="L1")
ap.add_argument("--side", type=float, default=0.20, help="칸 x 에서 차체를 옮길 거리 (세계 x, m)")
a = ap.parse_args()
D = pickle.load(open(a.input, "rb"))
stem = Path(a.input).stem
names = sorted(n for n in D["foups"] if f"_{a.level}_" in n)
for n in names:
    px = float(D["foups"][n][0][0])
    dx = px + a.side - D["robot_pose"][0]
    base, _, obst, arm_obst, _ = PS.move_robot(D, dx, 0, 0)
    E = dict(D)
    E.update(base=base, obst=obst, arm_obst=arm_obst, robot_pose=(px + a.side, D["robot_pose"][1], D["robot_pose"][2]),
             slots={k: (np.asarray(p, float) + [dx, 0, 0], y) for k, (p, y) in D["slots"].items()}, picks=[n], dst="RACK_S4",
             _note=f"{stem} {n}: 차체를 칸 옆 {a.side:+.2f} m (tools/shelf_slot_stations.py)")
    out = Path(a.input).with_name(f"{stem.replace('shelf_', 'shelf_')}_{n.split('_', 1)[1]}.pkl")
    pickle.dump(E, open(out, "wb"))
    F = dict(E)                                       # S3: S4 에 Pod 가 실린 상태 (장비 점검 40번과 같음)
    F["foups"] = dict(E["foups"])
    F["foups"]["LOADED_S4"] = tuple(E["slots"]["RACK_S4"])
    F["dst"] = "RACK_S3"
    pickle.dump(F, open(out.with_name(out.stem + "_S3s4.pkl"), "wb"))
    print(out.name, E["robot_pose"])
