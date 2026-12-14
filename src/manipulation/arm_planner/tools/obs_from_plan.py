"""관찰 자세 = 그 칸을 그 랙 칸으로 옮기는 계획의 '넣기' 시작 자세 (같은 팔 꺾임이라 관찰 -> 넣기가 관절 튐 없이 이어짐)

    FAB_GRIP_S=1 python3 tools/obs_from_plan.py runs/stations/shelf_N0_L1_1_S2s43_tb.pkl ...   -> <입력>_obs.json
왜: obs_pose_search 가 고른 관찰 자세는 넣기 자세와 꺾임이 달라 격자가 2/9 (s1 위층, 2026-12-13).
    랙 칸마다(S4 / S3 / S2 / S1) 되는 꺾임이 달라서 관찰 자세도 랙 칸마다 따로 필요 (S4 용 자세로 S2 · S1 격자 0/1, 2026-12-14)
"""
import json
import os
import pickle
import sys
from multiprocessing import Pool
from pathlib import Path

import numpy as np

os.environ.setdefault("FAB_INSERT", "center")
sys.path.insert(0, str(Path(__file__).resolve().parent))


def one(path):
    import plan_sweep as PS
    import controllers.rack_shelf_controller as RC
    D = pickle.load(open(path, "rb"))
    base, _, obst, arm_obst, home = PS.move_robot(D, 0, 0, 0)
    ik = PS.make_ik(D, base)
    foups = {a: (np.asarray(p, float), float(y)) for a, (p, y) in D["foups"].items()}
    out, msg = {}, []
    for n in D["picks"]:
        try:
            c = RC.RackShelfController(ik, [(n, D["dst"], D["slots"][D["dst"]])], foups, obst, arm_obst, home, log=lambda *a: None, seed=0)
            q = [s for s in c.segments if s.label.endswith("넣기") and "선반" not in s.label][0].qs[0]
            out[n] = dict(q=q.tolist(), back=0.0, az=0, el=0, note="넣기 시작 자세 = 관찰 자세")
            msg.append(f"{n} OK {np.round(np.degrees(q)).astype(int).tolist()} 동작 {c.total_T:.0f} s")
        except RC.PlanError as e:
            msg.append(f"{n} 실패 {str(e).splitlines()[-1][:120]}")
    f = str(path).replace(".pkl", "_obs.json")
    json.dump(out, open(f, "w"), ensure_ascii=False)
    return f"{Path(path).stem}: " + " | ".join(msg)


if __name__ == "__main__":
    with Pool(min(len(sys.argv) - 1, int(os.environ.get("PROCS", "8")))) as p:
        for m in p.imap_unordered(one, sys.argv[1:]):
            print(m, flush=True)
