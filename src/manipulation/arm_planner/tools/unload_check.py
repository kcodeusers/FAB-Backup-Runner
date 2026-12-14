"""랙 4칸(S1~S4) -> 장비 · 스토커 포트 내려놓기가 되는지, 카메라 방향(위 s=+1 / 아래 s=-1)별로 계획해 봄 (오프라인, CPU)

    python3 tools/unload_check.py runs/stations/tool_EOX10.pkl runs/stations/stocker.pkl --procs 6
왜: 장비 포트는 카메라 위로만 집혀 랙 위층(S3 · S4)만 맞음 (2026-12-13). 랙 4개를 다 장비에 넣을 수 있는지 확인
"""
import argparse
import os
import pickle
import sys
import time
from multiprocessing import Pool
from pathlib import Path

os.environ.setdefault("FAB_INSERT", "center")
import numpy as np  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parent))
import plan_sweep as PS  # noqa: E402
import controllers.rack_shelf_controller as RC  # noqa: E402

CAM = {1: "카메라 위", -1: "카메라 아래"}


def one(job):
    path, rack, port, s = job
    RC.MARGIN_SELF = 0.010
    RC.S_ALLOWED = (s,)
    D = pickle.load(open(path, "rb"))
    base, _, obst, arm_obst, home = PS.move_robot(D, 0, 0, 0)
    ik = PS.make_ik(D, base)
    port_pose = D["foups"][port]
    foups = {"POD": tuple(D["slots"][rack])}                      # 랙에 실린 Pod 하나, 포트는 둘 다 비움
    t0, why, T = time.time(), "", None
    for seed in range(2):
        try:
            c = RC.RackShelfController(ik, [("POD", port, port_pose)], foups, obst, arm_obst, home, log=lambda *a: None, seed=seed)
            T = c.total_T
            break
        except RC.PlanError as e:
            why = [l for l in str(e).split("\n") if "해" in l][-1].strip()[:110] if "해" in str(e) else str(e)[:110]
    return Path(path).stem, rack, port, s, T, why, time.time() - t0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("inputs", nargs="+")
    ap.add_argument("--procs", type=int, default=6)
    a = ap.parse_args()
    jobs = []
    for path in a.inputs:
        D = pickle.load(open(path, "rb"))
        for rack in sorted(k for k in D["slots"] if k.startswith("RACK_")):
            for port in D["picks"]:
                for s in (1, -1):
                    jobs.append((path, rack, port, s))
    res = {}
    with Pool(a.procs) as p:
        for st, rack, port, s, T, why, sec in p.imap_unordered(one, jobs):
            res[(st, rack, port, s)] = T
            print(f"{st} {rack} -> {port} {CAM[s]}: {'OK %.1f s' % T if T else '실패 ' + why} ({sec:.0f} s)", flush=True)
    print("\n요약 (랙 칸 -> 포트, 되는 카메라 방향)")
    for st in sorted({k[0] for k in res}):
        ports = sorted({k[2] for k in res if k[0] == st})
        for rack in sorted({k[1] for k in res if k[0] == st}):
            cells = []
            for port in ports:
                ok = [CAM[s] for s in (1, -1) if res.get((st, rack, port, s))]
                cells.append(f"{port}: {' / '.join(ok) if ok else '안 됨'}")
            print(f"  {st} {rack}: " + " | ".join(cells))


if __name__ == "__main__":
    main()
