"""하역 동작 미리 계획 (오프라인, CPU): 랙 칸 S1~S4 -> 그 정차의 포트, 주행 자세에서 시작 · 끝

    python3 tools/unload_plans.py runs/stations/tool_EPR10_tb.pkl ... --procs 20
    -> runs/stations/<정차>_unload.pkl  {(랙 칸, 포트): {segments, total_T, q_start}}
왜: 하역 첫 시험(unload1, 2026-12-13)에서 현장 전체 계획이 52 · 162 s. 랙 Pod 는 차체를 따라와 위치를 알고
    포트는 바닥에 고정이라 도킹 오차(1~2 mm)만큼만 달라짐 -> 명목으로 한 번 계획해 두고 그대로 재생
장애물은 가장 까다로운 경우: 다른 랙 칸 모두 Pod 있음 + 다른 포트도 Pod 있음 (이걸로 되면 덜 찬 경우도 됨)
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
from controllers.rack_shelf_controller import PlanError, RackShelfController  # noqa: E402

Q_DRIVE = np.radians([125.0, -100.0, 70.1, -100.0, -90.0, 0.0])     # integrated_main.q_drive 와 같음


class FromDrive(RackShelfController):
    def _home_sols(self):
        return [Q_DRIVE.copy()]


def one(job):
    path, rack, port = job
    RC.MARGIN_SELF = 0.010
    D = pickle.load(open(path, "rb"))
    base, _, obst, arm_obst, home = PS.move_robot(D, 0, 0, 0)
    ik = PS.make_ik(D, base)
    foups = {f"RACK_POD_{r}": tuple(D["slots"][r]) for r in D["slots"] if r.startswith("RACK_") and r != rack}
    foups.update({p: tuple(D["foups"][p]) for p in D["foups"] if p != port})     # 선반은 옆 열 Pod 도 장애물
    foups["POD"] = tuple(D["slots"][rack])
    t0, best, why = time.time(), None, ""
    for seed in range(3):
        try:
            c = FromDrive(ik, [("POD", port, D["foups"][port])], foups, obst, arm_obst, home, log=lambda *a: None, seed=seed)
        except PlanError as e:
            why = str(e).split("\n")[-1][:110]
            continue
        if best is None or c.total_T < best.total_T:
            best = c
    plan = None if best is None else dict(segments=best.segments, total_T=best.total_T, q_start=best.q_start)
    return path, rack, port, plan, why, time.time() - t0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("inputs", nargs="+")
    ap.add_argument("--procs", type=int, default=8)
    ap.add_argument("--only-missing", action="store_true", help="이미 저장된 계획은 두고 빠진 것만 계산해 합침")
    a = ap.parse_args()
    jobs, out = [], {}
    for path in a.inputs:
        D = pickle.load(open(path, "rb"))
        f = Path(path).with_name(Path(path).stem + "_unload.pkl")
        if a.only_missing and f.exists():
            out[path] = pickle.load(open(f, "rb"))
        jobs += [(path, r, p) for r in sorted(k for k in D["slots"] if k.startswith("RACK_")) for p in D["picks"] if (r, p) not in out.get(path, {})]
    with Pool(a.procs) as pool:
        for path, rack, port, plan, why, sec in pool.imap_unordered(one, jobs):
            print(f"{Path(path).stem} {rack} -> {port}: {'OK %.1f s' % plan['total_T'] if plan else '실패 ' + why} ({sec:.0f} s)", flush=True)
            if plan:
                out.setdefault(path, {})[(rack, port)] = plan
    for path, plans in out.items():
        f = Path(path).with_name(Path(path).stem + "_unload.pkl")
        tmp = f.with_suffix(".tmp")                       # 시험이 읽는 중에 반쯤 쓴 파일을 보지 않게
        pickle.dump(plans, open(tmp, "wb"))
        tmp.replace(f)
        print(f"저장 {f.name}: {sorted(plans)}")


if __name__ == "__main__":
    main()
