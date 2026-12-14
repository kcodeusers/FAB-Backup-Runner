"""격자 템플릿 만들기 (오프라인, CPU 여러 개): 칸마다 Pod 가 어긋날 수 있는 범위를 격자로 나눠 동작을 미리 다 계획해 둠

    1) 계획 입력 저장 (Isaac):  ~/isaacsim/python.sh isaac/vision_loop_main.py --dir x --methods oracle --out x --dump runs/templates/plan_input.pkl
    2) 격자 계획 (보통 파이썬): python3 tools/template_grid.py runs/templates/plan_input.pkl --out runs/templates/grid.pkl
    3) 현장 (Isaac):            vision_loop_main.py --planner template --templates runs/templates/grid.pkl
       -> 비전이 본 Pod 자세에 가장 가까운 격자 동작을 꺼내 남은 작은 차이(≤ 반 칸)만 맞춤. 현장에서 길 찾기 없음

왜: 현장에서 계획하면 22 s 중 90 % 가 다가가기 · 옮기기 길 찾기(RRT + 지름길 + 매끄럽게)다.
    명목 템플릿 하나를 ±30 mm 만큼 휘면 6/15 가 선반 기둥 · 옆 Pod 에 닿았다 (2026-12-13).
    넣기 전 거리를 늘려 선반 앞을 직선으로 하는 방법은 팔이 접혀 자기충돌 (0.25 · 0.30 m 에서 L0_1 · L0_2 실패)
격자: Pod 기준이 아니라 세계 기준 x · y ∈ {-20, 0, +20} mm, yaw ∈ {-2.5, 0, +2.5}° (27개) — 남는 차이 ≤ 10 mm · 1.25° (±30 mm 끝에서 ≤ 10 mm)
칸마다 seed 2개 중 가장 짧은 계획. 못 만든 격자는 빠짐 (현장에서 옆 격자를 씀)
"""
import argparse
import itertools
import json
import os
os.environ.setdefault("FAB_INSERT", "center")      # 닫힌 고리 시험과 같은 가운데 넣기 그리퍼 (common.fabmover2 import 전에)
import pickle
import sys
import time
from multiprocessing import Pool
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import plan_sweep as PS  # noqa: E402  (Isaac 가짜 모듈 · make_ik · move_robot)
import controllers.rack_shelf_controller as RC  # noqa: E402
from controllers.rack_shelf_controller import PlanError, RackShelfController  # noqa: E402

D = None
GRID_T = (-0.020, 0.0, 0.020)
GRID_Y = np.radians((-2.5, 0.0, 2.5))


OBS_Q, CUR = None, None            # --obs-q: 칸마다 시작 · 끝 자세 = tools/obs_pose_search.py 가 찾은 관찰 자세 (모든 격자가 같은 자세에서 출발)


def _home_obs(self):
    return [np.asarray(OBS_Q[CUR]["q"], float)]


SEEDS = 2


def _init(path, obs_q=None, grid_t=None, seeds=2, grid_y=None):
    global D, OBS_Q, GRID_T, GRID_Y, SEEDS
    SEEDS = seeds
    if grid_y is not None:
        GRID_Y = np.radians(grid_y)
    if grid_t:
        GRID_T = tuple(grid_t)
    D = pickle.load(open(path, "rb"))
    RC.MARGIN_SELF = 0.010
    if obs_q:
        OBS_Q = json.load(open(obs_q))
        RackShelfController._home_sols = _home_obs


def plan_one(a):
    name, dx, dy, dyaw = a
    base, _, obst, arm_obst, home = PS.move_robot(D, 0, 0, 0)
    ik = PS.make_ik(D, base)
    P, yaw = D["foups"][name]
    foups = {n: (np.asarray(p, float), float(y)) for n, (p, y) in D["foups"].items()}
    pose = (np.asarray(P, float) + [dx, dy, 0.0], yaw + dyaw)
    foups[name] = pose
    global CUR
    CUR = name
    best, t0, why = None, time.time(), ""
    for seed in range(SEEDS):
        try:
            c = RackShelfController(ik, [(name, D["dst"], D["slots"][D["dst"]])], foups, obst, arm_obst, home, log=lambda *a: None, seed=seed)
        except PlanError as e:
            why = str(e).split("\n")[-1][:120]
            continue
        if best is None or c.total_T < best.total_T:
            best = c
    if best is None:
        return name, (dx, dy, dyaw), pose, None, why, time.time() - t0
    return name, (dx, dy, dyaw), pose, dict(segments=best.segments, total_T=best.total_T, q_start=best.q_start), "", time.time() - t0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("input")
    ap.add_argument("--out", required=True)
    ap.add_argument("--procs", type=int, default=8)
    ap.add_argument("--obs-q", default=None, help="obs_pose_search.py 결과 json: 주면 모든 격자 동작이 그 칸 관찰 자세에서 시작 · 끝")
    ap.add_argument("--grid-mm", default=None, help="x · y 격자 (mm, 쉼표). 기본 -20,0,20")
    ap.add_argument("--grid-yaw", default=None, help="yaw 격자 (°, 쉼표). 기본 -2.5,0,2.5")
    ap.add_argument("--slots", default=None, help="이 칸들만 (쉼표)")
    ap.add_argument("--seeds", type=int, default=2, help="격자마다 계획기 seed 수 (가장 짧은 것)")
    a = ap.parse_args()
    gt = [float(v) / 1000 for v in a.grid_mm.split(",")] if a.grid_mm else None
    gy = [float(v) for v in a.grid_yaw.split(",")] if a.grid_yaw else None
    _init(a.input, a.obs_q, gt, a.seeds, gy)
    picks = a.slots.split(",") if a.slots else D["picks"]
    cases = [(n, dx, dy, dyw) for n in picks for dx, dy, dyw in itertools.product(GRID_T, GRID_T, GRID_Y)]
    out, t0 = {}, time.time()
    with Pool(a.procs, initializer=_init, initargs=(a.input, a.obs_q, gt, a.seeds, gy)) as p:
        for name, off, pose, plan, why, sec in p.imap_unordered(plan_one, cases):
            print(f"{name} dx {off[0] * 1000:+.0f} dy {off[1] * 1000:+.0f} dyaw {np.degrees(off[2]):+.1f}° "
                  f"{'OK %.1f s' % plan['total_T'] if plan else '실패 ' + why} ({sec:.0f} s)", flush=True)
            if plan:
                out.setdefault(name, []).append(dict(offset=off, pose=pose, **plan))
    pickle.dump(out, open(a.out, "wb"))
    print(f"끝 {time.time() - t0:.0f} s: " + ", ".join(f"{n} {len(v)}/{len(GRID_T) ** 2 * len(GRID_Y)}" for n, v in out.items()))


if __name__ == "__main__":
    main()
