"""관찰 자세 후보마다 '그 자세에서 시작해 명목 Pod 를 집어 랙에 놓는 계획이 되는가' 확인 -> 되는 것 중 점수 1등

    python3 tools/obs_pose_verify.py runs/templates/plan_input.pkl runs/templates/obs_cands.json --out runs/templates/obs_q3.json --procs 12
왜: 비전에 좋은(정면에 가까운) 관찰 자세가 계획은 안 될 수 있다 (L0_1 0.55 m 정면 -> 격자 75개 중 2개, 2026-12-13)
"""
import argparse
import json
import os
import sys
from multiprocessing import Pool
from pathlib import Path

os.environ.setdefault("FAB_INSERT", "center")
sys.path.insert(0, str(Path(__file__).resolve().parent))
import template_grid as TG  # noqa: E402


def one(job):
    name, i, cand, path = job
    TG._init(path, None)
    TG.OBS_Q = {name: cand}
    TG.RackShelfController._home_sols = TG._home_obs
    _, _, _, plan, why, sec = TG.plan_one((name, 0.0, 0.0, 0.0))
    return name, i, plan["total_T"] if plan else None, why, sec


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("input")
    ap.add_argument("cands")
    ap.add_argument("--out", required=True)
    ap.add_argument("--procs", type=int, default=12)
    ap.add_argument("--slots", default=None)
    a = ap.parse_args()
    C = json.load(open(a.cands))
    slots = a.slots.split(",") if a.slots else list(C)
    jobs = [(n, i, c, a.input) for n in slots for i, c in enumerate(C[n]["cands"])]
    ok = {}
    with Pool(a.procs) as p:
        for name, i, T, why, sec in p.imap_unordered(one, jobs):
            c = C[name]["cands"][i]
            print(f"{name} 후보 {i} ({c['back']} m, 좌우 {c['az']:+.0f}°, 위아래 {c['el']:+.0f}°): "
                  f"{'OK %.1f s' % T if T else '실패 ' + why[:80]} ({sec:.0f} s)", flush=True)
            if T:
                ok.setdefault(name, []).append(i)
    out = dict(C)
    for n in slots:
        if ok.get(n):
            i = min(ok[n])
            c = C[n]["cands"][i]
            out[n] = dict(q=c["q"], back=c["back"], az=c["az"], el=c["el"], n_ok=C[n]["n_ok"])
            print(f"=> {n}: 후보 {i} ({c['back']} m, 좌우 {c['az']:+.0f}°, 위아래 {c['el']:+.0f}°), 계획 되는 후보 {len(ok[n])}/{len(C[n]['cands'])}")
        else:
            print(f"=> {n}: 계획 되는 후보 없음, 원래 자세 유지")
    for n in out:
        out[n].pop("cands", None)
    json.dump(out, open(a.out, "w"), ensure_ascii=False, indent=1)


if __name__ == "__main__":
    main()
