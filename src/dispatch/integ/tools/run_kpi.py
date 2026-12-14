"""2차 통합 Isaac 실행 KPI: python3 integ/tools/run_kpi.py OUT (run_fbr_trial.py --output 폴더)

- 접촉: 바닥 · 자기 몸끼리 · '자기 랙 위에 실린 Pod 받침'(정상 운반)을 뺀 모든 접촉 → 팔/그리퍼 vs 장비·선반·Pod, 차체 vs 무엇이든
- AMR 간격: 두 차체 외곽(팀 footprint) 사이 최소 거리 (기준 ≥ 0.3 m)
- 사람: workers.jsonl 의 작업자(반지름 0.25 m 원)와 차체 외곽 최소 거리, 겹침(충돌) 횟수
- 도킹 · 상태: 실행기 state.jsonl 에서 도킹한 정차 수 · 도킹 오차
"""
import bisect
import collections
import json
import math
import sys
from pathlib import Path

import numpy as np

FP = np.array([[.619, .384], [.619, -.384], [-1.192, -.384], [-1.192, .384]])
PERSON_R = 0.25


def edge_pts(p, n=40):
    c, s = math.cos(p[2]), math.sin(p[2])
    R = np.array([[c, -s], [s, c]])
    e = [FP[k] + (FP[(k + 1) % 4] - FP[k]) * t for k in range(4) for t in np.linspace(0, 1, n)]
    return np.array(e) @ R.T + np.array(p[:2])


def inside(P, p):
    c, s = math.cos(p[2]), math.sin(p[2])
    q = (np.atleast_2d(P) - np.array(p[:2])) @ np.array([[c, -s], [s, c]])
    return (q[:, 0] <= .619) & (q[:, 0] >= -1.192) & (np.abs(q[:, 1]) <= .384)


def gap(p, q):
    a, b = edge_pts(p), edge_pts(q)
    if inside(a, q).any() or inside(b, p).any():
        return 0.0
    return float(np.sqrt(((a[:, None] - b[None]) ** 2).sum(-1)).min())


def point_dist(p, xy):
    if inside(np.array(xy), p)[0]:
        return 0.0
    return float(np.sqrt(((edge_pts(p, 60) - np.array(xy)) ** 2).sum(-1)).min())


def main(out):
    out = Path(out)
    run = out / "run"
    rep = {}
    c = collections.Counter()
    span = {}
    minsep = {}
    for line in open(run / "contacts.jsonl"):
        d = json.loads(line)
        a, b = d["collider0"], d["collider1"]
        if "Floor" in a or "Floor" in b:
            continue
        pa, pb = a.split("/"), b.split("/")
        ra, rb = (pa[2] if len(pa) > 2 else a), (pb[2] if len(pb) > 2 else b)
        if ra == rb:
            continue
        if "current_rack" in a + b and "FOUPs" in a + b and "BasePlate" in a + b:
            continue          # 랙 칸에 실린 Pod 받침 = 정상 운반
        if ("current_rack" in a and rb == "") or ("current_rack" in b and ra == ""):
            continue
        k = (ra + "/" + "/".join(pa[3:6]), rb + "/" + "/".join(pb[3:5]))
        c[k] += 1
        span.setdefault(k, [d["t"], d["t"]])[1] = d["t"]
        sep = [x for x in d.get("separation", []) if x is not None]
        imp = max((float(np.linalg.norm(v)) for v in d.get("impulse", [])), default=0.0)
        mn = minsep.setdefault(k, [9.0, 0.0])
        mn[0] = min([mn[0]] + sep)
        mn[1] = max(mn[1], imp)
    # 닿음 = 겹침(분리 ≤ 1 mm) 또는 충격량 > 0. 근접 = PhysX 접촉 여유 안에 들어왔지만 떨어져 있고 힘 0
    rep["contacts"] = [dict(pair=k, n=n, t=[round(x, 1) for x in span[k]], min_sep_mm=round(1000 * minsep[k][0], 1),
                            max_impulse=round(minsep[k][1], 4),
                            kind="touch" if minsep[k][0] <= 0.001 or minsep[k][1] > 1e-6 else "near")
                       for k, n in c.most_common(20)]
    rep["touch_count"] = sum(1 for x in rep["contacts"] if x["kind"] == "touch")
    rep["near_count"] = sum(1 for x in rep["contacts"] if x["kind"] == "near")
    S = {}
    for n, f in [("amr_01", run / "state.jsonl"), ("amr_02", out / "peers/amr_02/run/state.jsonl")]:
        if f.exists():
            S[n] = [r for r in (json.loads(x) for x in open(f)) if r.get("pose")]
    if len(S) == 2:
        A, B = S["amr_01"], S["amr_02"]
        tb = [r["stamp"] for r in B]
        mg, at, md = 9.0, None, 99.0
        for r in A[::2]:
            i = bisect.bisect_left(tb, r["stamp"])
            if i >= len(B):
                break
            d = math.dist(r["pose"][:2], B[i]["pose"][:2])
            md = min(md, d)
            if d < 4:
                g = gap(r["pose"], B[i]["pose"])
                if g < mg:
                    mg, at = g, (round(r["stamp"], 1), [round(v, 2) for v in r["pose"]], [round(v, 2) for v in B[i]["pose"]])
        rep["amr_min_center_m"] = round(md, 2)
        rep["amr_min_gap_m"] = round(mg, 3) if mg < 9 else None
        rep["amr_min_gap_at"] = at
    for n, L in S.items():
        docks, prev = [], None
        for r in L:
            if r["state"] == "DOCKED" and prev != "DOCKED":
                docks.append((round(r["stamp"], 1), r["station_id"], round(1000 * r["dock_error_m"], 1)))
            prev = r["state"]
        rep[f"{n}_docks"] = docks
        rep[f"{n}_sim_s"] = round(L[-1]["stamp"] - L[0]["stamp"], 1) if L else 0
        rep[f"{n}_faults"] = sorted({r["failure"] for r in L if r.get("failure")})
        # 가장 오래 같은 이동 상태에 머문 시간 (멈춤 감시: 연속 10회차 도킹 1065 s)
        lng, cur, t0 = (0.0, None), None, None
        for r in L:
            k = (r["state"], r.get("station_id"))
            if k != cur:
                cur, t0 = k, r["stamp"]
            elif r["state"] not in ("IDLE", "DOCKED", "ARM_HOLD") and r["stamp"] - t0 > lng[0]:
                lng = (r["stamp"] - t0, f"{k[0]} {k[1]} @ {t0:.0f}")
        rep[f"{n}_longest_state_s"] = [round(lng[0], 1), lng[1]]
    wf = run / "workers.jsonl"
    if wf.exists():
        mind, hits, t_hit = 99.0, 0, []
        per = collections.defaultdict(lambda: 99.0)
        for line in open(wf):
            d = json.loads(line)
            for rid, p in d["robots"].items():
                for wn, xy in d["workers"].items():
                    if math.dist(p[:2], xy) > 3.5:
                        continue
                    dd = point_dist(p, xy) - PERSON_R
                    per[rid] = min(per[rid], dd)
                    if dd < mind:
                        mind = dd
                    if dd <= 0:
                        hits += 1
                        t_hit.append(d["t"])
        rep["worker_min_dist_m"] = round(mind, 3)
        rep["worker_min_by_robot"] = {k: round(v, 3) for k, v in per.items()}
        rep["worker_overlap_samples"] = hits
        rep["worker_overlap_t"] = t_hit[:10]
    print(json.dumps(rep, ensure_ascii=False, indent=1))
    (out / "kpi.json").write_text(json.dumps(rep, ensure_ascii=False, indent=1))


if __name__ == "__main__":
    main(sys.argv[1])
