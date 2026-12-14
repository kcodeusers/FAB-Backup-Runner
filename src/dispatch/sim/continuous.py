"""연속 운반 시뮬레이션 (끊지 않고 오래 돌림): AMR 2대가 스토커 적재 → 장비 배달·회수 → 스토커… 를 계속,
작업자 2명(규칙 기반 상태기계)이 장비·선반 사이를 걷고 머물며, 카트·트레이가 가끔 놓였다 치워진다.

isaac_amr_executor 와 같은 NavFleet(raycast 센서) 를 쓰므로 Isaac 에서의 판단과 같다 (시간만 고정 dt).

    cd src/dispatch
    python3 -m sim.continuous --minutes 60 --seed 1              # 한 판 (요약 + 사건 로그)
    python3 -m sim.continuous --minutes 120 --seeds 1 2 3 4 5 6 --jobs 6     # 여러 시드 병렬 요약

지표 (누적)
  운반 횟수, 운반 시간 평균/최악, 평균 속도(거리/시간), 운반당 멈춤 횟수·멈춤 시간·안전정지 횟수·양보 시간,
  AMR 끼리 최소 간격 · 0.3 m 아래로 내려간 횟수, AMR→사람/물체 충돌(로봇 잘못) · 접촉(사람이 걸어와 닿음 포함),
  멈춤 감시: 30 s 넘게 목표에 가까워지지 않으면 시각·자세·상태를 기록.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from isaac_control.avoid_test import gap  # noqa: E402
from isaac_control.continuous_jobs import STOCKER, Dispatcher  # noqa: E402
from isaac_control.isaac_nav import NavFleet  # noqa: E402
from isaac_control.practice_map import DEFAULT_START, PracticeMap  # noqa: E402
from sim.avoid_world import World  # noqa: E402
from sim.workers import make_workers  # noqa: E402

TRIP_TIMEOUT = 300.0
STALL_S = 30.0


def gapp(a, b):
    return gap({"x": a[0], "y": a[1], "yaw": a[2]}, {"x": b[0], "y": b[1], "yaw": b[2]})


def run(seed=1, minutes=60.0, dt=1 / 30, mode="fusion", workers=2, clutter=True, verbose=False):
    pm = PracticeMap()
    names = sorted(DEFAULT_START)
    movers = make_workers(seed, workers, clutter)
    fleet = NavFleet(names, mode, "raycast", movers)
    world = fleet.world
    pose = {n: tuple(DEFAULT_START[n]) for n in names}
    stop_poses = {s: pm.pose(s) for s in list(pm.stops) + ["home", "charger"]}
    start_at = {}
    for n, p in pose.items():
        for s, q in stop_poses.items():
            if math.dist(p[:2], q[:2]) < 0.2:
                start_at[n] = s
    disp = Dispatcher(names, stop_poses, gap, seed, start_at)
    robot = fleet.robot
    ready = {n: 1.0 + 2.0 * k for k, n in enumerate(names)}
    trip = {}
    moving = set()
    trips, events = [], []
    M = {"min_gap": 9.0, "gap_viol": 0, "collisions": 0, "contacts": 0, "min_person": 9.0, "aborts": 0,
         "min_person_moving": 9.0, "near03_moving": 0, "near05_moving": 0, "near03_still": 0,
         "near03_amr_fault": 0, "min_person_amr_closing": 9.0, "near02_amr_fault": 0, "near01_amr_fault": 0}
    prev_rb = {}
    near_in = {}                 # (로봇, 사람, 기준) → 지금 그 안에 있음
    in_viol = False
    touching = {n: set() for n in names}
    T = minutes * 60.0
    t = 0.0
    k = 0
    wall = time.time()

    def log(msg):
        events.append((round(t, 1), msg))
        if verbose:
            print(f"[{t:7.1f}] {msg}", flush=True)

    while t < T:
        # 작업 배정
        for n in names:
            if n in moving or t < ready[n]:
                continue
            p = pose[n]
            task = disp.next_task(n, p)
            if task is None:
                ready[n] = t + 2.0
                continue
            s, kind = task
            if kind == "LOAD_HERE":
                w, note = disp.arrive(n)
                ready[n] = t + w
                log(f"{n} {s} {note}")
                continue
            a = disp.agents[n]
            x, y, yaw = stop_poses[s]
            fleet.set_goal(n, x, y, yaw, payload_kg=a.payload_kg)
            nv = fleet.navs[n]
            trip[n] = {"t0": t, "stop": s, "kind": kind, "kg": a.payload_kg, "base": dict(nv.stats),
                       "best": math.dist(p[:2], (x, y)), "best_t": t, "from": [round(v, 2) for v in p]}
            moving.add(n)
        pose = fleet.tick(t, pose, moving)
        # 도착·시간 초과
        for n in list(moving):
            tr = trip[n]
            nv = fleet.navs[n]
            if fleet.arrived(n) or t - tr["t0"] > TRIP_TIMEOUT:
                ok = fleet.arrived(n)
                st = nv.stats
                b = tr["base"]
                rec = {"robot": n, "stop": tr["stop"], "kind": tr["kind"], "kg": tr["kg"], "ok": ok,
                       "t0": round(tr["t0"], 1), "s": round(t - tr["t0"], 1),
                       "dist": round(st["dist"] - b["dist"], 2), "stops": st["stops"] - b["stops"],
                       "stop_s": round(st["stop_s"] - b["stop_s"], 1), "estop_ev": st["estop_ev"] - b["estop_ev"],
                       "estop_s": round((st["estops"] - b["estops"]) * 0.1, 1),
                       "yield_s": round(st["yield_s"] - b["yield_s"], 1),
                       "recov": st["recoveries"] - b["recoveries"]}
                trips.append(rec)
                moving.discard(n)
                if ok:
                    w, note = disp.arrive(n)
                    ready[n] = t + w
                    if verbose:
                        log(f"{n} → {tr['stop']} {rec['s']}s 멈춤 {rec['stops']} 급정지 {rec['estop_ev']}; {note}")
                else:
                    M["aborts"] += 1
                    nv.state = "IDLE"
                    disp.abort(n)
                    ready[n] = t + 2.0
                    log(f"[시간초과] {n} → {tr['stop']} 자세 {tuple(round(v, 2) for v in pose[n])} 상태 {nv.state}")
        # 감시 (0.1 s 마다)
        if k % 3 == 0:
            g = gapp(pose[names[0]], pose[names[1]])
            M["min_gap"] = min(M["min_gap"], g)
            if g < 0.3 and not in_viol:
                M["gap_viol"] += 1
                log(f"[간격] AMR 간격 {g:.2f} m {[(n, fleet.navs[n].state, tuple(round(v, 2) for v in pose[n])) for n in names]}")
            in_viol = g < 0.3
            rad = {n: (pose[n][0], pose[n][1], math.radians(pose[n][2])) for n in names}
            for n in names:
                rb = world.robot_box_at(rad[n], n)
                nv = fleet.navs[n]
                v, w_ = fleet.vel[n]
                now = set()
                for m in world.movers:
                    for bx in m.boxes(t):
                        if abs(bx.cx - rb.cx) > 3 or abs(bx.cy - rb.cy) > 3:
                            continue
                        if World.overlap(rb, bx):
                            now.add(bx.name)
                        elif bx.name.startswith("worker"):
                            cl = world.clearance(rb, bx)
                            M["min_person"] = min(M["min_person"], cl)
                            # 사람 거리 지표: AMR 이 움직이는 중(|v|>0.05 또는 |w|>0.1)인지, 서 있는데 사람이 다가왔는지 구분
                            mv = abs(v) > 0.05 or abs(w_) > 0.1
                            # AMR 잘못: 사람은 그대로 두고 AMR 이 0.1 s 전 자리에서 지금 자리로 오며 가까워졌나
                            pr = prev_rb.get(n)
                            amr_closing = mv and pr is not None and cl < world.clearance(pr, bx) - 1e-4
                            if cl < 0.3 and amr_closing:
                                kk2 = (n, bx.name, "fault")
                                if not near_in.get(kk2):
                                    M["near03_amr_fault"] += 1
                                    log(f"[사람근접-AMR] {n} ↔ {bx.name} {cl:.2f} m v={v:.2f} w={w_:.2f} 상태 {nv.state} "
                                        f"자세 {tuple(round(q, 2) for q in pose[n])}")
                                near_in[kk2] = True
                            elif cl >= 0.35:
                                near_in[(n, bx.name, "fault")] = False
                            if amr_closing:
                                for thr2, key2 in ((0.2, "near02_amr_fault"), (0.1, "near01_amr_fault")):
                                    k3 = (n, bx.name, key2)
                                    if cl < thr2 and not near_in.get(k3):
                                        M[key2] += 1
                                    near_in[k3] = cl < thr2 + 0.05
                            if mv:
                                M["min_person_amr_closing"] = min(M["min_person_amr_closing"], cl) if amr_closing else M["min_person_amr_closing"]
                            if mv:
                                M["min_person_moving"] = min(M["min_person_moving"], cl)
                            for thr, key in ((0.3, "near03_moving" if mv else "near03_still"), (0.5, "near05_moving" if mv else None)):
                                kk = (n, bx.name, thr)
                                inside = cl < thr
                                if inside and not near_in.get(kk) and key:
                                    M[key] += 1
                                    if thr == 0.3:
                                        log(f"[사람근접] {n} ↔ {bx.name} {cl:.2f} m {'AMR 주행 중' if mv else 'AMR 정지 중(사람이 다가옴)'} "
                                            f"v={v:.2f} w={w_:.2f} 상태 {nv.state} 자세 {tuple(round(q, 2) for q in pose[n])}")
                                near_in[kk] = inside
                prev_rb[n] = rb
                new = now - touching[n]
                for name in new:
                    M["contacts"] += 1
                    bx = next(b for m in world.movers for b in m.boxes(t) if b.name == name)
                    th = rad[n][2]
                    lx = math.cos(th) * (bx.cx - rad[n][0]) + math.sin(th) * (bx.cy - rad[n][1])
                    cxl = 0.5 * (robot.x_min + robot.x_max)
                    fault = (v > 0.1 and lx > cxl + 0.2) or (v < -0.1 and lx < cxl - 0.2) or abs(w_) > 0.1
                    if fault:
                        M["collisions"] += 1
                    log(f"[{'충돌' if fault else '접촉'}] {n} ↔ {name} v={v:.2f} w={w_:.2f} 상태 {nv.state} "
                        f"자세 {tuple(round(q, 2) for q in pose[n])}")
                touching[n] = now
            for n in moving:
                tr = trip[n]
                gx, gy = stop_poses[tr["stop"]][:2]
                d = math.dist(pose[n][:2], (gx, gy))
                if d < tr["best"] - 0.3:
                    tr["best"], tr["best_t"] = d, t
                elif t - tr["best_t"] > STALL_S:
                    nv = fleet.navs[n]
                    near = [(m.name, tuple(round(c, 1) for c in m.origin(t))) for m in world.movers
                            if m.boxes(t) and math.dist(m.origin(t), pose[n][:2]) < 3.0]
                    log(f"[멈춤감시] {n} → {tr['stop']} {STALL_S:.0f}s 진전 없음 자세 {tuple(round(v, 2) for v in pose[n])} "
                        f"상태 {nv.state} 양보대상 {fleet.tm.yield_to.get(n)} 근처 {near} info {nv.info}")
                    tr["best_t"] = t
        t += dt
        k += 1
    for m in movers:
        for e in getattr(m, "log", []):
            pass
    M["dock_err"] = [e for nv in fleet.navs.values() for e in nv.stats.get("dock_err", [])]
    M["state_s"] = {}
    for nv in fleet.navs.values():
        for k, v_ in nv.stats.get("state_s", {}).items():
            M["state_s"][k] = M["state_s"].get(k, 0.0) + v_
    return summarize(trips, M, events, seed, minutes, time.time() - wall), trips, events, movers


def summarize(trips, M, events, seed, minutes, wall):
    ok = [r for r in trips if r["ok"]]
    n = max(len(ok), 1)
    s = [r["s"] for r in ok]
    dist = sum(r["dist"] for r in ok)
    out = {"seed": seed, "분": minutes, "운반": len(ok), "시간초과": M["aborts"],
           "운반시간 평균": round(float(np.mean(s)) if s else 0, 1),
           "p95": round(float(np.percentile(s, 95)) if s else 0, 1), "최악": max(s, default=0),
           "평균속도": round(dist / max(sum(s), 1e-6), 3),
           "멈춤/운반": round(sum(r["stops"] for r in ok) / n, 2),
           "멈춤s/운반": round(sum(r["stop_s"] for r in ok) / n, 1),
           "급정지/운반": round(sum(r["estop_ev"] for r in ok) / n, 2),
           "양보s/운반": round(sum(r["yield_s"] for r in ok) / n, 1),
           "AMR최소간격": round(M["min_gap"], 2), "간격위반": M["gap_viol"],
           "충돌": M["collisions"], "접촉": M["contacts"], "사람최소거리": round(M["min_person"], 2),
           "사람최소거리(AMR주행중)": round(M["min_person_moving"], 2),
           "사람<0.3m(주행중)": M["near03_moving"], "사람<0.5m(주행중)": M["near05_moving"],
           "사람<0.3m(AMR정지·사람접근)": M["near03_still"],
           "사람<0.3m(AMR이 다가감)": M["near03_amr_fault"], "사람<0.2m(AMR이 다가감)": M["near02_amr_fault"],
           "사람<0.1m(AMR이 다가감)": M["near01_amr_fault"], "사람최소(AMR이 다가갈 때)": round(M["min_person_amr_closing"], 2),
           "멈춤감시": sum(1 for _, e in events if e.startswith("[멈춤감시]")), "계산s": round(wall)}
    de = np.array(M.get("dock_err") or [(0, 0, 0)], float)
    out["시간당운반"] = round(len(ok) / (minutes / 60), 1)
    out["상태s/운반"] = {k: round(v_ / max(1, out.get("운반", 1)), 1) for k, v_ in sorted(M.get("state_s", {}).items())}
    out["도킹오차"] = {"n": len(M.get("dock_err") or []), "위치max_cm": round(100 * float(np.hypot(de[:, 0], de[:, 1]).max()), 1),
                   "위치평균_cm": round(100 * float(np.hypot(de[:, 0], de[:, 1]).mean()), 1),
                   "각max_deg": round(float(np.abs(de[:, 2]).max()), 2), "각평균_deg": round(float(np.abs(de[:, 2]).mean()), 2)}
    return out


def _one(job):
    import subprocess
    seed, minutes, extra, outdir = job
    cmd = [sys.executable, "-m", "sim.continuous", "--seed", str(seed), "--minutes", str(minutes), "--json"] + extra
    if outdir:
        cmd += ["--events", f"{outdir}/events_{seed}.txt", "--trips", f"{outdir}/trips_{seed}.jsonl"]
    import os
    env = dict(os.environ, PYTHONHASHSEED="0")     # 집합 순서 고정 → 같은 시드는 같은 결과 (재현·디버그용)
    p = subprocess.run(cmd, cwd=Path(__file__).resolve().parents[1], capture_output=True, text=True, env=env)
    line = [ln for ln in p.stdout.splitlines() if ln.startswith("{")]
    return json.loads(line[-1]) if line else {"seed": seed, "오류": p.stderr[-800:]}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--seeds", type=int, nargs="*")
    ap.add_argument("--minutes", type=float, default=30.0)
    ap.add_argument("--dt", type=float, default=1 / 30)
    ap.add_argument("--mode", default="fusion")
    ap.add_argument("--workers", type=int, default=2)
    ap.add_argument("--no-clutter", action="store_true")
    ap.add_argument("--jobs", type=int, default=8)
    ap.add_argument("--out", help="여러 시드: 사건·운반 기록을 이 폴더에")
    ap.add_argument("--events")
    ap.add_argument("--trips")
    ap.add_argument("--json", action="store_true")
    ap.add_argument("-v", "--verbose", action="store_true")
    a = ap.parse_args()
    if a.seeds:
        from concurrent.futures import ThreadPoolExecutor
        extra = ["--dt", str(a.dt), "--mode", a.mode, "--workers", str(a.workers)] + (["--no-clutter"] if a.no_clutter else [])
        if a.out:
            Path(a.out).mkdir(parents=True, exist_ok=True)
        with ThreadPoolExecutor(a.jobs) as ex:
            res = list(ex.map(_one, [(s, a.minutes, extra, a.out) for s in a.seeds]))
        for r in res:
            print(json.dumps(r, ensure_ascii=False))
        good = [r for r in res if "운반" in r]
        if good:
            tot = {"시드": len(good), "총 시간(h)": round(len(good) * a.minutes / 60, 1),
                   "운반": sum(r["운반"] for r in good), "시간초과": sum(r["시간초과"] for r in good),
                   "운반시간 평균": round(np.mean([r["운반시간 평균"] for r in good]), 1),
                   "최악": max(r["최악"] for r in good),
                   "평균속도": round(np.mean([r["평균속도"] for r in good]), 3),
                   "멈춤/운반": round(np.mean([r["멈춤/운반"] for r in good]), 2),
                   "멈춤s/운반": round(np.mean([r["멈춤s/운반"] for r in good]), 1),
                   "급정지/운반": round(np.mean([r["급정지/운반"] for r in good]), 2),
                   "양보s/운반": round(np.mean([r["양보s/운반"] for r in good]), 1),
                   "AMR최소간격": min(r["AMR최소간격"] for r in good),
                   "간격위반": sum(r["간격위반"] for r in good), "충돌": sum(r["충돌"] for r in good),
                   "접촉": sum(r["접촉"] for r in good), "멈춤감시": sum(r["멈춤감시"] for r in good),
                   "시간당운반": round(sum(r["운반"] for r in good) / (len(good) * a.minutes / 60), 1),
                   "사람최소(주행중)": min(r["사람최소거리(AMR주행중)"] for r in good),
                   "사람<0.3m(주행중)": sum(r["사람<0.3m(주행중)"] for r in good),
                   "사람<0.5m(주행중)": sum(r["사람<0.5m(주행중)"] for r in good),
                   "사람<0.3m(정지·사람접근)": sum(r["사람<0.3m(AMR정지·사람접근)"] for r in good),
                   "사람<0.3m(AMR이 다가감)": sum(r["사람<0.3m(AMR이 다가감)"] for r in good),
                   "사람<0.2m(AMR이 다가감)": sum(r["사람<0.2m(AMR이 다가감)"] for r in good),
                   "사람<0.1m(AMR이 다가감)": sum(r["사람<0.1m(AMR이 다가감)"] for r in good),
                   "사람최소(AMR이 다가갈 때)": min(r["사람최소(AMR이 다가갈 때)"] for r in good),
                   "도킹오차": {"위치max_cm": max(r["도킹오차"]["위치max_cm"] for r in good),
                              "위치평균_cm": round(np.mean([r["도킹오차"]["위치평균_cm"] for r in good]), 1),
                              "각max_deg": max(r["도킹오차"]["각max_deg"] for r in good),
                              "각평균_deg": round(np.mean([r["도킹오차"]["각평균_deg"] for r in good]), 2)}}
            ks = sorted({k for r in good for k in r.get("상태s/운반", {})})
            tot["상태s/운반"] = {k: round(sum(r.get("상태s/운반", {}).get(k, 0) * r["운반"] for r in good) / max(1, tot["운반"]), 1) for k in ks}
            print("합계", json.dumps(tot, ensure_ascii=False))
        return
    summ, trips, events, movers = run(a.seed, a.minutes, a.dt, a.mode, a.workers, not a.no_clutter, a.verbose)
    if a.events:
        lines = [f"[{t:7.1f}] {e}" for t, e in events]
        for m in movers:
            lines += [f"[{t:7.1f}] ({m.name}) {e}" for t, e in getattr(m, "log", [])]
        Path(a.events).write_text("\n".join(sorted(lines)))
    if a.trips:
        Path(a.trips).write_text("\n".join(json.dumps(r, ensure_ascii=False) for r in trips))
    print(json.dumps(summ, ensure_ascii=False))


if __name__ == "__main__":
    main()
