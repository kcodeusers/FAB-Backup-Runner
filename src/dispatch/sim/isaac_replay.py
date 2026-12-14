"""Isaac 회피 테스트(avoid_test)를 Isaac 없이 그대로 재현하는 오프라인 하네스.

isaac_amr_executor --avoid fusion --obstacles demo 와 같은 NavFleet·데모 장애물·시작 자세를 쓰고,
Isaac 프레임 대신 고정 dt 로 시간을 진행한다. 데모 장애물(작업자)은 실행기 시작 시각 기준으로 움직이므로
명령을 보내는 시각(--t0)에 따라 결과가 달라진다 → 여러 시각을 훑어서 실패율을 본다.

    cd src/dispatch
    python3 -m sim.isaac_replay --legs 3 --t0 2 4 6 8 10
    python3 -m sim.isaac_replay --sweep            # 명령 시각 8개 × 로봇 처리 순서(해시 시드) 3개 = 24회 병렬

로봇을 도는 순서(set 순서)가 PYTHONHASHSEED 에 따라 바뀌고 결과도 달라진다 → --sweep 은 시드를 바꿔 따로 돌린다.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from isaac_control.avoid_test import LEGS, gap  # noqa: E402
from isaac_control.isaac_nav import NavFleet, demo_movers  # noqa: E402
from isaac_control.practice_map import DEFAULT_START, PracticeMap  # noqa: E402


def run(t0=2.0, legs=3, timeout=150.0, dt=1 / 30, mode="fusion", log=None):
    pm = PracticeMap()
    names = sorted(DEFAULT_START)
    fleet = NavFleet(names, mode, "raycast", demo_movers())
    pose = {n: tuple(DEFAULT_START[n]) for n in names}
    t = 0.0
    while t < t0:                                   # 명령 전 대기 (작업자는 계속 움직임)
        pose = fleet.tick(t, pose, set())
        t += dt
    rows = []
    for i, leg in enumerate(LEGS[:legs]):
        moving = set(leg)
        for n, stop in leg.items():
            x, y, yaw = pm.pose(stop)
            fleet.set_goal(n, x, y, yaw)
        start, done, min_gap = t, {}, 9.0
        base = {n: dict(fleet.navs[n].stats) for n in leg}
        while moving and t - start < timeout:
            pose = fleet.tick(t, pose, moving)
            st = {n: {"x": p[0], "y": p[1], "yaw": p[2]} for n, p in pose.items()}
            min_gap = min(min_gap, gap(st["fabmover_01"], st["fabmover_02"]))
            for n in list(moving):
                if fleet.arrived(n):
                    moving.discard(n)
                    done[n] = round(t - start, 1)
            if log is not None and int(t * 10) != int((t - dt) * 10):
                log.append({"t": round(t, 2), "leg": i + 1, **{n: [round(v, 3) for v in pose[n]] + [fleet.navs[n].state, fleet.tm.yield_to.get(n), fleet.navs[n].stats["estops"]] for n in names}})
            t += dt
        row = {"구간": i + 1, "gap": round(min_gap, 2)}
        for n in leg:
            s = fleet.navs[n].stats
            row[n] = {"s": done.get(n), "estop": s["estops"] - base[n]["estops"],
                      "replan": s["replans"] - base[n]["replans"], "state": fleet.navs[n].state}
        row["ok"] = min_gap > 0.3 and all(n in done for n in leg)
        rows.append(row)
        for n in leg:                                # 다음 구간 전에 멈춤 (avoid_test 와 같음)
            fleet.navs[n].state = "IDLE"
    return rows


def sweep(t0s, seeds, legs, jobs):
    import os
    import subprocess
    import time
    procs, out = [], []
    todo = [(h, t0) for h in seeds for t0 in t0s]
    while todo or procs:
        while todo and len(procs) < jobs:
            h, t0 = todo.pop(0)
            env = dict(os.environ, PYTHONHASHSEED=str(h))
            p = subprocess.Popen([sys.executable, "-m", "sim.isaac_replay", "--legs", str(legs), "--t0", str(t0)],
                                 cwd=Path(__file__).resolve().parents[1], env=env, stdout=subprocess.PIPE, text=True)
            procs.append((h, t0, p))
        time.sleep(0.5)
        for item in list(procs):
            h, t0, p = item
            if p.poll() is not None:
                procs.remove(item)
                line = p.stdout.readline()
                out.append((h, t0, json.loads(line) if line.startswith("{") else None))
    ok, gaps, times = 0, [], []
    for h, t0, d in sorted(out):
        if d is None:
            print(f"seed{h} t0={t0} 오류")
            continue
        ok += d["ok"]
        for r in d["legs"]:
            gaps.append(r["gap"])
            times += [v["s"] for k, v in r.items() if k.startswith("fab") and v["s"]]
            if not r["ok"]:
                print(f"seed{h} t0={t0} 구간{r['구간']} gap={r['gap']}",
                      {k[-2:]: (v["s"], v["estop"], v["state"]) for k, v in r.items() if k.startswith("fab")})
    print(f"PASS {ok}/{len(out)}  AMR 최소 간격 {min(gaps)} m  평균 도착 {sum(times) / max(len(times), 1):.1f} s  "
          f"최장 {max(times, default=0):.1f} s")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--legs", type=int, default=3)
    ap.add_argument("--t0", type=float, nargs="+", default=[2.0, 4.0, 6.0, 8.0, 10.0])
    ap.add_argument("--timeout", type=float, default=150.0)
    ap.add_argument("--dt", type=float, default=1 / 30)
    ap.add_argument("--log", help="첫 t0 의 0.1 s 궤적을 JSONL 로 저장")
    ap.add_argument("--sweep", action="store_true", help="명령 시각 × 해시 시드 병렬 실행 요약")
    ap.add_argument("--seeds", type=int, nargs="+", default=[1, 2, 3])
    ap.add_argument("--jobs", type=int, default=24)
    a = ap.parse_args()
    if a.sweep:
        t0s = a.t0 if a.t0 != [2.0, 4.0, 6.0, 8.0, 10.0] else [2, 4, 6, 8, 10, 12, 14, 16]
        sweep(t0s, a.seeds, a.legs, a.jobs)
        return
    fails = 0
    for k, t0 in enumerate(a.t0):
        log = [] if (a.log and k == 0) else None
        rows = run(t0, a.legs, a.timeout, a.dt, log=log)
        ok = all(r["ok"] for r in rows)
        fails += not ok
        print(json.dumps({"t0": t0, "ok": ok, "legs": rows}, ensure_ascii=False))
        if log is not None:
            Path(a.log).write_text("\n".join(json.dumps(r, ensure_ascii=False) for r in log))
    print(f"PASS {len(a.t0) - fails}/{len(a.t0)}")


if __name__ == "__main__":
    main()
