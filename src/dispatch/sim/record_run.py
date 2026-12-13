"""시뮬 한 번을 돌려 차량 궤적을 JSON으로 저장 → Isaac Sim 3D 재생(isaac_control/isaac_fab_replay.py)용.

    python3 sim/record_run.py --mode C --minutes 20 --out results/nnfc_C.json
    python3 sim/record_run.py --mode C --breakdowns 12 --out results/nnfc_C_bd.json
"""
import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from sim.full_fab_sim import FullConfig, FullFabSim  # noqa: E402
from sim.tracking import Tracker  # noqa: E402


def record(fab="nnfc", mode="C", seed=0, skip=900.0, minutes=20.0, breakdowns=2, **kw):
    s = FullFabSim(FullConfig(seed=seed, mode=mode, fab=fab, warmup=skip, duration=minutes * 60,
                              oht_breakdowns=breakdowns, **kw))
    while s.t < skip:
        s.step()
    tr = Tracker(s)
    frames = []
    end = skip + minutes * 60
    while s.t < end:
        s.step()
        f = tr.frame()
        frames.append({"t": round(f["t"] - skip, 1),
                       "oht": {k: [round(v[0], 2), round(v[1], 2), round(v[2]), v[3], int(v[4])] for k, v in f["oht"].items()},
                       "amr": {k: [round(v[0], 2), round(v[1], 2), round(v[2]), v[3]] for k, v in f["amr"].items()},
                       "risk": {b: round(r, 2) for b, r in s.bay_risk.items() if r > 0.05},
                       "moves": s.log["moves"], "amr_moves": s.log["amr_moves"]})
    usd_ids = list(s.net.usd_vehicles)          # oht_000 → V00 ... (RailSim이 USD 순서대로 배치)
    return {"fab": fab, "mode": mode, "seed": seed, "dt": 1.0, "breakdowns": breakdowns,
            "oht_prims": {f"oht_{i:03d}": f"/World/OHT/{usd_ids[i % len(usd_ids)]}" for i in range(s.cfg.n_oht)},
            "kpi": s.kpis(), "frames": frames}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--fab", default="nnfc")
    ap.add_argument("--mode", default="C", choices=["A", "C"])
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--skip", type=float, default=900, help="기록 전에 빨리 돌릴 시간(초)")
    ap.add_argument("--minutes", type=float, default=20)
    ap.add_argument("--breakdowns", type=int, default=2)
    ap.add_argument("--out", default="results/nnfc_C.json")
    a = ap.parse_args()
    data = record(a.fab, a.mode, a.seed, a.skip, a.minutes, a.breakdowns)
    Path(a.out).parent.mkdir(parents=True, exist_ok=True)
    Path(a.out).write_text(json.dumps(data, separators=(",", ":"), ensure_ascii=False), encoding="utf-8")
    print(f"저장: {a.out}  프레임 {len(data['frames'])}  KPI {data['kpi']}")


if __name__ == "__main__":
    main()
