"""모드 A vs C 몬테카를로 비교: python -m sim.compare --seeds 30 --traffic 1.0"""
import argparse
import csv
import statistics as stats
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from sim.fab_sim import run  # noqa: E402

KEYS = ["makespan_s", "throughput_pph", "transport_wait_s", "bottleneck_idle_s", "tool_idle_s",
        "hot_cycle_s", "normal_cycle_s", "qtime_violations", "amr_done", "oht_done", "staging_moves"]


def ci(xs):
    xs = [x for x in xs if x == x]
    if len(xs) < 2:
        return (xs[0] if xs else float("nan")), 0.0
    return stats.mean(xs), 1.96 * stats.stdev(xs) / len(xs) ** 0.5


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", type=int, default=30)
    ap.add_argument("--traffic", type=float, default=1.0)
    ap.add_argument("--pods", type=int, default=16)
    ap.add_argument("--amr", type=int, default=2)
    ap.add_argument("--oht", type=int, default=2)
    ap.add_argument("--csv", default="")
    a = ap.parse_args()
    rows = []
    for mode in ("A", "C"):
        for s in range(a.seeds):
            rows.append(run(s, mode, traffic_level=a.traffic, pods=a.pods, n_amr=a.amr, n_oht=a.oht))
    print(f"seeds={a.seeds} traffic={a.traffic} pods={a.pods} oht={a.oht} amr={a.amr}")
    print(f"{'KPI':22s}{'mode A':>22s}{'mode C':>22s}{'C vs A':>10s}")
    for k in KEYS:
        ma, ea = ci([r[k] for r in rows if r["mode"] == "A"])
        mc, ec = ci([r[k] for r in rows if r["mode"] == "C"])
        delta = f"{(mc - ma) / ma * 100:+.1f}%" if ma else ""
        print(f"{k:22s}{ma:14.1f} ±{ea:6.1f}{mc:14.1f} ±{ec:6.1f}{delta:>10s}")
    if a.csv:
        with open(a.csv, "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0]))
            w.writeheader()
            w.writerows(rows)


if __name__ == "__main__":
    main()
