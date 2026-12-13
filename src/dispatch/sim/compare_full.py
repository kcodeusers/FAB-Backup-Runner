"""전체 팹 모드 A vs C, 시나리오별 몬테카를로.
python3 sim/compare_full.py --seeds 10 --scenario all              # 팀 3D 팹(fab_nnfc.usd) 그대로
python3 sim/compare_full.py --fab full --seeds 10 --scenario all   # 논문 수치 10베이 참고 팹"""
import argparse
import statistics as stats
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from sim.full_fab_sim import run  # noqa: E402

SCENARIOS = {
    "full": {
        "base": dict(),                               # OHT 60대·AMR 6대, 고장 2회
        "breakdowns": dict(oht_breakdowns=12),        # 측정 중 OHT 고장 정차(5분) 12회 → 레일 정체
        "dense_oht": dict(n_oht=80),                  # OHT 과밀 → 합류·구간 정체
        "lean_oht": dict(n_oht=40),                   # OHT 부족
    },
    "nnfc": {
        "base": dict(),                               # USD 그대로: OHT 24대, AMR 4대, 고장 2회
        "breakdowns": dict(oht_breakdowns=12),
        "busy": dict(lots=220),                       # 재공 많음 → 운반 수요 증가
        "lean_oht": dict(n_oht=12),                   # OHT 절반
    },
}
KEYS = ["moves_per_h", "lots_processed_per_h", "delivery_avg_s", "delivery_p95_s", "hot_delivery_avg_s",
        "qtime_violations", "photo_util_pct", "amr_moves"]


def ci(xs):
    xs = [x for x in xs if x == x]
    if len(xs) < 2:
        return (xs[0] if xs else float("nan")), 0.0
    return stats.mean(xs), 1.96 * stats.stdev(xs) / len(xs) ** 0.5


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", type=int, default=10)
    ap.add_argument("--scenario", default="base", help="base / lean_oht / breakdowns / fleet_80 / all")
    ap.add_argument("--hours", type=float, default=1.0)
    ap.add_argument("--fab", default="nnfc", choices=["nnfc", "full"])
    a = ap.parse_args()
    sc = SCENARIOS[a.fab]
    names = list(sc) if a.scenario == "all" else [a.scenario]
    for name in names:
        t0 = time.time()
        rows = [run(s, m, fab=a.fab, duration=a.hours * 3600, warmup=900, **sc[name])
                for m in ("A", "C") for s in range(a.seeds)]
        print(f"\n[{a.fab}/{name}] seeds={a.seeds} hours={a.hours} {sc[name]}  ({time.time() - t0:.0f}s)")
        print(f"{'KPI':22s}{'mode A':>20s}{'mode C':>20s}{'C vs A':>10s}")
        for k in KEYS:
            ma, ea = ci([r[k] for r in rows if r["mode"] == "A"])
            mc, ec = ci([r[k] for r in rows if r["mode"] == "C"])
            delta = f"{(mc - ma) / ma * 100:+.1f}%" if ma else ""
            print(f"{k:22s}{ma:12.1f} ±{ea:5.1f}{mc:12.1f} ±{ec:5.1f}{delta:>10s}")


if __name__ == "__main__":
    main()
