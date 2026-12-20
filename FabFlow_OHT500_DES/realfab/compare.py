"""실제 팹(SMAT2022) 모드 A vs C(AMR 비상용) vs C(AMR 상시) 몬테카를로 비교.

    python3 -m realfab.compare --seeds 5                 # 시나리오 3개 × 시드 5개 × 모드 2개 (CPU 코어 병렬)
    python3 -m realfab.compare --seeds 3 --scenario base --minutes 30

시나리오
- base      : SMAT2022 그대로 (OHT 500대)
- hynix_density : OHT 374대 (SK하이닉스 이천 팹 밀도 약 1,000대/30 km를 이 레일에 적용)
- breakdown : OHT 500대 + 측정 1시간 동안 인터베이 OHT 고장 정차 4회 (각 5분)
- oht_fail  : OHT 고장이 아무 때·아무 곳에서 (MTBF 250 h/대 → 시간당 약 2대, 70% 재기동 3~5분·30% 작업자 투입 15~40분, 실은 FOUP는 복구 후 이어서)
- rail_block: 장비 많은 인트라베이 1곳 레일 30분 차단 (OHT 진입 금지, AMR은 바닥으로)
- exceptions: 위 둘 + E84 이송 오류 1% (재시도 60~180 s) + 핫 랏 3배
"""
import argparse
import math
import os
import statistics
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from realfab.fab import RealConfig, RealFabSim  # noqa: E402
from realfab.report_json import dumps  # noqa: E402

SCENARIOS = {
    "base": {},
    # SK하이닉스 이천 팹 밀도: 2단 레일 약 30 km에 OHT 약 1,000대 (전자신문 2023-11-24) → 이 레일 11.21 km에 374대
    "hynix_density": {"n_oht": 374},
    "breakdown": {"oht_breakdowns": 4},
    # 예외 상황 (공개 통계 없음 → 아래 값은 시나리오 가정, README에 민감도)
    "oht_fail": {"oht_mtbf_h": 250.0},                   # OHT 500대 → 시간당 약 2대 고장 (30%는 작업자 투입 15~40분)
    "rail_block": {"rail_block_bays": 1},                # 장비 많은 인트라베이 1곳 레일 30분 정비 차단
    "exceptions": {"oht_mtbf_h": 250.0, "rail_block_bays": 1, "e84_error_p": 0.01, "hot_ratio": 0.078},
    # OHT 부족 (레거시·증설 중 라인, 차량 일부 정비 등): 대수만 줄임
    "oht_250": {"n_oht": 250},
    "oht_150": {"n_oht": 150},
}
KEYS = [("delivery_avg_s", "운반 평균(요청→하역, s)"), ("delivery_p95_s", "운반 p95 (s)"),
        ("hot_delivery_avg_s", "핫 랏 운반 평균 (s)"), ("oht_assign_wait_s", "OHT 배정 대기 (s)"),
        ("oht_empty_travel_s", "빈 차 이동 (s)"), ("oht_loaded_travel_s", "실은 차 이동 (s)"),
        ("tool_wait_transport_h", "장비 운반 대기 (장비·시간)"), ("oht_blocked_pct", "OHT 앞차 막힘 (%)"),
        ("oht_zone_wait_pct", "OHT 합류(ZCU) 대기 (%)"), ("moves_per_h", "운반 (건/h)"),
        ("steps_per_h", "공정 스텝 완료 (건/h)"), ("qtime_violations", "Q-time 위반"), ("amr_moves", "AMR 운반"),
        ("amr_event_moves", "AMR 상황 출동"), ("amr_handoff", "정체 시 OHT→AMR 인계"),
        ("amr_avg_load", "AMR 평균 적재 (개)"),
        ("amr_max_load", "AMR 최대 적재 (개)")]


VARIANTS = {"A": {"mode": "A"}, "Cb": {"mode": "C", "amr_role": "backup"}, "C": {"mode": "C", "amr_role": "regular"}}
NAMES = {"A": "A OHT만", "Cb": "C 비상AMR", "C": "C 상시AMR"}


def one(args):
    scen, mode, seed, minutes, slack = args
    cfg = RealConfig(seed=seed, duration=minutes * 60, amr_batch_slack=slack, **VARIANTS[mode], **SCENARIOS[scen])
    return scen, mode, seed, RealFabSim(cfg).run()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", type=int, default=5)
    ap.add_argument("--scenario", default="all", choices=["all", *SCENARIOS])
    ap.add_argument("--minutes", type=float, default=60)
    ap.add_argument("--workers", type=int, default=max(1, (os.cpu_count() or 2) - 1))
    ap.add_argument("--amr-slack", type=float, default=60.0,
                    help="AMR 다중 적재 허용 지연(초). 0 = OHT보다 늦어지면 안 묶음, 클수록 많이 묶음")
    ap.add_argument("--out", default=str(Path(__file__).resolve().parents[1] / "results" / "compare_real.txt"))
    a = ap.parse_args()
    scens = list(SCENARIOS) if a.scenario == "all" else [a.scenario]
    jobs = [(s, m, k, a.minutes, a.amr_slack) for s in scens for k in range(a.seeds) for m in VARIANTS]
    res = {}
    with ProcessPoolExecutor(a.workers) as ex:
        for scen, mode, seed, k in ex.map(one, jobs):
            res.setdefault(scen, {}).setdefault(mode, []).append(k)
            print(f"  {scen:9s} 시드 {seed} 모드 {mode}: 운반 평균 {k['delivery_avg_s']:.0f}s, "
                  f"p95 {k['delivery_p95_s']:.0f}s, {k['moves_per_h']:.0f}건/h", flush=True)
    lines = [f"실제 팹 SMAT2022 (레일 11.2 km · 장비 1,043 · ZCU 734) · 시드 {a.seeds}개 · 측정 {a.minutes:.0f}분 (워밍업 15분)", ""]
    for scen in scens:
        lines.append(f"[{scen}]")
        lines.append(f"{'지표':28s} " + " ".join(f"{NAMES[m]:>10s}" for m in VARIANTS) + "   C상시 vs A")
        for key, label in KEYS:
            ms = {}
            for m in VARIANTS:
                vals = [r.get(key, 0.0) for r in res[scen][m]]
                vals = [v for v in vals if not (isinstance(v, float) and math.isnan(v))]
                ms[m] = statistics.mean(vals) if vals else float("nan")
            ma, mc = ms["A"], ms["C"]
            d = f"{100 * (mc - ma) / ma:+.1f}%" if abs(ma) >= 0.05 and not math.isnan(ma) and not math.isnan(mc) else "-"
            lines.append(f"{label:28s} " + " ".join(f"{ms[m]:10.1f}" for m in VARIANTS) + f"   {d:>8s}")
        lines.append("")
    text = "\n".join(lines)
    print(text)
    Path(a.out).parent.mkdir(parents=True, exist_ok=True)
    Path(a.out).write_text(text, encoding="utf-8")
    Path(a.out).with_suffix(".json").write_text(dumps(res, indent=1), encoding="utf-8")
    print(f"저장: {a.out}")


if __name__ == "__main__":
    main()
