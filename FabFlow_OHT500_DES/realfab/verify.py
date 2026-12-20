"""공정 비교 검증: 알고리즘 효과와 차량(AMR) 추가 효과를 분리하고, 튜닝에 안 쓴 시드로 신뢰구간을 낸다.

    python3 -m realfab.verify                       # 시드 10~17 (8개) × 60분 × 3 시나리오 × 4 변형
    python3 -m realfab.verify --seeds 4 --minutes 30

변형
- A  : OHT만, FIFO + 가장 가까운 빈 OHT (현재 방식)
- S  : 강한 기준선 — OHT만, 이동 시간 기반 롤링 헝가리안 배정·핫 랏 우선·빈 차 재배정
- B  : OHT + AMR 40대(C와 같은 대수), 단순 규칙 — FIFO, 집으러 가는 시간이 가장 짧은 빈 차, AMR 1개 적재.
       예측·정체 예측·핫 랏 우선·예약·인계 없음. → "AMR을 그냥 추가하면" 기준선
- C0 : AI 관제(롤링 헝가리안·예측 배차·정체 예측·핫 랏), AMR 0대 → 알고리즘만의 효과
- C  : AI 관제 + AMR 40대 상시 (최종안)

비교는 같은 시드끼리 짝지어 차이의 평균과 95% 신뢰구간(t 분포)을 낸다.
파라미터(다중 적재 한도 60 s, 출동 범위 180 s 등)는 시드 0~3으로 정했으므로 여기서는 시드 10부터 쓴다.
"""
import argparse
import math
import os
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from typing import get_args, get_type_hints

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from realfab.compare import SCENARIOS  # noqa: E402
from realfab.fab import RealConfig, RealFabSim  # noqa: E402
from realfab.report_json import dumps  # noqa: E402
from realfab.report_stats import ci, tcrit  # noqa: E402, F401

VARIANTS = {"A": {"mode": "A"}, "S": {"mode": "S"}, "B": {"mode": "B"}, "C0": {"mode": "C", "n_amr": 0}, "C": {"mode": "C"}}
KEYS = [("delivery_avg_s", "운반 평균 s", True), ("delivery_p95_s", "운반 p95 s", True),
        ("hot_delivery_avg_s", "핫 랏 운반 평균 s", True), ("tool_wait_transport_h", "장비 운반 대기 h", True),
        ("moves_per_h", "운반 완료 건/h", False), ("steps_per_h", "공정 스텝/h (생산량)", False),
        ("qtime_violations", "Q-time 위반", True),
        ("amr_moves", "AMR 운반 건", None)]
PAIRS = [
    ("C", "A", "최종안 vs 단순 기준선"),
    ("C", "S", "최종안 vs 강한 기준선"),
    ("C0", "S", "OHT 전용 관제 비교"),
    ("C", "C0", "같은 관제에서 AMR 추가"),
    ("B", "A", "단순 배차에서 AMR 추가"),
    ("C0", "A", "OHT 전용 관제 vs 단순 기준선"),
    ("C", "B", "같은 차량에서 관제 비교"),
]
FINAL_SEEDS = range(10, 18)
FINAL_MINUTES = 60
RUN_FIELDS = {"seed", "duration", "amr_role"} | {name for opts in VARIANTS.values() for name in opts} | {
    name for opts in SCENARIOS.values() for name in opts
}


def _set(cfg, kv):
    """--set amr_handling=40 / hoist.vehicle_mass=30 처럼 가정값을 바꿔 민감도를 본다."""
    for item in kv:
        k, v = item.split("=", 1)
        obj = cfg
        *path, last = k.split(".")
        for p in path:
            obj = getattr(obj, p)
        cur = getattr(obj, last)
        value_type = type(cur)
        if cur is None:
            members = [t for t in get_args(get_type_hints(type(obj))[last]) if t is not type(None)]
            if len(members) != 1:
                raise ValueError(f"{k}의 설정 타입을 결정할 수 없습니다")
            value_type = members[0]
        setattr(obj, last, v.lower() in ("1", "true", "yes") if value_type is bool else value_type(v))
    return cfg


def paired_delta(rows, baseline, seeds, key):
    counts = key == "qtime_violations"
    differences = []
    for seed in seeds:
        x, y = rows[seed].get(key), baseline[seed].get(key)
        if x is None or y is None or not math.isfinite(x) or not math.isfinite(y):
            continue
        if counts:
            differences.append(x - y)
        elif y != 0:
            differences.append(100 * (x - y) / y)
    return differences


def one(args):
    scen, var, seed, minutes, kv = args
    cfg = _set(RealConfig(seed=seed, duration=minutes * 60, **VARIANTS[var], **SCENARIOS[scen]), kv)
    return scen, var, seed, RealFabSim(cfg).run()


def format_report(res, vars_, seeds, cfg, settings=()):
    """시드별 원기록을 검증용 표로 집계한다."""
    seeds = list(seeds)
    L = [f"검증: SMAT2022·SMT2020 공개 테스트베드 DS{cfg.dataset or '1'} · "
         f"FOUP {cfg.hoist.foup_mass:g} kg · 시드 {seeds[0]}~{seeds[-1]} ({len(seeds)}개) · "
         f"워밍업 {cfg.warmup / 60:g}분 · 측정 {cfg.duration / 60:g}분 · 평균 ± 95% 신뢰구간", ""]
    if settings:
        L.insert(1, f"설정 변경: {' '.join(settings)}")
    for scen, R in res.items():
        L.append(f"[{scen}]")
        L.append(f"{'지표':22s}" + "".join(f"{v:>18s}" for v in vars_))
        for key, name, _ in KEYS:
            if key == "qtime_violations":
                continue
            row = f"{name:22s}"
            for v in vars_:
                m, h = ci([R[v][s].get(key) for s in seeds])
                row += f"{m:11.1f} ±{h:5.1f}" if not math.isnan(h) else f"{m:11.1f}       "
            L.append(row)
        L.append("  짝비교 (같은 시드 차이, Q-time은 건수 차이, 나머지는 상대 변화율):")
        for x, y, name in PAIRS:
            if x not in vars_ or y not in vars_:
                continue
            parts = []
            for key, kname, lower in KEYS:
                if lower is None:
                    continue
                d = paired_delta(R[x], R[y], seeds, key)
                if not d:
                    continue
                m, h = ci(d)
                unit = "건" if key == "qtime_violations" else "%"
                n = f" (n={len(d)})" if key == "qtime_violations" or len(d) != len(seeds) else ""
                if math.isnan(h):
                    parts.append(f"{kname} {m:+.1f}{unit} (신뢰구간 없음){n}")
                else:
                    sig = "*" if abs(m) > h else " (차이 불확실)"
                    parts.append(f"{kname} {m:+.1f}±{h:.1f}{unit}{sig}{n}")
            L.append(f"    {x} vs {y} ({name}): " + " · ".join(parts))
        L.append("")
    L.append("* = 해당 짝비교의 95% 신뢰구간이 0을 포함하지 않음")
    return "\n".join(L)


def main():
    if os.environ.get("PYTHONHASHSEED") != "0":
        # 문자열 해시 순서가 실행마다 달라 같은 시드도 결과가 조금씩 달라진다 → 고정해서 다시 실행 (재현성)
        os.environ["PYTHONHASHSEED"] = "0"
        os.execv(sys.executable, [sys.executable, str(Path(__file__).resolve())] + sys.argv[1:])
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", type=int, default=len(FINAL_SEEDS))
    ap.add_argument("--first-seed", type=int, default=FINAL_SEEDS.start)
    ap.add_argument("--minutes", type=float, default=FINAL_MINUTES)
    ap.add_argument("--scenario", default="base,hynix_density,breakdown",
                    help="all 또는 쉼표 목록: " + ",".join(SCENARIOS))
    ap.add_argument("--workers", type=int, default=max(1, (os.cpu_count() or 2)))
    ap.add_argument("--variants", default=",".join(VARIANTS), help="예: A,B,C")
    ap.add_argument("--set", nargs="*", default=[], help="가정값 바꾸기 예: amr_handling=40 hoist.vehicle_mass=30")
    ap.add_argument("--out", type=Path, help="저장 경로 (기본: 최종 검증은 results/verify_real.txt, 그 외는 results/verify_experiment.txt)")
    a = ap.parse_args()
    for item in a.set:
        if item.partition("=")[0].split(".", 1)[0] in RUN_FIELDS:
            ap.error(f"시드·모드·시나리오 정의는 --set으로 덮어쓸 수 없습니다 ({item})")
    try:
        report_config = _set(RealConfig(duration=a.minutes * 60), a.set)
    except (AttributeError, KeyError, TypeError, ValueError) as exc:
        ap.error(f"잘못된 --set 값 ({exc})")
    if a.seeds < 1 or not math.isfinite(a.minutes) or a.minutes <= 0:
        ap.error("--seeds와 --minutes는 양수여야 합니다")
    scens = list(SCENARIOS) if a.scenario == "all" else a.scenario.split(",")
    seeds = list(range(a.first_seed, a.first_seed + a.seeds))
    vars_ = a.variants.split(",")
    out = a.out
    if out is None:
        final = (sorted(scens) == sorted(SCENARIOS) and sorted(vars_) == sorted(VARIANTS)
                 and seeds == list(FINAL_SEEDS) and a.minutes == FINAL_MINUTES and not a.set)
        name = "verify_real.txt" if final else "verify_experiment.txt"
        out = Path(__file__).resolve().parents[1] / "results" / name
    jobs = [(s, v, k, a.minutes, a.set) for s in scens for k in seeds for v in vars_]
    res = {}
    with ProcessPoolExecutor(a.workers) as ex:
        for scen, var, seed, k in ex.map(one, jobs):
            res.setdefault(scen, {}).setdefault(var, {})[seed] = k
            print(f"  {scen:9s} 시드 {seed} {var:2s}: 운반 {k['delivery_avg_s']:.0f}s, 스텝 {k['steps_per_h']:.0f}/h",
                  flush=True)
    txt = format_report(res, vars_, seeds, report_config, a.set)
    print("\n" + txt)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(txt + "\n", encoding="utf-8")
    out.with_suffix(".json").write_text(dumps(res), encoding="utf-8")
    print(f"\n저장: {out}")


if __name__ == "__main__":
    main()
