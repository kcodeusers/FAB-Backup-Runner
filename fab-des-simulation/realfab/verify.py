"""공정 비교 검증: 알고리즘 효과와 차량(AMR) 추가 효과를 분리하고, 튜닝에 안 쓴 시드로 신뢰구간을 낸다.

    python3 -m realfab.verify                       # 시드 10~17 (8개) × 60분 × 3 시나리오 × 4 변형
    python3 -m realfab.verify --seeds 4 --minutes 30

변형
- A  : OHT만, FIFO + 가장 가까운 빈 OHT (현재 방식)
- S  : 강한 기준선(실제 OCS 수준) — OHT만, 이동 시간 기반 롤링 헝가리안 배정·핫 랏 우선·빈 차 재배정
- B  : OHT + AMR 40대(C와 같은 대수), 단순 규칙 — FIFO, 집으러 가는 시간이 가장 짧은 빈 차, AMR 1개 적재.
       예측·정체 예측·핫 랏 우선·예약·인계 없음. → "AMR을 그냥 추가하면" 기준선
- C0 : AI 관제(롤링 헝가리안·예측 배차·정체 예측·핫 랏), AMR 0대 → 알고리즘만의 효과
- C  : AI 관제 + AMR 40대 상시 (최종안)

비교는 같은 시드끼리 짝지어(같은 공정 투입·같은 고장 시각) 차이의 평균과 95% 신뢰구간(t 분포)을 낸다.
파라미터(다중 적재 한도 60 s, 출동 범위 180 s 등)는 시드 0~3으로 정했으므로 여기서는 시드 10부터 쓴다.
"""
import argparse
import json
import math
import os
import statistics
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from realfab.compare import SCENARIOS  # noqa: E402
from realfab.fab import RealConfig, RealFabSim  # noqa: E402

VARIANTS = {"A": {"mode": "A"}, "S": {"mode": "S"}, "B": {"mode": "B"}, "C0": {"mode": "C", "n_amr": 0}, "C": {"mode": "C"}}
KEYS = [("delivery_avg_s", "운반 평균 s", True), ("delivery_p95_s", "운반 p95 s", True),
        ("hot_delivery_avg_s", "핫 랏 운반 평균 s", True), ("tool_wait_transport_h", "장비 운반 대기 h", True),
        ("steps_per_h", "공정 스텝/h (생산량)", False), ("qtime_violations", "Q-time 위반", True),
        ("amr_moves", "AMR 운반 건", None)]
PAIRS = [("C", "A", "최종안 vs 현재"), ("C", "S", "최종안 vs 강한 기준선"), ("C0", "S", "예측·정체 예측만"), ("B", "A", "AMR만 추가"), ("C0", "A", "알고리즘만"), ("C", "B", "같은 차량에서 관제 효과")]
T975 = {1: 12.71, 2: 4.30, 3: 3.18, 4: 2.78, 5: 2.57, 6: 2.45, 7: 2.36, 8: 2.31, 9: 2.26, 11: 2.20, 15: 2.13}


def tcrit(df):
    return T975.get(df) or T975[min(T975, key=lambda k: abs(k - df))]


def ci(xs):
    xs = [x for x in xs if x is not None and not math.isnan(x)]
    if len(xs) < 2:
        return (xs[0] if xs else float("nan")), float("nan")
    return statistics.mean(xs), tcrit(len(xs) - 1) * statistics.stdev(xs) / math.sqrt(len(xs))


def _set(cfg, kv):
    """--set amr_handling=40 / hoist.vehicle_mass=30 처럼 가정값을 바꿔 민감도를 본다."""
    for item in kv:
        k, v = item.split("=", 1)
        obj = cfg
        *path, last = k.split(".")
        for p in path:
            obj = getattr(obj, p)
        cur = getattr(obj, last)
        setattr(obj, last, type(cur)(v) if not isinstance(cur, bool) else v.lower() in ("1", "true", "yes"))
    return cfg


def one(args):
    scen, var, seed, minutes, kv = args
    cfg = _set(RealConfig(seed=seed, duration=minutes * 60, **VARIANTS[var], **SCENARIOS[scen]), kv)
    return scen, var, seed, RealFabSim(cfg).run()


def main():
    if os.environ.get("PYTHONHASHSEED") != "0":
        # 문자열 해시 순서가 실행마다 달라 같은 시드도 결과가 조금씩 달라진다 → 고정해서 다시 실행 (재현성)
        os.environ["PYTHONHASHSEED"] = "0"
        os.execv(sys.executable, [sys.executable, str(Path(__file__).resolve())] + sys.argv[1:])
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", type=int, default=8)
    ap.add_argument("--first-seed", type=int, default=10)
    ap.add_argument("--minutes", type=float, default=60)
    ap.add_argument("--scenario", default="base,hynix_density,breakdown",
                    help="all 또는 쉼표 목록: " + ",".join(SCENARIOS))
    ap.add_argument("--workers", type=int, default=max(1, (os.cpu_count() or 2)))
    ap.add_argument("--variants", default=",".join(VARIANTS), help="예: A,B,C")
    ap.add_argument("--set", nargs="*", default=[], help="가정값 바꾸기 예: amr_handling=40 hoist.vehicle_mass=30")
    ap.add_argument("--out", default=str(Path(__file__).resolve().parents[1] / "results" / "verify_real.txt"))
    a = ap.parse_args()
    scens = list(SCENARIOS) if a.scenario == "all" else a.scenario.split(",")
    seeds = list(range(a.first_seed, a.first_seed + a.seeds))
    vars_ = a.variants.split(",")
    jobs = [(s, v, k, a.minutes, a.set) for s in scens for k in seeds for v in vars_]
    res = {}
    with ProcessPoolExecutor(a.workers) as ex:
        for scen, var, seed, k in ex.map(one, jobs):
            res.setdefault(scen, {}).setdefault(var, {})[seed] = k
            print(f"  {scen:9s} 시드 {seed} {var:2s}: 운반 {k['delivery_avg_s']:.0f}s, 스텝 {k['steps_per_h']:.0f}/h",
                  flush=True)
    L = [f"검증: SMAT2022 실제 팹 · 시드 {seeds[0]}~{seeds[-1]} ({len(seeds)}개, 튜닝에 안 쓴 시드) · "
         f"측정 {a.minutes:.0f}분 · 값 = 평균 ± 95% 신뢰구간" + (f" · 바꾼 가정값: {' '.join(a.set)}" if a.set else ""), ""]
    for scen in scens:
        R = res[scen]
        L.append(f"[{scen}]")
        L.append(f"{'지표':22s}" + "".join(f"{v:>18s}" for v in vars_))
        for key, name, _ in KEYS:
            row = f"{name:22s}"
            for v in vars_:
                m, h = ci([R[v][s].get(key) for s in seeds])
                row += f"{m:11.1f} ±{h:5.1f}" if not math.isnan(h) else f"{m:11.1f}       "
            L.append(row)
        L.append("  짝비교 (같은 시드 차이, %):")
        for x, y, name in PAIRS:
            if x not in vars_ or y not in vars_:
                continue
            parts = []
            for key, kname, lower in KEYS:
                if lower is None:
                    continue
                d = [100 * (R[x][s][key] - R[y][s][key]) / R[y][s][key] for s in seeds
                     if R[y][s].get(key) and not math.isnan(R[y][s][key]) and not math.isnan(R[x][s].get(key, float("nan")))]
                if not d:
                    continue
                m, h = ci(d)
                sig = "" if math.isnan(h) else ("*" if abs(m) > h else " (차이 불확실)")
                parts.append(f"{kname} {m:+.1f}±{h:.1f}{sig}")
            L.append(f"    {x} vs {y} ({name}): " + " · ".join(parts))
        L.append("")
    L.append("* = 95% 신뢰구간이 0을 포함하지 않음 (우연이 아닐 가능성이 높음)")
    txt = "\n".join(L)
    print("\n" + txt)
    Path(a.out).parent.mkdir(parents=True, exist_ok=True)
    Path(a.out).write_text(txt + "\n", encoding="utf-8")
    Path(a.out).with_suffix(".json").write_text(json.dumps(res, ensure_ascii=False), encoding="utf-8")
    print(f"\n저장: {a.out}")


if __name__ == "__main__":
    main()
