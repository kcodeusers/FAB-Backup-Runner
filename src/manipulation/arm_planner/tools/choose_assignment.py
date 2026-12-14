"""4개를 어느 칸에 · 어떤 순서로: 집기 · 넣기 쉬운 배정과 순서를 고름 (Isaac 없이)

    python3 tools/choose_assignment.py 입력.pkl --out 폴더 [--slots E3_L0_1,E3_L0_2,E3_L1_1,E3_L1_2] [--top 2] [--jobs 16]

1) FOUP 4 x 칸 4 = 16 짝을 대기 자세에서 단독 계획 -> 점수 = 시간 x 쉬움 벌점(팔꿈치 권장 넘음 · 토크 여유)
2) 층마다 2개(목적지 칸 그대로) 배정 중 점수 합이 작은 것 top 개
3) 그 배정마다 순서 24가지를 전부 계획 + 두 번째 검사(겉모양 메시 간섭 · 토크) -> 통과한 것 중 총 시간 최소
결과: 폴더/선택.json (jobs 문자열, 시간, 토크 %), 폴더/best_plan.pkl (fabmover_rack_main.py --plan-file 로 재생)
"""
import argparse
import itertools
import json
import pickle
import sys
from multiprocessing import Pool
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
sys.argv, _argv = sys.argv[:1], sys.argv
import plan_sweep as PS  # noqa: E402
sys.argv = _argv

_D = None
FOUPS = ["RACK_S1", "RACK_S2", "RACK_S3", "RACK_S4"]


def _init(D, margin=None):
    global _D
    _D = D
    if margin is not None:                      # 팔 자기충돌 계획 여유 (기본 15 mm, 랙 0.10 m 안은 10 mm)
        import controllers.rack_shelf_controller as RC
        RC.MARGIN_SELF = margin


def _pair(arg):
    n, d = arg
    r = PS.run_case(_D, 0, 0, 0, [(n, d)])
    return n, d, r


def _full(arg):
    k, jobs = arg
    PS.SAVE_DIR = ""
    r = PS.run_case(_D, 0, 0, 0, jobs)
    return k, jobs, r


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("dump")
    ap.add_argument("--out", required=True)
    ap.add_argument("--slots", default="")
    ap.add_argument("--top", type=int, default=2)
    ap.add_argument("--jobs", type=int, default=16)
    ap.add_argument("--self-margin", type=float, default=None, help="팔 자기충돌 계획 여유 (m), 기본은 컨트롤러 값 15 mm")
    a = ap.parse_args()
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    D = pickle.load(open(a.dump, "rb"))
    sl = D["slots"]
    if a.slots:
        slots = a.slots.split(",")
    else:
        l0 = sorted(k for k in sl if "_L0_" in k)
        l1 = sorted(k for k in sl if "_L1_" in k)
        slots = [l0[1], l0[2], l1[1], l1[2]]
    lv = {d: ("L0" if "_L0_" in d else "L1") for d in slots}
    with Pool(a.jobs, initializer=_init, initargs=(D, a.self_margin)) as pool:
        # 1) 짝 점수
        score = {}
        for n, d, r in pool.imap_unordered(_pair, [(n, d) for n in FOUPS for d in slots]):
            score[(n, d)] = r["T"] if r["ok"] else np.inf
            print(f"[짝] {n} -> {d}: {'%.1f s' % r['T'] if r['ok'] else '불가 ' + r['why'][:120]}  토크% {r.get('tau', '')}", flush=True)
        # 2) 배정 (칸 목록의 순열 = 칸마다 FOUP 하나)
        assigns = []
        for perm in itertools.permutations(FOUPS):
            jobs = list(zip(perm, slots))
            c = sum(score[j] for j in jobs)
            if np.isfinite(c):
                assigns.append((c, jobs))
        assigns.sort(key=lambda x: x[0])
        if not assigns:
            print("[선택] 모든 배정이 불가 (짝 중 불가한 것이 섞임)")
            return
        print("[배정] 점수 상위: " + " | ".join(f"{c:.0f}: " + ",".join(f"{n[-2:]}->{d[-4:]}" for n, d in j) for c, j in assigns[:5]), flush=True)
        # 3) 순서
        tasks = []
        for c, jobs in assigns[:a.top]:
            for order in itertools.permutations(jobs):
                tasks.append((len(tasks), list(order)))
        best, rows = None, []
        for k, jobs, r in pool.imap_unordered(_full, tasks):
            js = ",".join(f"{n}:{d}" for n, d in jobs)
            rows.append(dict(jobs=js, ok=bool(r["ok"]), T=r.get("T"), why=r.get("why", ""), tau=r.get("tau", "")))
            print(f"[순서 {k + 1}/{len(tasks)}] {'OK' if r['ok'] else 'NG'} {js} T={r.get('T') or 0:.1f} {r.get('why', '')[:100]}", flush=True)
            if r["ok"] and (best is None or r["T"] < best[0]):
                best = (r["T"], jobs)
    json.dump(dict(slots=slots, pair={f"{n}->{d}": (None if not np.isfinite(v) else v) for (n, d), v in score.items()},
                   assigns=[(c, j) for c, j in assigns[:10]], orders=rows,
                   best=None if best is None else dict(T=best[0], jobs=",".join(f"{n}:{d}" for n, d in best[1]))),
              open(out / "선택.json", "w"), ensure_ascii=False, indent=1, default=str)
    if best is None:
        print("[선택] 통과한 순서 없음")
        return
    PS.SAVE_DIR = str(out)
    r = PS.run_case(D, 0, 0, 0, best[1])          # 고른 것을 다시 계획해 파일로 (같은 난수 -> 같은 결과)
    import shutil
    shutil.move(str(out / r["file"]), str(out / "best_plan.pkl"))
    print(f"[선택] {','.join(f'{n}:{d}' for n, d in best[1])}  T={best[0]:.1f} s -> {out / 'best_plan.pkl'}")


if __name__ == "__main__":
    main()
