"""관절 충돌 지도: 어느 관절이 어느 각도부터 자기충돌(실제 겉모양 메시)이 나는지

    python3 tools/joint_map.py 입력.pkl 출력폴더 [--n 20000]

1) 무작위 자세 n 개 (관절 쓰는 한계 안)에서 자기충돌 여부 · 부딪히는 링크 쌍
2) 팔꿈치 |q3| 구간별 충돌 비율 (손목 각도 무작위) -> "팔꿈치 몇 도부터 위험"
3) 팔꿈치 x 손목1 격자 (나머지 관절은 대표값) 충돌 지도 -> png
자기충돌은 관절1(어깨 돌림)과 무관해 q1 = 0 고정. 판정은 common/self_collision.py (메시 점 5 mm 안)
"""
import argparse
import json
import pickle
import sys
from collections import Counter
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
sys.argv, _argv = sys.argv[:1], sys.argv
import plan_sweep as PS  # noqa: E402
sys.argv = _argv
from common import fabmover2 as G  # noqa: E402
from common.self_collision import SelfCollider  # noqa: E402


def short(n):
    n = n[4:] if n.startswith("arm_") else n
    return n[:-5] if n.endswith("_link") else n


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("dump")
    ap.add_argument("out")
    ap.add_argument("--n", type=int, default=20000)
    a = ap.parse_args()
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    D = pickle.load(open(a.dump, "rb"))
    base, *_ = PS.move_robot(D, 0, 0, 0)
    ik = PS.make_ik(D, base)
    sc = SelfCollider(ik)
    rng = np.random.default_rng(0)
    lim = G.JOINT_LIM.copy()
    # 1) 무작위
    pairs, hit = Counter(), []
    Q = rng.uniform(-lim, lim, size=(a.n, 6))
    Q[:, 0] = 0
    for q in Q:
        h = sc.hit(q)
        hit.append(h is not None)
        if h:
            pairs[(short(h[0]), short(h[1]))] += 1
    hit = np.array(hit)
    # 2) 팔꿈치 구간별
    e = np.degrees(np.abs(Q[:, 2]))
    bins = list(range(0, 165, 10))
    rows = []
    for b0 in bins:
        m = (e >= b0) & (e < b0 + 10)
        if m.sum():
            rows.append((b0, b0 + 10, int(m.sum()), float(hit[m].mean() * 100)))
    # 3) 팔꿈치 x 손목1 격자 (q2 = -90, q5 = 90, q6 = 0 대표 / q5 = 0 도)
    grids = {}
    for q5 in (90.0, 0.0):
        E = np.arange(-162, 163, 3.0)
        W = np.arange(-288, 289, 6.0)
        M = np.zeros((len(W), len(E)), bool)
        for i, w in enumerate(W):
            for j, el in enumerate(E):
                M[i, j] = sc.hit(np.radians([0, -90, el, w, q5, 0])) is not None
        grids[q5] = (E, W, M)
        np.savez(out / f"grid_q5_{int(q5)}.npz", E=E, W=W, M=M)
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        plt.rcParams["font.family"] = ["Noto Sans CJK JP", "Noto Sans CJK TC", "DejaVu Sans"]
        fig, ax = plt.subplots(1, 3, figsize=(17, 5))
        ax[0].bar([f"{r[0]}-{r[1]}" for r in rows], [r[3] for r in rows], color="#c0504d")
        ax[0].set_title("팔꿈치 |q3| 구간별 자기충돌 비율 (나머지 관절 무작위)")
        ax[0].set_ylabel("%")
        ax[0].tick_params(axis="x", rotation=60)
        for k, (q5, (E, W, M)) in enumerate(grids.items()):
            ax[k + 1].imshow(M, origin="lower", aspect="auto", extent=[E[0], E[-1], W[0], W[-1]], cmap="Reds")
            ax[k + 1].set_xlabel("팔꿈치 q3 (°)")
            ax[k + 1].set_ylabel("손목1 q4 (°)")
            ax[k + 1].set_title(f"자기충돌(빨강), q2=-90°, q5={q5:.0f}°, q6=0°")
        fig.tight_layout()
        fig.savefig(out / "관절_충돌_지도.png", dpi=110)
    except Exception as ex:      # 그림은 덤
        print("그림 못 그림:", ex)
    res = dict(n=a.n, 충돌비율=float(hit.mean() * 100), 쌍=[(f"{x}-{y}", c) for (x, y), c in pairs.most_common()],
               팔꿈치구간=rows)
    json.dump(res, open(out / "관절_충돌_요약.json", "w"), ensure_ascii=False, indent=1)
    print(f"무작위 {a.n}개 중 자기충돌 {hit.mean() * 100:.1f} %")
    print("부딪히는 쌍:", ", ".join(f"{x}-{y} {c}" for (x, y), c in pairs.most_common(8)))
    print("팔꿈치 |q3| 구간: " + ", ".join(f"{r[0]}~{r[1]}° {r[3]:.0f}%" for r in rows))
    for q5, (E, W, M) in grids.items():
        free = [el for j, el in enumerate(E) if not M[:, j].any()]
        anyfree = [el for j, el in enumerate(E) if not M[:, j].all()]
        print(f"q5={q5:.0f}°: 손목1 어떤 값이든 안전한 팔꿈치 {min(free, key=abs) if free else '-'}~ 범위 |q3|<= {max(abs(x) for x in free) if free else 0:.0f}°,"
              f" 손목1 을 잘 고르면 되는 팔꿈치 |q3|<= {max(abs(x) for x in anyfree):.0f}°")


if __name__ == "__main__":
    main()
