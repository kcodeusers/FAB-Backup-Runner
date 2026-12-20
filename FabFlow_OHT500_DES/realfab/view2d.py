"""실제 팹(SMAT2022) 이산 시뮬 2D 화면. 시뮬을 돌리면서 그린다 (기본 1배속 = 실제 시간).

    python3 -m realfab.view2d                          # 모드 C, 팹 전체
    python3 -m realfab.view2d --mode A --zoom B17      # 베이 B17 근처 확대 (정체·호이스트 잘 보임)
    python3 -m realfab.view2d --zoom 230,270,55,85     # 좌표 범위 확대 (x0,x1,y0,y1 m)
    python3 -m realfab.view2d --speed 5 --oht 200      # 5배속, OHT 200대
    python3 -m realfab.view2d --save results/real.gif --frames 300

색: 회색 빈 차(순환) · 파랑 픽업하러 감 · 초록 FOUP 운반 · 빨강 핫 랏 · 보라 호이스트(수직 적재·하역)
    검정 고장 · 테두리 주황 = 앞차에 막혀 정지 · 테두리 빨강 = 합류(ZCU) 대기 · 삼각형 = 지상 AMR
"""
import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import matplotlib  # noqa: E402
from matplotlib import font_manager  # noqa: E402

for _f in ("NanumGothic", "Malgun Gothic", "AppleGothic", "Noto Sans CJK KR"):
    if any(_f == x.name for x in font_manager.fontManager.ttflist):
        matplotlib.rcParams["font.family"] = _f
        break
matplotlib.rcParams["axes.unicode_minus"] = False

from realfab.fab import RealConfig, RealFabSim  # noqa: E402
from realfab.record import Recorder  # noqa: E402

COLORS = {"IDLE": "#b0b7bf", "EMPTY": "#2f7fd8", "CARRY": "#1f9d55", "HOT": "#e02424", "HOIST": "#8b3fd9",
          "STOPPED": "#111111", "STAGE": "#f59e0b"}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--mode", default="C", choices=["A", "C"])
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--oht", type=int, default=None, help="OHT 대수 (기본 500 = SMAT2022)")
    ap.add_argument("--amr-role", default="regular", choices=["regular", "backup"],
                    help="regular = AMR 상시 작업 + 상황 발생 시 가까운 AMR 출동 / backup = 비상용")
    ap.add_argument("--amr-slack", type=float, default=60.0, help="AMR 다중 적재 허용 지연(초)")
    ap.add_argument("--breakdowns", type=int, default=2, help="OHT 고장 정차 횟수 (보는 동안 앞쪽 10분 안에)")
    ap.add_argument("--skip", type=float, default=900, help="화면 전에 빨리 돌릴 시간 (s, 워밍업)")
    ap.add_argument("--speed", type=float, default=1.0, help="재생 배속 (1 = 실제 시간)")
    ap.add_argument("--zoom", default=None, help="베이 이름(B17) 또는 x0,x1,y0,y1")
    ap.add_argument("--frames", type=int, default=3600)
    ap.add_argument("--save", default=None, help="gif/mp4로 저장")
    a = ap.parse_args()
    if a.save:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation
    from matplotlib.collections import LineCollection, PatchCollection
    from matplotlib.patches import Rectangle

    cfg = RealConfig(seed=a.seed, mode=a.mode, n_oht=a.oht, warmup=a.skip, duration=4 * 3600, amr_role=a.amr_role, amr_batch_slack=a.amr_slack,
                     oht_breakdowns=0)
    sim = RealFabSim(cfg)
    if a.breakdowns:
        import random
        r = random.Random(a.seed)
        sim.breakdowns = sorted(r.uniform(a.skip + 30, a.skip + 600) for _ in range(a.breakdowns))
    print(f"워밍업 {a.skip:.0f}초 빠르게 진행 중...")
    while sim.t < a.skip:
        sim.step()
    rec = Recorder(sim)
    T = sim.T

    fig, ax = plt.subplots(figsize=(9, 10) if a.zoom else (15, 8))
    fig.subplots_adjust(left=0.03, right=0.99, top=0.93, bottom=0.04)
    segs, cols, lws = [], [], []
    for i in range(T.n_edges):
        segs.append(T.e_xy[i])
        ib = T.e_bay[i].startswith("InterBay")
        cols.append("#d9534f" if T.e_curve[i] else ("#3b4a5a" if ib else "#7a8794"))
        lws.append(1.1 if ib else 0.8)
    ax.add_collection(LineCollection(segs, colors=cols, linewidths=lws, zorder=1))
    rects, fcs = [], []
    for eq in T.g["equipment"]:
        x, y, w, h = eq["box"]
        rects.append(Rectangle((x - w / 2, y - h / 2), w, h))
        fcs.append({"stocker": "#9ad19a", "tool": "#e3e6ea"}.get(eq["kind"], "#f4c27a"))
    ax.add_collection(PatchCollection(rects, facecolor=fcs, edgecolor="#c3c8ce", linewidth=0.3, zorder=0))
    # 베이 정체 위험 음영
    bay_box = {}
    for b, (xc, y0, y1) in sim.layout.aisles.items():
        bay_box[b] = Rectangle((xc - 7, y0), 14, y1 - y0, facecolor="#ff8c00", alpha=0.0, zorder=0)
        ax.add_patch(bay_box[b])
    if a.zoom:
        if "," in a.zoom:
            x0, x1, y0, y1 = map(float, a.zoom.split(","))
        else:
            xc, y0, y1 = sim.layout.aisles[a.zoom]
            x0, x1, y0, y1 = xc - 25, xc + 25, y0 - 8, y1 + 8
        ax.set_xlim(x0, x1)
        ax.set_ylim(y0, y1)
    else:
        ax.set_xlim(-3, 303)
        ax.set_ylim(-8, 150)
    ax.set_aspect("equal")
    ax.set_xticks([])
    ax.set_yticks([])
    big = bool(a.zoom)
    sc = ax.scatter([], [], s=38 if big else 9, zorder=3, linewidths=1.6 if big else 0.8)
    am = ax.scatter([], [], s=80 if big else 30, marker="^", zorder=4, edgecolors="k", linewidths=0.6)
    hoist_lines = LineCollection([], colors="#8b3fd9", linewidths=2.0, zorder=2)
    ax.add_collection(hoist_lines)
    title = ax.set_title("", fontsize=9 if a.zoom else 11)
    legend = [plt.Line2D([], [], marker="o", ls="", color=c, label=k) for k, c in
              [("빈 차 순환", COLORS["IDLE"]), ("픽업하러 감", COLORS["EMPTY"]), ("FOUP 운반", COLORS["CARRY"]),
               ("핫 랏", COLORS["HOT"]), ("호이스트(수직)", COLORS["HOIST"]), ("고장", COLORS["STOPPED"])]]
    legend += [plt.Line2D([], [], marker="o", ls="", mfc="white", mec="#ff8c00", mew=2, label="앞차 막힘"),
               plt.Line2D([], [], marker="o", ls="", mfc="white", mec="#e02424", mew=2, label="합류(ZCU) 대기"),
               plt.Line2D([], [], marker="^", ls="", color="#f59e0b", mec="k", label="AMR (클수록 많이 실음, 최대 4)")]
    ax.legend(handles=legend, loc="upper right", fontsize=8, ncol=3 if a.zoom else 9, framealpha=0.9)

    steps_per_frame = max(1, int(round(a.speed)))

    def update(_):
        for _k in range(steps_per_frame):
            sim.step()
        f = rec.frame()
        xs, ys, fc, ec = [], [], [], []
        hl = []
        nb = nz = nh = 0
        for x, y, h, s, lvl, blk, carry in f["oht"].values():
            xs.append(x)
            ys.append(y)
            fc.append(COLORS[s])
            ec.append("#ff8c00" if blk == 1 else "#e02424" if blk == 2 else COLORS[s])
            nb += blk == 1
            nz += blk == 2
            if s == "HOIST":
                nh += 1
                hl.append([(x, y), (x + 0.0001, y - 2.6 * lvl)])   # 위에서 본 화면: 아래로 내려가는 줄
        sc.set_offsets(list(zip(xs, ys)))
        sc.set_facecolors(fc)
        sc.set_edgecolors(ec)
        hoist_lines.set_segments(hl if big else [])
        if f["amr"]:
            am.set_offsets([(v[0], v[1]) for v in f["amr"].values()])
            am.set_facecolors([COLORS[v[3]] for v in f["amr"].values()])
            am.set_sizes([(80 if big else 30) * (1 + 0.5 * v[4]) for v in f["amr"].values()])   # 실은 FOUP 수만큼 크게
        for b, r in bay_box.items():
            r.set_alpha(min(0.2, f["risk"].get(b, 0.0) * 0.25))
        m, s_ = divmod(int(sim.t - a.skip), 60)
        title.set_text(f"실제 팹 SMAT2022 · 모드 {a.mode} · OHT {len(f['oht'])}대 · {m:02d}:{s_:02d} · "
                       f"호이스트 {nh} · 앞차 막힘 {nb} · 합류 대기 {nz} · 운반 {f['moves']}건 (AMR {f['amr_moves']})")
        return sc, am, title, hoist_lines

    interval = 1000 * steps_per_frame / (a.speed if a.speed > 0 else 1e-3)
    anim = FuncAnimation(fig, update, frames=a.frames, interval=interval, blit=False, repeat=False)
    if a.save:
        anim.save(a.save, fps=10, dpi=80)
        print(f"저장: {a.save}")
    else:
        plt.show()


if __name__ == "__main__":
    main()
