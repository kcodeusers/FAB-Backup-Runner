"""10베이 전체 팹 시뮬 화면 (matplotlib 애니메이션, CPU만 사용).

    python3 sim/view_full.py                      # 모드 A·C 나란히, 같은 시드
    python3 sim/view_full.py --mode C             # C만 크게
    python3 sim/view_full.py --breakdowns 12      # OHT 고장 많이 (AMR 대체 투입이 잘 보임)
    python3 sim/view_full.py --save fab.gif --frames 300   # 창 없이 GIF로 저장

색: OHT 회색=빈 차 대기, 파랑=집으러 가는 중, 초록=운반 중, 자홍=핫 랏 운반, 노랑=호이스트(적재·하역),
    빨강=고장 정차, 검은 테두리=앞 차 때문에 막힘.  주황 삼각형=AMR.  베이 바탕 붉을수록 정체 위험(모드 C 예측값).
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import matplotlib
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter
from matplotlib.collections import LineCollection

from sim.full_fab_sim import FullConfig, FullFabSim
from sim.tracking import Tracker

STATE_COLOR = {"IDLE": "#95a5a6", "EMPTY": "#2e86de", "CARRY": "#27ae60", "HOT": "#e84393",
               "HOIST": "#f1c40f", "STOPPED": "#e74c3c", "STAGE": "#2e86de"}
TYPE_COLOR = {"clean": "#bdc3c7", "photo": "#8e44ad", "etch": "#2980b9", "depo": "#27ae60", "diffusion": "#e67e22",
              "cmp": "#16a085", "metrology": "#7f8c8d", "stocker": "#2c3e50"}


class Panel:
    def __init__(self, ax, sim: FullFabSim, title: str):
        self.ax, self.sim, self.title = ax, sim, title
        net = sim.net
        # 레일
        segs = [(net.cell_xy[c], net.cell_xy[n]) for c in range(len(net.cell_xy)) for n in net.next[c]
                if abs(net.cell_xy[c][0] - net.cell_xy[n][0]) + abs(net.cell_xy[c][1] - net.cell_xy[n][1]) < 6]
        ax.add_collection(LineCollection(segs, colors="#bdc3c7", linewidths=0.8, zorder=1))
        lanes = getattr(sim.layout, "lanes", None)
        if lanes is not None:   # AMR 바닥 통로 (USD /World/AMRLanes)
            ax.add_collection(LineCollection([(lanes.nodes[a], lanes.nodes[b]) for a, b, _ in lanes.edges],
                                             colors="#abebc6", linewidths=6, zorder=0.5))
        # 베이 바탕 (정체 위험 색)
        self.bay_patch = {}
        for bay in sorted({st["bay"] for st in net.stations.values()}):
            pts = [st["floor"] for st in net.stations.values() if st["bay"] == bay]
            xs, ys = [p[0] for p in pts], [p[1] for p in pts]
            r = plt.Rectangle((min(xs) - 3, min(ys) - 3), max(xs) - min(xs) + 6, max(ys) - min(ys) + 6,
                              color="#e74c3c", alpha=0.0, zorder=0)
            ax.add_patch(r)
            self.bay_patch[bay] = r
            ty = sim.bay_type.get(bay, "")
            north = bay[0] == "N" if sim.cfg.fab == "full" else sum(ys) / len(ys) > 0
            ax.text((min(xs) + max(xs)) / 2, max(ys) + 4 if north else min(ys) - 4,
                    f"{bay}" + (f" {ty}" if sim.cfg.fab == "full" else ""), ha="center", va="center", fontsize=7)
        # 장비·스토커
        for st in net.stations.values():
            x, y = st["floor"]
            w = 0.8 if sim.cfg.fab == "full" else 0.35
            ax.add_patch(plt.Rectangle((x - w, y - 1.5 * w), 2 * w, 3 * w, color=TYPE_COLOR.get(st["type"], "#7f8c8d"),
                                       alpha=0.55, zorder=2))
        xs = [p[0] for p in net.cell_xy]
        ys = [p[1] for p in net.cell_xy]
        if lanes is not None:
            xs += [p[0] for p in lanes.nodes]
            ys += [p[1] for p in lanes.nodes]
        ax.set_xlim(min(xs) - 5, max(xs) + 5)
        ax.set_ylim(min(ys) - 8, max(ys) + 8)
        ax.set_aspect("equal")
        ax.set_xticks([]); ax.set_yticks([])
        self.oht = ax.scatter([], [], s=22, zorder=4)
        self.amr = ax.scatter([], [], s=70, marker="^", c="#f39c12", edgecolors="black", linewidths=0.6, zorder=5)
        ax.set_title(title, fontsize=10)
        self.text = ax.text(0.5, -0.01, "", transform=ax.transAxes, ha="center", va="top", fontsize=8.5)
        self.tr = Tracker(sim)

    def draw(self):
        sim, net = self.sim, self.sim.net
        fr = self.tr.frame()
        pts = [(o[0], o[1]) for o in fr["oht"].values()]
        cols = [STATE_COLOR[o[3]] for o in fr["oht"].values()]
        edges = ["black" if o[4] else STATE_COLOR[o[3]] for o in fr["oht"].values()]
        self.oht.set_offsets(pts)
        self.oht.set_facecolors(cols)
        self.oht.set_edgecolors(edges)
        amr = [(a[0], a[1]) for a in fr["amr"].values()]
        self.amr.set_offsets(amr if amr else [[float("nan"), float("nan")]])
        for bay, patch in self.bay_patch.items():
            patch.set_alpha(0.35 * min(1.0, sim.bay_risk.get(bay, 0.0)))
        lg = sim.log
        hot = lg["hot_deliv"]
        h, m = divmod(int(sim.t) // 60, 60)
        busy = sum(1 for v, s in sim.vstate.items() if v.startswith("amr") and s["phase"] != "idle")
        n_amr = sum(1 for v in sim.vstate if v.startswith("amr"))
        self.text.set_text(
            f"t={h:d}:{m:02d}  (측정은 {int(sim.cfg.warmup // 60)}분 이후)\n"
            f"운반 {lg['moves']}건  AMR {lg['amr_moves']}건  가공완료 {lg['proc_done']}랏\n"
            f"평균 운반 {sum(lg['deliv']) / max(1, len(lg['deliv'])):.0f}s  "
            f"핫랏 {sum(hot) / max(1, len(hot)):.0f}s  Q-time 위반 {lg['qviol']}\n"
            f"고장 OHT {len(sim.broken)}  AMR 작업중 {busy}/{n_amr}")
        return [self.oht, self.amr, self.text, *self.bay_patch.values()]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--mode", choices=["A", "C", "both"], default="both")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--fab", choices=["nnfc", "full"], default="nnfc",
                    help="nnfc = 팀 3D 팹(fab_nnfc.usd) 그대로 (기본), full = 논문 수치 10베이 참고 팹")
    ap.add_argument("--oht", type=int, default=None, help="비우면 팹 기본 (nnfc 24 = USD 차량 수)")
    ap.add_argument("--amr", type=int, default=None, help="비우면 팹 기본 (nnfc 4)")
    ap.add_argument("--breakdowns", type=int, default=2, help="측정 1시간 동안 OHT 고장 횟수")
    ap.add_argument("--skip", type=float, default=1800, help="그리기 전에 빨리 돌릴 시간(초). 0이면 시작부터")
    ap.add_argument("--step", type=int, default=1, help="한 프레임당 시뮬 초 (1 = 천천히, 정체 확인용)")
    ap.add_argument("--frames", type=int, default=3600, help="프레임 수 (3600 × 1 s = 1시간)")
    ap.add_argument("--save", default=None, help="fab.gif 처럼 주면 창 대신 파일로 저장")
    a = ap.parse_args()
    if a.save:
        matplotlib.use("Agg")
    for name in ("Malgun Gothic", "AppleGothic", "NanumGothic", "Noto Sans CJK KR"):
        if any(f.name == name for f in matplotlib.font_manager.fontManager.ttflist):
            plt.rcParams["font.family"] = name
            break
    plt.rcParams["axes.unicode_minus"] = False

    modes = ["A", "C"] if a.mode == "both" else [a.mode]
    sims = [FullFabSim(FullConfig(seed=a.seed, mode=m, fab=a.fab, n_oht=a.oht, n_amr=a.amr, duration=3600,
                                  oht_breakdowns=a.breakdowns)) for m in modes]
    for s in sims:
        print(f"모드 {s.cfg.mode}: {a.skip:.0f}초 빨리 돌리는 중...")
        while s.t < a.skip:
            s.step()
    if a.fab == "full":
        fig, axes = plt.subplots(1, len(sims), figsize=(7 * len(sims), 9.5), squeeze=False)
    else:
        fig, axes = plt.subplots(len(sims), 1, figsize=(12, 6.2 * len(sims)), squeeze=False)
        axes = axes.T
    labels = {"A": "모드 A: OHT만, 가까운 빈 차", "C": "모드 C: OHT+AMR 통합 관제 (초록 띠 = AMR 통로)"}
    panels = [Panel(ax, s, labels[s.cfg.mode]) for ax, s in zip(axes[0], sims)]
    title = "팀 3D 팹 (fab_nnfc.usd)" if a.fab == "nnfc" else "10베이 참고 팹"
    fig.suptitle(f"{title} · OHT {sims[0].cfg.n_oht}대 · AMR {sims[-1].cfg.n_amr}대 · 시드 {a.seed}\nOHT 회색=대기 파랑=집으러 감 초록=운반 자홍=핫랏 노랑=호이스트 빨강=고장 검은테=막힘 | ▲=AMR | 베이 붉은 바탕=정체 위험(C)", fontsize=9)
    fig.tight_layout(rect=(0, 0.06, 1, 1))
    if a.fab != "full":
        fig.subplots_adjust(hspace=0.35)

    def update(_):
        out = []
        for p in panels:
            for _ in range(a.step):
                p.sim.step()
            out += p.draw()
        return out

    anim = FuncAnimation(fig, update, frames=a.frames, interval=100, blit=False, repeat=False)
    if a.save:
        anim.save(a.save, writer=PillowWriter(fps=20), dpi=90)
        print("저장:", a.save)
    else:
        plt.show()


if __name__ == "__main__":
    main()
