"""회피 실험 애니메이션: 같은 장면을 방식별(현재/라이다/비전/융합)로 나란히."""
from __future__ import annotations

import math

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib import animation  # noqa: E402
from matplotlib.patches import Polygon  # noqa: E402

from fbr_nav.costmap import load_static  # noqa: E402
from fbr_nav.robot_model import load_robot  # noqa: E402

for f in ("NanumGothic", "Noto Sans CJK KR", "Noto Sans KR", "UnDotum"):
    try:
        from matplotlib import font_manager
        font_manager.findfont(f, fallback_to_default=False)
        plt.rcParams["font.family"] = f
        break
    except Exception:  # noqa: BLE001
        continue
plt.rcParams["axes.unicode_minus"] = False

COL = {"fabmover_01": "#1f77b4", "fabmover_02": "#9467bd"}
LABEL = {"baseline": "현재: 고정 경로 + 정지 대기", "lidar": "제안 + 라이다만", "vision": "제안 + 비전(D455)만",
         "fusion": "제안 + 라이다·비전 융합", "fusion_nt": "융합, 교통 조정 끔"}


def _corners(cx, cy, yaw, hx, hy):
    c, s = math.cos(yaw), math.sin(yaw)
    return [(cx + c * a - s * b, cy + s * a + c * b) for a, b in ((hx, hy), (hx, -hy), (-hx, -hy), (-hx, hy))]


def save_gif(title, recs: dict, path, fps=8):
    robot = load_robot()
    bounds, boxes = load_static()
    modes = [m for m in ("baseline", "lidar", "vision", "fusion") if m in recs] or list(recs)
    n = max(len(recs[m]) for m in modes)
    fig, axes = plt.subplots(1, len(modes), figsize=(3.3 * len(modes), 5.2))
    axes = [axes] if len(modes) == 1 else list(axes)
    fig.suptitle(title, fontsize=11)
    dyn_artists = []

    def draw_static(ax):
        ax.set_xlim(bounds[0], bounds[2])
        ax.set_ylim(bounds[1], bounds[3])
        ax.set_aspect("equal")
        ax.set_xticks([])
        ax.set_yticks([])
        for b in boxes:
            (x0, y0, _), (x1, y1, _) = b["min"], b["max"]
            ax.add_patch(Polygon([(x0, y0), (x1, y0), (x1, y1), (x0, y1)], closed=True, fc="#cfcfcf", ec="#999", lw=0.4))

    for ax, m in zip(axes, modes):
        draw_static(ax)
        ax.set_title(LABEL.get(m, m), fontsize=8)

    def frame(i):
        for a in dyn_artists:
            a.remove()
        dyn_artists.clear()
        for ax, m in zip(axes, modes):
            fr = recs[m][min(i, len(recs[m]) - 1)]
            for b in fr["movers"]:
                low = b.z1 < 0.17
                top = b.z0 > 0.3
                fc = "#ff7f0e" if low else ("#ffd27f" if top else "#d62728")
                p = Polygon(_corners(b.cx, b.cy, b.yaw, b.hx, b.hy), closed=True, fc=fc, ec="k", lw=0.3,
                            alpha=0.55 if top else 0.9)
                dyn_artists.append(ax.add_patch(p))
            for name, r in fr["robots"].items():
                c = COL.get(name, "k")
                if len(r["cells"]):
                    dyn_artists.append(ax.scatter(r["cells"][:, 0], r["cells"][:, 1], s=0.6, c=c, alpha=0.5))
                if r["plan"]:
                    xs, ys = zip(*r["plan"])
                    dyn_artists.extend(ax.plot(xs, ys, "--", c=c, lw=0.8))
                pc = robot.corners(r["pose"])
                dyn_artists.append(ax.add_patch(Polygon(pc, closed=True, fc=c if not r["contact"] else "red",
                                                        ec="k", lw=0.5, alpha=0.8)))
                x, y, th = r["pose"]
                dyn_artists.extend(ax.plot([x, x + 0.6 * math.cos(th)], [y, y + 0.6 * math.sin(th)], c="w", lw=1))
                dyn_artists.append(ax.text(x + 0.5, y + 0.6, f"{r['state']}" + (f" 충돌{r['coll']}" if r["coll"] else ""),
                                           fontsize=5, color=c))
            dyn_artists.append(ax.text(bounds[0] + 0.3, bounds[1] + 0.3, f"t={fr['t']:.0f}s", fontsize=7))
        return dyn_artists

    anim = animation.FuncAnimation(fig, frame, frames=n, interval=1000 / fps, blit=False)
    fig.tight_layout()
    anim.save(str(path), writer=animation.PillowWriter(fps=fps), dpi=70)
    plt.close(fig)
