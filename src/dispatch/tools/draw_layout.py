"""레이아웃 JSON을 PNG로 그린다: python3 tools/draw_layout.py data/fab_full.json fab.png"""
import json, sys
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
g = json.load(open(sys.argv[1]))
fig, ax = plt.subplots(figsize=(14, 9))
N = g["nodes"]
for e in g["edges"]:
    a, b = N[e["from"]], N[e["to"]]
    col = "#c0392b" if e["zone"].startswith("ib") else "#7f8c8d"
    ax.annotate("", xy=b, xytext=a, arrowprops=dict(arrowstyle="-|>", color=col, lw=1.2, mutation_scale=7))
colors = {"photo": "#8e44ad", "etch": "#2980b9", "depo": "#27ae60", "diffusion": "#e67e22", "cmp": "#16a085", "metrology": "#7f8c8d", "stocker": "#2c3e50"}
for name, s in g["stations"].items():
    x, y = s["floor"]
    ax.add_patch(plt.Rectangle((x - 0.9, y - 1.4), 1.8, 2.8, color=colors[s["type"]], alpha=0.85))
for bay, t in g["bay_types"].items():
    xs = [s["floor"][0] for s in g["stations"].values() if s["bay"] == bay]
    ys = [s["floor"][1] for s in g["stations"].values() if s["bay"] == bay]
    cx = sum(xs)/len(xs); cy = max(ys)+4 if bay[0]=="N" else min(ys)-4
    ax.text(cx, cy, f"{bay}\n{t}", ha="center", va="center", fontsize=9, fontweight="bold" if bay==g["spec"]["amr_bay"] else None,
            color="#d35400" if bay==g["spec"]["amr_bay"] else "black")
sp = g["spec"]
ax.set_title(f"10-bay fab (tools 100, OHT track {sum(e['length'] for e in g['edges']):.0f} m, merges {len(g['merges'])})  red=interbay, grey=intrabay loop, orange label = AMR bay")
xs=[p[0] for p in N]; ys=[p[1] for p in N]; ax.set_xlim(min(xs)-5, max(xs)+5); ax.set_ylim(min(ys)-8, max(ys)+8)
ax.set_aspect("equal"); ax.set_xlabel("x (m)"); ax.set_ylabel("y (m)")
handles = [plt.Rectangle((0,0),1,1,color=c) for c in colors.values()]
ax.legend(handles, list(colors), loc="upper left", bbox_to_anchor=(1.01, 1.0))
plt.savefig(sys.argv[2], dpi=130)
