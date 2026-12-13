"""팀 3D 팹(fab_nnfc.usd)을 그대로 이산 시뮬 환경으로: data/fab_nnfc.json 생성.

    pip install usd-core   (또는 apt python3-pxr 없음 → venv)
    python3 tools/build_nnfc_fab.py ../../isaacpjt/fab_scene/fab_nnfc.usd data/fab_nnfc.json

USD에서 그대로 읽는 것: OHT 레일 그래프(data/rail_graph.json, tools/extract_rail_graph.py), 합류점 24,
OHT 24대 위치, 장비 100대와 로드포트(LP0) 위치, 스토커 3, AMR 통로(MAIN·베이 통로 10·LOGI), AMR 충전·대기 자리.
가정으로 정하는 것: 장비 공정 종류(이름 앞글자 기준, 아래 PREFIX_TYPE), EQ*** 처럼 이름으로 알 수 없는 장비는
그 베이에서 가장 많은 공정으로 둔다.
"""
import collections
import json
import math
import sys
from pathlib import Path

from pxr import Usd, UsdGeom

usd_path, out = sys.argv[1], sys.argv[2]
rail_path = Path(__file__).resolve().parents[1] / "data" / "rail_graph.json"
stage = Usd.Stage.Open(usd_path)
bbox = UsdGeom.BBoxCache(0, [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])


def box(prim):
    r = bbox.ComputeWorldBound(prim).ComputeAlignedRange()
    return list(r.GetMin()), list(r.GetMax())


def center(prim):
    lo, hi = box(prim)
    return [(lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2]


# 장비 이름 앞글자 → 공정 (NNFC 장비 코드 관례를 따른 가정)
PREFIX_TYPE = [("FOUP_CLN", "clean"), ("FURN", "diffusion"), ("AOA", "metrology"), ("FCP", "cmp"),
               ("FSB", "clean"), ("DWS", "clean"), ("NWS", "clean"),
               ("L", "photo"), ("M", "metrology"), ("E", "etch"), ("D", "diffusion"),
               ("T", "depo"), ("N", "depo")]


def tool_type(name):
    if name.startswith("EQ"):
        return None
    for p, t in PREFIX_TYPE:
        if name.startswith(p):
            return t
    return None


# ---- 1) 레일: 인터베이(메인 통로 위 고리) vs 베이 루프 ---------------------------------
g = json.loads(rail_path.read_text(encoding="utf-8"))
N = g["nodes"]
Y_IB = (-2.0, 2.6)        # 인터베이 고리: y = -1.76 (동쪽 방향) / 2.42 (서쪽 방향) + 양 끝 곡선


def is_ib(e):
    return all(Y_IB[0] <= N[i][1] <= Y_IB[1] for i in (e["from"], e["to"]))


# 베이 = 인터베이 엣지를 뺀 나머지의 연결 성분
parent = list(range(len(N)))


def find(a):
    while parent[a] != a:
        parent[a] = parent[parent[a]]
        a = parent[a]
    return a


for e in g["edges"]:
    if not is_ib(e):
        parent[find(e["from"])] = find(e["to"])
comp_nodes = collections.defaultdict(set)
for e in g["edges"]:
    if not is_ib(e):
        comp_nodes[find(e["from"])] |= {e["from"], e["to"]}

# 베이 이름: 그 루프 안을 지나는 AMR 베이 통로 이름 (USD /World/AMRLanes)
lanes = {}
for lane in stage.GetPrimAtPath("/World/AMRLanes").GetChildren():
    lo, hi = box(lane.GetChild("Floor"))
    lanes[lane.GetName()] = (lo, hi)
signs = {p.GetName(): center(p) for p in stage.GetPrimAtPath("/World/BaySigns").GetChildren()}
bay_of_comp = {}
for c, nodes in comp_nodes.items():
    xs = [N[i][0] for i in nodes]
    ys = [N[i][1] for i in nodes]
    side = "N" if sum(ys) / len(ys) > 0 else "S"
    name = None
    for sign, (sx, sy) in signs.items():          # USD /World/BaySigns 이름 (LITHO_N, CMOS_W, ...)
        if min(xs) < sx < max(xs) and (sy > 0) == (side == "N"):
            name = sign
    bay_of_comp[c] = name or f"{side}{round(min(xs))}"


def ib_section(e):
    a, b = N[e["from"]], N[e["to"]]
    x, y = (a[0] + b[0]) / 2, (a[1] + b[1]) / 2
    if x < -30:
        return "ib_W"
    if x > 29.5:
        return "ib_E"
    k = min(4, max(0, int((x + 30) // 12)))          # 12 m 구간 5개씩
    return f"ib_{'N' if y > 0.3 else 'S'}{k}"


edges = []
for e in g["edges"]:
    a, b = N[e["from"]], N[e["to"]]
    curve = abs(a[0] - b[0]) > 0.05 and abs(a[1] - b[1]) > 0.05
    zone = ib_section(e) if is_ib(e) else bay_of_comp[find(e["from"])]
    edges.append({"from": e["from"], "to": e["to"], "length": e["length"], "zone": zone, "curve": curve})

node_zone = collections.defaultdict(set)
for e in edges:
    node_zone[e["to"]].add(e["zone"])

# ---- 2) 장비·스토커 → 레일 정차 노드 (로드포트 LP0에 가장 가까운 베이 루프 노드) -----------
stations = {}
raw = []
for z in stage.GetPrimAtPath("/World/Tools").GetChildren():
    for t in z.GetChildren():
        lp = t.GetChild("LP0")
        body = t.GetChild("Body") or t
        lo, hi = box(body)
        raw.append((t.GetName(), center(lp if lp else t), z.GetName(), "tool",
                    [round(v, 2) for v in (lo[0], lo[1], hi[0], hi[1], hi[2])]))
for s in stage.GetPrimAtPath("/World/Stockers").GetChildren():
    lo, hi = box(s)
    raw.append((s.GetName(), center(s), "", "stocker", [round(v, 2) for v in (lo[0], lo[1], hi[0], hi[1], hi[2])]))

def proj(p, a, b):
    ax, ay = a
    bx, by = b
    L2 = (bx - ax) ** 2 + (by - ay) ** 2
    u = max(0.0, min(1.0, ((p[0] - ax) * (bx - ax) + (p[1] - ay) * (by - ay)) / L2)) if L2 else 0.0
    q = (ax + u * (bx - ax), ay + u * (by - ay))
    return u, q, math.dist(p, q)


# 로드포트 바로 위 레일 지점(수직 투영)을 정차·호이스트 위치로: 그 자리에서 레일 엣지를 쪼개 노드를 만든다
SNAP = 0.3     # 엣지 끝점에서 이만큼 안이면 새로 쪼개지 않고 끝점 사용
for name, xy, group, kind, body in raw:
    cands = [(i, *proj(xy, N[e["from"]], N[e["to"]])) for i, e in enumerate(edges) if not e["zone"].startswith("ib")]
    i, u, q, d = min(cands, key=lambda c: c[3])
    e = edges[i]
    L = e["length"]
    if u * L <= SNAP:
        node = e["from"]
    elif (1 - u) * L <= SNAP:
        node = e["to"]
    else:
        N.append([round(q[0], 4), round(q[1], 4)])
        node = len(N) - 1
        edges[i] = {**e, "to": node, "length": round(u * L, 4)}
        edges.append({**e, "from": node, "length": round((1 - u) * L, 4)})
    stations[name] = {"node": node, "bay": e["zone"], "type": "stocker" if kind == "stocker" else tool_type(name),
                      "floor": [round(xy[0], 3), round(xy[1], 3)], "group": group,
                      "rail_gap": round(d, 2), "box": body}

# EQ*** 등 이름으로 공정을 알 수 없는 장비 → 그 베이에서 가장 많은 공정
by_bay = collections.defaultdict(collections.Counter)
for s in stations.values():
    if s["type"] and s["type"] != "stocker":
        by_bay[s["bay"]][s["type"]] += 1
for n, s in stations.items():
    if s["type"] is None:
        s["type"] = by_bay[s["bay"]].most_common(1)[0][0] if by_bay[s["bay"]] else "metrology"
        s["type_assumed"] = True

bay_types = {b: c.most_common(1)[0][0] for b, c in by_bay.items()}

# ---- 3) AMR 통로 그래프: 통로 가운데 선 + 교차점 ----------------------------------------
amr_nodes, amr_edges = [], []


def add_node(p):
    for i, q in enumerate(amr_nodes):
        if math.dist(p, q) < 0.05:
            return i
    amr_nodes.append([round(p[0], 3), round(p[1], 3)])
    return len(amr_nodes) - 1


main_lo, main_hi = lanes["MAIN"]
main_y = (main_lo[1] + main_hi[1]) / 2
logi_lo, logi_hi = lanes["LOGI"]
logi_y = (logi_lo[1] + logi_hi[1]) / 2
lines = {"MAIN": [], "LOGI": []}
for ln, (lo, hi) in lanes.items():
    if ln in ("MAIN", "LOGI"):
        continue
    cx = (lo[0] + hi[0]) / 2
    pts = [(cx, main_y)]
    far = (cx, lo[1]) if (lo[1] + hi[1]) / 2 < 0 else (cx, hi[1])
    if far[1] > 0 and hi[1] >= logi_lo[1] - 0.1:       # 북쪽 통로가 물류 통로까지 이어짐
        far = (cx, logi_y)
        lines["LOGI"].append(cx)
    pts.append(far)
    lines["MAIN"].append(cx)
    a, b = add_node(pts[0]), add_node(pts[1])
    amr_edges.append([a, b, round(math.dist(pts[0], pts[1]), 3), ln])
for ln, (lo, hi), yy in (("MAIN", lanes["MAIN"], main_y), ("LOGI", lanes["LOGI"], logi_y)):
    xs = sorted(set([lo[0] + 0.5, hi[0] - 0.5] + lines[ln]))
    for x0, x1 in zip(xs, xs[1:]):
        a, b = add_node((x0, yy)), add_node((x1, yy))
        amr_edges.append([a, b, round(x1 - x0, 3), ln])

amr_spots = {}
for p in stage.GetPrimAtPath("/World/Logistics").GetChildren():
    if p.GetName().startswith(("Charge", "Wait")):
        amr_spots[p.GetName()] = [round(v, 3) for v in center(p)]
for p in ("AMR1", "AMR2"):
    pr = stage.GetPrimAtPath(f"/World/{p}")
    if pr:
        amr_spots[p] = [round(v, 3) for v in center(pr)]

data = {
    "source": "isaacpjt/fab_scene/fab_nnfc.usd (tools/build_nnfc_fab.py 로 생성)",
    "spec": {"name": "NNFC 팀 3D 팹", "amr_bay": None},
    "bay_types": bay_types,
    "nodes": N,
    "edges": edges,
    "merges": g["merges"],
    "stations": stations,
    "vehicles": g["vehicles"],
    "rail_z": 3.5,
    "room": [round(v, 2) for v in (*box(stage.GetPrimAtPath("/World/Cleanroom/Floor"))[0][:2],
                                   *box(stage.GetPrimAtPath("/World/Cleanroom/Floor"))[1][:2])],
    "amr": {"nodes": amr_nodes, "edges": amr_edges, "spots": amr_spots, "lanes": {k: v for k, v in lanes.items()}},
    "assumptions": {"tool_type_by_prefix": PREFIX_TYPE, "eq_tools": "베이 최다 공정으로 가정"},
}
Path(out).write_text(json.dumps(data, ensure_ascii=False, indent=0), encoding="utf-8")
zc = collections.Counter(e["zone"] for e in edges)
tc = collections.Counter(s["type"] for s in stations.values())
print(f"레일 {sum(e['length'] for e in edges):.0f} m, 구역 {dict(zc)}")
print(f"스테이션 {len(stations)}: {dict(tc)}, 공정 가정 {sum(1 for s in stations.values() if s.get('type_assumed'))}대")
print("베이별 장비:", dict(collections.Counter(s['bay'] for s in stations.values())))
gaps = sorted(((s["rail_gap"], n) for n, s in stations.items()), reverse=True)
print("로드포트-레일 수평 거리: 0.5 m 이내 %d / %d, 최대 %.2f m" % (sum(1 for d, _ in gaps if d <= 0.5), len(gaps), gaps[0][0]))
print("레일 바로 아래가 아닌 포트(>0.5 m):", [(n, d) for d, n in gaps if d > 0.5])
print(f"AMR 통로 노드 {len(amr_nodes)}, 엣지 {len(amr_edges)}, 자리 {list(amr_spots)}")
