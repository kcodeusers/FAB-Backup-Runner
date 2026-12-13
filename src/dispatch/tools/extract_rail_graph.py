"""fab_nnfc.usd의 OHT 레일(시각용 Cube 248개)·합류점·차량을 방향 그래프 JSON으로 뽑는다.

USD 레일은 연결 정보 없이 Cube만 있으므로
1) 각 Cube의 중심·z회전·길이(scale x)로 양 끝점을 구하고 (Cube +x 방향 = 진행 방향)
2) 가까운 끝점(tol)을 한 노드로 묶고
3) 합류점(Merge)·다른 레일 끝점이 긴 직선 중간에 닿으면 그 지점에서 직선을 쪼갠다.

실행 (pxr 필요: `pip install usd-core` 또는 Isaac Sim의 python.sh):
    python3 src/dispatch/tools/extract_rail_graph.py isaacpjt/fab_scene/fab_nnfc.usd src/dispatch/data/rail_graph.json
"""
import json
import math
import sys

from pxr import Usd

TOL = 0.2


def segments(stage):
    out = []
    for k in stage.GetPrimAtPath("/World/OHT/Rail").GetChildren():
        t = k.GetAttribute("xformOp:translate").Get()
        r = k.GetAttribute("xformOp:rotateXYZ").Get() or (0, 0, 0)
        length = k.GetAttribute("xformOp:scale").Get()[0]
        th = math.radians(r[2])
        dx, dy = math.cos(th) * length / 2, math.sin(th) * length / 2
        out.append((k.GetName(), (t[0] - dx, t[1] - dy), (t[0] + dx, t[1] + dy)))
    return out


def point_on_segment(p, a, b):
    """p가 선분 a-b 내부(끝점 제외)에 TOL 이내로 놓이면 a로부터의 비율, 아니면 None."""
    ax, ay = a
    bx, by = b
    L2 = (bx - ax) ** 2 + (by - ay) ** 2
    if L2 == 0:
        return None
    u = ((p[0] - ax) * (bx - ax) + (p[1] - ay) * (by - ay)) / L2
    L = math.sqrt(L2)
    if u * L <= TOL or (1 - u) * L <= TOL:
        return None  # 끝점 근처(곡선 이음부 겹침)는 쪼개지 않음
    q = (ax + u * (bx - ax), ay + u * (by - ay))
    return u if math.dist(p, q) < TOL else None


def build(stage):
    segs = segments(stage)
    merges = {}
    for m in stage.GetPrimAtPath("/World/OHT/Merge").GetChildren():
        t = m.GetAttribute("xformOp:translate").Get()
        merges[m.GetName()] = (t[0], t[1])
    # 직선 중간을 쪼갤 지점 후보: 합류점 + 모든 레일 끝점
    cut_points = list(merges.values()) + [p for _, a, b in segs for p in (a, b)]
    pieces = []
    for name, a, b in segs:
        us = sorted({round(u, 4) for p in cut_points if (u := point_on_segment(p, a, b)) is not None})
        bounds = [0.0, *us, 1.0]
        pts = [(a[0] + u * (b[0] - a[0]), a[1] + u * (b[1] - a[1])) for u in bounds]
        for i, (p, q) in enumerate(zip(pts, pts[1:])):
            pieces.append((f"{name}" + (f".{i}" if len(pts) > 2 else ""), p, q))

    nodes = []

    def node(p):
        for i, q in enumerate(nodes):
            if math.dist(p, q) < TOL:
                return i
        nodes.append(p)
        return len(nodes) - 1

    edges, seen = [], set()
    for n, p, q in pieces:
        a, b = node(p), node(q)
        if a == b or (a, b) in seen:
            continue
        seen.add((a, b))
        edges.append({"id": n, "from": a, "to": b, "length": round(math.dist(p, q), 4)})
    merge_nodes = {name: min(range(len(nodes)), key=lambda i: math.dist(nodes[i], p))
                   for name, p in merges.items()}
    vehicles = {}
    for v in stage.GetPrimAtPath("/World/OHT").GetChildren():
        if v.GetName().startswith("V"):
            t = v.GetAttribute("xformOp:translate").Get()
            vehicles[v.GetName()] = [round(t[0], 3), round(t[1], 3)]
    return {
        "source": "isaacpjt/fab_scene/fab_nnfc.usd",
        "nodes": [[round(x, 4), round(y, 4)] for x, y in nodes],
        "edges": edges,
        "merges": merge_nodes,
        "vehicles": vehicles,
    }


def main():
    stage = Usd.Stage.Open(sys.argv[1])
    graph = build(stage)
    with open(sys.argv[2], "w", encoding="utf-8") as f:
        json.dump(graph, f, ensure_ascii=False, indent=1)
    print(f"nodes {len(graph['nodes'])}, edges {len(graph['edges'])}, merges {len(graph['merges'])}, "
          f"vehicles {len(graph['vehicles'])}, length {sum(e['length'] for e in graph['edges']):.1f} m")


if __name__ == "__main__":
    main()
