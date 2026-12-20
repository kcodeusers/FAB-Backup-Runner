"""AMR 바닥 통로 그래프 (팀 3D 팹의 /World/AMRLanes). AMR은 통로 가운데 선을 따라 움직이고,
통로에서 포트까지는 직선으로 들어간다고 본다."""
from __future__ import annotations

import math
from dataclasses import dataclass, field

from .layout import Layout


def _proj(p, a, b):
    ax, ay = a
    bx, by = b
    dx, dy = bx - ax, by - ay
    L2 = dx * dx + dy * dy
    u = 0.0 if L2 == 0 else max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / L2))
    return (ax + u * dx, ay + u * dy), u


class LaneGraph:
    def __init__(self, nodes, edges):
        self.nodes = [tuple(p) for p in nodes]
        self.edges = [(int(a), int(b), float(L)) for a, b, L, *_ in edges]
        n = len(self.nodes)
        D = [[math.inf] * n for _ in range(n)]
        nxt = [[None] * n for _ in range(n)]
        for i in range(n):
            D[i][i], nxt[i][i] = 0.0, i
        for a, b, L in self.edges:          # 통로는 양방향
            for u, v in ((a, b), (b, a)):
                if L < D[u][v]:
                    D[u][v], nxt[u][v] = L, v
        for k in range(n):
            for i in range(n):
                for j in range(n):
                    if D[i][k] + D[k][j] < D[i][j]:
                        D[i][j] = D[i][k] + D[k][j]
                        nxt[i][j] = nxt[i][k]
        self.D, self.nxt = D, nxt
        self._acc = {}

    def access(self, p):
        """p에서 가장 가까운 통로 위 점: (점, 엣지 번호, 직선 거리)."""
        key = (round(p[0], 3), round(p[1], 3))
        if key not in self._acc:
            best = None
            for ei, (a, b, _) in enumerate(self.edges):
                q, _u = _proj(p, self.nodes[a], self.nodes[b])
                d = math.dist(p, q)
                if best is None or d < best[2]:
                    best = (q, ei, d)
            self._acc[key] = best
        return self._acc[key]

    def route(self, p, q):
        """p → q 경로 점들과 길이 (포트 → 통로 → 통로 그래프 → 통로 → 포트)."""
        if p == q:
            return [p, q], 0.0
        ap, ep, dp = self.access(p)
        aq, eq, dq = self.access(q)
        if ep == eq:
            pts = [p, ap, aq, q]
            return pts, dp + math.dist(ap, aq) + dq
        best = None
        for i in self.edges[ep][:2]:
            for j in self.edges[eq][:2]:
                L = math.dist(ap, self.nodes[i]) + self.D[i][j] + math.dist(self.nodes[j], aq)
                if best is None or L < best[0]:
                    best = (L, i, j)
        L, i, j = best
        mid = [self.nodes[i]]
        while i != j:
            i = self.nxt[i][j]
            mid.append(self.nodes[i])
        return [p, ap, *mid, aq, q], dp + L + dq


@dataclass
class LaneLayout(Layout):
    lanes: LaneGraph | None = None
    _cache: dict = field(default_factory=dict, repr=False)

    def amr_route(self, a: str, b: str):
        key = (a, b)
        if key not in self._cache:
            self._cache[key] = self.lanes.route(self.point(a), self.point(b))
        return self._cache[key]

    def amr_travel(self, a: str, b: str) -> float:
        return self.amr_route(a, b)[1] / self.amr_speed
