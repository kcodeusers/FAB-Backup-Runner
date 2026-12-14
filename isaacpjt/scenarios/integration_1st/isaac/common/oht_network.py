"""OHT 레일 망 (방향 그래프) — Isaac 없이 numpy 만 사용 (Task 와 Controller 가 같이 씀)

    루프   : 둥근 모서리 사각형, 한 방향 운행. 약 STEP m 간격의 노드로 잘게 나눔
    연결   : 분기(루프 A 노드 -> 루프 B 노드), 합류(루프 B -> 루프 A) 직선 레일
    차량   : (지금 노드 u, 다음 노드 v, u 에서 간 거리) 로 위치를 나타냄
"""
import heapq
import math

import numpy as np

STEP = 1.0


def rounded_rect(x0, y0, x1, y1, r, k=6):
    """시계 반대 방향 둥근 사각형 꼭짓점 (그리기용) — 모서리를 k 조각 원호로"""
    x0, x1 = min(x0, x1), max(x0, x1)
    y0, y1 = min(y0, y1), max(y0, y1)
    r = min(r, (x1 - x0) / 2 - 1e-3, (y1 - y0) / 2 - 1e-3)
    pts = []
    for cx, cy, a0 in ((x1 - r, y0 + r, -90), (x1 - r, y1 - r, 0), (x0 + r, y1 - r, 90), (x0 + r, y0 + r, 180)):
        for i in range(k + 1):
            a = math.radians(a0 + 90 * i / k)
            pts.append((cx + r * math.cos(a), cy + r * math.sin(a)))
    return pts


class OhtNetwork:
    def __init__(self):
        self.xy = []                    # 노드 좌표
        self.out = []                   # 노드 -> [다음 노드]
        self.inn = []                   # 노드 -> [이전 노드]
        self.loop_of = []               # 노드 -> 루프 이름 (연결 레일 중간 노드는 "LINK")
        self.loops = {}                 # 루프 이름 -> 노드 목록
        self.draw = []                  # 그리기용 선분 [((x,y),(x,y)), ...]

    def _node(self, x, y, loop):
        self.xy.append((x, y))
        self.out.append([])
        self.inn.append([])
        self.loop_of.append(loop)
        return len(self.xy) - 1

    def _edge(self, u, v):
        self.out[u].append(v)
        self.inn[v].append(u)

    def add_loop(self, name, corners):
        pts = corners + corners[:1]
        nodes = []
        for a, b in zip(pts[:-1], pts[1:]):
            self.draw.append((a, b))
            n = max(1, int(math.dist(a, b) / STEP))
            for i in range(n):
                t = i / n
                nodes.append(self._node(a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, name))
        for u, v in zip(nodes, nodes[1:] + nodes[:1]):
            self._edge(u, v)
        self.loops[name] = nodes

    def nearest(self, xy, loop=None):
        cand = self.loops[loop] if loop else range(len(self.xy))
        return min(cand, key=lambda i: math.dist(self.xy[i], xy))

    def link(self, loop_a, xy_a, loop_b, xy_b, tag="LINK"):
        """loop_a 의 xy_a 근처 노드에서 loop_b 의 xy_b 근처 노드로 가는 연결 레일 (분기 또는 합류)"""
        u, v = self.nearest(xy_a, loop_a), self.nearest(xy_b, loop_b)
        a, b = self.xy[u], self.xy[v]
        self.draw.append((a, b))
        n = max(1, int(math.dist(a, b) / STEP))
        prev = u
        for i in range(1, n):
            t = i / n
            m = self._node(a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, tag)
            self._edge(prev, m)
            prev = m
        self._edge(prev, v)

    def seg_len(self, u, v):
        return math.dist(self.xy[u], self.xy[v])

    def pose(self, u, v, d):
        (ax, ay), (bx, by) = self.xy[u], self.xy[v]
        L = max(self.seg_len(u, v), 1e-6)
        t = min(d / L, 1.0)
        return ax + (bx - ax) * t, ay + (by - ay) * t, math.degrees(math.atan2(by - ay, bx - ax))

    def route(self, src, dst):
        """최단 경로 (노드 목록, src 포함). 못 가면 None"""
        dist, prev = {src: 0.0}, {}
        pq = [(0.0, src)]
        while pq:
            d, u = heapq.heappop(pq)
            if u == dst:
                break
            if d > dist.get(u, 1e18):
                continue
            for v in self.out[u]:
                nd = d + self.seg_len(u, v)
                if nd < dist.get(v, 1e18):
                    dist[v], prev[v] = nd, u
                    heapq.heappush(pq, (nd, v))
        if dst not in dist:
            return None
        path = [dst]
        while path[-1] != src:
            path.append(prev[path[-1]])
        return path[::-1]

    @property
    def merges(self):
        return [i for i, p in enumerate(self.inn) if len(p) > 1]

    @property
    def total_length(self):
        return sum(self.seg_len(u, v) for u in range(len(self.out)) for v in self.out[u])
