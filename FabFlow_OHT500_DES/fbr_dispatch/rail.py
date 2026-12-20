"""USD에서 뽑은 OHT 레일 그래프(data/rail_graph.json)를 1 m 셀로 나눈 네트워크.

- 셀 하나에 OHT 1대 (구간 점유). 합류점은 두 입력 셀이 같은 다음 셀을 다투는 지점이 된다.
- 최단 경로·통과 시간은 셀 그래프 위 다익스트라로 계산하고 목표별로 캐시한다.
배차 엔진은 travel_time()만 쓰고, 셀 점유 실행은 sim/rail_sim.py가 맡는다.
"""
from __future__ import annotations

import heapq
import json
import math
from pathlib import Path

DATA = Path(__file__).resolve().parents[1] / "data" / "rail_graph.json"

# OHT가 FOUP를 내리고 올리는 위치: 장비(로드포트) 중심, USD 프림 바운딩 박스 중심값
STATION_XY = {
    "stocker": (-0.64, -3.18),
    "tool_1": (3.66, -4.37),
    "tool_2": (7.46, -4.55),
    "tool_3": (13.89, -6.89),
    "shipping": (-17.79, 20.56),
}
ZONES = {"cmos": ((6.5, -5.0), 12.0), "logistics": ((-17.8, 20.5), 10.0)}


class RailNetwork:
    def __init__(self, path: str | Path = DATA, cell_length: float = 1.0, speed: float = 2.0,
                 curve_speed: float | None = None):
        g = json.loads(Path(path).read_text(encoding="utf-8"))
        self.speed = speed
        self.curve_speed = curve_speed or speed
        self.nodes = [tuple(p) for p in g["nodes"]]
        self.merge_nodes = set(g["merges"].values())
        self.usd_vehicles = {k: tuple(v) for k, v in g.get("vehicles", {}).items()}
        self.cell_time: list[float] = []
        self.cell_curve: list[bool] = []
        self.zone: list[str] = []
        # 셀 만들기: 엣지를 cell_length 단위로 쪼갬
        self.cell_xy: list[tuple[float, float]] = []
        self.cell_len: list[float] = []
        self.cell_end_node: list[int | None] = []
        self.next: list[list[int]] = []
        first_of_edge, last_of_edge = {}, {}
        out_edges: dict[int, list[int]] = {}
        for ei, e in enumerate(g["edges"]):
            a, b = self.nodes[e["from"]], self.nodes[e["to"]]
            n = max(1, round(e["length"] / cell_length))
            ids = []
            for k in range(n):
                u = (k + 0.5) / n
                self.cell_xy.append((a[0] + u * (b[0] - a[0]), a[1] + u * (b[1] - a[1])))
                self.cell_len.append(e["length"] / n)
                curve = bool(e.get("curve"))
                self.cell_curve.append(curve)
                self.cell_time.append(e["length"] / n / (self.curve_speed if curve else self.speed))
                self.zone.append(e.get("zone") or self._zone(self.cell_xy[-1]))
                self.cell_end_node.append(e["to"] if k == n - 1 else None)
                self.next.append([])
                ids.append(len(self.cell_xy) - 1)
            for x, y in zip(ids, ids[1:]):
                self.next[x].append(y)
            first_of_edge[ei], last_of_edge[ei] = ids[0], ids[-1]
            out_edges.setdefault(e["from"], []).append(ei)
        for ei, e in enumerate(g["edges"]):
            for nxt in out_edges.get(e["to"], []):
                self.next[last_of_edge[ei]].append(first_of_edge[nxt])
        self.prev: list[list[int]] = [[] for _ in self.cell_xy]
        for c, ns in enumerate(self.next):
            for n in ns:
                self.prev[n].append(c)
        # 합류점 바로 앞 셀 (여기서 대기 = 합류 대기열)
        self.merge_entry = {c for c, end in enumerate(self.cell_end_node) if end in self.merge_nodes}
        ends = [c for c, end in enumerate(self.cell_end_node) if end is not None]
        if "stations" in g:
            # 생성 레이아웃: 스테이션 노드로 들어가는 셀 = 그 포트 위 정차 위치
            into = {}
            for c in ends:
                into.setdefault(self.cell_end_node[c], c)
            self.stations = g["stations"]
            self.station_cell = {name: into[st["node"]] for name, st in g["stations"].items()}
        else:
            # USD 그래프: 노드로 들어가는 셀 중 장비에 가장 가까운 것
            self.stations = {}
            self.station_cell = {s: min(ends, key=lambda c: math.dist(self.cell_xy[c], xy))
                                 for s, xy in STATION_XY.items()}
        self._dist_cache: dict[int, list[float]] = {}
        self.blockers: dict[int, float] = {}   # 셀 → 막힘이 풀릴 시각 (호이스트·고장 정차 OHT)
        self.now = 0.0
        self._delay_cache: dict[tuple[int, int], float] = {}

    @staticmethod
    def _zone(xy):
        for name, (center, radius) in ZONES.items():
            if math.dist(xy, center) <= radius:
                return name
        return "other"

    def nearest_cell(self, xy) -> int:
        return min(range(len(self.cell_xy)), key=lambda c: math.dist(self.cell_xy[c], xy))

    def dist_to(self, target: int) -> list[float]:
        """모든 셀에서 target 셀까지 주행 시간 (s, 곡선 감속 반영). 역방향 다익스트라, 캐시."""
        if target in self._dist_cache:
            return self._dist_cache[target]
        dist = [math.inf] * len(self.cell_xy)
        dist[target] = 0.0
        pq = [(0.0, target)]
        while pq:
            d, c = heapq.heappop(pq)
            if d > dist[c]:
                continue
            for p in self.prev[c]:
                nd = d + self.cell_time[c]
                if nd < dist[p]:
                    dist[p] = nd
                    heapq.heappush(pq, (nd, p))
        self._dist_cache[target] = dist
        return dist

    def next_hop(self, cell: int, target: int) -> int | None:
        if cell == target:
            return None
        dist = self.dist_to(target)
        return min(self.next[cell], key=lambda n: dist[n], default=None)

    def cell_of(self, name: str) -> int:
        if name.startswith("cell:"):
            return int(name[5:])
        return self.station_cell[name]

    def set_blockers(self, now: float, blockers: dict[int, float]) -> None:
        """OHT 실시간 신호로 서 있는 차량 위치를 갱신. 그 뒤를 지나는 경로는 풀릴 때까지 기다린다."""
        self.now, self.blockers = now, {c: u for c, u in blockers.items() if u > now}
        self._delay_cache.clear()

    def path_delay(self, a: int, b: int) -> float:
        """최단 경로의 각 선행 차량에 도착할 때 아직 남은 대기만 합산한다."""
        if not self.blockers:
            return 0.0
        key = (a, b)
        if key in self._delay_cache:
            return self._delay_cache[key]
        delay, travel, c, steps = 0.0, 0.0, a, 0
        while c != b and c is not None and steps < len(self.cell_xy):
            c = self.next_hop(c, b)
            steps += 1
            if c is None:
                break
            if c in self.blockers:
                delay += max(0.0, self.blockers[c] - self.now - travel - delay)
            travel += self.cell_time[c]
        self._delay_cache[key] = delay
        return delay

    def travel_time(self, a: str, b: str) -> float:
        ca, cb = self.cell_of(a), self.cell_of(b)
        return self.dist_to(cb)[ca] + self.path_delay(ca, cb)
