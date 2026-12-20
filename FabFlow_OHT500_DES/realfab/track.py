"""SMAT2022 레일 네트워크: 방향 그래프 + ZCU 구역 + 포트 위치 + 최단 시간 경로.

- 엣지 = SMAT2022 Rail 한 줄 (직선 5 m/s, 곡선 1 m/s). 길이는 노드 사이 직선 거리.
- 포트 = (엣지, 엣지 시작점부터 거리 m). OHT는 그 지점 바로 위에 정차해 호이스트를 내린다.
- ZCU(Zone Control Unit): 합류·분기·교차 구간. STOP 주소에서 구역을 잡고 RESET 주소를 꼬리까지
  지나가면 놓는다. 한 구역에는 한 대만 (실제 OHT 합류 제어 방식, SMAT2022 ZCU 시트).
- 이동 시간 추정 = 엣지 자유 주행 시간 + 곡선 진입·탈출 가감속 손실 (사다리꼴 속도 곡선).
"""
from __future__ import annotations

import heapq
import json
import math
from pathlib import Path

import numpy as np

DATA = Path(__file__).resolve().parents[1] / "data" / "fab_smat2022.json"


class Track:
    def __init__(self, path: str | Path = DATA, curve_speed: float | None = None):
        g = json.loads(Path(path).read_text(encoding="utf-8"))
        self.g = g
        vt = g["vehicle_type"]
        self.vmax, self.acc, self.dec = vt["max_speed"], vt["accel"], vt["decel"]
        self.veh_len, self.min_gap = vt["length"], vt["min_distance"]
        self.nodes = [tuple(p) for p in g["nodes"]]
        E = g["edges"]
        self.n_nodes, self.n_edges = len(self.nodes), len(E)
        self.e_from = [e[0] for e in E]
        self.e_to = [e[1] for e in E]
        self.e_len = [max(e[2], 1e-3) for e in E]
        self.e_curve = [bool(e[3]) for e in E]
        cs = curve_speed
        self.e_vmax = [min(e[4], cs) if (cs and e[3]) else e[4] for e in E]
        self.bays = [b["name"] for b in g["bays"]]
        self.e_bay = [self.bays[e[5]] for e in E]
        self.out = [[] for _ in self.nodes]
        self.inn = [[] for _ in self.nodes]
        for i in range(self.n_edges):
            self.out[self.e_from[i]].append(i)
            self.inn[self.e_to[i]].append(i)
        self.merge_nodes = {n for n in range(self.n_nodes) if len(self.inn[n]) > 1}
        self.diverge_nodes = {n for n in range(self.n_nodes) if len(self.out[n]) > 1}
        z = g["zcu"]
        self.zone_names = z["names"]
        self.node_zone, self.node_ztype = z["node_zone"], z["node_type"]
        # 엣지 통과 시간 (가감속 손실 포함): 직선→곡선 감속, 곡선→직선 가속 손실을 곡선 엣지에 붙인다
        self.e_time = []
        for i in range(self.n_edges):
            v = self.e_vmax[i]
            t = self.e_len[i] / v
            if self.e_curve[i] and any(not self.e_curve[p] for p in self.inn[self.e_from[i]]):
                t += self._loss(self.vmax, v)
            self.e_time.append(t)
        self.e_xy = [(self.nodes[self.e_from[i]], self.nodes[self.e_to[i]]) for i in range(self.n_edges)]
        self._dist = {}
        self._free_dist = {}
        self._hop = {}
        self.e_time0 = list(self.e_time)

    def set_traffic(self, extra: dict[int, float]):
        """OCS 동적 경로: 엣지 통과 시간 = 자유 주행 시간 + 지금 그 엣지에 선/호이스트 중인 차 때문에 생길 지연.
        경로·예상 시간 캐시를 비워서 다음 경로 계산부터 반영된다."""
        self.e_time = [t + extra.get(i, 0.0) for i, t in enumerate(self.e_time0)]
        self._dist.clear()
        self._free_dist.clear()
        self._hop.clear()

    def _loss(self, v_hi, v_lo):
        """v_hi로 달리다 v_lo 구간을 지나 다시 v_hi로 돌아올 때 잃는 시간 (감속 + 가속)."""
        d_dec = (v_hi ** 2 - v_lo ** 2) / (2 * self.dec)
        d_acc = (v_hi ** 2 - v_lo ** 2) / (2 * self.acc)
        t_real = (v_hi - v_lo) / self.dec + (v_hi - v_lo) / self.acc
        return t_real - (d_dec + d_acc) / v_hi

    # ---- 좌표 -----------------------------------------------------------------
    def xy(self, e: int, s: float):
        (ax, ay), (bx, by) = self.e_xy[e]
        u = min(1.0, max(0.0, s / self.e_len[e]))
        return ax + (bx - ax) * u, ay + (by - ay) * u

    def heading(self, e: int) -> float:
        (ax, ay), (bx, by) = self.e_xy[e]
        return math.degrees(math.atan2(by - ay, bx - ax))

    # ---- 최단 시간 (목표 노드까지, 역방향 다익스트라, 캐시) ----------------------
    def dist_to(self, node: int, avoid_bays=frozenset()) -> np.ndarray:
        key = (node, avoid_bays) if avoid_bays else node
        d = self._dist.get(key)
        if d is not None:
            return d
        dist = [math.inf] * self.n_nodes
        free = [math.inf] * self.n_nodes
        hop = [-1] * self.n_nodes
        dist[node] = free[node] = 0.0
        pq = [(0.0, node)]
        inn, e_from, e_time = self.inn, self.e_from, self.e_time
        while pq:
            dd, n = heapq.heappop(pq)
            if dd > dist[n]:
                continue
            for e in inn[n]:
                if avoid_bays and self.e_bay[e] in avoid_bays:
                    continue
                p = e_from[e]
                nd = dd + e_time[e]
                if nd < dist[p]:
                    dist[p] = nd
                    free[p] = free[n] + self.e_time0[e]
                    hop[p] = e
                    heapq.heappush(pq, (nd, p))
        arr = np.array(dist)
        self._dist[key] = arr
        self._free_dist[key] = np.array(free)
        self._hop[key] = hop
        return arr

    def path(self, e: int, s: float, te: int, ts: float, *, avoid_bays=frozenset()) -> list[int]:
        """(e, s)에서 (te, ts)까지 지나갈 엣지 목록 (현재 엣지 제외, 목표 엣지 포함)."""
        if e == te and s <= ts + 1e-6:
            return []
        target = self.e_from[te]
        self.dist_to(target, avoid_bays)
        key = (target, avoid_bays) if avoid_bays else target
        hop = self._hop[key]
        out, n, guard = [], self.e_to[e], 0
        while n != target:
            nxt = hop[n]
            if nxt < 0:
                if avoid_bays:
                    return []                # 정비 중 우회 경로가 없으면 외부에서 대기
                raise RuntimeError(f"레일 경로 없음 {e}->{te}")
            out.append(nxt)
            n = self.e_to[nxt]
            guard += 1
            if guard > self.n_edges:
                raise RuntimeError("경로 순환")
        out.append(te)
        return out

    def time(self, e: int, s: float, te: int, ts: float, *, free_flow=False) -> float:
        """정지 상태 출발 → 목표 지점 정지까지 예상 시간 (자유 주행)."""
        start_stop = self.vmax / (2 * self.acc) + self.vmax / (2 * self.dec)
        if e == te and s <= ts:
            return (ts - s) / self.e_vmax[e] + start_stop
        rest = (self.e_len[e] - s) / self.e_vmax[e]
        node = self.e_from[te]
        d = self.dist_to(node)
        if free_flow:
            d = self._free_dist[node]
        return rest + d[self.e_to[e]] + ts / self.e_vmax[te] + start_stop
