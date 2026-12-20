"""배차 엔진(fbr_dispatch)이 실제 팹(SMAT2022)을 보도록 잇는 Layout.

- OHT 이동 시간: 레일 그래프 최단 시간 (가감속·곡선 감속 포함, realfab.track)
  + 모드 C는 실시간 OHT 신호로 '경로 위에 서 있는 차(호이스트·고장)'가 풀릴 때까지의 대기를 더한다.
- AMR 이동: 인트라베이 바닥 통로(두 레일 사이) + 인터베이 아래 가로 통로를 따라가는 경로.
  AMR 도킹 위치 = 로드포트(레일 바로 아래)에서 통로 쪽으로 1 m.
"""
from __future__ import annotations

import math
from collections import defaultdict
from dataclasses import dataclass, field

import numpy as np

from fbr_dispatch.layout import Layout


class RealRail:
    """Layout.rail 자리에 들어가는 레일 모델. 위치 문자열: 포트 이름 또는 'e:<엣지>:<거리>'."""

    def __init__(self, track, ports: dict[str, tuple[int, float]]):
        self.T, self.ports = track, ports
        self.speed = track.vmax
        self.blockers: dict[int, list[tuple[float | None, float]]] = {}
        self.live_blockers = False
        self.now = 0.0
        self._paths: dict = {}
        self._delay: dict = {}
        self._pos_cache: dict[str, tuple[int, float]] = {}

    def pos(self, name: str):
        p = self.ports.get(name)
        if p is not None:
            return p
        p = self._pos_cache.get(name)
        if p is None:
            _, e, s = name.split(":")
            p = (int(e), float(s))
            if len(self._pos_cache) > 20000:
                self._pos_cache.clear()
            self._pos_cache[name] = p
        return p

    def free_time(self, a: str, b: str) -> float:
        (e, s), (te, ts) = self.pos(a), self.pos(b)
        return self.T.time(e, s, te, ts)

    def set_blockers(self, now, blockers):
        self.now, self.blockers = now, {e: [(None, u)] for e, u in blockers.items() if u > now}
        self.live_blockers = True
        self._delay.clear()

    def set_blocker_signals(self, now, signals):
        positions = defaultdict(list)
        for signal in signals:
            if signal.cell is not None and signal.until > now and signal.state in ("HOISTING", "STOPPED"):
                positions[signal.cell].append((signal.offset, signal.until))
        for blockers in positions.values():
            blockers.sort(key=lambda b: b[0] if b[0] is not None else 0.0)
        self.now, self.blockers = now, positions
        self.live_blockers = True
        self._delay.clear()

    def path_delay(self, a: str, b: str) -> float:
        if not self.blockers:
            return 0.0
        key = (a, b)
        if key in self._delay:
            return self._delay[key]
        (e, s), (te, ts) = self.pos(a), self.pos(b)
        pk = (e, te, s <= ts)
        path = self._paths.get(pk)
        if path is None:
            path = self.T.path(e, s, te, ts)
            if len(self._paths) > 50000:
                self._paths.clear()
            self._paths[pk] = path
        delay = elapsed = 0.0
        for i, edge in enumerate([e] + path):
            start = s if i == 0 else 0.0
            end = ts if i == len(path) else self.T.e_len[edge]
            speed = self.T.e_vmax[edge]
            for offset, until in self.blockers.get(edge, ()):
                if i == 0 and (offset is None or offset - start < 0.01):
                    continue                # 출발 차량 자신 또는 출발 위치 뒤의 차
                offset = 0.0 if offset is None else offset
                if start <= offset <= end:
                    arrival = self.now + elapsed + (offset - start) / speed + delay
                    delay += max(0.0, until - arrival)
            elapsed += (end - start) / speed
        self._delay[key] = delay
        return delay

    def travel_time(self, a: str, b: str) -> float:
        (e, s), (te, ts) = self.pos(a), self.pos(b)
        return self.T.time(e, s, te, ts, free_flow=self.live_blockers) + self.path_delay(a, b)


@dataclass
class RealLayout(Layout):
    track: object = None
    aisles: dict = field(default_factory=dict)       # 베이 → (통로 x, y 최소, y 최대)
    cross_y: list = field(default_factory=list)      # 가로 통로 y (인터베이 아래)
    dock: dict = field(default_factory=dict)         # 포트 → AMR 도킹 점
    _vc: tuple = (None, None)
    _amr_t: dict = field(default_factory=dict)
    # FABMOVER 실물 (팀 메카넘 에셋·fbr_nav v2, 2026-12-16 정리 문서): 사다리꼴 주행
    amr_acc: float = 0.212          # 축 가속·감속 m/s² (KMR iisy 0.3 m/s²을 축마다 /√2)
    amr_v_fast: float = 1.5         # 순수 직진 (사람·장비 없는 긴 교차 통로)
    amr_v_mixed: float = 1.0        # 병진 혼합 (베이 안 통로·장비 앞)
    amr_align: float = 16.0         # 정차마다 접근점 도착·방향 맞춤 (실측 회귀 고정항)
    amr_dock: float = 30.0          # 도킹 1.2 m @ 0.04 m/s (들어가기·나오기 각)
    amr_arm_base: float = 10.0      # 팔 작업 고정
    amr_arm_per: float = 20.0       # 팔 작업 FOUP 1개당
    amr_v_pen: float = 0.05         # FOUP 1개당 최고 속도 감소 (웨이퍼 보호 정책)
    amr_a_pen: float = 0.075        # FOUP 1개당 가감속 감소
    amr_load_aware: bool = True     # amr_travel(a, b, n): 실은 FOUP 수 n 반영

    # ---- AMR 바닥 경로 ---------------------------------------------------------
    def amr_route(self, a: str, b: str):
        pa, pb = self.point(a), self.point(b)
        ba, bb = self._bay_at(a, pa), self._bay_at(b, pb)
        if ba is None or bb is None:
            pts = [pa, (pb[0], pa[1]), pb]
            return pts, abs(pa[0] - pb[0]) + abs(pa[1] - pb[1])
        xa, xb = self.aisles[ba][0], self.aisles[bb][0]
        if ba == bb:
            pts = [pa, (xa, pa[1]), (xa, pb[1]), pb]
        else:
            best = None
            for y in self.cross_y:
                if not (self._reach(ba, y) and self._reach(bb, y)):
                    continue
                L = abs(pa[1] - y) + abs(xa - xb) + abs(pb[1] - y)
                if best is None or L < best[0]:
                    best = (L, y)
            y = best[1] if best else (pa[1] + pb[1]) / 2
            pts = [pa, (xa, pa[1]), (xa, y), (xb, y), (xb, pb[1]), pb]
        L = sum(math.dist(p, q) for p, q in zip(pts, pts[1:]))
        return pts, L

    def _reach(self, bay, y):
        _, y0, y1 = self.aisles[bay]
        return y0 - 8 <= y <= y1 + 8

    def _bay_at(self, name, p):
        b = self.bay_of.get(name)
        if b in self.aisles:
            return b
        if name.startswith("staging:"):
            return name.split(":", 1)[1]
        return None

    def amr_travel(self, a: str, b: str, n: int = 0) -> float:
        """바닥 이동 시간 (s): 꺾임점마다 서고 다시 출발하는 사다리꼴 구간 합 + 접근·정렬.
        인터베이 아래 교차 통로(긴 직선)는 순수 직진 최고 속도, 나머지(베이 안 통로·장비 앞)는 병진 최고 속도.
        FOUP n개를 실으면 최고 속도 × (1 − 0.05n), 가감속 × (1 − 0.075n). 같은 자리면 0."""
        if a == b:
            return 0.0
        key = (a, b, n)
        t = self._amr_t.get(key)
        if t is None:
            pts, _ = self.amr_route(a, b)
            acc = self.amr_acc * max(0.1, 1 - self.amr_a_pen * n)
            kv = max(0.1, 1 - self.amr_v_pen * n)
            vf = min(self.amr_v_fast, self.amr_speed) * kv
            vm = min(self.amr_v_mixed, self.amr_speed) * kv
            cross = set(round(y, 3) for y in self.cross_y)
            t = 0.0
            for p, q in zip(pts, pts[1:]):
                L = math.dist(p, q)
                if L < 1e-6:
                    continue
                v = vf if (abs(p[1] - q[1]) < 1e-6 and round(p[1], 3) in cross) else vm
                t += L / v + v / acc if L >= v * v / acc else 2 * math.sqrt(L / acc)
            t += self.amr_align
            if len(self._amr_t) > 200000:
                self._amr_t.clear()
            self._amr_t[key] = t
        return t

    def amr_stop_time(self, n_foups: int = 1, docked: bool = False) -> float:
        """정차 1회 작업 시간: 도킹 들어가기 + 팔(고정 + FOUP당) (나오기는 다음 출발 때 더함).
        이미 그 자리에 도킹해 있으면 팔 FOUP당 시간만."""
        if docked:
            return self.amr_arm_per * n_foups
        return self.amr_dock + self.amr_arm_base + self.amr_arm_per * n_foups

    def nearest_staging(self, bay: str) -> str:
        return f"staging:{bay}"

    # ---- OHT 후보 빠르게 고르기 (차량 500대) ---------------------------------------
    def oht_candidates(self, job, vehicles, now, k, *, excluded=frozenset()):
        T, rail = self.track, self.rail
        key = (now, id(vehicles), len(vehicles))
        if self._vc[0] != key:
            idx, edge, s, base = [], [], [], []
            for c, v in enumerate(vehicles):
                if v.kind.value != "OHT":
                    continue
                e, ss = rail.pos(v.busy_end_position or v.position)
                idx.append(c)
                edge.append(e)
                s.append(ss)
                base.append(max(0.0, v.busy_until - now))
            idx, edge, s, base = map(np.array, (idx, edge, s, base))
            e_len = np.array(T.e_len)[edge] if len(edge) else np.zeros(0)
            e_v = np.array(T.e_vmax)[edge] if len(edge) else np.zeros(0)
            to = np.array(T.e_to)[edge] if len(edge) else np.zeros(0, int)
            rest = (e_len - s) / e_v
            object.__setattr__(self, "_vc", (key, (idx, edge, s, base + rest, base, to)))
        idx, edge, s, base_rest, base, to = self._vc[1]
        if len(idx) == 0:
            return []
        te, ts = rail.pos(job.source)
        d = T.dist_to(T.e_from[te])
        q = base_rest + d[to] + ts / T.e_vmax[te]
        same = (edge == te) & (s <= ts)
        if same.any():
            q = np.where(same, base + (ts - s) / T.e_vmax[te], q)
        if excluded:
            allowed = np.fromiter((vehicles[i].id not in excluded for i in idx), dtype=bool, count=len(idx))
            idx, q = idx[allowed], q[allowed]
            if len(q) == 0:
                return []
        kk = min(k, len(q))
        sel = np.argpartition(q, kk - 1)[:kk]
        return [int(idx[i]) for i in sel[np.argsort(q[sel])]]


def build_layout(track, equipment, amr_speed=1.0, amr_handling=25.0, hoist_total=25.0, stb_ports=()):
    """장비 목록(SMAT2022 Equipment + 포트) → RealLayout. 반환: (layout, ports)"""
    T = track
    # 베이 통로: 베이 안 세로 레일 중 가장 긴 두 줄의 가운데
    vert = defaultdict(lambda: defaultdict(float))
    ys = defaultdict(list)
    for i in range(T.n_edges):
        (ax, ay), (bx, by) = T.e_xy[i]
        b = T.e_bay[i]
        ys[b] += [ay, by]
        if abs(ax - bx) < 1e-3:
            vert[b][round(ax, 2)] += T.e_len[i]
    aisles = {}
    for b, xs in vert.items():
        if b.startswith("InterBay"):
            continue
        two = sorted(xs, key=lambda x: -xs[x])[:2]
        aisles[b] = (sum(two) / len(two), min(ys[b]), max(ys[b]), tuple(sorted(two)))
    cross_y = sorted(sum(ys[b]) / len(ys[b]) for b in ys if b.startswith("InterBay"))
    ports, stations, bay_of, dock = {}, {}, {}, {}
    for eq in equipment:
        for i, (e, s) in enumerate(eq["ports"]):
            name = f"{eq['name']}#{i}"
            ports[name] = (e, s)
            x, y = T.xy(e, s)
            bay = eq["bay"]
            bay_of[name] = bay
            if bay in aisles:
                xc = aisles[bay][0]
                x = x + (1.0 if xc > x else -1.0)       # 레일 아래 로드포트 → 통로 쪽 1 m
            stations[name] = (x, y)
            dock[name] = (x, y)
    # 사이드·언더 트랙 버퍼 (OHT 전용, 천장 높이) — 이름 STB<번호>#0
    for k, (e, s, bay, _typ) in enumerate(stb_ports):
        name = f"STB{k}#0"
        ports[name] = (e, s)
        stations[name] = T.xy(e, s)
        bay_of[name] = bay
    staging = {f"staging:{b}": (a[0], (a[1] + a[2]) / 2) for b, a in aisles.items()}
    rail = RealRail(T, ports)
    lay = RealLayout(stations=stations, bay_of=bay_of, staging=staging, rail_order=[], rail_length=1.0,
                     amr_speed=amr_speed, amr_handling=amr_handling, oht_speed=T.vmax, oht_hoist=hoist_total,
                     bottleneck=set(), rail=rail, track=T,
                     aisles={b: a[:3] for b, a in aisles.items()}, cross_y=cross_y, dock=dock)
    lay._rails = {b: a[3] for b, a in aisles.items()}
    return lay, ports
