"""OHT 운동 모델 (연속 위치·속도, 0.25 s 스텝).

실제 팹 OHT처럼:
- 가속 2.0 m/s², 감속 3.5 m/s², 직선 5 m/s, 곡선 1 m/s (SMAT2022 VehicleType·Rail)
- 차량 길이 0.784 m, 앞차와 최소 간격 0.125 m (같은 시트). 앞차·정차 지점·곡선 진입까지
  감속 거리 v²/(2·감속)을 지키며 달린다 → 앞차가 서면 뒤로 줄이 생긴다 (추월 불가).
- 합류·분기·교차 구간은 ZCU: STOP 주소 전에 구역을 요청, 비어 있고 먼저 요청한 차가 잡는다.
  못 잡으면 STOP 주소 앞에서 정지 대기. 꼬리가 RESET 주소를 지나면 놓는다.
- 정차 지점(포트 위)에서 호이스트: E84 핸드셰이크 → 하강 → 그립/해제 → 상승 → 완료 신호.
  이 동안 차량은 레일 위에 서 있어 뒤차가 막힌다.
- 빈 차는 자기 홈 베이(인트라베이) 루프를 돈다 (주차하면 레일을 막으므로).
"""
from __future__ import annotations

import math
import random
from dataclasses import dataclass


def _sv(d, v0, dec, dt):
    """이번 스텝 끝 속도 상한: 이번 스텝 이동((v0+v1)/2·dt) 뒤 감속도 dec로 거리 d 안에 설 수 있는 최대 v1.
    (매 스텝 같은 식을 쓰면 정확히 dec 감속 궤적을 따라가 불필요한 급제동이 생기지 않는다)"""
    k = dec * dt / 2
    r = k * k + 2 * dec * (d - v0 * dt / 2)
    if r <= k * k:
        return 0.0
    return math.sqrt(r) - k


@dataclass
class HoistSpec:
    """1회 적재·하역 단계별 시간 (s). 합계 25 s = Systems 2026(Ahn 외) 적재·하역 각 25 s.
    단계 분할은 SEMI E84 핸드셰이크 순서(VALID→L/U_REQ→TR_REQ→READY→BUSY→COMPT)에 맞춘 가정값."""
    e84_start: float = 3.0     # VALID·CS_0 → L_REQ/U_REQ → TR_REQ → READY
    lower: float = 8.5         # 호이스트 하강 (레일 아래 약 2.6 m, 도킹 직전 저속)
    grip: float = 2.0          # 그리퍼 열기/닫기 + 착좌 센서 확인
    lift: float = 8.5          # 호이스트 상승
    e84_end: float = 3.0       # BUSY off → COMPT → 해제
    # FOUP 무게 영향: 같은 구동력이면 가속 ∝ 1/질량 → 실은 상태 가감속·호이스트 이동이 그만큼 느려진다
    foup_mass: float = 8.2     # Entegris A300 FOUP 25 데이터시트: 빈 5.4 kg, 웨이퍼 25장 적재 8.2 kg
    vehicle_mass: float = 60.0 # OHT 주행부+호이스트 질량 (kg) — 공개 수치 없음, 가정값
    hoist_mass: float = 5.0    # 호이스트 그리퍼 질량 (kg) — 가정값
    weight_effect: bool = True

    @property
    def drive_factor(self):
        """실은 차 가감속 / 빈 차 가감속."""
        if not self.weight_effect:
            return 1.0
        return self.vehicle_mass / (self.vehicle_mass + self.foup_mass)

    @property
    def hoist_factor(self):
        """FOUP을 매단 호이스트 승강 시간 / 빈 그리퍼 승강 시간."""
        if not self.weight_effect:
            return 1.0
        # 승강 거리 고정, 가감속 구간 비중을 감안해 질량비의 1/4 제곱으로 완만하게 (가정)
        return ((self.hoist_mass + self.foup_mass) / self.hoist_mass) ** 0.25

    def phases(self, down_loaded=False, up_loaded=False):
        """down_loaded: FOUP을 매달고 내려감(하역), up_loaded: FOUP을 매달고 올라감(적재)."""
        k = self.hoist_factor
        return [("E84", self.e84_start), ("DOWN", self.lower * (k if down_loaded else 1.0)), ("GRIP", self.grip),
                ("UP", self.lift * (k if up_loaded else 1.0)), ("E84", self.e84_end)]

    @property
    def total(self):
        return self.e84_start + self.lower + self.grip + self.lift + self.e84_end


class Oht:
    __slots__ = ("id", "e", "s", "v", "path", "goal", "mode", "hoist", "hoist_t0", "held", "release",
                 "odo", "home", "wait", "why", "carry", "hot", "stop_until", "blocked_t", "zone_wait_t", "pending")

    def __init__(self, vid, e, s, home):
        self.id, self.e, self.s, self.v = vid, e, s, 0.0
        self.path: list[int] = []
        self.goal = None              # (edge, s) 정차 목표
        self.mode = "DRIVE"           # DRIVE / HOIST / DOWN(고장)
        self.hoist: list = []         # [(단계, 끝 시각)]
        self.hoist_t0 = 0.0
        self.held: set[int] = set()
        self.pending: set[int] = set()   # 요청해서 잡았지만 아직 STOP 주소를 안 지난 구역
        self.release: list = []       # [(zone, 이 주행거리에서 놓음)]
        self.odo = 0.0
        self.home = home
        self.wait = 0.0               # 이번 정지가 이어진 시간
        self.why = None               # None / "leader" / "zone" / "goal"
        self.carry = False
        self.hot = False
        self.stop_until = 0.0
        self.blocked_t = 0.0          # 누적: 앞차에 막혀 선 시간
        self.zone_wait_t = 0.0        # 누적: ZCU 구역 대기 시간


class OhtFleet:
    def __init__(self, track, starts, rng: random.Random, dt: float = 0.25, hoist: HoistSpec | None = None,
                 idle: str = "intrabay", per_bay: int = 15):
        """idle: 빈 차 대기 방식. intrabay = 홈 인트라베이 루프 순환(베이당 최대 per_bay대),
        interbay = 인터베이 루프 순환(가장 가까운 인터베이) — 인트라베이는 작업 있을 때만 들어감."""
        self.T, self.rng, self.dt = track, rng, dt
        self.idle = idle
        self.per_bay = per_bay
        self.detour = True          # 꽉 찬 베이 입구 앞에서 본선에 서지 않고 돌아오기
        self.exit_check = True      # 구역 출구 자리 확인 (SMAT2022 정의에는 없음, 교착 방지용 추가)
        self.skip_blocked = True    # 구역 앞 줄에서 출구가 막힌 차는 건너뛰고 갈 수 있는 차부터
        self.hs = hoist or HoistSpec()
        T = track
        self.L, self.gap0 = T.veh_len, T.min_gap
        # 인트라베이 목록, 베이마다 루프 진입 기준 엣지
        self.intrabays = sorted({b for b in T.e_bay if not b.startswith("InterBay")},
                                key=lambda b: (b[0], int(b[1:])))
        self.bay_edges = {}
        for i, b in enumerate(T.e_bay):
            self.bay_edges.setdefault(b, []).append(i)
        self.anchor = {b: max(es, key=lambda i: T.e_len[i]) for b, es in self.bay_edges.items()}
        self.blocked_bays = frozenset()
        self.circulation_bays = tuple(b for b in self.anchor if b.startswith("InterBay")) or tuple(self.anchor)
        # ZCU 구역 안 엣지 (STOP 주소에서 RESET 주소까지)
        self.edge_zone = [-1] * T.n_edges
        for n in range(T.n_nodes):
            if T.node_ztype[n] != 1:
                continue
            z = T.node_zone[n]
            stack = list(T.out[n])
            seen = set()
            while stack:
                e = stack.pop()
                if e in seen:
                    continue
                seen.add(e)
                self.edge_zone[e] = z
                m = T.e_to[e]
                if T.node_ztype[m] == 2 and T.node_zone[m] == z:
                    continue
                if T.node_zone[m] == z:
                    stack.extend(T.out[m])
        self.holder: dict[int, str | None] = {}
        self.queue: dict[int, list] = {}
        self.v: dict[str, Oht] = {}
        count = {}
        for i, (e, s) in enumerate(starts):
            vid = f"oht_{i:03d}"
            bay = T.e_bay[e]
            if idle == "interbay":
                if not bay.startswith("InterBay"):
                    x, y = self.T.e_xy[e][0]
                    ib = sorted({b for b in T.e_bay if b.startswith("InterBay")})
                    bay = min(ib, key=lambda b: min(abs(T.e_xy[i][0][1] - y) for i in self.bay_edges[b]))
            elif bay.startswith("InterBay") or count.get(bay, 0) >= per_bay:
                bay = min(self.intrabays, key=lambda b: count.get(b, 0))
            count[bay] = count.get(bay, 0) + 1
            o = Oht(vid, e, min(s, T.e_len[e]), bay)
            z = self.edge_zone[e]
            if z >= 0 and self.holder.get(z) is None:
                o.held.add(z)
                self.holder[z] = vid
            self.v[vid] = o
        self.step_no = 0
        self.stats = {"zone_waits": 0, "hard_brakes": 0}

    # ---- 명령 -----------------------------------------------------------------
    def _drop_pending(self, o):
        """경로가 바뀌면 아직 들어가지 않은 구역 예약은 돌려준다 (안 그러면 구역이 영영 잠김)."""
        for z in o.pending:
            o.held.discard(z)
            if self.holder.get(z) == o.id:
                self.holder[z] = None
        o.pending.clear()

    def _replan(self, o, goal):
        """경로 변경: 제동 거리 안의 앞 구간은 이미 못 바꾸므로 그대로 두고(그 구간 구역 예약도 유지), 그 뒤부터 새로 잡는다.
        (제동 거리 안에서 분기를 바꾸거나 쥔 구역을 내놓으면 감속 한계를 넘는 급정거가 생긴다)"""
        T = self.T
        dec = T.dec * (self.hs.drive_factor if o.carry else 1.0)
        reach = o.v * o.v / (2 * dec) + o.v * self.dt + 1.0
        prefix, dist = [], T.e_len[o.e] - o.s
        if goal is not None and goal[0] == o.e and o.s <= goal[1] + 1e-6:
            new = []
        else:
            for e in o.path:
                if dist > reach:
                    break
                prefix.append(e)
                if goal is not None and e == goal[0]:
                    break
                dist += T.e_len[e]
            if goal is None:
                new = prefix
            elif prefix and prefix[-1] == goal[0]:
                new = prefix
            else:
                start = prefix[-1] if prefix else o.e
                s0 = T.e_len[start] if prefix else o.s
                new = prefix + self._path(o, start, s0, *goal)
        keep = set()
        for e in [o.e] + prefix:
            n = T.e_to[e]
            if T.node_ztype[n] == 1:
                keep.add(T.node_zone[n])
        for z in list(o.pending):
            if z not in keep:
                o.pending.discard(z)
                o.held.discard(z)
                if self.holder.get(z) == o.id:
                    self.holder[z] = None
        o.path = new

    def _entry_blocked(self, o, current, following):
        bay = self.T.e_bay[following]
        return not o.carry and bay in self.blocked_bays and self.T.e_bay[current] != bay

    def _path(self, o, e, s, target, offset):
        T = self.T
        if not self.blocked_bays or o.carry:
            return T.path(e, s, target, offset)
        # 차단 시작 전 안에 있던 빈 차는 베이 밖으로 빠져나갈 수 있다.
        avoid = self.blocked_bays - {T.e_bay[e]}
        if T.e_bay[target] in avoid:
            return []
        return T.path(e, s, target, offset, avoid_bays=avoid)

    def set_blocked_bays(self, bays):
        self.blocked_bays = frozenset(bays)
        for o in self.v.values():
            if o.carry:
                continue
            crosses = any(self._entry_blocked(o, e, ne) for e, ne in zip([o.e] + o.path, o.path))
            if crosses or (o.goal is None and self.T.e_bay[o.e] in self.blocked_bays):
                self._drop_pending(o)
                o.path = []
            if o.goal is not None and not o.path:
                self._replan(o, o.goal)

    def go(self, vid, edge, s, hot=False):
        o = self.v[vid]
        o.goal = (edge, s)
        o.hot = hot
        self._replan(o, o.goal)

    def clear(self, vid):
        o = self.v[vid]
        o.goal, o.hot = None, False
        self._replan(o, None)

    def arrived(self, vid) -> bool:
        o = self.v[vid]
        return o.goal is not None and o.mode == "DRIVE" and o.e == o.goal[0] and \
            abs(o.s - o.goal[1]) < 0.02 and o.v < 0.05

    def start_hoist(self, vid, now, drop=False):
        """drop=False: 적재(빈 그리퍼 하강 → FOUP 매달고 상승), drop=True: 하역(매달고 하강 → 빈 그리퍼 상승)."""
        o = self.v[vid]
        o.mode, o.hoist_t0, o.v = "HOIST", now, 0.0
        t, o.hoist = now, []
        for name, d in self.hs.phases(down_loaded=drop, up_loaded=not drop):
            t += d
            o.hoist.append((name, t))

    def hoist_done(self, vid, now) -> bool:
        o = self.v[vid]
        return o.mode == "HOIST" and now >= o.hoist[-1][1]

    def end_hoist(self, vid):
        o = self.v[vid]
        o.mode, o.hoist = "DRIVE", []

    def hoist_level(self, o, now) -> tuple[str, float]:
        """표시용: (단계, 내려간 비율 0~1)."""
        if o.mode != "HOIST":
            return "", 0.0
        t0 = o.hoist_t0
        for name, end in o.hoist:
            if now < end:
                dur = end - t0
                u = (now - t0) / dur if dur > 0 else 1.0
                lvl = {"E84": 0.0, "GRIP": 1.0}.get(name)
                if lvl is None:
                    lvl = u if name == "DOWN" else 1.0 - u
                if name == "E84" and o.hoist and end == o.hoist[-1][1]:
                    lvl = 0.0
                return name, lvl
            t0 = end
        return "E84", 0.0

    def breakdown(self, vid, until):
        o = self.v[vid]
        o.mode, o.stop_until, o.v = "DOWN", until, 0.0

    # ---- 진행 -----------------------------------------------------------------
    def traffic(self, now):
        """OCS가 아는 차량 상태로 엣지별 예상 지연(s): 서 있는 차 3 s, 느리게 가는 차 1 s, 호이스트 중이면 남은 시간."""
        extra = {}
        for o in self.v.values():
            if o.mode == "HOIST" and o.hoist:
                d = max(0.0, o.hoist[-1][1] - now)
            elif o.mode == "DOWN":
                d = max(0.0, o.stop_until - now)
            elif o.v < 0.5:
                d = 3.0
            elif o.v < 0.5 * self.T.e_vmax[o.e]:
                d = 1.0
            else:
                continue
            extra[o.e] = extra.get(o.e, 0.0) + d
        return extra

    def reroute(self):
        """목적지가 있는 차는 새 혼잡 정보로 경로를 다시 잡는다 (이미 쥔 구역은 유지, 예약만 반납)."""
        n = 0
        for o in self.v.values():
            if o.goal is None or o.mode != "DRIVE" or not o.path:
                continue
            new = self._path(o, o.e, o.s, *o.goal)
            if new != o.path:
                self._replan(o, o.goal)
                n += 1
        self.stats["reroutes"] = self.stats.get("reroutes", 0) + n

    def _roam(self, o: Oht):
        """빈 차: 홈 베이 루프 순환. 다른 곳에 있으면 홈 베이로."""
        T = self.T
        last = o.path[-1] if o.path else o.e
        n = T.e_to[last]
        bay = T.e_bay[last]
        if bay in self.blocked_bays:
            paths = [self._path(o, last, T.e_len[last], self.anchor[b], 0.0)
                     for b in self.circulation_bays if b not in self.blocked_bays]
            escape = min((path for path in paths if path), key=lambda path: sum(T.e_len[e] for e in path), default=())
            o.path.extend(escape)
            return
        home = bay if o.home in self.blocked_bays else o.home
        if bay == home:
            outs = [e for e in T.out[n] if not self._entry_blocked(o, last, e)] if self.blocked_bays else T.out[n]
            stay = [e for e in outs if T.e_bay[e] == home]
            if outs:
                o.path.append(self.rng.choice(stay) if stay else outs[0])
        else:
            a = self.anchor[home]
            o.path.extend(self._path(o, last, T.e_len[last], a, 0.0))

    def step(self, now):
        T, dt, L, g0 = self.T, self.dt, self.L, self.gap0
        dec0, acc0 = T.dec, T.acc
        kf = self.hs.drive_factor
        self.step_no += 1
        # 엣지별 차량 (앞 위치 순)
        on_edge: dict[int, list] = {}
        for o in self.v.values():
            on_edge.setdefault(o.e, []).append(o)
        for lst in on_edge.values():
            lst.sort(key=lambda x: x.s)
        self._on_edge = on_edge
        for o in self.v.values():
            if o.mode == "HOIST":
                continue
            if o.mode == "DOWN":
                if now >= o.stop_until:
                    o.mode = "DRIVE"
                else:
                    continue
            if o.goal is None and len(o.path) < 3:
                self._roam(o)
            elif o.goal is not None and not o.path and o.e == o.goal[0] and o.s > o.goal[1] + 0.02:
                self._drop_pending(o)
                o.path = self._path(o, o.e, o.s, *o.goal)   # 목표를 지나쳤으면 한 바퀴 돌아 다시
            v0 = o.v
            acc, dec = (acc0 * kf, dec0 * kf) if o.carry else (acc0, dec0)
            win = v0 * v0 / (2 * dec) + v0 * dt + acc * dt * dt + 2.0
            vlim = T.e_vmax[o.e]
            cap = math.inf
            why = None
            # 같은 엣지 앞차
            lst = on_edge[o.e]
            k = lst.index(o)
            ahead = k + 1 < len(lst)
            if ahead:
                ld = lst[k + 1]
                gap = ld.s - L - g0 - o.s
                vs = _sv(gap + ld.v * ld.v / (2 * dec), v0, dec, dt) if gap > 0 else 0.0
                if vs < vlim:
                    vlim, why = vs, "leader"
                cap = min(cap, max(0.0, gap))
                # 앞차가 같은 엣지에 있어도 다음 곡선 속도 제한과 ZCU 구역 요청은 미리 한다
                # (앞차만 보다가 앞차가 빠진 뒤 구역 바로 앞에서 요청하면 거절될 때 감속 한계를 넘는 급정거가 생긴다)
                vlim = min(vlim, self._passive(o, T.e_len[o.e] - o.s, o.e, 0, win, dec, acc, v0))
            goal = o.goal
            if goal and goal[0] == o.e and not o.path:
                d = goal[1] - o.s
                vs = math.sqrt(2 * dec * max(0.0, d))
                if vs <= vlim:
                    vlim, why = vs, "goal"
                cap = min(cap, max(0.0, d))
            elif not ahead:
                dist = T.e_len[o.e] - o.s
                cur = o.e
                if self.blocked_bays and not o.path:
                    cap = min(cap, max(0.0, dist))
                for idx, ne in enumerate(o.path):
                    if dist > win:
                        break
                    if self.blocked_bays and self._entry_blocked(o, cur, ne):
                        d = max(0.0, dist - 0.05)
                        vlim = min(vlim, _sv(d, v0, dec, dt))
                        cap = min(cap, d)
                        break
                    n = T.e_to[cur]
                    # 분기로 빠져나간 차량의 꼬리가 아직 이 엣지에 걸려 있으면 장애물
                    tail = False
                    for oe in T.out[n]:
                        if oe != ne and on_edge.get(oe):
                            f = on_edge[oe][0]
                            if f.s < L + g0:
                                gap = dist + f.s - L - g0
                                cap = min(cap, max(0.0, gap))
                                vs = _sv(gap, v0, dec, dt) if gap > 0 else 0.0
                                if vs < vlim:
                                    vlim, why = vs, "leader"
                                tail = True
                    if tail:
                        vlim = min(vlim, self._passive(o, dist, cur, idx, win, dec, acc, v0))
                        break
                    # ZCU 구역 진입
                    if T.node_ztype[n] == 1:
                        z = T.node_zone[n]
                        if (self.detour and z not in o.held and idx == 0
                                and T.e_bay[cur].startswith("InterBay") and not T.e_bay[ne].startswith("InterBay")
                                and len(T.out[n]) > 1 and not self._clear(z, o, o.path, idx)
                                and dist <= v0 * v0 / (2 * dec) + v0 * dt + 1.5):
                            # 들어갈 인트라베이 입구가 꽉 차 있으면 본선(인터베이)에 서서 뒤차를 막지 않고 한 바퀴 돌아온다
                            alts = [x for x in T.out[n] if x != ne and T.e_bay[x] == T.e_bay[cur]]
                            if alts:
                                self._drop_pending(o)
                                alt = alts[0]
                                o.path[:] = [alt] + (self._path(o, alt, 0.0, *o.goal) if o.goal is not None else [])
                                ne = alt
                                self.stats["detours"] = self.stats.get("detours", 0) + 1
                        if z not in o.held and not self._request(z, o, o.path, idx):
                            d = max(0.0, dist - 0.05)
                            vs = _sv(d, v0, dec, dt)
                            if vs < vlim:
                                vlim, why = vs, "zone"
                            cap = min(cap, d)
                            break
                    # 곡선 진입 감속 (이번 스텝에 가속까지 한다고 보고 이동 거리를 넉넉히 뺀다)
                    vm = T.e_vmax[ne]
                    vs = max(vm, _sv(dist + vm * vm / (2 * dec), v0, dec, dt))
                    if vs < vlim:
                        vlim, why = vs, why if why else None
                    # 정차 목표 (앞차 확인보다 먼저: 앞차가 목표 너머에 있어도 목표에서 선다)
                    at_goal = goal and idx == len(o.path) - 1 and ne == goal[0]
                    if at_goal:
                        d = dist + goal[1]
                        vs = math.sqrt(2 * dec * d)
                        if vs < vlim:
                            vlim, why = vs, "goal"
                        cap = min(cap, d)
                    # 다음 엣지 앞차 (가장 뒤에 있는 차)
                    if on_edge.get(ne):
                        f = on_edge[ne][0]
                        if f is not o:
                            gap = dist + f.s - L - g0
                            vs = _sv(gap + f.v * f.v / (2 * dec), v0, dec, dt) if gap > 0 else 0.0
                            if vs < vlim:
                                vlim, why = vs, "leader"
                            cap = min(cap, max(0.0, gap))
                            if not at_goal:
                                vlim = min(vlim, self._passive(o, dist + T.e_len[ne], ne, idx + 1, win, dec, acc, v0))
                            break
                    if at_goal:
                        break
                    dist += T.e_len[ne]
                    cur = ne
            v1 = min(v0 + acc * dt, vlim)
            if v1 < v0 - dec * dt * 1.5:
                self.stats["hard_brakes"] += 1
                self.stats["hb_" + str(why)] = self.stats.get("hb_" + str(why), 0) + 1
            v1 = max(0.0, v1)
            ds = min((v0 + v1) / 2 * dt, cap)
            if ds >= cap - 1e-9 and cap < math.inf and why == "goal":
                v1 = 0.0
            if ds <= 1e-4:
                ds, v1 = 0.0, 0.0
            o.v = v1
            if v1 < 0.05 and why in ("leader", "zone"):
                o.wait += dt
                if why == "zone":
                    o.zone_wait_t += dt
                else:
                    o.blocked_t += dt
            else:
                o.wait = 0.0
            o.why = why if v1 < 0.05 else None
            if ds > 0 or self._at_edge_start_goal(o):
                self._advance(o, ds)
        self._prune()

    def _passive(self, o: Oht, dist, cur, i0, win, dec, acc, v0):
        """앞차 때문에 구역 요청을 아직 못 하는 구간: 앞차가 빠진 뒤 요청이 거절돼도 설 수 있게
        다음 ZCU 정지점에 설 수 있는 속도, 곡선 제한 속도로만 미리 맞춘다 (요청은 하지 않는다 — 미리 쥐면 교착)."""
        T, dt = self.T, self.dt
        vlim = math.inf
        path = o.path
        for j in range(i0, len(path)):
            if dist > win:
                break
            ne = path[j]
            n = T.e_to[cur]
            if self.blocked_bays and self._entry_blocked(o, cur, ne):
                return min(vlim, _sv(dist - 0.05, v0, dec, dt))
            if T.node_ztype[n] == 1 and T.node_zone[n] not in o.held:
                vs = _sv(dist - 0.05, v0, dec, dt)
                return min(vlim, vs)
            vm = T.e_vmax[ne]
            vs = max(vm, _sv(dist + vm * vm / (2 * dec), v0, dec, dt))
            vlim = min(vlim, vs)
            dist += T.e_len[ne]
            cur = ne
        return vlim

    def _at_edge_start_goal(self, o):
        if not o.path or o.goal != (o.path[0], 0.0) or abs(o.s - self.T.e_len[o.e]) > 1e-9:
            return False
        n = self.T.e_to[o.e]
        return (self.T.node_ztype[n] != 1 or self.T.node_zone[n] in o.held) and not self._entry_blocked(o, o.e, o.path[0])

    def _advance(self, o: Oht, ds):
        T = self.T
        o.s += ds
        o.odo += ds
        while o.path and (o.s > T.e_len[o.e] + 1e-9 or self._at_edge_start_goal(o)):
            if self.blocked_bays and self._entry_blocked(o, o.e, o.path[0]):
                o.odo -= o.s - T.e_len[o.e]
                o.s, o.v = T.e_len[o.e], 0.0
                break
            o.s = max(0.0, o.s - T.e_len[o.e])
            n = T.e_to[o.e]
            if T.node_ztype[n] == 2 and T.node_zone[n] in o.held:
                o.release.append((T.node_zone[n], o.odo - o.s + self.L))
            if T.node_ztype[n] == 1:
                z = T.node_zone[n]
                o.pending.discard(z)
                if z not in o.held:                # 요청 없이 들어간 경우(시작 위치) 강제 점유
                    o.held.add(z)
                    self.holder[z] = o.id
            old_e = o.e
            o.e = o.path.pop(0)
            # 같은 스텝 안에서 뒤에 계산되는 차가 이 차를 정확히 보도록 엣지별 차량 목록을 즉시 갱신
            on = getattr(self, "_on_edge", None)
            if on is not None:
                lst = on.get(old_e)
                if lst and o in lst:
                    lst.remove(o)
                nl = on.setdefault(o.e, [])
                k = 0
                while k < len(nl) and nl[k].s < o.s:
                    k += 1
                nl.insert(k, o)
        if o.s > T.e_len[o.e]:
            o.s = T.e_len[o.e]
        if o.release:
            keep = []
            for z, at in o.release:
                if o.odo >= at:
                    o.held.discard(z)
                    if self.holder.get(z) == o.id:
                        self.holder[z] = None
                else:
                    keep.append((z, at))
            o.release = keep

    def _clear(self, z, o: Oht, path, idx) -> bool:
        """구역을 멈추지 않고 빠져나갈 자리가 있나: 구역 안 엣지와 출구 뒤 차 한 대 길이가 비어야 한다.
        (자리 없이 들어가 구역을 쥔 채 서면 다른 방향 차량이 전부 막혀 교착이 생긴다)"""
        T, on = self.T, self._on_edge
        need = None
        for e in path[idx:]:
            lst = on.get(e)
            if need is None:
                if lst and any(x is not o for x in lst):
                    return False
                m = T.e_to[e]
                if T.node_zone[m] == z and T.node_ztype[m] == 2:
                    need = self.L + self.gap0 + 0.3
            else:
                if lst:
                    rear = min(x.s for x in lst if x is not o) - self.L if any(x is not o for x in lst) else None
                    if rear is not None and rear < need:
                        return False
                need -= T.e_len[e]
                if need <= 0:
                    return True
        return True

    def _request(self, z, o: Oht, path=None, idx=0) -> bool:
        if self.holder.get(z) == o.id:
            o.held.add(z)
            return True
        q = self.queue.setdefault(z, [])
        for ent in q:
            if ent[0] is o:
                ent[1], ent[2], ent[3] = self.step_no, path, idx
                break
        else:
            q.append([o, self.step_no, path, idx])
        if self.holder.get(z) is None:
            # 이번·지난 스텝에 요청을 갱신한 차 중, 지금 빠져나갈 자리가 있는 차 가운데 가장 먼저 요청한 차가 잡는다
            live = [ent for ent in q if ent[1] >= self.step_no - 1]
            first = None
            for ent in live:
                if ent[2] is None or not self.exit_check or self._clear(z, ent[0], ent[2], ent[3]):
                    first = ent
                    break
                if not self.skip_blocked:
                    break
            if first is not None and first[0] is o:
                self.holder[z] = o.id
                o.held.add(z)
                o.pending.add(z)
                q.remove(first)
                return True
        self.stats["zone_waits"] += 1
        return False

    def _prune(self):
        for z, q in self.queue.items():
            if q:
                q[:] = [ent for ent in q if ent[1] >= self.step_no - 1]
