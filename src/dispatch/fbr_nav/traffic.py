"""AMR 여러 대(기본 2대) 교통 조정: 서로 계획 경로를 공유 → 시간까지 맞춰 충돌을 미리 찾고 → 우선순위로 정리.

한 대씩 따로 '장애물로 보고 피하기'만 하면 두 대가 같은 쪽으로 동시에 비켜서 춤추거나,
좁은 곳에서 마주 보고 둘 다 멈추는(교착) 일이 생긴다. 그래서 관제(또는 같은 실행기)에서 한 번 더 본다.

1) 예측: 각 AMR의 남은 계획 경로 + 지금 속도 → 0~8초 뒤 자세 (0.15 s 간격, 지역 회피와 같은 시간축)
2) 충돌 예측: 두 AMR 외곽(원 6개씩)이 같은 시각에 안전거리 안으로 들어오면 '충돌 예정'
3) 우선순위: 핫 랏 > FOUP 싣고 있음 > 먼저 그 구간에 들어선 쪽(목표까지 남은 거리 짧은 쪽) > 이름
   - 우선 AMR: 그대로 간다 (그래도 지역 회피에서 상대를 움직이는 물체로 계속 본다)
   - 양보 AMR: (a) 우선 AMR이 지나갈 띠를 비싸게 해서 전역 경로를 다시 짠다 → 넓은 곳이면 옆으로 비켜 지나감
               (b) 다시 짜도 시간상 겹치면 그 띠 앞에서 멈춰 기다림 (YIELD)
4) 교착: 둘 다 2.5초 넘게 거의 정지 + 서로 길을 막음 → 양보 AMR을 옆 빈자리로 잠깐 비키게 함 (RETREAT)
한 번 정한 양보 관계는 충돌 예정이 풀릴 때까지 유지한다 (우선순위가 왔다 갔다 하며 떨지 않게).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

import os as _os
EGRESS = _os.environ.get("FAB_NAV_EGRESS", "0") == "1"


@dataclass
class Shared:
    """AMR 한 대가 공유하는 정보 (ROS 로는 /fabflow/amr_status 의 nav 필드)."""
    name: str
    pose: tuple
    v: float = 0.0
    plan: list = field(default_factory=list)     # 남은 경로 [(x,y), ...]
    hot: bool = False
    loaded: bool = False
    remaining: float = 0.0
    state: str = "IDLE"
    stopped_since: float | None = None
    leaving: bool = False        # 정차칸에서 막 떠나는 중(출발 후 3 m 안) — '나가는 차 먼저' 규칙
    lane: tuple | None = None    # semi_fab 12-16: 접근점에 도착한 뒤 팀 실행기가 도킹 · 도킹 풀기로 오가는 줄의 반대쪽 끝(접근 자세). 아래 _lanes 참고
    holo: bool = False           # 메카넘 병진 주행 중: 몸 방향은 그대로 두고 경로를 따라 옆 · 대각으로 감 (v = 속도 벡터 크기)


def v_pred(robot) -> float:
    from .split_speed import v_pred as _vp
    return _vp(robot)


def predict(s: Shared, n: int, dt: float, v_nom: float, acc: float, w_max: float = 0.7) -> np.ndarray:
    """계획 경로를 따라 가는 예측 자세 (n, 3). s.holo(병진)면 속도는 속도 벡터 크기, 몸 방향은 그대로.
    방향은 경로 방향으로 '바로' 바뀌지 않고 최대 회전 속도로 따라간다 → 긴 차체가 돌면서 뒤쪽이 쓸고 가는
    자리까지 예측에 들어간다 (방향을 순간이동시키던 예측 때문에 두 대가 0.3 m 안으로 붙던 문제)."""
    x, y, th = s.pose
    out = np.empty((n, 3))
    if not s.plan or len(s.plan) < 2 or s.state in ("IDLE", "ARRIVED", "YIELD", "WORK"):
        out[:] = (x, y, th)
        return out
    pts = np.array([(x, y)] + [tuple(p) for p in s.plan[1:]])
    seg = np.diff(pts, axis=0)
    L = np.hypot(seg[:, 0], seg[:, 1])
    cum = np.concatenate([[0], np.cumsum(L)])
    v = max(s.v, 0.0)
    dist = 0.0
    for k in range(n):
        v = min(v_nom, v + acc * dt)
        dist += v * dt
        if dist >= cum[-1]:
            px, py = pts[-1]
            h = math.atan2(seg[-1, 1], seg[-1, 0]) if len(seg) else th
        else:
            i = int(np.searchsorted(cum, dist, side="right") - 1)
            u = (dist - cum[i]) / max(L[i], 1e-9)
            px, py = pts[i] + u * seg[i]
            h = math.atan2(seg[i, 1], seg[i, 0])
        if k == 0 and abs(((h - th + math.pi) % (2 * math.pi)) - math.pi) > math.pi / 2 and s.v < 0:
            h = th
        prev = th if k == 0 else out[k - 1, 2]
        if getattr(s, "holo", False):
            # 병진: 몸은 경로 방향으로 돌지 않고 지금 방향 그대로 미끄러져 감 (몸 방향 기준 예측은 돌아가는 차체 뒤끝을
            # 엉뚱한 쪽으로 쓸어 '부딪힐 것'으로 보고 양보 · 교착을 늘렸다, dual 비교 2026-12-15)
            out[k] = (px, py, prev)
            continue
        dh = (h - prev + math.pi) % (2 * math.pi) - math.pi
        h = prev + max(-w_max * dt, min(w_max * dt, dh))
        out[k] = (px, py, h)
    return out


class TrafficManager:
    def __init__(self, robot, dt=0.15, horizon=8.0, safe=0.25, deadlock_s=2.5):
        self.robot = robot
        self.cx, self.cr = robot.circles
        self.dt, self.n = dt, int(round(horizon / dt))
        self.safe = safe
        self.deadlock_s = deadlock_s
        self.shared: dict[str, Shared] = {}
        self.pred: dict[str, np.ndarray] = {}
        self.yield_to: dict[str, str] = {}          # 양보 AMR → 우선 AMR
        self.conflict_at: dict[str, tuple] = {}     # 양보 AMR → (t, x, y)
        self.retreat: dict[str, tuple] = {}
        self.events: list[tuple] = []
        self.last_conflict: dict[str, float] = {}   # 양보 AMR → 마지막으로 충돌 예정이 보인 시각
        self.retreat_fail: dict[str, float] = {}     # 비켜 서기에 실패한 시각 → 다음엔 상대가 비킴
        self.t_now = 0.0
        self.prog: dict[str, tuple] = {}            # 이름 → (마지막으로 0.3 m 넘게 움직인 시각, x, y)
        self.MUTUAL_S = 20.0
        self.clear_hold = 1.0                       # 이만큼 계속 안 보여야 양보 해제 (0.1 s 마다 켜졌다 꺼지며 기어가던 문제)
        # 3대 이상: 한 대가 여러 대에 동시에 양보할 수 있다 (yield_to 는 그중 가장 급한 상대 하나)
        self.yields: dict[str, dict[str, tuple]] = {}
        self.goal_t: dict[str, float] = {}          # 지금 목적지를 받은 시각 → '먼저 출발한 차 먼저' (순서가 안 뒤집힘)
        self._goal_xy: dict[str, tuple] = {}

    def update_robot(self, s: Shared, t: float):
        old = self.shared.get(s.name)
        if abs(s.v) < 0.03 and s.state not in ("IDLE", "ARRIVED", "WORK"):
            s.stopped_since = old.stopped_since if old and old.stopped_since is not None else t
        else:
            s.stopped_since = None
        p = self.prog.get(s.name)
        if p is None or s.state in ("IDLE", "ARRIVED", "WORK") or math.dist(s.pose[:2], p[1:]) > 0.3:
            self.prog[s.name] = (t, s.pose[0], s.pose[1])
        end = tuple(s.plan[-1][:2]) if s.plan else None
        g = self._goal_xy.get(s.name)
        if end is not None and (g is None or math.dist(g, end) > 0.5):
            self._goal_xy[s.name] = end
            self.goal_t[s.name] = t
        self.shared[s.name] = s

    def _circles(self, P):
        c, s = np.cos(P[:, 2:3]), np.sin(P[:, 2:3])
        return np.stack([P[:, 0:1] + c * self.cx, P[:, 1:2] + s * self.cx], -1)   # (n,6,2)

    def _first_conflict(self, a: np.ndarray, b: np.ndarray):
        ca, cb = self._circles(a), self._circles(b)
        d = np.linalg.norm(ca[:, :, None, :] - cb[:, None, :, :], axis=-1).min(axis=(1, 2)) - 2 * self.cr
        bad = np.nonzero(d < self.safe)[0]
        if len(bad) == 0:
            return None
        k = bad[0]
        return k * self.dt, (a[k, 0] + b[k, 0]) / 2, (a[k, 1] + b[k, 1]) / 2

    @staticmethod
    def _blocks(a: Shared, b: Shared) -> bool:
        """a 가 b 의 목적지(경로 끝: 접근점·정차칸) 바로 앞에 서 있음 → b 는 a 가 비키기 전엔 못 들어간다."""
        if not b.plan:
            return False
        return math.dist(a.pose[:2], b.plan[-1][:2]) < 1.8

    @staticmethod
    def _in_way(a: Shared, b: Shared, reach: float = 8.0, near: float = 1.2) -> bool:
        """a 의 지금 몸이 b 가 곧 지나갈 길(앞 reach m) 위에 있음 → a 가 먼저 빠져야 b 가 지나감.
        (2026-12-16 ctl_four1 ~ 3: 충전소에 나란히 선 amr_04 가 뒤에서 오는 amr_03 에게 양보하느라 그 자리에 서 있고,
        amr_03 은 amr_04 몸에 막혀 둘 다 0.3 m 틈으로 붙은 채 끝까지 못 움직임. 목적지를 먼저 받은 순서만으로 정해서 생긴 일)"""
        if not b.plan or len(b.plan) < 2:
            return False
        pts = [tuple(b.pose[:2])] + [tuple(q[:2]) for q in b.plan[1:]]
        px, py = a.pose[0], a.pose[1]
        run = 0.0
        for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
            dx, dy = x1 - x0, y1 - y0
            L = math.hypot(dx, dy)
            if L < 1e-6:
                continue
            u = max(0.0, min(1.0, ((px - x0) * dx + (py - y0) * dy) / (L * L)))
            if run + u * L <= reach and math.hypot(px - (x0 + u * dx), py - (y0 + u * dy)) < near:
                return True
            run += L
            if run > reach:
                break
        return False

    def _order(self, sa: Shared, sb: Shared):
        """(양보할 쪽, 먼저 갈 쪽). 상대 목적지를 막고 서 있는 차가 먼저 (비켜야 상대가 들어감)."""
        ab, ba = self._blocks(sa, sb), self._blocks(sb, sa)
        if ab != ba:
            return (sb.name, sa.name) if ab else (sa.name, sb.name)
        if _os.environ.get("FAB_NAV_INWAY", "1") != "0":      # 상대 길 위에 서 있는 차가 먼저 (한쪽만 해당할 때)
            ab, ba = self._in_way(sa, sb), self._in_way(sb, sa)
            if ab != ba:
                return (sb.name, sa.name) if ab else (sa.name, sb.name)
        return (sa.name, sb.name) if self._rank(sa) < self._rank(sb) else (sb.name, sa.name)

    def _rank(self, s: Shared):
        # 나가는 차 먼저 (엘리베이터 규칙): 정차칸 앞 좁은 자리에서 떠나는 차가 비켜야 들어올 수 있다.
        # 들어오는 차가 우선이면 떠나는 차가 정차칸 앞(들어오는 차의 접근 자리)에 갇혀 둘 다 못 움직인다.
        # 마지막 항목은 '목적지를 먼저 받은 차 먼저'(남은 거리처럼 움직이면서 바뀌지 않음) → 3대 이상에서도
        # 순위가 한 줄로 서서 a→b→c→a 처럼 서로 양보하는 고리(교착)가 생기지 않는다
        return (s.hot, s.leaving, s.loaded, -self.goal_t.get(s.name, 0.0), s.name)

    def step(self, t: float):
        self.t_now = t
        names = sorted(self.shared)
        for n in names:
            s = self.shared[n]
            self.pred[n] = predict(s, self.n, self.dt, v_pred(self.robot), self.robot.acc, self.robot.w_max)   # 직진 1.5 가능하면 1.5 로 예측
        active = set()
        for i, a in enumerate(names):
            for b in names[i + 1:]:
                c = self._first_conflict(self.pred[a], self.pred[b])
                if c is None:
                    continue
                # 서 있는 차(일하는 중·도착)는 그냥 정적 장애물이다. 양보(대기)로 다루면 상대가 떠날 때까지
                # 영원히 기다린다 → 양보 관계를 만들지 않고, 움직이는 쪽이 전역 비용(others_now)·지역 회피로 돌아간다.
                if any(self.shared[n].state in ("WORK", "ARRIVED", "IDLE") for n in (a, b)):
                    continue
                if b in self.yields.get(a, {}) or (self.retreat.get(a, (0, None))[1] == b):
                    pair = (a, b)
                elif a in self.yields.get(b, {}) or (self.retreat.get(b, (0, None))[1] == a):
                    pair = (b, a)
                else:
                    sa, sb = self.shared[a], self.shared[b]
                    pair = self._order(sa, sb)
                    if self._reaches(pair[1], pair[0]):          # 고리가 생기면 반대로 (상대가 이미 나에게 양보 중)
                        pair = (pair[1], pair[0])
                    self.events.append((round(t, 2), "conflict", pair[0], "yields to", pair[1], round(c[0], 2)))
                lo, hi = pair
                self.yields.setdefault(lo, {})[hi] = (t,) + tuple(c)
                active.add((lo, hi))
                self.last_conflict[lo] = t
        # 서로 붙어서 둘 다 20 s 넘게 진전 없음(양보 관계 없이 지역 회피끼리 막힘) → 순위 낮은 쪽이 비켜 선다
        for i, a in enumerate(names):
            for b in names[i + 1:]:
                sa, sb = self.shared[a], self.shared[b]
                if any(x.state in ("IDLE", "ARRIVED", "WORK") for x in (sa, sb)) or a in self.retreat or b in self.retreat:
                    continue
                if t - self.retreat_fail.get(a, -1e9) < 20.0 or t - self.retreat_fail.get(b, -1e9) < 20.0:
                    continue
                if t - self.prog[a][0] < self.MUTUAL_S or t - self.prog[b][0] < self.MUTUAL_S:
                    continue
                ca = self._circles(np.array([sa.pose]))[0]
                cb = self._circles(np.array([sb.pose]))[0]
                if np.linalg.norm(ca[:, None] - cb[None], axis=-1).min() - 2 * self.cr > 2.0:
                    continue
                lo, hi = self._order(sa, sb)
                if t - self.retreat_fail.get(lo, -1e9) < 90.0 and t - self.retreat_fail.get(hi, -1e9) >= 90.0:
                    lo, hi = hi, lo
                self.yield_to.pop(hi, None)
                self.yields.get(hi, {}).pop(lo, None)
                self.yield_to[lo] = hi
                self.yields.setdefault(lo, {})[hi] = (t, 0.0, sa.pose[0], sa.pose[1])
                self.last_conflict[lo] = t
                self.retreat[lo] = (t, hi)
                self.prog[lo] = self.prog[hi] = (t, 0.0, 0.0)
                self.events.append((round(t, 2), "mutual-stall", lo, "retreats for", hi))
        for lo in list(self.yields):
            for hi in list(self.yields[lo]):
                if (lo, hi) in active or (lo in self.retreat and self.retreat[lo][1] == hi):
                    continue
                if t - self.yields[lo][hi][0] >= self.clear_hold:
                    self.yields[lo].pop(hi)
            if not self.yields[lo]:
                self.yields.pop(lo)
        # 대표 상대 = 충돌 예정이 가장 이른 상대 (전역 재계획 띠·대기 판단 기준)
        for n in list(self.yield_to):
            if n in self.retreat:                     # 비켜 서는 중에는 양보 관계 유지
                continue
            if n not in self.yields:
                self.events.append((round(t, 2), "clear", n))
                self.yield_to.pop(n)
                self.conflict_at.pop(n, None)
        for lo, d in self.yields.items():
            if lo in self.retreat:
                continue
            hi = min(d, key=lambda h: d[h][1])
            self.yield_to[lo] = hi
            self.conflict_at[lo] = d[hi][1:]
        # 교착: 둘 다 정지 + 서로 양보 관계
        for lo, hi in list(self.yield_to.items()):
            a, b = self.shared[lo], self.shared[hi]
            if (a.stopped_since is not None and b.stopped_since is not None
                    and t - a.stopped_since > self.deadlock_s and t - b.stopped_since > self.deadlock_s
                    and lo not in self.retreat and hi not in self.retreat):
                if t - self.retreat_fail.get(lo, -1e9) < 90.0:
                    if t - self.retreat_fail.get(hi, -1e9) < 90.0:
                        continue                     # 둘 다 막 실패함 → 서로 정체 감지(20 s)에 맡김
                    self.yield_to.pop(lo, None)      # 방금 못 비킨 쪽 대신 상대가 비킨다
                    self.yields.get(lo, {}).pop(hi, None)
                    self.yield_to[hi] = lo
                    self.yields.setdefault(hi, {})[lo] = (t, 0.0, a.pose[0], a.pose[1])
                    lo, hi = hi, lo
                self.retreat[lo] = (t, hi)
                self.events.append((round(t, 2), "deadlock", lo, "retreats for", hi))

    def _reaches(self, a: str, b: str) -> bool:
        """a 가 (여러 단계를 거쳐) b 에게 양보 중인가."""
        seen, todo = set(), [a]
        while todo:
            x = todo.pop()
            if x == b:
                return True
            if x in seen:
                continue
            seen.add(x)
            todo.extend(self.yields.get(x, {}).keys())
        return False

    # ---- 양보 AMR이 쓸 정보 --------------------------------------------------
    def corridor_of(self, name: str) -> np.ndarray | None:
        """name 이 양보해야 하는 상대의 예측 궤적 점들 (전역 계획 추가 비용용)."""
        hi = self.yield_to.get(name)
        if hi is None:
            return None
        P = self.pred[hi]
        # 상대 몸 전체가 쓸고 갈 자리: 원 중심까지 포함
        return self._circles(P).reshape(-1, 2)

    def others_pred(self, name: str) -> list[np.ndarray]:
        """지역 회피가 볼 다른 AMR 궤적. 나에게 양보 중인 AMR은 '지금 자리'만 (그쪽이 비키니까 내 길을 막지 않게)."""
        out = []
        for n, p in self.pred.items():
            if n == name:
                continue
            still = np.repeat(np.array([self.shared[n].pose], float), len(p), axis=0)   # 지금 자세 그대로 (예측 첫 칸은 이미 돌아가 있음)
            if self.yield_to.get(n) == name or name in self.yields.get(n, {}):
                out.append(still if self.shared[n].v < 0.05 else p)
            else:
                out.append(p)
                # 서 있는 차는 '곧 출발한다'는 예측만 믿으면 안 된다: 실제로는 계속 서 있을 수 있음(막힘·대기)
                # → 지금 자리에 그대로 있는 경우도 같이 본다 (예측만 보고 0.17 m 옆을 스쳐 지나가던 문제)
                if abs(self.shared[n].v) < 0.1:
                    out.append(still)
        if out:
            out += [np.repeat(np.array([g], float), len(out[0]), axis=0) for g in self._lanes(name)]
        return out

    def _lanes(self, name: str) -> list[tuple]:
        """도킹해 있는 차가 드나드는 줄(도킹 자리 ↔ 접근점)을 '서 있는 차'처럼 비워 두게 하는 가짜 자세 (FAB_NAV_EGRESS=1).

        주행 쪽은 접근점까지만 몰고(ARRIVED) 그 뒤 도킹 · 도킹 풀기는 팀 실행기가 0.04 m/s 로 한다. 주행 쪽은 그 차를 '서 있다'고만 알아
        도킹을 풀고 나오는 차 코앞 0.22 m 를 다른 차가 가로질렀다 (spread_fix2_r16p, amr_01 s1 · amr_02, 기준 0.3 m)."""
        if not EGRESS:
            return []
        out = []
        for n, s in self.shared.items():
            if n == name or s.lane is None or s.state != "ARRIVED":
                continue
            d = math.dist(s.pose[:2], s.lane[:2])
            if 0.10 < d < 2.0:                                   # 줄 위 어딘가(도킹 중 · 도킹됨 · 풀고 나오는 중)
                out.append(tuple(s.lane))
                if d > 0.9:
                    out.append(((s.pose[0] + s.lane[0]) / 2, (s.pose[1] + s.lane[1]) / 2, s.lane[2]))
        return out

    def others_now(self, name: str) -> list[tuple]:
        """서 있는(일하는·양보 중·도착한) 다른 AMR 자리. 움직이는 AMR은 충돌 예측·양보로 다룬다."""
        return [s.pose for n, s in self.shared.items()
                if n != name and (abs(s.v) < 0.05 or s.state in ("WORK", "YIELD", "IDLE", "ARRIVED"))] + self._lanes(name)

    def others_now_all(self, name: str) -> list[tuple]:
        """다른 AMR 전부의 지금 자세 (보호 필드용)."""
        return [s.pose for n, s in self.shared.items() if n != name] + self._lanes(name)

    def must_hold(self, name: str, my_pred: np.ndarray) -> bool:
        """다시 짠 경로로도 시간상 겹치면 그 자리에서 기다려야 함."""
        his = set(self.yields.get(name, {})) | ({self.yield_to[name]} if name in self.yield_to else set())
        return any(self._first_conflict(my_pred, self.pred[h]) is not None for h in his if h in self.pred)

    def retreat_done(self, name: str, failed: bool = False):
        if failed:
            self.retreat_fail[name] = self.t_now
        self.retreat.pop(name, None)
        self.yield_to.pop(name, None)
        self.yields.pop(name, None)
        self.last_conflict[name] = -1e9
