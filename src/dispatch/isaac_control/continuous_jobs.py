"""연속 운반 작업 배정 (시뮬·Isaac 클라이언트 공용, ROS 없음).

규칙
  - 빈 AMR → 스토커(Stop12)에서 POD 4칸을 최대한 채움(FOUP 5 kg × 최대 4 = 20 kg).
    실은 FOUP 를 장비 2~3곳에 나눠 내려놓도록 배달 목록을 만든다.
  - 장비에서: 배달분을 내리고, 빈 칸이 있으면 끝난 FOUP 0~1 개를 회수.
  - 배달이 끝나면 스토커로 돌아가 회수분을 내리고 다시 싣는다.
  - 스토커를 다른 AMR 이 쓰고 있으면, 빈 AMR 은 장비에서 끝난 FOUP 1~2 개를 회수하러 간다.
  - 정차칸 예약: 다른 AMR 이 가고 있거나 서 있는 칸, 그리고 그 칸과 몸이 0.5 m 안으로 붙는 이웃 칸
    (E·N 선반 정차칸은 2.1 m 간격이라 둘 다 서면 0.3 m 간격을 못 지킴)은 고르지 않는다.
  - 작업 시간(싣기·내리기): 6 s + FOUP 하나당 5 s.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

FOUP_KG = 5.0
SLOTS = 4
STOCKER = "Stop12"
TOOLS = [f"Stop{i:02d}" for i in range(12)]
PARKS = ["home", "charger"]          # 서로 길을 막을 때 비켜 서는 자리


@dataclass
class Agent:
    name: str
    at: str | None = None              # 지금 서 있는 정차칸 (주행 중이면 None)
    target: str | None = None
    kind: str = ""                     # LOAD / DROP / PICKUP / RETURN
    deliver: list = field(default_factory=list)   # [(정차칸, 개수)]
    carrying: int = 0                  # 실은 FOUP 수 (배달분 + 회수분)
    returns: int = 0                   # 실은 것 중 회수분

    @property
    def payload_kg(self):
        return self.carrying * FOUP_KG


def stop_conflicts(poses: dict, gap_fn, min_gap=0.5):
    """정차칸끼리 두 AMR 이 동시에 서면 간격이 min_gap 아래인 쌍."""
    out = {s: set() for s in poses}
    names = list(poses)
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            pa = dict(zip(("x", "y", "yaw"), poses[a]))
            pb = dict(zip(("x", "y", "yaw"), poses[b]))
            if gap_fn(pa, pb) < min_gap:
                out[a].add(b)
                out[b].add(a)
    return out


class Dispatcher:
    def __init__(self, names, stop_poses: dict, gap_fn, seed=0, start_at: dict | None = None):
        self.rng = np.random.default_rng(seed + 7919)
        self.agents = {n: Agent(n, (start_at or {}).get(n)) for n in names}
        self.conf = stop_conflicts({s: stop_poses[s] for s in TOOLS + [STOCKER]}, gap_fn)
        self.stop_poses = stop_poses

    # 예약 ---------------------------------------------------------------------
    def _busy(self, me):
        busy = set()
        for n, a in self.agents.items():
            if n == me:
                continue
            for s in (a.at, a.target):
                if s:
                    busy.add(s)
                    busy |= self.conf.get(s, set())
        return busy

    def _closest(self, me, stops, pose):
        if pose is None:
            return stops[int(self.rng.integers(len(stops)))]
        # 가까운 순으로 하되 조금 섞는다 (항상 같은 순서면 실험이 단조로움)
        d = [math.dist(pose[:2], self.stop_poses[s][:2]) + float(self.rng.uniform(0, 3.0)) for s in stops]
        return stops[int(np.argmin(d))]

    def _wants(self, a):
        """이 AMR 이 다음에 가고 싶은 정차칸들."""
        if a.deliver:
            return {s for s, _ in a.deliver}
        if a.carrying > 0 or a.at != STOCKER:
            return {STOCKER} if a.carrying >= SLOTS else {STOCKER} | set(TOOLS)
        return set()

    def next_task(self, name, pose=None):
        """다음 이동 (정차칸, 종류) 또는 None (지금 갈 곳 없음 → 잠시 뒤 다시).
        서로 상대가 서 있는 칸을 기다리는 교착이면, 남이 원하는 칸에 서 있는 쪽이 대기 자리로 비킨다."""
        r = self._next(name, pose)
        if r is not None:
            return r
        a = self.agents[name]
        if a.at in PARKS or a.at is None:
            return None
        others_want = set()
        for n, b in self.agents.items():
            if n != name:
                others_want |= self._wants(b)
        if a.at in others_want or (self.conf.get(a.at, set()) & others_want):
            busy = self._busy(name)
            for p in PARKS:
                if p in self.stop_poses and p not in busy:
                    a.target, a.kind, a.at = p, "PARK", None
                    return p, "PARK"
        return None

    def _next(self, name, pose=None):
        a = self.agents[name]
        busy = self._busy(name)
        if a.deliver:
            free = [s for s, _ in a.deliver if s not in busy and s != a.at]
            if not free:
                return None
            s = self._closest(name, free, pose)
            kind = "DROP"
        elif a.carrying > 0 or a.at != STOCKER:
            if STOCKER not in busy and a.at != STOCKER:
                s, kind = STOCKER, ("RETURN" if a.carrying else "LOAD")
            elif a.carrying < SLOTS:
                free = [t for t in TOOLS if t not in busy and t != a.at]
                if not free:
                    return None
                s, kind = self._closest(name, free, pose), "PICKUP"
            else:
                return None
        else:                           # 스토커에 빈 채로 서 있음 (시작) → 싣기부터
            return (STOCKER, "LOAD_HERE")
        a.target, a.kind = s, kind
        a.at = None
        return s, kind

    def abort(self, name):
        a = self.agents[name]
        a.target, a.at = None, None

    def arrive(self, name):
        """도착 처리 → 작업 시간(s)과 설명."""
        a = self.agents[name]
        s = a.target or a.at
        a.at, a.target = s, None
        handled, note = 0, ""
        if s in PARKS:
            return 1.0, "대기 자리"
        if s == STOCKER:
            handled += a.carrying            # 회수분(과 남은 배달분) 내림
            a.carrying, a.returns, a.deliver = 0, 0, []
            n = SLOTS                        # 최대한 많이 싣기
            k = int(self.rng.integers(2, 4))
            tools = list(self.rng.choice(TOOLS, size=k, replace=False))
            cuts = sorted(self.rng.choice(np.arange(1, n), size=k - 1, replace=False).tolist())
            parts = [b - a_ for a_, b in zip([0] + cuts, cuts + [n])]
            a.deliver = [(str(t), int(c)) for t, c in zip(tools, parts)]
            a.carrying = n
            handled += n
            note = f"적재 {n}개 ({n * FOUP_KG:.0f} kg) → " + ", ".join(f"{t}×{c}" for t, c in a.deliver)
        else:
            drop = sum(c for t, c in a.deliver if t == s)
            a.deliver = [(t, c) for t, c in a.deliver if t != s]
            a.carrying -= drop
            room = SLOTS - a.carrying
            pick = int(self.rng.integers(1, 3)) if a.kind == "PICKUP" else int(self.rng.integers(0, 2))
            pick = min(pick, room)
            a.carrying += pick
            a.returns += pick
            handled = drop + pick
            note = f"내림 {drop} 회수 {pick} → 적재 {a.carrying}개"
        return 6.0 + 5.0 * handled, note
