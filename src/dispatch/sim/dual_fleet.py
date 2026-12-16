"""최종 dual 맵(28 × 20 m) 연속 운반 시뮬: AMR 4대(3대 운행 + 1대 충전, 1대씩 교대) + 작업자 구역마다 1명.

    cd src/dispatch
    FBR_MAP=dual python3 -m sim.dual_fleet --minutes 30 --seed 1              # 한 판 (요약)
    FBR_MAP=dual python3 -m sim.dual_fleet --minutes 30 --seeds 1 2 3 --jobs 3  # 여러 시드
    (FBR_MAP 을 안 주면 이 모듈이 dual 로 맞춘다)

fbr_nav 판단(전역 경로 · 지역 회피 · 교통 조정 · 사람 감지)은 Isaac 연동과 같은 NavFleet(raycast 센서) 그대로다.
다른 점은 지도(dual) · 정차표(isaac_control/dual_site.py: 팀 도킹 규칙) · 대수 · 작업 흐름 · 충전 교대.

작업 흐름 (FOUP 종류 구분은 나중 — 형님 2026-12-15)
  빈 AMR → 공정 전 스토커 s(동쪽) 한 열에서 FOUP 최대 4개 싣기 → 장비 2–3곳에 나눠 놓기
  장비에서 놓은 뒤 빈 칸만큼 공정이 끝난 FOUP 회수 → 회수분이 있으면 공정 후 스토커 d(서쪽) 한 열에 내리기
  장비 공정 시간은 FOUP 마다 무작위 (PROC_S). 끝난 FOUP 이 쌓인 장비가 있고 s 가 막혔으면 빈 AMR 이 회수부터.
  정차칸 예약: 다른 AMR 이 가고 있거나 서 있는 칸, 그 칸과 몸이 0.5 m 안으로 붙는 이웃 칸은 고르지 않는다.
  팔 작업 시간 = ARM_BASE_S + FOUP 하나당 ARM_PER_S (2차 통합 22회차: 적재·하역 23번에 팔 약 500 s → 하나 약 20 s).

충전 교대 (가정값, 실기 배터리 값이 오면 바꿈)
  배터리 %: 주행 중 DRAIN_MOVE %/분, 그 밖(정차 · 작업) DRAIN_IDLE %/분, 충전 CHARGE %/분 (시연용으로 빠르게).
  운행 차가 SWAP_AT % 아래 → 교대 요청 (한 번에 한 대만). 충전 중 차가 READY_AT % 넘으면 먼저 나가 운행을 시작하고,
  요청한 차는 새 적재를 받지 않고 실은 것을 다 내린 뒤 빈 충전 패드로 간다.

지표 (요약 JSON)
  운반 · 시간초과 · 운반 시간 · AMR 끼리 최소 간격(전체 쌍) · 0.3 m 위반 · 사람 접촉/충돌 · 사람 최소 거리,
  최단성: 운반마다 실제 주행 거리 ÷ 정적 지도 최단 거리(접근점까지 측지 거리 + 도킹 직선) 와 시간 ÷ 이상 시간,
  사람 조우(주행 중 작업자 1.5 m 안) 운반과 아닌 운반의 최단성 비교, 충전 교대 횟수 · 배터리 최저.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time
from pathlib import Path

os.environ.setdefault("FBR_MAP", "dual")
if os.environ["FBR_MAP"] != "dual":      # 듀얼 정차표 + 다른 맵(예: practice) 조합은 좌표가 안 맞음 → 맵 읽기 전에 멈춤
    sys.exit(f"sim.dual_fleet 는 dual 맵 전용입니다 (FBR_MAP={os.environ['FBR_MAP']}). FBR_MAP 을 빼거나 dual 로 주세요.")

import numpy as np  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from fbr_nav.navigator import Navigator  # noqa: E402
from fbr_nav.planner import GlobalPlanner  # noqa: E402
from fbr_nav.costmap import CostMap  # noqa: E402
from isaac_control.avoid_test import gap  # noqa: E402
from isaac_control.dual_site import DualSite  # noqa: E402
from isaac_control.isaac_nav import NavFleet  # noqa: E402
from sim.avoid_world import World  # noqa: E402
from sim.workers import make_workers  # noqa: E402
from integ.dock_lane import lane_people  # noqa: E402

SLOTS = 4
FOUP_KG = 5.0
ARM_BASE_S = 10.0
ARM_PER_S = 20.0
PROC_S = (60.0, 180.0)
TRIP_TIMEOUT = 420.0
# 일을 못 찾은 차는 정차칸(장비 앞)에 서 있지 않고 자기 구역 정중앙 대기 자리로 비킨다 (12-16 형님).
# 서로 상대가 선 장비 칸으로 가야 해서 둘 다 끝까지 서 있던 배차 교착(Isaac 최종 시드 4, 26분 50초~) 방지. 끄기 FBR_PARK=0
PARK_ON = os.environ.get("FBR_PARK", "1") == "1"
PARK_SPOTS = {"left": [(-14.0, 10.0), (-14.0, 12.0), (-14.0, 8.0)], "right": [(0.0, 10.0), (0.0, 12.0), (0.0, 8.0)]}   # 구역 경계 x = -7
STALL_S = 30.0
DRAIN_MOVE, DRAIN_IDLE, CHARGE = 2.0, 1.0, 6.0
SWAP_AT, READY_AT = 40.0, 90.0


def gapp(a, b):
    return gap({"x": a[0], "y": a[1], "yaw": a[2]}, {"x": b[0], "y": b[1], "yaw": b[2]})


class Agent:
    def __init__(self, name, at, battery, role):
        self.name = name
        self.at = at                 # 서 있는 정차 id (주행 중 None)
        self.target = None
        self.kind = ""
        self.deliver: list = []      # [(tool site, 개수)]
        self.new = 0                 # 실은 공정 전 FOUP
        self.fin = 0                 # 실은 공정 끝난 FOUP
        self.battery = battery
        self.role = role             # run | charge
        self.swap = False            # 교대 요청됨 (새 적재 안 받음)

    @property
    def carrying(self):
        return self.new + self.fin

    @property
    def payload_kg(self):
        return self.carrying * FOUP_KG


class DualDispatcher:
    def __init__(self, site: DualSite, names, seed=0, n_run=3):
        self.site = site
        self.rng = np.random.default_rng(seed + 7919)
        ch = site.chargers()
        self.agents = {}
        bats = [100.0, 80.0, 60.0, 100.0, 100.0, 100.0]
        for k, n in enumerate(names):
            self.agents[n] = Agent(n, ch[k].station_id, bats[k] if k < n_run else 70.0, "run" if k < n_run else "charge")
        self.tools = site.sites("tool")
        self.tool_stop = {t: site.site_stops(t)[0].station_id for t in self.tools}
        self.proc: dict[str, list] = {t: [] for t in self.tools}     # 공정 중 FOUP 끝나는 시각
        self.done: dict[str, int] = {t: 1 for t in self.tools}       # 끝나서 기다리는 FOUP (시작 때 하나씩)
        self.poses = {k: s.dock for k, s in site.stops.items()}
        self.conf = {s: set() for s in self.poses}
        ks = list(self.poses)
        for i, a in enumerate(ks):
            for b in ks[i + 1:]:
                if math.dist(self.poses[a][:2], self.poses[b][:2]) < 4.0 and gapp(self.poses[a], self.poses[b]) < 0.5:
                    self.conf[a].add(b)
                    self.conf[b].add(a)
        self.swaps = 0
        self.swap_log: list = []
        self.t = 0.0

    # ---- 시간 ----------------------------------------------------------------------------
    def advance(self, t, moving: set):
        dt = t - self.t
        self.t = t
        for tl, q in self.proc.items():
            fin = [x for x in q if x <= t]
            if fin:
                self.done[tl] += len(fin)
                self.proc[tl] = [x for x in q if x > t]
        for a in self.agents.values():
            if a.role == "charge" and a.at and a.at.endswith("_charger"):
                a.battery = min(100.0, a.battery + CHARGE * dt / 60)
            else:
                a.battery = max(0.0, a.battery - (DRAIN_MOVE if a.name in moving else DRAIN_IDLE) * dt / 60)
        # 교대 요청: 한 번에 한 대
        if not any(a.swap for a in self.agents.values()):
            low = [a for a in self.agents.values() if a.role == "run" and a.battery < SWAP_AT]
            ready = [a for a in self.agents.values() if a.role == "charge" and a.battery >= READY_AT]
            if low and ready:
                lo = min(low, key=lambda a: a.battery)
                hi = max(ready, key=lambda a: a.battery)
                lo.swap = True
                hi.role = "run"
                self.swaps += 1
                self.swap_log.append((round(t, 1), lo.name, round(lo.battery, 1), hi.name, round(hi.battery, 1)))
                return f"충전 교대: {hi.name}({hi.battery:.0f}%) 운행 시작, {lo.name}({lo.battery:.0f}%) 다 내린 뒤 충전"
        return None

    # ---- 예약 ----------------------------------------------------------------------------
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

    def _pick(self, cands, pose, busy, me):
        cands = [c for c in cands if c not in busy and c != self.agents[me].at]
        if not cands:
            return None
        if pose is None:
            return cands[int(self.rng.integers(len(cands)))]
        d = [math.dist(pose[:2], self.poses[c][:2]) + float(self.rng.uniform(0, 2.0)) for c in cands]
        return cands[int(np.argmin(d))]

    def next_task(self, name, pose):
        a = self.agents[name]
        busy = self._busy(name)
        s = kind = None
        if a.role == "charge":
            if a.at and a.at.endswith("_charger"):
                return None
            s, kind = self._pick([c.station_id for c in self.site.chargers()], pose, busy, name), "CHARGE"
        elif a.deliver:
            s, kind = self._pick([self.tool_stop[t] for t, _ in a.deliver], pose, busy, name), "DROP"
        elif a.fin > 0 and (a.fin >= SLOTS - a.new or not self._pickable(a)):
            s, kind = self._pick([x.station_id for x in self.site.of_kind("done")], pose, busy, name), "RETURN"
        elif a.swap:
            if a.carrying == 0:
                a.role, a.swap = "charge", False
                return self.next_task(name, pose)
            s, kind = self._pick([x.station_id for x in self.site.of_kind("done")], pose, busy, name), "RETURN"
        elif a.carrying < SLOTS and self._pickable(a) and (a.fin > 0 or self._s_blocked(busy)):
            s, kind = self._pick([self.tool_stop[t] for t in self.tools if self.done[t] > 0], pose, busy, name), "PICKUP"
        else:
            s, kind = self._pick([x.station_id for x in self.site.of_kind("todo")], pose, busy, name), "LOAD"
        if s is None:
            return None
        a.target, a.kind, a.at = s, kind, None
        return s, kind

    def _pickable(self, a):
        return any(self.done[t] > 0 and self.tool_stop[t] not in self._busy(a.name) for t in self.tools)

    def _s_blocked(self, busy):
        return all(x.station_id in busy for x in self.site.of_kind("todo"))

    def abort(self, name):
        a = self.agents[name]
        a.target, a.at = None, None

    def arrive(self, name, t):
        """도착 → (팔 작업 시간 s, 설명)."""
        a = self.agents[name]
        s = a.target
        a.at, a.target = s, None
        st = self.site.stops[s]
        if st.kind == "charger":
            return 1.0, f"충전 패드 {st.site} (배터리 {a.battery:.0f}%)"
        if st.kind == "todo":
            n = SLOTS - a.carrying
            k = int(self.rng.integers(2, 4))
            tools = list(self.rng.choice(self.tools, size=min(k, n), replace=False))
            cuts = sorted(self.rng.choice(np.arange(1, n), size=len(tools) - 1, replace=False).tolist()) if len(tools) > 1 else []
            parts = [b - a_ for a_, b in zip([0] + cuts, cuts + [n])]
            a.deliver = [(str(tl), int(c)) for tl, c in zip(tools, parts)]
            a.new += n
            return ARM_BASE_S + ARM_PER_S * n, f"{st.site} 적재 {n} → " + ", ".join(f"{tl}×{c}" for tl, c in a.deliver)
        if st.kind == "done":
            n = a.fin
            a.fin = 0
            return ARM_BASE_S + ARM_PER_S * n, f"{st.site} 공정 끝난 FOUP {n}개 내림"
        tl = st.site
        drop = sum(c for x, c in a.deliver if x == tl)
        a.deliver = [(x, c) for x, c in a.deliver if x != tl]
        a.new -= drop
        for _ in range(drop):
            self.proc[tl].append(t + float(self.rng.uniform(*PROC_S)))
        pick = min(self.done[tl], SLOTS - a.carrying)
        self.done[tl] -= pick
        a.fin += pick
        return ARM_BASE_S + ARM_PER_S * (drop + pick), f"{tl} 놓음 {drop} 회수 {pick} → 실음 {a.carrying}"


def reference_planner():
    """최단 비교 기준: 정적 지도만, 벽 근접 벌점 없이 몸 반폭+10 cm 여유만 둔 측지 거리."""
    nav = Navigator("ref")
    cm = CostMap(robot_height=nav.robot.height)
    cm.update(0.0)
    return GlobalPlanner(cm, r_hard=nav.robot.half_w + 0.10, w_prox=0.0)


def ref_length(gp, start, approach):
    gp.plan_field(approach[:2])
    pts = gp.path(start[:2], max_len=800)
    if len(pts) < 2:
        return math.dist(start[:2], approach[:2])
    pts[-1] = tuple(approach[:2])
    return sum(math.dist(p, q) for p, q in zip(pts, pts[1:]))


def run(seed=1, minutes=30.0, dt=1 / 30, n_robots=4, n_run=3, workers=2, vmax=None, dock_v=0.04, verbose=False,
        on_frame=None):
    """on_frame(t, pose, fleet, movers, phase): 매 주기 끝에 부름 (Isaac 화면 보기 isaac_control/isaac_dual_view.py).
    False 를 돌려주면 그만."""
    site = DualSite()
    names = [f"amr_{k + 1:02d}" for k in range(n_robots)]
    movers = make_workers(seed, workers, clutter=False)
    dock_v0 = Navigator.DOCK_V                      # 이 실행 동안만 바꾸고 끝나면 되돌림 (같은 프로세스의 다른 Navigator 영향 없게)
    Navigator.DOCK_V = dock_v
    fleet = NavFleet(names, "fusion", "raycast", movers)
    if vmax:                                        # 시험용 상한 덮어쓰기. 기본(None)은 robot.json runtime.limits 그대로:
        for nv in fleet.navs.values():              # 병진(옆·대각 · 회전 포함) 1.0, 순수 직진만 1.5 (fbr_nav/split_speed.py)
            nv.robot.v_max = vmax
            nv.robot.v_fwd = vmax if vmax > nv.robot.v_fwd else min(nv.robot.v_fwd, vmax)
            nv.robot.v_rev = min(nv.robot.v_rev, vmax)   # 후진 출고도 시험 상한 안 (FBR_VMAX 와 같게)
            nv.base_dyn = (nv.robot.v_max,) + nv.base_dyn[1:]
    world = fleet.world
    starts = site.start_poses(n_robots)
    pose = {n: tuple(starts[k]) for k, n in enumerate(names)}
    disp = DualDispatcher(site, names, seed, n_run)
    gp = reference_planner()
    # 충전 패드끼리 2 m 간격이라 동시에 빠지면 바로 엉킴 → 한 대씩 20 s 간격으로 출발 (실제 관제도 순차 출고)
    ready = {n: 1.0 + 20.0 * k for k, n in enumerate(names)}
    trip, moving = {}, set()
    trip_len = {n: 0.0 for n in names}               # 운반별 실제 이동 거리 (자세 변화 누적: 병진 옆 이동 · 도킹 직선 포함)
    trace = []
    trips, events = [], []
    M = {"min_gap": 9.0, "gap_viol": 0, "collisions": 0, "contacts": 0, "min_person": 9.0, "aborts": 0,
         "min_person_moving": 9.0, "near03_moving": 0, "near05_moving": 0, "near03_amr_fault": 0,
         "min_bat": 100.0, "pair_min": {}}
    touching = {n: set() for n in names}
    near_in = {}
    prev_rb = {}
    in_viol = set()
    T = minutes * 60.0
    t, k = 0.0, 0
    wall = time.time()

    def log(msg):
        events.append((round(t, 1), msg))
        if verbose:
            print(f"[{t:7.1f}] {msg}", flush=True)

    # 도킹 흉내 (Isaac 연동과 같은 나눔): fbr_nav 는 접근점까지(approach_only), 접근점 ↔ 도킹 자리 직선은 팀 실행기처럼
    # DOCK_V(0.04 m/s) 로 곧게 후진 · 전진. 도킹 칸에 사람이 있으면 기다리고(dock_lane, 2차 실행기와 같은 판정),
    # 10 s 넘게 막히면 접근점 + 1.2 m 로 빠졌다가 칸이 3 s 비면 다시 도킹 (--dock-retreat, 형님 결정 6).
    phase = {n: "dockout" for n in names[:n_run]}
    phase.update({n: "idle" for n in names[n_run:]})
    dock_of = {n: site.stops[site.chargers()[k].station_id] for k, n in enumerate(names)}
    lane_wait = {n: 0.0 for n in names}
    clear_s = {n: 0.0 for n in names}
    parked = {}                                  # 대기 자리에 간(가는) 차 → 자리
    M.update(dock_wait_person_s=0.0, dock_retreats=0)

    def people_now():
        return [(m.origin(t)[0], m.origin(t)[1], 0.25) for m in movers if hasattr(m, "mode")]

    def robot_in_lane(n, target):
        # 도킹 직선 위(남은 길 + 0.3 m)에 다른 AMR 몸이 있나
        for o in names:
            if o != n and math.dist(pose[o][:2], target[:2]) < 2.5 and gapp(pose[o], (target[0], target[1], pose[n][2])) < 0.3:
                return o
        return None

    def straight(n, target, direction, dt_):
        """target 까지 직선 0.04 m/s. direction -1 후진. 반환: 도착 여부."""
        x, y, yd = pose[n]
        d = math.dist((x, y), target[:2])
        if d < 0.005:
            pose[n] = (target[0], target[1], target[2])
            return True
        lane = lane_people((x, y, math.radians(yd)), target, direction, people_now())
        other = robot_in_lane(n, target)
        if lane or other:
            lane_wait[n] += dt_
            if lane:
                M["dock_wait_person_s"] += dt_
            return False
        lane_wait[n] = 0.0
        step = min(d, dock_v * dt_)
        pose[n] = (x + (target[0] - x) / d * step, y + (target[1] - y) / d * step, target[2])
        return False

    def start_trip(n, s, kind):
        a = disp.agents[n]
        st = site.stops[s]
        nv = fleet.navs[n]
        nv.set_goal((st.approach[0], st.approach[1], math.radians(st.approach[2])), payload_kg=a.payload_kg,
                    approach_only=True)
        fleet.start_len[n] = None
        ref = ref_length(gp, pose[n], st.approach) + math.dist(st.approach[:2], st.dock[:2])
        trip[n] = {"t0": t, "stop": s, "kind": kind, "kg": a.payload_kg, "base": dict(nv.stats), "ref": ref,
                   "best": math.dist(pose[n][:2], st.approach[:2]), "best_t": t, "met": set(), "met_min": 9.0,
                   "x0": pose[n][0]}
        dock_of[n] = st
        trip_len[n] = 0.0
        phase[n] = "nav"
        moving.add(n)

    def start_park(n):
        """장비 칸에서 비켜 구역 정중앙 대기 자리로 (도킹 없음). 정차칸을 비워(at=None) 다른 차가 들어올 수 있게."""
        a = disp.agents[n]
        zone = "left" if pose[n][0] < -7 else "right"
        taken = [p for m, p in parked.items() if m != n]
        spot = next((p for p in PARK_SPOTS[zone] if all(math.dist(p, q) > 1.5 for q in taken)), PARK_SPOTS[zone][-1])
        nv = fleet.navs[n]
        nv.set_goal((spot[0], spot[1], math.radians(pose[n][2])), payload_kg=a.payload_kg, approach_only=True)
        fleet.start_len[n] = None
        trip[n] = {"t0": t, "stop": None, "park": spot, "kind": "PARK", "kg": a.payload_kg, "base": dict(nv.stats),
                   "ref": 1.0, "best": math.dist(pose[n][:2], spot), "best_t": t, "met": set(), "met_min": 9.0,
                   "x0": pose[n][0]}
        a.at = None
        parked[n] = spot
        phase[n] = "nav"
        moving.add(n)
        log(f"[대기자리] {n} 일 없음 → 구역 가운데 ({spot[0]:.0f},{spot[1]:.0f}) 로 비킴")

    def finish_trip(n, ok):
        tr = trip[n]
        nv = fleet.navs[n]
        st_, b = nv.stats, tr["base"]
        dist = trip_len[n]
        ideal = (tr["ref"] - 1.2) / nv.robot.v_max + 1.2 / max(dock_v, 1e-3)
        rec = {"robot": n, "stop": tr["stop"], "kind": tr["kind"], "ok": ok, "t0": round(tr["t0"], 1),
               "s": round(t - tr["t0"], 1), "nav_s": round(tr.get("t_nav", t) - tr["t0"], 1), "dist": round(dist, 2),
               "ref": round(tr["ref"], 2), "len_ratio": round(dist / max(tr["ref"], 0.5), 3),
               "time_ratio": round((t - tr["t0"]) / max(ideal, 1.0), 3),
               "stops": st_["stops"] - b["stops"], "stop_s": round(st_["stop_s"] - b["stop_s"], 1),
               "estop_ev": st_["estop_ev"] - b["estop_ev"], "yield_s": round(st_["yield_s"] - b["yield_s"], 1),
               "dock_wait_s": round(tr.get("dock_wait", 0.0), 1),
               "met_worker": sorted(tr["met"]), "met_min": round(tr["met_min"], 2),
               "zones": "cross" if (pose[n][0] > -7) != (tr["x0"] > -7) else "same"}
        trips.append(rec)
        return rec

    while t < T:
        pose0 = dict(pose)
        note = disp.advance(t, moving)
        if note:
            log(note)
        dt_ = dt
        for n in names:
            ph = phase[n]
            if ph == "nav":
                continue
            st = dock_of[n]
            if ph == "dockin":
                if straight(n, st.dock, st.dock_direction, dt_):
                    rec = finish_trip(n, True)
                    w, note = disp.arrive(n, t)
                    ready[n] = t + w
                    phase[n] = "work"
                    log(f"{n} → {rec['stop']} {rec['s']}s (주행 {rec['nav_s']}s, 최단비 {rec['len_ratio']}) {note}")
                else:
                    trip[n]["dock_wait"] = trip[n].get("dock_wait", 0.0) + (dt_ if lane_wait[n] > 0 else 0.0)
                    if lane_wait[n] > 10.0:              # 도킹 칸 사람 갇힘 → 빠졌다가 다시 (형님 결정 6)
                        M["dock_retreats"] += 1
                        lane_wait[n] = 0.0
                        phase[n] = "retreat"
                        log(f"[도킹 빠짐] {n} {st.station_id} 칸에 사람 10 s")
            elif ph == "retreat":
                ux, uy = st.approach[0] - st.dock[0], st.approach[1] - st.dock[1]
                L = math.hypot(ux, uy)
                out = (st.approach[0] + ux / L * 1.2, st.approach[1] + uy / L * 1.2, st.dock[2])
                if straight(n, out, -st.dock_direction, dt_):
                    phase[n], clear_s[n] = "wait_clear", 0.0
            elif ph == "wait_clear":
                x, y, yd = pose[n]
                lane = lane_people((x, y, math.radians(yd)), st.dock, st.dock_direction, people_now())
                clear_s[n] = 0.0 if lane else clear_s[n] + dt_
                if clear_s[n] >= 3.0:
                    phase[n] = "dockin"
            elif ph == "work":
                if t >= ready[n]:
                    phase[n] = "dockout"
            elif ph == "dockout":
                if t < ready[n]:
                    continue
                if straight(n, st.approach, -st.dock_direction, dt_):
                    phase[n] = "idle"
                    ready[n] = t
            elif ph == "idle":
                if t < ready[n]:
                    continue
                a = disp.agents[n]
                if a.role == "charge" and a.at and a.at.endswith("_charger"):
                    ready[n] = t + 2.0
                    continue
                task = disp.next_task(n, pose[n])
                if task is None:
                    ready[n] = t + 2.0
                    if PARK_ON and a.at and not a.at.endswith("_charger"):
                        start_park(n)
                    continue
                parked.pop(n, None)
                start_trip(n, *task)
        pose = fleet.tick(t, pose, moving, sense={n for n in names if phase[n] != "idle"})
        for n in names:
            trip_len[n] += math.dist(pose0[n][:2], pose[n][:2])
        for n in list(moving):
            tr = trip[n]
            nv = fleet.navs[n]
            if tr.get("kind") == "PARK" and (fleet.arrived(n) or t - tr["t0"] > 60.0):
                moving.discard(n)
                fleet.vel[n] = (0.0, 0.0)
                fleet.navs[n].state = "IDLE"
                phase[n], ready[n] = "idle", t
            elif fleet.arrived(n):
                moving.discard(n)
                tr["t_nav"] = t
                fleet.vel[n] = (0.0, 0.0)
                phase[n] = "dockin"
            elif t - tr["t0"] > TRIP_TIMEOUT:
                moving.discard(n)
                fleet.vel[n] = (0.0, 0.0)
                finish_trip(n, False)
                M["aborts"] += 1
                nv.state = "IDLE"
                disp.abort(n)
                phase[n], ready[n] = "idle", t + 2.0
                log(f"[시간초과] {n} → {tr['stop']} 자세 {tuple(round(v, 2) for v in pose[n])}")
        if k % 15 == 0:
            trace.append({"t": round(t, 2), "r": {n: [round(v, 3) for v in pose[n]] + [fleet.navs[n].state if phase[n] == "nav" else phase[n]] for n in names},
                          "w": {m.name: [round(c, 2) for c in m.origin(t)] for m in movers if hasattr(m, "mode")}})
        if k % 3 == 0:
            for i, a_ in enumerate(names):
                for b_ in names[i + 1:]:
                    if math.dist(pose[a_][:2], pose[b_][:2]) > 4.0:
                        in_viol.discard((a_, b_))
                        continue
                    g = gapp(pose[a_], pose[b_])
                    key = f"{a_}-{b_}"
                    M["pair_min"][key] = round(min(M["pair_min"].get(key, 9.0), g), 3)
                    M["min_gap"] = min(M["min_gap"], g)
                    if g < 0.3 and (a_, b_) not in in_viol:
                        M["gap_viol"] += 1
                        log(f"[간격] {a_}↔{b_} {g:.2f} m 상태 {fleet.navs[a_].state}/{fleet.navs[b_].state}")
                    if g < 0.3:
                        in_viol.add((a_, b_))
                    else:
                        in_viol.discard((a_, b_))
            rad = {n: (pose[n][0], pose[n][1], math.radians(pose[n][2])) for n in names}
            for n in names:
                rb = world.robot_box_at(rad[n], n)
                v, w_ = fleet.vel[n]
                vy_ = getattr(fleet.navs[n], "vy", 0.0)
                mv = math.hypot(v, vy_) > 0.05 or abs(w_) > 0.1      # 병진(옆) 이동도 움직이는 중
                now = set()
                for m in world.movers:
                    for bx in m.boxes(t):
                        if abs(bx.cx - rb.cx) > 3 or abs(bx.cy - rb.cy) > 3:
                            continue
                        if World.overlap(rb, bx):
                            now.add(bx.name)
                            continue
                        cl = world.clearance(rb, bx)
                        M["min_person"] = min(M["min_person"], cl)
                        if n in moving and cl < 1.5:
                            trip[n]["met"].add(bx.name)
                            trip[n]["met_min"] = min(trip[n]["met_min"], cl)
                        pr = prev_rb.get(n)
                        closing = mv and pr is not None and cl < world.clearance(pr, bx) - 1e-4
                        if mv:
                            M["min_person_moving"] = min(M["min_person_moving"], cl)
                        for thr, key in ((0.3, "near03_moving"), (0.5, "near05_moving")):
                            kk = (n, bx.name, thr)
                            inside = cl < thr and mv
                            if inside and not near_in.get(kk):
                                M[key] += 1
                            near_in[kk] = inside
                        kk = (n, bx.name, "fault")
                        if cl < 0.3 and closing and not near_in.get(kk):
                            M["near03_amr_fault"] += 1
                            log(f"[사람근접-AMR] {n} ↔ {bx.name} {cl:.2f} m v={v:.2f} w={w_:.2f} 상태 {fleet.navs[n].state} 단계 {phase[n]} 자세 {tuple(round(q, 2) for q in pose[n])} 사람 ({bx.cx:.2f},{bx.cy:.2f}) 인식 {[(round(mm.x, 2), round(mm.y, 2), round(mm.r, 2)) for mm in fleet.navs[n].movers()]} 이유 {getattr(fleet.navs[n], '_why', '')}")
                        near_in[kk] = cl < 0.35 and closing
                if phase[n] == "nav" and not mv and any(
                        math.hypot(m_.origin(t)[0] - pose[n][0], m_.origin(t)[1] - pose[n][1]) < 2.0
                        for m_ in movers if hasattr(m_, "mode")):
                    M["amr_stop_person_s"] = M.get("amr_stop_person_s", 0.0) + 3 * dt   # 사람 2 m 안에서 AMR 멈춤 (3 프레임마다)
                prev_rb[n] = rb
                for nm in now - touching[n]:
                    M["contacts"] += 1
                    bx_ = next((b_ for m_ in world.movers for b_ in m_.boxes(t) if b_.name == nm), None)
                    ly = 0.0 if bx_ is None else -math.sin(rad[n][2]) * (bx_.cx - rad[n][0]) + math.cos(rad[n][2]) * (bx_.cy - rad[n][1])
                    fault = abs(v) > 0.1 or abs(w_) > 0.1 or (vy_ > 0.1 and ly > 0.1) or (vy_ < -0.1 and ly < -0.1)
                    M["collisions"] += int(fault)
                    log(f"[{'충돌' if fault else '접촉'}] {n} ↔ {nm} v={v:.2f} w={w_:.2f} 상태 {fleet.navs[n].state}")
                touching[n] = now
            for n in moving:
                tr = trip[n]
                gx, gy = tr["park"] if tr.get("kind") == "PARK" else site.stops[tr["stop"]].approach[:2]
                d = math.dist(pose[n][:2], (gx, gy))
                if d < tr["best"] - 0.3:
                    tr["best"], tr["best_t"] = d, t
                elif t - tr["best_t"] > STALL_S:
                    nv = fleet.navs[n]
                    log(f"[멈춤감시] {n} → {tr['stop']} {STALL_S:.0f}s 진전 없음 자세 {tuple(round(v, 2) for v in pose[n])} "
                        f"상태 {nv.state} 양보대상 {fleet.tm.yield_to.get(n)}")
                    tr["best_t"] = t
            M["min_bat"] = min(M["min_bat"], min(a.battery for a in disp.agents.values() if a.role == "run"))
        if on_frame is not None and on_frame(t, pose, fleet, movers, phase) is False:
            T = t
        t += dt
        k += 1
    M["swaps"] = disp.swaps
    # 주행 방식 시간 (대수 합): 병진(FBR_HOLO, 옆 속도 있음) · 순수 직진 1.0 초과(split_speed) · 직진 진입 정렬 · 전체 주행
    M["nav_s"] = {k_: round(sum(nv.stats.get(k_, 0.0) for nv in fleet.navs.values()), 1)
                  for k_ in ("drive_s", "holo_s", "holo_gate_s", "holo_fallback_s", "split_fwd_s", "split_align_s", "split_down_s",
                         "sidestep_s", "sidestep_n", "yield_aside_s", "yield_aside_n")}
    no = {}
    for nv in fleet.navs.values():
        for k_, v_ in nv.stats.get("split_no_s", {}).items():
            no[k_] = round(no.get(k_, 0.0) + v_, 1)
    M["nav_s"]["split_no_s"] = no
    M["swap_log"] = disp.swap_log
    # v3 통로 선택 집계 (FBR_CORR_TIME=1): 결정 · 바꿈 · 평소 통로 정체로 다른 통로 · 통로별
    cs = {"decide": 0, "switch": 0, "jam_alt": 0, "by_band": {}}
    for nv in fleet.navs.values():
        c = nv.stats.get("corr")
        if c:
            for k_ in ("decide", "switch", "jam_alt", "위정체→아래", "아래정체→위"):
                cs[k_] = cs.get(k_, 0) + c.get(k_, 0)
            for k_, v_ in c["by_band"].items():
                cs["by_band"][k_] = cs["by_band"].get(k_, 0) + v_
    M["corr"] = cs
    M["worker_wait_s"] = sum(getattr(m_, "wait_total", 0.0) for m_ in movers)
    M["worker_dodge_s"] = sum(getattr(m_, "dodge_total", 0.0) for m_ in movers)
    M["tm_events"] = {}
    for e in fleet.tm.events:
        M["tm_events"][e[1]] = M["tm_events"].get(e[1], 0) + 1
    run.trace = trace
    Navigator.DOCK_V = dock_v0
    ran = minutes if t >= minutes * 60.0 - 1.0 else t / 60.0   # 화면 닫아 중간에 끝나면 실제 진행 시간
    return summarize(trips, M, events, seed, minutes, time.time() - wall, ran), trips, events, movers


def summarize(trips, M, events, seed, minutes, wall, ran=None):
    """minutes: 요청 시간, ran: 실제 진행 분 (중간에 끝났을 때만 다름) — 시간당운반은 실제 진행 시간으로."""
    ran = minutes if ran is None else ran
    ok = [r for r in trips if r["ok"] and r["kind"] != "CHARGE"]
    n = max(len(ok), 1)
    s = [r["s"] for r in ok]
    met = [r for r in ok if r["met_worker"]]
    clean = [r for r in ok if not r["met_worker"]]
    med = lambda xs, k: round(float(np.median([r[k] for r in xs])), 3) if xs else None
    p95 = lambda xs, k: round(float(np.percentile([r[k] for r in xs], 95)), 3) if xs else None
    return {"seed": seed, "분": minutes, "운반": len(ok), "충전이동": sum(1 for r in trips if r["kind"] == "CHARGE" and r["ok"]),
            "시간초과": M["aborts"], "시간당운반": round(len(ok) / (max(ran, 1e-6) / 60), 1),
            "운반시간 평균": round(float(np.mean(s)) if s else 0, 1), "최악": max(s, default=0),
            "최단비(거리) 중앙/p95": [med(ok, "len_ratio"), p95(ok, "len_ratio")],
            "최단비(시간) 중앙/p95": [med(ok, "time_ratio"), p95(ok, "time_ratio")],
            "사람조우 운반": len(met), "조우 최단비(거리) 중앙/p95": [med(met, "len_ratio"), p95(met, "len_ratio")],
            "비조우 최단비(거리) 중앙/p95": [med(clean, "len_ratio"), p95(clean, "len_ratio")],
            "조우 최단비(시간) 중앙": med(met, "time_ratio"), "비조우 최단비(시간) 중앙": med(clean, "time_ratio"),
            "멈춤/운반": round(sum(r["stops"] for r in ok) / n, 2), "양보s/운반": round(sum(r["yield_s"] for r in ok) / n, 1),
            "급정지/운반": round(sum(r["estop_ev"] for r in ok) / n, 2),
            "AMR최소간격": round(M["min_gap"], 2), "간격위반": M["gap_viol"], "쌍별최소간격": M["pair_min"],
            "충돌": M["collisions"], "접촉": M["contacts"], "사람최소거리": round(M["min_person"], 2),
            "사람최소(AMR주행중)": round(M["min_person_moving"], 2), "사람<0.3m(주행중)": M["near03_moving"],
            "사람<0.5m(주행중)": M["near05_moving"], "사람<0.3m(AMR이 다가감)": M["near03_amr_fault"],
            "멈춤감시": sum(1 for _, e in events if e.startswith("[멈춤감시]")),
            "도킹 사람대기s": round(M["dock_wait_person_s"], 1), "도킹 빠짐": M["dock_retreats"],
            "주행방식s": M.get("nav_s"), "충전교대": M["swaps"], "운행차 배터리 최저": round(M["min_bat"], 1), "교통사건": M["tm_events"],
            "통로선택": M.get("corr"), "AMR멈춤s(사람2m안)": round(M.get("amr_stop_person_s", 0.0), 1),
            "작업자대기s": round(M.get("worker_wait_s", 0.0), 1), "작업자비킴s": round(M.get("worker_dodge_s", 0.0), 1), "계산s": round(wall)}


def _one(job):
    import subprocess
    seed, minutes, extra, outdir = job
    cmd = [sys.executable, "-m", "sim.dual_fleet", "--seed", str(seed), "--minutes", str(minutes), "--json"] + extra
    if outdir:
        cmd += ["--events", f"{outdir}/events_{seed}.txt", "--trips", f"{outdir}/trips_{seed}.jsonl"]
    env = dict(os.environ, PYTHONHASHSEED="0", FBR_MAP="dual")
    p = subprocess.run(cmd, cwd=Path(__file__).resolve().parents[1], capture_output=True, text=True, env=env)
    line = [ln for ln in p.stdout.splitlines() if ln.startswith("{")]
    return json.loads(line[-1]) if line else {"seed": seed, "오류": p.stderr[-1500:]}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--seeds", type=int, nargs="*")
    ap.add_argument("--minutes", type=float, default=30.0)
    ap.add_argument("--robots", type=int, default=4)
    ap.add_argument("--run", type=int, default=3, help="운행 대수 (나머지는 충전 대기)")
    ap.add_argument("--workers", type=int, default=2)
    ap.add_argument("--vmax", type=float, default=None, help="시험용 속도 상한 덮어쓰기 m/s (기본: robot.json runtime.limits — 병진 1.0, 순수 직진만 1.5 = split_speed)")
    ap.add_argument("--dock-v", type=float, default=0.04, help="도킹 직선 속도 (팀 실행기 0.04 m/s)")
    ap.add_argument("--jobs", type=int, default=4)
    ap.add_argument("--out")
    ap.add_argument("--events")
    ap.add_argument("--trips")
    ap.add_argument("--trace", help="0.5 s 마다 로봇 · 작업자 자세 (jsonl, 그림 · 검토용)")
    ap.add_argument("--json", action="store_true")
    ap.add_argument("-v", "--verbose", action="store_true")
    a = ap.parse_args()
    extra = ["--robots", str(a.robots), "--run", str(a.run), "--workers", str(a.workers), "--dock-v", str(a.dock_v)]
    if a.vmax:
        extra += ["--vmax", str(a.vmax)]
    if a.seeds:
        from concurrent.futures import ThreadPoolExecutor
        if a.out:
            Path(a.out).mkdir(parents=True, exist_ok=True)
        with ThreadPoolExecutor(a.jobs) as ex:
            res = list(ex.map(_one, [(s, a.minutes, extra, a.out) for s in a.seeds]))
        for r in res:
            print(json.dumps(r, ensure_ascii=False))
        return
    summ, trips, events, movers = run(a.seed, a.minutes, n_robots=a.robots, n_run=a.run, workers=a.workers,
                                      vmax=a.vmax, dock_v=a.dock_v, verbose=a.verbose)
    if a.events:
        lines = [f"[{t:7.1f}] {e}" for t, e in events]
        for m in movers:
            lines += [f"[{t:7.1f}] ({m.name}) {e}" for t, e in getattr(m, "log", [])]
        Path(a.events).write_text("\n".join(sorted(lines)))
    if a.trips:
        Path(a.trips).write_text("\n".join(json.dumps(r, ensure_ascii=False) for r in trips))
    if a.trace:
        Path(a.trace).write_text("\n".join(json.dumps(r, ensure_ascii=False) for r in run.trace))
    print(json.dumps(summ, ensure_ascii=False))


if __name__ == "__main__":
    main()
