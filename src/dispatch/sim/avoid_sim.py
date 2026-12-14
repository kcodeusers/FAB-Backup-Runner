"""장애물 감지·회피 비교 실험 (Isaac 없이). 실습 섹터 + FABMOVER 2대.

    cd src/dispatch
    python3 -m sim.avoid_sim                 # 이름 붙은 장면 5개 + 무작위 30회, 결과 표
    python3 -m sim.avoid_sim --gif           # 장면별 4분할(현재 방식/라이다/비전/융합) 애니메이션도 저장
    python3 -m sim.avoid_sim --seeds 10      # 무작위 횟수 조절

방식
  baseline  지금 방식: 관제가 준 고정 통로 경로(x=1.0 가운데 통로 ㄷ자)를 따라가고, 앞에 뭐가 있으면 멈춰서 기다림
            (센서는 융합으로 넉넉히 줌 → 차이는 '피해 가느냐 기다리느냐' 하나)
  lidar     제안 알고리즘 + 라이다만
  vision    제안 알고리즘 + D455 깊이만
  fusion    제안 알고리즘 + 라이다·D455 융합
  fusion_nt 융합인데 교통 조정(서로 경로 공유·양보) 끔 → 2대 조정 효과 확인용
"""
from __future__ import annotations

import argparse
import json
import math
import time
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from fbr_nav.navigator import Navigator, wrap
from fbr_nav.robot_model import load_robot
from fbr_nav.traffic import TrafficManager

from .avoid_world import World, cart, person, table, tray

HERE = Path(__file__).resolve().parent
PMAP = json.loads((HERE.parent / "isaac_control/practice_map.json").read_text(encoding="utf-8"))
STOPS = {n: (s["x"], s["y"], math.radians(s["yaw"])) for n, s in PMAP["stops"].items()}
STOPS["home"] = (0.0, 0.0, math.pi / 2)
START = {"fabmover_01": (0.0, 0.0, math.pi / 2), "fabmover_02": (3.775, 14.6, math.pi / 2)}
DEBUG = False
MODES = ["baseline", "lidar", "vision", "fusion", "fusion_nt"]
LABEL = {"baseline": "현재(고정경로+정지대기)", "lidar": "라이다만", "vision": "비전(D455)만", "fusion": "융합",
         "fusion_nt": "융합·교통조정 끔"}


# ---------------------------------------------------------------------------
class BaselineNav(Navigator):
    """지금 isaac_control 방식: 가운데 통로 ㄷ자 고정 경로 + 막히면 정지 대기 (재계획·우회 없음)."""

    def __init__(self, name, robot, traffic=None):
        super().__init__(name, "fusion", robot, None)
        self.fixed = []
        self.others = {}

    def set_goal(self, goal, hot=False, loaded=False):
        super().set_goal(goal, hot, loaded)
        self.fixed = []

    def _aisle_path(self, start, goal):
        ax, lo, hi = PMAP["aisle"]["x"], PMAP["aisle"]["y_min"], PMAP["aisle"]["y_max"]
        sx, sy = start
        gx, gy = goal
        cs, cg = min(max(sy, lo), hi), min(max(gy, lo), hi)
        pts = [(sx, sy), (sx, cs), (ax, cs), (ax, cg), (gx, cg), (gx, gy)]
        out = [pts[0]]
        for p in pts[1:]:
            if math.dist(p, out[-1]) > 1e-3:
                out.append(p)
        return out

    def _replan(self, t, pose, force=False):
        if not self.fixed:
            self.fixed = self._aisle_path(pose[:2], self.approach[:2])
            self.gp.plan_field(self.approach[:2])
        self.plan = [pose[:2]] + [p for p in self.fixed[self._seg + 1:]] if hasattr(self, "_seg") else self.fixed
        return False

    def _step(self, t, pose, v, w, dt):
        if self.state not in ("DRIVE", "UNDOCK"):
            return super()._step(t, pose, v, w, dt)
        if self.state == "UNDOCK":
            self.state = "DRIVE"
            self._seg = 0
        self._replan(t, pose)
        x, y, th = pose
        # 현재 구간 끝에 가까우면 다음 구간
        while self._seg < len(self.fixed) - 1 and math.dist((x, y), self.fixed[self._seg + 1]) < 0.15:
            self._seg += 1
        if self._seg >= len(self.fixed) - 1:
            self.state = "ALIGN"
            return self.lp._brake(v, w)
        tgt = self.fixed[self._seg + 1]
        hd = math.atan2(tgt[1] - y, tgt[0] - x)
        err = wrap(hd - th)
        dist = math.dist((x, y), tgt)
        blocked = self._ahead_blocked(pose, v)
        if blocked:
            self.stats["blocked_s"] += dt
            dec = self.robot.e_stop_dec if self.lp.protective_stop((x, y, th, v, w), []) else self.robot.acc * 2
            return self._ramp(v, w, 0.0, 0.0, dt, dec=dec)
        if abs(err) > math.radians(8):
            if abs(v) > 0.02:
                return self._ramp(v, w, 0.0, 0.0, dt)
            return self._ramp(v, w, 0.0, math.copysign(min(self.robot.w_max, 1.2 * abs(err) + 0.05), err), dt)
        cap = min(self.robot.v_max, math.sqrt(2 * self.robot.acc * max(dist - 0.05, 0)) + 0.05)
        return self._ramp(v, w, cap, 1.5 * err, dt)

    def _ahead_blocked(self, pose, v):
        x, y, th = pose
        L = v * v / (2 * self.robot.acc) + 0.6
        u = np.linspace(0, L, max(3, int(L / 0.1)))
        P = np.stack([x + u * math.cos(th), y + u * math.sin(th), np.full(len(u), th)], -1)
        C = self.lp.circles_world(P)
        dyn = getattr(self.cm, "dyn", None)
        hit = False
        if dyn is not None and dyn.any():
            di, dj = np.nonzero(dyn)
            dx, dy = self.cm.g.center(di, dj)
            cc = C.reshape(-1, 2)
            hit = (np.hypot(cc[:, 0:1] - dx[None], cc[:, 1:2] - dy[None]).min() - self.lp.cr) < 0.1
        for o in self.others.values():
            oc = self.lp.circles_world(np.array([o]))[0]
            if (np.linalg.norm(C.reshape(-1, 1, 2) - oc[None], axis=-1) - 2 * self.lp.cr).min() < 0.15:
                hit = True
        return bool(hit)


# ---------------------------------------------------------------------------
@dataclass
class Agent:
    name: str
    nav: Navigator
    pose: tuple
    legs: list
    v: float = 0.0
    w: float = 0.0
    leg: int = 0
    dwell_until: float = -1.0
    done_t: float | None = None
    collisions: int = 0
    contacts: int = 0
    contact: set = field(default_factory=set)
    min_clear: float = 9.0
    stall_until: float = -1.0
    trail: list = field(default_factory=list)
    dist: float = 0.0
    arrived_at: float | None = None


def place_on(path, frac):
    pts = np.array(path)
    seg = np.diff(pts, axis=0)
    L = np.hypot(seg[:, 0], seg[:, 1])
    cum = np.concatenate([[0], np.cumsum(L)])
    s = frac * cum[-1]
    i = int(np.clip(np.searchsorted(cum, s, side="right") - 1, 0, len(seg) - 1))
    u = (s - cum[i]) / max(L[i], 1e-9)
    p = pts[i] + u * seg[i]
    hd = math.atan2(seg[i, 1], seg[i, 0])
    return float(p[0]), float(p[1]), hd


def make_obstacle(kind, x, y, hd, t_on, name):
    if kind == "cart":
        m = cart(x, y, hd + 0.3, name)
    elif kind == "tray":
        m = tray(x, y, name)
    elif kind == "table":                       # 작업대 2.0 x 1.0 m 를 길에 가로로: 다리 사이가 1.9 m 라 라이다만 보면 '지나갈 수 있음'
        m = table(x, y, hd + math.pi / 2, w=2.0, d=1.0, name=name)
    else:   # person: 경로를 가로질러 왕복
        n = (-math.sin(hd), math.cos(hd))
        m = person([(x - 2.0 * n[0], y - 2.0 * n[1]), (x + 2.0 * n[0], y + 2.0 * n[1])], 1.0, t_on, name)
        m.t_off = t_on + 45.0          # 작업자는 45초 동안 왔다 갔다 하다 떠남
        return m
    m.t_on = t_on
    m.t_off = t_on + 60.0              # 놓인 물건은 60초 뒤 작업자가 치움 (현재 방식은 그때까지 기다림)
    return m


def run(scn: dict, mode: str, seed=0, t_max=300.0, record=False, dt=1 / 60):
    robot = load_robot()
    world = World(robot, [], seed=seed)
    tm = TrafficManager(robot) if mode not in ("baseline", "fusion_nt") else None
    agents = {}
    for n, legs in scn["legs"].items():
        if mode == "baseline":
            nav = BaselineNav(n, robot)
        else:
            nav = Navigator(n, "fusion" if mode == "fusion_nt" else mode, robot, tm)
        agents[n] = Agent(n, nav, START[n] if "start" not in scn else scn["start"][n], legs)
    placed = set()
    frames = []
    det = {}                 # 장애물 이름 → (감지 시각, 감지 때 거리)
    appear = {}
    t = 0.0
    next_ctrl = 0.0
    next_sensor = {}
    k = 0
    while t < t_max:
        poses = {n: a.pose for n, a in agents.items()}
        # 다리(leg) 시작 → 목표 설정 + 그 다리에 놓일 장애물 배치
        for a in agents.values():
            if a.done_t is not None or a.nav.state not in ("IDLE", "ARRIVED") or t < a.dwell_until:
                continue
            if a.nav.state == "ARRIVED":
                if a.arrived_at is None:
                    continue
                a.leg += 1
                a.arrived_at = None
            if a.leg >= len(a.legs):
                a.done_t = t
                a.nav.state = "IDLE"
                continue
            a.nav.set_goal(STOPS[a.legs[a.leg]])
            for ob in scn.get("obstacles", []):
                key = (ob["robot"], ob["leg"], ob["kind"], ob.get("frac", 0.5))
                if ob["robot"] == a.name and ob["leg"] == a.leg and key not in placed:
                    placed.add(key)
                    if isinstance(a.nav, BaselineNav):
                        path = a.nav._aisle_path(a.pose[:2], a.nav.approach[:2])
                    else:
                        a.nav.cm.update(t)
                        a.nav.gp.plan_field(a.nav.approach[:2])
                        path = a.nav.gp.path(a.pose[:2])
                    if len(path) < 2:
                        continue
                    x, y, hd = place_on(path, ob.get("frac", 0.5))
                    name = f"{ob['kind']}{len(world.movers)}"
                    world.movers.append(make_obstacle(ob["kind"], x, y, hd, t + ob.get("delay", 0.0), name))
                    appear[name] = t + ob.get("delay", 0.0)
        # 센서: 각자 주기로 (라이다 20 Hz, D455 15 Hz — robot_model / sensors.json)
        due = {}
        for S in list(robot.lidars) + list(robot.cams):
            due[S.name] = t >= next_sensor.get(S.name, 0.0) - 1e-9
            if due[S.name]:
                nt = next_sensor.get(S.name, 0.0) + 1.0 / S.hz
                next_sensor[S.name] = nt if nt > t else t + 1.0 / S.hz
        for n, a in agents.items():
            if a.done_t is not None:
                continue
            for L in robot.lidars:
                if due[L.name]:
                    r, a0, da = world.lidar_scan(L.name, a.pose, t, poses, n)
                    a.nav.perception.lidar(L, a.pose, r, a0, da, t)
            for C in robot.cams:
                if due[C.name]:
                    z, K = world.depth_image(C.name, a.pose, t, poses, n)
                    a.nav.perception.depth(C, a.pose, z, t, K)
        # 제어 10 Hz
        if t >= next_ctrl - 1e-9:
            next_ctrl += 0.1
            if tm:
                for n, a in agents.items():
                    tm.update_robot(a.nav.shared(a.pose, a.v) if a.done_t is None else
                                    a.nav.shared(a.pose, 0.0), t)
                    if a.done_t is not None or a.nav.state in ("ARRIVED", "IDLE"):
                        tm.shared[n].state = "WORK"
                tm.step(t)
            for n, a in agents.items():
                if a.done_t is not None:
                    a.v = a.w = 0.0
                    continue
                if isinstance(a.nav, BaselineNav):
                    a.nav.others = {m: b.pose for m, b in agents.items() if m != n}
                elif tm is None:
                    pass
                if t < a.stall_until:
                    a.v = a.w = 0.0
                    continue
                v, w = a.nav.step(t, a.pose, a.v, a.w)
                if a.nav.state == "ARRIVED" and a.arrived_at is None:
                    a.arrived_at = t
                    a.dwell_until = t + scn.get("dwell", 4.0)
                # 물리 한계(안전정지 감속까지)
                a.v = a.v + max(-robot.e_stop_dec * 0.1, min(robot.acc * 0.1 * 1.6, v - a.v))
                a.w = w
            # 감지 기록
            for mv in world.movers:
                if mv.name in det or t < mv.t_on:
                    continue
                for a in agents.values():
                    dyn = getattr(a.nav.cm, "dyn", None)
                    if dyn is None or not dyn.any():
                        continue
                    for b in mv.boxes(t):
                        i0, j0 = a.nav.cm.g.idx(b.cx - b.hx - 0.1, b.cy - b.hy - 0.1)
                        i1, j1 = a.nav.cm.g.idx(b.cx + b.hx + 0.1, b.cy + b.hy + 0.1)
                        if dyn[max(i0, 0):i1 + 1, max(j0, 0):j1 + 1].any():
                            ox, oy = mv.origin(t)
                            det[mv.name] = (t - mv.t_on, math.dist(a.pose[:2], (ox, oy)))
                            break
                    if mv.name in det:
                        break
        # 이동
        for a in agents.values():
            x, y, th = a.pose
            mid = th + a.w * dt / 2
            a.pose = (x + a.v * math.cos(mid) * dt, y + a.v * math.sin(mid) * dt, wrap(th + a.w * dt))
            a.dist += abs(a.v) * dt
        # 충돌 판정 (실제 3D 상자)
        poses = {n: a.pose for n, a in agents.items()}
        for n, a in agents.items():
            rb = world.robot_box_at(a.pose, n)
            obs = world.boxes(t, poses, exclude=n)
            touching = set()
            for b in obs:
                if b.kind == "static" and abs(b.cx - rb.cx) > 4 and abs(b.cy - rb.cy) > 4:
                    continue
                if math.hypot(b.cx - rb.cx, b.cy - rb.cy) > 3.5 + max(b.hx, b.hy):
                    continue
                if world.overlap(rb, b):
                    touching.add(b.name)
                elif b.kind != "static":
                    a.min_clear = min(a.min_clear, world.clearance(rb, b))
            new = touching - a.contact
            if new and a.done_t is None:
                # 로봇 잘못인 충돌만 '충돌'로 센다: 0.1 m/s 넘게 '진행 방향 쪽'에 있는 물체에 닿음.
                # 서 있거나 옆·뒤에서 사람이 걸어 들어온 접촉은 contacts 로 따로 센다.
                cxl = 0.5 * (robot.x_min + robot.x_max)
                th = a.pose[2]
                fault = set()
                for b in obs:
                    if b.name not in new:
                        continue
                    lx = math.cos(th) * (b.cx - a.pose[0]) + math.sin(th) * (b.cy - a.pose[1])
                    if ((a.v > 0.1 and lx > cxl + 0.2) or (a.v < -0.1 and lx < cxl - 0.2)
                            or (b.kind == "static" and (abs(a.v) > 0.05 or abs(a.w) > 0.05))):
                        fault.add(b.name)
                a.contacts += len(new)
                if DEBUG:
                    print(f"[접촉] t={t:.1f} {n} v={a.v:.2f} w={a.w:.2f} state={a.nav.state} with={new}", flush=True)
                if fault:
                    a.collisions += len(fault)
                    if DEBUG:
                        print(f"[충돌] t={t:.1f} {n} v={a.v:.2f} pose={tuple(round(q, 2) for q in a.pose)} state={a.nav.state} with={fault}", flush=True)
                a.stall_until = t + 3.0
                a.v = a.w = 0.0
            a.contact = touching
        if record and k % 10 == 0:
            frames.append(snapshot(t, agents, world))
        if all(a.done_t is not None for a in agents.values()):
            break
        t += dt
        k += 1
    res = {"mode": mode, "seed": seed, "scenario": scn.get("name", "random"), "t": round(t, 1)}
    res["done"] = all(a.done_t is not None for a in agents.values())
    res["makespan"] = round(max((a.done_t if a.done_t is not None else t_max) for a in agents.values()), 1)
    res["collisions"] = sum(a.collisions for a in agents.values())
    res["contacts"] = sum(a.contacts for a in agents.values())
    res["min_clear"] = round(min(a.min_clear for a in agents.values()), 3)
    st = [a.nav.stats for a in agents.values()]
    res["estops"] = sum(s["estops"] for s in st)
    res["blocked_s"] = round(sum(s["blocked_s"] for s in st), 1)
    res["yield_s"] = round(sum(s["yield_s"] for s in st), 1)
    res["replans"] = sum(s["replans"] for s in st)
    pm = [x for s in st for x in s["plan_ms"]]
    sm = [x for s in st for x in s["step_ms"]]
    res["plan_ms"] = round(float(np.mean(pm)), 1) if pm else 0.0
    res["step_ms_p95"] = round(float(np.percentile(sm, 95)), 1) if sm else 0.0
    res["detect"] = {k_: (round(v[0], 2), round(v[1], 2)) for k_, v in det.items()}
    res["missed"] = [m.name for m in world.movers if m.name not in det]
    res["dist"] = round(sum(a.dist for a in agents.values()), 1)
    if tm:
        res["traffic_events"] = len(tm.events)
    return res, frames


def snapshot(t, agents, world):
    s = {"t": t, "robots": {}, "movers": []}
    for n, a in agents.items():
        dyn = getattr(a.nav.cm, "dyn", None)
        cells = np.zeros((0, 2))
        if dyn is not None and dyn.any():
            di, dj = np.nonzero(dyn)
            cells = np.column_stack(a.nav.cm.g.center(di, dj))
        s["robots"][n] = {"pose": a.pose, "plan": list(a.nav.plan), "state": a.nav.state, "cells": cells,
                          "coll": a.collisions, "contact": bool(a.contact)}
    for m in world.movers:
        for b in m.boxes(t):
            s["movers"].append(b)
    return s


# ---------------------------------------------------------------------------
NAMED = [
    {"name": "S1 통로 위 카트", "legs": {"fabmover_01": ["Stop02"], "fabmover_02": ["Stop11"]},
     "obstacles": [{"robot": "fabmover_01", "leg": 0, "kind": "cart", "frac": 0.45, "delay": 0.0}]},
    {"name": "S2 가로지르는 작업자", "legs": {"fabmover_01": ["Stop07"], "fabmover_02": ["Stop09"]},
     "obstacles": [{"robot": "fabmover_01", "leg": 0, "kind": "person", "frac": 0.5}]},
    {"name": "S3 바닥 낮은 트레이(라이다 아래)", "legs": {"fabmover_01": ["Stop03"], "fabmover_02": ["Stop11"]},
     "obstacles": [{"robot": "fabmover_01", "leg": 0, "kind": "tray", "frac": 0.5}]},
    {"name": "S4 다리만 보이는 테이블", "legs": {"fabmover_01": ["Stop02"], "fabmover_02": ["Stop10"]},
     "obstacles": [{"robot": "fabmover_01", "leg": 0, "kind": "table", "frac": 0.5}]},
    {"name": "S5 2대 마주 보고 교차", "legs": {"fabmover_01": ["Stop10"], "fabmover_02": ["Stop00"]},
     "start": {"fabmover_01": (0.0, 0.0, math.pi / 2), "fabmover_02": (0.9, 15.0, -math.pi / 2)}, "obstacles": []},
]


def random_scenario(seed):
    rng = np.random.default_rng(1000 + seed)
    names = [s for s in STOPS if s not in ("home",)]
    legs = {}
    for n in START:
        seq = list(rng.choice(names, 3, replace=False))
        legs[n] = seq
    obs = []
    for n in START:
        for leg in range(3):
            if rng.random() < 0.7:
                obs.append({"robot": n, "leg": leg, "kind": str(rng.choice(["cart", "tray", "table", "person"])),
                            "frac": float(rng.uniform(0.35, 0.6)), "delay": 0.0})
    # 두 대 시작 다리가 서로 엇갈리게 (북↔남)
    return {"name": f"random{seed}", "legs": legs, "obstacles": obs, "dwell": 4.0}


def summarize(rows):
    out = []
    for m in MODES:
        r = [x for x in rows if x["mode"] == m]
        if not r:
            continue
        done = [x for x in r if x["done"]]
        out.append({
            "mode": m, "label": LABEL[m], "runs": len(r),
            "완료율": f"{100 * len(done) / len(r):.0f}%",
            "충돌(합)": sum(x["collisions"] for x in r),
            "충돌 난 회차": sum(1 for x in r if x["collisions"]),
            "접촉(사람이 와서 닿음 포함)": sum(x.get("contacts", 0) for x in r),
            "완료 시간 평균 s(완료분)": round(float(np.mean([x["makespan"] for x in done])), 1) if done else None,
            "정지·막힘 s 평균": round(float(np.mean([x["blocked_s"] for x in r])), 1),
            "양보 대기 s 평균": round(float(np.mean([x["yield_s"] for x in r])), 1),
            "놓친 장애물": sum(len(x["missed"]) for x in r),
            "감지 거리 평균 m": round(float(np.mean([v[1] for x in r for v in x["detect"].values()])), 2)
            if any(x["detect"] for x in r) else None,
            "재계획 ms 평균": round(float(np.mean([x["plan_ms"] for x in r if x["plan_ms"]])), 1)
            if any(x["plan_ms"] for x in r) else None,
            "제어 1회 ms p95": round(float(np.mean([x["step_ms_p95"] for x in r])), 1),
        })
    return out


def _one_random(job):
    s, m = job
    r, _ = run(random_scenario(s), m, s)
    return r


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", type=int, default=30)
    ap.add_argument("--gif", action="store_true")
    ap.add_argument("--modes", default=",".join(MODES))
    ap.add_argument("--only", default="", help="named|random")
    ap.add_argument("--out", default=str(HERE.parent / "results"))
    ap.add_argument("--jobs", type=int, default=4, help="동시에 돌릴 프로세스 수")
    args = ap.parse_args()
    modes = args.modes.split(",")
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    rows = []
    t0 = time.time()
    if args.only in ("", "named"):
        for scn in NAMED:
            recs = {}
            for m in modes:
                r, fr = run(scn, m, 0, record=args.gif)
                rows.append(r)
                recs[m] = fr
                print(f"{scn['name']:<22} {LABEL[m]:<16} 완료={r['done']!s:<5} 시간={r['makespan']:>6} 충돌={r['collisions']} "
                      f"막힘={r['blocked_s']:>5}s 양보={r['yield_s']:>4}s 놓침={r['missed']} 감지={r['detect']}", flush=True)
            if args.gif:
                from .avoid_view import save_gif
                save_gif(scn["name"], recs, out / f"avoid_{scn['name'].split()[0]}.gif")
    if args.only in ("", "random"):
        jobs = [(s, m) for s in range(args.seeds) for m in modes]
        if args.jobs > 1:
            from multiprocessing import Pool
            with Pool(args.jobs) as p:
                for i, r in enumerate(p.imap_unordered(_one_random, jobs)):
                    rows.append(r)
                    if (i + 1) % len(modes) == 0:
                        print(f"random {(i + 1) // len(modes)}/{args.seeds} ({time.time() - t0:.0f}s)", flush=True)
        else:
            for j in jobs:
                rows.append(_one_random(j))
    named = [r for r in rows if not r["scenario"].startswith("random")]
    rand = [r for r in rows if r["scenario"].startswith("random")]
    lines = []
    for title, rr in (("이름 붙은 장면 5개", named), (f"무작위 {args.seeds}회 (2대 x 3구간, 구간당 70% 확률로 새 장애물)", rand)):
        if not rr:
            continue
        lines.append(f"## {title}")
        for row in summarize(rr):
            lines.append("  " + " | ".join(f"{k}={v}" for k, v in row.items() if k != "mode"))
    txt = "\n".join(lines)
    print(txt)
    (out / "avoid_compare.txt").write_text(txt + "\n", encoding="utf-8")
    (out / "avoid_runs.json").write_text(json.dumps(rows, ensure_ascii=False, indent=0, default=str), encoding="utf-8")


if __name__ == "__main__":
    main()
