"""AMR 한 대의 주행 두뇌: 감지 → (필요할 때만) 전역 재계획 → 지역 회피 → 안전 정지 → 도킹.

    nav = Navigator("fabmover_01", mode="fusion", traffic=tm)
    nav.set_goal((5.065, 4.6, math.pi/2))
    # 매 센서 프레임
    nav.perception.lidar(lidar, pose, ranges, angle_min, angle_inc, t)
    nav.perception.depth(cam, pose, depth_img, t)
    # 10 Hz 제어
    v, w = nav.step(t, pose, v_now, w_now)

상태
  UNDOCK  장비 앞처럼 회전할 자리가 없으면 먼저 직진/후진으로 빠져나옴
  DRIVE   비용장 + 지역 회피로 접근점까지 (장애물 생기면 그 자리에서 우회 경로)
  ALIGN   접근점에서 목표 방향으로 제자리 회전 (회전해도 안전한 자리로 접근점을 잡아 둠)
  DOCK    목표 정차 위치까지 저속 직선 진입 (0.3 m/s)
  YIELD   다른 AMR에게 양보 대기 / RETREAT 교착 풀려고 옆으로 비킴
  ARRIVED 도착
전역 재계획 조건: 목표 바뀜 · 새 동적 장애물(격자 버전 변경) 후 경로가 막힘 · 교통 띠 바뀜 · 1초 주기
"""
from __future__ import annotations

import math
import time

import numpy as np

from .costmap import CostMap
from .local_planner import LocalPlanner, Moving
from .perception import Perception
from .planner import GlobalPlanner, corridor_cost
from .robot_model import RobotModel, load_robot
from .traffic import Shared, TrafficManager, predict


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class Navigator:
    def __init__(self, name: str, mode: str = "fusion", robot: RobotModel | None = None,
                 traffic: TrafficManager | None = None, replan_period=1.0):
        self.name = name
        self.robot = robot or load_robot()
        self.cm = CostMap(robot_height=self.robot.height)
        self.perception = Perception(self.robot, mode, self.cm)
        self.gp = GlobalPlanner(self.cm, r_hard=self.robot.half_w + 0.10)
        self.lp = LocalPlanner(self.robot, self.cm, self.gp)
        self.traffic = traffic
        self.replan_period = replan_period
        self.state = "IDLE"
        self.goal = None
        self.approach = None
        self.plan: list = []
        self.last_plan_t = -1e9
        self.plan_version = -1
        self.corr_key = None
        self.hot = False
        self.loaded = False
        self.stats = {"replans": 0, "plan_ms": [], "step_ms": [], "estops": 0, "yield_s": 0.0, "blocked_s": 0.0}
        self.retreat_goal = None
        self.t_last = None
        self.info = {}
        self.undock_dir = None

    # ---- 목표 -----------------------------------------------------------------
    def set_goal(self, goal, hot=False, loaded=False):
        self.goal = tuple(goal)
        self.hot, self.loaded = hot, loaded
        self.approach = self._approach_point(goal)
        self.state = "UNDOCK"
        self.undock_dir = None
        self.last_plan_t = -1e9

    def _rot_clear(self, x, y, extra=0.05):
        # 제자리 회전 원 안에 장애물이 없어야 (정적 + 지금 아는 동적)
        return float(self.cm.dist_at(x, y)) > self.robot.radius_turn + extra

    def _approach_point(self, goal):
        """목표 뒤쪽(진입 방향 반대) 직선 위에서 '제자리 회전해도 안전한' 가장 가까운 점.
        없으면 옆으로 조금 비켜 난 점 (도킹 때 살짝 사선 진입)."""
        gx, gy, gyaw = goal
        c, s = math.cos(gyaw), math.sin(gyaw)
        if self.cm.dist is None:
            self.cm.update(0.0)
        best, bs = None, 1e9
        for off in [0.0, -0.3, 0.3, -0.5, 0.5, -0.8, 0.8, -1.0, 1.0, -1.2, 1.2, -1.5, 1.5]:
            for d in np.arange(1.3, 6.01, 0.1):
                sc = d + 1.5 * abs(off)
                if sc >= bs:
                    break
                x, y = gx - d * c - off * s, gy - d * s + off * c
                if not self._rot_clear(x, y):
                    continue
                # 접근점 → 목표 직선(도킹 길)이 정적 장애물에 안 걸려야
                u = np.linspace(0, 1, 20)
                if (self.cm.dist_at(x + (gx - x) * u, y + (gy - y) * u) < self.robot.half_w + 0.05).any():
                    continue
                best, bs = (float(x), float(y), gyaw), sc
                break
        return best or (gx - 1.5 * c, gy - 1.5 * s, gyaw)

    # ---- 공유 정보 ------------------------------------------------------------
    def shared(self, pose, v) -> Shared:
        rem = 0.0
        pts = [pose[:2]] + list(self.plan[1:])
        for a, b in zip(pts, pts[1:]):
            rem += math.dist(a, b)
        if getattr(self, "holding", False) and self.state == "DRIVE":
            return Shared(self.name, tuple(pose), v, list(self.plan), self.hot, self.loaded, rem, "YIELD")
        st = {"DRIVE": "DRIVE", "UNDOCK": "DRIVE", "APPROACH": "DRIVE", "ALIGN": "DRIVE", "DOCK": "DRIVE", "RETREAT": "DRIVE"}.get(self.state, self.state)
        plan = list(self.plan)
        if self.state in ("DOCK", "ALIGN", "APPROACH") and self.goal:
            plan = [pose[:2], self.goal[:2]]
        return Shared(self.name, tuple(pose), v, plan, self.hot, self.loaded, rem, st)

    # ---- 계획 -----------------------------------------------------------------
    def _target(self):
        if self.state == "RETREAT" and self.retreat_goal:
            return self.retreat_goal
        return self.approach

    def _replan(self, t, pose, force=False):
        target = self._target()
        corr = self.traffic.corridor_of(self.name) if self.traffic else None
        key = None if corr is None else (len(corr), round(float(corr[-1, 0]), 1), round(float(corr[-1, 1]), 1))
        need = force or (t - self.last_plan_t > self.replan_period) or key != self.corr_key
        if not need and self.cm.version != self.plan_version:
            need = self.gp.path_blocked([pose[:2]] + self.plan[1:4], self.robot.half_w + 0.05)
        if not need:
            return False
        t0 = time.perf_counter()
        extra = corridor_cost(self.gp.g, corr, 1.2, 25.0) if corr is not None else None
        # 다른 AMR 지금 자리: 격자에서는 지웠으니(set_mask) 전역 계획에선 비싸게 해서 옆으로 돌아가게
        if self.traffic:
            pts = [self.lp.circles_world(np.array(p)) for p in self.traffic.others_now(self.name)]
            if pts:
                e3 = corridor_cost(self.gp.g, np.concatenate(pts), self.lp.cr + self.robot.half_w + 0.35, 40.0)
                extra = e3 if extra is None else extra + e3
        # 움직이는 장애물이 1.5초 동안 갈 자리도 비싸게 (사람 앞으로 끼어들지 않게, 뒤로 돌아가게)
        mv = [tr for tr in self.perception.tracks if tr.moving]
        if mv:
            pts = np.array([(tr.x + tr.vx * k * 0.25, tr.y + tr.vy * k * 0.25) for tr in mv for k in range(7)])
            e2 = corridor_cost(self.gp.g, pts, 0.9, 6.0)
            extra = e2 if extra is None else extra + e2
        self.gp.plan_field(target[:2], extra)
        self.plan = self.gp.path(pose[:2])
        self.stats["plan_ms"].append((time.perf_counter() - t0) * 1e3)
        self.stats["replans"] += 1
        self.last_plan_t = t
        self.plan_version = self.cm.version
        self.corr_key = key
        return True

    def movers(self):
        return [Moving(tr.x, tr.y, tr.vx, tr.vy, tr.r + 0.05) for tr in self.perception.tracks if tr.moving]

    # ---- 제어 한 번 (10 Hz) ----------------------------------------------------
    def step(self, t, pose, v, w):
        t0 = time.perf_counter()
        dt = 0.1 if self.t_last is None else max(1e-3, t - self.t_last)
        self.t_last = t
        if self.traffic:
            self.cm.set_mask([self.robot.corners(s.pose) for n, s in self.traffic.shared.items() if n != self.name])
        self.perception.update(t)
        out = self._step(t, pose, v, w, dt)
        self.stats["step_ms"].append((time.perf_counter() - t0) * 1e3)
        return out

    def _step(self, t, pose, v, w, dt):
        x, y, th = pose
        st = (x, y, th, v, w)
        movers = self.movers()
        others = self.traffic.others_pred(self.name) if self.traffic else []
        if self.state in ("IDLE", "ARRIVED") or self.goal is None:
            return self.lp._brake(v, w)

        # 안전 정지: 다른 모든 판단보다 먼저 (도킹·정렬은 일부러 장비에 붙는 단계라 동적 장애물만 따로 봄)
        if self.state not in ("DOCK", "ALIGN") and self.lp.protective_stop(st, movers):
            self.stats["estops"] += 1
            self.info = {"estop": True}
            dv = self.robot.e_stop_dec * dt
            return (v - math.copysign(min(abs(v), dv), v), 0.0)

        if self.traffic and self.name in self.traffic.retreat and self.state not in ("RETREAT", "DOCK"):
            self._start_retreat(pose)

        if self.state == "UNDOCK":
            if self.undock_dir is None:
                self.undock_dir, self.undock_from = self._undock_direction(pose), (x, y)
            moved = math.dist((x, y), self.undock_from)
            if self.undock_dir == 0 or self._rot_clear(x, y, 0.0) or moved > 3.0:
                self.state = "DRIVE"
            else:
                vt = 0.4 * self.undock_dir if self.undock_dir > 0 else -self.robot.v_rev
                if self._dock_blocked(pose, 0.8 * self.undock_dir):
                    self.stats["blocked_s"] += dt
                    return self._ramp(v, w, 0.0, 0.0, dt)
                return self._ramp(v, w, vt, 0.0, dt)

        if self.state in ("DRIVE", "RETREAT"):
            target = self._target()
            dist = math.dist((x, y), target[:2])
            if self.state == "RETREAT":
                hi = self.traffic.retreat.get(self.name, (0, None))[1] if self.traffic else None
                if dist < 0.3 or (self.traffic and self.name not in self.traffic.yield_to):
                    self.state = "DRIVE"
                    if self.traffic:
                        self.traffic.retreat_done(self.name)
                    self._replan(t, pose, force=True)
            elif dist < 0.6:
                self.state = "APPROACH"
                return self.lp._brake(v, w)
            self._replan(t, pose)
            # 양보: 다시 짠 경로로도 시간상 겹치면 대기
            if self.traffic and self.state == "DRIVE" and self.name in self.traffic.yield_to:
                me = Shared(self.name, pose, v, self.plan, state="DRIVE")
                mp = predict(me, self.traffic.n, self.traffic.dt, self.robot.v_max, self.robot.acc)
                if self.traffic.must_hold(self.name, mp):
                    self.stats["yield_s"] += dt
                    self.info = {"yield": True}
                    self.holding = True
                    return self._ramp(v, w, 0.0, 0.0, dt, dec=self.robot.acc * 2)
            self.holding = False
            ref = None
            if len(self.plan) >= 2:
                a = self.plan[0]
                b = self.plan[1]
                ref = math.atan2(b[1] - a[1], b[0] - a[0])
            cap = max(0.25, min(self.robot.v_max, math.sqrt(2 * self.robot.acc * max(dist - 0.1, 0.0)) + 0.05))
            # 속도 구역: 움직이는 물체(사람·카트)가 3 m 안이면 0.5 m/s 로 (갑자기 방향 바꿔도 설 수 있게)
            if any(math.hypot(m.x - x, m.y - y) < 3.0 for m in movers):
                cap = min(cap, 0.5)
            (vc, wc), info = self.lp.choose(st, movers, others, ref_heading=ref, v_cap=cap)
            self.info = info
            if info["blocked"]:
                # 피할 궤적이 하나도 없음 = 곧 부딪힘 → 편한 감속(0.3)이 아니라 안전정지 감속으로 바로 선다
                self.stats["blocked_s"] += dt
                if t - self.last_plan_t > 0.3:
                    self._replan(t, pose, force=True)
                return self._ramp(v, w, 0.0, 0.0, dt, dec=self.robot.e_stop_dec)
            return self._ramp(v, w, vc, wc, dt)

        if self.state == "APPROACH":
            # 접근점까지 마지막 수십 cm: 방향 맞추고 저속 직진 (DWA 가 옆걸음 못 해서 맴도는 것 방지)
            ax_, ay_ = self.approach[:2]
            d = math.dist((x, y), (ax_, ay_))
            if d < 0.06:
                self.state = "ALIGN"
                return self.lp._brake(v, w)
            hd = math.atan2(ay_ - y, ax_ - x)
            back = abs(wrap(hd - th)) > math.pi / 2 and d < 0.4
            if back:
                hd = wrap(hd + math.pi)
            err = wrap(hd - th)
            if abs(err) > math.radians(12):
                if abs(v) > 0.03:
                    return self._ramp(v, w, 0.0, 0.0, dt)
                if self._sweep_hits(pose, err):
                    self.stats["blocked_s"] += dt
                    return self.lp._brake(v, w)
                return self._ramp(v, w, 0.0, math.copysign(min(self.robot.w_max, 1.2 * abs(err) + 0.05), err), dt)
            vt = min(0.3, math.sqrt(2 * self.robot.acc * d) + 0.02) * (-1 if back else 1)
            if self._dock_blocked(pose, d * (-1 if back else 1)):
                self.stats["blocked_s"] += dt
                return self.lp._brake(v, w)
            return self._ramp(v, w, vt, 1.5 * err, dt)

        if self.state == "ALIGN":
            err = wrap(self.goal[2] - th)
            if abs(err) < math.radians(3) and abs(w) < 0.05:
                self.state = "DOCK"
                return self.lp._brake(v, w)
            if not self._rot_clear(x, y, -0.05) and self._sweep_hits(pose, err):
                # 회전 자리 침범 → 잠깐 기다리고, 4초 넘게 막히면 돌면서 들어가는 도킹으로 넘어감
                self.stats["blocked_s"] += dt
                self.align_wait = getattr(self, "align_wait", 0.0) + dt
                if self.align_wait > 4.0:
                    self.align_wait = 0.0
                    self.state = "DOCK"
                return self.lp._brake(v, w)
            self.align_wait = 0.0
            wt = math.copysign(min(self.robot.w_max, 1.2 * abs(err) + 0.05), err)
            return self._ramp(v, w, 0.0, wt, dt)

        if self.state == "DOCK":
            gx, gy, gyaw = self.goal
            c, s = math.cos(gyaw), math.sin(gyaw)
            along = (gx - x) * c + (gy - y) * s                 # 목표까지 남은 거리 (진입 방향)
            cross = -(gx - x) * s + (gy - y) * c               # 옆 오차
            if abs(along) < 0.03:
                self.state = "ARRIVED"
                return self.lp._brake(v, w)
            vt = math.copysign(min(0.3, math.sqrt(2 * self.robot.acc * abs(along)) + 0.02), along)
            # 목표 직선 위 앞쪽 점을 따라감(pure pursuit) → 접근점이 옆으로 비켜 있어도 부드럽게 줄에 붙는다
            look = min(0.8, max(0.3, abs(along)))
            px, py = gx - c * max(abs(along) - look, 0.0) * math.copysign(1, along), gy - s * max(abs(along) - look, 0.0) * math.copysign(1, along)
            hd = math.atan2(py - y, px - x)
            if along < 0:
                hd = wrap(hd + math.pi)
            wt = 1.5 * wrap(hd - th) if math.dist((x, y), (gx, gy)) > 0.25 else 1.5 * wrap(gyaw - th) + math.atan2(1.2 * cross, 0.3) * 0.8
            wt = max(-self.robot.w_max, min(self.robot.w_max, wt))
            if self._dock_blocked(pose, along):
                self.stats["blocked_s"] += dt
                return self.lp._brake(v, w)
            return self._ramp(v, w, vt, wt, dt)
        return self.lp._brake(v, w)

    def _undock_direction(self, pose):
        """회전 공간이 없으면 앞/뒤 중 3 m 안에 회전 가능한 자리가 먼저 나오는 쪽 (+1 앞, −1 뒤, 0 필요 없음)."""
        x, y, th = pose
        if self._rot_clear(x, y, 0.0):
            return 0
        if self.gp.field is None or self.gp.goal != self._target()[:2]:
            self.gp.plan_field(self._target()[:2])
        best, bs = 0, 1e9
        for sgn in (1, -1):
            for u in np.arange(0.2, 3.01, 0.1):
                px, py = x + sgn * u * math.cos(th), y + sgn * u * math.sin(th)
                if float(self.cm.dist_at(px, py)) < self.robot.half_w + 0.1:
                    break                                   # 이 방향은 막힘
                if self._rot_clear(px, py, 0.0):
                    sc = u * (1.0 if sgn > 0 else 1.5) + float(self.gp.ctg(px, py))
                    if sc < bs:
                        best, bs = sgn, sc
                    break
        return best

    def _sweep_hits(self, pose, err):
        x, y, th = pose
        angs = th + np.linspace(0, err, 12)
        P = np.stack([np.full(12, x), np.full(12, y), angs], -1)
        C = self.lp.circles_world(P)
        return bool((self.cm.dist_at(C[..., 0], C[..., 1]) - self.lp.cr < 0.03).any())

    def _dock_blocked(self, pose, along):
        x, y, th = pose
        u = np.linspace(0, min(abs(along), 0.8), 8) * math.copysign(1, along)
        P = np.stack([x + u * math.cos(th), y + u * math.sin(th), np.full(8, th)], -1)
        C = self.lp.circles_world(P)
        d = self.cm.dist_at(C[..., 0], C[..., 1]) - self.lp.cr
        # 정적 지도만 보면 장비 바로 앞이라 가깝다 → 동적 장애물만 본다
        dyn = self.cm.dyn if hasattr(self.cm, "dyn") else None
        if dyn is None or not dyn.any():
            return False
        i, j = self.cm.g.idx(C[..., 0], C[..., 1])
        i = np.clip(i, 0, self.cm.g.nx - 1)
        j = np.clip(j, 0, self.cm.g.ny - 1)
        di, dj = np.nonzero(dyn)
        dx, dy = self.cm.g.center(di, dj)
        cc = C.reshape(-1, 2)
        dd = np.hypot(cc[:, 0:1] - dx[None], cc[:, 1:2] - dy[None]).min() - self.lp.cr
        return dd < 0.05

    def _start_retreat(self, pose):
        """옆 빈자리 찾기: 반경 1.5~3 m 원 위 후보 중 상대 띠에서 가장 멀고 회전 가능한 곳."""
        x, y, th = pose
        corr = self.traffic.corridor_of(self.name)
        best, bs = None, -1e9
        for r in (1.5, 2.2, 3.0):
            for a in np.linspace(-math.pi, math.pi, 16, endpoint=False):
                px, py = x + r * math.cos(a), y + r * math.sin(a)
                cl = float(self.cm.dist_at(px, py))
                if cl < self.robot.half_w + 0.3:
                    continue
                dc = float(np.min(np.hypot(corr[:, 0] - px, corr[:, 1] - py))) if corr is not None else 3.0
                sc = min(dc, 3.0) * 2 + min(cl, 1.5) - 0.3 * r
                if sc > bs:
                    best, bs = (px, py, th), sc
        if best is not None:
            self.retreat_goal = best
            self.state = "RETREAT"
            self.last_plan_t = -1e9

    def _ramp(self, v, w, vt, wt, dt, dec=None):
        a = self.robot.acc if dec is None else dec
        v2 = v + max(-a * dt, min(a * dt, vt - v))
        w2 = w + max(-self.robot.acc_w * dt, min(self.robot.acc_w * dt, wt - w))
        return v2, w2
