"""지역 회피: 속도 후보 수백 개를 3초 앞까지 한꺼번에 굴려 보고(벡터 연산) 가장 좋은 것 하나 고르기 (DWA 계열).

후보 하나 = 목표 (v, w). 실제 가감속 한계(0.3 m/s², 각가속)를 지키며 그 속도로 다가가는 궤적을 만든다.
각 궤적에서
  ✗ 버림: 몸(원 6개)이 정적·동적 장애물 거리장에 닿음 / 움직이는 장애물(사람·카트)의 예측 위치와 겹침 /
          다른 AMR의 예측 궤적(공유된 계획 경로)과 같은 시각에 겹침
  점수  : 목표까지 남은 비용 감소(전역 비용장) + 속도 − 장애물 근접 − 방향 오차
모든 후보가 막히면 → 최대 감속(정지), 정지 상태에서도 막히면 후진·제자리 회전 후보까지 본다.

안전 정지(보호 필드)는 이것과 따로: 지금 속도로 멈추는 데 필요한 거리 안에 장애물이 있으면
DWA 결과와 상관없이 안전정지 감속(1.25 m/s²)으로 바로 멈춘다 → '빠르게 인지 → 즉시 감속'.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import os

import numpy as np

from .costmap import CostMap
from .planner import GlobalPlanner
from .robot_model import RobotModel


RECT_PEOPLE = os.environ.get("FBR_RECT_PEOPLE", "1") == "1"   # 서 있는 사람은 차체 외곽 둘레로 거리 계산


@dataclass
class Moving:
    """움직이는 장애물(추적 결과) 또는 다른 AMR의 예측."""
    x: float
    y: float
    vx: float
    vy: float
    r: float


class LocalPlanner:
    def __init__(self, robot: RobotModel, cm: CostMap, gp: GlobalPlanner, horizon=3.0, dt=0.15,
                 nv=9, nw=15, margin=0.06):
        self.r, self.cm, self.gp = robot, cm, gp
        self.T, self.dt = horizon, dt
        self.n = int(round(horizon / dt))
        self.nv, self.nw = nv, nw
        self.margin = margin
        self.cx, self.cr = robot.circles
        self.w_prog, self.w_speed, self.w_clear, self.w_head = 1.0, 0.25, 0.35, 0.25
        self.last_best = None
        # AMR 끼리는 일반 장애물보다 넓게 띄운다(외곽 원 간격 0.06+0.30 m). 판정 기준(0.3 m)보다 여유 있게.
        # 긴 차체가 돌면서 뒤쪽이 쓸고 가는 자리까지 궤적 전체로 본다.
        self.amr_extra = 0.30
        # 실제 외곽 사각형 둘레 점 (원 6개 근사는 앞뒤 끝에서 0.25 m 부풀어 있어 정차칸 근처에서 '이미 닿음'으로 봄)
        xs = np.linspace(robot.x_min, robot.x_max, 13)
        ys = np.linspace(-robot.half_w, robot.half_w, 6)
        self.rect = np.array([(x, sy * robot.half_w) for x in xs for sy in (-1, 1)]
                             + [(ex, y) for ex in (robot.x_min, robot.x_max) for y in ys[1:-1]])

    def _rollout(self, state, targets):
        """state=(x,y,th,v,w), targets=(N,2) → poses (N, n, 3), vels (N, n, 2)."""
        x, y, th, v, w = state
        N = len(targets)
        P = np.empty((N, self.n, 3))
        V = np.empty((N, self.n, 2))
        xs = np.full(N, x)
        ys = np.full(N, y)
        ts = np.full(N, th)
        vs = np.full(N, v)
        ws = np.full(N, w)
        dv = self.r.acc * self.dt
        dw = self.r.acc_w * self.dt
        for k in range(self.n):
            vs = vs + np.clip(targets[:, 0] - vs, -dv, dv)
            ws = ws + np.clip(targets[:, 1] - ws, -dw, dw)
            mid = ts + ws * self.dt / 2
            xs = xs + vs * np.cos(mid) * self.dt
            ys = ys + vs * np.sin(mid) * self.dt
            ts = ts + ws * self.dt
            P[:, k, 0], P[:, k, 1], P[:, k, 2] = xs, ys, ts
            V[:, k, 0], V[:, k, 1] = vs, ws
        return P, V

    def rect_world(self, P):
        """(..., 3) 자세 → (..., K, 2) 외곽 사각형 둘레 점."""
        c, s = np.cos(P[..., 2:3]), np.sin(P[..., 2:3])
        lx, ly = self.rect[:, 0], self.rect[:, 1]
        return np.stack([P[..., 0:1] + c * lx - s * ly, P[..., 1:2] + s * lx + c * ly], axis=-1)

    def circles_world(self, P):
        """(..., 3) 자세 → (..., 6, 2) 원 중심."""
        c, s = np.cos(P[..., 2:3]), np.sin(P[..., 2:3])
        return np.stack([P[..., 0:1] + c * self.cx, P[..., 1:2] + s * self.cx], axis=-1)

    def choose(self, state, movers: list[Moving] = (), others: list[np.ndarray] = (),
               ref_heading: float | None = None, v_cap: float | None = None, allow_reverse=True,
               escape_mode=False):
        """others: 다른 AMR 예측 자세 배열 [(n, 3)], 같은 시간 간격 dt.
        반환 ((목표 v, 목표 w), info)."""
        x, y, th, v, w = state
        vmax = self.r.v_max if v_cap is None else min(v_cap, self.r.v_max)
        vlo = -self.r.v_rev if allow_reverse else 0.0
        vt = np.unique(np.concatenate([np.linspace(vlo, vmax, self.nv), [0.0, vmax * 0.5]]))
        wt = np.linspace(-self.r.w_max, self.r.w_max, self.nw)
        T = np.array(np.meshgrid(vt, wt, indexing="ij")).reshape(2, -1).T
        P, V = self._rollout(state, T)
        C = self.circles_world(P)                                   # (N, n, 6, 2)
        d = self.cm.dist_at(C[..., 0], C[..., 1]) - self.cr          # (N, n, 6)
        dmin_t = d.min(axis=2)                                       # (N, n)
        # 움직이는 장애물: 시각 k 의 예측 위치와 원 거리
        tk = (np.arange(self.n) + 1) * self.dt
        for m in movers:
            ox = m.x + m.vx * tk
            oy = m.y + m.vy * tk
            dd = np.hypot(C[..., 0] - ox[None, :, None], C[..., 1] - oy[None, :, None]) - self.cr - m.r
            dmin_t = np.minimum(dmin_t, dd.min(axis=2))
        # 서 있는 사람: 원 근사는 차체 사각형 모서리(특히 돌 때 휘는 뒤끝, 랙 포함 1.77 m)를 0.1 m 쯤 덜 봄 →
        # 외곽 둘레 점으로 다시 잼 (dual 시드 1: 도킹에서 나오며 돌 때 뒤끝이 서 있는 작업자 0.16 m 까지, 2026-12-15)
        still = [m for m in movers if abs(m.vx) + abs(m.vy) < 1e-6]
        if still and RECT_PEOPLE:
            R = self.rect_world(P)                                      # (N, n, K, 2)
            for m in still:
                near = (np.abs(P[:, 0, 0] - m.x) < 3.0) & (np.abs(P[:, 0, 1] - m.y) < 3.0)
                if not near.any():
                    continue
                dd = np.hypot(R[..., 0] - m.x, R[..., 1] - m.y).min(axis=2) - m.r
                dmin_t = np.minimum(dmin_t, dd)
        # 다른 AMR: 원 6개 vs 원 6개. 그 시각 속도로 '안전정지해도 더 가는 거리'만큼 더 띄운다
        # (마지막 충돌 방지가 요구하는 간격과 맞춤 — 안 맞추면 지역 회피가 0.36 m 로 스치려다 급정지)
        vstop = V[:, :, 0] ** 2 / (2 * self.r.e_stop_dec) + np.abs(V[:, :, 0]) * 0.1
        for o in others:
            oc = self.circles_world(o[: self.n])                     # (n, 4, 2)
            dd = np.linalg.norm(C[:, :, :, None, :] - oc[None, :, None, :, :], axis=-1) - 2 * self.cr
            dmin_t = np.minimum(dmin_t, dd.min(axis=(2, 3)) - self.amr_extra - vstop)
        hit = dmin_t < self.margin
        # 끝 속도로 멈추는 데 필요한 거리까지 비어 있어야 '허용 속도'
        first_hit = np.where(hit.any(1), hit.argmax(1), self.n)
        valid = first_hit == self.n
        # 이미 너무 붙어 있으면(시작부터 걸림: 벽·다른 AMR) 더 나빠지지 않고 멀어지는 후보는 허용 → 빠져나오기
        pen = dmin_t[:, 0] < self.margin
        if pen.any():
            escape = pen & (dmin_t.min(1) >= dmin_t[:, 0] - 0.01) & (dmin_t[:, -1] > dmin_t[:, 0] + 0.03)
            valid = valid | escape
        end = P[:, -1, :]
        ctg0 = float(self.gp.ctg(x, y))
        ctg = self.gp.ctg(end[:, 0], end[:, 1])
        prog = ctg0 - ctg
        clear = np.clip(dmin_t.min(1), 0.01, 2.0)
        score = (self.w_prog * prog + self.w_speed * V[:, -1, 0] - self.w_clear * (1.0 / clear) * 0.1)
        dh = np.zeros(len(T))
        if ref_heading is not None:
            dh = np.abs((end[:, 2] - ref_heading + math.pi) % (2 * math.pi) - math.pi)
            score -= self.w_head * dh
        if escape_mode:
            # 탈출: 제자리(0 속도)가 최선인 지역 최소점에서 빠져나오기. 몸 둘레 여유가 늘고 방향이 맞아지는 쪽,
            # 후진 벌점 없음, 거의 안 움직이는 후보는 제외.
            # 이미 여유(margin) 안에 끼어 있으면 3초 궤적은 전부 '막힘'이 된다 → 앞 1초만 보고
            # 지금보다 나빠지지 않는(그리고 닿지 않는) 후보를 허용 (테이블 다리 옆에 끼어 영원히 서 있던 문제)
            ks = min(7, self.n)
            short = dmin_t[:, :ks].min(1)
            valid = valid | ((short >= np.minimum(dmin_t[:, 0], self.margin) - 0.005) & (short > 0.0))
            gain = np.clip(dmin_t[:, ks - 1], 0.0, 1.0) - np.clip(dmin_t[:, 0], 0.0, 1.0)
            score = 2.0 * gain + 0.3 * prog
            score -= 0.15 * dh
            score = np.where(np.abs(T[:, 0]) < 0.03, -np.inf, score)
        else:
            score = np.where(T[:, 0] < 0, score - 0.3, score)        # 후진은 꼭 필요할 때만
        info = {"n": len(T), "valid": int(valid.sum()), "dmin": float(dmin_t[:, 0].min())}
        if not valid.any():
            # 막힘: 그 자리 정지 (가장 늦게 부딪히는 후보 중 정지 쪽)
            info["blocked"] = True
            return (0.0, 0.0), info
        k = int(np.argmax(np.where(valid, score, -np.inf)))
        self.last_best = P[k]
        info["blocked"] = False
        info["ttc"] = float(first_hit[k] * self.dt)
        return (float(T[k, 0]), float(T[k, 1])), info   # 목표 속도 (가감속은 호출 쪽에서)

    def _brake(self, v, w):
        dv = self.r.acc * self.dt
        dw = self.r.acc_w * self.dt
        return (v - math.copysign(min(abs(v), dv), v), w - math.copysign(min(abs(w), dw), w))

    # ---- 보호 필드 (안전 정지) -------------------------------------------------
    def protective_stop(self, state, movers: list[Moving] = (), latency=0.1) -> bool:
        """지금 속도·회전 그대로 '안전정지 감속으로 멈출 때까지' 쓸고 갈 자리에 장애물이 있으면 True."""
        x, y, th, v, w = state
        if abs(v) < 0.05:
            return False
        s = v * v / (2 * self.r.e_stop_dec) + abs(v) * latency + 0.08
        n = max(2, int(s / 0.05))
        u = np.linspace(0, s, n)
        tt = u / max(abs(v), 1e-3)
        ths = th + w * tt
        xs = x + math.copysign(1, v) * u * np.cos(ths)
        ys = y + math.copysign(1, v) * u * np.sin(ths)
        P = np.stack([xs, ys, ths], -1)
        C = self.circles_world(P)
        # 지도(정적+감지 칸): 실제 외곽 사각형으로, 지금보다 '더 가까워지며' 닿을 때만 (이미 붙어 서 있는
        # 정차칸 근처에서 0.07 m/s 로 움직일 때마다 급정지하던 문제 — 원 근사의 끝 부풀림 때문)
        R = self.rect_world(P)
        dr = self.cm.dist_at(R[..., 0], R[..., 1]).min(axis=1)
        if dr.min() < 0.03 and dr.min() < dr[0] - 0.005:
            return True
        C0 = self.circles_world(np.array([x, y, th]))[None]               # 그 자리에 바로 선다면
        for m in movers:
            mx, my = m.x + m.vx * tt[:, None], m.y + m.vy * tt[:, None]
            dd = np.hypot(C[..., 0] - mx, C[..., 1] - my) - self.cr - m.r
            if not (dd < 0.02).any():
                continue
            # 서 있어도 똑같이 닿는다면(사람이 옆·뒤에서 몸으로 걸어 들어옴) 급정지는 도움이 안 되고
            # 오히려 그 사람 길에 몸을 세워 둔다 → 그런 물체는 안전정지 사유에서 뺀다 (지역 회피가 계속 본다)
            ds = np.hypot(C0[..., 0] - mx, C0[..., 1] - my) - self.cr - m.r
            if dd.min() < ds.min() - 0.02:
                return True
        return False
