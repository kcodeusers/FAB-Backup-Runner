"""규칙 기반 작업자 모델 + 가끔 나타나는 카트·트레이 (학습 없음, 시드로 재현).

작업자 상태기계
  WALK     장비·스토커·선반 앞 중 무작위 목적지로 통로를 따라 걷는다 (0.6~1.2 m/s, 정적 지도 위 A*).
           AMR 몸에 닿게 되면 멈춰 기다리고, 2 s 넘게 막히면 AMR 을 장애물로 넣어 길을 다시 찾는다.
  INSPECT  목적지에서 20 s~2 min 머물며 가끔 좌우로 조금씩 움직인다.
           AMR 정차칸을 막고 서 있고 근처에서 AMR 이 기다리면(10 s) 일찍 비켜 준다 (현장 작업자처럼).
→ 두 명이면 '둘 다 머무름', '둘 다 걸음(서로 다른 방향에서 AMR 경로를 가로지름)', '섞임'이 자연스럽게 생긴다.

ClutterManager: 몇 분마다 카트/트레이를 빈 바닥 무작위 위치에 놓았다가 몇 분 뒤 치운다
(정차칸·AMR·작업자에서 떨어진 곳, 놓은 뒤에도 모든 정차칸에 갈 길이 남는 경우만).

움직이는 물체 인터페이스는 avoid_world.Mover 와 같다 (parts, boxes(t), origin(t), name, t_on, t_off)
+ update(t, robot_poses) 를 매 프레임 불러 준다 (NavFleet.tick).
"""
from __future__ import annotations

import heapq
import math
import os

import numpy as np
from scipy import ndimage

from fbr_nav.costmap import load_static
from fbr_nav.robot_model import load_robot
from sim.avoid_world import Box, Mover, World

RES = 0.1
PERSON_R = 0.3        # 사람 반지름(경로 계획 팽창)


class StaticGrid:
    """사람 경로용 정적 격자 (높이 0.3 m 넘는 정적 상자만)."""

    _cache = None

    @classmethod
    def get(cls):
        if cls._cache is None:
            cls._cache = cls()
        return cls._cache

    def __init__(self):
        bounds, boxes = load_static()
        self.x0, self.y0, x1, y1 = bounds
        self.W = int(round((x1 - self.x0) / RES))
        self.H = int(round((y1 - self.y0) / RES))
        occ = np.zeros((self.W, self.H), bool)
        self.boxes = [b for b in boxes if b["max"][2] > 0.3]
        for b in self.boxes:
            i0, j0 = self.idx(b["min"][0], b["min"][1])
            i1, j1 = self.idx(b["max"][0], b["max"][1])
            occ[max(i0, 0):i1 + 1, max(j0, 0):j1 + 1] = True
        occ[0, :] = occ[-1, :] = occ[:, 0] = occ[:, -1] = True
        self.occ = occ
        self.dist = ndimage.distance_transform_edt(~occ) * RES

    def idx(self, x, y):
        return int((x - self.x0) / RES), int((y - self.y0) / RES)

    def center(self, i, j):
        return self.x0 + (i + 0.5) * RES, self.y0 + (j + 0.5) * RES

    def free(self, x, y, r=PERSON_R):
        i, j = self.idx(x, y)
        return 0 <= i < self.W and 0 <= j < self.H and self.dist[i, j] > r


def rect_mask(shape, grid: StaticGrid, corners, pad):
    """회전 사각형(꼭짓점 4개) + pad 를 격자 마스크로."""
    c = np.asarray(corners)
    lo, hi = c.min(0) - pad, c.max(0) + pad
    i0, j0 = grid.idx(*lo)
    i1, j1 = grid.idx(*hi)
    i0, j0, i1, j1 = max(i0, 0), max(j0, 0), min(i1 + 1, shape[0]), min(j1 + 1, shape[1])
    m = np.zeros(shape, bool)
    if i0 >= i1 or j0 >= j1:
        return m
    I, J = np.mgrid[i0:i1, j0:j1]
    X, Y = grid.x0 + (I + 0.5) * RES, grid.y0 + (J + 0.5) * RES
    ctr = c.mean(0)
    ax = c[0] - c[3] if np.linalg.norm(c[0] - c[3]) > 1e-6 else c[1] - c[2]
    ex = c[0] - c[1]
    ux = ax / np.linalg.norm(ax)
    uy = ex / max(np.linalg.norm(ex), 1e-6)
    hx, hy = np.linalg.norm(ax) / 2, np.linalg.norm(ex) / 2
    lx = np.abs((X - ctr[0]) * ux[0] + (Y - ctr[1]) * ux[1])
    ly = np.abs((X - ctr[0]) * uy[0] + (Y - ctr[1]) * uy[1])
    m[i0:i1, j0:j1] = (lx <= hx + pad) & (ly <= hy + pad)
    return m


def astar(grid: StaticGrid, start, goal, extra_block=None, r=PERSON_R):
    """8방향 A*. 반환: 단순화한 경유점 [(x,y),...] (없으면 None)."""
    blocked = grid.dist <= r
    if extra_block is not None:
        blocked = blocked | extra_block
    si, sj = grid.idx(*start)
    gi, gj = grid.idx(*goal)
    W, H = grid.W, grid.H
    if not (0 <= gi < W and 0 <= gj < H) or blocked[gi, gj]:
        return None
    blocked = blocked.copy()
    blocked[max(si - 3, 0):si + 4, max(sj - 3, 0):sj + 4] &= grid.dist[max(si - 3, 0):si + 4, max(sj - 3, 0):sj + 4] > 0.15
    g = np.full((W, H), np.inf)
    prev = -np.ones((W, H), np.int64)
    g[si, sj] = 0
    pq = [(0.0, si, sj)]
    nb = [(1, 0, 1), (-1, 0, 1), (0, 1, 1), (0, -1, 1), (1, 1, 1.414), (1, -1, 1.414), (-1, 1, 1.414), (-1, -1, 1.414)]
    while pq:
        f, i, j = heapq.heappop(pq)
        if (i, j) == (gi, gj):
            break
        gc = g[i, j]
        if f - math.hypot(i - gi, j - gj) > gc + 1e-9:
            continue
        for di, dj, c in nb:
            a, b = i + di, j + dj
            if 0 <= a < W and 0 <= b < H and not blocked[a, b]:
                # 벽에 바짝 붙지 않게 (사람은 통로 가운데로)
                ng = gc + c * (1.0 + 0.6 * max(0.0, 0.8 - grid.dist[a, b]))
                if ng < g[a, b]:
                    g[a, b] = ng
                    prev[a, b] = i * H + j
                    heapq.heappush(pq, (ng + math.hypot(a - gi, b - gj), a, b))
    if not np.isfinite(g[gi, gj]):
        return None
    cells = []
    k = gi * H + gj
    while k >= 0:
        i, j = divmod(int(k), H)
        cells.append(grid.center(i, j))
        if (i, j) == (si, sj):
            break
        k = prev[i, j]
    cells.reverse()
    cells[0] = tuple(start)
    cells[-1] = tuple(goal)
    # 시야 단순화
    out = [cells[0]]
    k = 0
    while k < len(cells) - 1:
        n = len(cells) - 1
        while n > k + 1 and not _los(blocked, grid, cells[k], cells[n]):
            n -= 1
        out.append(cells[n])
        k = n
    return out


def _los(blocked, grid, a, b):
    n = max(2, int(math.dist(a, b) / (RES * 0.5)))
    for u in np.linspace(0, 1, n):
        i, j = grid.idx(a[0] + (b[0] - a[0]) * u, a[1] + (b[1] - a[1]) * u)
        if blocked[i, j]:
            return False
    return True


def stop_footprints(robot=None):
    """AMR 정차칸 몸 자리 (정차 자세의 외곽 꼭짓점)."""
    from fbr_nav.site import profile
    if profile() == "dual":
        from isaac_control.dual_site import DualSite
        robot = robot or load_robot()
        return {k: robot.corners((st.dock[0], st.dock[1], math.radians(st.dock[2])))
                for k, st in DualSite().stops.items()}
    from isaac_control.practice_map import PracticeMap
    pm = PracticeMap()
    robot = robot or load_robot()
    out = {}
    for s in pm.stops:
        x, y, yaw = pm.pose(s)
        out[s] = robot.corners((x, y, math.radians(yaw)))
    return out


def work_spots_dual(grid: StaticGrid, foot):
    """dual 맵: 장비 · 선반 · 스토커 상자의 네 면 앞 0.4 m 중, 빈 바닥이고 AMR 정차칸(몸 자리)에서 2.5 m 안인 곳
    (설비 뒤 · 두 섹터 사이 장비 벽 틈처럼 AMR 이 안 가는 곳은 빼고, 작업자가 실제로 일하는 면만)."""
    cen = {s: np.asarray(c).mean(0) for s, c in foot.items()}
    spots = []
    for b in grid.boxes:
        n = b["name"]
        if not n.startswith(("Tools/", "Shelves/", "Stocker/Body")):
            continue
        (x0, y0), (x1, y1) = b["min"][:2], b["max"][:2]
        faces = [(x1 + 0.4, y) for y in np.arange(y0 - 0.2, y1 + 0.21, 0.3)] + \
                [(x0 - 0.4, y) for y in np.arange(y0 - 0.2, y1 + 0.21, 0.3)] + \
                [(x, y1 + 0.4) for x in np.arange(x0 - 0.2, x1 + 0.21, 0.3)] + \
                [(x, y0 - 0.4) for x in np.arange(x0 - 0.2, x1 + 0.21, 0.3)]
        for p in faces:
            if not grid.free(*p, 0.25):
                continue
            if min(math.dist(p, c) for c in cen.values()) > 2.5:
                continue
            blk = None
            for s, c in foot.items():
                if rect_mask(grid.occ.shape, grid, c, 0.3)[grid.idx(*p)]:
                    blk = s
                    break
            spots.append((tuple(map(float, p)), blk))
    return spots


def work_spots(grid: StaticGrid, foot):
    """작업자가 머무는 자리: 장비·선반·스토커 면 앞 0.4 m. (자리, 막는 정차칸 or None)"""
    from fbr_nav.site import profile
    if profile() == "dual":
        return work_spots_dual(grid, foot)
    spots = []
    for b in grid.boxes:
        n = b["name"]
        if not n.startswith(("Tools/", "Shelves/", "Stocker/Body")):
            continue
        (x0, y0), (x1, y1) = b["min"][:2], b["max"][:2]
        faces = []
        if n.startswith("Tools/"):
            faces = [((x1 + 0.4, y), ) for y in np.arange(y0 - 0.2, y1 + 0.21, 0.3)]
        elif n.startswith("Shelves/E") or n.startswith("Stocker"):
            faces = [((x0 - 0.4, y), ) for y in np.arange(y0 - 0.2, y1 + 0.21, 0.3)]
        elif n.startswith("Shelves/N"):
            faces = [((x, y0 - 0.4), ) for x in np.arange(x0 - 0.2, x1 + 0.21, 0.3)]
        for (p,) in faces:
            if not grid.free(*p, 0.25):
                continue
            blk = None
            for s, c in foot.items():
                if rect_mask(grid.occ.shape, grid, c, 0.3)[grid.idx(*p)]:
                    blk = s
                    break
            spots.append((tuple(map(float, p)), blk))
    return spots


class Worker(Mover):
    def __init__(self, name, rng: np.random.Generator, start=None, robot=None, spots=None, block_prob=0.15):
        super().__init__([Box(0, 0, 0.0, 0.25, 0.2, 0.0, 1.75)], [(0.0, 0.0)], 0.0, 0.0, name=name)
        self.rng = rng
        self.grid = StaticGrid.get()
        self.robot = robot or load_robot()
        self.spots = spots
        self.block_prob = block_prob
        self.pos = np.array(start if start is not None else self._pick()[0], float)
        self.heading = 0.0
        self.mode = "INSPECT"
        self.until = float(rng.uniform(2.0, 30.0))
        self.anchor = self.pos.copy()
        self.wp: list = []
        self.speed = 1.0
        self.blocked_s = 0.0
        self.wait_amr_s = 0.0
        self.spot_block = None
        self.t_last = None
        self.shuffle_to = None
        self.next_shuffle = 0.0
        self.log: list = []            # (t, 사건)

    # Mover 인터페이스 ----------------------------------------------------------
    def origin(self, t):
        return float(self.pos[0]), float(self.pos[1])

    def boxes(self, t):
        p = self.parts[0]
        return [Box(self.pos[0], self.pos[1], self.heading, p.hx, p.hy, p.z0, p.z1, self.name, "dyn")]

    # 상태기계 ------------------------------------------------------------------
    def _pick(self):
        cand = [s for s in self.spots if s[1] is None]
        blk = [s for s in self.spots if s[1] is not None]
        pool = blk if (blk and self.rng.random() < self.block_prob) or not cand else cand
        for _ in range(20):
            s = pool[int(self.rng.integers(len(pool)))]
            if not hasattr(self, "pos") or math.dist(s[0], self.pos) > 2.0:
                return s
        return s

    def _rbox(self, p):
        r = self.robot
        x, y, th = p
        cxl = 0.5 * (r.x_min + r.x_max)
        return Box(x + math.cos(th) * cxl, y + math.sin(th) * cxl, th, (r.x_max - r.x_min) / 2, r.half_w, 0.0,
                   r.height, "amr", "robot")

    INATTENTIVE_P = float(os.environ.get("FBR_WORKER_INATT", "0.1"))   # AMR 신경 안 쓰고 걷는 확률 (시험용 덮어쓰기)
    STEP_IN_GAP = float(os.environ.get("FBR_WORKER_GAP", "0.5"))   # 움직이는 AMR 앞에서 멈추는 여유 (0.5 유지, 2026-12-16 형님 결정)

    def _amr_vel(self, poses):
        """AMR 속도 추정 (직전 프레임 자세와 비교). {이름: (v, w)}"""
        prev, out = getattr(self, "_amr_prev", None), {}
        if prev is not None and self._amr_dt > 1e-3:
            for n, p in poses.items():
                q = prev.get(n)
                if q is None:
                    continue
                d = math.hypot(p[0] - q[0], p[1] - q[1])
                fwd = math.cos(p[2]) * (p[0] - q[0]) + math.sin(p[2]) * (p[1] - q[1])
                out[n] = (math.copysign(d, fwd) / self._amr_dt,
                          math.atan2(math.sin(p[2] - q[2]), math.cos(p[2] - q[2])) / self._amr_dt)
        return out

    # 작업자도 AMR 앞에서 서지 않고 옆으로 비켜 지나감 (실험, FBR_WORKER_DODGE=1). 서로 반씩 피함(ORCA 개념, REFERENCES.md)
    DODGE = os.environ.get("FBR_WORKER_DODGE", "1" if os.environ.get("FBR_MAP") == "dual" else "0") == "1"   # dual 기본 켬 (12-16)

    def _dodge_step(self, u, step, poses, vel):
        """AMR 1 s 앞 자리를 피하는 옆 · 대각 반걸음. AMR 이 왼쪽에 있으면 오른쪽부터."""
        near = min(poses.values(), key=lambda p: math.hypot(p[0] - self.pos[0], p[1] - self.pos[1]))
        cross = u[0] * (near[1] - self.pos[1]) - u[1] * (near[0] - self.pos[0])
        first = -1 if cross > 0 else 1
        for k in (1, 0.5, 1.5):
            for sgn in (first, -first):
                a = sgn * k * math.pi / 2
                c, s_ = math.cos(a), math.sin(a)
                dv = np.array([c * u[0] - s_ * u[1], s_ * u[0] + c * u[1]])
                cand = self.pos + dv * step
                if not self.grid.free(float(cand[0]), float(cand[1]), 0.25):
                    continue
                if self._steps_into_moving_amr(cand, poses, vel) or self._hits_amr(cand, poses):
                    continue
                return cand
        return None

    def _steps_into_moving_amr(self, xy, poses, vel):
        """한 걸음이 움직이는 AMR 의 1 s 안 지나갈 자리(STEP_IN_GAP 여유)로 다가가면 True — 보통 사람은 멈춰 기다린다."""
        me = Box(xy[0], xy[1], self.heading, 0.25, 0.2, 0.0, 1.75)
        cur = Box(self.pos[0], self.pos[1], self.parts[0].yaw, 0.25, 0.2, 0.0, 1.75)
        for n, p in poses.items():
            v, w = vel.get(n, (0.0, 0.0))
            if abs(v) < 0.02 and abs(w) < 0.1:          # 도킹 후진 0.04 m/s 도 움직이는 AMR (14회차: 후진 중인 AMR 뒤 도킹 칸으로 걸어 들어가 갇힘)
                continue
            for tk in (0.0, 0.5, 1.0):
                th = p[2] + w * tk
                q = (p[0] + v * tk * math.cos(p[2] + w * tk / 2), p[1] + v * tk * math.sin(p[2] + w * tk / 2), th)
                rb = self._rbox(q)
                cn, cc = World.clearance(World, me, rb), World.clearance(World, cur, rb)
                if cn < self.STEP_IN_GAP and cn < cc + 1e-4:
                    return True
        return False

    def _hits_amr(self, xy, poses, pad=0.3):
        """한 걸음 옮긴 자리가 AMR 에 pad 안으로 '더 가까워지면' True (이미 가까우면 멀어지는 걸음은 허용)."""
        me = Box(xy[0], xy[1], self.heading, 0.25, 0.2, 0.0, 1.75)
        # 지금 몸은 실제로 그려진 방향(parts yaw) 기준: 방향만 돌려도 몸이 5 cm 커지며 바로 옆에 선 AMR 에 닿던 문제
        cur = Box(self.pos[0], self.pos[1], self.parts[0].yaw, 0.25, 0.2, 0.0, 1.75)
        for p in poses.values():
            rb = self._rbox(p)
            if not World.overlap(me, rb, pad):
                continue
            c_new, c_cur = World.clearance(World, me, rb), World.clearance(World, cur, rb)
            if c_new < c_cur + 1e-4 or c_new < 0.05:
                return True
        return False

    def _start_walk(self, t, poses):
        spot, blk = self._pick()
        self.spot_block = blk
        self.target = spot
        self.speed = float(self.rng.uniform(0.6, 1.2))
        # 걷기마다 10% 는 '딴 데 보며 걷기': 움직이는 AMR 앞으로도 그냥 들어간다 (AMR 쪽 안전을 따로 확인하려고)
        self.attentive = bool(self.rng.random() >= self.INATTENTIVE_P)
        path = astar(self.grid, tuple(self.pos), spot)
        if path is None:
            self.mode, self.until = "INSPECT", t + 5.0
            return
        self.wp = path[1:]
        self.mode = "WALK"
        self.blocked_s = 0.0
        self.log.append((round(t, 1), f"WALK → ({spot[0]:.1f},{spot[1]:.1f}) {self.speed:.1f} m/s"
                         + (f" [정차칸 {blk} 막음]" if blk else "")))

    def _clear(self, xy):
        i, j = self.grid.idx(float(xy[0]), float(xy[1]))
        return float(self.grid.dist[i, j]) if 0 <= i < self.grid.W and 0 <= j < self.grid.H else 0.0

    def _replan_around(self, poses):
        extra = np.zeros(self.grid.occ.shape, bool)
        for p in poses.values():
            extra |= rect_mask(extra.shape, self.grid, self.robot.corners(p), 0.35)
        path = astar(self.grid, tuple(self.pos), self.target, extra)
        if path:
            self.wp = path[1:]
            return True
        return False

    def _scene(self, t, poses):
        """시험 장면 (환경 변수 FBR_WORKER_SCENE="x,y,초" , 기본 없음): AMR 이 (x, y) 2.5 m 안에 처음 오면
        작업자를 (x, y+1) 에 옮겨 (x, y) 로 걸어 들어가 그 초 동안 비키지 않고 섬 — 도킹 칸 사람 갇힘 확인용.
        True 를 돌려주면 이번 걸음은 장면이 처리함."""
        sc = getattr(self, "_scene_cfg", "unset")
        if sc == "unset":
            v = os.environ.get("FBR_WORKER_SCENE")
            sc = self._scene_cfg = [float(a) for a in v.split(",")] if v and self.name.endswith("0") else None
        if not sc:
            return False
        st = getattr(self, "_scene_state", None)
        x, y, dur = sc
        if st is None:
            if any(math.hypot(p[0] - x, p[1] - y) < 2.5 for p in poses.values()):
                self.pos = np.array([x, y + 1.0])
                self.wp, self.mode, self.until = [(x, y)], "WALK", t + 1e9
                self.speed, self.attentive = 0.5, False
                self._scene_state = "in"
                self.log.append((round(t, 1), f"장면: ({x},{y}) 로 걸어 들어가 {dur:.0f} s 섬"))
            return False
        if st == "in":
            if self.wp:
                d = np.array(self.wp[0]) - self.pos
                L = float(np.linalg.norm(d))
                step = min(L, self.speed * max(0.0, min(0.2, t - (self.t_last or t))))
                self.pos = self.pos + (d / L * step if L > 1e-6 else 0)
                self.heading = math.atan2(d[1], d[0]) if L > 1e-6 else self.heading
                if L - step < 1e-6:
                    self.wp = []
                    self._scene_until = t + dur
                return True
            if t < self._scene_until:
                return True
            self._scene_state = "done"
            self.mode, self.until, self.anchor = "INSPECT", t + 1.0, self.pos.copy()
        return False

    def update(self, t, poses):
        """poses: {이름: (x, y, θ rad)} AMR 자세."""
        if self._scene(t, poses):
            self.t_last = t
            return
        dt = 0.0 if self.t_last is None else max(0.0, min(0.2, t - self.t_last))
        self.t_last = t
        self._amr_dt = dt
        vel = self._amr_vel(poses)
        self._amr_prev = dict(poses)
        if self.mode == "WALK":
            if not self.wp:
                self.mode = "INSPECT"
                self.anchor = self.pos.copy()
                lo, hi = (20.0, 40.0) if self.spot_block else (20.0, 120.0)
                self.until = t + float(self.rng.uniform(lo, hi))
                self.wait_amr_s = 0.0
                self.next_shuffle = t + float(self.rng.uniform(3, 10))
                self.log.append((round(t, 1), f"INSPECT {self.until - t:.0f}s"))
                return
            if getattr(self, "_dodged", False) and not self._steps_into_moving_amr(self.pos, poses, vel):
                self._dodged = False
                if not self._replan_around(poses):
                    path = astar(self.grid, tuple(self.pos), self.target)
                    if path:
                        self.wp = path[1:]
                if not self.wp:
                    return
            goal = np.array(self.wp[0])
            d = goal - self.pos
            L = float(np.linalg.norm(d))
            if L < 1e-6:
                self.wp.pop(0)
                return
            step = min(L, self.speed * dt)
            nxt = self.pos + d / L * step
            if self._clear(nxt) < 0.2 and self._clear(nxt) < self._clear(self.pos) - 1e-3:
                # 장비 · 벽 쪽으로 들어가는 걸음은 하지 않고 길을 다시 짬 (작업자가 장비를 통과해 보이던 문제, 12-16)
                path = astar(self.grid, tuple(self.pos), self.target)
                if path and len(path) > 1:
                    self.wp = path[1:]
                return
            self.heading = math.atan2(d[1], d[0])
            if getattr(self, "attentive", True) and self._steps_into_moving_amr(nxt, poses, vel):
                if self.DODGE:
                    alt = self._dodge_step(d / L, step, poses, vel)
                    if alt is not None:                   # 서지 않고 반걸음 옆으로 비켜 계속 걸음 (다음 걸음은 다시 목표 쪽)
                        if t - getattr(self, "_dodge_last_t", -9.0) > 1.0:
                            print(f"[작업자비킴] t={t:.1f} {self.name} ({self.pos[0]:.1f},{self.pos[1]:.1f})", flush=True)
                        self._dodge_last_t = t
                        self.dodge_total = getattr(self, "dodge_total", 0.0) + dt
                        self.pos = alt
                        self._dodged = True               # 다음 걸음에서 지금 자리부터 길을 다시 짬 (옆으로 비킨 자리에서 직선으로 가다 장비 모서리를 가로지르지 않게)
                        return
                self.wait_total = getattr(self, "wait_total", 0.0) + dt
                # 지나갈 때까지 잠깐 선다. 10 s 넘으면 다른 곳으로 (제자리에서 조금씩 도는 AMR 을 '움직이는 AMR'로 보고
                # 서로 기다림: Isaac 연속 12회차 tool2, 2026-12-15)
                self.yield_s = getattr(self, "yield_s", 0.0) + dt
                if self.yield_s > 10.0:
                    self.yield_s = 0.0
                    self.log.append((round(t, 1), "움직이는 AMR 기다리다 다른 곳으로"))
                    self._start_walk(t, poses)
                    self._replan_around(poses)
                return
            self.yield_s = 0.0
            if self._hits_amr(nxt, poses):
                self.blocked_s += dt
                if self.blocked_s > 2.0 and int((self.blocked_s - dt) / 2.0) != int(self.blocked_s / 2.0):
                    self._replan_around(poses)
                if self.blocked_s > 10.0:
                    # 10 s 넘게 막히면 다른 곳으로 감 (현장 작업자처럼 비켜 줌). 전엔 AMR 옆에서 계속 기다려,
                    # 사람을 보고 도킹을 기다리는 AMR 과 서로 기다림 (Isaac 2차 통합 연속 10회차 tool3, 2026-12-15)
                    self.log.append((round(t, 1), "AMR 에 막혀 다른 곳으로"))
                    self._start_walk(t, poses)
                    self._replan_around(poses)
                return
            self.blocked_s = 0.0
            self.pos = nxt
            self.parts[0].yaw = self.heading
            if step >= L - 1e-9:
                self.wp.pop(0)
            return
        # INSPECT
        # 근처(2 m, 긴 차체 회전 반경 1.25 m + 여유)에 '머뭇거리는' AMR(최근 5 s 동안 0.5 m 도 못 감)이 10 s 넘게 있으면 비켜 준다
        # (도킹·통과를 기다리거나 돌아갈 길을 찾는 AMR — 현장 작업자처럼)
        me = Box(self.pos[0], self.pos[1], 0, 0.25, 0.2, 0, 1.75)
        hist = self.__dict__.setdefault("_amr_hist", {})
        near = False
        for n, p in poses.items():
            h = hist.setdefault(n, [])
            if not h or t - h[-1][0] >= 0.5:
                h.append((t, p[0], p[1]))
                if len(h) > 12:
                    h.pop(0)
            old = next((q for q in h if t - q[0] <= 5.0), h[0])
            lingering = t - h[0][0] >= 4.5 and math.dist(old[1:], p[:2]) < 0.5
            if lingering and World.clearance(World, self._rbox(p), me) < 2.0:
                near = True
        self.wait_amr_s = self.wait_amr_s + dt if near else 0.0
        if t >= self.until or self.wait_amr_s > 10.0:
            if self.wait_amr_s > 10.0:
                self.log.append((round(t, 1), "AMR 기다려서 비켜 줌"))
            self._start_walk(t, poses)
            return
        if t >= self.next_shuffle:            # 좌우로 조금 움직이기
            ang = float(self.rng.uniform(-math.pi, math.pi))
            tgt = self.anchor + 0.3 * np.array([math.cos(ang), math.sin(ang)])
            self.shuffle_to = tgt if self.grid.free(*tgt, 0.25) else None
            self.next_shuffle = t + float(self.rng.uniform(4, 12))
        if self.shuffle_to is not None:
            d = self.shuffle_to - self.pos
            L = float(np.linalg.norm(d))
            if L < 0.02:
                self.shuffle_to = None
            else:
                nxt = self.pos + d / L * min(L, 0.3 * dt)
                if self._clear(nxt) < 0.25 and self._clear(nxt) < self._clear(self.pos) - 1e-3:
                    self.shuffle_to = None          # 장비 · 벽 쪽으로 파고드는 걸음은 안 함 (Isaac 시드 4 22분: 검사 중 작업자가 장비를 통과해 보임, 12-16)
                elif not self._hits_amr(nxt, poses):
                    self.pos = nxt


class ClutterManager(Mover):
    """카트·트레이를 가끔 놓았다 치운다. 자기 자신은 상자가 없고, items 가 실제 장애물."""

    def __init__(self, rng: np.random.Generator, foot, period=(120, 360), dwell=(90, 300), robot=None):
        super().__init__([], [(0.0, 0.0)], name="clutter")
        from sim.avoid_world import cart, tray
        self.rng = rng
        self.grid = StaticGrid.get()
        self.foot = foot
        self.robot = robot or load_robot()
        self.items = [cart(0, 0, 0.0, "cart_a"), cart(0, 0, 0.0, "cart_b"), tray(0, 0, "tray_a")]
        for m in self.items:
            m.t_on, m.t_off = 1e9, 1e9
        self.period, self.dwell = period, dwell
        self.next_t = float(rng.uniform(*period)) * 0.5
        self.log: list = []
        self.workers: list = []
        self.foot_mask = np.zeros(self.grid.occ.shape, bool)
        for c in foot.values():
            self.foot_mask |= rect_mask(self.foot_mask.shape, self.grid, c, 1.4)

    def boxes(self, t):
        return []

    def _reachable(self, extra):
        """AMR 폭으로 팽창한 자유 공간에서 모든 정차칸이 한 덩어리로 이어지는지."""
        free = (self.grid.dist > self.robot.half_w + 0.12) & ~extra
        lab, _ = ndimage.label(free)
        ids = set()
        for c in self.foot.values():
            x, y = np.asarray(c).mean(0)
            i, j = self.grid.idx(x, y)
            win = lab[max(i - 6, 0):i + 7, max(j - 6, 0):j + 7]
            v = win[win > 0]
            if not len(v):
                return False
            ids.add(int(np.bincount(v).argmax()))
        return len(ids) == 1

    def update(self, t, poses):
        for m in self.items:
            if m.t_on <= t and m.t_off <= t and m.t_on < 1e9:
                self.log.append((round(t, 1), f"{m.name} 치움"))
                m.t_on = m.t_off = 1e9
        if t < self.next_t:
            return
        self.next_t = t + float(self.rng.uniform(*self.period))
        idle = [m for m in self.items if m.t_on >= 1e9]
        if not idle:
            return
        m = idle[int(self.rng.integers(len(idle)))]
        for _ in range(60):
            x, y = float(self.rng.uniform(-1.8, 4.6)), float(self.rng.uniform(0.6, 15.4))
            if not self.grid.free(x, y, 0.75) or self.foot_mask[self.grid.idx(x, y)]:
                continue
            if any(math.dist((x, y), p[:2]) < 2.8 for p in poses.values()):
                continue
            if any(math.dist((x, y), w.origin(t)) < 1.2 for w in self.workers):
                continue
            yaw = float(self.rng.uniform(-math.pi, math.pi)) if m.name.startswith("cart") else 0.0
            b = m.parts[0]
            c, s = math.cos(yaw), math.sin(yaw)
            corners = [(x + c * ax - s * ay, y + s * ax + c * ay) for ax, ay in
                       ((b.hx, b.hy), (b.hx, -b.hy), (-b.hx, -b.hy), (-b.hx, b.hy))]
            extra = rect_mask(self.grid.occ.shape, self.grid, corners, 0.0)
            if not self._reachable(extra):
                continue
            b.yaw = yaw
            m.path = [(x, y)]
            m.t_on, m.t_off = t, t + float(self.rng.uniform(*self.dwell))
            self.log.append((round(t, 1), f"{m.name} 놓음 ({x:.1f},{y:.1f}) {m.t_off - t:.0f}s"))
            return


ZONE_X = -7.0      # dual 맵 두 섹터 경계 (x > −7 동쪽)


def zone_of(xy):
    return "east" if xy[0] > ZONE_X else "west"


def make_workers(seed=0, n=2, clutter=True, robot=None, zoned=None):
    """작업자 n 명 + (선택) 카트·트레이 관리자. 반환: movers 목록 (NavFleet/World 에 그대로).
    zoned: 작업자를 구역에 묶음 (dual 맵 기본: 작업자 k 는 동쪽 · 서쪽 번갈아, 구역마다 1명 — 형님 2026-12-15)."""
    from fbr_nav.site import profile
    if zoned is None:
        zoned = profile() == "dual"
    rng = np.random.default_rng(seed)
    robot = robot or load_robot()
    grid = StaticGrid.get()
    foot = stop_footprints(robot)
    spots = work_spots(grid, foot)
    out = []
    for k in range(n):
        mine = spots
        if zoned:
            z = ("east", "west")[k % 2]
            mine = [sp for sp in spots if zone_of(sp[0]) == z]
        w = Worker(f"worker{k}", np.random.default_rng(rng.integers(1 << 31)), None, robot, mine)
        w.zone = z if zoned else None
        out.append(w)
    if clutter:
        cm = ClutterManager(np.random.default_rng(rng.integers(1 << 31)), foot, robot=robot)
        cm.workers = list(out)
        out.append(cm)
        out += cm.items
    return out
