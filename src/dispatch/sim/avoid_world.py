"""장애물 회피 실험용 2.5D 세계: 실습 섹터(USD에서 뽑은 상자) + 새 장애물 + FABMOVER 2대.

Isaac 없이 알고리즘만 빠르게 비교하려고 만든 것. 센서도 같은 장착 위치로 흉내 낸다.
  - 라이다: 0.17 m 높이 평면 광선 (275°, 0.5° 간격, 9 m, 잡음 1 cm)
  - D455: 640x360 을 1/10 로 줄인 64x36 광선, 장착 자세(세로 장착) 그대로, 0.4~6 m, 잡음 z²·0.1%
  - 실제 충돌 판정: 로봇 외곽 상자(z 0~1.405) vs 장애물 상자 (높이 겹침까지 봄)
장애물은 모두 '높이 있는 회전 상자'(OBB). 테이블 = 상판 + 다리 4개.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from fbr_nav.costmap import load_static
from fbr_nav.robot_model import RobotModel


@dataclass
class Box:
    cx: float
    cy: float
    yaw: float
    hx: float
    hy: float
    z0: float
    z1: float
    name: str = ""
    kind: str = "static"


@dataclass
class Mover:
    """움직이거나 특정 시각에 나타나는 장애물 (여러 상자 묶음)."""
    parts: list            # 상대 위치 Box 들 (cx, cy 는 묶음 원점 기준)
    path: list = field(default_factory=list)   # 왕복 경유점
    speed: float = 0.0
    t_on: float = 0.0
    t_off: float = 1e9
    name: str = ""

    def origin(self, t):
        if not self.path or self.speed <= 0:
            return self.path[0] if self.path else (0.0, 0.0)
        pts = list(self.path) + list(self.path[-2:0:-1])     # 왕복
        segs = list(zip(pts, pts[1:] + pts[:1]))
        L = [math.dist(a, b) for a, b in segs]
        s = ((t - self.t_on) * self.speed) % sum(L)
        for (a, b), l in zip(segs, L):
            if s <= l:
                u = s / l if l else 0
                return a[0] + (b[0] - a[0]) * u, a[1] + (b[1] - a[1]) * u
            s -= l
        return pts[0]

    def boxes(self, t):
        if not (self.t_on <= t < self.t_off):
            return []
        ox, oy = self.origin(t)
        return [Box(ox + p.cx, oy + p.cy, p.yaw, p.hx, p.hy, p.z0, p.z1, self.name, "dyn") for p in self.parts]


def cart(x, y, yaw=0.0, name="cart"):          # 운반 카트 1.0 x 0.6, 높이 0.9
    return Mover([Box(0, 0, yaw, 0.5, 0.3, 0.0, 0.9)], [(x, y)], name=name)


def tray(x, y, name="tray"):                    # 바닥에 떨어진 트레이 0.4 x 0.4, 높이 0.12 (라이다 0.17 m 아래)
    return Mover([Box(0, 0, 0.0, 0.2, 0.2, 0.0, 0.12)], [(x, y)], name=name)


def table(x, y, yaw=0.0, w=1.6, d=0.9, h=0.75, name="table"):
    """작업 테이블: 상판(0.70~0.76 m) + 다리 4개. 라이다는 다리 4점만 본다."""
    c, s = math.cos(yaw), math.sin(yaw)
    parts = [Box(0, 0, yaw, w / 2, d / 2, h - 0.06, h)]
    for sx in (-1, 1):
        for sy in (-1, 1):
            lx, ly = sx * (w / 2 - 0.04), sy * (d / 2 - 0.04)
            parts.append(Box(c * lx - s * ly, s * lx + c * ly, yaw, 0.025, 0.025, 0.0, h - 0.06))
    return Mover(parts, [(x, y)], name=name)


def person(path, speed=1.0, t_on=0.0, name="person"):
    return Mover([Box(0, 0, 0.0, 0.25, 0.2, 0.0, 1.75)], path, speed, t_on, name=name)


class World:
    def __init__(self, robot: RobotModel, movers: list[Mover] = (), seed=0, lidar_noise=0.01, depth_noise=0.001,
                 cam_scale=16):
        bounds, boxes = load_static()
        self.bounds = bounds
        self.static = [Box((b["min"][0] + b["max"][0]) / 2, (b["min"][1] + b["max"][1]) / 2, 0.0,
                           (b["max"][0] - b["min"][0]) / 2, (b["max"][1] - b["min"][1]) / 2, b["min"][2], b["max"][2],
                           b["name"]) for b in boxes]
        self.robot = robot
        self.movers = list(movers)
        self.rng = np.random.default_rng(seed)
        self.lidar_noise, self.depth_noise = lidar_noise, depth_noise
        self.cam_scale = cam_scale
        r = robot
        self.robot_box = (0.5 * (r.x_min + r.x_max), r.x_max - 0.5 * (r.x_min + r.x_max), r.half_w, r.height)
        # 광선 방향 미리 계산 (센서 좌표)
        self.lidar_dirs = {}
        for L in r.lidars:
            ang = np.radians(np.arange(-L.fov_deg / 2, L.fov_deg / 2 + 1e-6, L.res_deg))
            self.lidar_dirs[L.name] = ang
        self.cam_rays = {}
        for C in r.cams:
            w, h = C.width // cam_scale, C.height // cam_scale
            K = C.K.copy()
            K[:2] /= cam_scale
            v, u = np.mgrid[0:h, 0:w]
            d = np.stack([(u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], np.ones_like(u, float)], -1)
            self.cam_rays[C.name] = (d.reshape(-1, 3), (h, w), K)

    # ---- 상자 목록 -------------------------------------------------------------
    def robot_box_at(self, pose, name="robot"):
        x, y, th = pose
        cxl, hx, hy, h = self.robot_box
        return Box(x + math.cos(th) * cxl, y + math.sin(th) * cxl, th, hx, hy, 0.0, h, name, "robot")

    def boxes(self, t, robots: dict, exclude=None):
        out = list(self.static) + list(getattr(self, "static_extra", []))
        for m in self.movers:
            out += m.boxes(t)
        for n, p in robots.items():
            if n != exclude:
                out.append(self.robot_box_at(p, n))
        return out

    @staticmethod
    def _arr(boxes):
        return np.array([[b.cx, b.cy, b.yaw, b.hx, b.hy, b.z0, b.z1] for b in boxes]) if boxes else np.zeros((0, 7))

    # ---- 광선 ------------------------------------------------------------------
    @staticmethod
    def _ray_boxes(o, d, B, zfix=None, max_r=20.0):
        """o:(3,) 원점, d:(R,3) 방향(정규화 안 해도 됨, 거리=t*|d|), B:(K,7) → t (R,) 최소 교차."""
        if len(B) == 0:
            return np.full(len(d), np.inf)
        c, s = np.cos(B[:, 2]), np.sin(B[:, 2])
        ox = (o[0] - B[:, 0]) * c + (o[1] - B[:, 1]) * s       # (K,)
        oy = -(o[0] - B[:, 0]) * s + (o[1] - B[:, 1]) * c
        dx = d[:, 0:1] * c + d[:, 1:2] * s                      # (R,K)
        dy = -d[:, 0:1] * s + d[:, 1:2] * c
        with np.errstate(divide="ignore", invalid="ignore"):
            t1 = (-B[:, 3] - ox) / dx
            t2 = (B[:, 3] - ox) / dx
            tmin = np.minimum(t1, t2)
            tmax = np.maximum(t1, t2)
            t1 = (-B[:, 4] - oy) / dy
            t2 = (B[:, 4] - oy) / dy
            tmin = np.fmax(tmin, np.minimum(t1, t2))
            tmax = np.fmin(tmax, np.maximum(t1, t2))
            if zfix is None:
                dz = d[:, 2:3]
                t1 = (B[:, 5] - o[2]) / dz
                t2 = (B[:, 6] - o[2]) / dz
                tmin = np.fmax(tmin, np.minimum(t1, t2))
                tmax = np.fmin(tmax, np.maximum(t1, t2))
        # 평행 광선 처리: 슬랩 밖이면 NaN → 교차 없음
        hit = (tmax >= np.maximum(tmin, 0)) & np.isfinite(tmin) & np.isfinite(tmax)
        if zfix is not None:
            hit &= ((B[:, 5] <= zfix) & (B[:, 6] >= zfix))[None, :]
        t = np.where(hit, np.maximum(tmin, 0), np.inf)
        return t.min(axis=1)

    def _cull(self, B, x, y, r):
        if len(B) == 0:
            return B
        rad = np.hypot(B[:, 3], B[:, 4])
        return B[np.hypot(B[:, 0] - x, B[:, 1] - y) - rad < r]

    def lidar_scan(self, name, pose, t, robots, me):
        L = next(l for l in self.robot.lidars if l.name == name)
        from fbr_nav.perception import pose_T
        WT = pose_T(pose) @ L.T
        o = WT[:3, 3]
        yaw0 = math.atan2(WT[1, 0], WT[0, 0])
        ang = self.lidar_dirs[name]
        d = np.stack([np.cos(yaw0 + ang), np.sin(yaw0 + ang), np.zeros_like(ang)], -1)
        B = self._cull(self._arr(self.boxes(t, robots, exclude=me)), o[0], o[1], L.range_m)
        r = self._ray_boxes(o, d, B, zfix=o[2])
        r = r + self.rng.normal(0, self.lidar_noise, len(r))
        r[r > L.range_m] = np.inf
        return r, float(ang[0]), float(ang[1] - ang[0])

    def depth_image(self, name, pose, t, robots, me):
        C = next(c for c in self.robot.cams if c.name == name)
        from fbr_nav.perception import pose_T
        WT = pose_T(pose) @ C.T
        rays, (h, w), K = self.cam_rays[name]
        d = rays @ WT[:3, :3].T                               # 월드 방향 (광학 z=1 단위)
        o = WT[:3, 3]
        B = self._cull(self._arr(self.boxes(t, robots, exclude=me)), o[0], o[1], C.range_m[1] + 1)
        tt = self._ray_boxes(o, d, B)
        with np.errstate(divide="ignore", invalid="ignore"):
            tf = np.where(d[:, 2] < -1e-6, -o[2] / d[:, 2], np.inf)   # 바닥
        z = np.minimum(tt, tf)                                # rays 의 광학 z=1 이므로 t = 광학 깊이
        with np.errstate(invalid="ignore"):
            z = z + self.rng.normal(0, 1, len(z)) * self.depth_noise * np.where(np.isfinite(z), z, 0) ** 2
        z[(z > C.range_m[1]) | ~np.isfinite(z)] = np.nan
        return z.reshape(h, w), K

    # ---- 충돌 판정 -------------------------------------------------------------
    @staticmethod
    def _corners(b: Box):
        c, s = math.cos(b.yaw), math.sin(b.yaw)
        loc = np.array([[b.hx, b.hy], [b.hx, -b.hy], [-b.hx, -b.hy], [-b.hx, b.hy]])
        return np.column_stack([b.cx + c * loc[:, 0] - s * loc[:, 1], b.cy + s * loc[:, 0] + c * loc[:, 1]])

    @classmethod
    def overlap(cls, a: Box, b: Box, pad=0.0) -> bool:
        if a.z1 < b.z0 or b.z1 < a.z0:
            return False
        A, Bc = cls._corners(a), cls._corners(b)
        for P in (A, Bc):
            for i in range(2):
                e = P[(i + 1) % 4] - P[i]
                n = np.array([-e[1], e[0]]) / (np.linalg.norm(e) + 1e-12)
                pa, pb = A @ n, Bc @ n
                if pa.max() + pad < pb.min() or pb.max() + pad < pa.min():
                    return False
        return True

    def clearance(self, a: Box, b: Box) -> float:
        """두 상자 사이 대략 거리 (높이 안 겹치면 inf)."""
        if a.z1 < b.z0 or b.z1 < a.z0:
            return math.inf
        A, Bc = self._corners(a), self._corners(b)
        best = 0.0
        for P in (A, Bc):
            for i in range(2):
                e = P[(i + 1) % 4] - P[i]
                n = np.array([-e[1], e[0]]) / (np.linalg.norm(e) + 1e-12)
                pa, pb = A @ n, Bc @ n
                best = max(best, pb.min() - pa.max(), pa.min() - pb.max())
        return best
