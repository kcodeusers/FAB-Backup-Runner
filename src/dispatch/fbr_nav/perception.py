"""센서 → 장애물. 라이다만 / 카메라(D455 깊이)만 / 둘 다(융합) 세 모드.

라이다 (SICK microScan3 2개, 대각 모서리, 높이 0.17 m, 20 Hz)
  - 0.17 m 높이 한 평면만 본다. 360° · 9 m 를 빠르게 보지만 그보다 낮은 물체(떨어진 트레이)나
    다리 사이가 빈 물체(테이블 상판·선반 돌출부)는 못 본다.
깊이 카메라 (앞뒤 중앙 2개 camera_front · camera_rear, 높이 0.35 m, 640×360, 15 Hz — sensors.json, #47)
  - 바닥 0.04 m 위 ~ 로봇 키(1.4 m)까지 3D로 본다. 대신 시야가 좁고 거리가 짧다(0.4~6 m).
융합
  - 둘 다 같은 격자에 넣고, '라이다+카메라가 같이 본 칸'은 1번 만에 확정 → 감지 지연이 한 프레임 줄어든다.

점 → 격자 칸 → 덩어리(cluster) → 속도 추정(사람·카트처럼 움직이는 것 구분)까지 이 파일에서 한다.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np
from scipy import ndimage

from .costmap import CAM, LIDAR, CostMap
from .robot_model import DepthCam, Lidar, RobotModel

MODES = ("lidar", "vision", "fusion")


def pose_T(pose) -> np.ndarray:
    x, y, th = pose
    T = np.eye(4)
    c, s = math.cos(th), math.sin(th)
    T[:2, :2] = [[c, -s], [s, c]]
    T[:2, 3] = [x, y]
    return T


@dataclass
class Track:
    id: int
    x: float
    y: float
    r: float
    vx: float = 0.0
    vy: float = 0.0
    seen: float = 0.0
    n: int = 1

    @property
    def speed(self):
        return math.hypot(self.vx, self.vy)

    @property
    def moving(self):
        return self.n >= 3 and self.speed > 0.2


class Perception:
    def __init__(self, robot: RobotModel, mode: str = "fusion", costmap: CostMap | None = None,
                 floor_z: float = 0.05, depth_stride: int = 4):
        assert mode in MODES, mode
        self.robot, self.mode = robot, mode
        self.cm = costmap or CostMap(robot_height=robot.height)
        self.floor_z = floor_z
        self.top_z = robot.height + 0.05
        self.stride = depth_stride
        self.tracks: list[Track] = []
        self._tid = 0
        self.first_seen: dict = {}

    @property
    def use_lidar(self):
        return self.mode in ("lidar", "fusion")

    @property
    def use_cam(self):
        return self.mode in ("vision", "fusion")

    def _own_filter(self, pose, xy, pad=0.05):
        """자기 몸에 맞은 점 제거 (팔·랙 자기 가림)."""
        x, y, th = pose
        c, s = math.cos(th), math.sin(th)
        dx, dy = xy[:, 0] - x, xy[:, 1] - y
        lx, ly = c * dx + s * dy, -s * dx + c * dy
        r = self.robot
        inside = (lx > r.x_min - pad) & (lx < r.x_max + pad) & (np.abs(ly) < r.half_w + pad)
        return ~inside

    # ---- 라이다 ---------------------------------------------------------------
    def lidar(self, sensor: Lidar, pose, ranges: np.ndarray, angle_min: float, angle_inc: float, t: float):
        if not self.use_lidar:
            return 0
        ranges = np.asarray(ranges, float)
        ang = angle_min + angle_inc * np.arange(len(ranges))
        WT = pose_T(pose) @ sensor.T
        ox, oy = WT[0, 3], WT[1, 3]
        yaw0 = math.atan2(WT[1, 0], WT[0, 0])
        hit = np.isfinite(ranges) & (ranges > 0.05) & (ranges < sensor.range_m)
        a = yaw0 + ang[hit]
        xy = np.column_stack([ox + ranges[hit] * np.cos(a), oy + ranges[hit] * np.sin(a)])
        keep = self._own_filter(pose, xy)
        xy = xy[keep]
        self.cm.insert(xy, np.full(len(xy), sensor.z), LIDAR, t)
        self.cm.lidar_z = sensor.z if self.cm.lidar_z is None else min(self.cm.lidar_z, sensor.z)
        # 지우기: 라이다 평면에 걸치는 동적 칸 중, 빔이 그 칸보다 멀리까지 갔으면 비어 있는 것
        ai, aj = self.cm.active()
        if len(ai):
            cz0, cz1 = self.cm.zmin[ai, aj], self.cm.zmax[ai, aj]
            plane = (cz0 <= sensor.z + 0.02) & (cz1 >= sensor.z - 0.02)   # 라이다 평면에 실제로 걸치는 칸만 (낮은 물체는 라이다가 못 지움)
            ai, aj = ai[plane], aj[plane]
            cx, cy = self.cm.g.center(ai, aj)
            d = np.hypot(cx - ox, cy - oy)
            b = np.round(((np.arctan2(cy - oy, cx - ox) - yaw0 - angle_min + math.pi) % (2 * math.pi) - math.pi) / angle_inc).astype(int)
            ok = (b >= 0) & (b < len(ranges)) & (d < sensor.range_m)
            rb = np.where(ok, ranges[np.clip(b, 0, len(ranges) - 1)], 0.0)
            rb = np.where(np.isfinite(rb), rb, sensor.range_m)
            free = ok & (rb > d + 0.15) & (self.cm.last[ai, aj] < t)     # 이번 주사에서 맞은 칸은 안 지움
            if free.any():
                self.cm.clear(ai[free], aj[free])
        return len(xy)

    # ---- D455 깊이 -------------------------------------------------------------
    def depth(self, cam: DepthCam, pose, depth: np.ndarray, t: float, K: np.ndarray | None = None):
        """depth: 광학축 거리(distance_to_image_plane, m) 영상. K 를 주면 그 해상도 기준 (축소 영상)."""
        if not self.use_cam:
            return 0
        K = cam.K if K is None else K
        s = self.stride if depth.shape[1] > 200 else 1
        D = np.asarray(depth, float)[::s, ::s]
        h, w = D.shape
        v, u = np.mgrid[0:h, 0:w]
        u = u * s
        v = v * s
        z = D
        ok = np.isfinite(z) & (z > cam.range_m[0]) & (z < cam.range_m[1])
        z, u, v = z[ok], u[ok], v[ok]
        P = np.vstack([(u - K[0, 2]) / K[0, 0] * z, (v - K[1, 2]) / K[1, 1] * z, z, np.ones_like(z)])
        WT = pose_T(pose) @ cam.T
        W = WT @ P
        sel = (W[2] > self.floor_z) & (W[2] < self.top_z)   # 바닥 제거 + 로봇 키보다 높은 것(천장) 제거
        xy = W[:2, sel].T
        zz = W[2, sel]
        keep = self._own_filter(pose, xy)
        self.cm.insert(xy[keep], zz[keep], CAM, t)
        # 지우기: 카메라 시야 안에 있는 동적 칸을 영상에 투영해서, 측정 깊이가 더 멀면 빈 칸
        ai, aj = self.cm.active()
        if len(ai):
            cx, cy = self.cm.g.center(ai, aj)
            cz = np.clip((self.cm.zmin[ai, aj] + self.cm.zmax[ai, aj]) / 2, 0.05, 1.3)
            Pi = np.linalg.inv(WT) @ np.vstack([cx, cy, cz, np.ones_like(cx)])
            zc = Pi[2]
            with np.errstate(divide="ignore", invalid="ignore"):
                uu = (K[0, 0] * Pi[0] / zc + K[0, 2]) / s
                vv = (K[1, 1] * Pi[1] / zc + K[1, 2]) / s
            inview = (zc > cam.range_m[0]) & (zc < cam.range_m[1]) & (uu >= 0) & (uu < w) & (vv >= 0) & (vv < h)
            if inview.any():
                Dm = np.asarray(depth, float)[::s, ::s]
                meas = Dm[vv[inview].astype(int), uu[inview].astype(int)]
                meas = np.where(np.isfinite(meas) & (meas > 0), meas, cam.range_m[1] + 1)
                free = np.zeros(len(ai), bool)
                free[np.nonzero(inview)[0]] = meas > zc[inview] + 0.2
                free &= self.cm.last[ai, aj] < t      # 이번 프레임에서 맞은 칸(물체 가장자리)은 안 지움
                if free.any():
                    self.cm.clear(ai[free], aj[free])
        return int(keep.sum())

    # ---- 확정 + 덩어리 추적 ------------------------------------------------------
    def update(self, t: float) -> list[Track]:
        dyn = self.cm.update(t)
        new = []
        if dyn.any():
            di, dj = np.nonzero(dyn)
            i0, i1 = max(di.min() - 3, 0), di.max() + 4
            j0, j1 = max(dj.min() - 3, 0), dj.max() + 4
            sub = dyn[i0:i1, j0:j1]
            lab, n = ndimage.label(ndimage.binary_dilation(sub, iterations=2))
            lab = lab * sub
            self._lab, self._off = lab, (i0, j0)
            idx = np.arange(1, n + 1)
            cnt = ndimage.sum(sub, lab, idx)
            ii, jj = np.indices(sub.shape)
            ci = ndimage.mean(ii, lab, idx) + i0
            cj = ndimage.mean(jj, lab, idx) + j0
            for k in range(n):
                if cnt[k] < 1:
                    continue
                cx, cy = self.cm.g.center(ci[k], cj[k])
                r = max(0.15, math.sqrt(cnt[k]) * self.cm.g.res * 0.6)
                tr = Track(-1, float(cx), float(cy), float(r), seen=t)
                tr.label = k + 1
                new.append(tr)
        # 이전 덩어리와 가장 가까운 것끼리 연결 → 속도
        for tr in new:
            best, bd = None, 0.8
            for old in self.tracks:
                dt = t - old.seen
                px, py = old.x + old.vx * dt, old.y + old.vy * dt
                d = math.hypot(tr.x - px, tr.y - py)
                if d < bd:
                    best, bd = old, d
            if best is not None:
                dt = max(t - best.seen, 1e-3)
                a = 0.5
                tr.vx = (1 - a) * best.vx + a * (tr.x - best.x) / dt
                tr.vy = (1 - a) * best.vy + a * (tr.y - best.y) / dt
                sp = math.hypot(tr.vx, tr.vy)
                if sp > 2.0:
                    tr.vx, tr.vy = tr.vx * 2 / sp, tr.vy * 2 / sp
                tr.id, tr.n = best.id, best.n + 1
                if tr.r > 0.8:               # 큰 덩어리(벽처럼 긴 것)는 정지물로
                    tr.vx = tr.vy = 0.0
                self.tracks.remove(best)
            else:
                self._tid += 1
                tr.id = self._tid
        self.tracks = new
        mv = [tr.label for tr in new if tr.moving and getattr(tr, "label", None)]
        if not mv:
            self.cm.exclude_from_dist(np.zeros_like(dyn))
        if mv:
            mask = np.zeros_like(dyn)
            i0, j0 = self._off
            sub = np.isin(self._lab, mv)
            mask[i0:i0 + sub.shape[0], j0:j0 + sub.shape[1]] = sub
            self.cm.exclude_from_dist(ndimage.binary_dilation(mask, iterations=2))
        return new
