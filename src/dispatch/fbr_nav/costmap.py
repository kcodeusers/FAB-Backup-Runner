"""격자 지도: 정적 층(USD에서 뽑은 벽·장비·선반) + 동적 층(센서로 새로 본 장애물) + 거리장.

- 해상도 5 cm. 실습 섹터 14 x 20 m → 280 x 400 칸, 거리장(EDT) 계산 수 ms.
- 동적 칸마다 '마지막으로 본 시각, 맞은 횟수, 본 센서, 높이 범위'를 들고 있다.
  · 확정 조건: 같은 센서가 2번 이상 봄 또는 라이다·카메라가 함께 봄 (점 하나짜리 잡음 무시)
  · 지우기: 센서가 그 칸 '너머'를 봤으면 바로 지움 (사람이 지나간 자국이 남지 않게) + 오래 못 보면 만료
- 다른 AMR 자리는 동적 층에서 뺀다 → 그 AMR은 '움직이는 로봇'으로 따로(traffic) 다룬다.
"""
from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np
from scipy import ndimage

LIDAR, CAM = 1, 2
from fbr_nav.site import nav_map_path

MAP_PATH = nav_map_path()        # FBR_MAP=practice(기본) | dual


class Grid:
    def __init__(self, bounds, res):
        self.x0, self.y0, x1, y1 = bounds
        self.res = res
        self.nx = int(math.ceil((x1 - self.x0) / res))
        self.ny = int(math.ceil((y1 - self.y0) / res))

    def idx(self, x, y):
        i = np.floor((np.asarray(x) - self.x0) / self.res).astype(int)
        j = np.floor((np.asarray(y) - self.y0) / self.res).astype(int)
        return i, j

    def inside(self, i, j):
        return (i >= 0) & (i < self.nx) & (j >= 0) & (j < self.ny)

    def center(self, i, j):
        return self.x0 + (np.asarray(i) + 0.5) * self.res, self.y0 + (np.asarray(j) + 0.5) * self.res

    def rect_mask(self, corners: np.ndarray) -> np.ndarray:
        """볼록 사각형(꼭짓점 4개, 반시계/시계 무관) 안의 칸 마스크."""
        lo = np.floor((corners.min(0) - (self.x0, self.y0)) / self.res).astype(int)
        hi = np.ceil((corners.max(0) - (self.x0, self.y0)) / self.res).astype(int)
        lo = np.clip(lo, 0, (self.nx, self.ny))
        hi = np.clip(hi, 0, (self.nx, self.ny))
        m = np.zeros((self.nx, self.ny), bool)
        if (hi <= lo).any():
            return m
        ii, jj = np.meshgrid(np.arange(lo[0], hi[0]), np.arange(lo[1], hi[1]), indexing="ij")
        px, py = self.center(ii, jj)
        pos = np.ones(ii.shape, bool)
        neg = np.ones(ii.shape, bool)
        for a, b in zip(corners, np.roll(corners, -1, 0)):
            cr = (b[0] - a[0]) * (py - a[1]) - (b[1] - a[1]) * (px - a[0])
            pos &= cr >= -1e-9
            neg &= cr <= 1e-9
        m[lo[0]:hi[0], lo[1]:hi[1]] = pos | neg
        return m


def load_static(path=MAP_PATH):
    d = json.loads(Path(path).read_text(encoding="utf-8"))
    return d["bounds"], d["boxes"]


class CostMap:
    TALL_Z = 0.9          # 이보다 높게 보인 감지 칸 = 사람일 수 있음
    PERSON_PAD = 0.0      # 사람 칸 여유(m). 작업자는 대부분 추적(움직임)으로 잡혀 MOVER_PAD 가 실제 여유. 0.25 로 올리면 막힘이 크게 늘어 끔
    PAD_LIDAR_CELLS = False  # True: 라이다만 본 칸에도 여유 (시험: 시간당 운반 60, 시간초과 36 → 끔)

    def __init__(self, res=0.05, robot_height=1.405, map_path=MAP_PATH, mem_s=8.0):
        bounds, boxes = load_static(map_path)
        self.g = Grid(bounds, res)
        self.static = np.zeros((self.g.nx, self.g.ny), bool)
        for b in boxes:
            if b["min"][2] > robot_height or b["max"][2] < 0.02:
                continue
            (i0, j0), (i1, j1) = self.g.idx(b["min"][0], b["min"][1]), self.g.idx(b["max"][0] - 1e-6, b["max"][1] - 1e-6)
            self.static[max(i0, 0):i1 + 1, max(j0, 0):j1 + 1] = True
        # 지도 밖은 벽
        self.static[[0, -1], :] = True
        self.static[:, [0, -1]] = True
        self.static_near = ndimage.binary_dilation(self.static, iterations=3)   # 15 cm: 아는 벽에 맞은 점은 무시
        shape = self.static.shape
        self.last = np.full(shape, -1e9)
        self.first = np.full(shape, -1e9)
        self.hits = np.zeros(shape, np.int16)
        self.src = np.zeros(shape, np.uint8)
        self.zmin = np.full(shape, 9.0, np.float32)
        self.zmax = np.full(shape, -9.0, np.float32)
        self.mem_s = mem_s
        # 라이다 평면보다 낮은 칸(바닥 트레이 등)은 앞 카메라만 지울 수 있다. 시간으로 8 s 만에 잊으면
        # 그 옆에서 돌다가(카메라가 딴 데 봄) 잊고 들이받는다 → 카메라가 '비었다'고 볼 때까지 오래 기억.
        self.lidar_z = None
        self.mem_low_s = 45.0
        self.mask = np.zeros(shape, bool)      # 다른 로봇 자리 (넣지 않음)
        self.static_dist = ndimage.distance_transform_edt(~self.static) * res
        self.dist = self.static_dist.copy()
        self.ddist = np.full(shape, np.inf)
        self.dyn = np.zeros(shape, bool)
        self.act = np.zeros(0, np.int64)       # 살아 있는 동적 칸 (평탄 인덱스)
        self.occ = self.static.copy()
        self.version = 0
        self._dyn_prev = np.zeros(shape, bool)

    # ---- 넣기 -----------------------------------------------------------------
    def set_mask(self, corners_list):
        self.mask[:] = False
        for c in corners_list:
            self.mask |= self.g.rect_mask(c)
        if corners_list:
            self.mask = ndimage.binary_dilation(self.mask, iterations=3)
        # 다른 로봇 자리에 남아 있던 동적 칸은 지운다
        if self.act.size:
            gone = self.mask.ravel()[self.act]
            if gone.any():
                self.clear(*np.unravel_index(self.act[gone], self.mask.shape))

    def clear_own(self, corners):
        """내 몸 자리(+5 cm)의 동적 칸을 지운다. 몸이 있는 곳에 장애물이 있을 수 없고, 몸에 가려
        센서가 다시 못 보는 칸이라 저절로는 안 지워진다 (사람이 몸을 스쳐 지나간 자국에 갇혀 영영 못 움직이던 문제)."""
        if not self.act.size:
            return
        m = self.g.rect_mask(corners)      # 몸 바로 아래만 (팽창하면 몸에 붙어 선 사람 칸까지 지워 못 봄)
        gone = m.ravel()[self.act]
        if gone.any():
            self.clear(*np.unravel_index(self.act[gone], m.shape))

    def insert(self, xy: np.ndarray, z: np.ndarray, source: int, t: float):
        if len(xy) == 0:
            return
        i, j = self.g.idx(xy[:, 0], xy[:, 1])
        ok = self.g.inside(i, j)
        i, j, z = i[ok], j[ok], z[ok]
        ok = ~self.static_near[i, j] & ~self.mask[i, j]
        i, j, z = i[ok], j[ok], z[ok]
        if len(i) == 0:
            return
        fresh = self.hits[i, j] == 0
        self.first[i[fresh], j[fresh]] = t
        # 같은 칸에 여러 점이 떨어져도 한 번만 센다 (주사 한 번 = 관측 한 번)
        flat = np.unique(i * self.g.ny + j)
        ui, uj = flat // self.g.ny, flat % self.g.ny
        self.hits[ui, uj] = np.minimum(self.hits[ui, uj] + 1, 50)
        self.last[ui, uj] = t
        self.src[ui, uj] |= source
        self.act = np.union1d(self.act, flat)
        np.minimum.at(self.zmin, (i, j), z.astype(np.float32))
        np.maximum.at(self.zmax, (i, j), z.astype(np.float32))

    def clear(self, i, j):
        if len(np.atleast_1d(i)) == 0:
            return
        self.act = np.setdiff1d(self.act, np.ravel_multi_index((np.atleast_1d(i), np.atleast_1d(j)), self.hits.shape))
        self.hits[i, j] = 0
        self.src[i, j] = 0
        self.zmin[i, j] = 9.0
        self.zmax[i, j] = -9.0

    def active(self):
        """지금 살아 있는(아직 안 지운) 동적 칸 인덱스."""
        return np.unravel_index(self.act, self.hits.shape)

    # ---- 확정·거리장 ----------------------------------------------------------
    def update(self, t: float, reach=2.5) -> np.ndarray:
        if self.act.size:
            ai, aj = self.active()
            mem = self.mem_s
            if self.lidar_z is not None:
                mem = np.where(self.zmax[ai, aj] < self.lidar_z - 0.03, self.mem_low_s, self.mem_s)
            old = t - self.last[ai, aj] > mem
            if old.any():
                self.clear(ai[old], aj[old])
        dyn = np.zeros_like(self.static)
        if self.act.size:
            ai, aj = self.active()
            ok = ((self.hits[ai, aj] >= 2) | (self.src[ai, aj] == (LIDAR | CAM))) & ~self.mask[ai, aj]
            dyn[ai[ok], aj[ok]] = True
        changed = not np.array_equal(dyn, self.dyn)
        if changed:
            self.version += 1
            self.dyn = dyn
            self.occ = self.static | dyn
            self._dist_from(dyn, reach)
        return dyn

    def _dist_from(self, dyn, reach=2.5):
        if True:
            self.dist = self.static_dist.copy()
            self.ddist = np.full_like(self.static_dist, np.inf)     # 감지 장애물만의 거리 (벽 옆에 선 사람도 보이게)
            if dyn.any():
                # 동적 칸 주변(reach m)만 거리 다시 계산 → 전체 EDT 보다 훨씬 빠름
                di, dj = np.nonzero(dyn)
                k = int(reach / self.g.res) + 1
                i0, i1 = max(di.min() - k, 0), min(di.max() + k + 1, self.g.nx)
                j0, j1 = max(dj.min() - k, 0), min(dj.max() + k + 1, self.g.ny)
                sub = ndimage.distance_transform_edt(~dyn[i0:i1, j0:j1]) * self.g.res
                # 키 큰 감지 물체(사람 키 0.9 m 넘게 보인 칸)는 PERSON_PAD 만큼 더 가깝게 본다 → 지역 회피·보호 정지
                # 여유(5–6 cm)가 사람에게는 0.3 m 넘게 된다 (서 있는 작업자 옆 0.1 m 로 스치던 문제)
                # 라이다만 본 칸(z 0.17)도 사람 다리일 수 있다 → 라이다 평면 이상 높이로 보인 칸은 모두 여유를 준다
                # (바닥 트레이처럼 라이다 아래 낮은 칸만 제외)
                zt = self.TALL_Z if self.lidar_z is None or not self.PAD_LIDAR_CELLS else min(self.TALL_Z, self.lidar_z - 0.03)
                tall = dyn[i0:i1, j0:j1] & (self.zmax[i0:i1, j0:j1] > zt)
                if tall.any() and self.PERSON_PAD > 0:
                    st = ndimage.distance_transform_edt(~tall) * self.g.res - self.PERSON_PAD
                    sub = np.minimum(sub, np.maximum(st, 0.0))
                self.dist[i0:i1, j0:j1] = np.minimum(self.dist[i0:i1, j0:j1], sub)
                self.ddist[i0:i1, j0:j1] = sub

    def exclude_from_dist(self, moving_mask):
        """움직이는 물체 칸은 거리장에서 뺀다 (지역 회피는 예측 위치로 따로 봄 → 지나간 자국에 갇히지 않게)."""
        if moving_mask.any():
            self._dist_from(self.dyn & ~moving_mask)
            self._excluded = True
        elif getattr(self, "_excluded", False):
            # 움직이던 물체가 멈춤 → 뺐던 칸을 거리장에 되돌린다. 지도 칸이 그대로면 update() 가 거리장을 다시 안 만들어
            # 멈춘 작업자가 추적(움직임)에도 거리장에도 안 보이던 1–2 s 구멍 (그 사이 제자리 회전으로 작업자를 친 경우)
            self._dist_from(self.dyn)
            self._excluded = False

    def dist_at(self, x, y):
        i, j = self.g.idx(x, y)
        i = np.clip(i, 0, self.g.nx - 1)
        j = np.clip(j, 0, self.g.ny - 1)
        return self.dist[i, j]
