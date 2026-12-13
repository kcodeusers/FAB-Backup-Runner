"""전역 경로: 목표에서 거꾸로 퍼지는 비용장(다익스트라 wavefront) → 어디서든 '목표까지 남은 비용'을 바로 읽는다.

왜 A* 한 번이 아니라 비용장인가
  - 장애물이 나타나면 경로 한 줄이 아니라 '모든 칸의 남은 비용'이 다시 계산돼서,
    지역 회피(DWA)가 옆으로 비켜난 뒤에도 바로 최적 방향을 안다 (다시 A*를 돌릴 필요 없음).
  - scipy.sparse.csgraph 의 C 구현이라 10 cm 격자(2.8만 칸)에서 수십 ms.
비용
  - 몸 반폭+10 cm 안은 금지, 그 바깥은 벽에 가까울수록 비쌈 (가운데로 다니게)
  - extra: 다른 AMR이 앞으로 지나갈 길(traffic), 움직이는 장애물이 갈 자리 → 비싸게만 하고 막지는 않음
결과 경로는 시선(line of sight)으로 꺾인 점을 줄여 '대각선 지름길'로 편다.
"""
from __future__ import annotations

import math

import numpy as np
from scipy import ndimage
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra

from .costmap import CostMap, Grid

NB = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
      (1, 1, math.sqrt(2)), (1, -1, math.sqrt(2)), (-1, 1, math.sqrt(2)), (-1, -1, math.sqrt(2))]


class GlobalPlanner:
    def __init__(self, cm: CostMap, res=0.1, r_hard=0.47, r_soft=1.3, w_prox=3.0):
        self.cm = cm
        self.k = k = int(round(res / cm.g.res))
        b = (cm.g.x0, cm.g.y0, cm.g.x0 + (cm.g.nx // k) * k * cm.g.res, cm.g.y0 + (cm.g.ny // k) * k * cm.g.res)
        self.g = Grid(b, k * cm.g.res)
        self.g.nx, self.g.ny = cm.g.nx // k, cm.g.ny // k
        self.r_hard, self.r_soft, self.w_prox = r_hard, r_soft, w_prox
        self.field = None
        self.goal = None
        self.free = None
        self.dist = None

    def _coarse_dist(self):
        d = self.cm.dist
        k = self.k
        nx, ny = self.g.nx, self.g.ny
        return d[: nx * k, : ny * k].reshape(nx, k, ny, k).min(axis=(1, 3))

    def plan_field(self, goal_xy, extra: np.ndarray | None = None):
        """goal 에서의 비용장. extra: (nx, ny) 추가 비용 (traffic·예측)."""
        d = self._coarse_dist()
        self.dist = d
        free = d > self.r_hard
        gi, gj = self.g.idx(goal_xy[0], goal_xy[1])
        gi, gj = int(np.clip(gi, 0, self.g.nx - 1)), int(np.clip(gj, 0, self.g.ny - 1))
        if not free[gi, gj]:
            # 목표 칸이 막혔으면 가장 가까운 빈 칸
            fi, fj = np.nonzero(free)
            k = np.argmin((fi - gi) ** 2 + (fj - gj) ** 2)
            gi, gj = fi[k], fj[k]
        cost = 1.0 + self.w_prox * np.clip((self.r_soft - d) / (self.r_soft - self.r_hard), 0, 1) ** 2
        if extra is not None:
            cost = cost + extra
        nx, ny = self.g.nx, self.g.ny
        ids = np.arange(nx * ny).reshape(nx, ny)
        rows, cols, w = [], [], []
        for di, dj, L in NB:
            a = ids[max(0, -di): nx - max(0, di), max(0, -dj): ny - max(0, dj)]
            bb = ids[max(0, di): nx + min(0, di), max(0, dj): ny + min(0, dj)]
            fa = free.ravel()[a.ravel()]
            fb = free.ravel()[bb.ravel()]
            ok = fa & fb
            if di and dj:   # 대각선은 양옆 칸도 비어 있어야 (모서리 끼기 방지)
                s1 = ids[max(0, di): nx + min(0, di), max(0, -dj): ny - max(0, dj)]
                s2 = ids[max(0, -di): nx - max(0, di), max(0, dj): ny + min(0, dj)]
                ok &= free.ravel()[s1.ravel()] & free.ravel()[s2.ravel()]
            ca, cb = cost.ravel()[a.ravel()[ok]], cost.ravel()[bb.ravel()[ok]]
            rows.append(bb.ravel()[ok])          # 목표에서 거꾸로 퍼지므로 b→a
            cols.append(a.ravel()[ok])
            w.append(L * self.g.res * (ca + cb) / 2)
        G = csr_matrix((np.concatenate(w), (np.concatenate(rows), np.concatenate(cols))), shape=(nx * ny, nx * ny))
        f = dijkstra(G, directed=True, indices=gi * ny + gj, return_predecessors=False)
        self.field = f.reshape(nx, ny)
        fin = np.isfinite(self.field)
        # 금지 칸(벽 근처)은 '가장 가까운 열린 칸 비용 + 벌점' 으로 채워 둔다 → 지역 회피가 매끄럽게 빠져나옴
        if fin.any():
            _, (ii, jj) = ndimage.distance_transform_edt(~fin, return_indices=True)
            near = self.field[ii, jj]
            self.filled = np.where(fin, self.field, np.where(np.isfinite(near), near, 1e3) + 3.0)
        else:
            self.filled = np.full_like(self.field, 1e3)
        self.free = free
        self.goal = goal_xy
        return self.field

    # ---- 조회 -----------------------------------------------------------------
    def ctg(self, x, y):
        """남은 비용(미터 환산). 막힌 칸은 큰 값."""
        f = self.filled
        fx = (np.asarray(x, float) - self.g.x0) / self.g.res - 0.5
        fy = (np.asarray(y, float) - self.g.y0) / self.g.res - 0.5
        i0 = np.clip(np.floor(fx).astype(int), 0, self.g.nx - 2)
        j0 = np.clip(np.floor(fy).astype(int), 0, self.g.ny - 2)
        ax = np.clip(fx - i0, 0, 1)
        ay = np.clip(fy - j0, 0, 1)
        return (f[i0, j0] * (1 - ax) * (1 - ay) + f[i0 + 1, j0] * ax * (1 - ay)
                + f[i0, j0 + 1] * (1 - ax) * ay + f[i0 + 1, j0 + 1] * ax * ay)

    def path(self, start_xy, max_len=400):
        """비용장을 따라 내려가는 경로 (칸 중심점들) → 시선 단축."""
        i, j = self.g.idx(start_xy[0], start_xy[1])
        i, j = int(np.clip(i, 0, self.g.nx - 1)), int(np.clip(j, 0, self.g.ny - 1))
        f = self.field
        if not np.isfinite(f[i, j]):
            # 시작 칸이 금지 구역(벽 가까이)이면 근처에서 비용 유한한 칸으로
            win = f[max(0, i - 8): i + 9, max(0, j - 8): j + 9]
            if not np.isfinite(win).any():
                return []
            a, b = np.unravel_index(np.nanargmin(np.where(np.isfinite(win), win, np.inf)), win.shape)
            i, j = max(0, i - 8) + a, max(0, j - 8) + b
        pts = [(i, j)]
        for _ in range(max_len):
            if f[i, j] <= 1e-9:
                break
            best, bv = None, f[i, j]
            for di, dj, _ in NB:
                a, b = i + di, j + dj
                if 0 <= a < self.g.nx and 0 <= b < self.g.ny and f[a, b] < bv:
                    best, bv = (a, b), f[a, b]
            if best is None:
                break
            i, j = best
            pts.append(best)
        xy = [tuple(map(float, self.g.center(a, b))) for a, b in pts]
        xy[0] = (float(start_xy[0]), float(start_xy[1]))
        return self._shortcut(xy)

    def _clear_line(self, a, b, r):
        n = max(2, int(math.dist(a, b) / (self.cm.g.res)))
        xs = np.linspace(a[0], b[0], n)
        ys = np.linspace(a[1], b[1], n)
        return bool((self.cm.dist_at(xs, ys) > r).all())

    def _shortcut(self, pts):
        if len(pts) <= 2:
            return pts
        out = [pts[0]]
        i = 0
        while i < len(pts) - 1:
            j = len(pts) - 1
            while j > i + 1 and not self._clear_line(pts[i], pts[j], self.r_hard + 0.25):
                j -= 1
            out.append(pts[j])
            i = j
        return out

    def path_blocked(self, path, r=None) -> bool:
        r = self.r_hard if r is None else r
        for a, b in zip(path, path[1:]):
            if not self._clear_line(a, b, r):
                return True
        return False


def corridor_cost(g: Grid, pts: np.ndarray, radius: float, weight: float) -> np.ndarray:
    """점 열(다른 AMR이 지나갈 자리) 주변 radius 안을 weight 만큼 비싸게. 격자 g 크기 배열."""
    m = np.zeros((g.nx, g.ny), bool)
    if len(pts):
        i, j = g.idx(pts[:, 0], pts[:, 1])
        ok = g.inside(i, j)
        m[i[ok], j[ok]] = True
    if not m.any():
        return np.zeros((g.nx, g.ny))
    d = ndimage.distance_transform_edt(~m) * g.res
    return weight * np.clip(1 - d / radius, 0, 1)
