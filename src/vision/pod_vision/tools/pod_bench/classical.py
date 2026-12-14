"""일반 영상처리 2종 (학습 없음) + 하이브리드에 쓰는 도구

A1 canny_pose : RGB 만. 사전 자세로 관심 영역 -> CLAHE · Canny -> 윤곽 중 4꼭짓점 · 볼록 · 넓이가 맞는 것 중
                 사전 투영 앞면과 가장 가까운 사각형 -> 꼭짓점 subpixel -> PnP(IPPE, 앞면 4점)
A3 icp_pose   : 깊이(RGB 카메라 정렬)만. 관심 영역 점 -> 사전 자세 기준 Pod 상자(+5 cm) 안 · 받침 위 점만 ->
                 Pod 모델(몸체 5면 + 손잡이 막대) 보이는 면 점과 point-to-plane ICP (잘라내기 80 %)
사전 자세(prior): 로봇이 지도 · 정차로 아는 대략 Pod 자세 = 정답에 정차 · 칸 오차 크기의 무작위 오차를 더해 흉내
                 (바닥 방향 ±5 cm, 높이 ±5 mm, yaw ±6°, 기울기 ±1°, 사진마다 고정 seed) — 정답은 이 오차를 만들 때만 씀
깊이 잡음: Gemini 2 처럼 거리 제곱에 비례 (σ = 0.8 mm + 1.5 mm x z²), 1 mm 단위, 0.15 m 미만 무효
"""
import itertools
import zlib

import cv2
import numpy as np
from scipy.spatial import cKDTree

from common import KP3D

FOUP_LO, FOUP_HI = np.array([-0.1663, -0.127, 0.0]), np.array([0.1663, 0.127, 0.213])
BODY = (np.array([-0.10625, -0.1121, 0.0]), np.array([0.10625, 0.127, 0.213]))
BARS = [(np.array([-0.16625, -0.022, 0.0425]), np.array([-0.15125, 0.0, 0.1675])),
        (np.array([0.15125, -0.022, 0.0425]), np.array([0.16625, 0.0, 0.1675]))]


def rot(rx, ry, rz):
    cx, sx, cy, sy, cz, sz = np.cos(rx), np.sin(rx), np.cos(ry), np.sin(ry), np.cos(rz), np.sin(rz)
    return (np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]]) @ np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])
            @ np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]]))


def prior_pose(r, split):
    if "prior" in r:                                   # 닫힌 고리: 로봇이 실제로 아는 명목 자세를 직접 줌
        return np.asarray(r["prior"], float)
    rng = np.random.default_rng(zlib.crc32(f"{split}/{r['file']}".encode()))
    E = np.eye(4)
    E[:3, :3] = rot(*np.radians([rng.uniform(-1, 1), rng.uniform(-1, 1), rng.uniform(-6, 6)]))
    E[:3, 3] = [rng.uniform(-0.05, 0.05), rng.uniform(-0.05, 0.05), rng.uniform(-0.005, 0.005)]
    return np.asarray(r["T_cam_pod"]) @ E


def project(T, P, K):
    Q = (T[:3, :3] @ np.asarray(P).T).T + T[:3, 3]
    uv = (np.asarray(K) @ Q.T).T
    return uv[:, :2] / np.maximum(uv[:, 2:3], 1e-6), Q[:, 2]


def box_corners(lo, hi):
    return np.array([[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])])


def roi_from(T, K, w, h, pad=0.25):
    uv, z = project(T, box_corners(FOUP_LO, FOUP_HI), K)
    if (z <= 0.05).any():
        uv = uv[z > 0.05]
        if len(uv) == 0:
            return 0, 0, w, h
    x0, y0 = uv.min(0)
    x1, y1 = uv.max(0)
    dx, dy = (x1 - x0) * pad, (y1 - y0) * pad
    x0, y0 = int(np.clip(x0 - dx, 0, w)), int(np.clip(y0 - dy, 0, h))       # 사진 밖으로 완전히 나가도 빈 영역이 되게 (닫힌 고리 오류)
    return x0, y0, max(x0, int(np.clip(x1 + dx, 0, w))), max(y0, int(np.clip(y1 + dy, 0, h)))


# ---------- A1 Canny + 윤곽 + PnP ----------
def canny_pose(img, K, init, roi=None):
    h, w = img.shape[:2]
    ref, _ = project(init, KP3D[:4], K)
    x0, y0, x1, y1 = roi if roi is not None else roi_from(init, K, w, h)
    if x1 - x0 < 20 or y1 - y0 < 20:
        return None
    g = cv2.cvtColor(img[y0:y1, x0:x1], cv2.COLOR_BGR2GRAY)
    g = cv2.createCLAHE(2.0, (8, 8)).apply(g)
    g = cv2.GaussianBlur(g, (5, 5), 0)
    med = float(np.median(g))
    e = cv2.Canny(g, int(max(5, 0.5 * med)), int(max(15, 1.2 * med)))
    e = cv2.dilate(e, np.ones((3, 3), np.uint8))
    cs, _ = cv2.findContours(e, cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE)
    ref_l = ref - [x0, y0]
    a_ref = abs(cv2.contourArea(ref_l.astype(np.float32)))
    diag = np.linalg.norm(ref_l.max(0) - ref_l.min(0)) + 1e-6
    best, bs = None, 1e9
    for c in cs:
        if len(c) < 8:
            continue
        peri = cv2.arcLength(c, True)
        ap = cv2.approxPolyDP(c, 0.025 * peri, True)
        if len(ap) != 4 or not cv2.isContourConvex(ap):
            continue
        a = cv2.contourArea(ap)
        if not (0.35 * a_ref < a < 2.5 * a_ref):
            continue
        pts = ap.reshape(4, 2).astype(np.float64)
        d, perm = min((np.linalg.norm(pts[list(p)] - ref_l, axis=1).mean(), p) for p in itertools.permutations(range(4)))
        if d < bs:
            bs, best = d, pts[list(perm)]
    gf = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    if best is None or bs > 0.35 * diag:
        c = _edge_lines(e, ref_l, diag)                      # 닫힌 사각형이 없으면: 앞면 네 변 근처 직선 맞추기
        if c is None:
            return None
        c = c + [x0, y0]
    else:
        c = (best + [x0, y0]).astype(np.float32).reshape(-1, 1, 2)
        c = cv2.cornerSubPix(gf, c, (5, 5), (-1, -1), (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.01)).reshape(-1, 2)
    try:
        ok, rv, tv = cv2.solvePnP(KP3D[:4], c.astype(np.float64), np.asarray(K, np.float64), None, flags=cv2.SOLVEPNP_IPPE)
    except cv2.error:
        return None
    if not ok:
        return None
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = cv2.Rodrigues(rv)[0], tv[:, 0]
    return T


def _edge_lines(e, ref, diag, it=150):
    """Canny 점 중 사전 앞면 각 변 둘레(띠) 안에서 방향이 비슷한 직선을 RANSAC 으로 -> 이웃 변 직선 교점 = 꼭짓점"""
    ys, xs = np.nonzero(e)
    pts = np.stack([xs, ys], 1).astype(np.float64)
    band = max(8.0, 0.15 * diag)
    rng = np.random.default_rng(0)
    lines = []
    for i in range(4):
        a, b = ref[i], ref[(i + 1) % 4]
        d = b - a
        L = np.linalg.norm(d)
        if L < 10:
            return None
        d /= L
        n = np.array([-d[1], d[0]])
        t = (pts - a) @ d
        sel = pts[(np.abs((pts - a) @ n) < band) & (t > -0.1 * L) & (t < 1.1 * L)]
        if len(sel) < 0.3 * L:
            return None
        best, bn = None, 0
        for _ in range(it):
            p, q = sel[rng.choice(len(sel), 2, replace=False)]
            v = q - p
            if np.linalg.norm(v) < 0.2 * L:
                continue
            v /= np.linalg.norm(v)
            if abs(v @ d) < np.cos(np.radians(15)):
                continue
            nn = np.array([-v[1], v[0]])
            inl = np.abs((sel - p) @ nn) < 1.5
            if inl.sum() > bn:
                bn, best = inl.sum(), inl
        if best is None or bn < 0.3 * L:
            return None
        vx, vy, x0, y0 = cv2.fitLine(sel[best].astype(np.float32), cv2.DIST_HUBER, 0, 0.01, 0.01).ravel()
        lines.append((np.array([x0, y0]), np.array([vx, vy])))
    out = []
    for i in range(4):                                           # 꼭짓점 i = 변 i-1 과 변 i 의 교점
        (p1, v1), (p2, v2) = lines[i - 1], lines[i]
        A = np.array([v1, -v2]).T
        if abs(np.linalg.det(A)) < 1e-6:
            return None
        s_ = np.linalg.solve(A, p2 - p1)
        c = p1 + s_[0] * v1
        if np.linalg.norm(c - ref[i]) > 2 * band:
            return None
        out.append(c)
    return np.array(out)


# ---------- A3 깊이 + ICP ----------
def _box_surface(lo, hi, step, skip_bottom=True):
    pts, nrm = [], []
    for ax in range(3):
        for side, v in ((-1, lo[ax]), (1, hi[ax])):
            if skip_bottom and ax == 2 and side == -1:
                continue
            o = [i for i in range(3) if i != ax]
            a = np.arange(lo[o[0]], hi[o[0]] + 1e-9, step)
            b = np.arange(lo[o[1]], hi[o[1]] + 1e-9, step)
            A, B = np.meshgrid(a, b)
            P = np.zeros((A.size, 3))
            P[:, o[0]], P[:, o[1]], P[:, ax] = A.ravel(), B.ravel(), v
            n = np.zeros(3)
            n[ax] = side
            pts.append(P)
            nrm.append(np.tile(n, (len(P), 1)))
    return np.vstack(pts), np.vstack(nrm)


_MP, _MN = zip(*[_box_surface(*BODY, 0.006)] + [_box_surface(lo, hi, 0.005) for lo, hi in BARS])
MODEL_P, MODEL_N = np.vstack(_MP), np.vstack(_MN)


def noisy_depth(dep_mm, key):
    rng = np.random.default_rng(zlib.crc32(key.encode()))
    z = dep_mm.astype(np.float32) / 1000.0
    valid = z > 0.15
    zn = z + rng.normal(0, 1, z.shape).astype(np.float32) * (0.0008 + 0.0015 * z * z)
    zn = np.round(zn * 1000) / 1000
    zn[~valid] = 0
    return zn


def depth_points(z, K, roi, mask=None, stride=2):
    x0, y0, x1, y1 = roi
    zz = z[y0:y1:stride, x0:x1:stride]
    vv, uu = np.mgrid[y0:y1:stride, x0:x1:stride]
    m = zz > 0
    if mask is not None:
        m &= mask[y0:y1:stride, x0:x1:stride] > 0
    K = np.asarray(K)
    u, v, d = uu[m], vv[m], zz[m]
    return np.stack([(u - K[0, 2]) * d / K[0, 0], (v - K[1, 2]) * d / K[1, 1], d], 1)


def icp_pose(z, K, init, roi=None, mask=None, iters=30, trim=0.8):
    h, w = z.shape
    roi = roi if roi is not None else roi_from(init, K, w, h, pad=0.15)
    if roi[2] - roi[0] < 8 or roi[3] - roi[1] < 8:
        return None
    P = depth_points(z, K, roi, mask)
    if len(P) < 150:
        return None
    Ti = np.linalg.inv(init)
    Q = (Ti[:3, :3] @ P.T).T + Ti[:3, 3]                        # 사전 Pod 좌표
    keep = np.all((Q > FOUP_LO - [0.05, 0.05, -0.012]) & (Q < FOUP_HI + 0.05), axis=1)
    Q = Q[keep]
    if len(Q) < 150:
        return None
    if len(Q) > 6000:
        Q = Q[np.random.default_rng(0).choice(len(Q), 6000, replace=False)]
    cam = Ti[:3, 3]                                             # 카메라 위치 (사전 Pod 좌표)
    vis = np.einsum("ij,ij->i", MODEL_N, cam - MODEL_P) > 0
    M, N = MODEL_P[vis], MODEL_N[vis]
    tree = cKDTree(M)
    A = np.eye(4)
    for it in range(iters):
        X = (A[:3, :3] @ Q.T).T + A[:3, 3]
        d, j = tree.query(X)
        thr = np.quantile(d, trim)
        s = d <= thr
        x, m, n = X[s], M[j[s]], N[j[s]]
        J = np.hstack([np.cross(x, n), n])
        r = np.einsum("ij,ij->i", m - x, n)
        try:
            dx = np.linalg.lstsq(J, r, rcond=None)[0]
        except np.linalg.LinAlgError:
            return None
        dR = rot(*dx[:3])
        D = np.eye(4)
        D[:3, :3], D[:3, 3] = dR, dx[3:]
        A = D @ A
        if np.linalg.norm(dx) < 1e-5:
            break
    if np.median(d) > 0.01:
        return None
    return init @ np.linalg.inv(A)
