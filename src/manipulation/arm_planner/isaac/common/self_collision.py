"""팔 · 그리퍼 자기충돌 검사 (계획기용, 실제 겉모양 메시 기준)

1단계: 링크마다 표면 점을 k-means 로 묶은 구들 (tools/build_link_spheres.py -> link_spheres.npz). 구끼리 안 겹치면 통과
2단계: 겹친 구 쌍만 그 묶음의 실제 점끼리 최소 거리 < clear 이면 충돌
-> 결과는 모든 점끼리 거리 검사와 같고(묶음 구가 점을 빠짐없이 덮음), 링크 외곽 상자처럼 과검출하지 않음
2026-12-12: 화면에서 랙 아랫단을 잡을 때 그리퍼가 위팔에 파묻힘 -> 계획기에 자기충돌 검사가 없었음
"""
from pathlib import Path

import numpy as np

from common import fabmover2 as G

RANK = {"arm_shoulder_link": 0, "arm_upper_arm_link": 1, "arm_forearm_link": 2, "arm_wrist_1_link": 3,
        "arm_wrist_2_link": 4, "arm_wrist_3_link": 5, "gripper_fixed": 7, "gripper_moving": 7, "gripper_center": 7, "gripper_cam": 7}
SPHERES = Path(__file__).with_name("link_spheres.npz")
_CENTER = {}


def box_points(a, b, step=0.004):
    a, b = np.asarray(a, float), np.asarray(b, float)
    n = np.maximum(2, np.ceil((b - a) / step).astype(int) + 1)
    X, Y, Z = np.meshgrid(*[np.linspace(a[i], b[i], n[i]) for i in range(3)], indexing="ij")
    P = np.stack([X.ravel(), Y.ravel(), Z.ravel()], 1)
    return P[np.any(np.isclose(P, a, atol=1e-9) | np.isclose(P, b, atol=1e-9), axis=1)]


def top_camera(ik, n_sph=8):
    """--camera top: 새 카메라 상자 겉면 점을 가짜 링크 gripper_cam (손목 좌표 = DH6 @ Tt) 로"""
    from scipy.cluster.vq import kmeans2
    ik.link_off["gripper_cam"] = (6, np.asarray(ik.Tt, float).copy())
    P = box_points(*G.CAM_TOP_BOX)
    C, lab = kmeans2(P, n_sph, minit="++", seed=0)
    keep = [i for i in range(len(C)) if np.any(lab == i)]
    C = np.array([P[lab == i].mean(0) for i in keep])
    lab = np.argmin(((P[:, None] - C[None]) ** 2).sum(-1), 1)
    r = np.array([np.linalg.norm(P[lab == i] - C[i], axis=1).max() for i in range(len(C))])
    return P, C, r, [P[lab == i] for i in range(len(C))]


def cut_old_camera(C, r, groups):
    """팀 그리퍼 고정부 메시 묶음에서 옛 카메라 · 브래킷 점(y < CAM_CUT_Y, 링크 좌표) 을 뺌"""
    C2, r2, g2 = [], [], []
    for g in groups:
        g = g[g[:, 1] >= G.CAM_CUT_Y]
        if len(g):
            c = g.mean(0)
            C2.append(c); r2.append(np.linalg.norm(g - c, axis=1).max()); g2.append(g)
    return np.array(C2), np.array(r2), g2


def center_gripper(ik, n_sph=60):
    """center 그리퍼(제안 모양): 상자 겉면 점(손목 좌표, 가장 넓게 벌린 상태)을 가짜 링크 gripper_center 로.
    손목 좌표 = DH6 @ Tt 이므로 link_off = (6, Tt). 반환 (점, 구 중심, 구 반지름, 묶음별 점)"""
    ik.link_off["gripper_center"] = (6, np.asarray(ik.Tt, float).copy())
    if "c" not in _CENTER:
        from scipy.cluster.vq import kmeans2
        P = G.gripper_surface_points(G.Q_OPEN_WIDE)
        C, lab = kmeans2(P, n_sph, minit="++", seed=0)
        C = np.array([P[lab == i].mean(0) for i in range(n_sph) if np.any(lab == i)])
        lab = np.argmin(((P[:, None] - C[None]) ** 2).sum(-1), 1)
        r = np.array([np.linalg.norm(P[lab == i] - C[i], axis=1).max() for i in range(len(C))])
        _CENTER["c"] = (P, C, r, [P[lab == i] for i in range(len(C))])
    return _CENTER["c"]


class SelfCollider:
    def __init__(self, ik, path=SPHERES, clear=0.005):
        d = dict(np.load(path))
        self.ik, self.clear = ik, clear
        self.L = {}
        center = G.GRIPPER in ("center", "rail") and hasattr(ik, "link_off")
        if center:
            _, C, r, groups = center_gripper(ik)
            self.L["gripper_center"] = (C, r, groups)
        for n in RANK:
            if center and n in ("gripper_fixed", "gripper_moving"):
                continue                                    # 팀 그리퍼 메시 대신 center 모양
            if n + "__c" in d and n in getattr(ik, "link_off", {}):
                P, lab = d[n + "__p"], d[n + "__l"]
                self.L[n] = (d[n + "__c"], d[n + "__r"], [P[lab == i] for i in range(len(d[n + "__c"]))])
                if n == "gripper_fixed" and G.CAMERA in ("top", "front"):
                    self.L[n] = cut_old_camera(*self.L[n])
        if G.CAMERA in ("top", "front") and not center and hasattr(ik, "link_off"):
            _, C, r, groups = top_camera(ik)
            self.L["gripper_cam"] = (C, r, groups)
        fr = {n: ik.link_off[n][0] for n in self.L}
        # 이웃 링크(관절로 붙음) · 같은 DH 좌표(손목3 · 그리퍼, 서로 안 움직임)는 뺌
        self.pairs = [(a, b) for a in self.L for b in self.L
                      if RANK[a] < RANK[b] and RANK[b] - RANK[a] >= 2 and fr[a] != fr[b]]

    def ok(self):
        return bool(self.pairs)

    def hit(self, q):
        """충돌하면 (링크 a, 링크 b), 아니면 None"""
        Ts, T = [], self.ik.Tb @ self.ik.Bd
        for i in range(6):
            T = T @ G._dh(q[i], G.UR_D[i], G.UR_A[i], G.UR_ALPHA[i])
            Ts.append(T)
        W = {}
        for n in self.L:
            k, X = self.ik.link_off[n]
            W[n] = Ts[k - 1] @ X
        for a, b in self.pairs:
            Ca, ra, Pa = self.L[a]
            Cb, rb, Pb = self.L[b]
            Ra, ta, Rb, tb = W[a][:3, :3], W[a][:3, 3], W[b][:3, :3], W[b][:3, 3]
            ca, cb = Ca @ Ra.T + ta, Cb @ Rb.T + tb
            D = np.linalg.norm(ca[:, None] - cb[None], axis=2) < ra[:, None] + rb[None] + self.clear
            if not D.any():
                continue
            for i, j in zip(*np.nonzero(D)):
                pa = Pa[i] @ Ra.T + ta
                pb = Pb[j] @ Rb.T + tb
                if np.min(((pa[:, None] - pb[None]) ** 2).sum(-1)) < self.clear ** 2:
                    return a, b
        return None
