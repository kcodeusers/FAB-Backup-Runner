"""Pod 비전 비교 공통: 데이터 읽기, 키포인트 -> PnP(RANSAC + LM) 6D, 오차 지표"""
import json
from pathlib import Path

import cv2
import numpy as np

XS, YF, ZB, ZT = 0.10625, -0.1121, 0.015, 0.213
XO, YH, HB, HT = 0.15125, -0.011, 0.050, 0.160
XB, BB, BT = 0.16625, 0.0425, 0.1675     # isaac/controllers/pod_label_controller.py 와 같아야 함
KP3D = np.array([[-XS, YF, ZT], [XS, YF, ZT], [XS, YF, ZB], [-XS, YF, ZB],
                 [-XO, YH, HT], [-XB, YH, BT], [-XB, YH, BB], [-XO, YH, HB],
                 [XO, YH, HT], [XB, YH, BT], [XB, YH, BB], [XO, YH, HB]], np.float64)


def load(data, split):
    return [json.loads(l) for l in open(Path(data) / "meta" / f"{split}.jsonl")]


def pnp(uv, ok, K, idx=None):
    """uv (N,2), ok (N,) bool -> 4x4 T_cam_pod 또는 None. 점 4개 이상 필요"""
    idx = np.arange(len(KP3D)) if idx is None else np.asarray(idx)
    m = np.asarray(ok, bool)
    if m.sum() < 4:
        return None
    P, q = KP3D[idx][m], np.asarray(uv, np.float64)[m]
    K = np.asarray(K, np.float64)
    try:
        if m.sum() >= 6:
            good, rv, tv, inl = cv2.solvePnPRansac(P, q, K, None, reprojectionError=4.0, flags=cv2.SOLVEPNP_EPNP)
            if not good or inl is None or len(inl) < 4:
                return None
            P, q = P[inl[:, 0]], q[inl[:, 0]]
        else:
            good, rv, tv = cv2.solvePnP(P, q, K, None, flags=cv2.SOLVEPNP_ITERATIVE)
            if not good:
                return None
        rv, tv = cv2.solvePnPRefineLM(P, q, K, None, rv, tv)
    except cv2.error:
        return None
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = cv2.Rodrigues(rv)[0], tv[:, 0]
    return T


def pose_err(T, Tgt):
    """(위치 mm, 회전 °). 회전은 대칭 고려 안 함 — 문 방향이 다르므로 Pod 는 대칭 아님"""
    T, Tgt = np.asarray(T), np.asarray(Tgt)
    dt = 1000 * np.linalg.norm(T[:3, 3] - Tgt[:3, 3])
    c = (np.trace(T[:3, :3].T @ Tgt[:3, :3]) - 1) / 2
    return dt, float(np.degrees(np.arccos(np.clip(c, -1, 1))))


def summary(errs, n_total):
    e = np.array([x for x in errs if x is not None])
    if len(e) == 0:
        return {"성공률": 0.0}
    return {"자세 나옴": round(len(e) / n_total, 4), "평균 mm": round(float(e[:, 0].mean()), 2),
            "P95 mm": round(float(np.percentile(e[:, 0], 95)), 2), "평균 °": round(float(e[:, 1].mean()), 3),
            "P95 °": round(float(np.percentile(e[:, 1], 95)), 3),
            "3mm·2° 안": round(float(((e[:, 0] <= 3) & (e[:, 1] <= 2)).sum() / n_total), 4)}
