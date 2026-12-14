"""Controller: Pod 정답 라벨 — 키포인트 12개 투영 · 보임 판정, 박스, 마스크, 깊이 무효 처리

키포인트 (Pod 로컬, assets/foup/foup_custom.usda 치수. x 오른쪽 = 손잡이, y 앞(카메라) -> 뒤(문), z 위, 원점 바닥 가운데)
    0~3  몸체 앞면 모서리: 왼위, 오른위, 오른아래, 왼아래        (y = -0.1121)
    4~7  왼쪽 손잡이 막대 앞면: 틈 쪽 위, 바깥 위, 바깥 아래, 틈 쪽 아래  (y = -0.011)
    8~11 오른쪽 손잡이 막대 앞면: 같은 순서
    -> 틈 쪽 위 · 아래 = 손가락이 들어가는 틈의 바깥 모서리. 앞면 4점(한 평면) + 손잡이 8점(10 cm 뒤)이라 PnP 가 안정적
    (처음엔 틈 안쪽 모서리(몸체 옆면)를 썼으나 정면에서 늘 몸체에 가려 0 % 보임 -> 막대 바깥 모서리로 바꿈, 2026-12-12)
    문(로컬 +y, 몸체보다 2 cm 넓음)이 반대쪽이라 앞뒤 구분됨
좌우 뒤집기 짝(학습 증강용 flip_idx): 0<->1, 2<->3, 4~7 <-> 8~11
보임: 2 = 보임, 1 = 화면 안이지만 가려짐(깊이가 더 가까움), 0 = 화면 밖 (COCO 규칙)
"""
import numpy as np

XS, YF, ZB, ZT = 0.10625, -0.1121, 0.015, 0.213          # 몸체 옆면, 앞면, 아래, 위
XO, YH, HB, HT = 0.15125, -0.011, 0.050, 0.160            # 손잡이 막대 안쪽, 손잡이 앞면, 틈 아래, 틈 위
XB, BB, BT = 0.16625, 0.0425, 0.1675                     # 막대(Grip) 바깥쪽, 아래 끝, 위 끝 (usda Grip: z 0.105 ± 0.0625)
KEYPOINTS = np.array([
    [-XS, YF, ZT], [XS, YF, ZT], [XS, YF, ZB], [-XS, YF, ZB],
    [-XO, YH, HT], [-XB, YH, BT], [-XB, YH, BB], [-XO, YH, HB],
    [XO, YH, HT], [XB, YH, BT], [XB, YH, BB], [XO, YH, HB],
])
KP_NAMES = ["face_tl", "face_tr", "face_br", "face_bl",
            "lbar_it", "lbar_ot", "lbar_ob", "lbar_ib",
            "rbar_it", "rbar_ot", "rbar_ob", "rbar_ib"]
FLIP_IDX = [1, 0, 3, 2, 8, 9, 10, 11, 4, 5, 6, 7]
DEPTH_MIN_M = 0.15            # Gemini 2 공식 최소 깊이 -> 그보다 가까우면 0(무효)
OCC_TOL_M = 0.012


class PodLabelController:
    def __init__(self, K, w, h):
        self.K, self.w, self.h = np.asarray(K, float), w, h

    def project(self, T_cam_pod, pts=KEYPOINTS):
        P = (np.asarray(T_cam_pod)[:3, :3] @ pts.T).T + np.asarray(T_cam_pod)[:3, 3]
        uv = (self.K @ P.T).T
        return uv[:, :2] / uv[:, 2:3], P[:, 2]

    def forward(self, T_cam_pod, depth_m, sem):
        """depth_m: 화면 깊이(m, 렌더 정답), sem: (data, idToLabels) -> 라벨 dict 또는 None(대상이 안 보임)"""
        data, id2 = sem
        ids = [int(k) for k, v in id2.items() if "pod_target" in str(v.get("class", ""))]
        mask = np.isin(data, ids) if ids else np.zeros(data.shape, bool)
        if mask.sum() < 200:
            return None
        ys, xs = np.nonzero(mask)
        box = [int(xs.min()), int(ys.min()), int(xs.max()) + 1, int(ys.max()) + 1]
        uv, z = self.project(T_cam_pod)
        kps = []
        for (u, v), zz in zip(uv, z):
            iu, iv = int(round(u)), int(round(v))
            if zz <= 0 or not (0 <= iu < self.w and 0 <= iv < self.h):
                kps.append([float(u), float(v), 0])
                continue
            win = depth_m[max(iv - 2, 0):iv + 3, max(iu - 2, 0):iu + 3]
            vis = 2 if np.nanmax(win) >= zz - OCC_TOL_M else 1        # 둘레 5x5 중 하나라도 그 점 깊이에 닿으면 보임 (모서리)
            kps.append([float(u), float(v), vis])
        dep = depth_m.astype(np.float32).copy()
        dep[~np.isfinite(dep) | (dep < DEPTH_MIN_M)] = 0.0
        return {"box": box, "kps": kps, "mask": mask.astype(np.uint8) * 255, "depth_mm": (dep * 1000).astype(np.float16),
                "n_vis": int(sum(k[2] == 2 for k in kps)), "near_invalid": float((depth_m < DEPTH_MIN_M).mean())}
