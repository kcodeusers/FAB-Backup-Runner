"""Controller: 비전 닫힌 고리 시험 한 번의 판단 — 오차 뽑기 · 관찰 자세 · 비전 요청 · 실행 궤적 판정

    한 시험: 선반 칸의 Pod 를 명목 자리에서 (정차 + 칸) 오차만큼 옮겨 둠 (로봇은 모름)
      -> 명목 자리 기준 관찰 자세(넣기 자세에서 0.55 m 물러남)로 팔을 둠 -> 그리퍼 Gemini 2 로 RGB · 깊이 찍음
      -> 비전 서버가 추정한 Pod 자세로 계획기(RackShelfController)가 집기 -> 랙 S1 놓기를 계획 -> 물리 재생
    판정
      넣기 충돌: 재생하는 동안(잡기 전) 매 프레임 그리퍼 상자(PR #14)가 진짜 Pod 부품(몸체 · 손잡이 막대 · 위아래 팔)과 겹치면 실패
                 (오므리는 손가락 끝이 몸체 옆면에 닿는 것은 정상 — Phase 0 판정과 같은 규칙, 실행된 궤적으로)
      놓기 오차: 랙 S1 에 놓인 Pod 와 칸 가운데의 차이 (잡을 때 틀린 만큼 비뚤게 놓임)
      성공 = 자세 나옴 + 계획 나옴 + 넣기 충돌 없음 + 놓기 오차 15 mm · 3° 이내
    정답 자세는 Pod 를 옮겨 두는 데와 판정에만 씀 (oracle 방법만 예외: 상한 기준선)
"""
import json
import math
import sys
import time
from pathlib import Path

import numpy as np

from common import fabmover2 as G

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools"))
import grasp_tolerance as GT  # noqa: E402

D_CV = np.diag([1.0, -1.0, -1.0, 1.0])
TIPS = GT.TIPS


def T_of(p, R):
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, p
    return T


class VisionLoopController:
    def __init__(self, ik, server_dir, err_t=0.03, err_yaw=4.0, back_obs=0.55, timeout=120.0):
        self.ik, self.dir = ik, Path(server_dir)
        self.err_t, self.err_yaw, self.back_obs, self.timeout = err_t, err_yaw, back_obs, timeout
        # 판정용 Pod 부품: 계획기(RackShelfController._foup_parts)와 같은 모양 — 바닥판 · 몸체(문 포함) · 손잡이 막대 · 위아래 팔
        parts = {"base": ([-0.11625, -0.127, 0.0], [0.11625, 0.127, 0.015]),
                 "body": ([-G.BODY_HALF_W, -0.112, 0.015], [G.BODY_HALF_W, 0.112, 0.213])}
        for side, sg in (("R", 1), ("L", -1)):
            for k, (lo, hi) in {"bar": ([0.15125, -0.011, 0.0425], [0.16625, 0.011, 0.1675]),
                                "bot": ([0.10625, -0.011, 0.035], [0.15875, 0.011, 0.05]),
                                "top": ([0.10625, -0.011, 0.16], [0.15875, 0.011, 0.175])}.items():
                lo2, hi2 = (lo, hi) if sg > 0 else ([-hi[0], lo[1], lo[2]], [-lo[0], hi[1], hi[2]])
                parts[f"{k}_{side}"] = (np.array(lo2), np.array(hi2))
        self.parts = {k: G.box_to_obb(np.asarray(a), np.asarray(b)) for k, (a, b) in parts.items()}

    def trial_error(self, k, j=0):
        """시험 k 의 오차 (방법끼리 같은 오차를 쓰도록 k · j 로 고정). j: 정답으로도 계획이 안 되는 오차면 다음 후보"""
        rng = np.random.default_rng(1000 + k * 100 + j)
        return rng.uniform(-self.err_t, self.err_t, 2), math.radians(rng.uniform(-self.err_yaw, self.err_yaw))

    def true_pose(self, nominal, k, j=0):
        (p, yaw) = nominal
        dxy, dyaw = self.trial_error(k, j)
        return np.array([p[0] + dxy[0], p[1] + dxy[1], p[2]]), yaw + dyaw

    def observe_q(self, nominal):
        """관찰 자세: 넣기 자세에서 back_obs(0.55 m, Pod 전체가 보이는 거리) 만큼 물러남. IK 가 없으면 ±0.05 · ±0.10 m 바꿔 봄"""
        p, yaw = nominal
        for d in (0.0, -0.05, 0.05, -0.10, 0.10):
            pw, Rw = G.wrist_target(p, yaw, 1, G.Y_INSERT, back=self.back_obs + d)
            q, _ = self.ik.solve_near(pw, Rw, G.HOME_Q, limit=G.JOINT_LIM)
            if q is not None and abs(q[2]) < np.radians(162):
                self.last_back = self.back_obs + d
                return q
        return None

    def request(self, rid, method, rgb_bgr, depth_mm, K, prior_cv):
        np.savez(self.dir / f"part_{rid}.npz", rgb=rgb_bgr, depth_mm=depth_mm.astype(np.float16), K=np.asarray(K),
                 prior=prior_cv, method=method)                       # 다 쓴 뒤 이름을 바꿔야 서버가 덜 쓴 파일을 읽지 않음
        (self.dir / f"part_{rid}.npz").rename(self.dir / f"req_{rid}.npz")
        f = self.dir / f"res_{rid}.json"
        t0 = time.time()
        while not f.exists():
            if time.time() - t0 > self.timeout:
                return None, None, "서버 응답 없음"
            time.sleep(0.01)
        d = json.loads(f.read_text())
        f.unlink()
        return (None if d["T"] is None else np.asarray(d["T"])), d["ms"], d["note"]

    # ---------- 실행 궤적 판정 ----------
    def insert_hit(self, arm_q, grip_q, T_w_pod_true, label=""):
        """잡기 전 한 프레임: 그리퍼 상자 vs 진짜 Pod 부품 -> 처음 겹친 '상자-부품' 또는 None"""
        p, R = self.ik.fk(arm_q)
        T = np.linalg.inv(T_w_pod_true) @ T_of(p, R)
        if np.linalg.norm(T[:3, 3]) > 0.6:
            return None
        for bn, (lo, hi) in G.gripper_boxes(grip_q).items():
            ob = G.box_to_obb(lo, hi, T[:3, :3], T[:3, 3])
            for pn, op in self.parts.items():
                if pn == "body" and bn in TIPS and str(label).endswith("잡기"):     # 오므리는 중: 손가락 끝 ~ 몸체 옆면은 잡는 면
                    continue
                if G.obb_overlap(ob, op, 0.0):
                    return f"{bn}-{pn}"
        return None

    @staticmethod
    def place_error(p, R, slot):
        P, yaw = slot
        e = (np.asarray(p) - P) * 1000
        dyaw = math.degrees((math.atan2(R[1, 0], R[0, 0]) - yaw + math.pi) % (2 * math.pi) - math.pi)
        return float(np.hypot(e[0], e[1])), float(e[2]), dyaw
