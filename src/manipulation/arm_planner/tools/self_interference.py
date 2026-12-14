"""계획 검증: 팔 · 그리퍼 겉모양 메시끼리(자기간섭) + 겉모양 메시 vs 차체 · 랙 충돌 상자 (Isaac 없이)

    python3 tools/self_interference.py 입력.pkl 메시.npz 계획.pkl [--dx --dy --dyaw]
    입력.pkl: fabmover_rack_main.py --dump (link_off 에 손목3 · 툴 어댑터 · 그리퍼 포함), 메시.npz: tools/extract_link_meshes.py
    계획.pkl: plan_sweep.py --save-plans 결과

판정: 이웃이 아닌 링크 메시 점 사이 최소 거리 < CLEAR, 또는 메시 점이 차체 · 랙 상자 안
(계획기는 링크를 외곽 상자로 근사 -> 이 도구가 실제 모양 기준의 두 번째 검사, 2026-12-12 화면에서 손목이 위팔에 파묻힌 것을 계기로)
"""
import argparse
import pickle
import sys
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
sys.argv, _argv = sys.argv[:1], sys.argv
import plan_sweep as PS  # noqa: E402  (isaacsim 흉내 + 경로)
sys.argv = _argv
from common import fabmover2 as G  # noqa: E402
from controllers.rack_shelf_controller import minjerk, sample  # noqa: E402

RANK = {"arm_shoulder_link": 0, "arm_upper_arm_link": 1, "arm_forearm_link": 2, "arm_wrist_1_link": 3,
        "arm_wrist_2_link": 4, "arm_wrist_3_link": 5, "gripper_fixed": 7, "gripper_moving": 7, "gripper_center": 7, "gripper_cam": 7}
CLEAR = 0.005          # 겉모양끼리 5 mm 안이면 간섭 (점 간격 5 mm 로 줄여서 씀)
VOXEL = 0.005


def voxel(P, s=VOXEL):
    k = np.floor(P / s).astype(np.int64)
    _, i = np.unique(k, axis=0, return_index=True)
    return P[np.sort(i)]


class Checker:
    def __init__(self, D, meshes, dx=0.0, dy=0.0, dyaw=0.0):
        base, foups, obst, arm_obst, home = PS.move_robot(D, dx, dy, dyaw)
        self.ik = PS.make_ik(D, base)
        self.pts = {n: voxel(meshes[n]) for n in RANK if n in meshes and n in self.ik.link_off}
        if G.CAMERA in ("top", "front") and "gripper_fixed" in self.pts:   # 카메라를 몸체 위로: 옛 카메라 점 빼고 새 상자 점
            from common.self_collision import box_points, top_camera
            gp = self.pts["gripper_fixed"]
            self.pts["gripper_fixed"] = gp[gp[:, 1] >= G.CAM_CUT_Y]
            top_camera(self.ik)
            self.pts["gripper_cam"] = voxel(box_points(*G.CAM_TOP_BOX))
        if G.GRIPPER in ("center", "rail"):                      # 제안 그리퍼: 팀 그리퍼 메시 대신 상자 겉면 점
            from common.self_collision import center_gripper
            P = center_gripper(self.ik)[0]
            self.pts.pop("gripper_fixed", None)
            self.pts.pop("gripper_moving", None)
            self.pts["gripper_center"] = voxel(P)
        self.body = [(n.split("/")[-1], o) for n, o in arm_obst if "FABMOVER" in n]
        fr = {n: self.ik.link_off[n][0] for n in self.pts}       # 같은 DH 좌표에 붙은 링크끼리(손목3 · 그리퍼)는 서로 안 움직여 뺌
        self.pairs = [(a, b) for a in self.pts for b in self.pts
                      if RANK[a] < RANK[b] and RANK[b] - RANK[a] >= 2 and fr[a] != fr[b]]

    def world(self, q):
        Ts, T = [], self.ik.Tb @ self.ik.Bd
        for i in range(6):
            T = T @ G._dh(q[i], G.UR_D[i], G.UR_A[i], G.UR_ALPHA[i])
            Ts.append(T)
        out = {}
        for n, P in self.pts.items():
            k, X = self.ik.link_off[n]
            W = Ts[k - 1] @ X
            out[n] = P @ W[:3, :3].T + W[:3, 3]
        return out

    def check(self, q):
        """[(종류, a, b, 거리 mm)] 간섭 목록"""
        W = self.world(q)
        bad = []
        for a, b in self.pairs:
            lo = np.maximum(W[a].min(0), W[b].min(0)) - CLEAR
            hi = np.minimum(W[a].max(0), W[b].max(0)) + CLEAR
            if np.any(lo > hi):
                continue
            d, _ = cKDTree(W[b]).query(W[a], k=1, distance_upper_bound=CLEAR)
            m = float(np.min(d))
            if m < CLEAR:
                bad.append(("자기", a, b, m * 1000))
        for n, P in W.items():
            if n == "arm_shoulder_link":
                continue
            for bn, (c, R, h) in self.body:
                L = (P - c) @ R
                inside = np.all(np.abs(L) < h, axis=1)
                if inside.any():
                    depth = float(np.min(h - np.abs(L[inside]), axis=1).max())
                    bad.append(("차체", n, bn, -depth * 1000))
        return bad


def check_plan(ck, PF, fps=15):
    hits = {}
    t = 0.0
    for sg in PF["segments"]:
        n = max(2, int(sg.T * fps))
        for k in range(n):
            x = minjerk(k / (n - 1)) * (len(sg.qs) - 1)
            for kind, a, b, d in ck.check(sample(sg.qs, x)):
                key = (kind, a.replace("arm_", "").replace("_link", ""), b.replace("arm_", "").replace("_link", ""), sg.label)
                h = hits.setdefault(key, [t + k / (n - 1) * sg.T, 0, d])
                h[1] += 1
                h[2] = min(h[2], d)
        t += sg.T
    return hits


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("dump")
    ap.add_argument("meshes")
    ap.add_argument("plans", nargs="+")
    a = ap.parse_args()
    D = pickle.load(open(a.dump, "rb"))
    M = dict(np.load(a.meshes))
    n_ok = 0
    for pf in a.plans:
        PF = pickle.load(open(pf, "rb"))
        ck = Checker(D, M, PF.get("dx", 0), PF.get("dy", 0), PF.get("dyaw", 0))
        hits = check_plan(ck, PF)
        n_ok += not hits
        print(f"== {Path(pf).name}: {'간섭 없음' if not hits else f'간섭 {len(hits)}가지'}")
        for (kind, x, y, lab), (t0, c, d) in sorted(hits.items(), key=lambda kv: kv[1][0])[:30]:
            print(f"   t={t0:6.1f}s [{kind}] {x} <-> {y} '{lab}' {c}프레임, 최소 {d:+.0f} mm")
    print(f"[SELF] 간섭 없음 {n_ok}/{len(a.plans)}")


if __name__ == "__main__":
    main()
