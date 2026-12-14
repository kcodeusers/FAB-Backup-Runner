"""관찰 자세 찾기 (오프라인): 칸마다 '실제로 갈 수 있고 · 아무 데도 안 닿고 · Pod 키포인트 12개가 다 보이는' 그리퍼 카메라 자세

    python3 tools/obs_pose_search.py runs/templates/plan_input.pkl --out runs/templates/obs_q.json
왜: 닫힌 고리 시험의 관찰 자세(Pod 정면 0.55 m)는 L0_1 · L0_2 에서 팔이 접혀 자기충돌 / 차체 윗판에 닿음 (2026-12-13).
    순간이동이라 드러나지 않았음 -> 실제로 갈 수 있는 자세에서 찍어야 함
후보: 정면 관찰 자세를 Pod 앞면 가운데를 중심으로 좌우(az) · 위아래(el) 로 돌리고 거리(back) 를 바꿈
    (비전 학습 데이터 범위: 거리 0.17~0.6 m, 좌우 ±35°, 위아래 ±25°)
고르기: 갈 수 있는 것 중 정면에 가까운(|az| + |el|) · 거리 0.5 m 에 가까운 것
"""
import argparse
import importlib.util
import itertools
import json
import os
import pickle
import sys
from pathlib import Path

os.environ.setdefault("FAB_INSERT", "center")
import numpy as np  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parent))
import plan_sweep as PS  # noqa: E402
import controllers.rack_shelf_controller as RC  # noqa: E402
from common import fabmover2 as G  # noqa: E402

_spec = importlib.util.spec_from_file_location("podcommon", Path(__file__).resolve().parent / "pod_bench" / "common.py")
_pc = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_pc)
KP3D = _pc.KP3D
D_CV = np.diag([1.0, -1.0, -1.0, 1.0])


def Rax(axis, a):
    axis = np.asarray(axis, float) / np.linalg.norm(axis)
    K = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    return np.eye(3) + np.sin(a) * K + (1 - np.cos(a)) * K @ K


def shell(ik, D, obst, arm_obst):
    from common.self_collision import SelfCollider
    c = RC.RackShelfController.__new__(RC.RackShelfController)
    c.ik, c.use_links = ik, True
    c.obs, c.arm_obs = RC.Collider(obst), RC.Collider(arm_obst)
    c.selfc = SelfCollider(ik, clear=RC.MARGIN_SELF)
    c.stats = {"검사한 자세": 0}
    c.foups0 = {k: (np.asarray(p, float), float(y)) for k, (p, y) in D["foups"].items()}
    return c


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("input")
    ap.add_argument("--out", required=True)
    ap.add_argument("--top", type=int, default=0, help="주면 칸마다 점수 순 후보 이만큼을 cands 에 저장 (계획 검증용)")
    ap.add_argument("--near", default=None, help="칸별 넣기 시작 관절값 json: 주면 그 자세와 관절이 가까운 해를 고름 (관찰 -> 넣기가 같은 팔 꺾임)")
    a = ap.parse_args()
    RC.MARGIN_SELF = 0.010
    D = pickle.load(open(a.input, "rb"))
    base, _, obst, arm_obst, _ = PS.move_robot(D, 0, 0, 0)
    ik = PS.make_ik(D, base)
    c = shell(ik, D, obst, arm_obst)
    ctx = c._ctx(None, c.foups0, False, 1)
    K, (w, h), T_wc = np.asarray(D["K"]), D["img"], np.asarray(D["T_wrist_cam"])
    res = {}
    near = json.load(open(a.near)) if a.near else {}
    for name in D["picks"]:
        P, yaw = D["foups"][name]
        Rf = G.rotz(yaw)
        T_pod = np.eye(4)
        T_pod[:3, :3], T_pod[:3, 3] = Rf, P
        C = np.asarray(P, float) + Rf @ np.array([0.0, -0.127, 0.1065])       # 앞면 가운데
        cands = []
        for back, az, el in itertools.product((0.40, 0.45, 0.50, 0.55, 0.60), np.radians(np.arange(-35, 36, 5)),
                                              np.radians(np.arange(-5, 26, 5))):
            p0, R0 = G.wrist_target(P, yaw, 1, G.Y_INSERT, back=back)
            Ro = Rax([0, 0, 1], az) @ Rax(Rf @ np.array([1.0, 0, 0]), -el)       # el > 0: 위에서 내려다봄
            p1, R1 = C + Ro @ (p0 - C), Ro @ R0
            W = np.eye(4)
            W[:3, :3], W[:3, 3] = R1, p1
            Tc = W @ T_wc
            Tcp = D_CV @ np.linalg.inv(Tc) @ T_pod
            X = (Tcp[:3, :3] @ KP3D.T).T + Tcp[:3, 3]
            if (X[:, 2] < 0.2).any():
                continue
            uv = (K @ X.T).T
            uv = uv[:, :2] / uv[:, 2:]
            if (uv[:, 0] < 20).any() or (uv[:, 0] > w - 20).any() or (uv[:, 1] < 20).any() or (uv[:, 1] > h - 20).any():
                continue
            for q, _ in ik.solve(p1, R1):
                q = (q + np.pi) % (2 * np.pi) - np.pi
                if np.any(np.abs(q) > G.JOINT_LIM) or abs(q[2]) > np.radians(162):
                    continue
                if c._bad(q, G.Q_INSERT, ctx) is None:
                    # 비스듬할수록 비전 오차 큼 (L0_1 옆 20° 에서 4 mm 넘음, 2026-12-13) -> 좌우 3배 · 위아래 2배
                    score = 3 * abs(np.degrees(az)) + 2 * abs(np.degrees(el)) + 40 * abs(back - 0.5) + 0.02 * np.degrees(np.abs(q)).max()
                    if name in near:                      # 넣기 자세와 같은 꺾임: 관절 차이 최대값 (1° = 0.5 점)
                        dq = np.degrees(np.abs((q - np.asarray(near[name]) + np.pi) % (2 * np.pi) - np.pi)).max()
                        if dq > 120:
                            continue
                        score += 0.5 * dq
                    cands.append((score, back, float(np.degrees(az)), float(np.degrees(el)), q.tolist()))
        cands.sort(key=lambda x: x[0])
        if cands:
            s, back, az, el, q = cands[0]
            res[name] = dict(q=q, back=back, az=az, el=el, n_ok=len(cands),
                             cands=[dict(q=c_[4], back=c_[1], az=c_[2], el=c_[3], score=c_[0]) for c_ in cands[:a.top]])
            print(f"{name}: 거리 {back} m, 좌우 {az:+.0f}°, 위아래 {el:+.0f}° (갈 수 있는 후보 {len(cands)}개) q={np.degrees(q).round().astype(int).tolist()}")
        else:
            print(f"{name}: 갈 수 있는 관찰 자세 없음")
    json.dump(res, open(a.out, "w"), ensure_ascii=False, indent=1)


if __name__ == "__main__":
    main()
