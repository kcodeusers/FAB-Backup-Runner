"""Controller: 데이터 한 장의 시점 정하기 — 로봇이 어디 서고(정차 오차 포함) 팔을 어떻게 두는지

    1) 대상 Pod 앞에 정차: 팔 받침이 Pod 가운데에서 앞(로봇 쪽)으로 0.75~0.95 m, 옆으로 ±0.25 m, 차체 뒤(팔 쪽)가 Pod 를 봄
       + AMR 정차 오차 (x · y ±5 cm, yaw ±5°). 차체가 선반 · 장비 · 벽에 겹치면 다시 뽑음
       로봇 자기 랙(S1~S4) 장면은 다른 장소의 정차 자리에서 자기 랙 Pod 를 봄
    2) 손목: 계획기와 같은 넣기 자세(fabmover2.wrist_target)에서 back(손가락 끝 ~ 넣은 자리) 만큼 물러남
       back 0.02~0.17 m = 손가락이 손잡이 틈에 들어가는 중 (작은 흔들림만)
       back 0.17~0.60 m = 다가가는 중 -> Pod 앞면 가운데를 중심으로 돌려 보는 각도를 바꿈 (좌우 ±35°, 위아래 ±25°, 롤 ±10°)
       + 카메라 자리에서 작은 회전(±6°)과 옆 · 위 이동(±0.10 m x 거리 비율)
    3) 해석 IK 8 해 중 관절 한계 안 · 팔 링크 / 그리퍼 / 카메라가 주변(선반 · 장비 · 차체 · 랙 · 대상 Pod)과 1 cm 이상 떨어진 해
       (팔 자세는 화면에 거의 안 보이므로 HOME 에 가장 가까운 해)
    4) 카메라 예측 자세로 키포인트를 미리 투영해 6개 이상 화면 안이어야 렌더 (헛 렌더 줄임)
"""
import math

import numpy as np

from common import fabmover2 as G

FOUP_KP = np.array([[x, -0.1121, z] for x in (-0.10625, 0.10625) for z in (0.015, 0.213)] +
                   [[x, -0.011, z] for x in (-0.16625, -0.15125, 0.15125, 0.16625) for z in (0.05, 0.16)])
FACE_Y, FACE_ZC = -0.1121, 0.107   # Pod 앞면(로컬 y), 앞면 가운데 높이


def axis_rot(a, th):
    a = np.asarray(a, float) / np.linalg.norm(a)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(th) * K + (1 - math.cos(th)) * K @ K


class PodViewController:
    def __init__(self, task, ik, K, w, h, margin=0.01):
        self.t, self.ik, self.K, self.w, self.h, self.m = task, ik, np.asarray(K, float), w, h, margin
        self.X_gf = ik.link_off["gripper_fixed"][1]          # DH6 -> gripper_fixed
        self.stats = {"차체 겹침": 0, "IK 없음": 0, "충돌": 0, "화면 밖": 0, "통과": 0}

    # ---------- 정차 ----------
    def stop_pose(self, rng, xyz, yaw, c):
        n = G.rotz(yaw) @ np.array([0.0, -1.0, 0.0])          # Pod 앞면 법선 (로봇 쪽)
        lat = G.rotz(yaw) @ np.array([1.0, 0.0, 0.0])
        for _ in range(30):
            d, o = rng.uniform(*c["stand"]), rng.uniform(-c["lat"], c["lat"])
            arm = xyz[:2] + n[:2] * d + lat[:2] * o
            ryaw = math.atan2(n[1], n[0]) + math.radians(rng.uniform(-c["stop_yaw"], c["stop_yaw"]))
            mx, my = self.t.T_root_inertia[0, 3], self.t.T_root_inertia[1, 3]
            rxy = arm - G.rotz(ryaw)[:2, :2] @ np.array([mx, my]) + rng.uniform(-c["stop_t"], c["stop_t"], 2)
            rp = (float(rxy[0]), float(rxy[1]), ryaw)
            body = self.t.body_obbs(rp)
            env = self._near_env(rxy, 1.8)
            if not any(G.obb_overlap(b, e, 0.02) for _, b in body for _, e in env):
                return rp
            self.stats["차체 겹침"] += 1
        return None

    def _near_env(self, xy, r):
        return [(nm, o) for nm, o in self.t.env_boxes if np.linalg.norm(np.maximum(np.abs(o[0][:2] - xy) - o[2][:2], 0)) < r]

    # ---------- 손목 ----------
    def wrist_pose(self, rng, xyz, yaw, s, c):
        ins = rng.random() < c["p_insert"]
        back = rng.uniform(0.02, 0.17) if ins else rng.uniform(*c["back"])
        p, R = G.wrist_target(xyz, yaw, s, G.Y_INSERT, back=back)
        Rf = G.rotz(yaw)
        sc = 0.1 if ins else 1.0
        piv = xyz + Rf @ np.array([0.0, FACE_Y, FACE_ZC])
        a_yaw = math.radians(rng.uniform(-c["yaw"], c["yaw"])) * sc
        a_pit = math.radians(rng.uniform(-c["pitch"], c["pitch"])) * sc
        a_rol = math.radians(rng.uniform(-c["roll"], c["roll"])) * sc
        Ro = axis_rot([0, 0, 1], a_yaw) @ axis_rot(Rf[:, 0], a_pit) @ axis_rot(Rf[:, 1], a_rol)
        p, R = piv + Ro @ (p - piv), Ro @ R
        lens = p + R @ self.t_wrist_cam()[:3, 3]
        Rl = axis_rot(rng.normal(size=3), math.radians(rng.uniform(0, c["cam_rot"])) * sc)
        R2 = Rl @ R
        sh = (Rf[:, 0] * rng.uniform(-1, 1) + np.array([0, 0, 1.0]) * rng.uniform(-1, 1)) * c["shift"] * sc * min(back / 0.4, 1.0)
        p2 = lens - R2 @ self.t_wrist_cam()[:3, 3] + sh
        info = {"back": round(float(back), 4), "insert": bool(ins), "orbit_yaw": round(math.degrees(a_yaw), 2),
                "orbit_pitch": round(math.degrees(a_pit), 2), "orbit_roll": round(math.degrees(a_rol), 2)}
        return p2, R2, info

    def t_wrist_cam(self):
        if not hasattr(self, "_twc"):
            self._twc = np.linalg.inv(self.ik.Tt) @ self.X_gf @ self.t.T_gf_cam     # 손목3 -> 카메라
        return self._twc

    # ---------- 검사 ----------
    def _hits(self, q, rp, tgt, env):
        body = self.t.body_obbs(rp)
        Tw = self.ik.Tb @ self.ik.Bd @ G.ur_fk(q)
        grip = [G.box_to_obb(lo, hi, (Tw @ self.ik.Tt)[:3, :3], (Tw @ self.ik.Tt)[:3, 3])
                for lo, hi in G.gripper_boxes(G.Q_INSERT).values()]
        arm = [o for n, o in self.ik.link_obbs(q) if n not in ("arm_shoulder_link",)]
        obst = [o for _, o in env] + [o for _, o in body]
        for a in arm + grip:
            for b in obst:
                if G.obb_overlap(a, b, self.m):
                    return True
        if tgt is not None:
            for a in arm + grip:
                if G.obb_overlap(a, tgt, self.m):
                    return True
        return False

    def view(self, rng, place, c, stop_from=None):
        """place = (이름, 종류, xyz, yaw). 성공하면 dict(rp, q, s, T_w_pod, cam_pred, info) / 실패 None"""
        name, kind, xyz, yaw = place
        rp = None
        if kind == "rack":
            sp = stop_from
            rp = self.stop_pose(rng, sp[2], sp[3], c)
            if rp is None:
                return None
            xyz, yaw = self.t.rack_slot_world(rp, name[5:])
        # Pod 칸 안 오차
        pyaw = yaw + math.radians(rng.uniform(-c["pod_r"], c["pod_r"]))
        pp = xyz + np.r_[G.rotz(yaw)[:2, :2] @ rng.uniform(-c["pod_t"], c["pod_t"], 2), 0.0]
        if rp is None:
            rp = self.stop_pose(rng, xyz, yaw, c)
            if rp is None:
                return None
        bp, bq = self.t.inertia_pose(rp)
        self.ik.set_base(bp, bq)
        env = self._near_env(np.asarray(xyz[:2]), 1.6)
        s = int(rng.choice([1, -1], p=[c["p_up"], 1 - c["p_up"]]))
        for _ in range(6):
            pw, Rw, info = self.wrist_pose(rng, xyz, yaw, s, c)     # 명목 칸 기준 (로봇은 Pod 오차를 모름)
            sols = []
            for q, _b in self.ik.solve(pw, Rw):
                q = G.HOME_Q + (q - G.HOME_Q + np.pi) % (2 * np.pi) - np.pi
                if np.any(np.abs(q) > G.JOINT_LIM) or abs(q[2]) > math.radians(162):
                    continue
                sols.append(q)
            if not sols:
                self.stats["IK 없음"] += 1
                continue
            sols.sort(key=lambda q: np.abs(q - G.HOME_Q).sum())
            tgt = None
            if info["back"] > 0.17:
                lo, hi = G.FOUP_BOX
                tgt = G.box_to_obb(lo, hi, G.rotz(pyaw), pp)
            q = next((q for q in sols if not self._hits(q, rp, tgt, env)), None)
            if q is None:
                self.stats["충돌"] += 1
                continue
            Tw = self.ik.Tb @ self.ik.Bd @ G.ur_fk(q) @ self.ik.Tt
            Tc = Tw @ self.t_wrist_cam()
            T_pod = np.eye(4)
            T_pod[:3, :3], T_pod[:3, 3] = G.rotz(pyaw), pp
            if self.n_in_view(Tc, T_pod) < 6:
                self.stats["화면 밖"] += 1
                continue
            self.stats["통과"] += 1
            info.update(s=s, stop=[round(v, 4) for v in rp])
            return {"rp": rp, "q": q, "T_w_pod": T_pod, "cam_pred": Tc, "info": info, "pod_yaw": pyaw}
        return None

    def n_in_view(self, T_w_cam_usd, T_w_pod):
        T = np.diag([1.0, -1.0, -1.0, 1.0]) @ np.linalg.inv(T_w_cam_usd) @ T_w_pod
        P = (T[:3, :3] @ FOUP_KP.T).T + T[:3, 3]
        ok = P[:, 2] > 0.12
        uv = (self.K @ P.T).T
        uv = uv[:, :2] / np.maximum(uv[:, 2:3], 1e-6)
        ok &= (uv[:, 0] >= 0) & (uv[:, 0] < self.w) & (uv[:, 1] >= 0) & (uv[:, 1] < self.h)
        return int(ok.sum())

