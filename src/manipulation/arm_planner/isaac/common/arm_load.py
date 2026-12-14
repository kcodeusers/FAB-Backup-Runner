"""팔 부하 모델 (계획기 · 검증 도구 공용): 링크 · 공구 · FOUP 를 무게중심 점 질량으로 보고 관절 토크 · 반력

UR16e 링크 질량 · 무게중심: 팀 robot.usda(UR 공식 URDF 기반) 값과 대조해 같음. 토크 한계 330/330/150/54/54/54 Nm = 팀 파일 구동 maxForce
가정 (실측 아님):
그리퍼 고정부 4.553 + 가동부 0.67 kg (팀 robot.usda), 어댑터 0.45 kg, FOUP 5 kg (사용자 기준, 팀 가정 3.62)
"""
import numpy as np

from common import fabmover2 as G

UR_M = np.array([7.369, 10.450, 4.321, 2.180, 2.033, 0.907])
UR_COM = np.array([[0, -0.016, 0.030], [0.302, 0, 0.160], [0.194, 0, 0.065],
                   [0, -0.009, 0.011], [0, 0.018, 0.012], [0, 0, -0.044]])    # DH i 좌표 기준
TAU_MAX = np.array([330, 330, 150, 54, 54, 54.0])   # 팀 robot.usda 구동 maxForce 와 같음 (2026-12-12 대조)
GRIP_M, GRIP_COM = 4.5508 + 0.67, np.array([0.0036, -0.0236, 0.1482])          # gripper_fixed 좌표 (새 robot.usda MassAPI, 2026-12-12. 이전 4.553 / (0, -0.034, 0.148))
ADAPTER_M = 0.45
FOUP_KG = 5.0              # 사용자 기준 5 kg (2026-12-12, 팀 가정은 3.62)
FOUP_COM_Z = 0.1065
GRAV = np.array([0, 0, -9.81])


def mass_points(ik, q, foup_kg, carried):
    """[(질량, 세계 무게중심, 붙은 링크 번호)], 관절 좌표들(관절 j+1 축 = frames[j] 의 z)"""
    Ts, T = [], ik.Tb @ ik.Bd
    frames = [T]
    for i in range(6):
        T = T @ G._dh(q[i], G.UR_D[i], G.UR_A[i], G.UR_ALPHA[i])
        Ts.append(T)
        frames.append(T)
    pts = [(UR_M[i], (Ts[i] @ np.append(UR_COM[i], 1))[:3], i) for i in range(6)]
    pts.append((ADAPTER_M, Ts[5][:3, 3], 5))
    lo = getattr(ik, "link_off", {})
    if G.GRIPPER in ("center", "rail"):                              # 제안 그리퍼: 대칭이라 무게중심이 손목 축 위
        p, R = ik.fk(q)
        pts.append((GRIP_M, p + R @ G.GRIP_COM_WRIST, 5))
    elif "gripper_fixed" in lo:
        k, X = lo["gripper_fixed"]
        pts.append((GRIP_M, ((Ts[k - 1] @ X) @ np.append(GRIP_COM, 1))[:3], 5))
    else:
        pts.append((GRIP_M, (Ts[5] @ np.array([0, 0, 0.15, 1]))[:3], 5))
    if carried:
        p, R = ik.fk(q)
        s = 1 if R[2, 0] > 0 else -1
        _, pfw = G.foup_in_wrist(s, G.Y_GRIP)
        pts.append((foup_kg, p + R @ (pfw + FOUP_COM_Z * np.array([s, 0, 0.0])), 5))
    return pts, frames


def joint_loads(pts, frames, acc=None):
    """관절 j 가 받치는 것 = 손 쪽 점들의 m (g - a) -> (|τ| Nm 6개, |F| N 6개). acc 없으면 정적"""
    tau, force = np.zeros(6), np.zeros(6)
    for j in range(6):
        z, o = frames[j][:3, 2], frames[j][:3, 3]
        F = np.zeros(3)
        for k, (m, c, li) in enumerate(pts):
            if li >= j:
                w = m * (GRAV - (acc[k] if acc is not None else 0.0))
                tau[j] += np.dot(z, np.cross(c - o, w))
                F += w
        force[j] = np.linalg.norm(F)
    return np.abs(tau), force


def static_ratio(ik, q, carried, foup_kg=FOUP_KG):
    """관절별 정적 토크 / 한계"""
    return joint_loads(*mass_points(ik, q, foup_kg, carried))[0] / TAU_MAX
