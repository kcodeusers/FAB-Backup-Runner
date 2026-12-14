"""FABMOVER (팀 isaacpjt/amr_arm/robot.usd: 차체 + UR16e + OnRobot 2FGP20) 팔 계산 도우미

    IK: Isaac 내장 UR16e Lula 설정에 arm_ 접두어를 붙인 사본(assets/robots/ur16e_arm/)
    UR base_link = arm_base_link_inertia 를 z 축 180° 돌린 자리 (UR URDF 규약)
    손목(arm_wrist_3_link) 좌표: z = 그리퍼가 뻗는 방향, y = 집는 축 (고정 패드 +y)
        고정 패드 안쪽 면 y = +0.159, 이동 패드 안쪽 면 y = q - 0.2525 (q = gripper_stroke_joint, 0~0.26)
        패드는 손목 z 0.18 ~ 0.37 → 캐리어 바닥 가운데를 손목 z 0.40 에 두면 패드가 캐리어 옆면 거의 전체를 덮음
    값의 출처: config/robot.json, handoff_manipulation.md, 2026-12-11 장면 실측 (tools 없이 bbox)
"""
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
UR_DIR = ROOT / "assets" / "robots" / "ur16e_arm"
TEAM = Path.home() / "workspace/FAB-Backup-Runner/isaacpjt"
ROBOT_USD = TEAM / "amr_arm" / "robot.usd"

ARM_JOINTS = ["arm_shoulder_pan_joint", "arm_shoulder_lift_joint", "arm_elbow_joint",
              "arm_wrist_1_joint", "arm_wrist_2_joint", "arm_wrist_3_joint"]
GRIP_JOINT = "gripper_stroke_joint"
TRAVEL_Q = np.radians([0.0, -100.0, 70.0, -100.0, -90.0, 0.0])   # robot.json travel_candidate (승인 안 됨)
DECK_Z = 0.435                                                  # 데크(받침) 높이, 차체 기준
DECK_SLOTS = {"S1": (-0.015, -0.16), "S2": (-0.015, 0.16), "S3": (0.300, -0.16), "S4": (0.300, 0.16)}
CARRIER_W = 0.2242                                              # CK213 집는 폭 (FOUP 로컬 y)
Q_OPEN, Q_CONTACT = 0.08, 0.418 - CARRIER_W                     # 벌림(gap 0.338) / 명목 접촉(gap 0.2242)
GRASP_IN_WRIST = np.array([0.0, (0.159 + (Q_CONTACT - 0.2525)) / 2, 0.40])   # 잡았을 때 캐리어 바닥 가운데


def rotz(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def quat_to_R(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def R_to_quat(R):
    t = np.trace(R)
    if t > 0:
        s = np.sqrt(t + 1.0) * 2
        return np.array([0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s])
    i = int(np.argmax(np.diag(R)))
    if i == 0:
        s = np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        return np.array([(R[2, 1] - R[1, 2]) / s, 0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s])
    if i == 1:
        s = np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        return np.array([(R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s])
    s = np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
    return np.array([(R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s])


def topdown_R(pinch_dir):
    """그리퍼가 아래(-Z)를 보고, 집는 축(손목 y)이 pinch_dir(수평) 을 따르는 손목 회전"""
    y = np.array([pinch_dir[0], pinch_dir[1], 0.0])
    y /= np.linalg.norm(y)
    z = np.array([0.0, 0.0, -1.0])
    return np.column_stack([np.cross(y, z), y, z])


def side_R(approach, pinch):
    """그리퍼가 approach(수평) 로 뻗고 집는 축(손목 y)이 pinch 인 손목 회전"""
    z = np.asarray(approach, float) / np.linalg.norm(approach)
    y = np.asarray(pinch, float) - np.dot(pinch, z) * z
    y /= np.linalg.norm(y)
    return np.column_stack([np.cross(y, z), y, z])


# 수평 집기 (팀 인계 문서: 세운 채 수평으로 집고 팔 쪽으로 인출)
# FOUP(foup_200) 을 손잡이 축(로컬 x)으로 들어가 문 면 · 뒷면(로컬 y, 폭 0.224 m)을 집음 — 선반 · 데크에 90° 돌려 둔 상태
#   (손잡이 양쪽(0.304 m)을 바깥에서 누르는 건 닿는 면이 2.2 x 12 cm 띠뿐이라 안 씀, 2026-12-11)
SIDE_WIDTH = 0.224                                              # 뒷면 -0.112 ~ 문 +0.112 (팀 CK213 폭 0.2242 와 거의 같음)
Q_SIDE = 0.418 - SIDE_WIDTH                                     # 명목 접촉 q 0.194
Q_SIDE_OPEN = 0.158                                             # 벌림 gap 0.26 (양쪽 1.8 cm)
SIDE_IN_WRIST = np.array([0.0, (0.159 + (Q_SIDE - 0.2525)) / 2, 0.32])  # 잡았을 때 FOUP 가운데 (그리퍼 축 0.32 m)
# 0.32: 그리퍼 몸통(손목 z ~0.156)이 로봇 쪽 손잡이(가운데에서 0.152)에 안 닿는 가장 깊은 값 + 1 cm. 패드는 면에 약 16 cm 닿음
FOUP_HALF_H = 0.1065


class ArmIK:
    """Lula 로 UR16e 손목(arm_wrist_3_link) IK. 집는 점(캐리어 바닥 가운데) 목표를 손목 목표로 바꿔 풂"""

    def __init__(self):
        from isaacsim.robot_motion.motion_generation import LulaKinematicsSolver
        self.ik = LulaKinematicsSolver(robot_description_path=str(UR_DIR / "ur16e_arm_description.yaml"),
                                       urdf_path=str(UR_DIR / "ur16e_arm.urdf"))
        self.frame = "arm_wrist_3_link"

    def set_base(self, inertia_pos, inertia_quat):
        R = quat_to_R(inertia_quat) @ rotz(np.pi)
        self.ik.set_robot_base_pose(np.asarray(inertia_pos, float), R_to_quat(R))

    def fk(self, q):
        p, R = self.ik.compute_forward_kinematics(self.frame, np.asarray(q, float))
        return np.asarray(p), np.asarray(R)

    def solve_grasp(self, point, pinch_dir, seed):
        """point = 캐리어 바닥 가운데 (월드), pinch_dir = 캐리어 로컬 y 의 월드 방향 -> (q 6개 or None)"""
        R = topdown_R(pinch_dir)
        wrist = np.asarray(point, float) - R @ GRASP_IN_WRIST
        best = None
        for sgn in (1.0, -1.0):                                 # 집는 축 방향 두 가지 (손목 180° 차이)
            Rt = R if sgn > 0 else R @ rotz(np.pi)
            wt = np.asarray(point, float) - Rt @ GRASP_IN_WRIST
            q, ok = self.ik.compute_inverse_kinematics(self.frame, wt, R_to_quat(Rt), warm_start=np.asarray(seed, float),
                                                       position_tolerance=0.002, orientation_tolerance=0.01)
            if ok:
                d = np.abs(np.asarray(q) - seed).sum()
                if best is None or d < best[1]:
                    best = (np.asarray(q), d)
        _ = wrist
        return None if best is None else best[0]

    def solve_side(self, center, approach, seed, offset=0.0, up=None):
        """center = 캐리어 가운데, approach = 그리퍼가 들어가는 수평 방향, offset = 그 방향 뒤로 물러난 거리
        up = 손목 x 축의 세계 z 부호(+1/-1). 잡은 FOUP 이 뒤집히지 않게 집을 때 고른 값을 놓을 때도 씀
        -> (q, up) or (None, None)"""
        a = np.asarray(approach, float)
        a = a / np.linalg.norm(a)
        pinch = np.array([-a[1], a[0], 0.0])
        best = None
        seeds = [np.asarray(seed, float), TRAVEL_Q] + [TRAVEL_Q + np.radians(d) for d in
                                                       ([60, 0, 0, 0, 0, 0], [-60, 0, 0, 0, 0, 0], [0, 0, 0, 0, 0, 180], [0, 0, 0, 0, 180, 0])]
        for sgn, sd in [(g, s_) for g in (1.0, -1.0) for s_ in seeds]:   # 모든 시작값을 풀고 직전 자세와 가장 가까운 해
            R = side_R(a, sgn * pinch)
            u = 1.0 if R[2, 0] > 0 else -1.0
            if up is not None and u != up:
                continue
            wt = np.asarray(center, float) - a * offset - R @ SIDE_IN_WRIST
            q, ok = self.ik.compute_inverse_kinematics(self.frame, wt, R_to_quat(R), warm_start=sd,
                                                       position_tolerance=0.002, orientation_tolerance=0.01)
            if ok:
                d = np.abs(np.asarray(q) - seed).sum()
                if best is None or d < best[1]:
                    best = (np.asarray(q), d, u, sgn)
        return (None, None) if best is None else (best[0], best[2])
