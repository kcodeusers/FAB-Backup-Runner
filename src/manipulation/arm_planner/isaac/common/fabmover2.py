"""FABMOVER 최신 통합본 (팀 isaacpjt/amr_arm/robot.usda, 2026-12-11 PR #9) 팔 · 그리퍼 계산 도우미

로봇 (차체 기준, 원점 = 바닥 가운데, +X = 랙 쪽, 팔은 -X 쪽)
    팔 받침(arm_base_link_inertia) (-0.37, 0, 0.435), UR16e. 관절은 /FABMOVER/Manipulator/joints
    랙 2단 x 2열: S1/S2 = (0.25, -/+0.20, 0.435), S3/S4 = (0.25, -/+0.20, 0.825). FOUP 은 차체보다 -90° 돌려 둠
        -> FOUP 앞면(로컬 -y)이 팔 쪽(-X), 손잡이(로컬 x)는 차체 y 방향
그리퍼 2FGP20 + 교체 손가락 (손목 arm_wrist_3_link 좌표, 장면 실측)
    z = 그리퍼가 뻗는 방향, y = 집는 축, x = 손가락 폭(80 mm) 방향
    고정 패드 안쪽 y = 0.1622, 이동 패드 안쪽 y = q - 0.2558  (gap = 0.418 - q)
    손가락(금속 5 + 패드 6 = 11 mm) z 0.1988 ~ 0.3688, x +-0.04
안쪽 파지 (팀 handoff_manipulation.md): FOUP 정면에서 손가락을 양쪽 손잡이 틈(몸체 ~ 막대, 45 x 110 mm)에 넣고
    오므려 몸체 옆면(폭 212.5 mm)을 집음. 손가락 폭(x)을 위아래로 세움
"""
import os
from pathlib import Path

import numpy as np

from common.fabmover import ArmIK, R_to_quat, quat_to_R, rotz   # noqa: F401  (같은 UR16e Lula 설정)

TEAM = Path.home() / "workspace/FAB-Backup-Runner/isaacpjt"
ROBOT_USD = TEAM / "amr_arm" / "robot.usda"
ARM_JOINTS = ["arm_shoulder_pan_joint", "arm_shoulder_lift_joint", "arm_elbow_joint",
              "arm_wrist_1_joint", "arm_wrist_2_joint", "arm_wrist_3_joint"]
GRIP_JOINT = "gripper_stroke_joint"
HOME_Q = np.radians([90.0, -100.0, 70.0, -100.0, -90.0, 0.0])   # 시작 · 대기: 차체 옆(+Y)을 봄 (팀 표시 자세는 어깨 180° = 뒤를 봄 -> 선반 쪽이라 안 씀)

# 관절 한계 (2026-12-12): 하드 한계(USD) 의 80 % 만 씀 -> 여유 20 % 는 추종 오차 · 감속 거리 · 케이블 꼬임 몫
#   PhysX 는 회전 관절 목표를 [-2π, 2π] 밖으로 못 받음 (run1 에서 폭주 뒤 오류) -> 80 % 면 ±288° 라 항상 안쪽
JOINT_LIM_HARD = np.radians([360.0, 360.0, 180.0, 360.0, 360.0, 360.0])
JOINT_USE = 0.80
JOINT_LIM_REC = JOINT_LIM_HARD * JOINT_USE                   # 권장: ±288, ±288, ±144, ±288, ±288, ±288 °
# 예외: 팔꿈치 ±162° (90 %). 랙 아랫단(S1 · S2, 높이 0.435 = 팔 받침과 같은 높이)이 팔 받침에서 0.62 m 로 너무 가까움
#   넣기 전 자세(손가락 끝이 FOUP 앞면 밖, 뒤 0.19 m)에서 해 8개 중: 팔꿈치 146° 해 4개는 위팔 · 아래팔이 차체(chassis_body)에 닿고,
#   남은 4개는 팔꿈치 160° (2026-12-12 계산). 80 %(144°) 로는 아랫단을 아예 못 잡음 -> 차체 설계 문제로 기록(랙 · 팔 받침 간격)
#   권장(80 %) 을 넘는 구간은 계획 로그에 "권장 넘음" 으로 표시
JOINT_LIM = JOINT_LIM_REC.copy()
JOINT_LIM[2] = np.radians(162.0)
# 관절 속도: UR16e 정격 (120, 120, 180, 180, 180, 180 °/s) 의 80 % 를 넘지 않음 (짐 들고는 계획에서 더 낮춤)
JOINT_VEL_RATED = np.radians([120.0, 120.0, 180.0, 180.0, 180.0, 180.0])

# 2026-12-12 새 로봇 (팀 PR #13, config/robot.json rack.slots): 차체 폭 695 mm 랙, 칸 가운데 y +-0.17125, 아랫단 x +10 mm
#   (이전 PR #9: S1 (0.25, -0.20, 0.435) ... — 랙 아랫단이 팔에 너무 가까워 장면에서 0.10 m 뒤로 옮겨 시험했었음, #26)
#   PR #14 (2026-12-12, 우리 수정 요청 반영): 랙 위 · 아래 단 x 0.36, 칸 y +-0.20, 팔 받침 x -0.47 (팔 받침은 USD 에서 읽음)
RACK = {"S1": (0.36, -0.20, 0.435), "S2": (0.36, 0.20, 0.435), "S3": (0.36, -0.20, 0.825), "S4": (0.36, 0.20, 0.825)}
RACK_FOUP_YAW = -90.0

# FOUP (foup_custom: 손잡이 틈 45 x 110 mm, 틈 가운데 높이 0.105)
BODY_HALF_W = 0.10625
FOUP_HALF_D = 0.127
FOUP_H = 0.213
HANDLE_Z = 0.105
FOUP_BOX = (np.array([-0.1663, -0.127, 0.0]), np.array([0.1663, 0.127, 0.213]))   # 손잡이 포함 외곽 (FOUP 로컬)

# 그리퍼
# 2026-12-12 새 로봇: 몸체 245 mm 로 자르고 손가락 쌍을 -22.65 mm 옮김 -> 고정 패드 안쪽면 0.1622 -> 0.1396 (팀 fixed_pad_inner_tool_y_m)
#   이동 패드 안쪽면 y = q - PAD_MOVING_OFF, gap = 0.418 - q 그대로 -> PAD_MOVING_OFF = 0.418 - 0.1396
PAD_FIXED_Y = 0.1396
PAD_MOVING_OFF = 0.2784
TIP_Z = 0.3688
TIP_PAST = 0.03                     # 손가락 끝을 FOUP 깊이 가운데보다 이만큼 더 넣음 (막대 뒤 0.011 을 지나감. 0.05 면 손가락 뿌리가 바닥판 앞에 닿음)
Z_FOUP = TIP_Z - TIP_PAST           # 잡았을 때 FOUP 깊이 가운데의 손목 z
# 넣을 때 손가락 ~ 몸체 틈. edge: 고정 손가락을 몸체에 붙여 넣음 (5 / 12 mm, 지금까지),
#   center: 손잡이 틈(45 mm) 가운데로 넣음 (17 / 17 mm, Phase 0 제안 2026-12-12). 틈 = 손잡이 gap 45 - 손가락 11 = 34 mm -> 반 17 mm
INSERT_MODE = os.environ.get("FAB_INSERT", "edge")
FIXED_CLEAR = 0.017 if INSERT_MODE == "center" else 0.005
MOVING_CLEAR = 0.017 if INSERT_MODE == "center" else 0.012
Y_GRIP = PAD_FIXED_Y - BODY_HALF_W                  # 잡았을 때 FOUP 가운데의 손목 y (0.0560)
Y_INSERT = Y_GRIP - FIXED_CLEAR                     # 넣을 때 (0.0510)
Q_CONTACT = 0.418 - 2 * BODY_HALF_W                 # 0.2055 (명목 접촉; 실제 압착은 Q_SQUEEZE)
Q_SQUEEZE = Q_CONTACT + 0.002
Q_INSERT = (Y_INSERT - BODY_HALF_W - MOVING_CLEAR) + PAD_MOVING_OFF   # 0.1888
Q_OPEN_WIDE = 0.12                  # 대기 (손가락 넓게)

# 그리퍼 충돌 상자 (손목 = arm_wrist_3_link 좌표, 새 robot.usda 메시에서 읽음 2026-12-12). 이동 손가락은 q 에 따라 y 가 움직임 (읽을 때 q = 0.1738)
#   몸체: 겉모양 y -0.105~0.14, 팀 충돌 메시 -0.1276~0.1174 (손가락 쌍과 같이 22.65 mm 옮겨진 듯) -> 둘을 합침
#   카메라: 몸체 긴 옆면(+x) 받침 + Gemini 2 외피 (camera_envelope)
GRIP_FIXED_BOXES = {
    "housing": ([-0.094, -0.105, 0.0332], [0.094, 0.14, 0.1488]),     # PR #14 에서 충돌 메시 어긋남(-22.65 mm) 보정됨 -> 겉모양과 같음
    "fixed_mount": ([-0.093, 0.0699, 0.1418], [0.093, 0.1506, 0.1988]),
    "fixed_tip": ([-0.04, 0.1396, 0.1988], [0.04, 0.1506, 0.3688]),
    "gemini": ([0.094, -0.0272, 0.105], [0.1247, 0.0622, 0.143]),
}
GRIP_MOVING_BOXES = {
    "moving_mount": ([-0.093, -0.1156, 0.1418], [0.093, -0.0349, 0.1988]),
    "moving_tip": ([-0.04, -0.1156, 0.1988], [0.04, -0.1046, 0.3688]),
}
Q_MEASURED = 0.1738


# ---- 그리퍼 모양 선택 (환경변수 FAB_GRIPPER, main 의 --gripper) -----------------------------------------
# offset (팀 지금 모양): 고정 집게가 손목 축에서 +16 cm, 몸체 -25 cm · 카메라 -34 cm 까지 한쪽으로 치우침. 잡으면 FOUP 가운데가 손목 축에서 5.6 cm
# center (제안, 2026-12-12 사용자): 손가락 모양 · 열림 폭은 그대로, 몸체를 손목 가운데에 두고 양쪽 집게가 대칭으로 움직임.
#   FOUP 가운데 = 손목 축, 몸체 y +-0.16 (집게 최대 열림 + 손가락 두께), 카메라는 몸체 옆면(+x)으로
GRIPPER = os.environ.get("FAB_GRIPPER", "offset")
H_FINGER = 0.011                     # 손가락(금속 5 + 패드 6 mm)
MOUNT_IN = 0.0697                    # 손가락 받침이 안쪽 면에서 안쪽으로 뻗은 길이 (offset 모양의 fixed_mount 와 같음)


def half_gap(q):
    """양쪽 집게 안쪽 면 사이 절반 (열림 폭은 두 모양이 같음: gap = 0.418 - q)"""
    return (PAD_FIXED_Y + PAD_MOVING_OFF - q) / 2


GRIP_OFF = float(os.environ.get("FAB_GRIP_OFFSET", "0.0"))   # center 모양: 그리퍼 가운데를 손목 축에서 y 로 옮긴 거리 (m)
if GRIPPER == "center":
    Y_GRIP = GRIP_OFF
    Y_INSERT = GRIP_OFF              # 양쪽이 같이 벌어지므로 넣을 때 옆으로 비킬 필요 없음
    GRIP_FIXED_BOXES = {
        "housing": ([-0.094, GRIP_OFF - 0.16, 0.0332], [0.094, GRIP_OFF + 0.16, 0.1488]),
        "gemini": ([0.094, GRIP_OFF - 0.042, 0.0845], [0.12, GRIP_OFF + 0.042, 0.1696]),
    }
    if os.environ.get("FAB_NO_CAM") == "1":          # 카메라를 손목 밖(예: 팔 위 고정)으로 뺀 경우 시험
        GRIP_FIXED_BOXES.pop("gemini")
    GRIP_MOVING_BOXES = {}
    GRIP_COM_WRIST = np.array([0.0, GRIP_OFF, 0.12])      # 대칭이라 그리퍼 가운데 (가정)


if GRIPPER == "rail":
    # 제안 (2026-12-12 사용자): 2FGP20 몸체(400 mm, 장착면 치우침)는 그대로, 손가락 한 쌍을 몸체 안 레일 위 대차에 달아
    #   잡는 가운데를 몸체 길이 안에서 옮김 (FAB_GRIP_OFFSET = 손목 축에서 잡는 가운데까지 y). 열림 폭 · 손가락 모양은 같음
    #   몸체 y -0.25 ~ +0.15 (팀 모델) -> 손가락 바깥이 몸체 안에 있으려면 대략 -0.10 ~ +0.03
    Y_GRIP = GRIP_OFF
    Y_INSERT = GRIP_OFF
    GRIP_FIXED_BOXES = {k: v for k, v in GRIP_FIXED_BOXES.items() if k in ("housing", "gemini")}
    GRIP_MOVING_BOXES = {}
    GRIP_COM_WRIST = np.array([0.0, -0.034, 0.148])  # 몸체가 그대로라 무게중심도 팀 값 근처 (가정)
    GRIPPER_BOXLIKE = True
else:
    GRIPPER_BOXLIKE = GRIPPER == "center"


# ---- 카메라(Gemini 2) 위치 선택 (환경변수 FAB_CAMERA, main 의 --camera) ------------------------------------
# team: 팀 모델 그대로 — 고정 손가락 쪽 몸체 끝 옆(손목 y -0.30), 한쪽 손잡이만 보임
# top (제안, 2026-12-12 사용자 스크린샷): 몸체 윗면(+x 면) 두 손가락 사이 위, 손가락 방향으로 내려다봄
#   잡을 때 두 손가락 · 양쪽 손잡이 틈이 화면 가운데 대칭으로 들어옴. s=+1 (손목 +x 가 위) 일 때 위쪽
CAMERA = os.environ.get("FAB_CAMERA", "team")
CAM_TOP_LENS = np.array([float(os.environ.get("FAB_CAM_X", "0.125")), Y_GRIP, float(os.environ.get("FAB_CAM_Z", "0.100"))])          # 손목 좌표, RGB 렌즈 자리
CAM_TOP_TARGET = np.array([0.0, Y_GRIP, float(os.environ.get("FAB_CAM_AIM", "0.300"))])   # 겨누는 곳 z 가 클수록 덜 내려다봄          # 손가락 끝 사이 앞 (FOUP 정면 가운데 근처)
_cs = 1.0 if CAM_TOP_LENS[0] >= 0 else -1.0       # 카메라를 몸체 +x 면(s=+1 일 때 위) 또는 -x 면(s=-1 일 때 위)에
CAM_TOP_BOX = (sorted([_cs * 0.094, CAM_TOP_LENS[0] + _cs * 0.018])[0:1] + [Y_GRIP - 0.048, CAM_TOP_LENS[2] - 0.045],
               sorted([_cs * 0.094, CAM_TOP_LENS[0] + _cs * 0.018])[1:2] + [Y_GRIP + 0.048, CAM_TOP_LENS[2] + 0.012])   # 몸체 + 받침 (Gemini 2 약 90 x 25 x 30 mm)
CAM_CUT_Y = -0.255                                      # 팀 그리퍼 메시에서 이보다 -y 쪽(옛 카메라 · 브래킷)은 뺌 (몸체 끝 -0.25)
# front (2026-12-12): 위 · 아래 면에 달면 그리퍼를 뒤집는 FOUP(왼쪽 열)에서 카메라가 차체 · 선반판에 닿음 (그리퍼 비대칭이라 열마다 방향이 다름)
#   -> 두 손가락 뿌리 사이 앞면에 카메라를 세워(긴 축 = 손목 x) 몸체 외곽(x +-0.094) 안에 넣음. 뒤집어도 튀어나오는 곳이 없음
#   손가락 뿌리 사이 틈: 고정 뿌리 y 0.0925 ~ 이동 뿌리 (잡을 때 y 최대 0.022) -> 카메라 y 0.041 ~ 0.071
if CAMERA == "front" and GRIPPER == "offset":
    CAM_TOP_LENS = np.array([0.0, Y_GRIP, 0.180])
    CAM_TOP_TARGET = np.array([0.0, Y_GRIP, 0.40])
    CAM_TOP_BOX = ([-0.047, Y_GRIP - 0.015, 0.150], [0.047, Y_GRIP + 0.015, 0.180])
if CAMERA in ("top", "front") and GRIPPER == "offset":
    GRIP_FIXED_BOXES = dict(GRIP_FIXED_BOXES)
    GRIP_FIXED_BOXES["gemini"] = CAM_TOP_BOX


def gripper_boxes(q):
    if GRIPPER in ("center", "rail"):
        out = {k: (np.array(a), np.array(b)) for k, (a, b) in GRIP_FIXED_BOXES.items()}
        h = half_gap(q)
        for side, sg in (("left", 1), ("right", -1)):
            m = sorted([GRIP_OFF + sg * (h - MOUNT_IN), GRIP_OFF + sg * (h + H_FINGER)])
            t = sorted([GRIP_OFF + sg * h, GRIP_OFF + sg * (h + H_FINGER)])
            out[f"{side}_mount"] = (np.array([-0.093, m[0], 0.1418]), np.array([0.093, m[1], 0.1988]))
            out[f"{side}_tip"] = (np.array([-0.04, t[0], 0.1988]), np.array([0.04, t[1], 0.3688]))
        return out
    out = {k: (np.array(a), np.array(b)) for k, (a, b) in GRIP_FIXED_BOXES.items()}
    d = np.array([0.0, q - Q_MEASURED, 0.0])
    out.update({k: (np.array(a) + d, np.array(b) + d) for k, (a, b) in GRIP_MOVING_BOXES.items()})
    return out


def gripper_surface_points(q, step=0.004):
    """그리퍼 상자 겉면 점 (손목 좌표) — center 모양의 자기충돌 검사용 (실제 메시 대신)"""
    pts = []
    for a, b in gripper_boxes(q).values():
        n = np.maximum(2, np.ceil((b - a) / step).astype(int) + 1)
        g = [np.linspace(a[i], b[i], n[i]) for i in range(3)]
        X, Y, Z = np.meshgrid(*g, indexing="ij")
        P = np.stack([X.ravel(), Y.ravel(), Z.ravel()], 1)
        on = np.any(np.isclose(P, a, atol=1e-9) | np.isclose(P, b, atol=1e-9), axis=1)
        pts.append(P[on])
    return np.vstack(pts)


def foup_in_wrist(s, y):
    """잡은(또는 넣은) 상태에서 FOUP 바닥 가운데 자세를 손목 좌표로. s = 손목 x 가 세계 위(+1) / 아래(-1)
    FOUP 축: 로컬 z(위) = s * 손목 x, 로컬 y(앞 -> 뒤) = 손목 z, 로컬 x = s * 손목 y"""
    R = np.column_stack([[0, s, 0], [0, 0, 1.0], [s, 0, 0]])     # FOUP 축을 손목 좌표로 (열 = FOUP x, y, z)
    p = np.array([-s * HANDLE_Z, y, Z_FOUP])
    return R, p


def wrist_target(foup_p, foup_yaw, s, y, back=0.0):
    """FOUP 바닥 가운데 세계 위치 · yaw(rad) -> 손목 목표 (위치, 회전). back = FOUP 정면 쪽(-로컬 y)으로 물러난 거리"""
    Rf = rotz(foup_yaw)
    Rfw, pfw = foup_in_wrist(s, y)
    Rw = Rf @ Rfw.T
    p = np.asarray(foup_p, float) - Rf @ np.array([0.0, back, 0.0]) - Rw @ pfw
    return p, Rw


# ---- 충돌 검사 (상자끼리 분리축) --------------------------------------------------------------
def obb(center, R, half):
    return (np.asarray(center, float), np.asarray(R, float), np.asarray(half, float))


def box_to_obb(lo, hi, R=np.eye(3), t=np.zeros(3)):
    lo, hi = np.asarray(lo, float), np.asarray(hi, float)
    return obb(R @ ((lo + hi) / 2) + t, R, (hi - lo) / 2)


def obb_overlap(a, b, margin=0.0):
    """두 상자가 margin 이상 떨어져 있지 않으면 True"""
    ca, Ra, ha = a
    cb, Rb, hb = b
    ha, hb = ha + margin / 2, hb + margin / 2
    d = cb - ca
    # 빠른 거르기: 세계 축 정렬 상자로 먼저 떨어져 있으면 끝 (계획 검사 수만 번 -> 대부분 여기서 끝남)
    if np.any(np.abs(d) > np.abs(Ra) @ ha + np.abs(Rb) @ hb):
        return False
    axes = [Ra[:, i] for i in range(3)] + [Rb[:, i] for i in range(3)]
    axes += [np.cross(Ra[:, i], Rb[:, j]) for i in range(3) for j in range(3)]
    for ax in axes:
        n = np.linalg.norm(ax)
        if n < 1e-9:
            continue
        ax = ax / n
        ra = np.sum(ha * np.abs(Ra.T @ ax))
        rb = np.sum(hb * np.abs(Rb.T @ ax))
        if abs(d @ ax) > ra + rb:
            return False
    return True


# ---- UR16e 해석 IK (8개 해) ------------------------------------------------------------------
# Lula 수치 IK 는 시작값마다 다른 갈래(어깨 · 팔꿈치 · 손목 뒤집힘)를 골라 경로 중간에 관절이 튐 (2026-12-11 run 25: 355° 점프)
# -> UR DH 로 8개 해를 모두 구하고, 경로 내내 같은 갈래를 고름. 손목(arm_wrist_3_link) 자세는 Lula FK 와 대조해 맞춘 고정 변환으로
UR_D1, UR_A2, UR_A3, UR_D4, UR_D5, UR_D6 = 0.1807, -0.4784, -0.36, 0.17415, 0.11985, 0.11655
UR_ALPHA = (np.pi / 2, 0.0, 0.0, np.pi / 2, -np.pi / 2, 0.0)
UR_A = (0.0, UR_A2, UR_A3, 0.0, 0.0, 0.0)
UR_D = (UR_D1, 0.0, 0.0, UR_D4, UR_D5, UR_D6)


def _dh(th, d, a, al):
    ct, st, ca, sa = np.cos(th), np.sin(th), np.cos(al), np.sin(al)
    return np.array([[ct, -st * ca, st * sa, a * ct], [st, ct * ca, -ct * sa, a * st], [0, sa, ca, d], [0, 0, 0, 1.0]])


def ur_fk(q, upto=6):
    T = np.eye(4)
    for i in range(upto):
        T = T @ _dh(q[i], UR_D[i], UR_A[i], UR_ALPHA[i])
    return T


def ur_ik(T):
    """DH 기준 T06 -> 해 목록 [(q6, (어깨, 손목, 팔꿈치) 부호)]. FK 로 다시 확인한 해만"""
    out = []
    p06 = T[:3, 3]
    p05 = p06 - UR_D6 * T[:3, 2]
    r = np.hypot(p05[0], p05[1])
    if r < abs(UR_D4):
        return out
    psi = np.arctan2(p05[1], p05[0])
    phi = np.arccos(np.clip(UR_D4 / r, -1, 1))
    for sh, t1 in ((1, psi + phi + np.pi / 2), (-1, psi - phi + np.pi / 2)):
        s1, c1 = np.sin(t1), np.cos(t1)
        c5 = (p06[0] * s1 - p06[1] * c1 - UR_D4) / UR_D6
        if abs(c5) > 1 + 1e-9:
            continue
        for wr in (1, -1):
            t5 = wr * np.arccos(np.clip(c5, -1, 1))
            s5 = np.sin(t5)
            n = np.array([s1, -c1, 0.0])
            if abs(s5) < 1e-6:
                t6 = 0.0
            else:
                t6 = np.arctan2(-(n @ T[:3, 1]) / s5, (n @ T[:3, 0]) / s5)
            T01 = _dh(t1, UR_D[0], UR_A[0], UR_ALPHA[0])
            T45 = _dh(t5, UR_D[4], UR_A[4], UR_ALPHA[4])
            T56 = _dh(t6, UR_D[5], UR_A[5], UR_ALPHA[5])
            T14 = np.linalg.inv(T01) @ T @ np.linalg.inv(T45 @ T56)
            px, py = T14[0, 3], T14[1, 3]
            c3 = (px * px + py * py - UR_A2 ** 2 - UR_A3 ** 2) / (2 * UR_A2 * UR_A3)
            if abs(c3) > 1 + 1e-9:
                continue
            for el in (1, -1):
                t3 = el * np.arccos(np.clip(c3, -1, 1))
                t2 = np.arctan2(py, px) - np.arctan2(UR_A3 * np.sin(t3), UR_A2 + UR_A3 * np.cos(t3))
                t4 = np.arctan2(T14[1, 0], T14[0, 0]) - t2 - t3
                q = (np.array([t1, t2, t3, t4, t5, t6]) + np.pi) % (2 * np.pi) - np.pi
                if np.abs(ur_fk(q) - T).max() < 1e-6:
                    out.append((q, (sh, wr, el)))
    return out


class UrIK:
    """손목(arm_wrist_3_link) 세계 자세 <-> 관절. 팔 받침(arm_base_link_inertia) 세계 자세를 set_base 로"""

    def __init__(self):
        self.Tb = np.eye(4)
        self.Tt = np.eye(4)          # DH 6번 좌표 -> arm_wrist_3_link (Lula FK 와 대조해 calibrate 로 구함)
        self.Bd = np.eye(4)          # 팔 받침 -> DH 0번 좌표

    def calibrate(self, lula_fk):
        """lula_fk(q) -> (p, R) 손목 세계 자세. 받침 회전 0 / 180° 중 맞는 쪽과 손끝 고정 변환을 구함"""
        rng = np.random.default_rng(0)
        qs = [rng.uniform(-2, 2, 6) for _ in range(5)]
        for rz in (0.0, np.pi):
            Bd = np.eye(4)
            Bd[:3, :3] = rotz(rz)
            Xs = []
            for q in qs:
                p, R = lula_fk(q)
                Tw = np.eye(4)
                Tw[:3, :3], Tw[:3, 3] = R, p
                Xs.append(np.linalg.inv(self.Tb @ Bd @ ur_fk(q)) @ Tw)
            if max(np.abs(X - Xs[0]).max() for X in Xs) < 1e-4:
                self.Bd, self.Tt = Bd, Xs[0]
                return True
        return False

    def calibrate_links(self, set_q, link_world, names, boxes, q_ref=None):
        """팔 링크 좌표 <-> DH i번 좌표 고정 변환을 맞춤 (set_q(q) 로 팔을 놓고 link_world(이름) 으로 세계 자세를 읽음)
        names[i] = DH (i+1)번 좌표에 붙은 링크. boxes = {링크: [(lo, hi)]} 링크 좌표 충돌 상자. 맞으면 True"""
        rng = np.random.default_rng(1)
        q_ref = np.zeros(6) if q_ref is None else np.asarray(q_ref, float)
        qs = [q_ref + rng.uniform(-0.25, 0.25, 6) for _ in range(4)]     # 안전한 자세 근처 (물리 한 걸음에 안 부딪히게)
        # names 항목: "링크" (i번째 -> DH i+1) 또는 ("링크", DH 번호) — 손목3 뒤 툴 어댑터 · 그리퍼 고정부는 DH 6 에 붙음
        items = [(n, i + 1) if isinstance(n, str) else (n[0], int(n[1])) for i, n in enumerate(names)]
        Xs = {n: [] for n, _ in items}
        for q in qs:
            set_q(q)
            Ts, T = [], self.Tb @ self.Bd
            for i in range(6):
                T = T @ _dh(q[i], UR_D[i], UR_A[i], UR_ALPHA[i])
                Ts.append(T)
            for n, k in items:
                Xs[n].append(np.linalg.inv(Ts[k - 1]) @ link_world(n))
        ok = True
        self.link_off = {}
        for n, k in items:
            err = max(np.abs(X - Xs[n][0]).max() for X in Xs[n])
            ok &= err < 1e-3
            self.link_off[n] = (k, Xs[n][0])
        self.link_boxes = boxes
        return ok

    def link_obbs(self, q, pad=0.0):
        """[(링크, obb)] 실제 충돌 메시 외곽 상자 (calibrate_links 뒤)"""
        Ts, T = [], self.Tb @ self.Bd
        for i in range(6):
            T = T @ _dh(q[i], UR_D[i], UR_A[i], UR_ALPHA[i])
            Ts.append(T)
        out = []
        for n, (k, X) in self.link_off.items():
            W = Ts[k - 1] @ X
            for lo, hi in self.link_boxes.get(n, []):
                out.append((n, box_to_obb(lo - pad, hi + pad, W[:3, :3], W[:3, 3])))
        return out

    def set_base(self, pos, quat):
        self.Tb = np.eye(4)
        self.Tb[:3, :3] = quat_to_R(quat)
        self.Tb[:3, 3] = pos

    def fk(self, q):
        T = self.Tb @ self.Bd @ ur_fk(q) @ self.Tt
        return T[:3, 3], T[:3, :3]

    def solve(self, p, R):
        Tw = np.eye(4)
        Tw[:3, :3], Tw[:3, 3] = R, p
        T = np.linalg.inv(self.Tb @ self.Bd) @ Tw @ np.linalg.inv(self.Tt)
        return ur_ik(T)

    def solve_near(self, p, R, ref, branch=None, limit=np.radians([360, 360, 180, 360, 360, 360])):
        """ref 에 가장 가까운 해 (2π 감기 포함). branch 를 주면 그 갈래만 -> (q, branch) or (None, None)"""
        best = None
        for q, b in self.solve(p, R):
            if branch is not None and b != branch:
                continue
            q = ref + (q - ref + np.pi) % (2 * np.pi) - np.pi      # ref 쪽으로 감음
            if np.any(np.abs(q) > limit):
                continue
            d = np.abs(q - ref).max()
            if best is None or d < best[2]:
                best = (q, b, d)
        return (None, None) if best is None else (best[0], best[1])
