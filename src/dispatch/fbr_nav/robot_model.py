"""FABMOVER(AMR + UR16e) 주행 모델: 외곽(footprint)·속도 한계·센서 장착 위치.

값은 팀 에셋 설정을 그대로 읽는다 (없으면 같은 값의 기본값).
  isaacpjt/amr_arm/config/robot.json    메카넘: runtime.limits — 병진(옆·대각 포함) 1.0 m/s, 순수 직진만 1.5 m/s
                                        (forward_only_speed), 가속 0.3 m/s², 회전 0.35 rad/s. 안전정지 감속 1.25 m/s²(KMR 매뉴얼)
  isaacpjt/amr_arm/config/sensors.json  LiDAR 2개(대각 모서리, 높이 0.17 m) · 주행 깊이 카메라 앞뒤 중앙 2개(camera_front · camera_rear)
  isaacpjt/amr_arm/evidence/file_checks.json  전체 외곽 x −1.19 ~ +0.575, y ±0.37, z 0 ~ 1.405 (팔 이동 자세 포함)

base_link 원점은 구동축 가운데라서 로봇 '중심'이 아니다 (뒤쪽 팔 때문에 뒤로 1.19 m 튀어나옴).
그래서 제자리 회전 반경이 1.25 m 나 된다 → 장비 앞(여유 0.67 m)에서는 회전하면 안 되고, 미리 방향을 맞춰 들어가야 한다.
"""
from __future__ import annotations

import json
import math
import os
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

# semi_fab 얹음본: 이 파일은 팀 저장소 밖(semi_fab/integration/fbr_nav_v2)에 있으므로 저장소 뿌리를 환경 변수로 받음
REPO = Path(os.environ["FBR_REPO"]) if os.environ.get("FBR_REPO") else Path(__file__).resolve().parents[3]
ASSET = REPO / "isaacpjt/amr_arm"
if os.environ.get("FBR_ASSET"):                 # semi_fab 12-16: 한도를 바꾼 실행용 사본 폴더 (FAB_TIME_SCALE, tools/run_fleet_trial.py)
    ASSET = Path(os.environ["FBR_ASSET"])
TS = float(os.environ.get("FAB_TIME_SCALE", "1") or 1)   # 보여 주기용 빠른 재생 배율


def _load(rel: str):
    p = ASSET / rel
    try:
        return json.loads(p.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None


@dataclass
class Lidar:
    name: str
    T: np.ndarray            # base_T_sensor 4x4
    fov_deg: float = 275.0   # microScan3 스캔 각도
    res_deg: float = 0.5
    range_m: float = 9.0     # Profile_6 보호 필드 9 m (측정 거리 64 m 와 구분)
    hz: float = 20.0

    @property
    def z(self) -> float:
        return float(self.T[2, 3])


@dataclass
class DepthCam:
    name: str
    T: np.ndarray            # base_T_optical 4x4 (광학 좌표: +Z 앞, +X 오른쪽, +Y 아래)
    K: np.ndarray            # 3x3
    width: int = 640
    height: int = 360
    range_m: tuple = (0.4, 5.0)   # D455 권장 작동 거리 0.6~6 m 중 바닥 잡음이 작은 5 m 까지만 장애물로 씀
    hz: float = 15.0


@dataclass
class RobotModel:
    # 외곽 (base_link 기준) — file_checks.json visual_bounds
    x_min: float = -1.191
    x_max: float = 0.575
    half_w: float = 0.37
    height: float = 1.405
    v_max: float = 1.0                 # 운용 속도 (상한 1.5 m/s 중 시연·안전 여유로 1.0)
    v_rev: float = 0.3                 # 후진 최대
    w_max: float = math.radians(40)
    acc: float = 0.3                   # 정상 가감속 (매뉴얼 0.3 m/s²)
    v_fwd: float = 0.0                 # 순수 직진 상한 (0 이면 v_max 와 같음)
    acc_axis: float = 0.0              # 팀 런타임 축당 가속 (0 이면 acc)
    acc_w: float = 0.2 * 2.5           # 각가속 (설정 0.2 rad/s² 는 시연엔 너무 느려 2.5배; 실기 검증 전 제안값)
    e_stop_dec: float = 1.25           # 안전정지 감속 (매뉴얼 safety stop 1)
    lidars: list = field(default_factory=list)
    cams: list = field(default_factory=list)

    # ---- 외곽 원 근사: 직사각형을 원 6개로 덮는다 (반경 0.40 m, 옆으로 3 cm만 과대) (충돌 검사를 거리장 조회 4번으로 끝내기 위해) ----
    @property
    def circles(self) -> tuple[np.ndarray, float]:
        n = 6
        L = self.x_max - self.x_min
        step = L / n
        xs = self.x_min + step * (np.arange(n) + 0.5)
        r = math.hypot(step / 2, self.half_w)
        return xs, r

    @property
    def radius_turn(self) -> float:
        """제자리 회전 때 쓸고 지나가는 반경."""
        return math.hypot(max(-self.x_min, self.x_max), self.half_w)

    def corners(self, pose) -> np.ndarray:
        x, y, th = pose
        c, s = math.cos(th), math.sin(th)
        loc = np.array([[self.x_max, self.half_w], [self.x_max, -self.half_w],
                        [self.x_min, -self.half_w], [self.x_min, self.half_w]])
        return np.column_stack([x + c * loc[:, 0] - s * loc[:, 1], y + s * loc[:, 0] + c * loc[:, 1]])


def load_robot() -> RobotModel:
    m = RobotModel()
    if TS != 1.0:                                # 설정 파일에 없는 기본값도 같은 배율로 (속도 x k, 가속 x k2)
        m.v_max *= TS; m.v_rev *= TS; m.w_max *= TS; m.acc *= TS * TS; m.acc_w *= TS * TS; m.e_stop_dec *= TS * TS
    cfg = _load("config/robot.json")
    if cfg:
        if cfg['base'].get('drive')=='mecanum_4wd':
            # Parameter I/O only; dispatch/planning policy is unchanged.
            lim=cfg['runtime']['limits']
            m.v_max=min(m.v_max,float(lim['translation_speed_m_s']))
            # 팀 런타임(#46): 옆 속도·회전이 정확히 0 인 순수 직진만 forward_only_speed(1.5) 까지, 나머지는 translation(1.0)
            m.v_fwd=float(lim.get('forward_only_speed_m_s', lim['translation_speed_m_s']))
            m.acc_axis=float(lim['translation_accel_m_s2'])/math.sqrt(2)   # vector_norm: 축마다 가속 0.3/√2
            m.v_rev=min(m.v_rev,m.v_max)
            m.w_max=float(lim['yaw_speed_rad_s'])
            m.acc=float(lim['translation_accel_m_s2'])
            m.acc_w=float(lim['yaw_accel_rad_s2'])
        else:
            lim = cfg["base"]["cmd_vel_limits_proposal"]
            m.w_max = float(lim["angular_rad_s"])
            m.acc = float(cfg["base"]["command_smoothing"]["linear_accel_decel_m_s2"])
    if os.environ.get("FBR_AXIS_ACC") == "1":   # 팀 메카넘 런타임(vector_norm)은 축마다 가속 0.3/√2 → 직진 가속도 0.21
        m.acc = m.acc / math.sqrt(2)
    vcap = os.environ.get("FBR_VMAX")         # 시험 속도 상한 (예: 팀 메카넘 시험 0.2 m/s) — 실행기 · 에셋이 실제로 내는 속도와 맞춤
    if vcap:
        m.v_max = min(m.v_max, float(vcap))
        m.v_rev = min(m.v_rev, m.v_max)
        m.v_fwd = min(m.v_fwd, m.v_max)       # 직진 상한도 시험 상한을 넘지 않게 (넘으면 split_speed 가 꺼짐)
    chk = _load("evidence/file_checks.json")
    if chk:
        (x0, y0, _), (x1, y1, z1) = chk["visual_bounds_m"]
        m.x_min, m.x_max, m.half_w, m.height = x0, x1, max(abs(y0), abs(y1)), z1
    sen = _load("config/sensors.json")
    if sen:
        for l in sen["lidars"]:
            m.lidars.append(Lidar(l["id"], np.array(l["base_T_sensor"]), range_m=float(l.get("protective_field_profile_m", 9.0))))
        for c in sen["cameras"]:
            d = c.get("streams", {}).get("depth")
            if d:
                w, h = d["resolution"]
                m.cams.append(DepthCam(c["id"], np.array(d["base_T_optical"]), np.array(d["K"]), w, h))
    else:   # 설정 파일이 없을 때 같은 배치의 기본값
        for name, x, y, yaw in [("lidar_front", 0.54, 0.305, math.pi / 4), ("lidar_rear", -0.54, -0.305, 5 * math.pi / 4)]:
            T = np.eye(4)
            T[:2, :2] = [[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]]
            T[:3, 3] = [x, y, 0.17]
            m.lidars.append(Lidar(name, T))
    acc_w = float(os.environ.get("FBR_ACC_W", "0") or 0)   # 회전 각가속 상한 (예전 fbr_nav_dual.py --acc-w, 0 = 그대로)
    if acc_w > 0:
        m.acc_w = min(m.acc_w, acc_w)
    return m
