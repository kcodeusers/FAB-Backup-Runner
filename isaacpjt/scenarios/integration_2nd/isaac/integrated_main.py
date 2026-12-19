"""메인(통합): 팀 바퀴 물리 주행 런타임 + 내 팔 실행기 (한 Isaac 프로세스)

  팀 FAB-Backup-Runner/src/navigation/tests/navigation_base.py 의 run(step_hook=...) 을 그대로 씀 (팀 파일은 안 고침)
    - 팀: 장면(fab_practice_fabmover.usda), 바퀴 물리, ROS Bridge(/clock · odom · TF · cmd_vel) — 바퀴만 명령
    - 나(ArmHook): 매 물리 프레임 한 번 불림. 팔 관절 · 그리퍼 · 카메라 · Pod 붙이기 · 랙 Pod 운반
  팔 명령은 std_msgs/String(JSON):  /fabflow/{amr}/arm/cmd -> /fabflow/{amr}/arm/status  (load_server.py 가 LoadPods 로 감쌈)

  좌표: 정차 위치마다 미리 만든 계획 입력(runs/stations/<정차>.pkl)과 격자는 '명목 정차 자세' 기준.
    실제로 선 자세와의 차이 Δ = T(명목 팔 받침) · T(실제 팔 받침)^-1 로 Pod 추정을 명목 좌표로 옮겨 계획 -> 관절 궤적은 그대로 씀
    (차체에 붙은 랙 · 팔은 같이 움직이므로 정확, 바닥에 고정된 장비 · 스토커 충돌 상자만 Δ 만큼 어긋남 — 도킹 오차 15 mm 이내)

  관제 실행은 src/fab_run/fleet.py (ros2 launch launch/fab.launch.py), 독립 실행은 tools/run_fleet_trial.py
"""
import argparse
import copy
import json
import os
import pickle
from dataclasses import replace as dc_replace
import sys
import threading
import time
from pathlib import Path

ap = argparse.ArgumentParser()
ap.add_argument("--arm-stations", required=True, help="json: {정차 이름: {pkl, templates: {RACK_Sx: 격자 pkl}}}")
ap.add_argument("--vision-dir", required=True)
ap.add_argument("--method", default="H2G:yolo11s_pose")
ap.add_argument("--amr", default="amr_1")
ap.add_argument("--arm-log", required=True)
ap.add_argument("--v-line", type=float, default=0.20)
ap.add_argument("--shots", type=int, default=3)
ap.add_argument("--shot-poses", default="", help="json {정차: {칸: 관절값(rad)}}: 이 칸은 여기서 찍고, 비전 뒤 원래 관찰 자세로 옮겨 집음 (IO1 YOLO 깊이 오차, 2026-12-13)")
ap.add_argument("--slot-check", action="store_true", help="하역 전에 포트 · 칸을 찍어 빈 칸 AI(slot_v1)로 비었는지 확인")
ap.add_argument("--survey", default="", help="json {station, tgt, poses:[{q, back, az, el}]}: 첫 적재 전에 이 자세들로 옮겨 찍어 저장 (관찰 자세 고르기 · 데이터 수집)")
ap.add_argument("--peers", default="", help="둘째 로봇들 \"팀이름:프림:팔이름:비전폴더;...\" (예 amr_02:/World/FABMOVER_02:amr_2:/run/vision_amr_02) - tools/run_fleet_trial.py 가 넣음")
ap.add_argument("--fab-tool-ports", type=Path, help="관제 장비 투입·배출 포트 설정")
ap.add_argument("--fab-fleet-stations", type=Path, help="관제와 공유하는 정차표")
ap.add_argument("--wrist-on-demand", action="store_true")
ap.add_argument("--team-root", type=Path, default=Path.home() / "workspace/FAB-Backup-Runner")
A, _ = ap.parse_known_args()
os.environ["FAB_INSERT"] = "center"
SEMI = Path(__file__).resolve().parents[1]
if float(os.environ.get("FAB_PHYS_HZ", "0")) > 0:            # 실험 전용: 팀 240 Hz 검사를 이 프로세스에서만 지나감 (integration/phys_hz_bypass.py)
    sys.path.insert(0, str(A.team_root / "src/navigation/scripts"))
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "integration"))
    import phys_hz_bypass
    phys_hz_bypass.apply()
if os.environ.get("FAB_ASYNC_RENDER", "0") == "1":
    # 실험 (2026-12-16): 그리기를 주 스레드에서 떼어 냄 (비동기 렌더링). 한 장의 절반(약 25 ms)이 '그리기 · 발행 · 기록' 이라 다른 코어로 넘겨 봄.
    # 팀 navigation_base 가 SimulationApp 을 만들기 때문에, 팀 파일은 그대로 두고 여기서 시작 인자만 얹음.
    from isaacsim import SimulationApp as _SA
    _sa_init = _SA.__init__

    def _sa_async(self, launch_config=None, *a_, **k_):
        c = dict(launch_config or {})
        c["extra_args"] = list(c.get("extra_args", [])) + ["--/app/asyncRendering=true",
                                                           f"--/app/asyncRenderingLowLatency={os.environ.get('FAB_ASYNC_LOWLAT', 'true')}"]
        _sa_init(self, c, *a_, **k_)

    _SA.__init__ = _sa_async
sys.path.insert(0, str(A.team_root / "src/navigation/tests"))
import navigation_base as NB  # noqa: E402  (여기서 SimulationApp 생성 · 팀 인자 해석)
MECANUM = bool(getattr(NB, "MECANUM", False))   # 새 메카넘 로봇(팀 v5 작업 사이클): 고정 · 팔 허가는 팀 런타임이 맡음

sys.path.insert(0, str(SEMI / "isaac"))
arm_planner = A.team_root / "src/manipulation/arm_planner"
sys.path.insert(0, str(arm_planner / "tools"))
sys.path.insert(0, str(arm_planner / "isaac"))
sys.path.insert(0, str(A.team_root / "src/vision/pod_vision/isaac"))
if A.fab_tool_ports:
    sys.path.insert(0, str(SEMI.parent / "integration_1st/isaac"))
    from fab_stocker_inventory import StockerScene
    from fab_tool_cycle import ToolController


    def _color_pod_body(stage, prim, processed):
        """관제가 만드는 Pod 의 색칠을 내 통합 규칙(몸통 Shell 만 주황 / 초록)으로 (2026-12-16).
        팀 color_pod 는 Pod 전체에 한 재질을 덮어씌워 창 · 손잡이 · 바닥까지 한 색이 됨 -> 비전 모델(pod_color_v1)이 배운 모습과 달라
        높이를 5 mm 낮게 추정(ctl_four5: 추정 - 명목 z -6.3 mm, 실제 -1.4 mm)하고 AI - ICP 가 6 mm 어긋나 싣기가 실패함. FAB_CTL_POD_COLOR=team 이면 팀 방식 그대로"""
        from pxr import Gf, UsdGeom, UsdShade
        UsdShade.MaterialBindingAPI(prim).UnbindAllBindings()
        shell = stage.GetPrimAtPath(f"{prim.GetPath()}/Shell")
        if shell.IsValid():
            UsdShade.MaterialBindingAPI(shell).UnbindAllBindings()
            UsdGeom.Gprim(shell).GetDisplayColorAttr().Set([Gf.Vec3f(0.00, 0.38, 0.06) if processed else Gf.Vec3f(0.92, 0.28, 0.00)])
        # 새 Pod 모양(디자인 B, FAB_FOUP_SKIN=b): 미완 · 완성 그림 판이 함께 든 파일이라 상태에 맞는 판만 보이게 (합성 자료 pod_robot_data_task 와 같은 규칙, 12-17)
        for c in prim.GetChildren():
            if c.GetName().startswith("Skin_"):
                UsdGeom.Imageable(c).GetVisibilityAttr().Set("inherited" if c.GetName().endswith("_done") == bool(processed) else "invisible")

    def _diag_at_pose(orig):
        """진단 (2026-12-16, ctl_v3four1: 'tool4 투입 포트에 해당 Pod를 확인하지 못했습니다'): 포트 위 Pod 확인(25 mm)이 거짓일 때 실제 거리 · 사용 중 여부를 2 s 에 한 번 찍음"""
        last = {}

        def at_pose(self, asset, location):
            ok = orig(self, asset, location)
            if not ok and time.time() - last.get(asset, 0.0) > 2.0:
                last[asset] = time.time()
                try:
                    prim = self.hook.world.stage.GetPrimAtPath(f"/World/FOUPs/{asset}")
                    pos = [float(v) for v in self.hook.foups[asset].get_world_pose()[0]] if asset in self.hook.foups else None
                    d = [round((a - float(b)) * 1000, 1) for a, b in zip(pos, location)] if pos else None
                    print(f"[진단] 포트 확인 거짓 {asset[:14]}: 유효={prim.IsValid()} 활성={prim.IsValid() and prim.IsActive()} 사용 중={self.hook.asset_in_use(asset)} "
                          f"실제 - 기준 mm {d} (허용 25)", flush=True)
                except Exception as e:
                    print(f"[진단] 포트 확인 진단 실패 {e!r}", flush=True)
            return ok
        return at_pose
    if os.environ.get("FAB_TRAVEL_DIAG", "1") != "0":
        ToolController.at_pose = _diag_at_pose(ToolController.at_pose)
    if os.environ.get("FAB_CTL_POD_COLOR", "") != "team":
        import fab_stocker_inventory as _fsi
        import fab_tool_cycle as _ftc
        _fsi.color_pod = _ftc.color_pod = _color_pod_body
if MECANUM and os.environ.get("FAB_WHEEL_OVERRIDE", "0") == "1":   # 기본: 팀 에셋의 바퀴 값 · 정지 판정 그대로 (PR #37 부터 22.9 Nm 로 완주). 1: 옛 에셋용 덮어쓰기(60 Nm, 감쇠 1000)
    from common import mecanum_overlay  # noqa: E402
    mecanum_overlay.install(lambda m: print(m, flush=True))
elif MECANUM:
    print("[메카넘] 덮어쓰기 끔: 팀 에셋 값 그대로", flush=True)
if MECANUM and os.environ.get("FAB_STILL_REBASE", "0") == "1":    # 팀 에셋 수정 제안 시험 (FAB_SHARED_STILL=1 과 함께: 팀 도킹 판정 그대로)
    from common import mecanum_overlay as _mo  # noqa: E402
    _mo.install_rebase(lambda m: print(m, flush=True))
import numpy as np  # noqa: E402
import omni.replicator.core as rep  # noqa: E402
from isaacsim.core.prims import SingleXFormPrim, XFormPrim  # noqa: E402
from isaacsim.core.utils.stage import add_reference_to_stage  # noqa: E402
from isaacsim.core.utils.types import ArticulationAction  # noqa: E402
from pxr import Sdf, UsdGeom, UsdPhysics  # noqa: E402

from common import fabmover2 as G  # noqa: E402
import controllers.rack_shelf_controller as RC  # noqa: E402
from controllers.load_executor_controller import LoadExecutorController  # noqa: E402
from controllers.rack_shelf_controller import PlanError, RackShelfController, Segment  # noqa: E402
from controllers.template_pick_controller import TemplateGrid, shell_controller  # noqa: E402
from controllers.vision_loop_controller import D_CV, T_of, VisionLoopController  # noqa: E402
from tasks.practice_sector_task import FOUP_USD  # noqa: E402  비전이 학습한 Pod(foup_custom). nnfc 의 foup_200 을 쓰면 IO1 만 모양이 달라 YOLO 가 6 % 멀게 봄 (2026-12-13 run4~8)
# Pod 겉모습 사본 (FAB_FOUP_SKIN, 2026-12-16): 1 = 상태별 이미지 사본 (미완 foup_custom_skin_raw.usda / 완성 foup_custom_skin_done.usda,
# tools/make_foup_skin_states.py), 또는 usda 경로 하나(모든 Pod 에). 치수 · 물리는 원본과 같고 겉모습만 다름. 비전이 원본 모양으로 학습됐으므로 기본은 끔
_skin = os.environ.get("FAB_FOUP_SKIN", "0")


# 관제가 실행 중에 만드는 Pod 용: 미완 · 완성 판이 함께 든 파일 (색칠 함수가 상태에 맞는 판만 보이게 함)
POD_BOTH = next((q for q in (Path(__file__).resolve().parents[1] / "assets/foup_design_b/foup_design_b_both.usda",
                             Path.home() / "workspace/semi_fab/assets/foup_design_b/foup_design_b_both.usda") if q.exists()), None)


def pod_done(nm):
    """완성(초록) Pod 인가: 장비 포트 + 반납 선반 d1~d5 (서쪽 섹터 E0_B~E4_B). 그 밖(선반)은 미완(주황)"""
    return "_LP" in nm or nm.startswith("STK_IO") or (len(nm) > 4 and nm[0] == "E" and nm[1].isdigit() and nm[2:5] == "_B_")


def pod_usd(nm):
    """이 이름의 Pod 에 쓸 모델 파일"""
    if _skin in ("", "0"):
        return FOUP_USD
    if _skin == "1":
        return Path(__file__).resolve().parents[1] / f"assets/foup/foup_custom_skin_{'done' if pod_done(nm) else 'raw'}.usda"
    if _skin == "b":                                           # Design B (assets/foup_design_b, 색 유리 느낌 + 안쪽 받침 그림)
        return Path(__file__).resolve().parents[1] / f"assets/foup_design_b/foup_design_b_{'done' if pod_done(nm) else 'raw'}.usda"
    return Path(_skin).resolve()


if _skin not in ("", "0"):
    print(f"[통합] Pod 겉모습 사본 사용: {_skin}", flush=True)

ROBOT = getattr(NB, "ROBOT_PRIM", "/World/FABMOVER_01")
# 새 로봇은 물리 240 Hz, 렌더는 4 프레임에 1번(옛 로봇 120 Hz, 2 프레임에 1번). 프레임 수로 기다리는 곳(촬영 전 렌더 대기 등)은
# 시간이 1/4 로 줄어 렌더 2장만 지나고 찍음 -> 색 · 깊이 사진이 팔이 멈추기 전 것 (AI-ICP 2.4 -> 12.7 mm, cmd_1214_234909)
# 걸음 수로 세는 대기(찍기 전 · 놓은 뒤 가라앉기)는 240 Hz 때의 시뮬 시간과 같게 (2026-12-16: 120 Hz 면 3). 안 맞추면 대기가 두 배로 늘어남
_PHYS_HZ = float(os.environ.get("FAB_PHYS_HZ", "0") or 0) or 120.0      # 0 = 에셋 그대로. 팀 에셋이 2026-12-16 (#55) 부터 120 Hz
WAITK = max(1, round(6 * _PHYS_HZ / 240.0)) if MECANUM else 1
# 프레임 줄이기 1 (2026-12-15): 화면 그리기 · 발행 주기. 팀 기본 60 Hz(4 걸음마다). FAB_RENDER_HZ=30 이면 8 걸음마다
# 팀 파일은 안 고치고 불러온 모듈의 값만 실행 중에 바꿈. 사진 찍기 전 기다리는 걸음 수는 그린 장 수가 같도록 같이 늘림
RENDER_HZ = float(os.environ.get("FAB_RENDER_HZ", "0") or 0)
RS = 1.0
if RENDER_HZ > 0 and MECANUM:
    _old = int(getattr(NB, "PUBLISH_STRIDE", 4))
    NB.PUBLISH_STRIDE = max(1, round(1.0 / RENDER_HZ / NB.PHYSICS_DT))
    RS = NB.PUBLISH_STRIDE / _old
    print(f"[통합] 그리기 주기: {_old} 걸음마다 -> {NB.PUBLISH_STRIDE} 걸음마다", flush=True)
# 프레임 줄이기 2: 손목 카메라를 사진 찍는 단계에서만 그림 (FAB_CAM_SHOT_ONLY=1). 켠 직후의 사진은 옛 장면일 수 있어 더 기다림
SHOT_ONLY = A.wrist_on_demand or os.environ.get("FAB_CAM_SHOT_ONLY", "0") == "1"
RENDER_NEED = os.environ.get("FAB_RENDER_NEED", "0") == "1"
# 손목 카메라 실시간 보기 (12-17, AI 노트북 화면용): FAB_WRIST_LIVE=1 이면 팔이 일하는 동안 손목 카메라를 계속 그리고
# 줄인 사진(JPEG)을 /fabflow/<로봇>/wrist/live (std_msgs/String JSON: amr, op, stage, cid, t, w, h, jpg=base64)로 보냄.
# 간격은 실제 시간 기준 FAB_WRIST_LIVE_HZ(기본 15, 상한) Hz: 시뮬이 느려도(실제의 0.2 ~ 0.3 배) 그려진 장면은 빠짐없이 보냄.
# (처음엔 시뮬 시각 5 Hz 로 재서 실제로는 초당 1 장만 나갔음: demo_1217_183556)
# 카메라를 더 오래 그리므로 팔 작업 중 프레임이 조금 내려감 (주행 중에는 그대로 꺼 둠).
WRIST_LIVE = os.environ.get("FAB_WRIST_LIVE", "0") == "1"
WRIST_LIVE_HZ = float(os.environ.get("FAB_WRIST_LIVE_HZ", "15"))
WRIST_LIVE_W = int(os.environ.get("FAB_WRIST_LIVE_W", "480"))
SHOT_STAGES = ("shoot", "wait_vision", "slot_shoot", "slot_wait", "survey_shoot")


# 상태 stamp 를 /clock 과 같은 방식(ns 로 자름)으로 맞춤 (2026-12-16). 팀 다리는 상태에 자르지 않은 실수 시각을 넣고 /clock 은 ns 로 잘라 보내서,
# 같은 걸음의 둘을 읽으면 now - stamp = -5e-10 s 가 나와 팀 실행기가 '미래 값'으로 보고 work_permit_lost 로 정지함
# 빠른 재생(FAB_TIME_SCALE)에서 달리다 멈칫하던 문제 (2026-12-16, fast2_a 33번): 가속이 배율^2 로 커져 접어 둔 팔이 더 떨림
# (에셋이 재는 팔 관절 속도: 평소 최대 0.008, 배율 2 에서 0.036 rad/s). 에셋은 주행 중 이 값이 0.01 을 넘으면 '팔이 움직인다'고 보고
# 주행 허가를 거둬 급정지시킴 (runtime/core.py arm > .01 -> WAIT_ARM_SAFE). 팀 파일은 안 고치고, 주행 모드에서만 이 관측값을 배율만큼 나눠 줌.
# 기본 나눗수 = 1.5 x 배율^2 (배율 1 이면 아무것도 안 함). FAB_ARM_STILL_K 로 직접 줄 수 있음
_TS = float(os.environ.get("FAB_TIME_SCALE", "1") or 1)
ARM_STILL_K = float(os.environ.get("FAB_ARM_STILL_K", "0") or 0) or (1.5 * _TS * _TS if _TS > 1.0 else 1.0)


def _relax_arm_still(runtime):
    cls = type(runtime)
    if ARM_STILL_K <= 1.0 or getattr(cls, "_fab_arm_still", False):
        return
    orig = cls.motion_speeds

    def motion_speeds(self, linear, angular, joints):
        lin, ang, arm = orig(self, linear, angular, joints)
        return (lin, ang, arm / ARM_STILL_K) if getattr(self, "mode", "") == "travel" else (lin, ang, arm)
    cls.motion_speeds, cls._fab_arm_still = motion_speeds, True
    print(f"[통합] 주행 중 팔 떨림 판정을 {ARM_STILL_K:.1f} 배 느슨하게 (0.01 -> {0.01 * ARM_STILL_K:.3f} rad/s)", flush=True)


def _diag_travel(runtime):
    """진단 (2026-12-16): 주행 모드에서 에셋이 주행 허가를 거두는 세 조건(팔 움직임 · 팔 접힘 · 화물 받침) 중 무엇이 깨졌는지 0.5 s 에 한 번 찍음. FAB_TRAVEL_DIAG=0 이면 끔"""
    cls = type(runtime)
    if os.environ.get("FAB_TRAVEL_DIAG", "1") == "0" or getattr(cls, "_fab_diag", False):
        return
    orig = cls.read_observation

    def read_observation(self):
        o = orig(self)
        try:
            if getattr(self, "mode", "") == "travel" and (o.arm_active or not o.arm_stowed or not o.tool_and_payload_supported):
                now = time.time()
                if now - getattr(self, "_fab_diag_t", 0.0) > 0.5:
                    self._fab_diag_t = now
                    q = np.asarray(self.robot.get_joint_positions())[self.ai]
                    win = getattr(self, "stationary_window", None)
                    print(f"[진단] {getattr(self, 'path', '')} t={self.now:.2f} 주행 허가 조건 깨짐: 팔 움직임={o.arm_active} (정지 관측 유효={self.stationary_ready()}"
                          f"{', ' + str({k: (round(v, 4) if isinstance(v, float) else v) for k, v in win.latest.items() if k in ('valid', 'arm_speed_rad_s', 'sample_count', 'span_s', 'reason')}) if win is not None else ''}) "
                          f"팔 접힘={o.arm_stowed} (자세 차 {float(np.max(np.abs(q - self.travel_posture))):.4f} rad, 기준 0.08) 화물 받침={o.tool_and_payload_supported}", flush=True)
        except Exception as e:
            print(f"[진단] 실패 {e!r}", flush=True)
        return o
    cls.read_observation, cls._fab_diag = read_observation, True


# (독립 실행은 내 실행기 executor_load.py 가 1 ms 여유로 피했지만, 관제 운전은 팀 실행기를 그대로 씀: ctl_auto2 시뮬 154.5 s 적재 직전 정지)
def _clock_aligned_status(bridge):
    pub = getattr(bridge, "status_pub", None)
    if pub is None or getattr(pub, "_fab_ns", False):
        return
    orig = pub.publish

    def publish(msg):
        try:
            d = json.loads(msg.data)
            t = float(d["stamp"])
            sec = int(t)
            d["stamp"] = (sec * 10 ** 9 + int((t - sec) * 1e9) - 1) / 1e9      # 실행기 시계 = 전체 ns / 1e9. 1 ns 앞당겨 항상 now - stamp > 0
            msg.data = json.dumps(d)
        except Exception:
            pass
        return orig(msg)
    try:
        pub.publish, pub._fab_ns = publish, True
    except Exception as e:
        print(f"[통합] 상태 stamp 맞추기 못 넣음: {e!r}", flush=True)


def shot_wait(n):
    """사진 찍기 전 기다릴 걸음 수"""
    return int(round((n + (24 if SHOT_ONLY else 0)) * WAITK * RS))


MANIP = f"{ROBOT}/Manipulator"
# 2대 이상(tools/run_fleet_trial.py): 첫 로봇은 팀 주 로봇, 나머지는 팀 navigation_base 의 peer. 팔 실행기(ArmHook)를 로봇마다 하나씩 둠
PEERS = [dict(zip(("robot_id", "prim", "amr", "vdir"), x.split(":"))) for x in A.peers.split(";") if x]
ROBOTS = [ROBOT] + [x["prim"] for x in PEERS]
GEM_RGB = f"{MANIP}/links/gripper_fixed/gemini2_mount/Gemini2/Orbbec_Gemini2/camera_rgb/camera_rgb/Stream_rgb"
W_IMG, H_IMG = 960, 536
K = [[W_IMG * 2.97 / 5.539, 0, W_IMG / 2], [0, W_IMG * 2.97 / 5.539, H_IMG / 2], [0, 0, 1]]
RC.MARGIN_SELF = 0.010
RC.ALT_J4 = bool(os.environ.get("FAB_Q_DRIVE"))            # 새 주행 자세(런처 FAB_Q_DRIVE): 현장 하역 계획도 손목1 표현을 바꿔 봄
STATIONS = json.loads(Path(A.arm_stations).read_text())
STORAGE_SLOTS = {}
if A.fab_fleet_stations:
    facilities = json.loads(A.fab_fleet_stations.read_text())["facilities"]
    STORAGE_SLOTS = {name: tuple(spec["stock_slots"].values()) for name, spec in facilities.items()
                     if spec.get("stock_slots")}
Path(A.arm_log).parent.mkdir(parents=True, exist_ok=True)
LOGF = open(A.arm_log, "a")


def log(m):
    m = time.strftime("%H:%M:%S ") + m
    print(m, flush=True)
    LOGF.write(m + "\n")
    LOGF.flush()


def T_pose(p, q):
    return T_of(np.asarray(p, float), G.quat_to_R(np.asarray(q, float)))


def yaw_of(T):
    return float(np.arctan2(T[1, 0], T[0, 0]))


def quat_yaw(y):
    return np.array([np.cos(y / 2), 0, 0, np.sin(y / 2)])


# ---------------- 속도 ----------------
# 계획은 W_MAX(UR16e 정격의 1/3 ~ 1/2), 넣기 0.10 m/s 로 만들어 둠 -> 재생할 때 제어기 시간을 k 배로 흘려 빠르게.
# 격자 · 하역 계획 파일(449개)을 다시 만들지 않아도 됨. 관절은 위치를 직접 넣어서(set_joint_positions) 빨라져도 추종 오차가 없음
#   빈손 이동 1.8배: 관절 최고 81 ~ 162 °/s (정격 120 / 180 °/s 의 68 ~ 90 %)
#   Pod 를 들고 · 넣고 빼기 1.5배: 관절 최고 47 ~ 95 °/s, 넣기 0.15 m/s
#   잡기 · 놓기 · 들기 · 내리기 1배: 그리퍼가 닫히는 시간과 받침에 닿는 순간은 그대로
SPEED_EMPTY = float(os.environ.get("FAB_SPEED_EMPTY", "1.8"))
SPEED_CARRY = float(os.environ.get("FAB_SPEED_CARRY", "1.5"))
FOLLOW = os.environ.get("FAB_FOLLOW", "0") == "1"               # 화면 카메라가 로봇을 부드럽게 따라감 (follow_frame)
FOLLOW_EYE = [float(v) for v in os.environ.get("FAB_FOLLOW_EYE", "3.6,2.8,3.4").split(",")]     # 로봇 기준 카메라 자리 (앞, 왼쪽, 높이 m)
FOLLOW_TAU = [float(v) for v in os.environ.get("FAB_FOLLOW_TAU", "1.2,2.5").split(",")]        # 따라가는 느리기 (위치 s, 방향 s)
LIVE_EVERY = int(os.environ.get("FAB_LIVE_EVERY", "48"))        # 손목 카메라 실시간 사진 주기 (물리 프레임, 48 = 시뮬 0.2 s)
FOLLOW_EVERY = int(os.environ.get("FAB_FOLLOW_EVERY", "4" if MECANUM else "1"))                # 화면을 그리는 주기(물리 프레임)와 맞춤
# 화면(--gui)을 높은 고정 시점에서 봄 (FAB_VIEW_FIXED, 2026-12-16): "ex,ey,ez;tx,ty,tz" 또는 1 = 두 섹터 전체가 보이는 기본 자리. 따라가기(--follow) 없이 씀
VIEW_FIXED = os.environ.get("FAB_VIEW_FIXED", "")
if VIEW_FIXED == "1":
    VIEW_FIXED = "-7,-9,24;-7,7,0"
VIDEO_EVERY = int(os.environ.get("FAB_VIDEO", "0"))            # 0 = 안 찍음
VIDEO_EYE = [float(v) for v in os.environ.get("FAB_VIDEO_EYE", "4.5,-7.5,7.5").split(",")]   # 로봇 기준 카메라 자리
PLAN_YIELD_S = float(os.environ.get("FAB_PLAN_YIELD", "0.02"))
CAM_ALWAYS = os.environ.get("FAB_CAM_ALWAYS", "0") == "1"       # 1: 손목 카메라를 주행 중에도 계속 그림 (예전 방식)
# 프레임 측정 · AMR 차체 카메라 부하 시험 (2026-12-15, common/frame_meter.py · common/amr_cameras.py)
FRAME_LOG = os.environ.get("FAB_FRAME_LOG", "0" if A.fab_tool_ports else "1") == "1"
AMR_CAMS = [c for c in os.environ.get("FAB_AMR_CAMS", "").split(",") if c]          # 예: camera_front_plusY,camera_rear_minusY (비면 안 켬)
AMR_CAM_STREAMS = [c for c in os.environ.get("FAB_AMR_CAM_STREAMS", "color,depth").split(",") if c]
AMR_CAM_HZ = float(os.environ.get("FAB_AMR_CAM_HZ", "15"))      # 0 = 매 장
PARKED = [c for c in os.environ.get("FAB_PARKED", "").split(",") if c]              # 세워 둔 로봇 프림 (카메라를 안 켬)
METER, AMR_CAM, WRIST_ON = None, None, set()
# 실은 Pod 를 차체에 맞추는 일을 그리는 걸음에만 (2026-12-16). four_v2_1: Pod 를 실은 뒤 내 팔 처리가 한 장 13 -> 43 ms 로 늘고
# 팔이 쉬는 주행 중에도 그대로였음. 걸음마다 로봇별로 차체 위치 · 속도를 읽고 Pod 위치를 USD 와 Fabric 에 쓰고 있었음
CARRY_LAZY = os.environ.get("FAB_CARRY_LAZY", "0") == "1"
RENDER_STEP = [True]                                           # 이번 걸음 뒤에 그리는가 (FleetHook.post_physics 가 팀 루프의 frame 을 보고 채움)
# ROS 받기(spin_once)를 걸음마다가 아니라 N걸음마다 (2026-12-16). m_prof: 로봇마다 내 노드 1번 + 팀 노드 1번 = 걸음당 6번,
# 한 번에 0.3~0.7 ms (받을 것이 없어도 대기 목록을 매번 새로 만듦). FAB_SPIN_EVERY = 내 팔 명령 노드, FAB_TEAM_SPIN_EVERY = 팀 주행 노드(실험)
SPIN_FAST = os.environ.get("FAB_SPIN_FAST", "0") == "1"       # 노드마다 실행기를 계속 써서 받기 한 번의 비용을 줄임 (간격은 그대로)
# FAB_SPIN_TAKE=N: 구독 메시지는 걸음마다 직접 꺼내고, 원래 spin_once 는 N걸음마다만 (k_spin8: 간격만 늘리면 주행 명령이 늦어 도킹 38 -> 54 s, 옆 20 -> 55 mm)
SPIN_TAKE = max(0, int(os.environ.get("FAB_SPIN_TAKE", "0")))
SPIN_EVERY = max(1, int(os.environ.get("FAB_SPIN_EVERY", "1")))
TEAM_SPIN_EVERY = max(1, int(os.environ.get("FAB_TEAM_SPIN_EVERY", "1")))


def slow_spin():
    import rclpy
    if getattr(rclpy, "_fab_spin", None) or (SPIN_EVERY == 1 and TEAM_SPIN_EVERY == 1 and not SPIN_FAST and not SPIN_TAKE):
        return
    orig, cnt, exes = rclpy.spin_once, {}, {}
    if SPIN_FAST:
        # rclpy.spin_once(node) 는 부를 때마다 공용 실행기에 노드를 넣었다 뺌 -> 그때마다 깨우기 신호가 나가 대기 목록을 두 번 만듦 (n_prof: guard_condition.trigger)
        # 노드마다 실행기를 하나 만들어 계속 씀. 하는 일은 같음 (준비된 콜백 하나 처리), 받는 간격도 그대로
        from rclpy.executors import SingleThreadedExecutor
        raw = orig

        def orig(node, *a, timeout_sec=None, **k):    # noqa: F811
            e = exes.get(id(node))
            if e is None:
                e = exes[id(node)] = SingleThreadedExecutor(context=node.context)
                e.add_node(node)
            return e.spin_once(timeout_sec=timeout_sec)

    from rclpy.subscription import Subscription
    only = Subscription.CallbackType.MessageOnly

    def take(node):
        """받을 메시지를 대기 목록 없이 바로 꺼냄 (rclpy 실행기의 _take_subscription 과 같은 일). 없으면 구독 하나에 수 마이크로초"""
        for sub in node.subscriptions:
            try:
                with sub.handle:
                    got = sub.handle.take_message(sub.msg_type, sub.raw)
            except Exception:  # noqa: BLE001
                continue
            if got is not None:
                sub.callback(got[0]) if sub._callback_type is only else sub.callback(*got)

    def spin_once(node, *a, **k):
        if SPIN_TAKE:
            # 구독은 걸음마다 바로 꺼내고(주행 명령이 늦어지지 않음), 타이머 · 서비스 같은 나머지는 SPIN_TAKE 걸음마다 원래 방식으로
            take(node)
            c = cnt[id(node)] = cnt.get(id(node), 0) + 1
            return orig(node, *a, **k) if c % SPIN_TAKE == 0 else None
        every = SPIN_EVERY if node.get_name().endswith("_arm_executor") else TEAM_SPIN_EVERY
        if every > 1:
            c = cnt[id(node)] = cnt.get(id(node), 0) + 1
            if c % every:
                return None
            orig(node, *a, **k)                       # 건너뛴 만큼 밀리지 않게 한 번 더 (한 번에 콜백 하나만 처리하므로)
        return orig(node, *a, **k)
    rclpy._fab_spin, rclpy.spin_once = orig, spin_once
    log(f"[통합] ROS 받기 간격: 내 노드 {SPIN_EVERY}걸음마다, 팀 노드 {TEAM_SPIN_EVERY}걸음마다 (건너뛴 걸음 뒤에는 두 번), 실행기 계속 쓰기 {SPIN_FAST}, 직접 꺼내기 {SPIN_TAKE}")


# 한 걸음 안에서 같은 로봇 상태를 여러 번 읽지 않게 (FAB_READ_CACHE=1, 2026-12-16). m_prof: 팀 제어가 걸음마다 로봇당
# 관절 속도 6번 · 위치 4번을 읽음 (read_robot 을 제어 · 발행 · 관측이 각각 부름). 물리가 한 걸음 가기 전에는 값이 같으므로 처음 읽은 것을 돌려줌.
# 값이 바뀌는 때(world.step, 그 로봇에 set_* / apply_* 를 부른 때)마다 버림 -> 돌려주는 값은 캐시 없이 읽은 것과 같음
READ_CACHE = os.environ.get("FAB_READ_CACHE", "0") == "1"


def read_cache():
    from isaacsim.core.api import World
    from isaacsim.core.prims import Articulation
    if getattr(Articulation, "_fab_cache", None) is not None:
        return
    store, stat = {}, [0, 0]
    Articulation._fab_cache = store

    def key_of(v):
        if isinstance(v, np.ndarray):
            return (v.shape, v.tobytes())
        if isinstance(v, (list, tuple)):
            return tuple(key_of(x) for x in v)
        return v

    def cached(name):
        orig = getattr(Articulation, name)

        def get(self, *a, **k):
            try:
                key = (id(self), name, key_of(a), tuple(sorted((n, key_of(v)) for n, v in k.items())))
                hit = store.get(key)
            except TypeError:
                return orig(self, *a, **k)
            if hit is None:
                stat[1] += 1
                hit = store[key] = orig(self, *a, **k)
            else:
                stat[0] += 1
            if isinstance(hit, tuple):
                return tuple(x.copy() if isinstance(x, np.ndarray) else x for x in hit)
            return hit.copy() if isinstance(hit, np.ndarray) else hit
        setattr(Articulation, name, get)

    def clearing(cls, name):
        orig = getattr(cls, name)

        def call(self, *a, **k):
            store.clear()
            return orig(self, *a, **k)
        setattr(cls, name, call)

    for n in ("get_joint_velocities", "get_joint_positions", "get_world_poses", "get_linear_velocities", "get_angular_velocities", "get_velocities"):
        if hasattr(Articulation, n):
            cached(n)
    for n in [n for n in dir(Articulation) if n.startswith(("set_", "apply_", "post_reset", "initialize"))]:
        if callable(getattr(Articulation, n)):
            clearing(Articulation, n)
    clearing(World, "step")
    clearing(World, "reset")
    Articulation._fab_stat = stat
    log("[통합] 로봇 상태 읽기 캐시 켬 (걸음 안에서만, 쓰기 · 물리 걸음마다 비움)")


def hold_tol(log_, cls):
    """실험 전용 (FAB_HOLD_TOL_UM, 2026-12-16): 팀 작업 고정(WorkPoseFixture.enforce)은 팔 작업 중 걸음마다 로봇당 2번 차체를
    기준 자세로 되돌려 씀 (n_prof: set_root_transforms 한 번 0.32 ms, 팔 작업 구간에서 물리 +13 · 팀 제어 +15 ms/장).
    차체가 기준에서 허용 오차 안이면 쓰지 않고 넘어가게 해서 얼마나 줄어드는지 봄. 팀 검증 한계(1 um)와 다른 동작이라 정식 실행에 쓰지 말 것"""
    um = float(os.environ.get("FAB_HOLD_TOL_UM", "0"))
    if um <= 0:
        return
    if getattr(cls, "_fab_tol", None):
        return
    orig, tol, stat = cls.enforce, um * 1e-6, [0, 0]

    def enforce(self, robot):
        if self.active and self.reference is not None:
            e = self.errors(robot)
            if float(np.max(np.abs(e["position"]))) <= tol and e["angle"] <= 2 * tol:
                self.verified, self.state = True, "SIMULATION_WORK_HOLD"
                stat[0] += 1
                return self.report(robot)
        stat[1] += 1
        if (stat[0] + stat[1]) % 20000 == 0:
            log_(f"[통합] 작업 고정 실험: 건너뜀 {stat[0]}, 되돌려 씀 {stat[1]}")
        return orig(self, robot)
    cls._fab_tol, cls.enforce = tol, enforce
    log_(f"[통합] 작업 고정 실험: 허용 오차 {um:.0f} um 안이면 차체를 다시 쓰지 않음")


PROFILE = os.environ.get("FAB_PROFILE", "0") == "1"            # 구간별 함수 시간 (FleetHook.prof)
FABRIC = os.environ.get("FAB_FABRIC", "0") == "1"             # 물리 결과를 USD 대신 Fabric 에 (prepare_stage 에서 켬)


class FX:
    """SingleXFormPrim 자리에 끼우는 것: Fabric 경로(FAB_FABRIC=1)에서는 USD 에 옛 위치가 남으므로 위치를 Fabric 에서 읽음.
    (fabric_1, 2026-12-15: USD 로 읽은 팔 받침 위치가 시작 자리 그대로 -> 정차 오차 17 m 로 계산돼 적재 계획 실패)
    쓰기는 USD(물리가 받아 감) + Fabric(바로 읽어도 맞게) 둘 다. Fabric 을 안 켜면 예전과 완전히 같음"""

    def __init__(self, path, parent=None):
        self.one = SingleXFormPrim(path)
        self.view = XFormPrim([path]) if FABRIC else None
        # parent: 이 물체가 단단히 붙어 있는 움직이는 물체(FX). 물리가 따로 계산하지 않는 붙은 링크(팔 받침)는 Fabric 에 새 위치가 안 써짐
        # (fabric_2: 차체는 맞게 읽히는데 팔 받침은 시작 자리 그대로) -> 시작 때 USD 에서 고정 상대 위치를 재 두고 부모 위치에서 계산
        self.parent, self.off = (parent, None) if FABRIC else (None, None)
        if self.parent is not None:
            self.off = np.linalg.inv(T_pose(*parent.one.get_world_pose())) @ T_pose(*self.one.get_world_pose())

    def __getattr__(self, k):
        return getattr(self.one, k)

    def get_world_pose(self):
        if self.view is None:
            return self.one.get_world_pose()
        if self.off is not None:
            T = T_pose(*self.parent.get_world_pose()) @ self.off
            return T[:3, 3].copy(), G.R_to_quat(T[:3, :3])
        p, q = self.view.get_world_poses(usd=False)
        return np.asarray(p[0], float), np.asarray(q[0], float)

    def set_world_pose(self, p, q):
        self.one.set_world_pose(p, q)
        if self.view is not None:
            try:
                self.view.set_world_poses(np.asarray(p, float)[None], np.asarray(q, float)[None], usd=False)
            except Exception:  # noqa: BLE001
                pass


PARKED_ROBOTS = []                                            # 충전소에 세워 둔 기물 로봇 [{id, charger, prim, position, yaw}] (자세 발행용)
PARKED_CHARGERS = {"c1": (-18.0, 16.3), "c2": (-16.0, 16.3), "c3": (-14.0, 16.3), "c4": (-12.0, 16.3)}
ALL_PEER_IO = []                                              # 팀 PeerRobotIO 전부 (세워 둔 로봇 포함) - 물리 설정 실험용


def play_speed(label):
    if any(label.endswith(w) for w in ("잡기", "놓기", "들기", "내리기")):
        return 1.0
    if label.startswith(("팔 이동", "대기 자세로", "관찰 자세로")) or "다가가기" in label:
        return SPEED_EMPTY
    return SPEED_CARRY


class FromQ(RackShelfController):
    def __init__(self, *args, start_q, **kwargs):
        self.start_q = np.asarray(start_q, float)
        super().__init__(*args, **kwargs)

    def _home_sols(self):
        return [self.start_q]


class Transit(RackShelfController):
    def __init__(self, *args, start_q, goal_q, **kwargs):
        self.start_q = np.asarray(start_q, float)
        self.goal_q = np.asarray(goal_q, float)
        super().__init__(*args, **kwargs)

    def _plan_all(self):
        self.q_start = self.start_q
        self.segments = self._transit(self.q_start, self.goal_q, G.Q_INSERT,
                                      self._ctx(None, self.foups0, False, 1), "팔 이동")


# ================= 장면 준비 (물리 시작 전, 팀 prepare_stage 뒤에) =================
_orig_prepare = NB.PracticeTask.prepare_stage


def empty_names():
    """시작 때 비워 둘 자리(하역 목적지) 전체. 선반은 칸마다 정차가 따로라 한 정차의 설정만 보면 다른 정차가 그 Pod 를 다시 만듦 (2026-12-14)"""
    return {n for cfg in STATIONS.values() for n in cfg.get("empty", [])}


def prepare_stage():
    stage = _orig_prepare()
    if A.fab_tool_ports:
        posture = NB.trial_profile["agreed_travel_posture"]
        for root in ROBOTS:
            for joint, radians in zip(posture["joint_names"], posture["positions_rad"], strict=True):
                prim = stage.GetPrimAtPath(f"{root}/Manipulator/joints/{joint}")
                for name in ("state:angular:physics:position", "drive:angular:physics:targetPosition"):
                    attr = prim.GetAttribute(name)
                    if not attr.IsValid() or not attr.Set(float(np.degrees(radians))):
                        raise ValueError(f"{root}/{joint} 초기 주행 자세 설정 실패: {name}")
    try:                                                     # 물리 계산 스레드 수 (프레임 원인 측정, 2026-12-15). FAB_PHYSX_THREADS 를 주면 바꿈
        import carb
        st = carb.settings.get_settings()
        cur = st.get("/persistent/physics/numThreads")
        want = os.environ.get("FAB_PHYSX_THREADS", "")
        if want != "":
            st.set("/persistent/physics/numThreads", int(want))
        log(f"[통합] 그리기 설정: asyncRendering {st.get('/app/asyncRendering')}, lowLatency {st.get('/app/asyncRenderingLowLatency')}")
        log(f"[통합] 물리 스레드 수: 기존 {cur}" + (f" -> {int(want)}" if want != "" else " (그대로)"))
        keys = ("/physics/updateToUsd", "/physics/updateVelocitiesToUsd", "/physics/fabricEnabled", "/physics/disableContactProcessing", "/physics/disableSleeping")
        log(f"[통합] 물리 설정: {({k.split('/')[-1]: st.get(k) for k in keys})}")
        if os.environ.get("FAB_FABRIC", "0") == "1":
            # 물리 결과를 장면 파일(USD) 대신 메모리(Fabric)에 씀: 4대에서 물리 구간 56 ms 중 38 ms 가 USD 써 넣기였음 (cause_usd0, 2026-12-15)
            # 주의: 위치를 USD 에서 읽는 코드는 옛 값을 보게 됨 -> 시험 중인 스위치
            import omni.kit.app
            em = omni.kit.app.get_app().get_extension_manager()
            was = em.is_extension_enabled("omni.physx.fabric")
            em.set_extension_enabled_immediate("omni.physx.fabric", True)
            for k, v in (("/physics/fabricEnabled", True), ("/physics/updateToUsd", False), ("/physics/updateVelocitiesToUsd", False)):
                st.set(k, v)
            log(f"[통합] Fabric 경로 켬 (확장 원래 {'켜짐' if was else '꺼짐'}), 장면 그리기 Fabric 사용 {st.get('/app/useFabricSceneDelegate')}")
        for kv in [x for x in os.environ.get("FAB_PHYS_SET", "").split(",") if x]:      # 측정 전용: 예 /physics/updateToUsd=0
            k, v = kv.split("=")
            st.set(k, v.lower() in ("1", "true"))
            log(f"[통합] 물리 설정 바꿈 (측정 전용): {k} = {st.get(k)}")
        # 화면 없이 돌 때 기본 뷰포트(1280x900)를 그리지 않음 (FAB_NO_VIEWPORT=1, 2026-12-15). 아무도 안 보는 그림을 매 장 그리고 있었음
        # (Isaac 성능 안내서의 disable_viewport_updates 와 같은 것). 카메라 렌더 대상은 따로라 영향 없음. 화면 · 영상 저장 때는 안 씀
        if os.environ.get("FAB_NO_VIEWPORT", "0") == "1" and not getattr(NB.a, "gui", False) and not VIDEO_EVERY:
            from omni.kit.viewport.utility import get_active_viewport
            vp = get_active_viewport()
            if vp is not None:
                vp.updates_enabled = False
            log(f"[통합] 기본 뷰포트 그리기 끔: {vp is not None}")
        for kv in [x for x in os.environ.get("FAB_RTX_SET", "").split(",") if x]:        # 그리기 설정 (숫자): 예 /rtx/post/dlss/execMode=0
            k, v = kv.split("=")
            st.set(k, float(v) if "." in v else int(v))
            log(f"[통합] 그리기 설정 바꿈: {k} = {st.get(k)}")
    except Exception as e:  # noqa: BLE001
        log(f"[통합] 물리 스레드 수 설정 못 함: {e!r}")
    _lay = os.environ.get("FAB_LAYOUT", "") or ("wide" if os.environ.get("FAB_WIDE", "") not in ("", "0") else "")
    if _lay and not A.fab_tool_ports:                        # 관제는 런처가 검증한 dual 환경과 로봇 조합을 사용합니다.
        wide = A.team_root.resolve() / f"isaacpjt/fab_scene/fab_practice_fabmover_{_lay + ('_plain' if _lay == 'dual' and os.environ.get('FAB_COLOR', '') in ('', '0') else '')}.usda"
        stage.GetRootLayer().subLayerPaths = [str(wide)]
        log(f"[통합] 넓힌 장면: {wide.name}")
    EMPTY = empty_names()
    for st, cfg in STATIONS.items():
        D = pickle.load(open(SEMI / cfg["pkl"], "rb"))
        for n, (p, y) in D["foups"].items():                 # 집을 Pod: 내 계획 입력의 명목 자리 · 방향으로 (팀 장면은 12-11 내보낸 옛 방향)
            path = f"/World/FOUPs/{n}"
            if n in EMPTY:                                    # 하역 시험: 이 포트는 비워 둠 (팀 장면에 있으면 끔)
                if stage.GetPrimAtPath(path).IsValid():
                    stage.GetPrimAtPath(path).SetActive(False)
                continue
            if not stage.GetPrimAtPath(path).IsValid():
                add_reference_to_stage(str(pod_usd(n)), path)
            elif _skin not in ("", "0"):                      # 팀 장면에 이미 있던 Pod 도 겉모습 사본으로 (안 하면 내가 새로 놓은 Pod 만 무늬가 생김, skin_gui1)
                stage.GetPrimAtPath(path).GetReferences().SetReferences([Sdf.Reference(str(pod_usd(n)))])
            SingleXFormPrim(path, position=np.asarray(p, float) + [0, 0, 0.001], orientation=quat_yaw(y))
    if _skin == "b":                                           # 장면(맵)에 처음부터 놓여 있던 Pod 도 전부 새 모양으로 (계획 입력에 없는 것 포함, 12-17)
        _n = 0
        for c in stage.GetPrimAtPath("/World/FOUPs").GetChildren():
            if not stage.GetPrimAtPath(f"{c.GetPath()}/Skin_door").IsValid():
                c.GetReferences().SetReferences([Sdf.Reference(str(pod_usd(c.GetName())))])
                _n += 1
        print(f"[통합] 장면에 있던 Pod {_n} 개를 새 모양(디자인 B)으로 바꿈", flush=True)
    if os.environ.get("FAB_COLOR", "") not in ("", "0"):        # Pod 몸통 색 = 상태 (합성 데이터 · 색 학습 모델과 같은 규칙): 장비 포트에 있는 것 = 완성(초록), 그 밖(선반) = 미완(주황)
        from pxr import Gf, UsdGeom, UsdShade
        for c in stage.GetPrimAtPath("/World/FOUPs").GetChildren():
            sp = stage.GetPrimAtPath(f"{c.GetPath()}/Shell")
            if sp.IsValid():
                UsdShade.MaterialBindingAPI(sp).UnbindAllBindings()      # 재질이 붙어 있으면 색 값이 무시됨
                # 완성(초록) = 장비 포트 + 반납 선반 d1~d5 (서쪽 섹터 E0_B~E4_B). 반납 선반이 주황이면 '미완 선반에 완성품을 놓는' 모습이 됨 (사용자 지적 2026-12-15)
                nm = c.GetName()
                done = pod_done(nm)
                UsdGeom.Gprim(sp).GetDisplayColorAttr().Set([Gf.Vec3f(0.00, 0.38, 0.06) if done else Gf.Vec3f(0.92, 0.28, 0.00)])
    links = []
    for RB in ROBOTS:                                        # 로봇마다 (2대일 때 둘째 로봇 프림은 팀 prepare_stage 가 이미 만들어 둠)
        if not stage.GetPrimAtPath(f"{RB}/Manipulator/links").IsValid():
            log(f"[통합] 장면에 {RB} 없음 - 건너뜀")
            continue
        for s in ("S1", "S2", "S3", "S4"):
            for pth in (f"{RB}/links/carrier_{s}", f"{RB}/joints/{s}_VIRTUAL_TRANSPORT_LOCK"):
                if stage.GetPrimAtPath(pth).IsValid():
                    stage.GetPrimAtPath(pth).SetActive(False)
        links += [c.GetPath() for c in stage.GetPrimAtPath(f"{RB}/Manipulator/links").GetChildren()]
        if MECANUM:
            # 새 로봇: 랙에 실은 Pod(차체에 붙여 옮기는 kinematic)가 차체 · 랙과도 닿지 않게. 물리 뒤에 자리를 맞추므로 한 프레임(0.5 m/s 에서 2 mm) 늦어
            # 랙 안내면을 밀고, 그 충격이 차체 속도 값에 섞임: 정지 중인데 회전 속도 -0.09 rad/s 로 읽혀 이탈 완료 판정이 268 s 걸리고
            # 주행 제어기가 '갈 수 있는 궤적 없음'으로 중단 (Pod 4개, cmd_1215_003950). Pod 1개(위 칸)일 때는 안 나타났음
            links += [c.GetPath() for c in stage.GetPrimAtPath(f"{RB}/links").GetChildren() if c.GetPath() not in links]
        far = ["gripper_fixed", "gripper_moving", "tool_adapter", "arm_wrist_3_link", "arm_wrist_2_link", "arm_wrist_1_link"]
        near = ["arm_base_link_inertia", "arm_shoulder_link", "arm_upper_arm_link", "arm_forearm_link"]
        for n in far:
            UsdPhysics.FilteredPairsAPI.Apply(stage.GetPrimAtPath(f"{RB}/Manipulator/links/{n}")).CreateFilteredPairsRel().SetTargets(
                [f"{RB}/Manipulator/links/{m}" for m in near] + [f"{RB}/links/base_link"])
    for c in stage.GetPrimAtPath("/World/FOUPs").GetChildren():   # 붙인 Pod(kinematic)와 팔이 서로 밀지 않게 (fabmover_rack_task 와 같음). 2대면 두 로봇 모두와
        UsdPhysics.FilteredPairsAPI.Apply(c).CreateFilteredPairsRel().SetTargets(links)
    cexp = [c for c in os.environ.get("FAB_COLL_EXP", "").split(",") if c]
    if cexp:
        # 실험 전용 (2026-12-16): 팀 로봇 충돌 모양 줄이기. 로봇당 1,587개 = 롤러 접촉 구 992 (롤러 32개 x 31) + 차체 홈 상자 460 + 나머지
        #   pockets = 차체 홈 상자(work_hold_pockets · mecanum_pockets) 끔,  rollers16 / rollers7 = 롤러마다 구 31개 중 16 / 7개만 남김
        # 팀 검증 자산과 다른 접촉이라 정식 실행에 쓰지 말 것. 팀 파일은 안 건드림 (이 실행의 장면에만 덮어씀)
        keep = {"rollers16": set(range(0, 31, 2)), "rollers7": {0, 5, 10, 15, 20, 25, 30}}
        off = 0
        for p in stage.Traverse():
            sp = str(p.GetPath())
            if not p.HasAPI(UsdPhysics.CollisionAPI):
                continue
            kill = "pockets" in cexp and ("/work_hold_pockets/" in sp or "/mecanum_pockets/" in sp)
            if "/dual_trial_contact/sphere_" in sp:
                for k, ks in keep.items():
                    if k in cexp and int(sp.rsplit("_", 1)[1]) not in ks:
                        kill = True
            if kill:
                UsdPhysics.CollisionAPI(p).CreateCollisionEnabledAttr(False)
                off += 1
        log(f"[통합] 충돌 모양 실험 {cexp}: {off}개 끔")
    if os.environ.get("FAB_GPU_PHYS", "0") == "1":
        # 실험 전용 (2026-12-16): 물리 계산을 GPU 로. 팀 검증값(CPU · MBP)과 다른 물리라 정식 실행에 쓰지 말 것
        from pxr import PhysxSchema
        for p in stage.Traverse():
            if p.IsA(UsdPhysics.Scene):
                api = PhysxSchema.PhysxSceneAPI.Apply(p)
                api.CreateEnableGPUDynamicsAttr(True)
                api.CreateBroadphaseTypeAttr("GPU")
                log(f"[통합] 물리 실험: {p.GetPath()} GPU 물리 켬 (broadphase GPU)")
    for spec in [c for c in os.environ.get("FAB_PARKED_STATIC", "").split(";") if ":" in c]:
        # 충전소에 세워 둔 로봇: 모양과 충돌 모양만 남기고 물리 계산에서 뺌 (2026-12-15). 강체 51개 · 관절 50개가 계산에서 사라짐
        # 강체를 끄면 그 충돌 모양은 움직이지 않는 장애물이 됨 -> 다른 로봇이 부딪히면 막힘 (지나가지는 않음)
        import math
        from pxr import Gf, Sdf, Usd
        path, x, y, yaw = spec.split(":")
        x, y, yaw = float(x), float(y), float(yaw)
        prim = UsdGeom.Xform.Define(stage, path).GetPrim()
        prim.GetReferences().AddReference(str(NB.ASSET / "robot.usda"), "/FABMOVER")
        prim.CreateAttribute("xformOp:translate", Sdf.ValueTypeNames.Double3).Set(Gf.Vec3d(x, y, 0.003))
        prim.CreateAttribute("xformOp:orient", Sdf.ValueTypeNames.Quatf).Set(Gf.Quatf(math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)))
        prim.CreateAttribute("xformOpOrder", Sdf.ValueTypeNames.TokenArray).Set(["xformOp:translate", "xformOp:orient"])
        nb = nj = na = 0
        for p in Usd.PrimRange(prim):
            if p.HasAPI(UsdPhysics.ArticulationRootAPI):
                p.RemoveAPI(UsdPhysics.ArticulationRootAPI)
                na += 1
            if p.HasAPI(UsdPhysics.RigidBodyAPI):
                UsdPhysics.RigidBodyAPI(p).CreateRigidBodyEnabledAttr(False)
                nb += 1
            if p.IsA(UsdPhysics.Joint):
                UsdPhysics.Joint(p).CreateJointEnabledAttr(False)
                nj += 1
        log(f"[통합] 세워 둔 로봇 {path}: 물리에서 뺌 (강체 {nb} · 관절 {nj} · 관절 묶음 {na} 끔), 자리 ({x:.2f}, {y:.2f})")
        near = min(PARKED_CHARGERS, key=lambda c: math.hypot(PARKED_CHARGERS[c][0] - x, PARKED_CHARGERS[c][1] - y))
        on = math.hypot(PARKED_CHARGERS[near][0] - x, PARKED_CHARGERS[near][1] - y) < 0.5
        PARKED_ROBOTS.append({"id": f"parked_{len(PARKED_ROBOTS) + 1}", "charger": near if on else None, "prim": path,
                              "position": [round(x, 4), round(y, 4), 0.003], "yaw": round(yaw, 5)})
    log(f"[통합] 장면 준비: 정차 {list(STATIONS)}")
    return stage


NB.PracticeTask.prepare_stage = staticmethod(prepare_stage)


# ================= 정차 위치 하나의 계획 입력 =================
class Station:
    def __init__(self, name, cfg, vdir=None):
        self.name = name
        self.D = D = pickle.load(open(SEMI / cfg["pkl"], "rb"))
        ik = G.UrIK()
        ik.Bd, ik.Tt = D["Bd"], D["Tt"]
        if D.get("link_off"):
            ik.link_off, ik.link_boxes = D["link_off"], D["link_boxes"]
        ik.set_base(*D["base"])
        self.ik = ik
        self.obst, self.arm_obst = D["obst"], D["arm_obst"]
        hp, hz, hy = D["home_in_robot"]
        bp = np.asarray(D["base"][0], float)
        self.home = (bp + G.rotz(D["robot_pose"][2]) @ hp + [0, 0, hz - bp[2]], D["robot_pose"][2] + hy)
        self.nominal = {n: (np.asarray(p, float), float(y)) for n, (p, y) in D["foups"].items()}
        self.slots = D["slots"]
        self.T_base0 = T_pose(*D["base"])                    # 명목 팔 받침 (세계)
        self.templates = {}
        for dst, path in cfg.get("templates", {}).items():
            GRID = pickle.load(open(SEMI / path, "rb"))
            for ents in GRID.values():
                for e in ents:
                    for sg in e["segments"]:
                        if sg.label.endswith(("넣기", "빼기")):
                            sg.T *= 0.10 / A.v_line
                    e["total_T"] = sum(sg.T for sg in e["segments"])
            for tgt in D["picks"]:
                if tgt in GRID:
                    self.templates[(tgt, dst)] = TemplateGrid(ik, dict(self.nominal), self.obst, self.arm_obst, self.home, tgt, GRID[tgt])
        up = SEMI / cfg["pkl"].replace(".pkl", "_unload.pkl")        # 하역 미리 계획 (tools/unload_plans.py)
        self.unload_plans = pickle.load(open(up, "rb")) if up.exists() else {}
        cp = SEMI / cfg["pkl"].replace(".pkl", "_check.pkl")         # 자리 확인 이동 미리 계획 (tools/check_plans.py)
        self.check_plans = pickle.load(open(cp, "rb")) if cp.exists() else {}
        # 빈손 이동 미리 계획 모음 (2026-12-15): 주행 자세 <-> 관찰 자세. 자리 확인 계획(_check.pkl)과 선반의 숙이지 않은 관찰 자세용(_move.pkl,
        # tools/check_plans.py --save-as _move)을 한데 모아 plan_move 에서 앞 · 거꾸로 둘 다 찾아 씀 (home_1: 장비 앞에서 길 계산 22 ~ 24 s 씩 대기)
        mp = SEMI / cfg["pkl"].replace(".pkl", "_move.pkl")
        self.move_plans = list(self.check_plans.values()) + (list(pickle.load(open(mp, "rb")).values()) if mp.exists() else [])
        self.vc = VisionLoopController(ik, vdir or A.vision_dir)
        self.shot_q = {k: np.asarray(v, float) for k, v in (json.load(open(A.shot_poses)).get(name, {}) if A.shot_poses else {}).items()}
        self.exe = LoadExecutorController(name, D["picks"], self.slots)
        log(f"[통합] {name}: 집을 자리 {D['picks']}, 격자 {sorted(self.templates)}")

    def obs_q(self, tgt, dst):
        for key in ((tgt, dst), *[k for k in self.templates if k[0] == tgt]):
            if key in self.templates:
                return np.array(self.templates[key].items[0][1].base.q_start, float)
        return self.vc.observe_q(self.nominal[tgt])


# ================= 팔 실행기 (매 물리 프레임 한 번) =================
class ArmHook:
    supports_mecanum_work_permit = True       # 팀 navigation_base 가 메카넘에서 요구하는 표시 (v5 작업 사이클을 따름)
    supports_station_work_fixture = True
    supports_work_cycle_v5 = True

    def __init__(self, prim=None, amr=None, vdir=None):
        self.primary = prim is None                # 첫 로봇(팀 주 로봇). 따라가는 화면 · 영상은 첫 로봇만
        self.ROBOT = prim or ROBOT
        self.MANIP = f"{self.ROBOT}/Manipulator"
        self.GEM = f"{self.MANIP}/links/gripper_fixed/gemini2_mount/Gemini2/Orbbec_Gemini2/camera_rgb/camera_rgb/Stream_rgb"
        self.amr = amr or A.amr
        self.vdir = vdir or A.vision_dir
        self.tag = "" if self.primary and not PEERS else f"[{self.amr}] "
        self.ready = False
        self.mecanum = MECANUM
        self.pending_cycle_completion = None
        self.slot_cache = {}             # {(정차, 칸): 빈 칸 AI 판정} - 한 정차에 머무는 동안만
        self.queue = []
        self.survey = json.load(open(A.survey)) if A.survey else None
        self.job = None
        self.stations = {}
        self.foups = {}
        self.port_assets = {}
        self.rack_slots = {}
        self.fleet_arms = (self,)
        self.tool_controller = None
        self.rack = {}            # FOUP 이름 -> 차체 기준 변환 (랙에 실린 것은 차체를 따라감)
        self.attached = {}        # FOUP 이름 -> 손목 기준 변환

    def log(self, m):
        log(self.tag + m)

    # ---------- 처음 한 번 ----------
    def init(self, world, task, bridge):
        import rclpy  # noqa: F401
        from rclpy.node import Node
        from std_msgs.msg import String
        self.String = String
        self.world, self.robot = world, task.robot
        names = list(self.robot.dof_names)
        self.arm_idx = [names.index(n) for n in G.ARM_JOINTS]
        self.grip_idx = names.index(G.GRIP_JOINT)
        self.idx = np.array(self.arm_idx + [self.grip_idx])
        self.wheel_idx = [names.index(n) for n in NB.cfg["base"]["drive_joint_names"]]
        self.braked = False
        self.brake_pose = None
        self.dt = world.get_physics_dt()
        rp = rep.create.render_product(self.GEM, (W_IMG, H_IMG))
        self.a_rgb = rep.AnnotatorRegistry.get_annotator("rgb")
        self.a_dep = rep.AnnotatorRegistry.get_annotator("distance_to_image_plane")
        self.a_rgb.attach(rp)
        self.a_dep.attach(rp)
        # 손목 카메라는 팔 작업 중에만 그림. 주행 중에도 계속 그리면(로봇 2대면 카메라 2대) 시뮬 한 걸음이 느려짐. FAB_CAM_ALWAYS=1 이면 예전처럼 항상
        self.rp, self.cam_on = rp, True
        stage = world.stage
        xc = UsdGeom.XformCache()
        M = np.array(xc.ComputeRelativeTransform(stage.GetPrimAtPath(self.GEM), stage.GetPrimAtPath(f"{self.MANIP}/links/gripper_fixed"))[0]).T
        self.T_gf_cam = T_of(M[:3, 3], M[:3, :3] / np.linalg.norm(M[:3, :3], axis=0))
        self.gfv = XFormPrim([f"{self.MANIP}/links/gripper_fixed"])
        self.wrist = FX(f"{self.MANIP}/links/arm_wrist_3_link")
        self.base = FX(f"{self.ROBOT}/links/base_link")      # 움직이는 차체 (ROBOT Xform 자체는 (0,0) 그대로)
        self.inertia = FX(f"{self.MANIP}/links/arm_base_link_inertia", parent=self.base)
        EMPTY = empty_names()
        for st, cfg in STATIONS.items():
            self.stations[st] = Station(st, cfg, self.vdir)
            for n in self.stations[st].D["foups"]:
                if n not in EMPTY and n not in self.foups:
                    self.foups[n] = FX(f"/World/FOUPs/{n}")
            S = self.stations[st]
            S.exe.present = [n for n in S.exe.present if n not in EMPTY]
        slow_spin()
        if READ_CACHE:
            read_cache()
        hold_tol(self.log, type(self.runtime.work_fixture))
        self.node = Node(f"{self.amr}_arm_executor", namespace="/fabflow")
        self.pub = self.node.create_publisher(String, f"{self.amr}/arm/status", 10)
        self.node.create_subscription(String, f"{self.amr}/arm/cmd", self.on_cmd, 10)
        # 주행 팔 자세: 팀 처음 자세 [180, -100, 70, -100, -90, 0] 는 장비 앞 후진 도킹 때 그리퍼 끝이 LP0 Pod 위에 걸림
        # (장비 점검 EOX10 · DOX10 '끝 자세가 닿음', 2026-12-13) -> 어깨만 125° 로: 스토커 · 장비 4곳 모두 안 닿고 그리퍼 끝이 차체 폭 안
        self.q_drive = np.radians([125.0, -100.0, 70.1, -100.0, -90.0, 0.0])
        if self.mecanum:
            # 팀 처음 자세는 어깨 180°. 내 계획은 전부 125° 에서 시작 -> 시작할 때(차체 정지) 한 번 직접 맞춤 (시뮬레이션 초기 조건).
            # 주행 자세 합의(agreed_travel_posture)도 같은 125° 로 런처가 넣음 -> 런타임의 '팔 접힘' 판정 기준이 됨
            agreed = bridge.travel_posture
            if agreed is not None:
                self.q_drive = np.asarray(agreed[1], float)
            self.travel_pose_confirmed = agreed is not None
            if not A.fab_tool_ports:
                q = np.append(self.q_drive, G.Q_INSERT)
                self.robot.set_joint_positions(q, joint_indices=self.idx)
                self.robot.set_joint_velocities(np.zeros(len(self.idx)), joint_indices=self.idx)
                self.robot.apply_action(ArticulationAction(joint_positions=q, joint_indices=self.idx))
                if hasattr(self.runtime, "proxy"):
                    self.runtime.proxy.reset_history()
        else:
            self.apply(self.q_drive, G.Q_INSERT)  # 출발 전(차체 정지)에 한 번 맞춤
        self.last_S = None
        if A.fab_tool_ports:
            from std_msgs.msg import Bool
            self.Bool = Bool
            robot_id = f"amr_{int(self.amr.removeprefix('amr_')):02d}"
            topic = f"/{robot_id}/payload_supported"
            if self.node.get_publishers_info_by_topic(topic):
                raise ValueError(f"payload_supported already has an owner: {topic}")
            self.payload_pub = self.node.create_publisher(Bool, topic, 10)
            if self.primary:
                self.recovery_scene_pub = self.node.create_publisher(self.String, "/fabflow/isaac/scene_id", 10)
                for prim in stage.GetPrimAtPath("/World/FOUPs").GetChildren():
                    name = prim.GetName()
                    if name not in self.foups and UsdGeom.Xformable(prim):
                        self.foups[name] = FX(str(prim.GetPath()))
                self.port_assets.update((name, name) for station in self.stations.values()
                                        for name in station.exe.present)
                stocks = StockerScene(self, POD_BOTH if _skin == "b" else FOUP_USD, ROBOTS, STORAGE_SLOTS)
                self.tool_controller = ToolController(self, A.fab_tool_ports, log, stocks)
        self.ready = True
        global METER, AMR_CAM
        if self.primary and os.environ.get("FAB_GPU_PHYS", "0") == "1":
            # 팀 World 가 만들어질 때 장치(cpu)에 맞춰 MBP · CPU 로 되돌림 (m_gpu · n_gpu: 기록에 GPU 물리 False) -> World 가 생긴 뒤 여기서 다시 켬
            try:
                pc = world.get_physics_context()
                pc.set_broadphase_type("GPU")
                pc.enable_gpu_dynamics(True)
            except Exception as e:  # noqa: BLE001
                self.log(f"[통합] 물리 실험: GPU 물리 켜기 못 함 {e!r}")
        if self.primary:
            try:
                pc = world.get_physics_context()
                self.log(f"[통합] 물리 장치: GPU 물리 {pc.is_gpu_dynamics_enabled()}, broadphase {pc.get_broadphase_type()}, solver {pc.get_solver_type()}, 걸음 {1 / world.get_physics_dt():.0f} Hz")
            except Exception as e:  # noqa: BLE001
                self.log(f"[통합] 물리 장치 읽기 못 함: {e!r}")
        if self.primary and (os.environ.get("FAB_SOLVER_ITERS") or os.environ.get("FAB_SELF_COLLIDE")):
            # 프레임 원인 측정용 (2026-12-15): 물리 반복 횟수 · 자기 충돌. 팀 검증값이 아님 -> 측정에만 쓰고 정식 실행에는 주지 말 것
            for rb in [task.robot] + [io.robot for io in ALL_PEER_IO]:
                try:
                    msg = f"반복 {rb.get_solver_position_iteration_count()}/{rb.get_solver_velocity_iteration_count()}, 자기 충돌 {rb.get_enabled_self_collisions()}"
                    if os.environ.get("FAB_SOLVER_ITERS"):
                        rb.set_solver_position_iteration_count(int(os.environ["FAB_SOLVER_ITERS"]))
                    if os.environ.get("FAB_SELF_COLLIDE"):
                        rb.set_enabled_self_collisions(os.environ["FAB_SELF_COLLIDE"] == "1")
                    self.log(f"[통합] 물리 실험 {rb.prim_path}: {msg} -> 반복 {rb.get_solver_position_iteration_count()}, 자기 충돌 {rb.get_enabled_self_collisions()}")
                except Exception as e:  # noqa: BLE001
                    self.log(f"[통합] 물리 실험 설정 못 함: {e!r}")
        if self.primary and FRAME_LOG and METER is None:
            from common.frame_meter import FrameMeter
            METER = FrameMeter(Path(A.arm_log).parent / "frames.jsonl", getattr(NB, "PUBLISH_STRIDE", 4), world.get_physics_dt(), self.log)
            METER.tag(robots=len(ROBOTS), parked=len(PARKED), wrist_on=0, amr_cams=0)
        if self.primary and AMR_CAMS and AMR_CAM is None and not (PEERS and os.environ.get("FAB_AMR_CAM_TILED", "")):
            self.make_amr_cam(world)
        self.log(f"[통합] 주행 팔 자세 {np.round(np.degrees(self.q_drive), 1).tolist()}")
        self.log(f"[통합] 팔 실행기 준비: 명령 /fabflow/{self.amr}/arm/cmd, 비전 {A.method}")

    def make_amr_cam(self, world):
        """차체 카메라 만들기. 타일로 묶을 때는 모든 로봇의 손목 카메라가 만들어진 뒤에 부름 (FleetHook.prepare_frame):
        four_v4_safe 에서 타일을 먼저 만든 뒤 생긴 손목 카메라(둘째 · 셋째 로봇)만 비전이 실패했음 (첫 로봇은 손목이 먼저라 정상)"""
        global AMR_CAM
        if True:
            from common.amr_cameras import AmrCameras
            res = os.environ.get("FAB_AMR_CAM_RES", "")             # 예 320x180 (비면 에셋 해상도 640x360)
            names = {ROBOT: A.amr.replace("amr_", "amr_0", 1) if len(A.amr) == 5 else A.amr}
            names.update({x["prim"]: x["robot_id"] for x in PEERS})
            AMR_CAM = AmrCameras(A.team_root, [r for r in ROBOTS if r not in PARKED], AMR_CAMS, AMR_CAM_STREAMS, AMR_CAM_HZ,
                                 os.environ.get("FAB_AMR_CAM_READ", "1") == "1", log=self.log,
                                 render_hz=1.0 / (world.get_physics_dt() * getattr(NB, "PUBLISH_STRIDE", 4)),
                                 res=tuple(int(v) for v in res.split("x")) if res else None,
                                 node=self.node if os.environ.get("FAB_AMR_CAM_PUB", "0") == "1" else None, names=names,
                                 tiled=os.environ.get("FAB_AMR_CAM_TILED", ""))
            if METER:
                METER.tag(amr_cams=len(AMR_CAM.items) or len(AMR_CAM.tiles))

    def on_cmd(self, msg):
        try:
            self.queue.append(json.loads(msg.data))
        except ValueError:
            self.log(f"[통합] 명령 해석 실패 {msg.data[:80]}")

    def send(self, cid, **kw):
        self.pub.publish(self.String(data=json.dumps({"id": cid, **kw}, ensure_ascii=False)))

    def payload_is_supported(self):
        if self.attached:
            return False
        # 2차 통합 방식 (2026-12-16): 랙에 실은 Pod 은 매 프레임 차체 자세에 맞춰 놓는 고정 운반이라 미끄러지거나 떨어질 수 없음
        # -> '손에 들고 있지 않으면 받쳐져 있음'. 아래의 위치 재기(5 mm)는 내가 놓은 값을 다른 시점에 다시 읽는 것이라 주행 중 1.6 s 마다 거짓이 되고,
        # 에셋 런타임이 그때마다 주행 허가를 거둬 실은 뒤 도킹 풀기 1.2 m 에 시뮬 100 s 가 걸림 (ctl_four7 ~ 11, ctl_one1 진단: 화물 받침=False 만 깨짐).
        # 신호 이름 · 형식은 그대로. 위치 재기 방식으로 되돌리려면 FAB_PAYLOAD_CHECK=pose
        if os.environ.get("FAB_PAYLOAD_CHECK", "carry") != "pose":
            return True
        base = T_pose(*self.base.get_world_pose())
        for name, relative in self.rack.items():
            if not self.payload_pose_matches(name, base @ relative):
                return False
        return True

    def payload_pose_matches(self, name, expected):
        prim = self.world.stage.GetPrimAtPath(f"/World/FOUPs/{name}")
        if not prim.IsValid() or not prim.IsActive() or name not in self.foups:
            return False
        actual = T_pose(*self.foups[name].get_world_pose())
        if not np.isfinite(actual).all() or not np.isfinite(expected).all():
            return False
        rotation = expected[:3, :3].T @ actual[:3, :3]
        angle = np.arccos(np.clip((np.trace(rotation) - 1.) / 2., -1., 1.))
        return bool(np.linalg.norm(actual[:3, 3] - expected[:3, 3]) <= .005 and angle <= .02)

    def pod_is_stowed(self):
        return not self.attached and bool(np.max(np.abs(self.arm_q() - self.q_drive)) <= np.radians(.5))

    def asset_in_use(self, asset):
        return asset is not None and any(
            asset in arm.rack or asset in arm.attached or (arm.job and arm.job.get("tgt") == asset)
            for arm in self.fleet_arms
        )

    def arm_idle(self):
        return self.job is None and not self.queue and self.pending_cycle_completion is None

    # ---------- 공통 ----------
    def arm_q(self):
        return np.asarray(self.robot.get_joint_positions(), float)[self.arm_idx]

    def require_work_guard(self):
        """메카넘: 팔 · Pod 를 건드리는 일은 팀 런타임이 허가한 프레임(execute_arm_step) 안에서만"""
        if self.mecanum and not (self.runtime.arm_step_active and self.runtime.work_cycle_active and self.runtime.io.arm):
            raise RuntimeError("팔/Pod 갱신이 작업 허가 밖에서 불림")

    def apply(self, arm_q, grip_q):
        self.require_work_guard()
        q = np.append(arm_q, grip_q)
        self.robot.set_joint_positions(q, joint_indices=self.idx)
        self.robot.set_joint_velocities(np.zeros(len(self.idx)), joint_indices=self.idx)
        self.robot.apply_action(ArticulationAction(joint_positions=q, joint_indices=self.idx))
        if self.attached:
            W = T_pose(*self.wrist.get_world_pose())
            for n, T in self.attached.items():
                M = W @ T
                self.foups[n].set_world_pose(M[:3, 3], G.R_to_quat(M[:3, :3]))

    def carry_rack(self):
        """랙에 실은 Pod = 차체 고정(운반 잠금). 직전 차체 자세에 놓으면 이번 물리 프레임 동안 차체가 앞으로 가서
        Pod(kinematic)가 랙을 뒤에서 밀어 차체가 0.2 m/s 로 계속 미끄러짐(run4 · run5 EOX10 도킹 실패)
        -> 이번 프레임 끝 차체 자세를 속도로 미리 계산해 놓고, 랙 받침 위 3 mm 띄움(judge)"""
        if self.rack:
            if CARRY_LAZY and self.mecanum and not self.tool_controller and not RENDER_STEP[0]:
                return                                # 그리는 걸음에만 맞춤 (FAB_CARRY_LAZY=1): 실은 Pod 는 차체 · 랙과 충돌이 꺼져 있어 사이 걸음에 뒤처져도 물리에 영향 없음
            B = T_pose(*self.base.get_world_pose())
            dt = 0.0 if self.mecanum else self.dt     # 메카넘: 물리 뒤(post_physics)에 불려서 미리 계산할 필요 없음
            v = np.asarray(self.robot.get_linear_velocity(), float)          # 관절 루트 = base_link
            w = float(np.asarray(self.robot.get_angular_velocity(), float)[2])
            Bp = np.eye(4)
            Bp[:3, :3] = G.rotz(w * dt) @ B[:3, :3]
            Bp[:3, 3] = B[:3, 3] + v * dt
            B = Bp
            for n, T in self.rack.items():
                M = B @ T
                self.foups[n].set_world_pose(M[:3, 3], G.R_to_quat(M[:3, :3]))

    def brake(self, on):
        """주차 브레이크: 팔이 일하는 동안 바퀴를 묶음. 바퀴 감쇠 바꾸기(set_gains)는 물리에 안 들어가 바퀴가 0.17 rad/s 까지 굴러
        (2026-12-13 run2) -> 브레이크 동안 매 프레임 바퀴 각속도 · 차체 수평 속도 · 회전 속도를 0 으로 (hold_base)"""
        if self.mecanum:
            return                                   # 바퀴 묶기 · 차체 고정은 팀 런타임(작업 고정)이 함
        if bool(on) != self.braked:
            self.braked = bool(on)
            self.brake_pose = self.robot.get_world_pose() if on else None
            self.log(f"[통합] 브레이크 {'걸음' if on else '풂'}")

    def hold_base(self):
        if self.mecanum or not self.braked:
            return
        # 속도만 0 으로는 부족: 팔 관절을 직접 넣을 때 반동이 '위치'로 들어가 차체 yaw 가 0.2°/s 씩 돌아 2.3° 에서 정차 유지 실패
        # (2026-12-13 run3) -> 브레이크 건 순간의 차체 자세로 매 프레임 되돌림 (실제: 215 kg 차체 + 바퀴 브레이크라 돌지 않음)
        wi = np.array(self.wheel_idx)
        self.robot.set_joint_velocities(np.zeros(len(wi)), joint_indices=wi)
        self.robot.set_world_pose(*self.brake_pose)
        self.robot.set_linear_velocity(np.zeros(3))
        self.robot.set_angular_velocity(np.zeros(3))

    def kinematic(self, n, on):
        self.require_work_guard()
        UsdPhysics.RigidBodyAPI(self.world.stage.GetPrimAtPath(f"/World/FOUPs/{n}")).CreateKinematicEnabledAttr().Set(bool(on))

    def pod_collide(self, n, on):
        """관제가 만든 Pod(FabStock_*)이 랙에 실려 있는 동안 충돌을 끔 (2026-12-16). 내 통합의 Pod 은 시작할 때 차체 · 랙과의 충돌 제외가 걸려 있지만
        관제가 실행 중에 만드는 Pod 은 팔 링크만 제외돼 있음 -> 차체에 붙여 옮기는 Pod 이 랙을 밀어 차체 · 팔 속도 값이 흔들리고,
        에셋 런타임이 주행 허가를 1 s 마다 끊음 (ctl_four7: 도킹 풀기 평균 0.012 m/s, 이후 주행 불가). 실행 중에 충돌 제외 목록을 바꾸면 Isaac 이
        5 s 넘게 멈춰서(ctl_four8) 그 Pod 의 충돌 모양만 껐다 켬. 내리려고 놓는 순간 다시 켬"""
        if not self.tool_controller:
            return
        try:
            from pxr import Usd
            prim = self.world.stage.GetPrimAtPath(f"/World/FOUPs/{n}")
            for part in Usd.PrimRange(prim):
                if part.HasAPI(UsdPhysics.CollisionAPI):
                    UsdPhysics.CollisionAPI(part).CreateCollisionEnabledAttr().Set(bool(on))
        except Exception as e:
            self.log(f"[통합] Pod 충돌 켜고 끄기 실패 {n}: {e!r}")

    def delta(self, S):
        """세계 -> 명목 좌표 (이번 정차에서 한 번)"""
        return S.T_base0 @ np.linalg.inv(T_pose(*self.inertia.get_world_pose()))

    def restore_rack_pose(self, station, rack):
        plan = self.stations[station]
        position, yaw = plan.slots[f"RACK_{rack}"]
        pose = np.linalg.inv(self.delta(plan)) @ T_pose(position, quat_yaw(yaw))
        pose[:3, 3] += 0.003 * pose[:3, 2]
        return pose

    def restore_rack_ready(self):
        return (self.arm_idle() and self.pod_is_stowed()
                and np.linalg.norm(self.robot.get_linear_velocity()) < 0.02
                and np.linalg.norm(self.robot.get_angular_velocity()) < 0.05)

    def place_restored_rack_pod(self, asset, rack, pose):
        if not self.restore_rack_ready() or f"RACK_{rack}" in self.rack_slots:
            raise ValueError(f"{self.amr}/{rack}: 복원 가능한 빈 랙이 아닙니다.")
        # Only the new Pod is initialized here. The arm and base stay in their parked poses.
        prim = self.world.stage.GetPrimAtPath(f"/World/FOUPs/{asset}")
        UsdPhysics.RigidBodyAPI(prim).CreateKinematicEnabledAttr().Set(True)
        self.pod_collide(asset, False)
        self.foups[asset].set_world_pose(pose[:3, 3], G.R_to_quat(pose[:3, :3]))
        self.rack[asset] = np.linalg.inv(T_pose(*self.base.get_world_pose())) @ pose
        self.rack_slots[f"RACK_{rack}"] = asset

    def others(self, S, Dl, skip=None):
        """계획이 피할 다른 Pod (명목 좌표): 아직 자리에 있는 것 + 랙에 실린 것"""
        out = {}
        nearby_ports = S.D["foups"]
        hidden = self.tool_controller.hidden if self.tool_controller else ()
        if self.tool_controller:
            # Include rack neighbours with dynamic IDs, including any storage-only stock.
            centre = S.D["robot_pose"][:2]
            nearby_ports = [n for n, obj in self.foups.items()
                            if np.linalg.norm(np.asarray(obj.get_world_pose()[0])[:2] - centre) <= 2.0]
        near = [n for n in nearby_ports if n in self.foups and n not in self.attached]
        for n in dict.fromkeys(list(S.exe.present) + near + list(self.rack)):
            if n == skip or n not in self.foups or n in hidden:
                continue
            M = Dl @ T_pose(*self.foups[n].get_world_pose())
            out[n] = (M[:3, 3].copy(), yaw_of(M))
        return out

    def thread(self, fn):
        box = {}

        def run():
            t0 = time.perf_counter()
            try:
                box["ok"] = fn()
            except PlanError as e:
                box["err"] = str(e)[:200]
            except Exception as e:  # noqa: BLE001
                box["err"] = f"{type(e).__name__}: {str(e)[:150]}"
            box["ms"] = 1000 * (time.perf_counter() - t0)
        th = threading.Thread(target=run, daemon=True)
        self._ths = [t for t in getattr(self, "_ths", []) if t.is_alive()] + [th]
        th.start()
        box["th"] = th
        return box

    # ---------- 매 프레임 (메카넘: 팀 v5 순서 = I/O -> 허가된 팔 작업 -> 물리 -> 고정 복원 -> post_physics) ----------
    def prepare_frame(self, world, task, controller, bridge):
        """허가가 없어도 항상 도는 부분: 명령 받기 · 살아 있음 알림. 팔은 안 건드림"""
        if bridge is None or not world.is_playing():
            return
        self.adapter = controller.runtime_adapter
        self.runtime = self.adapter.runtime
        _relax_arm_still(self.runtime)
        _diag_travel(self.runtime)
        self.bridge = bridge
        _clock_aligned_status(bridge)
        if not self.ready:
            self.init(world, task, bridge)
        import rclpy
        rclpy.spin_once(self.node, timeout_sec=0.0)
        if self.tool_controller:
            if bridge.travel_posture is not None:
                self.q_drive = np.asarray(bridge.travel_posture[1], float)
                self.travel_pose_confirmed = True
            supported = self.Bool(data=self.payload_is_supported())
            bridge.payload(supported)
            self.payload_pub.publish(supported)
        self.camera_gate()
        if WRIST_LIVE and self.cam_on and self.job:
            self.wrist_live(float(world.current_time))
        if self.primary and METER:
            METER.tick()
            if AMR_CAM and METER.n % METER.stride == 0:
                AMR_CAM.frame()
        if VIDEO_EVERY and self.primary:
            self.video_frame()
        if FOLLOW and self.primary:
            self.follow_frame()
        if VIEW_FIXED and self.primary and not getattr(self, "_view_set", False):      # 화면 시점을 높은 곳에 고정 (한 번만 놓음. 그 뒤 마우스로 바꿔도 됨)
            self._view_set = True
            from isaacsim.core.utils.viewports import set_camera_view
            e, t = ([float(v) for v in q.split(",")] for q in VIEW_FIXED.split(";"))
            set_camera_view(eye=np.array(e), target=np.array(t))
        active = self.job or self.pending_cycle_completion
        if active and time.time() - getattr(self, "beat", 0) > 5.0:
            self.beat = time.time()
            self.send(active["cid"], alive=active.get("stage", "팔 접힘 확인 대기"))
            if self.tool_controller and active is self.pending_cycle_completion:
                self.log(f"[통합] {active['cid']} {active['stage']}")
        elif self.queue and time.time() - getattr(self, "beat", 0) > 5.0:
            self.beat = time.time()
            self.send(self.queue[0].get("id", ""), alive="작업 허가 대기")
            st = (bridge.drive_status or {}).get("decision", {})
            self.log(f"[통합] 작업 허가 대기: {st.get('state')} / {st.get('reason')} / 고정 {self.runtime.work_fixture.state}")

    @staticmethod
    def find_move(S, q0, q1, tol=np.radians(0.5)):
        """미리 만든 빈손 이동 중 q0 -> q1 에 맞는 것: (구간 목록, '앞'|'거꾸로') 또는 None. 양 끝이 모두 0.5도 안에서 같아야 함"""
        for pl in getattr(S, "move_plans", []):
            a, b = np.asarray(pl["q_start"], float), np.asarray(pl["q_goal"], float)
            if np.abs(q0 - a).max() < tol and np.abs(q1 - b).max() < tol:
                return list(pl["segments"]), "앞"
            if np.abs(q0 - b).max() < tol and np.abs(q1 - a).max() < tol:
                return [Segment(sg.label, np.asarray(sg.qs)[::-1].copy(), np.asarray(sg.grips)[::-1].copy(), sg.T) for sg in reversed(pl["segments"])], "거꾸로"
        return None

    def wrist_live(self, t):
        """손목 카메라가 지금 보는 장면을 줄여서 토픽으로 보냄 (FAB_WRIST_LIVE=1). 실패해도 팔 작업에는 영향 없음"""
        import time as _time
        now = _time.monotonic()
        if now - getattr(self, "_wl_t", -1e9) < 1.0 / max(WRIST_LIVE_HZ, 0.1):
            return
        self._wl_t = now
        try:
            import base64
            import cv2
            rgb = np.asarray(self.a_rgb.get_data())
            if not rgb.size:
                return
            if not hasattr(self, "_wl_pub"):
                self._wl_pub = self.node.create_publisher(self.String, f"{self.amr}/wrist/live", 2)
                self.log(f"[통합] 손목 카메라 실시간 보기 /fabflow/{self.amr}/wrist/live 실제 시간 최대 {WRIST_LIVE_HZ:g} Hz")
            h, w = rgb.shape[:2]
            im = cv2.cvtColor(rgb[:, :, :3], cv2.COLOR_RGB2BGR)
            if w > WRIST_LIVE_W:
                im = cv2.resize(im, (WRIST_LIVE_W, int(h * WRIST_LIVE_W / w)), interpolation=cv2.INTER_AREA)
            ok, buf = cv2.imencode(".jpg", im, [cv2.IMWRITE_JPEG_QUALITY, 70])
            if ok:
                j = self.job
                self._wl_pub.publish(self.String(data=json.dumps({
                    "amr": self.amr, "op": j.get("op", ""), "stage": j.get("stage", ""), "cid": str(j.get("cid", "")), "pod": j.get("pod", ""),
                    "t": round(t, 2), "w": im.shape[1], "h": im.shape[0], "jpg": base64.b64encode(buf.tobytes()).decode()})))
        except Exception as e:  # noqa: BLE001
            if not getattr(self, "_wl_warned", False):
                self._wl_warned = True
                self.log(f"[통합] 손목 카메라 실시간 보기 실패 ({type(e).__name__}: {e})")

    def camera_gate(self):
        """손목 카메라 그리기 켜고 끄기: 팔 명령이 와 있거나 작업 중일 때만 켬 (찍기 전 대기 프레임 12 x WAITK 보다 훨씬 앞서 켜짐).
        따라가는 화면(FAB_FOLLOW)은 실시간 손목 사진을 쓰므로 첫 로봇은 항상 켬"""
        want = CAM_ALWAYS or bool(self.job) or bool(self.queue) or (FOLLOW and self.primary)
        if SHOT_ONLY and not CAM_ALWAYS and not (FOLLOW and self.primary):
            want = bool(self.job) and (WRIST_LIVE or self.job.get("stage") in SHOT_STAGES)
        if want == self.cam_on:
            return
        try:
            self.rp.hydra_texture.set_updates_enabled(want)
            self.cam_on = want
            (WRIST_ON.add if want else WRIST_ON.discard)(self.ROBOT)
            if METER:
                METER.tag(wrist_on=len(WRIST_ON))
            self.log(f"[통합] 손목 카메라 {'켬' if want else '끔 (주행 중)'}")
        except Exception as e:  # noqa: BLE001  — 이 버전에서 안 되면 항상 켠 채로
            self.cam_on = want
            self.log(f"[통합] 손목 카메라 켜고 끄기 안 됨 ({type(e).__name__}: {e}) - 항상 켠 채로")

    def safe_step(self):
        try:
            self.step()
        except Exception as e:  # noqa: BLE001  — 팀 런타임까지 예외가 올라가면 런타임이 고장 상태로 굳음
            import traceback
            self.log(f"[통합] 실행기 오류 {type(e).__name__}: {e}\n{traceback.format_exc()[-600:]}")
            self.finish(ok=False, reason=f"실행기 오류 {type(e).__name__}: {str(e)[:120]}")

    def safe_start(self, cmd):
        try:
            self.start(cmd)
        except Exception as e:  # noqa: BLE001
            import traceback
            self.log(f"[통합] 명령 시작 오류 {type(e).__name__}: {e}\n{traceback.format_exc()[-600:]}")
            self.job = None
            self.reply(cmd.get("id", ""), ok=False, reason=f"명령 시작 오류 {type(e).__name__}: {str(e)[:120]}")

    def step_frame(self, world, task, controller, bridge, now):
        """팔 작업: 팀 런타임이 이 프레임에 팔 허가를 냈을 때만, execute_arm_step 안에서"""
        if not self.ready or not self.travel_pose_confirmed or not bridge.arm_work_permitted(now):
            return
        unit = self.runtime
        if self.job is None and self.queue and self.pending_cycle_completion is None:
            if not unit.work_cycle_active:
                self.adapter.begin_work_cycle(now, bridge)
                self.log("[통합] 작업 사이클 시작 (차체 고정)")
            cmd = self.queue.pop(0)
            self.adapter.execute_arm_step("command:" + str(cmd.get("op", "unknown")), lambda: self.safe_start(cmd), now, bridge)
        if self.job is not None:
            if PLAN_YIELD_S > 0 and any(t.is_alive() for t in getattr(self, "_ths", [])):
                time.sleep(PLAN_YIELD_S)
            phase = str(self.job.get("op", "work")) + ":" + str(self.job.get("stage", "unknown"))
            self.adapter.execute_arm_step(phase, self.safe_step, now, bridge)
        if self.pending_cycle_completion is not None and not self.queue and self.job is None:
            o = unit.read_observation()               # 접기 궤적이 끝났다고 끝이 아니라, 실제로 팔이 멈추고 접혔는지 봄
            supported = not self.attached and (
                not self.tool_controller or bridge.current_payload_feedback() is True
            )
            if self.tool_controller:
                self.pending_cycle_completion["stage"] = (
                    f"팔 접힘 확인 대기 (자세={o.arm_stowed}, 정지={not o.arm_active}, Pod 지지={supported})"
                )
            if o.arm_stowed and not o.arm_active and supported:
                unit.payload_supported = True          # 손에 든 Pod 없음 (내가 아는 사실)
                self.adapter.complete_work_cycle(now, bridge)
                pend, self.pending_cycle_completion = self.pending_cycle_completion, None
                if self.tool_controller:
                    pend["result"]["travel_posture"] = True
                self.log("[통합] 작업 사이클 끝 (고정 해제 가능)")
                self.reply(pend["cid"], **pend["result"])

    def post_physics(self, world, task, controller, bridge):
        """물리와 고정 복원 뒤, 센서 · TF 전에: 랙 · 손에 든 Pod 를 차체에 맞춤. 팔은 안 건드림"""
        if not self.ready:
            return
        self.carry_rack()
        if self.attached:
            W = T_pose(*self.wrist.get_world_pose())
            for n, T in self.attached.items():
                M = W @ T
                self.foups[n].set_world_pose(M[:3, 3], G.R_to_quat(M[:3, :3]))

    def follow_frame(self):
        """화면용 따라가기 카메라 (FAB_FOLLOW=1, tools/run_integrated_trial.py --follow). 끊기지 않게:
        로봇 위치 · 방향을 매 물리 프레임 저역 통과(위치 1.2 s, 방향 2.5 s)해서 그 값으로 카메라를 놓음 -> 현가 떨림 · 도킹 미세 조정이 화면에 안 옮겨 옴.
        카메라는 로봇 앞 · 왼쪽 위(로봇 기준)에서 봄: 후진 도킹이라 설비가 항상 로봇 뒤에 있으므로 설비에 가리지 않고 팔 작업이 보임"""
        p, q = self.robot.get_world_pose()
        p = np.asarray(p, float)
        yaw = float(np.arctan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2)))
        if not hasattr(self, "_fc"):
            self._fc, self._fy, self._fn = p[:2].copy(), yaw, 0
        dt = float(getattr(self, "dt", 1 / 240))
        self._fc += (1 - np.exp(-dt / FOLLOW_TAU[0])) * (p[:2] - self._fc)
        self._fy += (1 - np.exp(-dt / FOLLOW_TAU[1])) * ((yaw - self._fy + np.pi) % (2 * np.pi) - np.pi)
        self._fn += 1
        if self._fn % LIVE_EVERY == 0:                         # 손목 카메라가 지금 보는 장면 -> run/live.jpg (tools/cv_watch.py 가 실시간으로 보여 줌)
            try:
                rgb = np.asarray(self.a_rgb.get_data())
                if rgb.size:
                    import cv2
                    f = Path(A.arm_log).parent / "live.jpg"
                    cv2.imwrite(str(f.with_name("live_tmp.jpg")), cv2.cvtColor(rgb[:, :, :3], cv2.COLOR_RGB2BGR), [cv2.IMWRITE_JPEG_QUALITY, 80])
                    f.with_name("live_tmp.jpg").replace(f)
            except Exception:  # noqa: BLE001
                pass
        if self._fn % FOLLOW_EVERY:
            return
        from isaacsim.core.utils.viewports import set_camera_view
        c, s_ = np.cos(self._fy), np.sin(self._fy)
        ex, ey, ez = FOLLOW_EYE
        eye = [self._fc[0] + c * ex - s_ * ey, self._fc[1] + s_ * ex + c * ey, ez]
        tgt = [self._fc[0] - 0.45 * c, self._fc[1] - 0.45 * s_, 0.7]          # 팔 받침 근처를 봄
        set_camera_view(eye=eye, target=tgt)

    def video_frame(self):
        """영상용: 로봇을 넓게 따라가는 카메라로 VIDEO_EVERY 프레임마다 한 장 (FAB_VIDEO=24 -> 시뮬 5장/초). tools/make_video.sh 로 mp4"""
        self._vf = getattr(self, "_vf", -1) + 1
        if self._vf % VIDEO_EVERY:
            return
        from isaacsim.core.utils.viewports import set_camera_view
        from omni.kit.viewport.utility import capture_viewport_to_file, get_active_viewport
        p = np.asarray(self.robot.get_world_pose()[0], float)
        c = getattr(self, "_vc", p)
        self._vc = c = c + 0.15 * (p - c)                       # 카메라가 로봇을 천천히 따라감 (흔들림 줄임)
        fixed = os.environ.get("FAB_VIDEO_FIXED", "")           # "ex,ey,ez;tx,ty,tz": 공중에서 전체를 보는 고정 시점 (2026-12-16)
        if fixed:
            if not getattr(self, "_vfix", False):
                e, t = ([float(v) for v in q.split(",")] for q in fixed.split(";"))
                set_camera_view(eye=np.array(e), target=np.array(t))
                self._vfix = True
        elif not FOLLOW:                                        # 따라가는 카메라가 켜져 있으면 그 시점 그대로 찍음
            set_camera_view(eye=c + np.array(VIDEO_EYE), target=c + np.array([0.0, 0.0, 0.6]))
        d = NB.a.run_dir / "video"
        d.mkdir(exist_ok=True)
        if os.environ.get("FAB_VIDEO_ROBOT", "0") == "1":       # 둘째 영상: 첫 로봇을 따라가는 시점 (공중 시점과 같은 실행에서 같이, 2026-12-16)
            try:
                import cv2
                if not hasattr(self, "_rcam"):
                    import omni.replicator.core as rep
                    import omni.usd
                    from pxr import UsdGeom
                    UsdGeom.Camera.Define(omni.usd.get_context().get_stage(), "/World/VideoRobotCam")
                    rp = rep.create.render_product("/World/VideoRobotCam", (960, 540))
                    self._rcam = rep.AnnotatorRegistry.get_annotator("rgb")
                    self._rcam.attach(rp)
                    (d.parent / "video_robot").mkdir(exist_ok=True)
                set_camera_view(eye=c + np.array(VIDEO_EYE), target=c + np.array([0.0, 0.0, 0.6]), camera_prim_path="/World/VideoRobotCam")
                im = np.asarray(self._rcam.get_data())
                if im.size:
                    cv2.imwrite(str(d.parent / "video_robot" / f"f_{self._vf // VIDEO_EVERY:06d}.jpg"), cv2.cvtColor(im[:, :, :3], cv2.COLOR_RGB2BGR),
                                [cv2.IMWRITE_JPEG_QUALITY, 88])
            except Exception as e:  # noqa: BLE001
                if not getattr(self, "_rcam_err", False):
                    self._rcam_err = True
                    self.log(f"[통합] 로봇 시점 영상 실패 {e!r}")
        with open(d / "times.txt", "a") as f:                   # 실제 시각: 실제 속도로 재생되는 영상을 만들 때 씀
            f.write(f"{self._vf // VIDEO_EVERY:06d} {time.time():.3f}\n")
        capture_viewport_to_file(get_active_viewport(), str(d / f"f_{self._vf // VIDEO_EVERY:06d}.png"))

    def __call__(self, world, task, controller, bridge):
        if self.mecanum:
            raise RuntimeError("메카넘은 prepare_frame / step_frame / post_physics 로 불려야 함")
        if not self.ready:
            if bridge is None or not world.is_playing():
                return None
            self.init(world, task, bridge)
        import rclpy
        rclpy.spin_once(self.node, timeout_sec=0.0)
        if not world.is_playing():
            return None
        if VIDEO_EVERY and self.primary:
            self.video_frame()
        if FOLLOW and self.primary:
            self.follow_frame()
        if VIEW_FIXED and self.primary and not getattr(self, "_view_set", False):      # 화면 시점을 높은 곳에 고정 (한 번만 놓음. 그 뒤 마우스로 바꿔도 됨)
            self._view_set = True
            from isaacsim.core.utils.viewports import set_camera_view
            e, t = ([float(v) for v in q.split(",")] for q in VIEW_FIXED.split(";"))
            set_camera_view(eye=np.array(e), target=np.array(t))
        self.hold_base()
        self.carry_rack()
        if self.job is None and self.queue:
            self.brake(True)
            self.start(self.queue.pop(0))
        elif self.job is None and self.braked and time.time() - getattr(self, "idle_since", time.time()) > 30:
            self.brake(False)                        # 명령이 30 s 없으면 (접기 명령을 못 받은 경우) 풂
        if self.job is not None and time.time() - getattr(self, "beat", 0) > 5.0:   # 작업 중 살아 있음 (load_server 무응답 판정용)
            self.beat = time.time()
            self.send(self.job["cid"], alive=self.job.get("stage", ""))
        if self.job is not None:
            # 계획 스레드가 도는 동안은 시뮬 걸음마다 잠깐 쉼: 파이썬은 한 번에 한 스레드만 돌아서(GIL) 시뮬 반복문이 계획을 굶김
            # (오프라인 7 s 인 팔 접기 계획이 Isaac 안에서 85 s, 2026-12-14). 이때 차체는 서 있고 팔도 대기 중이라 시뮬이 느려져도 손해 없음
            if PLAN_YIELD_S > 0 and any(t.is_alive() for t in getattr(self, "_ths", [])):
                time.sleep(PLAN_YIELD_S)
            try:
                self.step()
            except Exception as e:  # noqa: BLE001  — 실행기는 계속 살아 있어야 함
                self.log(f"[통합] 실행기 오류 {type(e).__name__}: {e}")
                self.finish(ok=False, reason=f"실행기 오류 {type(e).__name__}: {str(e)[:120]}")
        self.hold_base()                              # 팔 관절을 넣은 뒤에도 한 번 더 (이번 물리 프레임에 들어가게)
        return None

    # ---------- 명령 시작 ----------
    def start(self, cmd):
        cid = cmd.get("id", "")
        self.log(f"[통합] 명령 {cmd}")
        op = cmd.get("op")
        if op == "load_one" and self.survey and cmd.get("station") == self.survey["station"]:
            sv, self.survey = self.survey, None                 # 한 번만: 조사 먼저, 적재 명령은 다시 큐 앞에
            self.queue.insert(0, cmd)
            self.job = dict(cid=f"survey_{sv['station']}", op="survey", S=self.stations[sv["station"]], tgt=sv["tgt"], poses=sv["poses"],
                            i=0, q_goal=np.asarray(sv["poses"][0]["q"], float), stage="plan_move", info={}, saved=0)
            self.log(f"[통합] 관찰 자세 조사 {sv['tgt']}: {len(sv['poses'])}개")
            return
        if op == "stow":
            self.slot_cache = {}                                  # 정차를 떠남 -> 자리 판정 기억 지움
            self.job = dict(cid=cid, op="stow", stage="plan_move", q_goal=self.q_drive.copy(), S=None, info={})
            return
        S = self.stations.get(cmd.get("station")) or (next(iter(self.stations.values())) if not cmd.get("station") else None)
        if S is None:
            return self.reply(cid, ok=False, reason=f"모르는 정차 위치 {cmd.get('station')}")
        if self.tool_controller:
            at_station = any(station["station_id"] == self.bridge.station_id
                             and station.get("arm", {}).get("station") == S.name
                             for station in NB.trial_profile["stations"])
            if not at_station:
                return self.reply(cid, ok=False, reason="현재 도킹 위치와 팔 정차 명령이 다릅니다.")
            S.exe.rack = self.rack_slots.copy()
        if op == "unload_one":
            return self.start_unload(cid, S, cmd)
        why = S.exe.check(dict(cmd, station=S.name))
        source = cmd.get("pod", "") if self.tool_controller else S.exe.choose_pick(cmd.get("pod", ""))
        tgt = self.port_assets.get(source) if self.tool_controller else source
        if self.tool_controller and (
                source not in S.D["picks"] or tgt not in self.foups
                or not self.tool_controller.at_pose(tgt, S.nominal[source][0])
                or not self.tool_controller.is_visible(tgt)):
            tgt = None
        dst = S.exe.choose_slot(cmd.get("slot", ""))
        if why or tgt is None or dst is None:
            return self.reply(cid, ok=False, reason=why or ("집을 Pod 없음" if tgt is None else "랙 빈 칸 없음"))
        Dl = self.delta(S)
        Ti = T_pose(*self.inertia.get_world_pose())          # 정차 오차 = 팔 받침 위치 · 방향 차이 (Δ 의 이동 성분은 세계 원점 기준이라 그대로 쓰면 커 보임)
        info = dict(pick=tgt, slot=S.exe.short(dst), base_err_mm=round(1000 * float(np.linalg.norm(Ti[:2, 3] - S.T_base0[:2, 3])), 1),
                    base_err_deg=round(float(np.degrees((yaw_of(Ti) - yaw_of(S.T_base0) + np.pi) % (2 * np.pi) - np.pi)), 2))
        for n in (S.exe.present if not self.tool_controller else ()):
            M = Dl @ T_pose(*self.foups[n].get_world_pose())
            P0, y0 = S.nominal[n]
            self.log(f"[통합] Pod {n} 명목 대비 {1000 * np.linalg.norm(M[:3, 3] - np.asarray(P0)):.1f} mm, "
                f"yaw {np.degrees((yaw_of(M) - y0 + np.pi) % (2 * np.pi) - np.pi):+.1f}°, 높이 {1000 * (M[2, 3] - P0[2]):+.1f} mm")
        q_obs = S.obs_q(source, dst)
        q_shot = S.shot_q.get(source, q_obs)
        if source in S.shot_q:
            info["shot_pose"] = "따로"
        self.last_S = S
        self.job = dict(cid=cid, op="load", S=S, tgt=tgt, source_port=source, dst=dst, pod=cmd.get("pod", ""), Dl=Dl, q_obs=q_obs, q_shot=q_shot, q_goal=q_shot,
                        stage="plan_move", shot=0, info=info, t0=time.time(), picked=False, placed=None)
        self.send(cid, phase="관찰", **info)
        self.log(f"[통합] {tgt} -> {dst}, 정차 오차 {info['base_err_mm']} mm {info['base_err_deg']}°")
        bp, bq = self.base.get_world_pose()
        ip, iq = self.inertia.get_world_pose()
        Ri = G.quat_to_R(iq)
        self.log(f"[통합] 차체 {np.round(bp, 4).tolist()} yaw {np.degrees(yaw_of(T_pose(bp, bq))):.2f}°, 팔 받침 {np.round(ip, 4).tolist()} "
            f"(명목 {np.round(S.D['base'][0], 4).tolist()}), 팔 받침 기울기 roll {np.degrees(np.arctan2(Ri[2, 1], Ri[2, 2])):.2f}° "
            f"pitch {np.degrees(-np.arcsin(np.clip(Ri[2, 0], -1, 1))):.2f}°, 차체 기준 팔 받침 {np.round((np.linalg.inv(T_pose(bp, bq)) @ np.append(ip, 1))[:3], 4).tolist()}")

    # ---------- 하역: 랙에 실린 Pod -> 정차 위치의 빈 포트 ----------
    def empty_ports(self, S, Dl):
        """명목 자리에 Pod 가 없는 포트 (S.D['picks'] = 그 정차의 포트 · 칸 이름)"""
        hidden = self.tool_controller.hidden if self.tool_controller else ()
        occ = [Dl @ T_pose(*obj.get_world_pose()) for n, obj in self.foups.items()
               if n not in self.attached and n not in hidden]
        out = []
        for port in S.D["picks"]:
            P0 = np.asarray(S.nominal[port][0])
            if all(np.linalg.norm(M[:3, 3] - P0) > 0.10 for M in occ):
                out.append(port)
        return out

    def start_unload(self, cid, S, cmd):
        """포트 자리는 바닥에 고정(장비 · 스토커) -> 명목 자리 그대로. 빈 칸 AI(slot_v1)로 확인하는 것은 다음 단계
        Pod 는 랙에서 차체를 따라온 것(self.rack)이라 위치를 앎 -> 비전 없이 집음"""
        if not self.rack:
            return self.reply(cid, ok=False, reason="랙에 실린 Pod 없음")
        Dl = self.delta(S)
        pod = cmd.get("pod") or ""
        rack_req = (cmd.get("rack") or "").replace("RACK_", "")
        if self.tool_controller:
            pod = self.rack_slots.get(f"RACK_{rack_req}")
            if pod not in self.rack:
                return self.reply(cid, ok=False, reason=f"지정한 랙 칸 {rack_req}에 Pod가 없습니다.")
        if rack_req and pod not in self.rack:                      # 관제가 랙 칸을 정함 (UnloadPods.rack_slots): 그 칸에 실린 Pod
            if f"RACK_{rack_req}" not in S.slots:
                return self.reply(cid, ok=False, reason=f"모르는 랙 칸 {rack_req}")
            P_r = np.asarray(S.slots[f"RACK_{rack_req}"][0])
            far = {n: float(np.linalg.norm((Dl @ T_pose(*self.foups[n].get_world_pose()))[:3, 3] - P_r)) for n in self.rack}
            pod = min(far, key=far.get)
            if far[pod] > 0.05:
                return self.reply(cid, ok=False, reason=f"랙 칸 {rack_req} 에 Pod 없음")
        if pod not in self.rack:                                   # 지정 없으면 위 칸(S4 -> S1) 먼저
            # 같은 층이면 S4 -> S3, S2 -> S1 순으로 고정 (선반 반납: S4 -> 위 칸, S3 -> 아래 칸은 되고 반대는 안 됨. 장비: S2 -> LP0, S1 -> LP1 계획이 있음, 2026-12-14)
            def key(n):
                Tn_ = Dl @ T_pose(*self.foups[n].get_world_pose())
                rk_ = min((r for r in S.slots if r.startswith("RACK_")), key=lambda r: np.linalg.norm(np.asarray(S.slots[r][0]) - Tn_[:3, 3]))
                return (-round(float(Tn_[2, 3]), 1), ("RACK_S4", "RACK_S3", "RACK_S2", "RACK_S1").index(rk_) if rk_ in ("RACK_S4", "RACK_S3", "RACK_S2", "RACK_S1") else 9)
            order = sorted(self.rack, key=key)
            pod = order[0]
        empty = self.empty_ports(S, Dl)
        port = cmd.get("port") or cmd.get("slot") or ""
        if self.tool_controller and (port not in empty or any(
                arm is not self and arm.job and arm.job.get("port") == port for arm in self.fleet_arms)):
            return self.reply(cid, ok=False, reason=f"지정한 하역 포트 {port}를 사용할 수 없습니다.")
        if A.slot_check and not cmd.get("_checked"):
            # 자리 확인을 켜면 시뮬 정답(empty_ports)이 아니라 AI 가 판정: 요청한 칸부터, '차 있음'이면 다음 칸 (cmd['_occ'] = AI 가 차 있다고 한 칸)
            occ = cmd.get("_occ", [])
            candidates = [port] if self.tool_controller else ([port] if port else []) + [x for x in S.D["picks"] if x != port]
            cand = [x for x in candidates
                    if x not in occ and x in S.nominal and any(k[0] == x for k in S.templates)]
            occ = list(occ)
            while cand and self.slot_cache.get((id(S), cand[0]), {}).get("state") == "occupied":    # 이번 정차에서 이미 '차 있음'으로 본 칸
                occ.append(cand.pop(0))
            if not cand:
                return self.reply(cid, ok=False, reason=f"빈 칸 AI: 놓을 빈 칸 없음 (차 있음 {occ})", slot_ai_occupied=occ)
            port = cand[0]
            seen = self.slot_cache.get((id(S), port))
            if seen and seen.get("state") == "empty":             # 이미 '비었음'으로 본 칸 -> 다시 확인하러 가지 않고 바로 하역
                cmd = dict(cmd, _checked=True, _slot_ai=dict(seen, reused=True), _occ=occ)
                self.log(f"[통합] 자리 확인 {port}: 앞에서 본 판정 사용 ({seen})")
            elif occ:
                cmd = dict(cmd, _occ=occ)
        elif not cmd.get("_checked"):
            if port and port not in empty:
                return self.reply(cid, ok=False, reason=f"포트 {port} 가 비어 있지 않거나 없음 (빈 포트 {empty})")
            port = port or (empty[0] if empty else "")
            if not port:
                return self.reply(cid, ok=False, reason="빈 포트 없음")
        if A.slot_check and not cmd.get("_checked"):
            # 자리 확인: 그 칸의 관찰 자세로 가서 찍고 -> 빈 칸 AI -> 주행 자세로 돌아와 하역 (차 있으면 놓지 않고 보고)
            self.last_S = S
            pre = S.check_plans.get(port)                         # 미리 만든 길: 팔이 주행 자세이고 관찰 자세가 저장한 것과 같을 때만
            # 선반 칸: 아래로 숙인 관찰 자세가 계획에 들어 있으면 그것을 씀 (tools/check_plans.py --shelf-tilt, 칸 바닥이 사진 안에 오게)
            q_goal = np.asarray(pre["q_goal"], float) if pre is not None and pre.get("tilt") else S.obs_q(port, "RACK_S4")
            self.job = dict(cid=cid, op="slotcheck", S=S, port=port, cmd=dict(cmd), Dl=Dl, q_goal=q_goal, stage="plan_move",
                            info={}, t0=time.time())
            self.send(cid, phase="자리 확인", port=port)
            if pre is not None and np.abs(self.arm_q() - np.asarray(pre["q_start"])).max() < np.radians(0.5) \
                    and np.abs(self.job["q_goal"] - np.asarray(pre["q_goal"])).max() < np.radians(0.5):
                others = self.others(S, Dl)
                ctrl = shell_controller(S.ik, others, S.obst, S.arm_obst, S.home, dict(segments=list(pre["segments"]), q_start=pre["q_start"]))
                self.job.update(ctrl=ctrl, f=0, stage="play", live=None, after_play="after_move", go_segs=list(pre["segments"]), others=others)
                self.log(f"[통합] 자리 확인 {port}: 관찰 자세로 이동 (미리 만든 길 {pre['total_T']:.1f} s)")
                return
            self.log(f"[통합] 자리 확인 {port}: 관찰 자세로 이동 (길 계산)")
            return
        Tw = T_pose(*self.foups[pod].get_world_pose())
        Tn = Dl @ Tw
        foups = {**{n: v for n, v in self.others(S, Dl, skip=pod).items()}, pod: (Tn[:3, 3].copy(), yaw_of(Tn))}
        dst = S.nominal[port]
        q0 = self.arm_q()
        info = dict(unload=pod, port=port)
        self.slot_cache[(id(S), port)] = dict(state="occupied", why="이번 정차에서 놓음")
        if cmd.get("_slot_ai"):
            info["slot_ai"] = cmd["_slot_ai"]
        if cmd.get("_occ"):
            info["slot_ai_occupied"] = cmd["_occ"]
        # 미리 만든 계획: 랙 칸 = 명목 좌표에서 가장 가까운 칸. Pod 가 칸에서 5 mm 넘게 어긋났거나 팔이 주행 자세가 아니면 현장 계획
        rk = min((r for r in S.slots if r.startswith("RACK_")), key=lambda r: np.linalg.norm(np.asarray(S.slots[r][0]) - Tn[:3, 3]))
        off_mm = 1000 * float(np.linalg.norm(np.asarray(S.slots[rk][0])[:2] - Tn[:2, 3]))
        pre = S.unload_plans.get((rk, port))
        if pre is not None and off_mm <= 5.0 and np.abs(q0 - np.asarray(pre["q_start"])).max() < np.radians(0.5):
            # 저장된 계획은 Pod 이름이 자리표시 "POD" -> 실제 이름으로 (잡기 · 놓기 사건이 장면의 Pod 를 찾음. KeyError 'POD', 2026-12-14)
            segs = [dc_replace(sg, label=sg.label.replace("POD", pod, 1) if sg.label.startswith("POD") else sg.label,
                               event=(sg.event[0], pod) if sg.event and sg.event[1] == "POD" else sg.event) for sg in pre["segments"]]
            ctrl = shell_controller(S.ik, foups, S.obst, S.arm_obst, S.home, dict(pre, segments=segs))
            self.last_S = S
            info.update(plan="미리 만든 계획", rack=rk)
            self.job = dict(cid=cid, op="unload", S=S, tgt=pod, port=port, Dl=Dl, est_w=Tw, ctrl=ctrl, f=0, stage="play", live=None,
                            after_play="settle", info=info, t0=time.time(), picked=False, placed=None)
            self.apply(ctrl.q_start, G.Q_INSERT)
            self.send(cid, phase="내려놓기", **info)
            self.log(f"[통합] 하역 {pod}({rk}, 칸 대비 {off_mm:.1f} mm) -> {port}: 미리 만든 계획 {pre['total_T']:.1f} s")
            return
        info.update(plan="현장 계획", rack=rk, rack_off_mm=round(off_mm, 1))

        def plan(q0=q0, foups=foups, pod=pod, port=port, dst=dst):
            last = None
            for seed in range(3):
                try:
                    return FromQ(S.ik, [(pod, port, dst)], foups, S.obst, S.arm_obst, S.home,
                                 start_q=q0, log=lambda *a: None, seed=seed)
                except PlanError as e:
                    last = e
            raise last
        self.last_S = S
        self.job = dict(cid=cid, op="unload", S=S, tgt=pod, port=port, Dl=Dl, est_w=Tw, box=self.thread(plan), stage="wait_plan",
                        info=info, t0=time.time(), picked=False, placed=None)
        self.send(cid, phase="계획", **info)
        self.log(f"[통합] 하역 {pod} -> {port} (빈 포트 {empty}), 계획 시작")

    def judge_unload(self):
        j, S = self.job, self.job["S"]
        Tn = j["Dl"] @ T_pose(*self.foups[j["tgt"]].get_world_pose())
        dxy, dz, dyaw = S.vc.place_error(Tn[:3, 3], Tn[:3, :3], S.nominal[j["port"]])
        ok = j["placed"] is not None and dxy <= 15.0 and abs(dyaw) <= 2.0
        j["info"].update(place_mm=round(dxy, 1), place_z_mm=round(dz, 1), place_deg=round(dyaw, 2))
        if ok and self.tool_controller:
            self.port_assets[j["port"]] = j["tgt"]
            self.tool_controller.remember_unload(S.name, j["port"], j["tgt"], self)
        self.finish(ok=ok, reason="" if ok else ("못 놓음" if j["placed"] is None else f"놓은 오차 {dxy:.1f} mm {dyaw:.1f}°"))

    def reply(self, cid, **r):
        self.idle_since = time.time()
        self.send(cid, done=True, **r)
        self.log(f"[통합] 결과 {cid}: {r}")

    def finish(self, **r):
        j, self.job = self.job, None
        self.idle_since = time.time()
        if j.get("op") == "stow" and (r.get("ok") or not self.tool_controller):
            self.brake(False)
        out = dict(j["info"], **r)
        if j.get("t0"):
            out["seconds"] = round(time.time() - j["t0"], 1)
        if j.get("tm"):
            out["stage_s"] = {k: round(v, 1) for k, v in j["tm"].items() if v >= 0.05}
        if self.mecanum and j.get("op") == "stow" and r.get("ok") is True:
            self.pending_cycle_completion = dict(cid=j["cid"], result=out, stage="팔 접힘 확인 대기")   # 실제로 접혀 멈춘 뒤 답함
        else:
            self.reply(j["cid"], **out)

    # ---------- 단계 ----------
    def step(self):
        j = self.job
        S = j["S"]
        st = j["stage"]
        now, last = time.time(), j.get("_last")                 # 단계별 걸린 시간 (결과의 stage_s)
        if last:
            j.setdefault("tm", {})[last[0]] = j.get("tm", {}).get(last[0], 0.0) + now - last[1]
        j["_last"] = (st, now)
        if st == "plan_move":                                  # 빈손 관절 이동 계획 (스레드)
            q0 = self.arm_q()
            if np.abs(q0 - j["q_goal"]).max() < np.radians(0.5):
                j["stage"] = "after_move"
                return
            SS = S or self.last_S or next(iter(self.stations.values()))
            others = self.others(SS, self.delta(SS))
            pre = None if os.environ.get("FAB_MOVE_PLANS", "1") == "0" else self.find_move(SS, q0, j["q_goal"])
            if pre is not None:                                 # 미리 만든 길 (앞 또는 거꾸로) - 계산 없이 바로 재생
                segs, how = pre
                j.update(ctrl=shell_controller(SS.ik, others, SS.obst, SS.arm_obst, SS.home, dict(segments=segs, q_start=segs[0].qs[0])),
                         f=0, stage="play", live=None, after_play="after_move", others=others)
                if j["op"] == "slotcheck" and not j.get("back"):
                    j["go_segs"] = list(segs)
                self.log(f"[통합] 팔 이동 ({j['op']}): 미리 만든 길 {how} {sum(sg.T for sg in segs):.1f} s")
                return

            def plan(q0=q0, qg=j["q_goal"], others=others, SS=SS):
                return Transit(SS.ik, [], others, SS.obst, SS.arm_obst, SS.home,
                               start_q=q0, goal_q=qg, log=lambda *a: None)
            j["box"], j["stage"], j["others"] = self.thread(plan), "wait_move_plan", others
        elif st == "wait_move_plan":
            b = j["box"]
            if b["th"].is_alive():
                return
            if "ok" not in b:
                if j["op"] == "survey":                                   # 못 가는 자세는 건너뜀
                    self.log(f"[통합] 조사 자세 {j['i']} 계획 실패, 건너뜀")
                    j["i"] += 1
                    if j["i"] >= len(j["poses"]):
                        self.job = None
                        self.idle_since = time.time()
                        return
                    j.update(q_goal=np.asarray(j["poses"][j["i"]]["q"], float), stage="plan_move")
                    return
                if j["op"] == "slotcheck":                                # 확인 자세로 못 가면 확인 없이 하역
                    self.log(f"[통합] 자리 확인 이동 계획 실패 -> 확인 없이 하역: {b.get('err', '')[:100]}")
                    return self.slot_done(j.get("slot") or dict(state="확인 못 함", why="이동 계획 실패"))
                if j["op"] == "stow" and not self.tool_controller and not j.get("home_tried"):
                    j.update(home_tried=True, q_goal=np.asarray(G.HOME_Q, float), stage="plan_move")
                    self.log(f"[통합] 주행 자세 계획 실패 -> 대기 자세로: {b.get('err', '')[:100]}")
                    return
                return self.finish(ok=False, reason=f"팔 이동 계획 실패 ({b.get('err', '')[:80]})")
            j["ctrl"], j["f"], j["stage"], j["live"] = b["ok"], 0, "play", None
            j["after_play"] = "after_move"
            if j["op"] == "slotcheck" and not j.get("back"):       # 자리 확인: 돌아올 때는 이 길을 거꾸로 (계획을 다시 안 함)
                j["go_segs"] = list(b["ok"].segments)
        elif st == "after_move":
            if j["op"] == "stow":
                return self.finish(ok=True, reason="")
            if j["op"] == "survey":
                j["stage"], j["wait"] = "survey_shoot", 0
                return
            if j["op"] == "slotcheck":
                if j.get("back"):
                    return self.slot_done(j["slot"])
                j["stage"], j["wait"] = "slot_shoot", 0
                return
            if j.get("vision_done"):                            # 따로 찍은 칸: 원래 관찰 자세로 옮긴 뒤 집기 계획
                self.send(j["cid"], phase="집기", **j["info"])
                return self.start_plan()
            j["stage"], j["wait"] = "shoot", 0
        elif st == "survey_shoot":
            self.apply(j["q_goal"], G.Q_INSERT)
            j["wait"] += 1
            if j["wait"] >= shot_wait(12):
                self.survey_save()
        elif st == "shoot":                                     # 찍을 자세(다시 찍으면 손목 4° 씩)에서 몇 프레임 렌더 기다림
            q = j["q_shot"].copy()
            q[3] += np.radians(4.0 * j["shot"])
            self.apply(q, G.Q_INSERT)
            j["wait"] += 1
            if j["wait"] >= shot_wait(8):
                self.request_vision()
        elif st == "wait_vision":
            self.poll_vision()
        elif st == "slot_shoot":
            self.apply(j["q_goal"], G.Q_INSERT)
            j["wait"] += 1
            if j["wait"] >= shot_wait(8):
                self.slot_request()
        elif st == "slot_wait":
            self.slot_poll()
        elif st == "wait_plan":
            b = j["box"]
            if b["th"].is_alive():
                return
            if "ok" not in b or b["ok"] is None:
                return self.finish(ok=False, reason=f"계획 실패 {b.get('err', '')[:100]}")
            if j["op"] == "unload":
                j["info"]["plan_s"] = round(b["ms"] / 1000, 1)
                self.send(j["cid"], phase="내려놓기", **j["info"])
            j["ctrl"], j["f"], j["stage"], j["live"], j["after_play"] = b["ok"], 0, "play", None, "settle"
            self.apply(j["ctrl"].q_start, G.Q_INSERT)
        elif st == "play":
            self.play()
        elif st == "settle":                                    # 놓은 Pod 가 랙에 자리 잡을 때까지
            j["wait"] = j.get("wait", 0) + 1
            if MECANUM and j["op"] != "unload" and j["wait"] in (1, 12, 60, 240, 90 * WAITK - 1):      # 진단: 놓은 뒤 Pod 가 어디로 가나 (차체 기준 mm)
                Tb = np.linalg.inv(T_pose(*self.base.get_world_pose())) @ T_pose(*self.foups[j["tgt"]].get_world_pose())
                gq = np.asarray(self.robot.get_joint_positions(), float)[self.idx][6:]
                self.log(f"[통합] 놓은 뒤 {j['wait']} 프레임: Pod 차체 기준 {np.round(1000 * Tb[:3, 3], 1).tolist()} mm, yaw {np.degrees(yaw_of(Tb)):+.2f}°, 그리퍼 {np.round(gq, 4).tolist()}")
            if j["wait"] >= 90 * WAITK:
                self.judge_unload() if j["op"] == "unload" else self.judge()

    # ---------- 자리 확인: 하역 전에 빈 칸 AI 로 포트 · 칸이 비었는지 (--slot-check) ----------
    def slot_request(self):
        j, S = self.job, self.job["S"]
        rgb = np.asarray(self.a_rgb.get_data())
        if rgb.size == 0:
            return
        import cv2
        bgr = cv2.cvtColor(rgb[:, :, :3], cv2.COLOR_RGB2BGR)
        dep = np.asarray(self.a_dep.get_data()).astype(np.float32)
        dep_mm = np.where(np.isfinite(dep) & (dep >= 0.15), dep * 1000, 0)
        p, q = self.gfv.get_world_poses(usd=False)
        Tc = T_pose(p[0], q[0]) @ self.T_gf_cam
        P0, y0 = S.nominal[j["port"]]
        prior = D_CV @ np.linalg.inv(Tc) @ np.linalg.inv(j["Dl"]) @ T_of(P0, G.rotz(y0))      # 놓일 자리(Pod 바닥 가운데)의 카메라 좌표
        rid = f"{self.amr}_{j['cid']}_slot_{j['port']}".replace(":", "_")
        d = Path(self.vdir)
        skind = "port" if "_LP" in j["port"] else "stocker" if j["port"].startswith("STK_IO") else "shelf"
        np.savez(d / f"part_{rid}.npz", rgb=bgr, depth_mm=dep_mm.astype(np.float16), K=np.asarray(K), prior=prior, method="slot", skind=skind)
        (d / f"part_{rid}.npz").rename(d / f"req_{rid}.npz")
        img_dir = Path(A.arm_log).parent / "arm_images"
        img_dir.mkdir(exist_ok=True)
        cv2.imwrite(str(img_dir / f"{rid}.jpg"), bgr)
        j.update(rid=rid, prior=prior, Tc=Tc, stage="slot_wait", t_req=time.time())

    def slot_poll(self):
        j = self.job
        f = Path(self.vdir) / f"res_{j['rid']}.json"
        if not f.exists():
            if time.time() - j["t_req"] > 60:
                self.slot_return(dict(state="확인 못 함", why="비전 서버 응답 없음"))
            return
        r = json.loads(f.read_text())
        f.unlink()
        t = j["prior"][:3, 3]
        uv = (np.asarray(K) @ t)[:2] / max(float(t[2]), 1e-6)            # 놓일 자리 가운데가 사진에서 보일 곳
        best, bd = None, 1e9
        for x in r.get("slots") or []:
            x0, y0, x1, y1 = x["box"]
            inside = x0 - 40 <= uv[0] <= x1 + 40 and y0 - 40 <= uv[1] <= y1 + 40
            dd = float(np.hypot(x["center"][0] - uv[0], x["center"][1] - uv[1]))
            if (inside or dd < 200) and dd < bd:
                best, bd = x, dd
        res = dict(state=best["state"], conf=best["conf"], px=round(bd)) if best else dict(state="확인 못 함", why=f"그 자리에 검출 없음 ({r.get('note', '')})")
        truth = "empty" if j["port"] in self.empty_ports(j["S"], j["Dl"]) else "occupied"       # 시뮬 정답 (기록만)
        res["truth"] = truth
        try:                                                    # 빈 칸 자세 추정 오차 (기록만. 놓기는 아직 미리 만든 계획 그대로)
            for key, nm in (("T", "pose"), ("T_pnp", "pnp")):
                if best and best.get(key):
                    Te = np.asarray(best[key])
                    dR = Te[:3, :3].T @ j["prior"][:3, :3]
                    res[f"{nm}_mm"] = round(1000 * float(np.linalg.norm(Te[:3, 3] - j["prior"][:3, 3])), 1)
                    res[f"{nm}_deg"] = round(float(np.degrees(np.arccos(np.clip((np.trace(dR) - 1) / 2, -1, 1)))), 2)
                    res[f"{nm}_dxyz_mm"] = [round(1000 * float(v), 1) for v in (j["prior"][:3, :3].T @ (Te[:3, 3] - j["prior"][:3, 3]))]
            if best:
                res["pose_src"], res["pose_why"] = best.get("pose_src", ""), best.get("pose_why", "")
        except Exception as e:  # noqa: BLE001
            res["pose_why"] = f"오차 계산 실패 {e!r}"
        try:
            import cv2
            im = cv2.imread(str(Path(A.arm_log).parent / "arm_images" / f"{j['rid']}.jpg"))
            for x in r.get("slots") or []:
                c = (0, 200, 0) if x["state"] == "empty" else (0, 0, 255)
                cv2.rectangle(im, tuple(x["box"][:2]), tuple(x["box"][2:]), c, 2)
                cv2.putText(im, f"{x['state']} {x['conf']:.2f}", (x["box"][0], max(18, x["box"][1] - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.6, c, 2)
            cv2.drawMarker(im, (int(uv[0]), int(uv[1])), (255, 255, 0), cv2.MARKER_CROSS, 24, 2)
            cv2.imwrite(str(Path(A.arm_log).parent / "arm_images" / f"{j['rid']}_overlay.jpg"), im)
        except Exception as e:  # noqa: BLE001
            self.log(f"[통합] 자리 확인 사진 실패 {e}")
        self.log(f"[통합] 자리 확인 {j['port']}: AI {res} ({r.get('ms')} ms)")
        self.slot_cache[(id(j["S"]), j["port"])] = res
        for other in j["S"].D["picks"]:                          # 같은 사진에 옆 칸도 보이면 그 칸 판정도 기억 -> 다음 Pod 는 확인하러 다시 안 감
            if other == j["port"] or other not in j["S"].nominal or (id(j["S"]), other) in self.slot_cache:
                continue
            Po, yo = j["S"].nominal[other]
            to = (D_CV @ np.linalg.inv(j["Tc"]) @ np.linalg.inv(j["Dl"]) @ T_of(Po, G.rotz(yo)))[:3, 3]
            if to[2] <= 0.15:
                continue
            uo = (np.asarray(K) @ to)[:2] / float(to[2])
            hit = [x for x in r.get("slots") or [] if x is not best and x["box"][0] <= uo[0] <= x["box"][2] and x["box"][1] <= uo[1] <= x["box"][3]
                   and x["state"] in ("empty", "occupied") and x["conf"] >= 0.6]
            if len(hit) == 1:
                self.slot_cache[(id(j["S"]), other)] = dict(state=hit[0]["state"], conf=hit[0]["conf"], seen_from=j["port"])
                self.log(f"[통합] 자리 확인: 같은 사진에서 {other} 도 {hit[0]['state']} ({hit[0]['conf']:.2f})")
        self.slot_return(res)

    def slot_return(self, res):
        """확인 뒤 주행 자세로: 갈 때 계획한 길을 거꾸로 재생 (같은 길이라 계획 불필요). 갈 때 길이 없으면 새로 계획"""
        j = self.job
        segs = j.get("go_segs")
        if not segs:
            j.update(slot=res, back=True, q_goal=self.q_drive.copy(), stage="plan_move")
            return
        S = j["S"]
        rev = [Segment("대기 자세로 되돌아감", np.asarray(sg.qs)[::-1].copy(), np.asarray(sg.grips)[::-1].copy(), sg.T) for sg in reversed(segs)]
        ctrl = shell_controller(S.ik, j.get("others") or {}, S.obst, S.arm_obst, S.home, dict(segments=rev, q_start=rev[0].qs[0]))
        j.update(slot=res, back=True, ctrl=ctrl, f=0, stage="play", live=None, after_play="after_move")

    def slot_done(self, res):
        j, self.job = self.job, None
        self.log(f"[통합] 자리 확인 {j['port']} 걸린 시간 {time.time() - j['t0']:.1f} s, 단계별 {({k: round(v, 1) for k, v in j.get('tm', {}).items() if v >= 0.05})}")
        if res.get("state") == "occupied":                      # 차 있음 -> 놓지 않고 다음 칸 확인
            if self.tool_controller:
                return self.reply(j["cid"], ok=False, reason=f"지정한 하역 포트 {j['port']}에 Pod가 있습니다.")
            self.log(f"[통합] 빈 칸 AI: {j['port']} 에 Pod 있음 (신뢰도 {res.get('conf')}) -> 다른 칸 확인")
            return self.start_unload(j["cid"], j["S"], dict(j["cmd"], port="", _occ=j["cmd"].get("_occ", []) + [j["port"]]))
        if res.get("state") != "empty" and res.get("truth") == "occupied":      # AI 가 판정 못 했고 실제로는 차 있음 (시뮬 안전장치)
            return self.reply(j["cid"], ok=False, reason=f"빈 칸 AI 가 {j['port']} 를 판정 못 함, 실제로는 차 있음", slot_ai=res)
        return self.start_unload(j["cid"], j["S"], dict(j["cmd"], _checked=True, port=j["port"], _slot_ai=res))

    # ---------- 관찰 자세 조사 (사진 · 깊이 · 정답 저장, 비전은 나중에 오프라인) ----------
    def survey_save(self):
        j, S = self.job, self.job["S"]
        rgb = np.asarray(self.a_rgb.get_data())
        if rgb.size == 0:
            return
        import cv2
        rgb = cv2.cvtColor(rgb[:, :, :3], cv2.COLOR_RGB2BGR)
        dep = np.asarray(self.a_dep.get_data()).astype(np.float32)
        dep_mm = np.where(np.isfinite(dep) & (dep >= 0.15), dep * 1000, 0)
        p, q = self.gfv.get_world_poses(usd=False)
        Tc = T_pose(p[0], q[0]) @ self.T_gf_cam
        Dl = self.delta(S)
        ps = j["poses"][j["i"]]
        tgt = ps.get("tgt", j["tgt"])                          # 자세마다 다른 Pod 가능 (데이터 수집)
        P0, y0 = S.nominal[tgt]
        prior = D_CV @ np.linalg.inv(Tc) @ np.linalg.inv(Dl) @ T_of(P0, G.rotz(y0))
        T_true = D_CV @ np.linalg.inv(Tc) @ T_pose(*self.foups[tgt].get_world_pose())
        d = Path(A.arm_log).parent / "survey"
        d.mkdir(exist_ok=True)
        name = f"{tgt}_b{ps.get('back', 0):.2f}_az{ps.get('az', 0):+.0f}_el{ps.get('el', 0):+.0f}"
        np.savez_compressed(d / f"{name}.npz", rgb=rgb, depth_mm=dep_mm.astype(np.float16), K=np.asarray(K), prior=prior, T_true_cv=T_true,
                            q=np.asarray(j["q_goal"]), q_actual=self.arm_q())
        cv2.imwrite(str(d / f"{name}.jpg"), rgb)
        j["saved"] += 1
        j["i"] += 1
        if j["i"] >= len(j["poses"]):
            self.log(f"[통합] 관찰 자세 조사 끝: {j['saved']}장 -> {d}")
            self.job = None
            self.idle_since = time.time()
            return
        j.update(q_goal=np.asarray(j["poses"][j["i"]]["q"], float), stage="plan_move")

    # ---------- 비전 ----------
    def request_vision(self):
        j, S = self.job, self.job["S"]
        rgb = np.asarray(self.a_rgb.get_data())
        if rgb.size == 0:
            return
        rgb = rgb[:, :, :3]
        dep = np.asarray(self.a_dep.get_data()).astype(np.float32)
        dep_mm = np.where(np.isfinite(dep) & (dep >= 0.15), dep * 1000, 0)
        p, q = self.gfv.get_world_poses(usd=False)
        Tc = T_pose(p[0], q[0]) @ self.T_gf_cam
        P0, y0 = S.nominal[j["source_port"]]
        prior = D_CV @ np.linalg.inv(Tc) @ np.linalg.inv(j["Dl"]) @ T_of(P0, G.rotz(y0))
        import cv2
        rid = f"{self.amr}_{j['cid']}_{j['shot']}".replace(":", "_")
        d = Path(self.vdir)
        np.savez(d / f"part_{rid}.npz", rgb=cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR), depth_mm=dep_mm.astype(np.float16), K=np.asarray(K),
                 prior=prior, method=A.method)
        (d / f"part_{rid}.npz").rename(d / f"req_{rid}.npz")
        img_dir = Path(A.arm_log).parent / "arm_images"                       # 진단용: 찍은 사진 저장 (비전 의심 원인 찾기, run4 POD-2)
        img_dir.mkdir(exist_ok=True)
        cv2.imwrite(str(img_dir / f"{rid}.jpg"), cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
        T_true_cv = D_CV @ np.linalg.inv(Tc) @ T_pose(*self.foups[j["tgt"]].get_world_pose())
        np.savez_compressed(img_dir / f"{rid}.npz", rgb=cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR), depth_mm=dep_mm.astype(np.float16),
                            K=np.asarray(K), prior=prior, T_true_cv=T_true_cv)          # 나중에 AI · ICP 를 따로 돌려 어느 쪽이 틀렸는지
        j.update(rid=rid, Tc=Tc, stage="wait_vision", t_req=time.time())

    def poll_vision(self):
        j = self.job
        f = Path(self.vdir) / f"res_{j['rid']}.json"
        if not f.exists():
            if time.time() - j["t_req"] > 60:
                self.finish(ok=False, reason="비전 서버 응답 없음")
            return
        r = json.loads(f.read_text())
        f.unlink()
        try:                                                                  # 진단용: 정답(초록) · 추정(빨강) 키포인트 겹친 사진
            import cv2
            from controllers.pod_label_controller import KEYPOINTS
            im = cv2.imread(str(Path(A.arm_log).parent / "arm_images" / f"{j['rid']}.jpg"))
            Tt = D_CV @ np.linalg.inv(j["Tc"]) @ T_pose(*self.foups[j["tgt"]].get_world_pose())
            for T, c in ((Tt, (0, 255, 0)), (None if r["T"] is None else np.asarray(r["T"]), (0, 0, 255))):
                if T is None:
                    continue
                P = (T[:3, :3] @ KEYPOINTS.T).T + T[:3, 3]
                uv = (np.asarray(K) @ P.T).T
                for u, v in uv[:, :2] / np.maximum(uv[:, 2:], 1e-6):
                    if abs(u) < 4000 and abs(v) < 4000:
                        cv2.circle(im, (int(u), int(v)), 5, c, 2)
            cv2.putText(im, str(r["note"])[:60], (8, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
            cv2.imwrite(str(Path(A.arm_log).parent / "arm_images" / f"{j['rid']}_overlay.jpg"), im)
        except Exception as e:  # noqa: BLE001
            self.log(f"[통합] 진단 사진 실패 {e}")
        j["shot"] += 1
        j["info"].update(vision=r["note"], shots=j["shot"])
        if r["T"] is None:
            if str(r["note"]).startswith("다시 찍기") and j["shot"] < A.shots:
                j["stage"], j["wait"] = "shoot", 0
                return
            # 다시 찍느라 손목을 4° 씩 돌린 자세는 여유를 둔 충돌 검사에서 선반에 닿는 것으로 나와, 이어지는 팔 접기 계획이
            # '끝 자세가 닿음'으로 실패함 (cmd_1214_234319) -> 원래 찍는 자세로 되돌려 놓고 끝냄 (손목만 최대 8°, 같은 자리)
            self.apply(j["q_shot"], G.Q_INSERT)
            return self.finish(ok=False, reason=f"자세 없음 ({r['note']}, {j['shot']}번 찍음)")
        T_w = j["Tc"] @ D_CV @ np.asarray(r["T"])
        Tn = j["Dl"] @ T_w                                       # 명목 좌표의 Pod 추정
        est = (Tn[:3, 3].copy(), yaw_of(Tn))
        Pt = j["Dl"] @ T_pose(*self.foups[j["tgt"]].get_world_pose())
        j["info"]["est_err_mm"] = round(1000 * float(np.linalg.norm(est[0][:2] - Pt[:2, 3])), 2)     # 시뮬 정답 비교(기록만)
        # 높이는 받침(선반 · 포트)이 정하므로 명목 높이를 쓸 수 있게 (FAB_EST_Z=nominal, 명목과 10 mm 안일 때만). 2026-12-16 관제 운전:
        # 비전 높이가 실제보다 4.8 mm 낮게 나와(추정 -6.2, 실제 -1.4) 넣는 길이 선반에 닿는 것으로 판정 -> 격자 맞춤 · 전체 계획 모두 실패.
        # 기본(vision)은 예전 그대로
        if os.environ.get("FAB_EST_Z", "vision") == "nominal":
            try:
                z0 = float(j["S"].nominal[j.get("source_port") or j["tgt"]][0][2])
                if abs(est[0][2] - z0) < 0.010:
                    j["info"]["est_z_mm"] = round(1000 * float(est[0][2] - z0), 1)
                    est[0][2] = z0
                    T_w = np.linalg.inv(j["Dl"]) @ T_of(est[0], G.rotz(est[1]))
            except Exception as e:
                self.log(f"[통합] 명목 높이 못 씀: {e!r}")
        j["est"], j["est_w"] = est, T_w
        try:                                                     # 관제 운전은 Pod 을 그때그때 만들어 놓으므로 명목 자리와의 차이를 남김 (격자 맞춤 실패 원인 찾기, 2026-12-16)
            P0, y0 = j["S"].nominal[j.get("source_port") or j["tgt"]]
            d = 1000 * (est[0] - np.asarray(P0))
            self.log(f"[통합] Pod 추정 - 명목: x {d[0]:+.1f} y {d[1]:+.1f} z {d[2]:+.1f} mm, yaw {np.degrees((est[1] - y0 + np.pi) % (2 * np.pi) - np.pi):+.2f}°"
                     f" / 실제 - 명목: x {1000 * (Pt[0, 3] - P0[0]):+.1f} y {1000 * (Pt[1, 3] - P0[1]):+.1f} z {1000 * (Pt[2, 3] - P0[2]):+.1f} mm, yaw {np.degrees((yaw_of(Pt) - y0 + np.pi) % (2 * np.pi) - np.pi):+.2f}°")
        except Exception as e:
            self.log(f"[통합] Pod 명목 비교 못 함: {e!r}")
        if np.abs(j["q_shot"] - j["q_obs"]).max() > np.radians(0.5):
            j.update(vision_done=True, q_goal=j["q_obs"], stage="plan_move")   # 찍은 자세 -> 관찰(격자 출발) 자세로 빈손 이동
            return
        self.apply(j["q_obs"], G.Q_INSERT)
        self.send(j["cid"], phase="집기", **j["info"])
        self.start_plan()

    # ---------- 계획: 격자 그대로 출발 + 움직이며 맞추기 / 없으면 전체 계획 ----------
    def start_plan(self):
        j, S = self.job, self.job["S"]
        source, dst, est = j["source_port"], j["dst"], j["est"]
        foups = {**self.others(S, j["Dl"], skip=j["tgt"]), source: est}
        jobs = [(source, dst, S.slots[dst])]
        j["foups"] = foups
        template = S.templates.get((source, dst))

        def full():
            if template:
                try:
                    c = template.adapt(est, foups)
                    j["info"]["fallback"] = "옆 격자"
                    return c
                except PlanError:
                    pass
            for seed in range(3):
                try:
                    c = FromQ(S.ik, jobs, foups, S.obst, S.arm_obst, S.home,
                              start_q=j["q_obs"], log=lambda *a: None, seed=seed)
                    j["info"]["fallback"] = f"전체 계획 seed {seed}"
                    return c
                except PlanError:
                    pass
            return None
        j["full"] = full
        if template:
            order_, _ = template.order(est)
            tp = template.items[order_[0]][1]
            ctrl = copy.copy(tp.base)
            ctrl.segments = list(tp.base.segments)
            ctrl.reset()
            ctrl.events = []
            box = self.thread(lambda tp=tp: tp.adapt_fast(est, dict(foups)))
            j.update(ctrl=ctrl, f=0, stage="play", after_play="settle",
                     live=dict(box=box, t_free=tp.t_free_quick(est), swapped=False))
            j["info"]["grid"] = int(order_[0])
        else:
            j["box"], j["stage"] = self.thread(full), "wait_plan"

    def play(self):
        j = self.job
        live = j["live"]
        if live is not None and not live["swapped"]:
            b = live["box"]
            if not b["th"].is_alive():
                if "ok" in b:
                    new = b["ok"]
                    new.i_seg, new.t_seg, new.events = j["ctrl"].i_seg, j["ctrl"].t_seg, []
                    j["ctrl"] = new
                else:                                          # 드묾: 옆 격자 -> 전체 계획. 물리 루프에서 바로 계산하면 시뮬이 수 초 멈춰
                    # 팀 실행기가 '주행 기록 없음'으로 끝냄 (장비 점검 EPR10, 2026-12-13) -> 스레드로 계산, 그동안 팔은 제자리
                    if "box2" not in live:
                        self.log(f"[통합] 격자 맞춤 실패 -> 전체 계획: {b.get('err', '')[:120]}")
                        live["box2"], live["q_hold"] = self.thread(j["full"]), self.arm_q()
                    if live["box2"]["th"].is_alive():
                        self.apply(live["q_hold"], G.Q_INSERT)
                        return
                    q_now = live["q_hold"]
                    alt = live["box2"].get("ok")
                    if alt is None:
                        return self.finish(ok=False, reason="계획 실패")
                    if np.abs(q_now - alt.q_start).max() > np.radians(0.5):
                        alt.segments.insert(0, Segment("관찰 자세로 되돌아감", np.linspace(q_now, alt.q_start, 20), np.full(20, G.Q_INSERT), 0.6))
                        alt.total_T = sum(sg.T for sg in alt.segments)
                        alt.reset()
                    alt.events = []
                    j["ctrl"] = alt
                live["swapped"] = True
            elif j.get("tc", 0.0) >= live["t_free"] - self.dt:
                return                                          # 바뀌는 곳: 맞추기 끝날 때까지 제자리
        ctrl = j["ctrl"]
        if j["f"] == 0:
            j["tc"] = 0.0                                       # 제어기 기준 시간 (배속을 곱해 쌓음. t_free 는 이 시간 기준)
        k = play_speed(ctrl.segments[ctrl.i_seg].label) if ctrl.i_seg < len(ctrl.segments) else 1.0
        j["tc"] = j.get("tc", 0.0) + self.dt * k
        arm_q, grip_q, _ = ctrl.forward(self.dt * k)
        self.apply(arm_q, grip_q)
        for kind, n in ctrl.events:
            if j.get("op") == "load" and n == j["source_port"]:
                n = j["tgt"]
            if kind == "attach":
                self.on_attach(n)
            else:
                self.attached.pop(n, None)
                if MECANUM and j.get("op") != "unload":
                    # 새 로봇: 랙에 놓는 순간 바로 운반 잠금(차체에 붙임). 풀어 두면 Pod 가 랙 위에서 36 mm 밀림 (cmd_1215_001626):
                    # 작업 고정이 매 프레임 차체를 제자리로 되돌려(현가 처짐 0.16 mm/틱) 랙이 Pod 를 계속 쳐 올림 -> 진동 컨베이어처럼 미끄러짐
                    # 놓는 높이는 받침 위 6.4 mm(옛 로봇에서 내려앉은 양) -> 받침 위 3 mm 로 내려 붙임
                    off = np.linalg.inv(T_pose(*self.base.get_world_pose())) @ T_pose(*self.foups[n].get_world_pose())
                    off[2, 3] += -0.0064 + 0.003
                    self.rack[n] = off
                    self.pod_collide(n, False)
                else:
                    self.pod_collide(n, True)
                    self.kinematic(n, False)
                j["placed"] = j["f"]
                if MECANUM:
                    Tb = np.linalg.inv(T_pose(*self.base.get_world_pose())) @ T_pose(*self.foups[n].get_world_pose())
                    self.log(f"[통합] 놓는 순간: Pod 차체 기준 {np.round(1000 * Tb[:3, 3], 1).tolist()} mm, yaw {np.degrees(yaw_of(Tb)):+.2f}°")
        ctrl.events.clear()
        j["f"] += 1
        if ctrl.done:
            j["stage"], j["wait"] = j["after_play"], 0

    def on_attach(self, n):
        """평행 그리퍼가 닫히며 손가락 방향 · yaw 를 맞춤 (깊이 · 높이는 그대로) -> 손목에 붙임"""
        j = self.job
        pa, qa = self.foups[n].get_world_pose()
        Ra = G.quat_to_R(qa)
        Ew = j["est_w"]
        dpx = float(np.dot(Ew[:3, 3] - np.asarray(pa), Ra[:, 0]))
        self.foups[n].set_world_pose(np.asarray(pa) + dpx * Ra[:, 0], quat_yaw(yaw_of(Ew)))
        self.kinematic(n, True)
        self.rack_slots = {slot: asset for slot, asset in self.rack_slots.items() if asset != n}
        self.rack.pop(n, None)                                  # 하역: 랙 운반 끝 -> 손목을 따라감
        W = T_pose(*self.wrist.get_world_pose())
        self.attached[n] = np.linalg.inv(W) @ T_pose(*self.foups[n].get_world_pose())
        j["picked"] = True
        if self.tool_controller and j.get("op") == "load":
            self.port_assets.pop(j["source_port"], None)
        self.send(j["cid"], phase="내리기" if j.get("op") == "unload" else "싣기", **j["info"])     # Pod 를 잡은 뒤: 적재는 랙으로, 하역은 포트로

    def judge(self):
        j, S = self.job, self.job["S"]
        tgt, dst = j["tgt"], j["dst"]
        Tw = T_pose(*self.foups[tgt].get_world_pose())
        Tn = j["Dl"] @ Tw
        dxy, dz, dyaw = S.vc.place_error(Tn[:3, 3], Tn[:3, :3], S.slots[dst])
        ok, why = S.exe.judge(j["placed"] is not None, dxy, dyaw)
        S.exe.record(j["pod"], tgt, dst, j["picked"], j["placed"] is not None)
        if j["placed"] is not None:                           # 랙에 놓였으면 차체를 따라가게 (주행 중 미끄러짐 없음 — 운반 잠금과 같은 뜻)
            self.kinematic(tgt, True)
            if tgt not in self.rack:                          # 새 로봇은 놓는 순간 이미 붙임 (play)
                off = np.linalg.inv(T_pose(*self.base.get_world_pose())) @ Tw
                off[2, 3] += 0.003                            # 랙 받침 위 3 mm (운반 중 접촉으로 차체를 밀지 않게)
                self.rack[tgt] = off
                self.pod_collide(tgt, False)
            self.rack_slots[dst] = tgt
        j["info"].update(place_mm=round(dxy, 1), place_z_mm=round(dz, 1), place_deg=round(dyaw, 2))
        self.finish(ok=ok, reason=why)


class _Body:
    """둘째 로봇을 ArmHook 에 넘길 때: 팀 task 자리에 그 로봇만 든 것"""

    def __init__(self, robot):
        self.robot = robot


class PeopleHook:
    """작업자(사람) N명 (12-17, FAB_WORKERS=N). 팀 src/dispatch 것을 그대로 씀:
    걷기 규칙 sim/workers.py (걷기 <-> 점검, 로봇이 기다리면 비켜 줌) + 방진복 모양 isaac_control/isaac_nav.py ObstacleSpawner.
    물리 설정 없음: 보이는 도형의 위치만 매번 옮김 -> 라이다 · 깊이 카메라는 그려진 모양을 그대로 봄.
    위치는 run/people.json 에 0.5 s 마다 (관제 지도 표시용), 전체 기록은 run/workers.jsonl.
    자세 발행 (12-17, 3D 관제 화면 요청): /fabflow/workers/poses (std_msgs/String, JSON), 시뮬 시각 기준 FAB_WORKER_POSE_HZ(기본 10) Hz,
    서 있을 때도 같은 주기로 보냄. Pod 토픽(/fabflow/pods/poses)과 같은 틀:
      {"stamp": 시뮬 초, "frame_id": "world", "scene_id": Pod 토픽과 같은 값, "workers": [
         {"id": 고정 이름, "position": [x, y, z] m (발밑, z = 0), "yaw": 세계 Z 축 기준 rad,
          "state": "walking" | "yielding"(로봇이 지나가기를 기다림) | "idle"(서서 점검), "mode": 원래 상태 이름}]}
    FAB_WORKER_SRC: 팀 src/dispatch 위치 (기본 team_root/src/dispatch). 실패하면 사람 없이 그대로 진행"""
    HZ = 20.0

    def __init__(self, n, seed):
        self.n, self.seed, self.state, self.last, self.last_file = n, seed, "new", -1e9, -1e9
        self.pose_hz, self.pub, self.last_pub, self.sent = float(os.environ.get("FAB_WORKER_POSE_HZ", "10")), None, -1e9, 0
        self.dir = Path(A.arm_log).parent

    def start(self, world):
        src = os.environ.get("FAB_WORKER_SRC") or str(A.team_root / "src/dispatch")
        os.environ.setdefault("FBR_MAP", "dual")
        sys.path.insert(0, src)
        from isaac_control.isaac_nav import ObstacleSpawner, worker_movers
        self.movers = worker_movers(self.seed, self.n, clutter=False)
        self.spawner = ObstacleSpawner(world.stage, self.movers)
        self.log = open(self.dir / "workers.jsonl", "w")
        log(f"[사람] 작업자 {self.n}명 (시드 {self.seed}, 방진복 {os.environ.get('FBR_SUIT', '1')}, 코드 {src})")

    def step(self, world, arms):
        if self.state == "off" or not world.is_playing():
            return
        if self.state == "new":
            try:
                self.start(world)
                self.state = "on"
            except Exception as error:                       # 사람이 안 만들어져도 운반은 계속
                self.state = "off"
                log(f"[사람] 만들기 실패 -> 사람 없이 진행: {type(error).__name__}: {error}")
                return
        t = float(world.current_time)
        if t - self.last < 1.0 / self.HZ:
            return
        self.last = t
        poses = {}
        for k, arm in enumerate(arms):
            base = getattr(arm, "base", None)
            if base is None:
                continue
            p, q = base.get_world_pose()
            poses[f"amr_{k + 1:02d}"] = (float(p[0]), float(p[1]), float(2 * np.arctan2(q[3], q[0])))
        for m in self.movers:
            m.update(t, poses)
        self.spawner.update(t)
        first = arms[0] if arms else None
        if self.pose_hz > 0 and first is not None and getattr(first, "node", None) is not None and t - self.last_pub >= 1.0 / self.pose_hz:
            self.last_pub = t
            if self.pub is None:
                self.pub = first.node.create_publisher(first.String, "/fabflow/workers/poses", 10)
                log(f"[사람] 작업자 자세 발행 /fabflow/workers/poses {self.pose_hz:g} Hz")
            tc = getattr(first, "tool_controller", None)
            workers = []
            for m in self.movers:
                x, y = (float(v) for v in m.origin(t)[:2])
                st = "idle" if m.mode != "WALK" else ("yielding" if getattr(m, "yield_s", 0.0) > 0.0 else "walking")
                workers.append({"id": m.name, "position": [round(x, 4), round(y, 4), 0.0], "yaw": round(float(m.heading), 5),
                                "state": st, "mode": m.mode})
            self.pub.publish(first.String(data=json.dumps(
                {"stamp": round(t, 3), "frame_id": "world", "scene_id": tc.scene_id if tc else None, "workers": workers}, ensure_ascii=False)))
            self.sent += 1
        if t - self.last_file >= 0.5:
            self.last_file = t
            rows = [{"name": m.name, "x": round(float(m.origin(t)[0]), 2), "y": round(float(m.origin(t)[1]), 2),
                     "mode": m.mode + (":block" if m.mode == "INSPECT" and m.spot_block else "")} for m in self.movers]
            tmp = self.dir / "people.json.tmp"
            tmp.write_text(json.dumps({"t": round(t, 2), "people": rows}, ensure_ascii=False))
            tmp.replace(self.dir / "people.json")
            self.log.write(json.dumps({"t": round(t, 3), "robots": {k: [round(v, 4) for v in p] for k, p in poses.items()},
                                       "workers": rows}, ensure_ascii=False) + "\n")
            self.log.flush()


PEOPLE = PeopleHook(int(os.environ.get("FAB_WORKERS", "0") or 0), int(os.environ.get("FAB_WORKER_SEED", "1"))) \
    if int(os.environ.get("FAB_WORKERS", "0") or 0) > 0 else None


class PodPosePublisher:
    """Pod 의 실제 위치 · 회전을 밖으로 보냄 (12-17, 3D 관제 화면 요청). 집는 순간부터 내려놓을 때까지 같은 Pod 를 그릴 수 있게.
    토픽 /fabflow/pods/poses (std_msgs/String, JSON), 시뮬 시각 기준 FAB_POD_POSE_HZ(기본 10) Hz. FAB_POD_POSE_HZ=0 이면 끔.
      {"stamp": 시뮬 초, "frame_id": "world", "scene_id": ..., "pods": [
         {"id": 관제 Pod 이름(없으면 장면 물체 이름), "asset": 장면 물체 이름,
          "position": [x, y, z] m, "orientation": [x, y, z, w] (ROS 순서),
          "holder": null | "amr_1", "where": "hand" | "rack" | "scene", "visible": bool}]}
    frame_id world = Isaac 장면 좌표 = 주행 지도 좌표 (관제 nav_pose 와 같은 기준). 위치는 Pod 물체 원점(바닥 가운데).
    visible false = 장비 안에 들어가 숨겨 둔 Pod (가공 중)."""

    def __init__(self):
        self.hz = float(os.environ.get("FAB_POD_POSE_HZ", "10"))
        self.pub, self.last, self.sent = None, -1e9, 0

    def step(self, world, arms):
        if self.hz <= 0 or not arms[0].ready:
            return
        t = float(world.current_time)
        if t - self.last < 1.0 / self.hz:
            return
        self.last = t
        first = arms[0]
        if self.pub is None:
            self.pub = first.node.create_publisher(first.String, "/fabflow/pods/poses", 10)
            log(f"[통합] Pod 위치 발행 /fabflow/pods/poses {self.hz:g} Hz")
        tc = first.tool_controller
        ids = tc.stockers.pod_ids if tc and tc.stockers else {}
        hidden = tc.hidden if tc else ()
        cycle_ids = {c.asset: c.pod for c in tc.cycles.values()} if tc else {}
        held = {}
        for arm in arms:
            name = str(arm.amr).strip("/").split("/")[-1]
            held.update((n, (name, "rack")) for n in arm.rack)
            held.update((n, (name, "hand")) for n in arm.attached)
        pods = []
        for asset, obj in list(first.foups.items()):
            try:
                p, q = obj.get_world_pose()
            except Exception:
                continue
            holder, where = held.get(asset, (None, "scene"))
            pods.append({"id": ids.get(asset) or cycle_ids.get(asset) or asset, "asset": asset,
                         "position": [round(float(v), 4) for v in p],
                         "orientation": [round(float(q[1]), 5), round(float(q[2]), 5), round(float(q[3]), 5), round(float(q[0]), 5)],
                         "holder": holder, "where": where, "visible": asset not in hidden})
        self.pub.publish(first.String(data=json.dumps(
            {"stamp": round(t, 3), "frame_id": "world", "scene_id": tc.scene_id if tc else None, "pods": pods}, ensure_ascii=False)))
        self.sent += 1


POD_POSES = PodPosePublisher()


class ParkedPosePublisher:
    """충전소에 세워 둔 기물 로봇의 자리 · 방향을 밖으로 보냄 (12-17, 3D 관제 화면 요청). 운행 로봇(/amr_0N/odom)과 섞이지 않게 따로 보냄.
    토픽 /fabflow/parked/poses (std_msgs/String, JSON), 시뮬 시각 기준 FAB_PARKED_POSE_HZ(기본 1) Hz. 0 이면 끔. 세워 둔 로봇이 없으면 안 보냄.
      {"stamp": 시뮬 초, "frame_id": "world", "scene_id": Pod 토픽과 같은 값, "robots": [
         {"id": "parked_1" (고정), "charger": "c1"~"c4" | null, "prim": 장면 물체 경로,
          "position": [x, y, z] m (로봇 몸통 원점), "yaw": 세계 Z 축 기준 rad}]}
    물리 · 카메라 · 제어가 모두 꺼진 기물이라 자세는 실행 내내 같음. id 는 운행 로봇 이름(amr_N)과 겹치지 않음."""

    def __init__(self):
        self.hz = float(os.environ.get("FAB_PARKED_POSE_HZ", "1"))
        self.pub, self.last, self.sent = None, -1e9, 0

    def step(self, world, arms):
        first = arms[0] if arms else None
        if self.hz <= 0 or not PARKED_ROBOTS or first is None or getattr(first, "node", None) is None:
            return
        t = float(world.current_time)
        if t - self.last < 1.0 / self.hz:
            return
        self.last = t
        if self.pub is None:
            self.pub = first.node.create_publisher(first.String, "/fabflow/parked/poses", 10)
            log(f"[통합] 세워 둔 로봇 자세 발행 /fabflow/parked/poses {self.hz:g} Hz ({len(PARKED_ROBOTS)}대)")
        tc = getattr(first, "tool_controller", None)
        self.pub.publish(first.String(data=json.dumps(
            {"stamp": round(t, 3), "frame_id": "world", "scene_id": tc.scene_id if tc else None, "robots": PARKED_ROBOTS}, ensure_ascii=False)))
        self.sent += 1


PARKED_POSES = ParkedPosePublisher()


class FleetHook:
    """로봇 2대 이상: 로봇마다 ArmHook 하나. 팀 navigation_base 는 훅을 첫 로봇 것(controller · bridge)으로만 부르므로,
    둘째부터는 팀 PeerRobotIO(로봇 · controller · bridge 를 들고 있음)를 잡아 두었다가 같은 순서로 불러 줌.
    팀 프레임 순서(I/O -> 허가된 팔 작업 -> 물리 -> 고정 복원 -> post_physics)는 그대로, 둘째 로봇의 고정 복원도 팀 코드가 함"""
    supports_mecanum_work_permit = True
    supports_station_work_fixture = True
    supports_work_cycle_v5 = True

    def __init__(self):
        self.first = ArmHook()
        self.peers = None
        self.next_scene_heartbeat = 0.0

    def connect_peers(self, task):
        ALL_PEER_IO[:] = task.peer_io.values()
        self.peers = [(ArmHook(prim=spec["prim"], amr=spec["amr"], vdir=spec["vdir"]),
                       task.peer_io[spec["robot_id"]]) for spec in PEERS]
        if A.fab_tool_ports:
            arms = (self.first, *(arm for arm, _ in self.peers))
            for arm in arms:
                arm.fleet_arms = arms
                arm.foups = self.first.foups
                arm.port_assets = self.first.port_assets

    # 구간별 시간 (METER.lap): 팀 한 걸음 = prepare_frame -> [팀 입력 · 제어] -> step_frame -> [물리 world.step · 고정 복원] -> post_physics -> [그리기 · 발행 · 기록]
    # 구간별 함수 시간 (FAB_PROFILE=1, 2026-12-15): 어느 함수가 무거운지. 내 프로세스 안에서 cProfile 을 구간마다 켰다 끔
    # 결과: 실행 폴더의 profile_팀제어.txt · profile_물리.txt · profile_그리기.txt (20초마다 덮어씀). 켜면 느려지므로 측정 전용
    def prof(self, name):
        if not PROFILE:
            return
        import cProfile
        if not hasattr(self, "_pf"):
            self._pf, self._cur, self._pt = {}, None, time.time()
        if self._cur is not None:
            self._pf[self._cur].disable()
        self._cur = name
        if name is not None:
            self._pf.setdefault(name, cProfile.Profile()).enable()
        if time.time() - self._pt > 20:
            import io
            import pstats
            self._pt = time.time()
            for k, pr in self._pf.items():
                buf = io.StringIO()
                pstats.Stats(pr, stream=buf).sort_stats("tottime").print_stats(40)
                pr.dump_stats(str(Path(A.arm_log).parent / f"profile_{k}.prof"))
                (Path(A.arm_log).parent / f"profile_{k}.txt").write_text(buf.getvalue())

    def prepare_frame(self, world, task, controller, bridge):
        self.prof(None)
        if METER:
            METER.lap("그리기·발행·기록")
        self.prof("팔")
        if self.peers is None:
            self.connect_peers(task)
        self.first.prepare_frame(world, task, controller, bridge)
        for h, io in self.peers:
            h.tool_controller = self.first.tool_controller
            h.prepare_frame(world, _Body(io.robot), io.controller, io.bridge)
        if self.first.tool_controller:
            self.first.tool_controller.service(float(world.current_time))
        if AMR_CAMS and AMR_CAM is None and self.first.ready and all(h.ready for h, _ in self.peers):
            self.first.make_amr_cam(world)            # 타일: 손목 카메라가 모두 생긴 뒤에
        if METER:
            METER.lap("팔 처리")
        self.prof("팀제어")

    def step_frame(self, world, task, controller, bridge, now):
        self.prof(None)
        if METER:
            METER.lap("팀 입력·제어")
        self.prof("팔")
        if PEOPLE:
            PEOPLE.step(world, [self.first] + [h for h, _ in self.peers])
        keep = self.first.step_frame(world, task, controller, bridge, now)
        for h, io in self.peers:
            h.step_frame(world, _Body(io.robot), io.controller, io.bridge, now)
        if METER:
            METER.lap("팔 처리")
        self.prof("물리")
        return keep

    def post_physics(self, world, task, controller, bridge):
        self.prof(None)
        if METER:
            METER.lap("물리")
        self.prof("팔")
        if CARRY_LAZY:
            fr = sys._getframe(1).f_locals.get("frame")       # 팀 루프(NB.run)의 걸음 번호: frame % PUBLISH_STRIDE == 0 인 걸음 뒤에 그림
            RENDER_STEP[0] = True if fr is None else fr % NB.PUBLISH_STRIDE == 0
        if RENDER_NEED and not getattr(world, "_fab_render_gated", False):
            # 그리기를 필요한 장에만 (FAB_RENDER_NEED=1, 2026-12-16): 로봇 카메라는 10 Hz 로 읽는데 30 Hz 로 그리고 있었음 (세 장 중 두 장은 아무도 안 씀).
            # 팀 루프가 부르는 world.render() 를 감싸, 손목 카메라가 켜져 있거나 로봇 카메라가 이번 장을 읽을 차례일 때만 실제로 그림.
            # 위치 · 상태 발행(30 Hz)은 그대로. 어제 측정에서 '그리기 · 발행 · 기록' 24.7 ms 중 12.1 ms 가 이 호출(omni.kit.app.update)
            world._fab_render_gated = True
            _render, hooks, cnt = world.render, [self.first] + [h for h, _ in self.peers], [0, 0]

            def render_needed(*a_, **k_):
                cnt[0] += 1
                cam = AMR_CAM
                need = FOLLOW or any(getattr(h, "cam_on", True) and getattr(h, "rp", None) is not None for h in hooks) \
                    or (cnt[0] % 3 == 0 if cam is None else (cam.k - 1) % max(1, cam.every) == 0)
                if need:
                    cnt[1] += 1
                    return _render(*a_, **k_)
                if cnt[0] % 3000 == 0:
                    log(f"[통합] 그리기 건너뛰기: {cnt[0]} 장 중 {cnt[1]} 장만 그림")

            world.render = render_needed
        self.first.post_physics(world, task, controller, bridge)
        for h, io in self.peers:
            h.post_physics(world, _Body(io.robot), io.controller, io.bridge)
        if self.first.tool_controller:
            self.first.tool_controller.apply_scene(float(world.current_time))
            now = time.monotonic()
            if now >= self.next_scene_heartbeat:
                self.first.recovery_scene_pub.publish(self.first.String(data=self.first.tool_controller.scene_id))
                self.next_scene_heartbeat = now + 0.25
        POD_POSES.step(world, [self.first] + [h for h, _ in self.peers])
        PARKED_POSES.step(world, [self.first] + [h for h, _ in self.peers])
        if METER:
            METER.lap("팔 처리")
        self.prof("그리기")

    def __call__(self, world, task, controller, bridge):
        raise RuntimeError("2대 실행은 메카넘(prepare_frame / step_frame / post_physics)만 지원")


if __name__ == "__main__":
    NB.run(step_hook=FleetHook() if PEERS or A.fab_tool_ports else ArmHook())
