"""2차 통합 메인: AMR 여러 대(기본 2대), 로봇마다 팔 실행기(ArmHook) 하나씩. 희범 1차 통합(isaacpjt/scenarios/integration_1st/isaac/integrated_main.py)의 복사본.

  1차와 다른 점 (원본은 안 고침):
    - --robots "amr_01:/World/FABMOVER_01:amr_1:VISION_DIR_1,amr_02:/World/FABMOVER_02:amr_2:VISION_DIR_2"
      (팀 실행기 이름 : Isaac 프림 : 팔·관제 이름 : 비전 요청 폴더) — 로봇마다 /fabflow/<팔 이름>/arm/cmd · status
    - 정차 계획 입력(Station)은 로봇들이 같이 씀 (같은 장면·같은 Pod). 카메라·팔·브레이크·랙 운반은 로봇마다
    - 경로: 저장소 안 (계획 입력 src/manipulation/arm_planner/runs/stations, 팔 모듈, 비전 모듈, 1차 통합 장면 모듈)
    - 주행은 팀 navigation_base 그대로 (바퀴 물리, 첫 로봇 + test_robot_peers), Nav2 자리는 fbr_nav

--- 아래는 1차 설명 ---
메인(통합): 팀 바퀴 물리 주행 런타임 + 내 팔 실행기 (한 Isaac 프로세스)

  기존 navigation_base.py의 단일 L6 루프를 사용. v5에서는 I/O·guarded 작업·postphysics 동기화를 분리
    - 팀: 장면(fab_practice_fabmover.usda), 바퀴 물리, ROS Bridge(/clock · odom · TF · cmd_vel) — 바퀴만 명령
    - 나(ArmHook): 매 물리 프레임 한 번 불림. 팔 관절 · 그리퍼 · 카메라 · Pod 붙이기 · 랙 Pod 운반
  팔 명령은 std_msgs/String(JSON):  /fabflow/{amr}/arm/cmd -> /fabflow/{amr}/arm/status  (load_server.py 가 LoadPods 로 감쌈)

  좌표: 정차 위치마다 미리 만든 계획 입력(runs/stations/<정차>.pkl)과 격자는 '명목 정차 자세' 기준.
    실제로 선 자세와의 차이 Δ = T(명목 팔 받침) · T(실제 팔 받침)^-1 로 Pod 추정을 명목 좌표로 옮겨 계획 -> 관절 궤적은 그대로 씀
    (차체에 붙은 랙 · 팔은 같이 움직이므로 정확, 바닥에 고정된 장비 · 스토커 충돌 상자만 Δ 만큼 어긋남 — 도킹 오차 15 mm 이내)

  실행은 tools/run_integrated_trial.py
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
ap.add_argument("--workers", type=int, default=0, help="작업자 수 (fbr_nav sim/workers.py 규칙 모델: 걷기↔점검, 10 %% 부주의)")
ap.add_argument("--worker-seed", type=int, default=1)
ap.add_argument("--worker-block-prob", type=float, default=None, help="작업자가 정차칸 앞을 막고 머물 확률 (규칙 모델 기본 0.15)")
ap.add_argument("--run-dir", type=Path)
ap.add_argument("--grip-margin", type=float, default=None, help="계획 그리퍼 ~ 주변 여유 m (희범 기본 0.008). 연속 2회차 tool3 에서 그리퍼가 옆 포트 받침과 7 mm (2026-12-14)")
ap.add_argument("--robots", required=True, help="팀이름:프림:팔이름:비전폴더, 쉼표로 여러 대")
ap.add_argument("--method", default="H2G:yolo11s_pose")
ap.add_argument("--fab-tool-ports", type=Path, help="실습 장면의 투입·배출 팔 바인딩 JSON (팀 #41 관제 공정 연동; 2차 통합 4대 실행에선 안 씀)")
ap.add_argument("--arm-log", required=True)
ap.add_argument("--v-line", type=float, default=0.20)
ap.add_argument("--shots", type=int, default=3)
ap.add_argument("--shot-poses", default="", help="json {정차: {칸: 관절값(rad)}}: 이 칸은 여기서 찍고, 비전 뒤 원래 관찰 자세로 옮겨 집음 (IO1 YOLO 깊이 오차, 2026-12-13)")
ap.add_argument("--slot-check", action="store_true", help="하역 전에 포트 · 칸을 찍어 빈 칸 AI(slot_v1)로 비었는지 확인")
ap.add_argument("--survey", default="", help="json {station, tgt, poses:[{q, back, az, el}]}: 첫 적재 전에 이 자세들로 옮겨 찍어 저장 (관찰 자세 고르기 · 데이터 수집)")
ap.add_argument("--arm-cam-always", action="store_true", help="팔 손목 카메라를 항상 렌더 (옛 동작). 기본: 사진 찍는 팔 작업 때만 켬")
ap.add_argument("--nav-cams", default="320x180@10", help="주행 깊이 카메라(앞뒤 중앙 2개/대: camera_front · camera_rear) 발행 해상도@Hz, off 면 안 그림")
ap.add_argument("--no-sensor-power", action="store_true", help="센서 전원 관리 끔 (모든 센서 항상 렌더)")
ap.add_argument("--team-root", type=Path, default=Path(__file__).resolve().parents[4])   # 이 저장소
A, _ = ap.parse_known_args()
os.environ["FAB_INSERT"] = "center"
REPO = Path(__file__).resolve().parents[4]
SEMI = REPO / "src/manipulation/arm_planner"           # 계획 입력 runs/stations/*.pkl 기준 폴더
sys.path.insert(0, str(A.team_root / "src/navigation/tests"))
import navigation_base as NB  # noqa: E402  (여기서 SimulationApp 생성 · 팀 인자 해석)

# 1차는 한 폴더(semi_fab/isaac)에 있던 모듈이 저장소에서는 셋으로 나뉨 (__init__.py 없는 이름공간 꾸러미라 합쳐짐)
for _p in (REPO / "isaacpjt/scenarios/integration_1st/isaac",       # tasks · common.materials · fab_data
           REPO / "src/manipulation/arm_planner/isaac",              # common.fabmover2 · controllers.rack_shelf/template/load_executor
           REPO / "src/vision/pod_vision/isaac",                     # controllers.vision_loop_controller
           REPO / "src/manipulation/arm_planner/tools"):             # grasp_tolerance
    sys.path.insert(0, str(_p))
if A.fab_tool_ports and not NB.SCENE.get("environment"):
    ap.error("공정 연동에는 확인된 환경·지도 설정이 필요합니다.")
import numpy as np  # noqa: E402
import omni.replicator.core as rep  # noqa: E402
from isaacsim.core.prims import SingleXFormPrim, XFormPrim  # noqa: E402
from isaacsim.core.utils.stage import add_reference_to_stage  # noqa: E402
from isaacsim.core.utils.types import ArticulationAction  # noqa: E402
from pxr import UsdGeom, UsdPhysics  # noqa: E402

from common import fabmover2 as G  # noqa: E402
import controllers.rack_shelf_controller as RC  # noqa: E402
from controllers.load_executor_controller import LoadExecutorController  # noqa: E402
from controllers.rack_shelf_controller import PlanError, RackShelfController, Segment  # noqa: E402
from controllers.template_pick_controller import TemplateGrid, shell_controller  # noqa: E402
from controllers.vision_loop_controller import D_CV, T_of, VisionLoopController  # noqa: E402
from tasks.practice_sector_task import FOUP_USD  # noqa: E402  비전이 학습한 Pod(foup_custom). nnfc 의 foup_200 을 쓰면 IO1 만 모양이 달라 YOLO 가 6 % 멀게 봄 (2026-12-13 run4~8)
if A.grip_margin is not None:
    RC.MARGIN_GRIP = A.grip_margin                      # 모듈 전역을 부를 때마다 읽음 (rack_shelf_controller.py:278)

ROBOTS = []          # [(팀 이름, 프림, 팔 이름, 비전 폴더)]
for _r in A.robots.split(","):
    _rid, _prim, _amr, _vd = _r.split(":")
    ROBOTS.append((_rid, _prim, _amr, _vd))
GEM_SUB = "Manipulator/links/gripper_fixed/gemini2_mount/Gemini2/Orbbec_Gemini2/camera_rgb/camera_rgb/Stream_rgb"
W_IMG, H_IMG = 960, 536
K = [[W_IMG * 2.97 / 5.539, 0, W_IMG / 2], [0, W_IMG * 2.97 / 5.539, H_IMG / 2], [0, 0, 1]]
RC.MARGIN_SELF = 0.010
STATIONS = json.loads(Path(A.arm_stations).read_text(encoding="utf-8"))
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


class FromQ(RackShelfController):
    Q0 = None

    def _home_sols(self):
        return [np.asarray(FromQ.Q0, float)]


class Transit(RackShelfController):
    Q0 = Q1 = None

    def _plan_all(self):
        self.q_start = np.asarray(Transit.Q0, float)
        self.segments = self._transit(self.q_start, np.asarray(Transit.Q1, float), G.Q_INSERT,
                                      self._ctx(None, self.foups0, False, 1), "팔 이동")


# ================= 장면 준비 (물리 시작 전, 팀 prepare_stage 뒤에) =================
_orig_prepare = NB.PracticeTask.prepare_stage


def empty_names():
    """시작 때 비워 둘 자리(하역 목적지) 전체. 선반은 칸마다 정차가 따로라 한 정차의 설정만 보면 다른 정차가 그 Pod 를 다시 만듦 (2026-12-14)"""
    return {n for cfg in STATIONS.values() for n in cfg.get("empty", [])}


def prepare_stage():
    stage = _orig_prepare()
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
                add_reference_to_stage(str(FOUP_USD), path)
            SingleXFormPrim(path, position=np.asarray(p, float) + [0, 0, 0.001], orientation=quat_yaw(y))
    links = []
    for _rid, ROBOT, _amr, _vd in ROBOTS:          # 로봇마다 (2차: 둘째 로봇은 팀 test_robot_peers 로 장면에 들어옴)
        MANIP = f"{ROBOT}/Manipulator"
        for s in ("S1", "S2", "S3", "S4"):
            for pth in (f"{ROBOT}/links/carrier_{s}", f"{ROBOT}/joints/{s}_VIRTUAL_TRANSPORT_LOCK"):
                if stage.GetPrimAtPath(pth).IsValid():
                    stage.GetPrimAtPath(pth).SetActive(False)
        links += [c.GetPath() for c in stage.GetPrimAtPath(f"{MANIP}/links").GetChildren()]
        far = ["gripper_fixed", "gripper_moving", "tool_adapter", "arm_wrist_3_link", "arm_wrist_2_link", "arm_wrist_1_link"]
        near = ["arm_base_link_inertia", "arm_shoulder_link", "arm_upper_arm_link", "arm_forearm_link"]
        for n in far:
            UsdPhysics.FilteredPairsAPI.Apply(stage.GetPrimAtPath(f"{MANIP}/links/{n}")).CreateFilteredPairsRel().SetTargets(
                [f"{MANIP}/links/{m}" for m in near] + [f"{ROBOT}/links/base_link"])
    for c in stage.GetPrimAtPath("/World/FOUPs").GetChildren():   # 붙인 Pod(kinematic)와 팔이 서로 밀지 않게 (fabmover_rack_task 와 같음)
        UsdPhysics.FilteredPairsAPI.Apply(c).CreateFilteredPairsRel().SetTargets(links)
    log(f"[통합] 장면 준비: 정차 {list(STATIONS)}")
    return stage


NB.PracticeTask.prepare_stage = staticmethod(prepare_stage)


# ================= 정차 위치 하나의 계획 입력 =================
class Station:
    def __init__(self, name, cfg):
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
        self.vc = VisionLoopController(ik, ROBOTS[0][3])     # 계산(관찰 자세·놓기 오차)만 씀. 비전 요청 폴더는 로봇마다 ArmHook.vdir
        self.shot_q = {k: np.asarray(v, float) for k, v in (json.load(open(A.shot_poses)).get(name, {}) if A.shot_poses else {}).items()}
        self.exe = LoadExecutorController(name, D["picks"], self.slots)
        log(f"[통합] {name}: 집을 자리 {D['picks']}, 격자 {sorted(self.templates)}")

    def obs_q(self, tgt, dst):
        for key in ((tgt, dst), *[k for k in self.templates if k[0] == tgt]):
            if key in self.templates:
                return np.array(self.templates[key].items[0][1].base.q_start, float)
        return self.vc.observe_q(self.nominal[tgt])


# ================= 팔 실행기 (매 물리 프레임 한 번) =================
SHARED_STATIONS = {}     # 정차 계획 입력: 로봇들이 같이 씀 (Pod 가 남아 있는지 exe.present 도 같이)
SHARED_FOUPS = {}        # 자리 이름(또는 Pod 이름) -> 그 자리에 있는 실제 Pod 프림. 로봇들이 같이 씀
                         # 2차: 하역한 포트를 다음에 다른 AMR 이 집을 수 있게 (관제는 포트 이름으로 집으라고 함, 연속 운전)


class ArmHook:
    supports_mecanum_work_permit = True
    supports_station_work_fixture = True
    supports_work_cycle_v5 = True

    def __init__(self, rid, prim, amr, vdir, primary):
        self.rid, self.ROBOT, self.amr, self.vdir, self.primary = rid, prim, amr, vdir, primary
        self.MANIP = f"{prim}/Manipulator"
        self.GEM_RGB = f"{prim}/{GEM_SUB}"
        self.ready = False
        self.mecanum=bool(getattr(NB,"MECANUM",False));self.pending_cycle_completion=None
        self.queue = []
        self.survey = json.load(open(A.survey)) if A.survey else None
        self.job = None
        self.stations = {}
        self.tool_controller = None
        self.port_assets = {}
        self.rack = {}            # FOUP 이름 -> 차체 기준 변환 (랙에 실린 것은 차체를 따라감)
        self.slot_of = {}         # 랙에 실린 FOUP 이름 -> 랙 칸 (RACK_S4 …), 이 로봇 것
        self.attached = {}        # FOUP 이름 -> 손목 기준 변환

    # ---------- 처음 한 번 ----------
    def init(self, world, task, bridge):
        import rclpy  # noqa: F401
        from rclpy.node import Node
        from std_msgs.msg import String
        self.String = String
        self.world = world
        self.robot = task.robot if self.primary else task.peer_robots[self.rid]
        names = list(self.robot.dof_names)
        self.arm_idx = [names.index(n) for n in G.ARM_JOINTS]
        self.grip_idx = names.index(G.GRIP_JOINT)
        self.idx = np.array(self.arm_idx + [self.grip_idx])
        self.wheel_idx = [names.index(n) for n in NB.cfg["base"]["drive_joint_names"]]
        self.braked = False
        self.brake_pose = None
        self.dt = world.get_physics_dt()
        GEM_RGB, MANIP, ROBOT = self.GEM_RGB, self.MANIP, self.ROBOT
        rp = rep.create.render_product(GEM_RGB, (W_IMG, H_IMG))
        self.a_rgb = rep.AnnotatorRegistry.get_annotator("rgb")
        self.a_dep = rep.AnnotatorRegistry.get_annotator("distance_to_image_plane")
        self.a_rgb.attach(rp)
        self.a_dep.attach(rp)
        self.rp = rp                                              # 센서 전원 관리(sensor_power)가 켜고 끔
        stage = world.stage
        xc = UsdGeom.XformCache()
        M = np.array(xc.ComputeRelativeTransform(stage.GetPrimAtPath(GEM_RGB), stage.GetPrimAtPath(f"{MANIP}/links/gripper_fixed"))[0]).T
        self.T_gf_cam = T_of(M[:3, 3], M[:3, :3] / np.linalg.norm(M[:3, :3], axis=0))
        self.gfv = XFormPrim([f"{MANIP}/links/gripper_fixed"])
        self.wrist = SingleXFormPrim(f"{MANIP}/links/arm_wrist_3_link")
        self.inertia = SingleXFormPrim(f"{MANIP}/links/arm_base_link_inertia")
        self.base = SingleXFormPrim(f"{ROBOT}/links/base_link")      # 움직이는 차체 (ROBOT Xform 자체는 (0,0) 그대로)
        self.foups = SHARED_FOUPS
        EMPTY = empty_names()
        for st, cfg in STATIONS.items():
            if st not in SHARED_STATIONS:
                SHARED_STATIONS[st] = Station(st, cfg)
            self.stations[st] = SHARED_STATIONS[st]
            for n in self.stations[st].D["foups"]:
                if n not in EMPTY:
                    self.foups[n] = SingleXFormPrim(f"/World/FOUPs/{n}")
            S = self.stations[st]
            if self.primary:
                S.exe.present = [n for n in S.exe.present if n not in EMPTY]
        self.node = Node(f"{self.amr}_arm_executor", namespace="/fabflow")
        self.pub = self.node.create_publisher(String, f"{self.amr}/arm/status", 10)
        self.node.create_subscription(String, f"{self.amr}/arm/cmd", self.on_cmd, 10)
        # 주행 팔 자세: 팀 처음 자세 [180, -100, 70, -100, -90, 0] 는 장비 앞 후진 도킹 때 그리퍼 끝이 LP0 Pod 위에 걸림
        # (장비 점검 EOX10 · DOX10 '끝 자세가 닿음', 2026-12-13) -> 어깨만 125° 로: 스토커 · 장비 4곳 모두 안 닿고 그리퍼 끝이 차체 폭 안
        if self.mecanum:
            agreed=bridge.travel_posture
            self.travel_pose_confirmed=agreed is not None
            self.q_drive=np.asarray(agreed[1] if agreed else NB.cfg['arm']['travel_candidate_rad'],float)
            # No unguarded initial arm jump. Mismatched initial posture remains blocked.
        else:
            self.q_drive = np.radians([125.0, -100.0, 70.1, -100.0, -90.0, 0.0])
            self.apply(self.q_drive, G.Q_INSERT)  # preserved differential startup only
        self.last_S = None
        if A.fab_tool_ports:
            from fab_tool_cycle import ToolController
            from fab_stocker_inventory import StockerScene
            # 정차 계획에 없는 FOUP도 배출 포트를 막을 수 있으므로 현재 장면에서 함께 추적합니다.
            for prim in stage.GetPrimAtPath("/World/FOUPs").GetChildren():
                name = prim.GetName()
                if name not in self.foups and UsdGeom.Xformable(prim):
                    self.foups[name] = SingleXFormPrim(str(prim.GetPath()))
            self.port_assets = {name: name for station in self.stations.values()
                                for name in station.exe.present}
            stockers = StockerScene(self, FOUP_USD, self.MANIP)
            self.tool_controller = ToolController(self, A.fab_tool_ports, log, stockers)
        if self.tool_controller:
            from std_msgs.msg import Bool
            self.Bool = Bool
            support_topic = f"/{NB.trial_profile['robot_id']}/payload_supported"
            if self.node.get_publishers_info_by_topic(support_topic):
                raise ValueError("payload_supported already has an owner")
            self.payload_pub = self.node.create_publisher(Bool, support_topic, 10)
        self.ready = True
        log(f"[통합] 주행 팔 자세 {np.round(np.degrees(self.q_drive), 1).tolist()}")
        log(f"[통합] {self.rid} 팔 실행기 준비: 명령 /fabflow/{self.amr}/arm/cmd, 비전 {A.method} ({self.vdir})")

    def on_cmd(self, msg):
        try:
            self.queue.append(json.loads(msg.data))
        except ValueError:
            log(f"[통합] 명령 해석 실패 {msg.data[:80]}")

    def send(self, cid, **kw):
        self.pub.publish(self.String(data=json.dumps({"id": cid, **kw}, ensure_ascii=False)))

    # ---------- 공통 ----------
    def payload_is_supported(self):
        """Check carried Pod transforms against authored rack-relative placement, not success messages."""
        if self.attached:
            return False
        base = T_pose(*self.base.get_world_pose())
        for name, relative in self.rack.items():
            prim = self.world.stage.GetPrimAtPath(f"/World/FOUPs/{name}")
            if not prim.IsValid() or not prim.IsActive() or name not in self.foups:
                return False
            expected = base @ relative
            actual = T_pose(*self.foups[name].get_world_pose())
            if not np.isfinite(actual).all() or not np.isfinite(expected).all():
                return False
            rotation = expected[:3, :3].T @ actual[:3, :3]
            angle = np.arccos(np.clip((np.trace(rotation) - 1.) / 2., -1., 1.))
            if np.linalg.norm(actual[:3, 3] - expected[:3, 3]) > .005 or angle > .02:
                return False
        return True

    def pod_is_stowed(self):
        return not self.attached and bool(np.max(np.abs(self.arm_q() - self.q_drive)) <= np.radians(.5))

    def arm_q(self):
        return np.asarray(self.robot.get_joint_positions(), float)[self.arm_idx]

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
            B = T_pose(*self.base.get_world_pose())
            dt = 0. if self.mecanum else self.dt  # v5 sync uses post-physics body pose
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
        if self.mecanum:return  # asset runtime owns wheel restraint and work fixture
        if bool(on) != self.braked:
            self.braked = bool(on)
            self.brake_pose = self.robot.get_world_pose() if on else None
            log(f"[통합] 브레이크 {'걸음' if on else '풂'}")

    def hold_base(self):
        if self.mecanum:return  # captured root pose is never used by the v5 path
        if not self.braked:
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
        path = self.foups[n].prim_path if n in self.foups else f"/World/FOUPs/{n}"     # 자리 이름이면 실제 Pod 프림
        UsdPhysics.RigidBodyAPI(self.world.stage.GetPrimAtPath(path)).CreateKinematicEnabledAttr().Set(bool(on))

    def delta(self, S):
        """세계 -> 명목 좌표 (이번 정차에서 한 번)"""
        return S.T_base0 @ np.linalg.inv(T_pose(*self.inertia.get_world_pose()))

    def others(self, S, Dl, skip=None):
        """계획이 피할 다른 Pod (명목 좌표): 아직 자리에 있는 것 + 랙에 실린 것"""
        out = {}
        keys = (self.port_assets.get(port, port) for port in S.D["foups"]) if self.tool_controller else S.D["foups"]
        near = [n for n in keys if n in self.foups and n not in self.attached]     # 이 정차 주변의 모든 Pod (선반 옆 칸 포함: 집을 자리가 한 칸뿐인 선반 정차에서 옆 칸 Pod 를 빼먹음, 2026-12-14)
        for n in dict.fromkeys(list(S.exe.present) + near + list(self.rack)):
            if n == skip or n not in self.foups or (self.tool_controller and n in self.tool_controller.hidden):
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
        th.start()
        box["th"] = th
        return box

    def require_work_guard(self):
        if self.mecanum and not (self.runtime.arm_step_active and self.runtime.work_cycle_active and self.runtime.io.arm):
            raise RuntimeError('arm/FOUP update outside execute_arm_step')

    def prepare_frame(self,world,task,controller,bridge):
        """Always service I/O; no arm writes and no idle auto-release here."""
        if bridge is None or not world.is_playing():return
        self.adapter=controller.runtime_adapter;self.runtime=self.adapter.runtime;self.bridge=bridge
        if not self.ready:self.init(world,task,bridge)
        import rclpy
        rclpy.spin_once(self.node,timeout_sec=0.)
        if bridge.travel_posture is not None:
            self.q_drive=np.asarray(bridge.travel_posture[1],float);self.travel_pose_confirmed=True
        if self.tool_controller:
            self.tool_controller.service(float(world.current_time))
            # Simulation rack readback; not a force/contact measurement on physical hardware.
            supported = self.payload_is_supported()
            bridge.payload(self.Bool(data=supported))
            self.payload_pub.publish(self.Bool(data=supported))
        active=self.job or self.pending_cycle_completion
        if active and time.time()-getattr(self,'beat',0)>5.:
            self.beat=time.time();self.send(active['cid'],alive=active.get('stage','waiting_stow_and_support'))
        elif self.queue and time.time()-getattr(self,'beat',0)>5.:
            self.beat=time.time();self.send(self.queue[0].get('id',''),alive='waiting_work_permission_or_travel_pose_agreement')

    def step_frame(self,world,task,controller,bridge,now):
        """Every existing command/phase uses the asset's same current-frame guard."""
        if not self.ready or not self.travel_pose_confirmed or not bridge.arm_work_permitted(now):return
        unit=self.runtime
        if self.job is None and self.queue and self.pending_cycle_completion is None:
            if not unit.work_cycle_active:self.adapter.begin_work_cycle(now,bridge)
            command=self.queue.pop(0)
            self.adapter.execute_arm_step('command:'+str(command.get('op','unknown')),lambda:self.start(command),now,bridge)
        if self.job is not None:
            phase=str(self.job.get('op','work'))+':'+str(self.job.get('stage','unknown'))
            self.adapter.execute_arm_step(phase,self.step,now,bridge)
        if self.pending_cycle_completion is not None:
            # Success of a stow trajectory is not measured stillness/support.
            observation=unit.read_observation()
            supported=bridge.current_payload_feedback() is True and not self.attached
            if (not self.queue and self.job is None and observation.arm_stowed and not observation.arm_active and supported):
                unit.payload_supported=True
                self.adapter.complete_work_cycle(now,bridge)
                pending=self.pending_cycle_completion;self.pending_cycle_completion=None
                if self.tool_controller:
                    pending['result']['travel_posture'] = True
                self.reply(pending['cid'],**pending['result'])

    def post_physics(self,world,task,controller,bridge):
        """Run after root fixture restore, before sensor/TF/render. No arm update."""
        if not self.ready:return
        self.carry_rack()
        if self.attached:
            wrist=T_pose(*self.wrist.get_world_pose())
            for name,relative in self.attached.items():
                target=wrist@relative;self.foups[name].set_world_pose(target[:3,3],G.R_to_quat(target[:3,:3]))

        if self.tool_controller:
            self.tool_controller.apply_scene(float(world.current_time))

    # ---------- 매 프레임 ----------
    def __call__(self, world, task, controller, bridge):
        if self.mecanum:raise RuntimeError("v5 hook requires prepare_frame/step_frame/post_physics lifecycle")
        if not self.ready:
            if bridge is None or not world.is_playing():
                return None
            self.init(world, task, bridge)
        import rclpy
        rclpy.spin_once(self.node, timeout_sec=0.0)
        if not world.is_playing():
            return None
        self.hold_base()
        self.carry_rack()
        if self.job is None and self.queue:
            self.brake(True)
            self.start(self.queue.pop(0))
        elif self.job is None and self.braked and not self.tool_controller and time.time() - getattr(self, "idle_since", time.time()) > 30:
            self.brake(False)                        # 명령이 30 s 없으면 (접기 명령을 못 받은 경우) 풂
        if self.job is not None and time.time() - getattr(self, "beat", 0) > 5.0:   # 작업 중 살아 있음 (load_server 무응답 판정용)
            self.beat = time.time()
            self.send(self.job["cid"], alive=self.job.get("stage", ""))
        if self.job is not None:
            try:
                self.step()
            except Exception as e:  # noqa: BLE001  — 실행기는 계속 살아 있어야 함
                log(f"[통합] 실행기 오류 {type(e).__name__}: {e}")
                self.finish(ok=False, reason=f"실행기 오류 {type(e).__name__}: {str(e)[:120]}")
        if self.tool_controller:
            self.tool_controller.tick(float(world.current_time))
        self.hold_base()                              # 팔 관절을 넣은 뒤에도 한 번 더 (이번 물리 프레임에 들어가게)
        return None

    # ---------- 명령 시작 ----------
    def start(self, cmd):
        self.require_work_guard()
        cid = cmd.get("id", "")
        log(f"[통합] 명령 {cmd}")
        op = cmd.get("op")
        if op == "load_one" and self.survey and cmd.get("station") == self.survey["station"]:
            sv, self.survey = self.survey, None                 # 한 번만: 조사 먼저, 적재 명령은 다시 큐 앞에
            self.queue.insert(0, cmd)
            self.job = dict(cid=f"survey_{sv['station']}", op="survey", S=self.stations[sv["station"]], tgt=sv["tgt"], poses=sv["poses"],
                            i=0, q_goal=np.asarray(sv["poses"][0]["q"], float), stage="plan_move", info={}, saved=0)
            log(f"[통합] 관찰 자세 조사 {sv['tgt']}: {len(sv['poses'])}개")
            return
        if op == "stow":
            self.job = dict(cid=cid, op="stow", stage="plan_move", q_goal=self.q_drive.copy(), S=None, info={})
            return
        S = self.stations.get(cmd.get("station")) or (next(iter(self.stations.values())) if not cmd.get("station") else None)
        if S is None:
            return self.reply(cid, ok=False, reason=f"모르는 정차 위치 {cmd.get('station')}")
        if op == "unload_one":
            return self.start_unload(cid, S, cmd)
        why = S.exe.check(dict(cmd, station=S.name))
        # 랙 칸 찬 상태는 로봇 것 (정차 계획 입력을 로봇들이 같이 쓰므로 정차별 exe.rack 은 이 로봇 랙으로 맞춤).
        # 1차는 정차마다 exe.rack 이 남아 같은 정차에서 두 번째 적재가 '랙 빈 칸 없음' (2026-12-14 연속 운전)
        S.exe.rack = {slot: n for n, slot in self.slot_of.items()}
        source_port = S.exe.choose_pick(cmd.get("pod", "")) if not self.tool_controller else cmd.get("pod", "")
        tgt = source_port if not self.tool_controller else self.port_assets.get(source_port)
        dst = S.exe.choose_slot(cmd.get("slot", ""))
        if self.tool_controller and (source_port not in S.D["picks"] or tgt in self.rack or tgt in self.attached):
            tgt = None
        if why or tgt is None or dst is None:
            return self.reply(cid, ok=False, reason=why or ("집을 Pod 없음" if tgt is None else "랙 빈 칸 없음"))
        Dl = self.delta(S)
        Ti = T_pose(*self.inertia.get_world_pose())          # 정차 오차 = 팔 받침 위치 · 방향 차이 (Δ 의 이동 성분은 세계 원점 기준이라 그대로 쓰면 커 보임)
        info = dict(pick=tgt, slot=S.exe.short(dst), base_err_mm=round(1000 * float(np.linalg.norm(Ti[:2, 3] - S.T_base0[:2, 3])), 1),
                    base_err_deg=round(float(np.degrees((yaw_of(Ti) - yaw_of(S.T_base0) + np.pi) % (2 * np.pi) - np.pi)), 2))
        for n in (S.exe.present if not self.tool_controller else ()):  # 진단: Pod 가 명목 자리에서 밀렸는지 (EOX10 점검 '끝 자세가 닿음', 2026-12-13)
            M = Dl @ T_pose(*self.foups[n].get_world_pose())
            P0, y0 = S.nominal[n]
            log(f"[통합] Pod {n} 명목 대비 {1000 * np.linalg.norm(M[:3, 3] - np.asarray(P0)):.1f} mm, "
                f"yaw {np.degrees((yaw_of(M) - y0 + np.pi) % (2 * np.pi) - np.pi):+.1f}°, 높이 {1000 * (M[2, 3] - P0[2]):+.1f} mm")
        q_obs = S.obs_q(source_port, dst)
        q_shot = S.shot_q.get(source_port, q_obs)
        if source_port in S.shot_q:
            info["shot_pose"] = "따로"
        self.last_S = S
        self.job = dict(cid=cid, op="load", S=S, tgt=tgt, source_port=source_port, dst=dst, pod=cmd.get("pod", ""), Dl=Dl, q_obs=q_obs, q_shot=q_shot, q_goal=q_shot,
                        stage="plan_move", shot=0, info=info, t0=time.time(), picked=False, placed=None)
        self.send(cid, phase="관찰", **info)
        log(f"[통합] {tgt} -> {dst}, 정차 오차 {info['base_err_mm']} mm {info['base_err_deg']}°")
        bp, bq = self.base.get_world_pose()
        ip, iq = self.inertia.get_world_pose()
        Ri = G.quat_to_R(iq)
        log(f"[통합] 차체 {np.round(bp, 4).tolist()} yaw {np.degrees(yaw_of(T_pose(bp, bq))):.2f}°, 팔 받침 {np.round(ip, 4).tolist()} "
            f"(명목 {np.round(S.D['base'][0], 4).tolist()}), 팔 받침 기울기 roll {np.degrees(np.arctan2(Ri[2, 1], Ri[2, 2])):.2f}° "
            f"pitch {np.degrees(-np.arcsin(np.clip(Ri[2, 0], -1, 1))):.2f}°, 차체 기준 팔 받침 {np.round((np.linalg.inv(T_pose(bp, bq)) @ np.append(ip, 1))[:3], 4).tolist()}")

    # ---------- 하역: 랙에 실린 Pod -> 정차 위치의 빈 포트 ----------
    def empty_ports(self, S, Dl):
        """명목 자리에 Pod 가 없는 포트 (S.D['picks'] = 그 정차의 포트 · 칸 이름)"""
        hidden = self.tool_controller.hidden if self.tool_controller else ()
        occ = [Dl @ T_pose(*obj.get_world_pose()) for name, obj in self.foups.items()
               if name not in self.attached and name not in hidden]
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
        if self.tool_controller and (not port or port not in empty):
            return self.reply(cid, ok=False, reason=f"지정 포트 {port} 가 비어 있지 않거나 없습니다.")
        if A.slot_check and not cmd.get("_checked"):
            # 자리 확인을 켜면 시뮬 정답(empty_ports)이 아니라 AI 가 판정: 요청한 칸부터, '차 있음'이면 다음 칸 (cmd['_occ'] = AI 가 차 있다고 한 칸)
            occ = cmd.get("_occ", [])
            choices = [port] if self.tool_controller else ([port] if port else []) + [x for x in S.D["picks"] if x != port]
            cand = [x for x in choices if x not in occ and x in S.nominal
                    and (self.tool_controller or any(k[0] == x for k in S.templates))]
            if not cand:
                return self.reply(cid, ok=False, reason=f"빈 칸 AI: 놓을 빈 칸 없음 (차 있음 {occ})", slot_ai_occupied=occ)
            port = cand[0]
        elif not cmd.get("_checked"):
            if port and port not in empty:
                return self.reply(cid, ok=False, reason=f"포트 {port} 가 비어 있지 않거나 없음 (빈 포트 {empty})")
            port = port or (empty[0] if empty else "")
            if not port:
                return self.reply(cid, ok=False, reason="빈 포트 없음")
        if A.slot_check and not cmd.get("_checked"):
            # 자리 확인: 그 칸의 관찰 자세로 가서 찍고 -> 빈 칸 AI -> 주행 자세로 돌아와 하역 (차 있으면 놓지 않고 보고)
            self.last_S = S
            self.job = dict(cid=cid, op="slotcheck", S=S, port=port, cmd=dict(cmd), Dl=Dl, q_goal=S.obs_q(port, "RACK_S4"), stage="plan_move",
                            info={}, t0=time.time())
            self.send(cid, phase="자리 확인", port=port)
            log(f"[통합] 자리 확인 {port}: 관찰 자세로 이동")
            return
        Tw = T_pose(*self.foups[pod].get_world_pose())
        Tn = Dl @ Tw
        foups = {**{n: v for n, v in self.others(S, Dl, skip=pod).items()}, pod: (Tn[:3, 3].copy(), yaw_of(Tn))}
        dst = S.nominal[port]
        q0 = self.arm_q()
        info = dict(unload=pod, port=port)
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
            log(f"[통합] 하역 {pod}({rk}, 칸 대비 {off_mm:.1f} mm) -> {port}: 미리 만든 계획 {pre['total_T']:.1f} s")
            return
        info.update(plan="현장 계획", rack=rk, rack_off_mm=round(off_mm, 1))

        def plan(q0=q0, foups=foups, pod=pod, port=port, dst=dst):
            FromQ.Q0 = q0
            last = None
            for seed in range(3):
                try:
                    return FromQ(S.ik, [(pod, port, dst)], foups, S.obst, S.arm_obst, S.home, log=lambda *a: None, seed=seed)
                except PlanError as e:
                    last = e
            raise last
        self.last_S = S
        self.job = dict(cid=cid, op="unload", S=S, tgt=pod, port=port, Dl=Dl, est_w=Tw, box=self.thread(plan), stage="wait_plan",
                        info=info, t0=time.time(), picked=False, placed=None)
        self.send(cid, phase="계획", **info)
        log(f"[통합] 하역 {pod} -> {port} (빈 포트 {empty}), 계획 시작")

    def judge_unload(self):
        j, S = self.job, self.job["S"]
        Tn = j["Dl"] @ T_pose(*self.foups[j["tgt"]].get_world_pose())
        dxy, dz, dyaw = S.vc.place_error(Tn[:3, 3], Tn[:3, :3], S.nominal[j["port"]])
        ok = j["placed"] is not None and dxy <= 15.0 and abs(dyaw) <= 2.0
        j["info"].update(place_mm=round(dxy, 1), place_z_mm=round(dz, 1), place_deg=round(dyaw, 2))
        if ok and self.tool_controller:
            port, asset = j["port"], j["tgt"]
            self.port_assets[port] = asset
            self.tool_controller.remember_unload(S.name, port, asset)
            for station in self.stations.values():
                station.exe.rack = {slot: pod for slot, pod in station.exe.rack.items() if pod != asset}
        self.finish(ok=ok, reason="" if ok else ("못 놓음" if j["placed"] is None else f"놓은 오차 {dxy:.1f} mm {dyaw:.1f}°"))

    def reply(self, cid, **r):
        self.idle_since = time.time()
        self.send(cid, done=True, **r)
        log(f"[통합] 결과 {cid}: {r}")

    def finish(self, **r):
        j, self.job = self.job, None
        self.idle_since = time.time()
        if j.get("op") == "stow":
            if r.get("ok") or not self.tool_controller:
                self.brake(False)
            # 통합 운전에서는 대체 HOME 자세가 아니라 실제 주행 자세가 확인된 경우에만 출발 신호를 보냅니다.
            if self.tool_controller and not self.mecanum:
                r["travel_posture"] = bool(r.get("ok") and self.pod_is_stowed())
        out = dict(j["info"], **r)
        if j.get("op") == "unload" and r.get("ok") and j.get("port") and j["tgt"] in self.foups:
            S, port = j["S"], j["port"]                 # 내린 포트 = 이제 집을 수 있는 자리 (그 자리 이름 -> 내린 Pod 프림)
            self.foups[port] = self.foups[j["tgt"]]
            if port not in S.exe.present:
                S.exe.present.append(port)
            log(f"[통합] {port} 에 {self.foups[port].prim_path} 있음 (다음 적재 가능)")
        if j.get("t0"):
            out["seconds"] = round(time.time() - j["t0"], 1)
        if self.mecanum and j.get('op')=='stow' and r.get('ok') is True:
            self.pending_cycle_completion=dict(cid=j['cid'],result=out,stage='waiting_measured_stow_and_support')
        else:self.reply(j["cid"], **out)

    # ---------- 단계 ----------
    def step(self):
        self.require_work_guard()
        j = self.job
        S = j["S"]
        st = j["stage"]
        if st == "plan_move":                                  # 빈손 관절 이동 계획 (스레드)
            q0 = self.arm_q()
            if np.abs(q0 - j["q_goal"]).max() < np.radians(0.5):
                j["stage"] = "after_move"
                return
            SS = S or self.last_S or next(iter(self.stations.values()))
            others = self.others(SS, self.delta(SS))

            def plan(q0=q0, qg=j["q_goal"], others=others, SS=SS):
                Transit.Q0, Transit.Q1 = q0, qg
                return Transit(SS.ik, [], others, SS.obst, SS.arm_obst, SS.home, log=lambda *a: None)
            j["box"], j["stage"] = self.thread(plan), "wait_move_plan"
        elif st == "wait_move_plan":
            b = j["box"]
            if b["th"].is_alive():
                return
            if "ok" not in b:
                if j["op"] == "survey":                                   # 못 가는 자세는 건너뜀
                    log(f"[통합] 조사 자세 {j['i']} 계획 실패, 건너뜀")
                    j["i"] += 1
                    if j["i"] >= len(j["poses"]):
                        self.job = None
                        self.idle_since = time.time()
                        return
                    j.update(q_goal=np.asarray(j["poses"][j["i"]]["q"], float), stage="plan_move")
                    return
                if j["op"] == "slotcheck":                                # 확인 자세로 못 가면 확인 없이 하역
                    log(f"[통합] 자리 확인 이동 계획 실패 -> 확인 없이 하역: {b.get('err', '')[:100]}")
                    return self.slot_done(j.get("slot") or dict(state="확인 못 함", why="이동 계획 실패"))
                if j.get("retake") and j["op"] == "load":                 # 다시 찍을 자세로 못 감 -> 그 자세는 건너뜀 (억지로 안 감)
                    log(f"[통합] 다시 찍기 자세 {j.get('retake_k')} 계획 실패 -> 건너뜀: {b.get('err', '')[:100]}")
                    if self.next_retake(j):
                        return
                    j.pop("retake_q", None)                                # 찍던 자세(q_shot)로 돌아가 끝냄
                    return self.finish(ok=False, reason=f"자세 없음 (다시 찍기 자세 모두 계획 실패, {j['shot']}번 찍음)")
                if j["op"] == "stow" and not self.tool_controller and not j.get("home_tried"):        # 주행 자세로 못 가면 내 대기 자세(HOME_Q)로
                    j.update(home_tried=True, q_goal=np.asarray(G.HOME_Q, float), stage="plan_move")
                    log(f"[통합] 주행 자세 계획 실패 -> 대기 자세로: {b.get('err', '')[:100]}")
                    return
                return self.finish(ok=False, reason=f"팔 이동 계획 실패 ({b.get('err', '')[:80]})")
            j["ctrl"], j["f"], j["stage"], j["live"] = b["ok"], 0, "play", None
            j["after_play"] = "after_move"
        elif st == "after_move":
            if j["op"] == "stow":
                ok = not self.tool_controller or self.pod_is_stowed()
                return self.finish(ok=ok, reason="" if ok else "주행 자세 또는 그리퍼 해제 미확인")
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
            if j["wait"] >= 12:
                self.survey_save()
        elif st == "shoot":                                     # 찍을 자세(다시 찍으면 손목 4° 씩)에서 몇 프레임 렌더 기다림
            q = j.get("retake_q", j["q_shot"]).copy()
            # 다시 찍기: 손목 +4° / -4° 자세로 계획기(Transit, 충돌 검사)로 옮겨 찍음 (poll_vision). 1차는 손목을 4° 씩
            # 순간 이동(충돌 검사 없음) -> s1 N0_L1_0 에서 +8° 그리퍼가 선반 N0 에 2 mm 파고듦 + 그 자세에서 접기 계획 실패
            # (연속 5·7회차). 같은 자세로 다시 찍으면 렌더가 같아 결과도 같음 (연속 9회차 5.3 mm 1.4° 세 번)
            self.apply(q, G.Q_INSERT)
            j["wait"] += 1
            if j["wait"] >= (8 if j["shot"] == 0 else 20):
                self.request_vision()
        elif st == "wait_vision":
            self.poll_vision()
        elif st == "slot_shoot":
            self.apply(j["q_goal"], G.Q_INSERT)
            j["wait"] += 1
            if j["wait"] >= 8:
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
            if j["wait"] >= 90:
                self.judge_unload() if j["op"] == "unload" else self.judge()

    # ---------- 자리 확인: 하역 전에 빈 칸 AI 로 포트 · 칸이 비었는지 (--slot-check) ----------
    def cam_ready(self):
        """손목 카메라를 켠 뒤 새 프레임이 나왔는지 (꺼 둔 동안의 옛 사진을 쓰지 않게)."""
        p = getattr(self, "power", None)
        return p is None or p.arm_ready(float(self.world.current_time))

    def slot_request(self):
        j, S = self.job, self.job["S"]
        if not self.cam_ready():
            return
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
        rid = f"{j['cid']}_slot_{j['port']}".replace(":", "_")
        d = Path(self.vdir)
        np.savez(d / f"part_{rid}.npz", rgb=bgr, depth_mm=dep_mm.astype(np.float16), K=np.asarray(K), prior=prior, method="slot")
        (d / f"part_{rid}.npz").rename(d / f"req_{rid}.npz")
        img_dir = Path(A.arm_log).parent / "arm_images"
        img_dir.mkdir(exist_ok=True)
        cv2.imwrite(str(img_dir / f"{rid}.jpg"), bgr)
        j.update(rid=rid, prior=prior, stage="slot_wait", t_req=time.time())

    def slot_poll(self):
        j = self.job
        f = Path(self.vdir) / f"res_{j['rid']}.json"
        if not f.exists():
            if time.time() - j["t_req"] > 60:
                j.update(slot=dict(state="확인 못 함", why="비전 서버 응답 없음"), back=True, q_goal=self.q_drive.copy(), stage="plan_move")
            return
        r = json.loads(f.read_text(encoding="utf-8"))   # Isaac 파이썬 기본 인코딩이 ascii 라 비전 결과(한글 이유)에서 깨짐 (2026-12-14)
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
            log(f"[통합] 자리 확인 사진 실패 {e}")
        log(f"[통합] 자리 확인 {j['port']}: AI {res} ({r.get('ms')} ms)")
        j.update(slot=res, back=True, q_goal=self.q_drive.copy(), stage="plan_move")

    def slot_done(self, res):
        j, self.job = self.job, None
        if res.get("state") == "occupied":                      # 차 있음 -> 놓지 않고 다음 칸 확인
            if self.tool_controller:
                return self.reply(j["cid"], ok=False, reason=f"지정 포트 {j['port']} 에 Pod 있음", slot_ai=res)
            log(f"[통합] 빈 칸 AI: {j['port']} 에 Pod 있음 (신뢰도 {res.get('conf')}) -> 다른 칸 확인")
            return self.start_unload(j["cid"], j["S"], dict(j["cmd"], port="", _occ=j["cmd"].get("_occ", []) + [j["port"]]))
        if res.get("state") != "empty" and res.get("truth") == "occupied":      # AI 가 판정 못 했고 실제로는 차 있음 (시뮬 안전장치)
            return self.reply(j["cid"], ok=False, reason=f"빈 칸 AI 가 {j['port']} 를 판정 못 함, 실제로는 차 있음", slot_ai=res)
        return self.start_unload(j["cid"], j["S"], dict(j["cmd"], _checked=True, port=j["port"], _slot_ai=res))

    # ---------- 관찰 자세 조사 (사진 · 깊이 · 정답 저장, 비전은 나중에 오프라인) ----------
    def survey_save(self):
        j, S = self.job, self.job["S"]
        if not self.cam_ready():
            return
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
            log(f"[통합] 관찰 자세 조사 끝: {j['saved']}장 -> {d}")
            self.job = None
            self.idle_since = time.time()
            return
        j.update(q_goal=np.asarray(j["poses"][j["i"]]["q"], float), stage="plan_move")

    # ---------- 비전 ----------
    def request_vision(self):
        j, S = self.job, self.job["S"]
        if not self.cam_ready():
            return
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
        rid = f"{j['cid']}_{j['shot']}".replace(":", "_")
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

    def next_retake(self, j):
        """다음 다시 찍기 자세(손목 +4°, -4°, +8°, -8° …)로 충돌 검사 계획 이동. 남은 장수가 없으면 False.
        계획 실패한 자세는 건너뛰므로 시도 번호(retake_k)는 찍은 장수와 따로 셈."""
        k = j.get("retake_k", 0) + 1
        if j["shot"] >= A.shots or k > 2 * A.shots:
            return False
        qr = j["q_shot"].copy()
        qr[3] += np.radians(4.0 if k % 2 else -4.0) * ((k + 1) // 2)
        j.update(retake_k=k, retake_q=qr, q_goal=qr, retake=True, stage="plan_move", wait=0)
        return True

    def poll_vision(self):
        j = self.job
        f = Path(self.vdir) / f"res_{j['rid']}.json"
        if not f.exists():
            if time.time() - j["t_req"] > 60:
                self.finish(ok=False, reason="비전 서버 응답 없음")
            return
        r = json.loads(f.read_text(encoding="utf-8"))   # Isaac 파이썬 기본 인코딩이 ascii 라 비전 결과(한글 이유)에서 깨짐 (2026-12-14)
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
            log(f"[통합] 진단 사진 실패 {e}")
        j["shot"] += 1
        j["info"].update(vision=r["note"], shots=j["shot"])
        if r["T"] is None:
            if str(r["note"]).startswith("다시 찍기") and self.next_retake(j):
                return
            return self.finish(ok=False, reason=f"자세 없음 ({r['note']}, {j['shot']}번 찍음)")
        T_w = j["Tc"] @ D_CV @ np.asarray(r["T"])
        Tn = j["Dl"] @ T_w                                       # 명목 좌표의 Pod 추정
        est = (Tn[:3, 3].copy(), yaw_of(Tn))
        Pt = j["Dl"] @ T_pose(*self.foups[j["tgt"]].get_world_pose())
        j["info"]["est_err_mm"] = round(1000 * float(np.linalg.norm(est[0][:2] - Pt[:2, 3])), 2)     # 시뮬 정답 비교(기록만)
        j["est"], j["est_w"] = est, T_w
        if np.abs(j.get("retake_q", j["q_shot"]) - j["q_obs"]).max() > np.radians(0.5):
            j.update(vision_done=True, q_goal=j["q_obs"], stage="plan_move")   # 찍은 자세 -> 관찰(격자 출발) 자세로 빈손 이동
            return
        self.apply(j["q_obs"], G.Q_INSERT)
        self.send(j["cid"], phase="집기", **j["info"])
        self.start_plan()

    # ---------- 계획: 격자 그대로 출발 + 움직이며 맞추기 / 없으면 전체 계획 ----------
    def start_plan(self):
        j, S = self.job, self.job["S"]
        tgt, dst, est = j["tgt"], j["dst"], j["est"]
        foups = {**self.others(S, j["Dl"], skip=tgt), tgt: est}
        jobs = [(tgt, dst, S.slots[dst])]
        j["foups"] = foups

        def full():
            if (tgt, dst) in S.templates:
                try:
                    c = S.templates[(tgt, dst)].adapt(est, foups)
                    j["info"]["fallback"] = "옆 격자"
                    return c
                except PlanError:
                    pass
            FromQ.Q0 = j["q_obs"]
            for seed in range(3):
                try:
                    c = FromQ(S.ik, jobs, foups, S.obst, S.arm_obst, S.home, log=lambda *a: None, seed=seed)
                    j["info"]["fallback"] = f"전체 계획 seed {seed}"
                    return c
                except PlanError:
                    pass
            return None
        j["full"] = full
        if (tgt, dst) in S.templates:
            grid = S.templates[(tgt, dst)]
            order_, _ = grid.order(est)
            tp = grid.items[order_[0]][1]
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
        self.require_work_guard()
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
                        log(f"[통합] 격자 맞춤 실패 -> 전체 계획: {b.get('err', '')[:120]}")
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
            elif j["f"] * self.dt >= live["t_free"] - self.dt:
                return                                          # 바뀌는 곳: 맞추기 끝날 때까지 제자리
        ctrl = j["ctrl"]
        arm_q, grip_q, _ = ctrl.forward(self.dt)
        self.apply(arm_q, grip_q)
        for kind, n in ctrl.events:
            if kind == "attach":
                self.on_attach(n)
            else:
                self.attached.pop(n, None)
                self.kinematic(n, False)
                j["placed"] = j["f"]
        ctrl.events.clear()
        j["f"] += 1
        if ctrl.done:
            j["stage"], j["wait"] = j["after_play"], 0

    def on_attach(self, n):
        """평행 그리퍼가 닫히며 손가락 방향 · yaw 를 맞춤 (깊이 · 높이는 그대로) -> 손목에 붙임"""
        self.require_work_guard()
        j = self.job
        pa, qa = self.foups[n].get_world_pose()
        Ra = G.quat_to_R(qa)
        Ew = j["est_w"]
        dpx = float(np.dot(Ew[:3, 3] - np.asarray(pa), Ra[:, 0]))
        self.foups[n].set_world_pose(np.asarray(pa) + dpx * Ra[:, 0], quat_yaw(yaw_of(Ew)))
        self.kinematic(n, True)
        self.rack.pop(n, None)                                  # 하역: 랙 운반 끝 -> 손목을 따라감
        self.slot_of.pop(n, None)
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
        if self.tool_controller and j["placed"] is not None:
            self.port_assets.pop(j["source_port"], None)
        if j["placed"] is not None:                           # 랙에 놓였으면 차체를 따라가게 (주행 중 미끄러짐 없음 — 운반 잠금과 같은 뜻)
            self.kinematic(tgt, True)
            off = np.linalg.inv(T_pose(*self.base.get_world_pose())) @ Tw
            off[2, 3] += 0.003                                # 랙 받침 위 3 mm (운반 중 접촉으로 차체를 밀지 않게)
            self.rack[tgt] = off
            self.slot_of[tgt] = dst
        j["info"].update(place_mm=round(dxy, 1), place_z_mm=round(dz, 1), place_deg=round(dyaw, 2))
        self.finish(ok=ok, reason=why)


class WorkerHook:
    """작업자(사람) N명: fbr_nav 시험의 규칙 모델(sim/workers.py)을 그대로 Isaac 장면에 상자로 움직임.
    RTX 라이다가 보는 실제 물체 (렌더링). AMR 자세는 차체 base_link 실제 자세. 기록 run/workers.jsonl (사람 KPI 계산용)"""
    HZ = 20.0

    def __init__(self, n, seed):
        self.n, self.seed, self.ready, self.last = n, seed, False, -1e9

    def __call__(self, world, task, controller, bridge):
        if not world.is_playing():
            return
        if not self.ready:
            sys.path.insert(0, str(REPO / "src/dispatch"))
            from isaac_control.isaac_nav import ObstacleSpawner, worker_movers
            self.movers = worker_movers(self.seed, self.n, clutter=False)
            if A.worker_block_prob is not None:
                for m in self.movers:
                    m.block_prob = A.worker_block_prob
            self.spawner = ObstacleSpawner(world.stage, self.movers)
            self.bases = {rid: SingleXFormPrim(f"{prim}/links/base_link") for rid, prim, _a, _v in ROBOTS}
            self.log = open(A.run_dir / "workers.jsonl", "w") if A.run_dir else None
            self.ready = True
            log(f"[통합] 작업자 {self.n}명 (시드 {self.seed})")
        t = float(world.current_time)
        if t - self.last < 1.0 / self.HZ:
            return
        self.last = t
        poses = {}
        for rid, b in self.bases.items():
            p, q = b.get_world_pose()
            poses[rid] = (float(p[0]), float(p[1]), float(2 * np.arctan2(q[3], q[0])))
        for m in self.movers:
            m.update(t, poses)
        self.spawner.update(t)
        if self.log:
            self.log.write(json.dumps({"t": round(t, 3), "robots": {k: [round(v, 4) for v in p] for k, p in poses.items()},
                                       "workers": {m.name: [round(c, 4) for c in m.origin(t)] for m in self.movers},
                                       "modes": {m.name: (m.mode + (":block" if m.mode == "INSPECT" and m.spot_block else "")) for m in self.movers}}) + "\n")


PEERS = {}            # 팀 PeerRobotIO (둘째 로봇부터): robot_id -> 그 로봇의 controller · bridge (메카넘 v5 작업 허가 · 고정용)


def _register_peers():
    """팀 navigation_base 는 peer 목록을 run() 안 지역 변수로만 들고 있다 → PeerRobotIO 생성 때 이름으로 기억 (팀 파일은 안 고침)."""
    import peer_robot_io as PR
    if getattr(PR.PeerRobotIO, "_fbr_registered", False):
        return
    orig = PR.PeerRobotIO.__init__

    def init(self, task, spec, *a, **k):
        orig(self, task, spec, *a, **k)
        PEERS[spec["robot_id"]] = self
    PR.PeerRobotIO.__init__ = init
    PR.PeerRobotIO._fbr_registered = True


class MultiHook:
    """팀 run(step_hook) 은 훅 하나 → 로봇마다 ArmHook 을 차례로 부름 (같은 물리 프레임) + 작업자

    메카넘(v5): 팀 navigation_base 가 prepare_frame → step_frame → (물리) → post_physics 를 부른다.
    로봇마다 자기 controller.runtime_adapter · bridge 로 넘긴다 (첫 로봇 = 팀 주 로봇, 나머지 = PEERS)."""
    supports_mecanum_work_permit = True
    supports_station_work_fixture = True
    supports_work_cycle_v5 = True

    def __init__(self):
        self.arms = [ArmHook(rid, prim, amr, vd, i == 0) for i, (rid, prim, amr, vd) in enumerate(ROBOTS)]
        self.workers = WorkerHook(A.workers, A.worker_seed) if A.workers > 0 else None
        self.hooks = self.arms + ([self.workers] if self.workers else [])
        if getattr(NB, "MECANUM", False):
            _register_peers()
        self.power_on = not A.no_sensor_power
        if self.power_on:
            import sensor_power
            sensor_power.register_lidars()           # 팀 NativeLidar 를 로봇 이름별로 기억 (import 될 때)
            self.SP = sensor_power

    def _power(self, world):
        """센서 전원: 팔 카메라는 사진 찍는 작업 때만, 주행 센서는 운행 중 켬 · 충전 대기 끔 (driver 명령)."""
        if not self.power_on or not world.is_playing():
            return
        t = float(world.current_time)
        for h in self.arms:
            if not h.ready:
                continue
            if getattr(h, "power", None) is None:
                h.power = self.SP.RobotPower(h, always_arm=A.arm_cam_always, log=log,
                                             log_path=(A.run_dir / "sensor_power.jsonl") if A.run_dir else None)
                h.navcam = None
                if A.nav_cams != "off":
                    from nav_cameras import NavCameras
                    res, hz = A.nav_cams.split("@")
                    sj = Path(getattr(NB, "ASSET", REPO / "isaacpjt/amr_arm")) / "config/sensors.json"
                    h.navcam = NavCameras(h.node, h.rid, h.ROBOT, sj, tuple(int(v) for v in res.split("x")), float(hz), log)
                    h.power.extra_nav = h.navcam.handles
            h.power.tick(t)
            if h.navcam:
                h.navcam.tick(t, h.power.nav_on())

    def _io(self, h, controller, bridge):
        if h.primary:
            return controller, bridge
        p = PEERS.get(h.rid)
        return (p.controller, p.bridge) if p is not None else (None, None)

    # ---- 차동(옛 에셋): 훅 하나 ----
    def __call__(self, world, task, controller, bridge):
        for h in self.hooks:
            h(world, task, controller, bridge)
        self._power(world)
        return None

    # ---- 메카넘 v5 ----
    def prepare_frame(self, world, task, controller, bridge):
        for h in self.arms:
            c, b = self._io(h, controller, bridge)
            if c is not None and b is not None:
                h.prepare_frame(world, task, c, b)
        self._power(world)
        if self.workers:
            self.workers(world, task, controller, bridge)      # 작업자 상자 이동 (USD, 팔 · 차체 아님)

    def step_frame(self, world, task, controller, bridge, now):
        for h in self.arms:
            c, b = self._io(h, controller, bridge)
            if c is not None and b is not None and h.ready:
                h.step_frame(world, task, c, b, now)
        return None

    def post_physics(self, world, task, controller, bridge):
        for h in self.arms:
            c, b = self._io(h, controller, bridge)
            if c is not None:
                h.post_physics(world, task, c, b)


if __name__ == "__main__":
    NB.run(step_hook=MultiHook())
