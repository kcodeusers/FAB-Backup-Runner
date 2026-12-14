"""실습 섹터 + FABMOVER 최신 통합본(팀 robot.usda, 2단 랙) — 랙 FOUP 4개를 선반으로 옮기는 환경

- 로봇은 선반 E3 앞에 정차 (차체 +X = 세계 +Y, 팔이 선반 가운데 앞)
- 팀 랙의 FOUP 모형(carrier_S1~S4, 차체에 가상 고정)은 끄고, 같은 자리에 손잡이 사본 FOUP(foup_custom) 을 놓음
  (선반 FOUP 과 같은 에셋 · 같은 손잡이 틈 45 x 110 mm)
- 정차 = 차체를 바닥에 고정(FixedJoint, 물리 시작 전에 만듦)
- 잡기는 kinematic 붙이기: 잡는 순간의 손목 -> FOUP 변환을 저장해 매 프레임 FOUP 을 손목에 맞춤 (마찰 파지 아님)
"""
import numpy as np
from isaacsim.core.prims import SingleArticulation, SingleXFormPrim
from isaacsim.core.utils.stage import add_reference_to_stage
from pxr import Gf, Usd, UsdGeom, UsdPhysics

from common import fabmover2 as G
from tasks.practice_sector_task import PracticeSectorTask

ROBOT = "/World/FABMOVER_01"
MANIP = f"{ROBOT}/Manipulator"
ROBOT_Z = 0.003


class FabmoverRackTask(PracticeSectorTask):
    def __init__(self, robot_pose, shelf="E3", name="fabmover_rack", rack_shift=0.0, rack_design="team", pick_slots=()):
        super().__init__(name=name)
        self.robot_pose = robot_pose
        self.rack_shift = float(rack_shift)     # 랙을 팔에서 멀리(차체 +x) 옮김 (m). 팀 파일은 그대로, 이 장면에서만
        self.rack_design = rack_design          # "team": 팀 랙 상자 그대로, "a": 상판 안에 서는 구조 제안 (#26 A안)
        self.pick_slots = list(pick_slots)      # 비어 있으면 랙 FOUP 4개를 옮김(랙 -> 선반/장비). 있으면 이 선반 칸 FOUP 을 랙으로 적재
        self.shelf = shelf
        self.attached = {}

    # ---------- 장면 ----------
    def set_up_scene(self, scene):
        super().set_up_scene(scene)
        add_reference_to_stage(str(G.ROBOT_USD), ROBOT)
        for s in ("S1", "S2", "S3", "S4"):                       # 팀 FOUP 모형 + 가상 고정 끔 (PR #13 새 로봇엔 없음 -> 있으면만)
            for pth in (f"{ROBOT}/links/carrier_{s}", f"{ROBOT}/joints/{s}_VIRTUAL_TRANSPORT_LOCK"):
                prim = self.stage.GetPrimAtPath(pth)
                if prim.IsValid():
                    prim.SetActive(False)
        x, y, yaw = self.robot_pose
        SingleXFormPrim(ROBOT, position=np.array([x, y, ROBOT_Z]), orientation=np.array([np.cos(yaw / 2), 0, 0, np.sin(yaw / 2)]))
        self._park(x, y, yaw)
        R = G.rotz(yaw)
        self.rack_pose = {}
        self._shift_rack()
        if self.rack_design == "a":
            self._build_rack_a()
        self.rack_slot = {}
        for s, (sx, sy, sz) in G.RACK.items():
            sx += self.rack_shift
            p = np.array([x, y, ROBOT_Z]) + R @ np.array([sx, sy, sz + 0.001])
            fy = yaw + np.radians(G.RACK_FOUP_YAW)
            n = f"RACK_{s}"
            self.rack_slot[n] = (p, fy)
            if self.pick_slots:
                continue                # 선반 -> 랙 적재: 랙은 비워 둠
            self._add_foup(n, p, np.degrees(fy))
            self.rack_pose[n] = (p, fy)
            self._kinematic(n, True)    # 운반 잠금 (아래 _park 위 설명)
        if self.pick_slots:             # 칸 · 포트에 FOUP 을 놓고 시작 (이름 = 칸 이름). 선반 · 장비 · 스토커는 움직이지 않음
            byname = {}                 # 선반 칸 + 장비 로드포트 + 스토커 입출고 (2026-12-13 모든 정차 위치로 일반화)
            for sh in self.points["shelves"]:
                byname.update({v["name"]: v for v in sh["slots"]})
            for t in self.points["tools"].values():
                byname.update({v["name"]: v for v in t["ports"]})
            byname.update({v["name"]: v for v in self.points["stocker"]["ports"]})
            for n in self.pick_slots:
                v = byname[n]
                p = np.array(v["xyz"], float) + [0, 0, 0.001]
                if not self.stage.GetPrimAtPath(f"/World/FOUPs/{n}").IsValid():     # 장면이 처음부터 채워 둔 칸은 그 FOUP 을 씀
                    self._add_foup(n, p, v["yaw"])
                else:
                    SingleXFormPrim(f"/World/FOUPs/{n}", position=p)
                self.rack_pose[n] = (p, np.radians(v["yaw"]))
        # 잡은 FOUP 은 kinematic 으로 손목을 따라감 -> 팔 · 그리퍼와 FOUP 이 부딪히면 무한 질량 FOUP 이 팔을 밀어 폭주(2026-12-11 #16)
        # -> FOUP 과 팔 · 그리퍼 링크 충돌만 뺌. 대신 계획 단계에서 그리퍼 · 팔 상자로 FOUP · 선반 · 랙과의 충돌을 미리 검사
        links = [c.GetPath() for c in self.stage.GetPrimAtPath(f"{MANIP}/links").GetChildren()]
        for c in self.stage.GetPrimAtPath("/World/FOUPs").GetChildren():
            UsdPhysics.FilteredPairsAPI.Apply(c).CreateFilteredPairsRel().SetTargets(links)
        # 관절값 직접 넣기(teleport) 에서는 팔끼리 충돌이 팔을 밀어 손목이 15~26° 틀어짐(2026-12-11 #17) -> 손목 쪽 ~ 몸쪽 쌍만 뺌
        far = ["gripper_fixed", "gripper_moving", "tool_adapter", "arm_wrist_3_link", "arm_wrist_2_link", "arm_wrist_1_link"]
        near = ["arm_base_link_inertia", "arm_shoulder_link", "arm_upper_arm_link", "arm_forearm_link"]
        for n in far:
            UsdPhysics.FilteredPairsAPI.Apply(self.stage.GetPrimAtPath(f"{MANIP}/links/{n}")).CreateFilteredPairsRel().SetTargets(
                [f"{MANIP}/links/{m}" for m in near] + [f"{ROBOT}/links/base_link"])

        # 접촉 기록: 팔 · 그리퍼 링크가 무엇에 닿는지 PhysX 가 알려줌 (계획 상자 모델과 실제 충돌 모양 차이 찾기, 2026-12-12 run2)
        from pxr import PhysxSchema
        for c in self.stage.GetPrimAtPath(f"{MANIP}/links").GetChildren():
            if c.HasAPI(UsdPhysics.RigidBodyAPI):
                PhysxSchema.PhysxContactReportAPI.Apply(c).CreateThresholdAttr().Set(0.0)

    # 운반 잠금: 팀 robot.usda 의 S*_VIRTUAL_TRANSPORT_LOCK (잡기 전에 제어가 풀어야 함) 과 같은 뜻.
    # 팀 FOUP 모형을 끄며 잠금도 꺼서, 평평한 트레이 위 FOUP 이 팔 움직임에 100 s 동안 2~3 mm 미끄러짐(2026-12-12 run6).
    # FixedJoint 잠금은 실행 중 해제(jointEnabled=False, prim 삭제, 로봇 밖 경로 모두)가 PhysX 에 안 들어가
    # 놓는 순간 FOUP 이 랙으로 되돌아감(run7~9) -> 랙에 있는 동안 kinematic 으로 고정, 잡을 때 그대로 손목에 붙이고 놓을 때 풂.
    # 한계: 랙 위 FOUP 은 물리로 밀리지 않음 -> 랙 FOUP 과의 충돌은 계획 단계 검사(팔 · 그리퍼 · 든 FOUP 상자)에 맡김

    def _shift_rack(self):
        """설계 제안 시험: 랙 아랫단을 잡으면 팔이 자기충돌 · 차체 충돌 (2026-12-12 #26) -> 랙 트레이 · 기둥을 차체 +x 로 옮김
        current_rack 은 형식 없는 prim 이라 아래 Cube 들의 translate 를 바꿈 (이 장면의 root layer 에만 기록)"""
        if not self.rack_shift:
            return
        rack = self.stage.GetPrimAtPath(f"{ROBOT}/links/base_link/current_rack")
        for p in Usd.PrimRange(rack):
            if p.IsA(UsdGeom.Cube):
                a = p.GetAttribute("xformOp:translate")
                v = a.Get()
                a.Set(type(v)(v[0] + self.rack_shift, v[1], v[2]))

    # ---------- A안 랙 (제안 구조, 2026-12-12) ----------
    # 팀 랙: 기둥이 상판(Y +-0.338) 밖 Y +-0.40 허공에 있고, 윗단 받침판은 아무것에도 안 붙음 (상자 배치 모형)
    # A안: 모든 부품이 상판(X +-0.555, Y +-0.338) 위. 팔 쪽(앞)은 비워 그리퍼가 들어갈 자리를 둠
    #   뒤 기둥 3개(Y -0.3175, 0, +0.3175) + 위 · 가운데 가로대, 윗단 받침판은 양옆 레일 + 가운데 세로판(두 열 사이)이 받침
    #   받침판 폭은 FOUP 몸체(Y 0.094~0.306)를 받는 0.32 m 로 줄여 상판 안에 둠 (손잡이 막대는 FOUP 모양이라 그대로 밖으로 나옴)
    RACK_A_DECK = 0.426                  # 상판 윗면 z
    RACK_A_COLOR = (0.55, 0.57, 0.6)

    def rack_a_parts(self):
        """{이름: (가운데, 크기)} — 차체 좌표 (m). rack_shift 만큼 +x"""
        sh, d = self.rack_shift, self.RACK_A_DECK
        x0, x1 = 0.10 + sh, 0.40 + sh                 # 받침판 앞 · 뒤 (FOUP 깊이 0.254 를 받음)
        px = x1 + 0.005 + 0.0125                      # 뒤 기둥 가운데 (받침판 뒤 5 mm, 25 mm 각관)
        top, up_b = 0.86, 0.807                       # 기둥 위 끝, 윗단 받침판 아래면
        parts = {}
        for s, y in (("1", -0.17), ("2", 0.17)):
            parts[f"lower_tray_{s}"] = ((x0 + x1) / 2, y, 0.429), (x1 - x0, 0.32, 0.012)
            parts[f"upper_tray_{s}"] = ((x0 + x1) / 2, y, 0.816), (x1 - x0, 0.32, 0.018)
        for k, y in (("n", -0.3175), ("c", 0.0), ("p", 0.3175)):
            parts[f"post_{k}"] = (px, y, (d + top) / 2), (0.025, 0.025, top - d)
            parts[f"foot_{k}"] = (px, y, d + 0.004), (0.07, 0.035, 0.008)   # 상판 폭(Y +-0.338) 안
        parts["top_bar"] = (px, 0.0, top - 0.0125), (0.025, 0.66, 0.025)
        parts["mid_bar"] = (px, 0.0, up_b - 0.0125), (0.025, 0.66, 0.025)
        for k, y in (("n", -0.3175), ("p", 0.3175)):
            parts[f"side_rail_{k}"] = ((x0 + px - 0.0125) / 2, y, up_b - 0.012), (px - 0.0125 - x0, 0.025, 0.024)
        parts["spine"] = ((x0 + px - 0.0125) / 2, 0.0, (0.435 + up_b) / 2), (px - 0.0125 - x0, 0.01, up_b - 0.435)
        return parts

    def _build_rack_a(self):
        """팀 current_rack 상자를 끄고(이 장면에서만) A안 상자를 base_link 아래에 만듦. 충돌체 -> obstacles() 가 그대로 읽음"""
        from pxr import Sdf  # noqa: F401
        rack = self.stage.GetPrimAtPath(f"{ROBOT}/links/base_link/current_rack")
        for p in list(Usd.PrimRange(rack)):
            if p.IsA(UsdGeom.Cube):
                p.SetActive(False)
        root = f"{ROBOT}/links/base_link/current_rack/rack_a"
        UsdGeom.Xform.Define(self.stage, root)
        for n, (c, sz) in self.rack_a_parts().items():
            cube = UsdGeom.Cube.Define(self.stage, f"{root}/{n}")
            cube.CreateSizeAttr(1.0)
            col = (0.35, 0.37, 0.4) if "tray" in n else self.RACK_A_COLOR
            cube.CreateDisplayColorAttr([Gf.Vec3f(*col)])
            xf = UsdGeom.Xformable(cube)
            xf.ClearXformOpOrder()
            xf.AddTranslateOp().Set(Gf.Vec3d(*c))
            xf.AddScaleOp().Set(Gf.Vec3f(*sz))
            UsdPhysics.CollisionAPI.Apply(cube.GetPrim())

    def _park(self, x, y, yaw):
        j = UsdPhysics.FixedJoint.Define(self.stage, f"{ROBOT}/ParkLock")
        j.CreateBody1Rel().SetTargets([f"{ROBOT}/links/base_link"])
        j.CreateLocalPos0Attr().Set(Gf.Vec3f(x, y, ROBOT_Z))
        j.CreateLocalRot0Attr().Set(Gf.Quatf(float(np.cos(yaw / 2)), 0, 0, float(np.sin(yaw / 2))))
        j.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0))
        j.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))

    # ---------- 계획용 기하 ----------
    # 장비 로드포트에 놓을 때 FOUP 방향: 그리퍼가 FOUP 정면(로컬 -y)으로 손가락을 넣으므로 정면이 로봇(+x, 방 안쪽)을 봐야 함 -> yaw +90°
    #   (실제 SEMI 로드포트는 FOUP 문이 장비 쪽. 손잡이 틈에 뒤쪽에서도 넣을 수 있는지는 FOUP 실물 확인 필요 — 2026-12-12 남은 것)
    PORT_FOUP_YAW = 90.0

    def rack_slots(self):
        """{RACK_Sk: (바닥 가운데, yaw rad)} — 선반 -> 랙 적재 때 놓을 곳"""
        return dict(self.rack_slot)

    def shelf_slots(self):
        """{이름: (바닥 가운데, yaw rad)} — 놓을 곳. 선반이면 그 선반 칸 (FOUP 은 선반 yaw 그대로, 문이 벽 쪽),
        장비면 그 장비 로드포트 (self.shelf = "tool:장비ID")"""
        if self.shelf.startswith("tool:"):
            tid = self.shelf[5:]
            return {p["name"]: (np.array(p["xyz"], float), np.radians(self.PORT_FOUP_YAW))
                    for p in self.points["tools"][tid]["ports"]}
        sh = next(s for s in self.points["shelves"] if s["name"] == self.shelf)
        return {s["name"]: (np.array(s["xyz"], float), np.radians(s["yaw"])) for s in sh["slots"]}

    def obstacles(self):
        """(그리퍼 · 옮기는 FOUP 이 피할 것, 팔이 피할 것) — 충돌체 prim 의 세계 상자"""
        bb = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render", "guide", "proxy"])
        out, arm = [], []

        def add(root, to_arm=True, skip=()):
            for p in Usd.PrimRange(self.stage.GetPrimAtPath(root)):
                if not p.IsActive() or not p.HasAPI(UsdPhysics.CollisionAPI) or any(k in str(p.GetPath()) for k in skip):
                    continue
                r = bb.ComputeWorldBound(p).ComputeAlignedRange()
                if r.IsEmpty():
                    continue
                o = G.box_to_obb(np.array(r.GetMin()), np.array(r.GetMax()))
                nm = str(p.GetPath()).replace("/World/", "")
                out.append((nm, o))
                if to_arm:
                    arm.append((nm, o))
        if self.shelf.startswith("tool:"):
            add(f"/World/Tools/{self.shelf[5:]}")              # 장비 본체 충돌 상자 + 로드포트 받침
        elif self.shelf == "stocker":
            add("/World/Stocker")                              # 스토커 본체 + 입출고 받침
        else:
            add(f"/World/Shelves/{self.shelf}")
            add(f"/World/Shelves/{self.shelf}_Collide0")
            add(f"/World/Shelves/{self.shelf}_Collide1")
        add(f"{ROBOT}/links/base_link/collision", skip=("flat_arm_mount",))   # 차체 · 데크 (팔 받침 자리는 뺌). 위팔 · 아래팔도 실제로 닿음
        add(f"{ROBOT}/links/base_link/current_rack")      # 랙 받침 · 기둥: 그리퍼 · FOUP 뿐 아니라 팔도 피해야 함
        #   (2026-12-12 run1: 팔 링크 검사에서 랙을 빼서, 실제로 아래팔이 랙에 부딪혀 밀리고 폭주)
        return out, arm

    # 손목3 · 툴 어댑터 · 그리퍼 고정부도 실제 메시로 (전에는 빠져 손목 끝은 손으로 만든 그리퍼 상자만 검사, 2026-12-12)
    ARM_LINKS = ["arm_shoulder_link", "arm_upper_arm_link", "arm_forearm_link", "arm_wrist_1_link", "arm_wrist_2_link",
                 "arm_wrist_3_link", "tool_adapter", "gripper_fixed"]

    def arm_link_boxes(self):
        """{링크: [(lo, hi) 링크 좌표 충돌 상자]} — 팀 arm_collision 레이어의 실제 convex 메시 외곽 (계획용 팔 모델)"""
        bb = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render", "guide", "proxy"])
        out = {}
        for ln in self.ARM_LINKS:
            link = self.stage.GetPrimAtPath(f"{MANIP}/links/{ln}")
            boxes = []
            for p in Usd.PrimRange(link):
                if p.IsA(UsdGeom.Mesh) and p.HasAPI(UsdPhysics.CollisionAPI):
                    r = bb.ComputeRelativeBound(p, link).ComputeAlignedRange()
                    if not r.IsEmpty():
                        boxes.append((np.array(r.GetMin()), np.array(r.GetMax())))
            out[ln] = boxes
        return out

    def link_world(self, ln):
        x = SingleXFormPrim(f"{MANIP}/links/{ln}")
        p, q = x.get_world_pose()
        T = np.eye(4)
        T[:3, :3], T[:3, 3] = G.quat_to_R(q), p
        return T

    # ---------- 실행 ----------
    def post_reset(self):
        self.robot = SingleArticulation(f"{ROBOT}/links/base_link", name="fabmover")
        self.robot.initialize()
        self.arm_idx = [self.robot.get_dof_index(n) for n in G.ARM_JOINTS]
        self.grip_idx = self.robot.get_dof_index(G.GRIP_JOINT)
        q = self.robot.get_joint_positions()
        q[self.arm_idx], q[self.grip_idx] = G.HOME_Q, G.Q_OPEN_WIDE
        self.robot.set_joint_positions(q)
        self.robot.apply_action(self._action(G.HOME_Q, G.Q_OPEN_WIDE))
        for n, (p, fy) in self.rack_pose.items():
            self.foup(n).set_world_pose(p, np.array([np.cos(fy / 2), 0, 0, np.sin(fy / 2)]))
        self.wrist = SingleXFormPrim(f"{MANIP}/links/arm_wrist_3_link")
        self.inertia = SingleXFormPrim(f"{MANIP}/links/arm_base_link_inertia")

    def set_arm(self, arm_q, grip_q):
        """시작 자세로 바로 놓음 (물리 시작 직후, FOUP 은 다시 제자리에)"""
        q = self.robot.get_joint_positions()
        q[self.arm_idx], q[self.grip_idx] = arm_q, grip_q
        self.robot.set_joint_positions(q)
        self.robot.apply_action(self._action(arm_q, grip_q))
        for n, (p, fy) in self.rack_pose.items():
            self.foup(n).set_world_pose(p, np.array([np.cos(fy / 2), 0, 0, np.sin(fy / 2)]))

    def foup(self, n):
        return SingleXFormPrim(f"/World/FOUPs/{n}")

    def _action(self, arm_q, grip_q):
        from isaacsim.core.utils.types import ArticulationAction
        q = np.full(self.robot.num_dof, np.nan)
        q[self.arm_idx], q[self.grip_idx] = arm_q, grip_q
        return ArticulationAction(joint_positions=q)

    def get_observations(self):
        q = self.robot.get_joint_positions()
        return {"arm_q": q[self.arm_idx], "grip_q": float(q[self.grip_idx]),
                "base": self.robot.get_world_pose(), "inertia": self.inertia.get_world_pose()}

    def apply(self, arm_q, grip_q, teleport=True):
        """teleport: 관절값을 매 프레임 직접 넣음 (계획 재생, 토크 한계 무시) + 같은 값을 구동 목표로"""
        if teleport:
            idx = np.array(self.arm_idx + [self.grip_idx])
            self.robot.set_joint_positions(np.append(arm_q, grip_q), joint_indices=idx)
            self.robot.set_joint_velocities(np.zeros(len(idx)), joint_indices=idx)
        self.robot.apply_action(self._action(arm_q, grip_q))
        if getattr(self, "_cg_prims", None):
            self._center_gripper_q(grip_q)
        if self.attached:
            p, qw = self.wrist.get_world_pose()
            W = np.eye(4)
            W[:3, :3], W[:3, 3] = G.quat_to_R(qw), p
            for n, T in self.attached.items():
                M = W @ T
                self.foup(n).set_world_pose(M[:3, 3], G.R_to_quat(M[:3, :3]))

    # ---------- 제안 그리퍼 (center) 화면 ----------
    def build_center_gripper(self, ik):
        """--gripper center: 팀 그리퍼(한쪽 치우침)를 숨기고 충돌을 끈 뒤, 가운데 정렬 · 양쪽 집게 모양을 손목3 아래 상자로 만듦.
        상자는 G.gripper_boxes (손목 좌표 = DH6 @ Tt). 손목3 링크 좌표 = DH6 @ X_w3 -> 링크 좌표 = inv(X_w3) @ Tt @ 손목 좌표.
        화면용 (충돌 없음): 그리퍼 충돌은 계획 단계 상자 검사 + 오프라인 메시 검사로 봄"""
        from pxr import Sdf
        for ln in ("gripper_fixed", "gripper_moving"):
            for p in Usd.PrimRange(self.stage.GetPrimAtPath(f"{MANIP}/links/{ln}"), Usd.TraverseInstanceProxies()):
                if p.HasAPI(UsdPhysics.CollisionAPI) and not p.IsInstanceProxy():
                    UsdPhysics.CollisionAPI(p).CreateCollisionEnabledAttr().Set(False)
                if p.IsA(UsdGeom.Imageable) and not p.IsInstanceProxy() and p.GetParent().GetName() == ln:
                    UsdGeom.Imageable(p).MakeInvisible()
        _, X = ik.link_off["arm_wrist_3_link"]
        self._cg_M = np.linalg.inv(X) @ np.asarray(ik.Tt, float)
        root = f"{MANIP}/links/arm_wrist_3_link/center_gripper"
        UsdGeom.Xform.Define(self.stage, root)
        self._cg_prims = {}
        for name, (a, b) in G.gripper_boxes(G.Q_OPEN_WIDE).items():
            c = UsdGeom.Cube.Define(self.stage, f"{root}/{name}")
            c.CreateSizeAttr(1.0)
            col = (0.12, 0.62, 0.6) if "tip" in name else ((0.1, 0.1, 0.1) if name == "gemini" else (0.42, 0.45, 0.48))
            c.CreateDisplayColorAttr([Gf.Vec3f(*col)])
            c.GetPrim().CreateAttribute("xformOp:transform", Sdf.ValueTypeNames.Matrix4d)
            UsdGeom.Xformable(c).ClearXformOpOrder()
            self._cg_prims[name] = UsdGeom.Xformable(c).AddTransformOp()
        self._center_gripper_q(G.Q_OPEN_WIDE)

    # ---------- 카메라를 몸체 위로 (--camera top, 2026-12-12 사용자 제안) ----------
    GEM_MOUNT = f"{MANIP}/links/gripper_fixed/gemini2_mount"
    GEM_RGB = f"{MANIP}/links/gripper_fixed/gemini2_mount/Gemini2/Orbbec_Gemini2/camera_rgb/camera_rgb/Stream_rgb"

    def camera_top(self, ik):
        """gemini2_mount 변환을 바꿔 RGB 렌즈가 G.CAM_TOP_LENS 에서 G.CAM_TOP_TARGET 을 보게 함 (이 장면에서만).
        옛 L 브래킷(gemini2_bracket)은 끄고, 새 받침 상자를 화면용으로 만듦. 좌표: 손목(DH6 @ Tt) -> gripper_fixed 링크"""
        from pxr import Sdf
        xc = UsdGeom.XformCache()
        gf = self.stage.GetPrimAtPath(f"{MANIP}/links/gripper_fixed")
        Tgf = np.array(xc.GetLocalToWorldTransform(gf))                   # 행벡터 규약 (USD)
        Tm = np.array(xc.GetLocalToWorldTransform(self.stage.GetPrimAtPath(self.GEM_MOUNT)))
        Tc = np.array(xc.GetLocalToWorldTransform(self.stage.GetPrimAtPath(self.GEM_RGB)))
        cam_in_mount = Tc @ np.linalg.inv(Tm)
        # 손목 좌표 -> gripper_fixed 링크 좌표 (열벡터): inv(X_gf) @ Tt
        _, Xgf = ik.link_off["gripper_fixed"]
        W = np.linalg.inv(Xgf) @ np.asarray(ik.Tt, float)
        lens = (W @ np.r_[G.CAM_TOP_LENS, 1])[:3]
        tgt = (W @ np.r_[G.CAM_TOP_TARGET, 1])[:3]
        d = tgt - lens
        d /= np.linalg.norm(d)                                             # 카메라는 로컬 -Z 를 봄
        up = W[:3, :3] @ (np.array([0, 1.0, 0]) if G.CAMERA == "front"            # 세운 카메라: 화면 위 = 손목 +y (고정 손가락 쪽)
                          else np.array([np.sign(G.CAM_TOP_LENS[0]) or 1.0, 0, 0]))  # 화면 위 = 카메라가 붙은 면의 바깥
        z = -d
        y = up - z * (up @ z)
        y /= np.linalg.norm(y)
        x = np.cross(y, z)
        sc = np.linalg.norm(cam_in_mount[0, :3])                           # Gemini 2 자산 단위 축척 (0.01)
        cam_new = np.eye(4)
        cam_new[0, :3], cam_new[1, :3], cam_new[2, :3], cam_new[3, :3] = x * sc, y * sc, z * sc, lens
        M = np.linalg.inv(cam_in_mount) @ cam_new
        attr = self.stage.GetPrimAtPath(self.GEM_MOUNT).GetAttribute("xformOp:transform:currentDesign")
        attr.Set(Gf.Matrix4d(*M.ravel().tolist()))
        br = self.stage.GetPrimAtPath(f"{MANIP}/links/gripper_fixed/gemini2_bracket")
        if br.IsValid():
            br.SetActive(False)
        a, b = (np.array(v) for v in G.CAM_TOP_BOX)
        c = UsdGeom.Cube.Define(self.stage, f"{MANIP}/links/gripper_fixed/cam_top_base")
        c.CreateSizeAttr(1.0)
        c.CreateDisplayColorAttr([Gf.Vec3f(0.92, 0.92, 0.92)])
        # 받침은 렌즈 뒤쪽(-z)만: 렌즈 앞을 가리지 않게 (첫 시도에서 흰 받침이 화면 아래 2/3 를 가림)
        sg = np.sign(G.CAM_TOP_LENS[0]) or 1.0
        if G.CAMERA == "front":                                   # 손가락 뿌리 사이: 렌즈 뒤 받침판
            base_a = (W @ np.r_[-0.047, a[1], 0.149, 1])[:3]
            base_b = (W @ np.r_[0.047, b[1], G.CAM_TOP_LENS[2] - 0.028, 1])[:3]
        else:
            base_a = (W @ np.r_[sg * 0.094, a[1], a[2], 1])[:3]
            base_b = (W @ np.r_[G.CAM_TOP_LENS[0] - sg * 0.012, b[1], G.CAM_TOP_LENS[2] - 0.02, 1])[:3]
        lo, hi = np.minimum(base_a, base_b), np.maximum(base_a, base_b)
        xf = UsdGeom.Xformable(c)
        xf.ClearXformOpOrder()
        xf.AddTranslateOp().Set(Gf.Vec3d(*((lo + hi) / 2)))
        xf.AddScaleOp().Set(Gf.Vec3f(*np.maximum(hi - lo, 1e-3)))
        return lens, tgt

    CLOSEUP = f"{MANIP}/links/gripper_fixed/closeup_cam"

    def add_closeup_camera(self, eye=(0.50, -0.42, -0.10), target=(0.03, -0.06, 0.16)):
        """그리퍼 근접 사진용 카메라를 gripper_fixed 아래에 붙임 (그리퍼와 같이 움직임, gripper_fixed 좌표).
        기본: 몸체 위(+x) · 카메라 쪽(-y) · 뒤(-z) 비스듬히에서 몸체 윗면 · 손가락 · 카메라 자리를 함께 봄"""
        eye, target = np.array(eye, float), np.array(target, float)
        z = eye - target
        z /= np.linalg.norm(z)
        up = np.array([1.0, 0, 0])
        x = np.cross(up, z)
        x /= np.linalg.norm(x)
        y = np.cross(z, x)
        M = np.eye(4)
        M[0, :3], M[1, :3], M[2, :3], M[3, :3] = x, y, z, eye
        cam = UsdGeom.Camera.Define(self.stage, self.CLOSEUP)
        cam.CreateFocalLengthAttr(14.0)
        cam.CreateClippingRangeAttr(Gf.Vec2f(0.01, 50.0))
        xf = UsdGeom.Xformable(cam)
        xf.ClearXformOpOrder()
        xf.AddTransformOp().Set(Gf.Matrix4d(*M.ravel().tolist()))

    def _center_gripper_q(self, q):
        for name, (a, b) in G.gripper_boxes(q).items():
            T = np.eye(4)
            T[:3, :3] = np.diag(np.maximum(b - a, 1e-4))
            T[:3, 3] = (a + b) / 2
            M = self._cg_M @ T
            self._cg_prims[name].Set(Gf.Matrix4d(*M.T.ravel().tolist()))

    def _kinematic(self, n, on):
        UsdPhysics.RigidBodyAPI(self.stage.GetPrimAtPath(f"/World/FOUPs/{n}")).CreateKinematicEnabledAttr().Set(bool(on))

    def attach(self, n):
        p, qw = self.wrist.get_world_pose()
        fp, fq = self.foup(n).get_world_pose()
        W, Fm = np.eye(4), np.eye(4)
        W[:3, :3], W[:3, 3] = G.quat_to_R(qw), p
        Fm[:3, :3], Fm[:3, 3] = G.quat_to_R(fq), fp
        self.attached[n] = np.linalg.inv(W) @ Fm
        self._kinematic(n, True)

    def detach(self, n):
        self.attached.pop(n, None)
        self._kinematic(n, False)
