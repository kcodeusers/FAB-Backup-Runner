"""Task: 실제 로봇(PR #14 FABMOVER)으로 Pod 6D 학습 데이터 찍는 장면 — 실습 섹터 + 팀 robot.usda + 그리퍼 Gemini 2

    공중 카메라 틀(pod_data_task) 대신 로봇을 그대로 둠 -> 카메라 위치 · 화각 · 손가락이 가리는 모양 · 갈 수 있는 자세가 실제와 같음
    - 카메라: 팀 그리퍼의 Orbbec Gemini 2 RGB (gripper_fixed/.../camera_rgb/Stream_rgb), 수평 86° x 55°, 16:9
      깊이는 같은 RGB 카메라에서 렌더 (D2C 정렬 깊이와 같은 뜻), 0.15 m 미만은 라벨 단계에서 0(무효)
    - 로봇 자세: 차체 위치(정차 오차 포함)와 팔 관절값을 매 장 직접 넣음 (teleport). 물리는 안 씀:
      중력 0, 로봇 충돌 끔, FOUP 강체 끔 -> 바닥 접촉 · 3 mm 띄우기와 상관없음 (#29)
    - 대상 Pod("TARGET") 를 선반 칸 · 장비 로드포트 · 스토커 포트 · 로봇 자기 랙 S1~S4 로 옮겨 가며 찍음
    판단(어디에 서고 팔을 어떻게 둘지)은 controllers/pod_view_controller.py
"""
import math

import numpy as np
from isaacsim.core.prims import SingleXFormPrim
from isaacsim.core.utils.semantics import add_labels
from pxr import Usd, UsdGeom, UsdPhysics

from common import fabmover2 as G
from tasks.fabmover_rack_task import MANIP, ROBOT, ROBOT_Z, FabmoverRackTask

CAM = f"{MANIP}/links/gripper_fixed/gemini2_mount/Gemini2/Orbbec_Gemini2/camera_rgb/camera_rgb/Stream_rgb"
IMG_W, IMG_H = 960, 536            # 가로 조리개 5.539 / 세로 3.092 = 1.791 과 같은 비율
HIDDEN = np.array([0.0, 0.0, -50.0])
import os as _os  # noqa: E402
POD_COLORS = _os.environ.get("FAB_POD_COLORS", "") not in ("", "0")   # Pod 몸통을 상태 색으로 (공정 전 = 주황, 공정 후 = 초록) 무작위 + 라벨
POD_COLOR = {"before": (0.92, 0.28, 0.00), "after": (0.00, 0.38, 0.06)}   # practice_sector_task.FOUP_COLOR 와 같음 (2026-12-14 확정)
FACE_Y, FACE_ZC = -0.1121, 0.107   # Pod 앞면(로컬 y), 앞면 가운데 높이


def yaw_q(yaw):
    return np.array([math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)])


def T_of(p, R):
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, p
    return T


class PodRobotDataTask(FabmoverRackTask):
    TEST_ONLY_SHELF = "E4"

    def __init__(self, name="pod_robot_data"):
        super().__init__((5.05, 8.8, math.pi), "E3", name=name)

    def _park(self, x, y, yaw):          # 차체 고정 안 함: 매 장 차체를 옮김
        pass

    # ---------- 장면 ----------
    def set_up_scene(self, scene):
        super().set_up_scene(scene)
        st = self.stage
        self._add_foup("TARGET", tuple(HIDDEN), 0.0)
        for p in Usd.PrimRange(st.GetPrimAtPath("/World/FOUPs")):
            if p.HasAPI(UsdPhysics.RigidBodyAPI):
                UsdPhysics.RigidBodyAPI(p).CreateRigidBodyEnabledAttr(False)
                UsdPhysics.RigidBodyAPI(p).CreateKinematicEnabledAttr(False)
        for p in Usd.PrimRange(st.GetPrimAtPath(ROBOT)):
            if p.HasAPI(UsdPhysics.CollisionAPI):
                UsdPhysics.CollisionAPI(p).CreateCollisionEnabledAttr(False)
        for p in st.GetPrimAtPath("/World/FOUPs").GetChildren():
            add_labels(p, ["pod_target" if p.GetName() == "TARGET" else "pod"], instance_name="class")
        self.bg = {p.GetName(): SingleXFormPrim(str(p.GetPath())) for p in st.GetPrimAtPath("/World/FOUPs").GetChildren()
                   if p.GetName() != "TARGET" and not p.GetName().startswith("RACK_")}
        self.bg_home = {n: x.get_world_pose() for n, x in self.bg.items()}
        self.rack_foups = {n: SingleXFormPrim(f"/World/FOUPs/{n}") for n in ("RACK_S1", "RACK_S2", "RACK_S3", "RACK_S4")}
        self.target = SingleXFormPrim("/World/FOUPs/TARGET")
        self.shell = {p.GetName(): UsdGeom.Gprim(st.GetPrimAtPath(f"{p.GetPath()}/Shell")).GetDisplayColorAttr()
                      for p in st.GetPrimAtPath("/World/FOUPs").GetChildren() if st.GetPrimAtPath(f"{p.GetPath()}/Shell").IsValid()}
        self.pod_state = {}
        if POD_COLORS:                                         # 장면이 처음부터 놓아 둔 Pod(선반 · 포트)는 몸통에 재질(/World/Looks/plastic_*)이 붙어 있어
            from pxr import UsdShade                           # 색 값(displayColor)이 무시되고 회색으로 남음 -> 몸통 재질을 뗌 (2026-12-14 미리보기에서 발견)
            for n in self.shell:
                sp = st.GetPrimAtPath(f"/World/FOUPs/{n}/Shell")
                UsdShade.MaterialBindingAPI(sp).UnbindAllBindings()
                if UsdShade.MaterialBindingAPI(sp).ComputeBoundMaterial()[0]:
                    print(f"[DATA] 경고: {n} 몸통 재질이 안 떼어짐", flush=True)
        if _os.environ.get("FAB_POD_DEBUG"):
            from pxr import UsdShade
            for n in ("N2_L1_1", "RACK_S1", "TARGET"):
                pr = st.GetPrimAtPath(f"/World/FOUPs/{n}")
                print("[DBG]", n, pr.IsValid(), pr.IsInstance(), [c.GetName() for c in pr.GetChildren()], flush=True)
                for q in Usd.PrimRange(pr):
                    if q.IsA(UsdGeom.Gprim):
                        mb = UsdShade.MaterialBindingAPI(q).ComputeBoundMaterial()[0]
                        print("[DBG]   ", q.GetPath(), UsdGeom.Gprim(q).GetDisplayColorAttr().Get(), "재질", mb.GetPath() if mb else None, "proxy", q.IsInstanceProxy(), flush=True)
            print("[DBG] shell 수", len(self.shell), "FOUP 수", len(st.GetPrimAtPath("/World/FOUPs").GetChildren()), flush=True)
        self.lights = []
        for p in st.GetPrimAtPath("/World/Lights").GetChildren():
            a, c = p.GetAttribute("inputs:intensity"), p.GetAttribute("inputs:color")
            if a and a.Get() is not None:
                self.lights.append((a, float(a.Get()), c if c and c.Get() is not None else None))
        self.places = self._places()
        self.env_boxes = self._env_boxes()
        self.body_local = self._body_local()
        # 카메라 <- gripper_fixed (Orbbec 에셋이 cm 단위라 축척 0.01 이 섞임 -> 회전만 정규화)
        xc = UsdGeom.XformCache()
        M = np.array(xc.ComputeRelativeTransform(st.GetPrimAtPath(CAM), st.GetPrimAtPath(f"{MANIP}/links/gripper_fixed"))[0]).T
        R = M[:3, :3] / np.linalg.norm(M[:3, :3], axis=0)
        self.T_gf_cam = T_of(M[:3, 3], R)

    def _places(self):
        """[(이름, 종류, 바닥 가운데 xyz, Pod yaw rad)] — Pod 로컬 -y(앞면)가 로봇 쪽"""
        out = []
        for sh in self.points["shelves"]:
            for s in sh["slots"]:
                out.append((s["name"], "shelf", np.array(s["xyz"], float), math.radians(s["yaw"])))
        for tid, t in self.points["tools"].items():
            for p in t["ports"]:
                out.append((p["name"], "port", np.array(p["xyz"], float), math.radians(self.PORT_FOUP_YAW)))
        for p in self.points["stocker"]["ports"]:
            out.append((p["name"], "stocker", np.array(p["xyz"], float), math.radians(-90.0)))
        return out

    def _env_boxes(self):
        """[(이름, obb)] 로봇 · FOUP 을 뺀 충돌체 (바닥 판 제외)"""
        bb = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render", "guide", "proxy"])
        out = []
        for p in Usd.PrimRange(self.stage.GetPrimAtPath("/World")):
            s = str(p.GetPath())
            if s.startswith(ROBOT) or s.startswith("/World/FOUPs") or not p.HasAPI(UsdPhysics.CollisionAPI):
                continue
            r = bb.ComputeWorldBound(p).ComputeAlignedRange()
            if r.IsEmpty() or r.GetMax()[2] < 0.02:
                continue
            out.append((s.replace("/World/", ""), G.box_to_obb(np.array(r.GetMin()), np.array(r.GetMax()))))
        return out

    def _body_local(self):
        """[(이름, lo, hi)] 차체 · 데크 · 랙 충돌 상자 (차체 좌표). 시작 자세(yaw π)에서 읽어 되돌림"""
        bb = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render", "guide", "proxy"])
        x, y, yaw = self.robot_pose
        Rinv = G.rotz(-yaw)
        out = []
        for root in (f"{ROBOT}/links/base_link/collision", f"{ROBOT}/links/base_link/current_rack"):
            for p in Usd.PrimRange(self.stage.GetPrimAtPath(root)):
                if not p.HasAPI(UsdPhysics.CollisionAPI) or "flat_arm_mount" in str(p.GetPath()):
                    continue
                r = bb.ComputeWorldBound(p).ComputeAlignedRange()
                if r.IsEmpty():
                    continue
                c = np.array([[a, b] for a, b in zip(r.GetMin(), r.GetMax())])
                pts = np.array([[c[0, i], c[1, j], c[2, k]] for i in (0, 1) for j in (0, 1) for k in (0, 1)])
                loc = (Rinv @ (pts - [x, y, ROBOT_Z]).T).T
                out.append((p.GetName(), loc.min(0), loc.max(0)))
        return out

    # ---------- 놓기 ----------
    def post_reset(self):
        for p in self.stage.Traverse():                      # 물리 장면은 World 가 /physicsScene 에 만듦 (/World 밖)
            if p.IsA(UsdPhysics.Scene):
                UsdPhysics.Scene(p).CreateGravityMagnitudeAttr(0.0)
        super().post_reset()
        x, y, yaw = self.robot_pose
        self.robot.set_world_pose(np.array([x, y, ROBOT_Z]), yaw_q(yaw))
        self.robot.set_linear_velocity(np.zeros(3))
        self.robot.set_angular_velocity(np.zeros(3))
        self.root = SingleXFormPrim(ROBOT)
        self.gf = SingleXFormPrim(f"{MANIP}/links/gripper_fixed")
        T_root = T_of(np.array([*self.robot_pose[:2], ROBOT_Z]), G.rotz(self.robot_pose[2]))
        p, q = self.inertia.get_world_pose()
        self.T_root_inertia = np.linalg.inv(T_root) @ T_of(p, G.quat_to_R(q))

    def body_obbs(self, rp):
        x, y, yaw = rp
        R = G.rotz(yaw)
        t = np.array([x, y, ROBOT_Z])
        return [(n, G.box_to_obb(lo, hi, R, t)) for n, lo, hi in self.body_local]

    def inertia_pose(self, rp):
        T = T_of(np.array([rp[0], rp[1], ROBOT_Z]), G.rotz(rp[2])) @ self.T_root_inertia
        return T[:3, 3], G.R_to_quat(T[:3, :3])

    def rack_slot_world(self, rp, slot):
        sx, sy, sz = G.RACK[slot]
        p = np.array([rp[0], rp[1], ROBOT_Z]) + G.rotz(rp[2]) @ np.array([sx, sy, sz + 0.001])
        return p, rp[2] + math.radians(G.RACK_FOUP_YAW)

    def pose_robot(self, rp, arm_q, grip_q):
        """차체를 rp=(x, y, yaw) 로, 팔 관절을 arm_q 로 바로 놓음"""
        x, y, yaw = rp
        self.robot.set_world_pose(np.array([x, y, ROBOT_Z]), yaw_q(yaw))
        self.robot.set_linear_velocity(np.zeros(3))
        self.robot.set_angular_velocity(np.zeros(3))
        idx = np.array(self.arm_idx + [self.grip_idx])
        self.robot.set_joint_positions(np.append(arm_q, grip_q), joint_indices=idx)
        self.robot.set_joint_velocities(np.zeros(len(idx)), joint_indices=idx)
        self.robot.apply_action(self._action(arm_q, grip_q))

    def set_scene(self, rng, rp, target, bg_p, rack_p, light, tint):
        """대상 Pod · 배경 FOUP · 랙 FOUP · 조명. target = (xyz, yaw, 랙 칸 이름 or None)"""
        tp, tyaw, rack_slot = target
        if POD_COLORS:                                         # 모든 Pod 에 상태 색을 무작위로 (색 값은 조금 흔듦: 실제 색 · 조명 차이)
            from pxr import Gf
            for n, attr in self.shell.items():
                s_ = "before" if rng.random() < 0.5 else "after"
                c_ = np.clip(np.asarray(POD_COLOR[s_]) * rng.uniform(0.85, 1.15, 3) + rng.uniform(-0.02, 0.02, 3), 0, 1)
                attr.Set([Gf.Vec3f(*[float(x) for x in c_])])
                self.pod_state[n] = s_
        self.target.set_world_pose(tp, yaw_q(tyaw))
        for n, x in self.bg.items():
            hp, hq = self.bg_home[n]
            near = np.linalg.norm(np.asarray(hp)[:2] - tp[:2]) < 0.25 and abs(hp[2] - tp[2]) < 0.2
            x.set_world_pose(HIDDEN if near or rng.random() > bg_p else hp, hq)
        for n, x in self.rack_foups.items():
            s = n[5:]
            if s == rack_slot or rng.random() > rack_p:
                x.set_world_pose(HIDDEN + [0, 0, -1], yaw_q(0.0))
            else:
                p, fy = self.rack_slot_world(rp, s)
                x.set_world_pose(p, yaw_q(fy))
        for a, base, c in self.lights:
            a.Set(base * light)
            if c is not None:
                from pxr import Gf
                c.Set(Gf.Vec3f(*tint))

    def cam_world(self):
        """렌더된 카메라 세계 자세 (USD 카메라: -Z 를 봄, +Y 위) — Fabric 의 링크 자세에서 읽음
        (차체를 옮기면 물리는 바로 바뀌지만 USD 는 그대로라 USD 로 읽으면 안 됨)"""
        if not hasattr(self, "_gfv"):
            from isaacsim.core.prims import XFormPrim
            self._gfv = XFormPrim([f"{MANIP}/links/gripper_fixed"])
        p, q = self._gfv.get_world_poses(usd=False)
        return T_of(np.asarray(p[0]), G.quat_to_R(np.asarray(q[0]))) @ self.T_gf_cam

    def wrist_world(self):
        p, q = self.wrist.get_world_pose()
        return T_of(np.asarray(p), G.quat_to_R(q))

    @staticmethod
    def K():
        fx = IMG_W * 2.97 / 5.539
        return [[fx, 0, IMG_W / 2], [0, fx, IMG_H / 2], [0, 0, 1]]
