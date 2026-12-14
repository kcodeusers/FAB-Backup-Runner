"""Task: Pod 6D 자세 학습 데이터용 장면 — 실습 섹터 + 손목 카메라(그리퍼 손가락 포함)만 띄움 (팔 없음)

    다가가기 위치(Pod 정면 앞 0.2~0.5 m)에서 손목 Gemini 2 가 보는 화면을 찍기 위한 것.
    로봇 팔은 움직이지 않고, 계획기와 같은 식(fabmover2.wrist_target)으로 손목 자세를 정한 뒤
    카메라 + 그리퍼 상자(손가락 · 뿌리 · 몸체)를 그 자리에 둠 -> 손가락이 화면을 가리는 모습까지 같음.
    카메라 위치는 fabmover2 의 FAB_CAMERA(front 기본) 값 -> 새 로봇에서 바뀌면 그 숫자만 바꾸면 됨.

    대상 Pod("TARGET") 하나를 칸 · 로드포트 · 스토커 포트로 옮겨 가며 찍음. 다른 FOUP 은 옆 칸 배경(무작위로 보임/숨김).
    물리는 쓰지 않음(강체 끔) — 위치는 정답 그대로.
"""
import math
import os

import numpy as np
from isaacsim.core.prims import SingleXFormPrim
from isaacsim.core.utils.semantics import add_labels
from pxr import Gf, Usd, UsdGeom, UsdLux, UsdPhysics

os.environ.setdefault("FAB_CAMERA", "front")
from common import fabmover2 as G  # noqa: E402
from tasks.practice_sector_task import PracticeSectorTask  # noqa: E402

IMG_W, IMG_H = 640, 400          # Gemini 2 RGB 를 줄인 크기 (16:10)
HFOV_DEG = 86.0                  # Gemini 2 RGB 수평 화각 (공식 86 x 55°)
FX = IMG_W / 2 / math.tan(math.radians(HFOV_DEG / 2))
SHELL_FACE_Y = -0.1121           # Pod 몸체 앞면(카메라 쪽) 로컬 y
HIDDEN = np.array([0.0, 0.0, -50.0])


def quat_from_R(R):
    """회전 행렬 -> (w, x, y, z)"""
    t = np.trace(R)
    if t > 0:
        s = math.sqrt(t + 1.0) * 2
        return np.array([0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s])
    i = int(np.argmax(np.diag(R)))
    j, k = (i + 1) % 3, (i + 2) % 3
    s = math.sqrt(1.0 + R[i, i] - R[j, j] - R[k, k]) * 2
    q = np.zeros(4)
    q[0] = (R[k, j] - R[j, k]) / s
    q[1 + i] = 0.25 * s
    q[1 + j] = (R[j, i] + R[i, j]) / s
    q[1 + k] = (R[k, i] + R[i, k]) / s
    return q


def rot_xyz(rx, ry, rz):
    cx, sx, cy, sy, cz, sz = math.cos(rx), math.sin(rx), math.cos(ry), math.sin(ry), math.cos(rz), math.sin(rz)
    return (np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]]) @ np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])
            @ np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]]))


class PodDataTask(PracticeSectorTask):
    TEST_ONLY_SHELF = "E4"       # 처음 보는 장소 시험용 (학습 · 검증에 안 씀)

    def __init__(self, name="pod_data_task"):
        super().__init__(name=name)

    # ---------- 장면 ----------
    def set_up_scene(self, scene):
        super().set_up_scene(scene)
        st = self.stage
        self._add_foup("TARGET", tuple(HIDDEN), 0.0)
        for p in Usd.PrimRange(st.GetPrimAtPath("/World/FOUPs")):          # 물리 안 씀: 놓은 자리 그대로
            if p.HasAPI(UsdPhysics.RigidBodyAPI):
                UsdPhysics.RigidBodyAPI(p).CreateRigidBodyEnabledAttr(False)
        for p in st.GetPrimAtPath("/World/FOUPs").GetChildren():
            add_labels(p, ["pod_target" if p.GetName() == "TARGET" else "pod"], instance_name="class")
        self.bg_foups = {p.GetName(): SingleXFormPrim(str(p.GetPath())) for p in st.GetPrimAtPath("/World/FOUPs").GetChildren()
                         if p.GetName() != "TARGET"}
        self.bg_home = {n: x.get_world_pose() for n, x in self.bg_foups.items()}
        self.target = SingleXFormPrim("/World/FOUPs/TARGET")
        # 손목 틀: 카메라 + 그리퍼 상자 (보이기만, 충돌 없음)
        UsdGeom.Xform.Define(st, "/World/Rig")
        self.rig = SingleXFormPrim("/World/Rig")
        cam = UsdGeom.Camera.Define(st, "/World/Rig/Cam")
        ap = 20.955
        cam.CreateHorizontalApertureAttr(ap)
        cam.CreateVerticalApertureAttr(ap * IMG_H / IMG_W)
        cam.CreateFocalLengthAttr(FX * ap / IMG_W)
        cam.CreateClippingRangeAttr(Gf.Vec2f(0.01, 20.0))
        self.T_wrist_cam = self._cam_in_wrist()
        UsdGeom.Xformable(cam).AddTransformOp().Set(Gf.Matrix4d(self.T_wrist_cam.T.tolist()))
        for n, (lo, hi) in G.gripper_boxes(G.Q_INSERT).items():
            if "gemini" in n or "cam" in n:
                continue
            lo, hi = np.array(lo), np.array(hi)
            self._box(f"/World/Rig/G_{n}", tuple((lo + hi) / 2), tuple(hi - lo), (0.22, 0.23, 0.25))
        self.lights = []
        for p in st.GetPrimAtPath("/World/Lights").GetChildren():
            a = p.GetAttribute("inputs:intensity")
            if a and a.Get() is not None:
                self.lights.append((a, float(a.Get())))
        self.places = self._places()

    def _cam_in_wrist(self):
        """손목 좌표에서 카메라 (4x4). USD 카메라는 -Z 를 봄, 화면 위 = +Y. 앞면 카메라는 화면 위 = 손목 +y (세워 달아 90° 돌아간 화면)"""
        lens, tgt = np.array(G.CAM_TOP_LENS, float), np.array(G.CAM_TOP_TARGET, float)
        f = (tgt - lens) / np.linalg.norm(tgt - lens)
        up = np.array([0.0, 1.0, 0.0]) if G.CAMERA == "front" else np.array([1.0, 0.0, 0.0])
        z = -f
        x = np.cross(up, z)
        x /= np.linalg.norm(x)
        y = np.cross(z, x)
        T = np.eye(4)
        T[:3, :3] = np.column_stack([x, y, z])
        T[:3, 3] = lens + 0.002 * f
        return T

    def _places(self):
        """찍을 자리 목록: (장면 이름, 바닥 가운데 xyz, Pod yaw deg). Pod 로컬 -y(카메라 쪽)가 로봇이 오는 쪽"""
        out = []
        for sh in self.points["shelves"]:
            for s in sh["slots"]:
                out.append((s["name"], np.array(s["xyz"], float), float(s["yaw"])))
        for tid, t in self.points["tools"].items():
            for p in t["ports"]:
                out.append((p["name"], np.array(p["xyz"], float), 90.0))      # 로봇이 +x 쪽에서 옴
        for p in self.points["stocker"]["ports"]:
            out.append((p["name"], np.array(p["xyz"], float), -90.0))         # 로봇이 -x 쪽에서 옴
        return out

    # ---------- 무작위 배치 ----------
    def randomize(self, rng, place, cond):
        """place = (이름, xyz, yaw). cond = 조건 dict (아래 기본값 덮어씀). 정답 dict 반환"""
        c = dict(dist=(0.20, 0.50), pod_t=0.010, pod_r=3.0, stop_t=0.030, stop_yaw=5.0, stop_tilt=2.0,
                 light=(0.5, 1.5), s=(1, -1), bg_p=0.6)
        c.update(cond)
        name, xyz, yaw = place
        # Pod: 칸 안에서 위치 · 회전 오차
        pyaw = math.radians(yaw + rng.uniform(-c["pod_r"], c["pod_r"]))
        pp = xyz + np.r_[rng.uniform(-c["pod_t"], c["pod_t"], 2), 0.001]
        self.target.set_world_pose(pp, quat_from_R(rot_xyz(0, 0, pyaw)))
        T_w_pod = np.eye(4)
        T_w_pod[:3, :3], T_w_pod[:3, 3] = rot_xyz(0, 0, pyaw), pp
        # 배경 FOUP: 대상 자리에 있던 것은 숨김, 나머지는 bg_p 확률로 보임
        for n, x in self.bg_foups.items():
            hp, hq = self.bg_home[n]
            near = np.linalg.norm(np.asarray(hp)[:2] - xyz[:2]) < 0.25 and abs(hp[2] - xyz[2]) < 0.2
            x.set_world_pose(HIDDEN if near or rng.random() > c["bg_p"] else hp, hq)
        # 손목: 계획기의 다가가기 자세(명목 Pod 자세 기준) + 정차 오차
        s = int(rng.choice(c["s"]))
        d = rng.uniform(*c["dist"]) if isinstance(c["dist"], tuple) else c["dist"]
        p0, R0 = G.wrist_target(xyz, math.radians(yaw), s, G.Y_INSERT, back=0.0)
        lens0 = p0 + R0 @ self.T_wrist_cam[:3, 3]
        lens_local_y = (rot_xyz(0, 0, math.radians(yaw)).T @ (lens0 - xyz))[1]
        back = d - (SHELL_FACE_Y - lens_local_y)                               # 렌즈 ~ 몸체 앞면 거리 = d
        pw, Rw = G.wrist_target(xyz, math.radians(yaw), s, G.Y_INSERT, back=back)
        Rerr = rot_xyz(math.radians(rng.uniform(-c["stop_tilt"], c["stop_tilt"])),
                       math.radians(rng.uniform(-c["stop_tilt"], c["stop_tilt"])),
                       math.radians(rng.uniform(-c["stop_yaw"], c["stop_yaw"])))
        lens = pw + Rw @ self.T_wrist_cam[:3, 3]
        Rw2 = Rerr @ Rw
        pw2 = lens - Rw2 @ self.T_wrist_cam[:3, 3] + rng.uniform(-c["stop_t"], c["stop_t"], 3)   # 렌즈 둘레로 돌리고 옮김
        self.rig.set_world_pose(pw2, quat_from_R(Rw2))
        T_w_wrist = np.eye(4)
        T_w_wrist[:3, :3], T_w_wrist[:3, 3] = Rw2, pw2
        # 조명
        k = rng.uniform(*c["light"]) if isinstance(c["light"], tuple) else c["light"]
        for a, base in self.lights:
            a.Set(base * k)
        T_w_cam = T_w_wrist @ self.T_wrist_cam
        T_cam_pod_usd = np.linalg.inv(T_w_cam) @ T_w_pod
        T_cv = np.diag([1.0, -1.0, -1.0, 1.0]) @ T_cam_pod_usd                # OpenCV 카메라 (x 오른쪽, y 아래, z 앞)
        return {"scene": name, "s": s, "dist": round(float(d), 4), "light": round(float(k), 3),
                "T_cam_pod": T_cv.tolist(), "T_w_pod": T_w_pod.tolist(), "T_w_cam_usd": T_w_cam.tolist(),
                "pod_err": [float(v) for v in (pp - xyz)[:2]] + [math.degrees(pyaw) - yaw]}

    @staticmethod
    def K():
        return [[FX, 0, IMG_W / 2], [0, FX, IMG_H / 2], [0, 0, 1]]
