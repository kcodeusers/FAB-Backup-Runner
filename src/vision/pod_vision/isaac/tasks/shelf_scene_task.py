"""Task: 선반 칸 3개(가운데 + 양옆)에 Pod · 오픈 카세트 · 이물질 · 빈 칸을 무작위로 놓는 장면 (CP2 선반 판별 데이터용)

    치수는 cp2_shelf_bench.py 의 numpy 장면과 같음 (mm 로 적고 m 로 만듦)
        POD      : Entegris A200 (몸체 254, AK 플랜지 271.4 -> 279.3, 플랜지 144 / 목 28 / 받침판 114)
                   U 조건 절반은 M200 (몸체 250.2, 플랜지 282.8 -> 291.1)
        CASSETTE : 옆벽 215 (U 조건 절반 240), H-bar 190, 맨 위 웨이퍼 196
        FOREIGN  : 상자 · 공구함(막대 손잡이) · 카세트와 비슷한 상자(H/U)
    조건 N 정상 / H 현장(투명 셸, 비슷한 상자, 위에 올린 병 · 와이퍼, 어두움 · 반사광) / U 현장 + 못 본 변형
"""
import math

import numpy as np
from isaacsim.core.api.tasks import BaseTask
from isaacsim.core.utils.stage import get_current_stage
from pxr import Gf, Sdf, UsdGeom, UsdLux, UsdShade

PITCH = 0.380
LABELS = ("POD", "CASSETTE", "FOREIGN", "EMPTY")
SHELL = {"amber": (0.80, 0.47, 0.16), "green": (0.31, 0.67, 0.35), "aqua": (0.35, 0.71, 0.75), "clear": (0.9, 0.9, 0.92)}
PALETTE = [(0.72, 0.55, 0.35), (0.62, 0.45, 0.28), (0.92, 0.92, 0.90), (0.25, 0.43, 0.67), (0.75, 0.2, 0.2),
           (0.3, 0.3, 0.32), (0.85, 0.8, 0.3), (0.4, 0.6, 0.4)]


class ShelfSceneTask(BaseTask):
    def __init__(self, cam_h_mm=650.0, focal_px=600.0, img=640, name="shelf_scene_task"):
        super().__init__(name=name)
        self.cam_h, self.f, self.img = cam_h_mm, focal_px, img
        self._mats = {}
        self.gt, self.clear_polys = "EMPTY", []

    # ---------------- 장면 ----------------
    def set_up_scene(self, scene):
        super().set_up_scene(scene)
        st = self.stage = get_current_stage()
        UsdGeom.Xform.Define(st, "/World/Shelf")
        self.shelf = self._cube("/World/Shelf/Plate", (0, 0, -0.01), (1.6, 1.2, 0.02), self._mat("shelf", (0.6, 0.6, 0.62)))
        for k in (-1, 0, 1, 2):
            self._cube(f"/World/Shelf/Div{k + 1}", ((k - 0.5) * PITCH, 0, 0.0005), (0.006, 1.2, 0.001),
                       self._mat("div", (0.45, 0.45, 0.45)))
        cam = UsdGeom.Camera.Define(st, "/World/WristCam")
        ap = 20.955
        cam.CreateHorizontalApertureAttr(ap)
        cam.CreateVerticalApertureAttr(ap)
        cam.CreateFocalLengthAttr(self.f * ap / self.img)
        cam.CreateClippingRangeAttr(Gf.Vec2f(0.01, 10.0))
        UsdGeom.XformCommonAPI(cam).SetTranslate(Gf.Vec3d(0, 0, self.cam_h / 1000))   # 아래(-Z)를 봄, 영상 위 = +Y
        self.dome = UsdLux.DomeLight.Define(st, "/World/Dome")
        self.sun = UsdLux.DistantLight.Define(st, "/World/Sun")
        self.spot = UsdLux.SphereLight.Define(st, "/World/Glare")
        self.spot.CreateRadiusAttr(0.001)
        self.spot.CreateTreatAsPointAttr(True)     # 빛 모양은 안 찍히고 반사광만

    def _mat(self, key, color, opacity=1.0, rough=0.5, metal=0.0):
        if key in self._mats:
            return self._mats[key]
        path = f"/World/Looks/{key}"
        m = UsdShade.Material.Define(self.stage, path)
        sh = UsdShade.Shader.Define(self.stage, path + "/S")
        sh.CreateIdAttr("UsdPreviewSurface")
        sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
        sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(rough)
        sh.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(metal)
        sh.CreateInput("opacity", Sdf.ValueTypeNames.Float).Set(opacity)
        m.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
        self._mats[key] = m
        return m

    def _glass(self):
        """투명 폴리카보네이트 셸: Isaac 기본 OmniGlass (UsdPreviewSurface opacity 는 RTX 에서 불투명으로 나옴)"""
        if "glass" not in self._mats:
            import omni.kit.commands
            path = "/World/Looks/pc_glass"
            omni.kit.commands.execute("CreateMdlMaterialPrim", mtl_url="OmniGlass.mdl", mtl_name="OmniGlass", mtl_path=path)
            sh = UsdShade.Shader(self.stage.GetPrimAtPath(path + "/Shader"))
            sh.CreateInput("glass_ior", Sdf.ValueTypeNames.Float).Set(1.58)
            sh.CreateInput("glass_color", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(0.95, 0.95, 0.97))
            sh.CreateInput("frosting_roughness", Sdf.ValueTypeNames.Float).Set(0.05)
            self._mats["glass"] = UsdShade.Material(self.stage.GetPrimAtPath(path))
        return self._mats["glass"]

    def _xf(self, path, x, y, yaw):
        p = UsdGeom.Xform.Define(self.stage, path)
        api = UsdGeom.XformCommonAPI(p)
        api.SetTranslate(Gf.Vec3d(x, y, 0))
        api.SetRotate(Gf.Vec3f(0, 0, math.degrees(yaw)))
        return p

    def _cube(self, path, c, size, mat):
        g = UsdGeom.Cube.Define(self.stage, path)
        g.CreateSizeAttr(1.0)
        api = UsdGeom.XformCommonAPI(g)
        api.SetTranslate(Gf.Vec3d(*c))
        api.SetScale(Gf.Vec3f(*size))
        UsdShade.MaterialBindingAPI.Apply(g.GetPrim()).Bind(mat)
        return g

    def _cyl(self, path, c, r, h, mat):
        g = UsdGeom.Cylinder.Define(self.stage, path)
        g.CreateRadiusAttr(r)
        g.CreateHeightAttr(h)
        UsdGeom.XformCommonAPI(g).SetTranslate(Gf.Vec3d(*c))
        UsdShade.MaterialBindingAPI.Apply(g.GetPrim()).Bind(mat)
        return g

    def _box_mm(self, path, w, d, z0, z1, mat, x=0.0, y=0.0):
        return self._cube(path, (x / 1000, y / 1000, (z0 + z1) / 2000), (w / 1000, d / 1000, (z1 - z0) / 1000), mat)

    @staticmethod
    def _label(prim, cls):
        prim.CreateAttribute("semantic:Semantics:params:semanticType", Sdf.ValueTypeNames.String).Set("class")
        prim.CreateAttribute("semantic:Semantics:params:semanticData", Sdf.ValueTypeNames.String).Set(cls.lower())
        from pxr import Semantics
        Semantics.SemanticsAPI.Apply(prim, "Semantics")

    # ---------------- 물체 ----------------
    def _pod(self, root, rng, cond, x, y, yaw):
        self._xf(root, x, y, yaw)
        self._box_mm(f"{root}/Door", 283, 292, 0, 20, self._mat("door", (0.17, 0.17, 0.19), rough=0.6))
        shell = rng.choice(["amber", "green", "aqua"] + (["clear", "clear"] if cond != "N" else []))
        if rng.random() < 0.8 or shell == "clear":
            self._cassette(f"{root}/In", rng, cond, z_off=20, tall=False)
        m200 = cond == "U" and rng.random() < 0.5
        body, fb, ft = (250.2, 282.8, 291.1) if m200 else (254.0, 271.4, 279.3)
        mat = self._glass() if shell == "clear" else self._mat(f"shell_{shell}", SHELL[shell], 0.7, rough=0.15)
        self._box_mm(f"{root}/Shell", 273, 282, 20, body, mat)
        blk = self._mat("black", (0.05, 0.05, 0.06), rough=0.4)
        self._box_mm(f"{root}/Mount", 114, 114, body, body + 3, blk)
        self._box_mm(f"{root}/Neck", 28, 28, body + 3, fb, blk)
        self._box_mm(f"{root}/Flange", 144, 144, fb, ft, blk)
        if shell == "clear":
            c, s = math.cos(yaw), math.sin(yaw)
            pts = [(x * 1000 + c * a - s * b, y * 1000 + s * a + c * b) for a, b in
                   ((-136.5, -141), (136.5, -141), (136.5, 141), (-136.5, 141))]
            self.clear_polys.append((pts, body))
        return body

    def _cassette(self, root, rng, cond, z_off=0.0, tall=True, x=0.0, y=0.0, yaw=0.0):
        if tall:
            self._xf(root, x, y, yaw)
        else:
            UsdGeom.Xform.Define(self.stage, root)
        wall = 240.0 if tall and cond == "U" and rng.random() < 0.5 else 215.0
        pl = self._mat("cas", (0.78, 0.78, 0.8), rough=0.5)
        for k, dx in enumerate((-112, 112)):
            self._box_mm(f"{root}/Wall{k}", 16, 250, z_off, z_off + wall, pl, x=dx)
        for k, dy in enumerate((-117, 117)):
            self._box_mm(f"{root}/Bar{k}", 240, 16, z_off, z_off + 190, pl, y=dy)
        wf = self._mat("wafer", (0.75, 0.75, 0.8), rough=0.08, metal=1.0)
        for k in range(3):
            self._cyl(f"{root}/Wafer{k}", (0, 0.002 * k, (z_off + 190.5 - 6 * k) / 1000), 0.1 - 0.001 * k, 0.011, wf)
        return z_off + wall

    def _foreign(self, root, rng, cond, x, y, yaw):
        self._xf(root, x, y, yaw)
        kind = rng.choice(["box", "toolbox"] + (["lookalike", "lookalike"] if cond != "N" else []))
        if kind == "lookalike":
            w, d, h = rng.uniform(215, 265), rng.uniform(215, 265), rng.uniform(185, 230)
        else:
            w, d, h = rng.uniform(120, 330), rng.uniform(120, 330), rng.uniform(40, 300)
        k = int(rng.integers(len(PALETTE)))
        self._box_mm(f"{root}/Body", w, d, 0, h, self._mat(f"pal{k}", PALETTE[k], rough=rng.choice([0.3, 0.7])))
        if kind == "toolbox" or (kind == "lookalike" and rng.random() < 0.3):
            self._box_mm(f"{root}/Bar", min(w, d) * 0.6, 25, h, h + 35, self._mat("black", (0.05, 0.05, 0.06)))
        if kind == "lookalike" and rng.random() < 0.5:
            self._box_mm(f"{root}/Tape", w, 40, h, h + 1, self._mat("tape", (0.6, 0.4, 0.25), rough=0.2))

    # ---------------- 무작위 배치 ----------------
    def randomize(self, rng, cond):
        st = self.stage
        if st.GetPrimAtPath("/World/Objs"):
            st.RemovePrim("/World/Objs")
        UsdGeom.Xform.Define(st, "/World/Objs")
        self.clear_polys = []
        g = float(rng.uniform(0.5, 0.68))
        self._mats.pop("shelf_r", None)
        UsdShade.MaterialBindingAPI(self.shelf.GetPrim()).Bind(self._mat(f"shelf{int(g * 20)}", (g, g, g + 0.02)))
        for sx in (-1, 1, 0):
            cls = LABELS[rng.choice(4, p=[0.4, 0.2, 0.2, 0.2])]
            if sx == 0:
                self.gt = cls
            if cls == "EMPTY":
                continue
            x, y = sx * PITCH + rng.normal(0, 0.008), rng.normal(0, 0.008)
            yaw = math.radians(rng.normal(0, 2))
            root = f"/World/Objs/S{sx + 1}"
            top = None
            if cls == "POD":
                top = self._pod(root, rng, cond, x, y, yaw)
            elif cls == "CASSETTE":
                top = self._cassette(root, rng, cond, x=x, y=y, yaw=yaw)
            else:
                self._foreign(root, rng, cond, x, y, yaw)
            self._label(st.GetPrimAtPath(root), cls)
            if sx == 0 and cond != "N" and top is not None and rng.random() < 0.25:     # 위에 올려둔 물건 (라벨 없음)
                if cls == "POD":
                    self._cyl("/World/Objs/Bottle", (x + rng.choice([-0.104, 0.104]), y + rng.choice([-0.104, 0.104]),   # 플랜지(72) 밖
                                                     (top + 60) / 1000), 0.032, 0.12, self._mat("bottle", (0.9, 0.6, 0.25), 0.6, 0.1))
                else:
                    w = self._cube("/World/Objs/Wiper", (x, y, (top + 1) / 1000), (0.22, 0.16, 0.002), self._mat("wiper", (0.96, 0.96, 0.96)))
                    UsdGeom.XformCommonAPI(w).SetRotate(Gf.Vec3f(0, 0, float(rng.uniform(0, 180))))
        # 조명: N 정상 / H, U 는 절반 어두움 + 절반 반사광
        dark = cond != "N" and rng.random() < 0.5
        self.dome.GetIntensityAttr().Set(float(rng.uniform(80, 160) if dark else rng.uniform(250, 500)))
        self.sun.GetIntensityAttr().Set(float(rng.uniform(0.2, 0.5) if dark else rng.uniform(0.7, 1.6)))
        UsdGeom.XformCommonAPI(self.sun).SetRotate(Gf.Vec3f(float(rng.uniform(-35, 35)), float(rng.uniform(-35, 35)), 0))
        glare = cond != "N" and rng.random() < 0.5
        self.spot.GetIntensityAttr().Set(float(rng.uniform(150, 600)) if glare else 0.0)
        UsdGeom.XformCommonAPI(self.spot).SetTranslate(Gf.Vec3d(float(rng.uniform(-0.15, 0.15)), float(rng.uniform(-0.15, 0.15)), 0.62))
        return self.gt

    def clear_mask(self):
        """투명 셸 윗면이 영상에서 차지하는 영역 (깊이 센서가 셸에서 실패하는 곳 모델링용)"""
        import cv2
        m = np.zeros((self.img, self.img), np.uint8)
        for pts, z in self.clear_polys:
            s = self.f / (self.cam_h - z)
            uv = [(self.img / 2 + px * s, self.img / 2 - py * s) for px, py in pts]
            cv2.fillPoly(m, [np.round(uv).astype(np.int32)], 255)
        return m

    def get_observations(self):
        return {"gt": self.gt}
