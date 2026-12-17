"""Headless Isaac Sim preview renderer for standalone foup_design_b package."""
from pathlib import Path
from isaacsim import SimulationApp

app = SimulationApp({"headless": True, "width": 1600, "height": 1000})

import cv2
import numpy as np
import omni.replicator.core as rep
import omni.usd
from pxr import Gf, UsdGeom, UsdLux

PKG = Path(__file__).resolve().parent
OUT = PKG / "preview"
OUT.mkdir(parents=True, exist_ok=True)

omni.usd.get_context().new_stage()
st = omni.usd.get_context().get_stage()
UsdGeom.SetStageUpAxis(st, UsdGeom.Tokens.z)
UsdGeom.SetStageMetersPerUnit(st, 1.0)
UsdGeom.Xform.Define(st, "/World")

dome = UsdLux.DomeLight.Define(st, "/World/Dome")
dome.CreateIntensityAttr(1000)

key = UsdLux.DistantLight.Define(st, "/World/Key")
key.CreateIntensityAttr(2600)
UsdGeom.Xformable(key).AddRotateXYZOp().Set(Gf.Vec3f(48, 0, 32))

ground = UsdGeom.Cube.Define(st, "/World/Ground")
ground.CreateSizeAttr(1.0)
UsdGeom.Xformable(ground).AddTranslateOp().Set(Gf.Vec3d(0, 0, -0.01))
UsdGeom.Xformable(ground).AddScaleOp().Set(Gf.Vec3f(4, 4, 0.02))
ground.CreateDisplayColorAttr([Gf.Vec3f(0.68, 0.69, 0.71)])

# Left (+x from +y camera): Done (Green, wafers visible), Right (-x from +y camera): Raw (Orange, empty)
items = [
    ("Pod_Done", "foup_design_b_done.usda", 0.20, 0.0),
    ("Pod_Raw", "foup_design_b_raw.usda", -0.20, 0.0),
]
for name, usd_name, x, yaw in items:
    p = st.DefinePrim(f"/World/{name}", "Xform")
    p.GetReferences().AddReference(str(PKG / usd_name))
    xf = UsdGeom.Xformable(p)
    xf.ClearXformOpOrder()
    xf.AddTranslateOp().Set(Gf.Vec3d(x, 0.0, 0.0))
    xf.AddRotateZOp().Set(float(yaw))

shots = [
    ("front_iso.png", (0.72, 1.08, 0.60), (0.0, 0.0, 0.11)),
    ("back_iso.png", (-0.72, -1.08, 0.60), (0.0, 0.0, 0.11)),
    ("front.png", (0.0, 1.32, 0.24), (0.0, 0.0, 0.11)),
    ("side.png", (1.28, 0.12, 0.28), (0.0, 0.0, 0.11)),
]
for fname, eye, tgt in shots:
    cam = rep.create.camera(position=eye, look_at=tgt, focal_length=50.0, clipping_range=(0.05, 100.0))
    rp = rep.create.render_product(cam, (1600, 1000))
    an = rep.AnnotatorRegistry.get_annotator("rgb")
    an.attach([rp])
    for _ in range(35):
        rep.orchestrator.step(delta_time=0.0, pause_timeline=False)
    img = np.asarray(an.get_data())[..., :3]
    out_file = OUT / fname
    cv2.imwrite(str(out_file), cv2.cvtColor(img, cv2.COLOR_RGB2BGR))
    print("Saved:", out_file, img.shape, float(img.mean()), flush=True)

app.close()
