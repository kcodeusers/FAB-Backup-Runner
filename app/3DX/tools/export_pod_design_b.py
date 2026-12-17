"""Convert the five Design B FOUP skins and their USD materials to embedded glTF textures."""
from functools import lru_cache
from io import BytesIO
from pathlib import Path

from PIL import Image, ImageOps
from pxr import Usd, UsdGeom, UsdShade

from export_assets import MODELS, REPO, read_scene, write_glb


DESIGN = REPO / "isaacpjt/scenarios/integration_2nd/assets/foup_design_b"


@lru_cache
def web_image(file, channel):
    with Image.open(file) as source:
        image = source.convert("RGB")
    resolution = {"diffuseColor": 512, "normal": 256, "roughness": 128}[channel]
    image.thumbnail((resolution, resolution), Image.Resampling.LANCZOS)
    data = BytesIO()
    if channel == "diffuseColor":
        image.save(data, "JPEG", quality=93, subsampling=0, optimize=True)
        mime = "image/jpeg"
    else:
        red, green, blue = image.split()
        if channel == "normal":
            # Inverting V for glTF reverses the bitangent.
            image = Image.merge("RGB", (red, ImageOps.invert(green), blue))
        else:
            # USD samples the red channel and glTF stores roughness in green.
            white = Image.new("L", image.size, 255)
            image = Image.merge("RGB", (white, red, white))
        image.save(data, "PNG", optimize=True)
        mime = "image/png"
    return Path(file).stem, data.getvalue(), mime


def export(variant, tone):
    stage = Usd.Stage.Open(str(DESIGN / f"foup_design_b_{variant}.usda"))
    batches = read_scene(stage, lambda path: "Skin" if Path(path).name.startswith("Skin_") else "Pod", .0005)
    body = {key: value for key, value in batches.items() if key[0] == "Pod"}
    skins = []
    for side in ("door", "back", "left", "right", "top"):
        name = f"Skin_{side}"
        prim = stage.GetPrimAtPath(f"/Foup/{name}")
        mesh = UsdGeom.Mesh(prim)
        points = mesh.GetPointsAttr().Get()
        uv = UsdGeom.PrimvarsAPI(prim).GetPrimvar("st").ComputeFlattened()
        if len(points) != 4 or len(uv) != 4 or list(mesh.GetFaceVertexIndicesAttr().Get()) != [0, 1, 2, 3]:
            raise ValueError(f"Expected one textured quad for {name}")
        material, _ = UsdShade.MaterialBindingAPI(prim).ComputeBoundMaterial()
        shader, _, _ = material.ComputeSurfaceSource()
        maps = {}
        for channel in ("diffuseColor", "roughness", "normal"):
            source, _, _ = shader.GetInput(channel).GetConnectedSource()
            file = source.GetInput("file").Get().resolvedPath
            maps[channel] = web_image(file, channel)
        skins.append((name, points, uv, maps, shader.GetInput("metallic").Get()))
    write_glb(MODELS / f"pod-{tone}.glb", body, skins)


if __name__ == "__main__":
    export("raw", "raw")
    export("done", "complete")
