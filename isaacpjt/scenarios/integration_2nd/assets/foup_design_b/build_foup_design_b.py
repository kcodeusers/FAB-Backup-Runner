"""Standalone FOUP Pod Design B (Tinted Shell Pro) builder.

- Raw (미완, 주황): Amber-orange tinted polycarbonate shell, EMPTY cassette inside (no wafers).
- Done (완성, 초록): Emerald-green tinted polycarbonate shell, 13 silicon wafers visible inside.
- Zero extra geometry overhead: uses the same 5 lightweight quads (10 triangles total) + 1024x1024 PBR maps
  (albedo, tangent-space normal, roughness) over foup_base.usda.
- 100% self-contained package: copy the entire `foup_design_b/` folder to any Isaac Sim / USD project.
"""
from pathlib import Path
import shutil
import cv2
import numpy as np

PKG = Path(__file__).resolve().parent
TEX = PKG / "textures"
TEX.mkdir(parents=True, exist_ok=True)

# Source orthographic textures generated for Design B
BRAIN = Path("/home/hbc/.gemini/antigravity-cli/brain/44287910-f08f-48d6-a1a1-4c4e38a1e27d")
SRC = {
    "done_door": BRAIN / "foup_green_door_done_texture_1797406177653.jpg",
    "raw_door": BRAIN / "foup_orange_door_raw_texture_1797406183910.jpg",
    "done_side": BRAIN / "foup_green_side_with_wafers_fullbleed_1797406168683.jpg",
    "raw_side": BRAIN / "foup_orange_side_empty_fullbleed_1797406214406.jpg",
    "done_top": BRAIN / "foup_green_top_lid_texture_1797406212372.jpg",
    "raw_top": BRAIN / "foup_orange_top_lid_empty_texture_1797406283213.jpg",
    "done_back": BRAIN / "foup_green_rear_texture_fullbleed_1797406238214.jpg",
}
BASE_USD_SRC = PKG.parent / "foup" / "foup_custom.usda"

# Geometry constants matching foup_base.usda (meters)
SX, SY0, SY1, DX, DY1, Z0, Z1, E = 0.10625, -0.1121, 0.0901, 0.12625, 0.1121, 0.015, 0.213, 0.0006
RES = 1024


def load_square(path: Path, crop_pct: float = 0.0) -> np.ndarray:
    im = cv2.imread(str(path), cv2.IMREAD_COLOR)
    if im is None:
        raise FileNotFoundError(f"Missing source texture: {path}")
    h, w = im.shape[:2]
    if crop_pct > 0:
        dh, dw = int(h * crop_pct), int(w * crop_pct)
        im = im[dh:h - dh, dw:w - dw]
    return cv2.resize(im, (RES, RES), interpolation=cv2.INTER_AREA)


def green_to_amber_orange(im_bgr: np.ndarray) -> np.ndarray:
    """Shift emerald-green polycarbonate pixels to rich amber-orange while keeping neutral gray/black parts intact."""
    hsv = cv2.cvtColor(im_bgr, cv2.COLOR_BGR2HSV).astype(np.float32)
    h, s, v = hsv[..., 0], hsv[..., 1], hsv[..., 2]

    # Mask green-tinted polycarbonate pixels (OpenCV Hue: green ~35..95, noticeable saturation)
    green_mask = ((h >= 30) & (h <= 98) & (s >= 22)).astype(np.float32)
    green_mask = cv2.GaussianBlur(green_mask, (5, 5), 0)

    # Target amber-orange hue (~13 in OpenCV 0..179 scale) with slightly richer warm saturation & brightness
    target_h = 13.0 + (h - 60.0) * 0.18
    new_h = h * (1.0 - green_mask) + np.clip(target_h, 6.0, 22.0) * green_mask
    new_s = s * (1.0 - green_mask) + np.clip(s * 1.28 + 18.0, 0.0, 255.0) * green_mask
    new_v = v * (1.0 - green_mask) + np.clip(v * 1.12, 0.0, 255.0) * green_mask

    out_hsv = np.stack([new_h, new_s, new_v], axis=-1).astype(np.uint8)
    return cv2.cvtColor(out_hsv, cv2.COLOR_HSV2BGR)


def make_normal_map(im_bgr: np.ndarray, strength: float = 1.8) -> np.ndarray:
    """Generate a clean tangent-space normal map (OpenGL/USD +Y up) from multi-scale luminance gradients."""
    gray = cv2.cvtColor(im_bgr, cv2.COLOR_BGR2GRAY).astype(np.float32) / 255.0
    blur_fine = cv2.GaussianBlur(gray, (3, 3), 0)
    blur_med = cv2.GaussianBlur(gray, (9, 9), 0)
    height = 0.65 * blur_fine + 0.35 * blur_med

    gx = cv2.Sobel(height, cv2.CV_32F, 1, 0, ksize=3) * strength
    gy = cv2.Sobel(height, cv2.CV_32F, 0, 1, ksize=3) * strength

    nx = -gx
    ny = gy  # +Y up in USD UV space
    nz = np.ones_like(nx)
    norm = np.sqrt(nx * nx + ny * ny + nz * nz) + 1e-6
    nx, ny, nz = nx / norm, ny / norm, nz / norm

    # Pack to 0..255 (BGR for cv2.imwrite -> RGB in PNG is [nx, ny, nz])
    r = np.clip((nx * 0.5 + 0.5) * 255.0, 0, 255).astype(np.uint8)
    g = np.clip((ny * 0.5 + 0.5) * 255.0, 0, 255).astype(np.uint8)
    b = np.clip((nz * 0.5 + 0.5) * 255.0, 0, 255).astype(np.uint8)
    return np.stack([b, g, r], axis=-1)


def make_roughness_map(im_bgr: np.ndarray) -> np.ndarray:
    """Glossy polycarbonate (~0.16) where tinted color is present; satin/matte (~0.52) on neutral charcoal frame."""
    hsv = cv2.cvtColor(im_bgr, cv2.COLOR_BGR2HSV).astype(np.float32)
    s, v = hsv[..., 1], hsv[..., 2]

    # High saturation -> glossy tinted polycarbonate; low saturation -> matte charcoal frame / OHT plate
    poly_weight = np.clip((s - 25.0) / 70.0, 0.0, 1.0)
    poly_weight = cv2.GaussianBlur(poly_weight, (7, 7), 0)

    # Metallic silver highlights (bright & low saturation, e.g. barcode plate or wafer edges) -> medium-low roughness
    metal_weight = np.clip((v - 165.0) / 60.0, 0.0, 1.0) * (1.0 - poly_weight)

    rough = 0.52 * (1.0 - poly_weight) + 0.16 * poly_weight
    rough = rough * (1.0 - metal_weight) + 0.24 * metal_weight
    return np.clip(rough * 255.0, 0, 255).astype(np.uint8)


def quad(name: str, pts: list) -> str:
    p = ", ".join(f"({x:.5f}, {y:.5f}, {z:.5f})" for x, y, z in pts)
    return f'''
    def Mesh "Skin_{name}" (
        prepend apiSchemas = ["MaterialBindingAPI"]
    )
    {{
        int[] faceVertexCounts = [4]
        int[] faceVertexIndices = [0, 1, 2, 3]
        point3f[] points = [{p}]
        texCoord2f[] primvars:st = [(0, 0), (1, 0), (1, 1), (0, 1)] (
            interpolation = "vertex"
        )
        uniform token subdivisionScheme = "none"
        uniform bool doubleSided = 1
        rel material:binding = </Foup/Looks/Skin_{name}>
    }}
'''


def pbr_material(name: str, prefix: str) -> str:
    m = f"/Foup/Looks/Skin_{name}"
    return f'''
        def Material "Skin_{name}"
        {{
            token outputs:surface.connect = <{m}/Shader.outputs:surface>

            def Shader "Shader"
            {{
                uniform token info:id = "UsdPreviewSurface"
                color3f inputs:diffuseColor.connect = <{m}/AlbedoTex.outputs:rgb>
                float inputs:roughness.connect = <{m}/RoughTex.outputs:r>
                normal3f inputs:normal.connect = <{m}/NormalTex.outputs:rgb>
                float inputs:metallic = 0.08
                float inputs:clearcoat = 0.45
                float inputs:clearcoatRoughness = 0.12
                token outputs:surface
            }}

            def Shader "AlbedoTex"
            {{
                uniform token info:id = "UsdUVTexture"
                asset inputs:file = @./textures/{prefix}_albedo.png@
                token inputs:sourceColorSpace = "sRGB"
                float2 inputs:st.connect = <{m}/St.outputs:result>
                token inputs:wrapS = "clamp"
                token inputs:wrapT = "clamp"
                float3 outputs:rgb
            }}

            def Shader "RoughTex"
            {{
                uniform token info:id = "UsdUVTexture"
                asset inputs:file = @./textures/{prefix}_roughness.png@
                token inputs:sourceColorSpace = "raw"
                float2 inputs:st.connect = <{m}/St.outputs:result>
                token inputs:wrapS = "clamp"
                token inputs:wrapT = "clamp"
                float outputs:r
            }}

            def Shader "NormalTex"
            {{
                uniform token info:id = "UsdUVTexture"
                asset inputs:file = @./textures/{prefix}_normal.png@
                token inputs:sourceColorSpace = "raw"
                float4 inputs:scale = (2, 2, 2, 1)
                float4 inputs:bias = (-1, -1, -1, 0)
                float2 inputs:st.connect = <{m}/St.outputs:result>
                token inputs:wrapS = "clamp"
                token inputs:wrapT = "clamp"
                float3 outputs:rgb
            }}

            def Shader "St"
            {{
                uniform token info:id = "UsdPrimvarReader_float2"
                string inputs:varname = "st"
                float2 outputs:result
            }}
        }}
'''


def anodized_material(name: str, rgb: tuple, rough: float = 0.36, metal: float = 0.35) -> str:
    m = f"/Foup/Looks/{name}"
    r, g, b = rgb
    return f'''
        def Material "{name}"
        {{
            token outputs:surface.connect = <{m}/Shader.outputs:surface>

            def Shader "Shader"
            {{
                uniform token info:id = "UsdPreviewSurface"
                color3f inputs:diffuseColor = ({r:.3f}, {g:.3f}, {b:.3f})
                float inputs:roughness = {rough:.2f}
                float inputs:metallic = {metal:.2f}
                token outputs:surface
            }}
        }}
'''


def write_usd(state_key: str, label: str, shell_rgb: tuple) -> Path:
    faces = dict(
        door=[(DX, DY1 + E, Z0), (-DX, DY1 + E, Z0), (-DX, DY1 + E, Z1), (DX, DY1 + E, Z1)],
        back=[(-SX, SY0 - E, Z0), (SX, SY0 - E, Z0), (SX, SY0 - E, Z1), (-SX, SY0 - E, Z1)],
        left=[(-SX - E, SY1, Z0), (-SX - E, SY0, Z0), (-SX - E, SY0, Z1), (-SX - E, SY1, Z1)],
        right=[(SX + E, SY0, Z0), (SX + E, SY1, Z0), (SX + E, SY1, Z1), (SX + E, SY0, Z1)],
        top=[(-SX, SY0, Z1 + E), (SX, SY0, Z1 + E), (SX, SY1, Z1 + E), (-SX, SY1, Z1 + E)],
    )
    tex_map = dict(
        door=f"{state_key}_door",
        back=f"{state_key}_back",
        left=f"{state_key}_side",
        right=f"{state_key}_side",
        top=f"{state_key}_top",
    )

    mats = (
        anodized_material("DarkAnodized", (0.14, 0.145, 0.16), rough=0.38, metal=0.38)
        + anodized_material("DoorBezel", (0.17, 0.175, 0.19), rough=0.40, metal=0.32)
        + anodized_material("ShellBody", shell_rgb, rough=0.22, metal=0.05)
        + "".join(pbr_material(f, tex_map[f]) for f in faces)
    )

    out_path = PKG / f"foup_design_b_{state_key}.usda"
    out_path.write_text(f'''#usda 1.0
(
    defaultPrim = "Foup"
    doc = "Standalone FOUP Pod Design B (Tinted Shell Pro) - {label}"
    metersPerUnit = 1
    upAxis = "Z"
)

def Xform "Foup" (
    prepend references = @./foup_base.usda@
)
{{
    over "Looks"
    {{{mats}    }}

    over "BasePlate"
    {{
        rel material:binding = </Foup/Looks/DarkAnodized>
    }}

    over "Shell"
    {{
        rel material:binding = </Foup/Looks/ShellBody>
    }}

    over "Door"
    {{
        rel material:binding = </Foup/Looks/DoorBezel>
    }}

    over "Handle_L"
    {{
        over "Grip"
        {{
            rel material:binding = </Foup/Looks/DarkAnodized>
        }}
        over "Top"
        {{
            rel material:binding = </Foup/Looks/DarkAnodized>
        }}
        over "Bot"
        {{
            rel material:binding = </Foup/Looks/DarkAnodized>
        }}
    }}

    over "Handle_R"
    {{
        over "Grip"
        {{
            rel material:binding = </Foup/Looks/DarkAnodized>
        }}
        over "Top"
        {{
            rel material:binding = </Foup/Looks/DarkAnodized>
        }}
        over "Bot"
        {{
            rel material:binding = </Foup/Looks/DarkAnodized>
        }}
    }}
{"".join(quad(f, faces[f]) for f in faces)}}}
''')
    return out_path


def main():
    # 1. Copy base USD inside package so folder is 100% self-contained
    base_dst = PKG / "foup_base.usda"
    if BASE_USD_SRC.exists():
        shutil.copy2(BASE_USD_SRC, base_dst)

    # 2. Load & prepare orthographic 1024x1024 albedo textures
    albedos = {
        "done_door": load_square(SRC["done_door"]),
        "raw_door": load_square(SRC["raw_door"]),
        "done_side": load_square(SRC["done_side"]),
        "raw_side": load_square(SRC["raw_side"]),
        "done_top": load_square(SRC["done_top"]),
        "raw_top": load_square(SRC["raw_top"]),
        "done_back": load_square(SRC["done_back"], crop_pct=0.015),  # remove tiny dark corner triangles
    }
    albedos["raw_back"] = green_to_amber_orange(albedos["done_back"])

    # 3. Save albedo, normal, roughness PNGs
    for key, img in albedos.items():
        cv2.imwrite(str(TEX / f"{key}_albedo.png"), img)
        cv2.imwrite(str(TEX / f"{key}_normal.png"), make_normal_map(img, strength=1.8))
        cv2.imwrite(str(TEX / f"{key}_roughness.png"), make_roughness_map(img))
        print(f"Texture set saved: {key}")

    # 4. Write standalone USDA files
    p_raw = write_usd("raw", "미완 (주황 틴티드 쉘, 내부 웨이퍼 없음)", (0.85, 0.34, 0.04))
    p_done = write_usd("done", "완성 (초록 틴티드 쉘, 내부 웨이퍼 보임)", (0.06, 0.42, 0.12))
    print("Built:", p_raw)
    print("Built:", p_done)


if __name__ == "__main__":
    main()
