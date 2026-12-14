"""장면 재질: 보이는 재질(UsdPreviewSurface) + 물리 재질(마찰 · 반발) + 빠진 충돌체 채우기

    보이는 재질: 지금 색(displayColor)은 그대로 두고 종류별 금속감 · 거칠기 · 투명도만 더함
        종류 x 색 마다 재질 1개 (/World/Looks/<종류>_<색>) — 같은 색 · 종류는 재질 공유
    물리 재질: /World/PhysicsMaterials/<이름>, 충돌체에 purpose="physics" 로 바인딩
        값은 일반적인 표 값(가정): 에폭시 바닥 0.7/0.6, 도장 강판 0.45/0.35, 벽 패널 0.5/0.4 (정지/운동 마찰)
        FOUP · 선반 에셋 안의 Contact(0.5/0.4)는 건드리지 않음
"""
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade

# 종류: (metallic, roughness, opacity)
LOOKS = {
    "metal": (0.9, 0.30, 1.0),       # 스테인리스 · 알루미늄 (선반 기둥 · 판, 포트 판, 문틀)
    "painted": (0.25, 0.45, 1.0),    # 도장 강판 (장비 외판, 스토커, 받침, 기둥)
    "plastic": (0.0, 0.55, 1.0),     # FOUP · 손잡이 · 신호등
    "glass": (0.0, 0.05, 0.30),      # 장비 창 · 문 유리 · 스토커 창
    "floor": (0.0, 0.25, 1.0),       # 에폭시 / 클린룸 바닥 (약한 광택)
    "wall": (0.0, 0.80, 1.0),        # 벽 패널 (무광)
    "rubber": (0.0, 0.90, 1.0),      # 벽 아래 걸레받이 띠
    "marking": (0.0, 0.60, 1.0),     # 바닥 표시 (정지 자리 · 출발 자리)
}
# 이름: (정지 마찰, 운동 마찰, 반발)
PHYS = {
    "floor_epoxy": (0.7, 0.6, 0.0),
    "steel_painted": (0.45, 0.35, 0.05),
    "wall_panel": (0.5, 0.4, 0.0),
}


def _kind(path):
    """경로 -> (보이는 재질 종류, 물리 재질 이름). 숨긴 충돌 상자는 보이는 재질 None"""
    p = path
    if "/Collide" in p or p.endswith("/Collision"):
        return None, "steel_painted"
    if p.startswith("/World/Floor"):
        return "floor", "floor_epoxy"
    if p.startswith("/World/Walls"):
        if p.endswith("_Band"):
            return "rubber", "wall_panel"
        return ("painted" if "/Pillar" in p else "wall"), "wall_panel"
    if p.startswith("/World/Door"):
        return ("glass" if p.endswith("/Glass") else "metal"), "steel_painted"
    if p.startswith("/World/Room"):
        return ("painted" if p.endswith("/Charger") else "marking"), "steel_painted"
    if p.startswith("/World/Tools") or p.startswith("/World/Stocker"):
        last = p.rsplit("/", 1)[1]
        if last in ("glass", "Window"):
            return "glass", None
        if last in ("metal", "Plate", "Pole"):
            return "metal", "steel_painted"
        if last == "dark" or "/Tower/S" in p:
            return "plastic", None
        return "painted", "steel_painted"
    if "_Mark/" in p:
        return "marking", None
    if p.startswith("/World/Shelves"):
        return ("painted" if p.endswith("/Back") else "metal"), None     # 물리 재질은 에셋 것 그대로
    if p.startswith("/World/FOUPs"):
        return "plastic", None
    return None, None


# 충돌체가 없던 것 (2026-12-11 조사): 벽 아래 띠, 문 윗틀 · 손잡이, 장비 신호탑
ADD_COLLIDER = ("/World/Walls/", "_Band"), ("/World/Door/Header", ""), ("/World/Door/Bar", ""), ("/Tower/", "")


def _need_collider(path):
    return any(a in path and path.endswith(b) for a, b in ADD_COLLIDER)


def apply(stage):
    """장면 전체에 적용. 반환: 개수 요약 dict"""
    looks = stage.DefinePrim("/World/Looks", "Scope")
    _ = looks
    stage.DefinePrim("/World/PhysicsMaterials", "Scope")
    phys = {}
    for n, (sf, df, r) in PHYS.items():
        m = UsdShade.Material.Define(stage, f"/World/PhysicsMaterials/{n}")
        api = UsdPhysics.MaterialAPI.Apply(m.GetPrim())
        api.CreateStaticFrictionAttr(sf)
        api.CreateDynamicFrictionAttr(df)
        api.CreateRestitutionAttr(r)
        phys[n] = m
    cache, n_look, n_phys, n_col = {}, 0, 0, 0
    for prim in Usd.PrimRange(stage.GetPrimAtPath("/World")):
        if not prim.IsA(UsdGeom.Gprim):
            continue
        path = str(prim.GetPath())
        kind, pm = _kind(path)
        if _need_collider(path) and not prim.HasAPI(UsdPhysics.CollisionAPI):
            UsdPhysics.CollisionAPI.Apply(prim)
            n_col += 1
        if kind:
            c = UsdGeom.Gprim(prim).GetDisplayColorAttr().Get()
            rgb = tuple(round(float(v), 2) for v in (c[0] if c else (0.6, 0.6, 0.6)))
            key = (kind, rgb)
            if key not in cache:
                cache[key] = _look(stage, kind, rgb, len(cache))
            UsdShade.MaterialBindingAPI.Apply(prim).Bind(cache[key])
            n_look += 1
        if pm and (prim.HasAPI(UsdPhysics.CollisionAPI) or _need_collider(path)):
            UsdShade.MaterialBindingAPI.Apply(prim).Bind(phys[pm], UsdShade.Tokens.weakerThanDescendants, "physics")
            n_phys += 1
    return {"보이는 재질 종류x색": len(cache), "재질 붙인 물체": n_look, "물리 재질 붙인 충돌체": n_phys, "충돌체 추가": n_col}


def _look(stage, kind, rgb, k):
    metallic, rough, opacity = LOOKS[kind]
    m = UsdShade.Material.Define(stage, f"/World/Looks/{kind}_{k:02d}")
    sh = UsdShade.Shader.Define(stage, f"/World/Looks/{kind}_{k:02d}/Shader")
    sh.CreateIdAttr("UsdPreviewSurface")
    sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*rgb))
    sh.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(metallic)
    sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(rough)
    if opacity < 1.0:
        sh.CreateInput("opacity", Sdf.ValueTypeNames.Float).Set(opacity)
        sh.CreateInput("ior", Sdf.ValueTypeNames.Float).Set(1.5)
    m.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
    return m
