"""실습 섹터 USD → 주행용 정적 장애물 지도(fbr_nav/nav_map.json).

    dual 맵: python3 tools/extract_nav_map.py ../../isaacpjt/fab_scene/fab_practice_sector_dual.usd fbr_nav/nav_map_dual.json

    pip install usd-core   (Isaac 파이썬이면 이미 있음)
    python3 tools/extract_nav_map.py ../../isaacpjt/fab_scene/fab_practice_sector.usd fbr_nav/nav_map.json

벽·기둥·장비·선반·스토커·충전기를 높이(z0~z1)까지 포함한 상자로 뽑는다.
높이를 같이 저장해야 '라이다 높이(0.17 m)에는 안 걸리지만 로봇 몸체에는 걸리는' 물체를 구분할 수 있다.
"""
import json
import sys

from pxr import Usd, UsdGeom

# (경로 접두어, 자식 단위로 쪼갤지)
GROUPS = [("/World/Walls", True), ("/World/Door", True), ("/World/Tools", True), ("/World/Shelves", True),
          ("/World/Stocker", True), ("/World/Room/Charger", False),
          ("/World/Room/Charger_B", False)]   # dual 맵 서쪽 벽 충전기 (2026-12-15)
SKIP_WORDS = ("Band", "Glass", "Bar", "_Mark", "_Collide", "Window", "Header", "S_Top")


def main(src, dst):
    st = Usd.Stage.Open(src)
    bb = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])
    boxes = []
    for path, split in GROUPS:
        prim = st.GetPrimAtPath(path)
        if not prim:
            continue
        for p in (prim.GetChildren() if split else [prim]):
            if any(w in p.GetName() for w in SKIP_WORDS):
                continue
            r = bb.ComputeWorldBound(p).ComputeAlignedRange()
            if r.IsEmpty():
                continue
            lo, hi = r.GetMin(), r.GetMax()
            if hi[2] < 0.03:          # 바닥 표시
                continue
            boxes.append({"name": p.GetPath().pathString.replace("/World/", ""),
                          "min": [round(lo[0], 3), round(lo[1], 3), round(max(lo[2], 0.0), 3)],
                          "max": [round(hi[0], 3), round(hi[1], 3), round(hi[2], 3)]})
    floor = bb.ComputeWorldBound(st.GetPrimAtPath("/World/Floor")).ComputeAlignedRange()
    out = {"source": src.split("isaacpjt/")[-1], "bounds": [round(floor.GetMin()[0], 2), round(floor.GetMin()[1], 2),
                                                             round(floor.GetMax()[0], 2), round(floor.GetMax()[1], 2)],
           "boxes": boxes}
    with open(dst, "w", encoding="utf-8") as f:
        json.dump(out, f, ensure_ascii=False, indent=1)
    print(f"{len(boxes)}개 상자 → {dst}")


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
