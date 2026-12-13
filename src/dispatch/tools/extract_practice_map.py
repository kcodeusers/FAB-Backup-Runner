"""실습 섹터 USD에서 AMR 정차 위치·포트·FOUP 좌표를 뽑아 isaac_control/practice_map.json 으로 저장.

    pip install usd-core
    python3 tools/extract_practice_map.py ../../isaacpjt/fab_scene/fab_practice_fabmover.usda isaac_control/practice_map.json

USD를 바꾸면(정차 위치, 선반 추가 등) 이 스크립트만 다시 돌리면 된다.
"""
import json
import math
import sys

from pxr import Usd, UsdGeom

src, out = sys.argv[1], sys.argv[2]
stage = Usd.Stage.Open(src)
cache = UsdGeom.BBoxCache(0, [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])


def box(prim):
    r = cache.ComputeWorldBound(prim).ComputeAlignedRange()
    return list(r.GetMin()), list(r.GetMax())


def r3(v):
    return [round(float(x), 3) for x in v]


# 1) 정차 위치: /World/Room/StopNN 바닥 표시. 긴 변 방향으로 선다 (세로 → +Y, 가로 → +X)
stops = {}
for p in stage.GetPrimAtPath("/World/Room").GetChildren():
    name = p.GetName()
    if not name.startswith("Stop"):
        continue
    lo, hi = box(p)
    cx, cy = (lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2
    yaw = 90.0 if (hi[1] - lo[1]) >= (hi[0] - lo[0]) else 0.0
    stops[name] = {"x": round(cx, 3), "y": round(cy, 3), "yaw": yaw}

# 2) 포트: 장비 로드포트 LP0/LP1, 스토커 IO0/IO1, 선반 칸 (FOUP 바닥 중심 좌표)
ports = {}
for tool in stage.GetPrimAtPath("/World/Tools").GetChildren():
    for lp in tool.GetChildren():
        if lp.GetName().startswith("LP"):
            lo, hi = box(lp.GetChild("Plate"))
            ports[f"{tool.GetName()}.{lp.GetName()}"] = {
                "kind": "tool", "xyz": r3([(lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, hi[2]])}
stk = stage.GetPrimAtPath("/World/Stocker")
for io in stk.GetChildren():
    if io.GetName().startswith("IO"):
        lo, hi = box(io.GetChild("Plate"))
        ports[f"STK.{io.GetName()}"] = {"kind": "stocker",
                                        "xyz": r3([(lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, hi[2]])}
shelves = stage.GetPrimAtPath("/World/Shelves")
for mark in shelves.GetChildren():
    if not mark.GetName().endswith("_Mark"):
        continue
    sh = mark.GetName()[:-5]
    tops = {lv: box(shelves.GetChild(f"{sh}_Collide{lv}"))[1][2] for lv in (0, 1)}
    for cell in mark.GetChildren():           # L{층}_{칸}
        lo, hi = box(cell)
        lv = int(cell.GetName()[1])
        ports[f"{sh}.{cell.GetName()}"] = {"kind": "shelf",
                                           "xyz": r3([(lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, tops[lv]])}

# 3) 포트마다 가장 가까운 정차 위치 (로봇이 서서 팔로 집는 자리)
for name, pt in ports.items():
    x, y, _ = pt["xyz"]
    pt["stop"] = min(stops, key=lambda s: math.dist((x, y), (stops[s]["x"], stops[s]["y"])))
for sname, s in stops.items():
    s["serves"] = sorted({n.split(".")[0] for n, p in ports.items() if p["stop"] == sname})

# 4) 장면에 이미 놓인 FOUP → 어느 포트 위에 있는지
foups = {}
for f in stage.GetPrimAtPath("/World/FOUPs").GetChildren():
    lo, hi = box(f)
    c = ((lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, lo[2])
    port = min(ports, key=lambda n: math.dist(c, ports[n]["xyz"]))
    if math.dist(c, ports[port]["xyz"]) < 0.15:
        foups[f.GetName()] = port

pad_lo, pad_hi = box(stage.GetPrimAtPath("/World/Room/StartPad"))
ch_lo, ch_hi = box(stage.GetPrimAtPath("/World/Room/Charger"))
data = {
    "source": "isaacpjt/fab_scene/fab_practice_fabmover.usda (tools/extract_practice_map.py 로 생성)",
    "robot_prim": "/World/FABMOVER_01",
    "robot_reference": "../amr_arm/robot.usd",
    "home": {"x": round((pad_lo[0] + pad_hi[0]) / 2, 3), "y": round((pad_lo[1] + pad_hi[1]) / 2, 3), "yaw": 90.0},
    "charger": {"x": round((ch_lo[0] + ch_hi[0]) / 2, 3), "y": round(ch_hi[1] + 0.9, 3), "yaw": 90.0},
    # FABMOVER POD 4칸 (로봇 기준 X 전방·Y 왼쪽·Z 위, m) — isaacpjt/amr_arm/README.md
    "rack_slots": {"S1": [0.36, 0.2, 0.435], "S2": [0.36, -0.2, 0.435],
                   "S3": [0.36, 0.2, 0.825], "S4": [0.36, -0.2, 0.825]},
    # 방 가운데 남북 통로 (장애물 없는 x). 경로 = 통로로 나가서 → 남북 이동 → 정차 위치로 진입
    "aisle": {"x": 1.0, "y_min": 0.0, "y_max": 14.0},
    "stops": stops,
    "ports": dict(sorted(ports.items())),
    "foups": dict(sorted(foups.items())),
}
json.dump(data, open(out, "w"), indent=1, ensure_ascii=False)
print(f"정차 {len(stops)}, 포트 {len(ports)}, FOUP {len(foups)} → {out}")
