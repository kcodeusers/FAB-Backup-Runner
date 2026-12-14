"""Task: NNFC 1층 FAB 장면 (환경 담당) — 청정실 · 구역 · 기둥 · 장비 박스 · 지원 띠

장비 · 보조설비 · 기둥 · 통로는 도면에서 자동 추출한 사각형 (fab_data/), 색도 도면 범례와 같게.
가상 물류: OHT 망(INTERBAY + intrabay 7개, 분기·합류로 연결) + 스토커 3 + 작업자 2 + 모바일 매니퓰레이터 1.
OHT 를 어디로 옮길지는 Controller 가 정하고, 메인이 apply_oht() 로 넘겨준다 (이 Task 는 판단 안 함).
"""
import math
from pathlib import Path

import numpy as np
from isaacsim.core.api.objects import GroundPlane
from isaacsim.core.api.tasks import BaseTask
from isaacsim.core.prims import SingleXFormPrim
from isaacsim.core.utils.stage import add_reference_to_stage, get_current_stage
from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade

from common import amr_lanes
from common.nnfc_network import build_nnfc_network
from fab_data import nnfc_1f_layout as L
from fab_data.tool_specs import BAYS, spec as tool_spec

RAIL_Z, OHT_L, OHT_W, OHT_H = 3.45, 0.90, 0.50, 0.60
OHT_BODY_Z = RAIL_Z - 0.10 - OHT_H / 2
HOIST_TARGET_Z = 1.2              # 호이스트가 내려가는 높이 (로드포트 위 캐리어 윗면, 가정)
OHT_COLOR = {"MOVE": (0.92, 0.93, 0.95), "WAIT": (1.0, 0.65, 0.10), "DWELL": (0.25, 0.55, 1.0),
             "BROKEN": (0.95, 0.15, 0.15)}


ASSETS = next((p for p in (Path(__file__).resolve().parents[2] / "assets",          # 팀 저장소 isaacpjt/assets
                           Path.home() / "workspace/FAB-Backup-Runner/isaacpjt/assets") if (p / "mir250.usda").exists()),
              Path(__file__).resolve().parents[2] / "assets")
MIR250_USD, FOUP_USD, SHELF_USD = ASSETS / "mir250.usda", ASSETS / "foup_200.usda", ASSETS / "shelf_8.usda"


def yaw_quat(deg):
    h = math.radians(deg) / 2
    return np.array([math.cos(h), 0.0, 0.0, math.sin(h)])

WALL_H = 4.0


class NnfcFabTask(BaseTask):
    def __init__(self, robot_usd=None, fail=((0, 8.0, 40.0),), lanes=True, name="nnfc_fab_task",
                 crop=None, port_face=None, amr=True, oht_vehicles=True):
        """crop = (x0, y0, x1, y1) m: 이 사각형과 겹치지 않는 물체는 끔 (섹터 실험용)
        port_face = {장비 ID: (x, y)}: 로드포트를 이 점 쪽 면에 (기본은 OHT 정차 위치 쪽)
        amr = False 면 MiR250 안 놓음, oht_vehicles = False 면 OHT 차량 안 만듦 (레일만)"""
        super().__init__(name=name)
        self.crop, self.port_face, self.amr, self.oht_vehicles = crop, port_face or {}, amr, oht_vehicles
        self.ports = {}                     # 장비 ID -> [(x, y, 바깥 방향 yaw 도)] 로드포트 (FOUP 바닥 높이 PORT_Z)
        self.tool_rects = {}
        self.robot_usd = robot_usd          # None 이면 모바일 매니퓰레이터 생략
        self.lanes = None
        if lanes:                           # AMR 통로망 (주 통로 3.0 m 2차로 + 구역 진입로 1.8 m 1차로, LD-250 기준)
            if not hasattr(L, "AMR_LANES_PX"):
                self.lane_report = amr_lanes.build(L)
            self.lanes = L.AMR_LANES_PX
        self.fail = fail                    # [(차량 번호, 시작 s, 지속 s)] — 환경 이벤트 (고장)
        self.net, self.stations, self.veh = None, {}, []
        self.time_s = 0.0

    def _box(self, path, c, size, color, collide=False, yaw=0.0):
        g = UsdGeom.Cube.Define(self.stage, path)
        g.CreateSizeAttr(1.0)
        x = UsdGeom.XformCommonAPI(g)
        x.SetTranslate(Gf.Vec3d(*map(float, c)))
        x.SetScale(Gf.Vec3f(*map(float, size)))
        if yaw:
            x.SetRotate(Gf.Vec3f(0, 0, float(yaw)))
        g.CreateDisplayColorAttr([Gf.Vec3f(*color)])
        if collide:
            UsdPhysics.CollisionAPI.Apply(g.GetPrim())

    def _cyl(self, path, c, r, h, color, axis="Z"):
        g = UsdGeom.Cylinder.Define(self.stage, path)
        g.CreateRadiusAttr(float(r))
        g.CreateHeightAttr(float(h))
        g.CreateAxisAttr(axis)
        UsdGeom.XformCommonAPI(g).SetTranslate(Gf.Vec3d(*map(float, c)))
        g.CreateDisplayColorAttr([Gf.Vec3f(*color)])

    def set_up_scene(self, scene):
        super().set_up_scene(scene)
        self.stage = get_current_stage()
        scene.add(GroundPlane("/World/GroundPlane", size=200.0, visible=False))
        self._box("/World/Site", (0, 0, -0.003), (120, 80, 0.002), (0.22, 0.23, 0.25))

        cx, cy, w, d = L.rect_m(L.CLEANROOM_PX)
        self._box("/World/Cleanroom/Floor", (cx, cy, 0.0), (w, d, 0.002), (0.96, 0.96, 0.97))
        if L.FESEM_PX:
            fx, fy, fw, fd = L.rect_m(L.FESEM_PX)
            self._box("/World/Cleanroom/FeSemFloor", (fx, fy, 0.0), (fw, fd, 0.002), (0.96, 0.96, 0.97))
        sx, sy, sw, sd = L.rect_m(L.SUPPORT_PX)
        self._box("/World/Cleanroom/StairFloor", (sx, sy, 0.0), (sw, sd, 0.002), (0.80, 0.82, 0.86))
        E = L.EXTRACTED
        for k, r in enumerate(E["aisle"]):             # 회색 통로
            x, y, rw, rd = L.rect_m(r)
            self._box(f"/World/Floor/Aisle{k}", (x, y, 0.003), (rw, rd, 0.002), (0.90, 0.91, 0.92))
        if self.lanes:
            self._build_amr_lanes()
        if hasattr(L, "LOGI"):
            self._build_logistics()
        if hasattr(L, "WAREHOUSE"):
            self._build_warehouse()
        self._build_floor_tiles(cx, cy, w, d)
        self._build_walls(cx, cy, w, d)
        for k, r in enumerate(E["column"]):            # 건물 기둥
            x, y, rw, rd = L.rect_m(r)
            self._box(f"/World/Columns/C{k}", (x, y, WALL_H / 2), (rw, rd, WALL_H), (0.84, 0.85, 0.87), True)
        for kind, h, col in (("support", 1.2, (0.86, 0.88, 0.90)), ("wt", 0.9, (0.72, 0.74, 0.77))):
            for k, r in enumerate(E[kind]):            # 보조설비(CAB · 선반 · 비상샤워 등) · 작업대
                x, y, rw, rd = L.rect_m(r)
                self._box(f"/World/Support/{kind}{k}", (x, y, h / 2), (rw, rd, h), col, True)
        navy = [tuple(r) for r in E["navy"]]
        dark = [tuple(r) for r in E["dark_tool"]]
        named = set()
        for k, r in enumerate(E["tool"] + E["dark_tool"]):  # 공정 장비 (도면 색 그대로)
            x, y, tw, td = L.rect_m(r)
            tid, zone, h = f"EQ{k:03d}", self._zone_of(x, y), 2.0
            for lid, (lz, lr, lh) in L.TOOL_LABELS.items():
                lx, ly, _, _ = L.rect_m(lr)
                if lid not in named and r[0] <= (lr[0] + lr[2]) / 2 <= r[2] and r[1] <= (lr[1] + lr[3]) / 2 <= r[3]:
                    tid, h = lid, lh
                    named.add(lid)
                    break
            is_dark = tuple(r) in dark
            col = (0.25, 0.25, 0.27) if is_dark else (0.15, 0.25, 0.42) if any(
                n[0] >= r[0] and n[2] <= r[2] and n[1] >= r[1] and n[3] <= r[3] for n in navy) else (0.45, 0.76, 0.95)
            h = tool_spec(tid, zone)["h"] or (2.6 if is_dark else h)
            # 도면 사각형 = 장비 구역(점검 공간 포함). 본체·로드포트·신호등은 OHT 정차 위치를 안 뒤 (_build_tool_details)
            self.tool_rects[tid] = (zone, x, y, tw, td, h)

        self._build_oht()
        self._build_stockers_workers()
        if self.amr:
            self._build_mobile_manipulator()
        if self.crop:
            self._apply_crop()

    PORT_Z = 0.908                                          # 로드포트 FOUP 받침면 높이 (SEMI 900 mm, assets.json)

    def _apply_crop(self):
        """crop 사각형과 안 겹치는 물체를 끔. 큰 묶음(바닥 · 레일 묶음 등)은 한 단계씩 내려가며 판단"""
        from pxr import Usd as _U
        x0, y0, x1, y1 = self.crop
        cache = UsdGeom.BBoxCache(_U.TimeCode.Default(), [UsdGeom.Tokens.default_])
        off = 0

        def visit(prim, depth):
            nonlocal off
            for c in prim.GetChildren():
                if c.GetName() in ("Lights", "ZoneLights", "GroundPlane", "Site") or c.IsA(UsdGeom.Scope) is None:
                    continue
                r = cache.ComputeWorldBound(c).ComputeAlignedRange()
                if r.IsEmpty():
                    continue
                lo, hi = r.GetMin(), r.GetMax()
                if hi[0] < x0 or lo[0] > x1 or hi[1] < y0 or lo[1] > y1:
                    c.SetActive(False)
                    off += 1
                elif c.IsA(UsdGeom.Cube) and (lo[0] < x0 or hi[0] > x1 or lo[1] < y0 or hi[1] > y1):
                    api = UsdGeom.XformCommonAPI(c)                      # 경계에 걸친 바닥 · 레일 · 선은 섹터 안만 남김
                    t, rot, sc, _, _ = api.GetXformVectors(_U.TimeCode.Default())
                    if abs(rot[2]) % 180 > 1e-3:                        # 비스듬한 것은 그대로
                        continue
                    nx0, nx1, ny0, ny1 = max(lo[0], x0), min(hi[0], x1), max(lo[1], y0), min(hi[1], y1)
                    api.SetTranslate(Gf.Vec3d((nx0 + nx1) / 2, (ny0 + ny1) / 2, t[2]))
                    api.SetScale(Gf.Vec3f(nx1 - nx0, ny1 - ny0, sc[2]))
                elif depth < 4 and c.GetChildren() and (lo[0] < x0 - 1 or hi[0] > x1 + 1 or lo[1] < y0 - 1 or hi[1] > y1 + 1):
                    visit(c, depth + 1)
        visit(self.stage.GetPrimAtPath("/World"), 0)
        zl = self.stage.GetPrimAtPath("/World/ZoneLights")
        for c in (zl.GetChildren() if zl else []):                       # 섹터 밖 구역 조명 (노광 노란 조명 등)
            t = UsdGeom.XformCommonAPI(c).GetXformVectors(_U.TimeCode.Default())[0]
            if not (x0 <= t[0] <= x1 and y0 <= t[1] <= y1):
                c.SetActive(False)
        print(f"[NNFC] 섹터만 남김: x {x0:.1f}~{x1:.1f}, y {y0:.1f}~{y1:.1f} m (끈 물체 {off}개)", flush=True)

    def _build_amr_lanes(self):
        """AMR 통로 바닥 (연노랑) + 양쪽 노란 안전선. 주 통로는 가운데 흰 점선(2차로)"""
        for n, b in self.lanes.items():
            x, y, w, d = L.rect_m(b)
            main = n == "MAIN"
            self._box(f"/World/AMRLanes/{n}/Floor", (x, y, 0.0035), (w, d, 0.002),
                      (0.97, 0.93, 0.78) if main else (0.98, 0.96, 0.86))
            horiz = w > d
            for k, sgn in enumerate((-1, 1)):
                off = (0, sgn * (d / 2 - 0.04)) if horiz else (sgn * (w / 2 - 0.04), 0)
                size = (w, 0.08, 0.002) if horiz else (0.08, d, 0.002)
                self._box(f"/World/AMRLanes/{n}/Edge{k}", (x + off[0], y + off[1], 0.005), size, (0.95, 0.75, 0.05))
            if main:
                for i in range(int(w / 2.0)):
                    self._box(f"/World/AMRLanes/MAIN/Dash{i}", (x - w / 2 + 1.0 + i * 2.0, y, 0.005), (1.0, 0.08, 0.002),
                              (1.0, 1.0, 1.0))
        r = getattr(self, "lane_report", None)
        if r:
            print(f"[NNFC] AMR 통로 (LD-250 기준): 주 통로 {amr_lanes.MAIN_W_M} m 1개 + 진입로 {amr_lanes.SPUR_W_M} m {len(r['spurs'])}개, "
                  f"주 통로 위해 북 {r['open_north_m']} m / 남 {r['open_south_m']} m 벌림", flush=True)
            print(f"[NNFC] 장비 {r['tools_before']} -> {r['tools_after']}대 (통로에 걸려 뺀 장비 "
                  f"{sum(k[0] in ('tool', 'dark_tool') for k in r['removed'])}대, 민 장비 "
                  f"{sum(k[0] in ('tool', 'dark_tool') for k in r['pushed'])}대), 통로에 바로 붙는 장비 {r['reachable']}대",
                  flush=True)

    def _build_logistics(self):
        """위쪽 띠 (옛 견학 통로 자리를 2번 창고 쪽으로): 입구 -> 2번 창고 컨베이어 2줄, AMR 1차로, 대기·충전"""
        G, R = L.LOGI, L.rect_m
        x, y, w, d = R(G["strip"])
        self._box("/World/Logistics/Floor", (x, y, 0.0025), (w, d, 0.002), (0.88, 0.90, 0.93))
        total, z = 0.0, 0.72
        for name, col in (("In", (0.15, 0.45, 0.25)), ("Out", (0.50, 0.22, 0.18))):
            pts = [L.px_to_m(*p) for p in G["belts"][name]]
            for i, (a, b) in enumerate(zip(pts, pts[1:])):
                horiz = abs(b[0] - a[0]) > abs(b[1] - a[1])
                ln = math.dist(a, b) + 0.6                    # 모서리 겹침
                total += ln - 0.6
                cx, cy = (a[0] + b[0]) / 2, (a[1] + b[1]) / 2
                size = (ln, 0.6) if horiz else (0.6, ln)
                root = f"/World/Conveyor/{name}/Seg{i}"
                self._box(f"{root}/Frame", (cx, cy, z / 2), (*size, z), (0.55, 0.57, 0.60), True)
                self._box(f"{root}/Belt", (cx, cy, z + 0.015), (size[0] * (1 if horiz else 0.85),
                                                                 size[1] * (0.85 if horiz else 1), 0.03), col, True)
                for j in range(int(ln / 0.5)):
                    c = (cx - ln / 2 + 0.25 + j * 0.5, cy) if horiz else (cx, cy - ln / 2 + 0.25 + j * 0.5)
                    self._box(f"{root}/Roller{j}", (*c, z + 0.032), (0.04, 0.51, 0.004) if horiz else (0.51, 0.04, 0.004),
                              (0.45, 0.45, 0.47))
        a = L.px_to_m(*G["belts"]["In"][0])                    # 출입 구역 바깥 반입대 + 입고 FOUP
        b = L.px_to_m(*G["belts"]["Out"][0])
        self._box("/World/Conveyor/LoadTable", (a[0] + 0.6, (a[1] + b[1]) / 2, 0.36), (1.2, 1.8, 0.72),
                  (0.35, 0.55, 0.75), True)
        for k, t in enumerate((1.5, 4.0, 7.0)):
            add_reference_to_stage(usd_path=str(FOUP_USD), prim_path=f"/World/Conveyor/FOUP_In{k}")
            SingleXFormPrim(f"/World/Conveyor/FOUP_In{k}", position=np.array([a[0] - 2.5 - t, a[1], 0.75]),
                            orientation=yaw_quat(90))
        for k, c in enumerate(G["pads"]):                      # 앞 n_charge 개 = 충전 (초록), 나머지 = 대기 (파랑)
            x, y, w, d = R(c)
            charge = k < G["n_charge"]
            root = f"/World/Logistics/{'Charge' if charge else 'Wait'}{k}"
            self._box(f"{root}/Pad", (x, y, 0.004), (w, d, 0.002), (0.45, 0.80, 0.45) if charge else (0.55, 0.70, 0.90))
            if charge:
                self._box(f"{root}/Dock", (x, y - d / 2 + 0.08, 0.25), (0.35, 0.15, 0.5), (0.25, 0.27, 0.30), True)
        n = len(G["pads"])
        print(f"[NNFC] 위쪽 띠 {amr_lanes.TOP_W_M} m (옛 견학 통로 자리를 2번 창고 쪽으로): 컨베이어 입고·출고 2줄 "
              f"총 {total:.0f} m (출입 구역 → 2번 창고 북서쪽 스토커), AMR 1차로, 충전 {min(n, G['n_charge'])}자리 · "
              f"대기 {max(0, n - G['n_charge'])}자리", flush=True)
        print(f"[NNFC] 외곽 직사각형: 남쪽 외벽 밖으로 나간 장비 {G['cut']['south']}대, FE-SEM 방 장비 "
              f"{G['cut']['fesem']}대 뺌", flush=True)

    def _build_warehouse(self):
        """2번 구역 물류 창고: 가운데 3.0 m 2차로, 통로 양옆 선반(AMR), 벽 쪽 스토커(OHT)"""
        W, R = L.WAREHOUSE, L.rect_m
        x, y, w, d = R(W["zone"])
        self._box("/World/Warehouse/Floor", (x, y, 0.0028), (w, d, 0.002), (0.88, 0.90, 0.93))
        for k, (r, side) in enumerate(W["shelves"]):
            x, y, _, _ = R(r)
            add_reference_to_stage(usd_path=str(SHELF_USD), prim_path=f"/World/Warehouse/Shelf{k:02d}")
            SingleXFormPrim(f"/World/Warehouse/Shelf{k:02d}", position=np.array([x, y, 0.0]),
                            orientation=yaw_quat({"W": 90, "E": -90, "Wb": -90, "Eb": 90}[side]))  # 앞줄은 통로 쪽
        for k, r in enumerate(W["stockers"]):
            x, y, w, d = R(r)
            conv = k == W.get("conv_stocker")
            self._box(f"/World/Warehouse/Stocker{k:02d}", (x, y, 1.5), (w, d, 3.0),
                      (0.95, 0.62, 0.25) if conv else (0.88, 0.89, 0.91), True)
            self.tool_rects[f"WH_STK{k:02d}"] = ("WAREHOUSE", x, y, w, d, 3.0)   # OHT 정차 위치에 넣음
        print(f"[NNFC] 2번 물류 창고: 가운데 3.0 m 2차로, 선반 {len(W['shelves'])}개 (AMR), "
              f"스토커 {len(W['stockers'])}대 (OHT {W['loop']} 루프)", flush=True)
        self._wh_count = len(W["stockers"])

    def _build_floor_tiles(self, cx, cy, w, d):
        """이중 바닥 타일 줄눈 (0.6 m 격자)"""
        line, z = (0.72, 0.74, 0.78), 0.0045
        nx, ny = int(w / L.TILE_M), int(d / L.TILE_M)
        for i in range(nx + 1):
            x = cx - w / 2 + i * L.TILE_M
            self._box(f"/World/Floor/TileX{i}", (x, cy, z), (0.015, d, 0.002), line)
        for j in range(ny + 1):
            y = cy - d / 2 + j * L.TILE_M
            self._box(f"/World/Floor/TileY{j}", (cx, y, z), (w, 0.015, 0.002), line)

    def _zone_of(self, x, y):
        for name, (r, _) in L.ZONES.items():
            zx, zy, zw, zd = L.rect_m(r)
            if abs(x - zx) <= zw / 2 and abs(y - zy) <= zd / 2:
                return name
        return "CMOS"

    def _build_walls(self, cx, cy, w, d):
        """외벽 + 구역 칸막이 (도면 선). 칸막이는 통로가 가로지르는 곳을 문으로 비움"""
        t, wall = 0.2, (0.93, 0.94, 0.95)
        f = getattr(L, "Y_MAP", lambda v: v)              # AMR 통로로 벌린 만큼 y 를 옮김
        n0, s0 = L.CLEANROOM_PX[1], L.CLEANROOM_PX[3]
        t0 = L.FESEM_PX[1] if L.FESEM_PX else f(5)
        G = getattr(L, "LOGI", None)
        if G:                                             # 직사각형 외벽: 위쪽 띠 북벽 · 남쪽 한 줄 · 동쪽(컨베이어 반입구)
            tt, st = G["tt"], G["st"]
            g0, g1 = G["east_gap"]
            segs = [((20, tt, 650, tt), WALL_H), ((20, tt, 20, st), WALL_H), ((650, tt, 650, g0), WALL_H),
                    ((650, g1, 650, st), WALL_H), ((20, st, 650, st), WALL_H)]
        else:
            segs = [((20, n0, 310, n0), WALL_H), ((370, n0, 650, n0), WALL_H), ((20, n0, 20, s0), WALL_H),
                    ((650, n0, 650, s0), WALL_H), ((20, s0, 650, s0), 1.0),
                    ((310, t0, 370, t0), WALL_H), ((310, t0, 310, n0), WALL_H), ((370, t0, 370, n0), WALL_H)]
        aisles = L.EXTRACTED["aisle"] + [list(b) for b in (self.lanes or {}).values()]
        if G:
            aisles = aisles + [list(G["door"])]           # 컨베이어가 2번 창고로 들어가는 문
        for x0, y0, x1, y1 in L.WALLS_PX:                # 칸막이를 1 px 씩 보며 통로와 겹치면 끊음
            horiz = y0 == y1
            n = int(round((x1 - x0) if horiz else (y1 - y0)))
            run = None
            for k in range(n + 1):
                px, py = (x0 + k, y0) if horiz else (x0, y0 + k)
                door = any(a[0] <= px < a[2] and a[1] + 2 <= py < a[3] - 2 if horiz else
                           a[1] <= py < a[3] and a[0] + 2 <= px < a[2] - 2 for a in aisles)
                if not door and run is None:
                    run = k
                if (door or k == n) and run is not None:
                    e = k if door else k + 1
                    if e - run >= 3:
                        segs.append((((x0 + run, y0, x0 + e, y0) if horiz else (x0, y0 + run, x0, y0 + e)), 2.6))
                    run = None
        for k, ((x0, y0, x1, y1), h) in enumerate(segs):
            a, b = L.px_to_m(x0, y0), L.px_to_m(x1, y1)
            size = (abs(b[0] - a[0]) + t, t, h) if y0 == y1 else (t, abs(b[1] - a[1]) + t, h)
            self._box(f"/World/Cleanroom/Wall{k:02d}", ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2, h / 2), size, wall, True)

    # ---------- 가상 물류 ----------
    def _build_oht(self):
        net, self.stations = build_nnfc_network(L, self.tool_rects)
        for i, (a, b) in enumerate(net.draw):           # 레일
            yaw = math.degrees(math.atan2(b[1] - a[1], b[0] - a[0]))
            self._box(f"/World/OHT/Rail/R{i}", ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2, RAIL_Z + 0.04),
                      (math.dist(a, b) + 0.12, 0.12, 0.08), (0.55, 0.57, 0.60), yaw=yaw)
        for m in net.merges:                            # 합류 지점 표시 (주황 원판)
            x, y = net.xy[m]
            self._box(f"/World/OHT/Merge/M{m}", (x, y, RAIL_Z + 0.1), (0.35, 0.35, 0.03), (1.0, 0.55, 0.1))
        for i in range(L.NUM_OHT if self.oht_vehicles else 0):
            root = f"/World/OHT/V{i:02d}"
            UsdGeom.Xform.Define(self.stage, root)
            self._box(f"{root}/Body", (0, 0, 0), (OHT_L, OHT_W, OHT_H), OHT_COLOR["MOVE"])
            self._box(f"{root}/Trolley", (0, 0, OHT_H / 2 + 0.05), (OHT_L * 0.6, 0.1, 0.1), (0.3, 0.3, 0.32))
            hoist = f"{root}/Hoist"
            UsdGeom.Xform.Define(self.stage, hoist)
            self._box(f"{hoist}/Gripper", (0, 0, -0.04), (0.3, 0.3, 0.08), (0.25, 0.25, 0.28))
            self._box(f"{hoist}/Belt", (0, 0, 0), (0.02, 0.02, 0.001), (0.1, 0.1, 0.1))
            self._box(f"{hoist}/FOUP", (0, 0, -0.08 - 0.107), (0.25, 0.22, 0.213), (0.92, 0.92, 0.95))
            UsdGeom.Imageable(self.stage.GetPrimAtPath(f"{hoist}/FOUP")).MakeInvisible()
            self.veh.append((SingleXFormPrim(root), hoist))
        self.net = net
        self._build_tool_details()
        self._build_bay_signs()
        self._build_zone_lights()
        wh = [k for k in self.stations if k.startswith("WH_STK")]
        print(f"[NNFC] OHT 정차: 2번 창고 스토커 {len(wh)}/{getattr(self, '_wh_count', 0)}대", flush=True)

    LAMP = {"IDLE": (0.55, 0.57, 0.62), "INBOUND": (0.20, 0.45, 1.00), "RUN": (0.10, 0.90, 0.25),
            "DONE": (1.00, 0.80, 0.10), "OUTBOUND": (1.00, 0.50, 0.10), "DOWN": (1.00, 0.15, 0.15)}
    PORT_STRIP = 0.7                                       # 장비 구역 앞쪽 로드포트 자리 깊이 (m)

    def _build_tool_details(self):
        """장비마다: 본체(사양 크기, 종류별 색) + OHT 쪽 면에 로드포트 2개(0.90 m) + FOUP 자리 + 상태 램프"""
        self.tool_ui, self._shown, self._cad_size = {}, {}, {}
        for tid, (zone, x, y, w, d, h) in self.tool_rects.items():
            if zone in ("WAREHOUSE", "LOGISTICS"):
                continue
            sp = tool_spec(tid, zone)
            sx, sy = self.port_face.get(tid) or (self.net.xy[self.stations[tid]] if tid in self.stations else (x, y - 1.0))
            along_x = abs(sx - x) / max(w, 1e-3) > abs(sy - y) / max(d, 1e-3)    # 로드포트가 x 쪽 면이면 True
            sg = 1.0 if (sx - x if along_x else sy - y) > 0 else -1.0
            size_a, size_p = (w, d) if along_x else (d, w)
            strip = min(self.PORT_STRIP, size_a * 0.35)
            bw, bd = (sp["w"], sp["d"]) if sp["w"] else (size_a - strip - 0.2, size_p - 0.3)
            if (bw >= bd) != (size_p >= size_a):           # 본체 긴 변을 장비 구역 긴 변에 맞춤
                bw, bd = bd, bw
            la, lp = min(bd if False else bw, size_a - strip - 0.1), min(bd, size_p - 0.1)
            la, lp = max(la, 0.6), max(lp, 0.6)
            ca = (x if along_x else y) - sg * strip / 2
            bx, by = (ca, y) if along_x else (x, ca)
            bsx, bsy = (la, lp) if along_x else (lp, la)
            root = f"/World/Tools/Z_{zone.replace('-', '_')}/{tid}"
            yaw = (0.0 if sg > 0 else 180.0) if along_x else (90.0 if sg > 0 else -90.0)
            self._place_cad(root, sp["kind"], sp["color"], bx, by, la, lp, h, yaw)
            front = (x if along_x else y) + sg * (size_a / 2 - 0.25)                # 로드포트 줄: 구역 앞 가장자리 안쪽 0.25 m
            ports = [-0.32, 0.32] if lp >= 1.2 else [0.0]
            foups = []
            out_yaw = (0.0 if sg > 0 else 180.0) if along_x else (90.0 if sg > 0 else -90.0)
            self.ports[tid] = [((front, y + o) if along_x else (x + o, front)) + (out_yaw,) for o in ports]
            for k, o in enumerate(ports):
                px, py = (front, y + o) if along_x else (x + o, front)
                self._box(f"{root}/LP{k}/Stand", (px, py, 0.44), (0.40, 0.40, 0.88), (0.35, 0.37, 0.40), True)
                self._box(f"{root}/LP{k}/Plate", (px, py, 0.89), (0.45, 0.45, 0.02), (0.20, 0.20, 0.22))
                self._box(f"{root}/LP{k}/FOUP", (px, py, 0.90 + 0.107), (0.25, 0.22, 0.213), (0.92, 0.92, 0.95))
                fp = self.stage.GetPrimAtPath(f"{root}/LP{k}/FOUP")
                UsdGeom.Imageable(fp).MakeInvisible()
                foups.append(fp)
            lx, ly = (bx + sg * (la / 2 - 0.15), by + lp / 2 - 0.15) if along_x else (bx + lp / 2 - 0.15, by + sg * (la / 2 - 0.15))
            self._cyl(f"{root}/Tower/Pole", (lx, ly, h + 0.12), 0.02, 0.24, (0.55, 0.56, 0.58))
            segs = []
            for k, c in enumerate(self.TOWER):                 # 신호등 (아래부터 파랑·초록·노랑·빨강, SEMI 장비 신호탑)
                self._cyl(f"{root}/Tower/S{k}", (lx, ly, h + 0.27 + k * 0.075), 0.05, 0.07, self._dim(c))
                segs.append(UsdGeom.Gprim(self.stage.GetPrimAtPath(f"{root}/Tower/S{k}")).GetDisplayColorAttr())
            self.tool_ui[tid] = (segs, foups)

    CAD_DIR = Path(__file__).resolve().parents[2] / "assets" / "tools_cad"
    TOWER = [(0.15, 0.45, 1.0), (0.10, 0.90, 0.25), (1.0, 0.80, 0.10), (1.0, 0.15, 0.12)]
    TOWER_ON = {"IDLE": None, "INBOUND": 0, "OUTBOUND": 0, "RUN": 1, "DONE": 2, "DOWN": 3}

    @staticmethod
    def _dim(c):
        return tuple(0.35 * v + 0.15 for v in c)

    def _place_cad(self, root, kind, accent, bx, by, la, lp, h, yaw):
        """CAD 모델(tools/make_tool_cad.py 가 만든 assets/tools_cad/<kind>.usda)을 본체 크기로 늘려 놓음
        충돌은 보이지 않는 박스 하나 (AMR 내비게이션용)"""
        f = self.CAD_DIR / f"{kind}.usda"
        if not f.exists():
            self._box(f"{root}/Body", (bx, by, h / 2), (la, lp, h) if yaw in (0.0, 180.0) else (lp, la, h), accent, True)
            return
        if kind not in self._cad_size:
            st = Usd.Stage.Open(str(f))
            self._cad_size[kind] = st.GetDefaultPrim().GetCustomDataByKey("size")
        L0, W0, H0 = self._cad_size[kind]
        add_reference_to_stage(str(f), f"{root}/Body")
        x = UsdGeom.XformCommonAPI(self.stage.GetPrimAtPath(f"{root}/Body"))
        x.SetTranslate(Gf.Vec3d(float(bx), float(by), 0.0))
        x.SetRotate(Gf.Vec3f(0, 0, float(yaw)))
        x.SetScale(Gf.Vec3f(la / L0, lp / W0, h / H0))
        acc = self.stage.GetPrimAtPath(f"{root}/Body/accent")
        if acc:
            UsdGeom.Gprim(acc).CreateDisplayColorAttr([Gf.Vec3f(*accent)])
        cb = (la, lp, h) if yaw in (0.0, 180.0) else (lp, la, h)
        self._box(f"{root}/Collision", (bx, by, h / 2), cb, (1, 1, 1), True)
        UsdGeom.Imageable(self.stage.GetPrimAtPath(f"{root}/Collision")).MakeInvisible()

    def _build_bay_signs(self):
        """베이 표지판: 주 통로 쪽 루프 가장자리 위에 매단 양면 간판 (그림은 make_tool_cad.py 가 만듦)"""
        cy_main = L.rect_m(L.OHT_LOOPS["INTERBAY"])[1]
        for loop, (en, ko, col) in BAYS.items():
            png = self.CAD_DIR / "signs" / f"{loop}.png"
            if loop not in L.OHT_LOOPS or not png.exists():
                continue
            x, y, w, d = L.rect_m(L.OHT_LOOPS[loop])
            sy = y + (d / 2 + 0.6) * (1 if cy_main > y else -1)
            root = f"/World/BaySigns/{loop}"
            mat = UsdShade.Material.Define(self.stage, f"{root}/Mat")
            sh = UsdShade.Shader.Define(self.stage, f"{root}/Mat/PBR")
            sh.CreateIdAttr("UsdPreviewSurface")
            sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.6)
            tex = UsdShade.Shader.Define(self.stage, f"{root}/Mat/Tex")
            tex.CreateIdAttr("UsdUVTexture")
            tex.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(str(png))
            st = UsdShade.Shader.Define(self.stage, f"{root}/Mat/ST")
            st.CreateIdAttr("UsdPrimvarReader_float2")
            st.CreateInput("varname", Sdf.ValueTypeNames.Token).Set("st")
            tex.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(st.ConnectableAPI(), "result")
            sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(tex.ConnectableAPI(), "rgb")
            sh.CreateInput("emissiveColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(tex.ConnectableAPI(), "rgb")
            mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
            W, H, Z = 2.4, 0.6, 2.45
            for k, s in enumerate((1, -1)):                    # 앞뒤 두 장 (뒷면 글자가 뒤집히지 않게)
                m = UsdGeom.Mesh.Define(self.stage, f"{root}/Face{k}")
                o = -s * 0.03
                m.CreatePointsAttr([Gf.Vec3f(x - s * W / 2, sy + o, Z), Gf.Vec3f(x + s * W / 2, sy + o, Z),
                                    Gf.Vec3f(x + s * W / 2, sy + o, Z + H), Gf.Vec3f(x - s * W / 2, sy + o, Z + H)])
                m.CreateFaceVertexCountsAttr([4])
                m.CreateFaceVertexIndicesAttr([0, 1, 2, 3] if s < 0 else [0, 3, 2, 1])
                pv = UsdGeom.PrimvarsAPI(m).CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray,
                                                          UsdGeom.Tokens.vertex)
                pv.Set([Gf.Vec2f(0, 0), Gf.Vec2f(1, 0), Gf.Vec2f(1, 1), Gf.Vec2f(0, 1)])
                UsdShade.MaterialBindingAPI.Apply(m.GetPrim()).Bind(mat)
            self._box(f"{root}/Frame", (x, sy, Z + H / 2), (W + 0.06, 0.05, H + 0.06), (0.75, 0.77, 0.80))
            for k, dx in enumerate((-W / 3, W / 3)):
                self._cyl(f"{root}/Rod{k}", (x + dx, sy, Z + H + 0.25), 0.012, 0.5, (0.6, 0.6, 0.62))

    def _build_zone_lights(self):
        """노광 구역은 실제 팹처럼 노란 조명 (감광액이 단파장 빛에 반응해서). 천장 사각 조명을 구역마다 하나"""
        dome = UsdLux.DomeLight.Define(self.stage, "/World/Lights/Dome")       # 청정실 전체 고른 조명 (천장 FFU 조명 느낌)
        dome.CreateIntensityAttr(800.0)
        sun = UsdLux.DistantLight.Define(self.stage, "/World/Lights/Key")
        sun.CreateIntensityAttr(3.0)
        sun.CreateAngleAttr(25.0)                                                 # 넓은 광원 = 부드러운 그림자
        UsdGeom.XformCommonAPI(sun).SetRotate(Gf.Vec3f(35.0, 15.0, 0.0))
        for name, (r, _) in L.ZONES.items():
            if name != "LITHO":
                continue
            x, y, w, d = L.rect_m(r)
            lt = UsdLux.RectLight.Define(self.stage, f"/World/ZoneLights/{name}")
            lt.CreateWidthAttr(float(w * 0.9))
            lt.CreateHeightAttr(float(d * 0.9))
            lt.CreateColorAttr(Gf.Vec3f(1.0, 0.78, 0.30))
            lt.CreateIntensityAttr(1500.0)
            UsdGeom.XformCommonAPI(lt).SetTranslate(Gf.Vec3d(x, y, 4.2))

    def apply_tools(self, tool_state, carry, port_foup=True):
        """Controller 결과 반영: 램프 색, 로드포트 위 FOUP, OHT 가 든 FOUP (바뀐 것만 씀)
        port_foup=False: 로드포트 FOUP 은 따로 그림 (섹터 실험처럼 실제 FOUP 모형을 옮길 때)"""
        for tid, st in tool_state.items():
            if tid not in self.tool_ui or self._shown.get(tid) == st:
                continue
            self._shown[tid] = st
            segs, foups = self.tool_ui[tid]
            on = self.TOWER_ON.get(st)
            for k, a in enumerate(segs):
                a.Set([Gf.Vec3f(*(self.TOWER[k] if k == on else self._dim(self.TOWER[k])))])
            vis = port_foup and st in ("RUN", "DONE", "OUTBOUND")
            for fp in foups[:1]:
                (UsdGeom.Imageable(fp).MakeVisible if vis else UsdGeom.Imageable(fp).MakeInvisible)()
        for i, (c, (veh, hoist)) in enumerate(zip(carry, self.veh)):
            if self._shown.get(("veh", i)) == c:
                continue
            self._shown[("veh", i)] = c
            fp = UsdGeom.Imageable(self.stage.GetPrimAtPath(f"{hoist}/FOUP"))
            (fp.MakeVisible if c else fp.MakeInvisible)()

    def _build_stockers_workers(self):
        for name, (px, py) in L.STOCKERS_PX.items():        # 스토커: 2.4 x 1.2 x 3.0 m (가정)
            x, y = L.px_to_m(px, py)
            self._box(f"/World/Stockers/{name}", (x, y, 1.5), (2.4, 1.2, 3.0), (0.88, 0.89, 0.91), True)
        for i, (px, py) in enumerate(L.WORKERS_PX):          # 작업자 1.7 m (방진복)
            x, y = L.px_to_m(px, py)
            root = f"/World/Workers/W{i}"
            body = UsdGeom.Cylinder.Define(self.stage, f"{root}/Body")
            body.CreateRadiusAttr(0.2)
            body.CreateHeightAttr(1.45)
            UsdGeom.XformCommonAPI(body).SetTranslate(Gf.Vec3d(x, y, 0.725))
            body.CreateDisplayColorAttr([Gf.Vec3f(0.85, 0.90, 0.98)])
            UsdPhysics.CollisionAPI.Apply(body.GetPrim())
            head = UsdGeom.Sphere.Define(self.stage, f"{root}/Head")
            head.CreateRadiusAttr(0.12)
            UsdGeom.XformCommonAPI(head).SetTranslate(Gf.Vec3d(x, y, 1.58))
            head.CreateDisplayColorAttr([Gf.Vec3f(0.85, 0.90, 0.98)])

    def _build_mobile_manipulator(self):
        """MiR250 2대 (팀 공유 사양 800 x 580 x 300 mm) + 팔 받침대 위 M0609. 에셋은 팀 저장소 FAB-Backup-Runner 것을 씀
        (팔은 아직 AMR 과 관절로 묶지 않음 — 배치 확인용)"""
        if hasattr(L, "LOGI"):                               # 물류 구역 충전 자리 1·2번
            spots = [(*L.rect_m(c)[:2], 180) for c in L.LOGI["pads"][:2]]
        elif self.lanes:                                     # 주 통로 2차로에 1대씩 (교행 확인용)
            mx, my, _, _ = L.rect_m(self.lanes["MAIN"])
            spots = [(mx + 4.0, my + 0.75, 180), (mx - 4.0, my - 0.75, 0)]
        else:                                                # Tour line 대기 위치에 나란히 2대
            x, y = L.px_to_m(*L.AMR_PX)
            spots = [(x, y, 180), (x - 1.2, y, 180)]
        for k, (x, y, yaw) in enumerate(spots):
            root = f"/World/AMR{k + 1}"
            add_reference_to_stage(usd_path=str(MIR250_USD), prim_path=root)
            SingleXFormPrim(root, position=np.array([x, y, 0.0]), orientation=yaw_quat(yaw))
            m = UsdGeom.Xformable(self.stage.GetPrimAtPath(f"{root}/ArmMount")).ComputeLocalToWorldTransform(
                Usd.TimeCode.Default())
            mount = np.array(m.ExtractTranslation())
            if self.robot_usd:                                # 팔 USD 가 없으면 MiR250 만
                add_reference_to_stage(usd_path=str(self.robot_usd), prim_path=f"{root}_Arm")
                SingleXFormPrim(f"{root}_Arm", position=mount, orientation=yaw_quat(yaw))
            print(f"[NNFC] {root} MiR250 ({x:.2f}, {y:.2f}) 팔 받침대 높이 {mount[2]:.3f} m", flush=True)

    # ---------- BaseTask ----------
    def post_reset(self):
        self.time_s = 0.0

    def pre_step(self, time_step_index, simulation_time):
        self.time_s = simulation_time

    def get_observations(self):
        broken = np.zeros(len(self.veh), dtype=bool)
        for vid, t0, dur in self.fail:
            if 0 <= vid < len(broken) and t0 <= self.time_s < t0 + dur:
                broken[vid] = True
        return {"time_s": self.time_s, "oht_broken": broken}

    def get_params(self):
        cx, cy, w, d = L.rect_m(L.CLEANROOM_PX)
        return {"cleanroom_m": (w, d), "num_tools": sum(z not in ("WAREHOUSE", "LOGISTICS") for z, *_ in self.tool_rects.values()), "tools": self.tool_rects,
                "net": self.net, "stations": self.stations, "num_oht": len(self.veh)}

    # ---------- Controller 결과 반영 ----------
    def apply_oht(self, poses, states, hoist_frac):
        drop = (OHT_BODY_Z - OHT_H / 2) - HOIST_TARGET_Z
        for (veh, hoist), (x, y, yaw), st, hf in zip(self.veh, poses, states, hoist_frac):
            veh.set_world_pose(position=np.array([x, y, OHT_BODY_Z]), orientation=yaw_quat(yaw))
            UsdGeom.Gprim(self.stage.GetPrimAtPath(f"{veh.prim_path}/Body")).GetDisplayColorAttr().Set(
                [Gf.Vec3f(*OHT_COLOR[st])])
            depth = float(hf) * drop
            UsdGeom.XformCommonAPI(self.stage.GetPrimAtPath(hoist)).SetTranslate(Gf.Vec3d(0, 0, -OHT_H / 2 - depth))
            belt = UsdGeom.XformCommonAPI(self.stage.GetPrimAtPath(f"{hoist}/Belt"))
            belt.SetTranslate(Gf.Vec3d(0, 0, depth / 2))
            belt.SetScale(Gf.Vec3f(0.02, 0.02, max(depth, 0.001)))
