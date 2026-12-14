"""Task: 픽앤플레이스 실습용 작은 팹 섹터 (환경만) — 사방이 벽인 방 14 x 20 m (Nav2 실습 Carter 창고처럼)

    좌표: 원점 = 로봇 출발 자리(남쪽 문 안쪽), +Y = 북쪽, 단위 m
                 북쪽 벽 (y 18): FOUP 선반 3개
       ┌───────────────────────────────────────┐
       │ EPR10                       스토커(포트 2) │
       │ EOX10                          선반 E4   │
       │ LST10      가운데: 로봇이 다니는 넓은 바닥   선반 E3 … │  동쪽 벽: FOUP 선반 5개
       │ DOX10                          선반 E0   │
       │   서쪽 벽: 장비 4대 (로드포트가 방 안쪽)          │
       │              출발 자리 (0, 0)   충전기      │
       └────────────[ 문 (닫힌 유리 미닫이) ]────────┘ 남쪽 벽 (y -2)
    벽 4.5 m (기둥 · 아래 띠), 작업 자리마다 바닥에 노란 정지 표시(로봇이 멈출 곳 = nav_goal)
    nav_goal yaw: LD-250 팔이 오른쪽(-Y, sector_robot_task.ARM_MOUNT)이라 오른쪽이 대상을 보게 섬
    장비 외형은 공장과 같은 CAD(assets/tools_cad), 크기는 fab_data/tool_specs.py (대부분 가정값)
    로드포트 받침면 0.908 m(SEMI 900 mm), 선반 칸 바닥 0.558 / 0.958 m (shelf_8.usda)
    충돌: 바닥 · 벽 · 문 · 장비(숨긴 상자) · 로드포트 받침 · 스토커 · 선반, FOUP 은 강체(3.6 kg) → 실제로 집고 놓을 수 있음
    판단(로봇 동작)은 없음 — 실습하는 쪽 Controller 가 get_params() 의 좌표를 쓰면 됨
"""
import math
from pathlib import Path

import numpy as np
from isaacsim.core.api.tasks import BaseTask
from isaacsim.core.prims import SingleXFormPrim
from isaacsim.core.utils.stage import add_reference_to_stage, get_current_stage
from pxr import Gf, UsdGeom, UsdLux

from fab_data.tool_specs import spec as tool_spec
from common import materials
from tasks.nnfc_fab_task import FOUP_USD, SHELF_USD, NnfcFabTask, yaw_quat

# 손잡이 치수를 바꾼 FOUP 사본(tools/make_foup.py 로 만듦)이 있으면 그걸 씀. 없으면 팀 원본 foup_200.usda
FOUP_CUSTOM = Path(__file__).resolve().parents[2] / "assets/foup/foup_custom.usda"
if FOUP_CUSTOM.exists():
    FOUP_USD = FOUP_CUSTOM

ROOM = (-7.0, -2.0, 7.0, 18.0)                 # x0, y0, x1, y1 (벽 가운데 선)
WALL_H, WALL_T = 4.5, 0.15
PILLAR_STEP, PILLAR = 3.5, (0.30, 0.25)        # 벽 안쪽 기둥 간격, (폭, 돌출)
DOOR_X, DOOR_W, DOOR_H = 0.0, 2.0, 2.4          # 남쪽 벽 문
WALL_GAP = 0.40                                # 벽과 장비 · 선반 뒷면 사이 (정비 공간)
STANDOFF = 1.25                                # 포트 · 칸 가운데에서 로봇 가운데까지 (섹터 실험 값)
TOOLS = ["DOX10", "LST10", "EOX10", "EPR10"]   # 남 -> 북. Tool1~3 후보(DOX10 · LST10 · EOX10) + 감광액 제거
TOOL_Y0, TOOL_GAP = 2.5, 1.4                   # 첫 장비 남쪽 끝 y, 장비 사이 간격
PORT_Z = 0.908
SHELF_D = 0.42
SHELF_LEVELS = (0.558, 0.958)
SLOT_MARK_W, SLOT_MARK_D = 0.33, 0.28            # 놓을 자리 표시 (선반 길이 방향 x 깊이) — FOUP 바닥 0.304 x 0.254 + 여유
SHELF_FOUP_YAW = 0.0                           # 선반 FOUP 회전 (바닥에서 가로로). 0 = 문이 벽 쪽 · 손잡이 좌우, 90 = 손잡이가 로봇 쪽 · 문이 옆
                                               # -> 로봇이 정면에서 들어가면 좌우가 문 면 · 뒷면(평평, 폭 0.224 m)이라 평행 그리퍼로 잡힘 (2026-12-11)
# 선반: (이름, 가운데 x, 가운데 y, yaw) — shelf_8 정면이 로컬 -Y 라 yaw -90 = 정면 -X(동쪽 벽), 0 = 정면 -Y(북쪽 벽)
_EX, _NY = ROOM[2] - WALL_T / 2 - WALL_GAP - SHELF_D / 2, ROOM[3] - WALL_T / 2 - WALL_GAP - SHELF_D / 2
SHELVES = [(f"E{k}", _EX, y, -90.0) for k, y in enumerate((2.5, 4.6, 6.7, 8.8, 10.9))] + \
          [(f"N{k}", x, _NY, 0.0) for k, x in enumerate((-1.2, 0.9, 3.0))]
SHELF_FILL = {"E0": (0, 1), "E1": (0,), "E2": (1,), "E3": (), "E4": (0, 1), "N0": (0,), "N1": (), "N2": (1,)}
STOCKER = (1.2, 2.4, 3.0, 14.6)                # 폭(x), 길이(y), 높이, 가운데 y — 북동쪽 구석, 포트가 서쪽(방 안)
PORT_FOUPS = {("LST10", 0), ("EOX10", 1)}
# 포트 FOUP 방향: 선반과 같게 '문 = 장비(스토커) 쪽, 손잡이 = 로봇 쪽 좌우' (FOUP yaw = 로봇 쪽 바깥 법선 + 90°)
# 전에는 장비 0° · 스토커 180° 라 FOUP 이 옆으로 90° 돌아 있어 로봇 쪽에서 손잡이를 못 잡음 (2026-12-13 관찰 자세 0개로 발견)
PORT_FOUP_YAW_TOOL = 90.0                       # 장비 포트 정면(로봇 쪽) = +x -> 0 + 90
PORT_FOUP_YAW_STK = -90.0                       # 스토커 포트 정면(로봇 쪽) = -x -> 180 + 90      # 처음부터 로드포트에 올려둘 FOUP (공정 끝나 회수할 것)


def _goal(x, y, face_deg):
    """대상 면이 face_deg 방향(바깥 법선)을 볼 때 로봇이 설 자리: 법선 쪽 STANDOFF, 오른쪽이 대상"""
    f = math.radians(face_deg)
    return [round(x + STANDOFF * math.cos(f), 3), round(y + STANDOFF * math.sin(f), 3), (face_deg - 90.0 + 180) % 360 - 180]


def tool_ports(tid):
    """장비 tid 의 로드포트 [(이름, (x, y, z))] — _build_tools 와 같은 계산 (장면을 만들기 전에 로봇 자리를 정할 때)"""
    back = ROOM[0] + WALL_T / 2 + WALL_GAP
    y = TOOL_Y0
    for t in TOOLS:
        sp = tool_spec(t)
        la, lp = max(sp["w"], sp["d"]), min(sp["w"], sp["d"])
        by, port_x = y + lp / 2, back + la + 0.1 + 0.2
        if t == tid:
            return [(f"{t}_LP{j}", (round(port_x, 3), round(by + o, 3), PORT_Z))
                    for j, o in enumerate([-0.32, 0.32] if lp >= 1.2 else [0.0])]
        y += lp + TOOL_GAP
    raise KeyError(tid)


class PracticeSectorTask(NnfcFabTask):
    """NnfcFabTask 의 그리기 도우미(_box · _cyl · _place_cad · 바닥 타일 · 신호탑 색)만 빌려 씀"""

    def __init__(self, name="practice_sector_task"):
        super().__init__(lanes=False, amr=False, oht_vehicles=False, name=name)
        self.points = {}

    def set_up_scene(self, scene):
        BaseTask.set_up_scene(self, scene)
        self.stage = get_current_stage()
        self._cad_size = {}
        x0, y0, x1, y1 = ROOM
        cx, cy, w, d = (x0 + x1) / 2, (y0 + y1) / 2, x1 - x0, y1 - y0
        self._box("/World/Floor/Slab", (cx, cy, -0.05), (w, d, 0.1), (0.95, 0.95, 0.96), True)
        self._build_floor_tiles(cx, cy, w, d)
        self._build_walls(x0, y0, x1, y1)
        self._goal_n = 0
        self._build_tools()
        self._build_shelves()
        self._build_stocker()
        self._box("/World/Room/Charger", (DOOR_X + 2.2, y0 + WALL_T / 2 + 0.2, 0.25), (0.6, 0.3, 0.5), (0.30, 0.32, 0.36), True)
        self._box("/World/Room/StartPad", (0.0, 0.0, 0.004), (0.8, 1.1, 0.002), (0.55, 0.75, 1.0))
        self._build_lights(cx, cy, w, d)
        self.material_summary = materials.apply(self.stage)          # 보이는 재질 · 물리 재질 · 빠진 충돌체
        self.points.update(room=ROOM, door={"x": [DOOR_X - DOOR_W / 2, DOOR_X + DOOR_W / 2], "y": y0},
                           robot_start=[0.0, 0.0, 90.0])

    # ---------- 벽 · 문 ----------
    def _build_walls(self, x0, y0, x1, y1):
        wc, band, pc = (0.86, 0.87, 0.89), (0.45, 0.47, 0.50), (0.80, 0.81, 0.84)
        dl, dr = DOOR_X - DOOR_W / 2, DOOR_X + DOOR_W / 2
        walls = [("S_L", ((x0 + dl) / 2, y0), (dl - x0, WALL_T)), ("S_R", ((dr + x1) / 2, y0), (x1 - dr, WALL_T)),
                 ("N", ((x0 + x1) / 2, y1), (x1 - x0, WALL_T)),
                 ("W", (x0, (y0 + y1) / 2), (WALL_T, y1 - y0)), ("E", (x1, (y0 + y1) / 2), (WALL_T, y1 - y0))]
        for name, c, s in walls:
            self._box(f"/World/Walls/{name}", (c[0], c[1], WALL_H / 2), (s[0], s[1], WALL_H), wc, True)
            self._box(f"/World/Walls/{name}_Band", (c[0], c[1], 0.1), (s[0] + 0.02, s[1] + 0.02, 0.2), band)
        self._box("/World/Walls/S_Top", (DOOR_X, y0, (DOOR_H + WALL_H) / 2), (DOOR_W, WALL_T, WALL_H - DOOR_H), wc, True)
        for k, sx in enumerate((dl - 0.04, dr + 0.04)):                    # 문틀 + 닫힌 유리 미닫이 (충돌 있음)
            self._box(f"/World/Door/Frame{k}", (sx, y0, DOOR_H / 2), (0.08, 0.2, DOOR_H), (0.55, 0.57, 0.60), True)
        self._box("/World/Door/Header", (DOOR_X, y0, DOOR_H + 0.04), (DOOR_W + 0.16, 0.2, 0.08), (0.55, 0.57, 0.60))
        self._box("/World/Door/Glass", (DOOR_X, y0, DOOR_H / 2), (DOOR_W, 0.04, DOOR_H), (0.62, 0.74, 0.82), True)
        self._box("/World/Door/Bar", (DOOR_X, y0 + 0.03, 1.0), (DOOR_W * 0.8, 0.03, 0.05), (0.40, 0.42, 0.45))
        pw, pd = PILLAR                                                     # 벽 안쪽 기둥
        k = 0
        for x in np.arange(x0 + PILLAR_STEP, x1 - 0.5, PILLAR_STEP):
            for y, s in ((y0, 1), (y1, -1)):
                if y == y0 and abs(x - DOOR_X) < DOOR_W / 2 + 0.4:
                    continue
                self._box(f"/World/Walls/Pillar{k}", (x, y + s * (WALL_T + pd) / 2, WALL_H / 2), (pw, pd, WALL_H), pc, True)
                k += 1
        for y in np.arange(y0 + PILLAR_STEP, y1 - 0.5, PILLAR_STEP):
            for x, s in ((x0, 1), (x1, -1)):
                self._box(f"/World/Walls/Pillar{k}", (x + s * (WALL_T + pd) / 2, y, WALL_H / 2), (pd, pw, WALL_H), pc, True)
                k += 1

    def _stop_mark(self, goal):
        """로봇이 멈출 자리 바닥 표시 (LD-250 0.97 x 0.72 m 보다 조금 크게)"""
        x, y, yaw = goal
        self._box(f"/World/Room/Stop{self._goal_n:02d}", (x, y, 0.004), (1.1, 0.85, 0.002), (1.0, 0.86, 0.35), yaw=yaw)
        self._goal_n += 1

    # ---------- 장비 (서쪽 벽, 로드포트가 +X 방 안쪽) ----------
    def _build_tools(self):
        back = ROOM[0] + WALL_T / 2 + WALL_GAP
        y, self.points["tools"] = TOOL_Y0, {}
        for k, tid in enumerate(TOOLS):
            sp = tool_spec(tid)
            la, lp = max(sp["w"], sp["d"]), min(sp["w"], sp["d"])   # 깊이(x) 를 긴 변으로 → 방 쪽 폭을 줄임
            h = sp["h"]
            bx, by = back + la / 2, y + lp / 2
            port_x = back + la + 0.1 + 0.2                          # 본체 앞 0.1 m 띄우고 받침 0.4 m 의 가운데
            root = f"/World/Tools/{tid}"
            self._place_cad(root, sp["kind"], sp["color"], bx, by, la, lp, h, 0.0)
            ports = []
            for j, o in enumerate([-0.32, 0.32] if lp >= 1.2 else [0.0]):
                py = by + o
                self._box(f"{root}/LP{j}/Stand", (port_x, py, PORT_Z / 2), (0.40, 0.40, PORT_Z), (0.35, 0.37, 0.40), True)   # 충돌은 받침 통째로 (얇은 판은 뚫림)
                self._box(f"{root}/LP{j}/Plate", (port_x, py, PORT_Z - 0.008), (0.45, 0.45, 0.018), (0.20, 0.20, 0.22))
                ports.append({"name": f"{tid}_LP{j}", "xyz": [round(port_x, 3), round(py, 3), PORT_Z], "yaw": PORT_FOUP_YAW_TOOL,
                              "foup": (tid, j) in PORT_FOUPS})
                if (tid, j) in PORT_FOUPS:
                    self._add_foup(f"{tid}_LP{j}", (port_x, py, PORT_Z), PORT_FOUP_YAW_TOOL)
            lx, ly = bx + la / 2 - 0.15, by + lp / 2 - 0.15           # 신호탑 (아래부터 파랑 · 초록 · 노랑 · 빨강)
            self._cyl(f"{root}/Tower/Pole", (lx, ly, h + 0.12), 0.02, 0.24, (0.55, 0.56, 0.58))
            lit = [1, 2, 1, 0][k]                                   # 가동 · 완료 · 가동 · 반송 대기
            for s, c in enumerate(self.TOWER):
                self._cyl(f"{root}/Tower/S{s}", (lx, ly, h + 0.27 + s * 0.075), 0.05, 0.07, c if s == lit else self._dim(c))
            goal = _goal(port_x, by, 0.0)
            self._stop_mark(goal)
            self.points["tools"][tid] = {"model": sp["model"], "kind": sp["kind_name"], "size_m": [la, lp, h],
                                         "body_center": [round(bx, 3), round(by, 3)], "ports": ports, "nav_goal": goal}
            y += lp + TOOL_GAP

    # ---------- FOUP 선반 (동쪽 · 북쪽 벽, 정면이 방 안쪽) ----------
    def _build_shelves(self):
        self.points["shelves"] = []
        for name, sx, sy, yaw in SHELVES:
            add_reference_to_stage(str(SHELF_USD), f"/World/Shelves/{name}")
            SingleXFormPrim(f"/World/Shelves/{name}", position=np.array([sx, sy, 0.0]), orientation=yaw_quat(yaw))
            for k in range(5):                         # 앞 기둥(칸 사이마다 세로)은 넣고 빼는 데 걸림 -> 뺌, 뒤 기둥 · 뒷판은 남김
                self.stage.GetPrimAtPath(f"/World/Shelves/{name}/Post_F{k}").SetActive(False)
            c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
            for lv, z in enumerate(SHELF_LEVELS):      # shelf_8 판이 얇아 떨어뜨리면 뚫림 -> 판 아래 숨긴 두꺼운 충돌 상자
                cp = f"/World/Shelves/{name}_Collide{lv}"
                self._box(cp, (sx, sy, z - 0.04), (1.6, SHELF_D, 0.08), (1, 1, 1), True, yaw=yaw)
                UsdGeom.Imageable(self.stage.GetPrimAtPath(cp)).MakeInvisible()
            slots = []
            for lv, z in enumerate(SHELF_LEVELS):
                for i, lx in enumerate((-0.6, -0.2, 0.2, 0.6)):
                    full = lv in SHELF_FILL.get(name, ())
                    xy = (round(sx + lx * c, 3), round(sy + lx * s, 3))
                    slots.append({"name": f"{name}_L{lv}_{i}", "xyz": [*xy, z], "yaw": yaw + SHELF_FOUP_YAW, "foup": full})
                    self._slot_mark(f"/World/Shelves/{name}_Mark/L{lv}_{i}", xy, z, yaw)
                    if full:
                        self._add_foup(f"{name}_L{lv}_{i}", (*xy, z), yaw + SHELF_FOUP_YAW)
            goal = _goal(sx, sy, yaw - 90.0)                          # 정면 = 로컬 -Y = yaw - 90
            self._stop_mark(goal)
            self.points["shelves"].append({"name": name, "center": [round(sx, 3), round(sy, 3)], "yaw": yaw,
                                           "slots": slots, "nav_goal": goal})

    def _slot_mark(self, root, xy, z, yaw):
        """선반 판 위 FOUP 놓을 자리 표시: 노란 테두리(FOUP 바닥 0.304 x 0.254 + 여유) + 앞쪽(로봇 쪽) 가운데 눈금. 충돌 없음"""
        w, d, t, h = SLOT_MARK_W, SLOT_MARK_D, 0.012, 0.002
        zc = z - 0.008 + h / 2 + 0.0005                   # 보이는 판 윗면(칸 높이 - 8 mm) 바로 위
        c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
        to_w = lambda lx, ly: (xy[0] + lx * c - ly * s, xy[1] + lx * s + ly * c, zc)     # 선반 로컬 -> 세계
        col = (1.0, 0.86, 0.35)
        self._box(f"{root}/Front", to_w(0, -d / 2), (w, t, h), col, yaw=yaw)            # 로컬 -Y = 선반 정면
        self._box(f"{root}/Back", to_w(0, d / 2), (w, t, h), col, yaw=yaw)
        self._box(f"{root}/Left", to_w(-w / 2, 0), (t, d, h), col, yaw=yaw)
        self._box(f"{root}/Right", to_w(w / 2, 0), (t, d, h), col, yaw=yaw)
        self._box(f"{root}/Tick", to_w(0, d / 2 - 0.03), (t, 0.05, h), col, yaw=yaw)  # FOUP 문 쪽(벽 쪽) 가운데 눈금

    # ---------- 스토커 (북동쪽 구석, 입출고 포트 2개가 서쪽) ----------
    def _build_stocker(self):
        sw, sd, sh, sy = STOCKER
        bx = ROOM[2] - WALL_T / 2 - WALL_GAP - sw / 2
        self._box("/World/Stocker/Body", (bx, sy, sh / 2), (sw, sd, sh), (0.88, 0.89, 0.91), True)
        self._box("/World/Stocker/Band", (bx - sw / 2 - 0.005, sy, 2.2), (0.01, sd, 0.12), (0.95, 0.62, 0.25))
        self._box("/World/Stocker/Window", (bx - sw / 2 - 0.005, sy, 1.6), (0.01, sd * 0.7, 0.6), (0.35, 0.45, 0.55))
        port_x, ports = bx - sw / 2 - 0.1 - 0.2, []
        for j, o in enumerate((-0.5, 0.5)):
            py = sy + o
            self._box(f"/World/Stocker/IO{j}/Stand", (port_x, py, PORT_Z / 2), (0.40, 0.40, PORT_Z), (0.35, 0.37, 0.40), True)   # 충돌은 받침 통째로 (얇은 판은 뚫림)
            self._box(f"/World/Stocker/IO{j}/Plate", (port_x, py, PORT_Z - 0.008), (0.45, 0.45, 0.018), (0.20, 0.20, 0.22))
            ports.append({"name": f"STK_IO{j}", "xyz": [round(port_x, 3), round(py, 3), PORT_Z], "yaw": PORT_FOUP_YAW_STK,
                          "foup": j == 0})
        self._add_foup("STK_IO0", (port_x, sy - 0.5, PORT_Z), PORT_FOUP_YAW_STK)
        goal = _goal(port_x, sy, 180.0)
        self._stop_mark(goal)
        self.points["stocker"] = {"size_m": [sw, sd, sh], "center": [round(bx, 3), sy], "ports": ports, "nav_goal": goal}

    def _add_foup(self, name, xyz, yaw_deg):
        p = f"/World/FOUPs/{name}"
        add_reference_to_stage(str(FOUP_USD), p)
        SingleXFormPrim(p, position=np.array(xyz, float), orientation=yaw_quat(yaw_deg))

    def _build_lights(self, cx, cy, w, d):
        dome = UsdLux.DomeLight.Define(self.stage, "/World/Lights/Dome")
        dome.CreateIntensityAttr(700.0)
        key = UsdLux.DistantLight.Define(self.stage, "/World/Lights/Key")
        key.CreateIntensityAttr(2.5)
        key.CreateAngleAttr(25.0)
        UsdGeom.XformCommonAPI(key).SetRotate(Gf.Vec3f(35.0, 15.0, 0.0))
        for i, (lx, ly) in enumerate([(cx - w / 4, cy - d / 4), (cx + w / 4, cy - d / 4),
                                      (cx - w / 4, cy + d / 4), (cx + w / 4, cy + d / 4)]):   # 천장 사각 조명 4개
            lt = UsdLux.RectLight.Define(self.stage, f"/World/Lights/Ceiling{i}")
            lt.CreateWidthAttr(w / 2 * 0.7)
            lt.CreateHeightAttr(d / 2 * 0.7)
            lt.CreateIntensityAttr(900.0)
            UsdGeom.XformCommonAPI(lt).SetTranslate(Gf.Vec3d(lx, ly, WALL_H - 0.1))

    # ---------- BaseTask ----------
    def post_reset(self):
        pass

    def pre_step(self, time_step_index, simulation_time):
        pass

    def get_observations(self):
        return {}

    def get_params(self):
        return self.points
