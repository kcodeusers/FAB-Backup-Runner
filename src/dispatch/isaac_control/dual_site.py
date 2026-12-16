"""최종 dual 맵(28 × 20 m, 두 섹터) 정차표: 접근점 · 도킹 자세 · 구역 · 팔 계획 입력 여부. Isaac 없이 동작.

원본 (팀 파일, 고치지 않음)
  isaacpjt/fab_scene/maps/fabmover_map_dual_goals.yaml   이름 · 설비 앞 1.25 m 로봇 자리 · yaw(로봇 오른쪽이 설비를 봄)
  app/backend/app/services/station_table.json            관제 정차표 (동쪽 섹터: 팔 계획 입력과 같은 좌표)

팀 도킹 규칙 (관제 정차표에서 확인, 2026-12-15)
  도킹 yaw = goals yaw + 90° (뒤쪽 = 팔 · 그리퍼 면이 설비를 봄), 접근점 = 도킹 자리에서 앞으로 1.2 m, 후진 도킹(-1).
  스토커(s · d)는 열(C0–C3, 0.4 m 간격)마다 정차가 따로 있다.
  동쪽 tool1–3 · tool5 · s1–s8 은 관제 정차표 값을 그대로 쓰고 (팔 계획 입력 runs/stations/*.pkl 과 같은 자리),
  옮겨진 tool4 와 서쪽(tool6–8, d1–d5)은 위 규칙으로 만든다. 서쪽은 가운데 x = −7 m 기준 거울.
충전(c1–c4): 바닥 무선 충전 패드(0.96 × 1.26 m, y 방향이 김) 위에 남쪽을 보고 후진으로 들어가 선다 (아래 이유).
"""
from __future__ import annotations

import json
import math
from dataclasses import dataclass
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[3]
GOALS = REPO / "isaacpjt/fab_scene/maps/fabmover_map_dual_goals.yaml"
TABLE = REPO / "app/backend/app/services/station_table.json"
ARM_RUNS = REPO / "src/manipulation/arm_planner/runs/stations"
MIRROR_X = -7.0            # 두 섹터 경계 (가운데 장비 벽 사이)
APPROACH_M = 1.2
COL_PITCH = 0.4            # 스토커 열 간격 (관제 정차표)
# 팀 이름 → 선반 · 설비 프림 이름 (goals.yaml prim 끝) → 팔 계획 정차 이름
ARM_NAME = {"EPR10": "tool_EPR10", "EOX10": "tool_EOX10", "LST10": "tool_LST10", "DOX10": "tool_DOX10", "Stocker": "stocker"}


@dataclass
class Stop:
    station_id: str          # 예) tool1_tool_EPR10, s4_shelf_E4_C1, c2_charger
    site: str                # goals 이름 (tool1, s4, d2, c1 …)
    kind: str                # tool | todo | done | charger
    zone: str                # east | west
    dock: tuple              # (x, y, yaw_deg)
    approach: tuple          # (x, y, yaw_deg)
    dock_direction: int      # -1 후진 도킹, +1 전진
    arm_station: str | None  # 팔 계획 정차 이름 (없으면 None)
    arm_ok: bool             # 팔 계획 입력(pkl)이 저장소에 있고 이 자리와 맞음

    def as_table(self):
        """관제 · 팀 실행기 정차표 한 줄 (yaw 는 rad)."""
        r = lambda p: [round(p[0], 3), round(p[1], 3), round(math.radians(p[2]), 6)]
        return {"station_id": self.station_id, "arm_station": self.arm_station, "approach": r(self.approach),
                "dock": r(self.dock), "dock_direction": self.dock_direction}


def _deg(a):
    d = round((math.degrees(a) + 180.0) % 360.0 - 180.0, 6)
    return 0.0 if d == 0 else d


def _ahead(p, d):
    x, y, yaw = p
    return (x + d * math.cos(math.radians(yaw)), y + d * math.sin(math.radians(yaw)), yaw)


def _pkl_pose(arm):
    """팔 계획 입력 pkl 의 robot_pose (x, y, yaw_deg). 없으면 None."""
    import pickle
    for f in (f"{arm}_tb.pkl", f"{arm}.pkl"):
        p = ARM_RUNS / f
        if p.exists():
            try:
                rp = pickle.load(open(p, "rb"))["robot_pose"]
            except Exception:
                return None
            return (round(float(rp[0]), 4), round(float(rp[1]), 4), _deg(float(rp[2])))
    return None


class DualSite:
    def __init__(self, goals=GOALS, table=TABLE):
        g = yaml.safe_load(Path(goals).read_text(encoding="utf-8"))
        self.goals = g["goals"]
        tab = json.loads(Path(table).read_text(encoding="utf-8")) if Path(table).exists() else {}
        self.team = tab
        self.team_rows = {x["station_id"]: x for v in tab.values() for x in v["stops"]}
        self.stops: dict[str, Stop] = {}
        for site, v in self.goals.items():
            kind = v["kind"]
            zone = "east" if v["x"] > MIRROR_X else "west"
            prim = v["prim"].rsplit("/", 1)[-1]
            if kind == "charger":
                # 패드 위에 남쪽을 보고 후진으로 들어가 선다 (팔 쪽 뒤가 북쪽 벽): 북쪽을 보고 서면 차체 뒤(팔, 1.19 m)가
                # 남쪽 통로로 나와 tool6(EPR10_B) 위 통로가 1.1 m 로 좁아져 다른 AMR 이 못 지나감 (dual 시뮬 2026-12-15)
                dock = (v["x"], v["y"], _deg(v["yaw"] - math.pi))
                self._add(Stop(f"{site}_charger", site, kind, zone, dock, _ahead(dock, APPROACH_M), -1, None, False))
                continue
            dock0 = (v["x"], v["y"], _deg(v["yaw"] + math.pi / 2))
            team = {s["station_id"]: s for s in tab.get(site, {}).get("stops", [])}
            if kind in ("todo", "done"):
                # 열 C0–C3: 선반 길이 방향(= 로봇 옆 방향)으로 0.4 m. 관제 정차표의 열 순서를 따름 (C0 = 로봇 오른쪽 0.4 m, C1 = 가운데)
                # 서쪽 d(반납 선반)도 같은 순서: 희범님 팔 계획(#42, shelf_E*_B_C*)의 robot_pose 가 C0 = 로봇 오른쪽
                yaw = dock0[2]
                lx, ly = -math.sin(math.radians(yaw)), math.cos(math.radians(yaw))     # 로봇 왼쪽
                for c in range(4):
                    k = (c - 1) * COL_PITCH
                    dock = (dock0[0] + k * lx, dock0[1] + k * ly, yaw)
                    arm = f"shelf_{prim}_C{c}"
                    sid = f"{site}_{arm}"
                    self._add(self._from_team(team.get(sid), sid, site, kind, zone, dock, arm))
            else:
                arm = ARM_NAME.get(prim)
                sid = f"{site}_{arm}" if arm else f"{site}_tool_{prim}"
                self._add(self._from_team(team.get(sid), sid, site, kind, zone, dock0, arm or f"tool_{prim}"))
        # 관제 정차표에 없는 열(s5 의 C3: 선반 E3 은 열 3개)은 뺀다
        drop = [k for k, st in self.stops.items() if st.kind == "todo" and st.site in tab
                and k not in {x["station_id"] for x in tab[st.site]["stops"]}]
        for k in drop:
            del self.stops[k]
        # 서쪽 d 는 동쪽 거울이라 같은 선반 모양 → 동쪽에 없는 열(E3 의 C3)은 서쪽(E3_B)도 뺀다
        team_arm = {x["arm_station"] for v in tab.values() for x in v["stops"]}
        for k in [k for k, st in self.stops.items() if st.kind == "done" and st.arm_station]:
            twin = self.stops[k].arm_station.replace("_B_C", "_C")
            if twin.rsplit("_C", 1)[0] + "_C0" in team_arm and twin not in team_arm:
                del self.stops[k]

    def _from_team(self, t, sid, site, kind, zone, dock, arm):
        if t is not None:
            d = (t["dock"][0], t["dock"][1], _deg(t["dock"][2]))
            a = (t["approach"][0], t["approach"][1], _deg(t["approach"][2]))
            same = math.dist(d[:2], dock[:2]) < 0.05 and abs(_deg(math.radians(d[2] - dock[2]))) < 1.0
            if same:
                ok = (ARM_RUNS / f"{arm}_tb.pkl").exists() or (ARM_RUNS / f"{arm}.pkl").exists()
                return Stop(sid, site, kind, zone, d, a, int(t["dock_direction"]), arm, ok)
        # 서쪽(tool6–8 · d1–d5) · 옮겨진 자리(tool4): 규칙으로 만든 자리. 팔 계획 입력(pkl)의 robot_pose 가
        # 이 자리와 맞으면(5 cm · 1° 안) 팔 계획을 쓴다 — pkl 자리를 그대로 도킹 자리로 (팔이 그 자리 기준으로 계획됨)
        rp = _pkl_pose(arm)
        if rp is not None and math.dist(rp[:2], dock[:2]) < 0.05 and abs(_deg(math.radians(rp[2] - dock[2]))) < 1.0:
            return Stop(sid, site, kind, zone, rp, _ahead(rp, APPROACH_M), -1, arm, True)
        return Stop(sid, site, kind, zone, dock, _ahead(dock, APPROACH_M), -1, arm, False)

    def _add(self, s: Stop):
        self.stops[s.station_id] = s

    # ---- 조회 ------------------------------------------------------------------
    def of_kind(self, kind, zone=None):
        return [s for s in self.stops.values() if s.kind == kind and (zone is None or s.zone == zone)]

    def sites(self, kind):
        return sorted({s.site for s in self.of_kind(kind)}, key=lambda n: (len(n), n))

    def site_stops(self, site):
        return [s for s in self.stops.values() if s.site == site]

    def chargers(self):
        return sorted(self.of_kind("charger"), key=lambda s: s.site)

    def start_poses(self, n):
        """로봇 n 대의 시작 자리: 충전 패드 c1, c2 … (4대 넘으면 오류)."""
        ch = self.chargers()
        if n > len(ch):
            raise ValueError(f"충전 자리 {len(ch)}곳보다 로봇이 많음 ({n})")
        return [c.dock for c in ch[:n]]

    KIND_TABLE = {"tool": "process_tool", "todo": "stocker", "done": "done_stocker", "charger": "charger"}

    def picks(self, st: Stop):
        """작업 칸 (관제 정차표 picks). 동쪽은 관제 정차표 그대로, 새 자리는 장면 이름으로 만든다:
        장비 = goals 의 pick(LP0, 공정 끝) · place(LP1, 공정 전), d 열 = 동쪽 짝(거울) 열의 칸 이름에 _B (#42 팔 계획 pkl 의 picks 와 같은 이름)."""
        row = self.team_rows.get(st.station_id)
        if row is not None and st.arm_ok:
            return row["picks"]
        g = self.goals[st.site]
        if st.kind == "tool":
            return [{"pick": g["pick"], "team_port": g["pick"].rsplit("_", 1)[-1], "rack_slots": ["S4", "S3", "S2", "S1"]},
                    {"pick": g["place"], "team_port": g["place"].rsplit("_", 1)[-1], "rack_slots": ["S4", "S3", "S2", "S1"]}]
        if st.kind == "done":
            twin = self.team_rows.get(None)
            prim = g["prim"].rsplit("/", 1)[-1]                   # E4_B
            east = prim[:-2]
            col = st.station_id.rsplit("_C", 1)[-1]
            for v in self.team.values():
                for x in v["stops"]:
                    if x["arm_station"] == f"shelf_{east}_C{col}":
                        twin = x
            if twin:
                return [dict(p, pick=p["pick"].replace(east + "_", prim + "_", 1)) for p in twin["picks"]]
        return []

    def table_json(self):
        """dual 정차표 (팀 station_table.json 과 같은 모양: {site: {kind, usd, stops: [...]}}). 팔 계획이 있는 자리는 arm_plan=True."""
        out = {}
        for s in self.stops.values():
            if s.kind == "charger":
                continue
            prim = self.goals[s.site]["prim"].rsplit("/", 1)[-1]
            e = out.setdefault(s.site, {"kind": self.KIND_TABLE[s.kind], "usd": prim, "zone": s.zone, "stops": []})
            row = s.as_table()
            row["picks"] = self.picks(s)
            row["arm_plan"] = s.arm_ok
            e["stops"].append(row)
        return out

    def fab_stations_json(self):
        """이승재님 관제 dual 입력(FAB_STATIONS, feat/mirror-west-control 의 map_profile.py 형식)으로. 팔 계획이 있는 자리만."""
        fac = {}
        for site, v in self.table_json().items():
            stops = []
            for r in v["stops"]:
                if not r["arm_plan"]:
                    continue
                kind = self.stops[r["station_id"]].kind
                # 선반 용도대로: 공급 선반(todo)은 꺼내기만, 반납 선반(done)은 내려놓기만, 장비(tool)는 둘 다
                cp, cd = {"todo": (True, False), "done": (False, True)}.get(kind, (True, True))
                picks = [dict(team_port=p["team_port"], pick=p["pick"], can_pick=cp, can_drop=cd,
                              rack_slots=p["rack_slots"], drop_rack_slots=p["rack_slots"]) for p in r["picks"]]
                stops.append(dict(station_id=r["station_id"], frame_id="map", arm_station=r["arm_station"],
                                  approach=r["approach"], dock=r["dock"], dock_direction=-1, picks=picks))
            if stops:
                fac[site] = {"prim": self.goals[site]["prim"], "stops": stops}
        return {"map_profile": "dual", "facilities": fac}

if __name__ == "__main__":
    site = DualSite()
    for s in site.stops.values():
        print(f"{s.station_id:22s} {s.kind:7s} {s.zone:4s} dock {tuple(round(v, 3) for v in s.dock)} "
              f"appr {tuple(round(v, 3) for v in s.approach)} 팔 {'O' if s.arm_ok else '-'}")
