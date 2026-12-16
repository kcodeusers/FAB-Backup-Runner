"""2차 통합 정차칸 대응표: 관제의 station_table.json 하나를 그대로 쓴다 (36 정차, 팀 설비 tool1~5 · s1~s8).

dock = 팔 계획 robot_pose + 후진 쪽 12 mm (도킹이 덜 들어가는 만큼), dock_direction -1 = 그리퍼(로봇 뒤)가 작업대를 향함.
접근점(approach)은 관제 표에도 있지만 fbr_nav 가 지도·다른 AMR 을 보고 다시 고른다.
이름은 관제 station_id(s1_shelf_N0_C0), 팔 정차(shelf_N0_C0) 어느 쪽으로도 찾는다.
"""
from __future__ import annotations

import json
import math
from pathlib import Path

TABLE = Path(__file__).resolve().parents[3] / "app/backend/app/services/station_table.json"


class StationTable:
    def __init__(self, path: str | Path | None = None):
        from fbr_nav.site import profile
        if path is None and profile() == "dual":           # 최종 두 섹터 맵 (2026-12-15): 팀 도킹 규칙으로 만든 정차표
            from isaac_control.dual_site import DualSite
            raw = DualSite().table_json()
        else:
            raw = json.loads(Path(path or TABLE).read_text(encoding="utf-8"))
        self.stops: dict[str, dict] = {}
        self.alias: dict[str, str] = {}
        for team, fac in raw.items():
            for s in fac["stops"]:
                row = dict(s, team=team, usd=fac.get("usd"), kind=fac.get("kind"))
                self.stops[s["station_id"]] = row
                self.alias[s["arm_station"]] = s["station_id"]
        self.by_team = {t: [s["station_id"] for s in f["stops"]] for t, f in raw.items()}

    def get(self, name: str) -> dict:
        return self.stops[self.alias.get(name, name)]

    def dock(self, name: str) -> tuple[float, float, float]:
        """(x, y, yaw°) — fbr_nav set_goal 입력."""
        x, y, yaw = self.get(name)["dock"]
        return x, y, math.degrees(yaw)

    def __contains__(self, name):
        return self.alias.get(name, name) in self.stops
