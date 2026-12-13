"""실습 섹터 지도: 정차 위치·포트·FOUP·경로. Isaac 없이 동작 (USD에서 뽑은 practice_map.json 사용)."""
from __future__ import annotations

import json
import math
from pathlib import Path

from dataclasses import dataclass

from fbr_dispatch.layout import Layout

MAP_PATH = Path(__file__).resolve().parent / "practice_map.json"
# AMR 시작 자세 (x, y, yaw°). 01 = 장면의 StartPad, 02 = 스토커 앞 Stop12 (Isaac 실행기·관제·데모 공통)
DEFAULT_START = {"fabmover_01": (0.0, 0.0, 90.0), "fabmover_02": (3.775, 14.6, 90.0)}


class PracticeMap:
    def __init__(self, path: str | Path = MAP_PATH):
        d = json.loads(Path(path).read_text(encoding="utf-8"))
        self.raw = d
        self.stops: dict[str, dict] = d["stops"]
        self.ports: dict[str, dict] = d["ports"]
        self.foups: dict[str, str] = dict(d["foups"])          # FOUP 이름 → 지금 놓인 포트
        self.rack_slots: dict[str, list[float]] = d["rack_slots"]
        self.aisle = d["aisle"]
        self.places = {**self.stops, "home": d["home"], "charger": d["charger"]}

    # ---- 위치 -----------------------------------------------------------------
    def pose(self, place: str) -> tuple[float, float, float]:
        """정차 이름(Stop04, home, charger) 또는 포트 이름(E0.L0_0) → 로봇이 설 자세 (x, y, yaw°)."""
        if place in self.ports:
            place = self.ports[place]["stop"]
        p = self.places[place]
        return p["x"], p["y"], p["yaw"]

    def stop_of(self, port: str) -> str:
        return self.ports[port]["stop"]

    def nearest_place(self, x: float, y: float) -> str:
        return min(self.places, key=lambda n: math.dist((x, y), (self.places[n]["x"], self.places[n]["y"])))

    # ---- 경로 -----------------------------------------------------------------
    def path(self, start: tuple[float, float], place: str) -> list[tuple[float, float]]:
        """방 가운데 남북 통로를 쓰는 ㄷ자 경로: 통로로 나감 → 남북 이동 → 목표 y에서 정차 위치로 진입.
        장애물(장비·선반·스토커)은 방 가장자리에 있고 가운데는 비어 있다는 실습 섹터 구조를 이용한다."""
        gx, gy, _ = self.pose(place)
        ax, lo, hi = self.aisle["x"], self.aisle["y_min"], self.aisle["y_max"]
        sx, sy = start
        cy_s = min(max(sy, lo), hi)
        cy_g = min(max(gy, lo), hi)
        pts = [(sx, sy), (sx, cy_s), (ax, cy_s), (ax, cy_g), (gx, cy_g), (gx, gy)]
        out = [pts[0]]
        for p in pts[1:]:
            if math.dist(p, out[-1]) > 1e-3:
                out.append(p)
        # 같은 직선 위 중간점 제거
        i = 1
        while i < len(out) - 1:
            (x0, y0), (x1, y1), (x2, y2) = out[i - 1], out[i], out[i + 1]
            if abs((x1 - x0) * (y2 - y0) - (y1 - y0) * (x2 - x0)) < 1e-6:
                out.pop(i)
            else:
                i += 1
        return out

    @staticmethod
    def path_length(path: list[tuple[float, float]]) -> float:
        return sum(math.dist(a, b) for a, b in zip(path, path[1:]))

    # ---- 배차 엔진용 Layout ----------------------------------------------------
    def layout(self, amr_speed: float = 0.8, handling: float = 30.0) -> Layout:
        """fbr_dispatch 엔진에 넘길 Layout. 포트 위치 = 로봇이 서는 정차 좌표, 정차 위치는 staging 으로 등록."""
        stations = {n: self.pose(n)[:2] for n in self.ports}
        bay_of = {n: "practice" for n in self.ports}
        staging = {n: (p["x"], p["y"]) for n, p in self.places.items()}
        return PracticeLayout(stations=stations, bay_of=bay_of, staging=staging, rail_order=list(stations),
                              rail_length=1.0, amr_speed=amr_speed, amr_handling=handling, pmap=self)

    def travel_time(self, start_xy, place: str, start_yaw: float = 90.0, speed: float = 0.8,
                    turn_rate: float = 40.0) -> float:
        """실제로 보낼 경로(통로 경유) + 회전 시간. 배차 엔진의 ETA와 로봇 움직임이 같은 계산을 쓴다."""
        from .motion import Trajectory
        return Trajectory(self.path(start_xy, place), start_yaw, self.pose(place)[2], speed, turn_rate).duration


@dataclass
class PracticeLayout(Layout):
    pmap: PracticeMap | None = None

    def amr_travel(self, a: str, b: str) -> float:
        place_b = b if b in self.pmap.ports or b in self.pmap.places else None
        if place_b is None:
            return super().amr_travel(a, b)
        return self.pmap.travel_time(self.point(a), place_b, speed=self.amr_speed)
