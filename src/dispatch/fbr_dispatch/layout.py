"""스테이션 좌표, 베이, 이동 시간 모델. 기본값은 저장소의 5개 스테이션 라인."""
from __future__ import annotations

from dataclasses import dataclass, field


@dataclass
class Layout:
    # 바닥 좌표 (m). AMR은 맨해튼 거리로 근사한다.
    stations: dict[str, tuple[float, float]]
    # 스테이션이 속한 베이
    bay_of: dict[str, str]
    # 베이별 AMR 선배치 대기 지점 (좌표)
    staging: dict[str, tuple[float, float]]
    # OHT 일방통행 루프 위 스테이션 순서와 루프 길이 (m)
    rail_order: list[str]
    rail_length: float
    amr_speed: float = 1.0          # m/s
    amr_handling: float = 25.0      # 도킹·비전 정렬·집기 또는 놓기 1회 (s)
    oht_speed: float = 2.0          # m/s
    oht_hoist: float = 16.0         # 호이스트 1회 (s)
    bottleneck: set[str] = field(default_factory=set)
    rail: object = None             # RailNetwork가 있으면 OHT 시간은 실제 레일 그래프로 계산

    def point(self, name: str) -> tuple[float, float]:
        if name in self.stations:
            return self.stations[name]
        if name in self.staging:
            return self.staging[name]
        raise KeyError(name)

    def amr_travel(self, a: str, b: str) -> float:
        (ax, ay), (bx, by) = self.point(a), self.point(b)
        return (abs(ax - bx) + abs(ay - by)) / self.amr_speed

    def rail_distance(self, a: str, b: str) -> float:
        """일방통행 루프: a → b 방향으로만 이동."""
        if self.rail is not None:
            return self.rail.travel_time(a, b) * self.rail.speed
        if a == b:
            return 0.0
        pa, pb = self._rail_pos(a), self._rail_pos(b)
        return (pb - pa) % self.rail_length

    def oht_travel(self, a: str, b: str, multiplier: float = 1.0) -> float:
        if self.rail is not None:
            return self.rail.travel_time(a, b) * multiplier
        return self.rail_distance(a, b) / self.oht_speed * multiplier

    def _rail_pos(self, name: str) -> float:
        if name.startswith("rail:"):
            return float(name.split(":", 1)[1]) % self.rail_length
        idx = self.rail_order.index(name)
        return self.rail_length * idx / len(self.rail_order)

    def nearest_staging(self, bay: str) -> str:
        return f"staging:{bay}"


def default_layout() -> Layout:
    """저장소 라인(스토커 → Tool1 → Tool2 → Tool3 → 출하)을 베이 2개로 나눈 대표값.
    실제 USD 좌표를 받으면 이 값만 바꾸면 된다."""
    stations = {
        "stocker": (0.0, 0.0),
        "tool_1": (4.0, 0.0),
        "tool_2": (8.0, 0.0),
        "tool_3": (8.0, 6.0),
        "shipping": (0.0, 6.0),
    }
    bay_of = {"stocker": "bay_a", "tool_1": "bay_a", "tool_2": "bay_b",
              "tool_3": "bay_b", "shipping": "bay_a"}
    staging = {"staging:bay_a": (2.0, 3.0), "staging:bay_b": (7.0, 3.0)}
    return Layout(
        stations=stations, bay_of=bay_of, staging=staging,
        rail_order=["stocker", "tool_1", "tool_2", "tool_3", "shipping"],
        rail_length=60.0, bottleneck={"tool_2"},
    )


def fab_nnfc_layout() -> Layout:
    """isaacpjt/fab_scene/fab_nnfc.usd 기준 좌표 (fabflow_scene.py의 도킹점과 같은 규칙).
    도킹점 = 장비 중심 x, 주 통로(MAIN) 중심 y=-0.22. 출하는 창고 통로 경유 (-16.8, 21.46).
    OHT 루프 길이·순서는 대표값 (USD에 Rail 248구간·Merge 24개·차량 24대가 있어 후속으로 그래프화 가능)."""
    lane_y = -0.22
    stations = {
        "stocker": (-0.64, lane_y),
        "tool_1": (3.66, lane_y),
        "tool_2": (7.46, lane_y),
        "tool_3": (13.89, lane_y),
        "shipping": (-16.8, 21.46),
    }
    bay_of = {"stocker": "cmos", "tool_1": "cmos", "tool_2": "cmos", "tool_3": "cmos",
              "shipping": "logistics"}
    staging = {"staging:cmos": (5.5, lane_y), "staging:logistics": (-12.712, lane_y)}
    return Layout(
        stations=stations, bay_of=bay_of, staging=staging,
        rail_order=["stocker", "tool_1", "tool_2", "tool_3", "shipping"],
        rail_length=130.0, bottleneck={"tool_2"},
    )


def layout_from_fab(net, amr_bays: set[str] | None = None, amr: dict | None = None) -> Layout:
    """팹 JSON(fab_full.json / fab_nnfc.json)으로 Layout을 만든다. OHT는 레일 네트워크.
    AMR은 amr(통로 그래프)이 있으면 통로를 따라, 없으면 바닥 좌표 맨해튼 거리."""
    stations = {n: tuple(st["floor"]) for n, st in net.stations.items()}
    bay_of = {n: st["bay"] for n, st in net.stations.items()}
    staging = {}
    for bay in amr_bays or ():
        pts = [stations[n] for n in stations if bay_of[n] == bay]
        xs, ys = [p[0] for p in pts], [p[1] for p in pts]
        staging[f"staging:{bay}"] = (sum(xs) / len(xs), sum(ys) / len(ys))   # 베이 바닥 통로 가운데
    photo = {n for n, st in net.stations.items() if st["type"] == "photo"}
    if amr:
        from .amr_lanes import LaneGraph, LaneLayout
        lanes = LaneGraph(amr["nodes"], amr["edges"])
        staging = {k: lanes.access(p)[0] for k, p in staging.items()}       # 베이 통로 위 대기 지점
        staging.update({k: tuple(p) for k, p in amr.get("spots", {}).items()})
        return LaneLayout(stations=stations, bay_of=bay_of, staging=staging,
                          rail_order=list(stations), rail_length=1.0, amr_speed=1.0, amr_handling=25.0,
                          oht_speed=net.speed, oht_hoist=25.0, bottleneck=photo, rail=net, lanes=lanes)
    return Layout(stations=stations, bay_of=bay_of, staging=staging,
                  rail_order=list(stations), rail_length=1.0, amr_speed=1.0, amr_handling=25.0,
                  oht_speed=net.speed, oht_hoist=25.0, bottleneck=photo, rail=net)
