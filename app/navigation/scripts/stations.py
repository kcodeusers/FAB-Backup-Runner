"""기물 이름을 map 좌표계의 접근 위치로 변환한다. ROS 없이 조회 가능."""
from dataclasses import dataclass
import json
import math
from pathlib import Path

DEFAULT_GOALS = Path(__file__).resolve().parents[1] / "maps/fabmover_map_named_goals.json"


@dataclass(frozen=True)
class Station:
    name: str
    x: float
    y: float
    yaw: float
    frame_id: str = "map"

    def as_dict(self):
        return {"name": self.name, "frame_id": self.frame_id,
                "position": {"x": self.x, "y": self.y, "z": 0.0},
                "orientation": {"x": 0.0, "y": 0.0,
                                "z": math.sin(self.yaw / 2), "w": math.cos(self.yaw / 2)}}


def load_stations(path=DEFAULT_GOALS):
    path = Path(path)
    if path.suffix in {".yaml", ".yml"}:
        import yaml
        data = yaml.safe_load(path.read_text(encoding="utf-8"))
        # 팀 목표 YAML은 map의 설비 앞 이동 목표만 담습니다. 팔 도킹 계약으로 사용하지 않습니다.
        data.setdefault("frame_id", "map")
    else:
        data = json.loads(path.read_text(encoding="utf-8"))
    if data.get("frame_id") != "map" or not data.get("goals"):
        raise ValueError("기물 좌표 파일에는 map 좌표계와 goals가 필요합니다.")
    stations = {}
    for name, pose in data["goals"].items():
        values = [float(pose["x"]), float(pose["y"]), float(pose["yaw_rad"] if "yaw_rad" in pose else pose["yaw"])]
        if not all(math.isfinite(value) for value in values):
            raise ValueError(f"유효하지 않은 좌표: {name}")
        stations[name] = Station(name, *values)
    return stations


def resolve_station(stations, name):
    normalized = name.strip().lower()
    if normalized not in stations:
        raise ValueError(f"알 수 없는 기물 '{name}'. 사용 가능: {', '.join(stations)}")
    return stations[normalized]
