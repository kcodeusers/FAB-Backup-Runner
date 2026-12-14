"""팀 지도 위에서 확인한 단일 운반 경로를 관제 설정으로 읽습니다."""
import json
import os
from pathlib import Path


FACILITIES = json.loads(Path(__file__).with_name("station_table.json").read_text(encoding="utf-8"))


REQUIRED = {
    "pod", "pickup_stop", "pickup_arm_station", "pickup_slot", "rack_slot",
    "delivery_stop", "delivery_arm_station", "delivery_port",
}


def load_team_route():
    filename = os.getenv("FAB_TEAM_ROUTE")
    if filename is None:
        return None
    route = json.loads(Path(filename).read_text(encoding="utf-8"))
    if (not isinstance(route, dict) or route.keys() != REQUIRED
            or any(not isinstance(value, str) or not value.strip() for value in route.values())
            or route["rack_slot"] not in {"S1", "S2", "S3", "S4"}
            or route["pickup_stop"] == route["delivery_stop"]):
        raise ValueError("FAB_TEAM_ROUTE의 Pod·정차점·물리 칸·포트 대응을 확인하세요.")
    return route
