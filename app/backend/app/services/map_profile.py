"""지도 이동 목표와 팔 작업이 승인된 정차점을 서로 분리합니다."""
from hashlib import sha256
import json
import math
import os
from pathlib import Path

import yaml

from .team_route import FACILITIES

MIRROR_GOALS = Path(__file__).resolve().parents[3] / "navigation/maps/fabmover_map_mirror_west_goals.yaml"
DUAL_GOALS = Path(__file__).resolve().parents[4] / "isaacpjt/fab_scene/maps/fabmover_map_dual_goals.yaml"
KINDS = {"todo": "stocker", "done": "done_stocker", "tool": "process_tool", "charger": "charger"}
RACKS = {"S1", "S2", "S3", "S4"}


def load_map_profile():
    profile, facilities, _ = load_map_profile_with_signature()
    return profile, facilities


def load_map_profile_with_signature():
    profile = os.getenv("FAB_MAP_PROFILE", "legacy")
    bindings = os.getenv("FAB_STATIONS") or os.getenv("FAB_MIRROR_STATIONS")
    if profile == "legacy":
        if bindings:
            raise ValueError("FAB_MIRROR_STATIONS는 mirror_west 지도에만 적용됩니다.")
        return profile, FACILITIES, None
    if profile not in {"dual", "mirror_west"}:
        raise ValueError("FAB_MAP_PROFILE은 dual, mirror_west 또는 legacy입니다.")

    goals = yaml.safe_load((DUAL_GOALS if profile == "dual" else MIRROR_GOALS).read_text(encoding="utf-8"))["goals"]
    facilities = {name: {"kind": KINDS[goal["kind"]], "prim": goal["prim"],
                         "navigation_goal": {key: goal[key] for key in ("x", "y", "yaw")},
                         "stops": []} for name, goal in goals.items()}
    for name, goal in goals.items():
        if "process_ports" in goal:
            facilities[name]["process_ports"] = goal["process_ports"]
        elif profile == "dual" and goal["kind"] == "tool":
            # Public port names remain distinct from physical arm port names in pick/place.
            facilities[name]["process_ports"] = {
                "input": "IO1" if name == "tool5" else "LP1",
                "output": "IO0" if name == "tool5" else "LP0",
            }
    signature = None
    if bindings:
        station_table = Path(bindings).read_bytes()
        apply_mirror_stops(facilities, json.loads(station_table.decode("utf-8")), profile)
        if profile == "dual":
            signature = sha256(station_table).hexdigest()
    return profile, facilities, signature


def apply_mirror_stops(facilities, contract, profile="mirror_west"):
    if not isinstance(contract, dict) or contract.get("map_profile") != profile:
        raise ValueError("팔 정차표의 map_profile은 선택한 지도와 일치해야 합니다.")
    bindings = contract.get("facilities")
    if not isinstance(bindings, dict) or not bindings:
        raise ValueError("팔 작업이 확인된 facilities를 입력하세요.")
    stop_ids = set()
    physical_ports = set()
    arm_ports = set()
    for name, binding in bindings.items():
        if name not in facilities or facilities[name]["kind"] == "charger":
            raise ValueError(f"물류 설비가 아닙니다: {name}")
        facility = facilities[name]
        if not isinstance(binding, dict) or binding.get("prim") != facility["prim"]:
            raise ValueError(f"미러 장면의 prim을 확인하세요: {name}")
        stops = binding.get("stops")
        stock_slots = binding.get("stock_slots", {})
        if not isinstance(stops, list) or not (stops or stock_slots):
            raise ValueError(f"검증한 도킹 지점이 없습니다: {name}")
        ports = set()
        for stop in stops:
            validate_stop(name, stop)
            if stop["station_id"] in stop_ids:
                raise ValueError(f"중복 Nav2 정차 키: {stop['station_id']}")
            stop_ids.add(stop["station_id"])
            for point in stop["picks"]:
                validate_port(name, point)
                if point["team_port"] in ports:
                    raise ValueError(f"중복 작업 칸: {name}/{point['team_port']}")
                physical = (stop["arm_station"], point["pick"])
                if physical in physical_ports:
                    raise ValueError("서로 다른 논리 칸이 같은 물리 칸을 가리킵니다: " + str(physical))
                if profile == "dual" and point["pick"] in arm_ports:
                    raise ValueError(f"dual 정차표의 팔 작업 칸 이름은 고유해야 합니다: {point['pick']}")
                physical_ports.add(physical)
                arm_ports.add(point["pick"])
                ports.add(point["team_port"])
        facility["stops"] = stops
        if stock_slots or "stock_slots" in binding:
            if (profile != "dual" or facility["kind"] not in {"stocker", "done_stocker"}
                    or not isinstance(stock_slots, dict)):
                raise ValueError(f"보관 칸은 dual 스토커에만 지정할 수 있습니다: {name}")
            allowed_slots = {f"Slot_{index}" for index in range(8)}
            for port, path in stock_slots.items():
                if port in ports or port not in allowed_slots or path != f"{facility['prim']}/{port}":
                    raise ValueError(f"보관 칸의 USD 경로 또는 작업 칸 중복을 확인하세요: {name}/{port}")
            facility["stock_slots"] = stock_slots


def validate_stop(name, stop):
    if (not isinstance(stop, dict) or stop.get("frame_id") != "map"
            or type(stop.get("dock_direction")) is not int or stop["dock_direction"] != -1
            or not all(isinstance(stop.get(key), str) and stop[key].strip()
                       for key in ("station_id", "arm_station"))):
        raise ValueError(f"Nav2 정차 키, 팔 정차명, map 후진 도킹 설정을 확인하세요: {name}")
    for key in ("approach", "dock"):
        pose = stop.get(key)
        if (not isinstance(pose, list) or len(pose) != 3
                or not all(type(v) in (int, float) and math.isfinite(v) for v in pose)):
            raise ValueError(f"접근·도킹 좌표를 확인하세요: {name}/{key}")
    if stop["approach"][:2] == stop["dock"][:2] or not isinstance(stop.get("picks"), list) or not stop["picks"]:
        raise ValueError(f"도킹 이동 경로 또는 작업 칸이 없습니다: {name}")


def validate_port(name, port):
    if (not isinstance(port, dict)
            or not all(isinstance(port.get(key), str) and port[key].strip() for key in ("team_port", "pick"))
            or type(port.get("can_pick")) is not bool or type(port.get("can_drop")) is not bool
            or not (port["can_pick"] or port["can_drop"])):
        raise ValueError(f"물리 칸과 허용 작업을 확인하세요: {name}")
    for allowed, key in (("can_pick", "rack_slots"), ("can_drop", "drop_rack_slots")):
        slots = port.get(key, [])
        if (not isinstance(slots, list) or any(not isinstance(slot, str) or slot not in RACKS for slot in slots)
                or len(slots) != len(set(slots)) or (port[allowed] and not slots)):
            raise ValueError(f"허용 랙 칸을 확인하세요: {name}/{port['team_port']}")
