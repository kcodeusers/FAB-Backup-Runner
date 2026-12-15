"""Prepare one environment/robot/map contract shared by Isaac, Nav2 and the fleet adapter."""
import copy
import json
import math
import pickle
from pathlib import Path


def configure_fleet(repo, cfg, args, fleet):
    cfg = copy.deepcopy(cfg)
    repo = Path(repo)
    scene = cfg.setdefault("scene", {})
    environment = args.environment or (repo / "isaacpjt/fab_scene/fab_practice_sector_dual.usd" if fleet and not args.scene else None)
    if environment:
        scene.update(composition="environment_robot", wrapper=None,
                     environment=str(environment.resolve(strict=True)),
                     robot_asset=str((repo / "isaacpjt/amr_arm/robot.usda").resolve(strict=True)),
                     robot_spawn=scene.get("robot_spawn", {
                         "position_m": [0., 0., .003],
                         "orientation_wxyz": [math.sqrt(.5), 0., 0., math.sqrt(.5)],
                     }))
    elif args.scene:
        scene.update(composition="wrapper", wrapper=str(args.scene.resolve(strict=True)))
    if args.map_yaml:
        scene["map_yaml"] = str(args.map_yaml.absolute())
    elif fleet:
        scene["map_yaml"] = str(repo / "isaacpjt/fab_scene/maps/fabmover_map_dual.yaml")
    if fleet:
        scene["goals_yaml"] = str(repo / "isaacpjt/fab_scene/maps/fabmover_map_dual_goals.yaml")
        backend = cfg.get("backend", {})
        if (backend.get("action_name") != "/fabflow/amr_1/run_job"
                or backend.get("empty_robot_trial") is not False
                or not backend.get("station_bindings") or not backend.get("required_destinations")):
            raise ValueError("Fleet profile requires amr_1 DeviceJob, confirmed station bindings and empty_robot_trial=false")
        backend["arm_stow_status_topic"] = "/fabflow/amr_1/arm/status"
        backend["payload_support_source"] = "integrated_rack_transform_readback_simulation"
        cfg["backend"] = backend
        cfg["map_profile"] = "dual"
    return cfg


def validate_fleet_inputs(repo, cfg, arm_file, tool_file, station_file=None):
    """No coordinates or physical port names are inferred from map marker goals."""
    if station_file is None:
        raise ValueError("Fleet operation needs --fleet-stations or FAB_STATIONS shared with the API")
    table = json.loads(Path(station_file).read_text())
    if table.get("map_profile") != cfg["map_profile"]:
        raise ValueError("Fleet API station table map_profile does not match")
    arms = json.loads(Path(arm_file).read_text())
    tools = json.loads(Path(tool_file).read_text())
    if tools.get("map_profile") != cfg["map_profile"] or not tools.get("tools"):
        raise ValueError("Tool port map_profile must match the dual fleet profile")
    stations = {s["station_id"]: s for s in cfg["stations"]}
    backend = cfg["backend"]
    for destination in backend["required_destinations"]:
        target = backend["station_bindings"].get(destination)
        if target not in stations:
            raise ValueError("Unconfirmed fleet destination: " + destination)
    for target in backend["station_bindings"].values():
        station = stations.get(target)
        if station is None or target not in cfg.get("work_references", {}):
            raise ValueError("Fleet station needs an explicit root-body work reference: " + str(target))
        arm = station.get("arm", {}).get("station")
        if arm not in arms:
            raise ValueError("Fleet station is missing an arm plan: " + str(arm))
    for name, arm in arms.items():
        for value in [arm["pkl"], *arm.get("templates", {}).values()]:
            path = Path(value)
            if not path.is_absolute() or not path.is_file():
                raise ValueError("External arm plans must be existing absolute paths: " + str(value))
    # Local arm plan pickles are repository/team inputs; never read them from HTTP requests.
    plans = {name: pickle.loads(Path(arm["pkl"]).read_bytes()) for name, arm in arms.items()}
    mapped_ports = {}
    for facility, entry in table.get("facilities", {}).items():
        for stop in entry["stops"]:
            sid = stop["station_id"]
            station = stations.get(sid)
            arm = stop["arm_station"]
            if (station is None or station["dock"] != stop["dock"]
                    or station["approach"] != stop["approach"]
                    or station.get("dock_direction", -1) != stop["dock_direction"]
                    or station.get("arm", {}).get("station") != arm):
                raise ValueError("API and navigation station definitions differ: " + sid)
            if backend["station_bindings"].get(sid) != sid:
                raise ValueError("API station keys must resolve to the same navigation station: " + sid)
            for point in stop["picks"]:
                plan = plans.get(arm, {})
                if point["pick"] not in plan.get("picks", []):
                    raise ValueError("API physical port is absent from arm plan: " + point["pick"])
                mapped_ports[facility, point["team_port"]] = dict(station=arm, arm_port=point["pick"])
    if not mapped_ports:
        raise ValueError("Fleet API station table has no confirmed ports")
    for tool, ports in tools["tools"].items():
        if len(ports) != 2:
            raise ValueError("Equipment needs distinct input and output ports: " + tool)
        for port, binding in ports.items():
            if mapped_ports.get((tool, port)) != binding:
                raise ValueError("Equipment and API port bindings differ: " + tool + "/" + port)
            if binding["station"] not in arms:
                raise ValueError("Equipment port has no arm plan: " + binding["station"])
    return dict(fleet=True, map_profile=cfg["map_profile"],
                payload_support_source=backend["payload_support_source"],
                station_table=str(Path(station_file).resolve()),
                action_name=backend["action_name"],
                station_bindings=backend["station_bindings"],
                equipment=list(tools["tools"]))
