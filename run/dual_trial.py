"""Run the repository's s1 -> tool3 -> d1 wired-laptop trial."""

import argparse
import json
import math
import os
import pickle
from pathlib import Path
import tempfile

REPO = Path(__file__).resolve().parents[1]
PLANS = REPO / "src/manipulation/arm_planner/runs/stations"


def write_trial(directory):
    import yaml

    goals = yaml.safe_load(
        (REPO / "isaacpjt/fab_scene/maps/fabmover_map_dual_goals.yaml").read_text()
    )["goals"]
    legacy = json.loads((REPO / "app/backend/app/services/station_table.json").read_text())
    trial = json.loads(
        (REPO / "src/navigation/tests/config/dual_tool3_s1_one_foup.json").read_text()
    )
    stations = {station["station_id"]: station for station in trial["stations"]}
    source = stations["s1_N0_C1"]
    tool = stations["tool3_LST10"]
    source_port = source["arm"]["ports"][0]

    # d1 is the reflected E4 shelf. Match the same upper C1 slot.
    slot = next(
        point["team_port"]
        for stop in legacy["s1"]["stops"]
        if stop["arm_station"] == source["arm"]["station"]
        for point in stop["picks"]
        if point["pick"] == source_port
    )
    done_asset = goals["d1"]["prim"].rsplit("/", 1)[-1]
    done_arm = f"shelf_{done_asset}_C1"
    done_port = f"{done_asset}_L1_1"
    done_id = f"d1_{done_asset}_C1"
    done_plan = PLANS / f"{done_arm}_tb.pkl"
    # Read the dock pose from the trusted plan in this checkout.
    x, y, yaw = pickle.loads(done_plan.read_bytes())["robot_pose"]
    approach_distance = math.dist(source["approach"][:2], source["dock"][:2])
    done = dict(
        station_id=done_id, frame_id="map", dock_direction=source["dock_direction"],
        dock=[x, y, yaw],
        approach=[x + approach_distance * math.cos(yaw), y + approach_distance * math.sin(yaw), yaw],
        arm={"station": done_arm},
    )
    trial["work_references"][done_id] = dict(
        station_id=done_id, frame_id="world", body_frame="root_body",
        position_m=[x, y, trial["work_references"][source["station_id"]]["position_m"][2]],
        orientation_wxyz=[math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)],
        source=f"trial: {done_plan.name} robot_pose; approach distance and floor Z from s1 profile",
    )
    trial["stations"] = [source, tool, done]
    trial["reservation"]["center_bounds_m"][0] = -20.5  # Extend into the west sector for d1.
    ids = [station["station_id"] for station in trial["stations"]]
    trial["backend"] = dict(
        action_name="/fabflow/amr_1/run_job", empty_robot_trial=False,
        station_bindings={station_id: station_id for station_id in ids}, required_destinations=ids,
    )

    tool_roles = {"LP1": goals["tool3"]["place"], "LP0": goals["tool3"]["pick"]}
    stops = [
        ("s1", source, {slot: (source_port, True)}),
        ("tool3", tool, {port: (physical, port == "LP0") for port, physical in tool_roles.items()}),
        ("d1", done, {slot: (done_port, False)}),
    ]
    facilities = {}
    arms = {}
    for facility, station, ports in stops:
        arm_name = station["arm"]["station"]
        station["arm"] = {"station": arm_name}
        stop = {key: station[key] for key in ("station_id", "frame_id", "approach", "dock", "dock_direction")}
        stop["arm_station"] = arm_name
        stop["picks"] = [
            dict(
                team_port=port, pick=physical, can_pick=pickup, can_drop=not pickup,
                rack_slots=["S4"] if pickup else [], drop_rack_slots=[] if pickup else ["S4"],
            )
            for port, (physical, pickup) in ports.items()
        ]
        facilities[facility] = dict(prim=goals[facility]["prim"], stops=[stop])
        plan = (PLANS / f"{arm_name}_tb.pkl").resolve(strict=True)
        template = (PLANS / f"{arm_name}_tb_grid.pkl").resolve(strict=True)
        arm = dict(pkl=str(plan), templates={"RACK_S4": str(template)})
        if facility != "s1":
            arm["empty"] = [physical for physical, _ in ports.values()]
        arms[arm_name] = arm

    files = {
        "FAB_STATIONS": ("stations.json", dict(map_profile="dual", facilities=facilities)),
        "FAB_FLEET_TRIAL": ("trial.json", trial),
        "FAB_ARM_STATIONS": ("arms.json", arms),
        "FAB_TOOL_PORTS": (
            "tool_ports.json",
            dict(map_profile="dual", tools={"tool3": {
                port: dict(station=tool["arm"]["station"], arm_port=physical)
                for port, physical in tool_roles.items()
            }}),
        ),
    }
    paths = {}
    for variable, (name, config) in files.items():
        path = directory / name
        path.write_text(json.dumps(config, indent=2) + "\n")
        paths[variable] = str(path)
    return paths


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("api", "bridge", "isaac"))
    parser.add_argument("--output", type=Path, help="Isaac run output directory")
    parser.add_argument("--prepare-only", action="store_true", help="Validate Isaac inputs without starting it")
    options = parser.parse_args()
    if options.mode != "isaac" and (options.output or options.prepare_only):
        parser.error("--output and --prepare-only apply to isaac")

    env = os.environ.copy()
    env.setdefault("FAB_IFACE", str(REPO / "install-python"))
    env.setdefault("ROS_DOMAIN_ID", "150")
    env.setdefault("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    env.setdefault("RMW_IMPLEMENTATION", "rmw_fastrtps_cpp")
    env.setdefault("FASTDDS_BUILTIN_TRANSPORTS", "UDPv4")
    env["FAB_AMRS"] = "amr_1"
    scripts = REPO / "run"

    if options.mode == "bridge":
        env.update(FAB_FLEET="1", FAB_BRIDGE_AMRS="amr_1")
        command = ["bash", str(scripts / "bridge.sh")]
    else:
        directory = Path(tempfile.mkdtemp(prefix="fab-s1-tool3-d1-"))
        env.update(write_trial(directory))
        if options.mode == "api":
            env.setdefault("FAB_DB", str(directory / "trial.sqlite3"))
            command = ["bash", str(scripts / "auto_api.sh")]
        else:
            output = options.output or directory / "run"
            print(f"Isaac output: {output.resolve()}", flush=True)
            command = [
                "bash", str(scripts / "auto_fleet.sh"), "--output", str(output),
                "--weights", "runs/pod_color_v1",
                "--prepare-only" if options.prepare_only else "--gui",
            ]
    os.execvpe(command[0], command, env)


if __name__ == "__main__":
    main()
