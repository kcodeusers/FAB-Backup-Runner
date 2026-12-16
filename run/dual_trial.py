"""Run the dual mecanum scene with one or two AMRs."""

import argparse
import json
import math
import os
import pickle
from pathlib import Path
import tempfile

REPO = Path(__file__).resolve().parents[1]
PLANS = REPO / "src/manipulation/arm_planner/runs/stations"


def write_trial(directory, amrs=1, full_site=False):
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
    slot = next(
        point["team_port"]
        for stop in legacy["s1"]["stops"]
        if stop["arm_station"] == source["arm"]["station"]
        for point in stop["picks"]
        if point["pick"] == source_port
    )

    approach_distance = math.dist(source["approach"][:2], source["dock"][:2])
    floor_z = trial["work_references"][source["station_id"]]["position_m"][2]

    def plan_station(station_id, arm_name):
        # 도킹 XY·yaw는 지도 그림의 정지 마커 대신 저장소의 해당 팔 계획에서 읽습니다.
        plan = PLANS / f"{arm_name}_tb.pkl"
        x, y, yaw = pickle.loads(plan.read_bytes())["robot_pose"]
        trial["work_references"][station_id] = dict(
            station_id=station_id, frame_id="world", body_frame="root_body",
            position_m=[x, y, floor_z], orientation_wxyz=[math.cos(yaw / 2), 0., 0., math.sin(yaw / 2)],
            source=f"trial: {plan.name} robot_pose; floor Z from s1 profile",
        )
        return dict(station_id=station_id, frame_id="map", dock_direction=-1, dock=[x, y, yaw],
                    approach=[x + approach_distance * math.cos(yaw), y + approach_distance * math.sin(yaw), yaw],
                    arm={"station": arm_name})

    def shelf_stop(facility, pickup):
        asset = goals[facility]["prim"].rsplit("/", 1)[-1]
        station = plan_station(f"{facility}_{asset}_C1", f"shelf_{asset}_C1")
        return facility, station, {slot: (f"{asset}_L1_1", pickup)}

    def tool_stop(facility, station):
        return facility, station, {"LP1": (goals[facility]["place"], False),
                                   "LP0": (goals[facility]["pick"], True)}

    if full_site:
        stops = []
        storage_slots = {}
        for facility, goal in goals.items():
            kind = goal["kind"]
            if kind == "charger":
                continue
            asset = goal["prim"].rsplit("/", 1)[-1]
            if kind == "tool":
                arm_name = "stocker" if facility == "tool5" else f"tool_{asset}"
                station = plan_station(f"{facility}_{asset}", arm_name)
                port_family = "IO" if facility == "tool5" else "LP"
                ports = {f"{port_family}1": (goal["place"], False),
                         f"{port_family}0": (goal["pick"], True)}
                stops.append((facility, station, ports))
                continue
            remaining = {f"Slot_{index}": f"{goal['prim']}/Slot_{index}" for index in range(8)}
            for column in range(4):
                arm_name = f"shelf_{asset}_C{column}"
                plan_path = PLANS / f"{arm_name}_tb.pkl"
                if not plan_path.is_file():
                    continue
                plan = pickle.loads(plan_path.read_bytes())
                ports = {}
                for layer in range(2):
                    physical = f"{asset}_L{layer}_{column}"
                    if physical in plan["picks"]:
                        logical = f"Slot_{layer * 4 + column}"
                        ports[logical] = physical, kind == "todo"
                        del remaining[logical]
                if ports:
                    station = plan_station(f"{facility}_{asset}_C{column}", arm_name)
                    stops.append((facility, station, ports))
            if remaining:
                storage_slots[facility] = remaining
        # Use the bounds already defined for the full dual map, including the east shelves.
        dual_profile = json.loads(
            (REPO / "src/navigation/tests/config/mecanum_dual_startup.json").read_text()
        )
        trial["reservation"]["center_bounds_m"] = dual_profile["reservation"]["center_bounds_m"]
    else:
        storage_slots = {}
        stops = [
            ("s1", source, {slot: (source_port, True)}),
            tool_stop("tool3", tool),
            shelf_stop("d1", False),
        ]
        trial["reservation"]["center_bounds_m"][0] = -20.5
        if amrs == 2:
            stops += [
                shelf_stop("s3", True),
                tool_stop("tool8", plan_station("tool8_LST10_B", "tool_LST10_B")),
                shelf_stop("d3", False),
            ]
    if amrs == 2:
        # 남측 통로의 두 번째 시작점과 서쪽 장비를 같은 Nav2 지도와 예약 범위에 포함합니다.
        trial["test_robot_peers"] = [
            dict(robot_id="amr_02", robot_prim="/World/FABMOVER_02", initial_pose=[-6.0, 0.5, math.pi / 2]),
        ]
    trial["stations"] = [station for _, station, _ in stops]
    ids = [station["station_id"] for station in trial["stations"]]
    trial["backend"] = dict(
        action_name="/fabflow/amr_1/run_job", empty_robot_trial=False,
        station_bindings={station_id: station_id for station_id in ids}, required_destinations=ids,
    )

    facilities = {}
    arms = {}
    tool_ports = {}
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
        entry = facilities.setdefault(facility, dict(prim=goals[facility]["prim"], stops=[]))
        entry["stops"].append(stop)
        plan = (PLANS / f"{arm_name}_tb.pkl").resolve(strict=True)
        template = (PLANS / f"{arm_name}_tb_grid.pkl").resolve(strict=True)
        arm = dict(pkl=str(plan), templates={"RACK_S4": str(template)})
        if full_site:
            # A new full-site trial starts empty. Add stock using the acknowledged API/Isaac edit.
            plan_data = pickle.loads(plan.read_bytes())
            missing = {physical for physical, _ in ports.values()} - set(plan_data["picks"])
            if missing:
                raise ValueError(f"{facility}: 팔 계획에 없는 작업 포트 {sorted(missing)}")
            plan.with_name(f"{arm_name}_tb_unload.pkl").resolve(strict=True)
            arm["empty"] = sorted(plan_data["foups"])
        else:
            # Start every trial with empty work slots so retained DB inventory can be restored.
            arm["empty"] = [physical for physical, _ in ports.values()]
        arms[arm_name] = arm
        if facility.startswith("tool"):
            tool_ports[facility] = {port: dict(station=arm_name, arm_port=physical)
                                    for port, (physical, _) in ports.items()}

    for facility, slots in storage_slots.items():
        facilities.setdefault(facility, dict(prim=goals[facility]["prim"], stops=[]))["stock_slots"] = slots

    files = {
        "FAB_STATIONS": ("stations.json", dict(map_profile="dual", facilities=facilities)),
        "FAB_FLEET_TRIAL": ("trial.json", trial),
        "FAB_ARM_STATIONS": ("arms.json", arms),
        "FAB_TOOL_PORTS": ("tool_ports.json", dict(map_profile="dual", tools=tool_ports)),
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
    parser.add_argument("--full-site", action="store_true", help="Connect the 21 transport facilities in the dual map")
    parser.add_argument("--amrs", type=int, choices=(1, 2), default=1)
    parser.add_argument("--amr", choices=("amr_1", "amr_2"), help="AMR owned by this bridge process")
    options = parser.parse_args()
    fleet = tuple(f"amr_{index}" for index in range(1, options.amrs + 1))
    if options.amr and (options.mode != "bridge" or options.amr not in fleet):
        parser.error("--amr must identify one of the configured AMRs and applies to bridge")
    if options.mode != "isaac" and (options.output or options.prepare_only):
        parser.error("--output and --prepare-only apply to isaac")
    if options.mode == "bridge" and options.full_site:
        parser.error("--full-site applies to api and isaac")

    env = os.environ.copy()
    env.setdefault("ROS_DOMAIN_ID", "150")
    env.setdefault("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    env.setdefault("RMW_IMPLEMENTATION", "rmw_fastrtps_cpp")
    env.setdefault("FASTDDS_BUILTIN_TRANSPORTS", "UDPv4")
    env["FAB_AMRS"] = ",".join(fleet)
    scripts = REPO / "run"

    if options.mode == "bridge":
        amr = options.amr or "amr_1"
        env.update(FAB_FLEET="1", FAB_BRIDGE_AMRS=amr, FAB_PUBLISH_STATE="1" if amr == "amr_1" else "0")
        command = ["bash", str(scripts / "bridge.sh")]
    else:
        directory = Path(tempfile.mkdtemp(prefix="fab-dual-trial-"))
        env.update(write_trial(directory, options.amrs, options.full_site))
        if options.mode == "api":
            state_dir = Path(env.get("XDG_STATE_HOME") or (Path.home() / ".local/state")) / "fabflow"
            profile = "full" if options.full_site else "trial"
            env.setdefault("FAB_DB", str(state_dir / f"dual-{profile}-{options.amrs}amr.sqlite3"))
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
