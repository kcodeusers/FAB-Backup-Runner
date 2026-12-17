"""Run the dual mecanum scene with a configurable fleet."""

import argparse
import json
import math
import os
import pickle
from pathlib import Path
import tempfile

REPO = Path(__file__).resolve().parents[1]
PLANS = REPO / "src/manipulation/arm_planner/runs/stations"
# 랙 칸: 위 칸부터 싣는 순서 (팔 계획 …_S3s4 · _S2s43 · _S1s432). FAB_AMR_CAPACITY 만큼만 엽니다 (기본 1 = S4 만)
RACKS = ["S4", "S3", "S2", "S1"][:max(1, min(4, int(os.environ.get("FAB_AMR_CAPACITY", "1"))))]


def spawn_poses(map_path, count, bounds):
    import yaml

    grid = yaml.safe_load(map_path.read_text())
    magic, dimensions, maximum, pixels = (map_path.parent / grid["image"]).read_bytes().split(b"\n", 3)
    width, height = map(int, dimensions.split())
    if magic != b"P5" or maximum != b"255" or len(pixels) != width * height:
        raise ValueError("dual 시작점 검사에 8비트 PGM 지도가 필요합니다.")
    resolution = grid["resolution"]
    ox, oy, _ = grid["origin"]
    clearance = 1.3  # 로봇 중심부터 가장 먼 차체 모서리보다 큰 거리
    span = math.ceil(clearance / resolution)
    free = 255 * (1 - grid["free_thresh"])
    poses = [(0.0, 0.0), (-6.0, 0.5)][:count]
    if len(poses) == count:
        return poses
    for row in range(span, height - span, 2):
        y = oy + (row + .5) * resolution
        if not bounds[2] <= y <= bounds[3]:
            continue
        for col in range(span, width - span, 2):
            x = ox + (col + .5) * resolution
            if not bounds[0] <= x <= bounds[1] or any(
                math.hypot(x - px, y - py) < 2 * clearance for px, py in poses
            ):
                continue
            starts = ((height - 1 - r) * width + col - span for r in range(row - span, row + span + 1))
            if all(min(pixels[start:start + 2 * span + 1]) > free for start in starts):
                poses.append((x, y))
                if len(poses) == count:
                    return poses
    raise ValueError(f"dual 지도에서 시작점 {count}개를 확보할 수 없습니다. 현재 배치 가능한 수는 {len(poses)}대입니다.")


def write_trial(directory, amrs=1, full_site=False, *, configure_peers=True):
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
            for column in range(4):
                arm_name = f"shelf_{asset}_C{column}"
                station = plan_station(f"{facility}_{asset}_C{column}", arm_name)
                ports = {
                    f"Slot_{layer * 4 + column}": (f"{asset}_L{layer}_{column}", kind == "todo")
                    for layer in range(2)
                }
                stops.append((facility, station, ports))
        # Use the bounds already defined for the full dual map, including the east shelves.
        dual_profile = json.loads(
            (REPO / "src/navigation/tests/config/mecanum_dual_startup.json").read_text()
        )
        trial["reservation"]["center_bounds_m"] = dual_profile["reservation"]["center_bounds_m"]
    else:
        stops = [
            ("s1", source, {slot: (source_port, True)}),
            tool_stop("tool3", tool),
            shelf_stop("d1", False),
        ]
        trial["reservation"]["center_bounds_m"][0] = -20.5
        if amrs > 1:
            stops += [
                shelf_stop("s3", True),
                tool_stop("tool8", plan_station("tool8_LST10_B", "tool_LST10_B")),
                shelf_stop("d3", False),
            ]
    if amrs > 1 and configure_peers:
        poses = spawn_poses(REPO / "isaacpjt/fab_scene/maps/fabmover_map_dual.yaml", amrs,
                            trial["reservation"]["center_bounds_m"])
        trial["test_robot_peers"] = [
            dict(robot_id=f"amr_{index:02d}", robot_prim=f"/World/FABMOVER_{index:02d}",
                 initial_pose=[x, y, math.pi / 2])
            for index, (x, y) in enumerate(poses[1:], start=2)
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
                rack_slots=RACKS if pickup else [], drop_rack_slots=[] if pickup else RACKS,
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
    parser.add_argument("--low-resource", action="store_true", help="Run headless with one vision worker and on-demand wrist cameras")
    parser.add_argument("--gui", action="store_true", help="Show Isaac even in low-resource mode")
    parser.add_argument("--method", help="Isaac vision method, for example H2C:yolo11s_pose")
    parser.add_argument("--with-bridges", action="store_true", help="Start one control bridge for each AMR")
    parser.add_argument("--full-site", action="store_true", help="Connect the 21 transport facilities in the dual map")
    parser.add_argument("--amrs", type=int, default=1)
    parser.add_argument("--amr", help="AMR owned by this bridge process")
    options = parser.parse_args()
    if options.amrs < 1:
        parser.error("--amrs는 1 이상의 정수여야 합니다.")
    fleet = tuple(f"amr_{index}" for index in range(1, options.amrs + 1))
    if options.amr and (options.mode != "bridge" or options.amr not in fleet):
        parser.error("--amr must identify one of the configured AMRs and applies to bridge")
    if options.mode != "isaac" and (options.output or options.prepare_only or options.low_resource
                                    or options.gui or options.method is not None or options.with_bridges):
        parser.error("Isaac launch options apply only to isaac")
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
        try:
            env.update(write_trial(directory, options.amrs, options.full_site,
                                   configure_peers=options.mode == "isaac"))
        except ValueError as error:
            parser.error(str(error))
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
                "--weights", os.environ.get("FAB_POD_WEIGHTS", "runs/pod_color_v1"),   # 새 Pod 모양 가중치로 바꿀 때 (12-17)
            ]
            if options.prepare_only:
                command.append("--prepare-only")
            if options.gui or (not options.prepare_only and not options.low_resource):
                command.append("--gui")
            if options.low_resource:
                command.extend(("--shared-vision", "--wrist-on-demand"))
            if options.method is not None:
                command.extend(("--method", options.method))
            if options.with_bridges:
                command.append("--with-bridges")
    os.execvpe(command[0], command, env)


if __name__ == "__main__":
    main()
