"""Dual environment composition, shared fleet bindings and physics-phase handoff."""
import ast
import copy
import importlib.util
import json
import io
from http.client import IncompleteRead
import subprocess
import os
import math
from pathlib import Path
import pickle
from queue import Queue
import sys
import tempfile
import time
from types import SimpleNamespace as N
import unittest
from unittest.mock import patch

import numpy as np

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "src/navigation/scripts"))
from fleet_integration import configure_fleet, validate_fleet_inputs
from scene_contract import compose_scene, resolve_scene


def load_module(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


class DualFleetConfiguration(unittest.TestCase):
    def args(self, **values):
        return N(environment=None, scene=None, map_yaml=None, **values)

    def test_fleet_adds_selected_robot_to_environment_and_resolves_paths(self):
        cfg = {"backend": {"action_name": "/fabflow/amr_1/run_job", "empty_robot_trial": False,
                           "station_bindings": {"s1_dock": "s1_dock"}, "required_destinations": ["s1_dock"]}}
        selected = configure_fleet(REPO, cfg, self.args(), True)
        scene = resolve_scene(REPO, selected)
        self.assertEqual(scene["composition"], "environment_robot")
        self.assertIsNone(scene["wrapper"])
        self.assertEqual(Path(scene["environment"]), REPO / "isaacpjt/fab_scene/fab_practice_sector_dual.usd")
        self.assertEqual(Path(scene["robot_asset"]), REPO / "isaacpjt/amr_arm/robot.usda")
        self.assertTrue(scene["map_yaml"].endswith("fabmover_map_dual.yaml"))
        self.assertNotIn("scene", cfg)  # caller's historical profile is not modified

    def test_environment_composition_writes_only_new_layer_and_rejects_existing_robot(self):
        scene = dict(composition="environment_robot", environment="dual.usd", robot_asset="robot.usda",
                     robot_prim="/World/FABMOVER_01", robot_spawn={"position_m": [0., 0., .003],
                     "orientation_wxyz": [math.sqrt(.5), 0., 0., math.sqrt(.5)]})
        writes = []
        layer = N(subLayerPaths=[])
        refs = N(AddReference=lambda *args: writes.append(("reference", args)))
        prim = N(GetReferences=lambda: refs)
        robot = N(GetPrim=lambda: prim,
                  AddTranslateOp=lambda: N(Set=lambda value: writes.append(("translate", value))),
                  AddOrientOp=lambda: N(Set=lambda value: writes.append(("orient", value))))
        stage = N(GetRootLayer=lambda: layer, SetEditTarget=lambda target: self.assertIs(target, layer),
                  GetPrimAtPath=lambda path: N(IsValid=lambda: False))
        pxr = N(UsdGeom=N(Xform=N(Define=lambda *args: robot)),
                Gf=N(Vec3d=lambda *x: x, Vec3f=lambda *x: x, Quatf=lambda *x: x))
        with patch.dict(sys.modules, {"pxr": pxr}):
            compose_scene(stage, scene)
            self.assertEqual(layer.subLayerPaths, ["dual.usd"])
            self.assertIn(("reference", ("robot.usda", "/FABMOVER")), writes)
            stage.GetPrimAtPath = lambda path: N(IsValid=lambda: True)
            with self.assertRaisesRegex(ValueError, "already contains"):
                compose_scene(stage, scene)

    def fixture(self, work):
        plans = work / "plan.pkl"
        plans.write_bytes(pickle.dumps({"picks": ["physical_in", "physical_out"]}))
        arms = work / "arms.json"
        arms.write_text(json.dumps({"tool_arm": {"pkl": str(plans), "templates": {}}}))
        tools = work / "tools.json"
        tools.write_text(json.dumps({"map_profile": "dual", "tools": {"tool3": {
            "LP1": {"station": "tool_arm", "arm_port": "physical_in"},
            "LP0": {"station": "tool_arm", "arm_port": "physical_out"}}}}))
        station = dict(station_id="tool3_dock", approach=[0., 0., 0.], dock=[1., 0., 0.],
                       dock_direction=-1, arm={"station": "tool_arm"})
        cfg = {"map_profile": "dual", "stations": [station],
               "work_references": {"tool3_dock": {"source": "explicit fixture"}},
               "backend": {"action_name": "/fabflow/amr_1/run_job", "station_bindings": {"tool3_dock": "tool3_dock"},
                           "required_destinations": ["tool3_dock"], "payload_support_source": "simulation"}}
        table = work / "stations.json"
        table.write_text(json.dumps({"map_profile": "dual", "facilities": {"tool3": {"stops": [{
            **{k: v for k, v in station.items() if k != "arm"}, "arm_station": "tool_arm", "picks": [
                {"team_port": "LP1", "pick": "physical_in"}, {"team_port": "LP0", "pick": "physical_out"}]}]}}}))
        return cfg, arms, tools, table

    def test_api_and_navigation_and_arm_bindings_must_agree(self):
        with tempfile.TemporaryDirectory() as tmp:
            cfg, arms, tools, table = self.fixture(Path(tmp))
            report = validate_fleet_inputs(REPO, cfg, arms, tools, table)
            self.assertEqual(report["equipment"], ["tool3"])
            wrong = copy.deepcopy(cfg)
            wrong["stations"][0]["dock"][0] += 1.
            with self.assertRaisesRegex(ValueError, "definitions differ"):
                validate_fleet_inputs(REPO, wrong, arms, tools, table)
            bad = json.loads(tools.read_text())
            bad["tools"]["tool3"]["LP0"]["arm_port"] = "wrong"
            tools.write_text(json.dumps(bad))
            with self.assertRaisesRegex(ValueError, "bindings differ"):
                validate_fleet_inputs(REPO, cfg, arms, tools, table)
            with self.assertRaisesRegex(ValueError, "FAB_STATIONS"):
                validate_fleet_inputs(REPO, cfg, arms, tools)

    def test_prepare_only_composes_dual_and_validates_without_starting_children(self):
        launcher = load_module("dual_fleet_launcher", REPO / "isaacpjt/scenarios/integration_1st/tools/run_integrated_trial.py")
        with tempfile.TemporaryDirectory() as tmp:
            tmp = Path(tmp)
            cfg, arms, tools, table = self.fixture(tmp)
            original = json.loads((REPO / "src/navigation/tests/config/dual_tool3_s1_one_foup.json").read_text())
            ref = copy.deepcopy(original["work_references"]["tool3_LST10"])
            ref["station_id"] = "tool3_dock"
            original.update(stations=cfg["stations"], backend=cfg["backend"], work_references={"tool3_dock": ref})
            original["backend"]["empty_robot_trial"] = False
            trial = tmp / "trial.json"
            trial.write_text(json.dumps(original))
            out = tmp / "prepared"
            args = ["launcher", "--output", str(out), "--trial", str(trial), "--arm-stations", str(arms),
                    "--fab-tool-ports", str(tools), "--fleet-stations", str(table), "--prepare-only"]
            with patch.object(sys, "argv", args), patch.object(launcher.subprocess, "Popen", side_effect=AssertionError("Child started")):
                self.assertEqual(launcher.main(), 0)
            prepared = json.loads((out / "profile/config/smoke.json").read_text())
            self.assertEqual(prepared["scene"]["composition"], "environment_robot")
            self.assertEqual(prepared["map_profile"], "dual")
            self.assertTrue(prepared["asset_runtime"]["source_snapshot"])

    def test_single_robot_trial_starts_with_empty_source_for_stock_restore(self):
        launcher = load_module("test_dual_trial", REPO / "run/dual_trial.py")
        with tempfile.TemporaryDirectory() as tmp:
            paths = launcher.write_trial(Path(tmp))
            table = json.loads(Path(paths["FAB_STATIONS"]).read_text())
            arms = json.loads(Path(paths["FAB_ARM_STATIONS"]).read_text())
        source = table["facilities"]["s1"]["stops"][0]
        self.assertIn(source["picks"][0]["pick"], arms[source["arm_station"]]["empty"])

    def test_prepared_two_robot_profiles_share_docks_but_not_motion_or_stow_topics(self):
        with tempfile.TemporaryDirectory() as tmp:
            output = Path(tmp) / "robot_run"
            subprocess.run([sys.executable, str(REPO / "run/dual_trial.py"), "isaac", "--amrs", "2",
                            "--output", str(output), "--prepare-only"], check=True, capture_output=True)
            primary = json.loads((output / "profile/config/smoke.json").read_text())
            peer_run = output / "peers/amr_02"
            peer = json.loads((peer_run / "profile/config/smoke.json").read_text())
            self.assertEqual(peer["robot_id"], "amr_02")
            self.assertEqual(peer["stations"], primary["stations"])
            self.assertEqual(peer["work_references"], primary["work_references"])
            self.assertEqual(peer["agreed_travel_posture"], primary["agreed_travel_posture"])
            self.assertEqual(peer["backend"]["action_name"], "/fabflow/amr_2/run_job")
            self.assertEqual(peer["backend"]["arm_stow_status_topic"], "/fabflow/amr_2/arm/status")
            self.assertEqual(primary["backend"]["arm_stow_status_topic"], "/fabflow/amr_1/arm/status")
            self.assertTrue(primary["publish_clock"])
            self.assertFalse(peer["publish_clock"])
            self.assertEqual((peer_run / "run/map.yaml").read_bytes(), (output / "run/map.yaml").read_bytes())

    def test_auto_fleet_direct_entry_prepares_lightweight_control_connection(self):
        with tempfile.TemporaryDirectory() as tmp:
            output = Path(tmp) / "managed"
            env = {key: value for key, value in os.environ.items()
                   if key not in {"FAB_FLEET_TRIAL", "FAB_ARM_STATIONS", "FAB_TOOL_PORTS", "FAB_STATIONS"}}
            # 예전 run/auto_fleet.sh = run/dual_trial.py isaac --low-resource --with-bridges (ros2 launch launch/fab.launch.py role:=isaac)
            subprocess.run(
                [sys.executable, str(REPO / "run/dual_trial.py"), "isaac", "--low-resource", "--with-bridges",
                 "--amrs", "4", "--full-site", "--output", str(output), "--prepare-only"],
                check=True, capture_output=True, text=True, env=env,
            )
            readiness = json.loads((output / "integration_readiness.json").read_text())
            self.assertEqual(readiness["integration"], "integration_2nd")
            self.assertEqual(readiness["navigation"], "fbr_nav")
            self.assertEqual(Path(readiness["isaac_entrypoint"]),
                             REPO / "isaacpjt/scenarios/integration_2nd/isaac/integrated_main.py")
            self.assertEqual(readiness["control_bridges"], [f"amr_{i}" for i in range(1, 5)])
            self.assertEqual(readiness["vision_workers"], 1)
            self.assertTrue(readiness["wrist_on_demand"])
            self.assertFalse(readiness["gui"])
            self.assertEqual(len(readiness["equipment"]), 8)

    def test_full_run_control_prepares_live_dispatch_with_the_requested_method(self):
        with tempfile.TemporaryDirectory() as tmp:
            output = Path(tmp) / "control"
            result = subprocess.run(
                ["bash", str(REPO / "isaacpjt/scenarios/integration_2nd/tools/full_run.sh"),
                 "--control", "test", "--gui", "--prepare-only", "--output", str(output)],
                check=True, capture_output=True, text=True,
                env=dict(os.environ, FAB_URL="http://10.10.0.3:8000", METHOD="H2C:yolo11s_pose", WALL="60"),
            )
            self.assertIn(str(output), result.stdout)
            readiness = json.loads((output / "integration_readiness.json").read_text())
            self.assertEqual(readiness["integration"], "integration_2nd")
            self.assertEqual(readiness["control_bridges"], [f"amr_{i}" for i in range(1, 5)])
            self.assertEqual(readiness["vision_method"], "H2C:yolo11s_pose")
            self.assertEqual(len(readiness["equipment"]), 8)
            self.assertTrue(readiness["gui"])
            # 관제 정차표와 Isaac 팔 계획이 같은 폴더(stations_dual_home)라 옛 도킹을 남겨 둔 계획이 없음
            self.assertEqual(readiness.get("arm_plans_retained_for_dock_geometry", []), [])
            for config in [output / "profile/config/smoke.json", *output.glob("peers/*/profile/config/smoke.json")]:
                profile = json.loads(config.read_text())
                angles = profile["agreed_travel_posture"]["positions_rad"]
                self.assertEqual([round(math.degrees(angle), 5) for angle in angles], [-180, -90, -90, 90, -90, 0])
                self.assertEqual(profile["dock_control"]["fine_position_m"], .05)
                self.assertTrue(profile["dock_obstacle_guard"]["enabled"])
                self.assertEqual(profile["dock_obstacle_guard"]["limiter_period_s"], 1 / 120)
                self.assertEqual(profile["navigation_speed_control"]["resume_source"], "fbr")
                self.assertFalse(profile["right_hand_preference"])
                self.assertEqual(profile["navigation_backend"], "fbr")
            arms = json.loads((output / "profile/arm_stations.json").read_text())
            for name, arm in arms.items():
                expected = "stations_dual_home"
                self.assertEqual(Path(arm["pkl"]).parent.name, expected)
                self.assertTrue(all(Path(plan).parent.name == expected for plan in arm["templates"].values()))

    def test_full_site_prepares_all_shared_facilities_with_physical_ports(self):
        with tempfile.TemporaryDirectory() as tmp:
            output = Path(tmp) / "full_site"
            result = subprocess.run(
                [sys.executable, str(REPO / "run/dual_trial.py"), "isaac", "--amrs", "2",
                 "--full-site", "--output", str(output), "--prepare-only"],
                check=True, capture_output=True, text=True,
            )
            readiness = json.loads((output / "integration_readiness.json").read_text())
            profile = json.loads((output / "profile/config/smoke.json").read_text())
            table = json.loads(Path(readiness["station_table"]).read_text())["facilities"]
            expected = {f"{name}{index}" for name, count in (("s", 8), ("tool", 8), ("d", 5))
                        for index in range(1, count + 1)}
            self.assertEqual(set(table), expected)
            self.assertEqual(set(readiness["equipment"]), {f"tool{i}" for i in range(1, 9)})
            self.assertEqual(readiness["robots"], ["amr_1", "amr_2"])
            peer = json.loads((output / "peers/amr_02/profile/config/smoke.json").read_text())
            self.assertEqual(peer["stations"], profile["stations"])
            self.assertEqual(peer["backend"]["required_destinations"], profile["backend"]["required_destinations"])
            self.assertFalse(readiness["missing_work_references"])
            stations = {station["station_id"]: station for station in profile["stations"]}
            self.assertEqual(set(stations), set(profile["work_references"]))
            bounds = profile["reservation"]["center_bounds_m"]
            for entry in table.values():
                for stop in entry["stops"]:
                    station = stations[stop["station_id"]]
                    self.assertEqual(station["dock"], stop["dock"])
                    self.assertEqual(station["approach"], stop["approach"])
                    for x, y, _ in (station["dock"], station["approach"]):
                        self.assertTrue(bounds[0] <= x <= bounds[1] and bounds[2] <= y <= bounds[3])
            for name, entry in table.items():
                if name.startswith("tool"):
                    continue
                with self.subTest(stocker=name):
                    asset = entry["prim"].rsplit("/", 1)[-1]
                    self.assertFalse(entry.get("stock_slots"))
                    self.assertEqual(len(entry["stops"]), 4)
                    for column, stop in enumerate(entry["stops"]):
                        self.assertEqual(stop["arm_station"], f"shelf_{asset}_C{column}")
                        work = {point["team_port"]: point for point in stop["picks"]}
                        self.assertEqual(set(work), {f"Slot_{column}", f"Slot_{column + 4}"})
                        for layer in range(2):
                            port = work[f"Slot_{layer * 4 + column}"]
                            self.assertEqual(port["pick"], f"{asset}_L{layer}_{column}")
                            self.assertEqual(port["can_pick"], name.startswith("s"))
                            self.assertEqual(port["can_drop"], name.startswith("d"))
            self.assertEqual(
                {point["team_port"]: point["pick"] for point in table["tool5"]["stops"][0]["picks"]},
                {"IO1": "STK_IO1", "IO0": "STK_IO0"},
            )


class DualArmFrames(unittest.TestCase):
    def test_second_integration_wrist_camera_updates_only_for_capture(self):
        path = REPO / "isaacpjt/scenarios/integration_1st/isaac/integrated_main.py"
        tree = ast.parse(path.read_text())
        hook = next(node for node in tree.body if isinstance(node, ast.ClassDef) and node.name == "ArmHook")
        stages = next(node for node in tree.body if isinstance(node, ast.Assign)
                      and any(isinstance(target, ast.Name) and target.id == "WRIST_CAPTURE_STAGES"
                              for target in node.targets))
        namespace = {}
        exec(compile(ast.Module(body=[stages, hook], type_ignores=[]), str(path), "exec"), namespace)
        arm = object.__new__(namespace["ArmHook"])
        updates = []
        arm.wrist_render = N(hydra_texture=N(set_updates_enabled=updates.append))
        arm.wrist_on_demand = arm.wrist_rendering = True
        arm.dt = 1 / 120
        arm.job = None
        arm.update_wrist_camera()
        arm.job = {"stage": "shoot"}
        arm.update_wrist_camera()
        arm.update_wrist_camera()
        self.assertEqual(arm.capture_wait(8), 20)
        arm.job = {"stage": "wait_vision"}
        arm.update_wrist_camera()
        self.assertEqual(updates, [False, True, False])

    def test_both_robots_use_agreed_startup_angles_and_drive_targets(self):
        path = REPO / "isaacpjt/scenarios/integration_1st/isaac/integrated_main.py"
        code = ast.parse(path.read_text())
        function = next(node for node in code.body if isinstance(node, ast.FunctionDef)
                        and node.name == "author_travel_posture")
        scope = {"np": np}
        exec(compile(ast.Module(body=[function], type_ignores=[]), str(path), "exec"), scope)
        authored = {}
        def get_prim(path):
            def attribute(key):
                def set_value(value):
                    authored[path, key] = value
                    return True
                return N(IsValid=lambda: True, Set=set_value)
            return N(IsValid=lambda: True, GetAttribute=attribute)
        roots = ["/World/FABMOVER_01", "/World/FABMOVER_02"]
        scope["author_travel_posture"](N(GetPrimAtPath=get_prim), roots,
                                       {"joint_names": ["arm_shoulder_pan_joint"],
                                        "positions_rad": [math.radians(125)]})
        for root in roots:
            path = f"{root}/Manipulator/joints/arm_shoulder_pan_joint"
            self.assertAlmostEqual(authored[path, "state:angular:physics:position"], 125.0)
            self.assertAlmostEqual(authored[path, "drive:angular:physics:targetPosition"], 125.0)

    def test_only_permitted_robot_runs_and_replies_after_its_own_stow_readback(self):
        path = REPO / "isaacpjt/scenarios/integration_1st/isaac/integrated_main.py"
        code = ast.parse(path.read_text())
        classes = [node for node in code.body if isinstance(node, ast.ClassDef)
                   and node.name in {"ArmHook", "FleetArmHook"}]
        scope = {}
        exec(compile(ast.Module(body=classes, type_ignores=[]), str(path), "exec"), scope)
        coordinator = object.__new__(scope["FleetArmHook"])
        arm1, arm2 = (object.__new__(scope["ArmHook"]) for _ in range(2))
        coordinator.primary, coordinator.arms = arm1, [arm1, arm2]
        arm1.robot_id, arm2.robot_id = "amr_01", "amr_02"
        replies, arm_steps = [], []

        def wire(arm, permitted):
            status = N(arm_stowed=False, arm_active=False)
            bridge = N(arm_work_permitted=lambda now: permitted, current_payload_feedback=lambda: True)
            runtime = N(work_cycle_active=True, read_observation=lambda: status)
            arm.runtime = runtime
            arm.adapter = N(
                execute_arm_step=lambda phase, work, now, owner: (
                    self.assertIs(owner, bridge), arm_steps.append(arm.robot_id), work()),
                complete_work_cycle=lambda now, owner: self.assertIs(owner, bridge))
            arm.ready = arm.travel_pose_confirmed = True
            arm.attached, arm.queue = {}, []
            arm.tool_controller = object()
            arm.job = {"op": "stow", "stage": "after_move"}
            arm.pending_cycle_completion = None
            def stow():
                arm.job = None
                arm.pending_cycle_completion = {"cid": f"{arm.robot_id}:loading:stow", "result": {"ok": True}}
            arm.step = stow
            arm.reply = lambda cid, **result: replies.append((cid, result))
            return bridge, status

        primary_bridge, _ = wire(arm1, False)
        peer_bridge, peer_status = wire(arm2, True)
        task = N(peer_io={"amr_02": N(controller=object(), bridge=peer_bridge)})
        coordinator.step_frame(None, task, object(), primary_bridge, 1.0)
        self.assertEqual(arm_steps, ["amr_02"])
        self.assertEqual(replies, [])
        peer_status.arm_stowed = True
        coordinator.step_frame(None, task, object(), primary_bridge, 1.1)
        self.assertEqual(replies, [("amr_02:loading:stow", {"ok": True, "travel_posture": True})])
        self.assertIsNotNone(arm1.job)


class ProcessPhysicsHandoff(unittest.TestCase):
    def test_control_rack_tracks_base_between_render_frames(self):
        path = REPO / "isaacpjt/scenarios/integration_2nd/isaac/integrated_main.py"
        code = ast.parse(path.read_text())
        arm = next(node for node in code.body if isinstance(node, ast.ClassDef) and node.name == "ArmHook")
        method = next(node for node in arm.body if isinstance(node, ast.FunctionDef) and node.name == "carry_rack")
        scope = dict(np=np, CARRY_LAZY=True, RENDER_STEP=[False], T_pose=lambda offset: offset,
                     G=N(rotz=lambda yaw: np.eye(3), R_to_quat=lambda rotation: rotation))
        exec(compile(ast.Module(body=[method], type_ignores=[]), str(path), "exec"), scope)
        base = np.eye(4)
        base[0, 3] = .012
        positions = []
        hook = N(rack={"pod": np.eye(4)}, mecanum=True, tool_controller=object(),
                 base=N(get_world_pose=lambda: (base,)),
                 robot=N(get_linear_velocity=lambda: [0., 0., 0.], get_angular_velocity=lambda: [0., 0., 0.]),
                 foups={"pod": N(set_world_pose=lambda pos, _: positions.append(pos.tolist()))})
        scope["carry_rack"](hook)
        self.assertEqual(positions, [[.012, 0., 0.]])
        hook.tool_controller = None
        scope["carry_rack"](hook)
        self.assertEqual(len(positions), 1)

    def controller(self):
        module = load_module("test_dual_tool_cycle", REPO / "isaacpjt/scenarios/integration_1st/isaac/fab_tool_cycle.py")
        c = object.__new__(module.ToolController)
        c.scene_id = "a" * 32; c.lease_until = float("inf"); c.pending_sent = time.monotonic()
        c.map_profile = "dual"; c.hook = N(job=None, queue=[], pending_cycle_completion=None)
        c.last_time = None; c.faulted = False; c.pending = "poll"; c.replies = Queue()
        c.requests = Queue(); c.cycles = {}; c.retry_after = {}; c.next_poll = float("inf")
        c.observed = None; c.stockers = None; c.log = lambda *args: None
        c.ports = {}; c.tools = {}; c.reported_errors = set()
        return module, c

    def test_runtime_url_requires_tls_except_loopback_and_rejects_credentials(self):
        module, _ = self.controller()
        for url in ("http://127.0.0.1:8000", "http://localhost:8000", "http://[::1]:8000", "https://api.example.org"):
            self.assertEqual(module.validated_url(url), url)
        for url in ("http://api.example.org", "ftp://localhost", "http://user:pass@localhost", "https://api.example.org?x=1"):
            with self.assertRaises(ValueError): module.validated_url(url)

    def test_incomplete_http_response_is_queued_and_worker_handles_next_request(self):
        _, c = self.controller()
        c.url="http://127.0.0.1:8000";c.headers={}
        class BrokenResponse:
            def __enter__(self):return self
            def __exit__(self,*args):return False
            def read(self):raise IncompleteRead(b"partial",5)
        responses=[BrokenResponse(),io.StringIO('{"ok":true}')]
        def open_request(*args,**kwargs):
            item=responses.pop(0)
            if isinstance(item,Exception):raise item
            return item
        c.opener=N(open=open_request)
        for key in ("first","second"):c.requests.put((key,"/poll",{}))
        c.requests.put(None);c.http_worker()
        first=c.replies.get();second=c.replies.get()
        self.assertEqual(first[0],"first");self.assertIsNotNone(first[2])
        self.assertEqual(second,("second",{"ok":True},None))

    def test_delayed_response_and_expired_lease_cannot_execute_cached_scene_change(self):
        _, c = self.controller()
        c.pending_sent=time.monotonic()-10.
        c.replies.put(("poll", {"map_profile":"dual","scene_id":c.scene_id,"lease_s":2.,"tools":{},"bindings":{}}, None))
        c.service(1.)
        self.assertFalse(c.lease_valid())
        c.observe=lambda *args:self.fail("Expired scene changed USD")
        c.apply_scene(1.)

    def test_restore_requests_place_each_pod_once_and_report_after_physics(self):
        tools, controller = self.controller()
        path = REPO / "isaacpjt/scenarios/integration_1st/isaac/fab_stocker_inventory.py"
        with patch.dict(sys.modules, {"fab_tool_cycle": tools}):
            module = load_module("test_fab_stocker_inventory", path)
        positions = {}
        ports = {"raw": (np.array([0., 0., 0.]), 0.), "done": (np.array([2., 0., 0.]), 0.)}
        stat = N(D={"picks": list(ports)}, nominal=ports)
        hook = N(stations={"shelf": stat}, foups={}, port_assets={}, fleet_arms=[N(arm_idle=lambda: True)],
                 tool_controller=controller)
        stock = module.StockerScene(hook, None, [])

        def spawn(asset, position, yaw, processed):
            self.assertNotIn(asset, positions)
            positions[asset] = position
            hook.foups[asset] = object()

        stock.spawn = spawn
        stock.visible_positions = lambda: dict(positions)
        stock.at_slot = lambda asset, position: np.array_equal(positions[asset], position)
        plan = dict(id="f"*32, scene_id=stock.scene_id, slots=[
            dict(station="shelf", arm_port="raw", pod="p1", processed=False),
            dict(station="shelf", arm_port="done", pod=None, processed=True),
        ])
        stock.receive({"stock_restore": plan})
        self.assertEqual(positions, {})
        stock.tick()
        self.assertIsNone(stock.restore_result)
        stock.receive({"stock_restore": plan})
        stock.tick()
        self.assertEqual(len(positions), 1)
        self.assertEqual(stock.restore_result["observed"], {"shelf": {"raw": "p1", "done": None}})
        stock.receive({"stock_restore": plan})
        stock.tick()
        self.assertEqual(len(positions), 1)
        stock.receive({"stock_restore_ack": plan["id"]})
        self.assertIsNone(stock.restore_result)

    def test_ros_domain_default_and_explicit_value_are_shared(self):
        for supplied,expected in ((None,"151"),("152","152")):
            env=dict(os.environ)
            if supplied is None:env.pop("ROS_DOMAIN_ID",None)
            else:env["ROS_DOMAIN_ID"]=supplied
            result=subprocess.run(["bash","-c",'source "$1"; printf "%s" "$ROS_DOMAIN_ID"',"test",str(REPO/"run/env.sh")],env=env,capture_output=True,text=True,check=True)
            self.assertEqual(result.stdout,expected)

    def test_http_poll_never_mutates_scene_and_postphysics_does(self):
        _, c = self.controller()
        called = []
        c.observe = lambda *args: called.append(args)
        c.replies.put(("poll", {"map_profile": "dual", "scene_id": "a" * 32, "lease_s": 2., "tools": {}, "bindings": {}}, None))
        c.service(1.)
        self.assertEqual(called, [])
        c.apply_scene(1.)
        self.assertEqual(called, [({}, {}, 1.)])

    def test_ejection_is_reported_only_after_later_physical_frame(self):
        m, c = self.controller()
        cycle = m.Cycle("p1", "LP1", "LP0", "physical_out", "asset", ([0., 0., 0.], None), [], 0., "processing")
        c.cycles["tool3", "cycle"] = cycle
        c.unpark = lambda *args: True
        c.at_pose = lambda *args: True; c.is_visible = lambda *args: True
        c.hook.port_assets = {}
        c.apply_scene(6.)
        self.assertEqual(cycle.stage, "verify")
        c.apply_scene(6.01)
        self.assertEqual(cycle.stage, "ejected")
        c.pending = None
        c.service(6.01)
        self.assertEqual(c.requests.get()[2]["event"], "ejected")

    def test_equipment_intake_changes_only_detached_pod_without_arm_mutator(self):
        _, c = self.controller()
        changes = []
        prim = N()
        c.hidden = set()
        c.hook.rack = {}; c.hook.attached = {}
        c.hook.asset_in_use = lambda asset: asset in c.hook.rack or asset in c.hook.attached
        c.hook.world = N(stage=N(GetPrimAtPath=lambda path: prim))
        c.hook.kinematic = lambda *args: self.fail("Equipment called guarded arm mutation")
        pxr = N(Usd=N(PrimRange=lambda p: []),
                UsdGeom=N(Imageable=lambda p: N(MakeInvisible=lambda: changes.append("hidden"))),
                UsdPhysics=N(RigidBodyAPI=lambda p: N(CreateKinematicEnabledAttr=lambda: N(Set=lambda v: changes.append(v)))))
        with patch.dict(sys.modules, {"pxr": pxr}):
            self.assertEqual(c.park("p1"), [])
            self.assertEqual(changes, [True, "hidden"])
            c.hook.rack["p1"] = object()
            with self.assertRaisesRegex(ValueError, "운반·파지"):
                c.park("p1")

    def test_intake_waits_for_robot_that_actually_unloaded(self):
        _, c = self.controller()
        c.hook.port_assets = {"input": "asset"}
        c.hook.stations = {"station": N(nominal={"input": (np.zeros(3), 0.0),
                                                 "output": (np.ones(3), 0.0)})}
        c.placed = {}
        c.at_pose = c.is_visible = lambda *args: True
        c.park = lambda asset: []
        ready = False
        arm2 = N(arm_idle=lambda: True, pod_is_stowed=lambda: ready)
        c.hook.pod_is_stowed = lambda: self.fail("장면 관리자 AMR의 팔 접힘을 확인함")
        c.remember_unload("station", "input", "asset", arm2)
        records = {"tool8": {"phase": "awaiting_intake", "cycle_id": "cycle", "pod": "p", "input_port": "LP1"}}
        bindings = {"tool8": {
            "input": {"port": "LP1", "station": "station", "arm_port": "input"},
            "output": {"port": "LP0", "station": "station", "arm_port": "output"},
        }}
        c.observe(records, bindings, 1.0)
        self.assertEqual(c.cycles, {})
        ready = True
        c.observe(records, bindings, 2.0)
        self.assertEqual(c.cycles["tool8", "cycle"].asset, "asset")

    def test_mismatched_api_map_or_time_reset_stops_scene_mutation(self):
        _, c = self.controller()
        c.replies.put(("poll", {"map_profile": "mirror_west"}, None))
        c.service(1.)
        self.assertTrue(c.faulted)
        c.observe = lambda *args: self.fail("Scene edited after mismatch")
        c.apply_scene(2.)
        _, c = self.controller()
        c.service(2.); c.service(1.)
        self.assertTrue(c.faulted)


if __name__ == "__main__":
    unittest.main(verbosity=2)
