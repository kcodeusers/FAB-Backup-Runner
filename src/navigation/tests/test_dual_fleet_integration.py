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


class ProcessPhysicsHandoff(unittest.TestCase):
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
