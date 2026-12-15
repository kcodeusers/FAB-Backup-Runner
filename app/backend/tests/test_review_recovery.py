"""PR41: machine authority, persistent scene ownership, idempotence and operator recovery."""
import asyncio
import copy
import json
import os
from pathlib import Path
import sqlite3
from tempfile import TemporaryDirectory
from types import SimpleNamespace as N
import unittest
from unittest.mock import patch

from fastapi import FastAPI
from fastapi.testclient import TestClient

from app.core.access import ControlAccess
from app.database.connection import LineStorage
from app.main import lifespan
from app.routers import control
from app.services.fleet import FleetDispatch
from app.services.map_profile import apply_mirror_stops, load_map_profile

SCENE = "a" * 32
NEW_SCENE = "b" * 32


def layout():
    def point(port, physical):
        return dict(team_port=port, pick=physical, rack_slots=["S4"], drop_rack_slots=["S4"], can_pick=True, can_drop=True)
    def place(kind, ports):
        return dict(kind=kind, stops=[dict(station_id=kind, arm_station=kind, picks=ports)])
    return {
        "s1": place("stocker", [point("P0", "raw")]),
        "tool1": dict(place("process_tool", [point("LP1", "in"), point("LP0", "out")]), process_ports={"input": "LP1", "output": "LP0"}),
        "d1": place("done_stocker", [point("P0", "done")]),
    }


class Recovery(unittest.TestCase):
    def setUp(self):
        self.work = TemporaryDirectory(); self.addCleanup(self.work.cleanup)
        self.db = LineStorage(Path(self.work.name) / "test.db"); self.addCleanup(self.db.close)
        self.line = FleetDispatch(self.db, 60, ("amr_1",), layout(), "dual")
        self.ports = {"tool1": ["LP1", "LP0"]}
        self.bindings = {"tool1": {"LP1": dict(station="process_tool", arm_port="in"), "LP0": dict(station="process_tool", arm_port="out")}}

    def poll(self, result=None, scene=SCENE):
        return self.line.tool_runtime_poll(self.ports, self.bindings,
            dict(scene_id=scene, slots={"stocker": ["raw"], "done_stocker": ["done"]}, result=result), scene_id=scene)

    def test_unknown_result_cannot_publish_slots_or_scene_owner(self):
        with self.assertRaisesRegex(ValueError, "찾을 수"):
            self.poll(dict(id="f"*32, ok=True, reason=""))
        self.assertEqual(self.line.stockers.active_slots(), {})
        self.assertIsNone(self.line.scenes.owner())
        with self.assertRaisesRegex(ValueError, "연결되지"):
            self.line.stockers.submit("add", "p1", "s1", "P0")

    def test_result_requires_delivery_owner_and_exact_replay(self):
        self.poll(); self.line.stockers.submit("add", "p1", "s1", "P0")
        row = self.line.stockers.pending()["s1"]
        with self.assertRaisesRegex(ValueError, "전달된"):
            self.poll(dict(id=row["id"], ok=True, reason=""))
        command = self.poll()["stock_edit"]
        self.assertEqual(command["scene_id"], SCENE)
        result = dict(id=command["id"], ok=True, reason="verified")
        self.assertEqual(self.poll(result)["stock_ack"], command["id"])
        self.assertEqual(self.poll(result)["stock_ack"], command["id"])
        with self.assertRaisesRegex(ValueError, "최초 확정"):
            self.poll(dict(result, ok=False))
        self.assertIn("p1", self.line.occupied())

    def test_api_restart_and_expiry_do_not_transfer_delivered_edits(self):
        self.poll(); self.line.stockers.submit("add", "p1", "s1", "P0"); self.poll()
        self.line = FleetDispatch(self.db, 60, ("amr_1",), layout(), "dual")
        with patch("app.services.scene_session.time", return_value=10**12):
            with self.assertRaisesRegex(ValueError, "자동 인계"):
                self.poll(scene=NEW_SCENE)
        self.assertEqual(self.line.scenes.owner()["scene_id"], SCENE)

    def test_changed_binding_is_visible_and_can_be_reconciled_without_replaying(self):
        self.poll(); self.line.stockers.submit("add", "p1", "s1", "P0")
        edit = self.poll()["stock_edit"]
        self.line.facilities["s1"]["stops"][0]["picks"][0]["pick"] = "new_raw"
        self.assertTrue(self.line.stockers.recent()[0]["binding_changed"])
        self.line.set_paused(True)
        with patch("app.services.scene_session.time", return_value=10**12):
            self.line.scenes.reconcile(SCENE, NEW_SCENE, True, {},
                {edit["id"]: dict(ok=False, reason="old scene stopped; no physical application")}, {})
        self.assertEqual(self.line.stockers.pending(), {})
        self.assertTrue(self.line.paused())
        self.assertEqual(self.line.scenes.owner()["scene_id"], NEW_SCENE)
        with self.assertRaises(ValueError): self.poll(dict(id=edit["id"], ok=True, reason=""))

    def test_process_events_have_receipts_after_pickup_and_require_live_owner(self):
        self.poll(); self.line.register_pod("p1", "tool1", "LP1"); self.poll()
        cycle = self.line.tool_processes.load()["tool1"]["cycle_id"]
        event = lambda kind, port: self.line.report_tool_event("tool1", cycle, "p1", kind, port, scene_id=SCENE)
        event("intake", "LP1"); event("ejected", "LP0")
        self.assertEqual(self.line.state()["facility_status"]["tool1"]["register_ports"], [])
        with self.db.transaction(): self.line.tool_processes.consume("tool1", "p1")
        event("ejected", "LP0")
        with self.assertRaises(ValueError): event("ejected", "LP1")
        with patch("app.services.scene_session.time", return_value=10**12):
            with self.assertRaisesRegex(ValueError, "만료"): event("ejected", "LP0")

    def test_interrupted_processing_can_be_recovered_only_after_output_reconciliation(self):
        self.poll(); self.line.register_pod("p1", "tool1", "LP1"); self.poll()
        cycle = self.line.tool_processes.load()["tool1"]["cycle_id"]
        self.line.report_tool_event("tool1", cycle, "p1", "intake", "LP1", scene_id=SCENE)
        self.line.set_paused(True)
        with self.assertRaisesRegex(ValueError, "임대"):
            self.line.scenes.reconcile(SCENE, NEW_SCENE, True, self.line.occupied(), {}, {})
        observed = {"tool1": dict(cycle_id=cycle, pod="p1", port="LP0")}
        with patch("app.services.scene_session.time", return_value=10**12):
            self.line.scenes.reconcile(SCENE, NEW_SCENE, True, self.line.occupied(), {}, observed)
        self.poll(scene=NEW_SCENE)
        self.assertEqual(self.line.tool_processes.load()["tool1"]["phase"], "awaiting_pickup")
        self.assertEqual(self.line.occupied()["p1"]["port"], "LP0")
        self.assertEqual(len(list(self.db.connection.execute("SELECT * FROM fleet_scene_recovery"))), 1)

    def test_automatic_candidate_expiry_does_not_fail_committed_trigger(self):
        self.line.auto_dispatch = True
        snapshot = {"devices": {"amr_1": {"ready_for_trip": True}}, "facility_status": {}}
        with patch.object(self.line, "state", return_value=snapshot), patch.object(self.line, "next_automatic_trip", return_value=("p1", "tool1", "LP1", "S4")), patch.object(self.line, "request_trip", side_effect=ValueError("expired")):
            self.line.dispatch_automatic()

    def test_completed_stocker_delivery_sets_processed_flag(self):
        self.line.register_pod("p1", "s1", "P0")
        with self.db.transaction():
            self.db.assign("amr_1", "job", "p1", 0, 1, 1.)
            self.line.finish_delivery(dict(id="job", device="amr_1", pod="p1", destination=1),
                                      dict(delivery_facility="d1", delivery_display_port="P0"))
        self.assertEqual(self.db.connection.execute("SELECT processed FROM pods WHERE id='p1'").fetchone()[0], 1)

    def test_machine_and_operator_credentials_are_not_interchangeable(self):
        app = FastAPI(); app.include_router(control.api); app.include_router(control.runtime_api)
        app.state.control_access = ControlAccess("operator-password-123", {"amr_1": "bridge-token-12345"}, "scene-token-123456")
        app.state.line = self.line
        data = dict(scene_id=SCENE, ports=self.ports, bindings=self.bindings)
        with patch.object(self.line, "tool_runtime_poll", return_value={"scene_id": SCENE}), TestClient(app) as client:
            url = "/api/control/fleet/tool-runtime/poll"
            self.assertEqual(client.post(url, json=data, auth=("operator", "operator-password-123")).status_code, 401)
            self.assertEqual(client.post(url, json=data, headers={"Authorization": "Bearer bridge-token-12345"}).status_code, 401)
            self.assertEqual(client.post(url, json=data, headers={"Authorization": "Bearer scene-token-123456"}).status_code, 200)
            event_url = "/api/control/fleet/tools/tool1/events"
            self.assertEqual(client.post(event_url, json={}, auth=("operator", "operator-password-123")).status_code, 401)

    def test_default_fleet_lan_accepts_scene_reports_without_a_token(self):
        app = FastAPI()
        app.include_router(control.runtime_api)
        with patch.dict(os.environ, {}, clear=True):
            app.state.control_access = ControlAccess.from_env(("amr_1",), require_runtime=True)
        app.state.line = self.line
        data = dict(scene_id=SCENE, ports=self.ports, bindings=self.bindings)
        with patch.object(self.line, "tool_runtime_poll", return_value={"scene_id": SCENE}) as poll, TestClient(app) as client:
            response = client.post("/api/control/fleet/tool-runtime/poll", json=data)
            self.assertEqual(response.status_code, 200, response.text)
            poll.assert_called_once()

    def test_nested_transactions_rollback_all_report_changes(self):
        with self.assertRaises(ValueError):
            with self.db.transaction():
                with self.db.transaction(): self.db.connection.execute("INSERT INTO faults VALUES ('inner')")
                raise ValueError("outer failure")
        self.assertEqual(self.db.faults(), set())


class StartupAndBindings(unittest.TestCase):
    def test_omitted_profile_keeps_manual_legacy(self):
        for values in ({}, {"FAB_TEAM_ROUTE": "route.json"}, {"FAB_FLEET": "1"}):
            with patch.dict(os.environ, values, clear=True):
                self.assertEqual(load_map_profile()[0], "legacy")

    def test_manual_fleet_reopens_existing_legacy_database_without_profile(self):
        with TemporaryDirectory() as tmp:
            path = Path(tmp) / "legacy.db"
            storage = LineStorage(path); storage.bind_mode("fleet"); storage.close()
            env = dict(FAB_FLEET="1", FAB_DB=str(path), FAB_OPERATOR_PASSWORD="operator-password-123",
                       FAB_BRIDGE_TOKENS=json.dumps({"amr_1": "bridge-token-12345"}))
            app = FastAPI()
            async def start():
                async with lifespan(app):
                    self.assertEqual(app.state.line.map_profile, "legacy")
            with patch.dict(os.environ, env, clear=True): asyncio.run(start())

    def test_invalid_auto_profile_does_not_write_database_mode(self):
        with TemporaryDirectory() as tmp:
            path = Path(tmp) / "never-bound.db"
            env = dict(FAB_FLEET="1", FAB_AUTO_DISPATCH="1", FAB_MAP_PROFILE="legacy", FAB_DB=str(path))
            async def start():
                async with lifespan(FastAPI()): pass
            with patch.dict(os.environ, env, clear=True), self.assertRaises(ValueError):
                asyncio.run(start())
            self.assertFalse(path.exists())

    def test_distinct_logical_ports_cannot_alias_same_physical_port(self):
        facilities = {"s1": dict(kind="stocker", prim="/World/Shelves/N0", stops=[])}
        point = dict(team_port="P0", pick="SLOT0", can_pick=True, can_drop=True, rack_slots=["S4"], drop_rack_slots=["S4"])
        stop = dict(station_id="dock", arm_station="arm", frame_id="map", dock_direction=-1,
                    approach=[0.,0.,0.], dock=[1.,0.,0.], picks=[point, dict(point, team_port="P1")])
        contract = dict(map_profile="dual", facilities={"s1": dict(prim=facilities["s1"]["prim"], stops=[stop])})
        with self.assertRaisesRegex(ValueError, "물리 칸"):
            apply_mirror_stops(facilities, contract, "dual")


if __name__ == "__main__": unittest.main(verbosity=2)
