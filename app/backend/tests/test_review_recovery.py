"""PR41: machine authority, persistent scene ownership, idempotence and operator recovery."""
import asyncio
import copy
from hashlib import sha256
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

    def poll(self, result=None, scene=SCENE, restore_result=None, station_signature=None):
        return self.line.tool_runtime_poll(self.ports, self.bindings,
            dict(scene_id=scene, slots={"stocker": ["raw"], "done_stocker": ["done"], "process_tool": ["in", "out"]},
                 rack_slots={"amr_1": {"stocker": ["S4"], "done_stocker": ["S4"], "process_tool": ["S4"]}},
                 result=result, restore_capable=True, restore_result=restore_result, station_signature=station_signature),
            scene_id=scene)

    def confirm_registration(self, pod, facility, port):
        self.poll()
        self.line.register_pod(pod, facility, port)
        self.assertNotIn(pod, self.line.occupied())
        command = self.poll()["stock_edit"]
        self.assertEqual(command["action"], "register")
        self.poll(dict(id=command["id"], ok=True, reason="", observed_pod=pod))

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
            with self.assertRaisesRegex(ValueError, "복원을 승인"):
                self.poll(scene=NEW_SCENE)
            self.assertFalse(self.line.state()["stock_restore"]["can_start"])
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
        self.confirm_registration("p1", "tool1", "LP1"); self.poll()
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
        self.confirm_registration("p1", "tool1", "LP1"); self.poll()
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
        snapshot = {"devices": {"amr_1": {"ready_for_trip": True}}, "facility_status": {},
                    "paused": False, "stock_restore": None}
        with patch("app.services.eta_dispatch.MODE", "order"), patch.object(self.line, "state", return_value=snapshot), patch.object(self.line, "next_automatic_trip", return_value=("p1", "tool1", "LP1", "S4")), patch.object(self.line, "request_trip", side_effect=ValueError("expired")) as request:
            self.line.dispatch_automatic()
            request.assert_called_once_with("amr_1", "p1", "tool1", "LP1", "S4")

    def test_completed_stocker_delivery_sets_processed_flag(self):
        self.confirm_registration("p1", "s1", "P0")
        with self.db.transaction():
            self.db.assign("amr_1", "job", "p1", 0, 1, 1.)
            self.line.finish_delivery(dict(id="job", device="amr_1", pod="p1", destination=1),
                                      dict(delivery_facility="d1", delivery_display_port="P0"))
        self.assertEqual(self.db.connection.execute("SELECT processed FROM pods WHERE id='p1'").fetchone()[0], 1)

    def test_existing_stock_needs_isaac_confirmation_before_dispatch(self):
        self.line.auto_dispatch = True
        self.line.exchange({"amr_1": {"online": True, "unload_ready": True}}, True, "bridge")
        self.poll()
        self.line.register_pod("p1", "s1", "P0")
        self.assertEqual(self.line.occupied(), {})
        self.assertEqual(self.db.jobs(), [])
        edit = self.poll()["stock_edit"]
        with self.assertRaisesRegex(ValueError, "Pod ID"):
            self.poll(dict(id=edit["id"], ok=True, reason="", observed_pod="other"))
        self.assertEqual(self.db.jobs(), [])
        result = dict(id=edit["id"], ok=True, reason="", observed_pod="p1")
        self.poll(result)
        self.poll(result)
        self.assertEqual(len(self.db.jobs()), 1)
        self.assertEqual(self.db.jobs()[0]["pod"], "p1")
        stocker = self.line.state()["facility_status"]["s1"]
        self.assertEqual(stocker["pickup_pods"], [])
        self.assertEqual(stocker["inventory_status"], "pickup_reserved")

    def test_storage_only_slot_can_be_added_and_restored_without_dispatch(self):
        path = "/World/Shelves/E3/Slot_7"
        self.line.facilities["s1"]["stock_slots"] = {"Slot_7": path}
        self.line.auto_dispatch = True
        self.line.exchange({"amr_1": {"online": True, "unload_ready": True}}, True, "bridge")
        stock = dict(scene_id=SCENE, slots={"stocker": ["raw"], "s1": [path]}, restore_capable=True)
        def poll(result=None):
            return self.line.tool_runtime_poll(self.ports, self.bindings, dict(stock, result=result), SCENE)
        poll()
        info = self.line.state()["facility_status"]["s1"]
        self.assertEqual(info["stock_add_ports"], ["P0", "Slot_7"])
        self.assertEqual(info["storage_only_ports"], ["Slot_7"])
        self.line.stockers.submit("add", "p7", "s1", "Slot_7")
        command = poll()["stock_edit"]
        self.assertEqual(command["arm_port"], path)
        poll(dict(id=command["id"], ok=True, reason=""))
        info = self.line.state()["facility_status"]["s1"]
        self.assertEqual(info["pods"], {"p7": "Slot_7"})
        self.assertEqual(info["pickup_pods"], [])
        self.assertEqual(info["stock_remove_pods"], ["p7"])
        self.assertEqual(self.db.jobs(), [])
        self.assertIn(dict(station="s1", arm_port=path, pod="p7", processed=False), self.line.scenes.restore_plan())

    def begin_restoration(self):
        self.confirm_registration("p1", "s1", "P0")
        db_path = Path(self.work.name) / "test.db"
        self.db.close()
        self.db = LineStorage(db_path)
        self.addCleanup(self.db.close)
        self.line = FleetDispatch(self.db, 60, ("amr_1",), layout(), "dual", auto_dispatch=True)
        self.line.exchange({"amr_1": {"online": True, "unload_ready": True}}, True, "bridge")
        self.line.set_paused(True)
        with patch("app.services.scene_session.time", return_value=10**12):
            with self.assertRaisesRegex(ValueError, "복원을 승인"):
                self.poll(scene=NEW_SCENE)
            self.assertTrue(self.line.state()["stock_restore"]["can_start"])
            self.line.scenes.start_restoration(SCENE, NEW_SCENE, True)
        return self.poll(scene=NEW_SCENE)["stock_restore"]

    def test_restoration_survives_restart_and_resumes_after_exact_confirmation(self):
        command = self.begin_restoration()
        with self.db.transaction():
            self.db.connection.execute("INSERT INTO fleet_docks (facility, device) VALUES ('d1', 'amr_1')")
        self.assertEqual(self.poll(scene=NEW_SCENE)["stock_restore"], command)
        self.assertIn(dict(station="stocker", arm_port="raw", processed=False, pod="p1"), command["slots"])
        self.assertEqual(self.line.state()["stock_restore"]["status"], "pending")
        with self.assertRaisesRegex(ValueError, "복원"):
            self.line.set_paused(False)
        self.assertEqual(self.db.jobs(), [])
        result = dict(id=command["id"], observed={"stocker": {"raw": "p1"}, "done_stocker": {"done": None}}, reason="")
        self.assertEqual(self.poll(scene=NEW_SCENE, restore_result=result)["stock_restore_ack"], command["id"])
        self.poll(scene=NEW_SCENE, restore_result=result)
        self.assertEqual(self.line.state()["stock_restore"]["status"], "applied")
        self.assertEqual(self.line.occupied(), {"p1": {"facility": "s1", "port": "P0"}})
        self.assertEqual(self.line.docks(), {"d1": "amr_1"})
        self.assertIn("d1", self.line.reserved_facilities("amr_2"))
        self.line.set_paused(False)
        self.assertEqual(len(self.db.jobs()), 1)
        device = self.line.state()["devices"]["amr_1"]
        self.line.exchange({"amr_1": dict(online=True, unload_ready=True, finished=True,
                                          job_id=device["job_id"])}, True, "bridge")
        self.assertEqual(self.line.docks(), {"s1": "amr_1"})

    def start_trip(self):
        self.confirm_registration("p1", "s1", "P0")
        self.line.exchange({"amr_1": dict(online=True, unload_ready=True)}, True, "old-bridge")
        self.line.request_trip("amr_1", "p1", "tool1", "LP1", "S4")
        return self.db.device_job("amr_1")["id"]

    def approve_replacement_scene(self):
        self.line.set_paused(True)
        with patch("app.services.scene_session.time", return_value=10**12):
            with self.assertRaisesRegex(ValueError, "복원을 승인"):
                self.poll(scene=NEW_SCENE)
            status = self.line.state()["stock_restore"]
            self.assertTrue(status["can_start"], status)
            self.assertEqual(status["recovered_jobs"], 1)
            self.line.scenes.start_restoration(SCENE, NEW_SCENE, True)
        return self.poll(scene=NEW_SCENE)["stock_restore"]

    def test_restore_pickup_job_and_rebind_only_after_verified_scene(self):
        job_id = self.start_trip()
        command = self.approve_replacement_scene()
        report = {"amr_1": dict(online=True, unload_ready=True)}
        stale = {"amr_1": {**report["amr_1"], "finished": True, "job_id": f"{job_id}:to_stocker"}}
        self.assertTrue(self.line.exchange(stale, True, "old-bridge", SCENE)["devices"]["amr_1"]["bridge_conflict"])
        self.assertEqual(self.db.practice_phase(job_id)["phase"], "to_stocker")
        self.assertTrue(self.line.exchange(report, True, "new-bridge", NEW_SCENE)["devices"]["amr_1"]["bridge_conflict"])
        receipt = dict(id=command["id"], observed={"stocker": {"raw": "p1"}, "done_stocker": {"done": None}}, reason="")
        self.poll(scene=NEW_SCENE, restore_result=receipt)
        self.assertEqual(self.db.device_job("amr_1")["id"], job_id)
        with self.assertRaisesRegex(ValueError, "브리지에 연결"):
            self.line.set_paused(False)
        for bridge, scene in (("old-bridge", NEW_SCENE), ("new-bridge", SCENE)):
            self.assertTrue(self.line.exchange(report, True, bridge, scene)["devices"]["amr_1"]["bridge_conflict"])
        self.line.exchange(report, True, "new-bridge", NEW_SCENE)
        self.poll(scene=NEW_SCENE, restore_result=receipt)
        device = self.line.set_paused(False)["devices"]["amr_1"]
        self.assertTrue(device["enabled"])
        self.assertNotEqual(device["job_id"], stale["amr_1"]["job_id"])
        self.line.exchange(stale, True, "new-bridge", NEW_SCENE)
        self.assertEqual(self.db.practice_phase(job_id)["phase"], "to_stocker")
        arrival = {"amr_1": {**stale["amr_1"], "job_id": device["job_id"]}}
        self.assertTrue(self.line.exchange(arrival, True, "new-bridge", SCENE)["devices"]["amr_1"]["bridge_conflict"])
        self.assertEqual(self.db.practice_phase(job_id)["phase"], "to_stocker")
        self.line.exchange(arrival, True, "new-bridge", NEW_SCENE)
        self.assertEqual(self.db.practice_phase(job_id)["phase"], "loading")

    def test_restore_confirmed_load_on_rack_and_repeat_destination_approach(self):
        job_id = self.start_trip()
        report = {"online": True, "unload_ready": True, "finished": True}
        self.line.exchange({"amr_1": dict(report, job_id=f"{job_id}:to_stocker")}, True, "old-bridge")
        loaded = dict(loaded=1, success=True, loaded_pods=["raw"], loaded_slots=["S4"], failed_pods=[])
        self.line.exchange({"amr_1": dict(report, job_id=f"{job_id}:loading", load_result=loaded)}, True, "old-bridge")
        self.line.exchange({"amr_1": dict(report, job_id=f"{job_id}:to_tool")}, True, "old-bridge")
        self.assertEqual(self.db.practice_phase(job_id)["phase"], "unloading")
        command = self.approve_replacement_scene()
        self.assertEqual(command["racks"], [dict(amr="amr_1", rack="S4", station="process_tool", pod="p1", processed=False)])
        self.assertIn(dict(station="stocker", arm_port="raw", pod=None, processed=False), command["slots"])
        self.poll(scene=NEW_SCENE, restore_result=dict(id=command["id"], reason="",
                  observed={"stocker": {"raw": None}, "done_stocker": {"done": None}}, observed_racks={"amr_1": {"S4": "p1"}}))
        self.assertEqual(self.db.practice_phase(job_id)["phase"], "to_tool")
        self.assertEqual(self.line.docks(), {})
        self.assertEqual(self.line.occupied()["p1"], {"facility": "s1", "port": "P0"})

    def test_restore_refuses_unverified_arm_failure(self):
        job_id = self.start_trip()
        phase, metadata = self.line.trip(self.db.device_job("amr_1"))
        self.assertEqual(phase, "to_stocker")
        self.db.set_practice_phase(job_id, "load_failed", json.dumps(metadata))
        self.line.set_paused(True)
        with patch("app.services.scene_session.time", return_value=10**12):
            with self.assertRaisesRegex(ValueError, "복원을 승인"):
                self.poll(scene=NEW_SCENE)
            self.assertFalse(self.line.state()["stock_restore"]["can_start"])
            with self.assertRaisesRegex(ValueError, "운반 결과 대조"):
                self.line.scenes.start_restoration(SCENE, NEW_SCENE, True)

    def test_missing_duplicate_and_wrong_restore_receipts_keep_dispatch_paused(self):
        command = self.begin_restoration()
        with self.assertRaisesRegex(ValueError, "요청 ID"):
            self.poll(scene=NEW_SCENE, restore_result=dict(id="f"*32, observed={}, reason=""))
        wrong = dict(id=command["id"], observed={"stocker": {"raw": "p1"}, "done_stocker": {"done": "p1"}}, reason="")
        self.poll(scene=NEW_SCENE, restore_result=wrong)
        self.assertEqual(self.line.state()["stock_restore"]["status"], "mismatch")
        with self.assertRaisesRegex(ValueError, "복원"):
            self.line.set_paused(False)
        with self.assertRaisesRegex(ValueError, "이전에 확인"):
            self.poll(scene=NEW_SCENE, restore_result=dict(wrong, observed={}))
        self.assertEqual(self.db.jobs(), [])

    def test_restore_guards_the_scene_lease_and_station_file(self):
        self.line.station_signature = "1"*64
        self.poll(station_signature=self.line.station_signature)
        self.line.set_paused(True)
        with self.assertRaisesRegex(ValueError, "복원을 승인"):
            self.poll(scene=NEW_SCENE, station_signature=self.line.station_signature)
        with self.assertRaisesRegex(ValueError, "임대"):
            self.line.scenes.start_restoration(SCENE, NEW_SCENE, True)
        with patch("app.services.scene_session.time", return_value=10**12):
            with self.assertRaisesRegex(ValueError, "정차표"):
                self.poll(scene=NEW_SCENE, station_signature="2"*64)
            self.assertFalse(self.line.state()["stock_restore"]["can_start"])
            with self.assertRaisesRegex(ValueError, "정차표"):
                self.line.scenes.start_restoration(SCENE, NEW_SCENE, True)

    def test_rejected_scene_offer_cannot_hold_dispatch_or_inventory(self):
        signature = "1" * 64
        self.line.station_signature = signature
        self.poll(station_signature=signature)
        with self.assertRaisesRegex(ValueError, "복원을 승인"):
            self.poll(scene=NEW_SCENE, station_signature=signature)
        self.assertFalse(self.line.scenes.restore_blocked())
        self.line.stockers.submit("add", "p1", "s1", "P0")
        edit = self.poll(station_signature=signature)["stock_edit"]
        self.poll(dict(id=edit["id"], ok=True, reason=""), station_signature=signature)
        self.line.set_paused(True)
        with patch("app.services.scene_session.time", return_value=10**12) as clock:
            with self.assertRaisesRegex(ValueError, "정차표"):
                self.poll(scene=NEW_SCENE, station_signature="2" * 64)
            self.assertFalse(self.line.state()["stock_restore"]["blocked"])
            self.line.set_paused(False)
            clock.return_value += 4
            self.assertIsNone(self.line.scenes.candidate())
        self.db.close()
        self.db = LineStorage(Path(self.work.name) / "test.db")
        self.addCleanup(self.db.close)
        self.line = FleetDispatch(self.db, 60, ("amr_1",), layout(), "dual", auto_dispatch=True,
                                  station_signature=signature)
        self.assertFalse(self.line.state()["stock_restore"]["blocked"])
        self.assertEqual(self.line.scenes.owner()["scene_id"], SCENE)
        self.line.exchange({"amr_1": {"online": True, "unload_ready": True}}, True, "bridge")
        self.poll(station_signature=signature)
        self.assertEqual(len(self.db.jobs()), 1)

    def test_reopening_migrates_old_verifications_out_of_creation_queue(self):
        self.poll()
        with self.db.transaction():
            self.db.connection.execute("ALTER TABLE fleet_stock_edits ADD COLUMN verify_only INTEGER NOT NULL DEFAULT 0")
            self.db.connection.execute("CREATE TABLE fleet_stock_restore_hold (id INTEGER PRIMARY KEY, reason TEXT)")
            self.db.connection.execute("INSERT INTO fleet_stock_restore_hold VALUES (1, 'stale offer')")
            self.db.connection.execute(
                "INSERT INTO fleet_stock_edits (id, action, pod, facility, port, station, arm_port, verify_only) "
                "VALUES (?, 'add', 'p1', 's1', 'P0', 'stocker', 'raw', 1)", ("f" * 32,))
        db_path = Path(self.work.name) / "test.db"
        self.db.close()
        self.db = LineStorage(db_path)
        self.addCleanup(self.db.close)
        self.line = FleetDispatch(self.db, 60, ("amr_1",), layout(), "dual")
        self.assertFalse(self.line.scenes.restore_blocked())
        self.assertEqual(self.line.scenes.owner()["scene_id"], SCENE)
        self.assertEqual(self.db.connection.execute("SELECT * FROM fleet_stock_edits WHERE status='pending'").fetchall(), [])
        command = self.poll()["stock_edit"]
        self.assertEqual((command["id"], command["action"]), ("f" * 32, "register"))
        self.assertEqual(self.line.occupied(), {})
        self.poll(dict(id=command["id"], ok=True, reason="", observed_pod="p1"))
        self.assertEqual(self.line.occupied(), {"p1": {"facility": "s1", "port": "P0"}})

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
    def test_dual_startup_hashes_the_applied_legacy_alias_table(self):
        with TemporaryDirectory() as tmp:
            table = Path(tmp) / "stations.json"
            with patch.dict(os.environ, {"FAB_MAP_PROFILE": "dual"}, clear=True):
                _, facilities = load_map_profile()
            stop = dict(station_id="dock", arm_station="shelf", frame_id="map", dock_direction=-1,
                        approach=[1, 0, 0], dock=[0, 0, 0], picks=[
                            dict(team_port="P0", pick="raw", can_pick=True, can_drop=False, rack_slots=["S4"])
                        ])
            contract = dict(map_profile="dual", facilities={"s1": dict(prim=facilities["s1"]["prim"], stops=[stop])})
            data = json.dumps(contract).encode() + b"\n"
            table.write_bytes(data)
            env = dict(FAB_FLEET="1", FAB_MAP_PROFILE="dual", FAB_DB=str(Path(tmp) / "db.sqlite3"),
                       FAB_MIRROR_STATIONS=str(table))
            app = FastAPI()

            async def start():
                async with lifespan(app):
                    self.assertEqual(app.state.facilities["s1"]["stops"], [stop])
                    self.assertEqual(app.state.line.station_signature, sha256(data).hexdigest())

            with patch.dict(os.environ, env, clear=True):
                asyncio.run(start())

    def test_dual_table_rejects_same_arm_port_at_distinct_stations(self):
        facilities = {name: dict(prim=name, kind="stocker") for name in ("s1", "s2")}
        stop = dict(station_id="dock1", arm_station="shelf1", frame_id="map", dock_direction=-1,
                    approach=[1, 0, 0], dock=[0, 0, 0], picks=[
                        dict(team_port="P0", pick="raw", can_pick=True, can_drop=False, rack_slots=["S4"])
                    ])
        contract = dict(map_profile="dual", facilities={
            "s1": dict(prim="s1", stops=[stop]),
            "s2": dict(prim="s2", stops=[dict(stop, station_id="dock2", arm_station="shelf2")]),
        })
        with self.assertRaisesRegex(ValueError, "고유"):
            apply_mirror_stops(facilities, contract, "dual")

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
