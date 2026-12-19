"""여러 AMR의 Action 결과가 서로의 재고와 설비 예약을 바꾸지 않는지 검증합니다."""
import os
from pathlib import Path
from tempfile import TemporaryDirectory
from time import monotonic
import unittest
from unittest.mock import patch

from fastapi.testclient import TestClient

from app.database.connection import LineStorage
from app.main import app
from app.services.fleet import FleetDispatch
from app.services.dispatch import Dispatch


class FleetTest(unittest.TestCase):
    def test_direct_dashboard_uses_fresh_bridge_pose_without_a_launcher(self):
        with TemporaryDirectory() as tmp:
            env = {"FAB_DB": str(Path(tmp) / "test.sqlite3"), "FAB_FLEET": "1", "FAB_AMRS": "amr_1"}
            with patch.dict(os.environ, env, clear=True), TestClient(app) as client:
                self.assertIsNone(client.get("/launcher/status").json())
                app.state.line.nav["amr_1"] = {"at": monotonic(), "pose": [1.0, 2.0, 0.0]}
                packet = client.get("/telemetry/poses").json()
                self.assertEqual(packet["poses"], [{"id": "amr_1", "x": 1.0, "y": 2.0, "z": 0.0,
                                                    "yaw": 0.0, "quaternion": [1.0, 0.0, 0.0, 0.0]}])
                app.state.line.nav["amr_1"]["at"] -= 10
                self.assertEqual(client.get("/telemetry/poses").json()["poses"], [])

    def test_two_trips_and_facility_conflict(self):
        with TemporaryDirectory() as tmp:
            storage = LineStorage(Path(tmp) / "test.sqlite3")
            self.addCleanup(storage.close)
            amrs = ("amr_1", "amr_2")
            line = FleetDispatch(storage, 60, amrs)
            ready = dict(online=True, unload_ready=True)
            reports = {amr: dict(ready) for amr in amrs}
            self.assertEqual(len(line.state()["facilities"]), 13)
            self.assertEqual(sum(len(f["stops"]) for f in line.state()["facilities"].values()), 36)
            def exchange():
                for amr, report in reports.items():
                    snapshot = line.exchange({amr: report}, False, "bridge-" + amr)
                return snapshot
            exchange()
            line.register_pod("p1", "s3", "Slot_4")
            line.register_pod("p2", "s4", "Slot_0")
            pending = line.request_trip("amr_1", "p1", "tool1", "LP0", "S4")
            self.assertFalse(pending["devices"]["amr_1"]["ready_for_trip"])
            self.assertTrue(pending["devices"]["amr_2"]["ready_for_trip"])
            self.assertEqual(pending["facility_status"]["tool1"]["reserved_by"], "amr_1")
            self.assertEqual(pending["facility_status"]["tool1"]["register_ports"], [])
            self.assertEqual(pending["facility_status"]["s3"]["pickup_pods"], [])
            with self.assertRaisesRegex(ValueError, "예약"):
                line.request_trip("amr_2", "p2", "tool1", "LP0", "S4")
            with self.assertRaisesRegex(ValueError, "랙"):
                line.request_trip("amr_2", "p2", "tool2", "LP0", "S3")
            line.request_trip("amr_2", "p2", "tool2", "LP0", "S4")
            for phase in ("to_stocker", "loading", "to_tool", "unloading"):
                snapshot = exchange()
                for amr, device in snapshot["devices"].items():
                    self.assertEqual(device["phase"], phase)
                    report = dict(ready, job_id=device["job_id"], finished=True)
                    if phase == "loading":
                        g = device["load_goal"]
                        report["load_result"] = dict(loaded=1, success=True, loaded_pods=g["pods"],
                                                     loaded_slots=g["rack_slots"], failed_pods=[])
                    if phase == "unloading":
                        g = device["unload_goal"]
                        report["unload_result"] = dict(success=True, stowed=True, unloaded_slots=g["rack_slots"],
                                                       ports=g["ports"] if amr == "amr_1" else ["wrong"])
                    reports[amr] = report
            final = exchange()
            self.assertEqual(final["pods"], {"p1": "tool1", "p2": "needs_confirmation"})
            self.assertEqual(final["pod_slots"]["p1"]["port"], "LP0")
            self.assertEqual(final["devices"]["amr_2"]["phase"], "unload_failed")

    def test_partial_reports_do_not_expire_other_amrs_or_override_active_owner(self):
        with TemporaryDirectory() as tmp, patch("app.services.fleet.monotonic") as clock:
            storage = LineStorage(Path(tmp) / "test.sqlite3")
            self.addCleanup(storage.close)
            line = FleetDispatch(storage, 60, ("amr_1", "amr_2"))
            ready = dict(online=True, unload_ready=True)
            clock.return_value = 0
            line.exchange({"amr_1": ready}, False, "bridge-a")
            line.exchange({"amr_2": ready}, False, "bridge-b")
            line.register_pod("p1", "s3", "Slot_4")
            assigned = line.request_trip("amr_1", "p1", "tool1", "LP0", "S4")
            job = assigned["devices"]["amr_1"]["job_id"]
            clock.return_value = 4
            status = line.exchange({"amr_2": ready}, False, "bridge-b")
            self.assertFalse(status["devices"]["amr_1"]["online"])
            self.assertTrue(status["devices"]["amr_2"]["online"])
            with self.assertRaisesRegex(ValueError, "다른 AMR"):
                line.exchange({"amr_1": ready}, False, "bridge-b")
            rejected = line.exchange({"amr_1": dict(ready, job_id=job, finished=True)}, False, "bridge-other")
            self.assertFalse(rejected["devices"]["amr_1"]["enabled"])
            self.assertTrue(rejected["devices"]["amr_1"]["bridge_conflict"])
            self.assertEqual(rejected["devices"]["amr_1"]["phase"], "to_stocker")
            # API가 재시작돼도 DB에 저장된 작업의 원래 브리지 ID를 사용합니다.
            restarted = FleetDispatch(storage, 60, ("amr_1", "amr_2"))
            rejected = restarted.exchange({"amr_1": ready}, False, "bridge-new")
            self.assertFalse(rejected["devices"]["amr_1"]["enabled"])
            resumed = restarted.exchange({"amr_1": ready}, False, "bridge-a")
            self.assertTrue(resumed["devices"]["amr_1"]["enabled"])
            self.assertEqual(resumed["devices"]["amr_1"]["job_id"], job)


    def test_delivered_pod_and_docked_amr_have_separate_lifetimes(self):
        with TemporaryDirectory() as tmp:
            storage = LineStorage(Path(tmp) / "test.sqlite3")
            self.addCleanup(storage.close)
            line = FleetDispatch(storage, 60, ("amr_1", "amr_2"))
            ready = dict(online=True, unload_ready=True)
            a = lambda **result: line.exchange({"amr_1": ready | result}, False, "bridge-a")
            a()
            line.exchange({"amr_2": ready}, False, "bridge-b")
            line.register_pod("p1", "s3", "Slot_4")
            line.register_pod("p2", "s4", "Slot_0")
            state = line.request_trip("amr_1", "p1", "tool1", "LP0", "S4")
            state = a(job_id=state["devices"]["amr_1"]["job_id"], finished=True)
            device = state["devices"]["amr_1"]
            state = a(job_id=device["job_id"], finished=True,
                      load_result=dict(loaded=1, success=True, loaded_pods=device["load_goal"]["pods"],
                                       loaded_slots=["S4"], failed_pods=[]))
            state = a(job_id=state["devices"]["amr_1"]["job_id"], finished=True)
            device = state["devices"]["amr_1"]
            state = a(job_id=device["job_id"], finished=True,
                      unload_result=dict(success=True, stowed=True, unloaded_slots=["S4"],
                                         ports=device["unload_goal"]["ports"]))
            self.assertEqual(state["pods"]["p1"], "tool1")
            self.assertEqual(state["devices"]["amr_1"]["docked_at"], "tool1")
            self.assertEqual(state["facility_status"]["tool1"]["docked_by"], "amr_1")
            self.assertIsNone(state["facility_status"]["tool1"]["reserved_by"])
            self.assertEqual(state["facility_status"]["tool1"]["pods"], {"p1": "LP0"})
            self.assertFalse(storage.jobs())
            with self.assertRaisesRegex(ValueError, "도킹"):
                line.request_trip("amr_2", "p2", "tool1", "LP1", "S4")
            # 원래 AMR만 후속 이동으로 도킹 구역을 벗어날 수 있습니다.
            state = line.request_trip("amr_1", "p2", "tool2", "LP0", "S4")
            self.assertIn("tool1", line.docks())
            a(job_id=state["devices"]["amr_1"]["job_id"], finished=True)
            self.assertEqual(line.docks(), {"s4": "amr_1"})
            line.register_pod("p3", "s5", "Slot_0")
            with self.assertRaisesRegex(ValueError, "이미 Pod"):
                line.request_trip("amr_2", "p3", "tool1", "LP1", "S4")

    def test_team_load_failure_hides_uncertain_pod_and_rejects_new_bridge(self):
        with TemporaryDirectory() as tmp:
            storage = LineStorage(Path(tmp) / "test.sqlite3")
            self.addCleanup(storage.close)
            route = dict(pod="pod_01", pickup_stop="s3", delivery_stop="tool1",
                         pickup_arm_station="arm", pickup_slot="slot", rack_slot="S4",
                         delivery_arm_station="tool", delivery_port="port")
            line = Dispatch(storage, 60, route)
            ready = dict(online=True, unload_ready=True)
            state = line.exchange({"amr_1": ready}, False, "original")
            report = ready | dict(job_id=state["devices"]["amr_1"]["job_id"], finished=True)
            state = line.exchange({"amr_1": report}, False, "original")
            report = ready | dict(job_id=state["devices"]["amr_1"]["job_id"], finished=True,
                                  load_result=dict(loaded=1, loaded_pods=["slot"], loaded_slots=["S4"], success=False))
            restarted = Dispatch(storage, 60, route)
            refused = restarted.exchange({"amr_1": report}, False, "replacement")
            self.assertTrue(refused["devices"]["amr_1"]["bridge_conflict"])
            self.assertEqual(refused["devices"]["amr_1"]["phase"], "loading")
            state = restarted.exchange({"amr_1": report}, False, "original")
            self.assertEqual(state["pods"]["pod_01"], "needs_confirmation")
            self.assertEqual(state["devices"]["amr_1"]["phase"], "load_failed")
            self.assertTrue(storage.jobs())



if __name__ == "__main__":
    unittest.main()
