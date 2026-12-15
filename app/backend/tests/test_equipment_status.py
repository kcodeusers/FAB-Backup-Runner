"""공개 장비 조회와 인증된 상세 조회의 응답 경계를 검사합니다."""
from types import SimpleNamespace
import unittest

from fastapi import FastAPI
from fastapi.testclient import TestClient

from app.core.access import ControlAccess
from app.routers import control, devices
from app.services.team_route import FACILITIES


class EquipmentStatusTest(unittest.TestCase):
    def test_public_status_does_not_expose_operational_details(self):
        snapshot = {"facility_status": {
            "tool1": {"kind": "process_tool", "ports": ["LP0", "LP1"],
                      "pods": {"p1": "LP0"}, "occupied": True,
                      "register_ports": [], "reserved_by": "amr_1",
                      "docked_by": "amr_2", "pickup_pods": ["p1"],
                      "future_private_field": "private"},
            "s1": {"kind": "stocker", "ports": ["Slot_0"], "pods": {}},
        }}
        app = FastAPI()
        app.state.control_access = ControlAccess("operator-password-123", {"amr_1": "bridge-token-12345"})
        app.state.line = SimpleNamespace(state=lambda: dict(snapshot))
        app.state.facilities = FACILITIES
        app.state.map_profile = "legacy"
        app.include_router(control.api)
        app.include_router(devices.api)
        with TestClient(app) as client:
            public = client.get("/api/equipment/status")
            self.assertEqual(public.status_code, 200)
            self.assertEqual(public.json(), {"tool1": {"ports": ["LP0", "LP1"], "pods": {"p1": "LP0"}}})
            self.assertEqual(client.get("/api/control/overview").status_code, 401)
            self.assertEqual(client.get("/api/control/overview", headers={
                "Authorization": "Bearer bridge-token-12345"}).status_code, 401)
            detailed = client.get("/api/control/overview", auth=("operator", "operator-password-123"))
            self.assertEqual(detailed.status_code, 200)
            self.assertEqual(detailed.json()["facility_status"], snapshot["facility_status"])

    def test_simulation_without_facility_status_keeps_empty_public_response(self):
        app = FastAPI()
        app.state.line = SimpleNamespace(state=lambda: {})
        app.include_router(devices.api)
        with TestClient(app) as client:
            self.assertEqual(client.get("/api/equipment/status").json(), {})


if __name__ == "__main__":
    unittest.main()
