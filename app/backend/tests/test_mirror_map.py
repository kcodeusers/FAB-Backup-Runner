"""미러 지도 이동 목표와 팔 작업 칸을 혼동하지 않는지 검증합니다."""
import json
import os
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from app.database.connection import LineStorage
from app.services.fleet import FleetDispatch
from app.services.map_profile import load_map_profile


class MirrorMapTest(unittest.TestCase):
    def test_default_dual_profile_uses_dual_goals_without_inventing_arm_stops(self):
        with patch.dict(os.environ, {"FAB_MAP_PROFILE": "dual"}, clear=True):
            profile, facilities = load_map_profile()
        self.assertEqual(profile, "dual")
        self.assertEqual(len(facilities), 25)
        self.assertTrue(all(not f["stops"] for f in facilities.values()))
        self.assertEqual(facilities["tool5"]["process_ports"], {"input": "IO1", "output": "IO0"})
        self.assertEqual(facilities["tool8"]["navigation_goal"]["x"], -11.225)

    def report(self, line, *args):
        advertised = {}
        bindings = {}
        for name, info in line.facilities.items():
            if info["kind"] != "process_tool":
                continue
            if not set(info["process_ports"].values()) <= set(line.picks(name)):
                continue
            advertised[name] = list(info["process_ports"].values())
            bindings[name] = {}
            for port in advertised[name]:
                stop, point = line.picks(name)[port]
                bindings[name][port] = dict(station=stop["arm_station"], arm_port=point["pick"])
        line.tool_runtime_poll(advertised, bindings, scene_id="a" * 32)
        return line.report_tool_event(*args, scene_id="a" * 32)

    def test_map_displays_all_facilities_but_does_not_invent_arm_ports(self):
        with patch.dict(os.environ, {"FAB_MAP_PROFILE": "mirror_west"}, clear=True):
            profile, facilities = load_map_profile()
        self.assertEqual(profile, "mirror_west")
        self.assertEqual(set(facilities), {f"{prefix}{i}" for prefix, count in
                                          (("s", 8), ("tool", 8), ("d", 5), ("c", 4))
                                          for i in range(1, count + 1)})
        self.assertEqual(facilities["tool8"]["navigation_goal"]["x"], -11.225)
        self.assertTrue(all(not f["stops"] for f in facilities.values()))
        for i in range(1, 9):
            self.assertEqual(facilities[f"tool{i}"]["process_ports"],
                             {"input": "IO1", "output": "IO0"} if i == 5 else {"input": "LP1", "output": "LP0"})

    def test_dual_auto_supply_and_completed_recovery(self):
        self.auto_cycle("dual")

    def test_auto_dispatch_waits_for_runtime_and_prioritizes_ejected_pod(self):
        self.auto_cycle("mirror_west")

    def auto_cycle(self, map_profile):
        with TemporaryDirectory() as work:
            storage = LineStorage(Path(work) / "auto.sqlite3")
            self.addCleanup(storage.close)

            def facility(kind):
                return {"kind": kind, "stops": [{
                    "station_id": kind, "arm_station": kind, "picks": [{
                        "team_port": "P0", "pick": kind, "rack_slots": ["S4"], "drop_rack_slots": ["S4"],
                        "can_pick": kind != "done_stocker", "can_drop": kind != "stocker",
                    }],
                }]}

            layout = {name: facility(kind) for name, kind in
                      (("s1", "stocker"), ("s2", "stocker"), ("tool8", "process_tool"), ("d1", "done_stocker"))}
            layout["tool8"]["process_ports"] = {"input": "LP1", "output": "LP0"}
            layout["tool8"]["stops"][0]["picks"] = [
                dict(team_port=port, pick=f"physical_{port}", rack_slots=["S4"], drop_rack_slots=["S4"],
                     can_pick=True, can_drop=True) for port in ("LP0", "LP1")
            ]
            line = FleetDispatch(storage, 60, ("amr_1",), layout, map_profile, auto_dispatch=True)
            ready = dict(online=True, unload_ready=True)

            def exchange(**report):
                return line.exchange({"amr_1": ready | report}, False, "bridge")

            def finish_trip(state):
                for phase in ("to_stocker", "loading", "to_tool", "unloading"):
                    device = state["devices"]["amr_1"]
                    self.assertEqual(device["phase"], phase)
                    report = dict(job_id=device["job_id"], finished=True)
                    if phase == "loading":
                        if device["destination"] == "d1":
                            self.assertEqual(device["load_goal"]["pods"], ["physical_LP0"])
                        report["load_result"] = dict(success=True, loaded=1, loaded_slots=["S4"],
                                                     loaded_pods=device["load_goal"]["pods"])
                    if phase == "unloading":
                        if device["destination"] == "tool8":
                            self.assertEqual(device["unload_goal"]["ports"], ["physical_LP1"])
                        report["unload_result"] = dict(success=True, stowed=True, unloaded_slots=["S4"],
                                                       ports=device["unload_goal"]["ports"])
                    state = exchange(**report)
                return state

            exchange()
            with self.assertRaisesRegex(ValueError, "Isaac 장면이 연결되지"):
                line.stockers.submit("add", "p1", "s1", "P0")
            self.assertFalse(storage.jobs())
            with self.assertRaisesRegex(ValueError, "투입·배출 포트 쌍"):
                line.tool_runtime_poll({"tool8": ["LP0"]})
            advertised = {"tool8": ["LP0", "LP1"]}
            swapped = {"tool8": {port: dict(station="process_tool", arm_port=f"physical_{other}")
                                 for port, other in (("LP0", "LP1"), ("LP1", "LP0"))}}
            with self.assertRaisesRegex(ValueError, "팔 바인딩"):
                line.tool_runtime_poll(advertised, swapped)
            actual = {"tool8": {
                port: dict(station="process_tool", arm_port=f"physical_{port}") for port in ("LP0", "LP1")
            }}

            def poll_stock(result=None):
                return line.tool_runtime_poll(advertised, actual, dict(
                    scene_id="a" * 32, slots={"stocker": ["stocker"], "done_stocker": ["done_stocker"]},
                    result=result))

            poll_stock()
            line.stockers.submit("add", "p1", "s1", "P0")
            runtime = poll_stock()
            self.assertEqual(runtime["bindings"]["tool8"]["output"]["port"], "LP0")
            edit = runtime["stock_edit"]
            self.assertNotIn("p1", line.occupied())
            self.assertFalse(storage.jobs())  # 장면 확인 이전에는 등록도 명령 전송도 하지 않습니다.
            self.assertEqual(line.state()["facility_status"]["s1"]["stock_add_ports"], [])
            result = dict(id=edit["id"], ok=True, reason="")
            self.assertEqual(poll_stock(result)["stock_ack"], edit["id"])
            self.assertEqual(poll_stock(result)["stock_ack"], edit["id"])  # 응답 유실 뒤 재전송
            state = exchange()
            with self.assertRaisesRegex(ValueError, "운반 중인 Pod"):
                line.stockers.submit("remove", "p1", "s1", "P0")
            self.assertEqual(state["devices"]["amr_1"]["destination"], "tool8")
            state = finish_trip(state)
            self.assertFalse(storage.jobs())
            cycle = state["facility_status"]["tool8"]["process"]
            self.report(line, "tool8", cycle["cycle_id"], cycle["pod"], "intake", "LP1")
            exchange()
            self.assertFalse(storage.jobs())  # 시간이나 AMR 보고만으로는 회수하지 않습니다.
            with self.assertRaisesRegex(ValueError, "회수 가능한 배출 포트"):
                self.report(line, "tool8", cycle["cycle_id"], cycle["pod"], "ejected", "LP1")
            state = self.report(line, "tool8", cycle["cycle_id"], cycle["pod"], "ejected", "LP0")
            self.assertEqual(state["facility_status"]["tool8"]["pods"], {cycle["pod"]: "LP0"})
            self.assertEqual(state["devices"]["amr_1"]["destination"], "d1")
            state = finish_trip(state)
            self.assertEqual(state["pod_slots"][cycle["pod"]], {"facility": "d1", "port": "P0"})
            line.stockers.submit("remove", "p1", "d1", "P0")
            edit = poll_stock()["stock_edit"]
            self.assertEqual(line.occupied()["p1"]["facility"], "d1")
            self.assertFalse(line.state()["devices"]["amr_1"]["ready_for_trip"])
            poll_stock(dict(id=edit["id"], ok=True, reason=""))
            self.assertNotIn("p1", line.occupied())

            line.stockers.submit("add", "green", "d1", "P0")
            edit = poll_stock()["stock_edit"]
            poll_stock(dict(id=edit["id"], ok=False, reason="이미 차 있는 칸"))
            self.assertNotIn("green", line.occupied())
            self.assertIn("P0", line.state()["facility_status"]["d1"]["stock_add_ports"])
            line.stockers.submit("add", "green", "d1", "P0")
            edit = poll_stock()["stock_edit"]
            poll_stock(dict(id=edit["id"], ok=True, reason=""))
            self.assertEqual(line.occupied()["green"]["facility"], "d1")
            self.assertEqual(storage.connection.execute("SELECT processed FROM pods WHERE id='green'").fetchone()[0], 1)

    def test_booked_mirror_ports_can_dispatch_to_done_stocker(self):
        with TemporaryDirectory() as work:
            path = Path(work)
            with patch.dict(os.environ, {"FAB_MAP_PROFILE": "mirror_west"}, clear=True):
                _, layout = load_map_profile()

            def stop(name, ports):
                # 이 좌표는 데이터 계약 검증용이며 실제 도킹에 사용하지 않습니다.
                return dict(prim=layout[name]["prim"], stops=[dict(
                    station_id=f"{name}_dock", arm_station=f"arm_{name}", frame_id="map",
                    approach=[0, 0, 0], dock=[-1, 0, 0], dock_direction=-1,
                    picks=[dict(team_port=key, pick=port, can_pick=pick, can_drop=drop,
                                rack_slots=["S4"] if pick else [], drop_rack_slots=["S4"] if drop else [])
                           for key, port, pick, drop in ports],
                )])

            bindings = path / "stops.json"
            bindings.write_text(json.dumps(dict(map_profile="mirror_west", facilities={
                "tool8": stop("tool8", [("LP0", "physical_tool8_out", True, False),
                                        ("LP1", "physical_tool8_in", False, True)]),
                "d1": stop("d1", [("P0", "physical_d1", False, True)]),
            })))
            with patch.dict(os.environ, {"FAB_MAP_PROFILE": "mirror_west", "FAB_MIRROR_STATIONS": str(bindings)}, clear=True):
                profile, layout = load_map_profile()
            storage = LineStorage(path / "fleet.sqlite3")
            self.addCleanup(storage.close)
            line = FleetDispatch(storage, 60, ("amr_1",), layout, profile)
            ready = dict(online=True, unload_ready=True)

            def exchange(**report):
                return line.exchange({"amr_1": ready | report}, False, "bridge")["devices"]["amr_1"]

            exchange()
            with self.assertRaisesRegex(ValueError, "정차표에 없는 칸"):
                line.register_pod("p1", "s3", "Slot_4")
            self.assertEqual(line.state()["facility_status"]["tool8"]["process_status"], "available")
            state = line.register_pod("p1", "tool8", "LP1")
            tool = state["facility_status"]["tool8"]
            self.assertEqual(tool["process_status"], "awaiting_intake")
            cycle = tool["process"]["cycle_id"]
            with self.assertRaisesRegex(ValueError, "회수 대기"):
                line.request_trip("amr_1", "p1", "d1", "P0", "S4")
            with self.assertRaisesRegex(ValueError, "작업 중"):
                self.report(line, "tool8", cycle, "p1", "ejected", "LP0")
            state = self.report(line, "tool8", cycle, "p1", "intake", "LP1")
            self.assertEqual(state["facility_status"]["tool8"]["process_status"], "processing")
            self.assertEqual(state["facility_status"]["tool8"]["pods"], {})
            self.assertEqual(state["facility_status"]["tool8"]["drop_ports"], {})
            with self.assertRaisesRegex(ValueError, "일치|전달된"):
                self.report(line, "tool8", "previous-cycle", "p1", "ejected", "LP0")
            state = self.report(line, "tool8", cycle, "p1", "ejected", "LP0")
            self.assertEqual(state["facility_status"]["tool8"]["process_status"], "awaiting_pickup")
            self.assertEqual(state["facility_status"]["tool8"]["pickup_pods"], ["p1"])
            self.report(line, "tool8", cycle, "p1", "ejected", "LP0")  # 동일 완료 보고는 안전하게 재전송 가능
            with self.assertRaisesRegex(ValueError, "확인된"):
                line.request_trip("amr_1", "p1", "tool7", "P0", "S4")
            self.assertEqual(line.state()["facility_status"]["d1"]["drop_ports"], {"P0": ["S4"]})
            state = line.request_trip("amr_1", "p1", "d1", "P0", "S4")["devices"]["amr_1"]
            self.assertEqual(state["station"], "tool8_dock")
            state = exchange(job_id=state["job_id"], finished=True)
            self.assertEqual(state["load_goal"]["pods"], ["physical_tool8_out"])
            state = exchange(job_id=state["job_id"], finished=True, load_result=dict(
                success=True, loaded=1, loaded_slots=["S4"], loaded_pods=["physical_tool8_out"]))
            self.assertEqual(state["station"], "d1_dock")
            self.assertIsNone(line.state()["facility_status"]["tool8"]["process"])
            self.assertEqual(line.state()["facility_status"]["tool8"]["process_status"], "recovering")
            state = exchange(job_id=state["job_id"], finished=True)
            self.assertEqual(state["unload_goal"]["ports"], ["physical_d1"])
            exchange(job_id=state["job_id"], finished=True, unload_result=dict(
                success=True, stowed=True, unloaded_slots=["S4"], ports=["physical_d1"]))
            self.assertEqual(line.state()["pod_slots"]["p1"], {"facility": "d1", "port": "P0"})
            self.assertEqual(line.state()["facility_status"]["d1"]["pickup_pods"], [])
            self.assertEqual(line.state()["facility_status"]["tool8"]["process_status"], "available")
