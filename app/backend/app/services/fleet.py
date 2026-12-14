"""정차표로 검증한 칸을 다중 AMR 운반 단계에 연결합니다."""
import json
from time import monotonic
from uuid import uuid4

from .dispatch import Dispatch

from .team_route import FACILITIES


class FleetDispatch(Dispatch):
    def __init__(self, storage, speed, devices):
        super().__init__(storage, speed)
        self.devices = devices
        self.owners = {}
        self.report_times = {}
        self.isaac_times = {}
        # 기존 모사 DB를 재사용하면 예전 작업이 실제 칸과 섞일 수 있습니다.
        if any(not self.route_allowed(self.trip(job)[1].get("team_route"))
               or job["device"] not in devices for job in storage.jobs()):
            raise ValueError("배정된 작업과 AMR 설정이 일치하지 않습니다. 전용 FAB_DB를 사용하세요.")

    def route_allowed(self, route):
        return bool(route and route.get("source_facility") in FACILITIES
                    and route.get("delivery_facility") in FACILITIES)

    def reports_online(self, name):
        return self.recent(name, monotonic()) and self.reports.get(name, {}).get("online", False)

    def recent(self, name, now):
        return now - self.report_times.get(name, float("-inf")) < 3

    def exchange(self, reports, isaac_online, bridge_id):
        if len(reports) != 1:
            raise ValueError("브리지 한 개당 AMR 한 대의 상태만 보고할 수 있습니다.")
        amr = next(iter(reports))
        if any(name != amr and owner == bridge_id for name, owner in self.owners.items()):
            raise ValueError("이미 다른 AMR을 담당하는 브리지입니다.")
        now = monotonic()
        self.updated_at = now
        denied = []
        # 보고를 교체하면 다른 브리지의 AMR이 온라인이어도 사라집니다. 담당 AMR만 갱신합니다.
        with self.storage.transaction():
            jobs = {j["device"]: j for j in self.storage.jobs()}
            for name, report in reports.items():
                job = jobs.get(name)
                route = self.trip(job)[1]["team_route"] if job else None
                if route is not None and route.get("bridge_id") != bridge_id:
                    # 진행 중에는 API가 재시작돼도 새 브리지에 같은 Action을 보내지 않습니다.
                    denied.append(name)
                    continue
                if self.recent(name, now) and self.owners.get(name) != bridge_id:
                    denied.append(name)
                    continue
                self.owners[name] = bridge_id
                self.report_times[name] = now
                self.reports[name] = report
                if job:
                    self.step(job, report)
            if isaac_online and len(denied) != len(reports):
                self.isaac_times[bridge_id] = now
            elif not isaac_online:
                self.isaac_times.pop(bridge_id, None)
            self.isaac_times = {owner: ts for owner, ts in self.isaac_times.items() if now-ts < 3}
        snapshot = self.state()
        # 경쟁 브리지에는 원래 AMR의 실행 허가가 있어도 해당 명령을 보내지 않습니다.
        for name in denied:
            snapshot["devices"][name].update(enabled=False, bridge_conflict=True)
        return snapshot

    def occupied(self):
        return {row["pod"]: dict(facility=row["facility"], port=row["port"])
                for row in self.storage.connection.execute("SELECT * FROM fleet_pods")}

    def picks(self, facility):
        if facility not in FACILITIES:
            raise ValueError("알 수 없는 설비입니다.")
        return {p["team_port"]: (stop, p) for stop in FACILITIES[facility]["stops"] for p in stop["picks"]}

    def register_pod(self, pod, facility, port):
        if port not in self.picks(facility):
            raise ValueError("정차표에 없는 칸입니다.")
        with self.storage.transaction():
            items = self.occupied()
            if pod in items or any(where == {"facility": facility, "port": port} for where in items.values()):
                raise ValueError("이미 등록된 Pod 또는 점유된 칸입니다.")
            if facility in self.reserved_facilities():
                raise ValueError("운반 중인 설비는 재고 위치를 등록할 수 없습니다.")
            self.storage.connection.execute("INSERT OR IGNORE INTO pods VALUES (?, 0, 1)", (pod,))
            self.storage.connection.execute("INSERT INTO fleet_pods VALUES (?, ?, ?)", (pod, facility, port))
        return self.state()

    def docks(self):
        return dict(self.storage.connection.execute("SELECT facility, device FROM fleet_docks").fetchall())

    def active_reservations(self, jobs):
        return {route[key]: job["device"] for job in jobs
                if (route := self.trip(job)[1].get("team_route"))
                for key in ("source_facility", "delivery_facility")}

    def reserved_facilities(self, device=None):
        occupied = {facility for facility, owner in self.docks().items() if owner != device}
        return occupied | self.active_reservations(self.storage.jobs()).keys()

    def ready_for_trip(self, device, paused, faults, online):
        return (device in self.devices and online and not paused and device not in faults
                and self.reports.get(device, {}).get("unload_ready", False))

    def confirm_docking(self, job, route, phase):
        facility = route["source_facility" if phase == "to_stocker" else "delivery_facility"]
        device = job["device"]
        # 다른 정차점에 도착한 같은 작업의 성공 응답으로만 기존 도킹 구역 이탈을 확정합니다.
        self.storage.connection.execute(
            "INSERT INTO fleet_docks (device, facility) VALUES (?, ?) "
            "ON CONFLICT(device) DO UPDATE SET facility=excluded.facility", (device, facility))

    def request_trip(self, device, pod, destination, port, rack_slot):
        with self.storage.transaction():
            items = self.occupied()
            if pod not in items:
                raise ValueError("먼저 실제 Pod 위치를 등록하세요.")
            source, source_port = items[pod]["facility"], items[pod]["port"]
            if destination not in FACILITIES or FACILITIES[destination]["kind"] != "process_tool":
                raise ValueError("도착지는 tool1~tool5 중에서 선택하세요.")
            if FACILITIES[source]["kind"] == "process_tool" and sum(
                    where["facility"] == source for where in items.values()) > 1:
                # 현재 팔 서버의 장비 적재는 첫 점유 포트를 집습니다. 두 포트가 차면 지정한 Pod를 보장할 수 없습니다.
                raise ValueError("장비에 Pod가 두 개 있으면 어느 포트에서 집을지 현재 팔 계약으로 보장할 수 없습니다.")
            if source == destination:
                raise ValueError("출발 설비와 도착 설비가 같습니다.")
            jobs = self.storage.jobs()
            if not self.ready_for_trip(device, self.paused(), self.storage.faults(), self.reports_online(device)):
                raise ValueError("이동·적재·하역 서버가 준비된 가용 AMR을 선택하세요.")
            if any(j["device"] == device or j["pod"] == pod for j in jobs):
                raise ValueError("AMR 또는 Pod에 이미 작업이 있습니다.")
            # 같은 설비 앞에서 두 AMR이 동시에 도킹하지 않도록 전체 설비를 예약합니다.
            # 통로 교행·충돌 방지는 각 AMR의 주행 제어에서 별도로 담당합니다.
            if {source, destination} & self.reserved_facilities(device):
                raise ValueError("다른 운반 또는 도킹 중인 AMR이 설비를 예약했습니다.")
            if any(where["facility"] == destination for where in items.values()):
                raise ValueError("이미 Pod가 있는 장비는 목적지로 지정할 수 없습니다.")
            if port not in self.picks(destination):
                raise ValueError("정차표에 없는 도착 포트입니다.")
            pickup, pick = self.picks(source)[source_port]
            delivery, drop = self.picks(destination)[port]
            if rack_slot not in pick["rack_slots"]:
                raise ValueError("선택한 물리 칸에서 사용할 수 없는 랙 칸입니다.")
            route = {
                "bridge_id": self.owners[device],
                "source_facility": source, "source_port": source_port,
                "delivery_facility": destination, "delivery_display_port": port,
                "pickup_stop": pickup["station_id"], "pickup_arm_station": pickup["arm_station"],
                "pickup_slot": pick["pick"], "rack_slot": rack_slot,
                "delivery_stop": delivery["station_id"], "delivery_arm_station": delivery["arm_station"],
                "delivery_port": drop["pick"],
            }
            job = uuid4().hex
            self.storage.assign(device, job, pod, 0, 1, max(90 / self.speed, 1))
            self.storage.set_practice_phase(job, "to_stocker", json.dumps({"team_route": route}))
        return self.state()

    def finish_delivery(self, job, route):
        # 실제 하역 결과가 요청과 일치한 경우에만 위치와 기존 작업을 함께 확정합니다.
        self.storage.connection.execute("UPDATE fleet_pods SET facility=?, port=? WHERE pod=?",
                                        (route["delivery_facility"], route["delivery_display_port"], job["pod"]))
        super().finish_delivery(job, route)

    def change_inventory(self, location, delta):
        raise ValueError("다중 AMR 모드에서는 물리 칸별 재고 등록을 사용하세요.")

    def state(self):
        jobs = {j["device"]: j for j in self.storage.jobs()}
        paused, faults = self.paused(), self.storage.faults()
        inventory = self.occupied()
        slots = dict(inventory)
        pods = {pod: where["facility"] for pod, where in slots.items()}
        for name, job in jobs.items():
            phase, _ = self.trip(job)
            if phase in {"to_tool", "unloading", "load_failed", "unload_failed"}:
                pod = job["pod"]
                pods[pod] = "needs_confirmation" if phase.endswith("failed") else name
                slots[pod] = {"facility": pods[pod], "port": ""}
        devices = {}
        docks = self.docks()
        docked = {device: facility for facility, device in docks.items()}
        reserved = self.active_reservations(jobs.values())
        now = monotonic()
        for name in self.devices:
            job = jobs.get(name)
            item = self.device_state(name, job, paused, name in faults, self.reports_online(name))
            item["bridge_online"] = self.recent(name, now)
            item["docked_at"] = docked.get(name)
            item["ready_for_trip"] = not job and self.ready_for_trip(name, paused, faults, item["online"])
            devices[name] = item
        busy_pods = {job["pod"] for job in jobs.values()}
        facility_status = {}
        for name, facility in FACILITIES.items():
            ports = list(self.picks(name))
            # 확정되지 않은 Pod는 재고 표시에서는 제외하지만, DB에 남은 물리 칸은 등록과 배차에 계속 사용합니다.
            stored = {pod: where["port"] for pod, where in inventory.items() if where["facility"] == name}
            confirmed = {pod: port for pod, port in stored.items() if slots[pod]["facility"] == name}
            facility_status[name] = {
                "kind": facility["kind"], "ports": ports, "pods": confirmed,
                "register_ports": [] if name in reserved or name in docks else
                    [port for port in ports if port not in stored.values()],
                "occupied": bool(stored), "reserved_by": reserved.get(name), "docked_by": docks.get(name),
                "pickup_pods": [pod for pod in confirmed if pod not in busy_pods]
                    if facility["kind"] == "stocker" or len(stored) <= 1 else [],
            }
        return {
            "fleet": True, "paused": paused, "running": not paused and any(d["online"] for d in devices.values()),
            "bridge_online": monotonic() - self.updated_at < 3,
            "isaac_online": any(now - ts < 3 for ts in self.isaac_times.values()),
            "devices": devices, "pods": pods, "pod_slots": slots, "facilities": FACILITIES,
            "inventory": {}, "facility_status": facility_status,
        }
