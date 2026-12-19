"""정차표로 검증한 칸을 다중 AMR 운반 단계에 연결합니다."""
from contextlib import nullcontext
import json
from time import monotonic
from uuid import uuid4

from .dispatch import Dispatch

from .team_route import FACILITIES
from .tool_process import ToolProcesses
from .stocker_inventory import StockerInventory
from .scene_session import SceneSession
from . import eta_dispatch
from . import multi_load


class FleetDispatch(Dispatch):
    def __init__(self, storage, speed, devices, facilities=None, map_profile="legacy", auto_dispatch=False,
                 station_signature=None):
        super().__init__(storage, speed)
        self.devices = devices
        self.facilities = FACILITIES if facilities is None else facilities
        self.map_profile = map_profile
        self.station_signature = station_signature
        self.tool_processes = ToolProcesses(storage) if map_profile in {"dual", "mirror_west"} else None
        if auto_dispatch and self.tool_processes is None:
            raise ValueError("자동 공급·회수는 dual 또는 mirror_west 지도에서 사용합니다.")
        self.auto_dispatch = auto_dispatch
        self.tool_runtime_until = {}
        self.stockers = StockerInventory(self) if self.tool_processes else None
        self.scenes = SceneSession(self) if self.tool_processes else None
        self.owners = {}
        self.report_times = {}
        # 예상 시간 배차 (eta_dispatch.py): 로봇별 주행 정보, 정차 간 시간, Pod 가 기다린 시각, 배차 기록
        self.nav, self.nav_legs, self.pod_seen, self.dispatch_log = {}, {}, {}, []
        self.isaac_times = {}
        # 기존 모사 DB를 재사용하면 예전 작업이 실제 칸과 섞일 수 있습니다.
        if any(not self.route_allowed(self.trip(job)[1].get("team_route"))
               or job["device"] not in devices for job in storage.jobs()):
            raise ValueError("배정된 작업과 AMR 설정이 일치하지 않습니다. 전용 FAB_DB를 사용하세요.")

    def route_allowed(self, route):
        if not route or route.get("map_profile", "legacy") != self.map_profile:
            return False
        source, destination = route["source_facility"], route["delivery_facility"]
        if source not in self.facilities or destination not in self.facilities:
            return False
        if self.map_profile == "legacy":
            return True
        # 배정 뒤 작업 정차 설정이 바뀌면 기존 목표를 재전송하지 않습니다.
        pickup = self.picks(source, "can_pick").get(route["source_port"])
        drop = self.picks(destination, "can_drop").get(route["delivery_display_port"])
        return (pickup is not None and drop is not None
                and route.get("mirror_pickup") == [pickup[0], pickup[1]]
                and route.get("mirror_drop") == [drop[0], drop[1]])

    def reports_online(self, name):
        return self.recent(name, monotonic()) and self.reports.get(name, {}).get("online", False)

    def set_paused(self, active):
        if not active and self.scenes:
            with self.storage.fleet_read_view():
                if self.scenes.restore_blocked():
                    raise ValueError("Isaac 재고 복원과 대조를 먼저 완료하세요.")
                outstanding = self.storage.jobs() + self.storage.held_jobs(None)
                if any(route.get("recovery_scene_id") and not route.get("bridge_id")
                       for job in outstanding if (route := self.trip(job)[1].get("team_route"))):
                    raise ValueError("복구된 운반이 새 Isaac 장면의 AMR 브리지에 연결될 때까지 기다리세요.")
        state = super().set_paused(active)
        if not active:
            self.dispatch_automatic()
            return self.state()
        return state

    def recent(self, name, now):
        return now - self.report_times.get(name, float("-inf")) < 3

    def navigation_poses(self, now):
        return {name: nav.get("pose") for name, nav in self.nav.copy().items()
                if now - nav["at"] < eta_dispatch.FRESH_S}

    def exchange(self, reports, isaac_online, bridge_id, scene_id=None):
        if len(reports) != 1:
            raise ValueError("브리지 한 개당 AMR 한 대의 상태만 보고할 수 있습니다.")
        amr = next(iter(reports))
        report = reports[amr]
        if any(name != amr and owner == bridge_id for name, owner in self.owners.items()):
            raise ValueError("이미 다른 AMR을 담당하는 브리지입니다.")
        now = monotonic()
        self.updated_at = now
        snapshot = None
        # 보고를 교체하면 다른 브리지의 AMR이 온라인이어도 사라집니다. 담당 AMR만 갱신합니다.
        with self.storage.fleet_read_view():
            job = self.storage.device_job(amr)
            held = self.storage.held_jobs(amr)
            idle = not job and not held
            with (nullcontext() if idle else self.storage.transaction()):
                if job:
                    job = self.storage.device_job(amr)
                first_job = job or (held[-1] if held else None)
                route = self.trip(first_job)[1]["team_route"] if first_job else None
                restoring = bool(first_job and self.scenes and self.scenes.restore_blocked())
                if route and not route.get("bridge_id") and not restoring:
                    if self.adopt_restored_jobs(job, held, report, isaac_online, bridge_id, scene_id):
                        route = self.trip(first_job)[1]["team_route"]
                # 진행 중에는 API가 재시작돼도 새 브리지에 같은 Action을 보내지 않습니다.
                denied = (restoring or (route is not None and route.get("bridge_id") != bridge_id)
                          or (route and route.get("recovery_scene_id") not in (None, scene_id))
                          or (self.recent(amr, now) and self.owners.get(amr) != bridge_id))
                if not denied:
                    self.owners[amr] = bridge_id
                    self.report_times[amr] = now
                    eta_dispatch.note_nav(self, amr, report)
                    self.reports[amr] = report
                    if job:
                        self.step(job, report)
                if isaac_online and not denied:
                    self.isaac_times[bridge_id] = now
                elif not isaac_online:
                    self.isaac_times.pop(bridge_id, None)
                self.isaac_times = {owner: ts for owner, ts in self.isaac_times.items() if now-ts < 3}
            if idle:
                snapshot = self.state()
        if not denied:
            if snapshot is None:
                multi_load.after_step(self, amr)
            snapshot = self.dispatch_automatic(snapshot)
        if snapshot is None:
            snapshot = self.state()
        # 경쟁 브리지에는 원래 AMR의 실행 허가가 있어도 해당 명령을 보내지 않습니다.
        if denied:
            snapshot["devices"][amr].update(enabled=False, bridge_conflict=True)
        return snapshot

    def adopt_restored_jobs(self, job, held, report, isaac_online, bridge_id, scene_id):
        if (not self.scenes or not scene_id or not isaac_online or not report.get("online")
                or not report.get("unload_ready") or report.get("job_id")):
            return False
        entries = [(item, *self.trip(item)) for item in ([job] if job else []) + held]
        for _, _, metadata in entries:
            route = metadata["team_route"]
            if (route.get("recovery_scene_id") != scene_id or route.get("previous_bridge_id") == bridge_id
                    or route.get("bridge_id") not in (None, bridge_id)):
                return False
        try:
            self.scenes.check(scene_id)
        except ValueError:
            return False
        for item, phase, metadata in entries:
            metadata["team_route"]["bridge_id"] = bridge_id
            self.storage.set_practice_phase(item["id"], phase, json.dumps(metadata, ensure_ascii=False))
        return True

    def occupied(self):
        return {row["pod"]: dict(facility=row["facility"], port=row["port"])
                for row in self.storage.fleet_pods()}

    def picks(self, facility, operation=None):
        if facility not in self.facilities:
            raise ValueError("알 수 없는 설비입니다.")
        info = self.facilities[facility]
        roles = info.get("process_ports", {})
        role = {"can_pick": "output", "can_drop": "input"}.get(operation)
        return {point["team_port"]: (stop, point) for stop in info["stops"]
                for point in stop["picks"] if operation is None or (
                    point.get(operation, True) and (role not in roles or point["team_port"] == roles[role]))}

    def report_tool_event(self, facility, cycle_id, pod, event, port, scene_id=None):
        if not self.tool_processes or self.facilities.get(facility, {}).get("kind") != "process_tool":
            raise ValueError("미러 지도에 등록된 공정 장비만 공정 이벤트를 받을 수 있습니다.")
        self.scenes.operation("tool", cycle_id, scene_id)
        if port not in self.runtime_ports(facility):
            raise ValueError("장비의 실시간 포트 연결이 만료되었습니다.")
        with self.storage.transaction():
            if self.tool_processes.received(facility, cycle_id, pod, event, port):
                return self.state()
            record = self.tool_processes.load().get(facility)
            if not record or record["cycle_id"] != cycle_id or record["pod"] != pod:
                raise ValueError("현재 공정 작업의 ID 또는 Pod가 일치하지 않습니다.")
            # 승인된 투입·배출 포트에서 온 신호만 현재 공정의 재고에 반영합니다.
            if event == "intake" and port not in self.picks(facility, "can_drop"):
                raise ValueError("정차표에 투입 가능한 포트가 없습니다.")
            if event == "ejected" and port not in self.picks(facility, "can_pick"):
                raise ValueError("정차표에 회수 가능한 배출 포트가 없습니다.")
            self.tool_processes.confirm(record, event, port)
        self.dispatch_automatic()
        return self.state()

    def tool_runtime_poll(self, ports, bindings=None, stock=None, scene_id=None):
        if not self.tool_processes:
            raise ValueError("미러 지도 다중 AMR 모드가 필요합니다.")
        # Isaac이 자신의 장면에서 확인한 포트만 자동 투입 대상으로 잠깐 활성화합니다.
        for name, known_ports in ports.items():
            if self.facilities.get(name, {}).get("kind") != "process_tool":
                raise ValueError(f"알 수 없는 공정 장비입니다: {name}")
            roles = self.facilities[name]["process_ports"]
            if (set(known_ports) != set(roles.values()) or roles["input"] not in self.picks(name, "can_drop")
                    or roles["output"] not in self.picks(name, "can_pick")):
                raise ValueError(f"검증된 투입·배출 포트 쌍을 확인하세요: {name}")
        # 포트 이름이 같더라도 관제와 Isaac이 서로 다른 팔 좌표를 참조하면 배차를 열지 않습니다.
        resolved = {}
        physical = {}
        for name in ports:
            resolved[name] = {}
            physical[name] = {}
            for role, operation in (("input", "can_drop"), ("output", "can_pick")):
                port = self.facilities[name]["process_ports"][role]
                stop, point = self.picks(name, operation)[port]
                binding = {"station": stop["arm_station"], "arm_port": point["pick"]}
                resolved[name][role] = {"port": port, **binding}
                physical[name][port] = binding
        if (self.auto_dispatch or bindings is not None) and bindings != physical:
            raise ValueError("장비의 투입·배출 팔 바인딩이 관제 정차표와 다릅니다.")
        scene_id = scene_id or (stock or {}).get("scene_id")
        if not scene_id:
            raise ValueError("Isaac 장면 ID가 필요합니다.")
        if stock and stock["scene_id"] != scene_id:
            raise ValueError("재고와 장비 보고의 장면 ID가 다릅니다.")
        with self.storage.transaction():
            self.scenes.renew(scene_id, stock)
            restore_reply, restore_blocked = self.scenes.poll_restoration(stock, scene_id)
            if restore_blocked:
                return {"map_profile": self.map_profile, "scene_id": scene_id, "lease_s": self.scenes.lease_s,
                        "tools": {}, "bindings": {}, **restore_reply}
            stock_reply = self.stockers.poll(scene_id, stock["slots"], stock.get("result"),
                                             stock.get("restore_capable", False)) if stock else {}
            processes = self.tool_processes.load()
            for name in ports:
                if processes.get(name):
                    self.scenes.claim("tool", processes[name]["cycle_id"], scene_id)
        # Publish volatile readiness only after every report and result has passed validation.
        if stock:
            self.stockers.runtime_id = scene_id
            self.stockers.slots = stock["slots"]
            self.stockers.runtime_until = monotonic() + 3.0
            self.stockers.verify_supported = stock.get("restore_capable", False)
        until = monotonic() + 3.0
        for name, known_ports in ports.items():
            self.tool_runtime_until[name] = (until, set(known_ports))
        self.dispatch_automatic()
        return {"map_profile": self.map_profile, "scene_id": scene_id,
                "lease_s": self.scenes.lease_s, "tools": {name: processes.get(name) for name in ports},
                "bindings": resolved, **stock_reply, **restore_reply}

    def runtime_ports(self, name):
        expiry, ports = self.tool_runtime_until.get(name, (0, set()))
        return ports if monotonic() < expiry else set()

    def dispatch_automatic(self, snapshot=None):
        if not self.auto_dispatch:
            return snapshot
        if eta_dispatch.MODE != "order" and monotonic() < getattr(self, "dispatch_hold", float("-inf")):
            return snapshot
        if snapshot is None:
            snapshot = self.state()
        if snapshot["paused"] or (snapshot["stock_restore"] or {}).get("blocked"):
            return snapshot
        if eta_dispatch.MODE != "order":
            return eta_dispatch.run(self, snapshot)
        for amr, device in snapshot["devices"].items():
            if not device["ready_for_trip"]:
                continue
            candidate = self.next_automatic_trip(amr, snapshot["facility_status"])
            if candidate is not None:
                try:
                    self.request_trip(amr, *candidate)
                except ValueError:
                    # Candidates can expire between the snapshot and assignment. The triggering report is committed.
                    continue
                snapshot = self.state()  # 방금 잡은 설비와 Pod 예약을 다음 AMR에 즉시 반영
        return snapshot

    def next_automatic_trip(self, amr, facilities):
        def available(info):
            return not info["reserved_by"] and info["docked_by"] in (None, amr)

        # 배출 완료품을 먼저 회수해 장비를 비웁니다. 이후 미완 Pod만 공정 장비에 투입합니다.
        for source_kind, destination_kind in (("process_tool", "done_stocker"), ("stocker", "process_tool")):
            for source, info in facilities.items():
                if info["kind"] != source_kind or not available(info):
                    continue
                if source_kind == "process_tool" and not self.runtime_ports(source):
                    continue
                for pod in info["pickup_pods"]:
                    _, pick = self.picks(source, "can_pick")[info["pods"][pod]]
                    for destination, target in facilities.items():
                        if target["kind"] != destination_kind or not available(target):
                            continue
                        for port, drop_racks in target["drop_ports"].items():
                            if destination_kind == "process_tool" and port not in self.runtime_ports(destination):
                                continue
                            rack = next((rack for rack in pick["rack_slots"] if rack in drop_racks), None)
                            if rack:
                                return pod, destination, port, rack
        return None

    def confirm_pickup(self, job, route):
        if self.tool_processes and self.facilities[route["source_facility"]]["kind"] == "process_tool":
            self.tool_processes.consume(route["source_facility"], job["pod"])

    def register_pod(self, pod, facility, port):
        if self.map_profile == "dual":
            self.stockers.submit("register", pod, facility, port)
            return self.state()
        roles = self.facilities.get(facility, {}).get("process_ports")
        if port not in self.picks(facility) or (roles and port not in self.picks(facility, "can_drop")):
            raise ValueError("정차표에 없는 칸입니다.")
        with self.storage.transaction():
            items = self.occupied()
            if pod in items or any(where == {"facility": facility, "port": port} for where in items.values()):
                raise ValueError("이미 등록된 Pod 또는 점유된 칸입니다.")
            if facility in self.reserved_facilities():
                raise ValueError("운반 중인 설비는 재고 위치를 등록할 수 없습니다.")
            if self.stockers and any(facility == edit["facility"] or pod == edit["pod"]
                                     for edit in self.stockers.pending().values()):
                raise ValueError("Isaac 확인을 기다리는 재고 변경이 있습니다.")
            tracked_tool = self.tool_processes is not None and self.facilities[facility]["kind"] == "process_tool"
            if tracked_tool and any(where["facility"] == facility for where in items.values()):
                raise ValueError("이미 Pod가 있는 장비에는 추가 Pod를 등록할 수 없습니다.")
            self.storage.add_pod_if_missing(pod)
            self.storage.add_fleet_pod(pod, facility, port)
            if tracked_tool:
                self.tool_processes.placed(facility, pod, port)
        self.dispatch_automatic()
        return self.state()

    def queue_stock_edit(self, action, pod, facility, port):
        self.stockers.submit(action, pod, facility, port)
        return self.state()

    def docks(self):
        return self.storage.docks()

    def active_reservations(self, jobs):
        reserved = {route[key]: job["device"] for job in jobs
                    if (route := self.trip(job)[1].get("team_route"))
                    for key in ("source_facility", "delivery_facility")}
        # 싣고 다니는(보관 중인) Pod 의 도착 설비도 예약 상태로 둡니다. 출발 설비는 이미 떠났으므로 풉니다.
        for device, _, route in multi_load.routes(self):
            reserved.setdefault(route["delivery_facility"], device)
        return reserved

    def reserved_facilities(self, device=None, own=False):
        occupied = {facility for facility, owner in self.docks().items() if owner != device}
        editing = self.stockers.pending().keys() if self.stockers else set()
        reserved = self.active_reservations(self.storage.jobs())
        # own: 같은 로봇이 이어서 싣는 경우. 자기가 잡아 둔 설비(같은 선반의 다른 칸)는 막지 않습니다.
        return occupied | {facility for facility, owner in reserved.items() if not (own and owner == device)} | set(editing)

    def ready_for_trip(self, device, paused, faults, online):
        return (device in self.devices and online and not paused and device not in faults
                and not (self.scenes and self.scenes.restore_blocked())
                and self.reports.get(device, {}).get("unload_ready", False))

    def confirm_docking(self, job, route, phase):
        facility = route["source_facility" if phase == "to_stocker" else "delivery_facility"]
        device = job["device"]
        # 다른 정차점에 도착한 같은 작업의 성공 응답으로만 기존 도킹 구역 이탈을 확정합니다.
        self.storage.set_dock(device, facility)

    def request_trip(self, device, pod, destination, port, rack_slot, addon=False):
        with self.storage.transaction():
            items = self.occupied()
            if pod not in items:
                raise ValueError("먼저 실제 Pod 위치를 등록하세요.")
            source, source_port = items[pod]["facility"], items[pod]["port"]
            if destination not in self.facilities or self.facilities[destination]["kind"] not in {"process_tool", "done_stocker"}:
                raise ValueError("도착지는 공정 장비 또는 완료 스토커 중에서 선택하세요.")
            if self.facilities[source]["kind"] == "process_tool" and sum(
                    where["facility"] == source for where in items.values()) > 1:
                # 현재 팔 서버의 장비 적재는 첫 점유 포트를 집습니다. 두 포트가 차면 지정한 Pod를 보장할 수 없습니다.
                raise ValueError("장비에 Pod가 두 개 있으면 어느 포트에서 집을지 현재 팔 계약으로 보장할 수 없습니다.")
            if self.tool_processes:
                process = self.tool_processes.load().get(source)
                if self.facilities[source]["kind"] == "process_tool" and (
                    not process or process["pod"] != pod or process["phase"] != "awaiting_pickup"
                    or process["output_port"] != source_port
                ):
                    raise ValueError("장비에서 배출이 확인된 회수 대기 Pod만 운반할 수 있습니다.")
                if self.facilities[destination]["kind"] == "done_stocker" and self.facilities[source]["kind"] == "stocker":
                    raise ValueError("미완 스토커의 Pod는 완료 스토커로 직접 옮길 수 없습니다.")
            if self.tool_processes and self.facilities[source]["kind"] == "process_tool" and source_port not in self.runtime_ports(source):
                raise ValueError("회수 원본 장비의 연결이 만료되었습니다.")
            if source == destination:
                raise ValueError("출발 설비와 도착 설비가 같습니다.")
            jobs = self.storage.jobs()
            if not self.ready_for_trip(device, self.paused(), self.storage.faults(), self.reports_online(device)):
                raise ValueError("이동·적재·하역 서버가 준비된 가용 AMR을 선택하세요.")
            if any(j["device"] == device or j["pod"] == pod for j in jobs) or any(
                    row["pod"] == pod or (row["device"] == device and not addon) for row in multi_load.held(self)):
                raise ValueError("AMR 또는 Pod에 이미 작업이 있습니다.")
            # 같은 설비 앞에서 두 AMR이 동시에 도킹하지 않도록 전체 설비를 예약합니다.
            # 통로 교행·충돌 방지는 각 AMR의 주행 제어에서 별도로 담당합니다.
            if self.stockers and self.stockers.pending().keys() & {
                    facility for facility, docked in self.docks().items() if docked == device}:
                raise ValueError("현재 도킹한 스토커의 Isaac 재고 변경을 먼저 기다리세요.")
            if ({source, destination} & self.reserved_facilities(device, own=addon)
                    or (addon and destination in self.active_reservations(self.storage.jobs()))):
                raise ValueError("다른 운반 또는 도킹 중인 AMR이 설비를 예약했습니다.")
            is_tool = self.facilities[destination]["kind"] == "process_tool"
            if is_tool and any(where["facility"] == destination for where in items.values()):
                raise ValueError("이미 Pod가 있는 장비는 목적지로 지정할 수 없습니다.")
            if any(where == {"facility": destination, "port": port} for where in items.values()):
                raise ValueError("이미 Pod가 있는 칸은 목적지로 지정할 수 없습니다.")
            origin = self.picks(source, "can_pick").get(source_port)
            target = self.picks(destination, "can_drop").get(port)
            if origin is None or target is None:
                raise ValueError("팔 작업이 확인된 출발 칸과 도착 포트를 선택하세요.")
            pickup, pick = origin
            delivery, drop = target
            if rack_slot not in pick["rack_slots"] or rack_slot not in drop.get("drop_rack_slots", pick["rack_slots"]):
                raise ValueError("출발 칸과 도착 칸에서 모두 사용할 수 있는 랙 칸을 선택하세요.")
            route = {
                "bridge_id": self.owners[device], "map_profile": self.map_profile,
                "source_facility": source, "source_port": source_port,
                "delivery_facility": destination, "delivery_display_port": port,
                "pickup_stop": pickup["station_id"], "pickup_arm_station": pickup["arm_station"],
                "pickup_slot": pick["pick"], "rack_slot": rack_slot,
                "delivery_stop": delivery["station_id"], "delivery_arm_station": delivery["arm_station"],
                "delivery_port": drop["pick"],
            }
            if self.map_profile != "legacy":
                route.update(mirror_pickup=list(origin), mirror_drop=list(target))
            job = uuid4().hex
            self.storage.assign(device, job, pod, 0, 1, max(90 / self.speed, 1))
            self.storage.set_practice_phase(job, "to_stocker", json.dumps({"team_route": route}))
        return self.state()

    def finish_delivery(self, job, route):
        # 실제 하역 결과가 요청과 일치한 경우에만 위치와 기존 작업을 함께 확정합니다.
        self.storage.move_fleet_pod(job["pod"], route["delivery_facility"], route["delivery_display_port"])
        if self.tool_processes and self.facilities[route["delivery_facility"]]["kind"] == "process_tool":
            self.tool_processes.placed(route["delivery_facility"], job["pod"], route["delivery_display_port"])
        completed = self.facilities[route["delivery_facility"]]["kind"] == "done_stocker"
        self.storage.finish(job, job["destination"], processed=completed)

    def change_inventory(self, location, delta):
        raise ValueError("다중 AMR 모드에서는 물리 칸별 재고 등록을 사용하세요.")

    def state(self):
        with self.storage.fleet_read_view():
            return self._state()

    def _state(self):
        jobs = {j["device"]: j for j in self.storage.jobs()}
        paused, faults = self.paused(), self.storage.faults()
        inventory = self.occupied()
        slots = dict(inventory)
        processes = self.tool_processes.load() if self.tool_processes else {}
        for name, item in processes.items():
            if item["phase"] == "processing":
                slots[item["pod"]] = {"facility": name, "port": "", "in_process": True}
        pods = {pod: where["facility"] for pod, where in slots.items()}
        for name, job in jobs.items():
            phase, _ = self.trip(job)
            if phase in {"to_tool", "unloading", "load_failed", "unload_failed"}:
                pod = job["pod"]
                pods[pod] = "needs_confirmation" if phase.endswith("failed") else name
                slots[pod] = {"facility": pods[pod], "port": ""}
        carried = {}
        for device, pod, _ in multi_load.routes(self):       # 다음 Pod 을 실으러 간 동안에도 로봇 위에 있음
            pods[pod] = device
            slots[pod] = {"facility": device, "port": ""}
            carried.setdefault(device, []).append(pod)
        devices = {}
        docks = self.docks()
        docked = {device: facility for facility, device in docks.items()}
        reserved = self.active_reservations(jobs.values())
        now = monotonic()
        editing = self.stockers.pending() if self.stockers else {}
        stock_edits = self.stockers.recent() if self.stockers else []
        last_edit = {edit["facility"]: edit for edit in reversed(stock_edits)}
        restore_status = self.scenes.restore_status() if self.scenes else None
        restore_blocked = self.scenes.restore_blocked() if self.scenes else False
        for name in self.devices:
            job = jobs.get(name)
            item = self.device_state(name, job, paused, name in faults, self.reports_online(name))
            item["bridge_online"] = self.recent(name, now)
            item["docked_at"] = docked.get(name)
            item["carrying"] = carried.get(name, [])
            item["ready_for_trip"] = (not job and item["docked_at"] not in editing
                                      and self.ready_for_trip(name, paused, faults, item["online"]))
            devices[name] = item
        busy_pods = {job["pod"] for job in jobs.values()} | {pod for held in carried.values() for pod in held}
        facility_status = {}
        for name, facility in self.facilities.items():
            ports = self.stockers.ports(name) if facility.get("stock_slots") else list(self.picks(name))
            supply = self.picks(name, "can_pick")
            target = self.picks(name, "can_drop") if facility["kind"] in {"process_tool", "done_stocker"} else {}
            # 확정되지 않은 Pod는 재고 표시에서는 제외하지만, DB에 남은 물리 칸은 등록과 배차에 계속 사용합니다.
            stored = {pod: where["port"] for pod, where in inventory.items() if where["facility"] == name}
            confirmed = {pod: port for pod, port in stored.items()
                         if slots[pod]["facility"] == name and not slots[pod].get("in_process")}
            pickups = [pod for pod, port in confirmed.items() if pod not in busy_pods and port in supply]
            is_tool = facility["kind"] == "process_tool"
            process = processes.get(name)
            roles = facility.get("process_ports")
            status = None
            if is_tool:
                if len(stored) > 1:
                    pickups = []
                if self.tool_processes:
                    pickups = [pod for pod in pickups if process and process["pod"] == pod
                               and process["phase"] == "awaiting_pickup" and process["output_port"] == confirmed[pod]]
                    if any(slots[pod]["facility"] == "needs_confirmation" for pod in stored):
                        status = "needs_confirmation"
                    elif process:
                        status = process["phase"]
                    elif stored:
                        # 적재가 확인되어 실물은 AMR에 있지만 도착 확인 전까지 DB의 출발 칸은 계속 예약합니다.
                        status = "recovering" if any(slots[pod]["facility"] in devices for pod in stored) else "needs_confirmation"
                    else:
                        status = "available" if target else "not_configured"
            editable = (self.stockers.editable_ports(name)
                        if self.stockers and name not in reserved and name not in editing else [])
            register_ports = [] if name in reserved or name in docks or name in editing or (
                is_tool and self.tool_processes and stored) else [
                port for port in ports if port not in stored.values() and (not roles or port in target)]
            if self.map_profile == "dual":
                active_slots = self.stockers.active_slots() if self.stockers.verify_supported else {}
                register_ports = [port for port in register_ports
                                  if self.stockers.supported(active_slots, *self.stockers.binding(name, port, True))]
            inventory_status = None
            if self.stockers and facility["kind"] in self.stockers.kinds:
                if not ports:
                    inventory_status = "unlinked"
                elif restore_status["status"] == "mismatch" or last_edit.get(name, {}).get("status") == "rejected":
                    inventory_status = "mismatch"
                elif name in editing or restore_blocked:
                    inventory_status = "pending"
                elif facility["kind"] == "stocker":
                    if name in reserved and any(pod in busy_pods for pod in confirmed):
                        inventory_status = "pickup_reserved"
                    elif not pickups:
                        inventory_status = "no_pickup"
            facility_status[name] = {
                "kind": facility["kind"], "ports": ports, "pods": confirmed,
                "storage_only_ports": sorted(facility.get("stock_slots", {})),
                "stock_edit_pending": name in editing,
                "stock_add_ports": [port for port in editable if port not in stored.values() and not restore_blocked],
                "stock_remove_pods": [pod for pod, port in confirmed.items()
                                      if port in editable and pod not in busy_pods and not restore_blocked],
                "register_ports": [] if restore_blocked else register_ports,
                "inventory_status": inventory_status,
                "occupied": bool(stored), "reserved_by": reserved.get(name), "docked_by": docks.get(name),
                "pickup_pods": [] if name in editing else pickups,
                "drop_ports": {} if name in editing else {port: point.get("drop_rack_slots", ["S1", "S2", "S3", "S4"])
                               for port, (_, point) in target.items()
                               if port not in stored.values() and (facility["kind"] != "process_tool" or not stored)},
                "arm_configured": bool(ports),
                "process_status": status, "process": process,
                "runtime_online": bool(self.runtime_ports(name)),
            }
        ready = [amr for amr, device in devices.items() if device["ready_for_trip"]]
        dispatch_wait = None
        if self.auto_dispatch and not jobs and not carried:
            if restore_blocked:
                dispatch_wait = "stock_restore"
            elif paused:
                dispatch_wait = "paused"
            elif not ready:
                dispatch_wait = "amr"
            elif not any(info["pickup_pods"] for info in facility_status.values()):
                dispatch_wait = "stock"
            elif not any(self.next_automatic_trip(amr, facility_status) for amr in ready):
                dispatch_wait = "destination"
        return {
            "fleet": True, "auto_dispatch": self.auto_dispatch, "paused": paused, "running": not paused and any(d["online"] for d in devices.values()),
            "bridge_online": monotonic() - self.updated_at < 3,
            "isaac_online": any(now - ts < 3 for ts in self.isaac_times.values()),
            "devices": devices, "pods": pods, "pod_slots": slots, "facilities": self.facilities, "map_profile": self.map_profile,
            "inventory": {}, "facility_status": facility_status,
            "scene_owner": self.scenes.owner() if self.scenes else None,
            "stock_edit_online": bool(self.stockers and self.stockers.active_slots()),
            "stock_edits": stock_edits, "stock_restore": restore_status, "dispatch_wait": dispatch_wait,
            "dispatch_mode": eta_dispatch.MODE, "amr_capacity": multi_load.CAPACITY, "dispatch_log": self.dispatch_log[-5:],
            "nav_pose": self.navigation_poses(now),
        }
