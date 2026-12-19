"""Persist scene identity; expiry stops edits but never grants a second scene ownership."""
import json
from dataclasses import dataclass
from time import time
from uuid import uuid4


@dataclass(frozen=True)
class RestoreCandidate:
    scene_id: str
    seen_at: float
    slots: dict
    racks: dict
    compatible: bool


class SceneSession:
    lease_s = 2.0

    def __init__(self, line):
        self.line = line
        self.storage = line.storage
        self.restore_candidate = None

    def owner(self):
        return self.storage.scene_owner()

    def check(self, scene_id, live=True):
        owner = self.owner()
        if not owner or owner["scene_id"] != scene_id:
            raise ValueError("현재 소유 Isaac 장면이 아닙니다. 운영자 대조·복구가 필요합니다.")
        if live and time() - owner["seen_at"] >= 3.0:
            raise ValueError("Isaac 장면 연결이 만료되었습니다. 먼저 같은 장면으로 폴링하세요.")

    def renew(self, scene_id, stock):
        owner = self.owner()
        self.offer_restoration(scene_id, stock, owner)
        if owner and owner["scene_id"] != scene_id:
            raise ValueError("다른 Isaac 장면이 소유 중입니다. 자동 인계하지 않습니다.")
        if not owner and self.line.map_profile == "dual" and self.line.occupied():
            raise ValueError("DB에 저장된 재고가 있습니다. 새 Isaac 장면의 재고 복원을 승인하세요.")
        if not owner and (self.line.stockers.pending() or self.storage.tool_has_progress()):
            raise ValueError("기존 장면 작업이 있습니다. 운영자 대조·복구가 필요합니다.")
        self.storage.set_scene_owner(scene_id, time())

    def claim(self, kind, operation_id, scene_id):
        self.check(scene_id)
        self.storage.add_scene_claim(kind, operation_id, scene_id)
        if self.storage.scene_claim(kind, operation_id) != scene_id:
            raise ValueError("다른 장면에 전달된 작업입니다. 운영자 대조가 필요합니다.")

    def operation(self, kind, operation_id, scene_id):
        self.check(scene_id)
        if self.storage.scene_claim(kind, operation_id) != scene_id:
            raise ValueError("이 장면에 전달된 작업 결과가 아닙니다.")

    def restoration(self):
        return self.storage.stock_restoration()

    def offer_restoration(self, scene_id, stock, owner):
        if self.line.map_profile != "dual" or not stock or not stock.get("restore_capable"):
            return
        compatible = not self.line.station_signature or self.line.station_signature == stock.get("station_signature")
        if (owner and owner["scene_id"] != scene_id) or (not owner and self.line.occupied()):
            reason = ("새 Isaac 장면입니다. 관제에서 저장 재고 복원을 승인하세요." if compatible
                      else "관제와 Isaac의 복원용 정차표가 서로 다릅니다.")
            # A non-owner may advertise a candidate. Only operator approval can hold the line.
            self.restore_candidate = RestoreCandidate(scene_id, time(), stock["slots"],
                                                      stock.get("rack_slots", {}), compatible)
            raise ValueError(reason)
        if not compatible:
            raise ValueError("관제와 Isaac의 정차표가 서로 다릅니다.")

    def candidate(self):
        value = self.restore_candidate
        if value and time() - value.seen_at < 3.0:
            return value

    def recovery_plan(self, candidate):
        line = self.line
        if line.stockers.pending():
            raise ValueError("복원 전에 대기 중인 재고 변경을 대조하세요.")
        processes = line.tool_processes.load()
        if any(record["phase"] != "awaiting_pickup" for record in processes.values()):
            raise ValueError("복원 전에 투입 또는 가공 중인 장비를 대조하세요.")

        inventory = line.occupied()
        jobs, racks = [], []
        occupied_racks = set()
        for held, rows in ((False, self.storage.jobs()), (True, self.storage.held_jobs(None))):
            for job in rows:
                amr, pod = job["device"], job["pod"]
                phase, metadata = line.trip(job)
                route = metadata.get("team_route")
                if amr not in line.devices or not line.route_allowed(route):
                    raise ValueError(f"{amr} / {pod} 운반의 AMR 또는 정차표가 현재 설정과 다릅니다.")
                if amr not in candidate.racks:
                    raise ValueError(f"새 Isaac 장면에서 {amr}의 운반 복구 지원을 확인할 수 없습니다.")
                source, port = route["source_facility"], route["source_port"]
                if inventory.get(pod) != {"facility": source, "port": port}:
                    raise ValueError(f"{amr} / {pod} 운반의 DB 출발 칸을 확인하세요.")

                if phase in {"to_stocker", "loading"} and not held:
                    resume = "to_stocker"
                    if line.facilities[source]["kind"] == "process_tool" and processes.get(source, {}).get("pod") != pod:
                        raise ValueError(f"{pod}의 장비 배출 기록이 없습니다.")
                elif phase in ({"carrying"} if held else {"to_tool", "unloading"}):
                    rack = route["rack_slot"]
                    if (not metadata.get("success") or metadata.get("loaded") != 1
                            or metadata.get("loaded_pods") != [route["pickup_slot"]]
                            or metadata.get("loaded_slots") != [rack] or metadata.get("failed_pods")):
                        raise ValueError(f"{amr} / {pod}의 적재 확정 기록을 확인하세요.")
                    station = route["delivery_arm_station"]
                    if (rack not in candidate.racks.get(amr, {}).get(station, ())
                            or (amr, rack) in occupied_racks):
                        raise ValueError(f"{amr}의 {rack} 랙 칸을 복원할 수 없습니다.")
                    occupied_racks.add((amr, rack))
                    resume = "carrying" if held else "to_tool"
                    racks.append(dict(amr=amr, rack=rack, station=station, pod=pod,
                                      processed=line.facilities[source]["kind"] != "stocker"))
                else:
                    raise ValueError(f"{amr} / {pod}의 작업 단계({phase})는 운반 결과 대조가 필요합니다.")
                jobs.append(dict(id=job["id"], amr=amr, pod=pod, phase=phase, resume=resume, metadata=metadata))

        slots = self.restore_plan({slot["pod"] for slot in racks}, processes)
        if any(not line.stockers.supported(candidate.slots, slot["station"], slot["arm_port"]) for slot in slots):
            raise ValueError("DB 복원 대상 칸과 새 Isaac 장면의 작업 칸이 다릅니다.")
        return dict(slots=slots, racks=sorted(racks, key=lambda item: (item["amr"], item["rack"])),
                    jobs=sorted(jobs, key=lambda item: item["id"]))

    def restore_status(self):
        record, owner, candidate = self.restoration(), self.owner(), self.candidate()
        previous = owner["scene_id"] if owner else None
        status = record["status"] if record else "idle"
        reason = record["reason"] if record else ""
        if candidate and candidate.scene_id != previous:
            can_start = False
            jobs = 0
            if not candidate.compatible:
                reason = "관제와 Isaac의 정차표가 서로 다릅니다."
            elif not self.line.paused():
                reason = "복원하려면 라인을 먼저 보류하세요."
            elif owner and time() - owner["seen_at"] < 3.0:
                reason = "이전 Isaac 장면을 종료한 뒤 실행 임대가 만료될 때까지 기다리세요."
            else:
                try:
                    jobs = len(self.recovery_plan(candidate)["jobs"])
                    can_start = True
                    reason = ""
                except ValueError as error:
                    reason = str(error)
            return dict(status="awaiting_operator",
                        reason=reason, recovered_jobs=jobs, scene_id=candidate.scene_id,
                        previous_scene_id=previous, blocked=self.restore_blocked(), can_start=can_start)
        return dict(status=status, reason=reason, can_start=False, blocked=self.restore_blocked())

    def restore_blocked(self):
        record = self.restoration()
        return bool(record and record["status"] != "applied")

    def restore_plan(self, rack_pods=(), processes=None):
        line = self.line
        inventory = {(where["facility"], where["port"]): pod for pod, where in line.occupied().items()}
        inventory = {key: pod for key, pod in inventory.items() if pod not in rack_pods}
        plan = []
        for facility, info in line.facilities.items():
            if info["kind"] not in line.stockers.kinds:
                continue
            for port in line.stockers.ports(facility):
                station, arm_port = line.stockers.binding(facility, port)
                plan.append(dict(station=station, arm_port=arm_port,
                                 pod=inventory.pop((facility, port), None),
                                 processed=info["kind"] == "done_stocker"))
        for facility, record in sorted((processes or {}).items()):
            port = record["output_port"]
            if not port or inventory.pop((facility, port), None) != record["pod"]:
                raise ValueError(f"{facility}의 DB 배출 Pod 기록을 확인하세요.")
            station, arm_port = self.output_binding(facility, port)
            plan.append(dict(station=station, arm_port=arm_port, pod=record["pod"], processed=True))
        if inventory:
            raise ValueError("DB에 현재 정차표의 스토커 칸에 대응하지 않는 Pod가 있습니다.")
        return plan

    def output_binding(self, facility, port):
        pick = self.line.picks(facility, "can_pick").get(port)
        if pick is None:
            raise ValueError(f"{facility}/{port}의 배출 포트에 대응하는 팔 계획이 없습니다.")
        stop, point = pick
        return stop["arm_station"], point["pick"]

    def start_restoration(self, previous_scene_id, scene_id, previous_scene_stopped):
        line = self.line
        with line.storage.transaction():
            owner, candidate = self.owner(), self.candidate()
            previous = owner["scene_id"] if owner else None
            if not line.paused() or not previous_scene_stopped:
                raise ValueError("라인을 보류하고 이전 Isaac 장면 종료를 확인하세요.")
            if previous != previous_scene_id or not candidate or candidate.scene_id != scene_id:
                raise ValueError("복원할 장면 ID를 새로 확인하세요.")
            if not candidate.compatible:
                raise ValueError("관제와 새 Isaac의 정차표를 동일하게 설정하세요.")
            if owner and time() - owner["seen_at"] < 3.0:
                raise ValueError("이전 장면 실행 임대가 아직 유효합니다.")
            plan = self.recovery_plan(candidate)
            self.storage.start_stock_restoration(uuid4().hex, scene_id, json.dumps(plan, ensure_ascii=False))
            self.storage.clear_scene_claims()
            self.storage.set_scene_owner(scene_id, 0)
        self.restore_candidate = None
        self.clear_runtime()
        return line.state()

    def poll_restoration(self, stock, scene_id):
        """Return the same plan until a later physical frame confirms every configured stocker slot."""
        record = self.restoration()
        blocked = bool(record and record["status"] != "applied")
        result = stock.get("restore_result") if stock else None
        if not record and result is None:
            return {}, False
        if not record or record["scene_id"] != scene_id:
            if result:
                raise ValueError("이 장면에 전달한 재고 복원 요청이 아닙니다.")
            return {}, blocked
        plan = json.loads(record["plan"])
        if isinstance(plan, list):
            plan = dict(slots=plan, racks=[], jobs=[])
        if not result:
            if record["status"] == "pending":
                command = dict(id=record["request_id"], scene_id=scene_id, slots=plan["slots"])
                if plan["racks"]:
                    command["racks"] = plan["racks"]
                return {"stock_restore": command}, blocked
            return {}, blocked
        if result["id"] != record["request_id"]:
            raise ValueError("재고 복원 요청 ID가 다릅니다.")
        receipt = json.dumps({key: value for key, value in result.items() if value is not None},
                             sort_keys=True, ensure_ascii=False)
        if record["result"]:
            if record["result"] != receipt:
                raise ValueError("이전에 확인한 복원 결과와 다릅니다.")
        else:
            expected = {}
            for slot in plan["slots"]:
                expected.setdefault(slot["station"], {})[slot["arm_port"]] = slot["pod"]
            expected_racks = {}
            for placement in plan["racks"]:
                expected_racks.setdefault(placement["amr"], {})[placement["rack"]] = placement["pod"]
            reason = result["reason"]
            if not reason:
                if result["observed"] != expected or (result.get("observed_racks") or {}) != expected_racks:
                    reason = "DB와 Isaac의 스토커 또는 AMR 랙 Pod ID가 다릅니다."
                else:
                    try:
                        current = self.recovery_plan(RestoreCandidate(scene_id, time(), stock["slots"],
                                                                      stock.get("rack_slots", {}), True))
                        if current != plan:
                            raise ValueError("복원 승인 뒤 DB 재고 또는 운반 기록이 변경되었습니다.")
                    except ValueError as error:
                        reason = str(error)
            if not reason:
                self.restore_jobs(plan["jobs"], scene_id)
            self.storage.set_restoration_result(receipt, "mismatch" if reason else "applied", reason)
            blocked = bool(reason)
        return {"stock_restore_ack": result["id"]}, blocked

    def restore_jobs(self, jobs, scene_id):
        for job in jobs:
            metadata = job["metadata"]
            route = metadata["team_route"]
            route.update(previous_bridge_id=route.get("bridge_id") or route.get("previous_bridge_id"),
                         bridge_id=None, recovery_scene_id=scene_id, execution_id=uuid4().hex)
            self.storage.set_practice_phase(job["id"], job["resume"], json.dumps(metadata, ensure_ascii=False))
        for amr in {job["amr"] for job in jobs}:
            self.storage.clear_dock(amr)
            self.line.owners.pop(amr, None)
            self.line.report_times.pop(amr, None)
            self.line.reports.pop(amr, None)

    def clear_runtime(self):
        self.line.tool_runtime_until.clear()
        stockers = self.line.stockers
        stockers.slots = {}
        stockers.runtime_until = 0.0
        stockers.runtime_id = None
        stockers.verify_supported = False

    def reconcile(self, previous_scene_id, scene_id, previous_scene_stopped, inventory, edits, tools):
        """Explicit, paused operator reconciliation; never auto-replay uncertain physical work."""
        line = self.line
        if not line.paused() or not previous_scene_stopped:
            raise ValueError("라인 보류와 이전 장면 종료 확인이 필요합니다.")
        owner = self.owner()
        expected = owner["scene_id"] if owner else None
        if previous_scene_id != expected:
            raise ValueError("이전 장면 ID가 현재 기록과 다릅니다.")
        if owner and time() - owner["seen_at"] < 3.0:
            raise ValueError("이전 장면의 실행 임대가 아직 유효합니다. 종료 후 기다리세요.")
        if line.storage.jobs():
            raise ValueError("진행 중 AMR 작업을 먼저 대조·정리하세요.")
        if inventory != line.occupied():
            raise ValueError("대조 기준 재고가 현재 DB와 다릅니다.")
        pending = {r["id"]: r for r in line.stockers.pending().values()}
        if set(edits) != set(pending):
            raise ValueError("모든 대기 편집의 적용·미적용 결과를 명시하세요.")
        processes = line.tool_processes.load()
        if set(tools) != set(processes):
            raise ValueError("모든 진행 공정의 실제 배출 포트를 대조하세요.")
        with line.storage.transaction():
            for edit_id, result in edits.items():
                line.stockers.confirm(pending[edit_id], dict(id=edit_id, **result))
                self.storage.save_stock_result(edit_id, scene_id, result["ok"], result["reason"], replace=True)
            for name, observed in tools.items():
                record = processes[name]
                if (observed["cycle_id"] != record["cycle_id"] or observed["pod"] != record["pod"]
                        or observed["port"] not in line.picks(name, "can_pick")):
                    raise ValueError("공정과 실제 완료 Pod·배출 포트가 일치하지 않습니다.")
                # Operator physically recovered an interrupted process to its output, or verified an existing output.
                if record["phase"] == "awaiting_intake":
                    line.tool_processes.confirm(record, "intake", record["input_port"])
                    record = line.tool_processes.load()[name]
                line.tool_processes.confirm(record, "ejected", observed["port"])
            self.storage.clear_scene_claims()
            self.storage.clear_stock_restoration()
            self.storage.set_scene_owner(scene_id, 0)
            details = dict(previous_scene_id=previous_scene_id, scene_id=scene_id,
                           inventory=inventory, edits=edits, tools=tools)
            self.storage.add_scene_recovery(uuid4().hex, json.dumps(details, ensure_ascii=False))
        self.restore_candidate = None
        self.clear_runtime()
        return line.state()
