"""스토커 장면 편집의 예약과 확정 재고 반영."""
from time import monotonic, time
from uuid import uuid4


class StockerInventory:
    kinds = {"stocker", "done_stocker"}

    def __init__(self, line):
        self.line = line
        self.db = line.storage.connection
        self.slots = {}
        self.runtime_until = 0.0
        self.runtime_id = None
        self.verify_supported = False

    def active_slots(self):
        return self.slots if monotonic() < self.runtime_until else {}

    def pending(self):
        return {row["facility"]: dict(row) for row in self.db.execute(
            "SELECT * FROM fleet_stock_operations WHERE status='pending' ORDER BY created_at, sequence")}

    def recent(self):
        rows = [dict(row) for row in self.db.execute(
            "SELECT * FROM fleet_stock_operations ORDER BY created_at DESC, sequence DESC LIMIT 12")]
        for row in rows:
            try:
                row["binding_changed"] = self.binding(row["facility"], row["port"], row["action"] == "register") != (
                    row["station"], row["arm_port"])
            except ValueError:
                row["binding_changed"] = True
            owner = self.db.execute("SELECT scene_id FROM fleet_scene_claims WHERE kind='stock' AND operation_id=?", (row["id"],)).fetchone()
            row["scene_id"] = owner[0] if owner else None
        return rows

    def binding(self, facility, port, verify_only=False):
        info = self.line.facilities.get(facility, {})
        kind = info.get("kind")
        if kind in self.kinds:
            storage_path = info.get("stock_slots", {}).get(port)
            if storage_path:
                return facility, storage_path
            point = self.line.picks(facility).get(port)
        elif verify_only and kind == "process_tool":
            point = self.line.picks(facility, "can_drop").get(port)
        else:
            raise ValueError("미완·완료 스토커만 편집할 수 있습니다.")
        if point is None:
            raise ValueError("검증된 재고 칸을 선택하세요.")
        stop, pick = point
        return stop["arm_station"], pick["pick"]

    def editable_ports(self, facility):
        if self.line.facilities[facility]["kind"] not in self.kinds:
            return []
        active = self.active_slots()
        return [port for port in self.ports(facility)
                if self.supported(active, *self.binding(facility, port))]

    def ports(self, facility):
        return sorted(self.line.picks(facility).keys() | self.line.facilities[facility].get("stock_slots", {}).keys())

    @staticmethod
    def supported(slots, station, arm_port):
        return arm_port in slots.get(station, ())

    def submit(self, action, pod, facility, port):
        verify_only = action == "register"
        station, arm_port = self.binding(facility, port, verify_only)
        with self.line.storage.transaction():
            if self.line.scenes.restore_blocked():
                raise ValueError("Isaac 재고 복원과 대조를 먼저 완료하세요.")
            if verify_only and not self.verify_supported:
                raise ValueError("현재 Isaac 장면에는 Pod ID 확인 기능이 연결되지 않았습니다.")
            jobs = self.line.storage.jobs()
            if any(job["pod"] == pod for job in jobs):
                raise ValueError("예약됐거나 운반 중인 Pod는 편집할 수 없습니다.")
            if facility in self.line.active_reservations(jobs):
                raise ValueError("운반 작업이 예약한 스토커는 편집할 수 없습니다.")
            if verify_only and facility in self.line.docks():
                raise ValueError("AMR이 도킹 중인 설비는 재고 위치를 등록할 수 없습니다.")
            pending = self.pending()
            if facility in pending or any(edit["pod"] == pod for edit in pending.values()):
                raise ValueError("Isaac 확인을 기다리는 재고 변경이 있습니다.")
            where = {"facility": facility, "port": port}
            inventory = self.line.occupied()
            if action in {"add", "register"} and (pod in inventory or where in inventory.values()):
                raise ValueError("이미 등록된 Pod 또는 점유된 칸입니다.")
            if self.line.facilities[facility]["kind"] == "process_tool" and any(
                    item["facility"] == facility for item in inventory.values()):
                raise ValueError("이미 Pod가 있는 장비에는 추가 Pod를 등록할 수 없습니다.")
            if action == "remove" and inventory.get(pod) != where:
                raise ValueError("현재 재고에 해당 칸의 Pod가 없습니다.")
            if not self.supported(self.active_slots(), station, arm_port):
                raise ValueError("해당 칸을 편집할 수 있는 Isaac 장면이 연결되지 않았습니다.")
            request = (uuid4().hex, pod, facility, port, station, arm_port, time())
            if verify_only:
                self.db.execute(
                    "INSERT INTO fleet_stock_registrations (id, pod, facility, port, station, arm_port, created_at) "
                    "VALUES (?, ?, ?, ?, ?, ?, ?)", request)
            else:
                self.db.execute(
                    "INSERT INTO fleet_stock_edits (id, pod, facility, port, station, arm_port, created_at, action) "
                    "VALUES (?, ?, ?, ?, ?, ?, ?, ?)", (*request, action))

    def poll(self, scene_id, slots, result, verify_supported=False):
        self.line.scenes.check(scene_id)
        acknowledged = None
        if result:
            with self.line.storage.transaction():
                row = self.db.execute("SELECT * FROM fleet_stock_operations WHERE id=?", (result["id"],)).fetchone()
                if row is None:
                    raise ValueError("재고 변경 요청을 찾을 수 없습니다.")
                self.line.scenes.operation("stock", row["id"], scene_id)
                verify_only = row["action"] == "register"
                if verify_only and result["ok"] and result.get("observed_pod") != row["pod"]:
                    raise ValueError("Isaac이 확인한 Pod ID가 위치 등록 요청과 다릅니다.")
                saved = self.db.execute("SELECT * FROM fleet_stock_results WHERE edit_id=?", (row["id"],)).fetchone()
                if saved:
                    if (saved["scene_id"] != scene_id or bool(saved["ok"]) != result["ok"] or saved["reason"] != result["reason"]):
                        raise ValueError("최초 확정된 재고 편집 결과와 다릅니다. 장면 대조가 필요합니다.")
                else:
                    if row["status"] != "pending":
                        raise ValueError("결과 증거가 없는 종료된 편집입니다. 장면 대조가 필요합니다.")
                    if (not self.supported(slots, row["station"], row["arm_port"]) or
                            self.binding(row["facility"], row["port"], verify_only) != (row["station"], row["arm_port"])):
                        raise ValueError("편집 결과의 스토커 칸이 현재 정차표와 일치하지 않습니다.")
                    self.confirm(row, result)
                    self.db.execute("INSERT INTO fleet_stock_results VALUES (?, ?, ?, ?)",
                                    (row["id"], scene_id, int(result["ok"]), result["reason"]))
                acknowledged = row["id"]
        edit = None
        for row in self.pending().values():
            verify_only = row["action"] == "register"
            if verify_only and not verify_supported:
                continue
            try:
                valid = (self.supported(slots, row["station"], row["arm_port"]) and
                         self.binding(row["facility"], row["port"], verify_only) == (row["station"], row["arm_port"]))
            except ValueError:
                valid = False
            if valid:
                self.line.scenes.claim("stock", row["id"], scene_id)
                edit = dict(row, scene_id=scene_id)
                break
        return {"stock_edit": edit, "stock_ack": acknowledged}

    def confirm(self, row, result):
        verify_only = row["action"] == "register"
        if result["ok"]:
            pod, facility, port = (row[key] for key in ("pod", "facility", "port"))
            if verify_only and result.get("observed_pod") != pod:
                raise ValueError("확인된 Pod ID가 등록 요청과 다릅니다.")
            # 이 상태 변경과 편집 완료를 함께 커밋해야 응답이 유실돼도 같은 편집을 안전하게 재전송합니다.
            if row["action"] in {"add", "register"}:
                processed = int(self.line.facilities[facility]["kind"] == "done_stocker")
                self.db.execute("INSERT INTO pods VALUES (?, 0, ?) ON CONFLICT(id) "
                                "DO UPDATE SET location=0, processed=excluded.processed", (pod, processed))
                self.db.execute("INSERT INTO fleet_pods VALUES (?, ?, ?)", (pod, facility, port))
                if self.line.facilities[facility]["kind"] == "process_tool":
                    self.line.tool_processes.placed(facility, pod, port)
            else:
                changed = self.db.execute("DELETE FROM fleet_pods WHERE pod=? AND facility=? AND port=?",
                                          (pod, facility, port)).rowcount
                if changed != 1:
                    raise ValueError("Isaac 결과와 DB의 현재 재고 위치가 일치하지 않습니다.")
                self.line.storage.remove_pod(pod)
        table = "fleet_stock_registrations" if verify_only else "fleet_stock_edits"
        self.db.execute(f"UPDATE {table} SET status=?, reason=? WHERE id=?",
                        ("applied" if result["ok"] else "rejected", result["reason"], row["id"]))
