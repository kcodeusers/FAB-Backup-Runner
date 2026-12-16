"""Persist scene identity; expiry stops edits but never grants a second scene ownership."""
import json
from time import time
from uuid import uuid4


class SceneSession:
    lease_s = 2.0

    def __init__(self, line):
        self.line = line
        self.db = line.storage.connection
        self.restore_candidate = None

    def owner(self):
        row = self.db.execute("SELECT * FROM fleet_scene_owner WHERE id=1").fetchone()
        return dict(row) if row else None

    def check(self, scene_id, live=True):
        owner = self.owner()
        if not owner or owner["scene_id"] != scene_id:
            raise ValueError("현재 소유 Isaac 장면이 아닙니다. 운영자 대조·복구가 필요합니다.")
        if live and time() - owner["seen_at"] >= 3.0:
            raise ValueError("Isaac 장면 연결이 만료되었습니다. 먼저 같은 장면으로 폴링하세요.")

    def renew(self, scene_id):
        owner = self.owner()
        if owner and owner["scene_id"] != scene_id:
            raise ValueError("다른 Isaac 장면이 소유 중입니다. 자동 인계하지 않습니다.")
        if not owner and self.line.map_profile == "dual" and self.line.occupied():
            raise ValueError("DB에 저장된 재고가 있습니다. 새 Isaac 장면의 재고 복원을 승인하세요.")
        if not owner and (self.db.execute("SELECT 1 FROM fleet_stock_edits WHERE status='pending'").fetchone()
                or self.db.execute("SELECT 1 FROM fleet_tool_process WHERE phase!='awaiting_intake'").fetchone()):
            raise ValueError("기존 장면 작업이 있습니다. 운영자 대조·복구가 필요합니다.")
        self.db.execute("INSERT INTO fleet_scene_owner VALUES (1, ?, ?) "
                        "ON CONFLICT(id) DO UPDATE SET seen_at=excluded.seen_at", (scene_id, time()))

    def claim(self, kind, operation_id, scene_id):
        self.check(scene_id)
        self.db.execute("INSERT OR IGNORE INTO fleet_scene_claims VALUES (?, ?, ?)", (kind, operation_id, scene_id))
        row = self.db.execute("SELECT scene_id FROM fleet_scene_claims WHERE kind=? AND operation_id=?",
                              (kind, operation_id)).fetchone()
        if row[0] != scene_id:
            raise ValueError("다른 장면에 전달된 작업입니다. 운영자 대조가 필요합니다.")

    def operation(self, kind, operation_id, scene_id):
        self.check(scene_id)
        row = self.db.execute("SELECT scene_id FROM fleet_scene_claims WHERE kind=? AND operation_id=?",
                              (kind, operation_id)).fetchone()
        if row is None or row[0] != scene_id:
            raise ValueError("이 장면에 전달된 작업 결과가 아닙니다.")

    def restoration(self):
        return self.db.execute("SELECT * FROM fleet_stock_restore WHERE id=1").fetchone()

    def offer_restoration(self, scene_id, stock):
        if self.line.map_profile != "dual" or not stock or not stock.get("restore_capable"):
            return
        owner = self.owner()
        compatible = not self.line.station_signature or self.line.station_signature == stock.get("station_signature")
        if (owner and owner["scene_id"] != scene_id) or (not owner and self.line.occupied()):
            reason = ("새 Isaac 장면입니다. 관제에서 저장 재고 복원을 승인하세요." if compatible
                      else "관제와 Isaac의 복원용 정차표가 서로 다릅니다.")
            # Poll rejection happens before the caller opens its report transaction.
            with self.line.storage.transaction():
                self.db.execute("INSERT INTO fleet_stock_restore_hold VALUES (1, ?) "
                                "ON CONFLICT(id) DO UPDATE SET reason=excluded.reason "
                                "WHERE reason!=excluded.reason", (reason,))
            self.restore_candidate = scene_id, time(), stock["slots"], compatible
            raise ValueError(reason)
        if not compatible:
            raise ValueError("관제와 Isaac의 정차표가 서로 다릅니다.")

    def candidate(self):
        value = self.restore_candidate
        if value and time() - value[1] < 3.0:
            return value

    def idle_for_restore(self):
        line = self.line
        return not (line.storage.jobs() or line.stockers.pending() or line.tool_processes.load())

    def restore_status(self):
        record, owner, candidate = self.restoration(), self.owner(), self.candidate()
        previous = owner["scene_id"] if owner else None
        status = record["status"] if record else "idle"
        reason = record["reason"] if record else ""
        if candidate and candidate[0] != previous:
            return dict(status="awaiting_operator",
                        reason=reason if candidate[3] else "관제와 새 Isaac의 정차표가 서로 다릅니다.",
                        scene_id=candidate[0], previous_scene_id=previous,
                        blocked=self.restore_blocked(),
                        can_start=candidate[3] and self.line.paused() and self.idle_for_restore()
                        and (not owner or time() - owner["seen_at"] >= 3.0))
        hold = self.restoration_hold()
        if hold and status in {"idle", "applied"}:
            status, reason = "awaiting_operator", hold["reason"]
        return dict(status=status, reason=reason, can_start=False, blocked=self.restore_blocked())

    def restoration_hold(self):
        return self.db.execute("SELECT reason FROM fleet_stock_restore_hold WHERE id=1").fetchone()

    def restore_blocked(self):
        record = self.restoration()
        return bool((record and record["status"] != "applied") or self.restoration_hold())

    def restore_plan(self):
        line = self.line
        inventory = {(where["facility"], where["port"]): pod for pod, where in line.occupied().items()}
        plan = []
        for facility, info in line.facilities.items():
            if info["kind"] not in line.stockers.kinds:
                continue
            for port in line.picks(facility):
                station, arm_port = line.stockers.binding(facility, port)
                plan.append(dict(station=station, arm_port=arm_port,
                                 pod=inventory.pop((facility, port), None),
                                 processed=info["kind"] == "done_stocker"))
        if inventory:
            raise ValueError("DB에 현재 정차표의 스토커 칸에 대응하지 않는 Pod가 있습니다.")
        return plan

    def start_restoration(self, previous_scene_id, scene_id, previous_scene_stopped):
        line = self.line
        with line.storage.transaction():
            owner, candidate = self.owner(), self.candidate()
            previous = owner["scene_id"] if owner else None
            if not line.paused() or not previous_scene_stopped:
                raise ValueError("라인을 보류하고 이전 Isaac 장면 종료를 확인하세요.")
            if previous != previous_scene_id or not candidate or candidate[0] != scene_id:
                raise ValueError("복원할 장면 ID를 새로 확인하세요.")
            if not candidate[3]:
                raise ValueError("관제와 새 Isaac의 정차표를 동일하게 설정하세요.")
            if owner and time() - owner["seen_at"] < 3.0:
                raise ValueError("이전 장면 실행 임대가 아직 유효합니다.")
            if not self.idle_for_restore():
                raise ValueError("진행 중 운반·공정·재고 변경을 먼저 대조하세요.")
            plan = self.restore_plan()
            if any(not line.stockers.supported(candidate[2], slot["station"], slot["arm_port"]) for slot in plan):
                raise ValueError("DB 복원 대상 칸과 새 Isaac 장면의 작업 칸이 다릅니다.")
            self.db.execute("INSERT OR REPLACE INTO fleet_stock_restore VALUES (1, ?, ?, ?, NULL, 'pending', '')",
                            (uuid4().hex, scene_id, json.dumps(plan, ensure_ascii=False)))
            self.db.execute("DELETE FROM fleet_scene_claims")
            self.db.execute("INSERT OR REPLACE INTO fleet_scene_owner VALUES (1, ?, 0)", (scene_id,))
        self.restore_candidate = None
        self.clear_runtime()
        return line.state()

    def poll_restoration(self, stock, scene_id):
        """Return the same plan until a later physical frame confirms every configured stocker slot."""
        record = self.restoration()
        result = stock.get("restore_result") if stock else None
        if not record and result is None:
            return {}
        if not record or record["scene_id"] != scene_id:
            if result:
                raise ValueError("이 장면에 전달한 재고 복원 요청이 아닙니다.")
            return {}
        if not result:
            if record["status"] == "pending":
                return {"stock_restore": dict(id=record["request_id"], scene_id=scene_id,
                                              slots=json.loads(record["plan"]))}
            return {}
        if result["id"] != record["request_id"]:
            raise ValueError("재고 복원 요청 ID가 다릅니다.")
        receipt = json.dumps(result, sort_keys=True, ensure_ascii=False)
        if record["result"]:
            if record["result"] != receipt:
                raise ValueError("이전에 확인한 복원 결과와 다릅니다.")
        else:
            plan = json.loads(record["plan"])
            expected = {}
            for slot in plan:
                expected.setdefault(slot["station"], {})[slot["arm_port"]] = slot["pod"]
            reason = result["reason"]
            if not reason and (result["observed"] != expected or plan != self.restore_plan()
                    or any(not self.line.stockers.supported(stock["slots"], slot["station"], slot["arm_port"])
                           for slot in plan)):
                reason = "DB와 Isaac의 칸별 Pod ID 또는 점유 상태가 다릅니다."
            self.db.execute("UPDATE fleet_stock_restore SET result=?, status=?, reason=? WHERE id=1",
                            (receipt, "mismatch" if reason else "applied", reason))
            if not reason:
                self.db.execute("DELETE FROM fleet_stock_restore_hold")
                self.db.execute("DELETE FROM fleet_docks")
        return {"stock_restore_ack": result["id"]}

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
                self.db.execute("INSERT OR REPLACE INTO fleet_stock_results VALUES (?, ?, ?, ?)",
                                (edit_id, scene_id, int(result["ok"]), result["reason"]))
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
            self.db.execute("DELETE FROM fleet_scene_claims")
            self.db.execute("DELETE FROM fleet_stock_restore")
            self.db.execute("DELETE FROM fleet_stock_restore_hold")
            self.db.execute("INSERT INTO fleet_scene_owner VALUES (1, ?, 0) "
                            "ON CONFLICT(id) DO UPDATE SET scene_id=excluded.scene_id, seen_at=0", (scene_id,))
            self.db.execute("INSERT INTO fleet_scene_recovery VALUES (?, ?)",
                            (uuid4().hex, json.dumps(dict(previous_scene_id=previous_scene_id, scene_id=scene_id,
                                                         inventory=inventory, edits=edits, tools=tools), ensure_ascii=False)))
        self.restore_candidate = None
        self.clear_runtime()
        return line.state()
