"""Persist scene identity; expiry stops edits but never grants a second scene ownership."""
import json
from time import time
from uuid import uuid4


class SceneSession:
    lease_s = 2.0

    def __init__(self, line):
        self.line = line
        self.db = line.storage.connection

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
            self.db.execute("INSERT INTO fleet_scene_owner VALUES (1, ?, 0) "
                            "ON CONFLICT(id) DO UPDATE SET scene_id=excluded.scene_id, seen_at=0", (scene_id,))
            self.db.execute("INSERT INTO fleet_scene_recovery VALUES (?, ?)",
                            (uuid4().hex, json.dumps(dict(previous_scene_id=previous_scene_id, scene_id=scene_id,
                                                         inventory=inventory, edits=edits, tools=tools), ensure_ascii=False)))
        line.tool_runtime_until.clear()
        line.stockers.slots = {}; line.stockers.runtime_until = 0.; line.stockers.runtime_id = None
        return line.state()
