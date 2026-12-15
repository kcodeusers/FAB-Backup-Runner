"""장비 인수·배출 확인을 기록합니다. 시각만으로 공정을 완료하지 않습니다."""
from uuid import uuid4


class ToolProcesses:
    def __init__(self, storage):
        self.connection = storage.connection

    def load(self):
        return {row["facility"]: dict(row) for row in self.connection.execute("SELECT * FROM fleet_tool_process")}

    def placed(self, facility, pod, port):
        self.connection.execute(
            "INSERT INTO fleet_tool_process (facility, pod, cycle_id, phase, input_port) "
            "VALUES (?, ?, ?, 'awaiting_intake', ?)", (facility, pod, uuid4().hex, port))

    def consume(self, facility, pod):
        self.connection.execute("DELETE FROM fleet_tool_process WHERE facility=? AND pod=?", (facility, pod))

    def received(self, facility, cycle_id, pod, event, port):
        row = self.connection.execute("SELECT * FROM fleet_tool_events WHERE cycle_id=? AND event=?", (cycle_id, event)).fetchone()
        if row is None:
            return False
        if (row["facility"], row["pod"], row["port"]) != (facility, pod, port):
            raise ValueError("이미 수락한 공정 이벤트와 내용이 다릅니다.")
        return True

    def confirm(self, record, event, port):
        facility, pod, cycle = record["facility"], record["pod"], record["cycle_id"]
        if self.received(facility, cycle, pod, event, port):
            return
        if event == "intake":
            if port != record["input_port"]:
                raise ValueError("장비가 보고한 투입 포트가 운반 기록과 다릅니다.")
            if record["phase"] == "processing":
                self.connection.execute("INSERT INTO fleet_tool_events VALUES (?, ?, ?, ?, ?)", (cycle, event, facility, pod, port))
                return  # 응답을 받지 못한 장비가 같은 인수 신호를 다시 보낼 수 있습니다.
            if record["phase"] != "awaiting_intake":
                raise ValueError("현재 공정은 인수 대기 상태가 아닙니다.")
            self.connection.execute(
                "UPDATE fleet_tool_process SET phase='processing' WHERE cycle_id=?", (cycle,))
        elif event == "ejected":
            if record["phase"] == "awaiting_pickup" and record["output_port"] == port:
                self.connection.execute("INSERT INTO fleet_tool_events VALUES (?, ?, ?, ?, ?)", (cycle, event, facility, pod, port))
                return
            if record["phase"] != "processing":
                raise ValueError("인수가 확인된 작업 중 Pod만 배출 처리할 수 있습니다.")
            self.connection.execute("UPDATE fleet_pods SET port=? WHERE pod=? AND facility=?", (port, pod, facility))
            self.connection.execute(
                "UPDATE fleet_tool_process SET phase='awaiting_pickup', output_port=? WHERE cycle_id=?", (port, cycle))
        else:
            raise ValueError("지원하지 않는 공정 이벤트입니다.")

        self.connection.execute("INSERT INTO fleet_tool_events VALUES (?, ?, ?, ?, ?)",
                                (cycle, event, facility, pod, port))
