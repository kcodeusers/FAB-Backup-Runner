"""장비 인수·배출 확인을 기록합니다. 시각만으로 공정을 완료하지 않습니다."""
from uuid import uuid4


class ToolProcesses:
    def __init__(self, storage):
        self.storage = storage

    def load(self):
        return {row["facility"]: dict(row) for row in self.storage.tool_processes()}

    def placed(self, facility, pod, port):
        self.storage.add_tool_process(facility, pod, uuid4().hex, port)

    def consume(self, facility, pod):
        self.storage.remove_tool_process(facility, pod)

    def received(self, facility, cycle_id, pod, event, port):
        row = self.storage.tool_event(cycle_id, event)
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
            if record["phase"] == "awaiting_intake":
                self.storage.set_tool_phase(cycle, "processing")
            elif record["phase"] != "processing":
                raise ValueError("현재 공정은 인수 대기 상태가 아닙니다.")
        elif event == "ejected":
            if record["phase"] == "processing":
                self.storage.move_tool_pod(pod, facility, port)
                self.storage.set_tool_phase(cycle, "awaiting_pickup", port)
            elif record["phase"] != "awaiting_pickup" or record["output_port"] != port:
                raise ValueError("인수가 확인된 작업 중 Pod만 배출 처리할 수 있습니다.")
        else:
            raise ValueError("지원하지 않는 공정 이벤트입니다.")
        self.storage.add_tool_event(cycle, event, facility, pod, port)
