"""관제 ↔ AMR 메시지 (Isaac Sim 1차 통합 전용).

ROS 2 토픽은 새 메시지 타입 없이 std_msgs/String 에 JSON을 담는다 (fab_interfaces 수정 불필요).

  /fabflow/amr_cmd           관제 → AMR    Command  (robot 필드로 대상 지정)
  /fabflow/amr_status        AMR → 관제    Status   (5 Hz 위치 + 명령 끝날 때 DONE/FAILED)
  /fabflow/transport_request 사람/백엔드 → 관제   {"foup": "E0_L0_0", "to": "DOX10.LP0", "hot": false}

명령 종류
  MOVE    정차 위치로 이동      stop, pose{x,y,yaw}, path[[x,y],...]
  PICK    포트 → 로봇 POD 칸   port, port_xyz, foup, slot
  PLACE   로봇 POD 칸 → 포트   port, port_xyz, foup, slot
  CANCEL  지금 명령 중단 후 그 자리 대기
"""
from __future__ import annotations

import json
from dataclasses import asdict, dataclass, field

MOVE, PICK, PLACE, CANCEL = "MOVE", "PICK", "PLACE", "CANCEL"
IDLE, MOVING, PICKING, PLACING, DONE, FAILED = "IDLE", "MOVING", "PICKING", "PLACING", "DONE", "FAILED"

TOPIC_CMD = "/fabflow/amr_cmd"
TOPIC_STATUS = "/fabflow/amr_status"
TOPIC_REQUEST = "/fabflow/transport_request"


@dataclass
class Command:
    cmd_id: str
    robot: str
    type: str
    job_id: str | None = None
    stop: str | None = None
    pose: dict | None = None
    path: list | None = None
    port: str | None = None
    port_xyz: list | None = None
    foup: str | None = None
    slot: str | None = None
    priority: str = "NORMAL"
    payload_kg: float | None = None      # MOVE: 실은 무게(kg). 없으면 POD 에 실린 FOUP 유무로 판단

    def to_json(self) -> str:
        return json.dumps({k: v for k, v in asdict(self).items() if v is not None}, ensure_ascii=False)

    @staticmethod
    def from_json(s: str) -> "Command":
        return Command(**json.loads(s))


@dataclass
class Status:
    robot: str
    state: str                  # IDLE / MOVING / PICKING / PLACING / DONE / FAILED
    x: float
    y: float
    yaw: float
    t: float
    cmd_id: str | None = None
    progress: float = 0.0
    rack: dict = field(default_factory=dict)   # {"S1": "E0_L0_0", ...}
    reason: str | None = None
    nav: dict | None = None     # 회피 주행 켠 경우: {"state","plan","yield_to","obstacles","estops","replans","plan_ms"}

    def to_json(self) -> str:
        return json.dumps(asdict(self), ensure_ascii=False)

    @staticmethod
    def from_json(s: str) -> "Status":
        return Status(**json.loads(s))
