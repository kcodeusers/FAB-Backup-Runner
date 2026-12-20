"""배차 엔진이 쓰는 데이터 구조. ROS·DB에 의존하지 않는다."""
from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum, IntEnum


class Priority(IntEnum):
    # 숫자가 작을수록 먼저 처리한다.
    HOT = 0
    NORMAL = 1


class JobKind(str, Enum):
    IMMEDIATE = "IMMEDIATE"  # 지금 집을 수 있는 운반
    RESERVED = "RESERVED"    # 사용자가 시각을 지정한 예약 운반
    FORECAST = "FORECAST"    # 장비 예상 완료 시각으로 미리 등록한 운반


class JobStatus(str, Enum):
    PLANNED = "PLANNED"      # 차량 미정
    RESERVED = "RESERVED"    # 차량·출발 시각 예약, 아직 출발 전 (재배차 가능)
    EN_ROUTE = "EN_ROUTE"    # 빈 차로 픽업지 이동 중 (핫 랏만 선점 가능)
    CARRYING = "CARRYING"    # Pod를 실음 (고정)
    DONE = "DONE"
    CANCELED = "CANCELED"


class VehicleKind(str, Enum):
    AMR = "AMR"
    OHT = "OHT"


@dataclass
class Job:
    id: str
    pod: str
    source: str
    destination: str
    ready_time: float
    priority: Priority = Priority.NORMAL
    qtime_deadline: float | None = None
    kind: JobKind = JobKind.IMMEDIATE
    created_at: float = 0.0
    status: JobStatus = JobStatus.PLANNED
    vehicle: str | None = None
    depart_time: float | None = None
    pickup_eta: float | None = None
    deliver_eta: float | None = None
    pinned: bool = False     # 관제가 특정 차량 순회(AMR 다중 적재)에 묶은 작업: 롤링 재최적화에서 제외

    @property
    def locked(self) -> bool:
        return self.status in (JobStatus.CARRYING, JobStatus.DONE, JobStatus.CANCELED)

    @property
    def open(self) -> bool:
        return self.status in (JobStatus.PLANNED, JobStatus.RESERVED, JobStatus.EN_ROUTE)


@dataclass
class Vehicle:
    id: str
    kind: VehicleKind
    position: str
    online: bool = True
    fault: bool = False
    # 실은 작업이 끝나는 시각과 위치. 비어 있으면 지금, 현재 위치에서 빈다.
    busy_until: float = 0.0
    busy_end_position: str | None = None
    staging_target: str | None = None

    @property
    def available(self) -> bool:
        return self.online and not self.fault


@dataclass
class OhtSignal:
    """OCS가 주는 OHT 신호를 단순화한 것."""
    vehicle: str
    segment: str            # 현재 레일 구간 ID
    state: str = "MOVING"   # IDLE / MOVING / QUEUED / HOISTING / STOPPED
    cell: int | None = None # 레일 셀 위치 (실시간 위치 신호)
    until: float = 0.0      # HOISTING/STOPPED가 끝날 예상 시각
    offset: float | None = None  # 실측 레일 엣지 시작점에서 거리 (m)


@dataclass
class Assignment:
    job_id: str
    vehicle: str
    depart_time: float
    pickup_eta: float
    deliver_eta: float
    cost: float


@dataclass
class StagingMove:
    vehicle: str
    target: str
    reason: str


@dataclass
class Plan:
    now: float
    assignments: list[Assignment] = field(default_factory=list)
    # 지금 출발해야 하는 배정 (depart_time <= now)
    dispatch_now: list[Assignment] = field(default_factory=list)
    preempted: list[str] = field(default_factory=list)       # 핫 랏에 밀려 되돌린 작업
    released: list[str] = field(default_factory=list)        # 예약이 풀려 PLANNED로 돌아간 작업
    staging: list[StagingMove] = field(default_factory=list)
    bay_risk: dict[str, float] = field(default_factory=dict)
