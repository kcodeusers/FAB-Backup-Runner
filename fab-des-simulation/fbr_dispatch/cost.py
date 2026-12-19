"""ETA_OHT / ETA_AMR와 배차 비용 함수."""
from __future__ import annotations

from dataclasses import dataclass, field

from .layout import Layout
from .model import Job, Priority, Vehicle, VehicleKind


@dataclass
class CostWeights:
    priority: dict[Priority, float] = field(default_factory=lambda: {Priority.HOT: 10.0, Priority.NORMAL: 1.0})
    qtime: float = 5.0             # Q-time 초과 1초당 (우선순위 가중치에 곱해짐)
    bottleneck: float = 1.5        # 병목 장비가 픽업·도착지면 지연 가중
    empty_travel: float = 0.1      # 빈 주행 1초당
    hold: float = 0.05             # 차량을 미리 잡아 두는 1초당 기회비용
    amr_backup: float = 10.0       # AMR은 보조 수단: 비슷하면 OHT를 쓰게 하는 바이어스 (s)
    service: float = 0.0           # 집은 뒤 하역까지 걸리는 시간 1초당 (느린 차량이 맡으면 손해, 0 = 픽업 지연만 비교)
    arrival_margin: float = 5.0    # 완료 시각보다 이만큼 먼저 도착하게 출발 (s)


@dataclass
class Estimate:
    start: float          # 차량이 실제로 움직이기 시작하는 시각
    depart: float         # 예약 출발 시각 (늦게 출발해 대기 최소화)
    pickup_eta: float
    deliver_eta: float
    empty_travel: float
    lateness: float
    qtime_over: float


class CostModel:
    def __init__(self, layout: Layout, weights: CostWeights | None = None):
        self.layout = layout
        self.w = weights or CostWeights()

    def estimate(self, v: Vehicle, job: Job, now: float, bay_mult: dict[str, float]) -> Estimate:
        lay = self.layout
        start = max(now, v.busy_until)
        origin = v.busy_end_position or v.position
        if v.kind is VehicleKind.AMR:
            to_pickup = lay.amr_travel(origin, job.source)
            # 실은 FOUP 수를 반영하는 레이아웃(realfab FABMOVER)이면 1개 실은 채 이동 시간
            loaded = lay.amr_travel(job.source, job.destination, 1) if getattr(lay, "amr_load_aware", False) \
                else lay.amr_travel(job.source, job.destination)
            handle = lay.amr_handling
        else:
            m_src = bay_mult.get(lay.bay_of.get(job.source, ""), 1.0)
            m_dst = bay_mult.get(lay.bay_of.get(job.destination, ""), 1.0)
            to_pickup = lay.oht_travel(origin, job.source, m_src)
            loaded = lay.oht_travel(job.source, job.destination, m_dst)
            handle = lay.oht_hoist
        depart = max(start, job.ready_time - self.w.arrival_margin - to_pickup)
        pickup_eta = depart + to_pickup
        pickup_done = max(pickup_eta, job.ready_time) + handle
        deliver = pickup_done + loaded + handle
        q_over = 0.0 if job.qtime_deadline is None else max(0.0, deliver - job.qtime_deadline)
        return Estimate(start, depart, pickup_eta, deliver, to_pickup,
                        max(0.0, pickup_eta - job.ready_time), q_over)

    def cost(self, v: Vehicle, job: Job, est: Estimate, now: float) -> float:
        w = self.w
        prio = w.priority[job.priority]
        late = est.lateness
        if job.source in self.layout.bottleneck or job.destination in self.layout.bottleneck:
            late *= w.bottleneck
        c = prio * (late + w.qtime * est.qtime_over)
        c += w.empty_travel * est.empty_travel
        c += w.hold * max(0.0, est.depart - now)
        if w.service:
            # ETA_OHT vs ETA_AMR를 하역 시각까지 비교: 집은 뒤 하역까지(작업·실은 채 이동) 시간
            c += prio * w.service * max(0.0, est.deliver_eta - max(est.pickup_eta, job.ready_time))
        if v.kind is VehicleKind.AMR:
            c += w.amr_backup
        # 핫 랏일수록, 오래 기다린 작업일수록 먼저 배정되도록 기본 대기 비용을 깔아 둔다
        return c
