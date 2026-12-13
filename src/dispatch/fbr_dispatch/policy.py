"""모드 A(현재 방식) / 모드 C(제안) 진입점. 관제 서버와 DES가 같은 코드를 쓴다."""
from __future__ import annotations

from .congestion import CongestionPredictor
from .cost import CostModel, CostWeights
from .dispatcher import DispatchConfig, Dispatcher
from .layout import Layout
from .model import Assignment, JobStatus, OhtSignal, Plan, VehicleKind


class BaselineDispatcher(Dispatcher):
    """모드 A: OHT만, 요청이 생긴(ready) 작업을 FIFO로 가장 가까운 빈 OHT에 배정."""

    def plan(self, now: float, oht_signals: list[OhtSignal] | None = None) -> Plan:
        plan = Plan(now=now)
        busy = {j.vehicle for j in self.pool.jobs.values()
                if j.vehicle and j.status in (JobStatus.RESERVED, JobStatus.EN_ROUTE, JobStatus.CARRYING)}
        idle = [v for v in self.vehicles.values()
                if v.kind is VehicleKind.OHT and v.available and v.id not in busy and v.busy_until <= now]
        for j in sorted(self.pool.open_jobs(), key=lambda j: (j.ready_time, j.created_at)):
            if j.status is not JobStatus.PLANNED or j.ready_time > now or not idle:
                continue
            v = min(idle, key=lambda v: self.layout.rail_distance(v.position, j.source))
            idle.remove(v)
            est = self.cost.estimate(v, j, now, {})
            j.vehicle, j.status, j.depart_time = v.id, JobStatus.RESERVED, now
            j.pickup_eta, j.deliver_eta = est.pickup_eta, est.deliver_eta
            a = Assignment(j.id, v.id, now, est.pickup_eta, est.deliver_eta, 0.0)
            plan.assignments.append(a)
            plan.dispatch_now.append(a)
        return plan


def make_dispatcher(mode: str, layout: Layout, bay_segments: dict[str, set[str]] | None = None,
                    weights: CostWeights | None = None, config: DispatchConfig | None = None) -> Dispatcher:
    cost = CostModel(layout, weights)
    if mode.upper() == "A":
        return BaselineDispatcher(layout, cost, None, DispatchConfig(use_amr=False, use_forecast=False,
                                                                     use_staging=False))
    if mode.upper() == "C":
        segs = bay_segments or {bay: {bay, f"merge:{bay}"} for bay in set(layout.bay_of.values())}
        return Dispatcher(layout, cost, CongestionPredictor(segs), config or DispatchConfig())
    raise ValueError(f"unknown mode {mode}")
