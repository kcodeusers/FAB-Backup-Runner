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
                if (v.kind is VehicleKind.OHT or self.cfg.use_amr) and v.available and v.id not in busy
                and v.busy_until <= now]
        for j in sorted(self.pool.open_jobs(), key=lambda j: (j.ready_time, j.created_at)):
            if j.status is not JobStatus.PLANNED or j.ready_time > now or not idle:
                continue
            oht_ok = self.cfg.oht_job_ok is None or self.cfg.oht_job_ok(j)
            if self.cfg.use_amr:
                # 모드 B: OHT·AMR 둘 다 쓰지만 단순 규칙 — FIFO, 집으러 가는 시간이 가장 짧은 빈 차 (예측·정체·핫 랏·예약 없음)
                ok = [v for v in idle if (v.kind is VehicleKind.OHT and oht_ok) or
                      (v.kind is VehicleKind.AMR and (self.cfg.amr_job_ok is None or self.cfg.amr_job_ok(j)))]
                if not ok:
                    continue
                v = min(ok, key=lambda v: self.cost.estimate(v, j, now, {}).pickup_eta)
            else:
                if not oht_ok:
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
                                                                     use_staging=False,
                                                                     oht_job_ok=config.oht_job_ok if config else None))
    if mode.upper() == "S":
        # 강한 기준선 (실제 OCS 수준): OHT만, 이동 시간 기반 롤링 최적 배정(헝가리안)·핫 랏 우선·빈 차 재배정.
        # 우리 관제에서 빠지는 것: 예측 배차(장비 완료 전 출발), OHT 신호 기반 정체 예측, AMR
        cfg = DispatchConfig(use_amr=False, use_forecast=False, use_staging=False,
                             oht_job_ok=config.oht_job_ok if config else None)
        return Dispatcher(layout, cost, None, cfg)
    if mode.upper() == "B":
        ok = config.amr_job_ok if config else None
        return BaselineDispatcher(layout, cost, None, DispatchConfig(use_amr=True, use_forecast=False,
                                                                     use_staging=False, amr_job_ok=ok,
                                                                     oht_job_ok=config.oht_job_ok if config else None))
    if mode.upper() == "C":
        segs = bay_segments or {bay: {bay, f"merge:{bay}"} for bay in set(layout.bay_of.values())}
        return Dispatcher(layout, cost, CongestionPredictor(segs), config or DispatchConfig())
    raise ValueError(f"unknown mode {mode}")
