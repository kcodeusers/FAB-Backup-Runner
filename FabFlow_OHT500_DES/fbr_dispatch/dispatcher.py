"""롤링 배차 엔진.

매 주기 또는 이벤트(새 작업, 완료, 핫 랏, OHT 정지)마다 plan()을 부른다.
- 출발 전 예약(RESERVED)은 매번 다시 최적화, 바꿔치기 떨림은 switch_threshold로 막음
- 빈 차로 가는 중(EN_ROUTE)인 일반 작업은 핫 랏만 선점 가능
- Pod를 실은 작업(CARRYING)은 고정, 그 차량은 '곧 빌 차'로 다음 작업을 미리 받음
- 남는 AMR은 정체 위험 베이의 대기 지점으로 선배치
"""
from __future__ import annotations

from dataclasses import dataclass

from .congestion import CongestionPredictor
from .cost import CostModel
from .hungarian import linear_sum_assignment
from .layout import Layout
from .model import (Assignment, Job, JobStatus, OhtSignal, Plan, Priority, StagingMove,
                    Vehicle, VehicleKind)

BIG = 1e9


@dataclass
class DispatchConfig:
    horizon: float = 120.0          # 이 시간 안에 집을 수 있는 작업만 본다 (s)
    switch_threshold: float = 15.0  # 기존 예약을 바꾸려면 이만큼 비용이 줄어야 함
    enroute_stickiness: float = 1e6 # 일반 작업끼리는 EN_ROUTE를 사실상 바꾸지 않음
    staging_risk: float = 0.5       # 이 위험도 이상이면 선배치
    staging_max_per_bay: int = 1
    max_candidates: int | None = None   # 작업마다 빠른 차량 K대만 비용 계산 (대형 팹용)
    amr_stations: set | None = None     # AMR이 갈 수 있는 스테이션 (None = 전부)
    amr_job_ok: object = None           # (job) -> bool, AMR이 맡을 수 있는 작업 (예: 근거리만). None = 전부
    oht_job_ok: object = None           # (job) -> bool, OHT가 맡을 수 있는 작업 (예: 레일 구간 차단 베이 제외). None = 전부
    defer_cost: float = 5e5         # 이번 주기에 배정하지 않는 비용 (아주 크게 = 가능하면 배정)
    use_amr: bool = True
    use_forecast: bool = True
    use_staging: bool = True


class JobPool:
    """열린 작업·적재 중 작업은 jobs, 끝난 작업은 closed로 옮겨 배차 계산을 가볍게 유지."""

    def __init__(self):
        self.jobs: dict[str, Job] = {}
        self.closed: dict[str, Job] = {}

    def get(self, job_id: str) -> Job | None:
        return self.jobs.get(job_id) or self.closed.get(job_id)

    def close(self, job_id: str) -> None:
        j = self.jobs.pop(job_id, None)
        if j:
            self.closed[job_id] = j

    def add(self, job: Job) -> Job:
        if job.id in self.closed:
            return self.closed[job.id]
        old = self.jobs.get(job.id)
        if old and old.open:
            # 예측 작업이 갱신되면 ready_time만 고친다 (배정은 유지)
            old.ready_time, old.qtime_deadline, old.priority = job.ready_time, job.qtime_deadline, job.priority
            return old
        if old is None or not old.open:
            self.jobs[job.id] = job
        return self.jobs[job.id]

    def open_jobs(self) -> list[Job]:
        return [j for j in self.jobs.values() if j.open]

    def ordered(self, now: float, layout: Layout) -> list[Job]:
        """핫 랏 → Q-time 여유 → 병목 장비 → 오래 기다린 순."""
        def key(j: Job):
            slack = (j.qtime_deadline - now) if j.qtime_deadline is not None else float("inf")
            bott = 0 if (j.source in layout.bottleneck or j.destination in layout.bottleneck) else 1
            return (int(j.priority), slack, bott, j.ready_time, j.created_at)
        return sorted(self.open_jobs(), key=key)


class Dispatcher:
    def __init__(self, layout: Layout, cost: CostModel, congestion: CongestionPredictor | None = None,
                 config: DispatchConfig | None = None):
        self.layout = layout
        self.cost = cost
        self.congestion = congestion
        self.cfg = config or DispatchConfig()
        self.pool = JobPool()
        self.vehicles: dict[str, Vehicle] = {}

    # ---- 이벤트 ---------------------------------------------------------------
    def upsert_vehicle(self, v: Vehicle) -> None:
        self.vehicles[v.id] = v

    def add_job(self, job: Job) -> Job:
        return self.pool.add(job)

    def start(self, job_id: str, now: float) -> None:
        """차량이 실제로 출발 (빈 차)."""
        job = self.pool.jobs[job_id]
        job.status = JobStatus.EN_ROUTE
        if job.vehicle in self.vehicles:
            self.vehicles[job.vehicle].staging_target = None

    def picked_up(self, job_id: str, now: float) -> None:
        """Pod 적재 완료 → 고정. 차량은 deliver_eta에 목적지에서 빈다."""
        j = self.pool.jobs[job_id]
        j.status = JobStatus.CARRYING
        v = self.vehicles[j.vehicle]
        v.position = j.source
        v.busy_until = j.deliver_eta or now
        v.busy_end_position = j.destination

    def complete(self, job_id: str, now: float) -> None:
        """운반 완료: 작업을 풀에서 빼고 차량을 '지금 그 위치의 빈 차'로 되돌린다.
        같은 Pod의 다른 열린 작업(예: OHT 요청과 AMR 작업 중복)은 취소한다."""
        j = self.pool.jobs[job_id]
        j.status = JobStatus.DONE
        v = self.vehicles.get(j.vehicle)
        if v:
            v.position, v.busy_until, v.busy_end_position, v.staging_target = j.destination, now, None, None
        self.pool.close(job_id)
        for other in self.pool.open_jobs():
            if other.pod == j.pod and other.source == j.source:
                other.status = JobStatus.CANCELED
                self.pool.close(other.id)

    def requeue(self, job_id: str, ready_time: float) -> None:
        """도착지 포트가 아직 안 비어 픽업을 미룬다. 차량은 풀려서 다른 일을 받는다."""
        j = self.pool.jobs[job_id]
        j.status, j.vehicle, j.ready_time = JobStatus.PLANNED, None, ready_time

    def cancel(self, job_id: str) -> None:
        self.pool.jobs[job_id].status = JobStatus.CANCELED
        self.pool.close(job_id)

    # ---- 배차 -----------------------------------------------------------------
    def plan(self, now: float, oht_signals: list[OhtSignal] | None = None) -> Plan:
        plan = Plan(now=now)
        jobs = [j for j in self.pool.ordered(now, self.layout)
                if j.ready_time <= now + self.cfg.horizon and not j.pinned]
        demand: dict[str, int] = {}
        for j in jobs:
            bay = self.layout.bay_of.get(j.source, "")
            demand[bay] = demand.get(bay, 0) + 1
        rail = getattr(self.layout, "rail", None)
        if rail is not None and oht_signals is not None and hasattr(rail, "set_blocker_signals"):
            rail.set_blocker_signals(now, oht_signals)
        elif rail is not None and oht_signals is not None and hasattr(rail, "set_blockers"):
            # 실시간 OHT 위치·상태 → 레일 위 정차 지점. ETA_OHT가 그 뒤 대기까지 포함하게 된다
            rail.set_blockers(now, {s.cell: s.until for s in oht_signals
                                    if s.cell is not None and s.state in ("HOISTING", "STOPPED")})
        if self.congestion:
            risk, mult = self.congestion.predict(oht_signals or [], demand)
        else:
            risk, mult = {}, {}
        plan.bay_risk = risk

        vehicles = [v for v in self.vehicles.values() if v.available
                    and (self.cfg.use_amr or v.kind is VehicleKind.OHT)]
        # 실은 작업(CARRYING)은 그대로. 그 차량은 busy_until 이후 후보.
        # Pod를 실은 차량은 완료 보고 전까지 비지 않는다. 예상 완료 시각을 넘긴(도착지 막힘 등)
        # 차량은 언제 빌지 모르므로 다음 작업 후보에서 뺀다 → 다른 차량이 대신 받는다.
        carrying = {j.vehicle for j in self.pool.jobs.values() if j.status is JobStatus.CARRYING}
        vehicles = [v for v in vehicles if not (v.id in carrying and v.busy_until <= now)]
        if not jobs or not vehicles:
            for j in jobs:
                if j.status is JobStatus.RESERVED:
                    j.status, j.vehicle = JobStatus.PLANNED, None
                    plan.released.append(j.id)
            self._stage(plan, now, set())
            return plan
        hot_present = any(j.priority is Priority.HOT for j in jobs)
        enroute_normal = {j.vehicle for j in self.pool.jobs.values()
                          if j.status is JobStatus.EN_ROUTE and j.priority is not Priority.HOT}
        cost = [[BIG] * (len(vehicles) + len(jobs)) for _ in jobs]
        ests = {}
        for r, j in enumerate(jobs):
            cols = range(len(vehicles))
            if self.cfg.max_candidates:
                excluded = enroute_normal - {j.vehicle} if j.priority is not Priority.HOT else set()
                cols = self._candidates(j, vehicles, now, excluded)
            for c in cols:
                v = vehicles[c]
                if not self._eligible(v, j):
                    continue
                if j.status is JobStatus.EN_ROUTE and j.vehicle != v.id and not hot_present:
                    continue  # 일반 작업끼리는 이미 출발한 차를 빼앗지 않음
                if j.vehicle != v.id and v.id in enroute_normal and j.priority is not Priority.HOT:
                    continue  # 출발한 차는 핫 랏만 가로챌 수 있음
                est = self.cost.estimate(v, j, now, mult)
                cc = self.cost.cost(v, j, est, now)
                if j.vehicle == v.id:
                    if j.status is JobStatus.EN_ROUTE:
                        cc -= self.cfg.switch_threshold if hot_present else self.cfg.enroute_stickiness
                    elif j.status is JobStatus.RESERVED:
                        cc -= self.cfg.switch_threshold
                cost[r][c] = cc
                ests[(r, c)] = est
            # 더미 열: 이번 주기 미배정. 핫 랏일수록, 이미 늦은 작업일수록 미루기 비싸다
            w_prio = self.cost.w.priority[j.priority]
            cost[r][len(vehicles) + r] = w_prio * (self.cfg.defer_cost + max(0.0, now - j.ready_time))

        pairs = linear_sum_assignment(cost)
        if hot_present and enroute_normal:
            # 일반 작업의 재배차는 기존 차량을 실제로 핫 랏에 내주는 경우만 허용한다.
            takeovers = {r: c for r, c in pairs if jobs[r].priority is Priority.HOT and (r, c) in ests
                         and vehicles[c].id in enroute_normal and ests[r, c].depart <= now}
            taken_by_hot = {vehicles[c].id for c in takeovers.values()}
            changed = False
            for r, j in enumerate(jobs):
                if r in takeovers:
                    c = takeovers[r]
                    cc = cost[r][c]
                    cost[r] = [BIG] * len(cost[r])
                    cost[r][c] = cc
                    changed = True
                elif j.priority is Priority.HOT:
                    for c, v in enumerate(vehicles):
                        if v.id in enroute_normal and cost[r][c] < BIG:
                            cost[r][c] = BIG
                            changed = True
                elif j.status is JobStatus.EN_ROUTE and j.vehicle not in taken_by_hot:
                    for c, v in enumerate(vehicles):
                        if v.id != j.vehicle and cost[r][c] < BIG:
                            cost[r][c] = BIG
                            changed = True
                        elif v.id == j.vehicle and cost[r][c] < BIG:
                            cost[r][c] -= self.cfg.enroute_stickiness - self.cfg.switch_threshold
                            changed = True
            if changed:
                pairs = linear_sum_assignment(cost)
        taken: set[str] = set()
        for r, c in pairs:
            j = jobs[r]
            prev_vehicle, prev_status = j.vehicle, j.status
            if c >= len(vehicles) or cost[r][c] >= BIG:
                # 이번 주기 미배정: 예약은 풀고, 빈 차로 가던 작업은 선점된 것
                if prev_status is JobStatus.RESERVED:
                    plan.released.append(j.id)
                elif prev_status is JobStatus.EN_ROUTE:
                    plan.preempted.append(j.id)
                j.status, j.vehicle = JobStatus.PLANNED, None
                continue
            v = vehicles[c]
            est = ests[(r, c)]
            j.vehicle, j.depart_time = v.id, est.depart
            j.pickup_eta, j.deliver_eta = est.pickup_eta, est.deliver_eta
            a = Assignment(j.id, v.id, est.depart, est.pickup_eta, est.deliver_eta, cost[r][c])
            plan.assignments.append(a)
            taken.add(v.id)
            if prev_status is JobStatus.EN_ROUTE and prev_vehicle == v.id:
                continue  # 이미 출발, 그대로 진행
            if prev_status is JobStatus.EN_ROUTE:
                plan.preempted.append(j.id)
            j.status = JobStatus.RESERVED
            if est.depart <= now and v.busy_until <= now and v.id not in carrying:
                plan.dispatch_now.append(a)
        self._stage(plan, now, taken)
        return plan

    def _eligible(self, v: Vehicle, j: Job) -> bool:
        if v.kind is not VehicleKind.AMR:
            return self.cfg.oht_job_ok is None or self.cfg.oht_job_ok(j)
        allowed = self.cfg.amr_stations
        if allowed is not None and not (j.source in allowed and j.destination in allowed):
            return False
        return self.cfg.amr_job_ok is None or self.cfg.amr_job_ok(j)

    def _candidates(self, j: Job, vehicles: list[Vehicle], now: float, excluded: set[str]) -> list[int]:
        """픽업지까지 빨리 갈 수 있는 차량 K대 (+ 지금 배정된 차량)."""
        lay = self.layout

        def quick(v: Vehicle) -> float:
            origin = v.busy_end_position or v.position
            travel = lay.amr_travel(origin, j.source) if v.kind is VehicleKind.AMR \
                else lay.oht_travel(origin, j.source)
            return max(0.0, v.busy_until - now) + travel

        fast = getattr(lay, "oht_candidates", None)
        if fast is not None:
            keep = fast(j, vehicles, now, self.cfg.max_candidates, excluded=excluded) \
                if self.cfg.oht_job_ok is None or self.cfg.oht_job_ok(j) else []   # 대형 팹: 벡터 계산
        else:
            idx = [c for c, v in enumerate(vehicles) if v.id not in excluded and self._eligible(v, j)
                   and v.kind is VehicleKind.OHT]
            idx.sort(key=lambda c: quick(vehicles[c]))
            keep = idx[: self.cfg.max_candidates]
        # AMR는 대수가 적으므로 갈 수 있으면 항상 후보 (OHT와 직접 비교)
        keep += [c for c, v in enumerate(vehicles) if v.id not in excluded and v.kind is VehicleKind.AMR
                 and self._eligible(v, j)]
        if j.vehicle:
            keep += [c for c, v in enumerate(vehicles) if v.id == j.vehicle and c not in keep]
        return keep

    def _stage(self, plan: Plan, now: float, taken: set[str]) -> None:
        """작업 없는 AMR을 정체 위험 베이 대기 지점으로 미리 보낸다."""
        if not self.cfg.use_staging or not self.cfg.use_amr:
            return
        busy = {j.vehicle for j in self.pool.open_jobs() if j.vehicle} | \
               {j.vehicle for j in self.pool.jobs.values() if j.status is JobStatus.CARRYING}
        idle = [v for v in self.vehicles.values()
                if v.kind is VehicleKind.AMR and v.available and v.id not in busy | taken and v.busy_until <= now]
        staged: dict[str, int] = {}
        for v in self.vehicles.values():
            if v.staging_target and v.available and v.id not in busy | taken:
                staged[v.staging_target] = staged.get(v.staging_target, 0) + 1
        for bay, r in sorted(plan.bay_risk.items(), key=lambda kv: -kv[1]):
            if r < self.cfg.staging_risk:
                break
            target = self.layout.nearest_staging(bay)
            if target not in self.layout.staging:
                continue  # 이 베이엔 AMR 대기 지점 없음
            while staged.get(target, 0) < self.cfg.staging_max_per_bay and idle:
                idle.sort(key=lambda v: self.layout.amr_travel(v.position, target))
                v = idle.pop(0)
                if v.staging_target == target or v.position == target:
                    staged[target] = staged.get(target, 0) + 1
                    continue
                v.staging_target = target
                staged[target] = staged.get(target, 0) + 1
                plan.staging.append(StagingMove(v.id, target, f"{bay} 정체 위험 {r:.2f}"))
