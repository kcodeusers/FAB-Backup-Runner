"""app/backend 배차 서비스(Dispatch)에 붙는 어댑터.

backend는 장치당 작업 1개(jobs PK=device)만 저장하므로, 여기서는
- 지금 바로 출발할 배정(dispatch_now)만 backend에 넘기고
- 출발 전 예약(RESERVED)·예측 작업(FORECAST)은 엔진 안에만 들고 있는다.
  (예: 곧 끝날 핫 랏 장비가 있으면 그 차량을 예약해 두어 일반 작업에 안 뺏기게 함)

시간 단위: backend 모사 시간(초, 가속 전). now = monotonic() × speed.
"""
from __future__ import annotations

import os
from time import monotonic

from .cost import CostWeights
from .dispatcher import DispatchConfig
from .forecast import ToolForecast, forecast_jobs
from .layout import fab_nnfc_layout
from .model import Job, JobStatus, Priority, Vehicle, VehicleKind
from .policy import make_dispatcher


class BackendPolicy:
    def __init__(self, route, tools, robots, oht, tool_seconds, single_aisle=True, hot_pods=None):
        self.route, self.tools, self.robots, self.oht = route, tools, robots, oht
        self.tool_seconds = tool_seconds
        self.single_aisle = single_aisle
        self.hot_pods = set(hot_pods or [])
        self.d = make_dispatcher("C", fab_nnfc_layout(), weights=CostWeights(),
                                 config=DispatchConfig(horizon=120.0))
        for name in (*robots, oht):
            kind = VehicleKind.OHT if name == oht else VehicleKind.AMR
            self.d.upsert_vehicle(Vehicle(name, kind, position=route[0]))
        self.backend_jobs: dict[str, dict] = {}   # device -> 마지막으로 본 backend 작업

    @classmethod
    def from_env(cls, **kw):
        hot = [p for p in os.getenv("FAB_HOT_PODS", "").split(",") if p]
        return cls(hot_pods=hot, **kw)

    def mark_hot(self, pod_id: str, hot: bool = True):
        (self.hot_pods.add if hot else self.hot_pods.discard)(pod_id)

    # ------------------------------------------------------------------
    def choose(self, svc, jobs: dict, pods, candidates: dict) -> list[tuple[str, dict, int, float]]:
        """backend Dispatch.schedule_transport 안에서 호출.
        반환: [(device, pod_row, destination_index, base_seconds)]"""
        now = monotonic() * svc.speed
        self._sync_vehicles(svc, jobs, now)
        self._sync_jobs(svc, jobs, pods, candidates, now)
        plan = self.d.plan(now)
        out = []
        amr_busy = any(r in jobs for r in self.robots)
        by_id = {f"{pod['id']}@{self.route[pod['location']]}": (dest, pod) for dest, pod in candidates.items()}
        for a in plan.dispatch_now:
            if a.vehicle in jobs or a.job_id not in by_id or not svc.ready(a.vehicle):
                continue
            is_amr = a.vehicle in self.robots
            if is_amr and self.single_aisle and amr_busy:
                continue  # 현재 시연 규칙: 공용 통로에 AMR 1대
            dest, pod = by_id[a.job_id]
            self.d.start(a.job_id, now)
            self.d.picked_up(a.job_id, now)   # backend 작업은 출발=적재로 취급 (중간 선점 없음)
            out.append((a.vehicle, pod, dest, max(a.deliver_eta - now, 1.0)))
            amr_busy = amr_busy or is_amr
        return out

    def _sync_vehicles(self, svc, jobs, now):
        for name, v in self.d.vehicles.items():
            v.online = svc.online(name)
            v.fault = name in svc.faults()
            job = jobs.get(name)
            prev = self.backend_jobs.get(name)
            if prev and (job is None or job["id"] != prev["id"]):
                # backend에서 작업이 사라짐 = 완료 → 엔진에도 완료 반영 (다음 우선순위 재배정)
                jid = f"{prev['pod']}@{self.route[prev['source']]}"
                if jid in self.d.pool.jobs and self.d.pool.jobs[jid].status is JobStatus.CARRYING:
                    self.d.complete(jid, now)
                v.position = self.route[prev["destination"]]
            if job:
                v.busy_until = now + svc.remaining(job) * svc.speed
                v.busy_end_position = self.route[job["destination"]]
            else:
                v.busy_until, v.busy_end_position = min(v.busy_until, now), None
            self.backend_jobs[name] = dict(job) if job else None

    def _sync_jobs(self, svc, jobs, pods, candidates, now):
        # 1) 지금 집을 수 있는 운반 (backend가 계산한 후보: 도착지 자리·장비 상태 검증 완료)
        live = set()
        for dest, pod in candidates.items():
            src = self.route[pod["location"]]
            jid = f"{pod['id']}@{src}"
            live.add(jid)
            self.d.add_job(Job(jid, pod["id"], src, self.route[dest], ready_time=now,
                               priority=Priority.HOT if pod["id"] in self.hot_pods else Priority.NORMAL,
                               created_at=now))
        # 2) 가공 중인 장비의 완료 예정 → 예측 작업 (예약만, backend에는 아직 안 넘김)
        fcs = []
        for tool in self.tools:
            job = jobs.get(tool)
            if not job:
                continue
            nxt = self.route[job["source"] + 1]
            fcs.append(ToolForecast(tool, job["pod"], svc.remaining(job) * svc.speed, nxt,
                                    Priority.HOT if job["pod"] in self.hot_pods else Priority.NORMAL))
        for j in forecast_jobs(now, fcs, self.d.cfg.horizon):
            j.id = f"{j.pod}@{j.source}"
            live.add(j.id)
            self.d.add_job(j)
        # 3) 더 이상 후보가 아닌 열린 작업은 정리 (재고 편집·장애 등)
        for j in self.d.pool.open_jobs():
            if j.id not in live:
                self.d.cancel(j.id)
