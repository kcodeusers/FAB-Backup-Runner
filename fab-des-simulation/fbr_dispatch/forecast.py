"""장비 예상 완료 시각 → 미래 운반 작업 선등록 (예측 배차의 입력)."""
from __future__ import annotations

from dataclasses import dataclass

from .model import Job, JobKind, Priority


@dataclass
class ToolForecast:
    tool: str
    pod: str
    remaining: float            # 남은 처리 시간 (s)
    next_destination: str
    priority: Priority = Priority.NORMAL
    qtime_limit: float | None = None   # 완료 후 다음 공정 투입까지 허용 시간 (s)


def forecast_jobs(now: float, forecasts: list[ToolForecast], horizon: float) -> list[Job]:
    jobs = []
    for f in forecasts:
        if f.remaining > horizon:
            continue
        ready = now + f.remaining
        jobs.append(Job(
            id=f"fc-{f.pod}-{f.tool}", pod=f.pod, source=f.tool, destination=f.next_destination,
            ready_time=ready, priority=f.priority,
            qtime_deadline=None if f.qtime_limit is None else ready + f.qtime_limit,
            kind=JobKind.FORECAST, created_at=now,
        ))
    return jobs
