"""Isaac Sim 1차 통합용 관제: 운반 요청 → 가장 알맞은 AMR 선택 → 단계 명령(MOVE/PICK/MOVE/PLACE) 송신.

배차 판단은 전체 팹과 같은 fbr_dispatch 엔진(헝가리안·핫 랏 우선·선점)을 그대로 쓴다.
여기서는 OHT가 없으므로 AMR만 후보이고, 이동 시간은 실습 섹터 지도의 정차 좌표로 계산한다.

ROS나 Isaac에 의존하지 않는다. send(Command)만 바꿔 끼우면 ROS 노드(ros_commander.py),
가짜 로봇 데모(demo.py), 테스트에서 같은 코드가 돈다.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Callable

from fbr_dispatch import Job, JobStatus, Priority, Vehicle, VehicleKind, make_dispatcher
from fbr_dispatch.dispatcher import DispatchConfig

from .practice_map import PracticeMap
from .protocol import CANCEL, DONE, FAILED, MOVE, PICK, PLACE, Command, Status


@dataclass
class RobotState:
    name: str
    pose: tuple[float, float, float]
    job: str | None = None
    steps: list[tuple] = field(default_factory=list)   # 남은 단계 (type, place/port)
    cmd: Command | None = None                          # 지금 수행 중인 명령
    slot: str | None = None
    wait_until: float = 0.0                             # 예약 배차: 포트 앞에서 FOUP 준비까지 대기
    rack: dict[str, str] = field(default_factory=dict)  # POD 칸 → FOUP
    online: bool = True


class Commander:
    def __init__(self, pmap: PracticeMap, robots: dict[str, tuple[float, float, float]],
                 send: Callable[[Command], None], log: Callable[[str], None] = print,
                 amr_speed: float = 0.8, handling: float = 30.0, lookahead: float = 45.0):
        self.map, self.send, self.log = pmap, send, log
        self.d = make_dispatcher("C", pmap.layout(amr_speed, handling),
                                 config=DispatchConfig(horizon=lookahead, use_forecast=False, use_staging=False))
        # lookahead: 예약 요청은 준비 시각 이 시간 전부터 배차 대상 (너무 일찍 AMR을 묶어 두지 않게)
        self.robots = {n: RobotState(n, p) for n, p in robots.items()}
        for n, p in robots.items():
            self.d.upsert_vehicle(Vehicle(n, VehicleKind.AMR, pmap.nearest_place(p[0], p[1])))
        self.foup_at = dict(pmap.foups)          # FOUP → 포트 (운반 중이면 없음)
        self.reserved: dict[str, str] = {}       # 포트 → job_id (로드포트 단독 예약)
        self.jobs_of_foup: dict[str, str] = {}
        self.n_job = self.n_cmd = 0
        self.need_plan = True
        self.history: list[dict] = []

    # ---- 운반 요청 ------------------------------------------------------------
    def request(self, foup: str, to: str, now: float, hot: bool = False, ready_in: float = 0.0) -> str:
        """foup 을 포트 to 로 옮겨 달라는 요청. ready_in 초 뒤에 꺼낼 수 있으면 예약 배차(미리 출발)."""
        if foup not in self.foup_at:
            raise ValueError(f"{foup}: 포트 위에 없는 FOUP (운반 중이거나 이름 오류)")
        if foup in self.jobs_of_foup:
            raise ValueError(f"{foup}: 이미 요청된 FOUP ({self.jobs_of_foup[foup]})")
        if to not in self.map.ports:
            raise ValueError(f"{to}: 없는 포트")
        if to in self.foup_at.values() or to in self.reserved:
            raise ValueError(f"{to}: 비어 있지 않거나 이미 예약된 포트")
        self.n_job += 1
        jid = f"job{self.n_job:03d}"
        src = self.foup_at[foup]
        self.d.add_job(Job(jid, foup, src, to, ready_time=now + ready_in,
                           priority=Priority.HOT if hot else Priority.NORMAL, created_at=now))
        self.reserved[to] = jid
        self.jobs_of_foup[foup] = jid
        self.need_plan = True
        self.log(f"[관제] 요청 {jid}: {foup} {src} → {to}{' (HOT)' if hot else ''}"
                 f"{f' {ready_in:.0f}s 뒤 준비' if ready_in else ''}")
        return jid

    # ---- 주기 실행 ------------------------------------------------------------
    def tick(self, now: float) -> None:
        for r in self.robots.values():
            v = self.d.vehicles[r.name]
            v.online = r.online
        for r in self.robots.values():
            if r.job and r.cmd is None and r.steps and now >= r.wait_until:
                self._next(r, now)
        plan = self.d.plan(now)
        for jid in plan.preempted:
            for r in self.robots.values():
                if r.job == jid:
                    self.log(f"[관제] {jid}: {r.name}에서 회수 (더 알맞은 배정이 생김)")
                    self._drop(r)
        for a in plan.dispatch_now:
            self._start(a.job_id, a.vehicle, now)
        self.need_plan = False

    def _start(self, jid: str, robot: str, now: float) -> None:
        r = self.robots[robot]
        job = self.d.pool.get(jid)
        if r.job and r.job != jid:
            old = self.d.pool.get(r.job)
            if old is not None and old.locked:
                return                      # 실은 상태면 바꾸지 않음 (엔진도 이 경우 배정 안 함)
            self.log(f"[관제] {robot}: {r.job} 대신 {jid} 먼저 (핫 랏 선점)")
        for other in self.robots.values():
            if other is not r and other.job == jid:
                self._drop(other)               # 같은 작업을 다른 AMR이 쥐고 있으면 회수
        free = [s for s in sorted(self.map.rack_slots) if s not in r.rack]
        if not free:
            return
        self.d.start(jid, now)
        r.job, r.slot = jid, free[0]
        r.steps = [(MOVE, self.map.stop_of(job.source)), (PICK, job.source),
                   (MOVE, self.map.stop_of(job.destination)), (PLACE, job.destination)]
        self.log(f"[관제] {jid} → {robot} 배정 ({job.pod}, {job.source} → {job.destination}, POD {r.slot})")
        self._next(r, now)

    def _next(self, r: RobotState, now: float) -> None:
        if not r.steps:
            r.cmd = None
            return
        kind, target = r.steps[0]
        job = self.d.pool.get(r.job)
        if kind == PICK and now < job.ready_time:
            r.cmd, r.wait_until = None, job.ready_time
            self.log(f"[관제] {r.name}: {target} 앞 도착, 장비 완료까지 {job.ready_time - now:.0f}s 대기 (예약 배차)")
            return
        r.steps.pop(0)
        self.n_cmd += 1
        prio = job.priority.name if job else "NORMAL"
        if kind == MOVE:
            x, y, yaw = self.map.pose(target)
            path = self.map.path(r.pose[:2], target)
            cmd = Command(f"c{self.n_cmd:04d}", r.name, MOVE, r.job, stop=target,
                          pose={"x": x, "y": y, "yaw": yaw}, path=[list(p) for p in path], priority=prio)
        else:
            if kind == PICK:
                self.d.picked_up(r.job, now)    # 집기 시작부터 잠금 (선점 금지)
            cmd = Command(f"c{self.n_cmd:04d}", r.name, kind, r.job, stop=self.map.stop_of(target),
                          port=target, port_xyz=self.map.ports[target]["xyz"], foup=job.pod, slot=r.slot,
                          priority=prio)
        r.cmd = cmd
        self.history.append({"t": now, "cmd": cmd})
        self.send(cmd)

    # ---- AMR 상태 수신 ---------------------------------------------------------
    def on_status(self, st: Status, now: float) -> None:
        r = self.robots.get(st.robot)
        if r is None:
            return
        r.pose = (st.x, st.y, st.yaw)
        v = self.d.vehicles[r.name]
        if r.job is None:
            v.position = self.map.nearest_place(st.x, st.y)
        if r.cmd is None or st.cmd_id != r.cmd.cmd_id or st.state not in (DONE, FAILED):
            return
        cmd = r.cmd
        if st.state == FAILED:
            self.log(f"[관제] {r.name} {cmd.type} 실패: {st.reason}")
            self._fail(r, now)
            return
        if cmd.type == PICK:
            self.foup_at.pop(cmd.foup, None)
            r.rack[cmd.slot] = cmd.foup
        elif cmd.type == PLACE:
            r.rack.pop(cmd.slot, None)
            self.foup_at[cmd.foup] = cmd.port
            self.reserved.pop(cmd.port, None)
            self.jobs_of_foup.pop(cmd.foup, None)
            self.d.complete(r.job, now)
            self.log(f"[관제] {r.job} 완료 ({r.name}, {cmd.foup} @ {cmd.port}) → 이 위치에서 다음 작업 찾기")
            r.job, r.slot = None, None
            self.need_plan = True
        self._next(r, now)

    def _fail(self, r: RobotState, now: float) -> None:
        job = self.d.pool.get(r.job) if r.job else None
        if job is not None and not job.locked:
            self.d.requeue(job.id, now)
            self.log(f"[관제] {job.id} 다시 대기열로 (다른 AMR이 받을 수 있음)")
        r.job, r.steps, r.cmd = (r.job if job is not None and job.locked else None), [], None
        self.need_plan = True

    def _drop(self, r: RobotState) -> None:
        """빈 차로 가던 AMR의 작업을 회수하고 그 자리에 세운다."""
        self.n_cmd += 1
        self.send(Command(f"c{self.n_cmd:04d}", r.name, CANCEL, r.job))
        r.wait_until = 0.0
        r.job, r.slot, r.steps, r.cmd = None, None, [], None
        self.need_plan = True

    def cancel_robot(self, robot: str, now: float) -> None:
        """AMR 하나를 멈춘다 (오프라인 처리). 빈 차로 가던 작업은 다른 AMR에게 넘어간다."""
        r = self.robots[robot]
        self.n_cmd += 1
        self.send(Command(f"c{self.n_cmd:04d}", robot, CANCEL))
        r.online = False
        self._fail(r, now)

    def snapshot(self) -> dict:
        return {
            "robots": {n: {"pose": r.pose, "job": r.job, "cmd": r.cmd.type if r.cmd else None,
                           "rack": r.rack, "online": r.online} for n, r in self.robots.items()},
            "waiting": [j.id for j in self.d.pool.open_jobs() if j.status is JobStatus.PLANNED],
        }
