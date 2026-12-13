"""모드 A vs C 비교용 시간 진행형 팹 시뮬레이터 (1 s 스텝).

라인: 스토커 → Tool1 → Tool2 → Tool3 → 출하. 장비마다 투입 버퍼 1칸, 처리 1대, 배출 버퍼 1칸.
배출 버퍼가 차 있으면 처리 끝난 Pod가 장비 안에 남아 장비가 멈춘다(=완료 Pod 대기 → 공회전).
배차 결정은 fbr_dispatch가 하고, 시뮬레이터는 '실제' 이동 시간(정체·잡음 포함)으로 실행만 한다.

랜덤 고도화: 시드마다 차량 초기 위치, 장비 처리 시간(±10%), 핫 랏, 베이 배경 OHT 교통, OHT 정지 사건이 바뀐다.
"""
from __future__ import annotations

import random
import zlib
from dataclasses import dataclass, field

from fbr_dispatch import (Job, JobKind, JobStatus, OhtSignal, Priority, Vehicle, VehicleKind,
                          default_layout, fab_nnfc_layout, make_dispatcher)
from fbr_dispatch.rail import RailNetwork
from sim.rail_sim import RailSim

_NET = None


def rail_network():
    global _NET
    if _NET is None:
        _NET = RailNetwork()
    return _NET

STAGES = ["stocker", "tool_1", "tool_2", "tool_3", "shipping"]
TOOL_TIME = {"tool_1": 240.0, "tool_2": 360.0, "tool_3": 180.0}


@dataclass
class SimConfig:
    seed: int = 0
    mode: str = "C"
    pods: int = 16
    n_oht: int = 2
    n_amr: int = 2
    hot_ratio: float = 0.15
    hot_qtime: float = 240.0       # 핫 랏: 장비 완료 → 다음 장비 도착 허용 시간 (s, 시뮬 설정값)
    traffic_level: float = 1.0     # 배경 OHT 교통 강도 배율
    oht_stop: bool = True          # 시뮬 중 OHT 1대 5분 정지 사건
    plan_every: float = 2.0
    rail: bool = True              # True: USD 레일 그래프 셀 점유 OHT / False: 단순 루프 + 배율
    max_time: float = 6 * 3600.0


@dataclass
class Pod:
    id: str
    hot: bool
    stage: int = 0
    where: str = "stocker"         # 'stocker' / 'in:tool_x' / 'proc:tool_x' / 'out:tool_x' / 'veh:<id>' / 'shipping'
    done_at: float | None = None   # 현재 장비 처리 완료 시각
    released: float = 0.0
    shipped: float | None = None
    waits: list[float] = field(default_factory=list)


@dataclass
class Tool:
    name: str
    inbuf: str | None = None
    proc: str | None = None
    proc_end: float = 0.0
    outbuf: str | None = None
    idle: float = 0.0


class FabSim:
    def __init__(self, cfg: SimConfig):
        self.cfg = cfg
        self.rng = random.Random(cfg.seed)
        if cfg.rail:
            self.layout = fab_nnfc_layout()
            self.layout.rail = rail_network()
            segs = {z: {z, f"merge:{z}"} for z in ("cmos", "logistics")}
            self.d = make_dispatcher(cfg.mode, self.layout, bay_segments=segs)
        else:
            self.layout = default_layout()
            self.d = make_dispatcher(cfg.mode, self.layout)
        self.t = 0.0
        self.tools = {n: Tool(n) for n in TOOL_TIME}
        self.pods = [Pod(f"pod_{i:02d}", self.rng.random() < cfg.hot_ratio) for i in range(cfg.pods)]
        # 핫 랏은 스토커에서 먼저 나가게 앞쪽에 섞음
        self.stocker = [p.id for p in sorted(self.pods, key=lambda p: (not p.hot, p.id))]
        self.pod = {p.id: p for p in self.pods}
        self.tool_time = {(p.id, t): TOOL_TIME[t] * self.rng.uniform(0.9, 1.1) for p in self.pods for t in TOOL_TIME}
        self._traffic_timeline()
        stations = list(self.layout.stations)
        self.vstate: dict[str, dict] = {}
        self.rail = None
        if cfg.rail:
            n_bg = min(22, round(11 * cfg.traffic_level))
            stop = None
            if cfg.oht_stop:
                start = self.rng.uniform(600, 2400)
                stop = (start, start + 300)
            self.rail = RailSim(self.layout.rail, random.Random(cfg.seed + 7),
                                [f"oht_{i+1}" for i in range(cfg.n_oht)], n_bg, stop)
        for i in range(cfg.n_oht):
            vid = f"oht_{i+1}"
            pos = f"cell:{self.rail.cell(vid)}" if self.rail else self.rng.choice(stations)
            self._add_vehicle(Vehicle(vid, VehicleKind.OHT, pos))
        for i in range(cfg.n_amr):
            self._add_vehicle(Vehicle(f"amr_{i+1}", VehicleKind.AMR, self.rng.choice(stations)))
        self.qtime_violations = 0
        self.amr_jobs = self.oht_jobs = 0
        self.staging_moves = 0
        self.transport_wait = 0.0      # Pod가 나갈 수 있는데(도착지도 빔) 차량이 없어 기다린 초
        self.done_by = {"AMR": 0, "OHT": 0}

    # ---- 환경 랜덤 ------------------------------------------------------------
    def _traffic_timeline(self):
        """베이별 배경 OHT (다른 라인 차량) 상태를 60 s 단위로 미리 생성."""
        self.traffic = {}
        for bay in ("bay_a", "bay_b"):
            seq, level = [], 1
            for _ in range(int(self.cfg.max_time // 60) + 2):
                level = max(0, min(5, level + self.rng.choice((-1, 0, 0, 1))))
                n = int(round(level * self.cfg.traffic_level))
                hoisting = sum(self.rng.random() < 0.3 for _ in range(n))
                seq.append((n - hoisting, hoisting))
            self.traffic[bay] = seq
        self.stop_event = None
        if self.cfg.oht_stop:
            start = self.rng.uniform(600, 2400)
            self.stop_event = (self.rng.choice(("bay_a", "bay_b")), start, start + 300)

    def signals(self) -> list[OhtSignal]:
        if self.rail:
            return self.rail.signals()
        idx = int(self.t // 60)
        out = []
        for bay, seq in self.traffic.items():
            moving, hoisting = seq[idx]
            out += [OhtSignal(f"bg_{bay}_m{i}", bay, "MOVING") for i in range(moving)]
            out += [OhtSignal(f"bg_{bay}_h{i}", bay, "HOISTING") for i in range(hoisting)]
        if self.stop_event and self.stop_event[1] <= self.t < self.stop_event[2]:
            out.append(OhtSignal("bg_stop", self.stop_event[0], "STOPPED"))
        for vid, st in self.vstate.items():
            if vid.startswith("oht") and st["phase"] in ("pick", "drop"):
                bay = self.layout.bay_of.get(st["at"], "")
                out.append(OhtSignal(vid, bay, "HOISTING"))
        return out

    def true_multiplier(self, bay: str) -> float:
        idx = int(self.t // 60)
        moving, hoisting = self.traffic[bay][idx]
        m = 1.0 + 0.15 * moving + 0.35 * hoisting
        if self.stop_event and self.stop_event[0] == bay and self.stop_event[1] <= self.t < self.stop_event[2]:
            m += 2.5
        return m

    def noise(self, *key) -> float:
        h = zlib.crc32(repr((self.cfg.seed,) + key).encode())
        return random.Random(h).uniform(0.9, 1.15)

    # ---- 차량 실행 -------------------------------------------------------------
    def _add_vehicle(self, v: Vehicle):
        self.d.upsert_vehicle(v)
        self.vstate[v.id] = {"phase": "idle", "job": None, "until": 0.0, "at": v.position, "target": None}

    def travel_time(self, vid: str, a: str, b: str, leg: str, job_id: str) -> float:
        lay = self.layout
        if vid.startswith("amr"):
            base = lay.amr_travel(a, b)
        else:
            bay = lay.bay_of.get(b, "bay_a")
            base = lay.oht_travel(a, b, self.true_multiplier(bay))
        return base * self.noise(job_id, leg, vid)

    def handling(self, vid: str) -> float:
        return self.layout.amr_handling if vid.startswith("amr") else self.layout.oht_hoist

    def dispatch(self, a):
        st = self.vstate[a.vehicle]
        if st["phase"] in ("pick", "to_drop", "drop"):
            raise RuntimeError(f"{a.vehicle} is carrying {st['job']} but got {a.job_id}")
        # 선점(빈 차 이동 중)이면 이전 작업을 버리고 마지막 지점에서 새로 출발
        job = self.d.pool.jobs[a.job_id]
        self.d.start(a.job_id, self.t)
        if self.rail and a.vehicle.startswith("oht"):
            self.rail.set_target(a.vehicle, self.layout.rail.cell_of(job.source),
                                 job.priority is Priority.HOT)
            st.update(job=a.job_id, phase="to_pick", target=None, until=self.t)
        else:
            st.update(job=a.job_id, phase="to_pick", target=None,
                      until=self.t + self.travel_time(a.vehicle, st["at"], job.source, "pick", a.job_id))
        if a.vehicle.startswith("amr"):
            self.amr_jobs += 1
        else:
            self.oht_jobs += 1

    def stage(self, mv):
        st = self.vstate[mv.vehicle]
        if st["phase"] != "idle":
            return
        self.staging_moves += 1
        st.update(phase="to_stage", target=mv.target,
                  until=self.t + self.layout.amr_travel(st["at"], mv.target) * self.noise(mv.vehicle, self.t))

    def step_vehicle(self, vid: str):
        st = self.vstate[vid]
        v = self.d.vehicles[vid]
        on_rail = self.rail is not None and vid.startswith("oht")
        if on_rail:
            v.position = f"cell:{self.rail.cell(vid)}"
        if st["phase"] == "idle" or self.t < st["until"]:
            return
        if on_rail and st["phase"] in ("to_pick", "to_drop") and not self.rail.at_target(vid):
            return  # 레일 위 이동 중
        job = self.d.pool.jobs.get(st["job"]) if st["job"] else None
        if st["phase"] == "to_stage":
            st.update(phase="idle", at=st["target"])
            v.position = st["target"]
            return
        if job is None or job.status in (JobStatus.CANCELED, JobStatus.DONE) or job.vehicle != vid:
            # 선점돼 작업을 잃음 → 현재 지점에서 대기
            st.update(phase="idle", job=None)
            if on_rail:
                self.rail.clear(vid)
            else:
                v.position = st["at"]
            return
        pod = self.pod[job.pod]
        if st["phase"] == "to_pick":
            st["at"] = job.source
            if not on_rail:
                v.position = job.source
            if not self._pickable(pod, job.source):
                return  # 아직 Pod가 안 나옴: 포트 앞 대기
            if not self._droppable(job.destination):
                # 도착지 투입 자리가 안 비었으면 싣지 않는다 (실어 놓고 막히면 교착)
                self.d.requeue(job.id, self.t + 20.0)
                st.update(phase="idle", job=None)
                if on_rail:
                    self.rail.clear(vid)
                self.need_plan = True
                return
            # 집기 시작 = 작업 고정 (이후 선점 불가)
            self.d.picked_up(job.id, self.t)
            st.update(phase="pick", until=self.t + self.handling(vid))
            if on_rail:
                self.rail.hold(vid, st["until"])
        elif st["phase"] == "pick":
            self._take(pod, job.source, vid)
            if on_rail:
                self.rail.set_target(vid, self.layout.rail.cell_of(job.destination), pod.hot)
                st.update(phase="to_drop", until=self.t)
            else:
                st.update(phase="to_drop",
                          until=self.t + self.travel_time(vid, job.source, job.destination, "drop", job.id))
        elif st["phase"] == "to_drop":
            st["at"] = job.destination
            if not self._droppable(job.destination):
                return  # 투입 버퍼가 차 있음: 대기
            st.update(phase="drop", until=self.t + self.handling(vid))
            if on_rail:
                self.rail.hold(vid, st["until"])
        elif st["phase"] == "drop":
            self._put(pod, job.destination)
            if pod.hot and job.qtime_deadline is not None and self.t > job.qtime_deadline:
                self.qtime_violations += 1
            self.d.complete(job.id, self.t)
            self.done_by["AMR" if vid.startswith("amr") else "OHT"] += 1
            st.update(phase="idle", job=None)
            if on_rail:
                self.rail.clear(vid)
            self.need_plan = True

    # ---- 라인 ----------------------------------------------------------------
    def _pickable(self, pod: Pod, src: str) -> bool:
        if src == "stocker":
            return pod.where == "stocker"
        return pod.where == f"out:{src}"

    def _droppable(self, dst: str) -> bool:
        return dst == "shipping" or self.tools[dst].inbuf is None

    def _take(self, pod: Pod, src: str, vid: str):
        if src == "stocker":
            self.stocker.remove(pod.id)
            pod.released = self.t
        else:
            self.tools[src].outbuf = None
            pod.waits.append(self.t - pod.done_at)
        pod.where = f"veh:{vid}"

    def _put(self, pod: Pod, dst: str):
        pod.stage = STAGES.index(dst)
        if dst == "shipping":
            pod.where, pod.shipped = "shipping", self.t
        else:
            self.tools[dst].inbuf = pod.id
            pod.where = f"in:{dst}"

    def step_tools(self):
        for name, tool in self.tools.items():
            if tool.proc and self.t >= tool.proc_end and tool.outbuf is None:
                tool.outbuf = tool.proc
                p = self.pod[tool.proc]
                p.where = f"out:{name}"
                tool.proc = None
                self.need_plan = True
            if tool.proc is None and tool.inbuf:
                pid = tool.inbuf
                tool.inbuf, tool.proc = None, pid
                tool.proc_end = self.t + self.tool_time[(pid, name)]
                self.pod[pid].where, self.pod[pid].done_at = f"proc:{name}", tool.proc_end
            if tool.outbuf:
                dst = STAGES[STAGES.index(name) + 1]
                served = any(st["job"] == f"{tool.outbuf}@{name}" and st["phase"] in ("to_pick", "pick")
                             and st["at"] == name and self.t >= st["until"] - 1e-9 or
                             (st["job"] == f"{tool.outbuf}@{name}" and st["phase"] == "pick")
                             for st in self.vstate.values())
                if self._droppable(dst) and not served:
                    self.transport_wait += 1.0
            busy = tool.proc is not None and self.t < tool.proc_end
            if not busy:
                tool.idle += 1.0

    def register_jobs(self):
        """모드 A: 꺼낼 수 있는 Pod가 생기면 요청. 모드 C: 처리 완료 예정까지 미리 등록."""
        horizon = self.d.cfg.horizon if self.cfg.mode == "C" else 0.0
        open_dest = {j.destination for j in self.d.pool.open_jobs()} | \
                    {j.destination for j in self.d.pool.jobs.values() if j.status is JobStatus.CARRYING}
        known = {j.pod + "@" + j.source for j in self.d.pool.jobs.values() if j.status is not JobStatus.CANCELED}
        # 장비 → 다음 단계
        for name, tool in self.tools.items():
            dst = STAGES[STAGES.index(name) + 1]
            for pid, ready in ((tool.outbuf, self.t), (tool.proc, tool.proc_end)):
                if not pid or pid + "@" + name in known:
                    continue
                if ready - self.t > horizon:
                    continue
                if dst != "shipping" and dst in open_dest:
                    continue
                if dst != "shipping":
                    open_dest.add(dst)
                self._new_job(pid, name, dst, max(ready, self._dest_free(dst)))
        # 스토커 → Tool1: Tool1 투입 버퍼가 비었(을 예정이)면
        if self.stocker and "tool_1" not in open_dest:
            free_at = self._dest_free("tool_1")
            if free_at - self.t <= horizon:
                pid = self.stocker[0]
                if pid + "@stocker" not in known:
                    self._new_job(pid, "stocker", "tool_1", free_at)

    def _dest_free(self, dst: str) -> float:
        if dst == "shipping":
            return self.t
        tool = self.tools[dst]
        if tool.inbuf is None:
            return self.t
        return max(self.t, tool.proc_end if tool.proc else self.t)

    def _new_job(self, pid: str, src: str, dst: str, ready: float):
        pod = self.pod[pid]
        hot = pod.hot
        self.d.add_job(Job(
            id=f"{pid}@{src}", pod=pid, source=src, destination=dst, ready_time=ready,
            priority=Priority.HOT if hot else Priority.NORMAL,
            qtime_deadline=(ready + self.cfg.hot_qtime) if hot and src != "stocker" else None,
            kind=JobKind.FORECAST if ready > self.t else JobKind.IMMEDIATE, created_at=self.t))
        self.need_plan = True

    # ---- 실행 ----------------------------------------------------------------
    def run(self) -> dict:
        next_plan = 0.0
        self.need_plan = True
        while self.t < self.cfg.max_time and any(p.shipped is None for p in self.pods):
            self.step_tools()
            self.register_jobs()
            if self.need_plan or self.t >= next_plan:
                plan = self.d.plan(self.t, self.signals())
                for a in plan.dispatch_now:
                    self.dispatch(a)
                for mv in plan.staging:
                    self.stage(mv)
                self.need_plan = False
                next_plan = self.t + self.cfg.plan_every
            if self.rail:
                self.rail.step(self.t)
            for vid in list(self.vstate):
                self.step_vehicle(vid)
            self.t += 1.0
        return self.kpis()

    def kpis(self) -> dict:
        shipped = [p for p in self.pods if p.shipped is not None]
        waits = [w for p in self.pods for w in p.waits]
        ct = lambda ps: sum(p.shipped - p.released for p in ps) / len(ps) if ps else float("nan")
        hot = [p for p in shipped if p.hot]
        normal = [p for p in shipped if not p.hot]
        makespan = max((p.shipped for p in shipped), default=self.t)
        return {
            "seed": self.cfg.seed, "mode": self.cfg.mode, "shipped": len(shipped),
            "makespan_s": makespan,
            "throughput_pph": len(shipped) / makespan * 3600 if makespan else 0,
            "avg_done_pod_wait_s": sum(waits) / len(waits) if waits else 0.0,
            "tool_idle_s": sum(t.idle for t in self.tools.values()),
            "bottleneck_idle_s": self.tools["tool_2"].idle,
            "hot_cycle_s": ct(hot), "normal_cycle_s": ct(normal),
            "qtime_violations": self.qtime_violations,
            "transport_wait_s": self.transport_wait,
            "amr_done": self.done_by["AMR"], "oht_done": self.done_by["OHT"],
            "redispatches": self.amr_jobs + self.oht_jobs - sum(self.done_by.values()), "staging_moves": self.staging_moves,
        }


def run(seed=0, mode="C", **kw) -> dict:
    return FabSim(SimConfig(seed=seed, mode=mode, **kw)).run()
