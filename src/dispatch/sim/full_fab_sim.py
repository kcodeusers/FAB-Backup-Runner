"""10베이 전체 팹 이산 시뮬 (장비 100대, OHT 120대, 지상 AMR은 AMR 베이 주변만).

- 레이아웃: sim/fab_layout.py → data/fab_full.json (인터베이 2트랙 + 베이별 일방통행 루프)
- OHT: 2.5 m 셀 점유, 직선 5 m/s·곡선 2.5 m/s, 적재·하역 25 s (Systems 2026)
- 공정: 재진입 흐름 depo → photo → etch → metrology → diffusion → cmp → (반복), CONWIP 250랏
- 장비: 투입 포트 1칸 + 처리 1 + 배출 포트 1칸. 다음 장비가 꽉 차면 그 공정 베이 스토커로
- 핫 랏: 5%, 장비 완료 → 다음 위치 하역까지 Q-time 15분 (시뮬 설정값)
- 모드 A: OHT만, 요청 생기면 가장 가까운 빈 OHT (FIFO)
- 모드 C: OHT + AMR, 예측 선등록·핫 랏 우선·정체 위험·헝가리안 롤링 배차·완료 후 재배정

같은 시드면 장비 처리 시간·핫 랏·초기 배치·고장 시각이 같다.
"""
from __future__ import annotations

import json
import random
import statistics
from dataclasses import dataclass
from pathlib import Path

from fbr_dispatch import (Job, JobKind, JobStatus, Priority, Vehicle, VehicleKind,
                          layout_from_fab, make_dispatcher)
from fbr_dispatch.congestion import CongestionWeights
from fbr_dispatch.dispatcher import DispatchConfig
from fbr_dispatch.rail import RailNetwork
from sim.rail_sim import RailSim

DATA = Path(__file__).resolve().parents[1] / "data" / "fab_full.json"
ROUTE = ["depo", "photo", "etch", "metrology", "diffusion", "cmp"]
# 팹 환경: full = 논문 수치 10베이 참고 팹, nnfc = 팀 3D 팹(fab_nnfc.usd) 그대로 (tools/build_nnfc_fab.py)
FABS = {
    "full": {"path": DATA, "route": ROUTE, "n_oht": 60, "n_amr": 6},
    # NNFC 장면에 CMP 장비는 1대뿐이라 흐름에서 뺌 (넣으면 1대가 팹 전체를 막음)
    "nnfc": {"path": DATA.parent / "fab_nnfc.json",
             "route": ["clean", "depo", "photo", "etch", "diffusion", "metrology"], "n_oht": 24, "n_amr": 4,
             "lots": 150},
}
# 랏 1개 처리 시간 (분). 장비당 0.5~1.5 랏/시간 범위 (Mackulak & Savory, IEEE TSM)
PROC_MIN = {"photo": (40, 60), "etch": (40, 70), "depo": (50, 90), "diffusion": (60, 110),
            "cmp": (40, 60), "metrology": (15, 30), "clean": (20, 40)}

_NETS = {}


def net(fab: str = "full"):
    if fab not in _NETS:
        _NETS[fab] = RailNetwork(FABS[fab]["path"], cell_length=2.5, speed=5.0, curve_speed=2.5)
    return _NETS[fab]


@dataclass
class FullConfig:
    seed: int = 0
    mode: str = "C"
    fab: str = "full"              # "full" (논문 10베이) / "nnfc" (팀 3D 팹 그대로)
    n_oht: int | None = None       # None = 팹 기본값 (full 60: 120대는 1,052 m 레일에서 교착 / nnfc 24: USD 차량 수)
    n_amr: int | None = None       # None = 팹 기본값 (full 6 / nnfc 4)
    amr_bays: tuple | None = None  # None = 팹 전체. 특정 베이로 제한하려면 ("N00", "N01")
    lots: int | None = None        # CONWIP 랏 수 (None = 팹 기본: full 250, nnfc 150 ≈ 장비당 1.5)
    hot_ratio: float = 0.05
    qtime: float = 900.0
    warmup: float = 1800.0
    duration: float = 3 * 3600.0
    plan_every: float = 5.0
    oht_breakdowns: int = 2       # 측정 구간 중 OHT 고장 정차 (5분) 횟수


class Lot:
    __slots__ = ("id", "hot", "step", "where", "ready", "req_time")

    def __init__(self, i, hot, step):
        self.id, self.hot, self.step = f"lot{i:03d}", hot, step
        self.where = None
        self.ready = 0.0
        self.req_time = None


class Tool:
    __slots__ = ("name", "type", "bay", "inp", "proc", "end", "out", "reserved", "starve", "block", "busy")

    def __init__(self, name, typ, bay):
        self.name, self.type, self.bay = name, typ, bay
        self.inp = self.proc = self.out = None
        self.end = 0.0
        self.reserved = False   # 투입 포트로 오는 운반이 있음
        self.starve = self.block = self.busy = 0.0


class FullFabSim:
    def __init__(self, cfg: FullConfig):
        fab = FABS[cfg.fab]
        if cfg.lots is None:
            cfg.lots = fab.get("lots", 250)
        cfg.n_oht = fab["n_oht"] if cfg.n_oht is None else cfg.n_oht
        cfg.n_amr = fab["n_amr"] if cfg.n_amr is None else cfg.n_amr
        self.cfg = cfg
        self.route = fab["route"]
        self.rng = random.Random(cfg.seed)
        self.net = net(cfg.fab)
        raw = json.loads(Path(fab["path"]).read_text(encoding="utf-8"))
        all_bays = {st["bay"] for st in self.net.stations.values()}
        amr_bays = set(cfg.amr_bays) if cfg.amr_bays else all_bays
        self.layout = layout_from_fab(self.net, amr_bays, raw.get("amr"))
        amr_st = {n for n, b in self.layout.bay_of.items() if b in amr_bays}
        # 베이 정체 = 그 베이 루프 + 베이 앞 인터베이 구간 신호
        segs = {}
        for z in set(self.net.zone):
            if z.startswith("ib"):
                continue
            if cfg.fab == "full":
                i = int(z[1:])
                segs[z] = {z, f"merge:{z}", f"ib_{z[0]}{min(i // 2, 2)}", f"merge:ib_{z[0]}{min(i // 2, 2)}"}
            else:
                segs[z] = {z, f"merge:{z}"}
        dcfg = DispatchConfig(horizon=180.0, max_candidates=6,
                              amr_stations=None if cfg.amr_bays is None else amr_st, staging_risk=0.6)
        self.d = make_dispatcher(cfg.mode, self.layout, bay_segments=segs, config=dcfg)
        if self.d.congestion:
            # 셀 2.5 m·OHT 120대 기준으로 낮춘 가중치 (v1 규칙, 학습형으로 교체 예정)
            self.d.congestion.w = CongestionWeights(per_vehicle=0.02, per_hoisting=0.1, per_stopped=0.8,
                                                    per_merge_queue=0.15, per_demand=0.05, per_queued=0.15)
        st = self.net.stations
        self.tools = {n: Tool(n, s["type"], s["bay"]) for n, s in st.items() if s["type"] in self.route}
        self.bay_type = {s["bay"]: s["type"] for s in st.values() if s["type"] != "stocker"}
        self.type_bays: dict[str, list[str]] = {}
        for t in self.tools.values():
            self.type_bays.setdefault(t.type, [])
            if t.bay not in self.type_bays[t.type]:
                self.type_bays[t.type].append(t.bay)
        # 베이 → 그 베이가 쓰는 스토커 (베이 스토커가 없으면 레일로 가장 가까운 스토커)
        stk_names = [n for n, s in st.items() if s["type"] == "stocker"]
        self.stockers = {}
        for bay in sorted({t.bay for t in self.tools.values()}):
            own = [n for n in stk_names if st[n]["bay"] == bay]
            pts = [st[t.name]["floor"] for t in self.tools.values() if t.bay == bay]
            cx, cy = sum(p[0] for p in pts) / len(pts), sum(p[1] for p in pts) / len(pts)
            self.stockers[bay] = own[0] if own else min(
                stk_names, key=lambda n: (st[n]["floor"][0] - cx) ** 2 + (st[n]["floor"][1] - cy) ** 2)
        self.stk_lots: dict[str, list[Lot]] = {n: [] for n in stk_names}
        # OHT
        oht_ids = [f"oht_{i:03d}" for i in range(cfg.n_oht)]
        self.rail = RailSim(self.net, random.Random(cfg.seed + 11), oht_ids, 0, hoist=25.0,
                            keep_start=cfg.fab != "full")
        self.vstate = {}
        for vid in oht_ids:
            self._add_vehicle(Vehicle(vid, VehicleKind.OHT, f"cell:{self.rail.cell(vid)}"))
        amr_spots = sorted(amr_st)
        usd_spots = [k for k in ("AMR1", "AMR2", "Charge2", "Wait3", "Wait4", "Wait5", "Wait6", "Wait7", "Wait8",
                                 "Wait9", "Charge0", "Charge1") if k in self.layout.staging]
        for i in range(cfg.n_amr if cfg.mode == "C" else 0):
            start = usd_spots[i % len(usd_spots)] if usd_spots else self.rng.choice(amr_spots)
            self._add_vehicle(Vehicle(f"amr_{i+1}", VehicleKind.AMR, start))
        self.t = 0.0
        self._init_lots()
        times = [self.rng.uniform(cfg.warmup, cfg.warmup + cfg.duration - 300) for _ in range(cfg.oht_breakdowns)]
        self.breakdowns = sorted(times)
        self.broken: dict[str, float] = {}
        self.log = {"deliv": [], "hot_deliv": [], "qviol": 0, "moves": 0, "amr_moves": 0, "proc_done": 0}

    # ---- 초기화 ----------------------------------------------------------------
    def _init_lots(self):
        tools = list(self.tools.values())
        self.rng.shuffle(tools)
        self.lots = []
        for i in range(self.cfg.lots):
            lot = Lot(i, self.rng.random() < self.cfg.hot_ratio, self.rng.randrange(len(self.route)))
            self.lots.append(lot)
        it = iter(self.lots)
        # 장비마다 1랏 가공 중 (남은 시간 무작위), 나머지는 해당 공정 스토커 대기
        for tool in tools:
            lot = next(it, None)
            if lot is None:
                break
            lot.step = self.route.index(tool.type)
            tool.proc = lot
            tool.end = self.rng.uniform(0, self._ptime(tool.type))
            lot.where = tool.name
        for lot in it:
            bay = self.rng.choice(self.type_bays[self.route[lot.step]])
            stk = self.stockers[bay]
            self.stk_lots[stk].append(lot)
            lot.where = stk

    def _ptime(self, typ):
        lo, hi = PROC_MIN[typ]
        return self.rng.uniform(lo, hi) * 60

    def _add_vehicle(self, v):
        self.d.upsert_vehicle(v)
        self.vstate[v.id] = {"phase": "idle", "job": None, "until": 0.0, "at": v.position}

    # ---- 목적지 선택 ----------------------------------------------------------
    def _next_dest(self, lot: Lot, src: str) -> str:
        """다음 공정의 빈 장비(투입 포트 비고 예약 없음) 중 레일로 가장 가까운 곳, 없으면 그 공정 베이 스토커."""
        nxt = self.route[(lot.step + 1) % len(self.route)]
        free = [t for t in self.tools.values() if t.type == nxt and t.inp is None and not t.reserved]
        if free:
            best = min(free, key=lambda t: self.net.travel_time(src, t.name))
            best.reserved = True
            return best.name
        bays = self.type_bays[nxt]
        return self.stockers[min(bays, key=lambda b: self.net.travel_time(src, self.stockers[b]))]

    def _request(self, lot: Lot, src: str, ready: float):
        dest = self._next_dest(lot, src)
        lot.ready = ready
        hot = lot.hot
        self.d.add_job(Job(
            id=f"{lot.id}@{src}@{int(ready)}", pod=lot.id, source=src, destination=dest, ready_time=ready,
            priority=Priority.HOT if hot else Priority.NORMAL,
            qtime_deadline=ready + self.cfg.qtime if hot and src in self.tools else None,
            kind=JobKind.FORECAST if ready > self.t else JobKind.IMMEDIATE, created_at=self.t))
        lot.req_time = (src, ready)

    # ---- 라인 진행 ------------------------------------------------------------
    def step_tools(self):
        horizon = self.d.cfg.horizon if self.cfg.mode == "C" else 0.0
        for tool in self.tools.values():
            if tool.proc and self.t >= tool.end:
                if tool.out is None:
                    lot = tool.proc
                    tool.out, tool.proc = lot, None
                    self.log["proc_done"] += 1 if self.t >= self.cfg.warmup else 0
                    if lot.req_time is None:
                        self._request(lot, tool.name, self.t)
            # 예측 선등록 (모드 C): 곧 끝날 랏의 운반을 미리 등록
            if tool.proc and tool.proc.req_time is None and tool.end - self.t <= horizon and tool.out is None:
                self._request(tool.proc, tool.name, tool.end)
            if tool.proc is None and tool.inp is not None:
                tool.proc, tool.inp = tool.inp, None
                tool.end = self.t + self._ptime(tool.type)
                tool.proc.req_time = None
                tool.proc.where = tool.name
            # 지표 (측정 구간)
            if self.t >= self.cfg.warmup:
                if tool.proc and self.t < tool.end:
                    tool.busy += 1
                elif tool.proc and tool.out is not None:
                    tool.block += 1           # 처리 끝났는데 배출 포트가 안 비어 다음 일을 못 함
                elif tool.proc is None and tool.inp is None:
                    tool.starve += 1          # 일감 없음 (운반 대기 포함)
        # 스토커 → 빈 장비 당기기 (핫 랏 먼저)
        for stk, q in self.stk_lots.items():
            if not q:
                continue
            q.sort(key=lambda l: (not l.hot, l.ready))
            for lot in list(q):
                if lot.req_time is not None:
                    continue
                nxt = self.route[lot.step]
                free = [t for t in self.tools.values() if t.type == nxt and t.inp is None and not t.reserved]
                if not free:
                    break
                best = min(free, key=lambda t: self.net.travel_time(stk, t.name))
                best.reserved = True
                lot.ready = self.t
                self.d.add_job(Job(id=f"{lot.id}@{stk}@{int(self.t)}", pod=lot.id, source=stk,
                                   destination=best.name, ready_time=self.t,
                                   priority=Priority.HOT if lot.hot else Priority.NORMAL, created_at=self.t))
                lot.req_time = (stk, self.t)

    # ---- 차량 ----------------------------------------------------------------
    def dispatch(self, a):
        st = self.vstate[a.vehicle]
        if st["phase"] in ("pick", "to_drop", "drop"):
            return
        job = self.d.pool.jobs.get(a.job_id)
        if job is None:
            return
        self.d.start(a.job_id, self.t)
        if a.vehicle.startswith("oht"):
            self.rail.set_target(a.vehicle, self.net.cell_of(job.source),
                                 self.cfg.mode == "C" and job.priority is Priority.HOT)
            st.update(job=a.job_id, phase="to_pick", until=self.t)
        else:
            st.update(job=a.job_id, phase="to_pick",
                      until=self.t + self.layout.amr_travel(st["at"], job.source))

    def stage(self, mv):
        st = self.vstate[mv.vehicle]
        if st["phase"] == "idle":
            st.update(phase="to_stage", target=mv.target,
                      until=self.t + self.layout.amr_travel(st["at"], mv.target))

    def _pickable(self, lot_id, src):
        if src in self.tools:
            t = self.tools[src]
            return t.out is not None and t.out.id == lot_id
        return any(l.id == lot_id for l in self.stk_lots[src])

    def step_vehicle(self, vid):
        st = self.vstate[vid]
        v = self.d.vehicles[vid]
        oht = vid.startswith("oht")
        if oht:
            v.position = f"cell:{self.rail.cell(vid)}"
        if st["phase"] == "idle" or self.t < st["until"]:
            return
        if st["phase"] == "to_stage":
            st.update(phase="idle", at=st["target"])
            v.position = st["target"]
            return
        if oht and st["phase"] in ("to_pick", "to_drop") and not self.rail.at_target(vid):
            return
        job = self.d.pool.jobs.get(st["job"])
        if job is None or job.vehicle != vid or job.status in (JobStatus.DONE, JobStatus.CANCELED):
            st.update(phase="idle", job=None)
            if oht:
                self.rail.clear(vid)
            return
        if st["phase"] == "to_pick":
            st["at"] = job.source
            if not oht:
                v.position = job.source
            if not self._pickable(job.pod, job.source):
                return                         # 예측 배차: 처리 끝날 때까지 포트 위에서 대기
            self.d.picked_up(job.id, self.t)
            st.update(phase="pick", until=self.t + self.layout.oht_hoist if oht else self.t + self.layout.amr_handling)
            if oht:
                self.rail.hold(vid, st["until"])
        elif st["phase"] == "pick":
            lot = self._take(job.pod, job.source)
            st["lot"] = lot
            if oht:
                self.rail.set_target(vid, self.net.cell_of(job.destination), self.cfg.mode == "C" and lot.hot)
                st.update(phase="to_drop", until=self.t)
            else:
                st.update(phase="to_drop", until=self.t + self.layout.amr_travel(job.source, job.destination))
        elif st["phase"] == "to_drop":
            st["at"] = job.destination
            st.update(phase="drop", until=self.t + (self.layout.oht_hoist if oht else self.layout.amr_handling))
            if oht:
                self.rail.hold(vid, st["until"])
        elif st["phase"] == "drop":
            lot = st.pop("lot")
            self._put(lot, job.destination)
            src, ready = lot.req_time
            if self.t >= self.cfg.warmup:
                dt = self.t - ready
                self.log["deliv"].append(dt)
                self.log["moves"] += 1
                if not oht:
                    self.log["amr_moves"] += 1
                if lot.hot:
                    self.log["hot_deliv"].append(dt)
                    if job.qtime_deadline is not None and self.t > job.qtime_deadline:
                        self.log["qviol"] += 1
            lot.req_time = None
            self.d.complete(job.id, self.t)
            st.update(phase="idle", job=None)
            if oht:
                self.rail.clear(vid)
            self.need_plan = True

    def _take(self, lot_id, src):
        if src in self.tools:
            t = self.tools[src]
            lot, t.out = t.out, None
            return lot
        q = self.stk_lots[src]
        lot = next(l for l in q if l.id == lot_id)
        q.remove(lot)
        return lot

    def _put(self, lot, dst):
        if dst in self.tools:
            t = self.tools[dst]
            t.inp, t.reserved = lot, False
            lot.step = self.route.index(t.type)
            lot.where = dst
        else:
            lot.step = (lot.step + 1) % len(self.route) if lot.where in self.tools else lot.step
            self.stk_lots[dst].append(lot)
            lot.where = dst

    def step_breakdowns(self):
        while self.breakdowns and self.t >= self.breakdowns[0]:
            self.breakdowns.pop(0)
            # 인터베이 링 위에서 빈 차로 달리던 OHT가 고장 → 뒤 차량이 줄줄이 막힘 (가장 흔한 정체 원인)
            cands = [k for k, s in self.vstate.items() if k.startswith("oht") and k not in self.broken
                     and s["phase"] in ("idle", "to_pick")]
            ring = [k for k in cands if self.net.zone[self.rail.cell(k)].startswith("ib")]
            pool = ring or cands
            if pool:
                vid = self.rng.choice(pool)
                st = self.vstate[vid]
                if st["job"]:
                    job = self.d.pool.jobs.get(st["job"])
                    if job is not None and not job.locked:
                        self.d.requeue(job.id, job.ready_time)
                    st.update(phase="idle", job=None)
                self.rail.clear(vid)
                self.rail.hold(vid, self.t + 300, "STOPPED")
                self.d.vehicles[vid].fault = True
                self.broken[vid] = self.t + 300
        for vid, end in list(self.broken.items()):
            if self.t >= end:
                self.d.vehicles[vid].fault = False
                del self.broken[vid]

    # ---- 실행 ----------------------------------------------------------------
    def step(self) -> None:
        """1초 진행 (뷰어가 한 칸씩 부를 수 있게 run에서 분리)."""
        if not hasattr(self, "next_plan"):
            self.next_plan, self.need_plan, self.bay_risk = 0.0, True, {}
        self.step_breakdowns()
        self.step_tools()
        if self.t >= self.next_plan or (self.need_plan and self.cfg.mode == "C"):
            plan = self.d.plan(self.t, self.rail.signals() if self.cfg.mode == "C" else None)
            self.bay_risk = plan.bay_risk
            for a in plan.dispatch_now:
                self.dispatch(a)
            for mv in plan.staging:
                self.stage(mv)
            self.need_plan = False
            self.next_plan = self.t + (self.cfg.plan_every if self.cfg.mode == "C" else 1.0)
        self.rail.step(self.t)
        for vid in self.vstate:
            self.step_vehicle(vid)
        self.t += 1.0

    def run(self) -> dict:
        end = self.cfg.warmup + self.cfg.duration
        while self.t < end:
            self.step()
        return self.kpis()

    def kpis(self) -> dict:
        hrs = self.cfg.duration / 3600
        d = sorted(self.log["deliv"]) or [0.0]
        hot = self.log["hot_deliv"]
        tools = self.tools.values()
        photo = [t for t in tools if t.type == "photo"]
        return {
            "seed": self.cfg.seed, "mode": self.cfg.mode,
            "moves_per_h": self.log["moves"] / hrs,
            "lots_processed_per_h": self.log["proc_done"] / hrs,
            "delivery_avg_s": statistics.mean(d),
            "delivery_p95_s": d[int(0.95 * (len(d) - 1))],
            "hot_delivery_avg_s": statistics.mean(hot) if hot else float("nan"),
            "qtime_violations": self.log["qviol"],
            "tool_block_min": sum(t.block for t in tools) / 60,
            "photo_util_pct": 100 * sum(t.busy for t in photo) / (len(photo) * self.cfg.duration),
            "amr_moves": self.log["amr_moves"],
        }


def run(seed=0, mode="C", **kw) -> dict:
    return FullFabSim(FullConfig(seed=seed, mode=mode, **kw)).run()
