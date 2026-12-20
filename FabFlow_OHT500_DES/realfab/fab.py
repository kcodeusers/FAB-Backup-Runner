"""SMAT2022·SMT2020 공개 팹 테스트베드의 공정·운반 시뮬레이션.

기본 DS4 입력
- 레일 11.2 km, 노드 2,858, 레일 구간 3,424 (곡선 951), 합류 566·분기 566, ZCU 구역 734
- 스파인 구조: 인터베이 3줄(2단) + 인트라베이 40개(가운데 숏컷), 300 m × 150 m
- 장비 1,068대 (105개 장비 그룹, 로드포트 4개씩) + 스토커 40대 + 투입·완료 포트
- OHT 500대, SMAT2022 초기 위치와 차량 제원
- 공정: SMT2020 LVHM_E의 일반 제품 경로 10개, 처리 시간·샘플링·Q-time(CQT)·고장·PM

시뮬이 정하는 것 (가정)
- CONWIP 랏 수 2,000과 초기 배치, 빈 OHT 홈 베이당 배정 상한 15대
- 다음 장비는 공정 그룹·로드포트·예상 대기로 선택하고, STB·스토커를 대기 장소로 사용한다.
- 기본 실험에는 공정 장비의 고장·PM이 포함된다. 상세 확산 배치 처리는 선택 설정이다.

모드 A: OHT만, 요청이 생기면 가장 가까운 빈 OHT (FIFO)
모드 C: OHT + AMR 통합 관제 (예측 선등록, 핫 랏 우선·선점, 실시간 OHT 위치·정차 신호로 경로 지연 반영,
        정체 위험 베이 AMR 선배치, 완료 후 다음 우선순위 재배정)
"""
from __future__ import annotations

import math
import random
import statistics
from dataclasses import dataclass, field

from fbr_dispatch import Job, JobKind, JobStatus, Priority, Vehicle, VehicleKind, make_dispatcher
from fbr_dispatch.congestion import CongestionWeights
from fbr_dispatch.cost import CostWeights as CostWeights_
from fbr_dispatch.dispatcher import DispatchConfig
from fbr_dispatch.model import OhtSignal

from .layout import build_layout
from .oht import HoistSpec, OhtFleet
from .track import DATA, Track

def track(path=DATA):
    return Track(path)


@dataclass
class RealConfig:
    seed: int = 0
    mode: str = "C"
    n_oht: int | None = None        # None = SMAT2022 500대
    n_amr: int | None = None        # 모드 C 지상 AMR. None = 비상용 20대(베이 2개당 1) / 상시 40대(베이당 1)
    amr_role: str = "regular"       # "regular" 상시 작업 + 상황 발생 시 출동 / "backup" 비상용(정체·핫 랏 때만)
    lots: int = 2000
    hot_ratio: float | None = None  # None = SMT2020 기본 Lotrelease의 핫 계열 / (일반 + 핫 계열)
    warmup: float = 900.0
    duration: float = 3600.0
    dt: float = 0.25
    plan_every: float = 3.0
    oht_breakdowns: int = 0         # 측정 구간 OHT 고장 정차 (5분) 횟수
    tool_downtime: bool = True      # 장비 고장·PM (SMT2020 원본 통계, 정상 상태에서 시작)
    batch_real: bool = False        # 확산 장비에서 같은 제품·스텝의 최소~최대 배치 크기를 적용
    batch_lead: float | None = None  # 다음 배치를 현재 배치 끝나기 몇 초 전부터 모아 보낼지 (None = 모드 C만 900 s, 나머지 0 = 장비가 빈 뒤)
    batch_stage: str | None = None  # 배치 대기 랏 보관 위치 "stb"(OHT만) / "stocker"(AMR도 가능) (None = 모드 C는 stocker, 나머지 stb)
    # ---- 예외 상황 (공개 통계 없음 → 시나리오 값, 민감도로 확인) ----
    oht_mtbf_h: float = 0.0         # OHT 1대당 평균 고장 간격(운행 시간). 0 = 없음. 고장 나면 그 자리에 서서 레일을 막음
    oht_reset_p: float = 0.7        # 그중 시스템 재기동으로 풀리는 비율 (3~5분), 나머지는 작업자 투입(LOTO·FOUP 수동 회수, 15~40분)
    rail_block_bays: int = 0        # 측정 중 레일 정비로 막히는 인트라베이 수 (OHT 진입 금지, AMR은 바닥으로 접근 가능)
    rail_block_min: float = 30.0    # 막히는 시간 (분)
    e84_error_p: float = 0.0        # 이송(적재·하역)마다 E84 핸드셰이크 오류 확률 → 재시도·리셋 60~180 s (OHT·AMR 같게)
    reroute_down: bool = False      # 고장·PM 장비 앞에 묶인 랏을 같은 그룹의 쉬는 장비로 옮김 (실험: 시간당 약 10건, 생산량 효과 미검증)
    reroute_min: float = 600.0      # 남은 고장·PM 시간이 이보다 길 때만 옮김 (s)
    amr_max_travel: float = 120.0   # 평소 AMR이 맡는 운반: 바닥 이동 2분 이내 (같은·옆 베이)
    amr_slots: int = 4              # AMR 적재 칸 (팀 설계: 최대 4개)
    amr_batch_radius: float = 90.0  # 집는 곳에서 바닥 이동 이 시간(s) 안에 있고 도착 때 준비될 재고를 더 싣는다
    amr_speed: float = 1.5          # 바닥 주행 m/s: 팀 AMR BEC FabMover(KUKA KMR iisy 베이스) 최대 1.5 m/s
    forecast_horizon: float = 60.0 # 예측 배차: 장비 완료 몇 초 전부터 차를 미리 보낼지 (0 = 끔)
    dataset: str | None = "4"       # SMAT2022 데이터셋: "4" = LVHM_E(논문 검증에 쓴 것, 기본), None/"1" = HVLM
    zcu_exit_check: bool = False    # ZCU 진입 시 출구 자리 확인 (False = SMAT2022 문서 정의 그대로: 진입만 검사)
    use_stb: bool = True            # SMAT2022 사이드·언더 트랙 버퍼 17,760칸 사용
    tool_wait_max: float | None = 2100.0  # RTD: 장비 예상 대기가 이 초보다 길면 장비 앞 대신 STB 대기 (None = 안 씀)
    tool_buffer: int = 4            # 장비 로드포트에 미리 갖다 둘 수 있는 랏 수 (나머지는 스토커 대기)
    oht_dynamic_route: float = 30.0 # OCS 동적 경로 갱신 주기 (s), 0 = 끔 (항상 최단 거리)
    oht_idle: str = "intrabay"      # 빈 OHT 대기 순환 위치: intrabay(홈 베이) / interbay
    oht_per_bay: int = 15           # intrabay 대기 시 베이당 최대 (TSMC WSC 2013)
    # FABMOVER 팀 트윈 에셋(메카넘 4륜 + 팔 + 랙 4칸) 설정 — docs/AMR_physics.md
    amr_mass: float = 342.8         # 차체+팔+랙 질량 (kg, USD 물리 질량 합)
    amr_v_fast: float = 1.5         # 순수 직진(긴 교차 통로) 최고 속도 m/s
    amr_v_mixed: float = 1.0        # 나머지(베이 통로·장비 앞, 병진 혼합) 최고 속도 m/s
    amr_acc: float = 0.212          # 축 가감속 m/s² (구간마다 서고 다시 출발하는 사다리꼴)
    amr_align: float = 16.0         # 정차마다 접근·정렬 (s)
    amr_dock: float = 30.0          # 도킹 들어가기 / 나오기 각 (1.2 m @ 0.04 m/s)
    amr_arm_base: float = 10.0      # 팔 준비 (s)
    amr_arm_per: float = 20.0       # FOUP 1개 집기/놓기 (s)
    amr_v_pen: float = 0.05         # FOUP 1개당 최고 속도 감소율
    amr_a_pen: float = 0.075        # FOUP 1개당 가감속 감소율
    amr_service_w: float = 1.0      # (시드 0~3에서 고름) 배차 비용에 '집은 뒤 하역까지 시간' 가중 (느린 AMR이 OHT보다 늦게 내리면 손해로 봄)
    idle_rebalance: float = 0.0     # (C) 빈 OHT 수요 예측 재배치 주기 s (0 = 끔): 곧 끝날 랏·못 잡은 작업이 많은 베이로 홈 베이 이동
    idle_horizon: float = 180.0     # 수요 예측 범위 s (이 안에 끝날 랏)
    idle_moves: int = 20            # 한 번에 옮길 최대 대수
    amr_prestage: bool = False      # (C) 빈 AMR을 담당 베이 안에서 곧 끝날 랏의 로드포트 앞으로 미리 이동
    amr_handling: float | None = None  # 정차 1회(도킹 들어가기+팔+FOUP 1개+나오기). None = 위 값으로 계산(90 s)
    amr_event_travel: float = 120.0 # 상황 발생(핫 랏·OHT 고장·정체 예측·오래 밀린 작업) 시 출동 범위 (상시 모드)
    amr_handoff: bool = True         # 정체로 늦어질 이동 중 OHT 작업을 더 빨리 닿는 AMR이 넘겨받음 (C)
    amr_handoff_margin: float = 10.0 # AMR이 이만큼(초) 이상 빨리 하역할 때만 인계
    amr_batch_slack: float = 20.0   # 묶어 싣느라 OHT 단독 대비 늦어져도 되는 한도(초)
    hoist: HoistSpec = field(default_factory=HoistSpec)


class Lot:
    __slots__ = ("id", "route", "k", "hot", "where", "port", "state", "end", "req", "qt", "ready")

    def __init__(self, i, route, k, hot):
        self.id, self.route, self.k, self.hot = f"lot{i:04d}", route, k, hot
        self.where = self.port = None
        self.state = "wait"       # wait(장비 로드포트 대기) / proc / done(픽업 대기) / stk / delay / move
        self.end = 0.0
        self.req = None           # (출발 포트, 준비 시각)
        self.qt = None            # (CQT 끝 스텝, 마감 시각)
        self.ready = 0.0


class Tool:
    __slots__ = ("name", "group", "bay", "ports", "lp", "resv", "cap", "busy_t", "starve_t", "trans_t",
                 "down_until", "down_kind", "down_t", "bd_next", "pm", "batch")

    def __init__(self, name, group, bay, n_ports, cap):
        self.name, self.group, self.bay, self.cap = name, group, bay, cap
        self.ports = [f"{name}#{i}" for i in range(n_ports)]
        self.lp: list[Lot | None] = [None] * n_ports
        self.resv = [False] * n_ports
        self.busy_t = self.starve_t = self.trans_t = self.down_t = 0.0
        self.down_until, self.down_kind, self.bd_next = 0.0, None, math.inf
        self.pm: list[dict] = []          # PM 일정: {"ev", "due"(s) 또는 "left"(남은 웨이퍼), "pending"}
        self.batch = False


class RealFabSim:
    def __init__(self, cfg: RealConfig):
        if not math.isfinite(cfg.dt) or cfg.dt <= 0 or cfg.dt > 1 or not math.isclose(
                round(1 / cfg.dt) * cfg.dt, 1.0, rel_tol=0.0, abs_tol=1e-9):
            raise ValueError("OHT dt는 1초를 정확히 나누는 양수여야 합니다")
        self.cfg = cfg
        self.rng = random.Random(cfg.seed)
        T = self.T = track(DATA if cfg.dataset in (None, "1") else DATA.with_name(f"fab_smat2022_ds{cfg.dataset}.json"))
        g = T.g
        self.routes = g["routes"]
        self.tg = g["toolgroups"]
        if cfg.batch_real:
            # 배치 장비(확산로): 로드포트 + 내부 FOUP 선반. 슬롯 수 = 이 그룹 스텝 최대 배치 랏 수(150장 = 6랏).
            # 선반 슬롯은 실제 로드포트 위치를 돌려 쓴다 (주소만 다름)
            mx = {}
            for r in g["routes"].values():
                for st in r:
                    if st.get("unit") == "Batch":
                        mx[st["group"]] = max(mx.get(st["group"], 0), math.ceil((st.get("batch_max") or 100) / 25))
            eqs = []
            for eq in g["equipment"]:
                if eq["kind"] == "tool" and eq["group"] in mx and len(eq["ports"]) < mx[eq["group"]]:
                    ps = eq["ports"]
                    eq = dict(eq, ports=[ps[i % len(ps)] for i in range(mx[eq["group"]])])
                eqs.append(eq)
            g = dict(g, equipment=eqs)
        stop_total = 2 * cfg.amr_dock + cfg.amr_arm_base + cfg.amr_arm_per
        hand = stop_total if cfg.amr_handling is None else cfg.amr_handling
        self.layout, self.ports = build_layout(T, g["equipment"], amr_speed=cfg.amr_speed, amr_handling=hand, hoist_total=cfg.hoist.total,
                                               stb_ports=g.get("stb_ports", []) if cfg.use_stb else [])
        for k in ("amr_v_fast", "amr_v_mixed", "amr_acc", "amr_align", "amr_v_pen", "amr_a_pen"):
            setattr(self.layout, k, getattr(cfg, k))
        # 정차 재정의는 각 단계 비율을 유지해 ETA와 실제 작업에 모두 적용한다.
        if not math.isfinite(hand) or hand < 0 or (stop_total == 0 and hand > 0):
            raise ValueError("AMR 정차 시간과 단계별 기본값이 유효해야 합니다")
        scale = hand / stop_total if stop_total else 1.0
        self.layout.amr_dock = cfg.amr_dock * scale
        self.layout.amr_arm_base = cfg.amr_arm_base * scale
        self.layout.amr_arm_per = cfg.amr_arm_per * scale
        # 장비·스토커
        self.tools: dict[str, Tool] = {}
        self.group_tools: dict[str, list[Tool]] = {}
        self.stockers, self.commit, self.complete = [], [], []
        for eq in g["equipment"]:
            if eq["kind"] == "tool":
                info = self.tg.get(eq["group"], {})
                t = Tool(eq["name"], eq["group"], eq["bay"], len(eq["ports"]), 4 if info.get("batch") else 1)
                if info.get("batch") and cfg.batch_real:
                    t.batch, t.cap = True, len(eq["ports"])
                self.tools[t.name] = t
                self.group_tools.setdefault(t.group, []).append(t)
            elif eq["kind"] == "stocker":
                self.stockers.append(eq["name"])
            elif eq["kind"] == "commit":
                self.commit.append(eq["name"])
            else:
                self.complete.append(eq["name"])
        self.stk_set = set(self.stockers)
        self.port_tool = {p: t for t in self.tools.values() for p in t.ports}
        stk_bay = {eq["name"]: eq["bay"] for eq in g["equipment"] if eq["kind"] == "stocker"}
        # 장비 그룹 → 스토커 (그 그룹 장비가 가장 많은 베이의 스토커, 없으면 레일로 가장 가까운 스토커)
        self.group_stk = {}
        for grp, ts in self.group_tools.items():
            bays = {}
            for t in ts:
                bays[t.bay] = bays.get(t.bay, 0) + 1
            best = max(bays, key=bays.get)
            own = [s for s, b in stk_bay.items() if b == best]
            ref = ts[0].ports[0]
            self.group_stk[grp] = own[0] if own else min(
                self.stockers, key=lambda s: self.layout.rail.free_time(f"{s}#0", ref))
        # STB(사이드·언더 트랙 버퍼): 베이별 빈 칸. 장비 앞이 차 있으면 그 장비 베이의 가까운 STB에서 대기
        self.stb_free: dict[str, set[int]] = {}
        self.stb_bay: dict[int, str] = {}
        for k, (_e, _s, bay, _typ) in enumerate(g.get("stb_ports", []) if cfg.use_stb else []):
            self.stb_free.setdefault(bay, set()).add(k)
            self.stb_bay[k] = bay
        self.stk_q: dict[str, list[Lot]] = {}     # 그룹 → 스토커 대기 랏
        self.delay_q: list[Lot] = []
        # 배차 엔진
        segs = {b: {b, f"merge:{b}"} for b in sorted(set(T.e_bay))}
        if cfg.n_amr is None:
            cfg.n_amr = 40 if cfg.amr_role == "regular" else 20
        self.regular = cfg.amr_role == "regular"
        dcfg = DispatchConfig(horizon=cfg.forecast_horizon, use_forecast=cfg.forecast_horizon > 0, max_candidates=5, staging_risk=0.6, amr_job_ok=self._amr_ok,
                              oht_job_ok=self._oht_ok)
        # 상시 모드: AMR도 정식 운반 수단 (비상용 바이어스 없음)
        w = CostWeights_(amr_backup=0.0, service=cfg.amr_service_w) if self.regular else None
        self.d = make_dispatcher(cfg.mode, self.layout, bay_segments=segs, config=dcfg, weights=w)
        if self.d.congestion:
            # 인트라베이 OHT 10~15대 기준 v1 규칙 가중치
            self.d.congestion.w = CongestionWeights(per_vehicle=0.03, per_hoisting=0.15, per_stopped=0.8,
                                                    per_merge_queue=0.1, per_demand=0.08, per_queued=0.12)
        # OHT
        starts = [tuple(v) for v in g["vehicles"]]
        n = cfg.n_oht or len(starts)
        self.rng.shuffle(starts)
        self.fleet = OhtFleet(T, starts[:n], random.Random(cfg.seed + 7), dt=cfg.dt, hoist=cfg.hoist,
                              idle=cfg.oht_idle, per_bay=cfg.oht_per_bay)
        self.fleet.exit_check = cfg.zcu_exit_check
        self.vstate = {}
        for vid, o in self.fleet.v.items():
            self._add_vehicle(Vehicle(vid, VehicleKind.OHT, f"e:{o.e}:{o.s:.2f}"))
        self.amr_home = {}
        if cfg.mode == "B":
            cfg.amr_slots = 1              # 단순 규칙 기준선: 한 번에 FOUP 1개
        if cfg.mode in ("B", "C"):
            spots = sorted(self.layout.staging)
            step = max(1, len(spots) // max(1, cfg.n_amr))
            for i in range(cfg.n_amr):
                vid = f"amr_{i + 1:02d}"
                self.amr_home[vid] = spots[(i * step) % len(spots)]      # 담당 베이 (베이 통로 가운데)
                self._add_vehicle(Vehicle(vid, VehicleKind.AMR, self.amr_home[vid]))
        hot = cfg.hot_ratio
        if hot is None:
            rel = g["release"]
            rate = lambda typ: sum(1 / r["interval_min"] for r in rel if typ in r["type"] and r["interval_min"] > 0)
            hot = rate("Hot") / (rate("Regular") + rate("Hot"))
        self.hot_ratio = hot
        self.t = 0.0
        self.lots: list[Lot] = []
        self._init_wip()
        self.down = g.get("downtime") if cfg.tool_downtime else None
        if cfg.tool_downtime and not self.down:
            print("경고: 데이터에 장비 고장·PM이 없음 → tools/build_smat_fab.py 로 다시 변환하세요 (지금은 고장 없이 실행)")
        if self.down:
            self._init_downtime()
        window = cfg.duration - 300 if cfg.duration >= 300 else cfg.duration
        bd = [self.rng.uniform(cfg.warmup, cfg.warmup + window) for _ in range(cfg.oht_breakdowns)]
        self.breakdowns = sorted(bd)
        self.broken: dict[str, float] = {}
        self.dirty: set[str] = set(self.group_tools)
        self.log = {"deliv": [], "hot_deliv": [], "qviol": 0, "qchecks": 0, "moves": 0, "amr_moves": 0,
                    "steps_done": 0, "t2t": 0}
        self.next_plan, self.need_plan, self.bay_risk = 0.0, True, {}
        self.next_route = 0.0
        self.next_rebal = 0.0
        self.reroute_ids: set[str] = set()
        self.xrng = random.Random(cfg.seed * 104729 + 7)
        self.e84_rng = random.Random(cfg.seed * 104729 + 8)
        self.oht_failure_rng = random.Random(cfg.seed * 104729 + 9)
        self.oht_repair_rng = random.Random(cfg.seed * 104729 + 10)
        self.blocked: dict[str, tuple[float, float]] = {}
        self._block_plan = []
        if cfg.rail_block_bays:
            cnt = {}
            for t in self.tools.values():
                if not t.bay.startswith("InterBay"):
                    cnt[t.bay] = cnt.get(t.bay, 0) + 1
            top = sorted(cnt, key=lambda b: -cnt[b])[:10]
            dur = cfg.rail_block_min * 60
            for b in self.xrng.sample(top, min(cfg.rail_block_bays, len(top))):
                t0 = self.xrng.uniform(cfg.warmup, max(cfg.warmup, cfg.warmup + cfg.duration - dur))
                self._block_plan.append((t0, t0 + dur, b))
        self.batch_ids: set[str] = set()
        self.batch_form_t: dict[str, tuple[float, float]] = {}
        self.batch_lead = cfg.batch_lead if cfg.batch_lead is not None else (900.0 if cfg.mode == "C" else 0.0)
        self.batch_stage = cfg.batch_stage or ("stocker" if cfg.mode == "C" else "stb")
        self.batch_groups = {g for g, ts in self.group_tools.items() if ts and ts[0].batch}
        self.do_reroute = bool(self.down) and cfg.reroute_down
        self.next_reroute = 0.0

    # ---- AMR이 맡을 수 있는 작업 ------------------------------------------------
    def event_of(self, j) -> str | None:
        """상황 발생 작업이면 이유: 핫 랏 / Q-time / 정체·고장 베이 / 오래 밀림."""
        if j.priority is Priority.HOT:
            return "hot"
        if self.blocked and not self._oht_ok(j):
            return "rail_block"                  # OHT가 못 가는 베이: AMR만 가능
        if j.id in self.batch_ids:
            return "batch"                       # 병목 확산로 배치 채우기
        if j.id in self.reroute_ids:
            return "reroute"                     # 멈춘 장비 앞 랏 → 쉬는 같은 그룹 장비 (병목 완화)
        if j.qtime_deadline is not None and j.qtime_deadline - self.t < 1800:
            return "qtime"
        bay = self.layout.bay_of.get(j.source, "")
        if self.bay_risk.get(bay, 0.0) >= 0.4 or self.bay_risk.get(self.layout.bay_of.get(j.destination, ""), 0.0) >= 0.4:
            return "congestion"
        if self.t - j.ready_time > 60 and j.status is JobStatus.PLANNED:
            return "late"
        return None

    def _amr_ok(self, j) -> bool:
        if not self._amr_can_reach(j):
            return False                        # STB는 천장 높이 버퍼: OHT만 닿음
        d = self.layout.amr_travel(j.source, j.destination)
        if not self.regular:
            return d <= self.cfg.amr_event_travel and self.event_of(j) is not None
        if d <= self.cfg.amr_max_travel:
            return True                         # 평소 업무: 같은·옆 베이 근거리
        return d <= self.cfg.amr_event_travel and self.event_of(j) is not None

    @staticmethod
    def _amr_can_reach(j):
        return not (j.source.startswith("STB") or j.destination.startswith("STB"))

    def _soon_ports(self):
        """베이별로 idle_horizon 안에 끝날(아직 운반 요청 전) 랏의 로드포트 (끝나는 순)."""
        now, H = self.t, self.cfg.idle_horizon
        out = {}
        for t in self.tools.values():
            for i, lot in enumerate(t.lp):
                if lot is not None and lot.state == "proc" and lot.req is None and lot.end - now <= H:
                    out.setdefault(t.bay, []).append((lot.end, t.ports[i]))
        for v in out.values():
            v.sort()
        return out

    def _rebalance_idle(self):
        """빈 OHT 홈 베이 재배치: 수요(곧 끝날 랏 + 아직 차 못 잡은 작업) − 빈 차 수가 큰 베이로,
        남는 베이의 가장 가까운 빈 차를 옮긴다 (실제 OCS의 빈 차 분산 배치)."""
        F, T = self.fleet, self.T
        dem = {b: len(v) for b, v in self._soon_ports().items()}
        for j in self.d.pool.open_jobs():
            if j.vehicle is None:
                b = self.layout.bay_of.get(j.source)
                if b:
                    dem[b] = dem.get(b, 0) + 1
        idle, homed = {}, {}
        for vid, o in F.v.items():
            homed[o.home] = homed.get(o.home, 0) + 1
            if o.goal is None and o.mode == "DRIVE" and self.vstate[vid]["phase"] == "idle":
                idle.setdefault(o.home, []).append(o)
        bays = F.intrabays
        need = sorted(((dem.get(b, 0) - len(idle.get(b, [])), b) for b in bays), reverse=True)
        moves = 0
        for d, b in need:
            if d <= 0 or moves >= self.cfg.idle_moves:
                break
            ax, ay = T.e_xy[F.anchor[b]][0]
            while d > 0 and moves < self.cfg.idle_moves and homed.get(b, 0) < F.per_bay:
                cands = [o for bb, os_ in idle.items() if bb != b and len(os_) > dem.get(bb, 0) for o in os_]
                if not cands:
                    return
                o = min(cands, key=lambda o: abs(T.e_xy[o.e][0][0] - ax) + abs(T.e_xy[o.e][0][1] - ay))
                idle[o.home].remove(o)
                homed[o.home] -= 1
                o.home = b
                homed[b] = homed.get(b, 0) + 1
                F._replan(o, None)
                d -= 1
                moves += 1
                if self.t >= self.cfg.warmup:
                    self.log["idle_moves"] = self.log.get("idle_moves", 0) + 1

    def _amr_home(self):
        """상시 모드: 할 일 없는 AMR은 담당 베이로 돌아가 대기.
        amr_prestage: 담당 베이에 곧 끝날 랏이 있으면 그 로드포트 앞에서 대기."""
        soon = self._soon_ports() if self.cfg.amr_prestage else {}
        busy = {j.vehicle for j in self.d.pool.open_jobs()}
        for vid, home in self.amr_home.items():
            st = self.vstate[vid]
            v = self.d.vehicles[vid]
            bay = home.split(":", 1)[1]
            if soon.get(bay):
                home = soon[bay][0][1]
            if st["phase"] == "idle" and st["at"] != home and v.staging_target is None and vid not in busy:
                u = self._undock(vid, home, leave=True)
                st.update(phase="to_stage", target=home, t0=self.t + u, src=st["at"],
                          until=self.t + u + self.layout.amr_travel(st["at"], home))

    # ---- 초기 WIP -------------------------------------------------------------
    def _route_steps(self, grp):
        out = []
        for rn, steps in self.routes.items():
            out += [(rn, k) for k, s in enumerate(steps) if s["group"] == grp]
        return out

    def _ptime(self, lot):
        st = self.routes[lot.route][lot.k]
        info = self.tg.get(st["group"], {})
        m = self.rng.uniform(st["min"] - st["off"], st["min"] + st["off"])
        return 60 * (max(0.1, m) + info.get("load_min", 0) + info.get("unload_min", 0))

    def _init_wip(self):
        i = 0
        tools = list(self.tools.values())
        self.rng.shuffle(tools)
        for t in tools:
            opts = self._route_steps(t.group)
            if not opts or i >= self.cfg.lots:
                continue
            if t.batch:
                # 배치 장비: 한 배치(같은 제품·스텝, 최소~최대 랏)가 처리 중인 상태로 시작
                rn, k = self.rng.choice(opts)
                st = self.routes[rn][k]
                minimum = math.ceil((st.get("batch_min") or 25) / 25)
                capacity = min(len(t.lp), self.cfg.lots - i)
                if capacity < minimum:
                    continue
                n = min(capacity, self.rng.randint(minimum, int((st.get("batch_max") or 100) / 25)))
                end = None
                for j in range(n):
                    lot = Lot(i, rn, k, self.rng.random() < self.hot_ratio)
                    i += 1
                    lot.where, lot.port = t.name, j
                    end = end if end is not None else self.rng.uniform(0, self._ptime(lot))
                    lot.state, lot.end = "proc", end
                    t.lp[j] = lot
                    self.lots.append(lot)
                continue
            n_proc = min(t.cap, 2)
            n = min(n_proc + (self.rng.random() < 0.5), self.cfg.lots - i, len(t.lp))
            for j in range(n):
                rn, k = self.rng.choice(opts)
                lot = Lot(i, rn, k, self.rng.random() < self.hot_ratio)
                i += 1
                lot.where, lot.port = t.name, j
                if j < n_proc:
                    lot.state, lot.end = "proc", self.rng.uniform(0, self._ptime(lot))
                else:
                    lot.state = "wait"
                t.lp[j] = lot
                self.lots.append(lot)
        all_steps = [(rn, k) for rn, steps in self.routes.items() for k in range(len(steps))]
        while i < self.cfg.lots:
            rn, k = self.rng.choice(all_steps)
            lot = Lot(i, rn, k, self.rng.random() < self.hot_ratio)
            i += 1
            grp = self.routes[rn][k]["group"]
            if grp not in self.group_tools:
                lot.state, lot.end = "delay", self.rng.uniform(0, self._ptime(lot))
                lot.where = self.rng.choice(self.stockers)
                self.delay_q.append(lot)
            else:
                lot.state, lot.where = "stk", self.group_stk[grp]
                self.stk_q.setdefault(grp, []).append(lot)
            self.lots.append(lot)

    # ---- 장비 고장·PM (SMT2020) ---------------------------------------------------
    def _wafer_rate(self):
        """장비 그룹별 장비 1대당 웨이퍼 처리율 (장/분) = SMT2020 투입 비율 × 경로 방문(샘플링 확률) × 25장 / 대수.
        처리 매수 기준 PM(예: 1,779장마다)을 정상 상태 시각으로 바꿀 때만 쓴다."""
        flow = {}
        for r in self.T.g["release"]:
            if r["interval_min"] <= 0 or r["route"] not in self.routes:
                continue
            lam = 1.0 / r["interval_min"]
            for st in self.routes[r["route"]]:
                p = 1.0 if st.get("sample") is None else st["sample"] / 100
                flow[st["group"]] = flow.get(st["group"], 0.0) + lam * p
        return {g: 25 * f / len(self.group_tools[g]) for g, f in flow.items() if g in self.group_tools}

    def _init_downtime(self):
        """정상 상태(장기 운전 중 임의 시각)에서 시작: 각 장비가 지금 고장·PM 중일 확률과 다음 일정까지 남은 시간을
        분포대로 뽑는다. 고장 = 지수 분포(교대 갱신 과정: 고장 중일 확률 MTTR/(MTTF+MTTR), 남은 수리 시간도 지수),
        PM = 주기 + 작업 시간 한 사이클 안의 균등 위치. (원본의 '첫 발생 시각'은 공장 가동 첫날 기준이라 쓰지 않음)"""
        rng = self.drng = random.Random(self.cfg.seed * 7919 + 13)
        bd, rate = self.down["breakdown"], self._wafer_rate()
        pms = {}
        for e in self.down["pm"]:
            pms.setdefault(e["group"], []).append(e)
        for t in self.tools.values():
            area = self.tg.get(t.group, {}).get("area")
            b = bd.get(area)
            if b:
                if rng.random() < b["mttr_min"] / (b["mttf_min"] + b["mttr_min"]):
                    t.down_until, t.down_kind = 60 * rng.expovariate(1 / b["mttr_min"]), "bd"
                    for lot in t.lp:
                        if lot is not None and lot.state == "proc":
                            lot.end += t.down_until            # 처리 중 고장: 수리 후 이어서
                t.bd_next = t.down_until + 60 * rng.expovariate(1 / b["mttf_min"])
            for e in pms.get(t.group, []):
                lam = rate.get(t.group, 0.0)
                if e["kind"] == "count" and lam <= 0:
                    continue
                every = e["every"] if e["kind"] == "time" else e["every"] / lam       # 분
                u = rng.uniform(0, every + e["ttr_min"])
                ent = {"ev": e, "pending": False}
                if u >= every and t.down_kind is None:
                    rem = 60 * (every + e["ttr_min"] - u)
                    t.down_until, t.down_kind = rem, "pm"
                    for lot in t.lp:
                        if lot is not None and lot.state == "proc":
                            lot.state = "wait"                  # PM 중에는 처리 없음
                    ent["due"] = rem + 60 * e["every"] if e["kind"] == "time" else None
                    ent["left"] = e["every"] if e["kind"] == "count" else None
                else:
                    u = min(u, every)
                    ent["due"] = 60 * (every - u) if e["kind"] == "time" else None
                    ent["left"] = (every - u) * lam if e["kind"] == "count" else None
                t.pm.append(ent)

    # ---- 배치 장비 (확산로) -----------------------------------------------------
    def _batch_spec(self, lot):
        st = self.routes[lot.route][lot.k]
        return (st.get("batch_min") or 25) / 25, (st.get("batch_max") or 100) / 25

    def _batch_stage_dest(self, grp, src):
        """배치 장비로 갈 랏은 배치가 모일 때까지 근처에서 대기: STB(천장, OHT만) 또는 그룹 스토커(바닥, AMR도)."""
        if self.batch_stage == "stb" and self.stb_free:
            t = min(self.group_tools[grp], key=lambda t: self.layout.rail.free_time(src, t.ports[0]))
            free = self.stb_free.get(t.bay)
            if free:
                ref = t.ports[0]
                k = min(free, key=lambda k: abs(self.layout.rail.free_time(f"STB{k}#0", ref)))
                free.discard(k)
                return f"STB{k}#0", "stb"
        return f"{self.group_stk[grp]}#0", "stk"

    def _batch_form(self, grp, q):
        """같은 제품·같은 스텝 랏이 최소 배치 이상 모였으면, 비었거나(또는 batch_lead 안에 끝날) 장비로 한 번에 보낸다.
        핫 랏이 낀 묶음 먼저, 그다음 웨이퍼 많은 묶음."""
        now = self.t
        keys = {}
        for lot in q:
            if lot.req is None and lot.state == "stk":
                keys.setdefault((lot.route, lot.k), []).append(lot)
        if not keys:
            return
        for u in self.group_tools[grp]:
            if any(x is not None and x.state == "wait" for x in u.lp) or any(r is not False for r in u.resv):
                continue                                   # 이미 다음 배치가 와 있거나 오는 중
            slots = [i for i in range(len(u.lp)) if u.lp[i] is None and u.resv[i] is False]
            busy = [x.end for x in u.lp if x is not None and x.state == "proc"]
            free_at = max(busy) if busy else now
            free_at = max(free_at, u.down_until)
            if free_at - now > self.batch_lead:
                continue
            best = None
            for key, lots in keys.items():
                mn, mx = self._batch_spec(lots[0])
                if len(lots) < mn or len(slots) < mn:
                    continue
                score = (not any(l.hot for l in lots), -len(lots), min(l.ready or 0 for l in lots))
                if best is None or score < best[0]:
                    best = (score, key, int(mx))
            if best is None:
                continue
            _, key, mx = best
            lots = sorted(keys.pop(key), key=lambda l: (not l.hot, l.ready or 0))[:min(mx, len(slots))]
            for lot, i in zip(lots, slots):
                u.resv[i] = now
                src = f"{lot.where}#1" if lot.where in self.stk_set else f"{lot.where}#0"
                self._job_to(lot, src, u.ports[i], "tool")
                self.batch_ids.add(f"{lot.id}@{src}@{int(now)}")
            self.log["batches_formed"] = self.log.get("batches_formed", 0) + (now >= self.cfg.warmup)
            self.batch_form_t[u.name] = (now, free_at)
            if not keys:
                return

    def _batch_start(self, t, now):
        """배치 장비: 처리 중인 배치가 없고, 예약된 랏이 다 도착했고, 같은 제품·스텝 랏이 최소 배치 이상이면 한 번에 시작."""
        if any(x is not None and x.state == "proc" for x in t.lp) or any(r is not False for r in t.resv):
            return 0
        groups = {}
        for lot in t.lp:
            if lot is not None and lot.state == "wait":
                groups.setdefault((lot.route, lot.k), []).append(lot)
        best = None
        for key, lots in groups.items():
            mn, mx = self._batch_spec(lots[0])
            if len(lots) >= mn and (best is None or len(lots) > len(best)):
                best = lots[:int(mx)]
        if not best:
            return 0
        warm = now >= self.cfg.warmup
        end = now + self._ptime(best[0])
        for lot in best:
            if lot.qt and lot.qt[0] == lot.k:
                self.log["qchecks"] += warm
                if now > lot.qt[1]:
                    self.log["qviol"] += warm
                lot.qt = None
            lot.state, lot.end = "proc", end
        for ent in t.pm:
            if ent["left"] is not None:
                ent["left"] -= 25 * len(best)
        self.log["batch_lots"] = self.log.get("batch_lots", 0) + len(best) * warm
        ft = self.batch_form_t.pop(t.name, None)
        if ft and warm:
            # 장비가 빈(또는 빌 예정) 시각 이후 배치 랏 운반 때문에 늦게 시작한 시간
            self.log.setdefault("batch_transport_wait", []).append(max(0.0, now - max(ft[0], ft[1])))
        self.log["batch_runs"] = self.log.get("batch_runs", 0) + warm
        return len(best)

    # ---- 예외 상황 ---------------------------------------------------------------
    def _bay_blocked(self, name) -> bool:
        return bool(self.blocked) and self.layout.bay_of.get(name) in self.blocked

    def _oht_ok(self, j) -> bool:
        """레일 정비로 막힌 베이의 포트는 OHT가 못 감 (AMR은 바닥 통로로 접근)."""
        return not (self._bay_blocked(j.source) or self._bay_blocked(j.destination))

    def _e84_delay(self) -> float:
        p = self.cfg.e84_error_p
        if p and self.e84_rng.random() < p:
            self.log["e84_errors"] = self.log.get("e84_errors", 0) + (self.t >= self.cfg.warmup)
            return self.e84_rng.uniform(60, 180)
        return 0.0

    def _block_traffic(self, extra):
        if self.blocked:
            for e in range(self.T.n_edges):
                if self.T.e_bay[e] in self.blocked:
                    extra[e] = extra.get(e, 0.0) + 1e5
        return extra

    def step_exceptions(self):
        now, cfg = self.t, self.cfg
        # 레일 정비 구간 차단 시작·끝
        changed = False
        for t0, t1, b in self._block_plan:
            if t0 <= now < t1 and b not in self.blocked:
                self.blocked[b] = (t0, t1)
                changed = True
                self.log["rail_blocks"] = self.log.get("rail_blocks", 0) + 1
                # 막힌 베이로 집으러 가던 OHT는 작업을 돌려놓음 (실은 채 가던 차는 들어가서 내림)
                for vid, st in self.vstate.items():
                    if vid.startswith("oht") and st["phase"] == "to_pick" and st["job"]:
                        job = self.d.pool.jobs.get(st["job"])
                        if job is not None and not job.locked and not self._oht_ok(job):
                            self.d.requeue(job.id, job.ready_time)
                            st.update(phase="idle", job=None)
                            self.fleet.clear(vid)
            elif now >= t1 and b in self.blocked:
                del self.blocked[b]
                changed = True
        if changed:
            self.T.set_traffic(self._block_traffic(self.fleet.traffic(now)))
            self.fleet.set_blocked_bays(self.blocked)
            self.layout.rail._paths.clear()
            self.layout.rail._delay.clear()
            self.need_plan = True
        # OHT 차량 고장 (주행 중 아무 데서나): 시간당 고장 수 = 대수 / MTBF
        if cfg.oht_mtbf_h > 0:
            lam = len(self.fleet.v) / (cfg.oht_mtbf_h * 3600)
            n = 0
            r = self.oht_failure_rng.random()
            p, k = math.exp(-lam), 0
            c = p
            while r > c and k < 5:
                k += 1
                p *= lam / k
                c += p
            n = k
            for _ in range(n):
                cands = [vid for vid, o in self.fleet.v.items() if o.mode == "DRIVE" and vid not in self.broken]
                if not cands:
                    break
                vid = self.oht_repair_rng.choice(cands)
                manual = self.oht_repair_rng.random() >= cfg.oht_reset_p
                dur = 60 * (self.oht_repair_rng.uniform(15, 40) if manual else self.oht_repair_rng.uniform(3, 5))
                st = self.vstate[vid]
                if st["phase"] in ("to_pick", "to_stage") and st["job"]:
                    job = self.d.pool.jobs.get(st["job"])
                    if job is not None and not job.locked:
                        self.d.requeue(job.id, job.ready_time)    # 빈 차 고장 → 작업은 다른 차에
                        st.update(phase="idle", job=None)
                        self.fleet.clear(vid)
                # 실은 채 고장: FOUP는 그 차에 묶여 복구 뒤 이어서 운반
                self.fleet.breakdown(vid, now + dur)
                self.d.vehicles[vid].fault = True
                self.broken[vid] = now + dur
                self.log["oht_failures"] = self.log.get("oht_failures", 0) + (now >= cfg.warmup)
                self.log["oht_fail_manual"] = self.log.get("oht_fail_manual", 0) + (manual and now >= cfg.warmup)

    def _reroute_down(self):
        """고장·PM으로 멈춘 장비 로드포트에 묶여 있는 랏을, 같은 장비 그룹에서 지금 돌 수 있는 장비로 옮긴다.
        옮겨서 처리 시작이 더 빨라질 때만 (대상 장비 대기 + 운반 예상 < 멈춘 장비 남은 시간)."""
        now = self.t
        for t in self.tools.values():
            rem = t.down_until - now
            if rem <= self.cfg.reroute_min or t.batch:
                continue
            for i, lot in enumerate(t.lp):
                if lot is None or lot.state != "wait" or lot.req is not None:
                    continue
                best = None
                for u in self.group_tools[t.group]:
                    if u is t or now < u.down_until or self._load(u) >= self.cfg.tool_buffer:
                        continue
                    free = [j for j in range(len(u.lp)) if u.lp[j] is None and u.resv[j] is False]
                    if not free:
                        continue
                    eta = self._tool_wait(u) + self.layout.rail.free_time(t.ports[i], u.ports[free[0]]) \
                        + 2 * self.cfg.hoist.total
                    if eta < rem and (best is None or eta < best[0]):
                        best = (eta, u, free[0])
                if best is None:
                    continue
                _, u, j = best
                u.resv[j] = now
                lot.state = "done"                        # 이 장비에서 시작하지 않음 → 운반 대상
                self._job_to(lot, t.ports[i], u.ports[j], "tool")
                self.reroute_ids.add(f"{lot.id}@{t.ports[i]}@{int(now)}")
                self.log["reroute"] = self.log.get("reroute", 0) + (now >= self.cfg.warmup)

    def _tool_events(self, t, now, running):
        """고장 발생(처리 중이면 그 랏도 수리 시간만큼 늦어짐), PM 시작(처리 중인 랏이 끝난 뒤)."""
        if now >= t.bd_next:
            b = self.down["breakdown"][self.tg[t.group]["area"]]
            dur = 60 * self.drng.expovariate(1 / b["mttr_min"])
            for lot in t.lp:
                if lot is not None and lot.state == "proc":
                    lot.end += dur
                    self._delay_forecast(lot)
            t.down_until, t.down_kind = max(t.down_until, now) + dur, "bd"
            t.bd_next = t.down_until + 60 * self.drng.expovariate(1 / b["mttf_min"])
            self.log["tool_bd"] = self.log.get("tool_bd", 0) + (now >= self.cfg.warmup)
        pend = None
        for ent in t.pm:
            if not ent["pending"] and ((ent["due"] is not None and now >= ent["due"])
                                       or (ent["left"] is not None and ent["left"] <= 0)):
                ent["pending"] = True
            if ent["pending"] and pend is None:
                pend = ent
        if pend and running == 0 and now >= t.down_until:
            e = pend["ev"]
            dur = 60 * self.drng.uniform(e["ttr_min"] - e["ttr_off_min"], e["ttr_min"] + e["ttr_off_min"])
            t.down_until, t.down_kind = now + dur, "pm"
            pend["pending"] = False
            if e["kind"] == "time":
                pend["due"] = max(pend["due"] + 60 * e["every"], now + dur)
            else:
                pend["left"] += e["every"]
            self.log["tool_pm"] = self.log.get("tool_pm", 0) + (now >= self.cfg.warmup)
        return pend is not None

    def _add_vehicle(self, v):
        self.d.upsert_vehicle(v)
        self.vstate[v.id] = {"phase": "idle", "job": None, "until": 0.0, "at": v.position}

    # ---- 공정 흐름 --------------------------------------------------------------
    def _advance_step(self, lot):
        """다음 스텝으로 (샘플링 확률로 건너뛰기). 경로 끝이면 처음부터 (CONWIP 재투입)."""
        steps = self.routes[lot.route]
        while True:
            lot.k += 1
            if lot.k >= len(steps):
                lot.k = 0
                lot.qt = None
                return "complete"
            p = steps[lot.k].get("sample")
            if p is None or self.rng.random() * 100 < p:
                return "ok"

    def _choose_dest(self, lot, src, ready=None):
        """다음 공정 장비의 빈 로드포트 (대기 랏 적은 장비 → 레일 가까운 순). 없으면 그 그룹 스토커."""
        grp = self.routes[lot.route][lot.k]["group"]
        if grp not in self.group_tools:
            return f"{self.rng.choice(self.stockers)}#0", "delay"
        if grp in self.batch_groups:
            return self._batch_stage_dest(grp, src)
        best = None
        for t in self.group_tools[grp]:
            free = [i for i in range(len(t.lp)) if t.lp[i] is None and t.resv[i] is False]
            if not free:
                continue
            load = len(t.lp) - len(free)
            if load >= self.cfg.tool_buffer:
                continue                  # 장비 앞에 이미 충분히 쌓임 → 스토커에서 대기 (RTD가 장비 앞 대기를 제한)
            if self.blocked and t.bay in self.blocked and self.cfg.mode in ("A", "S"):
                continue                  # OHT만 쓰는 팹: 레일 막힌 베이 장비로는 안 보냄
            if self.cfg.tool_wait_max is not None and self._tool_wait(t) > self.cfg.tool_wait_max:
                continue                  # RTD: 이 장비에서 곧 처리 못 하면 장비 앞이 아니라 근처 STB에서 대기
            key = (load, self.layout.rail.free_time(src, t.ports[free[0]]))
            if best is None or key < best[0]:
                best = (key, t, free[0])
        if best:
            _, t, i = best
            t.resv[i] = self.t if ready is None else ready    # 예약 = 그 랏이 준비되는 시각
            return t.ports[i], "tool"
        if self.stb_free:
            # 장비 앞이 다 차 있음 → 그 그룹 장비가 있는 베이 중 가장 한가한 장비 옆 STB에 대기 (스토커까지 안 감)
            t = min(self.group_tools[grp], key=lambda t: (self._load(t), self.layout.rail.free_time(src, t.ports[0])))
            free = self.stb_free.get(t.bay)
            if free:
                ref = t.ports[0]
                k = min(free, key=lambda k: abs(self.layout.rail.free_time(f"STB{k}#0", ref)))
                free.discard(k)
                return f"STB{k}#0", "stb"
        return f"{self.group_stk[grp]}#0", "stk"

    def _request(self, lot, src, ready, forecast=False):
        dest, kind = self._choose_dest(lot, src, ready)
        lot.req = (src, ready, dest, kind)
        lot.ready = ready
        hot = lot.hot
        dl = lot.qt[1] if lot.qt else None
        self.d.add_job(Job(id=f"{lot.id}@{src}@{int(ready)}", pod=lot.id, source=src, destination=dest,
                           ready_time=ready, priority=Priority.HOT if hot else Priority.NORMAL,
                           qtime_deadline=dl, kind=JobKind.FORECAST if forecast else JobKind.IMMEDIATE,
                           created_at=self.t))

    def _delay_forecast(self, lot):
        if lot.req is None:
            return
        src, ready, dest, kind = lot.req
        job = next((j for j in self.d.pool.jobs.values()
                    if j.open and j.kind is JobKind.FORECAST and j.pod == lot.id and j.source == src), None)
        if job is None:
            return
        lot.ready = job.ready_time = lot.end
        lot.req = (src, lot.end, dest, kind)
        tool = self.port_tool.get(dest)
        if tool is not None:
            port = tool.ports.index(dest)
            if tool.resv[port] is not False and tool.resv[port] == ready:
                tool.resv[port] = lot.end
        self.next_plan = min(self.next_plan, self.t)

    def _finish(self, t: Tool, i: int, lot: Lot):
        st = self.routes[lot.route][lot.k]
        if st.get("cqt_step"):
            lot.qt = (st["cqt_step"] - 1, self.t + st["cqt_min"] * 60)
        self.log["steps_done"] += self.t >= self.cfg.warmup
        res = self._advance_step(lot)
        nxt = self.routes[lot.route][lot.k]["group"]
        if res == "ok" and nxt == t.group and lot.req is None:
            lot.state = "wait"                   # 같은 장비 그룹 다음 스텝: 그 자리에서 계속
            return
        lot.state = "done"
        if res == "complete":
            lot.req = None
            dest = min(self.complete, key=lambda c: self.layout.rail.free_time(t.ports[i], f"{c}#0"))
            self._job_to(lot, t.ports[i], f"{dest}#0", "complete")
        elif lot.req is None:
            self._request(lot, t.ports[i], self.t)

    def _job_to(self, lot, src, dest, kind):
        lot.req = (src, self.t, dest, kind)
        lot.ready = self.t
        self.d.add_job(Job(id=f"{lot.id}@{src}@{int(self.t)}", pod=lot.id, source=src, destination=dest,
                           ready_time=self.t, priority=Priority.HOT if lot.hot else Priority.NORMAL,
                           created_at=self.t))

    def step_tools(self):
        now, warm = self.t, self.t >= self.cfg.warmup
        horizon = self.d.cfg.horizon if self.cfg.mode == "C" else 0.0
        dt = 1.0
        for t in self.tools.values():
            running = 0
            waiting = None
            for i, lot in enumerate(t.lp):
                if lot is None:
                    continue
                if lot.state == "proc":
                    if now >= lot.end:
                        self._finish(t, i, lot)
                    else:
                        running += 1
                        # 모드 C 예측 선등록: 곧 끝날 랏의 운반을 미리
                        if horizon and lot.req is None and lot.end - now <= horizon:
                            nxt_k, steps = lot.k + 1, self.routes[lot.route]
                            if nxt_k < len(steps) and steps[nxt_k]["group"] != t.group \
                                    and steps[nxt_k].get("sample") is None:
                                k0 = lot.k
                                lot.k = nxt_k
                                self._request(lot, t.ports[i], lot.end, forecast=True)
                                lot.k = k0
                if lot.state == "wait" and (waiting is None or (lot.hot and not t.lp[waiting].hot)):
                    waiting = i
            down = now < t.down_until
            hold = False
            if self.down:
                hold = self._tool_events(t, now, running)
                down = now < t.down_until
            if t.batch:
                if not down and not hold:
                    running += self._batch_start(t, now)
            elif running < t.cap and waiting is not None and not down and not hold:
                lot = t.lp[waiting]
                if lot.qt and lot.qt[0] == lot.k:
                    self.log["qchecks"] += warm
                    if now > lot.qt[1]:
                        self.log["qviol"] += warm
                    lot.qt = None
                lot.state, lot.end = "proc", now + self._ptime(lot)
                running += 1
                for ent in t.pm:
                    if ent["left"] is not None:
                        ent["left"] -= 25          # 처리 매수 기준 PM (1랏 = 25장)
            if warm:
                if down:
                    t.down_t += dt
                elif running:
                    t.busy_t += dt
                elif any(r is not False and r <= now for r in t.resv):
                    t.trans_t += dt       # 일감이 오는 중인데 아직 안 와서 노는 시간 (운반 대기)
                else:
                    t.starve_t += dt
        # 지연 스텝 (Delay_32 등): 스토커에서 시간만 보냄
        for lot in list(self.delay_q):
            if now >= lot.end:
                self.delay_q.remove(lot)
                res = self._advance_step(lot)
                grp = self.routes[lot.route][lot.k]["group"]
                lot.state = "stk"
                self.stk_q.setdefault(grp, []).append(lot)
                self.dirty.add(grp)
        # 배치 장비: 곧 비는 장비가 생기므로 dirty가 아니어도 10초마다 배치 묶기
        if self.batch_groups and int(now) % 10 == 0:
            for grp in self.batch_groups:
                q = self.stk_q.get(grp)
                if q:
                    self._batch_form(grp, q)
            self.dirty -= self.batch_groups
        # 스토커 → 빈 로드포트 (핫 랏 먼저)
        for grp in sorted(self.dirty):
            q = self.stk_q.get(grp)
            self.dirty.discard(grp)
            if not q or grp not in self.group_tools:
                continue
            q.sort(key=lambda l: (not l.hot, l.ready))
            if grp in self.batch_groups:
                self._batch_form(grp, q)
                continue
            for lot in q:
                if lot.req is not None:
                    continue
                src = f"{lot.where}#1" if lot.where in self.stk_set else f"{lot.where}#0"
                # MES 규칙: 장비에 미리 올려 두는 랏은 처리 중 1 + 대기 1까지 (그 이상은 스토커에서 대기)
                lim = now + (self.cfg.tool_wait_max or 1800.0)
                cands = [(t, i) for t in self.group_tools[grp] if self._load(t) < 2 and t.down_until <= lim
                         for i in range(len(t.lp)) if t.lp[i] is None and t.resv[i] is False]
                if not cands:
                    break
                t, i = min(cands, key=lambda c: (sum(x is not None for x in c[0].lp),
                                                 self.layout.rail.free_time(src, c[0].ports[c[1]])))
                t.resv[i] = self.t
                self._job_to(lot, src, t.ports[i], "tool")

    def _tool_wait(self, t):
        """새 랏이 이 장비에서 처리를 시작하기까지 예상 대기 (s): 처리 중 남은 시간 + 앞에 기다리는 랏 처리 시간 / 동시 처리 수."""
        now, rem, n = self.t, 0.0, 0
        for lot in t.lp:
            if lot is None:
                continue
            if lot.state == "proc":
                rem += max(0.0, lot.end - now)
            elif lot.state == "wait":
                st = self.routes[lot.route][lot.k]
                rem += 60 * st["min"]
            n += 1
        rem += 60 * sum(1 for r in t.resv if r is not False) * 0     # 예약분은 아직 도착 전 (대기열 순서상 뒤)
        base = rem / max(1, t.cap) if n >= t.cap else 0.0
        return base + max(0.0, t.down_until - now)        # 고장·PM 중이면 남은 시간만큼 더 기다림

    @staticmethod
    def _load(t):
        return sum(x is not None for x in t.lp) + sum(r is not False for r in t.resv)

    # ---- 픽업·하역 -----------------------------------------------------------
    def _pickable(self, lot_id, src):
        name, i = src.rsplit("#", 1)
        t = self.tools.get(name)
        if t is not None:
            lot = t.lp[int(i)]
            return lot is not None and lot.id == lot_id and lot.state == "done"
        return True

    def _take(self, lot_id, src):
        name, i = src.rsplit("#", 1)
        t = self.tools.get(name)
        lot = next(l for l in self.lots if l.id == lot_id) if t is None else t.lp[int(i)]
        if t is not None:
            t.lp[int(i)] = None
            self.dirty.add(t.group)
        else:
            grp = self.routes[lot.route][lot.k]["group"]
            q = self.stk_q.get(grp, [])
            if lot in q:
                q.remove(lot)
            if name.startswith("STB"):
                k = int(name[3:])
                self.stb_free[self.stb_bay[k]].add(k)
        lot.state = "move"
        return lot

    def _put(self, lot, dst):
        name, i = dst.rsplit("#", 1)
        t = self.tools.get(name)
        kind = lot.req[3] if lot.req else "stk"
        lot.req = None
        if t is not None:
            t.lp[int(i)], t.resv[int(i)] = lot, False
            lot.where, lot.port, lot.state = name, int(i), "wait"
            return
        lot.where = name
        if kind == "delay":
            lot.state, lot.end = "delay", self.t + self._ptime(lot)
            self.delay_q.append(lot)
            return
        grp = self.routes[lot.route][lot.k]["group"]
        lot.state = "stk"
        self.stk_q.setdefault(grp, []).append(lot)
        self.dirty.add(grp)

    # ---- 차량 -----------------------------------------------------------------
    def dispatch(self, a):
        st = self.vstate[a.vehicle]
        if st["phase"] in ("pick", "to_drop", "drop") or st.get("load") or st.get("tour"):
            return                      # 실은 FOUP이 있거나 순회 중인 AMR은 지금 순회를 마저 한다
        job = self.d.pool.jobs.get(a.job_id)
        if job is None:
            return
        self.d.start(a.job_id, self.t)
        if a.vehicle.startswith("oht"):
            e, s = self.ports[job.source]
            self.fleet.go(a.vehicle, e, s, self.cfg.mode == "C" and job.priority is Priority.HOT)
            for k in ("t_arr", "t_load", "t_pickdone"):
                st.pop(k, None)
            st.update(job=a.job_id, phase="to_pick", until=self.t, t_go=self.t)
        else:
            self._amr_stop_here(a.vehicle)
            ev = self.event_of(job) if self.layout.amr_travel(job.source, job.destination) > \
                self.cfg.amr_max_travel else None
            if ev and self.t >= self.cfg.warmup:
                self.log.setdefault("amr_event", {}).setdefault(ev, 0)
                self.log["amr_event"][ev] += 1
            job.pinned = True
            st.update(job=a.job_id, load=[], tour=[("P", a.job_id)])
            at0 = st["at"]
            st["at"] = job.source              # 첫 픽업지 기준으로 같이 실을 재고를 미리 찾음
            self._amr_claim(a.vehicle)
            st["at"] = at0
            self._amr_replan(a.vehicle)
            self._amr_next(a.vehicle)

    def _handoff(self):
        """이동 중 OHT가 정체(앞차 막힘·합류 대기·정체 위험 베이·고장 차 뒤)로 늦어질 것 같으면,
        그 작업을 더 빨리 하역할 수 있는 가장 가까운 빈 AMR이 넘겨받고 OHT는 다음 우선순위를 받는다."""
        L, rail, jobs = self.layout, self.layout.rail, self.d.pool.jobs
        idle = [k for k, s in self.vstate.items() if not k.startswith("oht") and s["phase"] == "idle"
                and not s.get("load") and not s.get("tour") and not self.d.vehicles[k].fault]
        if not idle:
            return False
        moved = False
        cands = []
        for vid, st in self.vstate.items():
            if not vid.startswith("oht") or st["phase"] != "to_pick" or vid in self.broken:
                continue
            j = jobs.get(st["job"])
            if j is None or j.locked or j.vehicle != vid or not self._amr_can_reach(j):
                continue
            if not self.regular and not self._amr_ok(j):
                continue
            o = self.fleet.v[vid]
            pos = f"e:{o.e}:{o.s:.2f}"
            delay = rail.path_delay(pos, j.source)
            src_bay = L.bay_of.get(j.source, "")
            queued = o.why in ("leader", "zone") and o.v < 0.05
            risk = self.bay_risk.get(src_bay, 0.0)
            if not (queued or delay > 5.0 or risk >= 0.4):
                continue                                  # 정체 징후 없음 → OHT 그대로
            # 정체 위험 베이는 통과 시간이 (1 + 위험도)배로 늘어난다고 본다 (배차 엔진과 같은 가정)
            eta_pick = self.t + rail.travel_time(pos, j.source) * (1.0 + risk) + (10.0 if queued else 0.0)
            oht_done = max(eta_pick, j.ready_time) + self._oht_service(j.source, j.destination)
            cands.append((j.priority.value, j.ready_time, vid, j, oht_done))
        cands.sort(key=lambda x: (x[0], x[1]))           # 우선순위 높은 작업부터
        for _, _, ovid, j, oht_done in cands:
            if not idle:
                break
            best = None
            for a in idle:
                d = L.amr_travel(self.vstate[a]["at"], j.source)
                if d > self.cfg.amr_event_travel:
                    continue
                done = max(self.t + d + self._undock(a, j.source), j.ready_time) + 2 * L.amr_handling + \
                    L.amr_travel(j.source, j.destination, 1)
                if best is None or done < best[0]:
                    best = (done, a)
            if best is None or best[0] + self.cfg.amr_handoff_margin > oht_done:
                continue
            a = best[1]
            idle.remove(a)
            ost = self.vstate[ovid]
            ost.update(phase="idle", job=None)            # OHT는 풀려서 다음 우선순위 작업을 받는다
            self.fleet.clear(ovid)
            ov = self.d.vehicles[ovid]
            ov.busy_until, ov.busy_end_position = self.t, None
            j.vehicle, j.status, j.pinned = a, JobStatus.EN_ROUTE, True
            ast = self.vstate[a]
            ast.update(job=j.id, load=[], tour=[("P", j.id)])
            at0 = ast["at"]
            ast["at"] = j.source
            self._amr_claim(a)
            ast["at"] = at0
            self._amr_replan(a)
            self._amr_next(a)
            moved = True
            if self.t >= self.cfg.warmup:
                self.log["amr_handoff"] = self.log.get("amr_handoff", 0) + 1
                if j.priority is Priority.HOT:
                    self.log["amr_handoff_hot"] = self.log.get("amr_handoff_hot", 0) + 1
        return moved

    def _amr_stop_here(self, vid):
        """대기 자리로 가던 AMR에 새 일이 오면, 출발점으로 되돌리지 않고 지금 서 있는 바닥 위치에서 출발한다."""
        st = self.vstate[vid]
        if st["phase"] != "to_stage":
            return
        if self.t < st["t0"]:
            st.update(phase="idle", src=None)
            return                      # 이동 전 언도킹 남은 시간은 _undock에서 적용
        L = self.layout
        src, dst = st.get("src") or st["at"], st["target"]
        pts, length = L.amr_route(src, dst)
        u = min(1.0, max(0.0, (self.t - st["t0"]) / max(1e-6, st["until"] - st["t0"])))
        d = u * length
        x, y = pts[-1]
        for a, b in zip(pts, pts[1:]):
            seg = ((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2) ** 0.5
            if seg > 1e-9 and d <= seg:
                x, y = a[0] + (b[0] - a[0]) * d / seg, a[1] + (b[1] - a[1]) * d / seg
                break
            d -= seg
        name = f"amrpos:{vid}:{self.t:.0f}"
        L.stations[name] = (x, y)
        # 통로 경로 계산용 베이: 같은 베이 통로 위면 그 베이, 아니면 가까운 쪽 끝점의 베이
        bay = L._bay_at(dst, L.point(dst)) if u >= 0.5 else L._bay_at(src, L.point(src))
        if bay is not None:
            L.bay_of[name] = bay
        st.update(phase="idle", at=name, src=None)
        self.d.vehicles[vid].position = name

    def stage(self, mv):
        st = self.vstate[mv.vehicle]
        if st["phase"] == "idle":
            u = self._undock(mv.vehicle, mv.target, leave=True)
            st.update(phase="to_stage", target=mv.target, t0=self.t + u, src=st["at"],
                      until=self.t + u + self.layout.amr_travel(st["at"], mv.target))

    def step_vehicle(self, vid):
        st = self.vstate[vid]
        oht = vid.startswith("oht")
        if not oht:
            return self.step_amr(vid)
        if st["phase"] == "idle":
            return
        if oht:
            if st["phase"] in ("to_pick", "to_drop") and not self.fleet.arrived(vid):
                return
            if st["phase"] in ("pick", "drop") and not self.fleet.hoist_done(vid, self.t):
                return
        elif self.t < st["until"]:
            return
        v = self.d.vehicles[vid]
        if st["phase"] == "to_stage":
            st.update(phase="idle", at=st["target"])
            v.position = st["target"]
            return
        job = self.d.pool.jobs.get(st["job"])
        if job is None or job.vehicle != vid or job.status in (JobStatus.DONE, JobStatus.CANCELED):
            st.update(phase="idle", job=None)
            if oht:
                self.fleet.clear(vid)
            return
        if st["phase"] == "to_pick":
            st["at"] = job.source
            st.setdefault("t_arr", self.t)
            if not oht:
                v.position = job.source
            if not self._pickable(job.pod, job.source):
                return                       # 예측 배차: 처리 끝날 때까지 포트 위에서 대기
            self.d.picked_up(job.id, self.t)
            st["t_arr"] = st.get("t_arr") or self.t
            if oht:
                self.fleet.start_hoist(vid, self.t)
                x = self._e84_delay()
                if x:
                    o = self.fleet.v[vid]
                    o.hoist.append(("E84", o.hoist[-1][1] + x))
            st.update(phase="pick", until=self.t + self.layout.amr_handling)
        elif st["phase"] == "pick":
            lot = self._take(job.pod, job.source)
            st["lot"] = lot
            if oht:
                self.fleet.v[vid].carry = True
                self.fleet.end_hoist(vid)
                e, s = self.ports[job.destination]
                self.fleet.go(vid, e, s, self.cfg.mode == "C" and lot.hot)
                o = self.fleet.v[vid]
                st.update(phase="to_drop", t_pickdone=self.t, w0=o.blocked_t + o.zone_wait_t, odo0=o.odo)
            else:
                st.update(phase="to_drop", t0=self.t,
                          until=self.t + self.layout.amr_travel(job.source, job.destination))
        elif st["phase"] == "to_drop":
            st["at"] = job.destination
            st["t_load"] = self.t - st.get("t_pickdone", self.t)
            if oht and self.t >= self.cfg.warmup + 60:
                # SMAT2022 논문 Table 4와 같은 정의: 실은 채 이동 시간 = 순수 주행 + 다른 OHT 때문에 선 시간
                o = self.fleet.v[vid]
                w = max(0.0, o.blocked_t + o.zone_wait_t - st.get("w0", 0.0))
                self.log.setdefault("loaded", []).append((st["t_load"], min(w, st["t_load"]),
                                                          self.layout.rail.free_time(job.source, job.destination),
                                                          o.odo - st.get("odo0", o.odo)))
            if oht:
                self.fleet.start_hoist(vid, self.t, drop=True)
                x = self._e84_delay()
                if x:
                    o = self.fleet.v[vid]
                    o.hoist.append(("E84", o.hoist[-1][1] + x))
            st.update(phase="drop", until=self.t + self.layout.amr_handling)
        elif st["phase"] == "drop":
            lot = st.pop("lot")
            self._delivered(job, lot, oht=True, st=st)
            st.update(phase="idle", job=None)
            for k in ("t_go", "t_arr", "t_load", "t_pickdone"):
                st.pop(k, None)
            self.fleet.v[vid].carry = False
            self.fleet.end_hoist(vid)
            self.fleet.clear(vid)
            self.need_plan = True

    def _delivered(self, job, lot, oht, st=None):
        """하역 완료: 랏을 목적지에 놓고, 지표 기록, 배차 엔진에 완료 보고."""
        src, ready = lot.req[0], lot.req[1]
        kind = lot.req[3]
        self._put(lot, job.destination)
        if kind == "complete":
            # 완료 포트 = 웨이퍼 출하. CONWIP: 같은 랏이 새 랏으로 투입 포트에서 다시 시작
            lot.state = "stk"
            grp = self.routes[lot.route][0]["group"]
            q = self.stk_q.get(grp)
            if q and lot in q:
                q.remove(lot)
            commit = min(self.commit, key=lambda c: self.layout.rail.free_time(job.destination, f"{c}#0"))
            lot.where = commit
            self.stk_q.setdefault(grp, []).append(lot)
            self.dirty.add(grp)
        if self.t >= self.cfg.warmup:
            dt = self.t - ready
            self.log["deliv"].append(dt)
            self.log["moves"] += 1
            self.log["t2t"] += job.destination.split("#")[0] in self.tools and src.split("#")[0] in self.tools
            if not oht:
                self.log["amr_moves"] += 1
            if lot.hot:
                self.log["hot_deliv"].append(dt)
            if oht and st is not None and "t_go" in st:
                self.log.setdefault("parts", []).append(
                    (max(0.0, st["t_go"] - ready), st["t_arr"] - st["t_go"], st.get("t_load", 0.0)))
        self.d.complete(job.id, self.t)


    # ---- AMR: 최대 4개 적재 순회 ----------------------------------------------
    def _undock(self, vid, port, leave=False):
        """도킹해 있는 자리에서 다른 곳으로 떠나려면 도킹 나오기(후진 1.2 m @ 0.04 m/s)가 먼저 필요."""
        st = self.vstate[vid]
        left = st.get("undock_until", 0.0) - self.t
        if left > 0:
            return left
        dk = st.get("docked")
        if dk is None or dk == port:
            return 0.0
        if leave:
            st["docked"] = None
            st["undock_until"] = self.t + self.layout.amr_dock
        return self.layout.amr_dock

    def _amr_next(self, vid):
        """순회 다음 정차지로 출발. 없으면 대기."""
        st = self.vstate[vid]
        v = self.d.vehicles[vid]
        while st["tour"]:
            kind, jid = st["tour"][0]
            job = self.d.pool.jobs.get(jid)
            if kind == "P" and (job is None or job.vehicle != vid or job.status in (JobStatus.DONE, JobStatus.CANCELED)):
                st["tour"].pop(0)            # 다른 차량이 가져간 작업 (핫 랏 선점 등)
                st["tour"] = [x for x in st["tour"] if x != ("D", jid)]
                continue
            if kind == "D" and all(j_ != jid for j_, _ in st["load"]):
                st["tour"].pop(0)            # 싣지 못한 작업의 하역 정차는 건너뜀
                continue
            port = job.source if kind == "P" else job.destination
            u = self._undock(vid, port, leave=True)
            tt = u + self.layout.amr_travel(st["at"], port, len(st["load"]))
            st.update(phase="move", src=st["at"], dst=port, t0=self.t + u, until=self.t + tt, job=jid)
            return
        st.update(phase="idle", job=None, load=[], tour=[])
        v.busy_until, v.busy_end_position = self.t, None
        self.need_plan = True

    def _amr_order(self, vid, picks, load):
        """픽업은 가까운 순, 하역은 핫 랏 먼저 그다음 가까운 순. (순서, 작업별 하역 예상 시각, 끝 위치, 끝 시각)."""
        st = self.vstate[vid]
        jobs = self.d.pool.jobs
        L = self.layout
        here = st["at"]
        t = st["until"] if st["phase"] in ("move", "handle") and st["until"] > self.t else self.t
        t = max(t, st.get("undock_until", 0.0))
        if st["phase"] == "move":
            here = st["dst"]
        picks = [x for x in picks if x[1] in jobs]
        order, eta, n = [], {}, len(load)
        # 도킹 상태: 지금 도킹 중인 자리 (이동 중이면 도착 후 도킹 들어감 → 그 작업 시간은 아래 정차에서 셈)
        docked = st.get("docked") if st["phase"] != "move" else None

        def stop(port, n):
            nonlocal here, t, docked
            if docked == port:
                t += L.amr_arm_per                                   # 같은 자리 연속 작업: 팔만
            else:
                t += (L.amr_dock if docked else 0.0) + L.amr_travel(here, port, n)
                t += L.amr_dock + L.amr_arm_base + L.amr_arm_per     # 도킹 들어가기 + 팔
            here, docked = port, port

        while picks:
            nxt = min(picks, key=lambda x: L.amr_travel(here, jobs[x[1]].source))
            picks.remove(nxt)
            j = jobs[nxt[1]]
            if docked != j.source:
                t += (L.amr_dock if docked else 0.0) + L.amr_travel(here, j.source, n)
                t = max(t, j.ready_time) + L.amr_dock + L.amr_arm_base + L.amr_arm_per
            else:
                t = max(t, j.ready_time) + L.amr_arm_per
            here, docked = j.source, j.source
            n += 1
            order.append(nxt)
        drops = [jid for jid in list(load) + [x[1] for x in order] if jid in jobs]
        hot = {jid for jid in drops if jobs[jid].priority.value == 0}
        while drops:
            nxt = min(drops, key=lambda k: (k not in hot, L.amr_travel(here, jobs[k].destination)))
            drops.remove(nxt)
            j = jobs[nxt]
            stop(j.destination, n)
            n -= 1
            eta[nxt] = t
            order.append(("D", nxt))
        return order, eta, here, t

    def _oht_service(self, src, dst):
        """OHT가 src에서 집어 dst에 내릴 때까지: 집기 호이스트(실은 채 상승) + 실은 채 레일 주행 + 내리기 호이스트(실은 채 하강).
        실은 차는 가감속이 drive_factor배라 출발·정지 손실이 그만큼 늘어난다."""
        hs, T = self.cfg.hoist, self.T
        pick = sum(t for _, t in hs.phases(up_loaded=hs.weight_effect))
        drop = sum(t for _, t in hs.phases(down_loaded=hs.weight_effect))
        run = self.layout.rail.free_time(src, dst)
        if hs.weight_effect:
            kf = hs.drive_factor
            run += (T.vmax / (2 * T.acc) + T.vmax / (2 * T.dec)) * (1 / kf - 1)
        return pick + run + drop

    def _oht_bound(self, j):
        """같은 작업을 OHT가 했을 때의 대략 하역 시각 (배정 대기 30초 + 빈차 이동 없음 가정 + 호이스트 2회)."""
        L = self.layout
        return max(j.ready_time, self.t) + 30.0 + self._oht_service(j.source, j.destination)

    def _amr_replan(self, vid):
        st = self.vstate[vid]
        jobs = self.d.pool.jobs
        picks = [x for x in st["tour"] if x[0] == "P"]
        load = [jid for jid, _ in st["load"]]
        # 현재 위치 기준으로 다시 짠다 (step_amr에서 호출될 때는 이동/작업이 끝난 시점)
        ph = st["phase"]; st["phase"] = "idle"
        order, eta, here, t = self._amr_order(vid, picks, load)
        st["phase"] = ph
        st["tour"] = order
        v = self.d.vehicles[vid]
        v.busy_until, v.busy_end_position = t, here
        for jid, _ in st["load"]:
            if jid in jobs:
                jobs[jid].deliver_eta = eta.get(jid, t)

    def _amr_claim(self, vid):
        """같은 곳에 준비된(또는 30초 안에 끝나는) 재고를 더 싣는다. 몇 개 실을지는 그때 재고에 달림."""
        st = self.vstate[vid]
        cap = self.cfg.amr_slots - len(st["load"]) - sum(1 for k, _ in st["tour"] if k == "P")
        if cap <= 0:
            return
        here = st["at"]
        cands = []
        for j in self.d.pool.open_jobs():
            if j.vehicle == vid or j.ready_time > self.t + self.cfg.amr_batch_radius + 30:
                continue
            d_pick = self.layout.amr_travel(here, j.source)
            # 근처(반경) + AMR이 도착할 때쯤(30초 이내 대기) 준비될 재고만. 예측 작업(장비 곧 완료)도 포함
            if d_pick > self.cfg.amr_batch_radius or j.ready_time > self.t + d_pick + 30 or not self._amr_ok(j):
                continue
            if j.status is JobStatus.EN_ROUTE:
                # 이미 출발한 OHT보다 AMR이 확실히 먼저 집을 수 있을 때만 넘겨받는다
                if not (j.vehicle or "").startswith("oht") or \
                        (j.pickup_eta or self.t) - self.t < d_pick + self.layout.amr_stop_time(1) + 20:
                    continue
            cands.append((j.priority.value, d_pick, j))
        cands.sort(key=lambda x: (x[0], x[1]))
        # 하나씩 넣어 보고, 이미 실은/실을 어떤 작업도 'OHT가 했을 때'보다 늦어지지 않을 때만 받는다
        picks = [x for x in st["tour"] if x[0] == "P"]
        load = [jid for jid, _ in st["load"]]
        _, base, _, _ = self._amr_order(vid, picks, load)
        chosen = []
        for _, _, j in cands:
            if len(chosen) >= cap:
                break
            trial = picks + [("P", x.id) for x in chosen] + [("P", j.id)]
            _, eta, _, _ = self._amr_order(vid, trial, load)
            jobs = self.d.pool.jobs
            ok = all(eta[k] <= max(self._oht_bound(jobs[k]) + self.cfg.amr_batch_slack, base.get(k, 0.0)) + 1e-6 for k in eta)
            if ok:
                chosen.append(j)
                base = eta
        for j in chosen:
            prev = j.vehicle
            if prev and prev.startswith("oht") and j.status is JobStatus.EN_ROUTE:
                ost = self.vstate[prev]
                if ost["job"] == j.id and ost["phase"] == "to_pick":
                    ost.update(phase="idle", job=None)      # OHT는 풀려서 다음 작업을 받는다
                    self.fleet.clear(prev)
                if self.t >= self.cfg.warmup:
                    self.log["amr_takeover"] = self.log.get("amr_takeover", 0) + 1
            j.vehicle, j.status, j.pinned = vid, JobStatus.EN_ROUTE, True
            st["tour"].append(("P", j.id))
            if self.t >= self.cfg.warmup:
                self.log["amr_claims"] = self.log.get("amr_claims", 0) + 1

    def step_amr(self, vid):
        st = self.vstate[vid]
        if st["phase"] == "idle" or self.t < st["until"]:
            return
        v = self.d.vehicles[vid]
        if st["phase"] == "to_stage":
            st.update(phase="idle", at=st["target"])
            v.position = st["target"]
            return
        kind, jid = st["tour"][0] if st.get("tour") else (None, None)
        job = self.d.pool.jobs.get(jid) if jid else None
        if st["phase"] == "move":
            st["at"] = st["dst"]
            v.position = st["dst"]
            if kind == "P":
                if job is None or job.vehicle != vid or job.status in (JobStatus.DONE, JobStatus.CANCELED):
                    st["tour"].pop(0)
                    st["tour"] = [x for x in st["tour"] if x != ("D", jid)]
                    return self._amr_next(vid)
                if not self._pickable(job.pod, job.source):
                    return                       # 곧 끝날 랏: 로드포트 앞에서 대기 (미리 와 있음)
                self.d.picked_up(job.id, self.t)
            dk = st.get("docked") == st["at"]
            st["docked"] = st["at"]
            st.update(phase="handle", until=self.t + self.layout.amr_stop_time(1, docked=dk) + self._e84_delay())
            return
        if st["phase"] == "handle":
            st["tour"].pop(0)
            if kind == "P":
                lot = self._take(job.pod, job.source)
                st["load"].append((jid, lot))
                self._amr_claim(vid)
                if self.t >= self.cfg.warmup:
                    self.log["amr_max_load"] = max(self.log.get("amr_max_load", 0), len(st["load"]))
            else:
                lot = next(l for j_, l in st["load"] if j_ == jid)
                st["load"] = [(j_, l) for j_, l in st["load"] if j_ != jid]
                if self.t >= self.cfg.warmup:
                    self.log.setdefault("amr_load_at_drop", []).append(len(st["load"]) + 1)
                self._delivered(job, lot, oht=False)
            self._amr_replan(vid)
            self._amr_next(vid)

    def step_breakdowns(self):
        while self.breakdowns and self.t >= self.breakdowns[0]:
            self.breakdowns.pop(0)
            # 인터베이 위를 달리던 빈 OHT 고장 → 뒤 차량이 줄줄이 막힘
            cands = [k for k, s in self.vstate.items() if k.startswith("oht") and k not in self.broken
                     and s["phase"] in ("idle", "to_pick")
                     and self.T.e_bay[self.fleet.v[k].e].startswith("InterBay")]
            if not cands:
                continue
            vid = self.rng.choice(cands)
            st = self.vstate[vid]
            if st["job"]:
                job = self.d.pool.jobs.get(st["job"])
                if job is not None and not job.locked:
                    self.d.requeue(job.id, job.ready_time)
                st.update(phase="idle", job=None)
            self.fleet.clear(vid)
            self.fleet.breakdown(vid, self.t + 300)
            self.d.vehicles[vid].fault = True
            self.broken[vid] = self.t + 300
        for vid, end in list(self.broken.items()):
            if self.t >= end:
                self.d.vehicles[vid].fault = False
                del self.broken[vid]

    # ---- OHT 신호 (OCS → 관제) -------------------------------------------------
    def signals(self):
        out = []
        T = self.T
        for vid, o in self.fleet.v.items():
            bay = T.e_bay[o.e]
            if o.mode == "HOIST":
                state, until = "HOISTING", o.hoist[-1][1]
            elif o.mode == "DOWN":
                state, until = "STOPPED", o.stop_until
            elif o.why in ("leader", "zone") and o.v < 0.05:
                state, until = "QUEUED", 0.0
            else:
                state, until = "MOVING", 0.0
            seg = f"merge:{bay}" if o.why == "zone" else bay
            out.append(OhtSignal(vid, seg, state, cell=o.e, until=until, offset=o.s))
        return out

    # ---- 실행 ----------------------------------------------------------------
    def step(self):
        """1초 진행: 공정 1회, 배차(주기), OHT 운동 dt 단위 여러 번."""
        self.step_breakdowns()
        self.step_exceptions()
        self.step_tools()
        if self.do_reroute and self.t >= self.next_reroute:
            self._reroute_down()
            self.next_reroute = self.t + 30.0
        mode_c = self.cfg.mode == "C"
        if self.t >= self.next_plan:
            for vid, o in self.fleet.v.items():
                self.d.vehicles[vid].position = f"e:{o.e}:{o.s:.2f}"
            plan = self.d.plan(self.t, self.signals() if mode_c else None)
            self.bay_risk = plan.bay_risk
            for a in plan.dispatch_now:
                self.dispatch(a)
            for mv in plan.staging:
                self.stage(mv)
            handed = mode_c and self.cfg.amr_handoff and self._handoff()
            if mode_c and self.cfg.idle_rebalance and self.t >= self.next_rebal:
                self._rebalance_idle()
                self.next_rebal = self.t + self.cfg.idle_rebalance
            if self.regular and mode_c:
                self._amr_home()
            self.need_plan = False
            self.next_plan = self.t + (self.cfg.plan_every if mode_c else 1.0)
            if handed:
                self.next_plan = self.t + 1.0        # 풀린 OHT에 바로 다음 우선순위 작업 배정
        if self.cfg.oht_dynamic_route and self.t >= self.next_route:
            self.T.set_traffic(self._block_traffic(self.fleet.traffic(self.t)))
            self.layout.rail._paths.clear()
            self.layout.rail._delay.clear()
            self.fleet.reroute()
            self.next_route = self.t + self.cfg.oht_dynamic_route
        n = max(1, round(1.0 / self.cfg.dt))
        for k in range(n):
            self.fleet.step(self.t + k * self.cfg.dt)
            for vid in self.vstate:
                self.step_vehicle(vid)
        self.t += 1.0
        if self.t == self.cfg.warmup:
            for o in self.fleet.v.values():
                o.blocked_t = o.zone_wait_t = 0.0

    def run(self) -> dict:
        end = self.cfg.warmup + self.cfg.duration
        while self.t < end:
            self.step()
        return self.kpis()

    def _parts(self):
        p = self.log.get("parts", [])
        return {"oht_assign_wait_s": _mean([x[0] for x in p]), "oht_empty_travel_s": _mean([x[1] for x in p]),
                "oht_loaded_travel_s": _mean([x[2] for x in p])}

    def kpis(self) -> dict:
        hrs = self.cfg.duration / 3600
        d = sorted(self.log["deliv"]) or [0.0]
        hot = self.log["hot_deliv"]
        tools = list(self.tools.values())
        F = self.fleet.v.values()
        n = len(self.fleet.v)
        span = max(1.0, self.t - self.cfg.warmup)
        return {
            "seed": self.cfg.seed, "mode": self.cfg.mode, "n_oht": n,
            "moves_per_h": self.log["moves"] / hrs,
            "steps_per_h": self.log["steps_done"] / hrs,
            "delivery_avg_s": statistics.mean(d),
            "delivery_p95_s": d[int(0.95 * (len(d) - 1))],
            "hot_delivery_avg_s": statistics.mean(hot) if hot else float("nan"),
            "qtime_violations": self.log["qviol"],
            "tool_wait_transport_h": sum(t.trans_t for t in tools) / 3600,
            "oht_blocked_pct": 100 * sum(o.blocked_t for o in F) / (n * span),
            "oht_zone_wait_pct": 100 * sum(o.zone_wait_t for o in F) / (n * span),
            "amr_moves": self.log["amr_moves"],
            "amr_event_moves": sum(self.log.get("amr_event", {}).values()),
            "amr_avg_load": _mean(self.log.get("amr_load_at_drop", [])),
            "amr_max_load": self.log.get("amr_max_load", 0),
            "amr_batch_claims": self.log.get("amr_claims", 0),
            "amr_handoff": self.log.get("amr_handoff", 0),
            "amr_handoff_hot": self.log.get("amr_handoff_hot", 0),
            "t2t_pct": 100 * self.log["t2t"] / max(1, self.log["moves"]),
            "tool_down_pct": 100 * sum(t.down_t for t in tools) / (len(tools) * span),
            "tool_busy_pct": 100 * sum(t.busy_t for t in tools) / (len(tools) * span),
            "tool_breakdowns": self.log.get("tool_bd", 0), "tool_pms": self.log.get("tool_pm", 0),
            "reroutes": self.log.get("reroute", 0),
            "oht_failures": self.log.get("oht_failures", 0), "e84_errors": self.log.get("e84_errors", 0),
            "rail_blocks": self.log.get("rail_blocks", 0),
            "oht_loaded_total_s": _mean([x[0] for x in self.log.get("loaded", [])]),
            "oht_loaded_wait_s": _mean([x[1] for x in self.log.get("loaded", [])]),
            **self._parts(),
        }


def _mean(xs):
    return statistics.mean(xs) if xs else 0.0


def run(seed=0, mode="C", **kw) -> dict:
    return RealFabSim(RealConfig(seed=seed, mode=mode, **kw)).run()
