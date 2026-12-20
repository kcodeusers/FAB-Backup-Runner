import itertools
import random

import pytest

from fbr_dispatch import (Job, JobStatus, OhtSignal, Priority, Vehicle, VehicleKind, default_layout,
                          make_dispatcher)
from fbr_dispatch import hungarian
from fbr_dispatch.dispatcher import DispatchConfig
from fbr_dispatch.rail import RailNetwork

AMR, OHT = VehicleKind.AMR, VehicleKind.OHT


def build(mode="C", vehicles=()):
    d = make_dispatcher(mode, default_layout())
    for v in vehicles:
        d.upsert_vehicle(v)
    return d


def test_hungarian_fallback_matches_bruteforce(monkeypatch):
    import builtins
    real_import = builtins.__import__

    def no_scipy(name, *a, **k):
        if name.startswith("scipy"):
            raise ImportError
        return real_import(name, *a, **k)

    monkeypatch.setattr(builtins, "__import__", no_scipy)
    rng = random.Random(1)
    for n, m in [(3, 3), (3, 5), (5, 3), (4, 4)]:
        cost = [[rng.uniform(0, 100) for _ in range(m)] for _ in range(n)]
        pairs = hungarian.linear_sum_assignment(cost)
        got = sum(cost[r][c] for r, c in pairs)
        k = min(n, m)
        best = min(sum(cost[r][c] for r, c in zip(rows, cols))
                   for rows in itertools.permutations(range(n), k)
                   for cols in [tuple(range(m))[:k]] for cols in itertools.permutations(range(m), k)
                   if True) if False else None
        # 작은 크기에서 전수 탐색
        best = float("inf")
        if n <= m:
            for cols in itertools.permutations(range(m), n):
                best = min(best, sum(cost[r][cols[r]] for r in range(n)))
        else:
            for rows in itertools.permutations(range(n), m):
                best = min(best, sum(cost[rows[c]][c] for c in range(m)))
        assert got == pytest.approx(best)


def test_hot_lot_gets_the_only_vehicle_first():
    d = build(vehicles=[Vehicle("amr_1", AMR, "tool_1")])
    d.add_job(Job("n1", "p1", "tool_1", "tool_2", ready_time=0, created_at=0))
    d.add_job(Job("h1", "p2", "tool_1", "tool_2", ready_time=0, priority=Priority.HOT, created_at=1))
    plan = d.plan(0)
    assert [a.job_id for a in plan.dispatch_now] == ["h1"]


def test_reservation_departs_just_in_time():
    d = build(vehicles=[Vehicle("amr_1", AMR, "stocker")])
    d.add_job(Job("r1", "p1", "tool_2", "tool_3", ready_time=100))
    plan = d.plan(0)
    a = plan.assignments[0]
    travel = d.layout.amr_travel("stocker", "tool_2")
    assert a.depart_time == pytest.approx(100 - d.cost.w.arrival_margin - travel)
    assert plan.dispatch_now == []                      # 아직 출발 안 함
    assert d.pool.jobs["r1"].status is JobStatus.RESERVED
    plan = d.plan(a.depart_time)
    assert [x.job_id for x in plan.dispatch_now] == ["r1"]


def test_completion_frees_vehicle_at_destination_and_chains_next_job():
    d = build(vehicles=[Vehicle("amr_1", AMR, "stocker")])
    d.add_job(Job("j1", "p1", "stocker", "tool_1", ready_time=0))
    d.add_job(Job("j2", "p2", "tool_1", "tool_2", ready_time=0, created_at=1))
    plan = d.plan(0)
    first = plan.dispatch_now[0].job_id
    d.start(first, 0)
    d.picked_up(first, 30)
    # 실은 동안에도 다음 작업이 '곧 빌 차'로 예약됨
    plan = d.plan(31)
    other = "j2" if first == "j1" else "j1"
    assert any(a.job_id == other and a.vehicle == "amr_1" for a in plan.assignments)
    assert plan.dispatch_now == []
    d.complete(first, 80)
    v = d.vehicles["amr_1"]
    assert v.position == d.pool.get(first).destination and v.busy_until == 80
    plan = d.plan(80)
    assert [a.job_id for a in plan.dispatch_now] == [other]
    assert first not in {j.id for j in d.pool.open_jobs()}


def test_congested_oht_loses_to_amr():
    d = build(vehicles=[Vehicle("oht_1", OHT, "tool_1"), Vehicle("amr_1", AMR, "tool_1")])
    d.add_job(Job("j1", "p1", "tool_2", "tool_3", ready_time=0))
    calm = d.plan(0)
    assert calm.assignments[0].vehicle == "oht_1"
    # 같은 상황, bay_b에 호이스트 정차·정지 OHT
    d2 = build(vehicles=[Vehicle("oht_1", OHT, "tool_1"), Vehicle("amr_1", AMR, "tool_1")])
    d2.add_job(Job("j1", "p1", "tool_2", "tool_3", ready_time=0))
    sig = [OhtSignal("x1", "bay_b", "STOPPED"), OhtSignal("x2", "merge:bay_b", "HOISTING"),
           OhtSignal("x3", "bay_b", "HOISTING")]
    jam = d2.plan(0, sig)
    assert jam.assignments[0].vehicle == "amr_1"
    assert jam.bay_risk["bay_b"] > calm.bay_risk.get("bay_b", 0)


def test_idle_amr_is_staged_to_risky_bay():
    d = build(vehicles=[Vehicle("amr_1", AMR, "stocker"), Vehicle("amr_2", AMR, "shipping")])
    sig = [OhtSignal("x1", "bay_b", "STOPPED"), OhtSignal("x2", "bay_b", "HOISTING")]
    plan = d.plan(0, sig)
    assert len(plan.staging) == 1 and plan.staging[0].target == "staging:bay_b"
    # 다음 주기에 중복 선배치하지 않음
    assert d.plan(1, sig).staging == []


def test_hot_lot_preempts_enroute_normal_job():
    d = build(vehicles=[Vehicle("amr_1", AMR, "tool_1")])
    d.add_job(Job("n1", "p1", "tool_3", "shipping", ready_time=0))
    plan = d.plan(0)
    d.start("n1", 0)
    d.add_job(Job("h1", "p9", "tool_1", "tool_2", ready_time=1, priority=Priority.HOT))
    plan = d.plan(1)
    assert [a.job_id for a in plan.dispatch_now] == ["h1"]
    assert "n1" in plan.preempted
    assert d.pool.jobs["n1"].status is JobStatus.PLANNED


def test_normal_job_does_not_steal_enroute_vehicle():
    d = build(vehicles=[Vehicle("amr_1", AMR, "tool_1")])
    d.add_job(Job("n1", "p1", "tool_3", "shipping", ready_time=0))
    d.plan(0)
    d.start("n1", 0)
    d.add_job(Job("n2", "p2", "tool_1", "tool_2", ready_time=1))
    plan = d.plan(1)
    assert plan.preempted == [] and d.pool.jobs["n1"].status is JobStatus.EN_ROUTE


def test_mode_a_uses_only_oht_on_request_fifo():
    d = build("A", [Vehicle("oht_1", OHT, "stocker"), Vehicle("amr_1", AMR, "tool_1")])
    d.add_job(Job("future", "p1", "tool_1", "tool_2", ready_time=50))
    d.add_job(Job("now", "p2", "tool_2", "tool_3", ready_time=0))
    plan = d.plan(0)
    assert [(a.job_id, a.vehicle) for a in plan.dispatch_now] == [("now", "oht_1")]


def test_unreachable_hot_job_does_not_reassign_enroute_normal():
    d = build(vehicles=[Vehicle("working", OHT, "shipping"), Vehicle("idle", OHT, "tool_3")])
    d.cfg.oht_job_ok = lambda job: job.priority is not Priority.HOT
    d.cfg.switch_threshold = 1.0
    normal = d.add_job(Job("n", "p", "tool_3", "shipping", 0, status=JobStatus.EN_ROUTE, vehicle="working"))
    d.add_job(Job("h", "hp", "tool_1", "tool_2", 0, priority=Priority.HOT))
    d.plan(1)
    assert (normal.vehicle, normal.status) == ("working", JobStatus.EN_ROUTE)


def test_mode_b_respects_port_access():
    dispatcher = make_dispatcher("B", default_layout(), config=DispatchConfig(amr_stations={"tool_1"}))
    dispatcher.upsert_vehicle(Vehicle("amr_1", AMR, "tool_1"))
    dispatcher.add_job(Job("n", "p", "tool_1", "tool_2", 0))
    assert dispatcher.plan(0).assignments == []


def test_dispatching_a_staged_amr_frees_the_stage():
    d = build(vehicles=[Vehicle("v1", AMR, "tool_1", staging_target="staging:bay_b"),
                        Vehicle("v2", AMR, "shipping")])
    d.add_job(Job("j", "p", "tool_1", "tool_2", 0, status=JobStatus.RESERVED, vehicle="v1"))
    d.start("j", 0)
    assert d.vehicles["v1"].staging_target is None
    sig = [OhtSignal("x1", "bay_b", "STOPPED"), OhtSignal("x2", "bay_b", "HOISTING")]
    assert [staged.vehicle for staged in d.plan(1, sig).staging] == ["v2"]


def test_finished_blocker_does_not_delay_later_cell_of_team_graph():
    rail = RailNetwork()
    a, b = rail.cell_of("stocker"), rail.cell_of("tool_1")
    nodes = [a]
    while nodes[-1] != b:
        nodes.append(rail.next_hop(nodes[-1], b))
    later = nodes[len(nodes) // 2]
    arrival = sum(rail.cell_time[cell] for cell in nodes[1:nodes.index(later)])
    assert arrival > 0
    rail.set_blockers(0.0, {later: arrival / 2})
    assert rail.path_delay(a, b) == 0.0
    rail.set_blockers(0.0, {later: arrival + 2})
    assert rail.path_delay(a, b) == pytest.approx(2.0)
