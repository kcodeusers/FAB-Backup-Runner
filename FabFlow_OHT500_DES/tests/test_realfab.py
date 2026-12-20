"""실제 팹(SMAT2022) 시뮬 스모크 테스트. 기본 데이터셋 4가 없으면 해당 데이터를 쓰는 테스트만 건너뛴다
(만들기: git clone https://github.com/kwoo-lee/SMAT2022 && python3 tools/build_smat_fab.py SMAT2022)."""
import random

import pytest

from realfab.track import DATA

DS4 = DATA.with_name("fab_smat2022_ds4.json")
requires_ds4 = pytest.mark.skipif(not DS4.exists(), reason="data/fab_smat2022_ds4.json 없음")


@requires_ds4
def test_track_matches_smat2022():
    from realfab.track import Track
    T = Track(DS4)
    assert 11.0e3 < sum(T.e_len) < 11.5e3          # 레일 11.2 km
    assert len(T.merge_nodes) == 566 and len(T.diverge_nodes) == 566
    assert T.vmax == 5.0 and T.acc == 2.0 and T.dec == 3.5


@requires_ds4
def test_single_oht_kinematics_match_estimate():
    from realfab.oht import OhtFleet
    from realfab.track import Track
    T = Track(DS4)
    rng = random.Random(3)
    for _ in range(3):
        e0, te = rng.randrange(T.n_edges), rng.randrange(T.n_edges)
        F = OhtFleet(T, [(e0, 0.0)], random.Random(0))
        F.go("oht_000", te, T.e_len[te] / 2)
        t = 0.0
        while not F.arrived("oht_000") and t < 2000:
            F.step(t)
            t += F.dt
        est = T.time(e0, 0.0, te, T.e_len[te] / 2)
        assert abs(t - est) / est < 0.15              # 가감속·곡선 감속 반영한 ETA가 실제 주행과 15% 이내


def test_hoist_phases_sum_to_25s():
    from realfab.oht import HoistSpec
    assert HoistSpec().total == pytest.approx(25.0)


@requires_ds4
def test_fleet_500_no_gridlock():
    from realfab.fab import RealConfig, RealFabSim
    s = RealFabSim(RealConfig(mode="C", warmup=60, duration=240))
    k = s.run()
    moving = sum(o.v > 0.05 for o in s.fleet.v.values())
    assert moving > 200                               # 교착 없이 절반 가까이 달리는 중
    assert k["moves_per_h"] > 300


@requires_ds4
def test_closed_bay_rejects_empty_entry_but_allows_loaded_completion():
    from realfab.oht import OhtFleet
    from realfab.track import Track
    track = Track(DS4)
    edge, entry = next((e, ne) for e, bay in enumerate(track.e_bay) if bay.startswith("InterBay")
                       for ne in track.out[track.e_to[e]] if not track.e_bay[ne].startswith("InterBay"))
    fleet = OhtFleet(track, [(edge, track.e_len[edge] - 0.1)], random.Random(0))
    vehicle = fleet.v["oht_000"]
    fleet.set_blocked_bays({track.e_bay[entry]})
    vehicle.path = [entry]
    fleet._advance(vehicle, 0.2)
    assert vehicle.e == edge
    assert vehicle.s == pytest.approx(track.e_len[edge])
    vehicle.carry = True
    fleet._advance(vehicle, 0.2)
    assert vehicle.e == entry


@requires_ds4
def test_oht_can_reach_zero_offset_on_next_ds4_edge():
    from realfab.oht import OhtFleet
    from realfab.track import Track
    track = Track(DS4)
    edge = next(e for e, n in enumerate(track.e_to) if track.node_ztype[n] != 1 and track.out[n])
    target = track.out[track.e_to[edge]][0]
    fleet = OhtFleet(track, [(edge, max(0, track.e_len[edge] - 0.1))], random.Random(0))
    fleet.go("oht_000", target, 0.0)
    for step in range(40):
        fleet.step(step * fleet.dt)
        if fleet.arrived("oht_000"):
            break
    assert fleet.arrived("oht_000")


@requires_ds4
def test_ds4_live_blocker_counts_once_and_only_ahead_of_pickup():
    from fbr_dispatch import OhtSignal
    from realfab.layout import RealRail
    from realfab.track import Track
    track = Track(DS4)
    edge = next(e for e, length in enumerate(track.e_len) if length > 8)
    rail = RealRail(track, {"start": (edge, 1.0), "pickup": (edge, 5.0)})
    rail.set_blocker_signals(0, [OhtSignal("past", "bay", "STOPPED", cell=edge, until=100, offset=6.0),
                                 OhtSignal("ahead", "bay", "STOPPED", cell=edge, until=20, offset=3.0)])
    assert rail.travel_time("start", "pickup") - rail.free_time("start", "pickup") == pytest.approx(
        20 - 2 / track.e_vmax[edge])
    following = next(ne for ne in track.out[track.e_to[edge]] if track.out[track.e_to[ne]])
    target = track.out[track.e_to[following]][0]
    rail.ports["next"] = (target, 0.0)
    position = (track.e_len[edge] - 0.1)
    rail.ports["near"] = (edge, position)
    track.set_traffic({following: 30})
    assert track.path(edge, position, target, 0.0)[0] == following
    rail.set_blocker_signals(0, [OhtSignal("blocked", "bay", "STOPPED", cell=following, until=30, offset=0.0)])
    assert rail.travel_time("near", "next") == pytest.approx(
        track.time(edge, position, target, 0.0, free_flow=True) + 30 - 0.1 / track.e_vmax[edge])


@requires_ds4
def test_ds4_backup_amr_and_physical_stop_override():
    from fbr_dispatch import Job, Priority
    from fbr_dispatch.model import StagingMove
    from realfab.fab import RealConfig, RealFabSim
    sim = RealFabSim(RealConfig(amr_role="backup", amr_handling=40, lots=3))
    tool = next(t for t in sim.tools.values() if len(t.ports) > 1)
    job = Job("job", "pod", tool.ports[0], tool.ports[1], 0)
    assert sim.layout.amr_travel(job.source, job.destination) <= sim.cfg.amr_max_travel
    assert not sim._amr_ok(job)
    job.priority = Priority.HOT
    assert sim._amr_ok(job)
    job.destination = "STB0#0"
    assert not sim._amr_ok(job)
    assert sim.layout.amr_stop_time() + sim.layout.amr_dock == pytest.approx(40)
    vid = next(iter(sim.amr_home))
    port = tool.ports[0]
    sim.vstate[vid].update(at=port, docked=port)
    stage = next(iter(sim.layout.staging))
    sim.stage(StagingMove(vid, stage, "regression test"))
    sim.t = sim.layout.amr_dock / 2
    sim._amr_stop_here(vid)
    assert sim._undock(vid, tool.ports[1], leave=True) == pytest.approx(sim.layout.amr_dock / 2)


@requires_ds4
def test_ds4_forecast_delay_updates_job_request_and_port_reservation():
    from realfab.fab import RealConfig, RealFabSim
    sim = RealFabSim(RealConfig(lots=10))
    tool = next(t for t in sim.tools.values() if any(l and l.state == "proc" for l in t.lp))
    lot = next(l for l in tool.lp if l and l.state == "proc")
    src = tool.ports[lot.port]
    # Register the same forecast the normal production step uses.
    sim._request(lot, src, lot.end, forecast=True)
    job = next(j for j in sim.d.pool.jobs.values() if j.pod == lot.id)
    dest = sim.port_tool.get(job.destination)
    before = job.ready_time
    tool.bd_next = sim.t
    sim._tool_events(tool, sim.t, 1)
    assert lot.end > before
    assert sim.d.pool.jobs[job.id] is job
    assert job.ready_time == lot.ready == lot.req[1] == lot.end
    if dest is not None:
        assert dest.resv[dest.ports.index(job.destination)] == lot.end


@requires_ds4
def test_ds4_timing_and_initial_lot_limits():
    from realfab.fab import RealConfig, RealFabSim
    with pytest.raises(ValueError, match="dt"):
        RealFabSim(RealConfig(dt=0.3))
    cfg = RealConfig(seed=11, lots=1, oht_breakdowns=4, duration=120)
    sim = RealFabSim(cfg)
    assert len(sim.lots) == 1
    assert len(sim.breakdowns) == 4
    assert all(cfg.warmup <= t <= cfg.warmup + cfg.duration for t in sim.breakdowns)


@requires_ds4
def test_ds4_track_and_failure_randomness_do_not_leak():
    from realfab.fab import RealConfig, RealFabSim
    a = RealFabSim(RealConfig(lots=1, e84_error_p=1.0))
    a.T.set_traffic({0: 50})
    b = RealFabSim(RealConfig(lots=1))
    assert b.T is not a.T and b.T.e_time == b.T.e_time0
    assert a._e84_delay() > 0
    a.oht_repair_rng.random()
    assert a.oht_failure_rng.random() == b.oht_failure_rng.random()


@requires_ds4
def test_ds4_candidate_limit_is_applied_after_excluding_busy_ohts():
    from fbr_dispatch import Job
    from realfab.fab import RealConfig, RealFabSim
    sim = RealFabSim(RealConfig(lots=1))
    tool = next(t for t in sim.tools.values() if len(t.ports) > 1)
    job = Job("job", "pod", tool.ports[0], tool.ports[1], 0)
    ohts = [sim.d.vehicles[vid] for vid in sim.fleet.v]
    candidates = sim.layout.oht_candidates(job, ohts, 0, 5)
    busy = {ohts[i].id for i in candidates}
    remaining = sim.d._candidates(job, ohts, 0, busy)
    assert len(remaining) == 5
    assert not busy.intersection(ohts[i].id for i in remaining)


@requires_ds4
def test_ds4_stb_handoff_is_refused_even_with_fast_pickup(monkeypatch):
    from fbr_dispatch import Job, JobStatus
    from realfab.fab import RealConfig, RealFabSim
    sim = RealFabSim(RealConfig(lots=1))
    oht = next(iter(sim.fleet.v))
    amr = next(iter(sim.amr_home))
    source = next(t.ports[0] for t in sim.tools.values())
    dest = next(port for port in sim.ports if port.startswith("STB"))
    job = Job("j", "pod", source, dest, 0, status=JobStatus.EN_ROUTE, vehicle=oht)
    sim.d.add_job(job)
    sim.vstate[oht].update(job=job.id, phase="to_pick")
    sim.fleet.v[oht].why = "leader"
    sim.vstate[amr]["at"] = source
    monkeypatch.setattr(sim.layout.rail, "travel_time", lambda *args: 10000.0)
    assert not sim._handoff()
    assert job.vehicle == oht


@requires_ds4
def test_legacy_lane_roundtrip_is_zero_at_same_real_ds4_port():
    from fbr_dispatch.amr_lanes import LaneGraph
    from realfab.fab import RealConfig, RealFabSim
    sim = RealFabSim(RealConfig(lots=1))
    bay, (x, y0, y1) = next(iter(sim.layout.aisles.items()))
    graph = LaneGraph([(x, y0), (x, y1)], [(0, 1, y1 - y0)])
    port = next(name for name, b in sim.layout.bay_of.items() if b == bay and sim.layout.point(name)[0] != x)
    point = sim.layout.point(port)
    assert graph.access(point)[2] > 0
    assert graph.route(point, point) == ([point, point], 0.0)
