from fbr_dispatch import Job, Vehicle, VehicleKind, fab_nnfc_layout, make_dispatcher
from fbr_dispatch.rail import STATION_XY, RailNetwork


def test_usd_rail_graph_is_connected_one_way_network():
    net = RailNetwork()
    assert len(net.merge_entry) == 48            # 합류점 24개 × 입력 2
    for a in STATION_XY:
        for b in STATION_XY:
            assert net.travel_time(a, b) < 400   # 모든 스테이션 사이 도달 가능
    # 일방통행: 왕복 시간이 다르다
    assert net.travel_time("stocker", "tool_1") != net.travel_time("tool_1", "stocker")


def test_dispatcher_uses_rail_eta_for_oht():
    lay = fab_nnfc_layout()
    lay.rail = RailNetwork()
    d = make_dispatcher("C", lay, bay_segments={"cmos": {"cmos"}})
    near = lay.rail.station_cell["tool_1"]
    d.upsert_vehicle(Vehicle("oht_1", VehicleKind.OHT, f"cell:{near}"))
    d.add_job(Job("j", "p", "tool_1", "tool_2", ready_time=0))
    a = d.plan(0).assignments[0]
    assert a.vehicle == "oht_1" and a.pickup_eta < 5


def test_nnfc_fab_runs_on_team_usd_geometry():
    """팀 3D 팹(fab_nnfc.usd) 그대로: OHT 24대가 USD 레일, AMR이 USD 통로로 운반을 끝낸다."""
    from sim.full_fab_sim import FullConfig, FullFabSim
    s = FullFabSim(FullConfig(seed=1, mode="C", fab="nnfc", warmup=300, duration=900, oht_breakdowns=4))
    assert s.cfg.n_oht == 24 and len(s.tools) >= 90
    k = s.run()
    assert k["moves_per_h"] > 50 and k["amr_moves"] > 0
