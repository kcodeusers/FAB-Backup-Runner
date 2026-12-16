"""실제 팹(SMAT2022) 시뮬 스모크 테스트. data/fab_smat2022_ds4.json(기본 데이터셋 4)이 없으면 건너뛴다
(만들기: git clone https://github.com/kwoo-lee/SMAT2022 && python3 tools/build_smat_fab.py SMAT2022)."""
import random

import pytest

from realfab.track import DATA

DS4 = DATA.with_name("fab_smat2022_ds4.json")
pytestmark = pytest.mark.skipif(not DS4.exists(), reason="data/fab_smat2022_ds4.json 없음")


def test_track_matches_smat2022():
    from realfab.track import Track
    T = Track(DS4)
    assert 11.0e3 < sum(T.e_len) < 11.5e3          # 레일 11.2 km
    assert len(T.merge_nodes) == 566 and len(T.diverge_nodes) == 566
    assert T.vmax == 5.0 and T.acc == 2.0 and T.dec == 3.5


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


def test_fleet_500_no_gridlock():
    from realfab.fab import RealConfig, RealFabSim
    s = RealFabSim(RealConfig(mode="C", warmup=60, duration=240))
    k = s.run()
    moving = sum(o.v > 0.05 for o in s.fleet.v.values())
    assert moving > 200                               # 교착 없이 절반 가까이 달리는 중
    assert k["moves_per_h"] > 300
