"""Isaac 전용 관제 (isaac_control) 테스트. Isaac·ROS 없이 가짜 AMR로 확인."""
import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from isaac_control.commander import Commander
from isaac_control.demo import SCENARIO, Demo
from isaac_control.motion import Trajectory, slot_world
from isaac_control.practice_map import PracticeMap


def run(demo, until=1800):
    while not demo.finished() and demo.t < until:
        demo.step()
    return demo


def test_demo_delivers_everything():
    d = run(Demo(quiet=True))
    assert d.finished()
    for _, foup, to, _, _ in SCENARIO:
        assert d.c.foup_at[foup] == to
    assert not d.c.reserved


def test_hot_lot_goes_first_with_one_robot():
    sc = [(0, "E0_L0_0", "DOX10.LP0", False, 0), (1, "E4_L1_0", "STK.IO1", False, 0),
          (2, "STK_IO0", "LST10.LP1", True, 0)]
    d = Demo(sc, quiet=True)
    d.robots.pop("fabmover_02"); d.c.robots.pop("fabmover_02"); d.c.d.vehicles.pop("fabmover_02")
    run(d)
    done = [l for l in d.lines if "완료 (" in l]
    assert any("회수" in l and "job001" in l for l in d.lines)   # 빈 차로 가던 일반 작업을 핫 랏이 가로챔
    assert "job003" in done[0]                                  # 늦게 온 핫 랏이 제일 먼저 끝남
    assert "job001" in done[1]                                  # 회수된 작업은 다음 순서로


def test_reservation_waits_for_ready_time():
    sc = [(0, "EOX10_LP1", "E3.L0_0", False, 120)]
    d = run(Demo(sc, quiet=True))
    picks = [h for h in d.c.history if h["cmd"].type == "PICK"]
    assert picks and picks[0]["t"] >= 120
    moves = [h for h in d.c.history if h["cmd"].type == "MOVE"]
    assert 60 < moves[0]["t"] < 120     # 준비 전에 미리 출발


def test_robot_offline_hands_job_to_other():
    d = Demo([(0, "E0_L0_0", "DOX10.LP0", False, 0)], quiet=True)
    d.step()
    holder = next(n for n, r in d.c.robots.items() if r.job)
    d.c.cancel_robot(holder, d.t)
    d.robots[holder].cmd = None
    run(d)
    assert d.c.foup_at["E0_L0_0"] == "DOX10.LP0"
    other = next(n for n in d.c.robots if n != holder)
    assert any(f"→ {other} 배정" in l for l in d.lines)


def test_request_validation():
    m = PracticeMap()
    c = Commander(m, {"fabmover_01": (0, 0, 90)}, lambda cmd: None, lambda s: None)
    c.request("E0_L0_0", "DOX10.LP0", 0)
    with pytest.raises(ValueError):
        c.request("E0_L0_1", "DOX10.LP0", 0)       # 이미 예약된 포트
    with pytest.raises(ValueError):
        c.request("E0_L0_2", "E0.L0_3", 0)         # FOUP가 있는 포트
    with pytest.raises(ValueError):
        c.request("E0_L0_0", "DOX10.LP1", 0)       # 이미 요청된 FOUP


def test_trajectory_and_slot():
    m = PracticeMap()
    path = m.path((0, 0), "Stop04")
    tr = Trajectory(path, 90, 90)
    x, y, yaw = tr.sample(tr.duration + 1)
    assert (round(x, 3), round(y, 3), yaw) == (5.065, 2.5, 90)
    for p in path:                               # 방 안
        assert -7 < p[0] < 7 and -2 < p[1] < 18
    sx, sy, sz = slot_world((1.0, 2.0, 90.0), m.rack_slots["S1"])
    assert math.isclose(sx, 1.0 - 0.2) and math.isclose(sy, 2.0 + 0.36) and sz == 0.435
