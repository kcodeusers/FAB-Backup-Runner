"""직진 / 병진 속도 분리 (fbr_nav/split_speed.py, 2026-12-15): 순수 직진만 1.5 m/s, 그 밖은 1.0 m/s."""
import math
from types import SimpleNamespace

import pytest

from fbr_nav import split_speed as SP


def _drive(start, goal, movers=(), t_max=60.0):
    """연습 지도에서 한 대를 goal 까지. (도착 여부, 최고 속도, 1.0 넘은 주기 목록 [(v, w, vy)], 사람과 최소 거리)."""
    from isaac_control.isaac_nav import NavFleet
    f = NavFleet(["a1"], "fusion", "raycast", list(movers))
    nav = f.navs["a1"]
    nav.set_goal((goal[0], goal[1], math.radians(goal[2])), approach_only=True)
    poses = {"a1": start}
    t, vmx, fast, near = 0.0, 0.0, [], 9.0
    while t < t_max and nav.state not in ("ARRIVED", "FAILED"):
        poses = f.tick(t, poses, {"a1"})
        t += 1 / 30
        v, w = f.vel["a1"]
        vmx = max(vmx, v)
        if v > nav.robot.v_max + 1e-6:
            fast.append((v, w, getattr(nav, "vy", 0.0)))
            for m in movers:
                ox, oy = m.origin(t)
                near = min(near, math.dist(poses["a1"][:2], (ox, oy)))
    return nav.state == "ARRIVED", vmx, fast, near, nav


def test_straight_corridor_reaches_forward_speed_with_zero_rotation():
    ok, vmx, fast, _, nav = _drive((0.0, 0.0, 90.0), (0.0, 12.0, 90.0))
    assert nav.robot.v_max == pytest.approx(1.0) and nav.robot.v_fwd == pytest.approx(1.5)
    assert ok
    assert 1.4 < vmx <= nav.robot.v_fwd + 1e-6                    # 곧은 12 m 에서 1.5 근처까지
    assert fast and all(w == 0.0 and vy == 0.0 for _, w, vy in fast)   # 1.0 위에서는 회전 · 옆 속도 정확히 0


def test_off_switch_keeps_one_meter_per_second(monkeypatch):
    monkeypatch.setattr(SP, "ON", False)
    ok, vmx, fast, _, _ = _drive((0.0, 0.0, 90.0), (0.0, 12.0, 90.0))
    assert ok and vmx <= 1.0 + 1e-6 and not fast


def test_person_near_path_no_boost_within_3m():
    """길 옆(경로 옆 1.2 m)에 서 있는 사람: 1.0 을 넘는 동안 사람과 늘 3 m 넘게 떨어져 있어야 하고(지시값),
    1.0 위에서도 회전 · 옆 속도는 0."""
    from sim.avoid_world import person
    p = person([(1.2, 6.0)], speed=0.0, name="person_stand")
    ok, vmx, fast, near, nav = _drive((0.0, 0.0, 90.0), (0.0, 12.0, 90.0), movers=[p])
    assert ok
    assert near > SP.CLEAR_R                       # 1.0 넘는 동안 사람(중심)과 최소 거리
    assert all(w == 0.0 and vy == 0.0 for _, w, vy in fast)


def _fake_nav(plan, v_max=1.0, v_fwd=1.5):
    return SimpleNamespace(plan=plan, robot=SimpleNamespace(v_max=v_max, v_fwd=v_fwd, acc=0.3))


def test_straight_len_stops_at_bend():
    # 위로 4 m 곧게, 그다음 오른쪽으로 꺾임
    nav = _fake_nav([(0, 0, 0), (0, 4, 0), (4, 4, 0)])
    L = SP.straight_len(nav, (0.0, 0.0, math.pi / 2))
    assert 3.9 < L < 4.2
    hd, Lp = SP._path_line(nav, (0.0, 0.0, math.pi / 2))
    assert Lp < 4.5                                   # 꺾이는 경로는 8 m 직선이 아님


def test_straight_len_heading_off_is_short():
    nav = _fake_nav([(0, 0, 0), (0, 10, 0)])
    assert SP.straight_len(nav, (0.0, 0.0, math.pi / 2)) > 9.5
    assert SP.straight_len(nav, (0.0, 0.0, math.pi / 2 + math.radians(3))) < 3.0   # 3° 어긋나면 0.15/sin3° ≈ 2.9 m


def test_traffic_prediction_uses_forward_speed():
    r = SimpleNamespace(v_max=1.0, v_fwd=1.5)
    assert SP.v_pred(r) == pytest.approx(1.5 if SP.ON else 1.0)
    assert SP.v_pred(SimpleNamespace(v_max=1.0, v_fwd=1.0)) == pytest.approx(1.0)
