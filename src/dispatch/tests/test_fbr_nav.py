"""장애물 감지·회피(fbr_nav) 테스트. Isaac·ROS 없이 돈다 (numpy, scipy)."""
import json
import math

import numpy as np
import pytest

from fbr_nav.costmap import CAM, LIDAR, CostMap
from fbr_nav.navigator import Navigator
from fbr_nav.perception import Perception
from fbr_nav.planner import GlobalPlanner
from fbr_nav.robot_model import load_robot
from isaac_control.protocol import Status
from sim.avoid_sim import NAMED, run
from sim.avoid_world import World, table, tray


@pytest.fixture(scope="module")
def robot():
    return load_robot()


def test_robot_model_reads_team_config(robot):
    assert len(robot.lidars) == 2 and len(robot.cams) == 2          # SICK 2 + 주행 카메라 앞뒤 중앙 2 (sensors.json, #47)
    assert sorted(c.name for c in robot.cams) == ["camera_front", "camera_rear"]
    assert abs(robot.lidars[0].z - 0.17) < 1e-6
    assert robot.x_min < -1.1 and robot.height > 1.3                 # 팔 이동 자세까지 포함한 외곽
    assert robot.radius_turn > 1.2                                   # 장비 앞(0.67 m 여유)에서는 회전 불가


def test_global_plan_fast_and_clear(robot):
    cm = CostMap()
    cm.update(0.0)
    gp = GlobalPlanner(cm, r_hard=robot.half_w + 0.1)
    gp.plan_field((-2.975, 11.8))
    path = gp.path((0.0, 0.0))
    assert len(path) >= 2 and math.dist(path[-1], (-2.975, 11.8)) < 0.2
    assert not gp.path_blocked(path)
    import time
    t = time.perf_counter()
    gp.plan_field((5.065, 1.0))
    assert (time.perf_counter() - t) < 0.2                            # 재계획 수십 ms


def _sense(robot, mode, mover, pose=(0.0, 0.0, math.pi / 2), frames=3):
    w = World(robot, [mover], lidar_noise=0.0, depth_noise=0.0)
    p = Perception(robot, mode)
    for k in range(frames):
        t = k * 0.07
        for L in robot.lidars:
            r, a0, da = w.lidar_scan(L.name, pose, t, {"me": pose}, "me")
            p.lidar(L, pose, r, a0, da, t)
        for C in robot.cams:
            z, K = w.depth_image(C.name, pose, t, {"me": pose}, "me")
            p.depth(C, pose, z, t, K)
        p.update(t)
    return p


def test_lidar_misses_low_tray_vision_sees_it(robot):
    m = tray(0.0, 2.5)                                               # 높이 0.12 m < 라이다 0.17 m
    assert not _sense(robot, "lidar", m).cm.dyn.any()
    assert _sense(robot, "vision", m).cm.dyn.any()
    assert _sense(robot, "fusion", m).cm.dyn.any()


def _near(cm, x, y, r=0.2):
    i0, j0 = cm.g.idx(x - r, y - r)
    i1, j1 = cm.g.idx(x + r, y + r)
    return bool(cm.dyn[i0:i1 + 1, j0:j1 + 1].any())


def test_table_top_only_seen_by_camera(robot):
    m = table(0.0, 3.0, 0.0, w=2.0, d=1.0)                           # 상판 앞 모서리 가운데 = (0, 2.5)
    lid = _sense(robot, "lidar", m).cm
    vis = _sense(robot, "vision", m).cm
    assert _near(lid, 0.96, 2.54) and not _near(lid, 0.0, 2.5)       # 라이다: 다리만, 가운데는 '빈 곳'
    assert _near(vis, 0.0, 2.5)                                      # 카메라: 상판 가장자리를 봄


def test_fusion_confirms_in_one_frame(robot):
    cm = CostMap()
    cm.insert(np.array([[0.0, 3.0]]), np.array([0.17]), LIDAR, 0.0)
    cm.update(0.0)
    assert not cm.dyn.any()                                          # 한 센서 1번 = 잡음 취급
    cm.insert(np.array([[0.0, 3.0]]), np.array([0.3]), CAM, 0.0)
    cm.update(0.0)
    assert cm.dyn.any()                                              # 두 센서가 같이 보면 바로 확정


@pytest.mark.parametrize("idx", [0, 3])
def test_detour_around_new_obstacle(idx):
    r, _ = run(NAMED[idx], "fusion", 0, t_max=120)
    assert r["done"] and r["collisions"] == 0 and not r["missed"]


def test_two_robots_head_on_no_deadlock():
    r, _ = run(NAMED[4], "fusion", 0, t_max=120)
    assert r["done"] and r["collisions"] == 0
    b, _ = run(NAMED[4], "baseline", 0, t_max=90)
    assert not b["done"]                                             # 지금 방식(고정 통로+정지 대기)은 교착


def test_status_json_backward_compatible():
    old = json.dumps({"robot": "fabmover_01", "state": "IDLE", "x": 0, "y": 0, "yaw": 90, "t": 0})
    assert Status.from_json(old).nav is None
    s = Status("fabmover_01", "MOVING", 1, 2, 90, 3, nav={"state": "DRIVE", "plan": [[1, 2]]})
    assert Status.from_json(s.to_json()).nav["state"] == "DRIVE"


def test_isaac_fleet_glue_reaches_goals():
    """도착하거나, 못 했으면 '사람 때문에 안전하게 기다림' 이 정답.
    데모 사람은 로봇 앞을 오가며 멈춰 서기도 해서, 멈춘 사람 여유(STAND_PAD 0.2 m) 로는 해시 시드에 따라 회전하는 차체 뒤끝이
    지나갈 틈이 안 나 기다릴 수 있다 → 그때는 person_blocked (실행기 blocked_by_person 알림) 이어야 하고,
    로봇이 스스로 사람에게 0.2 m 안으로 다가간 적이 없어야 한다. 여유를 줄여서 통과시키지 않는다 (2026-12-15 결정)."""
    import math
    from isaac_control.isaac_nav import NavFleet, demo_movers
    movers = demo_movers()
    people = [m for m in movers if m.name.startswith(("person", "worker"))]
    f = NavFleet(["fabmover_01", "fabmover_02"], "fusion", "raycast", movers)
    poses = {"fabmover_01": (0.0, 0.0, 90.0), "fabmover_02": (3.775, 14.6, 90.0)}
    f.set_goal("fabmover_01", 5.065, 8.8, 90.0)
    f.set_goal("fabmover_02", -2.175, 9.85, 90.0)

    def pr(p):
        return (p[0], p[1], math.radians(p[2]))

    def near_person(n, p, t):
        return min((f.navs[n]._foot_dist(pr(p), *m.origin(t)) for m in people), default=9.0)

    blocked = {n: False for n in poses}
    t = 0.0
    while t < 120 and not all(f.arrived(n) for n in poses):
        prev = dict(poses)
        poses = f.tick(t, poses, {n for n in poses if not f.arrived(n)})
        t += 0.05
        for n, p in poses.items():
            d_now, d_before = near_person(n, p, t), near_person(n, prev[n], t)
            # 로봇 쪽 움직임으로 사람에게 0.2 m 안으로 더 다가가면 실패 (사람이 다가온 것은 로봇 탓 아님)
            # (데모 사람은 로봇을 무시하고 곧게 걸어 로봇 몸을 지나가기도 함 → 로봇 쪽 변화만 5 mm 넘게 보면 실패)
            assert not (d_now < 0.2 and d_now < d_before - 0.005), (n, round(t, 2), round(d_now, 3))
            if t > 100 and f.navs[n].person_blocked(pr(p)):
                blocked[n] = True
    for n, p in poses.items():
        if f.arrived(n):
            assert f.nav_status(n, p)["state"] == "ARRIVED"
        else:
            assert f.navs[n].STAND_PAD >= 0.2
            assert blocked[n], (n, f.navs[n].state, p)        # 기다린 이유가 사람이어야 함
