"""도킹 칸(로봇 ↔ 도킹 자리 사이 길)에 사람이 있는지 — 관제 모드 실행기(executor_backend_2amr)가 씀. ROS 없음.

차체 외곽 (base_link 기준, 팀 profile 과 같은 값): 앞 +0.619 m, 뒤 -1.192 m, 옆 ±0.384 m.
도킹 방향 direction = -1 (후진 도킹) 이면 차체 뒤쪽으로, +1 이면 앞쪽으로 '남은 거리 + 여유' 만큼이 도킹 칸.
"""
import math

FRONT, REAR, HALF_W = 0.619, -1.192, 0.384


def to_robot(pose, x, y):
    c, s = math.cos(pose[2]), math.sin(pose[2])
    dx, dy = x - pose[0], y - pose[1]
    return c * dx + s * dy, -s * dx + c * dy


def foot_dist(pose, x, y):
    """점에서 차체 외곽 사각형까지 거리 (안이면 0)."""
    u, v = to_robot(pose, x, y)
    du = max(REAR - u, 0.0, u - FRONT)
    dv = max(abs(v) - HALF_W, 0.0)
    return math.hypot(du, dv)


def lane_people(pose, dock, direction, people, side_pad=0.2, extra=0.3):
    """도킹 칸 안의 사람 [(x, y, r, 차체까지 거리)]. people = [[x, y, r], …] (fbr_nav/people).
    칸 = 차체에서 도킹 방향 끝면부터 (남은 거리 + extra) 까지, 옆으로 차체 폭 + side_pad + 사람 반지름."""
    remain = math.hypot(dock[0] - pose[0], dock[1] - pose[1])
    out = []
    for x, y, r in people:
        u, v = to_robot(pose, x, y)
        if abs(v) > HALF_W + side_pad + r:
            continue
        if direction < 0:
            ok = REAR - remain - extra - r <= u <= REAR + r + 0.05
        else:
            ok = FRONT - r - 0.05 <= u <= FRONT + remain + extra + r
        if ok:
            out.append((x, y, r, foot_dist(pose, x, y)))
    return out


def near_people(pose, people, pad=0.2):
    """차체에서 사람 여유(pad) 안에 든 사람 (제자리 회전 · 옆 움직임 막기용)."""
    return [(x, y, r) for x, y, r in people if foot_dist(pose, x, y) < r + pad]
