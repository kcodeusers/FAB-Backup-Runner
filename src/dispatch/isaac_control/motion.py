"""경로 → 시간에 따른 자세 (x, y, yaw). Isaac 실행기와 가짜 로봇(mock)이 같은 코드를 쓴다.

제자리 회전 → 직진을 반복하는 차동구동 근사. 속도 기본값은 amr_arm/config/robot.json 상한
(1.5 m/s, 40°/s)보다 낮게 잡은 시연값 (0.8 m/s, 40°/s). 가감속은 생략.
"""
from __future__ import annotations

import math


def _wrap(a: float) -> float:
    return (a + 180.0) % 360.0 - 180.0


class Trajectory:
    def __init__(self, path, start_yaw: float, end_yaw: float | None, speed: float = 0.8, turn_rate: float = 40.0):
        self.segs = []   # (t0, t1, kind, data)
        t = 0.0
        yaw = start_yaw
        for a, b in zip(path, path[1:]):
            heading = math.degrees(math.atan2(b[1] - a[1], b[0] - a[0]))
            # 후진이 더 가까우면 후진 (회전 최소화)
            d = _wrap(heading - yaw)
            if abs(d) > 90:
                heading = _wrap(heading + 180)
                d = _wrap(heading - yaw)
            if abs(d) > 1e-6:
                dt = abs(d) / turn_rate
                self.segs.append((t, t + dt, "turn", (a, yaw, d)))
                t += dt
                yaw = heading
            dist = math.dist(a, b)
            dt = dist / speed
            self.segs.append((t, t + dt, "line", (a, b, yaw)))
            t += dt
        end = path[-1]
        if end_yaw is not None and abs(_wrap(end_yaw - yaw)) > 1e-6:
            d = _wrap(end_yaw - yaw)
            dt = abs(d) / turn_rate
            self.segs.append((t, t + dt, "turn", (end, yaw, d)))
            t += dt
            yaw = end_yaw
        self.duration = t
        self.end = (end[0], end[1], yaw)

    def sample(self, t: float) -> tuple[float, float, float]:
        if t >= self.duration or not self.segs:
            return self.end
        for t0, t1, kind, data in self.segs:
            if t < t1:
                u = (t - t0) / (t1 - t0) if t1 > t0 else 1.0
                if kind == "turn":
                    p, y0, d = data
                    return p[0], p[1], _wrap(y0 + d * u)
                a, b, yaw = data
                return a[0] + (b[0] - a[0]) * u, a[1] + (b[1] - a[1]) * u, yaw
        return self.end


def slot_world(pose: tuple[float, float, float], slot_local) -> tuple[float, float, float]:
    """로봇 자세 + POD 칸 로컬 좌표(X 전방·Y 왼쪽·Z 위) → 월드 좌표."""
    x, y, yaw = pose
    c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    lx, ly, lz = slot_local
    return x + c * lx - s * ly, y + s * lx + c * ly, lz
