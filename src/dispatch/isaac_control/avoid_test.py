"""Isaac 장애물 회피 테스트: AMR 2대에 MOVE 를 동시에 보내고, 상태(/fabflow/amr_status)를 보며 판정한다.

    # 터미널 1 (저장소 루트) — 회피 주행 + 데모 장애물(카트·바닥 트레이·테이블·가로지르는 작업자)
    ~/isaacsim/python.sh src/dispatch/isaac_control/isaac_amr_executor.py --robots 2 --avoid fusion --obstacles demo
    # 터미널 2
    source /opt/ros/jazzy/setup.bash && cd src/dispatch
    python3 -m isaac_control.avoid_test                 # 기본: 교차 1구간 (--legs 3 은 좁은 정차칸 도킹 미완)
    python3 -m isaac_control.avoid_test --legs 1        # 한 구간만

센서 모드 비교는 터미널 1 의 --avoid 만 lidar / vision / fusion 으로 바꿔 다시 실행.
기존 방식과 비교하려면 --avoid off 로 실행기를 켜고 같은 테스트 (고정 경로라 장애물·상대 AMR을 그대로 통과/겹침).

판정 (구간마다)
  PASS  두 대 모두 제한 시간 안에 도착, AMR 끼리 최소 간격 > 0.3 m (중심 거리 아님, 외곽 원 근사 간격)
  출력  도착 시간, 안전정지 횟수, 재계획 횟수/평균 ms, 양보한 시간
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from isaac_control.protocol import DONE, FAILED, TOPIC_CMD, TOPIC_STATUS, Command  # noqa: E402

# 두 대가 방 가운데를 서로 엇갈려 지나가도록 짠 구간 (데모 장애물이 모두 이 길목에 있음)
LEGS = [
    {"fabmover_01": "Stop10", "fabmover_02": "Stop00"},
    {"fabmover_01": "Stop06", "fabmover_02": "Stop03"},
    {"fabmover_01": "home", "fabmover_02": "Stop12"},
]


def gap(a, b):
    """두 로봇 외곽 원(6개) 사이 최소 간격 (fbr_nav 와 같은 근사)."""
    from fbr_nav.robot_model import load_robot
    import numpy as np
    r = load_robot()
    xs, rad = r.circles

    def c(p):
        th = math.radians(p["yaw"])
        return np.stack([p["x"] + np.cos(th) * xs, p["y"] + np.sin(th) * xs], -1)
    ca, cb = c(a), c(b)
    return float((np.linalg.norm(ca[:, None] - cb[None], axis=-1) - 2 * rad).min())


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--legs", type=int, default=1, help="1 = 검증된 교차 구간. 2~3 은 Stop03 같은 좁은 정차칸 도킹이 아직 멈출 수 있음")
    ap.add_argument("--timeout", type=float, default=150.0, help="구간당 제한 시간 (s, 실행기 시간)")
    a = ap.parse_args()

    import rclpy
    from std_msgs.msg import String
    rclpy.init()
    node = rclpy.create_node("fab_avoid_test")
    pub = node.create_publisher(String, TOPIC_CMD, 10)
    last: dict[str, dict] = {}
    done: dict[str, float] = {}
    pending: dict[str, str] = {}

    def on_status(msg):
        s = json.loads(msg.data)
        last[s["robot"]] = s
        if s.get("cmd_id") in pending.values() and s["state"] in (DONE, FAILED):
            done[s["robot"]] = s["t"] if s["state"] == DONE else -1.0

    node.create_subscription(String, TOPIC_STATUS, on_status, 50)
    t0 = time.time()
    while time.time() - t0 < 5 and len(last) < 2:
        rclpy.spin_once(node, timeout_sec=0.1)
    if len(last) < 2:
        sys.exit("실행기 상태가 안 들어옴: 터미널 1 에서 isaac_amr_executor.py --robots 2 --avoid fusion 을 먼저 켜세요")
    if not any(s.get("nav") for s in last.values()):
        print("주의: 상태에 nav 필드가 없음 → 실행기가 --avoid off (기존 고정 경로) 로 돌고 있음")

    results = []
    for i, leg in enumerate(LEGS[: a.legs]):
        pending.clear()
        done.clear()
        start = {n: last[n]["t"] for n in leg}
        base = {n: (last[n].get("nav") or {}) for n in leg}
        for n, stop in leg.items():
            cid = f"avoid{i}_{n[-2:]}_{int(time.time()) % 10000}"
            pending[n] = cid
            pub.publish(String(data=Command(cid, n, "MOVE", stop=stop).to_json()))
        min_gap, yield_s, t_prev = 9.0, {n: 0.0 for n in leg}, time.time()
        wall0 = time.time()
        while len(done) < len(leg) and time.time() - wall0 < a.timeout:
            rclpy.spin_once(node, timeout_sec=0.05)
            if all(n in last for n in leg):
                min_gap = min(min_gap, gap(last["fabmover_01"], last["fabmover_02"]))
            dt, t_prev = time.time() - t_prev, time.time()
            for n in leg:
                if (last[n].get("nav") or {}).get("state") == "DRIVE" and (last[n].get("nav") or {}).get("yield_to"):
                    yield_s[n] += dt
        row = {"구간": i + 1, "명령": leg, "AMR 최소 간격 m": round(min_gap, 2)}
        ok = min_gap > 0.3
        for n in leg:
            nv = last[n].get("nav") or {}
            arrived = n in done and done[n] >= 0
            ok &= arrived
            row[n] = {"도착": arrived, "걸린 s": round(done[n] - start[n], 1) if arrived else None,
                      "안전정지": nv.get("estops", 0) - base[n].get("estops", 0),
                      "재계획": nv.get("replans", 0) - base[n].get("replans", 0),
                      "마지막 재계획 ms": nv.get("plan_ms"), "양보 s(대략)": round(yield_s[n], 1)}
        row["판정"] = "PASS" if ok else "FAIL"
        results.append(row)
        print(json.dumps(row, ensure_ascii=False))
    print("전체:", "PASS" if all(r["판정"] == "PASS" for r in results) else "FAIL")
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
