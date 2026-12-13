"""터미널에서 관제 요청이나 AMR 직접 명령을 한 번 보낸다.

  운반 요청 (관제가 AMR을 고름)
    python3 -m isaac_control.send request E0_L0_0 DOX10.LP0
    python3 -m isaac_control.send request STK_IO0 LST10.LP1 --hot
    python3 -m isaac_control.send request EOX10_LP1 E3.L0_0 --ready-in 90     # 예약 배차

  AMR 직접 명령 (관제 없이 1차 통합 동작 확인용, Isaac 실행기만 켜 두면 됨)
    python3 -m isaac_control.send move  fabmover_01 Stop04
    python3 -m isaac_control.send pick  fabmover_01 E0.L0_0
    python3 -m isaac_control.send move  fabmover_01 Stop00
    python3 -m isaac_control.send place fabmover_01 DOX10.LP0
    python3 -m isaac_control.send cancel fabmover_01

  목록 보기 (ROS 필요 없음)
    python3 -m isaac_control.send list
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from isaac_control.practice_map import PracticeMap  # noqa: E402
from isaac_control.protocol import TOPIC_CMD, TOPIC_REQUEST, Command  # noqa: E402


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("what", choices=["request", "move", "pick", "place", "cancel", "list"])
    ap.add_argument("a", nargs="?")
    ap.add_argument("b", nargs="?")
    ap.add_argument("--hot", action="store_true")
    ap.add_argument("--ready-in", type=float, default=0.0)
    ap.add_argument("--slot", default=None, help="POD 칸 S1~S4 (비우면 실행기가 빈 칸 선택)")
    a = ap.parse_args()
    m = PracticeMap()
    if a.what == "list":
        print("정차 위치:", ", ".join(f"{k}({'/'.join(v['serves'])})" for k, v in m.stops.items()))
        print("FOUP (지금 포트):", ", ".join(f"{f}@{p}" for f, p in m.foups.items()))
        print("빈 포트 예:", ", ".join([p for p in m.ports if p not in m.foups.values()][:20]), "...")
        return

    if a.what == "request":
        if a.a not in m.foups or a.b not in m.ports:
            sys.exit(f"FOUP 또는 포트 이름 확인: {a.a} {a.b}  (python3 -m isaac_control.send list)")
        topic, data = TOPIC_REQUEST, json.dumps({"foup": a.a, "to": a.b, "hot": a.hot, "ready_in": a.ready_in})
    else:
        cid = f"manual{int(time.time()) % 100000}"
        if a.what == "move":
            if a.b not in m.places:
                sys.exit(f"없는 정차 위치: {a.b}")
            cmd = Command(cid, a.a, "MOVE", stop=a.b)
        elif a.what in ("pick", "place"):
            if a.b not in m.ports:
                sys.exit(f"없는 포트: {a.b}")
            cmd = Command(cid, a.a, a.what.upper(), port=a.b, stop=m.stop_of(a.b), slot=a.slot)
        else:
            cmd = Command(cid, a.a, "CANCEL")
        topic, data = TOPIC_CMD, cmd.to_json()

    import rclpy
    from std_msgs.msg import String
    rclpy.init()
    node = rclpy.create_node("fab_send")
    pub = node.create_publisher(String, topic, 10)
    t_end = time.time() + 1.5
    while time.time() < t_end and pub.get_subscription_count() == 0:   # 상대 노드와 연결될 때까지 잠깐 대기
        rclpy.spin_once(node, timeout_sec=0.1)
    pub.publish(String(data=data))
    rclpy.spin_once(node, timeout_sec=0.2)
    print(f"{topic} ← {data}")
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
