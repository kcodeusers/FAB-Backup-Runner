"""ROS 2 관제 노드: 운반 요청을 받아 AMR에게 단계 명령을 보낸다 (Isaac 실행기와 짝).

    source /opt/ros/jazzy/setup.bash
    cd src/dispatch
    python3 -m isaac_control.ros_commander               # 요청을 기다림
    python3 -m isaac_control.ros_commander --scenario    # 데모 시나리오(일반 5건 + 핫 랏 1건) 자동 투입

받는 토픽   /fabflow/transport_request  std_msgs/String  {"foup": "E0_L0_0", "to": "DOX10.LP0", "hot": false, "ready_in": 0}
           /fabflow/amr_status         std_msgs/String  Isaac 실행기 상태
보내는 토픽 /fabflow/amr_cmd            std_msgs/String  MOVE / PICK / PLACE / CANCEL
           /fabflow/control_state      std_msgs/String  관제 스냅샷 (1 Hz, 대시보드용)
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from time import monotonic

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import rclpy  # noqa: E402
from rclpy.node import Node  # noqa: E402
from std_msgs.msg import String  # noqa: E402

from isaac_control.commander import Commander  # noqa: E402
from isaac_control.demo import SCENARIO  # noqa: E402
from isaac_control.practice_map import DEFAULT_START, PracticeMap  # noqa: E402
from isaac_control.protocol import TOPIC_CMD, TOPIC_REQUEST, TOPIC_STATUS, Status  # noqa: E402


class CommanderNode(Node):
    def __init__(self, n_robots: int, scenario: bool, speed: float):
        super().__init__("fab_commander")
        self.speed = speed
        self.t0 = monotonic()
        start = {k: DEFAULT_START[k] for k in sorted(DEFAULT_START)[:n_robots]}
        self.pub = self.create_publisher(String, TOPIC_CMD, 50)
        self.state_pub = self.create_publisher(String, "/fabflow/control_state", 10)
        self.c = Commander(PracticeMap(), start, self._send, lambda s: self.get_logger().info(s))
        self.create_subscription(String, TOPIC_STATUS, self._status, 100)
        self.create_subscription(String, TOPIC_REQUEST, self._request, 20)
        self.todo = sorted(SCENARIO) if scenario else []
        self.last_tick = -1e9
        self.last_state = -1e9
        self.create_timer(0.2, self._loop)
        self.get_logger().info(f"관제 시작: AMR {list(start)}, 요청 토픽 {TOPIC_REQUEST}")

    def now(self) -> float:
        return (monotonic() - self.t0) * self.speed

    def _send(self, cmd):
        self.pub.publish(String(data=cmd.to_json()))

    def _status(self, msg):
        try:
            self.c.on_status(Status.from_json(msg.data), self.now())
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f"상태 해석 실패: {e}")

    def _request(self, msg):
        try:
            r = json.loads(msg.data)
            self.c.request(r["foup"], r["to"], self.now(), hot=bool(r.get("hot")),
                           ready_in=float(r.get("ready_in", 0)))
        except (ValueError, KeyError) as e:
            self.get_logger().warning(f"요청 거절: {e}")

    def _loop(self):
        now = self.now()
        while self.todo and self.todo[0][0] <= now:
            _, foup, to, hot, ready = self.todo.pop(0)
            try:
                self.c.request(foup, to, now, hot=hot, ready_in=ready)
            except ValueError as e:
                self.get_logger().warning(f"시나리오 요청 건너뜀: {e}")
        if self.c.need_plan or now - self.last_tick >= 2.0:
            self.c.tick(now)
            self.last_tick = now
        if now - self.last_state >= 1.0:
            self.state_pub.publish(String(data=json.dumps(self.c.snapshot(), ensure_ascii=False)))
            self.last_state = now


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--robots", type=int, default=2)
    ap.add_argument("--scenario", action="store_true", help="데모 시나리오 요청 자동 투입")
    ap.add_argument("--speed", type=float, default=1.0, help="Isaac 실행기 --speed 와 같게")
    a = ap.parse_args()
    rclpy.init()
    node = CommanderNode(a.robots, a.scenario, a.speed)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
