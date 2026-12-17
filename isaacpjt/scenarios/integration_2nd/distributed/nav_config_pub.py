"""Isaac 노트북: 이번 실행의 주행 설정(도메인 · 로봇 · 스위치)을 토픽으로 알림 (2026-12-17).

주행 판단을 다른 노트북에서 돌릴 때(FAB_SPLIT_NAV=remote), 그쪽은 이 노트북의 환경 변수를 볼 수 없다.
실행기가 남긴 nav_remote.json 을 /fabflow/nav_config (std_msgs/String, 마지막 값 유지)로 계속 알려 주면
주행 노트북의 nav_remote_runner.py 가 받아서 같은 스위치로 주행 프로그램을 띄운다.

    python3 distributed/nav_config_pub.py --file runs/.../run/nav_remote.json
"""
import argparse
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from std_msgs.msg import String

LATCH = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--file", required=True)
    a = ap.parse_args()
    body = Path(a.file).read_text()
    rclpy.init()
    node = Node("fab_nav_config")
    pub = node.create_publisher(String, "/fabflow/nav_config", LATCH)
    pub.publish(String(data=body))
    print(f"[주행 설정] /fabflow/nav_config 로 알림 ({len(body)} 글자). 주행 노트북을 기다림", flush=True)
    seen = 0
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=1.0)
        n = pub.get_subscription_count()
        if n != seen:
            print(f"[주행 설정] 받는 쪽 {n}개", flush=True)
            seen = n
        time.sleep(1.0)
        tick = locals().get("tick", 0) + 1
        if tick % 3 == 0:                                   # 늦게 켠 쪽 · 다시 켠 쪽도 받게 되풀이해 알림
            pub.publish(String(data=body))


if __name__ == "__main__":
    main()
