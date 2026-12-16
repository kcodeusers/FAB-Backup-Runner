"""물리 계산에서 뺀 충전소 로봇의 자리를 대신 알림 (2026-12-15).

FAB_PARKED_STATIC=1 이면 세워 둔 로봇은 Isaac 에서 움직이지 않는 물체가 되어 위치를 발행하지 않음.
주행 노드(fbr_nav)는 모든 로봇의 /<이름>/odom 을 받아야 시작하고, 그 자리를 보고 피하므로 고정 자리를 5 Hz 로 대신 보냄.

실행: python3 tools/parked_odom.py amr_04:-12.0:16.3:-1.5708
"""
import math
import sys

import rclpy
from nav_msgs.msg import Odometry


def main():
    rclpy.init()
    node = rclpy.create_node("parked_odom")
    pubs = []
    for spec in sys.argv[1:]:
        name, x, y, yaw = spec.split(":")
        m = Odometry()
        m.header.frame_id = "map"
        m.child_frame_id = f"{name}/base_link"
        m.pose.pose.position.x, m.pose.pose.position.y = float(x), float(y)
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(float(yaw) / 2), math.cos(float(yaw) / 2)
        pubs.append((node.create_publisher(Odometry, f"/{name}/odom", 20), m))

    def tick():
        for pub, m in pubs:
            m.header.stamp = node.get_clock().now().to_msg()
            pub.publish(m)

    node.create_timer(0.2, tick)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
