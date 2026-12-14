"""fbr_nav_node 오프라인 확인: Isaac 대신 /clock · /<ns>/odom 을 내고 /<ns>/cmd_vel_nav 를 적분한다 (팀 실행기 없이).
python3 integ/tests/fake_base.py --goal amr_01 -1.775 13.25 0   → NavigateToPose 결과·시간 출력"""
import argparse
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rosgraph_msgs.msg import Clock

ap = argparse.ArgumentParser()
ap.add_argument("--goal", nargs=4, action="append", default=[])
ap.add_argument("--speedup", type=float, default=1.0)
a = ap.parse_args()
rclpy.init()
nd = Node("fake_base")
pose = {"amr_01": [0.0, 0.0, math.pi / 2], "amr_02": [0.0, 15.0, -math.pi / 2]}
cmd = {n: (0.0, 0.0) for n in pose}
cmd_t = {n: -1.0 for n in pose}
pc = nd.create_publisher(Clock, "/clock", 10)
po = {n: nd.create_publisher(Odometry, f"/{n}/odom", 10) for n in pose}
for n in pose:
    nd.create_subscription(Twist, f"/{n}/cmd_vel_nav", lambda m, n=n: (cmd.__setitem__(n, (m.linear.x, m.angular.z)), cmd_t.__setitem__(n, t)), 10)
t = 0.0
dt = 0.02
res = {}
clients = {}
for n, x, y, yaw in a.goal:
    clients[n] = (ActionClient(nd, NavigateToPose, f"/{n}/navigate_to_pose"), (float(x), float(y), math.radians(float(yaw))))
sent = False
while rclpy.ok() and t < 400:
    t += dt
    for n, p in pose.items():
        v, w = cmd[n] if t - cmd_t[n] <= 0.3 else (0.0, 0.0)     # 팀 런타임처럼 0.3 s 넘은 명령은 무시
        p[0] += v * math.cos(p[2]) * dt
        p[1] += v * math.sin(p[2]) * dt
        p[2] += w * dt
        o = Odometry()
        o.header.stamp.sec, o.header.stamp.nanosec = int(t), int((t % 1) * 1e9)
        o.header.frame_id, o.child_frame_id = f"{n}/odom", f"{n}/base_link"
        o.pose.pose.position.x, o.pose.pose.position.y = p[0], p[1]
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = math.sin(p[2] / 2), math.cos(p[2] / 2)
        o.twist.twist.linear.x, o.twist.twist.angular.z = v, w
        po[n].publish(o)
    c = Clock()
    c.clock.sec, c.clock.nanosec = int(t), int((t % 1) * 1e9)
    pc.publish(c)
    if not sent and t > 2.0:
        for n, (cl, g) in clients.items():
            if not cl.wait_for_server(timeout_sec=5):
                print("no server", n)
                continue
            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id = "map"
            goal.pose.pose.position.x, goal.pose.pose.position.y = g[0], g[1]
            goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(g[2] / 2), math.cos(g[2] / 2)
            f = cl.send_goal_async(goal)
            f.add_done_callback(lambda f, n=n, t0=t: f.result().get_result_async().add_done_callback(
                lambda r, n=n, t0=t0: res.__setitem__(n, (r.result().status, round(t - t0, 1), [round(v, 3) for v in pose[n][:2]] + [round(math.degrees(pose[n][2]), 1)]))))
        sent = True
    rclpy.spin_once(nd, timeout_sec=0)
    if sent and len(res) == len(clients):
        break
    time.sleep(dt / a.speedup)
print("RESULT", res)
