"""센서 노트북 자리 (2026-12-16): Isaac 이 내보내는 라이다 · 로봇 카메라 토픽을 받아 주기 · 크기 · 지연을 잰다.

처리 담당이 올릴 노드 대신 서서 '다른 노트북으로 이만큼 보내야 한다'를 숫자로 남긴다. 지연 = 받은 때의 /clock - 메시지 stamp (시뮬 초).
    python3 distributed/sensor_probe.py --out out.json --robots amr_01 amr_02
"""
import argparse
import json
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import serialize_message
from rosgraph_msgs.msg import Clock
from rosidl_runtime_py.utilities import get_message


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--robots", nargs="+", required=True)
    a = ap.parse_args()
    rclpy.init()
    node = Node("sensor_probe")
    st, clk, subs = {}, {"t": 0.0}, {}
    node.create_subscription(Clock, "/clock", lambda m: clk.__setitem__("t", m.clock.sec + m.clock.nanosec * 1e-9), 10)

    def cb(name):
        def f(m):
            d = st.setdefault(name, dict(n=0, bytes=0, lag=0.0, lag_max=0.0, first=time.time(), sim0=clk["t"]))
            d["n"] += 1
            d["bytes"] += len(serialize_message(m))
            h = getattr(m, "header", None)
            if h is not None and clk["t"] > 0:
                ts = h.stamp.sec + h.stamp.nanosec * 1e-9
                lag = clk["t"] - ts if ts < 1e8 else 0.0      # stamp 이 시뮬 시간일 때만
                d["lag"] += lag
                d["lag_max"] = max(d["lag_max"], lag)
            d["last"], d["sim1"] = time.time(), clk["t"]
        return f

    gaps = {}

    def gap_cb(name):
        def f(m):
            now = time.perf_counter()
            g = gaps.setdefault(name, dict(last=now, d=[]))
            g["d"].append(now - g["last"])
            g["last"] = now
        return f

    def scan():
        for name, types in node.get_topic_names_and_types():
            if name in subs or not any(name.startswith(f"/{r}/") for r in a.robots):
                continue
            if name.endswith("/odom"):                      # 작은 메시지가 영상 때문에 밀리는지: 도착 간격(실제 초)을 잼
                from nav_msgs.msg import Odometry
                subs[name] = node.create_subscription(Odometry, name, gap_cb(name), 20)
                print(f"[센서] 간격 재기 시작 {name}", flush=True)
                continue
            if not any(k in name for k in ("scan", "lidar", "camera", "points", "depth", "image")):
                continue
            subs[name] = node.create_subscription(get_message(types[0]), name, cb(name), qos_profile_sensor_data)
            print(f"[센서] 받기 시작 {name} [{types[0]}]", flush=True)

    def dump():
        rows = {}
        for k, d in sorted(st.items()):
            wall, sim = max(1e-6, d["last"] - d["first"]), max(1e-6, d["sim1"] - d["sim0"])
            rows[k] = dict(count=d["n"], hz_wall=round(d["n"] / wall, 2), hz_sim=round(d["n"] / sim, 2), kb_each=round(d["bytes"] / d["n"] / 1e3, 1),
                           mbit_s_wall=round(d["bytes"] * 8 / wall / 1e6, 2), lag_sim_ms=round(1000 * d["lag"] / d["n"], 1), lag_sim_max_ms=round(1000 * d["lag_max"], 1))
        for k, g in sorted(gaps.items()):
            d = sorted(g["d"][5:])
            if len(d) > 20:
                rows[k] = dict(count=len(d), gap_ms_median=round(1000 * d[len(d) // 2], 1), gap_ms_p99=round(1000 * d[int(len(d) * 0.99)], 1),
                               gap_ms_max=round(1000 * d[-1], 1), over_200ms=sum(x > 0.2 for x in d), over_500ms=sum(x > 0.5 for x in d))
        rows["_total_mbit_s_wall"] = round(sum(r.get("mbit_s_wall", 0) for r in rows.values()), 2)
        json.dump(rows, open(a.out, "w"), indent=1, ensure_ascii=False)

    node.create_timer(3.0, scan)
    node.create_timer(10.0, dump)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, Exception):
        pass
    finally:
        dump()


if __name__ == "__main__":
    main()
