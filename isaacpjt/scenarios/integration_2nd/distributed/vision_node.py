"""비전 노트북 쪽 ROS 노드 (2026-12-16).

/<amr>/wrist_vision/request 가 오면 자기 폴더에 req 파일로 내려 vision_server.py(같은 노트북, AI 모델)가 계산하게 하고,
res 파일이 생기면 /<amr>/wrist_vision/result 로 돌려준다. 영상을 계속 받지 않는다: 찍었을 때 온 한 묶음만 판단해서 결과만 보냄.

    python3 distributed/vision_node.py --amr amr_1 --dir /tmp/vision_work/amr_1
    .venv_vision/bin/python tools/pod_bench/vision_server.py --weights runs/bench_v1 --dir /tmp/vision_work/amr_1 --warm H2C:yolo11s_pose
"""
import argparse
import json
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String

QOS = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST)
LATCH = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--amr", required=True)
    ap.add_argument("--dir", required=True)
    a = ap.parse_args()
    D = Path(a.dir)
    D.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = Node(f"wrist_vision_{a.amr}")
    pub = node.create_publisher(String, f"/{a.amr}/wrist_vision/result", QOS)
    rdy = node.create_publisher(String, f"/{a.amr}/wrist_vision/ready", LATCH)
    got = {}

    def on_req(m):
        rid = m.header.frame_id
        data = bytes(m.data)
        (D / f"part_{rid}.npz").write_bytes(data)
        (D / f"part_{rid}.npz").rename(D / f"req_{rid}.npz")
        got[rid] = time.perf_counter()
        print(f"[비전 노드] {rid} 요청 받음 {len(data) / 1e6:.2f} MB", flush=True)

    node.create_subscription(CompressedImage, f"/{a.amr}/wrist_vision/request", on_req, QOS)
    print(f"[비전 노드] {a.amr} 시작, 폴더 {D}", flush=True)
    told = False
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.01)
        if not told and (D / "ready").exists():               # vision_server 가 모델을 다 불러옴
            rdy.publish(String(data=f"{a.amr} 모델 준비"))
            told = True
            print("[비전 노드] 준비 알림 보냄", flush=True)
        for f in sorted(D.glob("res_*.json")):
            rid = f.stem[4:]
            try:
                body = json.loads(f.read_text())
            except Exception:
                continue
            pub.publish(String(data=json.dumps({"rid": rid, "body": body}, ensure_ascii=False)))
            f.unlink()
            print(f"[비전 노드] {rid} 결과 보냄 ({(time.perf_counter() - got.pop(rid, time.perf_counter())) * 1000:.0f} ms)", flush=True)


if __name__ == "__main__":
    main()
