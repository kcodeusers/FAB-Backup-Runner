"""Isaac 노트북 쪽 손목 비전 창구 (2026-12-16).

Isaac(integrated_main.py)은 지금처럼 폴더에 req_<id>.npz 를 쓰고 res_<id>.json 을 기다린다. 이 창구가 그 사이에서
  req 파일 -> ROS 토픽 /<amr>/wrist_vision/request  (찍었을 때 한 번만 나감)
  ROS 토픽 /<amr>/wrist_vision/result -> res 파일
로 바꿔 준다. 비전 계산은 다른 노트북(vision_node.py + vision_server.py)이 한다. Isaac 코드는 그대로.

    python3 distributed/vision_gateway.py --amr amr_1 --dir runs/.../vision_amr_01
"""
import argparse
import io
import json
import time
from pathlib import Path

import numpy as np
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
    ap.add_argument("--raw", action="store_true", help="압축하지 않고 보냄")
    a = ap.parse_args()
    D = Path(a.dir)
    D.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = Node(f"wrist_vision_gateway_{a.amr}")
    pub = node.create_publisher(CompressedImage, f"/{a.amr}/wrist_vision/request", QOS)
    sent = {}

    def on_result(m):
        j = json.loads(m.data)
        rid = j["rid"]
        tmp = D / f"res_{rid}.tmp"
        tmp.write_text(json.dumps(j["body"], ensure_ascii=False))
        tmp.rename(D / f"res_{rid}.json")
        t0, nbytes = sent.pop(rid, (None, 0))
        rt = (time.perf_counter() - t0) * 1000 if t0 else -1
        print(f"[창구] {rid} 결과 받음: 왕복 {rt:.0f} ms (계산 {j['body'].get('ms')} ms, 통신 · 대기 {rt - (j['body'].get('ms') or 0):.0f} ms), 보낸 크기 {nbytes / 1e6:.2f} MB", flush=True)

    def on_ready(m):
        if not (D / "ready").exists():
            (D / "ready").write_text("ok")
            print(f"[창구] 비전 노트북 준비됨: {m.data}", flush=True)

    node.create_subscription(String, f"/{a.amr}/wrist_vision/result", on_result, QOS)
    node.create_subscription(String, f"/{a.amr}/wrist_vision/ready", on_ready, LATCH)
    print(f"[창구] {a.amr} 시작, 폴더 {D}", flush=True)
    while rclpy.ok() and not (D / "stop").exists():
        rclpy.spin_once(node, timeout_sec=0.01)
        for q in sorted(D.glob("req_*.npz")):
            rid = q.stem[4:]
            try:
                t0 = time.perf_counter()
                if a.raw:
                    data = q.read_bytes()
                else:
                    z = np.load(q, allow_pickle=False)
                    buf = io.BytesIO()
                    np.savez_compressed(buf, **{k: z[k] for k in z.files})
                    data = buf.getvalue()
                raw = q.stat().st_size
            except Exception:
                continue                                  # 아직 쓰는 중
            m = CompressedImage()
            m.header.stamp = node.get_clock().now().to_msg()
            m.header.frame_id = rid
            m.format = "fab_npz"
            m.data = data
            sent[rid] = (time.perf_counter(), len(data))
            pub.publish(m)
            q.unlink()
            print(f"[창구] {rid} 요청 보냄: {raw / 1e6:.2f} MB -> {len(data) / 1e6:.2f} MB, 준비 {1000 * (time.perf_counter() - t0):.0f} ms", flush=True)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
