"""FBR 주행 준비 확인 (예전 wait_for_nav2.py 자리): 로봇마다 /<ns>/fbr_nav/goto 작업 서버가 보이면 준비됨.

읽기만 한다 (목표 · 속도 · 배차를 보내지 않음). 관제 브리지는 이게 통과한 뒤 시작한다.
    python3 -B src/fab_run/wait_fbr.py amr_01 amr_02 [--timeout 25]
"""
import argparse
import json
import time

import rclpy
from fab_interfaces.action import FbrGoto
from fab_interfaces.transport import JobClient


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("namespaces", nargs="+")
    parser.add_argument("--timeout", type=float, default=25.0)
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node("amr_trial_fbr_readiness")
    clients = {ns: JobClient(node, FbrGoto, f"/{ns}/fbr_nav/goto") for ns in args.namespaces}
    deadline = time.monotonic() + args.timeout
    ready = {}
    try:
        while rclpy.ok() and time.monotonic() < deadline:
            ready = {ns: c.server_is_ready() for ns, c in clients.items()}
            if all(ready.values()):
                break
            rclpy.spin_once(node, timeout_sec=.05)
    finally:
        ok = bool(ready) and all(ready.values())
        print(json.dumps(dict(ready=ok, servers=ready, scope="read-only FBR goto server discovery; no commands sent")), flush=True)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
