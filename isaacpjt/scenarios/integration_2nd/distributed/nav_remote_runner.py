"""주행 노트북: Isaac 노트북이 알려 준 설정으로 주행 프로그램을 띄움 (2026-12-17).

/fabflow/nav_config 를 기다렸다가, 받은 스위치를 환경 변수로 넣어 src/fab_run/nav.py (FBR 주행) 를 띄운다.
Isaac 쪽이 새 실행을 시작하면(실행 이름이 바뀌면) 주행 프로그램을 내리고 새 설정으로 다시 띄운다.

    python3 distributed/nav_remote_runner.py --root 저장소   (보통은 ros2 launch launch/fab.launch.py role:=ai)
"""
import argparse
import json
import os
import signal
import subprocess
import sys
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from std_msgs.msg import String

LATCH = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", required=True, help="주행 코드가 든 저장소 사본")
    a = ap.parse_args()
    root = Path(a.root).resolve()
    sys.path.insert(0, str(root / "src"))
    from fab_run import env as fenv
    integ = root / "isaacpjt/scenarios/integration_2nd/integration"
    state = {"run": None, "proc": None, "new": None}

    def on_cfg(m):
        try:
            state["new"] = json.loads(m.data)
        except Exception as e:
            print(f"[주행 노트북] 설정을 못 읽음: {e}", flush=True)

    def stop():
        p = state["proc"]
        if p and p.poll() is None:
            os.killpg(p.pid, signal.SIGINT)
            try:
                p.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(p.pid, signal.SIGKILL)
        state["proc"] = None

    def quit_(*_):                      # 뒤에서 띄우면 Ctrl+C 신호가 무시됨 -> 종료 신호(TERM)로도 주행 프로그램까지 같이 내림
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, quit_)
    signal.signal(signal.SIGINT, quit_)
    rclpy.init()
    node = Node("fab_nav_remote_runner")
    node.create_subscription(String, "/fabflow/nav_config", on_cfg, LATCH)
    print(f"[주행 노트북] 설정을 기다림 (/fabflow/nav_config, 도메인 {os.environ.get('ROS_DOMAIN_ID')})", flush=True)
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.5)
            c, state["new"] = state["new"], None
            if c and c.get("run") != state["run"]:
                stop()
                env = {k: v for k, v in os.environ.items() if not k.startswith(("FAB_", "FBR_"))}   # 여기 남아 있던 예전 스위치는 버림
                env.update({k: str(v) for k, v in c.get("switches", {}).items()})
                env.update(FAB_INTEGRATION_DIR=str(integ), PYTHONUNBUFFERED="1", PYTHONDONTWRITEBYTECODE="1")
                # 주행 노드는 FbrGoto 작업(fab_interfaces)을 쓰므로 이 노트북의 overlay 를 읽음 (FAB_IFACE -> install-python -> install)
                env = {k: v for k, v in fenv.overlay_env(env, check=False).items() if k != "ROS_DISCOVERY_SERVER"}
                cmd = ["/usr/bin/python3", "-B", str(root / "src/fab_run/nav.py"),
                       "--map", str(integ / "fleet/nav_map_dual.json"), "--robots", *c["robots"]]
                state["proc"] = subprocess.Popen(cmd, env=env, start_new_session=True)
                state["run"] = c.get("run")
                print(f"[주행 노트북] 실행 {c.get('run')}: 로봇 {' '.join(c['robots'])}, 스위치 {len(c.get('switches', {}))}개로 주행 프로그램 띄움", flush=True)
            p = state["proc"]
            if p and p.poll() is not None:
                print(f"[주행 노트북] 주행 프로그램이 끝남 (코드 {p.returncode}). 다음 설정을 기다림", flush=True)
                state["proc"] = None
                state["run"] = None if p.returncode else state["run"]
    except KeyboardInterrupt:
        pass
    finally:
        stop()


if __name__ == "__main__":
    main()
