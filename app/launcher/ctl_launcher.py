#!/usr/bin/env python3
"""Serve FABFLOW 3DX and control the existing FastAPI process on one address."""
import argparse
import fcntl
from functools import partial
from http.server import ThreadingHTTPServer
import os
from pathlib import Path
import signal
from tempfile import TemporaryDirectory

from control_process import ControlLauncher
from dashboard_bridge import DashboardBridge
from frontend_server import frontend_server, interrupt
from ros_telemetry import Poses, start_ros


HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]


def port_number(value):
    port = int(value)
    if not 1 <= port <= 65535:
        raise argparse.ArgumentTypeError("포트 번호는 1~65535 사이여야 합니다.")
    return port


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default=os.environ.get("FAB_API_HOST", "127.0.0.1"))
    parser.add_argument("--port", type=port_number, default=os.environ.get("FAB_API_PORT", "8000"))
    parser.add_argument("--state-dir", type=Path, default=HERE, help="Run config, SQLite files and API logs")
    parser.add_argument("--ros", action="store_true", help="Read AMR odometry, joint states and Isaac Pod poses")
    args = parser.parse_args()
    state_dir = args.state_dir.resolve()
    state_dir.mkdir(parents=True, exist_ok=True)
    with (state_dir / "run_config.lock").open("a") as state_lock:
        try:
            fcntl.flock(state_lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            parser.error(f"다른 런처가 실행 경로를 사용 중입니다. ({state_dir})")
        try:
            return serve(args, state_dir)
        except (OSError, RuntimeError) as error:
            parser.exit(1, f"관제 런처를 시작할 수 없습니다. {error}\n")


def serve(args, state_dir):
    poses = Poses()
    launcher = stop_ros = None
    previous_signal = signal.signal(signal.SIGTERM, interrupt)
    try:
        with (
            ThreadingHTTPServer((args.host, args.port), DashboardBridge) as server,
            frontend_server() as frontend_port,
            TemporaryDirectory(prefix="fabflow-api-") as runtime,
        ):
            launcher = ControlLauncher(REPO, state_dir, Path(runtime) / "api.sock")
            try:
                if args.ros:
                    os.environ.setdefault("ROS_DOMAIN_ID", "150")
                    os.environ.setdefault("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
                    stop_ros = start_ros(poses)
                server.RequestHandlerClass = partial(
                    DashboardBridge, frontend_port=frontend_port, launcher=launcher, poses=poses,
                )
                print(f"FabFlow 3D 관제 시스템: http://{args.host}:{args.port}/", flush=True)
                server.serve_forever()
            finally:
                launcher.close()
    except KeyboardInterrupt:
        return 0
    finally:
        signal.signal(signal.SIGTERM, previous_signal)
        if stop_ros:
            stop_ros()


if __name__ == "__main__":
    raise SystemExit(main())
