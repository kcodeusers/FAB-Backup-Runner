"""Isaac 노트북: 로봇 위치 · 팔 관절 · Pod 자세를 ROS 에서 읽어 관제 노트북 런처로 웹 요청으로 보냄 (2026-12-17).

새 관제 화면(팀 저장소 #74)은 실제 운전 때 이 자료(런처의 /telemetry/poses)로만 로봇 · 팔 · Pod 를 그린다.
런처의 --ros 는 런처가 Isaac 과 같은 ROS 망에 있어야 하는데, 두 노트북은 웹 요청으로만 이어져 있다.
-> 팀 코드(app/launcher/ros_telemetry.py)의 읽는 부분을 그대로 쓰고, 읽은 묶음을 0.05 s 마다 POST /telemetry/push 로 보낸다.

    source /opt/ros/jazzy/setup.bash   (Isaac 실행과 같은 ROS_DOMAIN_ID)
    python3 app/launcher/telemetry_relay.py --launcher http://관제노트북:8000
"""
import argparse
import json
from pathlib import Path
import sys
import time
import urllib.request


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--launcher", default="http://10.10.0.5:8000")
    ap.add_argument("--code", default=str(Path(__file__).resolve().parent), help="ros_telemetry.py 가 든 폴더 (기본: 이 파일 옆)")
    ap.add_argument("--hz", type=float, default=20.0)
    a = ap.parse_args()
    sys.path.insert(0, a.code)
    from ros_telemetry import Poses, start_ros
    poses = Poses()
    stop = start_ros(poses)
    url = a.launcher.rstrip("/") + "/telemetry/push"
    print(f"[위치 전달] ROS -> {url} ({a.hz:.0f} Hz)", flush=True)
    sent = fail = 0
    last = time.monotonic()
    try:
        while True:
            t0 = time.monotonic()
            packet = poses.snapshot()
            if packet["poses"] or packet["pod_frame"] or packet["worker_frame"] or packet["parked_frame"]:
                try:
                    req = urllib.request.Request(url, data=json.dumps(packet).encode(), headers={"Content-Type": "application/json"})
                    urllib.request.urlopen(req, timeout=1.0).read()
                    sent += 1
                except Exception:
                    fail += 1
            if t0 - last > 10.0:
                pods = len((packet["pod_frame"] or {}).get("pods", []))
                print(f"[위치 전달] 10 s: 보냄 {sent}, 실패 {fail}, 로봇 {len(packet['poses'])}대, Pod {pods}개", flush=True)
                sent = fail = 0
                last = t0
            time.sleep(max(0.0, 1.0 / a.hz - (time.monotonic() - t0)))
    except KeyboardInterrupt:
        pass
    finally:
        stop()


if __name__ == "__main__":
    main()
