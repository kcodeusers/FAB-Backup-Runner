#!/usr/bin/env python3
"""Isaac 노트북: 손목 비전을 다른 노트북에서 계산하게 하는 대리 실행 파일 (예전 vision_remote.sh, 2026-12-17).

관제 연동 실행기는 비전을 이렇게 띄웁니다:   <비전 파이썬> vision_server.py --weights W --dir D --warm M
FAB_VISION_PYTHON 을 이 파일로 주면(ros2 launch ... split_vision:=remote), 모델을 여기서 돌리는 대신 창구(vision_gateway.py)를 띄웁니다.
  Isaac 이 D 에 쓴 요청 파일 -> 토픽 /amr_1/wrist_vision/request -> 비전 노트북 -> /amr_1/wrist_vision/result -> D 에 결과 파일
환경 변수: FAB_VISION_DOMAIN (기본 179), FAB_DDS_RANGE (기본 SUBNET. 한 노트북에서 흉내 낼 때는 LOCALHOST),
          FAB_VISION_AMR (기본 amr_1: 비전 서버 하나를 모든 로봇이 같이 씀)
"""
import os
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[3] / "src"))
from fab_run.env import ros_env  # noqa: E402

args = sys.argv[1:]
folder = args[args.index("--dir") + 1] if "--dir" in args[:-1] else ""
if not folder:
    print("vision_remote.py: --dir 가 없습니다", flush=True)
    raise SystemExit(2)
env = ros_env({k: v for k, v in os.environ.items() if k != "ROS_DISCOVERY_SERVER"})
env.pop("ROS_DISCOVERY_SERVER", None)
# 창구는 비전 노트북하고만 ROS 로 말함(Isaac 과는 폴더로) -> 실행마다 바뀌는 도메인과 따로, 정해 둔 번호를 씀 (비전 노트북의 도메인과 같아야 함)
env.update(ROS_DOMAIN_ID=os.environ.get("FAB_VISION_DOMAIN", "179"),
           ROS_AUTOMATIC_DISCOVERY_RANGE=os.environ.get("FAB_DDS_RANGE", "SUBNET"),
           RMW_IMPLEMENTATION="rmw_fastrtps_cpp", FASTDDS_BUILTIN_TRANSPORTS="UDPv4", PYTHONUNBUFFERED="1")
amr = os.environ.get("FAB_VISION_AMR", "amr_1")
print(f"[비전 대리] 창구로 바꿔 띄움: 로봇 이름 {amr}, 폴더 {folder}, 도메인 {env['ROS_DOMAIN_ID']}, 통신 범위 {env['ROS_AUTOMATIC_DISCOVERY_RANGE']}", flush=True)
os.execve("/usr/bin/python3", ["/usr/bin/python3", "-B", str(HERE / "vision_gateway.py"), "--amr", amr, "--dir", folder], env)
