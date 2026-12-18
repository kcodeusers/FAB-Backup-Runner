#!/bin/bash
# Isaac 노트북: 손목 비전을 다른 노트북에서 계산하게 하는 대리 실행 파일 (2026-12-17).
# 관제 연동 실행기는 비전을 이렇게 띄웁니다:   <비전 파이썬> vision_server.py --weights W --dir D --warm M
# FAB_VISION_PYTHON 을 이 파일로 주면, 모델을 여기서 돌리는 대신 창구(vision_gateway.py)를 띄웁니다.
#   Isaac 이 D 에 쓴 요청 파일 -> 토픽 /amr_1/wrist_vision/request -> 비전 노트북 -> /amr_1/wrist_vision/result -> D 에 결과 파일
# 실행기 · Isaac 코드는 그대로입니다. 켜는 법: FAB_SPLIT_VISION=remote bash tools/demo_isaac.sh ... (또는 tools/ctl_cycle.sh)
# 환경 변수: FAB_VISION_DOMAIN (기본 179), FAB_DDS_RANGE (기본 SUBNET. 한 노트북에서 흉내 낼 때는 LOCALHOST), FAB_VISION_AMR (기본 amr_1: 비전 서버 하나를 모든 로봇이 같이 씀)
HERE=$(cd "$(dirname "$0")" && pwd)
D=""
while [ $# -gt 0 ]; do [ "$1" = "--dir" ] && D=$2; shift; done
[ -z "$D" ] && { echo "vision_remote.sh: --dir 가 없습니다"; exit 2; }
set +u
source /opt/ros/jazzy/setup.bash
unset ROS_DISCOVERY_SERVER
# 창구는 비전 노트북하고만 ROS 로 말함(Isaac 과는 폴더로) -> 실행마다 바뀌는 도메인과 따로, 정해 둔 번호를 씀 (비전 노트북의 DOMAIN 과 같아야 함)
export ROS_DOMAIN_ID=${FAB_VISION_DOMAIN:-179}
export ROS_AUTOMATIC_DISCOVERY_RANGE=${FAB_DDS_RANGE:-SUBNET} RMW_IMPLEMENTATION=rmw_fastrtps_cpp FASTDDS_BUILTIN_TRANSPORTS=UDPv4 PYTHONUNBUFFERED=1
echo "[비전 대리] 창구로 바꿔 띄움: 로봇 이름 ${FAB_VISION_AMR:-amr_1}, 폴더 $D, 도메인 $ROS_DOMAIN_ID, 통신 범위 $ROS_AUTOMATIC_DISCOVERY_RANGE"
exec /usr/bin/python3 -B "$HERE/vision_gateway.py" --amr "${FAB_VISION_AMR:-amr_1}" --dir "$D"
