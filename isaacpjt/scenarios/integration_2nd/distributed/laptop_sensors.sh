#!/bin/bash
# 센서 노트북에서 띄우는 것: 라이다 · 로봇 카메라 토픽을 받는 쪽 (지금은 주기 · 크기 · 지연만 재는 자리 채움. 처리 노드가 생기면 이 자리에)
#   bash distributed/laptop_sensors.sh 작업폴더 amr_01 amr_02 amr_03
# 환경 변수: DOMAIN(기본 179) · FAB_DDS_RANGE(기본 SUBNET). 결과: 작업폴더/sensor_probe.json (10 s 마다 갱신)
cd "$(dirname "$0")/.."
W=$1; shift
[ -z "$W" ] || [ $# -lt 1 ] && { echo "쓰는 법: bash distributed/laptop_sensors.sh 작업폴더 amr_01 [amr_02 ...]"; exit 1; }
source /opt/ros/jazzy/setup.bash
unset ROS_DISCOVERY_SERVER
export ROS_DOMAIN_ID=${DOMAIN:-179} ROS_AUTOMATIC_DISCOVERY_RANGE=${FAB_DDS_RANGE:-SUBNET} RMW_IMPLEMENTATION=rmw_fastrtps_cpp FASTDDS_BUILTIN_TRANSPORTS=UDPv4 PYTHONUNBUFFERED=1
mkdir -p "$W"
echo "센서 노트북: 로봇 $* / 도메인 $ROS_DOMAIN_ID / 통신 범위 $ROS_AUTOMATIC_DISCOVERY_RANGE / 결과 $W/sensor_probe.json"
exec python3 -B distributed/sensor_probe.py --out "$W/sensor_probe.json" --robots "$@"
