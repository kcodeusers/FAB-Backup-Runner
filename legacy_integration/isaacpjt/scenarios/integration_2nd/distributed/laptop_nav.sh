#!/bin/bash
# AI · 주행 노트북에서 띄우는 것: 주행 판단(fbr_nav). Isaac 노트북의 센서 · 위치 토픽을 받아 속도 명령을 보냄 (2026-12-17)
#   bash distributed/laptop_nav.sh
# Isaac 노트북은 FAB_SPLIT_NAV=remote 로 켬. 순서는 상관없음: 이 스크립트는 Isaac 쪽이 토픽(/fabflow/nav_config)으로 알려 주는
# 설정(로봇 목록 · 스위치)을 기다렸다가 그 값으로 주행 프로그램을 띄우고, Isaac 쪽이 새 실행을 시작하면 새 설정으로 다시 띄움.
# 환경 변수: DOMAIN (기본 150 = 관제 연동 실행 기본), FAB_DDS_RANGE (기본 SUBNET), FBR_ROOT (주행 코드가 든 저장소, 기본 이 저장소; 예전 값 out/fbr_main_test)
S=$(cd "$(dirname "$0")/.." && pwd)
R=${FBR_ROOT:-$(cd "$S/../../.." && pwd)}                    # 기본: 이 저장소
[ -f "$R/isaacpjt/scenarios/integration_2nd/integration/fbr_nav_dual.py" ] || { echo "주행 코드가 없음: $R"; exit 1; }
source /opt/ros/jazzy/setup.bash
unset ROS_DISCOVERY_SERVER
export ROS_DOMAIN_ID=${DOMAIN:-150} ROS_AUTOMATIC_DISCOVERY_RANGE=${FAB_DDS_RANGE:-SUBNET} RMW_IMPLEMENTATION=rmw_fastrtps_cpp FASTDDS_BUILTIN_TRANSPORTS=UDPv4 PYTHONUNBUFFERED=1
echo "주행 노트북: 도메인 $ROS_DOMAIN_ID / 통신 범위 $ROS_AUTOMATIC_DISCOVERY_RANGE / 코드 $R"
exec /usr/bin/python3 -B "$S/distributed/nav_remote_runner.py" --root "$R"
