#!/bin/bash
# 영상용 통신 창: 가장 최근 명령(runs/integrated/cmd_*)의 팔 명령 · 상태 토픽을 한 줄씩 보여 줌
#   터미널 A: python3 tools/fab_cmd.py s1 2 tool1 --slot-check --gui
#   터미널 B: tools/fab_watch.sh            (명령을 내린 뒤 실행. 토픽 /fabflow/amr_1/arm/cmd · arm/status)
source /opt/ros/*/setup.bash
unset ROS_DISCOVERY_SERVER
export ROS_DOMAIN_ID=${1:-178} ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RMW_IMPLEMENTATION=rmw_fastrtps_cpp
show() {  # $1 = 토픽, $2 = 표시 이름
  ros2 topic echo --full-length "$1" std_msgs/msg/String 2>/dev/null | grep --line-buffered "^data:" | grep --line-buffered -v alive \
    | while read -r l; do echo "$(date +%H:%M:%S) $2 ${l#data: }"; done
}
echo "통신 보기 (ROS_DOMAIN_ID=$ROS_DOMAIN_ID): 관제 -> 팔 = [명령], 팔 -> 관제 = [상태]"
show /fabflow/amr_1/arm/cmd "[명령]" &
show /fabflow/amr_1/arm/status "[상태]" &
trap 'kill 0' INT
wait
