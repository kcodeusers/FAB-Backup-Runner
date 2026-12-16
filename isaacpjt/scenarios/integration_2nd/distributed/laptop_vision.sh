#!/bin/bash
# 비전 노트북에서 띄우는 것: 로봇마다 비전 서버 + 비전 노드 (Isaac 은 없음)
#   bash distributed/laptop_vision.sh 작업폴더 amr_1 amr_2 amr_3
# 환경 변수: DOMAIN(기본 179) · FAB_DDS_RANGE(기본 SUBNET, 한 PC 에서 시험할 때는 LOCALHOST) · METHOD · WEIGHTS
# Isaac 노트북과 같은 ROS_DOMAIN_ID · 같은 유선망이어야 함. 끝내기: Ctrl+C (작업폴더/<로봇>/stop 파일도 만듦)
cd "$(dirname "$0")/.."
W=$1; shift
[ -z "$W" ] || [ $# -lt 1 ] && { echo "쓰는 법: bash distributed/laptop_vision.sh 작업폴더 amr_1 [amr_2 ...]"; exit 1; }
source /opt/ros/jazzy/setup.bash
unset ROS_DISCOVERY_SERVER
export ROS_DOMAIN_ID=${DOMAIN:-179} ROS_AUTOMATIC_DISCOVERY_RANGE=${FAB_DDS_RANGE:-SUBNET} RMW_IMPLEMENTATION=rmw_fastrtps_cpp FASTDDS_BUILTIN_TRANSPORTS=UDPv4
export FAB_COLOR=1 FAB_LAYOUT=dual FAB_SLOT_WEIGHTS=$PWD/runs/slot_color_v1/weights/yolo/weights/best.pt PYTHONUNBUFFERED=1
pids=()
stop() { for a in "$@"; do echo stop > "$W/$a/stop"; done; sleep 2; for p in "${pids[@]}"; do kill -INT $p 2>/dev/null; done; }
trap 'stop "$@"; exit 0' INT TERM
for a in "$@"; do
  mkdir -p "$W/$a"; rm -f "$W/$a/stop" "$W/$a/ready"
  .venv_vision/bin/python tools/pod_bench/vision_server.py --weights "$PWD/${WEIGHTS:-runs/pod_color_v1}" --dir "$W/$a" --warm "${METHOD:-H2C:yolo11s_pose}" > "$W/vision_$a.log" 2>&1 &
  pids+=($!)
  python3 -B distributed/vision_node.py --amr "$a" --dir "$W/$a" > "$W/vision_node_$a.log" 2>&1 &
  pids+=($!)
done
echo "비전 노트북: 로봇 $* / 도메인 $ROS_DOMAIN_ID / 통신 범위 $ROS_AUTOMATIC_DISCOVERY_RANGE / 기록 $W"
wait
