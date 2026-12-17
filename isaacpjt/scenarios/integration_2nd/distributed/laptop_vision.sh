#!/bin/bash
# 비전 노트북에서 띄우는 것: 로봇마다 비전 서버 + 비전 노드 (Isaac 은 없음)
#   bash distributed/laptop_vision.sh 작업폴더 amr_1 amr_2 amr_3
# 환경 변수: VISION_ROOT · VISION_PY · DOMAIN(기본 179) · FAB_DDS_RANGE(기본 SUBNET, 한 PC 에서 시험할 때는 LOCALHOST) · METHOD · WEIGHTS
# Isaac 노트북과 같은 ROS_DOMAIN_ID · 같은 유선망이어야 함. 끝내기: Ctrl+C (작업폴더/<로봇>/stop 파일도 만듦)
cd "$(dirname "$0")/.."
W=$1; shift
[ -z "$W" ] || [ $# -lt 1 ] && { echo "쓰는 법: bash distributed/laptop_vision.sh 작업폴더 amr_1 [amr_2 ...]"; exit 1; }
source /opt/ros/jazzy/setup.bash
unset ROS_DISCOVERY_SERVER
export ROS_DOMAIN_ID=${DOMAIN:-179} ROS_AUTOMATIC_DISCOVERY_RANGE=${FAB_DDS_RANGE:-SUBNET} RMW_IMPLEMENTATION=rmw_fastrtps_cpp FASTDDS_BUILTIN_TRANSPORTS=UDPv4
# 비전 코드 · 가중치가 든 곳 (12-17): 관제 연동 실행과 같은 것을 쓰도록 저장소 사본의 pod_vision 이 있으면 그것, 없으면 이 폴더
V=${VISION_ROOT:-$(cd "$PWD/../../.." && pwd)/src/vision/pod_vision}   # 기본: 이 저장소의 pod_vision
VPY=${VISION_PY:-$V/.venv_vision/bin/python}                              # 비전용 파이썬 (torch · ultralytics 설치된 것)
[ -x "$VPY" ] || VPY=$PWD/.venv_vision/bin/python
[ -x "$VPY" ] || { echo "비전용 파이썬이 없음. VISION_PY=파이썬경로 를 주세요"; exit 1; }
[ -f "$V/tools/pod_bench/vision_server.py" ] || V=$PWD
export FAB_COLOR=1 PYTHONUNBUFFERED=1
[ "$V" = "$PWD" ] && export FAB_LAYOUT=dual FAB_SLOT_WEIGHTS=$PWD/runs/slot_color_v1/weights/yolo/weights/best.pt
pids=()
stop() { for a in "$@"; do echo stop > "$W/$a/stop"; done; sleep 2; for p in "${pids[@]}"; do kill -TERM $p 2>/dev/null; done; }
trap 'stop "$@"; exit 0' INT TERM
for a in "$@"; do
  mkdir -p "$W/$a"; rm -f "$W/$a/stop" "$W/$a/ready"
  (cd "$PWD" && exec "$VPY" "$V/tools/pod_bench/vision_server.py" --weights "$V/${WEIGHTS:-runs/pod_designb_v1}" --dir "$W/$a" --warm "${METHOD:-H2C:yolo11s_pose}") > "$W/vision_$a.log" 2>&1 &
  pids+=($!)
  python3 -B distributed/vision_node.py --amr "$a" --dir "$W/$a" > "$W/vision_node_$a.log" 2>&1 &
  pids+=($!)
done
# 카메라 화면 (12-17): 손목 카메라의 방금 찍은 사진 + YOLO 상자 · 꼭짓점, 주행용 깊이 카메라(앞 · 뒤)를 브라우저로 보여 줌. 끄려면 FAB_VISION_VIEW=0
if [ "${FAB_VISION_VIEW:-1}" != "0" ]; then
  # 주행용 깊이 카메라도 같이 (주행 토픽은 주행 도메인에 있음: NAV_DOMAIN 기본 150). 로봇 이름 amr_1 -> amr_01
  NAVR=""; for a in "$@"; do NAVR="$NAVR amr_0${a#amr_}"; done
  ROS_DOMAIN_ID=${NAV_DOMAIN:-150} python3 -B distributed/vision_view.py "$W" --port "${FAB_VISION_VIEW_PORT:-8095}" --depth $NAVR --live "$@" > "$W/vision_view.log" 2>&1 &
  pids+=($!)
  echo "인식 결과 화면: http://127.0.0.1:${FAB_VISION_VIEW_PORT:-8095}/"
fi
echo "비전 노트북: 코드 $V / 로봇 $* / 도메인 $ROS_DOMAIN_ID / 통신 범위 $ROS_AUTOMATIC_DISCOVERY_RANGE / 기록 $W"
wait
