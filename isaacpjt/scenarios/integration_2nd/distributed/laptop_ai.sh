#!/bin/bash
# AI · 주행 노트북에서 이것 하나만 켜면 됨 (2026-12-17):
#   1) 주행 판단 (Isaac 노트북의 센서를 ROS 로 받아 속도 명령을 보냄)
#   2) 카메라 화면 (브라우저가 열림): 주행용 깊이 카메라 앞 · 뒤, 손목 카메라의 YOLO 인식 결과
#   3) 비전(YOLO): 비전용 파이썬(torch · ultralytics)이 있을 때만. 없으면 1) 2) 만 켜고 알려 줌
#   bash distributed/laptop_ai.sh              끄기: Ctrl+C (전부 같이 내려감)
# 주행 · 비전 기록은 이 터미널에 [주행] [비전] 머리말로 같이 나오고, 파일로도 작업폴더에 남음.
# 환경 변수: DOMAIN (주행 도메인, 기본 150) · VISION_DOMAIN (기본 179) · ROBOTS (기본 "1 2 3 4") · VISION_PY (비전용 파이썬 경로)
#           WORK (작업폴더, 기본 ~/fab_ai_work) · FAB_VISION_VIEW_PORT (기본 8095) · FAB_AI_VISION=0 이면 비전을 안 켬
# Isaac 노트북은 FAB_SPLIT_NAV=remote (비전까지 넘기려면 FAB_SPLIT_VISION=remote 도) 로 켬.
cd "$(dirname "$0")/.." || exit 1
ROOT=$(cd ../../.. && pwd)
W=${WORK:-$HOME/fab_ai_work}; mkdir -p "$W"
NAVD=${DOMAIN:-150}; PORT=${FAB_VISION_VIEW_PORT:-8095}
N=""; V=""; for i in ${ROBOTS:-1 2 3 4}; do N="$N amr_0$i"; V="$V amr_$i"; done
VROOT=${VISION_ROOT:-$ROOT/src/vision/pod_vision}
VPY=${VISION_PY:-$VROOT/.venv_vision/bin/python}; [ -x "$VPY" ] || VPY=$PWD/.venv_vision/bin/python
pids=()
down() { trap - INT TERM EXIT; echo; echo "내리는 중..."; for p in "${pids[@]}"; do kill -TERM "$p" 2>/dev/null; done; wait 2>/dev/null; exit 0; }
trap down INT TERM EXIT
echo "AI · 주행 노트북: 주행 도메인 $NAVD / 로봇$N / 작업폴더 $W"

DOMAIN=$NAVD FBR_ROOT=${FBR_ROOT:-$ROOT} bash distributed/laptop_nav.sh > >(tee "$W/nav.log" | sed -u 's/^/[주행] /') 2>&1 &
pids+=($!)

if [ "${FAB_AI_VISION:-1}" != "0" ] && [ -x "$VPY" ]; then
  echo "비전(YOLO) 켬: $VPY"
  # 카메라 화면은 비전 스크립트가 같이 띄움 (손목 카메라 결과 + 깊이 카메라)
  DOMAIN=${VISION_DOMAIN:-179} NAV_DOMAIN=$NAVD VISION_ROOT=$VROOT VISION_PY=$VPY FAB_VISION_VIEW_PORT=$PORT \
    bash distributed/laptop_vision.sh "$W" $V > >(tee "$W/vision.log" | sed -u 's/^/[비전] /') 2>&1 &
  pids+=($!)
else
  echo "비전(YOLO)은 안 켬: 비전용 파이썬이 없음 ($VPY). 주행과 깊이 카메라 화면만 켭니다. 켜려면 VISION_PY=파이썬경로 를 주세요"
  ( source /opt/ros/jazzy/setup.bash; unset ROS_DISCOVERY_SERVER
    export ROS_DOMAIN_ID=$NAVD ROS_AUTOMATIC_DISCOVERY_RANGE=${FAB_DDS_RANGE:-SUBNET} RMW_IMPLEMENTATION=rmw_fastrtps_cpp FASTDDS_BUILTIN_TRANSPORTS=UDPv4
    exec python3 -B distributed/vision_view.py "$W" --port "$PORT" --depth $N --live $V ) > "$W/vision_view.log" 2>&1 &
  pids+=($!)
fi
echo "카메라 화면: http://127.0.0.1:$PORT/   (다른 컴퓨터에서는 http://이 노트북 주소:$PORT/)"
wait
