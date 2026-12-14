#!/usr/bin/env bash
# 1차 통합 조건: AMR 2대 + 회피(fusion) + 규칙 기반 작업자 1명, 데모 상자·카트·트레이 없음. 인자: 시드 (기본 1)
source "$(dirname "$0")/env.sh"
exec env -u PYTHONPATH -u PYTHONHOME -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH \
  ROS_DISTRO=jazzy RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
  LD_LIBRARY_PATH="$HOME/isaacsim/exts/isaacsim.ros2.bridge/jazzy/lib" \
  "$HOME/isaacsim/python.sh" src/dispatch/isaac_control/isaac_amr_executor.py \
  --robots 2 --avoid "${AVOID:-fusion}" --obstacles none --workers 1 --seed "${1:-1}" "${@:2}"
