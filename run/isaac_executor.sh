#!/usr/bin/env bash
# Isaac Sim: AMR 2대 + 장애물 회피(fusion) + 데모 장애물. "AMR 2대 준비" 로그가 뜨면 준비 완료.
source "$(dirname "$0")/env.sh"
exec env -u PYTHONPATH -u PYTHONHOME -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH \
  ROS_DISTRO=jazzy RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
  LD_LIBRARY_PATH="$HOME/isaacsim/exts/isaacsim.ros2.bridge/jazzy/lib" \
  "$HOME/isaacsim/python.sh" src/dispatch/isaac_control/isaac_amr_executor.py \
  --robots 2 --avoid "${AVOID:-fusion}" --obstacles demo "$@"
