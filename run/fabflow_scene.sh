#!/usr/bin/env bash
# Isaac Sim 연습 팹 관제 상태 표시 장면 (관제 시스템용. 회피 실행기와 동시에 켜지 마세요)
source "$(dirname "$0")/env.sh"
exec env -u PYTHONPATH -u PYTHONHOME -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH \
  ROS_DISTRO=jazzy RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
  LD_LIBRARY_PATH="$HOME/isaacsim/exts/isaacsim.ros2.bridge/jazzy/lib" \
  "$HOME/isaacsim/python.sh" isaacpjt/scenarios/fabflow_scene.py
