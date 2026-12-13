#!/usr/bin/env bash
# RViz는 시스템 ROS Jazzy를 사용하고, Isaac은 Python 3.11용 내장 Jazzy를 사용한다.
# 두 프로세스의 라이브러리 경로를 분리하고 DDS 도메인과 구현만 공유한다.
set -eo pipefail
script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
isaac_dir="${FAB_ISAAC_SIM:-$HOME/isaacsim}"
export ROS2_ENABLED=1
jazzy_dir=/opt/ros/jazzy
bridge_dir="$isaac_dir/exts/isaacsim.ros2.bridge/jazzy"

if [[ ! -x "$isaac_dir/python.sh" || ! -d "$bridge_dir/rclpy" || ! -x "$jazzy_dir/bin/rviz2" ]]; then
    printf '%s\n' 'Isaac Sim 5.1, 내장 Jazzy Python, /opt/ros/jazzy/bin/rviz2 설치 경로를 확인하세요.' >&2
    exit 1
fi

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-50}"
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp

(
    unset PYTHONPATH LD_LIBRARY_PATH AMENT_PREFIX_PATH COLCON_PREFIX_PATH ROS_DISTRO
    source "$jazzy_dir/setup.bash"
    exec "$jazzy_dir/bin/ros2" launch "$script_dir/fabmover_nav2.launch.py"
) &
nav2_pid=$!
trap 'kill -INT "$nav2_pid" 2>/dev/null || true; wait "$nav2_pid" 2>/dev/null || true' EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

(
    unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH PYTHONEXE
    export ROS_DISTRO=jazzy
    export PYTHONPATH="$bridge_dir/rclpy"
    export LD_LIBRARY_PATH="$bridge_dir/lib"
    "$isaac_dir/python.sh" "$script_dir/scripts/fabmover_navigation.py" "$@"
)
