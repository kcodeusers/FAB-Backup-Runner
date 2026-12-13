#!/usr/bin/env bash
set -eo pipefail
navigation_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
# Isaac Python의 라이브러리를 시스템 ROS 프로세스로 가져오지 않는다.
unset PYTHONPATH LD_LIBRARY_PATH AMENT_PREFIX_PATH COLCON_PREFIX_PATH ROS_DISTRO
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-50}"
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
exec /usr/bin/python3 "$navigation_dir/scripts/go_to.py" "$@"
