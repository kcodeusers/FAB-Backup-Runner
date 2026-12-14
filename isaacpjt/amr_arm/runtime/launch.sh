#!/usr/bin/env bash
set -e
runtime_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
if [ -d /opt/ros/jazzy/lib ]; then export LD_LIBRARY_PATH="/opt/ros/jazzy/lib:${LD_LIBRARY_PATH:-}"; fi
export ROS_DISTRO="${ROS_DISTRO:-jazzy}"
isaac_root="${ISAAC_SIM_ROOT:-/home/rokey/isaacsim}"
exec "$isaac_root/python.sh" "$runtime_dir/run.py" "$@"
