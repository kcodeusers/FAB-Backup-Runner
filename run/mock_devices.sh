#!/usr/bin/env bash
# fab_interfaces 빌드 + AMR 모사 장치(ROS 2 작업 서버)
source "$(dirname "$0")/env.sh"
source /opt/ros/jazzy/setup.bash
b="/tmp/fabflow-python-jobs-$UID"
colcon --log-base "$b/log" build --base-paths src/fab_interfaces \
  --build-base "$b/build" --install-base "$b/install" >/dev/null || exit 1
export FAB_IFACE="$b/install"
exec bash "$REPO/run/job_ros.sh" /usr/bin/python3 -B "$REPO/app/backend/mock_devices.py"
