#!/usr/bin/env bash
# API <-> ROS 2 Action 브리지
source "$(dirname "$0")/env.sh"
source /opt/ros/jazzy/setup.bash
source "/tmp/fabflow-practice-$UID/install/setup.bash"
export FAB_URL=http://127.0.0.1:8000
exec /usr/bin/python3 app/backend/bridge.py
