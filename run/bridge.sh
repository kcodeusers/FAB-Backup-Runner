#!/usr/bin/env bash
# API <-> ROS 2 Action 브리지
source "$(dirname "$0")/env.sh"
source /opt/ros/jazzy/setup.bash
if [[ -n "${FAB_IFACE:-}" ]]; then
  source "$FAB_IFACE/setup.bash" || exit 1
elif [[ "${FAB_FLEET:-0}" == "1" ]]; then
  source "$REPO/install/setup.bash" || exit 1
else
  source "/tmp/fabflow-practice-$UID/install/setup.bash" || exit 1
fi
export FAB_URL="${FAB_URL:-http://127.0.0.1:8000}"
exec /usr/bin/python3 app/backend/bridge.py
