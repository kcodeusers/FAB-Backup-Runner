#!/usr/bin/env bash
# API <-> ROS 2 작업 브리지
source "$(dirname "$0")/env.sh"
if [[ -z "${FAB_IFACE:-}" && "${FAB_FLEET:-0}" != "1" && -z "${FAB_TEAM_ROUTE:-}" ]]; then
  # 기존 모사 실행 스크립트가 만든 임시 overlay를 사용합니다.
  export FAB_IFACE="/tmp/fabflow-python-jobs-$UID/install"
fi
export FAB_URL="${FAB_URL:-http://127.0.0.1:8000}"
exec bash "$REPO/run/job_ros.sh" /usr/bin/python3 -B "$REPO/app/backend/bridge.py"
