#!/usr/bin/env bash
# 연속 운반 시험: 실행기(run/continuous_executor.sh)에 끊김 없이 운반 명령. 인자: 분 (기본 25)
source "$(dirname "$0")/env.sh"
source /opt/ros/jazzy/setup.bash
mkdir -p "$REPO/tmp"
cd src/dispatch && exec python3 -m isaac_control.continuous_test --minutes "${1:-25}" --log "$REPO/tmp/continuous_isaac.jsonl" "${@:2}"
