#!/usr/bin/env bash
# 회피·충돌 판정 테스트. 인자: 구간 수 (기본 1, 최대 3)
source "$(dirname "$0")/env.sh"
source /opt/ros/jazzy/setup.bash
cd src/dispatch && exec python3 -m isaac_control.avoid_test --legs "${1:-1}"
