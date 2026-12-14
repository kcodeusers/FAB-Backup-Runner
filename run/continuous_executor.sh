#!/usr/bin/env bash
# Isaac Sim: AMR 2대 + 회피(fusion) + 규칙 기반 작업자 2명·카트·트레이 (연속 운반 시험용).
# 인자: 시드 (기본 1). "AMR 2대 준비" 로그가 뜨면 준비 완료 → 다른 터미널에서 run/continuous_test.sh
exec "$(dirname "$0")/isaac_executor.sh" --obstacles workers --seed "${1:-1}" "${@:2}"
