#!/usr/bin/env bash
# 별도 정차표가 없으면 저장소의 dual 설정으로 경량 Isaac과 관제 브리지를 함께 실행합니다.
set -euo pipefail
repo_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ -z "${FAB_FLEET_TRIAL:-}${FAB_ARM_STATIONS:-}${FAB_TOOL_PORTS:-}${FAB_STATIONS:-}" ]]; then
  exec python3 -B "$repo_dir/run/dual_trial.py" isaac --low-resource --with-bridges "$@"
fi
exec python3 -B "$repo_dir/isaacpjt/scenarios/integration_1st/tools/run_integrated_trial.py" \
  --domain-id "${ROS_DOMAIN_ID:-151}" \
  --trial "${FAB_FLEET_TRIAL:?Set the verified fleet navigation profile}" \
  --arm-stations "${FAB_ARM_STATIONS:?Set the verified arm plan JSON}" \
  --fab-tool-ports "${FAB_TOOL_PORTS:?Set the dual equipment port JSON}" \
  --fleet-stations "${FAB_STATIONS:?Set the same dual station table as the API}" "$@"
