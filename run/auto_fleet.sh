#!/usr/bin/env bash
# The API and AMR bridge are separate processes; run this launcher in their ROS domain.
set -euo pipefail
repo_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
exec python3 -B "$repo_dir/isaacpjt/scenarios/integration_1st/tools/run_integrated_trial.py" \
  --domain-id "${ROS_DOMAIN_ID:-151}" \
  --trial "${FAB_FLEET_TRIAL:?Set the verified fleet navigation profile}" \
  --arm-stations "${FAB_ARM_STATIONS:?Set the verified arm plan JSON}" \
  --fab-tool-ports "${FAB_TOOL_PORTS:?Set the dual equipment port JSON}" \
  --fleet-stations "${FAB_STATIONS:?Set the same dual station table as the API}" "$@"
