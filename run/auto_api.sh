#!/usr/bin/env bash
set -euo pipefail
: "${FAB_STATIONS:?Set the verified dual station table shared with the launcher}"
: "${FAB_DB:?Set a dedicated dual fleet database path}"
: "${FAB_OPERATOR_PASSWORD:?Set the operator password}"
: "${FAB_SCENE_TOKEN:?Set a separate Isaac runtime token}"
: "${FAB_BRIDGE_TOKENS:?Set a separate token for each AMR}"
export FAB_FLEET=1 FAB_MAP_PROFILE=dual FAB_AUTO_DISPATCH=1
export FAB_AMRS="${FAB_AMRS:-amr_1}"
exec bash "$(dirname -- "${BASH_SOURCE[0]}")/api.sh"
