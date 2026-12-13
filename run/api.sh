#!/usr/bin/env bash
# 관제 API + 화면 (http://127.0.0.1:8000). 매번 새 DB. AI 배차: FAB_POLICY=ai FAB_HOT_PODS=<pod_id> ./run/api.sh
source "$(dirname "$0")/env.sh"
export FAB_DB="${FAB_DB:-$(mktemp --suffix=.sqlite3)}"
echo "DB: $FAB_DB  policy: ${FAB_POLICY:-rule}"
cd app/backend && exec uv run fastapi dev --port 8000
