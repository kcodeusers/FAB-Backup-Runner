#!/usr/bin/env bash
# 관제 API + 화면 (http://127.0.0.1:8000). 매번 새 DB. AI 배차: FAB_POLICY=ai FAB_HOT_PODS=<pod_id> ./run/api.sh
source "$(dirname "$0")/env.sh"
export FAB_DB="${FAB_DB:-$(mktemp --suffix=.sqlite3)}"
echo "DB: $FAB_DB  policy: ${FAB_POLICY:-rule}"
# 두 PC로 실행할 때는 FAB_API_HOST에 관제 PC의 유선 IP를 지정합니다.
cd app/backend && exec uv run --with PyYAML uvicorn app.main:app --host "${FAB_API_HOST:-127.0.0.1}" --port 8000
