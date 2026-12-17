#!/usr/bin/env bash
# 관제 API + 화면 (http://127.0.0.1:8000). 매번 새 DB. AI 배차: FAB_POLICY=ai FAB_HOT_PODS=<pod_id> ./run/api.sh
source "$(dirname "$0")/env.sh"
export FAB_DB="${FAB_DB:-$(mktemp --suffix=.sqlite3)}"
echo "DB: $FAB_DB  policy: ${FAB_POLICY:-rule}"
# 통합 런처는 내부 Unix 소켓으로 관제 API를 실행합니다.
frontend=()
if [[ -n "${FAB_API_SOCKET:-}" ]]; then
  bind=(--uds "$FAB_API_SOCKET")
else
  bind=(--host "${FAB_API_HOST:-127.0.0.1}" --port "${FAB_API_PORT:-8000}")
  if [[ -f "$REPO/app/frontend/.next/BUILD_ID" ]]; then
    frontend=(python3 -B "$REPO/app/launcher/frontend_server.py")
  fi
fi
cd app/backend && exec "${frontend[@]}" uv run --with PyYAML uvicorn app.main:app "${bind[@]}"
