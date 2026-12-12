# app/backend — 통합 관제 서버

담당은 이승재입니다.

FastAPI가 공정별 Pod 재고, 장비 상태, 운반 배정과 도착 예약을 관리합니다. 일반 반송은 OHT가 담당하고, 다음 공정의 투입 재고가 OHT 도착 전에 소진될 것으로 예상되면 가용 AMR이 스토커 또는 직전 공정의 완료 Pod 임시 보관 구역에서 보충합니다.

| 파일·폴더 | 역할 |
|---|---|
| `app/main.py`, `app/routers/` | FastAPI 실행, 대시보드 제공, 관제·재고·장치 API |
| `app/services/dispatch.py` | 가공·운반 배정, 선제 보충 판단, 중복 배정과 중복 도착 예약 방지 |
| `app/database/` | SQLite 초기화, Pod·작업·보류·시험 장애 저장 |
| `bridge.py` | 0.5초마다 FastAPI와 작업·상태를 교환하고 ROS 2 Action 전달 |
| `mock_devices.py` | 공정 장비 3대, OHT 1대, AMR 2대의 시간 기반 실행 모사 |

## API 서버 실행

저장소 루트에서 실행합니다.

```bash
cd app/backend
uv run fastapi dev
```

기본 포트는 `8000`이고, 개발 DB는 저장소 루트의 `tmp/fabflow/dev.sqlite3`입니다. ROS 2 장치와 Isaac Sim까지 시작하는 절차는 [관제 실행 안내](../../docs/architecture/fabflow-control.md)를 참고하세요. [Swagger API 문서](http://127.0.0.1:8000/docs)
