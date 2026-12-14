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

기본 주소는 [http://127.0.0.1:8000](http://127.0.0.1:8000/)입니다. 기본 모사 운전에서도 스토커 8곳과 공정 장비 5곳의 목록, AMR 선택 영역을 표시합니다. 모사 재고는 기존 s3·tool1에서 확인할 수 있습니다. 물리 칸 등록과 직접 배차를 사용하려면 API를 `FAB_FLEET=1`로 실행하고 AMR 목록, 전용 DB, 운영자 암호와 브리지 토큰을 설정하세요. [다중 AMR 실행 설정](../../docs/architecture/fleet-control.md)
