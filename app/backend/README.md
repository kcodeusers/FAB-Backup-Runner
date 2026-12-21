# app/backend — 통합 관제 서버

담당은 이승재입니다.

FastAPI가 공정별 Pod 재고, 장비 상태, 운반 배정과 도착 예약을 관리합니다. 일반 반송은 OHT가 담당하고, 다음 공정의 투입 재고가 OHT 도착 전에 소진될 것으로 예상되면 가용 AMR이 스토커 또는 직전 공정의 완료 Pod 임시 보관 구역에서 보충합니다.

| 파일·폴더 | 역할 |
|---|---|
| `app/main.py`, `app/routers/` | FastAPI 실행, 대시보드 제공, 관제·재고·장치 API |
| `app/services/dispatch.py` | 가공·운반 배정, 선제 보충 판단, 중복 배정과 중복 도착 예약 방지 |
| `app/database/` | MongoDB와 SQLite의 재고·작업·공정·복구 상태 저장 |
| `bridge.py` | 0.5초마다 FastAPI와 작업·상태를 교환하고 ROS 2 Action 전달 |
| `mock_devices.py` | 공정 장비 3대, OHT 1대, AMR 2대의 시간 기반 실행 모사 |

## API 서버 실행

저장소 루트에서 실행합니다.

```bash
cd app/backend
uv run fastapi dev
```

기본 주소는 [http://127.0.0.1:8000](http://127.0.0.1:8000/)입니다. 기본 모사 운전에서도 스토커 8곳과 공정 장비 5곳의 목록, AMR 선택 영역을 표시합니다. 모사 재고는 기존 s3·tool1에서 확인할 수 있습니다. 물리 칸 등록과 직접 배차를 사용하려면 API를 `FAB_FLEET=1`로 실행하고 AMR 목록, 전용 DB, 운영자 암호와 브리지 토큰을 설정하세요. [다중 AMR 실행 설정](../../docs/architecture/fleet-control.md)

## UI에서 MongoDB 연결

관제 런처 화면에서 **시작**을 누르면 런처가 FastAPI를 실행하고,
FastAPI가 관제 PC의 `app/backend/.env`에서 MongoDB 설정을 읽습니다.

```dotenv
MONGODB_URI=mongodb://127.0.0.1:27017/?replicaSet=rs0
MONGODB_DB=fabflow_fleet_dual
```

`FAB_MONGO_URI`와 `FAB_MONGO_DB` 이름도 사용할 수 있으며 실행 환경에 있는 값이 파일보다 우선합니다.
DB 이름을 생략하면 URI에 지정된 DB 이름을 쓰고, URI에도 없으면 다중 AMR dual 모드에서
`fabflow_fleet_dual`을 사용합니다. URI가 설정되지 않은 시작은 SQLite를 사용합니다.
연결이 완료되면 관제 실행 로그에 `관제 저장소: MongoDB`가 표시됩니다.
MongoDB 시작이 실패하면 화면에 시작 실패가 표시되고 SQLite로 전환하지 않습니다.

MongoDB는 트랜잭션을 지원하는 replica set이 필요합니다. 동일한 MongoDB DB에는
한 관제 프로세스만 연결해 운전합니다. MongoDB 연결의 응답 시간은 실제 AMR 브리지와 함께 검증합니다.
관제 런처 화면에서 **시작**을 누르면 런처가 `FAB_MONGO_FRESH=1`을 넘기고, FastAPI가 DB 잠금을 잡은 뒤
그 DB의 컬렉션을 모두 지워 SQLite처럼 빈 상태로 시작합니다. 이전 운전의 재고와 작업을 이어 쓰려면
런처를 `FAB_MONGO_FRESH=0`으로 켭니다. 이때는 Isaac 장면이 바뀌면 재고 복원 확인을 거칩니다.
런처 없이 `uv run fastapi dev`로 직접 켜면 지우지 않고 기존 재고와 작업을 다시 읽습니다.

원격 MongoDB(Atlas 등)의 왕복 지연을 줄이려고 관제 프로세스가 컬렉션별 읽기 결과를 기억하고,
쓰기나 트랜잭션 취소 때 해당 컬렉션의 기억을 버립니다. 끄려면 `FAB_MONGO_READ_CACHE=0`.
기존 SQLite 파일의 데이터를 이어 쓰려면 별도 이관이 필요합니다.
