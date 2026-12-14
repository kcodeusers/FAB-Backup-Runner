# 전 설비·다중 AMR 관제

API와 브리지에 `FAB_FLEET=1`을 지정한다. API의 `FAB_AMRS`에는 전체 목록을, 각 브리지의 `FAB_BRIDGE_AMRS`에는 AMR 하나만 지정한다. API에는 전용 DB 경로인 `FAB_DB`도 지정한다. 기존 시연은 환경 변수를 생략해 시작한다.

관제 화면에서 실물 Pod ID와 현재 설비·칸을 등록하고, AMR·Pod·도착 장비 포트·랙 칸을 선택해 운반을 지시한다. 팀 정차표는 `app/backend/app/services/station_table.json`에 있다. 스토커 8곳과 장비 5곳의 정차점 36곳을 포함한다. 장비에서 회수할 수도 있지만, 팀 팔 서버가 먼저 발견한 점유 포트를 집는 동작 때문에 같은 장비에 Pod가 두 개 등록돼 있으면 해당 장비에서의 회수 배차를 보류한다. 이 흐름에서 도착지는 공정 장비이며 스토커로 반납하는 작업은 별도 흐름이다.

한 AMR과 한 Pod에는 작업을 하나만 배정한다. 출발지와 도착지 설비를 예약하여 다른 AMR이 같은 설비에 동시에 들어가지 않게 한다. 서로 겹치지 않는 설비는 AMR별 독립 작업을 허용한다. 통로 교행·충돌 방지는 주행 계층이 책임진다. 실제 운전 전 각 AMR의 Nav2·팔 Action 서버, 정차 바인딩, 팔 자세 확인과 출발 허가를 확인해야 한다.

## 통신 변경

- 추가: 브라우저에서 관제로 `POST /api/control/fleet/pods`로 실제 Pod 위치를 등록하고 `POST /api/control/fleet/trips`로 운반을 지시한다.
- 확장: 관제 스냅샷에 설비 카탈로그, Pod 칸 위치, AMR별 준비·작업 상태를 제공한다. 브리지 폴링은 자신이 담당하는 AMR 한 대의 보고만 보낸다.
- 유지: ROS 2 Action 타입은 `DeviceJob`, `LoadPods`, `UnloadPods`를 그대로 쓴다. AMR마다 `/fabflow/amr_N/run_job`, `/fabflow/amr_N/load`, `/fabflow/amr_N/unload`로 구분한다.
- 삭제: 기존 API와 ROS 통신 삭제 없음.

## AMR 추가와 브리지 일대일 구성

API의 `FAB_AMRS`는 관제에 등록한 전체 장치 목록이다. 브리지 프로세스는 `FAB_BRIDGE_AMRS`로 지정한 AMR 한 대만 담당한다. 다중 AMR 모드의 API는 한 브리지 요청에 2대 이상 포함되면 거부한다.

| 프로세스 | 설정 예시 |
|---|---|
| 관제 API | `FAB_FLEET=1 FAB_AMRS=amr_1,amr_2,amr_3,amr_4,amr_5,amr_6,amr_7,amr_8 FAB_DB=/path/to/fleet.sqlite3` |
| AMR 1 브리지 | `FAB_FLEET=1 FAB_BRIDGE_AMRS=amr_1 FAB_PUBLISH_STATE=1` |
| AMR 2~8 브리지 | 각 프로세스에 `FAB_FLEET=1 FAB_BRIDGE_AMRS=amr_N FAB_PUBLISH_STATE=0` |

각 브리지의 ROS 노드 이름은 `/fabflow/http_bridge_amr_N`이다. 여러 브리지 중 한 곳만 `/fabflow/state`를 발행한다. API의 장치 목록을 바꿀 때는 API를 재시작한다.

`task-exchange`의 `bridge_id`는 브리지 프로세스마다 발급된다. 관제는 AMR마다 별도로 최근 보고 시각을 관리하며, 3초 이상 갱신되지 않은 AMR만 오프라인으로 표시한다. 대기 중인 AMR은 기존 브리지의 보고가 만료되면 새 브리지 프로세스에서 연결할 수 있다. 진행 중인 작업에는 원래 브리지 ID를 저장하고, 재시작된 브리지의 보고로 기존 작업을 재개하지 않는다. 이 경우 현장의 AMR과 Action 상태를 확인하고 작업 예약을 별도로 정리해야 한다.
