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
| AMR 1 브리지 | `FAB_FLEET=1 FAB_BRIDGE_AMRS=amr_1 sFAB_PUBLISH_STATE=1` |
| AMR 2~8 브리지 | 각 프로세스에 `FAB_FLEET=1 FAB_BRIDGE_AMRS=amr_N FAB_PUBLISH_STATE=0` |

각 브리지의 ROS 노드 이름은 `/fabflow/http_bridge_amr_N`이다. 여러 브리지 중 한 곳만 `/fabflow/state`를 발행한다. API의 장치 목록을 바꿀 때는 API를 재시작한다.

`task-exchange`의 `bridge_id`는 브리지 프로세스마다 발급된다. 관제는 AMR마다 별도로 최근 보고 시각을 관리하며, 3초 이상 갱신되지 않은 AMR만 오프라인으로 표시한다. 대기 중인 AMR은 기존 브리지의 보고가 만료되면 새 브리지 프로세스에서 연결할 수 있다. 진행 중인 작업에는 원래 브리지 ID를 저장하고, 재시작된 브리지의 보고로 기존 작업을 재개하지 않는다. 지원 범위와 미확정 예약 상태는 아래 재시작 절차를 참고한다.

## 운영자와 브리지 인증

실물 운전 API는 `FAB_OPERATOR_PASSWORD`와 `FAB_BRIDGE_TOKENS`를 읽는다. 운영자 이름은 `operator`이며 브라우저 첫 접속 시 암호를 입력한다. `FAB_BRIDGE_TOKENS`는 AMR ID별 토큰이 담긴 JSON 객체다. 각 브리지는 담당 AMR에 해당하는 값만 `FAB_BRIDGE_TOKEN`으로 받는다. 암호와 토큰은 모두 16자 이상의 서로 다른 ASCII 값으로 설정한다. 브리지의 프로세스 ID는 작업 인계를 막는 데 사용하고, 보고 권한은 AMR별 토큰으로 확인한다. 다른 PC에서 접속할 때는 TLS가 적용된 주소로 연결한다.

모사·다중 AMR·단일 팀 경로에 서로 다른 로컬 `FAB_DB`를 사용한다. API는 같은 DB의 두 번째 프로세스를 거부한다. 실물 모드에서 운반 기록이 이미 있는 미분류 DB는 자동으로 가져오지 않는다. 이전 코드로 돌아갈 때는 실물 DB를 닫고 별도로 보관한 뒤, 이전 코드에는 전용 모사 DB를 지정한다. 기존 지도·배정 기록을 초기화해 이 제약을 우회하면 안 된다.

## 하역 완료와 도킹 점유

하역 완료로 Pod 재고는 확정되지만, AMR의 도착 설비 점유는 DB에 남는다. 같은 AMR이 후속 작업에서 다른 정차점에 도착했다는 이동 Action 결과를 받은 뒤에만 기존 설비 점유를 해제한다. 다음 작업의 출발과 도착 설비도 예약되므로, 이동 취소·연결 끊김·중복 결과만으로 기존 설비가 풀리지 않는다. 다른 포트가 비어 있어도 Pod가 등록된 장비에는 운반을 지시할 수 없다.

## 운반 중 브리지가 재시작된 경우

현재 관제에는 결과가 미확정인 실물 운반을 인계하거나 예약을 해제하는 지원 절차가 없다. 작업의 Action 종료 여부, AMR 정차 위치, Pod의 실제 위치를 확인하는 동안 기존 AMR·Pod·설비는 예약 상태로 남고 새 운반을 받을 수 없다. 브리지와 API를 다시 시작해도 예약이 유지된다. 실물 결과를 확정하기 전에는 DB에서 작업이나 예약을 직접 지우지 않는다.
