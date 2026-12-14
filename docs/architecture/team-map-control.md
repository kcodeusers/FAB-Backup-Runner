# 팀 Nav2 지도 기반 관제 연동

## 지도

저장소에 있는 지도 PGM 세 사본의 내용은 동일하다. 팀이 별도 지도로 팔 통합 시험을 했다면 그때 사용한 Nav2 YAML과 YAML의 `image`가 가리키는 PGM이 모두 필요하다. 관제의 설비 배치 PNG는 표시용이다.

- 일반 Nav2 실행에 `map:=/절대경로/map.yaml`을 지정한다.
- 도킹 시험 실행기에는 `--map-yaml /절대경로/map.yaml`을 지정한다. YAML을 시험 폴더에 구성하되 원본 PGM을 직접 참조한다.
- 주행 설정의 `stations`에 같은 `map` 프레임의 접근·도킹 좌표를 등록한다. `backend.station_bindings`에서 관제가 보내는 정차 키가 실제 프로필의 `station_id`를 가리키도록 등록한다. 좌표와 팔 작업 범위가 확인되기 전에는 기존 미확정 바인딩과 외부 팔 출발 차단을 유지한다.
- 시험 전에 팀 장면에서 Pod 실물 칸, 정차 방향, 포트와 랙 칸을 대조한다.

## 관제 모드

API와 브리지에 동일한 `FAB_TEAM_ROUTE` 환경 변수로 검증된 JSON 파일을 지정한다. 기존 연습 팹의 단일 `s3 → tool1` 경로와 Pod 한 개만 지원한다. JSON은 다음 키를 가진다.

| 키 | 값 |
|---|---|
| `pod` | 실제 스토커 칸과 대응을 확인한 관제 Pod ID |
| `pickup_stop`, `delivery_stop` | 이동 Action에 전달하는 검증된 정차 키 |
| `pickup_arm_station`, `delivery_arm_station` | 팔 실행기가 사용하는 정차명 |
| `pickup_slot`, `rack_slot`, `delivery_port` | 스토커 물리 칸, AMR 랙 칸, 장비의 실제 하역 포트 |

설정값을 최초 배정 시 작업 기록에 저장한다. 진행 중 설정이 달라지면 기존 예약을 유지하고 명령을 보류한다. 팀 모드에서는 UI의 시험 재고 편집이 물리 재고를 변경하지 못하도록 거부한다. 환경 변수를 지정하지 않은 경우 기존 모사 운전이 적용된다.

## 통신 변경

| 변경 | 방식 | 이유 |
|---|---|---|
| 유지 | `POST /api/device-bridge/task-exchange`, `DeviceJob` 이동 Action, `LoadPods` 적재 Action | 기존 HTTP 폴링과 ROS 제어 경로를 재사용 |
| 확장 | 기존 HTTP 응답의 선택 필드 `load_goal`, `unload_goal` | 주행용 정차 키와 팔 정차명·물리 칸을 구분 |
| 추가 | ROS 2 `fab_interfaces/action/UnloadPods`와 `/fabflow/amr_1/unload`의 관제 클라이언트 | 장비 도킹 뒤 하역을 요청하고 실제 포트·랙 칸과 주행 자세 복귀 결과를 수신 |
| 추가 | 기존 HTTP 보고의 `unload_ready`, `unload_result` | 하역 서버가 준비된 경우에만 팀 작업을 배정하고 하역을 확인한 뒤 재고를 갱신 |
| 삭제 | 없음 | |

실제 팔 서버가 `UnloadPods`를 제공해야 한다. 이 체크아웃에는 팔 실행 서버가 없어 새 Action 계약과 관제 클라이언트까지만 적용되어 있다. 기존 팔 명령 토픽으로 우회 전송하지 않는다. 또한 현재 Nav2 연습 실행기는 외부 팔의 출발 허가 계약이 확정될 때까지 도킹 위치의 출발을 차단한다. 실제 운반을 실행하려면 팀 지도와 정차 프로필, 적재 후 자세 복귀와 출발 허가, 하역 서버를 함께 검증해야 한다.
