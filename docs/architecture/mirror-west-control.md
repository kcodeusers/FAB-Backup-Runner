> 2026-12-15: 현재 통합 대상은 dual 환경+robot.usda 별도 참조입니다. 실행과 검증 기준은 [dual 자동 관제 안내](dual-auto-control.md)를 따릅니다. 아래 내용은 mirror_west 호환 모드의 설명입니다.

# 미러 실습맵 관제

프로필을 생략한 기존 수동 실행은 `legacy`다. 이 문서의 관제 API 호환 모드는 `FAB_MAP_PROFILE=mirror_west`를 명시한다. 자동 실행 스크립트는 `dual`을 명시한다. 설비 목록과 이동 목표는 `app/navigation/maps/fabmover_map_mirror_west_goals.yaml`에서 읽는다. 미완 스토커 s1~s8, 장비 tool1~tool8, 완료 스토커 d1~d5, 충전 위치 c1~c4를 표시한다.

## 지도와 이동 목표

저장소 루트에서 새 Isaac 장면과 같은 ROS 환경을 사용한다. 기존 `run_sim.sh`는 기존 장면을 열므로 아래의 미러 지도와 임의로 섞지 않는다.

```bash
ros2 launch app/navigation/fabmover_nav2.launch.py map:="$PWD/app/navigation/maps/fabmover_map_mirror_west.yaml"
python3 app/navigation/scripts/go_to.py --goals app/navigation/maps/fabmover_map_mirror_west_goals.yaml --list
```

YAML의 목표는 장비 앞에서 로봇 측면을 정렬하는 이동 목표다. 팔 파지 작업에 사용하는 후진 도킹 자세는 팀이 미러 장면에서 확인한 정차표에서 공급한다. 통합 시험 실행기에는 같은 지도를 `--map-yaml`로 지정하고, 확인된 정차점과 관제 키를 기존 시험 프로필에 등록한다.

## 실제 운반 설정

기존 `FAB_FLEET=1`의 운영자·AMR 토큰과 전용 `FAB_DB` 설정을 적용한다. 이전 Fleet DB에는 같은 ID로 기록된 다른 위치와 예약이 있으므로 미러 모드는 별도 DB를 사용한다. 기존 지도 측정과 시연은 `FAB_MAP_PROFILE=legacy`로 실행한다.

`FAB_MIRROR_STATIONS`는 팀이 미러 장면에서 확인한 JSON 정차표다. 최상위 `map_profile`은 `mirror_west`이며 `facilities`는 설비 ID로 색인한다.

| 항목 | 필요한 값 |
|---|---|
| 설비 | 팀 목표 YAML과 일치하는 `prim`, 검증한 정차점 배열 `stops` |
| 정차점 | `station_id`, `arm_station`, `frame_id: "map"`, `dock_direction: -1`, 접근·도킹 좌표 `approach`와 `dock` 각각 `[x, y, yaw]`, 물리 칸 배열 `picks` |
| 물리 칸 | 화면용 `team_port`, 팔 서버용 `pick`, `can_pick`·`can_drop`, 집을 때 허용되는 `rack_slots`, 내려놓을 때 허용되는 `drop_rack_slots` |

정차 키는 기존 `DeviceJob` 서버의 바인딩과 같아야 한다. 브리지와 ROS 2 Action 타입은 그대로 쓴다. 사용 가능한 출발·도착 칸의 랙 호환 조건을 모두 만족해야 배정된다. 완료 스토커에는 내려놓기가 가능한 빈 칸을 지정할 수 있다. 충전 위치는 지도에 표시되며 자동 충전 명령은 연결되어 있지 않다.

정차표가 없는 설비에는 관제 카드와 이동 목표만 표시된다. 기존 지도의 정차 키·팔 포트를 추정해 보내지 않는다. 실제 다중 AMR 운반에는 새 Isaac 장면, 정차 프로필과 팔 실행 계획, 기존 출발 인터록 검증이 필요하다.

## 장비 포트와 공정 상태

`dual_names_20261214.png`의 주황색 놓기 표시와 초록색 집기 표시를 관제 지도와 운반에 적용한다.

| 장비 | 미완 Pod 투입 | 완료 Pod 배출·회수 |
| --- | --- | --- |
| tool1~tool4, tool6~tool8 | LP1 | LP0 |
| tool5 | IO1 | IO0 |

좌우 배치를 기준으로 포트를 추정하지 않는다. 각 장비의 팔 정차표에서 투입 포트의 `can_drop`과 배출 포트의 `can_pick`을 열고, 포트별로 확인된 `pick`(팔 포트 키)과 랙 칸을 등록한다.

미러 지도 Fleet에서 공정 장비의 투입 포트에 하역이 확인되거나 해당 포트에 미완 Pod를 등록하면 공정 ID가 발급되고 상태는 `인수 대기`가 된다. `GET /api/control/overview`의 `facility_status[tool].process`에서 `cycle_id`, `pod`, `input_port`, `output_port`를 확인할 수 있다. 기존 예약과 도킹 점유는 별도로 표시한다.

장비 연동 프로그램은 별도 `FAB_SCENE_TOKEN` Bearer 인증과 `scene_id`로 `POST /api/control/fleet/tools/{facility}/events`에 아래 필드를 보낸다.

| 필드 | 의미 |
|---|---|
| `cycle_id` | 현재 장비 공정의 ID. 이전 공정의 신호는 거부한다. |
| `pod` | 같은 공정의 관제 Pod ID. |
| `event` | 장비가 실제 인수했으면 `intake`, 포트에 실제 배출했으면 `ejected`. |
| `port` | 인수한 포트 또는 실제 배출한 포트의 관제 키. 예: tool1 인수 `LP1`, 배출 `LP0`. |

인수 확인 뒤에는 상태를 `작업 중`으로 표시하고 Pod를 포트 재고에서 제외한다. 이때 장비와 Pod는 계속 점유 상태다. 배출이 확인되면 같은 Pod를 실제 배출 포트에 기록하고 `회수 대기`로 바꾼다. 팔이 회수할 수 없는 배출 포트, 다른 공정·Pod, 순서가 어긋난 신호는 거부한다. 동일 단계의 중복 신호는 같은 상태를 유지한다. 회수 Action의 적재 결과가 확인되면 공정 기록을 정리한다.

## 자동 공급과 회수

기존 Fleet 환경에서 `FAB_AUTO_DISPATCH=1`을 추가한 뒤 관제 서버를 시작한다. 미러 지도에서만 활성화된다. 관제 화면 상단에서 활성 상태를 확인할 수 있다.

1. 기존 AMR 브리지가 대기 중인 AMR의 상태를 전달한다. 관제는 `회수 대기`인 장비와 빈 완료 스토커 칸을 먼저 연결한다.
2. 남는 AMR에 재고가 있는 미완 스토커와 빈 공정 장비를 배정한다. Isaac이 등록한 투입·배출 포트 쌍과 팔 바인딩이 관제 정차표와 일치할 때 자동 공급 후보가 된다.
3. 장비 투입 포트에 하역이 확인되면 Isaac은 같은 USD Pod를 숨기고 충돌을 끈 뒤 인수 신호를 보낸다. 시뮬레이션 시간 5초가 지난 뒤 빈 배출 포트의 팔 계획 좌표에 같은 Pod를 재배치해 초록 재질을 적용하고 충돌을 복원한다. 배출 포트가 차 있으면 기다린다.
4. 다음 물리 프레임에서도 초록색 Pod가 배출 포트에 놓여 있으면 Isaac이 `ejected`를 보낸다. 관제가 `회수 대기`로 바꾸고, 완료 스토커의 빈 호환 칸과 AMR이 확보될 때 회수를 배차한다.

**현재 통합 런처는 dual 전용이다. 아래 항목은 mirror_west 관제 API의 입력 계약 설명이며, 현재 런처로 mirror_west 실행을 지원한다는 의미가 아니다. 실제 통합 실행은 [dual 안내](dual-auto-control.md)를 따른다.**

공정 연동에 필요한 입력 계약은 `--trial`과 `--output` 외에 `--scene`으로 미러 USD, `--map-yaml`로 미러 Nav2 YAML, `--arm-stations`로 해당 장면의 정차·팔 계획 JSON, `--fab-tool-ports`로 아래 형식의 장비 설정을 전달한다. 로컬 Isaac Sim 경로와 비전 Python은 각각 `FAB_ISAAC_SIM`과 `FAB_VISION_PYTHON`으로 지정한다. Isaac과 브리지에서 사용하는 `FAB_URL`을 같은 관제에 맞추고 Isaac에는 운영자 암호 대신 별도 `FAB_SCENE_TOKEN`을 전달한다. 브리지와 통합 시험의 ROS 도메인도 일치시킨다.

```json
{
  "map_profile": "mirror_west",
  "tools": {
    "tool1": {
      "LP1": {
        "station": "<투입 포트의 검증된 팔 정차 키>",
        "arm_port": "<LP1의 실제 팔 포트 키>"
      },
      "LP0": {
        "station": "<배출 포트의 검증된 팔 정차 키>",
        "arm_port": "<LP0의 실제 팔 포트 키>"
      }
    }
  }
}
```

설정의 장비 ID와 관제 포트 키는 `FAB_MIRROR_STATIONS`와 일치해야 한다. 각 포트의 `station`은 정차표의 `arm_station`과, `arm_port`는 `pick`과 각각 일치해야 한다. 배출 XYZ 및 회전은 `--arm-stations`에 등록된 팔 계획에서 읽으므로 장비 내부 USD 마커 없이 실행한다. 시작할 때 기존 Pod가 올라간 배출 포트는 비워 두고, 미완 Pod 재고는 Isaac 장면의 슬롯과 일치하게 등록한다. 이 통합 시험 실행기는 `amr_1`에 연결한다.

장비 연결에는 Isaac 전용 Bearer 인증을 쓰는 `POST /api/control/fleet/tool-runtime/poll`을 사용한다. 자동 운전 요청에는 포트별 `bindings`가 필요하며, 응답은 인수·배출 역할별 확인된 바인딩을 제공한다. 공정 인수·배출 신호와 운반은 Isaac 전용 인증의 HTTP 이벤트 및 기존 ROS 2 Action을 사용한다. 기존 팔 상태 토픽의 JSON 결과에 `travel_posture`가 추가됐으며 통합 실행기는 현재 도킹 작업의 팔 접힘 성공을 확인한 뒤 출발한다.

## 스토커 Pod 추가와 제거

관제의 **스토커 재고 편집**에서 미완 스토커와 완료 스토커의 칸을 선택한다. 추가할 때는 Pod ID를 입력한다. Isaac은 정차표의 팔 계획 좌표에 Pod를 생성하고, 미완은 주황색, 완료는 초록색으로 표시한다. 제거할 때는 지정 칸의 Pod가 실제로 그 자리에 있는지 확인하고 장면에서 비활성화한다. 이미 장면에 배치해 둔 재고는 **기존 Pod 위치만 등록**을 사용한다.

관제는 편집 요청을 먼저 DB에 저장한다. Isaac이 다음 물리 프레임에서 장면 변경을 확인해 회신하면 확정 재고를 변경하고 자동 배차를 다시 검사한다. 확인 전에는 해당 스토커에 새 운반을 배정하지 않는다. 예약·운반 중인 Pod와 운반 작업이 잡고 있는 스토커는 편집할 수 없다. 같은 확인 응답을 재전송해도 재고는 한 번만 변경된다.

UI는 운영자 인증이 적용되는 `POST /api/control/fleet/stock-edits`로 요청을 보낸다. Isaac은 장비 연결에 쓰던 `POST /api/control/fleet/tool-runtime/poll`에 `stock`으로 편집 가능한 팔 정차 키·칸과 확인 결과를 보내고, 응답에서 대기 중인 명령을 받는다. 기존 AMR 브리지와 ROS 2 Action은 같은 인터페이스를 사용한다.

편집은 실행 중인 Isaac 장면에 적용된다. 관제 DB는 재시작 후에도 확정 재고와 편집 요청을 보관한다. 새 Isaac 장면을 열면 이전 실행의 장면 편집이 원본 USD에 자동 저장되지 않으므로, 자동 배차를 재개하기 전에 새 장면과 DB 재고를 대조한다.
