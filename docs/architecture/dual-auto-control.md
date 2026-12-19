# Dual 환경과 자동 공급·회수 관제

## 적용 구성

- 환경: `isaacpjt/fab_scene/fab_practice_sector_dual.usd`
- 로봇: `isaacpjt/amr_arm/robot.usda`
- 지도: `isaacpjt/fab_scene/maps/fabmover_map_dual.yaml`
- 관제 목표: `isaacpjt/fab_scene/maps/fabmover_map_dual_goals.yaml`
- 기본 구동: 최신 메카넘 런타임과 기존 작업·주행 허가

통합 런처의 공정 연동 모드(`--fab-tool-ports`)는 기본적으로 `scene.composition=environment_robot`을 구성한다. 새 실행 레이어에 환경을 불러온 뒤 `/World/FABMOVER_01`에 로봇의 `/FABMOVER`를 참조한다. 초기 배치는 기존 wrapper와 같은 `[0,0,0.003]`, yaw=π/2이며, 시험 프로필의 `initial_pose`가 있으면 기존 방식으로 적용한다. 환경·로봇 원본 USD는 저장하거나 수정하지 않는다. 환경에 같은 로봇 prim이 있으면 중복 생성을 거부한다.

나중에 로봇이 포함된 장면을 제공하면 `--scene`으로 wrapper 모드를 사용할 수 있다. `--environment`와 `--scene`은 함께 지정하지 않는다. 별도 환경 지정이 없다면 dual 환경을 사용한다.

## 자동 판단과 실제 명령

`FAB_FLEET=1 FAB_MAP_PROFILE=dual FAB_AUTO_DISPATCH=1`에서 자동 판단을 활성화한다.

1. 장비가 실제 배출 이벤트로 `awaiting_pickup`이 되고 완료 스토커의 호환 칸이 비어 있으면 완료품 회수를 우선 배정한다.
2. 남은 가용 AMR에는 미완 스토커의 확정 재고를 빈 장비 투입 포트로 공급한다.
3. AMR과 Pod에는 한 작업만 배정하며 출발·도착 설비 예약과 도킹 점유를 확인한다.
4. 적재·하역 결과가 요청한 물리 칸과 일치할 때만 다음 단계와 재고를 확정한다.
5. 완료 스토커로 하역된 Pod는 다시 미완품 공급 대상으로 사용하지 않는다.

명령의 기본 경로는 `/fabflow/amr_1/run_job`(`DeviceJob`), `/fabflow/amr_1/load`(`LoadPods`), `/fabflow/amr_1/unload`(`UnloadPods`)다. 각 경로 아래 `/_fab_job/goal`과 `/_fab_job/cancel` 서비스로 요청하고, `/_fab_job/status` 토픽에서 진행률을 받는다. 종료 결과는 `/_fab_job/result` 서비스에서 다시 조회할 수 있으며, 목표 수락 응답의 확인 키로 검증한다. 관제 ID `amr_1`과 주행 namespace `robot_id`(기본 `amr_01`)는 역할이 다르며 프로필로 연결한다. 현재 통합 런처는 AMR 한 대의 연결을 검증한다. 환경의 dual 명칭이 로봇 두 대를 자동 생성한다는 뜻은 아니다.

`DeviceJob` 성공은 실측 도킹과 작업 허가 확인을 뜻한다. 팔 수납 응답은 현재 작업 ID와 대조하며, 메카넘 작업 사이클 종료 뒤에만 `travel_posture=true`를 반환한다. 다음 이동도 기존 `WAIT_TRAVEL_PERMIT`에서 최신 허가를 기다린다. 최종 cmd_vel 발행자와 /clock 발행자는 기존 실행 경로를 유지한다.

## 메카넘 프레임 연결

- `prepare_frame`: ROS/HTTP 응답·큐 처리와 현재 적재물 지지 읽기. 이 단계에서는 공정의 USD 변경을 하지 않는다.
- `step_frame`: 기존 작업 허가와 `execute_arm_step` 안에서 팔·그리퍼 작업을 수행한다.
- `post_physics`: 기존 차체 고정 복원과 랙·손목 Pod 동기화 후 공정·스토커 장면 변경을 적용한다. 이후 센서·TF·렌더를 갱신한다.
- 장면에 배출하거나 재고를 추가·제거한 결과는 다음 물리 프레임에서 확인한 뒤 관제에 보고한다.
- 통신은 별도 HTTP 스레드에서 수행하며 USD 변경은 시뮬레이션 스레드에서만 수행한다.

`payload_supported`는 통합 팔 실행기가 해당 주행 namespace로 발행한다. 손목에 붙은 Pod가 없고, 운반 중인 Pod의 실제 자세가 기록된 랙 상대 자세와 5mm·0.02rad 이내인지 읽는다. 빈 랙은 손에 든 Pod가 없으면 지지 상태로 본다. 이는 시뮬레이션의 랙 부착·자세 확인이며 물리 하중 센서나 실물 지지 검증을 대신하지 않는다. 같은 토픽의 기존 발행자가 있으면 중복 소유를 거부한다.

장비 공정은 기존 모사 모듈의 5초 처리다. 단순한 시간 경과로 관제가 회수를 시작하지 않으며, 같은 Pod가 실제 배출 포트에 놓인 다음 프레임 확인과 `ejected` 이벤트가 필요하다. 공정 중에는 Pod를 숨기고 충돌을 끄며 배출 시 복원한다. 시각 초기화나 관제 지도 프로필 불일치는 장면 변경을 중단한다.

## 필요한 입력

실제 팔 포트·도킹 좌표는 일반 설비 목표 좌표에서 추정하지 않는다. 다음 팀 입력이 필요하다.

| 환경변수 | 입력 |
|---|---|
| `FAB_STATIONS` | 관제와 런처가 공유하는 `map_profile=dual` 정차표. `facilities`별 `prim`, `stops`, `station_id`, `arm_station`, `approach`, `dock`, `dock_direction`, `picks` 포함 |
| `FAB_FLEET_TRIAL` | Nav2 시험 프로필. `stations`, 각 작업점의 명시적 `work_references`, `agreed_travel_posture`, backend 설정 포함 |
| `FAB_ARM_STATIONS` | `{팔정차명: {pkl: 절대경로, templates: {랙명: 절대경로}}}` JSON |
| `FAB_TOOL_PORTS` | `map_profile=dual`, `tools`별 관제 포트→`station`·`arm_port` JSON |

`backend.station_bindings`는 관제가 보내는 정차 키를 같은 `station_id`로 연결해야 한다. `required_destinations`에 사용할 목적지를 포함하고 `empty_robot_trial=false`, `action_name=/fabflow/amr_1/run_job`으로 지정한다. 팔 계획의 실제 포트, 관제 정차표, 주행 도킹·접근 좌표, 공정 포트 바인딩이 일치하는지 준비 단계에서 검사한다. 팔 계획 pickle은 팀의 신뢰할 수 있는 로컬 파일만 사용한다.

기존 `mirror_west`는 명시적 호환 프로필로 유지한다. dual은 별도 `fleet:dual` DB 모드를 사용하므로 다른 지도에서 저장한 재고·예약을 자동 인계하지 않는다. 기존 지도 데이터베이스를 새 지도에 그대로 사용하지 않는다.

저장소의 `dual_tool3_s1_one_foup.json`은 참고 시험 프로필이며, 작업 기준·주행 자세 출처 일부가 `temporary`다. 전체 미완/완료 스토커 운전에 필요한 확정 정차표를 대신하지 않는다. 입력이 누락되거나 서로 다르면 실제 프로세스를 시작하지 않는다.

## 실행

저장소 루트에서 네 입력 파일의 실제 절대 경로를 위 환경변수에 설정한다. 관제 PC와 Isaac 노트북은 내용이 같은 `FAB_STATIONS`를 사용한다. 같은 LAN에서는 관제 PC의 유선 IP를 `FAB_API_HOST`로 지정하고, 노트북의 Isaac과 브리지 두 프로세스에 동일한 `FAB_URL=http://<관제PC_IP>:8000`을 전달한다. 기본 실행은 앱 인증값을 요구하지 않는다.

관제 PC에서는 dual 전용 DB와 유선 IP를 지정하고 시작한다.

```bash
FAB_DB="$PWD/fab-dual-test.sqlite3" ros2 launch launch/fab.launch.py role:=api given_inputs:=true domain:=151 api_host:=192.168.1.20
```

Isaac 노트북에서 ROS 인터페이스를 빌드한 뒤 브리지를 실행한다. 위 IP는 관제 PC의 실제 유선 IP로 바꾼다.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --base-paths src --packages-select fab_interfaces --symlink-install
export ROS_DOMAIN_ID=151 FAB_URL=http://192.168.1.20:8000
FAB_FLEET=1 FAB_BRIDGE_AMRS=amr_1 bash run/bridge.sh
```

터미널 3: 자식 프로세스 없이 입력 조합을 먼저 확인한다.

```bash
ros2 launch launch/fab.launch.py role:=isaac given_inputs:=true full_site:=false domain:=151 low_resource:=false with_bridges:=false gui:=true \
    prepare_only:=true output:=/tmp/fab-dual-auto-prepare
```

`integration_readiness.json`의 환경·로봇·지도·정차표 경로와 작업 기준을 확인한다. 출력 폴더는 새 경로여야 한다.

실제 Isaac 설치(`FAB_ISAAC_SIM`), 비전 Python(`--vision-python` 또는 `FAB_VISION_PYTHON`), 빌드한 ROS 인터페이스(`FAB_IFACE`), 모델·팔 계획을 준비한 뒤 실행한다.

```bash
ros2 launch launch/fab.launch.py role:=isaac given_inputs:=true full_site:=false domain:=151 low_resource:=false with_bridges:=false gui:=true \
    url:=http://192.168.1.20:8000 output:=/tmp/fab-dual-auto-run1
```

`fab_interfaces`는 `ament_python` 패키지로 빌드한다. 이전 CMake 빌드가 설치된 노트북에서는 [새 overlay 빌드 방법](../../src/fab_interfaces/README.md)에 따라 `FAB_IFACE`를 지정하고, Isaac 통합 실행기와 브리지 모두 수정된 코드를 사용한다. 기존 실행 스크립트는 이 overlay 설정을 그대로 읽는다.

기본 ROS 도메인은 `ROS_DOMAIN_ID` 또는 151이다. API 브리지와 같은 도메인으로 맞춘다. 시뮬레이션의 stock runtime이 연결된 뒤 UI에서 미완 스토커에 Pod 추가를 요청한다. 장면 적용 확인이 끝나면 자동 공급이 시작된다. 실패·불확실한 상태에서는 새 요청을 반복하기 전에 장면과 작업 기록을 대조한다.

## 검증 범위

자동 공급→공정 인수→완료 배출→완료 스토커 회수, 중복·지연 재고 확인, 장면 조합, 지도·포트 불일치 차단, 물리 프레임 간 배출 확인, 메카넘 작업 가드와 팔 수납 완료 조건을 소프트웨어 테스트로 검사한다. 이 환경에서는 Isaac Sim과 pxr SDK가 기본 설치 경로에 없어 실제 USD 합성·주행·파지·하역 성공을 실행 검증하지 않았다.


## PR #41 리뷰 후 인증·장면 복구 계약

기존 수동 실행의 지도 기본값은 `legacy`다. 관제 API 입구(`src/fab_run/cli.py api`, 예전 `run/auto_api.sh`)만 dual과 자동 배차를 명시한다. 잘못된 자동 배차/지도 조합은 DB에 모드를 쓰기 전에 거부한다.

기본 실행은 같은 LAN에서 앱 인증 없이 접근한다. 관제 PC를 공유 네트워크에 열면 해당 주소에 접근 가능한 클라이언트가 명령을 제출할 수 있다. 인증이 필요한 구성은 기존 `FAB_OPERATOR_PASSWORD`, `FAB_BRIDGE_TOKENS`, `FAB_SCENE_TOKEN`을 함께 설정한다. 이 구성에서 운영자는 Basic 인증을 사용하고, 장면 보고는 `FAB_SCENE_TOKEN` Bearer 인증을 사용한다. Isaac이 장면 토큰을 전송하는 주소는 HTTPS 또는 루프백 HTTP여야 하며 HTTP 리다이렉트는 따르지 않는다.

모든 장면 보고는 `scene_id`를 포함한다. 재고 보고의 scene_id와 장비 보고의 scene_id도 일치해야 한다. API는 최초 장면 소유권과 그 장면에 전달한 편집·공정 ID를 DB에 보관한다. API 재시작 또는 보고 만료만으로 다른 장면에 작업을 자동 인계하지 않는다. 폴링이 승인된 뒤에만 편집 가능 슬롯과 장비 준비 상태를 갱신한다. 응답을 받지 못한 경우에도 동일 장면·동일 편집의 동일 결과만 재확인한다.

Isaac의 장면 변경 임대는 2초다. 요청 제출 시각 기준으로 계산하므로 늦은 응답이 실행 권한을 연장하지 않는다. 유효한 임대가 없으면 저장해 둔 공정·재고 명령도 장면에 적용하지 않는다. 제어 API의 도킹 작업·팔 작업 허가는 별도로 유지한다.

### 중단된 장면·바뀐 정차표 복구

듀얼 팹은 같은 DB·정차표·AMR 구성으로 다시 시작할 수 있다. 라인을 보류하고 이전 Isaac과
브리지를 종료한 뒤, 새 Isaac이 폴링하면 관제 화면에서 재고 및 운반 복구를 승인한다.
새 장면은 스토커와 AMR 랙의 Pod ID 및 점유를 보고한다. 관제는 일치한 운반을 기존 작업 ID로
보존하고, 새 Isaac을 확인한 브리지로 연결한 뒤 운전 재개를 허용한다.
복원 요청과 결과는 DB에 남으며, 재전송은 같은 결과를 확인한다.
새 장면의 연결 제안은 승인 전까지 관제의 운전 상태를 바꾸지 않는다.
복구한 운반의 AMR은 새 장면에서 다시 도킹하므로 이전 도킹 점유를 해제한다.

재고 변경, 공정 또는 운반의 결과가 불확실해 실제 장면을 수동으로 대조해야 할 때는 아래 절차를 사용한다.

1. 라인을 보류하고 이전 Isaac 프로세스를 종료한다. 최소 3초 후 이전 장면 임대가 끝났는지 확인한다.
2. AMR 진행 작업이 있으면 현장과 작업 기록을 먼저 대조·정리한다. 진행 중인 AMR 작업이 있으면 장면 인계를 거부한다.
3. 새 장면에서 실제 Pod와 DB 재고를 대조한다. 대기 중 편집마다 실제 적용 여부를 확인한다. `stock_edits.binding_changed`로 정차표 변경에 막힌 편집을 볼 수 있다.
4. 진행 중 공정은 해당 Pod를 실제 완료 배출 포트에 확보한 뒤에만 수동 복구한다. 이미 완료된 공정이면 같은 출력 위치를 확인한다. 단순 재연결로 완료를 가정하지 않는다.
5. 운영자 인증의 `POST /api/control/fleet/scene-reconciliation`에 아래 JSON을 보낸다. 모든 대기 편집과 진행 공정을 빠짐없이 명시해야 한다. 실제 출력이 준비되지 않았으면 요청하지 말고 라인 보류를 유지한다.

```json
{
  "previous_scene_id": "이전 장면 ID 또는 최초 복구 시 null",
  "scene_id": "새 장면의 32자리 hex ID",
  "previous_scene_stopped": true,
  "inventory": {"현재Pod": {"facility": "현재설비", "port": "현재포트"}},
  "edits": {"대기편집ID": {"ok": false, "reason": "실제 장면에서 미적용 확인"}},
  "tools": {"공정설비": {"cycle_id": "현재공정ID", "pod": "확인한Pod", "port": "실제배출포트"}}
}
```

위 JSON은 형식 설명이며 그대로 실행하는 값이 아니다. inventory는 현재 DB 확정 재고 전체를 넣어 동시 변경을 검출한다. 대기 편집이 없으면 edits는 빈 객체다. 진행 공정이 없으면 tools는 빈 객체다. 복구는 DB에 감사 기록을 남기고 라인 보류를 유지한다. 새 장면이 동일한 포트 바인딩으로 정상 폴링한 뒤에만 연결 상태를 회복한다. 이전 장면의 ID로 온 결과는 거부한다.

이미 수락한 공정 인수·배출 이벤트는 활성 공정이 픽업 후 정리돼도 정확히 같은 ID·Pod·포트의 재전송을 확인한다. 다른 내용의 재전송은 거부한다. 회수 원본 장비의 실시간 연결이 만료되면 자동 회수하지 않는다.
