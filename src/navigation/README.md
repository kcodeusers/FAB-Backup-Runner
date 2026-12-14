# navigation — AMR 작업 경로·도킹·위치 추적

담당: 강승묵. **관제가 배정한 목적지로 AMR을 이동시키고, 접근·도킹·정차와 실제 관측 위치를 보고하는 영역**이다. 팔 제어·그리퍼·FOUP 파지/적재, 배차 정책과 전체 관제 구현은 담당 범위에 포함하지 않는다.

## 현재 v5 로컬 통합 — 작업 사이클·dual-map

최신 main **8a80a1c(PR34)**와 동기화하고 에셋 **19파일**을 기존 주행 수정과 같은 로컬 변경 묶음으로 통합했다. PR34 지도/장면5파일·팔 계획·CV 구현은 보존했다. PR33은 재개하지 않았다.

- 기존 팔 hook의 I/O/heartbeat는 허가 대기 중에도 처리한다. 실제 명령 시작과 모든 팔 단계는 `begin_work_cycle → execute_arm_step → 수납·정지·지지 확인 → complete_work_cycle`로 연결했다.
- 중간 idle·30초 타이머·이른 출발 요청으로 fixture를 해제하지 않는다. 외부 Action 성공만으로 수납/적재 상태를 true로 바꾸던 경계도 수정했다.
- dual scene/map/root/floor를 명시적으로 선택한다. 노란 일반 정지 목표는 팔 도킹 좌표가 아니므로 자동 변환하지 않는다.
- 소프트웨어 **181개 통과**. 실제 dual-map에서 **48틱0명령·정상 종료**만 확인했다. 제공된11단계33대표자세 시험은 에셋 담당자 자료이며 이번 실제 운반 시험이 아니다.
- 확정 root 작업 기준·주행 팔 자세 합의·최신 지지 피드백이 없어 실제 팔 통합 실행은 차단 상태다. 원본/보정 계획의 root Z 후보를 계산·기록했으며 임의로 확정하지 않았다.
- 사용자 사전 검토와 단일 PR 제출 승인을 완료했다. 에셋19파일과 주행·도킹 변경을 PR 하나로 제출하며, 닫힌 PR33은 재개하지 않고 병합은 리뷰어가 진행한다.

[실제 변경 파일·프레임 변환·모든 단계 guard·검사·남은 조건](docs/mecanum_work_cycle_v5_20261214.md)을 먼저 확인한다. 아래 v4/v2와 2륜 기록은 이전 이력이다.

## 이전 v4 로컬 수정 기록


**v4는 주행 중 현가를 열고, 작업 중에는 팀이 지정한 root world 자세를 유지하는 이상적 시뮬레이션 fixture를 사용한다.** 아래 이전 v2 검토·2륜 시험 기록과 구분한다.

- v4 에셋 combined 패치 18파일을 기존 로컬 주행 수정에 통합했다. USD·지도·메시·팔·CV 구현은 보존했다.
- 기존 x/y/yaw 전달·DWB·측면/대각선 제동·도킹을 유지하고 기준 입력→작업 허가→물리 갱신 후 자세 유지→조건부 해제를 연결했다. Jazzy의 y속도 무시 기준도 기존 x축 기준과 맞췄다.
- 작업 기준은 현재 위치에서 캡처하지 않는다. 확정 root/world xyz·wxyz·출처가 없는 작업점은 `WAIT_WORK_REFERENCE`로 차단한다. 현재 팀 station 표와 시험 작업점은 다르며 임의로 통일하지 않았다.
- 소프트웨어 검사 **159개 통과**. 실제 Isaac은 **48틱 0명령 초기화·정상 종료**만 확인했다. 실제 작업 고정/팔·주행·도킹·하중 성능은 미검증이다.
- 작업 fixture의 pose 복원은 물리적 도킹·레벨링·위치 추정 정확도 증거가 아니다. 정렬량과 사용 여부를 기록한다.
- 팔/CV를 초기화하고 차체를 별도 고정하는 옛 통합 hook은 계속 차단한다. 실제 팔 단계·carry_rack 연동은 담당자의 호환 연결이 필요하다.
- 현재 로컬 에셋은 v4 API를 포함하므로 이전 `review_input` 후보 옵션은 사용하지 않는다. PR33은 닫힌 미병합 상태다. commit·push·PR 생성/재개·브랜치 삭제를 하지 않았다.

[변경 파일·기준 좌표 상태·루프 순서·검사·미검증 범위](docs/mecanum_work_pose_v4_20261214.md)를 먼저 읽는다. 로컬 설정 확인:

```bash
python3 -B src/navigation/tests/run_navigation_trial.py \
  --trial-profile src/navigation/tests/config/mecanum_local_ports.json --dry-run
```

## 이전 v2 로컬 검토 기록 (v4 적용 전)


**main의 로봇은 메카넘 4륜으로 바뀌었다. 아래에 보존한 중앙 통로 속도·도킹 성적과 원통 접촉 후보 명령은 이전 2륜 시험 이력이다. 새 메카넘의 주행 성공 결과가 아니다.**

이번 로컬 수정은 누락 설정 접근, `linear.y` 전달, DWB 횡이동, 측면·대각선 제동 검사와 에셋 런타임/작업 허가 연결을 다룬다. 기존 Task→Controller→메인 루프, 외부 Nav2/실행기, Native LiDAR·TF·GT 위치 전달을 유지한다.

- PR #33은 닫힌 미병합 후보다. 에셋 원본은 바꾸지 않았고, `--runtime-candidate`로 후보를 명시한 로컬 실행만 허용한다.
- 후보 상한은 이동 벡터 0.5m/s, 회전 0.35rad/s, 240Hz다. 각 x/y 축 예산은 0.353553m/s이고 기존 작업점 프로필 DWB 속도는 더 낮은 0.2m/s를 유지한다. 옛 1.5m/s·40°/s를 활성화하지 않았다.
- 소프트웨어 검사 132개와 별도 DeviceJob DDS 모의 계약 6항목이 통과했다. 실제 Isaac은 48틱 0명령 초기화와 종료만 확인했다. `WAIT_ARM_SAFE`에서 허가 false였으며 실제 이동·회피·도킹·하중 안정성은 아직 검증 전이다.
- 팔·그리퍼·카메라 구현은 변경하지 않았다. pose를 강제로 고정하는 옛 ArmHook의 메카넘 사용을 차단하고, 작업 허가 입출력을 제공했다. 실제 팔 통합 완료를 뜻하지 않는다.
- commit·push·PR 생성/재개·merge·브랜치 삭제를 하지 않았다.

[변경 파일·영향·입출력·실행 방법·최소 검사·남은 검증](docs/mecanum_local_review_20261214.md)을 먼저 확인한다. 새 프로필은 `tests/config/mecanum_local_ports.json`이다. 옛 `cylinder_mesh_d500` 프로필은 메카넘에서 거부한다.

## 1. 지금 가능한 동작과 검증 범위

현재 진입점은 `tests/run_navigation_trial.py`다. 실제 제작 중인 FABMOVER USD와 연습 팹에서 바퀴를 구동한다. 주행 중 로봇 좌표를 덮어써 이동이나 도착을 만들지 않는다.

1. 이동 지시를 받으면 기존 Nav2가 목표까지 경로를 계산하고 추종한다.
2. 실제 전·후 LiDAR의 장애물 관측이 활성 costmap에 반영된다.
3. 장애물을 감지하면 실제 정지를 확인한 뒤 새 경로로 진행한다.
4. 오른쪽 우선 프로필에서는 자기 진행 방향의 오른쪽 공간을 먼저 확인한다. 사용 가능하면 임시 경유점을 이용하고, 막혀 있으면 기존 Nav2 재계획으로 복귀한다.
5. 임시 경유점과 원래 작업 목표를 구분한다. 원래 목표에서만 최종 도킹·실측 정차를 판정한다.
6. 위치·방향·측정 속도·현재 목표·진행 상태·거리·시간과 실패 사유를 기록한다.

**최근 중앙 통로 시험(2026-12-14)**

| 항목 | 저속 기준 시험 | 속도 조정 시험 |
|---|---:|---:|
| 교행 순간 실제 속도 A/B | 0.15 / 0.17m/s | **0.42 / 0.50m/s** |
| 전체 부품 투영 외곽의 최소 간격 | 1.86m | **1.38m** |
| 이동 명령→도킹 A/B | 112.0 / 112.2sim초 | **89.1 / 84.2sim초** |
| 도킹 오차 A/B | 약11.5 / 11.0mm | 약11.4 / 11.2mm |
| 두 대 원래 목표 도착·도킹 | 완료 | 완료 |
| 완료 후 정차 관측 | 20sim초 이상 | 20sim초 이상 |

속도 조정 시험의 바닥 외 접촉은0건이다. 외곽·padding·inflation·제동 검사는 축소하지 않았지만, **실제 최소 간격은 기존보다 줄었다.** 한 대는 유효한 새 계획을 기다리며 약13.9sim초 연속 정차했다. 속도 개선을 장기 대기까지 모두 해결한 결과로 해석하지 않는다.

이 결과는 **빈 로봇·현재 접촉 후보·GT 자체 위치·실제 LiDAR 장애물 입력** 조건이다. 센서 기반 AMCL 성능, 실제 로봇의 동일 물성, 적재 안정성, 팔 작업 성공이나 모든 통로의 통과를 입증하지 않는다. 중앙 통로 목표는 주행 시험용 좌표이며 장비/스토커의 실제 작업 포트와 별개다.

- [최신 속도 분석·조정·실제 시험 화면](docs/right_hand_speed_20261214.md)
- [오른쪽 우선 교행·차단 시 복귀·도킹 검증](docs/right_hand_lidar_20261214.md)
- [실제 LiDAR 연결 상태와 남은 항목](docs/lidar_integration_status.md)

## 2. 실행 전 환경 확인

로컬에서 확인한 기준은 Isaac Sim5.1(`~/isaacsim`), 외부 ROS2 Jazzy(`/opt/ros/jazzy`)다. 런처는 Isaac의 번들 Python과 외부 ROS Python 환경을 분리한다. 일반 Python에서 `isaacsim` import가 실패한다는 이유만으로 재설치하지 않는다.

- 로봇: `isaacpjt/amr_arm/robot.usda`와 현재 참조 레이어.
- 환경: `isaacpjt/fab_scene/fab_practice_sector.usd` 기반의 `fab_practice_fabmover.usda`.
- 기본 지도: `isaacpjt/fab_scene/maps/fabmover_map.yaml`과 대응 PGM.
- 설치 경로가 다른 PC에서는 런처의 Isaac/ROS 경로부터 확인한다.
- `src/fab_interfaces`를 사용하는 관제 계약 검사는 해당 패키지를 빌드한 ROS overlay도 필요하다. 기존 팀 overlay를 사용하며 서로 다른 ROS 배포판을 중복 source하지 않는다.

아래 명령은 **저장소 루트에서** 실행한다. 출력 경로는 매번 새 폴더를 사용한다. 이미 존재하는 출력 폴더를 덮어쓰지 않는다.

## 3. 가장 먼저 실행할 시험

### 설정만 확인하기

```bash
python3 -B src/navigation/tests/run_navigation_trial.py \
  --trial-profile src/navigation/tests/config/lidar_two_central_right_hand_speed.json \
  --dry-run
```

이 명령은 작업점·좌표계·상한·토픽 설정을 보여준다. Isaac 물리·센서·TF를 실행하는 검증은 아니다. 출력의 `runtime_ready: false`는 설정 확인만 했다는 뜻이다.

### 중앙 통로 두 대 교행·도킹

```bash
python3 -B src/navigation/tests/run_navigation_trial.py \
  --trial-profile src/navigation/tests/config/lidar_two_central_right_hand_speed.json \
  --contacts --domain-id 181 \
  --physics-candidate cylinder_mesh_d500 \
  --output /tmp/fab-right-speed-run1
```

`--gui`를 생략하면 headless로 같은 물리·센서 시험을 진행한다. 최근 성공 기록은 headless 시험이다. GUI에서 관측했던 X11 종료 문제가 해결됐다고 가정하지 않는다.

| 사용할 프로필(`tests/config/`) | 용도 |
|---|---|
| `lidar_two_central_right_hand_speed.json` | 최신0.5m/s 회피 직선 상한·DWB2초 예측 비교 |
| `lidar_two_central_right_hand.json` | 기존0.2m/s 회피 기준 재현 |
| `lidar_two_central_right_blocked.json` | 오른쪽에 실제 시험 장애물이 있는 저속 복귀 시험 |
| `empty_robot_ports.json` | 기존 tool3↔s1 정면 접근·도킹 |
| `backend_lidar_empty_ports_trial.json` | 1대의 관제 접점·LiDAR 빈 로봇 시험용 설정 |

그 외 `candidate`, `comparison`, `trial` 설정은 비교·실패·중간 시험 이력을 포함한다. 파일이 있다는 이유로 모두 통과한 설정으로 취급하지 않는다. 오른쪽이 막힌 조건은 저속 프로필에서 검증했으며, 새 속도의 해당 조건은 아직 재검증하지 않았다.

### RViz로 관측하기

시험이 실행 중일 때 별도 터미널에서 같은 ROS 도메인으로 접속한다.

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=181
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
rviz2 -d src/navigation/config/lidar_integration.rviz \
  --ros-args -p use_sim_time:=true
```

전·후 LaserScan, 두 로봇의 TF·경로·장애물 지도를 볼 수 있다. RViz 표시만으로 장애물 연결 완료를 판정하지 않는다. 이번 증거에는 실제 스캔의 상대 로봇 반사와 **두 대의 local/global 활성 지도 네 곳에 생긴 장애물 셀**을 대조한 기록이 있다. 카메라 센서나 CV 입력은 사용하지 않는다. 문서의 뷰포트 이미지는 물리 실행의 표시용 캡처다.

### 사용자 지정 팀 지도

최신 main에 있던 `--map-yaml` 옵션을 유지한다.

```bash
python3 -B src/navigation/tests/run_navigation_trial.py \
  --trial-profile src/navigation/tests/config/empty_robot_ports.json \
  --map-yaml /absolute/path/to/team_map.yaml \
  --contacts --domain-id 182 --output /tmp/fab-team-map-run1
```

YAML의 `image`가 가리키는 원본 이미지를 사용한다. 지도만 바꿔 좌표가 자동으로 맞춰지는 것은 아니다. 작업점·씬 원점·해상도·방향·초기 위치가 같은 `map` 기준인지 먼저 확인한다. 원본 YAML/이미지는 수정하지 않는다. 사용자 지도와 두 대의 프로필 준비 조합은 자동 검사로 확인했으며, 실제 팀 지도 주행은 별도 검증 대상이다.

## 4. 결과를 어디서 확인하나

| 출력 파일 | 의미 |
|---|---|
| `profile/config/smoke.json`, `run/nav2.yaml` | 실제 합쳐진 실행 설정과 Nav2 파라미터 |
| `external_source_hashes.json`, `source_snapshot/` | 실행 시점의 소스·설정 이력 |
| `run/state.jsonl` | 목표·상태·위치·속도·피드백·회피/제동 판단 |
| `run/asset_physics.jsonl` | 물리에서 읽은 위치·속도·바퀴 명령 |
| `run/native_lidar.jsonl`, `lidar_completed_scans.jsonl` | native 센서 상태와 새 스캔 시각 |
| `run/lidar_ros_measurements.jsonl`, `nav_trace.jsonl` | ROS 관측·TF·경로·DWB 평가 |
| `run/contacts.jsonl`, `geometry_envelopes.jsonl` | 접촉과 전체 실제 부품 외곽 평가 자료 |
| `run/result.json` | 해당 로봇의 완료/실패와 이벤트 |
| `peers/amr_02/run/` | 두 번째 로봇의 같은 종류 기록 |
| `process_result.json` | 실행기·Isaac 종료 및 시험 종료 이유 |
| `run/post_completion_observation_done.json` | 두 대 완료 후 추가 정차 관측이 끝났다는 표시 |
| `run/rosbag/` | 실행 시 선택적으로 기록한 센서·지도·명령; Git에 올리지 않음 |

한 대의 `COMPLETE`만으로 두 대 시험 완료를 판단하지 않는다. 두 로봇의 원래 목표·최종 도킹 이벤트, 물리 정차, 추가 관측과 종료 상태를 함께 확인한다. 실패·중단·주행 전 활성화 시간 초과는 성공과 구분해 보존한다.

기존 포트 시험의 추가 검사는 다음 명령으로 확인한다. 중앙 통로 시험과 실제 포트 시험의 판정 조건을 혼용하지 않는다.

```bash
python3 -B src/navigation/tests/verify_empty_trial.py /tmp/fab-front-nav-run1
```

## 5. 구조와 명령 소유자

```text
src/navigation/
├─ scripts/
│  ├─ navigation_bridge.py       Isaac ROS I/O·GT odom/TF·단일 clock
│  ├─ motion_limiter.py          기존 가감속·jerk·속도 제한
│  ├─ wheel_angle_hold.py        명시적 정차 중 바퀴 각도 피드백 유지
│  ├─ native_lidar.py            전·후 native RTX LiDAR 연결
│  ├─ native_scan_adapter.py     완성된 새 스캔→LaserScan
│  └─ stations.py               관제 정차 키·작업점 설정 확인
├─ tests/
│  ├─ navigation_base.py         L6 Task→Controller→main, L5 reset
│  ├─ run_navigation_trial.py    외부 ROS 프로세스 분리 실행·회차 설정 동결
│  ├─ peer_robot_io.py           두 번째 로봇의 namespace/명령/상태 분리
│  ├─ nav_profile/
│  │  ├─ executor.py             기존 단일 ActionClient·이동/도킹 상태 흐름
│  │  ├─ navigation.launch.py    기존 NavFn A*·DWB/RotationShim·costmap
│  │  ├─ navigation_speed_guard.py 속도·실측 정지·새 계획 중재
│  │  ├─ dock_obstacle_guard.py  raw 지도와 실제 제한기를 이용한 제동 검사
│  │  ├─ right_hand_preference.py LiDAR/지도 확인 후 오른쪽 경유점 제안
│  │  └─ device_job_server.py    기존 관제 DeviceJob 접점
│  ├─ config/                   작업점·시나리오별 선택형 시험 설정
│  └─ integration/              관제 계약·Action·속도·도킹 경계 검사
├─ config/lidar_integration.rviz
└─ docs/                        결과·실패/정정 이력·작은 증거 파일
```

Isaac의 Task는 구성·초기화·관측, Controller는 명령 계산, 메인 루프는 바퀴 명령 적용을 담당한다. 외부 ROS/Nav2 노드를 Isaac 루프로 합치지 않는다. 별도 주행/도킹 실행기를 추가하지 않는다.

```text
관제 DeviceJob 또는 독립 시험 지시
  → 기존 Executor → Nav2의 cmd_vel_nav
  → 기존 속도/장애물 중재 또는 최종 도킹 제어
  → 로봇별 단일 cmd_vel → Isaac 제한기 → 바퀴 구동
```

| 인터페이스 | 타입/발행 주체 |
|---|---|
| `/amr_01/cmd_vel_nav` | `geometry_msgs/Twist`, Nav2 controller_server |
| `/amr_01/cmd_vel` | `geometry_msgs/Twist`, 기존 Executor만 최종 발행 |
| `/amr_01/speed_limit` | `nav2_msgs/SpeedLimit`, 속도 중재 helper; 바퀴 명령 발행 아님 |
| `/amr_01/lidar_front/scan`, `lidar_rear/scan` | `sensor_msgs/LaserScan`, 실제 native 완성 스캔·SensorData QoS |
| `/amr_01/odom` | `nav_msgs/Odometry`, 이번 시험에서는 simulator GT 기반 |
| `/clock` | 장면의 주 로봇 Bridge 한 곳만 발행 |

두 번째 로봇은 `/amr_02/...`로 분리한다. TF는 `map → amr_01/odom → amr_01/base_link → 센서`와 두 번째 로봇의 대응 체인을 사용한다. 이번 GT 시험의 map→odom은 identity다. `/clock`, `use_sim_time`, 메시지 시각을 일치시킨다. 장면 하나에 clock 발행자 두 개, 한 로봇에 최종 속도 발행자 두 개를 만들지 않는다.

오른쪽 우선 helper는 실제 센서와 지도에서 후보를 확인하고 기존 ActionClient에 임시 목표를 제안한다. GT 상대 로봇 좌표를 장애물로 넣지 않는다. 임시 목표 완료는 실제 장비 도킹이나 팔 작업 시작 이벤트가 아니다. Action 취소/종료와 실측 정지 확인 후 목표를 전환하며 TF·설정·시간 초과 오류를 정상 우회로 숨기지 않는다.

## 6. 속도와 작업점을 바꿀 때

- 설계 상한은 선속도1.5m/s, 회전40°/s다. 모든 구간에서 이 속도로 달리라는 뜻이 아니다.
- 최신 중앙 프로필의 회피 직선 상한 `avoidance_cruise_mps`는0.5m/s다. 가까운 장애물·회전은0.2m/s, 최종 도킹 상한은0.04m/s다. 해당 선택값이 없는 기존 프로필은 기존 회피 상한을 유지한다.
- `isaac_command_profile`, `navigation.controller`, 속도 중재를 함께 대조한다. 한 곳만 바꿔 제한기/메시지 타입/제동 거리가 어긋나지 않게 한다.
- `stations[].approach`와 `dock`은 `[x_m, y_m, yaw_rad]`이며 역할이 다르다. 임시 회피 경유점, 장비 작업점 순서와 Nav2가 생성한 실제 경로도 구분한다.
- `reservation`의 경계·유효 시각은 시험의 허용 범위 확인용이다. 운영 통로 예약/시간창 정책을 구현한 것이 아니다.
- 실제 포트 후보는 tool3 LP0 `[-2.45,5.98,0]`, s1 Slot_4 `[-1.8,15.8,-π/2]`다. 장비 측면이 아닌 정면 접근이다. 팔 TCP·파지 자세·작업 가능 범위와 허용 오차는 별도 합의가 필요하다.
- [사용자 지정 설비·USD·포트 대응](docs/station_mapping_tool3_s1_20261213.md), [정면 도킹 후보 기록](docs/docking_workspace_20261213.md)을 확인한다. 팔 각도나 FOUP 최종 적재±2mm를 AMR 정차 허용치로 임의 적용하지 않는다.

## 7. 관제·팔과의 경계

최신 main의 DeviceJob과 통신 접점을 유지한다. [기존 백엔드 시험](docs/backend_integration_20261213.md), [LiDAR 분기의1대 관제 시험](docs/control_lidar_integration_20261214.md), [팀 지도·제어 계약](../../docs/architecture/team-map-control.md)을 함께 읽는다.

관제의 `s3 → tool1`을 임의로 `s1 → tool3`으로 바꾸지 않는다. `backend_known_ports_empty_trial.json`은 확인한 포트로만 실행하는 **빈 로봇 시험용 명시적 바인딩**이다. 실제 외부 팔/적재/하역 서버가 main에 존재하더라도 이 프로필의 모의 작업 신호를 실제 파지·적재 완료로 해석하지 않는다. 팀 운반 명령, 작업 포트, 팔 주행 자세 복귀·적재 상태·관제 출발 허가는 함께 합의하고 별도로 통합 검증해야 한다.

`isaacpjt/amr_arm`은 로봇 에셋과 제작/정지 검사 자료의 위치다. 동작·Bridge·제한기·Nav2 시험의 실행 경로는 `src/navigation`이다. [이전표](docs/navigation_relocation_20261213.md)를 참고한다. 이전 `scripts/run_asset.py`는 보존된 별도 센서 런타임이므로 현재 런처와 같은 로봇에 동시에 실행하지 않는다. `app/navigation`·배차·팔·카메라의 구현을 이 실행 경로와 중복 제어하도록 연결하지 않는다.

운영 통로 예약·우선권·퇴피/교착 해소(D-02/D-03), 신규 센서 고장 판정·결함 주입(D-07)은 보류한다. 기존 timeout/명령 단절/정지 처리는 유지한다.

## 8. 로컬 검사와 Git 반영

```bash
python3 -B src/navigation/tests/test_safety.py
python3 -B src/navigation/scripts/test_motion_limiter.py
python3 -B src/navigation/tests/test_native_scan_adapter.py
python3 -B src/navigation/tests/test_trial_map_override.py
source /opt/ros/jazzy/setup.bash
python3 -B src/navigation/tests/test_launch_profile.py
```

ROS 경계 검사는 Jazzy와 **현재 팀 `fab_interfaces`를 빌드한 overlay**를 source한 터미널에서 실행한다. 백엔드 계약 검사는 추가로 `app/backend/requirements.txt`의 의존성과 시험용 `httpx`가 필요하다. 기존 백엔드 시험 venv의 패키지를 시스템 ROS Python에서 읽을 수 있게 연결하며 Isaac Python과 섞지 않는다. `test_control_runtime.py`는 ROS 노드를 실제 생성하므로 격리 도메인을 사용한다.

```bash
export ROS_DOMAIN_ID=183
python3 -B -m unittest discover \
  -s src/navigation/tests/integration -p 'test_*.py' -v
```

[최신 main 동기화 후 게시 검사](docs/publication_checks_20261214.md): 자동 검사101개와 모의 Nav2/오도메트리를 사용한 실제 DDS Action 계약 검사에 통과했다.

실행 출력·rosbag·DB·build/install/log·캐시는 Git에 올리지 않는다. `docs/evidence`에는 검토용 소규모 측정 요약과 화면만 둔다. 이전 문서의 절대 경로·해시는 당시 실행 이력으로 보존한다. 새 배포는 [Git 규칙](../../docs/git-rules.md)에 따라 최신 main의 전용 기능 브랜치에서 검사 후 PR로 요청하며, 사용자 승인 없이 게시하거나 자동 merge하지 않는다.
