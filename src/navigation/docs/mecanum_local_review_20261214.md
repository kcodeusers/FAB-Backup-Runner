# 메카넘 4륜 전환 — 로컬 수정 검토 (2026-12-14)

> 이전 v2 시점의 기록이다. 현재 정책·실행 방법은 [v4 후속 검토](mecanum_work_pose_v4_20261214.md)를 따른다. 아래 현가 잠금·후보 실행 방법은 현재 기준이 아니다.

이번 결과는 **로컬 수정과 최소 검사**다. 실제 경로 주행·회피·도킹 성공을 확인한 결과가 아니다. commit·push·PR 생성/재개·merge·브랜치 삭제는 하지 않았다.

## 기준과 후보 구분

- 작업 브랜치: `fix/mecanum-navigation`.
- 작업트리: `/home/rokey/.codex/worktrees/amr-mecanum-local/FAB-Backup-Runner`.
- 시작 기준 main: `35430e3b688109cad7ce58fb44ab2d9f92d2ed7b` (PR #32 반영).
- [PR #33](https://github.com/kcodeusers/FAB-Backup-Runner/pull/33): **closed, 미병합**. 후보 commit은 `7016885d498f387aa8956a2b2f10f8fb5ee46c1d`다.
- 제공 ZIP의 config/runtime 13개 파일을 위 commit과 바이트 비교했고 모두 일치했다. ZIP의 과거 시험 기록을 이번 실행 결과로 집계하지 않았다.
- 후보는 저장소 에셋에 덮어쓰지 않았다. `--runtime-candidate`로 명시한 참고 폴더만 로컬에서 사용한다. 옵션 없이 main 런타임을 실행하면 외부 루프용 API가 없다는 원인과 함께 중단한다. 설정 확인은 후보 없이 가능하다.

검사 산출물 기준 경로(`OUTPUT`):
`/home/rokey/Codex/Cobot3/output/mecanum_navigation_local_20261214`

## 무엇을 바꿨나

| 파일 | 수정 또는 추가 이유 |
|---|---|
| `scripts/drive_contract.py` (추가) | 새 config를 읽어 유효 설정을 생성. main 형상·관절과 후보 정책의 불일치를 거부. 후보 모듈을 분리해서 읽고 단독 ROS runner는 실행하지 않음 |
| `scripts/mecanum_runtime_adapter.py` (추가) | 기존 Controller에서 로봇별 Runtime 1개를 호출. `step(apply_action=False)` 후 메인 루프가 wheel action 1회 적용 |
| `tests/navigation_base.py` | L6 Task→Controller→메인 적용 구조 유지. 4륜 DOF, 240Hz, 롤러 접지 view, 런타임 재생성 연결. 옛 2륜 limiter/parking은 메카넘에 중복 적용하지 않음 |
| `scripts/navigation_bridge.py` | Twist의 x/y/yaw 전달, 횡속도 기록, 허가·작업 모드·지지 확인 입출력. Stop/reset에서는 발행 허가도 false |
| `tests/peer_robot_io.py` | 로봇별 3성분 명령·접지·런타임·reset 분리. clock은 기존 primary만 발행 |
| `tests/nav_profile/executor.py` | 3축 최종 발행·취소 정지. 기존 도킹 기하/제어 유지. 도킹 정차 후 작업 허가 대기, 출발 전 주행 허가 대기. 관제 호출도 같은 목표 진입부를 사용 |
| `tests/nav_profile/navigation.launch.py` | 기존 NavFn/DWB 유지. DWB의 양방향 y 속도·가감속·샘플 수 검증 |
| `tests/nav_profile/dock_obstacle_guard.py` | 기존 실제 raw costmap/외곽 검사에 측면·대각선·실측 횡속도와 3축 제동 궤적 추가 |
| `tests/nav_profile/navigation_speed_guard.py` | 진행 방향을 x/y 벡터로 계산. 이동 속도 크기와 각 축 상한 적용. NaN을 최대 속도로 바꾸던 문제 차단 |
| `tests/verify_empty_trial.py` | 기존 결과 검증의 2축 한계를 수정해 x/y/yaw 가속도·jerk·속도 및 3성분 정차 명령을 검사 |
| `tests/run_navigation_trial.py`, `scripts/stations.py` | 명시적 후보 선택·유효 설정 표시·실행 소스/해시 보관. Isaac/Nav2 비정상 종료 시 성공 판정 차단 |
| `tests/config/mecanum_local_ports.json` (추가) | 기존 tool3/s1 작업점·포트·도킹 설정을 재사용하는 별도 로컬 프로필. 옛 원통 접촉 후보 미사용 |
| `scripts/run_asset.py`, `scripts/ros2_io.py` | 옛 2축 진입점의 메카넘 실행을 설명과 함께 차단. 별도 ROS 발행자나 키 복원으로 우회하지 않음 |
| `src/dispatch/fbr_nav/robot_model.py` | **파라미터 읽기 부분만** 새 runtime 키에 대응. 삭제된 base 키 접근 방지. 배차·관제 정책 변경 없음 |
| `tests/test_mecanum_navigation.py`, `tests/test_trial_process_outcome.py` (추가) | 명령 전달·허가·제동과 실행 종료 판정의 최소 계약 검사 |
| `scripts/test_motion_limiter.py`, `tests/test_wheel_angle_hold.py`, `tests/test_trial_map_override.py` | 기존 2륜 검사의 참고 설정/분기를 명시하고, 새 에셋에서 지도 복사 회귀 검사 실행 |
| `README.md`, 이 문서 | 이전 2륜 시험과 현재 후보/최소 검증 범위 구분 |

`isaacpjt/amr_arm`, FAB USD, 지도 원본, 센서 설정, 팔·그리퍼·카메라 구현은 변경하지 않았다. 기존 미커밋 변경이 있는 다른 작업트리에도 쓰지 않았다. 공통 `fab_interfaces`는 변경 없이 `/tmp`에 빌드해 검사에 사용했다.

## 설정 우선순위와 실제 상한

1. main의 `isaacpjt/amr_arm/config/robot.json`: 형상·4륜 관절 순서·반경·wheelbase·track 기준.
2. **명시적으로 지정한 후보**: runtime와 주행 높이 유지 정책. geometry/arm 관절 계약이 main과 다르면 거부.
3. 프로필의 `mecanum_limits`: runtime 상한보다 낮추는 경우만 허용. 오래된 `isaac_command_profile`을 새 구동 상한으로 사용하지 않음.
4. Nav2/장애물 주변/도킹의 기존 속도는 추가로 낮게 유지. 실행 출력에 유효 설정 기록.

| 항목 | 현재 선택한 후보 기준 |
|---|---:|
| 이동 속도 벡터 크기 | 최대 0.5m/s |
| x/y 각 축 속도 | 최대 0.353553m/s (`0.5/√2`) |
| 회전 속도 | 최대 0.35rad/s (약 20.05°/s) |
| 이동 가속도·jerk 벡터 예산 | 0.3m/s² · 0.3m/s³ |
| 회전 가속도·jerk | 0.2rad/s² · 0.4rad/s³ |
| 물리·명령 shaping 주기 | 1/240초 |
| wheel 속도·모터 토크 상한 | 20rad/s · 22.9Nm |
| 로컬 작업점 프로필 DWB max_speed_xy/max_vel_x | 0.2m/s / 0.2m/s (기존 보수적 값 유지) |
| 로컬 프로필 DWB min/max y, vy_samples | ±0.353553m/s, 5 (속도 벡터 상한도 함께 적용) |

x만 명령하면 0.5m/s에 도달하는 구성이 아니다. 각 축 예산을 나눈 후보 VectorShaper를 그대로 사용한다. 옛 **1.5m/s·40°/s**는 `legacy_differential_reference`에 남은 참고값이며 이번 메카넘에 활성화하지 않았다. 이를 다시 올리는 것은 별도 설계 검토 대상이다.

기존 외곽·padding·inflation은 축소하지 않았다. 그러나 새 메카넘의 실제 전체 외곽·높이 유지 상태에서 통과 가능한지는 아직 물리 시험 전이다. guard의 추가 지연 0.5초 등 프로필 값은 기존 가정/여유이며 이번에 측정한 지연이 아니다.

## 명령·센서·TF 연결

```text
관제 DeviceJob / 기존 작업점 시험
        ↓ 기존 Executor의 같은 Nav2 ActionClient
Nav2 DWB → /amr_01/cmd_vel_nav (Twist x/y/yaw)
        ↓ 기존 Executor 내부 속도·장애물·도킹·허가 중재
/amr_01/cmd_vel (Twist, 최종 발행자 1개)
        ↓ 기존 Isaac Bridge (신선도·reset 차단)
기존 Controller → 선택 Runtime 1개 (shaping·4륜 변환·현가/허가)
        ↓ wheel action 반환
기존 메인 루프 → articulation.apply_action 1회/physics tick
```

후보 `runtime/run.py`, `runtime/ros_io.py`를 병행 실행하지 않는다. 별도 운반 실행기·clock·odom·TF 발행자를 추가하지 않았다. 현재 launch는 stamped 명령을 끄고 `geometry_msgs/Twist`를 유지한다. 이 경로에 별도 smoother/collision monitor를 새로 연결하지 않았다.

기존 Native LiDAR front/rear와 센서 TF 소유자를 유지한다. `map → amr_01/odom → amr_01/base_link`는 기존 GT Bridge다. Runtime의 `odom_wheel_estimate`는 **4륜 속도 적분 추정**이고 같은 odom/TF에 덮어쓰지 않는다. GT 주행을 AMCL 성능으로 보고하지 않는다. 로봇별 namespace를 분리하며 primary만 `/clock`을 발행한다. 일반 ROS 노드는 기존 `use_sim_time` 설정을 사용한다.

## 작업 허가 입출력 — 로컬 제안 계약

공통 메시지/관제 계약의 팀 승인과 실제 팔 연결은 아직 완료되지 않았다. 다음은 현재 로컬 navigation namespace 아래 입출력이다.

| 방향 | 토픽·타입 | 의미 |
|---|---|---|
| 입력 | `payload_supported` · `std_msgs/Bool` | 공구/적재물 지지 상태. 수신 wall 시각 기준 기본 0.5초(선택 runtime의 기존 command timeout) 지나면 false. 첫 work 전의 확인은 폐기하므로 work 이후 새 확인 필요 |
| 입력 | `travel_posture` · `std_msgs/String` JSON | `joint_names` 6개와 `positions_rad` 6개. 합의된 주행 자세 판정 기준만 전달. 팔을 움직이지 않음 |
| 입력 | `work_mode` · `std_msgs/String` | `travel`/`work`. 외부 travel 요청으로 Executor의 작업 정차 상태를 해제할 수 없음 |
| 출력 | `drive_status` · `std_msgs/String` JSON | robot_id·시뮬레이션 시각·후보 런타임 상태·접지·4륜 추정·허가 |
| 출력 | `travel_permit`, `arm_work_permit` · `std_msgs/Bool` | 현재 허가. 시각 검증이 필요한 연동은 `drive_status`를 사용. Stop/reset 발행은 모두 false |

도킹의 위치·방향·실측 속도·유지 시간 판정 후 `WAIT_WORK_PERMIT`로 들어간다. 새 런타임의 자세·접지·유한 제동·현가 클램프 확인까지 충족해야 `amr_arrived_docked`와 기존 작업 대기로 전환한다. 출발도 `WAIT_TRAVEL_PERMIT`에서 새로운 주행 허가를 기다린다. 단순 정지 명령이나 Nav2 마지막 피드백을 도킹 완료로 보지 않는다.

`initial_empty=true`는 이 로컬 프로필의 **빈 로봇 최초 시작 조건**이다. work 전환은 지지 확인을 다시 요구하며 모의 팔 타이머가 이를 자동 승인하지 않는다. 실제 팔 제어는 새로 구현하지 않았다. 기존 `integrated_main.py`의 ArmHook은 차체 pose를 덮어쓰는 `hold_base()`가 있어 메카넘 경로에서 차단했다. 이 파일은 수정하지 않았고, 팔 담당자가 허가 계약에 맞춰 통합하기 전에는 실제 파지/적재를 연결했다고 볼 수 없다.

Stop→Play/reset은 기존 L5 흐름을 유지하며 런타임·접지 핸들을 다시 바인딩하고 명령·위치 관련 버퍼를 무효화한다. 기존 외부 세션 차단 정책을 유지하므로 자동 목표 재개를 보장하지 않는다.

## 이번에 실행한 검사

| 검사 | 결과 | 범위 |
|---|---:|---|
| navigation 최소 unittest | 56 통과 | 메카넘 26, 종료 판정 4, 지도 2, launch 4, scan 변환 4, safety 6, 옛 wheel hold 10 |
| 기존 주행/속도 중재 회귀 | 35 통과 | 입력 검증·관제 경계·정지/재계획 로직 |
| 기존 오른쪽 우선 / 접근 도킹 회귀 | 17 / 1 통과 | 모의 데이터 기반 기존 동작 보존 |
| ROS 실행/종료 계약 | 3 통과 | 실제 ROS 자식 SIGINT, 인자 전달, lifecycle 준비 helper |
| 기존 2륜 limiter 회귀 | 6 통과 | 보존된 참고 설정으로 검사. 메카넘 실측 가감속 증거 아님 |
| PR33 후보 소프트웨어 | 14 통과 | 순수 계약/상태기/SDK 대역. 물리 시험 아님 |
| DeviceJob DDS 계약 | 6 항목 통과 | 실제 DDS, Nav2/위치는 모의. 취소·재개·중복·충돌 ID·포트 거부 등 |
| config-only / dry-run / Python AST / diff check | 통과 | 누락 키 없이 config 읽기, 유효 DWB y 설정 생성, 변경 파일 구문/공백 검사 |

개별 unittest 합계 **132개 통과**. DDS 6항목은 이 개수와 별도로 기록했다. FastAPI가 현재 검사 Python 환경에 없어 전체 backend HTTP/ASGI 검사는 실행하지 않았다. 일반 Python import 실패를 Isaac 재설치 사유로 사용하지 않았다.

실제 Isaac 최소 초기화는 `startup_smoke_final`에 보관했다.

- Isaac Sim 5.1, 최신 main FABMOVER와 연습 팹에서 **48틱 모두 0명령**, 이후 2sim초 종료 정리도 0명령. 자식 프로세스 exit 0.
- 240Hz, 47 DOF, 구동 인덱스 `[4,5,6,7]`, 관절값 유한. 4개 코너의 바닥 접촉 힘을 실제 contact view에서 읽음.
- front/rear Native LiDAR setup 생성. RGB/depth 스트리밍은 `excluded_AI_CV_scope`이며 실행하지 않음.
- 48틱 시점 약 0.225sim초에서 상태 **WAIT_ARM_SAFE**, 두 허가 모두 false. 주행 높이 lock/출발·작업 허가 획득을 확인한 결과가 아님.
- 직전 기록(0.179sim초)의 팔 자세 최대 오차는 약 0.00451rad로 후보 허용치 0.08rad 이내. 팔꿈치 속도 약 0.0173rad/s가 정지 기준 0.01rad/s를 넘음. 초기 잔류 움직임과 일치하며, 관측 종료 시각의 모든 원인을 이 표본만으로 확정하지 않음. 판정 기준을 완화하거나 팔을 강제로 정렬하지 않음.
- 최초 준비 시 station catalog 복사가 빠져 초기화가 중단된 기록도 보존했다. catalog를 포함한 재준비와 최종 실행은 exit 0. 실패 이력은 삭제하지 않음.

최종 초기화 이후의 변경은 외부 목표 진입 허가/Stop·reset 허가 발행과 프로필 참고값 정리다. 해당 경계는 소프트웨어 검사로 확인했다. 최종 파일 SHA는 manifest에 남긴다.

## 로컬에서 다시 확인하는 방법

저장소 루트에서 실행한다. 아래 두 명령은 물리·센서·목표 이동을 시작하지 않는다.

```bash
python3 -B src/navigation/tests/navigation_base.py \
  --run-dir /tmp/mecanum-config-only --config-only

python3 -B src/navigation/tests/run_navigation_trial.py \
  --trial-profile src/navigation/tests/config/mecanum_local_ports.json \
  --runtime-candidate /home/rokey/Codex/Cobot3/output/mecanum_navigation_local_20261214/review_input \
  --dry-run
```

소프트웨어 검사 환경은 Jazzy와 `/tmp/mecanum-nav-checks/install/setup.bash`다. 해당 임시 overlay는 main의 `src/fab_interfaces`를 변경 없이 빌드한 결과다. 다른 PC에서는 기존 팀 overlay를 사용한다.

```bash
source /opt/ros/jazzy/setup.bash
source /tmp/mecanum-nav-checks/install/setup.bash
export MECANUM_CANDIDATE_ROOT=/home/rokey/Codex/Cobot3/output/mecanum_navigation_local_20261214/review_input
python3 -B -m unittest discover -s src/navigation/tests -p 'test_*.py' -v
```

이전 README의 `cylinder_mesh_d500` 실행 예는 과거 2륜 시험 재현용이다. 현재 main 메카넘에서는 이 접촉 후보를 거부한다.

## 다음 통합에서 남은 일

1. 후보 런타임 채택 여부를 사용자·에셋 담당자가 확인. PR33은 자동 채택/재개하지 않음.
2. 팔 담당자와 실제 travel_posture·지지 확인 주기·작업 허가 사용·완료/주행 자세 복귀를 합의. 팀 계약 없이 임의로 true 신호를 넣지 않음.
3. 빈 로봇 1대의 x/y/yaw 실제 이동 방향·스케일, 정차 후 허가, 접지/높이 유지부터 확인. 새 메카넘 footprint와 현가 상태 재평가.
4. 실제 LiDAR 장애물 지도 반영, 측면·대각선 실제 제동 거리·지연, 작업점 이동·도킹을 단계적으로 시험. 이번 swept-grid 검사는 이 물리 검증을 대신하지 않음.
5. 이후 2대 교행·각 목표 도킹·하중/장기 정차 검증. 과거 2륜 교행 속도·간격·도킹 결과를 새 메카넘 성능으로 재사용하지 않음.
6. 기존 Executor 자체 lifecycle 질의의 무응답 재시도는 미보완 항목으로 남김. 준비 helper의 재시도 검사 통과와 구분.
7. 최종 공유 전 사용자 지시를 받고 main 재확인·팀 Git 규칙 적용. 이번 로컬 결과만으로 원격 작업 진행하지 않음.

API 대조에는 [Nav2 Jazzy DWB 실제 파라미터 소스](https://api.nav2.org/nav2-jazzy/html/kinematic__parameters_8cpp_source.html)와 [Isaac Sim 5.1 articulation/contact API](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/py/source/extensions/isaacsim.core.prims/docs/index.html)를 사용했다. API 존재 확인과 물리 성능 검증을 구분한다.
