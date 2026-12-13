# 관제 백엔드 중심 AMR 통합 검증 · 2026-12-13

최신 main `5f2ba35`에서 분리한 `fix/amr-control-review` 재제출 작업이다. **관제 HTTP–ROS 계약과 기존 빈 로봇 주행 회귀는 통과했다. 실제 관제 s3→적재→tool1 운반은 포트·팔 출발 계약 미정으로 실행하지 않았으며 활성화하지 않는다.** LiDAR 시험 중단은 유지했다.

## 분석한 연결과 소유권

`app/backend/app/main.py`의 FastAPI가 SQLite `LineStorage`와 `Dispatch`를 만들고, 같은 포트에서 `app/frontend`를 제공한다. `bridge.py`는 벽시계 0.5초 간격으로 `/api/device-bridge/task-exchange`를 호출한다. HTTP 오류 2초 이후의 기존 목표 취소 정책은 유지했다.

| 경계 | 실제 계약 | 판정·주의 |
|---|---|---|
| 화면→관제 | `/api/control/overview`, `/inventory/stages/{location}/adjustments`, `/control/line-paused`, `/control/devices/{device}/test-fault` (모두 `/api` 접두사) | 화면은 관제 스냅샷을 렌더링한다. 재고·배차 정책은 수정하지 않았다. |
| 관제→이동 | `/fabflow/amr_1/run_job`, `fab_interfaces/action/DeviceJob` | `job_id,pod,source,destination,seconds`; 결과 `completed`; 피드백 `progress`. `seconds`로 이동을 모사 완료하지 않는다. |
| 관제→팔 | `/fabflow/amr_1/load`, `LoadPods` | 이동 완료와 별도. 실제 팔 서버는 이번 구현 대상이 아니며 시험에는 명시적인 모의 서버만 사용했다. |
| 관제 단계 | `to_stocker → loading → to_tool → arrived_loaded` | 단계별 job ID가 다르다. 하역은 미구현이므로 마지막에도 Pod는 `on_amr`, 장비 재고는 증가하지 않는다. |
| 이동 내부 | `/amr_01/navigate_to_pose → cmd_vel_nav → 기존 Executor → cmd_vel → Isaac 제한기 → 바퀴` | ActionClient·NavFn A*·DWB·정면 도킹·L6/L5 구조를 유지한다. 새 이동 실행기나 최종 속도 발행자를 만들지 않았다. |
| 위치·진행 | `/amr_01/state` JSON, `/amr_01/odom`, TF | 현재 자세·실제 속도·위치 출처·시각·Nav2 남은 거리/ETA를 기록한다. 이 상세 위치는 현재 HTTP Report/화면에 전달되는 공통 계약이 아니다. 새 JSON 필드는 내부 제안이다. |
| 시간 | Isaac Bridge만 `/clock`; Nav2/실행기 `use_sim_time=true` | HTTP 폴링은 벽시계다. 관제 모드에 한해 실제 Isaac Bridge가 `/fabflow/isaac/heartbeat`를 발행하도록 접점을 추가했다. 실제 관제 모드에서의 확인은 보류다. |

외부 관제 ID `amr_1`과 내부 ROS namespace `amr_01`은 자동으로 같다고 가정하지 않는다. `backend.action_name`에서 명시적으로 연결한다. `src/fab_interfaces` 정의는 빌드만 했으며 변경하지 않았다. 기존 OHT 정상 공급/AMR 보조 공급의 프로젝트 범위 및 배차 정책도 바꾸지 않았다. 최신 관제의 연습 팹 시연 범위와 전체 프로젝트 범위를 구분한다.

## 실제 시설 이름 충돌: 잘못된 곳으로 이동시키지 않도록 차단

사용자가 정한 s3는 **북쪽 `/World/Shelves/N2`**, tool1은 **왼쪽 `/World/Tools/EPR10`**이다. 기존 관제 시각화 `isaacpjt/scenarios/fabflow_scene.py`는 s3의 FOUP로 `E2_L1_0..3`을 사용한다. 이는 사용자 기준 **s6**이다. 시각화가 읽는 `app/navigation/maps/fabmover_map_named_goals.json`의 s3 `(5.25,6.7)`와 tool1 `(3.9,14.575)`를 우리 작업점으로 재사용하지 않는다.

지도 PGM 세 파일(`isaacpjt/fab_scene/maps/fabmover_map.pgm`, `app/navigation/maps/fabmover_map.pgm`, `fabmover_map_named.pgm`)의 SHA-256은 모두 `26f034329617a226613b42f4da8c302eeffcd7664b8ac75c98a9446aaee9fd0c`로 같다. 해상도 0.15 m, 원점 `[-7,-2,0]`도 같다. **명칭/목표 대응의 충돌이며 지도 이미지 차이라고 해석하지 않는다.** 다른 담당자의 목표 파일·시각화 원본은 보존했다.

실제 USD 관측에 따른 선택 가능한 포트는 다음과 같다. 아래 값은 **포트 기준점이지 AMR 도킹 좌표가 아니다.**

| 시설 | 포트 | 실제 기준 위치 m / 장면 FOUP |
|---|---|---|
| s3 / N2 | Slot_4..7 | x=2.4,2.8,3.2,3.6 / y=17.315 / z=0.958; `N2_L1_0..3` 존재 |
| s3 / N2 | Slot_0..3 | 위와 같은 x,y / z=0.558; 장면상 빈 칸 |
| tool1 / EPR10 | LP0 | `[-4.225,12.93,0.909]`; 장면상 빈 포트 |
| tool1 / EPR10 | LP1 | `[-4.225,13.57,0.909]`; 장면상 빈 포트 |

사용자는 이번 통합 대상으로 관제 s3→tool1을 선택했으나 **포트는 미정**이라고 답했다. `tests/config/backend_station_bindings.json`의 두 값을 null로 유지하며, 이 설정으로 실행하면 **출력 디렉터리/Isaac/Action 서버를 만들기 전에 오류로 차단**한다. `--dry-run`도 미확정 목록과 종료 코드 2를 반환한다. 팔 담당자의 TCP·작업 허용 범위를 추정해서 도킹점을 만들지 않았다.

## 재현해 수정한 백엔드 오류

- 수락 전 일시정지/HTTP 단절 취소가 누락됐다. 취소 의도를 저장하고 늦게 수락된 목표도 취소한다.
- 이동 Action이 ABORTED/CANCELED인데 결과 payload가 `completed=true`이면 완료로 보고됐다. 이제 **SUCCEEDED와 completed를 함께** 확인한다.
- 비동기 응답 예외가 실행 상태에 남았다. 예외를 기록하고 기존 취소 경로를 사용하며, 원격 목표 상태가 불명확할 때 자동 중복 목표를 발행하지 않는다. 이 경우 online=false로 보고하고 자동 복구는 구현하지 않는다.
- 이전 목표의 늦은 피드백/취소 응답이 새 단계에 섞이지 않도록 세대 번호로 구분한다. NaN/범위 밖 진행률은 마지막 유효값을 덮어쓰지 않는다.

`app/backend/bridge.py`만 최소 수정했다. Dispatch·DB·HTTP 스키마·프런트엔드·공통 Action·팔 구현은 보존했다. LoadPods의 이미 적재된 Pod 결과를 취소 후에도 보존하는 기존 의미도 유지한다.

## AMR 측 보완과 제한

| 파일 | 변경과 검증 범위 |
|---|---|
| `tests/nav_profile/executor.py` | 기존 실행기에 Nav2 status/error_code/error_msg·예외 처리, 실제 경로 거리/ETA, 명령 세대 구분, 취소 요청/응답/Action 종료/관측 정차 구분을 추가했다. |
| `tests/nav_profile/device_job_server.py` | 선택형 DeviceJob 접점. 기존 실행기 상태·도킹·이탈 계산을 재사용한다. 미지정 포트·동시 목표·ID 충돌·명령/Action 중복 소유자를 거부한다. 완료 명령 재전송은 이동을 다시 만들지 않는다. |
| `scripts/navigation_bridge.py`, `tests/navigation_base.py` | 선택형 heartbeat, CANCELING의 정상 0요청을 기존 제한기로 전달. Task→Controller→main·Stop/Play reset 및 기존 timeout/실패 정지는 보존한다. |
| `scripts/stations.py`, `tests/run_navigation_trial.py` | 동일 작업점 정의의 list/dry-run, 유한 좌표/중복 충돌/프레임 검사, 미확정 관제 포트 사전 차단. |
| `tests/verify_empty_trial.py` | 표본 없음·단일 표본·잘린 JSONL도 원래 실패를 보존한 보고서 생성. 미측정 가속도/jerk 등을 null로 기록하고 통과시키지 않는다. |
| `tests/nav_profile/dock_obstacle_guard.py`, `navigation.launch.py` | **기본 비활성의 commissioning 코드.** 실제 raw costmap의 lethal/unknown 셀과 전체 외곽·실제 속도·기존 jerk 제한기 제동 sweep을 검사해 기존 경로로 0요청/대기한다. 지연 여유와 근거를 명시해야 한다. 합성 지도 경계만 검증했으며 실제 LiDAR 장애물 시험은 미실시다. |

현재 `DeviceJob`/`LoadPods`에는 팔 작업 종료 후 **주행 자세·적재 상태·출발 허가를 함께 증명하는 계약이 없다.** 따라서 외부 팔 모드에서는 도킹 후 새 이동을 거부하고 정차를 유지한다. `empty_robot_trial=true`는 팔 동작이 없는 분리 시험 전용이며 실제 적재 운반에 사용하면 안 된다. 실제 적재 결과를 모의 신호로 대신 확정하지 않았다.

도킹 취소 후 같은 목표는 도킹을 이어가며, 이탈 중 취소 후에는 접근 위치까지 이탈한 뒤 다음 Nav2 목표로 연결한다. 취소·통신 단절로 점유 해제를 추정하지 않는다. 예약·재예약/우선 배정(D-02), 운영상 양보·교착 정책(D-03), 신규 센서 결함 판정/복구(D-07)는 추가하지 않았다.

## 실행 결과

| 시험 | 결과 | 실제로 확인한 범위 |
|---|---|---|
| Backend ASGI + 브리지 경계 | 13개 통과; 수정 전 11개 중 6개 실패 재현 | 전체 HTTP 상태/재고/보류·장애, 단계 ID, 적재 실패 예약 유지, 수락 전 취소, 예외·비정상 완료·늦은 피드백 |
| AMR 경계 회귀 | 21개 통과 | Nav2 결과·피드백·취소, 실패 로그, 입력 검증, 미확정 포트 실행 차단, 합성 costmap 외곽/제동 검사 |
| 기존 MotionLimiter | 6개 통과 | 기존 가속도·jerk 제한 회귀 |
| 실제 HTTP + DDS | 통과 | 새 DB·별도 포트·ROS domain 86. 수락 전 pause→취소→같은 작업 재개→s3→모의 적재→tool1→arrived_loaded. **이동/팔/heartbeat는 명시적인 모사**이며 물리 결과가 아니다. |
| 실제 Executor + DDS Action | 통과 | domain 88. 취소 단계 분리·동일 작업 재개·도킹 gate·완료 중복 억제·ID 충돌/미확정 s3 거부. **Nav2·odom은 모의 입력**이다. |
| 실제 팹/FABMOVER | 3구간 통과, 전체 감사 PASS | domain 87, 실제 `fab_practice_sector.usd`, 기존 빈 로봇 `tool3_LP0 → s1_Slot_4 → tool3_LP0`, 물리 바퀴 구동. GT 위치, mock arm/fleet. 실제 s3/tool1 운반과 구분한다. |
| 실제 브라우저 | 통과 | FastAPI가 제공한 화면, 브리지 미연결 표시/버튼 제한, 재고 −1→+1이 4→3→4로 반영됨. 콘솔 error 없음. 임시 DB 사용. |

실제 팹 이동 거리 **27.424 m**, 도킹 후 유지 구간 최대 위치 오차는 순서대로 **13.90 / 13.41 / 14.77 mm**였다. 명령 최대 가속도는 0.300 m/s²·0.800 rad/s², jerk는 1.200 m/s³·3.200 rad/s³로 설정 이내다. 기록된 비바닥 접촉 없음, 세 작업점 정차 유지·접근/이탈 순서·허용 시험 영역·터미널 상태 전달이 모두 통과했다. 이는 빈 로봇 0.2 m/s 시험의 **명령 제한**이며 적재물 하중·실제 제동거리·센서 위치 추정·1.5 m/s 주행의 검증이 아니다.

실제 실행본은 [물리 시험 소스 해시](evidence/backend_integration_20261213/physical_source_hashes.json)에 고정돼 있다. 이 실행 후 추가한 선택형 관제/장애물 검사와 진단 보완은 별도 계약 시험으로 검증했으며 실제 s3/tool1 물리 시험으로 확대하지 않는다. [최종 변경 소스 목록](evidence/backend_integration_20261213/source_manifest.json), [물리 감사](evidence/backend_integration_20261213/physical_verification.json), [백엔드 live 결과](evidence/backend_integration_20261213/backend_live.json), [실행기 Action 결과](evidence/backend_integration_20261213/executor_action.json).

![실제 팹 s1 빈 로봇 도킹·모의 작업 정차](evidence/backend_integration_20261213/s1_docked.png)
![실제 FastAPI 프런트엔드 재고 편집 확인 · 브리지 미연결 상태](evidence/backend_integration_20261213/frontend_verified.jpg)

## 재현 명령

저장소 루트에서 실행한다. 빌드 산출물·DB·로그는 Git에 넣지 않는다. 백엔드 선언 의존성 및 시험용 httpx는 별도 venv에 설치해 사용했다. 시스템 Python/Jazzy와 Isaac Python을 섞지 않았다.

```bash
source /opt/ros/jazzy/setup.bash
colcon --log-base /tmp/amr-backend-integration/log build --base-paths src/fab_interfaces \
  --build-base /tmp/amr-backend-integration/build --install-base /tmp/amr-backend-integration/install
source /tmp/amr-backend-integration/install/setup.bash
python3 -B src/navigation/tests/integration/test_navigation_boundaries.py
python3 -B src/navigation/scripts/test_motion_limiter.py
# FastAPI/httpx를 설치한 venv site-packages를 PYTHONPATH에 추가한 시스템 Python으로 실행
PYTHONPATH=/tmp/fab-backend-integration-venv/lib/python3.12/site-packages:$PYTHONPATH \
  python3 -B src/navigation/tests/integration/test_backend_contract.py
ROS_DOMAIN_ID=86 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST python3 -B \
  src/navigation/tests/integration/run_backend_contract.py \
  --api-python /tmp/fab-backend-integration-venv/bin/python --output /tmp/new-backend-contract-run
ROS_DOMAIN_ID=88 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST python3 -B \
  src/navigation/tests/integration/run_executor_action_contract.py --output /tmp/new-executor-contract-run
python3 -B src/navigation/tests/run_navigation_trial.py --dry-run \
  --backend-bindings src/navigation/tests/config/backend_station_bindings.json
# 위 명령의 미확정 s3/tool1 목록 + 종료 코드 2는 의도한 차단이다.
```

기존 물리 회귀는 아래와 같이 재현한다. 다른 Isaac/LiDAR 시험을 동시에 실행하지 않는다.

```bash
python3 -B src/navigation/tests/run_navigation_trial.py \
  --trial-profile src/navigation/tests/config/empty_robot_ports.json \
  --output /tmp/new-empty-robot-physical-run --domain-id 87 --gui --contacts
python3 -B src/navigation/tests/verify_empty_trial.py /tmp/new-empty-robot-physical-run
```

## 팀 통합 전 남은 조건

1. s3(N2)의 픽업 Slot과 tool1(EPR10)의 LP0/LP1을 선택하고 팔 담당자 작업 범위에 맞춰 접근/도킹 자세를 검증한다.
2. 관제·팔 담당자와 정차 확인, 실제 적재 결과, 주행 자세 복귀·적재 유효성·출발 허가 입력을 합의한다. 공통 Action 변경이 필요하면 팀 규칙에 따라 사전 공유·별도 PR로 진행한다.
3. 실제 실행 시 `mock_devices.py`의 **이동 서버를 중복 실행하지 않는다.** 실제 팔 서버와 모사 적재 서버도 동시에 실행하지 않는다.
4. `fabflow_scene.py`는 강체를 비활성화하고 위치를 바꾸는 **관제 시각화**다. 물리 주행 증거로 사용하거나 실제 Isaac 주행 루프와 같은 로봇에 함께 적용하지 않는다. 다른 관제/배차 실행기도 동시에 같은 로봇을 지시하지 않는다.
5. LiDAR 재개 후 전후 실제 새 스캔·TF·활성 obstacle layer·지연과 제동·전체 외곽 간격을 측정한 뒤 도킹 guard를 commissioning한다. 현재 baseline local/global costmap은 static+inflation이다. 실제 `costmap_raw`의 타입 Costmap·RELIABLE/TRANSIENT_LOCAL은 실행 중 확인했지만 이것만으로 LiDAR 반영을 주장하지 않는다.
6. 실제 s3→도킹→외부 팔 대기→검증된 출발→tool1 도킹을 물리 시험한다. 실제 파지·적재·하역 성공은 팔 담당자와 별도 판정한다.

관제 정책·팔 구현·다른 대화의 LiDAR 작업트리·원본 지도/에셋을 보존했다. 미검증 기능은 기본 비활성이다. 위 조건은 활성화 차단과 후속 통합 항목으로 유지한다. 이번 수정본은 검토 가능한 일반 PR로 제출하며 main에는 직접 반영/merge하지 않는다.

## PR #22 재제출 점검

저장소 `.coderabbit.yaml`은 `reviews.auto_review.drafts=false`다. 최초 PR을 Draft로 제출한 뒤 수동 리뷰를 요청하지 않아 리뷰가 생략됐다. 이후 사용자의 재제출 요청 시 #22가 이미 닫혔음을 확인했다. 닫힌 PR/원래 브랜치는 보존하고 최신 main에서 `fix/amr-control-review`를 만들었다. 공용 CodeRabbit 설정은 변경하지 않으며 새 PR은 일반 PR로 제출한다.

재점검에서 다음 두 경계를 추가 수정하고 회귀 시험했다.

- 수락 직후 들어온 취소 의도를 해당 tick의 속도 계산·발행 **전**에 반영한다. 완료된 명령의 재응답도 새 요청이 이미 취소됐으면 취소 결과를 반환한다.
- 실패 후 마지막 속도값이 0이어도 관측 시각이 오래됐으면 정차 확인으로 처리하지 않는다. 기존 위치 유효 시각 기준을 재사용하며 새로운 센서 fault/recovery 정책을 만들지 않는다.

관제13 + AMR21 + 기존 제한기6 = **40개 회귀 검사**, 실제 HTTP–DDS 관제 계약 및 실행기 DDS 계약을 재실행한다. 이전 실제 팹 3구간 결과는 해당 실행 소스 해시 그대로 보존한다. 새 취소 경계의 DDS 결과는 모의 odometry/Nav2임을 유지하며 물리 정차 성능으로 보고하지 않는다.

README 협업 규칙·docs/git-rules.md에 따라 담당 폴더 변경, backend/bridge.py 예외 사유, 공통 인터페이스 미변경, 커밋 후 main fetch/rebase 및 재검사, 특정 파일 add, PR 템플릿을 적용했다. GitHub Actions workflow는 현재 저장소에 없으며 required-check 보호 설정 조회는 HTTP404였다. GitHub에 등록된 CI가 실행·통과했다고 표현하지 않고 실제 로컬/통합 검사 결과를 제시한다. CodeRabbit 지적은 확인 후 수정하거나 미적용 사유를 남긴다.

재제출 자체 점검에서 도킹 guard가 후진 관성의 방향을 잃는 문제도 재현·수정했다. 기존 정차 판정의 XY 속력(norm)은 보존하고, 같은 odometry 표본의 부호 있는 전방 속도를 별도로 기록해 제동 sweep에 사용한다. 뒤쪽 장애물과 후진 관성의 합성 지도 회귀를 추가했으며 실제 LiDAR/제동 시험으로 확대하지 않는다.
