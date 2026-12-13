# 빈 로봇 실제 포트 이동·도킹 안정화

> **대상 분류 정정(사용자 확인):** 이 보고서의 과거 왕복은 **tool3 LP0 ↔ tool5 IO1**이다. 원시 `stocker_IO1`은 잘못 붙인 시험 ID이며 실제 스토커 s1~s8의 도킹을 검증한 것이 아니다. 수치·이벤트·원래 ID는 그대로 보존했다. [USD 대응표와 tool3↔s1 재시험](station_mapping_tool3_s1_20261213.md)을 최신 기준으로 사용한다.

2026-12-13 KST. 검증 코드: `fix/amr-physics-init`, 이전 기준 `ea7b19c`. **빈 FABMOVER로 실제 LST10 픽업 포트 → tool5 IO1(공정 장비) → 픽업 복귀를 두 회차 완료했다. 총 6회 도킹/정차 유지가 통과했다.** 팔·관제 구현, 실제 FOUP 파지·운반·보관 완료는 이번 범위가 아니다.

## 실행 대상과 검증 범위

- 환경은 사용자 지정 `isaacpjt/fab_scene/fab_practice_sector.usd`. 로봇은 기존 `amr_arm/robot.usda`, 빈 2단 2열 POD다. 임시 베이스·좌표 보간·주행 중 순간이동을 사용하지 않았다.
- 원본 지도 YAML/PGM, 환경 USD, 로봇 USD/robot.json, 기존 MotionLimiter/Bridge 소스는 바이트 보존했다. 팔·그리퍼 관절 명령과 관제·배차 파일을 변경하지 않았다.
- 외부 Nav2/NavFn A*·DWB와 ActionClient 실행기를 분리한 기존 구조, Isaac L6 Task→Controller→메인 적용, L5 Stop→Play 구조를 유지했다.
- 위치는 `simulator_ground_truth`, 속도는 SDK 강체 상태다. 정차 판정 결과를 자세 차분 속도로도 별도 대조했다. 휠 센서·AMCL 성능이나 제조사 동역학·웨이퍼 진동 성능은 검증하지 않았다.
- 물리는 이전에 분리해 둔 `cylinder_mesh_d500` 시험 후보를 선택했다. 같은 타이어 반경 0.1 m/폭 0.045 m, 윤거 0.48 m, 관절·질량·최대 토크 20 Nm를 유지하면서 원통 충돌체/동일 치수의 정적 Mesh 바닥/감쇠 500을 익명 stage에 적용한다. 원본 환경과 로봇 USD를 저장 변경하지 않는다. 감쇠는 검증된 실물 모터값이 아니다.

## 실제 시험 위치

`map`과 Isaac world를 항등 대응한 시험 모드다. 좌표는 AMR base 기준, 단위 m/rad다. 프레임은 `map → amr_01/odom → amr_01/base_link`, 시험 Bridge가 GT 기반 두 변환과 odom을 발행한다. `/clock` 60 Hz, 물리 120 Hz, 외부 노드 `use_sim_time=true`를 사용한다. 장면의 FOUP·포트 BBox와 전체 로봇 외곽을 대조해 빈 로봇 시험용으로 선정했다. **팔 작업 가능 범위가 승인된 좌표는 아니다.**

| 작업점 | 참조 대상 | 접근 자세 | 최종 도킹 자세 |
| --- | --- | --- | --- |
| 픽업 | `/World/FOUPs/LST10_LP0` | `[-2.10, 5.98, 0]` | `[-2.45, 5.98, 0]` |
| tool5(공정 장비) | `/World/Stocker/IO1` | `[3.05, 15.10, π]` | `[3.40, 15.10, π]` |

Nav2 접근점은 위치 반경 80 mm만 판정하며 접근 yaw 허용 범위는 π로 설정한다. 접근점 주변 회전 반경 약 1.248 m에 80 mm를 더해도 기하상 여유가 있도록 배치했다. `approach_arrived`는 작업 허가나 최종 도킹 완료가 아니다. 최종 자세와 정차는 DOCKING 단계에서 별도로 판정한다.

두 지점 모두 접근 후 방향을 맞춰 0.35 m 후진 도킹한다. 전체 외곽 x `[-1.192,0.587]`, y `[-0.370,0.370]` m를 사용했다. 초기 기하상 장비와의 여유는 픽업 약 0.158 m, tool5 약 0.208 m이며 실물 공차/작업 여유 승인값은 아니다.

## 확인한 문제와 변경 이유

| 관측 | 적용한 조정 |
| --- | --- |
| 같은 물리/Nav2에서 필터 우회 진단은 기존 가상 시험점 3회 도킹 통과. 기존 jerk 필터를 그대로 둔 조합은 지연·정렬 실패 | 원본 필터 구현을 유지하고 빈 로봇 전용 입력 설정을 추가. 정상 명령의 가속도 전환 시간 0.25초로 비교·검증 |
| 15 cm 지역 격자에서 목표 근처 0 속도 후보가 선택되며 정체. Oscillation 시간 초기화는 해결하지 못함 | 원본 지도와 전역 계획을 유지하고 지역 costmap만 5 cm·6×6 m rolling window로 변경. 새 지도 정밀도를 얻었다는 뜻은 아님 |
| 회전 상한 0.4 rad/s × 1.5초 예측에서는 약 34°만 평가하여 반대 방향 복귀에서 정체 | DWB 예측 시간 5초. 경로 알고리즘 교체 없음 |
| 긴 예측의 끝 자세로 목표 근접 회전을 평가하면 매우 작은 회전 명령이 선택되고 실제 정렬이 멈춤 | RotateToGoal 근접 평가 시간만 0.5초로 분리 |
| 추가 GUI 반복에서 접근점 부근 Nav2 회전 진동이 재발 | Nav2는 안전한 접근 위치까지만 담당하고 방향 정렬은 도킹 단계에서 수행. 최종 도킹 기준 확대 없음 |
| 위치 전용 접근 적용 후 복귀 중 FollowPath 응답 대기 초과 | BT 내부 Action 응답 대기 기본 20 ms를 시험 프로필에서 500 ms로 조정(20 Hz 제어 주기 50 ms의 10배인 호스트 시험값). 호스트 지연의 통계적 상한을 측정한 값은 아님. 위치/명령 지연 감시와 작업 시간 제한은 유지 |
| 실제 접촉 모델에서 작은 도킹 회전 명령의 응답이 부족 | 도킹 회전 명령 하한 0.1 rad/s, 방향 정렬 후 저속 후진, 정렬 진입/이탈 히스테리시스 적용 |
| 허용 범위 경계에서 도킹 완료를 선언하면 이후 잔류 움직임에 여유가 작음 | 외부 시험 허용치는 유지하고 내부 진입 기준을 더 엄격하게 적용 |

중간 `actual_ports_v2`·`final_ports_replay`는 각 3회 도킹에 성공했지만, `final_ports_gui`에서 방향 정렬 진동이 재발했다. 이후 `pose_handoff_round1`은 tool3·tool5 2회 도킹 후 복귀 중 `FollowPath` 응답 대기 초과로 실패했다. 이 실패 결과도 증거에 함께 보존하며 성공 회차 집계에 포함하지 않는다.

Oscillation 시간 초기화 후보와 필터 우회는 최종 설정에 넣지 않았다. 개별 후보 실패/무효 기록은 기존 로그에 보존했다. 원인을 엔진의 특정 내부 결함 하나로 확정하거나 이 프로필을 최적 설정이라고 주장하지 않는다.

## 최종 빈 로봇 프로필

[당시 실행 설정](evidence/empty_robot_stability_20261213/executed_smoke_profile.json)에 작업점·Nav2·Isaac·도킹 값을 함께 저장한다. 기존 설정의 기본값은 보존하고 이 시험에서 명시적으로 선택한다.

| 항목 | 값/의미 |
| --- | --- |
| 속도 상한 | 선속도 0.2 m/s, 각속도 0.4 rad/s |
| 정상 명령 가속도 | 선형 0.3 m/s², 각 0.8 rad/s² |
| 정상 명령 jerk | 선형 1.2 m/s³, 각 3.2 rad/s³. 빈 로봇 시뮬레이션용 가정/튜닝값 |
| DWB | 기존 DWB 유지, 각속도 샘플 25개로 0 포함, 예측 5초, 근접 회전 평가 0.5초 |
| 충돌 평가 | 기존 BaseObstacle에 전체 비대칭 외곽용 ObstacleFootprint 추가 |
| 접근 인계 | 위치 반경 80 mm, yaw π. 최종 도킹 완료 판정과 별도 |
| BT Action 응답 대기 | 500 ms. 센서/명령 freshness 기준과 별개 |
| 도킹 | 정렬 후 후진, 최대 0.04 m/s. 최종 방향도 별도 정렬 |
| 내부 완료 진입 | 위치 15 mm, 방향 0.025 rad, 선속도 0.005 m/s, 각속도 0.01 rad/s 이하를 연속 1초 |
| 기존 정차 유지 허용치 | 위치 25 mm, 방향 0.04 rad, 선속도 0.015 m/s, 각속도 0.025 rad/s. 허용치 확대 없음 |
| 시험 영역·시간 | 중심 bounds `[-2.8,4.0,-0.6,16.0]`, sim timeout 360초. 기존 짧은 시험보다 약 29 m로 길어졌으므로 별도 설정 |

`ramp_time_s=0.25`는 설명용 `가속도/jerk` 비율이다. 실제 필터에는 각각의 속도·가속도·jerk 값을 전달하며 별도 ramp 알고리즘을 추가하지 않았다.

명령 상한과 실측 차체 가속도/충격 보장은 다르다. 이상/단절 시 즉시 0 요청하는 기존 동작은 편안한 정상 정지와 구분한다. 적재 로봇이나 실제 팔 작업용 설정으로 자동 승계하지 않는다.

## 반복 실행 결과

| 회차 | 결과 | 도킹 | 물리 궤적 거리 |
| --- | --- | --- | --- |
| `pose_handoff_round2` | COMPLETE | tool3·tool5·tool3 3회 | 29.058 m |
| `pose_handoff_round3` | COMPLETE | 같은 3회, 동일 설정·headless·접촉 기록 | 29.055 m |

6회 정차 유지 구간의 최대 위치 오차 **13.99 mm**, 방향 오차 **0.00635 rad (0.364°)**, 대기 시작 대비 최대 이동 **0.505 mm**였다. 이는 빈 로봇 GT 관측이며 FOUP 적재 ±2 mm 성능이 아니다.

최종 왕복 회차:

| 구간 | Nav2 접근 경과 | 도킹 경과 | 정차 유지 최대 위치 오차 |
| --- | --- | --- | --- |
| pickup_LST10_LP0 (leg 0) | 40.68 s | 27.22 s | 13.05 mm |
| tool5 IO1 (당시 ID `stocker_IO1`, leg 1) | 63.57 s | 26.93 s | 13.99 mm |
| pickup_LST10_LP0 (leg 2) | 62.05 s | 27.70 s | 13.11 mm |

접근 경과에는 회전·접근 단계 내 대기가 포함된다. 모의 팔 2초 시간은 AMR 주행/도킹 합산에서 제외한다. 실제 팔 시간 측정과 중복 집계하지 않는다.

- 실제 자세는 연속 이동했고 샘플 간 최대 이동 약 0.0204 m. 바퀴 명령만 적용한다.
- 두 회차 모두 주행 경로·실제 위치가 시험 영역 안에 있고 정차 유지가 기준 안에 있었다. 관측 궤적의 전체 외곽을 첨부 정적 지도에 투영한 점유 겹침 검사도 0건이었다. 이는 동적 장애물 센서 검증을 뜻하지 않는다.
- 최종 왕복에서 바닥 이외의 접촉 반력 기록 0건, Isaac `[Error]` 0건.
- 120 Hz 실제 명령 기록으로 정상 가속도/jerk 상한을 독립 계산해 확인했다. 이상 정지 구간은 정상 jerk 보장과 구분한다.
- 런타임 파라미터 조회로 local costmap 0.05 m/rolling, DWB 예측 5.0초/근접 0.5초와 속도·가속도 한계를 확인했다.
- 실제 토픽은 Twist이며 Nav2가 `cmd_vel_nav`, 실행기가 유일한 `cmd_vel` 발행자다. Bridge가 유일한 `/clock`·odom 발행자다. 새 velocity smoother 노드를 추가하지 않았다.

## 취소·리셋 점검

- 별도 domain에서 진행 중인 **Nav2 목표**를 취소했다. 취소가 수락되고 기존 실행기는 `nav_result_5`로 FAULT/0 명령 처리했다. 완료 이벤트를 보고하지 않았고 최종 SDK 평면 속도 약 0.000464 m/s, 각속도 약 0.000174 rad/s로 정지했다. 관제용 취소 API를 새로 구현한 것이 아니다.
- 명령 제한 값이 같은 중간 프로필로 실제 Stop→Play/reset을 발생시켰다(접근 yaw π·BT 응답 대기 조정 전, 주행 목표 판정 변경과 독립적인 검사). 제한기 초기화, epoch 증가, 이전·늦은 명령 차단 및 0 명령 179회가 통과했다. 기존과 같이 외부 세션은 새로 실행해야 하며 자동 재개하지 않는다.
- 기존 safety 검사 6개와 MotionLimiter 검사 6개가 통과했다.

## 코드에서 유지/변경한 부분

| 파일 | 변경 |
| --- | --- |
| `tests/navigation_base.py` | 기존 Task/Controller/main 유지. 선택형 명령 프로필, 120 Hz 명령 기록, 관찰용 카메라, 긴 시험의 wall budget만 추가 |
| `tests/nav_profile/navigation.launch.py` | 기존 NavFn A*/DWB 유지. 선택형 controller/local costmap/외곽 평가·접근점 위치 판정·BT 응답 대기 설정 |
| `tests/nav_profile/executor.py` | AMR 도킹의 후진·정렬·최소 회전·내부 진입 기준과 wall watchdog 설정. 기존 모의 팔/출발 허가 블록은 바이트 보존 |
| `tests/run_navigation_trial.py` | 단일 JSON 프로필 선택·동결, 자신의 프로세스만 정리. 기존 실행기 1개·TF 준비 확인 유지 |
| `tests/trace_navigation.py`, `tests/verify_empty_trial.py` | 읽기 전용 경로 기록과 결과/실제 정차·접촉·명령 상한 감사 |
| `scripts/motion_limiter.py`, `scripts/navigation_bridge.py`, 원본 robot.json/USD/지도 | 변경하지 않음 |
| `app/`, `src/manipulation/`, 팔·그리퍼 제어·관제·배차 | 변경하지 않음 |

## 재실행

현재 검증 worktree:
`/home/rokey/.codex/worktrees/amr-play-init/FAB-Backup-Runner`

저장소 루트에서 새 출력 폴더를 지정한다. 같은 경로는 덮어쓰지 않는다. 설치 경로는 확인된 `/home/rokey/isaacsim`, `/opt/ros/jazzy`를 사용한다.

```bash
python3 -B isaacpjt/amr_arm/tests/run_navigation_trial.py \
  --trial-profile isaacpjt/amr_arm/docs/evidence/empty_robot_stability_20261213/executed_smoke_profile.json \
  --gui --contacts --domain-id 186 --output /tmp/fab-empty-ports-run1
python3 -B isaacpjt/amr_arm/tests/verify_empty_trial.py /tmp/fab-empty-ports-run1
```

현재 시험은 프로세스별 FastDDS/localhost domain을 사용한다. 다중 PC 관제 통신 검증은 별도다. 실제 팔·관제 프로세스는 이 명령에서 실행하지 않는다. USD를 단독으로 열어 PLAY하는 것은 이 Nav2 목표 실행 명령과 다르다.

## 증거

대표 결과는 [evidence/empty_robot_stability_20261213/](evidence/empty_robot_stability_20261213/)에 둔다. 원시 데이터·실패 후보·실행 시점 source snapshot은 `Cobot3/foup_digital_twin/reports/amr_stabilize_20261213/`에 보존한다. 이전 12/12 실패 기록도 유지했다.

![실제 이동 궤적: 정답 좌표 기반](evidence/empty_robot_stability_20261213/empty_robot_route.png)

[픽업 도킹 화면](evidence/empty_robot_stability_20261213/pickup_docked.png) · [tool5 IO1(공정 장비) 도킹 화면](evidence/empty_robot_stability_20261213/stocker_docked.png)

설정 의미는 [Jazzy DWB 파라미터](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/controller_plugins/dwb_controller/dwb_params/kinematic/)와 [StandardTrajectoryGenerator](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/controller_plugins/dwb_controller/dwb_plugins/standard_traj_generator/), 실제 설치 메시지·런타임 조회를 대조했다. BT 응답 대기는 [Jazzy BT Navigator](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/configuring_bt_navigator/)와 설치된 헤더에서 ms 단위를 확인했다. 문서 설명을 실행 성공 증거로 대신하지 않았다.
