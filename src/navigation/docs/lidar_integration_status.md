# AMR LiDAR 통합 상태 — 2026-12-14

## 2026-12-14 긴 후진·장기 위치 드리프트 후속

선택 후보는 `tests/config/lidar_two_right90_rotation_hold_candidate.json`이다. 같은 R90 시작/접근/도킹 좌표의 실제 FABMOVER 두 대·fab_practice_sector.usd에서 실제 LiDAR 상호 장애물 반영 → 원래 목표 → 도킹을 확인하고, 두 대 완료 후120sim s를 추가 관찰했다. 카메라 영상·팔·관제 구현과 원본 에셋·지도를 보존했다. 빈 로봇·기존 cylinder_mesh_d500 접촉 후보·명령.2m/s·GT 위치 공급 조건이다.

기존 DWB 앞에 설치된 Nav2 RotationShim을 같은 controller_server/FollowPath에 선택적으로 연결했다. .25rad에서 경로 방향 회전을 시작해.10rad 이내에서 기존 DWB에 인계한다. .75m 경로 샘플·요청.2rad/s·가속.8rad/s²·2초 외곽 충돌 예측, 회전이 막히면 기존 제한적 후진을 사용한다. NavFn A*/DWB/외부 executor/safety/MotionLimiter·단일 명령 경로·기존 NoProgress/timeout을 유지했다. 단순 후진 벌점만 주는 비교는 B 정체를 유발해 최종에는 PreferForward를 비활성화했다. BaseObstacle.2/ObstacleFootprint1.0을 유지하고 실측 간격 변동을 반영해 padding.50m/inflation2.0m의 시험 후보를 사용했다. 다른 시나리오 공통 운영값으로 확정하지 않았다.

`WheelAngleHold`는 두 바퀴의 실제 시뮬레이터 관절각을 정차 기준으로 잡아 기존 속도 구동에 작은 보정을 더한다. gain4/s·요청.002m/s/.004rad/s 상한과 기존 MotionLimiter를 사용한다. 차체/관절 좌표 덮어쓰기·drive gain/토크/질량/마찰 변경은 없다. 신선한0명령의 DOCKING 대기와 ARM_HOLD/WAIT, 명시 COMPLETE에서만 허용한다. 움직임 명령·FAULT·주행 timeout·리셋에서는 보정을 해제한다. Task 관측→Controller 계산→main 단일 apply_action 구조, 기존 상태/Bool 종료 메시지를 사용하고 새 운반 실행기/제어 publisher를 추가하지 않았다.

처음20Hz 완료 판정이120Hz의 순간속도 초과를 놓친 것이 확인돼, DOCKING 0명령 대기에서도 보정을 켜고 dwell을2초로 늘렸다. 선택 시험은 양쪽 도킹 직전1초의120Hz 독립15mm/.025rad/.005m/s/.01rad/s 판정을 통과했다. 진입12mm는 이 평가에3mm 여유를 둔 더 엄격한 시험 제안이며 팔 TCP 합의값이 아니다.

최종 `clearance_hold_run1`의 NAV 후진 요청/실제 후진 시간은 양쪽0이었다. 완료 후120.008/163.908sim s의 최대 누적 위치 이동은 A0.405/B0.103mm, 최대 목표 오차는11.624/8.587mm로15mm 위치 제안 안에 유지됐다. 전체 형상20Hz 보수 수평 투영 최소.885683m, 고정 외곽120Hz 비교.765656m, peer/비바닥·비자기 접촉 보고0이다. 새 스캔4개20Hz(sim), 실제 local/global peer marking, 장면clock1/최종cmd_vel 최대 로봇별1을 원시 기록으로 확인했다.

**장기 모든 순간의 속도 판정은 A가 미통과다.** A의 최대 선속도.006469m/s/각속도.010442rad/s, .005/.01 초과 표본은10개/4개였다. B는 해당 전체 구간 속도 기준도 통과했다. 위치 누적 밀림 개선 및 도킹 직전1초 통과와, 장기 모든 순간 속도 통과를 구분한다. 이 결과를 완전 정차·실제 팔 작업·하드웨어 위치 추정·적재 안정성으로 확대하지 않는다.

22개 단위/안전 회귀 검사와 소스/에셋 보존 검사를 수행했다. 과거 비교 설정은 이번 작업에서 새로 만든 것만 로컬 `config_history`로 옮겼고 기존 사용자 설정·실행 기록은 보존했다. commit/push/PR/merge는 하지 않았다.

상세 보고서·실제 Isaac/RViz·물리 궤적·위치 비교·bag·소스 snapshot:
`/home/rokey/Codex/Cobot3/foup_digital_twin/reports/right90_parking_forward_20261213/우측90도_긴후진_장기정차_개선_검증.md`.

아래는 이번 후속 수정 전 이력이다.

## 우측 90° 정체 수정·반복 재시험

기존 실패는 두 층이었다. 전진 전용 조건의 NoProgress와 별개로, 기존 후진 비교는 A가 접근점 도착 후 도킹 중420초 wall 제한에 걸렸다. 시간만 확장한 이번 비교에서도 B가 접근점15.4cm 앞에서 NoProgress로 끝나 시간 문제만으로 설명되지 않았다. 원래 목표의 local/global 셀은 lethal이 아니며 global 경로는 계속 목표까지 이어졌다.

기존 DWB `GoalDist.scale`만20→100으로 조정한 별도 `lidar_two_right90_goal_candidate.json`을 만들었다. 기존 제한적 후진(-.05m/s), 전체 외곽/footprint critic/padding.30m, A*/DWB, Wait208, 접근 반경.10m와 최종 도킹15mm 판정은 유지했다. 시험 envelope는 sim300s/wall1000s이며 기존 드라이버 timeout과 progress checker는 변경하지 않았다. 카메라·팔·관제 구현과 기존 실행 코드는 수정하지 않았다.

실제 FABMOVER 두 대·fab_practice_sector.usd·기존 접촉 후보·빈 로봇·GT 위치 공급·명령 상한.2m/s 조건에서 같은 설정2회 모두 **실제 LiDAR 상호 감지/활성 local·global costmap 반영 → 원래 목표 → 도킹**을 완료했다. 로봇/설비 접촉 보고0. 동적 전체형상20Hz 보수 수평 투영 최소 간격1.023/1.009m, 고정 외곽120Hz 비교.832/.813m였다. /clock 하나, 최종cmd_vel은 로봇별 하나, 전후4센서 새 스캔20Hz(sim)을 확인했다. wall20Hz·AMCL·적재 안정성 검증이 아니다.

도킹 직전1초의120Hz 독립 판정은 두 시행의 양쪽 모두 통과했다. 두 번째 시행 최대 위치오차 A13.913/B11.528mm, 완료 시각의 상태 오차14.640/10.462mm였다. 첫 시행 A는 모의 대기 후15.635mm로 추가 드리프트가 있었다. 먼저 완료된 B를 장면에 남긴 약119/110sim s 동안 최종 물리 위치 오차가30.243/25.523mm까지 누적됐다. **장기 정차 위치 유지와 긴 후진(약125sim s)은 미해결**이며 교차 완료/도킹 entry 통과와 구분한다. 새로운 정차 보정·양보 정책이나 에셋 물리 변경은 하지 않았다.

시간만 늘린 `lidar_two_right90_completion_candidate.json`은 실패 비교 이력이다. 기존 우측 교차 프로필과 원시 기록은 보존하고 재시험에는 새 goal 후보를 명시한다. 기존14개 단위/회귀 검사·Python28개 AST·공백 검사 통과. commit/push/PR/merge 없음.

최신 상세 보고서·실제 Isaac/RViz 화면·rosbag·소스/프로필 snapshot·측정:
`/home/rokey/Codex/Cobot3/foup_digital_twin/reports/right90_fix_20261213/우측90도_교차_수정_재시험_결과.md`.

아래 결과는 이번 우측 교차 수정 전 이력이다.

## 후속 실제 주행 시험 결과

카메라 송수신 없이 현재 FABMOVER·실제 팹에서 검증했다. 빈 로봇, 명령 상한0.2m/s, 기존 cylinder_mesh_d500 접촉 후보, 시뮬레이터 GT 위치 공급 조건이다. 팔·관제 구현과 원본 에셋·지도·기존 외부 실행기를 보존했다.

| 조건 | 후속 판정 |
|---|---|
| 실제 속도≥.18m/s를1초 유지한 뒤 상자 출현 | 회피→원래 목표→도킹 완료. 실제 출현 속도.19958m/s, 최종 오차8.27mm, fixture contact0 |
| 기존 tool3→s1 실제 포트 | tool3 접근 자세에 초기 배치, 실제 후진 도킹·이탈·s1 이동·도킹 완료. 모의 정차 후 오차13.06/14.31mm, 장비 접촉 보고0, 두 포트 물리 정차판정 통과 |
| 두 대 사선 접근 | 양쪽 원래 목표·도킹 완료, peer contact0. B가 합류점에 정차하는 부분 변형 |
| 두 대 정면 접근 | 접근 반경10cm 비교에서 양쪽 목표·도킹 완료, peer contact0 |
| 두 대 좌90° | NO_VALID_PATH208 한정 Wait 후 양쪽 목표·도킹 완료. B Wait6회, peer contact0 |
| 두 대 우90° | Wait 뒤에도 두 대 NoProgress. 기본 조건 안정화 미완료 |
| 우90° DWB 저속 후진 비교 | 한 대 완료, 다른 한 대는 접근 도착 후 도킹 중420초 wall 시험 제한으로 종료. 두 대 도킹 통과로 집계하지 않음 |

최초 단일 도킹의20Hz 정차 gate와120Hz 물리 표본에 차이가 있어 후속 gate를 선속도.003m/s·각속도.005rad/s로 보수적으로 비교했다. 독립 판정은 마지막1초 물리 표본을 기존 제안15mm/.025rad/.005m/s/.01rad/s와 대조한다. 팔 작업 허용 범위로 합의된 값이 아니다.

접근 반경은 사선8cm·정면/좌교차10cm·실제 포트 최종 비교15cm로 다르다. 실제 s1은10cm 반경 밖 약10.9cm에서 정체해 지도 한 셀15cm의 coarse handoff로 비교했고, 원래 작업점 좌표와 최종 도킹15mm 기준은 유지했다. 한 가지 공통 설정으로 모든 조건을 통과했다고 해석하지 않는다.

`wait_for_nav2.py`는 모든 기존 서버의 ACTIVE 상태를 읽기 확인한 후 시험 목표를 시작한다. 선택적 `normal_planner_wait`는 설치된 Nav2 Wait만 활성화하고208일 때만1초·최대20회 같은 목표를 재계획한다. 원본 navigation.xml 및 A*/DWB/외부 executor는 유지한다. TF/센서 오류·controller 실패는 이 분기로 재시도하지 않는다. D02/D03/D07 보류 범위의 정책은 추가하지 않았다.

Wait 옵션에서 Nav2 내부 cmd_vel_nav 발행자는 controller/behavior 두 개일 수 있다. 실제 기록에서 장면/clock은 하나, 로봇별 최종cmd_vel은 기존 실행기 하나였다. Docking은 기존 Nav2 action 종료 장벽 뒤에만 실행한다.

실제 포트 시작은 PLAY 전 tool3 접근 위치 배치여서 첫 Nav2 접근 leg는0거리다. 이후 약10.978m의 실제 관측 이동·도킹을 수행했다. 원점 출발·실제 FOUP 파지/적재·적재 안정성·AMCL 검증이 아니다. LiDAR는20Hz(sim)이지만 wall rate는 별도이며 실제 포트 측정창에서는약10.72Hz였다. 설계 직선1.5m/s·긴급 직진 제동거리·O90·연속M45·전체 GUI Stop→Play는 미검증이다.

14개 단위/회귀 검사, Python28개 AST 및 diff 공백 검사를 통과했다. commit/push/PR/merge는 하지 않았다. 최신 상세 결과·실제 화면·소스/프로필 snapshot·rosbag·측정 JSON:
`/home/rokey/Codex/Cobot3/foup_digital_twin/reports/lidar_only_followup_20261213/LiDAR_전용_팹_후속시험_결과.md`.

아래 내용은 후속 시험 전 이력이다.

사용자 담당은 AMR 작업 경로·주행·도킹·위치 추적이다. **카메라 영상·AI CV는 제외한다.** 원본 로봇의 카메라 prim/config와 기존 AI CV 코드는 보존했다. 이번에 추가했던 CameraStreams/영상 구독 및 카메라 시험 프로필은 AMR 변경에서 제거했다. 과거 시험은 아래 로컬 증거 폴더에만 이력으로 보존했다. 화면 확인용 Isaac viewport는 AI CV 입력이 아니다.

## 구조

기존 Isaac L6 Task(장면·초기화·관측) → Controller(기존 속도 제한과 바퀴 명령) → main loop(apply_action)를 유지한다. 외부 Nav2·기존 ActionClient 실행기는 별도 프로세스다. 새로운 운반 실행기나 배차/팔 제어를 추가하지 않았다.

- Native RTX 앞/뒤 LiDAR → `scripts/native_scan_adapter.py` 실제 GMO 완료 스캔 조립 → `/amr_0N/lidar_front|rear/scan`(LaserScan, sensor QoS) → 기존 Nav2 local/global 활성 ObstacleLayer.
- NavFn A*(`use_astar=True`)와 DWB를 유지한다. `/amr_0N/cmd_vel_nav` → 기존 실행기의 주행/도킹 배타 중재 → `/amr_0N/cmd_vel`(Twist) → Bridge → Controller → 바퀴. 최종 publisher는 로봇별 하나.
- 기존 primary Bridge만 `/clock` 발행. secondary `publish_clock=False`. `map→amr_0N/odom→amr_0N/base_link→센서` 분리. 현재 odom/TF는 **시뮬레이터 GT**이며 AMCL 검증이 아니다.
- PeerRobotIO는 같은 main의 로봇별 I/O 어댑터다. 목표 결정·배차·교착 해소를 하지 않는다. 런타임 외곽과 peer GT는 평가용이며 장애물 입력으로 발행하지 않는다.

## 실행 결과와 제한

실제 `fab_practice_sector.usd`와 현재 FABMOVER, 기존 opt-in `cylinder_mesh_d500` 익명 접촉 후보, 빈 로봇, 명령 최대0.2m/s 조건이다. 원본 USD/지도는 수정하지 않았다. 합성 시험 목표이며 tool3↔s1 포트나 실제 FOUP 파지/적재 재검증이 아니다. 팔·관제는 기존 mock만 사용한다.

| 시행 | 결과 |
|---|---|
| 40 LiDAR 전용 정지 회귀 | 카메라 송수신 제거 후 Isaac exit0. 2~7sim s 동안 전후 각각100새스캔,20Hz(sim), 약12.086Hz(wall), 지정8박스100/100정합 |
| 25 정상 장애물 | 실제 장애물 marking/우회→원래 목표→도킹,contact0. 최종오차8.40mm, 보수 외곽 최소간격12.08mm로 여유 부족 |
| 28 두 대 정지 | 4개 실제 스캔20Hz(sim), 실제 ray로 상호 감지, 양쪽 global costmap의 원본 free영역에 새 lethal 셀 확인 |
| 29 정면 | 두 대 정지 뒤 NoProgress,contact0. 양쪽 목표 도착 실패 |
| 30/31/33 좌우90° | 양쪽 도착·도킹/contact0. 33번 실제 전체형상 보수 투영 최소약.122m로 제안.60m 미충족 |
| 32/34 사선 | 도착했어도 트레이·기둥 등 접촉이 있어 회피 실패 |
| 35 사선 비용 비교 | DWB BaseObstacle.2/ObstacleFootprint1.0, 두 대 도착·도킹/contact0. 실제 형상 투영 최소1.224m. B가 합류점에서 멈추는 부분 변형으로 연속 합류 전체 검증 아님 |

프로필의 `ObstacleFootprint.scale`을 launch가 .02로 덮던 결함을 수정했다. 35번은 기존 DWB 파라미터 비교다. 이 설정의 모든 시나리오 공통 회귀는 미완료다. .05/.30m padding·inflation·7m obstacle range·도킹 entry15mm 등은 시험 제안값이며 팀의 운영/팔 TCP 계약으로 확정하지 않았다.

직선 설계1.5m/s는 유지했으나 실제 고속 제동·전체 지연·회피는 미검증이다. 현재 주행은 GT 위치 공급이며 LiDAR 기반 위치 추정 성능으로 보고하지 않는다. 2D 센서 위쪽 장애물, 적재물, MotionBVH/주행 ray deskew, 연속 합류, O90 배치, 센서·peer 포함 Stop→Play 전체 회귀도 남아 있다. 문서 O90 원안은 제안 padding을 적용한 시작 외곽이 정적 지도 occupied cell과 겹쳐 그대로 생성하지 않았다.

D02 예약/시간창, D03 점유·양보·퇴피·교착 정책, D07 신규 센서 이상 판정·복구/주입은 구현하지 않았다. 기존 watchdog/NoProgress/정지 처리는 유지했다. 실제 도착·도킹과 mock 팔 완료를 실제 파지/적재 완료로 합산하지 않는다.

## 재현

기존 output 폴더는 덮어쓰지 않는다. 외부 ROS는 `/opt/ros/jazzy`이며 다른 overlay를 섞지 않는다. 실제 실행 경로는 launcher의 process/source snapshot에 기록된다.

```bash
python3 -B src/navigation/tests/run_navigation_trial.py \
  --output /tmp/fab_lidar_only_new --domain-id 101 --gui \
  --trial-profile src/navigation/tests/config/lidar_range_calibration.json
python3 -B src/navigation/tests/run_navigation_trial.py \
  --output /tmp/fab_lidar_merge_new --domain-id 102 --gui --contacts \
  --trial-profile src/navigation/tests/config/lidar_two_merge45_footprint_trial.json
source /opt/ros/jazzy/setup.bash
ROS_LOG_DIR=/tmp/cobot_lidar_unittest_logs python3 -B -m unittest discover \
  -s src/navigation/tests -p 'test_*.py'
```

12개 단위/회귀 테스트와 diff 공백 검사를 통과했다. 초기40번은 정지 센서 회귀였고, 후속 실제 주행 결과는 문서 위쪽의 후속 시험 표를 기준으로 한다. commit/push/PR/merge는 하지 않았다.

로컬 상세 보고서·실제 Isaac/RViz 화면·rosbag·소스 snapshot·계측:
`/home/rokey/Codex/Cobot3/foup_digital_twin/reports/lidar_integration_20261213/LiDAR_통합_재개시험_결과.md`.
`final_scope_and_preservation.json`은 원본 에셋/지도/실행기 보존과 현재 변경 목록을 기록한다.
