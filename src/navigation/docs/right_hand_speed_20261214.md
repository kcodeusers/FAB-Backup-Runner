# 중앙 통로 교행 속도 개선·재시험 — 2026-12-14

## 결과

동일 팹/로봇/지도/초기 위치/목표/외곽/간격 설정으로 두 대가 실제 LiDAR로 감지·교행한 뒤 각 원래 목표에 도착·도킹했다. 두 대 완료 후20sim초 관측을 마쳤다. Isaac은 headless로 실행했다. 빈 로봇, GT 자체 위치 주행이며 센서 기반 위치 추정/실물 시험/적재 안정성 결과가 아니다.

|측정|기존 최종 시험|이번 최종 시험|
|---|---:|---:|
|교행 순간 A 실제 속도|0.149m/s|0.424m/s|
|교행 순간 B 실제 속도|0.166m/s|0.500m/s|
|전체 실제 부품 투영 최소 간격(20Hz)|1.860m|1.375m|
|amr_01 명령→도킹(sim초)|112.00|89.10 (20.4% 단축)|
|amr_02 명령→도킹(sim초)|112.20|84.20 (25.0% 단축)|
|A 도킹 오차|11.45mm|11.41mm|
|B 도킹 오차|10.97mm|11.19mm|
|바닥·자기 접촉을 제외한 접촉 보고|0|0|

간격 측정은 전체 부품의 수평 투영 외곽이다. 최소 간격은 기존과 숫자가 동일하지 않으며, 유지한 안전 설정과 실제 관측 간격을 구분한다. authored 전체 외곽1.811×0.768m, Nav2 padding0.3m/로봇, inflation0.9m/K4, 센서 관측·지도 반영·기존 제동 검사를 축소하지 않았다. 1.5m/s는 설계 상한으로 유지했으며 이번 결과를1.5m/s 교행 성공으로 보고하지 않는다. 감속·정차 값은 제안/시험 설정이며 실물 안전 인증값이 아니다.

## 느렸던 원인과 최소 조정

1. 기존 AVOIDING은 목표 종료까지0.2m/s로 고정됐다. 기존42~46sim초 로그의 두 로봇160개 상태 샘플 모두 상한0.2였다. 이 구간 Nav2 요청 평균도 A0.150/B0.166m/s였다.
2. 감속 문턱 거리는 회피 중에도 순항1.5m/s 기준으로 약5.7m였다. 회피의 실제 허용 상한에 맞는 기존 stopping_bound 계산을 사용하게 했다. 실측 속도와 요청 속도를 모두 검사하는 독립 DockObstacleGuard는 그대로다.
3. 상한만0.5로 바꾼 후보도 교행 순간0.169/0.169m/s였다. 약1.811m 짧은 임시 경유 구간에5초 DWB 예측이 겹쳐 종점 접근 감속이 남았다. 기존 DWB/RotationShim과 critic은 그대로 두고 시험 프로필 sim_time만5→2초로 비교했다. [Jazzy 공식 구현](https://api.nav2.org/nav2-jazzy/html/standard__traj__generator_8cpp_source.html)은 sim_time을 궤적 예측 시간으로 사용한다. 단일 원인 추정만으로 성공을 판정하지 않고 실제 최종 주행으로 확인했다.

새 선택값 avoidance_cruise_mps=0.5는 빈 직선 회피 구간 상한이다. 기존 near_obstacle_mps=0.2, turn_linear_mps=0.2, 최종 도킹0.04, 선속도 상한1.5m/s·회전 상한40°/s 및 가감속/jerk는 그대로다. 새 필드를 생략하면 기존0.2 회피 상한을 사용한다. 중재기의 phase는 유지하며 새로운 planner/실행기/명령 발행자는 추가하지 않았다.

## 대기와 미검증 범위

이번 실제 연속 NAV 정차 최대는 A13.93/B1.88sim초였다. A는 기존 planner가 원래 목표까지 NO_VALID_PATH를 반환해 기존 Wait를 반복했고, 기존 WAIT_REPLAN의 실측 정지+새 유효 계획 조건을 충족한 뒤 오른쪽 회피를 시작했다. 따라서 교행 속도 개선을 장기 대기까지 모두 해결한 것으로 확대하지 않는다. 대기점/예약/우선권/교착 해소 정책을 새로 도입하거나 안전 정지·새 계획 확인을 생략하지 않았다. 로그만으로 모든 NO_VALID_PATH의 세부 원인을 확정하지 않는다.

정면 교행 하나의 최종 실행 결과다. 협소한 모든 통로, 오른쪽이 막힌 조건의 새 속도 재시험, 적재 조건, AMCL, 실제 AMR 동일 물성, GUI 크래시 수정은 이번 검증에 포함하지 않는다. 최종 실행과 별개로1회 startup DDS/Nav2 활성화 실패가 있었으며 주행 전 실패로 보존했다. 상한만 변경한 중간 비교는 교행 분석 후 의도적으로 종료해 도킹 통과로 집계하지 않았다.

## 화면·재현

![실제 팹 물리 궤적·속도](evidence/right_hand_speed_20261214/pair_trajectory_speed.png)

![실제 팹 완료 뷰포트](evidence/right_hand_speed_20261214/phase_4_COMPLETE_95.48.png)

뷰포트 이미지는 실제 물리 실행의 표시용 캡처이며 카메라 센서·CV 입력이 아니다. 경로 누적선의 교차는 같은 시각의 충돌과 구분한다.

```bash
python3 -B src/navigation/tests/run_navigation_trial.py \
 --trial-profile src/navigation/tests/config/lidar_two_central_right_hand_speed.json \
 --output /tmp/fab_right_speed_new --contacts --domain-id 181 \
 --physics-candidate cylinder_mesh_d500
```

## 변경·검증·보존

- tests/nav_profile/navigation_speed_guard.py: 선택적 회피 직선 상한과 해당 상한 기준 감속 거리. 기존 단일 cmd_vel 중재/물리 제동 검사 보존.
- tests/integration/test_navigation_speed_guard.py: 새 상한 검증/가까운 장애물·회전·목표 감속/기존 정지/내부 목표 전환5개 경계 추가.
- tests/config/lidar_two_central_right_hand_speed.json: 위 최종 시험 재현용 새 프로필. 기존 교행/차단/다른 분기 프로필은 유지.
- docs/right_hand_speed_20261214.md 및 evidence: 결과와 핵심 증거.

자동 검사53개 통과: 속도13, 오른쪽 경계17, 기존 navigation22, 도킹1. 마지막 도킹 검사 최초 실행은 sandbox의 DDS 소켓 제한으로 실패해 격리 domain178에서 네트워크 허용 재실행 후 통과했다.

팔·관제·카메라 로직/로봇USD/지도/Isaac Task·Controller·메인/외부 실행기·ActionClient/planner 알고리즘은 수정하지 않았다. 기존 변경사항과 이전 결과를 보존했다. commit/push/PR/merge/rebase/stash는 하지 않았다.

전체 원본 로그: /home/rokey/Codex/Cobot3/foup_digital_twin/reports/right_hand_speed_20261214/. 최종 실제 실행: right_speed05_horizon2/. baseline_speed_cause.json, final_profile_delta.json, quality_measurements.json, pair_measurements.json, recorded_peer_costmap_proof.json, final_audit.json에 근거를 남긴다.
