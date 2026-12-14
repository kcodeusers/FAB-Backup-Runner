# LiDAR 오른쪽 우선 회피 수정·중앙 통로 재시험 — 2026-12-14

최종 코드로 두 대가 각자 진행 방향 기준 오른쪽으로 먼저 벌어진 뒤 교행하고, 원래 시험 목표에 복귀해 도킹했다. 오른쪽 진입에 고정 장애물을 둔 별도 시험에서도 막힌 로봇은 기존 Nav2 재계획을 사용했고 두 대 모두 도착·도킹했다. 각 시험은 마지막 도킹 이후20sim초 정차 관측까지 완료했다.

## 실제 구현과 보존 범위

- 기존 Isaac Task → Controller → main, 기존 외부 Nav2/Executor와 단일 ActionClient/최종 cmd_vel 발행 경로를 유지했다. 학습·새 planner·별도 주행 실행기를 만들지 않았다.
- 전후 실제 LaserScan과 자신의 TF로 후보 경로 중심의 유효 반환값을 확인하고, 실제 활성 raw costmap에서 전체 footprint+기존0.3m padding으로 좌우 후보를 검사한다. NaN이나 관측 부족을 빈 공간으로 바꾸지 않는다. 전체 외곽의 모든 부분을 직접 LiDAR로 관측했다는 인증은 아니다.
- 오른쪽이 유효하면 선택 당시 자신의 진행 방향을 기준으로 임시 진입/유지 경유점 두 개를 기존 Nav2에 순차 전달한다. 오른쪽이 막히거나 관측이 부족하면 기존 경로를 사용하며, 진행 중 오른쪽 경로가 막히면 원래 목표로 재계획한다. 새로운 통로 예약·우선 배차·양보/퇴피/교착 정책은 없다.
- 옆 이동량은 외곽 폭0.768m + 기존padding0.3m + 지도0.15m를 지역 격자0.05m로 바깥 반올림해 약1.25m로 계산했다. 진입2차체 길이(3.622m), 유지 구간 최대3차체 길이(5.433m), 목표 전2차체 여유를 둔다. 모두 이번 시험 설정이며 공용 통행 규칙이나 팔 작업 계약으로 확정하지 않는다.
- 각 중간 경유점 도달은 right_preference_waypoint_reached 이벤트다. 기존 station/job/command와 최종 접근·도킹 목표는 바뀌지 않고 NAVIGATING 상태를 유지한다. 원래 목표의 Nav2 성공과 실제 정차 확인을 거쳐야 amr_arrived_docked가 발생한다.
- 팔·그리퍼·FOUP 파지/적재·관제·카메라 로직과 원본 USD/지도/구동 물리값을 수정하지 않았다. 기존2초 모의 팔 대기/자동 출발 응답은 독립 시험 종료용으로만 사용했다. 실제 팔 작업·전체 운반 완료 결과가 아니다.

## 중단 후 고친 오류 경계

1. 원래 Action 취소 대기 중 오류로 종료됐을 때 오류를 삼키고 경유점으로 재지시하던 경계를 수정했다. 정상 취소/정상 성공의 terminal만 이어가며 다른 오류는 기존 FAULT 정지로 남긴다.
2. 경유점 오류를 모두 재계획 대상으로 취급하지 않는다. NO_VALID_PATH·점유·NO_VALID_CONTROL·progress/patience 같은 지정된 일반 경로 오류만 원래 목표로 복귀하고, TF·plugin/설정·timeout·요청하지 않은 취소는 기존 오류 정지로 처리한다. 오류 코드는 실제 설치된 Jazzy nav2_msgs Action 정의의 상수를 사용했다.
3. 일반 경로 오류로 복귀할 때도 바로 재출발하지 않는다. 기존 Action terminal과 실제 v/w 정차 유지0.6sim초를 모두 확인한 뒤 원래 목표를 재지시한다. 정상 중간 경유점 성공은 별도 작업 정차/팔 동작을 만들지 않는다.
4. 중단 전 Isaac의 X11 BadWindow와 종료 과정의 syntheticdata/graph 크래시는 주행 통과로 세지 않았다. 재개 시험은 같은 물리/RTX LiDAR를 창 없이 실행해 표시 문제를 분리했다. GUI 크래시의 근본 원인 수정·GUI 재통과를 완료했다고 보고하지 않는다.

## 같은 중앙 통로 조건

환경은 fab_practice_fabmover.usda가 참조하는 fab_practice_sector.usd, 로봇은 현재 작업트리의 FABMOVER 두 대다. 기존 익명 접촉 후보 cylinder_mesh_d500을 그대로 사용했으며 제조사 하드웨어 질량·토크·마찰·제동 동등성은 확정하지 않았다.

|로봇|Play 전 초기 배치|접근 목표|최종 시험 도킹 목표|
|---|---|---|---|
|amr_01|(0,0,+π/2)|(0,14.6,+π/2)|(0,14.8,+π/2)|
|amr_02|(0,15,-π/2)|(1,1,-π/2)|(1,0.8,-π/2)|

좌표는 map의 m/rad다. 중앙 통로 시험 작업점이며 tool3/s1 등 실제 장비 포트나 승인된 파지 TCP가 아니다. 초기 배치 이후 위치를 덮어쓰지 않고 실제 바퀴 구동/관측으로 주행했다.

기존 상한1.5m/s·40°/s, 가감속/jerk, NavFn A*+DWB/RotationShim, inflation0.9m/K4, padding0.3m, LiDAR 반영 거리 시험값12m, 지역 지도30×30m를 유지했다. 오른쪽 선택 이후 기존 AVOIDING의0.2m/s 제한을 유지한다. 오른쪽 통과 후 순항 복귀 최적화는 이번 변경에 포함하지 않았다.

오른쪽 장애물 시험은 (1.1,5.0,0.5)m에 기존 시험 기능의0.5×0.5×1.0m 고정 상자를 추가한 경우다. 원본 환경 레이어는 바꾸지 않았다.

## 최종 코드의 기본 조건 측정

|항목|amr_01|amr_02|
|---|---:|---:|
|실제 최대 이동 속도|0.8868m/s|0.8876m/s|
|실제 전체 이동 거리|15.2042m|14.8805m|
|장애물 없는 직선 접근+도킹 대비 추가 거리|0.4042m|0.6448m|
|NAV 중 최장 연속 실제 정차|1.7000s|1.6750s|
|NAV 중 최장 영속도 명령 구간(감속 포함)|4.8500s|4.9000s|
|도킹 전1초 최대 위치 오차|11.451130mm|10.965739mm|
|도킹 전1초 최대 방향 오차|0.005358rad|0.002175rad|
|도킹 전1초 최대 실제 속도|0.000717m/s|0.000598m/s|
|도킹 전1초 최대 실제 회전 속도|0.000400rad/s|0.000275rad/s|

실제 정차는 물리120Hz v<0.01m/s 및 |w|<0.025rad/s 구간이다. 영속도 명령 시간에는 움직이며 감속한 시간이 포함돼 실제 정차 시간과 같지 않다. 임시 경유점 근처에는 Nav2 감속이 있어 최단 시간/최소 우회 성능을 주장하지 않는다.

## 시험별 판정

|시험|오른쪽/복귀 동작|실제 부품 투영 최소 간격(20Hz)|비바닥 로봇·설비 접촉|최종 도킹|
|---|---|---:|---|
|재개 첫 기본 조건|amr_01:right, amr_02:right|1.8464m|0행|두 대 COMPLETE|
|오른쪽 고정 장애물|amr_01:fallback, amr_02:right|0.7077m|0행|두 대 COMPLETE|
|최종 코드 기본 조건 재확인|amr_01:right, amr_02:right|1.8598m|0행|두 대 COMPLETE|

전체 부품 투영은 실제 활성 USD 부품의 수평 볼록 경계이며 연속3D 메시/하드웨어 안전 인증은 아니다. 별도로120Hz 전체 외곽 직사각형 간격도 pair_measurements.json에 기록했다. 주행 중 피칭에 따른 뒤끝 수mm 투영 증가는 기존0.3m padding 안에 포함되는지 독립적으로 확인했다.

기본 조건 두 번 모두 오른쪽 경유점2개를 각각 완료하고 원래 목표에 복귀했다. 선택 후 교행 전에는 선택 당시 진행 방향 기준 오른쪽 편위가 양수였다(수치 잡음 제외). 누적 경로가 서로 지난 자리를 나중에 가로지르는 경우와 같은 시각에 로봇이 교차 접근하는 경우는 구분한다.

오른쪽 장애물 시험에서는 amr_01의 오른쪽 후보가 실제 지도 장애물과 겹쳐 기존 방식으로 진행했고 amr_02는 유효한 오른쪽 후보를 사용했다. 둘 다 최종 도킹했다. 실제 전체 부품 투영과 시험 상자 사이의 최소 간격은 각각0.4532/1.1706m였고 비바닥 접촉이 없었다. 이 시험은 마지막 일반 경로 오류 재지시 정차 보강 직전 버전이다. 해당 오류 분기는 발생하지 않았으며, 최종 버전은 기본 조건 물리 재시험과48개 소프트웨어 경계 검사로 확인했다. 각 실행의 external_source_hashes.json에 버전을 남겼다.

## 실제 LiDAR·TF·명령 경로 증거

- 실제 native LiDAR 반환값을 두 대 모두 발행했고, 원본 PGM에서 비어 있던 상대 로봇 위치에 활성 local/global costmap의 새 lethal 셀이 생성되는 것을 bag으로 확인했다. 설정 블록/RViz 표시만으로 통과시키지 않았다.
- 상대 GT는 recorded_peer_costmap_proof와 간격·교행 분류의 사후 평가에만 썼다. 제어의 장애물 입력은 실제 LiDAR다. 자신의 위치 제어는 기존 simulator_ground_truth 모드이며 AMCL 성능을 검증한 것이 아니다.
- 센서별 새 스캔 간격·수신 지연, 첫 상대 스캔→발행된 지도/정차 요청 관측, 실제 정차 거리/속도, 교행 순간 실제 속도는 sensor_timing_measurements.json 및 encounter_delay_braking.json에 기록했다. 발행된 지도 시각은 내부 갱신 지연의 관측 상한이고 DDS 수신 지연은 전체 센서→바퀴 지연이 아니다.
- 실제 성숙한 ROS 그래프에서 /clock1개, 각 로봇 최종 cmd_vel1개와 분리된 scan/joint_states를 확인했다. sensor QoS·TF·clock·Twist 타입과 기존 제한기/timeout은 그대로다.
- 센서는 전후20simHz 기준이다. 실제 wall 수신 Hz/RTF와 구분해 기록했으며 실시간20wallHz·두 대 동시1.5m/s 교행을 달성했다고 주장하지 않는다. 도킹 허용치는 기존 시험값이며 팔 담당자가 승인한 작업 범위가 아니다.


최종 실행의 구체적인 지연·제동 관측:

|항목|amr_01|amr_02|
|---|---:|---:|
|첫 상대 스캔→발행된 local map 관측|0.2167sim초|0.2167sim초|
|첫 상대 스캔→정차 요청|0.2333sim초|0.2333sim초|
|정차 요청 시 실제 속도|0.8323m/s|0.8296m/s|
|낮은 실제 속도까지 측정 경로 거리|1.6891m|1.6964m|
|DDS 발행 호출→probe 수신의 전체 최댓값|0.3100wall초|0.2078wall초|
|안정 구간7~11sim초 실제 수신 Hz|6.8059wallHz|6.8067wallHz|

센서별 주기는 대부분0.05sim초(20simHz)다. 수신 지연 p95는 약0.61~0.93ms였지만 위 최댓값의 지연도 관측돼 함께 남겼다. 두 로봇의 최댓값은 주행 실행기 시작 전 수신 구간에서 발생했다. timing_outlier_observations.json에 당시 시각·단계를 기록했다. 이 값들은 전체 센서→바퀴 반응 지연이나 실시간 보장값이 아니다. 측정 정차 거리는 약0.83m/s에서의 일반 장애물 정차이며1.5m/s 제동 시험으로 확대하지 않는다.

## 화면

![최종 실제 Isaac 팹 실행 뷰포트](evidence/right_hand_lidar_20261214/right_final_headless/run/phase_4_COMPLETE_118.43.png)

위 이미지는 최종 실제 실행에서 자동 저장된 COMPLETE 시점의 headless 뷰포트 화면이다. 카메라 센서 입력이 아니다.

![완료된 실제 시험의 RViz 기록 재생](evidence/right_hand_lidar_20261214/right_local_headless/rviz_recorded_replay.png)

RViz 이미지는 첫 성공한 실제 시험의 센서/TF/활성 지도/경로 기록을 별도 domain에서 재생한 화면이다. cmd_vel은 재생하지 않았고 추가 주행 시험이나 실시간 화면으로 표기하지 않는다.

![최종 물리 궤적과 속도](evidence/right_hand_lidar_20261214/right_final_headless/pair_trajectory_speed.png)

## 변경 파일·재현

- tests/nav_profile/executor.py: 기존 ActionClient 재사용, 오른쪽 경유점과 원래 목표 구분, 취소/오류/실제 정차 경계.
- tests/nav_profile/right_hand_preference.py: LiDAR/지도 좌우 후보와 오른쪽 유지/기존 경로 복귀. 중단 전 구현을 보존했다.
- tests/nav_profile/navigation_speed_guard.py: 기존 속도·제동 중재와 오른쪽 선택 연결. 중단 전 구현을 보존했다.
- tests/run_navigation_trial.py: 기존 profile 복사 목록에 helper 포함. 중단 전 구현을 보존했다.
- tests/integration/test_right_hand_preference.py:17개 경계 검사. 기존 navigation30개와 도킹 경계1개까지 총48개 통과.
- tests/config/lidar_two_central_right_hand.json 및 lidar_two_central_right_blocked.json: 최종 실행의 재현 프로필. 기존 기본 프로필/다른 작업을 덮어쓰지 않는다.
- docs/right_hand_lidar_20261214.md와 docs/evidence/right_hand_lidar_20261214: 로컬 검토용 결과.

```bash
python3 -B src/navigation/tests/run_navigation_trial.py \
  --trial-profile src/navigation/tests/config/lidar_two_central_right_hand.json \
  --output /tmp/fab_right_hand_new_run --contacts --domain-id 175 \
  --physics-candidate cylinder_mesh_d500
```

Isaac GUI 창 없이 실행한다. 새 출력 폴더와 격리 domain을 사용한다. GUI 사용 시 이전 X11 오류가 해결됐다고 가정하지 않는다.

## 범위와 보존

빈 로봇/현재 팔 자세/중앙 통로 시험 작업점 조건이다. 실제 장비·스토커 포트의 팔 작업 가능 자세, 적재 안정성, 좁은 모든 통로/우선권·교착 해소, AMCL·실물 제원 일치, GUI 크래시 근본 수정은 이번 통과 범위가 아니다. D-02·D-03의 운영 정책과 D-07 신규 센서 고장 처리는 계속 보류한다.
시작 HEAD e4a76a6bda02271476852646a14b834015059132의 기존 미커밋 변경을 보존했다. 최종 감사에는 변경 허용 파일과 그 외 파일 해시를 구분한다. commit/push/PR/merge/rebase/stash는 실행하지 않았다.

원본 전체 로그: /home/rokey/Codex/Cobot3/foup_digital_twin/reports/right_hand_lidar_resume_20261214/. 중단 전 이력은 ../right_hand_lidar_20261214/에 그대로 남아 있다.
