# 중앙 통로 두 로봇 LiDAR 교행·도킹 시험 — 2026-12-14

실제 fab_practice_sector.usd를 참조한 fab_practice_fabmover.usda와 현재 작업트리 FABMOVER 두 대로 시험했다. 전후 native LiDAR를 장애물 입력으로 사용했고, 위치는 기존 시뮬레이터 GT 기반이다. 최종 유효 시험 1회에서 두 대 모두 서로 지나간 뒤 각 시험 목표에 도착하고 물리 정차를 확인해 도킹을 완료했다. 두 대의 1.5m/s 동시 교행이나 실제 장비 포트·팔 작업 성공으로 확대하지 않는다.

## 시험 조건과 보존 범위

- 기존 Isaac Task → Controller → main 및 외부 Nav2/Executor 분리를 그대로 사용했다. 기존 실행기 이외의 주행 실행기를 만들지 않았다.
- 빈 로봇, 기존 익명 물리 후보 cylinder_mesh_d500. 이 후보의 질량·토크·접촉·가감속 값은 제조사 실측 검증값이 아니다. 원본 USD는 바꾸지 않았다.
- 상한 1.5m/s, 40°/s. 장애물 회피는 기존 AVOIDING 단계의 0.2m/s 제한을 유지했다. 현재 구현은 이 제한을 목표 종료까지 유지한다. 교행 후 순항 속도 복귀 성능은 이번 성공 결과에 포함하지 않는다.
- 조정한 inflation_radius=0.9m / cost_scaling_factor=4.0, 기존 footprint와 padding=0.3m 유지. Inflation은 비용 분포이며 0.9m 전체가 통행 금지 구역이라는 의미가 아니다.
- 두 대의 제동 여유를 위해 LiDAR 장애물 반영 거리 시험값을 12m, rolling local costmap을 30×30m / 0.05m로 설정했다. 12m는 이전 1대의 1.5m/s 정차 거리 약4.08m 두 번과 추가 지연 여유를 고려한 시험 제안값이며 실제 센서의 보장 거리나 보호 필드 규격이 아니다. 추가 지연0.5s도 기존 설계 가정이다.
- 2대의 namespace·센서 TF·관절·최종 명령 분리. 실제 직접 관측한 /clock 발행자1개, 각 /amr_XX/cmd_vel 발행자1개. 최종 명령 Twist → 기존 Isaac 제한기 → 바퀴 관절만 적용했다.
- 카메라 센서, 팔 동작, 관제 시스템은 시험에서 사용하거나 수정하지 않았다. Isaac 뷰포트 이미지는 화면 증거이며 CV 입력이 아니다. 독립 시험 모드의 기존 2초 모의 팔 대기/자동 출발 응답만 사용했다.
- D-02·D-03·D-07 보류는 유지했다. 통로 배차·양보·퇴피·교착 해소 정책이나 신규 센서 고장 처리를 추가하지 않았다. GT 상대 좌표를 장애물 지도에 넣지 않았다.

## 작업점과 시험 유효성

이번 최종 목표는 장비 포트가 아니라 실제 팹 중앙 통로 양 끝의 시험 작업점이다. 모든 좌표는 map, m/rad 기준이다.

|로봇|Play 전 초기 배치|접근 목표|최종 시험 도킹 목표|
|---|---|---|---|
|amr_01|(0,0,+π/2)|(0,14.6,+π/2)|(0,14.8,+π/2)|
|amr_02|(0,15,-π/2)|(1,1,-π/2)|(1,0.8,-π/2)|

주행 중 위치를 덮어쓰지 않았다. 남쪽 목표 x=1m는 다른 로봇의 출발 경로에 목표가 가려지는 초기 시험 문제를 피한 배치이며, 회피 경로나 차로를 미리 지정한 것이 아니다. 서로를 관측하기 전 첫 Nav2 계획 두 개를 같은 진행 비율로 비교하면 전체 외곽 직사각형이 약0.51m 겹치는 구간이 있다. 이는 원래 경로가 이미 완전히 분리된 두 차로가 아니라는 오프라인 참고 분석이다. 실제 충돌 시간 예측이나 제어 입력으로 사용하지 않았다. 실제 남북 순서는 sim40.200s에 뒤바뀌어 교행을 확인했다.

## 실제 측정

|항목|amr_01|amr_02|
|---|---:|---:|
|최대 실제 이동 속도|0.8393m/s|0.9137m/s|
|전체 실제 이동 거리|15.0802m|14.4498m|
|장애물 없는 직선 접근+도킹 기준 대비 추가 거리|0.2802m|0.2141m|
|원래 직선 기준 최대 가로 이탈|0.6492m|0.7702m|
|NAV 중 최대 연속 실제 정차|1.2417s|1.1000s|
|NAV 중 최대 연속 영속도 명령 구간|4.3000s|4.4000s|
|도킹 전1초 최대 위치 오차|11.325904mm|11.144626mm|
|도킹 전1초 최대 방향 오차|0.005068rad|0.007191rad|
|도킹 전1초 최대 실제 이동 속도|0.000611m/s|0.000724m/s|
|도킹 전1초 최대 실제 회전 속도|0.000329rad/s|0.000310rad/s|

- 실제 정차는 물리120Hz 관측의 v<0.01m/s 및 |w|<0.025rad/s 구간이다. 영속도 명령4.3/4.4초에는 움직이면서 감속한 시간이 포함되므로 이를 동일한 정차 시간으로 해석하지 않는다. 정차·도킹 허용치는 시험 조건이며 팔 담당자의 승인된 작업 범위가 아니다.
- 실제 교행 시 두 대 속도는 각각 약0.1993/0.1998m/s. 120Hz 전체 외곽 직사각형 최소 간격0.6272m, 20Hz 실제 활성 USD 부품의 수평 볼록 경계 최소 간격0.6506m. 연속3D 메시 안전 인증이 아니다. 기존0.3m padding을 줄이지 않았다.
- 부품의 수평 투영이 피칭으로 기존 무패딩 뒤끝보다 최대 약4.8mm 나왔다. 기존0.3m padding 안에는 포함된다. 독립 평가 직사각형은 이를 포함하도록 뒤끝-1.197m로 바깥 반올림했고 최소 간격은0.6272m였다. Nav2 설정 외곽은 원래대로 보존했다. 새 적재물·팔 작업 자세까지 검증한 것이 아니다.
- 접촉 보고187,822행은 모두 바닥 접촉이다. 로봇 간·환경 설비 간 비바닥 접촉은0행이었다. 접촉 행 수는 개별 충돌 횟수가 아니다.
- 도킹 이후 실제 관측은 각각24.43/30.76sim초, 도킹 직후 기준 최대 추가 이동 약0.023mm/0.003mm. 후속 관측20sim초 완료 마커가 있다. 팔 작업·적재 안정성 검증과는 다르다.
- 첫 NAV 전환에서 amr_01에 명령 미수신 valid=false 1샘플이 있었다. 요청/출력 모두0/0이며 최초 명령 전의 안전 정지다. 이후 주행 도중 driver timeout으로 무효화된 샘플은 없었다.

## LiDAR·장애물 지도 연결 증거

- 각 로봇의 전후 센서 모두 새로운 시각의 실제 native scan을 발행했다. 안정 구간7~11sim초는 센서별80개의 서로 다른 스캔, 약20simHz였다. 같은 구간 실제 벽시계 수신은 약6.88Hz로, 실시간20wallHz 성능을 달성했다는 뜻은 아니다.
- 설정이나 RViz 표시뿐 아니라 기록된 활성 global/local costmap에서, 원본 PGM에서 비어 있던 상대 로봇 위치에 새 lethal 셀이 실제 생성됨을 두 로봇 모두 확인했다. 상대 GT는 이 사후 분류에만 사용했다.
- 장애물 반영 거리12m 이내 실제 상대 반환값의 첫 관측은 두 대 모두 sim7.775s였다. 첫 published local map 확인까지 각각0.1167/0.2500sim초, 정차 요청까지0.1333/0.2833sim초였다. 지도 발행 관측은 내부 갱신 시각의 상한 관측이며 완전한 scan-to-brake 지연 측정이 아니다.
- 정차 요청 순간 실제 속도0.7848/0.8594m/s에서 낮은 실제 속도까지의 경로 거리1.5330/1.7849m를 측정했다. 이는 이 장면의 일반 장애물 정차 결과로, 1.5m/s 제동거리 인증으로 사용할 수 없다.
- DDS 발행 호출→수신 p95는 센서별 약0.65~0.95ms 벽시계였다. 센서 전체 취득·지도·제어·바퀴 반응의 지연으로 확대하지 않는다.

## 실패·제외한 시도

|시도|결과와 범위|
|---|---|
|stage1_medium|s1/tool3 실제 포트 방향의0.6m/s 접속 확인. 두 경로가 일찍 갈라져 엄격한 정면 교행 시험이 되지 않아 중단. 도킹 완료로 세지 않음.|
|stage2_design|남쪽 목표(0,1)가 다른 로봇의 출발 경로와 겹침. 목표 주변이 상대 로봇에 가려진 동안 NavFn208로20회 Wait 후 sim27.258s 실패. 상대가 비킨 뒤 sim32.075s에는 지도 목표/주변 lethal·inscribed 셀이0으로 지워짐을 확인. 처음 의심했던 단순 지움 실패로 확정하지 않음. 두 대 정지나 충돌 없음은 교행 성공이 아님.|
|stage3_clear_endpoint|한쪽 map_server 활성화 응답 유실로 시작 조건 미충족. 목표 발행 전 종료. 주행 성능 결과가 아님.|
|stage3_clear_endpoint_retry|동일 설정 재시작. 두 대 모두 도착·도킹·COMPLETE. 유효 성공1회.|

## 화면과 산출물

![실제 Isaac 교행 화면](evidence/central_headon_20261214/passed_isaac_viewport_crop.png)

위 이미지는 실제 시험 sim40.3s의 Isaac 화면을 자른 것이다. 원본 화면 파일의 `_rviz`/`_isaac` 접미사는 창 이동 때문에 정확한 앱을 가리키지 않는다. 원본은 보존하고 screen_evidence_notes.json에 잘라낸 영역을 기록했다.

![실제 기록을 RViz에서 재생](evidence/central_headon_20261214/rviz_recorded_replay.png)

위 RViz 화면은 완료된 실제 시험 bag의 native LiDAR/TF/활성 지도/경로를 별도 domain165에서 재생한 화면이다. 추가 로봇 주행 시험이나 실시간 화면으로 표기하지 않는다.

![실제 궤적과 물리 속도](evidence/central_headon_20261214/pair_trajectory_speed.png)

상세 원본: pair_measurements.json, quality_measurements.json, recorded_peer_costmap_proof.json, encounter_latency_braking.json, sensor_timing_measurements.json, nominal_path_conflict.json, runtime_footprint_coverage.json, live_ros_graph_direct.json, run/와 peers/amr_02/run/의 상태·물리·센서 로그 및 rosbag.

## 재현

저장소 루트에서 기존 실행기를 사용한다. 아래는 현재 테스트 profile이며 공용 기본값을 바꾸지 않았다. 다른 ROS domain으로 격리하고 기존 작업 프로세스와 GPU 사용 여부를 확인한다.

```bash
python3 -B src/navigation/tests/run_navigation_trial.py \
  --trial-profile src/navigation/tests/config/lidar_two_central_compact_candidate.json \
  --output /tmp/fab_central_headon_new_run --gui --contacts \
  --domain-id 164 --physics-candidate cylinder_mesh_d500
```

원본 report 재현 profile은 stage3_clear_endpoint_retry.json이다. 초기 배치만 Play 전 설정하며 주행 중에는 바퀴 구동과 실제 관측으로 진행한다.

## 남은 범위와 조기 방향 선택 제안

두 대가 동시에1.5m/s인 정면 교행, 실제 장비·스토커 포트의 이번 조건 도킹, 좁은 모든 통로, 적재 상태·하드웨어 동등성·AMCL 성능·여러 초기 조건 반복 성공은 검증하지 않았다. 이번 경로 길이와 기존 제동 여유 때문에 최고 속도 전 감속했으며 실제 최고는0.839/0.914m/s다.

사용자는 시험 중 처음 X처럼 교차하려다 나중에 나란히 비키는 모습을 보고 더 일찍 서로 벌어지는 방향을 선택하자고 제안했다. 실제로 A는 초기 +X로 약0.65m 이동한 뒤 -X 쪽으로 돌아서고, B는 +X로 이동했다. 현재 구현은 각 로봇이 갱신되는 장애물 지도와 자기 목표를 기반으로 NavFn/DWB를 독립 실행하며 학습이나 상대 진로 협의가 없다.

검토 제안은 LiDAR로 실제 확보된 좌우 공간을 비교해 접근 초기에 각 로봇의 진행 방향 기준 회피 측을 선택하고, 충분한 전체 외곽·회전·제동 공간이 계속 있을 때만 그 선택을 유지하는 것이다. 선택한 쪽에 장애물이 생기면 정지와 기존 재계획으로 돌아간다. 방향 고정과 안전 정지는 구분해야 하며 둘 다 같은 쪽으로 움직이지 않도록 서로 반대 방향 기준을 명확히 해야 한다. 이는 아직 미구현 제안이다. 기존 DWB 가중치 조정만으로 조기 분리와 선택 유지를 보장한다고 약속하지 않는다. 추가 critic/로직이 필요하면 기존 구조·영향과 시험을 설명한 뒤 별도 단계로 다룬다. 강화학습이나 새 planner는 도입하지 않았다.

Nav2 DWB는 후보 궤적을 obstacle/footprint/path/goal 등의 critic으로 평가하는 구조다. [공식 DWB 설명](https://docs.nav2.org/rolling/configuration_and_development/configuration_guide/controller_plugins/dwb_controller/)은 일반 구조 참고이며 실제 Jazzy 설정값은 이번 snapshot을 기준으로 확인했다. [Jazzy ObservationBuffer 소스](https://api.nav2.org/nav2-jazzy/html/observation__buffer_8cpp_source.html)와 [ObstacleLayer 소스](https://api.nav2.org/nav2-jazzy/html/obstacle__layer_8cpp_source.html)는 지움 동작 분석의 참고다.

## Git·변경 보존

시작 기준 HEAD e4a76a6bda02271476852646a14b834015059132, 기존 미커밋 변경을 그대로 보존했다. 시작 시 해시를 저장한 기존361개 파일은 모두 동일했다. 기존 코드·에셋·지도·팔·관제·카메라 파일을 수정하지 않았고, 재현용 새 profile과 문서/증거만 추가했다. commit·push·PR·merge·rebase·stash는 실행하지 않았다. main 동기화 완료나 Git 공개 반영으로 보고하지 않는다.

원본 전체 로그 경로: `/home/rokey/Codex/Cobot3/foup_digital_twin/reports/central_headon_compact_20261214/`. 이 문서 옆 evidence/central_headon_20261214에는 공유 검토용 요약만 보관한다.
