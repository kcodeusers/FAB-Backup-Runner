# 설계 상한·LiDAR 주행/도킹 검증 (2026-12-14)

한 대의 현재 FABMOVER 빈 로봇과 fab_practice_sector.usd를 기존 실행기로 시험했다. 명령 상한은 이동1.5m/s·회전40°/s이며 회전·장애물·목표 접근·도킹은 저속이다. 실제 최고1.499913m/s → LiDAR 감지 → 실제 정지 → 새 경로 → 우회 → s1 Slot_4 도킹 →20sim초 정차 유지까지 통과했다. 팔·카메라·관제 소스는 변경하지 않았다.

위치는 simulator_ground_truth다. AMCL/센서 위치 추정 성능, 실물 전체 제원 검증, 적재 안정성, 실제 파지/적재 완료로 확대하지 않는다. 기존 익명 접촉 후보cylinder_mesh_d500과 기존 가속/jerk 시험값을 유지했다.

## 확인된 결과

| 회차 | 실제 최고속도 | 시험 상자와 전체 외곽 최소 간격 | 최종 도킹 오차 |
|---|---:|---:|---:|
| 저속 기존 비용 | 0.204m/s | 1.378m | 11.58mm |
| 중속 | 0.600m/s | 1.397m | 11.37mm |
| 상한 단계 | 1.499913m/s | 0.877m | 11.37mm |
| 저속 비용 축소 비교 | 0.204m/s | 0.530m | 11.44mm |

모두 바닥 외 접촉 없이 s1에 도킹했다. 고속 회차의 명령 timeout은0건이었다. 실제 약1.5m/s에서 정지 요청→저속 기준까지 이동4.078m, 정차 유지 기준을 포함한 정지 사건5.917sim초. 전후 각각 새 scan20Hz는 simulation time 기준이며 고속 회차 wall 약11.24Hz/시간 진행비율약0.562였다. 실시간20Hz 하드웨어 처리 성능으로 보고하지 않는다.

비용 비교는 같은y9 상자/초기 위치/목표/0.2단계에서 inflation1.7→0.9m, cost_scaling_factor1→4만 바꿨다. 실제 외곽·padding0.3m·제동 여유를 유지했다. 경로 길이16.805→16.352m. 고속 상자는 제동 공간 확보를 위해y13으로 배치했으므로 속도별 동일 기하 제동 비교는 아니다. 비용 축소는1대 저속 검증이며 고속/두 대 운영의 기본값으로 확정하지 않는다.

## 최소 보완과 재사용

- L6 Task→Controller→main, L5 reset, 외부 Nav2/실행기 분리 및 기존 NavFn A*/DWB 유지.
- 기존 Executor에 선택형 navigation_speed_guard.py 연결. 별도 주행/도킹 실행기나 cmd_vel 발행자를 만들지 않았다. map→odom identity인 기존GT Bridge 모드만 허용하며 AMCL 좌표 변환은 미검증이다.
- Nav2 cmd_vel_nav → Executor 속도/제동/도킹 중재 → cmd_vel Twist → Isaac MotionLimiter → 실제 바퀴. 별도 Nav2 velocity_smoother/collision_monitor 노드는 이 시험에 없다. 최종 cmd_vel·clock은 각각1개 발행자다.
- Jazzy 설치 라이브러리에서 absolute0.2→absolute1.5(상한과 같음)가0.2에 남는 동작을 재현했다. SpeedLimit은 양수 percentage로 변경해100%가 상한을 복원하도록 했다. 0을 정지 메시지로 쓰지 않는다. [공식 구현](https://api.nav2.org/nav2-jazzy/html/kinematic__parameters_8cpp_source.html)
- 초기 raw map 대기는 출력0 유지, 실제 장애물 정지/AVOIDING 사건으로 오분류하지 않도록 수정.
- Nav2 접근점 반환 뒤 기존 저속 도킹 계산으로 접근 자세부터 정밀 보정하고 최종 도킹. DOCKING 내부 단계이며 최종 도착/팔 허가는 최종 실제 정차 게이트 뒤에만 발생한다. 작업점과 최종 허용치는 유지했다.
- 고속 회차의 DWB 미세 순수 회전0.0155rad/s가 실제 회전으로 이어지지 않은 정체를 확인했다. 기존 RotationShim 재계획 정렬을 유지하고 sample distance2m, min_speed_xy0.01/min_speed_theta0.05를 시험했다. 실물 최소 속도 제원으로 확정한 값이 아니다.
- 제동 검사 셀 검색을 bisect로 줄였다. 300개 독립 사각형 교차 비교 및 기존 회전/제동 회귀로 판정 보존. 기록 재생 계산 중앙값0.170→0.079wall초. timeout/물리 게인/토크/접촉값은 늘리거나 바꾸지 않았다.

## 프로필과 재현

기존 `tests/run_navigation_trial.py`와 `tests/integration/run_physical_backend_trial.py`를 사용한다. `--single-move --skip-pause`는 첫 실제 관제 도착 뒤 시험 관제를 일시정지하는 시험 옵션이며 별도 동작 실행기가 아니다.

- `tests/config/design_cap_low_obstacle.json`: 저속 기준
- `tests/config/design_cap_medium_obstacle.json`:0.6단계
- `tests/config/design_cap_full_obstacle.json`: 상한 단계, 유한 제동 공간 경계 밖이면 시험 상자를 활성화하지 않음
- `tests/config/design_cap_low_compact_cost.json`: 저속 비용 축소 비교
- `tests/config/backend_known_ports_empty_trial.json`: 기존 s1/tool3 빈 로봇 시험 binding

설정만 확인하는 명령:

```bash
python3 -B src/navigation/tests/run_navigation_trial.py \
  --trial-profile src/navigation/tests/config/design_cap_low_compact_cost.json \
  --backend-bindings src/navigation/tests/config/backend_known_ports_empty_trial.json \
  --dry-run
```

실제 실행 명령과 원시 자료는 로컬 `Cobot3/foup_digital_twin/reports/design_cap_control_trial_20261214/` 회차별 `.sh`, config/source_snapshot, state/physics, scan/TF/rosbag, contact와 화면에 보존했다. 출력 폴더는 매번 새로 지정한다. 전체 실패·수정 이력은 같은 폴더의 `설계상한_관제_LiDAR_주행도킹_검증.md`에 있다.

관제는 시작 시main e8f57e3 backend와 같은 tree8309746b4e15ef98af57ba7da62f00075f08ac58을 동결해 실행했다. 최신 main e2d4eab backend는 b3997e6a82f8444f90a6c0818ef37d2880822753로 바뀌었으므로 위 결과를 최신 관제 재통합 성공으로 주장하지 않는다. FAB/로봇 에셋은 두 버전에서 동일하다. 기존 MockLoad는 온라인 연동용일 뿐 물리적 적재는 없다.

## 통로 기하 결과

실제 authored 외곽은 길이1.8094×폭0.7671×높이1.4174m, 주행 보수 외곽은 길이1.811×폭0.768m다.

| 구간 | 간격 | 기하 판정 |
|---|---:|---|
| 중앙 통로 | 8.105~9.905m | 두 대 외곽을 나란히 배치할 폭 충분 |
| 왼쪽 장비 사이 | 1.391~1.395m | 단독 수평 진입/후퇴 가능, 두 대 교행 불가 |
| s3/tool5 엇갈린 코너 | 0.980m | 단독 통과 미확정, 검사한 +Y 직선 경로는 현재30cm padding에서 겹침 |
| 스토커끼리 틈 | 0.460m | 실제 폭보다 좁아 통과 불가 |
| 남쪽 문 | 약2m | Glass/Bar 충돌체가 활성화된 닫힌 상태, 통과 불가 |

0.98m 코너는10cm padding도 ±2.5cm/±0.025rad 감도 검사에서 겹침이 생겼다. 그래서 padding을 일괄10cm로 줄이지 않았다. 원본 에셋/지도는 수정하지 않았다. 이 정적 검사나1대 성공을 두 대 실제 교행으로 확대하지 않는다. 각1.5m/s 정면 접근은 한 대 관측 제동거리4.08m의 양쪽 합만약8.16m이고 추가 지연/외곽 여유가 필요하므로 현재7m marking 설정을 충분조건으로 확정하지 않는다.

D02 예약, D03 점유·양보·교착, D07 새 센서 이상/복구는 추가하지 않았다. 60개 관련 회귀 검사를 통과했다. 전체 저장소 CI/적재/AMCL/실물/두 대 동적 시험 통과 의미 아님.

- [통로 수치 YAML](evidence/design_speed_20261214/fab_corridor_clearances.yaml)
- [통로 그림](evidence/design_speed_20261214/fab_corridor_clearances.png)
- [고속 물리 측정](evidence/design_speed_20261214/high_physical_measurements.json)
- [고속 장애물·제동 측정](evidence/design_speed_20261214/high_obstacle_measurements.json)
- [실제 RViz 화면](evidence/design_speed_20261214/high_rviz.png)
- [실제 Isaac 접근 화면](evidence/design_speed_20261214/high_isaac_approach.png)
