# 2차 통합: AMR 2대 — 팀 주행 실행기 + fbr_nav + 팔·비전 + 관제

브랜치 `integrate/2amr-final` (기준 `038653a`, 메카넘 없음). 로컬 커밋만, push 안 함.

## 구성

| 부분 | 누가 | 이번에 바꾼 것 |
|---|---|---|
| 바퀴 물리 · RTX 라이다 · motion_limiter · 주차 유지 | 팀 `src/navigation/tests/navigation_base.py` | 없음 |
| 실행기 상태 (접근 → DOCKING → ARM_HOLD/DOCKED → 출발 허가 → UNDOCKING), safety, 도킹 장애물 검사, DeviceJob | 팀 `tests/nav_profile/executor.py` | 없음 (관제 모드 출발 허가만 상속으로 채움) |
| 경로 · 회피 · 2대 교통 (Nav2 자리) | fbr_nav `src/dispatch/integ/fbr_nav_node.py` | 새로 |
| 팔 · 카메라 · 비전 집기/하역 | 희범 1차 `integration_1st` | 2대용 복사본 `src/dispatch/integ/isaac/integrated_main_2amr.py` |
| LoadPods / UnloadPods | `src/manipulation/load_server.py` | 없음 (로봇마다 하나 띄움) |
| 관제 · bridge | `app/backend` (FAB_FLEET=1) | 없음 (bridge 2개) |

Nav2 는 어디서도 돌지 않는다. fbr_nav 노드가 팀 실행기에 Nav2 처럼 보인다:

- `/<ns>/navigate_to_pose` (NavigateToPose): 팀 approach 자세까지 경로 · 회피 · 2대 교통. 그 방향으로 1 cm 안에 서면 성공 (`Navigator(approach_only=True)`)
- `/<ns>/cmd_vel_nav`: 팀 실행기가 안전 검사 뒤 `cmd_vel` 로 냄 (실행기가 유일한 cmd_vel 발행자 → motion_limiter → 바퀴)
- `/<ns>/{bt_navigator,map_server,planner_server,controller_server,behavior_server}/get_state`: 항상 active
- `/<ns>/local_costmap/costmap_raw`: fbr_nav 감지 장애물 · 사람 · 다른 AMR (5 Hz) → 팀 dock_obstacle_guard 가 그대로 씀
- 꺼 둔 팀 선택 기능: right_hand_preference, navigation_speed_control (Nav2 ComputePathToPose/FollowPath · plan 토픽 필요). 우측 통행 · 근접 감속은 fbr_nav 교통 관리가 함

이름: 팀 런타임 `amr_01`/`amr_02` (형식 `amr_[0-9]{2}`) ↔ 관제 · 팔 `amr_1`/`amr_2`. 정차: 관제 `station_table.json` 36곳을 팀 실행기 정차로 그대로 (`station_id` 같음).

관제 모드 출발 허가 (`integ/executor_backend_2amr.py`): 팀 DeviceJobServer 는 DOCKED 에서 새 이동을 거부함(팔 계약 미정). 이 정차에서 팔 명령이 나갔으면 팔 접기(stow) 성공을 받은 뒤에만, 팔 명령이 없었으면 바로 출발.

## 실행

```bash
cd src/dispatch
python3 integ/tools/fleet_demo.py secrets ~/fbr_runs/X/secrets.json          # 시험용 암호·토큰 (저장소 밖)
python3 integ/tools/fleet_demo.py api ~/fbr_runs/X/secrets.json ~/fbr_runs/X/fleet.sqlite3 --port 8010
python3 integ/run_fbr_trial.py --output ~/fbr_runs/X/run1 --trial-profile integ/config/fbr_two_smoke.json \
  --domain-id 171 --gui --contacts --fleet --integrated --workers 1 \
  --arm-stops s1_shelf_N0_C0,s7_shelf_E1_C0,tool1_tool_EPR10,tool2_tool_EOX10,tool3_tool_LST10,tool4_tool_DOX10 \
  --bridges http://127.0.0.1:8010 --bridge-tokens ~/fbr_runs/X/bridge_tokens.json
python3 integ/tools/fleet_demo.py auto ~/fbr_runs/X/secrets.json --pod P1:s1:Slot_4 --pod P2:s7:Slot_4
python3 integ/tools/run_kpi.py ~/fbr_runs/X/run1
```

필요: `install/` (colcon build fab_interfaces), `src/vision/pod_vision/.venv_vision` (ENV.md). 둘 다 git 에 넣지 않음.

## 결과 (Isaac, 실제 물리 · RTX 라이다 · 실제 팔 · 비전)

| 시험 | 결과 |
|---|---|
| 2대 주행 스모크 (팔 없음) | 도킹 4곳, 오차 10.6–11.3 mm, 접촉 0, 최소 간격 0.64 m |
| 관제 2대 동시 (팔 모사) | 둘 다 스토커 적재 → 장비 하역, 도킹 10.8–11.8 mm |
| 관제 2대 동시 (실제 팔 + 비전), s7→tool1 · s1→tool4 엇갈림 | 비전 1.7 / 2.5 mm, 랙 놓기 0.9 / 2.8 mm, 하역 1.0 / 3.0 mm, 최소 간격 0.95 m, 팔·차체 접촉 0 |
| 연속 1회차 (작업자 1명, 시뮬 684 s) | 운반 8, 도킹 13, 접촉 0, AMR 간격 0.72 m, 사람 0.22 m (겹침 0). 9번째 적재 실패 → 아래 수정 |
| 연속 2회차 (작업자 1명, 시뮬 862 s) | 운반 10 · 실패 0, 도킹 18, 닿음 0 · 근접 1 (그리퍼 ~ tool3 옆 포트 LP1 받침 7.3 mm, 충격량 0), AMR 간격 0.745 m, 사람 0.28 m. 런처 실시간 3000 s 제한에 끊김 → 관제 모드에서 끔 |
| 연속 3회차 (시뮬 448 s) | 운반 4, 닿음 0, AMR 0.73 m, 사람 0.28 m. Isaac 이 1 s 넘게 멈춰 팀 실행기 odom 감시(1 s)가 두 대 동시 FAULT → 우리 실행기에서 1 s 정지 · 10 s FAULT |
| 연속 5회차 (그리퍼 여유 12 mm, 먼 장비 배차, 작업자 막기 50 %, 시뮬 ~115 s) | 중단. amr_2 s1 첫 집기에서 비전 실패 (AI–ICP 4.0 → 10.6 mm, 3번 찍음, 가까이 찍은 영상이 번짐) → 관제 load_failed · Pod 확인 필요. 이어서 팔 접기 계획이 그리퍼 여유 12 mm 로는 선반 N0 에 닿는다고 실패 → 차가 못 떠남. 결론: 여유 12 mm 일괄 적용은 안 됨 (희범 계획 끝 자세가 선반과 8–12 mm). 장비 포트 받침에만 여유를 더 주는 것은 희범 계획 쪽 수정 제안으로 남김 |
| 연속 6회차 (먼 장비 배차, 작업자 막기 50 %, 시뮬 380 s) | 닿음 0, FAULT 0. 사람 최소 0.04 m: amr_01 이 tool3 에 0.04 m/s 로 후진 도킹하며 도킹 줄 옆에 멈춰 선 작업자를 지나감 (팀 도킹 검사는 쓸고 갈 차체 자리만 봄) → fbr_nav costmap_raw 에 사람 0.2 m 여유 (`--person-pad`) |
| 연속 7회차 (사람 여유 0.2 m, 시뮬 141 s) | amr_2 s1 집기 비전 실패 (5회차와 같은 AI-ICP 10.5 mm 4.8°). 다시 찍기에서 손목을 +4°/+8° 순간 이동 → +8° 에서 그리퍼가 선반 N0 에 2 mm 파고듦 (충격량 1.4, **닿음 1**) + 그 자세에서 접기 계획 실패. 5회차 '접기 실패'도 같은 원인 (그리퍼 여유 탓 아님) → 다시 찍기는 같은 자세에서 20 프레임 뒤, 실패하면 찍기 자세로 되돌림 |
| 연속 8회차 (사람 0.2 m + 재촬영 수정, 먼 장비 배차, 작업자 막기 50 %, 시뮬 1211 s) | 적재 12 · 하역 10 성공, 팔 실패 0, FAULT 0, 닿음 0 · 근접 1 (그리퍼 ~ tool4 LP1 받침 8.4 mm, 힘 0), AMR 간격 최소 1.40 m. 사람: 장비 tool3 접근점에 멈춰 선 작업자 옆에서 fbr_nav 제자리 회전 → 사람 원(0.25 m)과 최대 2 cm 겹침 0.4 s (시뮬 작업자 상자 반폭 0.2 m 라 실제 몸과는 떨어짐, 물리 접촉 기록 없음) → fbr_nav 가 멈춘 사람도 0.2 m 여유 (오프라인 3시드×20분: 사람<0.3 m 33→24, 운반 100→106, 충돌 0) |
| 연속 9회차 (모든 수정, 시뮬 338 s) | 닿음 0, FAULT 0, 사람 0.23 m. amr_2 tool1 다시 집기 비전 실패: 같은 자세 재촬영이 세 번 다 AI-ICP 5.3 mm 1.4° (렌더가 같으면 결과도 같음) → 팔은 정상 접고 출발, 관제 Pod 확인 필요. 다시 찍기를 손목 ±4° 자세로 계획기(충돌 검사)로 옮겨 찍게 고침 |
| 연속 10회차 (재촬영 계획기 이동, costmap 사람 0.2 m(id), 시뮬 1212 s) | 팔 실패 0 (재촬영 1번 → 2번째 사진으로 성공), FAULT 0, 닿음 0 · 근접 1 (7.4 mm, 힘 0). 적재 7 · 하역 6. amr_01 이 시뮬 ~150 s 부터 tool3 후진 도킹에서 1065 s 동안 멈춤: 도킹 줄 옆에 선 작업자를 costmap 사람 여유로 보고 기다리는데, 작업자 모델은 AMR 이 지나가길 기다림 (서로 기다림). 처음 지날 땐 그 작업자를 걸어오는 걸 못 봐 물체로 보고 3 cm 로 지나감 → (1) 사람 기억을 '움직이던 자리'로 2대 공유 (2) 작업자 모델: AMR 에 10 s 넘게 막히면 다른 곳으로 |
| 연속 11회차 | 02:34 시작 직후 blocked_by_person 알림을 넣으려고 멈춤 (결과 없음) |
| 연속 12회차 (사람 기억 공유, 작업자 비켜 주기, blocked_by_person 알림, 어려운 조건: 작업자 시드 5 · 막기 0.5 · 먼 공구 우선, 시뮬 1189 s) | 팔 실패 0 (적재 8), FAULT 0, 닿음 · 근접 0, AMR 간격 최소 1.00 m, 사람 최소 0.12 m. 하지만 amr_01 이 tool2 도킹에서 683 s 멈춤 → **blocked_by_person 알림이 30 s 부터 30 s 마다 나감 (설계대로 동작)**. 원인 두 가지: (1) 작업자 모델이 제자리에서 조금씩 도는 AMR 을 '움직이는 AMR' 로 보고 끝없이 기다림 → 10 s 뒤 비켜 감 (2) fbr_nav 가 로봇이 움직이며 보는 면이 바뀐 정지 물체(탁자 다리)를 '걸은 사람' 으로 기억 → 사람 판별을 '1.5 s 넘게 꾸준히 1 m 넘게 걸은 추적' 으로 좁힘, 주행 계획의 멈춘 사람 여유는 기본 끔(도킹 검사 costmap 에만). test_isaac_fleet_glue 가 해시 시드 따라 갇히던 것도 이것 (시드 1–4 통과) |
| 연속 13회차 (80f7f7f: 사람 판별 좁힘 · 작업자 비켜 주기, 같은 어려운 조건, 시뮬 1208 s) | **FAULT 0, 닿음 0**, 근접 1 (8.2 mm, 힘 0), AMR 간격 최소 1.44 m, 사람 최소 0.22 m, 가장 긴 한 상태 110 s (긴 멈춤 없음), blocked_by_person 0. 적재 8. 시뮬 572 s 비전 실패 1: EOX10 Pod (명목 대비 11.5 mm) 3장 모두 AI-ICP 불일치 → Pod P2 확인 대기, amr_1 은 그 뒤 일 없음 → 재촬영 5장 (±4°, ±8°, 모두 충돌 검사 계획, 실패 자세 건너뜀, c10bc40) |
| 연속 14회차 (재촬영 5장, 같은 어려운 조건, 시뮬 ~730 s 에서 멈춤) | FAULT · 닿음 0, 비전 실패 0. 하지만 시뮬 228 s 에 작업자가 tool3 으로 **후진 도킹 중인** AMR 뒤 도킹 칸으로 걸어 들어가 섬 → AMR 이 1.9 cm 까지 후진한 뒤 팀 도킹 검사로 멈춤. 작업자는 공구와 AMR 사이에 갇혀 500 s 동안 서로 기다림 (blocked_by_person 알림 30 s 마다 나감, 설계대로). 원인: (1) 작업자 모델이 0.04 m/s 후진을 '멈춘 AMR' 로 봄 → 0.02 m/s 부터 움직이는 AMR (2) fbr_nav 사람 판별 '1 m · 1.5 s' 가 0.7 m 만 걸은 작업자를 못 잡아 costmap 사람 여유가 안 들어감 → 0.5 m · 1.0 s. **팀 제안**: 도킹 칸 안쪽에 사람이 갇히면(후진 방향에 사람, 일정 시간) 도킹을 멈추고 앞으로 빠져나와 길을 터 주는 동작 |
| 연속 15회차 | 시뮬 222 s 에서 도킹 칸 사람 검사를 넣으려고 멈춤 (결과 없음) |
| **연속 16회차 (도킹 칸 사람 검사 + 빠져나가기 켬, 재촬영 5장, 같은 어려운 조건, 시뮬 1210 s)** | **통과: 팔 실패 0 (적재 12), FAULT 0, 닿음 0**, 근접 1 (7.2 mm, 힘 0), AMR 간격 최소 2.47 m, 사람 최소 0.13 m, 가장 긴 한 상태 82 s (긴 멈춤 없음). 도킹 칸에 사람이 들어온 일이 없어 칸 검사 · 빠져나가기는 발동 안 함 → 17회차에서 시험 장면 (FBR_WORKER_SCENE) 으로 확인 |
| **연속 4회차 (작업자 1명, 시뮬 1214 s = 20.2분, 실제 72분) — 합격** | 관제 운반 12건 (스토커 2 + 장비→장비 10), 적재 12 · 하역 12 성공, 팔 실패 0, FAULT 0. 도킹 24번 오차 10.3–11.3 mm. 비전 AI→ICP 평균 2.3 mm (최대 3.7), 랙 놓기 최대 3.8 mm, 장비 놓기 최대 3.6 mm. 닿음 0 · 근접 1 (그리퍼 ~ tool2 옆 포트 LP1 받침 8.0 mm, 힘 0). AMR 간격 최소 0.43 m (한 대 tool2 도킹 중 옆을 지나감). 사람 최소 0.19 m (겹침 0, 작업자가 정차칸 앞을 막고 머문 시간 약 35 s 포함) |

Isaac 은 2대 + 카메라 2 + YOLO 2 + 팔 계획으로 실시간의 약 0.3배.

## 고친 것 · 남은 것

- 비전 결과 JSON 을 Isaac 파이썬(기본 ascii)이 못 읽음 → UTF-8 (우리 복사본 + 런처 `PYTHONUTF8=1`)
- 장비 포트에 Pod 가 미리 있어 관제 상태와 다름 → 장비 포트는 비운 채 시작
- **희범 1차 코드에 올릴 수정 제안**: 랙 칸 찬 상태(`LoadExecutorController.rack`)가 정차별로 남아, 같은 정차에서 두 번째 적재가 "랙 빈 칸 없음". 우리 복사본은 로봇별 `slot_of` 로 맞춤 (`integrated_main_2amr.py` `start()`). 원본은 고치지 않음
- 하역한 포트를 다음에 집을 수 있게 자리 이름 → 실제 Pod 프림 공유 (`SHARED_FOUPS`)
- 팔 없이 돌리면 둘째 로봇 팔이 팀 처음 자세라 선반 후진 도킹 때 그리퍼가 Pod 에 닿음 (팔 모드는 주행 자세 125° 로 0)
- 팀 최종 도킹(0.04 m/s, 1.2 m 후진)이 정차마다 약 36 s — 팀 코드, 속도는 승묵님과 결정할 일
- tool3 근접: 희범 계획의 그리퍼 여유가 8 mm (`rack_shelf_controller.MARGIN_GRIP`), 측정 7.3 mm 로 계획 여유 그대로. 정차 yaw 차이(±0.5°)로 장비 포트 Pod 가 팔 기준 최대 16 mm 어긋난 채 집을 때 생김. `--grip-margin` 으로 우리 복사본만 키워 볼 수 있음
- 팀 실행기 odom 감시 1 s: 실제 로봇 기준이라 Isaac 2대 통합(실시간 0.3배)에선 가끔 걸림. 우리 관제 모드 실행기만 10 s (`--odom-stall-s`), 끊긴 동안 정지 명령
- **희범 코드 수정 제안 2**: 비전 다시 찍기가 손목을 충돌 검사 없이 4° 씩 순간 이동 → 선반에 파고들 수 있음. 각도를 바꿔 찍으려면 계획기로 옮겨야 함. 우리 복사본은 같은 자세에서 다시 찍음
- **팀 제안**: 도킹 장애물 검사(dock_obstacle_guard)는 쓸고 갈 차체 자리만 봐서 옆에 선 사람을 몇 cm 로 지나감. 사람 옆 여유가 필요 (우리는 costmap_raw 에서 사람을 0.2 m 넓혀 대신함)
- **주행 계획의 멈춘 사람 여유 (FBR_STAND_PAD) — 아침에 정할 것**: 오프라인 3시드 × 20분 (80f7f7f 뒤, 사람 크기 추적만)
  | 설정 | 운반 | 사람 0.3 m 안 (주행 중) | 사람 0.3 m 안 (AMR 이 다가감) | 충돌 | 시간초과 |
  |---|---|---|---|---|---|
  | 끔 (지금 기본) | 101 | 32 | 38 | 0 | 0 |
  | 0.2 m | 104 | 22 | 31 | 0 | 0 |
  0.2 m 가 사람에게 덜 붙지만, test_isaac_fleet_glue (데모 사람 배치) 에서 회전하는 차체 뒤끝이 멈춘 사람 옆을 지나야 하는 자리에서 계속 기다림 (해시 시드 3/6 에서 120 s 안에 못 감). 안전 쪽으로는 0.2 m + 그 자리에서 blocked_by_person 알림이 맞고, 시험은 '기다림' 으로 바꿔야 함. 시험을 바꾸는 일이라 기본은 끔으로 둠. 사람 여유를 자동으로 줄이는 방식은 넣지 않음
- **작업자 비켜 주기는 시뮬 가정**: 작업자 모델은 AMR 에 10 s 넘게 막히면 다른 곳으로 감. 실제 사람은 안 비킬 수 있음 → AMR 쪽: 사람 때문에 30 s 넘게 막히면 실행기가 `blocked_by_person` 사건을 남기고 `/fabflow/<amr>/alert` 로 알림 (사람 여유는 줄이지 않고 계속 기다림). 관제 Report 형식에는 알림 칸이 없어 아직 화면까지는 안 감 (관제 코드는 손대지 않음)
- **관제 제안 (이승재님께)**: 장치 알림 칸
  - `app/backend/app/schemas/devices.py` `Report` 에 `alert: dict | None = None` (예: `{"status": "blocked_by_person", "since_s": 42.0, "station": "tool3_tool_LST10", "person": [x, y]}`, 풀리면 `{"status": "clear"}`)
  - `app/backend/bridge.py`: 장치마다 `/fabflow/<amr>/alert` (std_msgs/String JSON) 구독 → `report()` 에 `alert` 로 넣음
  - 관제: 받은 `alert` 를 장치 상태 · 화면에 띄워 운영자가 대응 (사람에게 비켜 달라고 하기, 작업 다시 배정 등). AMR 은 계속 안전하게 기다림
- 팔 작업 중 차체 고정은 희범 코드의 브레이크(매 프레임 자세 되돌림) 그대로. 주행 중 자세 덮어쓰기는 없음
