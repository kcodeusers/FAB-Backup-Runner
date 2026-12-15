# AMR 2대 회피: 1차 통합 정리 (2026-12-14, 최종)

브랜치 `feat/dispatch-avoid-sim`. 커밋은 로컬에만 있고 push는 하지 않았다.

## 1차 조건

- AMR 2대(fabmover_01, fabmover_02)
- 규칙 기반 작업자 1명(걷기 0.6–1.2 m/s ↔ 점검 20 s–2 min)
- 데모 상자(카트·트레이·테이블·NavObstacles)는 없고, 시설은 그대로

## 검증 결과 (최종 코드 105e2c7 기준)

| 시험 | 결과 |
|---|---|
| pytest (`src/dispatch/tests`) | 28개 통과 |
| 오프라인 연속 12시드 × 30분 = 6시간 | 운반 578, 시간당 96.3, 시간초과 4, 운반 평균 49.5 s, 평균 속도 0.235 m/s |
| 위 시험 (운반당) | 멈춤 1.07회, 급정지 0.55회 |
| 위 시험 안전 | 충돌 0, 접촉 0, AMR 간격 위반 0 (최소 0.35 m, 기준 0.3 m) |
| 위 시험 사람 거리 | AMR이 다가가 사람 0.2 m 안 2회, 0.1 m 안 0회 |
| 위 시험 도킹 오차 | 위치 평균 2.1 cm (최대 3.0 cm), 각 평균 0.5° (최대 2.3°) |
| 이름 붙은 장면 S1–S5 (fusion) | 완료 100%, 충돌 0 |
| Isaac 실시간 연속 30분 (16c296b) | 운반 53 (시간당 106), 실패 0, 충돌·접촉·간격 위반 0 |
| Isaac 실시간 20분 (92948c3, 도킹 직선 3×옆거리) | 운반 33 (시간당 99), 실패 0, 충돌·접촉·간격 위반 0, 사람까지 최소 0.16 m, 최악 283 s |

### 지표 정의

- **접촉**: AMR 실제 몸체 사각형과 사람 몸 상자(0.5×0.4 m)가 겹친 경우.
  - AMR이 그쪽으로 0.1 m/s 넘게 가고 있었거나 회전 중이었으면 **충돌**(AMR 잘못)이다.
  - 그 밖(서 있는 AMR에 사람이 걸어와 닿음)은 접촉이다.
- **AMR이 다가감**: 사람 위치는 그대로 두고, AMR이 0.1 s 동안 움직여 거리가 줄어든 경우.
- **작업자 모델**:
  - 걷기 0.6–1.2 m/s, 점검 20 s–2 min.
  - 움직이는 AMR이 1 s 안에 지나갈 자리(0.5 m 여유)로는 들어가지 않고 기다린다.
  - 걷기의 10%는 부주의해서 그대로 들어간다. AMR 쪽 안전 확인용이다.

### 속도와 정밀도 맞바꿈 (6시간 시뮬)

| 버전 | 시간당 운반 | 시간초과 | 충돌 | 도킹 각 최대 |
|---|---|---|---|---|
| 1355ac5 (센서 주기) | 107 | 1 | 0 | 35° (서쪽 칸 후진 진입) |
| 92948c3 (도킹 직선 3×옆거리) | 85.7 | 7 | 0 | 1.8° |
| **105e2c7 (1.5×옆거리, 최종)** | **96.3** | **4** | **0** | **2.3°** |
| 1.0×옆거리 (비채택) | 97.8 | 3 | 1 | 3.7° |

## 파일

| 파일 | 역할 |
|---|---|
| `src/dispatch/fbr_nav/` | 회피 본체: 지도, 감지(라이다·D455 융합), 전역·지역 계획, 2대 교통, 주행 상태기계 |
| `src/dispatch/isaac_control/isaac_nav.py` | `NavFleet`: 실행기·시뮬 공용 래퍼. 센서 주기, 10 Hz 제어, 안전 감시(`safety_check`) |
| `src/dispatch/isaac_control/isaac_amr_executor.py` | Isaac 실행기: `/fabflow/amr_cmd` 를 받아 움직이고 `/fabflow/amr_status` 를 발행 |
| `src/dispatch/isaac_control/protocol.py` | 명령·상태 JSON 형식 |
| `src/dispatch/isaac_control/continuous_jobs.py` | 연속 운반 배정 규칙 (스토커 최대 적재 → 장비 배달·회수) |
| `src/dispatch/isaac_control/continuous_test.py` | Isaac 연속 운반 시험 클라이언트 |
| `src/dispatch/sim/workers.py` | 규칙 기반 작업자·카트 모델 |
| `src/dispatch/sim/continuous.py` | 오프라인 연속 운반 시뮬 (실행기와 같은 NavFleet) |
| `run/phase1_executor.sh` | 1차 조건 실행기 |
| `run/continuous_test.sh` | 시험 클라이언트 |

`fbr_nav/` 의 주요 파일:

- `costmap.py`: 지도
- `perception.py`: 감지
- `global_planner.py`: 전역 계획
- `local_planner.py`: 지역 계획
- `traffic.py`: 2대 교통 조정
- `navigator.py`: 주행 상태기계

## 실행 (저장소 루트, ROS_DOMAIN_ID 151)

```bash
# 터미널 1: Isaac 실행기 (1차 조건). "AMR 2대 준비" 가 뜨면 준비 완료
./run/phase1_executor.sh 1          # 인자 = 작업자 시드

# 터미널 2: 연속 운반 시험 (분). 지표는 tmp/continuous_isaac.jsonl 에 기록
./run/continuous_test.sh 25

# 오프라인 (Isaac 없이)
cd src/dispatch
python3 -m pytest -q tests
python3 -m sim.continuous --minutes 30 --seeds 1 2 3 4 5 6 7 8 9 10 11 12 --jobs 12 --workers 1 --no-clutter --out /tmp/cont
```

실행기 옵션:

- `--avoid off|lidar|vision|fusion`: 기본 스크립트는 fusion을 쓴다. off는 기존 키네마틱 경로다.
- `--obstacles none|demo|workers`
- `--workers N`
- `--seed`
- `--sensors raycast|ros`

## 다른 모듈이 쓰는 인터페이스

토픽은 모두 `std_msgs/String` 에 JSON을 담는다 (`isaac_control/protocol.py`).

### `/fabflow/amr_cmd` (관제 → AMR)

모든 명령의 공통 필드는 `{cmd_id, robot, type, ...}` 이다.

| type | 필드 | 동작 |
|---|---|---|
| `MOVE` | `stop` (예: `"Stop05"`, `"home"`, `"charger"`) 또는 `pose{x,y,yaw°}` | 회피를 켜면 `path` 는 쓰지 않는다 |
| `MOVE` | `priority: "HOT"` | 핫 랏 우선 |
| `MOVE` | `payload_kg` (0–20) | 적재 무게. 무거울수록 최고속·가감속을 낮춘다 |
| `PICK` / `PLACE` | `port`, `port_xyz`, `foup`, `slot` (S1–S4) | 지금은 팔 없이 FOUP 위치만 옮겨 보인다 |
| `CANCEL` | — | 지금 명령을 멈추고 그 자리에서 대기 |

- `PICK`/`PLACE`: 팔 담당 코드는 `ArmHook.run()` 자리에 넣는다.
- `payload_kg` 를 빼면 POD에 실린 FOUP 수 × 5 kg로 계산한다.

### `/fabflow/amr_status` (AMR → 관제)

- 5 Hz로 발행하고, 명령이 끝나면 한 번 더 보낸다.
- 필드는 `{robot, state, x, y, yaw, t, cmd_id, progress, rack, reason, nav}` 이다.
- `state` 값: `IDLE` / `MOVING` / `PICKING` / `PLACING` / `DONE` / `FAILED`

`nav` 필드는 회피를 켰을 때만 붙는다:

- 주행 상태: `state`
- 계획 경로: `plan`
- 양보 상대: `yield_to`
- 감지 장애물: `obstacles`
- 누적 지표: `estop_ev`, `stops`, `stop_s`, `yield_s`, `dist`, `drive_s`
- 적재: `payload_kg`
- 실행기 안전 감시: `safety` = `{collisions, contacts, gap_viol, min_gap, min_person}`

## 알려진 한계

1. 시간초과가 드물게 남는다. 6시간에 4건이며, 좁은 E열(Stop04–08)·서쪽 칸 접근에서 작업자가 접근점·회전 자리에 서 있을 때 생긴다. 300 s 뒤 `FAILED` 가 되고, 시험 클라이언트는 다시 배정한다.
2. 데모 상자를 둔 3구간 replay(`sim.isaac_replay --sweep`)는 16–23/24 통과다. 센서 주기 값에 민감하고, 실패는 모두 테이블·사람 옆 늦은 도착(150 s 초과)이다. 충돌·간격 위반은 0이다. 1차 범위(상자 없음) 밖이다.
3. 주행 속도는 보수적이다 (평균 0.24 m/s, 최고 1.0 m/s). 운반 시간의 절반 가까이가 접근·정렬·도킹·출발이다. 사람 근처에서는 걷는 사람 예측 여유 0.3 m 와 회전 쓸림 검사 때문에 기다린다.
7. AMR 이 사람 쪽으로 다가가 0.3 m 안에 드는 일은 6시간 약 130회다. 대부분 0.29–0.30 m 경계다. 0.2 m 안은 2회, 0.1 m 안은 0회다.
4. 라이다만 쓰면 낮은 바닥 물체를 못 본다. 기본은 fusion이고, lidar-only는 S3/S4 장면에서 각 1회 충돌한다.
5. 키네마틱 주행이다 (물리 timeline은 돌리지 않는다). PICK/PLACE는 표시만 한다.
6. `--sensors ros` (실제 LiDAR·D455 토픽)는 이번 연속 시험에 쓰지 않았다. 시험은 raycast로 했다.
