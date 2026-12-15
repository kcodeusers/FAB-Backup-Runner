# 2차 통합: AMR 2대 + 팔·비전 + 관제 (integrate/2amr-final)

AMR 2대가 관제 자동 배차를 받아 Pod 를 운반한다. 팀 주행 실행기와 fbr_nav(경로·회피·2대 교통), 각 로봇의 팔과 비전이 함께 돈다. 모두 Isaac Sim 한 장면에서 돌리고, 작업자 1명이 섞여 다닌다.

- 결과 · 회차별 KPI: [`docs/results/integration_2nd_2amr.md`](../results/integration_2nd_2amr.md)
- 기준 커밋: `038653a` (메카넘 없음). 팀원 원본 파일(팀 실행기, 희범 1차 팔 코드, 관제)은 고치지 않았다. 바꿔야 할 곳은 상속하거나 복사본으로 만들었다.

## 1. 사전 준비

| 항목 | 확인한 값 | 비고 |
|---|---|---|
| OS · GPU | Ubuntu 24.04, RTX 5080 Laptop, 드라이버 580.196.07 | 595 드라이버에서는 Isaac Sim 5.1 이 죽음 |
| ROS 2 | Jazzy (`/opt/ros/jazzy`) | |
| Isaac Sim | 5.1, **`~/isaacsim`** | 다른 위치는 `FAB_ISAAC_SIM`에 지정 |
| Isaac ROS 브리지 | `~/isaacsim/exts/isaacsim.ros2.bridge/jazzy/lib` | 런처가 `LD_LIBRARY_PATH` 로 넣음 |
| uv | 관제 백엔드 실행 (`uv run uvicorn`) | `app/backend/.venv` 는 `uv sync` 로 만듦 |

### 1-1. 인터페이스 빌드 (fab_interfaces: DeviceJob · LoadPods · UnloadPods)

```bash
cd <저장소 루트>
source /opt/ros/jazzy/setup.bash
colcon --log-base log-python build --base-paths src --packages-select fab_interfaces \
  --build-base build-python --install-base install-python --symlink-install
```

`install/` · `build/` · `log/` 는 커밋하지 않는다 (`.gitignore`).

### 1-2. 비전 가상환경 `.venv_vision`

비전 서버는 Isaac 이나 ROS 의 파이썬과 섞지 않고, 따로 만든 가상환경(Python 3.12)에서 돈다. 팔 실행기와는 파일(`req_*.npz` → `res_*.json`)로만 주고받는다. 자세한 내용은 `src/vision/pod_vision/ENV.md` 를 보면 된다.

```bash
cd src/vision/pod_vision
python3 -m venv .venv_vision
.venv_vision/bin/pip install --upgrade pip
.venv_vision/bin/pip install torch==2.11.0 torchvision==0.26.0 --index-url https://download.pytorch.org/whl/cu128
.venv_vision/bin/pip install -r requirements.txt
```

가중치 `runs/bench_v2/weights/yolo/weights/best.pt` 는 저장소에 들어 있다. `.venv_vision` 는 커밋하지 않는다.

### 1-3. 관제 백엔드

```bash
cd app/backend && uv sync
```

## 2. 실행 (실행 순서별)

모든 명령은 `src/dispatch` 에서 실행한다. 시험용 암호·토큰과 DB 는 **저장소 밖** 폴더(예: `~/fbr_runs/X`)에 둔다. 아래에서 `X` 는 회차 이름이다.

```bash
cd src/dispatch
mkdir -p ~/fbr_runs/X
```

**① 시험용 운영자 암호 · bridge 토큰 만들기** (처음 한 번. 파일 권한 600)

```bash
python3 integ/tools/fleet_demo.py secrets ~/fbr_runs/X/secrets.json      # secrets.json + bridge_tokens.json
```

**② 관제 백엔드** (`FAB_FLEET=1`, 포트 8010, 새 DB). 터미널 1에서 계속 띄워 둔다.

```bash
python3 integ/tools/fleet_demo.py api ~/fbr_runs/X/secrets.json ~/fbr_runs/X/fleet.sqlite3 --port 8010
```

`fleet_demo.py api` 는 아래 환경변수를 넣고 `uv run uvicorn app.main:app --port 8010` 을 띄운다.
- `FAB_FLEET=1`
- `FAB_AMRS=amr_1,amr_2`
- `FAB_DB`
- `FAB_OPERATOR_PASSWORD`
- `FAB_BRIDGE_TOKENS`

**③ Isaac + 로봇별 프로세스 한 번에 띄우기** (터미널 2. 창을 보려면 `--gui`)

```bash
python3 integ/run_fbr_trial.py --output ~/fbr_runs/X/run1 --trial-profile integ/config/fbr_two_smoke.json \
  --domain-id 171 --gui --contacts --fleet --integrated --workers 1 --worker-seed 7 --worker-block-prob 0.5 --shots 5 \
  --arm-stops s1_shelf_N0_C0,s7_shelf_E1_C0,tool1_tool_EPR10,tool2_tool_EOX10,tool3_tool_LST10,tool4_tool_DOX10 \
  --bridges http://127.0.0.1:8010 --bridge-tokens ~/fbr_runs/X/bridge_tokens.json
```

런처(`integ/run_fbr_trial.py`)가 아래를 차례로 띄운다. 따로 띄우지 않는다. 각 프로세스의 로그는 `run1/run/<이름>.log` 에 남는다.

| 순서 | 프로세스 (로그 이름) | 로봇마다 | 하는 일 |
|---|---|---|---|
| 1 | `vision_amr_01/02` | ✓ | 비전 서버 (`.venv_vision`, `tools/pod_bench/vision_server.py`, YOLO pose H2G) |
| 2 | `load_server_amr_01/02` | ✓ | `src/manipulation/load_server.py --amr amr_1/2` : LoadPods/UnloadPods 액션 → 팔 명령 |
| 3 | `isaac` | 하나 | `~/isaacsim/python.sh integ/isaac/integrated_main_2amr.py` : 장면, 바퀴 물리, RTX 라이다, 팔 2대, 카메라, 작업자 |
| 4 | `fbr_nav` | 하나 (2대 담당) | `python3 -m integ.fbr_nav_node --robots amr_01 amr_02` : Nav2 자리 (경로·회피·2대 교통) |
| 5 | `observer`, `nav_trace`, `tf_readiness`, `lidar_probe` | ✓ | 팀 관측 · 준비 확인 도구 (그대로) |
| 6 | `executor`, `amr_02_executor` | ✓ | `integ/executor_backend_2amr.py` : 팀 실행기 + 관제 모드 출발 허가 · 사람 검사 |
| 7 | `bridge_amr_1/2` | ✓ (1:1) | `app/backend/bridge.py` (`FAB_FLEET=1`, `FAB_BRIDGE_AMRS=amr_N`) : 관제 HTTP ↔ ROS 2 |

`run1/run/arm.log` 에 "팔 실행기 준비"가 2번 찍히고 `run1/run/executor.log` 가 생기면 준비가 끝난 것이다. Isaac 시작에는 몇 분 걸린다.

**④ 관제 자동 배차 (연속 시험)** — 터미널 3

```bash
python3 integ/tools/fleet_demo.py auto ~/fbr_runs/X/secrets.json --pod P1:s1:Slot_4 --pod P2:s7:Slot_4 \
  --tools tool1,tool2,tool3,tool4 --minutes 300 --seed 2 --pick random
```

Pod 2개를 스토커 s1 · s7 에 등록한다. AMR 이 출발 허가를 받을 때마다 다음 운반(스토커 → 장비, 장비 → 장비)을 관제 API 로 요청한다.
- `--pick far`: 가장 먼 장비로 보낸다. 두 대가 같은 통로를 마주 보고 지나가게 된다.

진행 보기:

```bash
python3 integ/tools/fleet_demo.py watch ~/fbr_runs/X/secrets.json
```

**⑤ 측정 (KPI)** — 돌리는 중이나 끝난 뒤

```bash
python3 integ/tools/run_kpi.py ~/fbr_runs/X/run1        # run1/kpi.json
```

아래 항목을 계산한다.
- 접촉: 닿음(touch), 근접(near)
- AMR 간격 최소
- 로봇별 도킹 수 · FAULT · 가장 긴 한 상태
- 작업자 최소 거리 · 겹침

팔 결과는 `run1/run/arm.log` 에서 셀 수 있다 (`'ok': True` / `'ok': False`).

**⑥ 종료 · 정리** (자기가 띄운 것만)

```bash
pkill -f "fleet_demo.py auto"                                    # 배차 멈춤
pkill -TERM -f "run_fbr_trial.py --output $HOME/fbr_runs/X/run1"  # 런처 → 띄운 프로세스 모두 정리
# 관제 백엔드: 터미널 1에서 Ctrl+C
```

- 한 ROS 도메인(`--domain-id`)에는 **Isaac 실행기/시험 클라이언트 한 벌만** 띄운다. 두 벌이 섞이면 명령·토픽이 엉킨다.
- 런처가 DDS 를 `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, `FASTDDS_BUILTIN_TRANSPORTS=UDPv4`, `RMW_IMPLEMENTATION=rmw_fastrtps_cpp` 로 맞춘다. 밖에서 토픽을 볼 때도 같은 값을 써야 한다.

## 3. 전체 흐름

```mermaid
flowchart LR
  D["자동 배차<br/>fleet_demo.py auto"] -- "운반 요청 (HTTP)" --> A["관제 백엔드<br/>app/backend (FAB_FLEET=1, :8010)"]
  A -- HTTP --> B1["bridge amr_1"]
  A -- HTTP --> B2["bridge amr_2"]
  B1 -- "DeviceJob<br/>/fabflow/amr_1/run_job" --> E1["executor_backend_2amr<br/>(팀 실행기 상속) amr_01"]
  B2 -- "DeviceJob<br/>/fabflow/amr_2/run_job" --> E2["executor_backend_2amr amr_02"]
  E1 -- "NavigateToPose<br/>/amr_01/navigate_to_pose" --> N["fbr_nav_node<br/>(2대 한 프로세스)"]
  E2 -- "/amr_02/navigate_to_pose" --> N
  N -- "/amr_0N/cmd_vel_nav" --> E1 & E2
  N -- "/amr_0N/local_costmap/costmap_raw<br/>/amr_0N/fbr_nav/people" --> E1 & E2
  E1 & E2 -- "/amr_0N/cmd_vel<br/>(안전 검사 · 도킹)" --> I["Isaac<br/>integrated_main_2amr.py<br/>바퀴 · 라이다 · 팔 · 카메라 · 작업자"]
  I -- "odom · scan · tf · /clock" --> N & E1 & E2
  B1 -- "LoadPods / UnloadPods<br/>/fabflow/amr_1/load · unload" --> L1["load_server amr_1"]
  B2 --> L2["load_server amr_2"]
  L1 & L2 -- "/fabflow/amr_N/arm/cmd" --> I
  I -- "req_*.npz" --> V["vision_server ×2<br/>(.venv_vision)"]
  V -- "res_*.json" --> I
  I -- "/fabflow/amr_N/arm/status" --> L1 & L2
  B1 & B2 -- "상태 보고" --> A
```

한 번의 운반 순서:

```
관제 배차 (Pod · 목적지 정함)
 → bridge: DeviceJob (스토커/장비 정차로 이동)
 → executor: 접근점까지 NavigateToPose → fbr_nav 경로·회피·2대 교통 → cmd_vel_nav
 → executor: 팀 도킹 (접근점에서 후진 0.04 m/s, 도킹 장애물 검사 + 도킹 칸 사람 검사) → DOCKED
 → bridge: LoadPods (적재) 또는 UnloadPods (하역) → load_server → 팔 명령
 → Isaac 팔: 비전 촬영(최대 --shots 장, 충돌 검사 계획) → 집기 → 랙/포트에 놓기 → 접기(stow)
 → executor: 접기 성공 받은 뒤 출발 허가 → UNDOCKING → 다음 DeviceJob
 → bridge: 관제에 결과 보고 (loaded / unloaded / load_failed …) → 관제가 다음 운반 배차
```

## 4. 이름 · 토픽 · 액션

| 쪽 | 1번 로봇 | 2번 로봇 |
|---|---|---|
| 팀 런타임 · fbr_nav · Isaac (`amr_[0-9]{2}`) | `amr_01` (`/World/FABMOVER_01`) | `amr_02` |
| 관제 · bridge · 팔 | `amr_1` | `amr_2` |

| 이름 | 종류 | 누가 → 누구 |
|---|---|---|
| `/fabflow/amr_N/run_job/_fab_job/{goal,cancel,result}` | ROS 2 작업 서비스 | bridge → executor (팀 DeviceJobServer) |
| `/fabflow/amr_N/load`, `/fabflow/amr_N/unload` | 액션 `LoadPods` / `UnloadPods` | bridge → load_server |
| `/fabflow/amr_N/arm/cmd` → `/fabflow/amr_N/arm/status` | `std_msgs/String` (JSON) | load_server ↔ Isaac 팔 실행기 |
| `/fabflow/amr_N/alert` | `std_msgs/String` (JSON) | executor → (관제 쪽은 아직 안 받음, 아래 한계) |
| `/amr_0N/navigate_to_pose` | 액션 `nav2_msgs/NavigateToPose` | executor → fbr_nav |
| `/amr_0N/cmd_vel_nav` | `Twist` | fbr_nav → executor |
| `/amr_0N/cmd_vel` | `Twist` | executor(유일한 발행자) → motion_limiter → 바퀴 |
| `/amr_0N/local_costmap/costmap_raw` | `nav2_msgs/Costmap` (5 Hz) | fbr_nav → 팀 도킹 장애물 검사 |
| `/amr_0N/fbr_nav/people` | `String` JSON `[[x, y, r], …]` | fbr_nav → executor (사람 검사 · 알림) |
| `/amr_0N/fbr_nav/status` | `String` JSON | fbr_nav 상태 |
| `/amr_0N/{bt_navigator,map_server,planner_server,controller_server,behavior_server}/get_state` | 서비스 | fbr_nav 가 항상 active 로 답함 (팀 준비 확인용) |
| `/amr_0N/odom`, 라이다 scan, `/tf`, `/clock` | | Isaac → 모두 |

정차 이름은 관제 `station_table.json` 36곳을 팀 실행기 정차로 그대로 쓴다 (`station_id` 같음). 팔이 일하는 정차는 `--arm-stops` 에 적은 6곳이다.

## 5. 파일 위치와 역할

**이 브랜치에서 새로 만들거나 바꾼 것**

| 파일 | 역할 |
|---|---|
| `src/dispatch/integ/run_fbr_trial.py` | 런처. 팀 실행기 프로필 복사, Isaac · fbr_nav · executor · 팔 · 비전 · bridge 를 띄우고 정리 |
| `src/dispatch/integ/config/fbr_two_smoke.json` | 2대 시험 프로필 (로봇, 정차, 라이다, 도킹 설정) |
| `src/dispatch/integ/fbr_nav_node.py` | fbr_nav 를 Nav2 처럼 보이게 하는 ROS 노드 (액션 · cmd_vel_nav · costmap_raw · people · get_state) |
| `src/dispatch/integ/executor_backend_2amr.py` | 팀 실행기 상속 (관제 모드). 팔 접기 뒤 출발 허가, odom 끊김 10 s, 도킹 칸 사람 검사, 사람 갇힘 빠져나가기, `blocked_by_person` 알림 |
| `src/dispatch/integ/dock_lane.py` | 도킹 칸 · 차체 테두리 거리 계산 (사람 검사용) |
| `src/dispatch/integ/executor_load_2amr.py` | 팔 적재 실행기 보조 |
| `src/dispatch/integ/isaac/integrated_main_2amr.py` | 희범 1차 `integration_1st` 의 2대용 **복사본**. 팔 · 카메라 · 비전 집기/놓기, 로봇별 랙 칸, 비전 다시 찍기(충돌 검사 계획), 작업자 |
| `src/dispatch/integ/tools/fleet_demo.py` | 시험용 암호 · 관제 백엔드 띄우기 · 운반 요청 · 자동 배차 · 보기 |
| `src/dispatch/integ/tools/run_kpi.py` | 회차 KPI 계산 |
| `src/dispatch/integ/tests/fake_base.py` | 오프라인 시험용 가짜 차체 |
| `src/dispatch/fbr_nav/` (`navigator.py`, `perception.py`, `traffic.py`, `local_planner.py`, `costmap.py`) | 경로 · 감지 · 사람 판별/기억 · 2대 교통 · 회피 |
| `src/dispatch/sim/workers.py` | 규칙 기반 작업자 모델 (걷기 ↔ 점검, 시드로 재현). 오프라인과 Isaac 이 같이 씀 |
| `src/dispatch/sim/continuous.py` | 오프라인 연속 운반 시뮬 (시드 여러 개, KPI) |
| `src/dispatch/isaac_control/isaac_nav.py` 외 | fbr_nav ↔ Isaac 연결, 연속 시험 도구 |
| `src/dispatch/tests/test_fbr_nav.py`, `test_dock_lane.py` | 오프라인 시험 |
| `docs/results/integration_2nd_2amr.md` | 회차별 결과 |

**그대로 쓰는 팀원 파일 (수정 안 함)**

| 파일 | 담당 |
|---|---|
| `src/navigation/tests/navigation_base.py`, `scripts/motion_limiter.py`, `tests/nav_profile/executor.py`, `device_job_server.py` | 팀 주행 (바퀴 물리, 라이다, 실행기 상태, 도킹, safety) |
| `src/manipulation/load_server.py` | LoadPods / UnloadPods |
| `src/vision/pod_vision/` | 비전 서버 · 가중치 |
| `app/backend/` (`bridge.py`, `app/`) | 관제 · bridge |
| `isaacpjt/amr_arm/` | Isaac 장면 · 로봇 자산 |

참고: `app/backend/app/services/dispatch.py` 의 핫 랏 AI 배차 훅과 `run/` 폴더 스크립트는 2차 통합 이전에 이 브랜치로 병합된 회피 브랜치(`avoid-2amr-v2`)에서 온 것이다. 2차 통합 작업에서는 관제 코드를 바꾸지 않았다.

## 6. 주요 옵션 · 환경변수 (기본값)

| 이름 | 기본 | 뜻 |
|---|---|---|
| `FBR_STAND_PAD` (env, fbr_nav) | **0.2** m | 주행 계획에서 멈춰 선 사람에게 두는 여유. 지나갈 틈이 없으면 줄이지 않고 기다린다 (→ `blocked_by_person` 알림) |
| `--person-pad` (fbr_nav_node) | 0.2 m | 팀 도킹 검사용 `costmap_raw` 에서 사람을 넓히는 여유 |
| `--dock-person-guard` (executor) | 1 | 도킹 칸에 사람이 있으면 그쪽으로 움직이지 않음 |
| `--dock-retreat` / `FBR_DOCK_RETREAT` | **1** | 도킹 칸에 사람이 10 s 넘게 있으면 도킹을 멈추고 앞으로 빠짐 → 칸이 3 s 비면 다시 도킹 |
| `--dock-retreat-extra-m` / `FBR_DOCK_RETREAT_EXTRA_M` | 1.2 m | 빠질 때 접근점보다 더 빠지는 거리 (작업자가 나갈 틈) |
| `--odom-stall-s` (executor) | 10 s | odom 이 끊기면 정지, 이만큼 끊기면 FAULT (팀 기본 1 s, Isaac 실시간 0.3배라 늘림) |
| `--shots` (런처 · Isaac) | 3 (시험은 5) | 비전 다시 찍기 포함 최대 장수 (손목 ±4°, ±8°, 계획 실패 자세는 건너뜀) |
| `--grip-margin` | 0.008 m (희범 기본) | 팔 계획 그리퍼 여유 (우리 복사본만) |
| `--workers` / `--worker-seed` / `--worker-block-prob` | 0 / 1 / 0.15 | 작업자 수 · 움직임 시드 · 정차칸 앞을 막고 머물 확률 (시험은 1 / 7 / 0.5) |
| `FBR_WORKER_SCENE="x,y,초"` | 없음 | 시험 장면: 작업자 0 이 AMR 이 가까이 오면 그 도킹 칸에 들어가 지정 시간 동안 안 비킴 |
| `--domain-id` | 157 (시험은 171) | ROS 도메인 |
| 팀 최종 도킹 속도 | 0.04 m/s | 팀 값, 바꾸지 않음 |

작업자 외 장애물(카트 · 트레이 · 상자)은 Isaac 에서 끈다 (`clutter=False`, 2026-12-14 결정).

**주행 감지 센서**: 2차 Isaac 통합의 주행 감지 · 사람 판별 · 회피는 **RTX 라이다(앞 · 뒤, `/amr_0N/lidar_front/scan` · `lidar_rear/scan`)만** 쓴다.
- fbr_nav_node 는 `fusion` 모드로 차체 깊이 카메라 4개(`/amr_0N/camera_{front,rear}_{plusY,minusY}/depth/image_raw`)도 구독한다.
- 하지만 Isaac 통합 복사본(`integrated_main_2amr.py`)이 이 토픽을 내보내지 않는다. 23회차에서 확인한 결과, 발행자가 0이었고 15초 동안 받은 메시지도 0이었다. 같은 15초 동안 라이다는 75번 들어왔다.
- 22회차 fbr_nav 사람 진단 306건도 모두 라이다에서만 본 칸이었다.
- 오프라인 시뮬(`sim.continuous`, pytest)은 라이다 + 깊이 카메라를 둘 다 모사한다(광선 투사).

## 7. 오프라인 시험 (Isaac 없이)

```bash
cd src/dispatch
python3 -m pytest -q tests                                          # 31개
PYTHONHASHSEED=1 python3 -m pytest -q tests/test_fbr_nav.py -k fleet_glue
nice python3 -m sim.continuous --minutes 20 --seeds 1 2 3 --jobs 3 --workers 1 --no-clutter   # 2차 조건 (작업자 1명, 장애물 없음)
```

- `test_isaac_fleet_glue` 의 정답은 '도착' 또는 '사람 때문에 안전하게 기다림'이다. 로봇이 스스로 사람에게 0.2 m 안으로 다가가면 실패한다. 결과는 해시 시드에 따라 달라서 1–8 로 확인했다.
- `sim.continuous` 의 기본값은 작업자 2명, 카트 · 트레이 켬이다. 결과 문서의 오프라인 3시드 수치는 이 기본값으로 낸 것이다.

## 8. 결과 요약

연속 4 · 8 · 16 · 20 · 22회차 통과 (Isaac 시뮬 20분). 22회차 수치는 아래와 같다.
- 적재 12 · 하역 11
- 팔 실패 · FAULT · 닿음 · 근접 0
- AMR 간격 최소 0.67 m, 사람 최소 0.12 m

자세한 내용은 [`docs/results/integration_2nd_2amr.md`](../results/integration_2nd_2amr.md) 에 있다.

## 9. 알려진 한계

- **배차가 같은 장비 사이를 왕복함**:
  - Pod 2개와 팔 작업 장비 4대뿐이라, 다른 Pod 가 놓인 장비와 다른 AMR 이 예약한 장비를 빼면 갈 곳이 거의 늘 1곳이다.
  - 22회차 기록: P1 은 tool2 ↔ tool4, P2 는 tool1 ↔ tool3 을 오감.
  - 도착지에 스토커 · 선반 반납을 섞거나, Pod 또는 팔 작업 정차를 늘려야 한다 (아직 안 고침).
- **AMR 이 서 있는 시간의 대부분은 도킹과 팔 작업**: 22회차 시뮬 1207 s 중 도킹 약 490 s, 팔 작업 약 500 s, 일 없음 8 s.
  - 팀 최종 도킹이 0.04 m/s 로 1.2 m 를 후진해서 정차마다 약 36 s 걸린다 (팀 값).
- **Isaac 이 가끔 멈춤**: 21회차는 시뮬 398 s 에 /clock 이 끊겼다 (팔 2대가 동시에 하역을 시작한 순간). 같은 시드의 22회차에서는 재현되지 않아 원인을 아직 모른다.
- **실시간 0.3배**: 2대 + 카메라 2 + YOLO 2 + 팔 계획을 함께 돌려서 시뮬 20분에 실제 약 70분 걸린다.
- **사람 관련**:
  - 사람 갇힘 빠져나가기는 도킹 선을 따라 곧게만 움직인다. 작업자의 출구가 실제로 열리는지는 칸 모양 기준으로 아직 확인하지 않았다.
  - 작업자가 막히면 10 s 뒤 비켜 주는 것은 시뮬 가정이다. 실제 사람은 안 비킬 수 있어서, AMR 은 30 s 넘게 막히면 `/fabflow/amr_N/alert` 로 알린다.
  - 관제 `Report` 에는 알림 칸이 없어 화면까지는 가지 않는다. 이승재님께 제안으로 남겼다.
- **팔**: 그리퍼와 장비 포트 받침의 근접 7–8 mm (힘 0) 는 희범 계획 여유 8 mm 그대로다.
- **비전**: AI 와 ICP 가 맞지 않으면 다시 찍는다. 5장 모두 실패하면 관제에 `load_failed` 를 보내고 Pod 확인이 필요해진다.
- **주행 감지는 라이다만**: 차체 깊이 카메라는 구독만 되고 Isaac 이 내보내지 않는다 (§6 아래 '주행 감지 센서'). 켜려면 Isaac 통합 복사본에서 카메라 출력을 켜야 한다. 2대면 카메라 8개가 늘어 지금(실시간 0.3배)보다 느려질 수 있다. 아직 켜지 않았다 (사용자 결정 대기).
- **경로가 박혀 있음**: Isaac 경로 `/home/rokey/isaacsim` 이 런처에 박혀 있다.
- **작업자 모델**: 규칙 기반이다 (걷기 ↔ 점검, 시드로 재현). 사건 기반(알람이나 점검이 있을 때만 장비로 감)은 아직 아니다.

기존 2-AMR 팔 실행은 차동구동용이다. 현재 메카넘 장면은 별도 작업 자세 제어 계약이 필요하다. 기존 차동구동 물리 시험을 재현하려면 검토된 차동구동 장면·로봇 에셋이 들어 있는 팀 체크아웃을 `--team-root`에 지정하고, 이 브랜치의 Python 인터페이스는 `FAB_IFACE` 또는 `install-python`으로 공급한다.
