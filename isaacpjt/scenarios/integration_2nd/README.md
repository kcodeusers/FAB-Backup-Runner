# integration_2nd — 2차 통합: 로봇 여러 대 통합 실행 (새 에셋 120 Hz 기준)

- **담당**: 최희범
- **하는 일**: 로봇 3대 작업 + 1대 충전소 대기로, 선반 적재 -> 장비 놓고 집기 -> 반납 선반 하역을 한 Isaac 에서 끝까지 돌린다
- **상태 (2026-12-16)**: 개인 작업 폴더(`~/workspace/semi_fab`)의 최신본을 옮긴 것. 경로가 그 폴더 기준이라 **이 위치에서 바로 실행되지는 않는다**
- **관제 운전**: `ros2 launch launch/fab.launch.py` ([launch/README.md](../../../launch/README.md))가 `src/fab_run/fleet.py`를 호출한다
  (예전 `run/auto_fleet.sh` -> `tools/run_control_trial.py`, 지금은 `legacy_integration/` 에 보관).
  2차 Isaac 팔 실행기와 FBR 주행을 사용하고, 관제가 이동·적재·하역 작업을 배정한다.
  관제 실행에는 레포의 팔 계획과 비전 경로를 사용한다. [관제 실행 절차](../../../run/README.md)

```
tools/full_run.sh 이름 "환경변수"
  └ tools/run_fleet_trial.py : Isaac · 주행 노드 · 로봇별 비전 서버 / 팔 서버 / 실행기를 띄움
       ├ isaac/integrated_main.py       : 팀 바퀴 물리 주행 + 팔 실행기 (첫 로봇 + 동료 로봇)
       ├ integration/fbr_nav_dual.py    : 주행 노드 하나가 로봇 전체 (Nav2 안 씀)
       │    └ integration/fbr_nav_v2/   : 12-15 주행 묶음(병진 혼합 · 직진 1.5) + 아래 수정
       └ integration/executor_load.py   : 팀 주행 실행기 + 정차마다 적재 / 하역 호출
distributed/ : 손목 비전 · 센서를 ROS 토픽 너머로 나눠 돌리기 (노트북 분리 구성 시험)
```

## 확인된 것 (Isaac, 4대 전체 실행, 2026-12-16)

| 항목 | 결과 |
|---|---|
| 새 에셋 (#55: 120 Hz · 롤러 접촉 구 16개) 그대로 | 3대 완주, 실제 910 s, 팔 작업 실패 0, 놓은 자리 0.1~0.4 mm, 손목 비전 모두 한 번에 통과 |
| 나눠 돌리기 (`distributed/`) | 손목 비전을 토픽으로(찍을 때만 0.4 MB, 통신 20~40 ms), 로봇 카메라 깊이 6줄기 10 Hz(62 Mbit/s)를 다른 자리에서 받아도 3대 완주. 위치 메시지 간격 그대로(32 ms) |
| 그리기를 필요한 장에만 (`FAB_RENDER_NEED=1`, `tools/run_base.env` 에 켜 둠): 손목 카메라가 켜진 때와 로봇 카메라가 읽을 차례(10 Hz)에만 그림 | 한 번 실행: 3대 완주, 실제 910 s -> 741 s, 주행 구간 한 장 49.9 -> 39.5 ms. 로봇 카메라 9.9 Hz · 위치 30 Hz 그대로, 팔 작업 실패 0, 놓은 자리 0.1~0.4 mm |
| 주행 수정 `FAB_HOLO_BRAKE=1` (실제 속도로 멈추는 거리 계산) · `FAB_HOLO_PRETURN=1` (가면서 미리 돌기) | 4대 실행 여러 번 완주 |

## 아직 안 된 것 · 알려진 문제

- **주행 안전**: 4대 실행 5번 중 2번 장비 모서리를 받음(굽은 길에서 바깥으로 밀림), 장비 옆 · 도킹한 로봇 앞을 0~3 cm 로 지난 적 있음.
  고치는 코드는 들어 있으나 **검증 전이라 기본은 꺼짐**: `FAB_HOLO_CURVE` · `FAB_HOLO_CLEAR`(길 기준 속도 한도), `FAB_PLAN_BODY` · `FAB_PLAN_SOFT` · `FAB_PLAN_RHARD_EXTRA`(길 짜기에 차체 모양 · 다른 로봇 자리 반영), `FAB_HOLO_TAIL`, `FAB_NAV_EGRESS`
- 도킹 직후 `stop_lost_waiting_work_permit` 가 가끔 남 (원인 미확인)
- 그리기를 별도 스레드로(`FAB_ASYNC_RENDER=1`, Isaac 비동기 렌더링): 켜도 한 장 시간이 그대로였음 (주행 구간 51.8 ms, 끈 실행 49.9 ms). 기본은 꺼짐
- 이 위치에서 실행되도록 경로 정리. 비전 가중치는 올리지 않음
- **새 주행 자세가 기본 (2026-12-16)**: 주행 자세 `-180,-90,-90,90,-90,0` 과 그 자세용 팔 계획 `runs/stations_dual_home`(파일 1,645개, 86 MB)을 함께 올림.
  `tools/run_base.env` 를 넣지 않아도 새 자세로 돎. 예전 자세(`125,-100,70.1,-100,-90,0`)로 돌리려면 `FAB_Q_DRIVE=old` 와 예전 계획 폴더(`FAB_STATIONS`)를 줌
- 12-16 추가: 비켜 설 자리를 허용 구역 안에서만 고름(구역 이탈 정지 3번의 원인, 3회 실행에서 정지 없음), 도킹 속도 스위치 `FAB_DOCK_V`(0.12 에서 실제 시간 794 -> 615 s, 도킹 오차 그대로, 2회 확인),
  비전 · 센서를 다른 노트북에서 띄우는 `distributed/laptop_vision.sh` · `laptop_sensors.sh`, 4대 모두 움직이는 `integration/fleet/four_move.json`. 그 밖에 기본 꺼진 시험용 스위치(`FAB_FOUP_SKIN`, `FAB_VIEW_FIXED`, `FAB_TIME_SCALE`)

## 관제 연결 전 구성 비교

| 기능 | 관제 쪽 (`integration_1st`) | 이 폴더 | 합칠 때 |
|---|---|---|---|
| 로봇 여러 대 구조 | `FleetArmHook` · `robot_io` | 첫 로봇 + 동료 목록(`--peers`) | 관제 쪽 구조를 바탕으로 |
| 실행기 | `tools/run_integrated_trial.py` (1차 통합 시험. 관제 운전은 `src/fab_run/fleet.py`) | `tools/run_fleet_trial.py` | 관제 실행기에 아래 기능을 옮김 |
| 스토커 재고 · 장비 주기 · 작업 허가 감시 | 있음 (`fab_stocker_inventory.py` · `fab_tool_cycle.py`) | 없음 | 그대로 유지 |
| 프레임 절감 (Fabric · 그리기 30 Hz · 찍을 때만 카메라 · 서 있는 로봇 물리 제외) | 없음 | 있음 (기본값) | 옮김 |
| 주행 | 팀 기준 주행 | 12-15 주행 묶음 + 수정 | 정해야 함 |
| 손목 비전 분리 · 로봇 카메라 | 없음 | 있음 | 옮김 |
| 작업 받기 | 관제가 실행 중에 줌 (`/fabflow/amr_N/run_job`) | 시작할 때 작업표(`integration/fleet/*.json`) | 관제 방식으로 |

자동 3방향 합치기를 해 보면 `integrated_main.py` 28곳 등 41곳이 겹친다. 줄 단위가 아니라 기능 단위로 옮겨야 한다.

## 관제와 이름 맞춤 (2026-12-16)

돌아가는 방식(주행 · 팔 · 비전 · 실행기)은 이 폴더 것을 그대로 쓰고, **이름만 관제와 같게** 맞춘다.

| 이름 | 관제 | 이 폴더 | 상태 |
|---|---|---|---|
| 로봇 | `amr_01` (주행) / `amr_1` (작업 · 팔), `/World/FABMOVER_01` | 같음 | 맞음 |
| 작업 주소 | `/fabflow/amr_N/run_job`, 팔 `/fabflow/amr_N/arm/cmd` · `status` | 팔 토픽 같음. 작업은 아직 시작할 때 작업표로 받음 | 작업 받기는 다음 단계 |
| 정차 이름 | `s1_N0_C0`, `tool6_EPR10_B`, `d1_E4_B_C0` | 예전 `s1_c0`, `tool6`, `d1_c0` -> **관제 이름으로 바꿈** | 맞춤 |
| 팔 정차 이름 | `shelf_N0_C0`, `tool_EPR10_B` | 같음 | 맞음 |
| 칸 · 포트 | 관제 `Slot_n`(= 층 x 4 + 열), `LP0` / `LP1` <-> 팔 쪽 `N0_L1_0`, `EPR10_B_LP0` | 팔 쪽 이름 사용 | 대응표 `integration/fleet/control_names.json` |
| 정차 좌표 · 팔 계획 | 저장소 계획 | 좌표 차 3~12 mm, 팔 계획 60개 중 59개 같음 | 맞음 |
| ROS 도메인 | 150 (`run/dual_trial.py` 기본) | 179 (`--domain-id` 로 바꿈) | 연결할 때 150 으로 |

확인 (Isaac, 4대 전체 실행 2번, 2026-12-16): 관제 정차 이름으로 3대 완주, 실제 734 s, 팔 작업 실패 0, 놓은 자리 0.1~0.3 mm.
다른 한 번은 첫 로봇이 시작 8 s 에 `pose_stale`(실행기가 위치를 한 번도 받기 전에 출발 단계로 넘어감)로 멈춤. 이름과 무관한 시작 타이밍 문제로 보이며 원인 미확인.

관제 실행에서는 이동 명령 `/fabflow/amr_N/run_job`, 브리지의 적재·하역과 접기 확인,
장비 공정 이벤트·재고 편집을 사용한다. 아래 독립 실행은 시작할 때 정한 작업표를 읽는다.

## 실행 (`~/workspace/semi_fab` 기준)

```bash
FLEET=integration/fleet/four_cam.json METHOD=H2C:yolo11s_pose WALL=2700 bash tools/full_run.sh 이름 "$(cat tools/run_base.env) FAB_HOLO_BRAKE=1 FAB_HOLO_PRETURN=1 FBR_HOLO_TURN_NEAR=7"
```

`integration/fbr_nav_v2/` 의 `holonomic.py` · `split_speed.py` 는 12-15 에 받은 주행 묶음이 원본이고(`CHANGES_v2_원본.md`), 그 위에 위 스위치들을 얹었다.
