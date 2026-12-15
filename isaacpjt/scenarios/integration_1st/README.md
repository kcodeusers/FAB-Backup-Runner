# integration_1st — 1차 통합: 주행 + 팔 + 비전 통합 시험

- **담당**: 최희범
- **하는 일**: 팀 주행(Nav2 · 도킹 실행기)과 팔 실행기 · 비전 · Action 서버를 함께 띄워 운반 한 건을 끝까지 돌린다
- **상태**: 개인 작업 폴더(`~/workspace/semi_fab`)에서 옮긴 것(2026-12-14). 경로가 그 폴더 기준이라 이 위치에서 바로 실행되지는 않는다

```
명령 (tools/fab_cmd.py s1 2 tool1)
  └ tools/run_integrated_trial.py : Nav2 · Isaac · 비전 서버 · Action 서버 · 시험 실행기를 띄움
       ├ integration/executor_load.py : 팀 주행 실행기 + 정차마다 LoadPods / UnloadPods 호출 (관제 bridge 자리)
       ├ src/manipulation/load_server.py : Action → 팔 명령 JSON 토픽
       └ isaac/integrated_main.py : 팀 바퀴 물리 주행 + 팔 실행기 (한 Isaac)
```

| 파일 | 내용 |
|---|---|
| `isaac/integrated_main.py` | 팔 실행기: `load_one` · `unload_one` · `stow`, 정차 오차 보정, 격자 / 미리 만든 계획 / 현장 계획 선택, 빈 칸 확인 |
| `integration/executor_load.py` | 시험 실행기 |
| `integration/check_*.json` | 장비별 점검용 시험 설정 예시 |
| `tools/fab_cmd.py` | 명령 한 줄로 운반 시험. `--list` 로 설비 이름, `--slot-check` 빈 칸 확인, `--follow` 따라가는 화면 |
| `tools/run_integrated_trial.py` | 시험 한 번 실행 |
| `tools/fab_watch.sh` | 팔 명령 · 상태 토픽을 한 줄씩 보여 주는 창 |
| `isaac/tasks/`, `isaac/common/`, `isaac/fab_data/`, `isaac/assets/` | 장면 구성에 필요한 것 |
| `assets/foup/foup_custom.usda` | 시험에 쓰는 Pod 모델 (손잡이 치수를 바꾼 사본). **비전 모델이 이 모양으로 학습됨** → 없으면 팀 `foup_200.usda` 로 떠서 인식이 안 됨 |

## 설비 이름 (팀 명칭 그림과 같음)

| 팀 명칭 | 장면 이름 | 팔 정차 이름 |
|---|---|---|
| tool1~tool4 | EPR10, EOX10, LST10, DOX10 | `tool_EPR10` 등 |
| tool5 | `/World/Stocker` | `stocker` |
| s1~s3 | N0, N1, N2 | `shelf_N0_C0` 등 (열마다 정차) |
| s4~s8 | E4, E3, E2, E1, E0 | `shelf_E4_C0` 등 |

## 다른 폴더에 기대는 것
- 팔 계획기 `src/manipulation/arm_planner`, 비전 `src/vision/pod_vision`, 주행 `src/navigation`

## 확인된 것 (Isaac, 2026-12-14)
- 스토커 s1~s8 적재, 장비 tool1~tool4 하역, 스토커 s3 반납(4개)
- 적재 `LoadPods` + 하역 `UnloadPods` 로 운반 한 건 완료 (s1 2개 → tool1)

## 아직 안 된 것
- 이 위치에서 실행되도록 경로 정리
- Isaac 을 띄워 둔 채 관제가 계속 명령하는 구성
- 관제 bridge 에서 `UnloadPods` 호출

## 기존 명령줄 적재·하역 시험

`tools/fab_cmd.py --list`로 예전 설비명과 선반 칸을 조회한다. `--dry-run`으로 선택한 작업의 정차 ID를 확인할 수 있다. 실제 실행에는 같은 정차 ID에 대한 루트 작업 기준 자세와 합의된 주행 자세 JSON을 `--work-profile`로 전달한다. 팔 계획은 저장소의 arm_planner에서 읽고, ROS 작업 통신은 공통 `install-python` 또는 `FAB_IFACE`를 사용한다.

## 메카넘 dual 장면에서 AMR 2대 시험

관제와 Isaac에서 같은 체크아웃의 `run/dual_trial.py`를 사용한다. `--amrs 2`는 `s1`, `s3`, `tool3`, `tool8`, `d1`, `d3`의 팔 정차점을 등록한다. 장면 시작 후 관제의 **Isaac 재고 추가**에서 `s1/Slot_5`와 `s3/Slot_5`에 각각 Pod를 넣으면 자동 배차가 빈 장비로 공급하고, 배출이 확인된 Pod를 완료 스토커로 회수한다. 관제가 두 대에 같은 설비를 동시에 배정하지 않으며, 실행 가능한 설비와 로봇 상태에 따라 목적지를 정한다.

관제 PC의 저장소에서 실행한다.

```bash
FAB_API_HOST=0.0.0.0 python3 run/dual_trial.py api --amrs 2
```

Isaac PC의 저장소에서 아래 초기화를 각각의 터미널에 적용한다. `FAB_URL`에는 관제 PC의 실제 LAN 주소를 입력한다. `FAB_IFACE`는 Jazzy에서 빌드된 `ament_python` 인터페이스의 설치 폴더이며, 기본 `install-python`을 쓰면 생략할 수 있다.

```bash
export ROS_DOMAIN_ID=150
export FAB_URL=http://192.168.1.20:8000
```

Isaac PC의 세 터미널에서 실행한다.

```bash
python3 run/dual_trial.py isaac --amrs 2
python3 run/dual_trial.py bridge --amrs 2 --amr amr_1
python3 run/dual_trial.py bridge --amrs 2 --amr amr_2
```

Isaac 명령에 `--prepare-only`를 붙이면 장면을 시작하기 전에 양쪽 Nav2 프로필, 팔 계획과 포트 바인딩을 검사할 수 있다. 런처가 안내한 경로의 `integration_readiness.json`에 준비 결과가 있고, 실행 로그는 첫 로봇의 `run/`과 두 번째 로봇의 `peers/amr_02/run/`에 기록된다. 두 AMR은 각자 이동·적재·하역 서버와 팔 접힘 상태 토픽을 사용하고, Isaac의 물리 시간과 재고·가공 상태를 공유한다.
