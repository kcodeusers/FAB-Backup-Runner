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
