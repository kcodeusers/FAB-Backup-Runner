# arm_planner — 팔 계획기 (Pod 싣기 · 내리기 동작 계획)

- **담당**: 최희범
- **하는 일**: Pod 자세와 목적지 칸을 받아 팔 관절 경로를 만든다 (IK · 충돌 검사 · 넣기 / 빼기 직선 · 팔 꺾임 선택)
- **상태**: 개인 작업 폴더(`~/workspace/semi_fab`)에서 옮긴 것(2026-12-14). 경로가 그 폴더 기준이라 이 위치에서 바로 실행되지는 않는다

같은 폴더의 `../load_server.py` 가 관제의 `LoadPods` · `UnloadPods` 를 받아 팔 실행기에 넘기고, 팔 실행기(`isaacpjt/scenarios/integration_1st`)가 이 계획기를 쓴다.

| 파일 | 내용 |
|---|---|
| `isaac/controllers/rack_shelf_controller.py` | 계획기 본체. 랙 ↔ 선반 · 장비 포트 옮기기, 후보 자세를 바꿔 가며 재시도 |
| `isaac/controllers/template_pick_controller.py` | 격자 템플릿: 명목 자리로 미리 계획한 동작을 비전이 준 Pod 자세만큼 옮겨 재사용 |
| `isaac/controllers/load_executor_controller.py` | 적재 명령 하나의 판단 (어디서 집고 랙 어느 칸에 넣을지, 결과 판정) |
| `isaac/common/fabmover2.py` | 로봇 · 그리퍼 · 랙 치수, 손목 목표 자세 |
| `isaac/common/self_collision.py`, `link_meshes.npz`, `link_spheres.npz` | 자기충돌 검사 (겉모양 메시 기준) |
| `isaac/common/arm_load.py`, `tools/torque_check.py` | 관절 토크 · 가반하중 검증 |
| `tools/template_grid.py` | 정차별 격자 만들기 (오프라인, CPU 여러 개) |
| `tools/unload_plans.py`, `unload_check.py` | 하역 동작 미리 계획 |
| `tools/shelf_col_stations.py`, `team_base_pkl.py`, `rack_state_pkl.py` | 정차별 계획 입력 만들기 |
| `tools/obs_*.py` | 관찰 자세 찾기 · 검증 |
| `tools/plan_sweep.py`, `self_interference.py`, `joint_map.py`, `grasp_tolerance.py` | 계획 일반화 시험 · 검증 도구 |

## 계획 데이터 `runs/stations/*.pkl` (40 MB, 바이너리)

위 도구로 만든 결과. 팔 실행기가 실행 때 읽는다. 다시 만들려면 CPU 로 수 시간이 걸려 같이 올림.

| 파일 이름 | 내용 |
|---|---|
| `<정차>.pkl`, `<정차>_tb.pkl` | 계획 입력: 그 정차에서의 로봇 · 랙 · 칸 좌표, 장애물 (`_tb` = 팀 로봇 팔 받침에 맞춘 것) |
| `<정차>_tb_grid.pkl` | 적재 격자: 칸 → 랙 칸 동작을 미리 계획한 것 |
| `<정차>_S3s4_tb…`, `_S2s43_tb…`, `_S1s432_tb…` | 랙에 이미 실린 상태(S4 / S4 · S3 / S4 · S3 · S2)에서의 입력 · 격자 |
| `<정차>_tb_unload.pkl` | 하역 계획: (랙 칸, 포트)마다 미리 만든 동작 |

정차 이름: 장비 `tool_EPR10` 등 · `stocker`(tool5), 스토커 `shelf_<선반>_C<열>` (s1 = N0 … s8 = E0)

## 알려진 한계 (2026-12-14)
- tool1 LP1 에서 격자 맞춤이 자주 실패해 전체 계획으로 넘어감 (느림)
- 동쪽 스토커 아래 칸은 랙 S4 로만 실림
