# dispatch — AI 배차 (3단계)

- **담당**: 이호연
- **하는 일**: 예약배차 · 핫 랏 우선/선점 · OHT 신호 기반 정체 예측 선배치 · 완료 후 다음 우선순위 재배정 · 모드 A vs C 실험
- **입출력**: `app/backend` 연습 팹 배차(AMR 1대, 스토커→tool_1)에서 `FAB_POLICY=ai`이면 `FAB_HOT_PODS` 핫 랏을 먼저 운반 (기본값은 기존 순서 그대로). 다중 차량 엔진(`backend_adapter.py`)은 대형 팹 시뮬용으로 유지

## 구조

| 파일 | 역할 |
|---|---|
| `fbr_dispatch/model.py` | Job·Vehicle·OHT 신호·배차 결과 데이터 구조, 작업 상태머신 (PLANNED → RESERVED → EN_ROUTE → CARRYING → DONE) |
| `fbr_dispatch/layout.py` | 스테이션 좌표·베이·대기 지점, AMR(바닥)·OHT(일방통행 루프) 이동 시간 |
| `fbr_dispatch/forecast.py` | 장비 남은 시간 → 미래 운반 작업 선등록 |
| `fbr_dispatch/congestion.py` | OHT 구간 점유·호이스트 정차·정지·합류 대기 → 베이 정체 위험도, OHT 통과 시간 배율 |
| `fbr_dispatch/cost.py` | ETA_OHT / ETA_AMR, 비용 = 우선순위×(지연 + Q-time 초과) + 빈 주행 + 선점 보유 + AMR 보조 바이어스 |
| `fbr_dispatch/dispatcher.py` | 롤링 배차(헝가리안), 예약 출발 시각 역산, 핫 랏 선점, 완료 후 재배정, 정체 베이 선배치 |
| `fbr_dispatch/policy.py` | 모드 A(OHT만, 요청 후 가까운 차) / 모드 C(통합) 생성 |
| `fbr_dispatch/backend_adapter.py` | `app/backend` Dispatch에 붙는 어댑터 |
| `fbr_dispatch/rail.py` | USD 레일 그래프를 1 m 셀로 나눈 OHT 네트워크, 레일 최단 경로·ETA |
| `tools/extract_rail_graph.py`, `data/rail_graph.json` | `fab_nnfc.usd`의 레일 Cube 248개·합류점 24개·OHT 24대 → 방향 그래프 (754 m, 합류 24·분기 23) |
| `sim/rail_sim.py` | 레일 셀 점유 OHT 시뮬: 셀당 1대, 호이스트·고장 정차 뒤 줄, 합류점 핫 랏 우선, 배경 OHT |
| `sim/fab_sim.py`, `sim/compare.py` | 1 s 스텝 팹 시뮬레이터, 시드 랜덤(초기 위치·처리 시간·핫 랏·배경 교통·OHT 정지) 몬테카를로 비교 |
| `tests/` | 배차 규칙 단위 테스트 |

## 실행

```bash
cd src/dispatch
python3 -m pytest -q tests                       # 단위 테스트
python3 sim/compare.py --seeds 30 --traffic 2.0 --oht 1   # 모드 A vs C (USD 레일 위)
```

USD 레일이 바뀌면 그래프를 다시 뽑는다 (`pip install usd-core` 또는 Isaac Sim `python.sh`):

```bash
python3 tools/extract_rail_graph.py ../../isaacpjt/fab_scene/fab_nnfc.usd data/rail_graph.json
```

관제 서버에서 AI 배차 사용 (핫 랏은 시연용 환경변수로 지정):

```bash
cd app/backend
FAB_POLICY=ai FAB_HOT_PODS=pod_05 uv run fastapi dev
```

의존성 없음 (scipy가 있으면 헝가리안에 사용, 없으면 내장 구현).

## 현재 한계

- backend는 장치당 작업 1개만 저장하므로 예약(RESERVED)은 엔진 안에만 있고, 출발 시점에 backend로 넘긴다.
- 핫 랏 지정은 `FAB_HOT_PODS` 환경변수. 화면·API로 지정하려면 backend에 엔드포인트 추가 필요(이승재님과 협의).
- 시뮬레이터는 AMR 통로 충돌을 모델링하지 않고, 정체 예측은 규칙 기반(v1)이다.
- USD 레일은 연결 정보 없이 Cube만 있어서 끝점 거리(0.2 m)로 연결을 복원했다. Cube +x 방향을 진행 방향으로 본다.

## 팀 3D 팹 그대로 (fab_nnfc.usd) — 기본 환경

`data/fab_nnfc.json` = `tools/build_nnfc_fab.py`가 팀 USD에서 읽은 그대로의 환경:
OHT 레일 755 m·합류점 24·OHT 24대(V00~V23 위치), 장비 100대 로드포트, 스토커 3, 베이 7(BaySigns 이름),
AMR 통로(MAIN·베이 통로·LOGI)와 충전·대기 자리. 가정은 장비 공정 종류(이름 앞글자)와 공정 시간뿐.
OHT는 레일 셀 위로만, AMR은 통로 그래프 위로만 움직이고 같은 로드포트를 두고 배차된다.

```bash
python3 tools/build_nnfc_fab.py ../../isaacpjt/fab_scene/fab_nnfc.usd data/fab_nnfc.json   # USD 바뀌면 (usd-core 필요)
python3 sim/view_full.py                                   # 평면 화면 A vs C (기본 nnfc)
python3 sim/compare_full.py --seeds 10 --scenario all      # base / breakdowns / busy / lean_oht
python3 sim/record_run.py --mode C --minutes 20 --out results/nnfc_C.json            # 3D 재생용 기록
~/isaacsim/python.sh src/dispatch/isaac_control/isaac_fab_replay.py --record src/dispatch/results/nnfc_C.json --speed 1
```
python3 tools/make_3d_view.py --breakdowns 12 --out results/fab3d.html   # 브라우저 3D 재생 (A/C 전환, 1배속 기본)
