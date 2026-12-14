# pod_vision — 손목 카메라 Pod 자세 추정 · 빈 칸 판정

- **담당**: 최희범
- **하는 일**: 그리퍼 카메라(Gemini 2) 사진 · 깊이로 Pod 6D 자세를 추정하고, 내려놓을 칸이 비었는지 판정한다
- **상태**: 개인 작업 폴더(`~/workspace/semi_fab`)에서 옮긴 것(2026-12-14). 경로가 그 폴더 기준이라 이 위치에서 바로 실행되지는 않는다

| 파일 | 내용 |
|---|---|
| `tools/pod_bench/vision_server.py` | 비전 서버. 팔 실행기가 보낸 사진으로 Pod 자세(키포인트 → PnP → ICP), 빈 칸 판정(`method="slot"`) |
| `tools/pod_bench/bench.py`, `classical.py`, `combo.py`, `speed.py` | 방식 비교: AI 5 + 일반 영상처리 2 + 하이브리드, 속도(FP16 · TensorRT) |
| `tools/pod_bench/make_crops.py`, `smoke.py`, `gt_check.py` | 2단계용 데이터, 소량 시험, 라벨 점검 |
| `tools/train_v2.py`, `eval_pod_v3.py`, `pod_convert.py`, `merge_pod_data.py` | 학습 · 평가 · 데이터 변환 |
| `isaac/pod_robot_datagen_main.py`, `slot_datagen_main.py`, `pod_datagen_main.py`, `shelf_datagen_main.py` | Isaac 에서 학습 데이터 찍기 (Task / Controller / main) |
| `isaac/tasks/`, `isaac/controllers/pod_*`, `shelf_label_controller.py` | 데이터 장면 · 라벨(키포인트 12개, 상자, 마스크) |
| `isaac/vision_loop_main.py`, `controllers/vision_loop_controller.py` | 비전 닫힌 고리 시험 (찍기 → 추정 → 계획 → 물리 재생 → 판정) |

## 쓰는 모델
- Pod 자세: YOLO11s-pose (키포인트 12개) → PnP → 깊이 ICP
- 빈 칸: YOLO11s-pose (`slot_empty` / `slot_occupied`, 키포인트 5개)

## 가중치 · 환경
- 통합 시험이 쓰는 가중치 2개를 같이 올림: `runs/bench_v2/weights/yolo/weights/best.pt`(Pod 자세), `runs/slot_v1/colab/best.pt`(빈 칸)
- 파이썬 환경 만드는 법은 `ENV.md`, 설치 목록은 `requirements.txt`

## 넣지 않은 것
- 방식 비교용 다른 모델(약 1.5 GB), TensorRT 엔진(기기마다 다름), 학습 데이터, 학습 결과

## 다른 폴더에 기대는 것
- 팔 계획기 `src/manipulation/arm_planner` (닫힌 고리 시험 · 데이터 시점), 장면 `isaacpjt/scenarios/arm_integration`

## 확인된 것 (Isaac, 2026-12-14)
- 스토커 8곳 · 장비 4곳 적재에서 자세 추정 후 랙에 1~3 mm 로 놓음
- 빈 칸 판정: 장비 포트 비었음 · 차 있음 확인. 선반 칸은 비었음만 확인
