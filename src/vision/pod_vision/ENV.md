# 비전용 파이썬 환경

비전 서버는 Isaac Sim 의 파이썬(3.11)이나 ROS 의 파이썬과 섞지 않고 **따로 만든 가상환경**에서 돈다. 팔 실행기와는 파일(`req_*.npz` → `res_*.json`)로 주고받아서 버전이 달라도 된다.

## 확인한 환경 (2026-12-14)

| 항목 | 값 |
|---|---|
| Python | 3.12.3 |
| GPU · 드라이버 | RTX 5080 Laptop, NVIDIA 580.196.07 (595 에서는 Isaac Sim 5.1 이 죽어서 내림) |
| torch · torchvision | 2.11.0 + cu128 · 0.26.0 + cu128 |
| ultralytics | 8.4.234 |
| opencv-python | 5.1.0.95 |
| numpy · scipy | 2.5.4 · 1.18.1 |

## 만드는 법

```bash
python3 -m venv .venv_vision
.venv_vision/bin/pip install --upgrade pip
.venv_vision/bin/pip install torch==2.11.0 torchvision==0.26.0 --index-url https://download.pytorch.org/whl/cu128
.venv_vision/bin/pip install -r requirements.txt
```

통합 시험 도구(`run_integrated_trial.py`)는 작업 폴더의 `.venv_vision/bin/python` 으로 비전 서버를 띄운다.

## 가중치

| 파일 | 용도 | 크기 |
|---|---|---|
| `runs/bench_v2/weights/yolo/weights/best.pt` | Pod 자세: YOLO11s-pose, 키포인트 12개 | 20 MB |
| `runs/slot_v1/colab/best.pt` | 빈 칸 판정: YOLO11s-pose, `slot_empty` / `slot_occupied`, 키포인트 5개 | 20 MB |

- 같은 폴더에 `best.engine`(TensorRT FP16)이 있으면 그것을 먼저 쓴다. 엔진은 GPU · 드라이버마다 달라 올리지 않았다. 없으면 `best.pt` 로 돈다(조금 느림).
- 방식 비교에 쓴 다른 모델(Keypoint R-CNN, Mask R-CNN, RF-DETR, 2단계 YOLO, 합계 약 1.5 GB)은 올리지 않았다.

## 혼자 돌려 보기

```bash
.venv_vision/bin/python tools/pod_bench/vision_server.py --weights runs/bench_v2 --dir /tmp/vloop --warm H2G:yolo11s_pose
```

`--dir` 폴더에 `req_<id>.npz`(rgb, depth_mm, K, prior, method)가 생기면 읽어서 `res_<id>.json` 을 쓴다.

## 설치 목록에 대해

`requirements.txt` 는 비전 서버가 실제로 불러오는 것만 적은 것이다. 이 목록만으로 새 환경을 만들어 돌려 보지는 않았다(내 환경에는 비교 실험용 패키지까지 400개쯤 설치돼 있음). 빠진 것이 나오면 추가한다.
