"""2차 학습: Pod 모델(1차 가중치에서 이어서, 1차 + 2차 데이터) · 빈 칸 모델(yolo11s-pose 에서)

    .venv_vision/bin/python tools/train_v2.py pod      # -> runs/bench_v3/weights/yolo/weights/best.pt (vision_server --weights runs/bench_v3)
    .venv_vision/bin/python tools/train_v2.py slot     # -> runs/slot_v1/weights/yolo/weights/best.pt
설정은 1차(bench.py train_yolo)와 같음: imgsz 960, batch 16, cos_lr, patience 30
"""
import sys
import time
from pathlib import Path

from ultralytics import YOLO

ROOT = Path(__file__).resolve().parents[1]
JOBS = {
    "pod": dict(init=ROOT / "runs/bench_v2/weights/yolo/weights/best.pt", data=ROOT / "data/pod_robot_v2/yolo/data.yaml",
                out=ROOT / "runs/bench_v3/weights", epochs=60),
    "slot": dict(init=ROOT / "runs/bench_v2/yolo11s-pose.pt", data=ROOT / "data/slot_robot/yolo/data.yaml",
                 out=ROOT / "runs/slot_v1/weights", epochs=100),
    # 3차 (2026-12-14): 색 있는 Pod(공정 전 주황 / 후 초록) + 새 메카넘 로봇(빨간 손가락). 클래스가 바뀌어 처음(yolo11s-pose)부터
    "pod_color": dict(init=ROOT / "runs/bench_v2/yolo11s-pose.pt", data=ROOT / "data/pod_color/yolo/data.yaml",
                      out=ROOT / "runs/pod_color_v1/weights", epochs=100),
    "slot_color": dict(init=ROOT / "runs/bench_v2/yolo11s-pose.pt", data=ROOT / "data/slot_color/yolo/data.yaml",
                       out=ROOT / "runs/slot_color_v1/weights", epochs=100),
}
job = JOBS[sys.argv[1]]
t0 = time.time()
YOLO(str(job["init"])).train(data=str(job["data"]), epochs=job["epochs"], imgsz=960, batch=16, workers=6,
                             project=str(job["out"]), name="yolo", exist_ok=True, plots=True, verbose=False,
                             patience=30, cos_lr=True)
(job["out"] / "yolo_time.txt").write_text(str(time.time() - t0))
print("끝", job["out"], f"{(time.time() - t0) / 60:.0f} 분")
