"""Pod 모델 1차(bench_v2) vs 2차(bench_v3): 같은 test 세트(data/pod_robot_v2 = 1차 test + 2차 test)에서 YOLO pose 지표"""
import json
from pathlib import Path

from ultralytics import YOLO

ROOT = Path(__file__).resolve().parents[1]
out = {}
for name in ("bench_v2", "bench_v3"):
    m = YOLO(str(ROOT / f"runs/{name}/weights/yolo/weights/best.pt"))
    r = m.val(data=str(ROOT / "data/pod_robot_v2/yolo/data.yaml"), split="test", imgsz=960, batch=16, verbose=False,
              project=str(ROOT / "runs/eval_pod_v3"), name=name, exist_ok=True)
    out[name] = {"box_mAP50-95": float(r.box.map), "pose_mAP50-95": float(r.pose.map), "pose_mAP50": float(r.pose.map50)}
    print(name, out[name], flush=True)
(ROOT / "runs/eval_pod_v3/summary.json").write_text(json.dumps(out, indent=1))
