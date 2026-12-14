"""속도 올리기 비교: 같은 모델을 FP32 · FP16 · TensorRT(FP16) 로 돌려 1장 시간과 정확도(Phase 0 성공률)를 같이 봄

    .venv_vision/bin/python tools/pod_bench/speed.py --data data/pod_robot --out runs/bench_v2 --n 400
    - YOLO(1단계 · 투스테이지 2단계): best.pt -> best.engine (half=True) 변환 (한 번만, 있으면 그대로)
    - Keypoint R-CNN: torch.autocast(fp16)
    - 시간: GPU 동기화 포함, 처음 20장 데우기 빼고 중앙값 · P95. 정확도: test 앞 n 장 (같은 장)
    결과 -> OUT/report/속도.json , OUT/report/속도.md
"""
import argparse
import json
import sys
import time
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import bench as B  # noqa: E402
from make_crops import crop_box, do_crop  # noqa: E402


def timeit(fn, imgs, rows):
    import torch
    out, ts = [], []
    for i, (img, r) in enumerate(zip(imgs, rows)):
        torch.cuda.synchronize()
        t0 = time.perf_counter()
        p = fn(img, r) or {}
        torch.cuda.synchronize()
        if i >= 20:
            ts.append(1000 * (time.perf_counter() - t0))
        out.append(p)
    return out, float(np.median(ts)), float(np.percentile(ts, 95))


def acc(preds, rows):
    ok = []
    for p, r in zip(preds, rows):
        T = p.get("T")
        ok.append(T is not None and bool(B.tol_ok(np.asarray(T), r)[0]))
    return float(np.mean(ok))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--n", type=int, default=400)
    a = ap.parse_args()
    import torch
    from ultralytics import YOLO
    data, out = Path(a.data).resolve(), Path(a.out).resolve()
    rows = B.load(data, "test")[: a.n]
    imgs = [cv2.imread(str(data / "images" / "test" / f"{r['file']}.jpg")) for r in rows]
    res = {}

    def yolo_fn(m, half=False):
        def f(img, r):
            p = m.predict(img, verbose=False, imgsz=960, half=half)[0]
            if p.keypoints is None or len(p.boxes) == 0:
                return None
            i = int(p.boxes.conf.argmax())
            k = p.keypoints.data[i].cpu().numpy()
            return B.kp_result(k[:, :2], k[:, 2] > 0.5, r)
        return f

    def two_fn(m1, m2, half=False):
        def f(img, r):
            p = m1.predict(img, verbose=False, imgsz=960, half=half)[0]
            if len(p.boxes) == 0:
                return None
            box = p.boxes.xyxy[int(p.boxes.conf.argmax())].cpu().numpy()
            im, (ox, oy, k) = do_crop(img, crop_box(box, img.shape[1], img.shape[0]))
            q = m2.predict(im, verbose=False, imgsz=640, half=half)[0]
            if q.keypoints is None or len(q.boxes) == 0:
                return None
            kk = q.keypoints.data[int(q.boxes.conf.argmax())].cpu().numpy()
            return B.kp_result(kk[:, :2] / k + [ox, oy], kk[:, 2] > 0.5, r)
        return f

    def engine(pt, imgsz):
        e = pt.with_suffix(".engine")
        if not e.exists():
            YOLO(str(pt)).export(format="engine", half=True, imgsz=imgsz, device=0, verbose=False)
        return YOLO(str(e), task="pose")

    y1 = out / "weights/yolo/weights/best.pt"
    y2 = out / "weights/yolo_crop/weights/best.pt"
    if y1.exists():
        m = YOLO(str(y1))
        for tag, fn in (("FP32", yolo_fn(m)), ("FP16", yolo_fn(m, True)), ("TensorRT FP16", yolo_fn(engine(y1, (544, 960))))):
            p, md, p95 = timeit(fn, imgs, rows)
            res[f"YOLO 1단계 {tag}"] = {"성공률": acc(p, rows), "ms 중앙": md, "ms P95": p95}
            print(f"YOLO {tag}", res[f"YOLO 1단계 {tag}"], flush=True)
    if y1.exists() and y2.exists():
        m1, m2 = YOLO(str(y1)), YOLO(str(y2))
        for tag, fn in (("FP32", two_fn(m1, m2)), ("FP16", two_fn(m1, m2, True)),
                        ("TensorRT FP16", two_fn(engine(y1, (544, 960)), engine(y2, 640)))):
            p, md, p95 = timeit(fn, imgs, rows)
            res[f"투스테이지 {tag}"] = {"성공률": acc(p, rows), "ms 중앙": md, "ms P95": p95}
            print(f"투스테이지 {tag}", res[f"투스테이지 {tag}"], flush=True)
    kw = out / "weights/keypoint_rcnn.pt"
    if kw.exists():
        from torchvision.models.detection import keypointrcnn_resnet50_fpn
        from torchvision.models.detection.faster_rcnn import FastRCNNPredictor
        from torchvision.models.detection.keypoint_rcnn import KeypointRCNNPredictor
        km = keypointrcnn_resnet50_fpn(weights=None, weights_backbone=None, min_size=536, max_size=960)
        km.roi_heads.box_predictor = FastRCNNPredictor(1024, 2)
        km.roi_heads.keypoint_predictor = KeypointRCNNPredictor(512, 12)
        km.load_state_dict(torch.load(kw, map_location="cuda"))
        km = km.cuda().eval()

        def kfn(half):
            @torch.no_grad()
            def f(img, r):
                x = torch.from_numpy(cv2.cvtColor(img, cv2.COLOR_BGR2RGB)).permute(2, 0, 1).float().cuda() / 255
                with torch.autocast("cuda", dtype=torch.float16, enabled=half):
                    o = km([x])[0]
                if len(o["scores"]) == 0:
                    return None
                return B.kp_result(o["keypoints"][0, :, :2].float().cpu().numpy(), o["keypoints_scores"][0].float().cpu().numpy() > 0, r)
            return f
        for tag, half in (("FP32", False), ("FP16", True)):
            p, md, p95 = timeit(kfn(half), imgs, rows)
            res[f"Keypoint R-CNN {tag}"] = {"성공률": acc(p, rows), "ms 중앙": md, "ms P95": p95}
            print(f"KRCNN {tag}", res[f"Keypoint R-CNN {tag}"], flush=True)
    (out / "report").mkdir(exist_ok=True)
    (out / "report/속도.json").write_text(json.dumps(res, ensure_ascii=False, indent=1))
    md = ["| 방법 | 성공률(Phase 0) | 1장 ms 중앙 | P95 ms |", "|---|---|---|---|"]
    md += [f"| {k} | {v['성공률'] * 100:.1f} % | {v['ms 중앙']:.1f} | {v['ms P95']:.1f} |" for k, v in res.items()]
    (out / "report/속도.md").write_text(f"test 앞 {a.n}장, RTX 5080 Laptop 기준 (GPU 동기화 포함)\n\n" + "\n".join(md) + "\n")
    print("\n".join(md))


if __name__ == "__main__":
    main()
