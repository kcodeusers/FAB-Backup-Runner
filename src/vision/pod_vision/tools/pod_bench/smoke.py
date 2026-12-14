"""5개 모델 소량 시험 — "끝까지 돌아가는지"만 봄 (학습 몇 분, 시험 50장). 정확도 비교용 아님 (임시 카메라 위치 데이터)

    .venv_vision/bin/python tools/pod_bench/smoke.py --data data/pod_v1 --model yolo|krcnn|mrcnn|rfdetr|gdino --out 폴더
    (처음 한 번: --make-mini 로 train 300 / val 50 / test 50 작은 세트 만듦)

모델마다 같은 출력: 시험 사진마다 키포인트(또는 마스크에서 뽑은 모서리) -> common.pnp -> 정답 6D 와 오차, 학습 시간, 1장 추론 시간
"""
import argparse
import json
import os
import shutil
import sys
import time
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
from common import load, pnp, pose_err, summary  # noqa: E402

ROOT = Path(__file__).resolve().parents[2]


def make_mini(data, mini, n=(("train", 300), ("val", 50), ("test", 50))):
    if mini.exists():
        shutil.rmtree(mini)
    for sp, k in n:
        rows = load(data, sp)[:k]
        (mini / "meta").mkdir(parents=True, exist_ok=True)
        with open(mini / "meta" / f"{sp}.jsonl", "w") as f:
            for r in rows:
                f.write(json.dumps(r) + "\n")
        for d, ext in (("images", "jpg"), ("masks", "png"), ("depth", "npy")):
            (mini / d / sp).mkdir(parents=True, exist_ok=True)
            for r in rows:
                os.symlink(data / d / sp / f"{r['file']}.{ext}", mini / d / sp / f"{r['file']}.{ext}")
    os.system(f"{sys.executable} {ROOT / 'tools/pod_convert.py'} --data {mini}")


# ---------- 마스크 -> 몸체 앞면 모서리 4개 (Mask R-CNN, GDINO+SAM2 공통 추가 처리) ----------
def mask_corners(mask, ref_uv):
    """손잡이(얇은 막대)를 열림 연산으로 지우고 사각형 4점 -> 기준 투영점(ref_uv, 앞면 4점)과 가장 가까운 순서로 맞춤"""
    m = (mask > 0).astype(np.uint8)
    k = max(5, int(0.12 * np.sqrt(m.sum())))
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_RECT, (k, k)))
    cs, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not cs:
        return None
    c = max(cs, key=cv2.contourArea)
    hull = cv2.convexHull(c)
    for eps in np.linspace(0.01, 0.1, 10):
        ap = cv2.approxPolyDP(hull, eps * cv2.arcLength(hull, True), True)
        if len(ap) == 4:
            break
    else:
        ap = cv2.boxPoints(cv2.minAreaRect(c)).reshape(-1, 1, 2)
    pts = ap.reshape(-1, 2).astype(np.float64)
    out = np.zeros((4, 2))
    used = set()
    for i, r in enumerate(ref_uv):                       # 앞면 4점 순서 맞추기 (가까운 것부터)
        d = [np.linalg.norm(p - r) if j not in used else 1e9 for j, p in enumerate(pts)]
        j = int(np.argmin(d))
        used.add(j)
        out[i] = pts[j]
    return out


def ref_face_uv(r, canon):
    """기준 투영: 로봇이 아는 대략 자세(잡는 방향 s 별 학습 세트 평균 자세)로 앞면 4점 투영 — 정답 자세는 안 씀"""
    from common import KP3D
    T = canon[r["s"]]
    P = (T[:3, :3] @ KP3D[:4].T).T + T[:3, 3]
    uv = (np.asarray(r["K"]) @ P.T).T
    return uv[:, :2] / uv[:, 2:]


def canon_pose(data):
    rows = load(data, "train")
    out = {}
    for s in (1, -1):
        Ts = np.array([r["T_cam_pod"] for r in rows if r["s"] == s])
        R = Ts[:, :3, :3].mean(0)
        U, _, Vt = np.linalg.svd(R)
        T = np.eye(4)
        T[:3, :3], T[:3, 3] = U @ Vt, Ts[:, :3, 3].mean(0)
        out[s] = T
    return out


def evaluate(name, data, predict, out, kp_mode=True, canon=None):
    """predict(img_bgr, row) -> (uv(N,2), ok(N,)) 키포인트 또는 ('mask', mask)"""
    rows = load(data, "test")
    errs, times, px = [], [], []
    for r in rows:
        img = cv2.imread(str(data / "images" / "test" / f"{r['file']}.jpg"))
        t0 = time.perf_counter()
        res = predict(img, r)
        if res is not None and isinstance(res[0], str) and res[0] == "mask":
            uv = mask_corners(res[1], ref_face_uv(r, canon))
            T = None if uv is None else pnp(uv, np.ones(4, bool), r["K"], idx=[0, 1, 2, 3])
        elif res is not None:
            uv, ok = res
            T = pnp(uv, ok, r["K"])
            gt = np.array(r["kps"])
            m = ok & (gt[:, 2] == 2)
            if m.any():
                px.append(float(np.linalg.norm(uv[m] - gt[m, :2], axis=1).mean()))
        else:
            T = None
        times.append(time.perf_counter() - t0)
        errs.append(None if T is None else pose_err(T, r["T_cam_pod"]))
    res = {"모델": name, **summary(errs, len(rows)), "키포인트 평균 px": round(float(np.mean(px)), 2) if px else None,
           "1장 ms (PnP 포함, 워밍업 5장 제외)": round(1000 * float(np.median(times[5:])), 1)}
    print(json.dumps(res, ensure_ascii=False), flush=True)
    (out / f"{name}.json").write_text(json.dumps(res, ensure_ascii=False, indent=1))
    return res


# ---------- 모델별 ----------
def run_yolo(data, out, epochs):
    from ultralytics import YOLO
    m = YOLO("yolo11n-pose.pt")
    t0 = time.time()
    m.train(data=str(data / "yolo/data.yaml"), epochs=epochs, imgsz=640, batch=16, workers=4, project=str(out),
            name="yolo", exist_ok=True, plots=False, verbose=False)
    tt = time.time() - t0

    def pred(img, r):
        p = m.predict(img, verbose=False, imgsz=640)[0]
        if p.keypoints is None or len(p.boxes) == 0:
            return None
        i = int(p.boxes.conf.argmax())
        k = p.keypoints.data[i].cpu().numpy()
        return k[:, :2], k[:, 2] > 0.5
    r = evaluate("yolo11n_pose", data, pred, out)
    return tt, r


class _CocoDS:
    def __init__(self, data, split, masks=False):
        import torch
        self.torch, self.data, self.split, self.masks = torch, data, split, masks
        self.rows = load(data, split)

    def __len__(self):
        return len(self.rows)

    def __getitem__(self, i):
        torch, r = self.torch, self.rows[i]
        img = cv2.cvtColor(cv2.imread(str(self.data / "images" / self.split / f"{r['file']}.jpg")), cv2.COLOR_BGR2RGB)
        x = torch.from_numpy(img).permute(2, 0, 1).float() / 255
        t = {"boxes": torch.tensor([r["box"]], dtype=torch.float32), "labels": torch.tensor([1])}
        k = np.array(r["kps"], np.float32)
        k[:, 2] = (k[:, 2] > 0).astype(np.float32)
        t["keypoints"] = torch.from_numpy(k)[None]
        if self.masks:
            m = cv2.imread(str(self.data / "masks" / self.split / f"{r['file']}.png"), 0) > 0
            t["masks"] = torch.from_numpy(m.astype(np.uint8))[None]
        return x, t


def _train_tv(model, ds, epochs, lr=0.005):
    import torch
    dev = "cuda"
    model.to(dev).train()
    dl = torch.utils.data.DataLoader(ds, batch_size=4, shuffle=True, num_workers=4, collate_fn=lambda b: tuple(zip(*b)))
    opt = torch.optim.SGD([p for p in model.parameters() if p.requires_grad], lr=lr, momentum=0.9, weight_decay=1e-4)
    t0 = time.time()
    for ep in range(epochs):
        for xs, ts in dl:
            xs = [x.to(dev) for x in xs]
            ts = [{k: v.to(dev) for k, v in t.items()} for t in ts]
            loss = sum(model(xs, ts).values())
            opt.zero_grad()
            loss.backward()
            opt.step()
        print(f"  epoch {ep + 1}/{epochs} loss {loss.item():.3f}", flush=True)
    model.eval()
    return time.time() - t0


def run_krcnn(data, out, epochs):
    import torch
    from torchvision.models.detection import keypointrcnn_resnet50_fpn
    m = keypointrcnn_resnet50_fpn(weights=None, weights_backbone="DEFAULT", num_classes=2, num_keypoints=12)
    tt = _train_tv(m, _CocoDS(data, "train"), epochs, lr=0.01)

    @torch.no_grad()
    def pred(img, r):
        x = torch.from_numpy(cv2.cvtColor(img, cv2.COLOR_BGR2RGB)).permute(2, 0, 1).float().cuda() / 255
        o = m([x])[0]
        if len(o["scores"]) == 0:
            return None
        k = o["keypoints"][0].cpu().numpy()
        sc = o["keypoints_scores"][0].cpu().numpy()
        return k[:, :2], sc > 0
    return tt, evaluate("keypoint_rcnn", data, pred, out)


def run_mrcnn(data, out, epochs, canon):
    import torch
    from torchvision.models.detection import maskrcnn_resnet50_fpn
    from torchvision.models.detection.faster_rcnn import FastRCNNPredictor
    from torchvision.models.detection.mask_rcnn import MaskRCNNPredictor
    m = maskrcnn_resnet50_fpn(weights="DEFAULT")
    m.roi_heads.box_predictor = FastRCNNPredictor(m.roi_heads.box_predictor.cls_score.in_features, 2)
    m.roi_heads.mask_predictor = MaskRCNNPredictor(256, 256, 2)
    ds = _CocoDS(data, "train", masks=True)
    tt = _train_tv(m, ds, epochs)

    @torch.no_grad()
    def pred(img, r):
        x = torch.from_numpy(cv2.cvtColor(img, cv2.COLOR_BGR2RGB)).permute(2, 0, 1).float().cuda() / 255
        o = m([x])[0]
        if len(o["scores"]) == 0:
            return None
        return "mask", (o["masks"][0, 0].cpu().numpy() > 0.5).astype(np.uint8)
    return tt, evaluate("mask_rcnn", data, pred, out, canon=canon)


def run_rfdetr(data, out, epochs):
    from rfdetr import RFDETRKeypointPreview
    m = RFDETRKeypointPreview(num_keypoints_per_class=[12], resolution=576)
    t0 = time.time()
    m.train(dataset_dir=str(data / "rfdetr"), epochs=epochs, batch_size=4, grad_accum_steps=1,
            output_dir=str(out / "rfdetr"))
    tt = time.time() - t0

    def pred(img, r):
        d = m.predict(cv2.cvtColor(img, cv2.COLOR_BGR2RGB), threshold=0.3)
        kp = getattr(d, "data", {}).get("keypoints") if hasattr(d, "data") else None
        if kp is None or len(d) == 0:
            return None
        i = int(np.argmax(d.confidence))
        k = np.asarray(kp[i])
        ok = k[:, 2] > 0.5 if k.shape[1] > 2 else np.ones(len(k), bool)
        return k[:, :2], ok
    return tt, evaluate("rfdetr_keypoint", data, pred, out)


def run_gdino(data, out, canon):
    import torch
    from PIL import Image
    from transformers import AutoModelForZeroShotObjectDetection, AutoProcessor, Sam2Model, Sam2Processor
    dp = AutoProcessor.from_pretrained("IDEA-Research/grounding-dino-tiny")
    dm = AutoModelForZeroShotObjectDetection.from_pretrained("IDEA-Research/grounding-dino-tiny").cuda().eval()
    sp = Sam2Processor.from_pretrained("facebook/sam2.1-hiera-tiny")
    sm = Sam2Model.from_pretrained("facebook/sam2.1-hiera-tiny").cuda().eval()

    @torch.no_grad()
    def pred(img, r):
        im = Image.fromarray(cv2.cvtColor(img, cv2.COLOR_BGR2RGB))
        x = dp(images=im, text="a gray plastic box.", return_tensors="pt").to("cuda")
        o = dm(**x)
        res = dp.post_process_grounded_object_detection(o, x.input_ids, threshold=0.3, text_threshold=0.25,
                                                        target_sizes=[im.size[::-1]])[0]
        if len(res["boxes"]) == 0:
            return None
        b = res["boxes"][int(res["scores"].argmax())].tolist()
        si = sp(images=im, input_boxes=[[b]], return_tensors="pt").to("cuda")
        so = sm(**si, multimask_output=False)
        mk = sp.post_process_masks(so.pred_masks.cpu(), si["original_sizes"])[0]
        return "mask", (mk[0, 0].numpy() > 0).astype(np.uint8)
    return 0.0, evaluate("gdino_sam2_zeroshot", data, pred, out, canon=canon)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", required=True)
    ap.add_argument("--model", default="")
    ap.add_argument("--out", required=True)
    ap.add_argument("--epochs", type=int, default=3)
    ap.add_argument("--make-mini", action="store_true")
    a = ap.parse_args()
    data, out = Path(a.data).resolve(), Path(a.out).resolve()
    out.mkdir(parents=True, exist_ok=True)
    mini = out / "mini"
    if a.make_mini:
        make_mini(data, mini)
    if not a.model:
        return
    canon = canon_pose(mini)
    t0 = time.time()
    tt, r = {"yolo": lambda: run_yolo(mini, out, a.epochs), "krcnn": lambda: run_krcnn(mini, out, a.epochs),
             "mrcnn": lambda: run_mrcnn(mini, out, a.epochs, canon), "rfdetr": lambda: run_rfdetr(mini, out, a.epochs),
             "gdino": lambda: run_gdino(mini, out, canon)}[a.model]()
    print(f"[SMOKE] {a.model} 끝: 학습 {tt:.0f} s, 전체 {time.time() - t0:.0f} s", flush=True)


if __name__ == "__main__":
    main()
