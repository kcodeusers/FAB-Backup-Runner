"""Pod 6D 비전 비교 전체 파이프라인 — 라벨 검사 -> 변환 -> 단독 7개(AI 5 + 일반 영상처리 2) -> 하이브리드 3 -> 보고서

    .venv_vision/bin/python tools/pod_bench/bench.py --data data/pod_robot --out runs/bench_v1 all
    .venv_vision/bin/python tools/pod_bench/bench.py --data data/pod_robot --out runs/bench_v1 report     # 보고서만 다시

단계마다 결과를 OUT 에 남기고, 이미 있으면 건너뜀 (멈췄다가 다시 돌려도 이어서)
    check.json            라벨 자동 검사 (실패하면 멈춤)
    pred/<방법>_<세트>.jsonl 시험 사진마다 추정 6D(T_cam_pod), 키포인트, 박스, (마스크 RLE), 걸린 ms
    weights/<모델>/         학습 결과
    report/               표(md, csv), 그래프, 좋은 · 나쁜 예
성공 판정: tools/grasp_tolerance.py 의 Phase 0 기하 판정을 그대로 호출 (PR #14 그리퍼 상자, 가운데 넣기, 잡는 방향 s 별)
    -> 비전이 틀린 만큼 그리퍼가 넣고 오므릴 때 진짜 Pod 에 닿으면 실패
"""
import argparse
import json
import os
import sys
import time
from pathlib import Path

os.environ.setdefault("FAB_INSERT", "center")
import cv2  # noqa: E402
import numpy as np  # noqa: E402

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(HERE))
from classical import canny_pose, icp_pose, noisy_depth, prior_pose, roi_from  # noqa: E402
from common import KP3D, load, pnp, pose_err  # noqa: E402

SPLITS = ("test", "test_unseen")
YOLO_MODEL = "yolo11n-pose.pt"                     # --yolo-model 로 바꿈 (v2: yolo11s-pose.pt)
YOLO_NAME = "yolo11n_pose"
AI = [YOLO_NAME, "keypoint_rcnn", "rfdetr_keypoint", "mask_rcnn", "gdino_sam2", "two_stage_yolo"]
CLASSIC = ["canny_contour", "depth_icp"]
LOG = None


def log(*a):
    s = " ".join(str(x) for x in a)
    print(s, flush=True)
    if LOG:
        with open(LOG, "a") as f:
            f.write(s + "\n")


# ======================= 0. 라벨 검사 =======================
def stage_check(data, out):
    f = out / "check.json"
    if f.exists():
        return json.loads(f.read_text())
    res, fail = {}, []
    for sp in ("train", "val", "test", "test_unseen"):
        rows = load(data, sp)
        pe, inm, nv, ni = [], [], [], []
        for r in rows[:: max(1, len(rows) // 400)]:
            k = np.array(r["kps"])
            T = pnp(k[:, :2], k[:, 2] == 2, r["K"])
            if T is not None:
                pe.append(pose_err(T, r["T_cam_pod"]))
            m = cv2.imread(str(data / "masks" / sp / f"{r['file']}.png"), 0)
            m = cv2.dilate(m, np.ones((7, 7), np.uint8)) > 0
            for u, v, vis in r["kps"]:
                if vis == 2:
                    inm.append(bool(m[min(int(v), m.shape[0] - 1), min(int(u), m.shape[1] - 1)]))
            nv.append(r["n_vis"])
            ni.append(r["near_invalid"])
        pe = np.array(pe)
        d = {"장 수": len(rows), "검사 장 수": len(nv), "정답 키포인트 PnP P95 mm": round(float(np.percentile(pe[:, 0], 95)), 3),
             "정답 키포인트 PnP P95 °": round(float(np.percentile(pe[:, 1], 95)), 3), "보이는 점이 마스크 안 비율": round(float(np.mean(inm)), 4),
             "보이는 점 평균": round(float(np.mean(nv)), 2), "깊이 무효(0.15 m 미만) 비율 평균": round(float(np.mean(ni)), 4)}
        res[sp] = d
        if d["정답 키포인트 PnP P95 mm"] > 1.0 or d["보이는 점이 마스크 안 비율"] < 0.95:
            fail.append(sp)
    res["통과"] = not fail
    res["실패 세트"] = fail
    f.write_text(json.dumps(res, ensure_ascii=False, indent=1))
    log("[CHECK]", json.dumps(res, ensure_ascii=False))
    return res


# ======================= 공통: 예측 저장 =======================
def pred_path(out, name, sp):
    return out / "pred" / f"{name}_{sp}.jsonl"


def run_predict(name, data, out, predict, splits=SPLITS):
    for sp in splits:
        f = pred_path(out, name, sp)
        if f.exists():
            continue
        f.parent.mkdir(parents=True, exist_ok=True)
        rows = load(data, sp)
        tmp = f.with_suffix(".tmp")
        with open(tmp, "w") as fo:
            for i, r in enumerate(rows):
                img = cv2.imread(str(data / "images" / sp / f"{r['file']}.jpg"))
                t0 = time.perf_counter()
                p = predict(img, r, sp) or {}
                p["ms"] = round(1000 * (time.perf_counter() - t0) + p.pop("ms_add", 0.0), 2)   # 하이브리드: 앞 단계 시간 더함
                p["file"] = r["file"]
                if isinstance(p.get("T"), np.ndarray):
                    p["T"] = p["T"].tolist()
                fo.write(json.dumps(p) + "\n")
                if (i + 1) % 500 == 0:
                    log(f"  {name} {sp} {i + 1}/{len(rows)}")
        tmp.rename(f)
        log(f"[PRED] {name} {sp} 끝")


def kp_result(uv, ok, r, box=None):
    T = pnp(uv, ok, r["K"])
    return {"T": T, "uv": np.asarray(uv).tolist(), "ok": np.asarray(ok).astype(bool).tolist(), "box": box}


def mask_result(mask, r, sp):
    from pycocotools import mask as mu
    from smoke import mask_corners
    pr = prior_pose(r, sp)
    P = (pr[:3, :3] @ KP3D[:4].T).T + pr[:3, 3]
    ref = (np.asarray(r["K"]) @ P.T).T
    ref = ref[:, :2] / ref[:, 2:]
    uv = mask_corners(mask, ref)
    T = None if uv is None else pnp(uv, np.ones(4, bool), r["K"], idx=[0, 1, 2, 3])
    rle = mu.encode(np.asfortranarray(mask.astype(np.uint8)))
    rle["counts"] = rle["counts"].decode()
    ys, xs = np.nonzero(mask)
    box = [int(xs.min()), int(ys.min()), int(xs.max()) + 1, int(ys.max()) + 1] if len(xs) else None
    return {"T": T, "rle": rle, "box": box}


# ======================= 1. AI =======================
def train_yolo(data, out, epochs):
    from ultralytics import YOLO
    w = out / "weights" / "yolo" / "weights" / "best.pt"
    if not w.exists():
        t0 = time.time()
        YOLO(YOLO_MODEL).train(data=str(data / "yolo/data.yaml"), epochs=epochs, imgsz=960, batch=16, workers=6,
                                      project=str(out / "weights"), name="yolo", exist_ok=True, plots=True, verbose=False,
                                      patience=30, cos_lr=True)
        (out / "weights" / "yolo_time.txt").write_text(str(time.time() - t0))
    m = YOLO(str(w))

    def pred(img, r, sp):
        p = m.predict(img, verbose=False, imgsz=960)[0]
        if p.keypoints is None or len(p.boxes) == 0:
            return None
        i = int(p.boxes.conf.argmax())
        k = p.keypoints.data[i].cpu().numpy()
        return kp_result(k[:, :2], k[:, 2] > 0.5, r, p.boxes.xyxy[i].cpu().numpy().round().astype(int).tolist())
    run_predict(YOLO_NAME, data, out, pred)


def train_two_stage(data, out, epochs):
    """투스테이지: 1단계 YOLO(상자) -> 정사각형으로 잘라 640 으로 키움 -> 2단계 YOLO pose(잘라낸 사진으로 학습) -> 원래 좌표"""
    from ultralytics import YOLO
    from make_crops import crop_box, do_crop
    w2 = out / "weights" / "yolo_crop" / "weights" / "best.pt"
    if not w2.exists():
        t0 = time.time()
        YOLO(YOLO_MODEL).train(data=str(data / "yolo_crop/data.yaml"), epochs=epochs, imgsz=640, batch=16, workers=6,
                               project=str(out / "weights"), name="yolo_crop", exist_ok=True, plots=True, verbose=False,
                               patience=30, cos_lr=True)
        (out / "weights" / "two_stage_time.txt").write_text(str(time.time() - t0))
    m1 = YOLO(str(out / "weights" / "yolo" / "weights" / "best.pt"))
    m2 = YOLO(str(w2))

    def pred(img, r, sp):
        p = m1.predict(img, verbose=False, imgsz=960)[0]
        if len(p.boxes) == 0:
            return None
        box = p.boxes.xyxy[int(p.boxes.conf.argmax())].cpu().numpy()
        im, (ox, oy, k) = do_crop(img, crop_box(box, img.shape[1], img.shape[0]))
        q = m2.predict(im, verbose=False, imgsz=640)[0]
        if q.keypoints is None or len(q.boxes) == 0:
            return None
        kk = q.keypoints.data[int(q.boxes.conf.argmax())].cpu().numpy()
        uv = kk[:, :2] / k + [ox, oy]
        return kp_result(uv, kk[:, 2] > 0.5, r, box.round().astype(int).tolist())
    run_predict("two_stage_yolo", data, out, pred)


def _tv_train(model, ds, epochs, out_w, lr):
    import torch
    if out_w.exists():
        model.load_state_dict(torch.load(out_w, map_location="cuda"))
        return model.cuda().eval()
    model.cuda().train()
    dl = torch.utils.data.DataLoader(ds, batch_size=4, shuffle=True, num_workers=6, collate_fn=lambda b: tuple(zip(*b)))
    params = [p for p in model.parameters() if p.requires_grad]
    opt = torch.optim.SGD(params, lr=lr, momentum=0.9, weight_decay=1e-4)
    sch = torch.optim.lr_scheduler.MultiStepLR(opt, [int(epochs * 0.75)], 0.1)
    t0 = time.time()
    for ep in range(epochs):
        tot, n = 0.0, 0
        for it, (xs, ts) in enumerate(dl):
            xs = [x.cuda() for x in xs]
            ts = [{k: v.cuda() for k, v in t.items()} for t in ts]
            if ep == 0 and it < 200:                                  # 워밍업
                for g in opt.param_groups:
                    g["lr"] = lr * (it + 1) / 200
            loss = sum(model(xs, ts).values())
            opt.zero_grad()
            loss.backward()
            torch.nn.utils.clip_grad_norm_(params, 10.0)
            opt.step()
            tot, n = tot + loss.item(), n + 1
        sch.step()
        log(f"  {out_w.stem} epoch {ep + 1}/{epochs} loss {tot / n:.4f} ({time.time() - t0:.0f} s)")
    out_w.parent.mkdir(parents=True, exist_ok=True)
    torch.save(model.state_dict(), out_w)
    (out_w.parent / f"{out_w.stem}_time.txt").write_text(str(time.time() - t0))
    return model.eval()


def train_krcnn(data, out, epochs):
    import torch
    from smoke import _CocoDS
    from torchvision.models.detection import keypointrcnn_resnet50_fpn
    from torchvision.models.detection.faster_rcnn import FastRCNNPredictor
    from torchvision.models.detection.keypoint_rcnn import KeypointRCNNPredictor
    m = keypointrcnn_resnet50_fpn(weights="DEFAULT", min_size=536, max_size=960)      # COCO 사람 키포인트에서 파인튜닝
    m.roi_heads.box_predictor = FastRCNNPredictor(1024, 2)
    m.roi_heads.keypoint_predictor = KeypointRCNNPredictor(512, 12)
    m = _tv_train(m, _CocoDS(data, "train"), epochs, out / "weights" / "keypoint_rcnn.pt", 0.01)

    @torch.no_grad()
    def pred(img, r, sp):
        x = torch.from_numpy(cv2.cvtColor(img, cv2.COLOR_BGR2RGB)).permute(2, 0, 1).float().cuda() / 255
        o = m([x])[0]
        if len(o["scores"]) == 0:
            return None
        k = o["keypoints"][0].cpu().numpy()
        sc = o["keypoints_scores"][0].cpu().numpy()
        return kp_result(k[:, :2], sc > 0, r, o["boxes"][0].cpu().numpy().round().astype(int).tolist())
    run_predict("keypoint_rcnn", data, out, pred)


def train_mrcnn(data, out, epochs):
    import torch
    from smoke import _CocoDS
    from torchvision.models.detection import maskrcnn_resnet50_fpn
    from torchvision.models.detection.faster_rcnn import FastRCNNPredictor
    from torchvision.models.detection.mask_rcnn import MaskRCNNPredictor
    m = maskrcnn_resnet50_fpn(weights="DEFAULT", min_size=536, max_size=960)
    m.roi_heads.box_predictor = FastRCNNPredictor(m.roi_heads.box_predictor.cls_score.in_features, 2)
    m.roi_heads.mask_predictor = MaskRCNNPredictor(256, 256, 2)
    m = _tv_train(m, _CocoDS(data, "train", masks=True), epochs, out / "weights" / "mask_rcnn.pt", 0.01)

    @torch.no_grad()
    def pred(img, r, sp):
        x = torch.from_numpy(cv2.cvtColor(img, cv2.COLOR_BGR2RGB)).permute(2, 0, 1).float().cuda() / 255
        o = m([x])[0]
        if len(o["scores"]) == 0:
            return None
        return mask_result((o["masks"][0, 0].cpu().numpy() > 0.5).astype(np.uint8), r, sp)
    run_predict("mask_rcnn", data, out, pred)


def train_rfdetr(data, out, epochs):
    from rfdetr import RFDETRKeypointPreview
    wd = out / "weights" / "rfdetr"
    ck = wd / "checkpoint_best_total.pth"
    if not ck.exists():
        t0 = time.time()
        m = RFDETRKeypointPreview(num_keypoints_per_class=[12], resolution=576)
        m.train(dataset_dir=str(data / "rfdetr"), epochs=epochs, batch_size=4, grad_accum_steps=4, output_dir=str(wd))   # 8x2 는 16 GB 에서 메모리 부족
        (out / "weights" / "rfdetr_time.txt").write_text(str(time.time() - t0))
    cands = [ck] + sorted(wd.glob("checkpoint*best*.pth")) + sorted(wd.glob("*.pth"))
    ck = next(c for c in cands if c.exists())
    m = RFDETRKeypointPreview(num_keypoints_per_class=[12], resolution=576, pretrain_weights=str(ck))

    def pred(img, r, sp):
        d = m.predict(cv2.cvtColor(img, cv2.COLOR_BGR2RGB), threshold=0.2)     # supervision.KeyPoints
        if d is None or len(d) == 0:
            return None
        i = int(np.argmax(np.asarray(d.detection_confidence)))
        uv = np.asarray(d.xy[i], float)
        kc = np.asarray(d.keypoint_confidence[i]) if d.keypoint_confidence is not None else np.ones(len(uv))
        return kp_result(uv, kc > 0.3, r, np.asarray(d.data["xyxy"][i]).round().astype(int).tolist())
    run_predict("rfdetr_keypoint", data, out, pred)


def run_gdino(data, out):
    import torch
    from PIL import Image
    from transformers import AutoModelForZeroShotObjectDetection, AutoProcessor, Sam2Model, Sam2Processor
    if all(pred_path(out, "gdino_sam2", sp).exists() for sp in SPLITS):
        return
    dp = AutoProcessor.from_pretrained("IDEA-Research/grounding-dino-tiny")
    dm = AutoModelForZeroShotObjectDetection.from_pretrained("IDEA-Research/grounding-dino-tiny").cuda().eval()
    spp = Sam2Processor.from_pretrained("facebook/sam2.1-hiera-tiny")
    sm = Sam2Model.from_pretrained("facebook/sam2.1-hiera-tiny").cuda().eval()

    @torch.no_grad()
    def pred(img, r, sp):
        im = Image.fromarray(cv2.cvtColor(img, cv2.COLOR_BGR2RGB))
        x = dp(images=im, text="a gray plastic box.", return_tensors="pt").to("cuda")
        o = dm(**x)
        res = dp.post_process_grounded_object_detection(o, x.input_ids, threshold=0.3, text_threshold=0.25,
                                                        target_sizes=[im.size[::-1]])[0]
        if len(res["boxes"]) == 0:
            return None
        b = res["boxes"][int(res["scores"].argmax())].tolist()
        si = spp(images=im, input_boxes=[[b]], return_tensors="pt").to("cuda")
        so = sm(**si, multimask_output=False)
        mk = spp.post_process_masks(so.pred_masks.cpu(), si["original_sizes"])[0]
        return mask_result((mk[0, 0].numpy() > 0).astype(np.uint8), r, sp)
    run_predict("gdino_sam2", data, out, pred)


# ======================= 2. 일반 영상처리 =======================
def depth_of(data, sp, r):
    if "depth_z" in r:                                 # 닫힌 고리: 방금 찍은 깊이(잡음 넣은 m)를 직접 줌
        return r["depth_z"]
    return noisy_depth(np.load(data / "depth" / sp / f"{r['file']}.npy").astype(np.float32), f"{sp}/{r['file']}")


def run_classic(data, out):
    run_predict("canny_contour", data, out, lambda img, r, sp: {"T": canny_pose(img, r["K"], prior_pose(r, sp))})
    run_predict("depth_icp", data, out, lambda img, r, sp: {"T": icp_pose(depth_of(data, sp, r), r["K"], prior_pose(r, sp))})


# ======================= 3. 성적 · 하이브리드 =======================
_TOL = None


def load_tolerance():
    """tools/grasp_tolerance.py 불러오기 — 이 폴더 common.py 와 isaac/common 패키지 이름이 겹쳐 잠깐 바꿔 끼움"""
    import importlib
    mine = sys.modules.pop("common", None)
    old = list(sys.path)                              # isaac/common 은 __init__ 없는 이름공간 패키지라 이 폴더 common.py 가 먼저 잡힘
    sys.path[:] = [str(ROOT / "tools")] + [p for p in old if Path(p or ".").resolve() != HERE]
    try:
        GT = importlib.import_module("grasp_tolerance")
    finally:
        sys.path[:] = old
        sys.modules["common"] = mine
    GT.G.BACK_REF = 0.19
    return GT


def tol_ok(T, r):
    """Phase 0 판정: 비전 추정 Pod 기준으로 넣고 오므렸을 때 진짜 Pod 에 닿지 않으면 True"""
    global _TOL
    if _TOL is None:
        _TOL = load_tolerance()
    E = np.linalg.inv(np.asarray(r["T_cam_pod"])) @ np.asarray(T)
    R = E[:3, :3]
    ry = -np.arcsin(np.clip(R[2, 0], -1, 1))
    rx = np.arctan2(R[2, 1], R[2, 2])
    rz = np.arctan2(R[1, 0], R[0, 0])
    e = np.array([*E[:3, 3], rx, ry, rz])
    if np.abs(e[:3]).max() > 0.05 or np.abs(e[3:]).max() > np.radians(20):
        return False, e
    return bool(_TOL.evaluate(e, int(r["s"]))["ok"]), e


def read_pred(out, name, sp):
    f = pred_path(out, name, sp)
    return [json.loads(l) for l in open(f)] if f.exists() else None


def score(rows, preds):
    errs, ok, ms, es = [], [], [], []
    for r, p in zip(rows, preds):
        ms.append(p["ms"])
        if p.get("T") is None:
            errs.append(None)
            ok.append(False)
            es.append(None)
            continue
        dt, dr = pose_err(p["T"], r["T_cam_pod"])
        errs.append((dt, dr))
        g, e = tol_ok(p["T"], r)
        ok.append(g)
        es.append(e)
    return errs, ok, ms, es


def summarize(errs, ok, ms, n):
    e = np.array([x for x in errs if x is not None]) if any(x is not None for x in errs) else np.zeros((0, 2))
    d = {"장 수": n, "자세 나옴": round(len(e) / n, 4), "성공률(Phase0)": round(float(np.mean(ok)), 4)}
    if len(e):
        d.update({"평균 mm": round(float(e[:, 0].mean()), 2), "중앙 mm": round(float(np.median(e[:, 0])), 2),
                  "P95 mm": round(float(np.percentile(e[:, 0], 95)), 2), "평균 °": round(float(e[:, 1].mean()), 3),
                  "P95 °": round(float(np.percentile(e[:, 1], 95)), 3),
                  "3mm·2° 안": round(float(((e[:, 0] <= 3) & (e[:, 1] <= 2)).sum() / n), 4)})
    d["1장 ms(중앙)"] = round(float(np.median(ms[5:] if len(ms) > 10 else ms)), 1)
    return d


def stage_hybrid(data, out, best_ai, best_kp, best_cl):
    """H1 AI 영역 + 일반 영상처리, H2 AI 자세 + 깊이 ICP 다듬기 (H3 교차 검증은 보고서에서)"""
    from pycocotools import mask as mu
    for sp in SPLITS:
        rows = {r["file"]: r for r in load(data, sp)}
        P_ai = {p["file"]: p for p in read_pred(out, best_ai, sp)}
        P_kp = {p["file"]: p for p in read_pred(out, best_kp, sp)}

        def h1(img, r, sp_):
            p = P_ai[r["file"]]
            if not p.get("box"):
                return {"T": None, "ms_add": p["ms"]}
            x0, y0, x1, y1 = p["box"]
            pad = 0.1
            dx, dy = (x1 - x0) * pad, (y1 - y0) * pad
            roi = (int(max(0, x0 - dx)), int(max(0, y0 - dy)), int(min(r["w"], x1 + dx)), int(min(r["h"], y1 + dy)))
            mask = mu.decode(p["rle"]) if p.get("rle") else None
            pr = prior_pose(r, sp_)
            if best_cl == "depth_icp":
                return {"T": icp_pose(depth_of(data, sp_, r), r["K"], pr, roi=roi, mask=mask), "ms_add": p["ms"]}
            return {"T": canny_pose(img, r["K"], pr, roi=roi), "ms_add": p["ms"]}

        def h2(img, r, sp_):
            p = P_kp[r["file"]]
            if p.get("T") is None:
                return {"T": None, "ms_add": p["ms"]}
            T0 = np.asarray(p["T"])
            T = icp_pose(depth_of(data, sp_, r), r["K"], T0)
            return {"T": T if T is not None else T0, "ms_add": p["ms"]}
        run_predict(f"H1_{best_ai}+{best_cl}", data, out, h1, splits=(sp,))
        run_predict(f"H2_{best_kp}+depth_icp", data, out, h2, splits=(sp,))


def cross_check(rows, pa, pb, thr=(10.0, 3.0)):
    """H3: 두 방법이 모두 자세를 내고 서로 thr 안이면 a 결과를 씀, 아니면 '다시 찍기'(실패로 세지 않고 따로)"""
    acc, ok, wrong, ms = [], [], [], []
    for r, a, b in zip(rows, pa, pb):
        ms.append(a["ms"] + b["ms"])
        if a.get("T") is None or b.get("T") is None:
            acc.append(False)
            continue
        dt, dr = pose_err(a["T"], b["T"])
        if dt > thr[0] or dr > thr[1]:
            acc.append(False)
            continue
        acc.append(True)
        g, _ = tol_ok(a["T"], r)
        ok.append(g)
        wrong.append(not g)
    n = len(rows)
    return {"장 수": n, "받아들인 비율": round(float(np.mean(acc)), 4), "다시 찍기 비율": round(1 - float(np.mean(acc)), 4),
            "받아들인 것 중 성공": round(float(np.mean(ok)), 4) if ok else 0.0,
            "잘못 받아들임(전체 대비)": round(float(np.sum(wrong) / n), 4), "1장 ms(중앙, 둘 합)": round(float(np.median(ms)), 1)}


def bins_of(r):
    lv = "아랫단" if r["kind"] == "rack" and r["scene"] in ("RACK_S1", "RACK_S2") else (
        "윗단" if r["kind"] == "rack" else r["kind"])
    d = r["dist"]
    return {"장소": lv, "거리": "<0.3" if d < 0.3 else ("0.3~0.5" if d < 0.5 else ">=0.5"),
            "보는 각(좌우)": "|yaw|<15°" if abs(r["orbit_yaw"]) < 15 else "|yaw|>=15°",
            "조명": "어두움(<0.6)" if r["light"] < 0.6 else ("밝음(>1.2)" if r["light"] > 1.2 else "보통"),
            "잡는 방향 s": str(r["s"]), "넣는 중": "넣는 중" if r["insert"] else "다가가기",
            "블러": "있음" if r["blur"] else "없음"}


def stage_report(data, out):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    rep = out / "report"
    rep.mkdir(exist_ok=True)
    plt.rcParams["font.family"] = ["NanumGothic", "Noto Sans CJK KR", "DejaVu Sans"]
    names = [n for n in AI + CLASSIC if read_pred(out, n, "test")]
    names += sorted({p.stem.rsplit("_test", 1)[0] for p in (out / "pred").glob("H*_test.jsonl")})
    table, per = {}, {}
    for sp in SPLITS:
        rows = load(data, sp)
        for n in names:
            pr = read_pred(out, n, sp)
            if pr is None:
                continue
            errs, ok, ms, es = score(rows, pr)
            table[(n, sp)] = summarize(errs, ok, ms, len(rows))
            per[(n, sp)] = (errs, ok, es)
    # 하이브리드 H3
    ai_rank = sorted([n for n in AI if (n, "test") in table], key=lambda n: -table[(n, "test")]["성공률(Phase0)"])
    cl_rank = sorted([n for n in CLASSIC if (n, "test") in table], key=lambda n: -table[(n, "test")]["성공률(Phase0)"])
    h3 = {}
    if ai_rank and cl_rank:
        for sp in SPLITS:
            rows = load(data, sp)
            for a in ai_rank[:2]:
                for b in cl_rank[:1] + ai_rank[:2]:
                    if a == b:
                        continue
                    h3[(f"H3 {a} x {b}", sp)] = cross_check(rows, read_pred(out, a, sp), read_pred(out, b, sp))
    # 시간
    times = {}
    for n, f in ((YOLO_NAME, "yolo_time.txt"), ("keypoint_rcnn", "keypoint_rcnn_time.txt"),
                 ("mask_rcnn", "mask_rcnn_time.txt"), ("rfdetr_keypoint", "rfdetr_time.txt"),
                 ("two_stage_yolo", "two_stage_time.txt")):
        p = out / "weights" / f
        times[n] = round(float(p.read_text()) / 60, 1) if p.exists() else None
    # 조건별 (test)
    rows = load(data, "test")
    cond = {}
    for n in names:
        if (n, "test") not in per:
            continue
        _, ok, _ = per[(n, "test")]
        for r, g in zip(rows, ok):
            for k, v in bins_of(r).items():
                cond.setdefault((k, v), {}).setdefault(n, []).append(g)
    # ---- 출력 ----
    cols = ["장 수", "자세 나옴", "성공률(Phase0)", "3mm·2° 안", "중앙 mm", "평균 mm", "P95 mm", "평균 °", "P95 °", "1장 ms(중앙)"]
    L = ["# Pod 6D 비전 비교 결과 (실제 로봇 PR #14 그리퍼 Gemini 2 데이터)", "",
         f"- 데이터: `{data}` (라벨 검사: `check.json`)",
         "- 성공률(Phase0): 추정 자세로 가운데 넣기 -> 오므리기를 했을 때 그리퍼(PR #14 상자)가 진짜 Pod 에 닿지 않는 비율 (tools/grasp_tolerance.py)",
         "- 일반 영상처리 · 마스크 방식의 '사전 자세' = 정답 + 정차 · 칸 오차 크기 무작위 오차 (로봇이 지도로 아는 대략 위치)", ""]
    for sp in SPLITS:
        L += [f"## {'시험 (처음 보는 칸)' if sp == 'test' else '처음 보는 선반 E4'}", "",
              "| 방법 | 학습(분) | " + " | ".join(cols) + " |", "|" + "---|" * (len(cols) + 2)]
        for n in names:
            if (n, sp) in table:
                t = table[(n, sp)]
                L.append(f"| {n} | {times.get(n) if times.get(n) is not None else '-'} | " + " | ".join(str(t.get(c, '-')) for c in cols) + " |")
        L.append("")
        hs = [(k, v) for k, v in h3.items() if k[1] == sp]
        if hs:
            hc = list(hs[0][1].keys())
            L += ["| H3 교차 검증 | " + " | ".join(hc) + " |", "|" + "---|" * (len(hc) + 1)]
            for (k, _), v in hs:
                L.append(f"| {k} | " + " | ".join(str(v[c]) for c in hc) + " |")
            L.append("")
    L += ["## 조건별 성공률 (시험 세트)", ""]
    keys = sorted({k for k, _ in cond})
    for k in keys:
        vals = sorted(v for kk, v in cond if kk == k)
        L += [f"### {k}", "", "| 방법 | " + " | ".join(f"{v} (n={len(next(iter(cond[(k, v)].values())))})" for v in vals) + " |",
              "|" + "---|" * (len(vals) + 1)]
        for n in names:
            if all(n in cond[(k, v)] for v in vals):
                L.append(f"| {n} | " + " | ".join(f"{np.mean(cond[(k, v)][n]):.3f}" for v in vals) + " |")
        L.append("")
    (rep / "결과.md").write_text("\n".join(L))
    (rep / "결과.json").write_text(json.dumps({"단독·하이브리드": {f"{k[0]}|{k[1]}": v for k, v in table.items()},
                                               "H3": {f"{k[0]}|{k[1]}": v for k, v in h3.items()}, "학습 분": times},
                                              ensure_ascii=False, indent=1))
    # 그래프: 성공률 · P95 mm · 속도
    ns = [n for n in names if (n, "test") in table]
    fig, ax = plt.subplots(1, 3, figsize=(18, 5))
    for a, key, tt in zip(ax, ["성공률(Phase0)", "P95 mm", "1장 ms(중앙)"], ["성공률 (Phase 0, 높을수록 좋음)", "위치 오차 P95 mm (낮을수록)", "1장 처리 ms (낮을수록)"]):
        v1 = [table[(n, "test")].get(key, np.nan) for n in ns]
        v2 = [table.get((n, "test_unseen"), {}).get(key, np.nan) for n in ns]
        x = np.arange(len(ns))
        a.bar(x - 0.2, v1, 0.4, label="시험", color="#3b6ea5")
        a.bar(x + 0.2, v2, 0.4, label="처음 보는 선반 E4", color="#e08a3c")
        a.set_xticks(x)
        a.set_xticklabels(ns, rotation=35, ha="right", fontsize=8)
        a.set_title(tt)
        if key != "성공률(Phase0)":
            a.set_yscale("log")
        a.grid(axis="y", alpha=0.3)
    ax[0].legend()
    plt.tight_layout()
    plt.savefig(rep / "비교.png", dpi=130)
    plt.close()
    # 좋은 · 나쁜 예 (시험 세트, 방법마다 2 + 2)
    ex = rep / "예시"
    ex.mkdir(exist_ok=True)
    for n in ns:
        errs, ok, _ = per[(n, "test")]
        good = [i for i, g in enumerate(ok) if g][:2]
        bad = [i for i, g in enumerate(ok) if not g][:2]
        tiles = []
        for i in good + bad:
            r = rows[i]
            img = cv2.imread(str(data / "images" / "test" / f"{r['file']}.jpg"))
            p = read_pred(out, n, "test")[i]
            gt_uv = (np.asarray(r["K"]) @ ((np.asarray(r["T_cam_pod"])[:3, :3] @ KP3D.T).T + np.asarray(r["T_cam_pod"])[:3, 3]).T).T
            gt_uv = gt_uv[:, :2] / gt_uv[:, 2:]
            for u, v in gt_uv:
                cv2.circle(img, (int(u), int(v)), 4, (0, 255, 0), 1)
            if p.get("T") is not None:
                T = np.asarray(p["T"])
                uv = (np.asarray(r["K"]) @ ((T[:3, :3] @ KP3D.T).T + T[:3, 3]).T).T
                uv = uv[:, :2] / uv[:, 2:]
                for u, v in uv:
                    if abs(u) < 5000 and abs(v) < 5000:
                        cv2.drawMarker(img, (int(u), int(v)), (0, 0, 255), cv2.MARKER_CROSS, 9, 2)
            e = errs[i]
            txt = f"{'OK' if ok[i] else 'NG'} " + ("no pose" if e is None else f"{e[0]:.1f}mm {e[1]:.2f}deg")
            cv2.putText(img, txt, (8, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
            tiles.append(cv2.resize(img, (480, 268)))
        if tiles:
            while len(tiles) < 4:
                tiles.append(np.zeros_like(tiles[0]))
            cv2.imwrite(str(ex / f"{n}.jpg"), np.vstack([np.hstack(tiles[:2]), np.hstack(tiles[2:4])]))
    log("[REPORT]", rep / "결과.md")
    return table, h3


# ======================= main =======================
def main():
    global LOG
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--yolo-epochs", type=int, default=80)
    ap.add_argument("--rcnn-epochs", type=int, default=8)
    ap.add_argument("--rfdetr-epochs", type=int, default=20)
    ap.add_argument("--yolo-model", default="yolo11n-pose.pt", help="yolo11n-pose.pt / yolo11s-pose.pt / yolo11m-pose.pt")
    ap.add_argument("stages", nargs="+", help="all | check convert yolo krcnn mrcnn rfdetr gdino classic hybrid report")
    a = ap.parse_args()
    global YOLO_MODEL, YOLO_NAME
    YOLO_MODEL, YOLO_NAME = a.yolo_model, a.yolo_model.replace(".pt", "").replace("-", "_")
    AI[0] = YOLO_NAME
    data, out = Path(a.data).resolve(), Path(a.out).resolve()
    out.mkdir(parents=True, exist_ok=True)
    LOG = out / "bench.log"
    st = ["check", "convert", "classic", "yolo", "krcnn", "mrcnn", "rfdetr", "gdino", "hybrid", "report"] if "all" in a.stages else a.stages
    os.chdir(out)
    for s in st:
        t0 = time.time()
        log(f"===== {s} 시작 {time.strftime('%H:%M:%S')}")
        try:
            if s == "check":
                c = stage_check(data, out)
                if not c["통과"]:
                    log("[CHECK] 라벨 검사 실패 -> 멈춤", c["실패 세트"])
                    return
            elif s == "convert":
                if not (data / "yolo" / "data.yaml").exists():
                    os.system(f"{sys.executable} {ROOT / 'tools/pod_convert.py'} --data {data}")
            elif s == "classic":
                run_classic(data, out)
            elif s == "yolo":
                train_yolo(data, out, a.yolo_epochs)
            elif s == "krcnn":
                train_krcnn(data, out, a.rcnn_epochs)
            elif s == "mrcnn":
                train_mrcnn(data, out, a.rcnn_epochs)
            elif s == "rfdetr":
                train_rfdetr(data, out, a.rfdetr_epochs)
            elif s == "two":
                train_two_stage(data, out, a.yolo_epochs)
            elif s == "gdino":
                run_gdino(data, out)
            elif s == "hybrid":
                tb, _ = stage_report(data, out)
                ai = sorted([n for n in AI if (n, "test") in tb], key=lambda n: -tb[(n, "test")]["성공률(Phase0)"])
                kp = [n for n in ai if n in (YOLO_NAME, "keypoint_rcnn", "rfdetr_keypoint", "two_stage_yolo")]
                cl = sorted([n for n in CLASSIC if (n, "test") in tb], key=lambda n: -tb[(n, "test")]["성공률(Phase0)"])
                log(f"[HYBRID] 고른 것: AI {ai[:1]}, 키포인트 AI {kp[:1]}, 일반 {cl[:1]}")
                stage_hybrid(data, out, ai[0], kp[0], cl[0])
            elif s == "report":
                stage_report(data, out)
        except Exception as e:                       # 한 단계가 실패해도 다음 단계는 진행 (보고서에 빠진 것으로 남음)
            import traceback
            log(f"[ERROR] {s}: {e!r}\n{traceback.format_exc()}")
        log(f"===== {s} 끝 ({(time.time() - t0) / 60:.1f} 분)")


if __name__ == "__main__":
    main()
