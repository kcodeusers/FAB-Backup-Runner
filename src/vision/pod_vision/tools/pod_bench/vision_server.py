"""비전 서버 — Isaac 닫힌 고리 시험(isaac/vision_loop_main.py)이 보낸 사진 · 깊이로 Pod 6D 를 추정해 돌려줌

    .venv_vision/bin/python tools/pod_bench/vision_server.py --weights runs/bench_v1 --dir /tmp/vloop
주고받기 (파일): Isaac 이 DIR/req_<id>.npz (rgb BGR, depth_mm, K, prior 4x4 OpenCV, method) 를 쓰면
               서버가 DIR/res_<id>.json ({"T": 4x4 또는 null, "ms": 추정 시간, "note": ...}) 을 씀
방법 이름: yolo11n_pose keypoint_rcnn rfdetr_keypoint mask_rcnn gdino_sam2 canny_contour depth_icp
          H1:<AI>+<일반>   (AI 박스 · 마스크 영역 안에서 일반 영상처리)
          H2:<키포인트 AI>  (AI 자세 -> 깊이 ICP 다듬기)
          H3:<A>|<B>       (두 방법이 10 mm · 3° 안에서 맞으면 A, 아니면 null + note "다시 찍기")
          F:<키포인트 AI>   (AI 자세, AI 가 못 내면 명목 자세에서 깊이 ICP — 2차 C4)
          fixed            (비전 없음: 명목 자세 그대로)   oracle 은 Isaac 쪽에서 처리
"""
import argparse
import json
import os
import sys
import time
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import bench as B  # noqa: E402
from classical import canny_pose, icp_pose, noisy_depth  # noqa: E402
from common import pose_err  # noqa: E402

_M = {}


def base_pred(name, W):
    """학습된 모델 하나 -> pred(img, r) -> dict(T, box, rle, ...)"""
    if name in _M:
        return _M[name]
    import torch
    if name.startswith("yolo"):
        from ultralytics import YOLO
        eng = W / "weights/yolo/weights/best.engine"                 # TensorRT FP16 로 바꿔 둔 게 있으면 그걸로 (빠름)
        m = YOLO(str(eng if eng.exists() else W / "weights/yolo/weights/best.pt"), task="pose")

        def f(img, r):
            p = m.predict(img, verbose=False, imgsz=960)[0]
            if p.keypoints is None or len(p.boxes) == 0:
                return None
            i = int(p.boxes.conf.argmax())
            k = p.keypoints.data[i].cpu().numpy()
            _M["last_cls"] = (str(m.names[int(p.boxes.cls[i])]), float(p.boxes.conf[i]))      # 색(상태) 판정: pod_before(미완) / pod_after(완성). 화면 · 기록용
            _M["last_draw"] = dict(box=p.boxes.xyxy[i].cpu().numpy().tolist(), uv=k[:, :2].tolist(), ok=(k[:, 2] > 0.5).tolist(),
                                   label=f"{m.names[int(p.boxes.cls[i])]} {float(p.boxes.conf[i]):.2f}")
            return B.kp_result(k[:, :2], k[:, 2] > 0.5, r, p.boxes.xyxy[i].cpu().numpy().round().astype(int).tolist())
    elif name == "two_stage_yolo":
        from ultralytics import YOLO
        from make_crops import crop_box, do_crop

        def _load(sub):
            d = W / f"weights/{sub}/weights"
            return YOLO(str(d / "best.engine" if (d / "best.engine").exists() else d / "best.pt"), task="pose")
        m1, m2 = _load("yolo"), _load("yolo_crop")

        def f(img, r):
            p = m1.predict(img, verbose=False, imgsz=960)[0]
            if len(p.boxes) == 0:
                return None
            box = p.boxes.xyxy[int(p.boxes.conf.argmax())].cpu().numpy()
            im, (ox, oy, k) = do_crop(img, crop_box(box, img.shape[1], img.shape[0]))
            q = m2.predict(im, verbose=False, imgsz=640)[0]
            if q.keypoints is None or len(q.boxes) == 0:
                return None
            kk = q.keypoints.data[int(q.boxes.conf.argmax())].cpu().numpy()
            return B.kp_result(kk[:, :2] / k + [ox, oy], kk[:, 2] > 0.5, r, box.round().astype(int).tolist())
    elif name in ("keypoint_rcnn", "mask_rcnn"):
        from torchvision.models.detection import keypointrcnn_resnet50_fpn, maskrcnn_resnet50_fpn
        from torchvision.models.detection.faster_rcnn import FastRCNNPredictor
        from torchvision.models.detection.keypoint_rcnn import KeypointRCNNPredictor
        from torchvision.models.detection.mask_rcnn import MaskRCNNPredictor
        if name == "keypoint_rcnn":
            m = keypointrcnn_resnet50_fpn(weights=None, weights_backbone=None, min_size=536, max_size=960)
            m.roi_heads.box_predictor = FastRCNNPredictor(1024, 2)
            m.roi_heads.keypoint_predictor = KeypointRCNNPredictor(512, 12)
        else:
            m = maskrcnn_resnet50_fpn(weights=None, weights_backbone=None, min_size=536, max_size=960)
            m.roi_heads.box_predictor = FastRCNNPredictor(1024, 2)
            m.roi_heads.mask_predictor = MaskRCNNPredictor(256, 256, 2)
        m.load_state_dict(torch.load(W / f"weights/{name}.pt", map_location="cuda"))
        m = m.cuda().eval()

        @torch.no_grad()
        def f(img, r):
            x = torch.from_numpy(cv2.cvtColor(img, cv2.COLOR_BGR2RGB)).permute(2, 0, 1).float().cuda() / 255
            o = m([x])[0]
            if len(o["scores"]) == 0:
                return None
            if name == "keypoint_rcnn":
                return B.kp_result(o["keypoints"][0, :, :2].cpu().numpy(), o["keypoints_scores"][0].cpu().numpy() > 0, r,
                                   o["boxes"][0].cpu().numpy().round().astype(int).tolist())
            return B.mask_result((o["masks"][0, 0].cpu().numpy() > 0.5).astype(np.uint8), r, "loop")
    elif name == "rfdetr_keypoint":
        from rfdetr import RFDETRKeypointPreview
        wd = W / "weights/rfdetr"
        ck = next(c for c in [wd / "checkpoint_best_total.pth"] + sorted(wd.glob("*.pth")) if c.exists())
        m = RFDETRKeypointPreview(num_keypoints_per_class=[12], resolution=576, pretrain_weights=str(ck))

        def f(img, r):
            d = m.predict(cv2.cvtColor(img, cv2.COLOR_BGR2RGB), threshold=0.2)
            if d is None or len(d) == 0:
                return None
            i = int(np.argmax(np.asarray(d.detection_confidence)))
            kc = np.asarray(d.keypoint_confidence[i])
            return B.kp_result(np.asarray(d.xy[i], float), kc > 0.3, r, np.asarray(d.data["xyxy"][i]).round().astype(int).tolist())
    elif name == "gdino_sam2":
        from PIL import Image
        from transformers import AutoModelForZeroShotObjectDetection, AutoProcessor, Sam2Model, Sam2Processor
        dp = AutoProcessor.from_pretrained("IDEA-Research/grounding-dino-tiny")
        dm = AutoModelForZeroShotObjectDetection.from_pretrained("IDEA-Research/grounding-dino-tiny").cuda().eval()
        spp = Sam2Processor.from_pretrained("facebook/sam2.1-hiera-tiny")
        sm = Sam2Model.from_pretrained("facebook/sam2.1-hiera-tiny").cuda().eval()

        @torch.no_grad()
        def f(img, r):
            im = Image.fromarray(cv2.cvtColor(img, cv2.COLOR_BGR2RGB))
            x = dp(images=im, text="a gray plastic box.", return_tensors="pt").to("cuda")
            res = dp.post_process_grounded_object_detection(dm(**x), x.input_ids, threshold=0.3, text_threshold=0.25,
                                                            target_sizes=[im.size[::-1]])[0]
            if len(res["boxes"]) == 0:
                return None
            b = res["boxes"][int(res["scores"].argmax())].tolist()
            si = spp(images=im, input_boxes=[[b]], return_tensors="pt").to("cuda")
            mk = spp.post_process_masks(sm(**si, multimask_output=False).pred_masks.cpu(), si["original_sizes"])[0]
            return B.mask_result((mk[0, 0].numpy() > 0).astype(np.uint8), r, "loop")
    elif name == "canny_contour":
        def f(img, r):
            return {"T": canny_pose(img, r["K"], np.asarray(r["prior"]))}
    elif name == "depth_icp":
        def f(img, r):
            return {"T": icp_pose(r["depth_z"], r["K"], np.asarray(r["prior"]))}
    else:
        raise KeyError(name)
    _M[name] = f
    return f


def slot_pred(img, W, K=None, dep=None, skind=""):
    """빈 칸 AI (runs/slot_v1/colab/best.pt, 클래스 slot_empty / slot_occupied, 키포인트 5 = 놓일 자리 모서리 4 + 가운데)
    -> [{state, conf, box, center}] 사진 안의 칸 전부"""
    if "slot" not in _M:
        from ultralytics import YOLO
        import os                                                 # FAB_SLOT_WEIGHTS: 색 Pod 로 다시 학습한 모델(runs/slot_color_v1/...) 등
        _M["slot"] = YOLO(os.environ.get("FAB_SLOT_WEIGHTS") or str(W.parent / "slot_v1/colab/best.pt"), task="pose")
    m = _M["slot"]
    p = m.predict(img, verbose=False, imgsz=960, conf=0.25)[0]
    out = []
    for i in range(len(p.boxes)):
        k = p.keypoints.data[i].cpu().numpy()
        nm = m.names[int(p.boxes.cls[i])].replace("slot_", "")     # 새 모델: empty / before(미완, 주황) / after(완성, 초록) -> 찬 칸은 occupied + kind
        out.append(dict(state="occupied" if nm in ("before", "after") else nm, kind=nm, conf=round(float(p.boxes.conf[i]), 3),
                        box=[int(v) for v in p.boxes.xyxy[i].cpu().numpy().round()], center=[round(float(k[4, 0]), 1), round(float(k[4, 1]), 1)]))
        if K is not None and nm == "empty":                      # 빈 칸의 자세(카메라 기준): 키포인트 PnP -> 깊이 평면으로 다듬기 (tools/eval_slot_depth.py, 12-15). 기록용
            try:
                out[-1].update(slot_pose(k[:, :2].astype(np.float64), K, dep, skind))
            except Exception as e:  # noqa: BLE001
                out[-1]["pose_why"] = f"오류 {e!r}"
    return out


SLOT_OFF = {"port": 0.00153, "shelf": -0.0074, "stocker": 0.00147}     # 보이는 판과 칸 기준면의 높이 차 (val 에서 잰 값, runs/eval_slot_depth/summary.json)


def slot_pose(k, K, dep, skind):
    import cv2
    import sys
    if "esd" not in _M:
        sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
        import eval_slot_depth
        _M["esd"] = eval_slot_depth
    E = _M["esd"]
    ok, rv, tv = cv2.solvePnP(E.SLOT3D, k, np.asarray(K, float), None, flags=cv2.SOLVEPNP_IPPE)
    if not ok:
        return dict(pose_why="PnP 실패")
    T0 = np.eye(4)
    T0[:3, :3], T0[:3, 3] = cv2.Rodrigues(rv)[0], tv.ravel()
    res = dict(T_pnp=T0.tolist(), T=T0.tolist(), pose_src="pnp")
    if dep is not None:
        _, Tc, info = E.refine(k, K, dep, T0, off=SLOT_OFF.get(skind, 0.0))
        if Tc is not None:
            res.update(T=Tc.tolist(), pose_src="depth")
        else:
            res["pose_why"] = info.get("why", "")
    return res


AGREE_MM = float(os.environ.get("FAB_AGREE_MM", "5.0"))      # AI 자세와 ICP 자세 차이 허용 (예전 4.0)
AGREE_DEG = float(os.environ.get("FAB_AGREE_DEG", "2.0"))    # (예전 1.5)


def run(method, img, r, W):
    """-> (T 4x4 or None, note)"""
    if method == "fixed":
        return np.asarray(r["prior"]), "명목 자세"
    if method.startswith("H1:"):
        ai, cl = method[3:].split("+")
        p = base_pred(ai, W)(img, r) or {}
        if not p.get("box"):
            return None, "AI 영역 없음"
        x0, y0, x1, y1 = p["box"]
        dx, dy = (x1 - x0) * 0.1, (y1 - y0) * 0.1
        roi = (int(max(0, x0 - dx)), int(max(0, y0 - dy)), int(min(r["w"], x1 + dx)), int(min(r["h"], y1 + dy)))
        mask = None
        if p.get("rle"):
            from pycocotools import mask as mu
            mask = mu.decode(p["rle"])
        if cl == "depth_icp":
            return icp_pose(r["depth_z"], r["K"], np.asarray(r["prior"]), roi=roi, mask=mask), ""
        return canny_pose(img, r["K"], np.asarray(r["prior"]), roi=roi), ""
    if method.startswith("H2:"):
        p = base_pred(method[3:], W)(img, r) or {}
        if p.get("T") is None:
            return None, "AI 자세 없음"
        T0 = np.asarray(p["T"])
        T = icp_pose(r["depth_z"], r["K"], T0)
        return (T if T is not None else T0), ("ICP 실패 -> AI 그대로" if T is None else "")
    if method.startswith("H2F:"):                     # 2차 최고: H2(AI -> ICP), AI 가 못 내면 명목 자세에서 ICP
        p = base_pred(method[4:], W)(img, r) or {}
        if p.get("T") is None:
            return icp_pose(r["depth_z"], r["K"], np.asarray(r["prior"])), "AI 없음 -> ICP"
        T0 = np.asarray(p["T"])
        T = icp_pose(r["depth_z"], r["K"], T0)
        return (T if T is not None else T0), "AI -> ICP"
    if method.startswith("H2G:"):                     # H2F + 의심 검사: AI 와 ICP 가 4 mm · 1.5° 넘게 다르거나 ICP 실패면 "다시 찍기" (2026-12-13)
        p = base_pred(method[4:], W)(img, r) or {}
        if p.get("T") is None:
            T = icp_pose(r["depth_z"], r["K"], np.asarray(r["prior"]))
            return (T, "AI 없음 -> ICP") if T is not None else (None, "다시 찍기(AI · ICP 모두 없음)")
        T0 = np.asarray(p["T"])
        T = icp_pose(r["depth_z"], r["K"], T0)
        if T is None:
            return None, "다시 찍기(ICP 실패)"
        dt, dr = pose_err(T0, T)
        # 12-17 fast4_4 amr_1 (새 Pod, s1): 3.9 mm · 1.5° (각도가 1.5 를 살짝 넘음) 로 거절 -> 3번 다시 찍고 싣기 실패. 같은 실행의 다른 로봇은 3.2~3.5 mm · 1.4~1.5° 로 통과.
        # 기준이 평소 값에 붙어 있었음 -> 5 mm · 2° 로 (FAB_AGREE_MM / FAB_AGREE_DEG). 집을 때는 ICP 결과를 쓰므로 AI 쪽 오차는 최종 자세에 안 들어감
        if dt > AGREE_MM or dr > AGREE_DEG:
            return None, f"다시 찍기(AI-ICP {dt:.1f} mm {dr:.1f}°)"
        return T, f"AI -> ICP ({dt:.1f} mm {dr:.1f}°)"
    if method.startswith("H2C:"):                     # H2G + 교차 확인: AI 와 ICP 가 어긋나면 명목 자세에서 ICP 를 한 번 더.
        # 두 ICP 가 4 mm · 1.5° 안에서 맞으면 명목 ICP 를 씀 (AI 가 배경에 끌려 틀려도 깊이는 맞는 경우 · 스토커 IO1, 2026-12-13 run6)
        T, note = run("H2G:" + method[4:], img, r, W)
        if T is not None or not note.startswith("다시 찍기(AI-ICP"):
            return T, note
        p = base_pred(method[4:], W)(img, r) or {}
        Ta = icp_pose(r["depth_z"], r["K"], np.asarray(p["T"]))
        Tp = icp_pose(r["depth_z"], r["K"], np.asarray(r["prior"]))
        if Ta is None or Tp is None:
            return None, note
        dt, dr = pose_err(Ta, Tp)
        if dt > 4.0 or dr > 1.5:
            return None, f"{note[:-1]}, ICP 두 개도 {dt:.1f} mm {dr:.1f}°)"
        return Tp, f"AI 틀림 -> 명목 ICP (ICP 둘 차이 {dt:.1f} mm {dr:.1f}°)"
    if method.startswith("F:"):                       # C4: AI 자세 (재투영 크면 ICP 다듬기), AI 가 못 내면 명목 자세에서 ICP
        p = base_pred(method[2:], W)(img, r) or {}
        if p.get("T") is None:
            return icp_pose(r["depth_z"], r["K"], np.asarray(r["prior"])), "AI 없음 -> ICP"
        return np.asarray(p["T"]), "AI"
    if method.startswith("H3:"):
        a, b = method[3:].split("|")
        Ta, _ = run(a, img, r, W)
        Tb, _ = run(b, img, r, W)
        if Ta is None or Tb is None:
            return None, "다시 찍기(한쪽 없음)"
        dt, dr = pose_err(Ta, Tb)
        if dt > 10 or dr > 3:
            return None, f"다시 찍기(차이 {dt:.1f} mm {dr:.1f}°)"
        return Ta, f"일치 {dt:.1f} mm {dr:.1f}°"
    p = base_pred(method, W)(img, r) or {}
    return (None if p.get("T") is None else np.asarray(p["T"])), ""


VIEW = os.environ.get("FAB_VISION_VIEW", "1") != "0"


def save_view(D, rid, img, method, ms, note, slots, ok):
    """인식 결과를 사진 위에 그려 저장 (2026-12-17, AI 노트북 화면용). D/view_latest.jpg (+ view_latest.json) 를 vision_view.py 가 보여 줌.
    그리다 실패해도 인식 결과에는 영향 없음. FAB_VISION_VIEW=0 이면 끔."""
    try:
        import cv2
        im = np.ascontiguousarray(img[:, :, :3]).copy()          # 요청 파일의 "rgb" 는 이미 BGR 순서 (Isaac 쪽에서 바꿔 넣음)
        h, w = im.shape[:2]
        th = max(2, w // 480)
        d = _M.get("last_draw")
        if d and method != "slot":
            x0, y0, x1, y1 = (int(round(v)) for v in d["box"])
            col = (0, 200, 0) if ok else (0, 0, 230)
            cv2.rectangle(im, (x0, y0), (x1, y1), col, th)
            cv2.putText(im, d["label"], (x0, max(y0 - 8, 24)), cv2.FONT_HERSHEY_SIMPLEX, w / 1100, col, th)
            for (u, v), good in zip(d["uv"], d["ok"]):
                cv2.circle(im, (int(round(u)), int(round(v))), th * 3, (0, 230, 255) if good else (120, 120, 120), -1)
        for x in slots or []:
            col = {"empty": (230, 160, 0), "before": (0, 150, 255), "after": (0, 200, 0)}.get(x.get("kind"), (200, 200, 200))
            b = x["box"]
            cv2.rectangle(im, (b[0], b[1]), (b[2], b[3]), col, th)
            cv2.putText(im, f"{x.get('kind', x['state'])} {x['conf']:.2f}", (b[0], max(b[1] - 8, 24)), cv2.FONT_HERSHEY_SIMPLEX, w / 1100, col, th)
            cv2.circle(im, (int(x["center"][0]), int(x["center"][1])), th * 3, col, -1)
        if w > 960:
            im = cv2.resize(im, (960, int(h * 960 / w)), interpolation=cv2.INTER_AREA)
        # 요청 이름이 amr_N_... 이면 로봇별 파일(view_amr_N.*)로도 남김: 창구 하나로 여러 로봇 요청이 한 폴더에 와도 로봇별로 볼 수 있게
        parts = rid.split("_")
        names = ["latest"] + ([f"{parts[0]}_{parts[1]}"] if len(parts) > 2 and parts[0] == "amr" and parts[1].isdigit() else [])
        pod = None                                   # 화면에 글로 보여 줄 판정: Pod 종류(미완 before / 완성 after) · 신뢰도 · 찾은 꼭짓점 수, 칸마다의 상태
        if d and method != "slot":
            nm, _, cf = d["label"].rpartition(" ")
            pod = {"kind": nm.replace("pod_", ""), "conf": float(cf) if cf.replace(".", "", 1).isdigit() else None,
                   "kp": [int(sum(bool(g) for g in d["ok"])), len(d["ok"])]}
        text = json.dumps({"id": rid, "method": method, "ms": round(ms, 1), "note": note, "ok": bool(ok), "wall": time.time(),
                           "label": d["label"] if d and method != "slot" else None, "pod": pod,
                           "slots": [{"kind": x.get("kind", x.get("state")), "conf": x.get("conf")} for x in slots or []]}, ensure_ascii=False)
        for nm in names:
            tmp = D / f"view_{nm}.tmp.jpg"
            cv2.imwrite(str(tmp), im, [cv2.IMWRITE_JPEG_QUALITY, 85])
            tmp.rename(D / f"view_{nm}.jpg")
            info = D / f"view_{nm}.tmp"
            info.write_text(text)
            info.rename(D / f"view_{nm}.json")
    except Exception as e:
        if not _M.get("view_warned"):
            _M["view_warned"] = True
            print(f"[VS] 결과 그림 저장 실패 (인식에는 영향 없음): {e!r}", flush=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--weights", required=True)
    ap.add_argument("--dir", required=True)
    ap.add_argument("--warm", default="", help="미리 불러올 방법 (쉼표)")
    a = ap.parse_args()
    W, D = Path(a.weights).resolve(), Path(a.dir)
    D.mkdir(parents=True, exist_ok=True)
    for m in filter(None, a.warm.split(",")):
        for part in m.replace("H1:", "").replace("H2G:", "").replace("H2C:", "").replace("H2:", "").replace("H3:", "").replace("+", "|").split("|"):
            if part not in ("fixed", "canny_contour", "depth_icp"):
                base_pred(part, W)
    (D / "ready").write_text("ok")
    print("[VS] 준비 끝", flush=True)
    while True:
        reqs = sorted(D.glob("req_*.npz"))
        if not reqs:
            if (D / "stop").exists():
                break
            time.sleep(0.01)
            continue
        for q in reqs:
            try:
                z = np.load(q, allow_pickle=False)
                img, dep = z["rgb"], z["depth_mm"].astype(np.float32)
                K, prior, method = z["K"].tolist(), z["prior"], str(z["method"])
            except Exception:
                time.sleep(0.05)               # 아직 쓰는 중
                continue
            rid = q.stem[4:]
            r = {"K": K, "w": img.shape[1], "h": img.shape[0], "prior": prior, "file": rid, "s": 1,
                 "depth_z": noisy_depth(dep, f"loop/{rid}")}
            t0 = time.perf_counter()
            slots = None
            _M.pop("last_cls", None)
            _M.pop("last_draw", None)
            try:
                if method == "slot":                    # 빈 칸 확인 (하역 전 자리 확인, 2026-12-14)
                    slots, T = slot_pred(img, W, K, dep, str(z["skind"]) if "skind" in z.files else ""), None
                    note = "칸 " + ", ".join(f"{x['state']} {x['conf']:.2f}" for x in slots) if slots else "칸 없음"
                else:
                    T, note = run(method, img, r, W)
            except Exception as e:
                T, note = None, f"오류 {e!r}"
            ms = 1000 * (time.perf_counter() - t0)
            tmp = D / f"res_{rid}.tmp"
            tmp.write_text(json.dumps({"T": None if T is None else np.asarray(T).tolist(), "ms": round(ms, 1), "note": note, "slots": slots},
                                      ensure_ascii=False))
            tmp.rename(D / f"res_{rid}.json")
            q.unlink()
            if VIEW:
                save_view(D, rid, img, method, ms, note, slots, T is not None or bool(slots))
            cls = _M.get("last_cls")
            print(f"[VS] {rid} {method} {'자세' if T is not None else '없음'} {ms:.0f} ms {note}" + (f" | 색 {cls[0]} {cls[1]:.2f}" if cls else ""), flush=True)


if __name__ == "__main__":
    main()
