"""Pod 데이터(isaac/pod_datagen_main.py 출력)를 모델별 학습 형식으로 바꿈 — 원본 사진은 링크만 (복사 안 함)

    .venv_vision/bin/python tools/pod_convert.py --data data/pod_v1

만드는 것 (DATA/ 아래)
    yolo/           YOLO-Pose: images/<세트> (링크), labels/<세트>/*.txt, data.yaml (kpt_shape [12, 3], flip_idx)
    coco/<세트>.json COCO 키포인트 + 마스크(RLE): Keypoint R-CNN, Mask R-CNN, 평가 공통
    rfdetr/         RF-DETR: train/ valid/ test/ 마다 사진 링크 + _annotations.coco.json
"""
import argparse
import json
import os
from pathlib import Path

import cv2
import numpy as np
from pycocotools import mask as mask_util

KP_NAMES = ["face_tl", "face_tr", "face_br", "face_bl", "lbar_it", "lbar_ot", "lbar_ob", "lbar_ib",
            "rbar_it", "rbar_ot", "rbar_ob", "rbar_ib"]
FLIP_IDX = [1, 0, 3, 2, 8, 9, 10, 11, 4, 5, 6, 7]
SKELETON = [[1, 2], [2, 3], [3, 4], [4, 1], [5, 6], [6, 7], [7, 8], [8, 5], [9, 10], [10, 11], [11, 12], [12, 9]]
CLASSES = ["pod"]
CLS_OF = lambda r: 0  # noqa: E731


def use_slot():
    """빈 곳 놓기 데이터(isaac/slot_datagen_main.py): 키포인트 5개, 클래스 = 칸 상태 (비었음 0 / 차 있음 1)"""
    global KP_NAMES, FLIP_IDX, SKELETON, CLASSES, CLS_OF
    KP_NAMES = ["front_left", "front_right", "back_right", "back_left", "center"]
    FLIP_IDX = [1, 0, 3, 2, 4]
    SKELETON = [[1, 2], [2, 3], [3, 4], [4, 1]]
    CLASSES = ["slot_empty", "slot_occupied"]
    CLS_OF = lambda r: 1 if r.get("state") == "occupied" else 0  # noqa: E731


def use_states(kind):
    """Pod 상태 색(공정 전 = 주황 / 공정 후 = 초록)을 클래스로: meta 의 pod_state (FAB_POD_COLORS=1 로 만든 데이터, 2026-12-14)
    pod: pod_before 0 / pod_after 1,  slot: slot_empty 0 / slot_before 1 / slot_after 2"""
    global CLASSES, CLS_OF
    if kind == "slot":
        CLASSES = ["slot_empty", "slot_before", "slot_after"]
        CLS_OF = lambda r: 0 if r.get("state") != "occupied" else {"before": 1, "after": 2}[r["pod_state"]]  # noqa: E731
    else:
        CLASSES = ["pod_before", "pod_after"]
        CLS_OF = lambda r: {"before": 0, "after": 1}[r["pod_state"]]  # noqa: E731


def link(src, dst):
    dst.parent.mkdir(parents=True, exist_ok=True)
    if not dst.exists():
        os.symlink(os.path.relpath(src, dst.parent), dst)


def coco_for(data, split):
    rows = [json.loads(l) for l in open(data / "meta" / f"{split}.jsonl")]
    images, anns = [], []
    for i, r in enumerate(rows):
        images.append({"id": i, "file_name": f"{r['file']}.jpg", "width": r["w"], "height": r["h"]})
        m = cv2.imread(str(data / "masks" / split / f"{r['file']}.png"), 0) > 0
        rle = mask_util.encode(np.asfortranarray(m.astype(np.uint8)))
        rle["counts"] = rle["counts"].decode()
        x0, y0, x1, y1 = r["box"]
        kps = []
        for u, v, vis in r["kps"]:
            kps += [round(u, 2), round(v, 2), int(vis)] if vis else [0, 0, 0]
        anns.append({"id": i, "image_id": i, "category_id": CLS_OF(r) + 1, "bbox": [x0, y0, x1 - x0, y1 - y0],
                     "area": float(m.sum()), "iscrowd": 0, "segmentation": rle,
                     "keypoints": kps, "num_keypoints": sum(1 for k in r["kps"] if k[2] > 0)})
    return {"images": images, "annotations": anns,
            "categories": [{"id": k + 1, "name": c, "supercategory": CLASSES[0], "keypoints": KP_NAMES, "skeleton": SKELETON}
                           for k, c in enumerate(CLASSES)]}, rows


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", required=True)
    ap.add_argument("--kind", choices=["pod", "slot"], default="pod")
    ap.add_argument("--states", action="store_true", help="Pod 상태(공정 전 / 후)를 클래스로 나눔")
    a = ap.parse_args()
    if a.kind == "slot":
        use_slot()
    if a.states:
        use_states(a.kind)
    data = Path(a.data).resolve()
    splits = sorted(p.stem for p in (data / "meta").glob("*.jsonl"))
    (data / "coco").mkdir(exist_ok=True)
    for sp in splits:
        coco, rows = coco_for(data, sp)
        (data / "coco" / f"{sp}.json").write_text(json.dumps(coco))
        # YOLO-Pose
        for r in rows:
            W, H = r["w"], r["h"]
            x0, y0, x1, y1 = r["box"]
            line = [CLS_OF(r), (x0 + x1) / 2 / W, (y0 + y1) / 2 / H, (x1 - x0) / W, (y1 - y0) / H]
            for u, v, vis in r["kps"]:
                line += [u / W, v / H, int(vis)] if vis else [0, 0, 0]
            lp = data / "yolo" / "labels" / sp / f"{r['file']}.txt"
            lp.parent.mkdir(parents=True, exist_ok=True)
            lp.write_text(" ".join(f"{v:.6f}" if isinstance(v, float) else str(v) for v in line) + "\n")
            link(data / "images" / sp / f"{r['file']}.jpg", data / "yolo" / "images" / sp / f"{r['file']}.jpg")
        # RF-DETR (train / valid / test 이름 고정)
        rd = {"train": "train", "val": "valid", "test": "test"}.get(sp)
        if rd:
            for r in rows:
                link(data / "images" / sp / f"{r['file']}.jpg", data / "rfdetr" / rd / f"{r['file']}.jpg")
            (data / "rfdetr" / rd / "_annotations.coco.json").write_text(json.dumps(coco))
        print(f"{sp}: {len(rows)}장", flush=True)
    (data / "yolo" / "data.yaml").write_text(
        f"path: {data / 'yolo'}\ntrain: images/train\nval: images/val\ntest: images/test\n"
        f"kpt_shape: [{len(KP_NAMES)}, 3]\nflip_idx: {FLIP_IDX}\nnames:\n" + "".join(f"  {k}: {c}\n" for k, c in enumerate(CLASSES)))
    print("끝", data)


if __name__ == "__main__":
    main()
