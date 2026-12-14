"""메인: Isaac RTX 렌더링으로 선반 판별 데이터 만들기 — ShelfSceneTask(무작위 장면) + ShelfLabelController(라벨) 연결

    출력 OUT/
        images/{train,val,test_N,test_H,test_U}/00000.jpg     RGB 640x640
        labels/.../00000.txt                                  YOLO 라벨 (POD, CASSETTE, FOREIGN)
        depth/.../00000.npy                                   깊이 mm (float16, 센서 잡음 없음 — 평가 때 넣음)
        clear/.../00000.png                                   투명 셸 영역 (깊이 구멍 모델용)
        meta/....json                                         가운데 칸 정답
        data.yaml
    train/val 은 N, H 만 (A200 · 기본 카세트) — U(못 본 변형) 는 시험에만

실행
    ~/isaacsim/python.sh isaac/shelf_datagen_main.py --out /tmp/shelf_isaac [--train 2000 --val 300 --test 300]
"""
import argparse
import json
import sys
from pathlib import Path

ap = argparse.ArgumentParser()
ap.add_argument("--out", required=True)
ap.add_argument("--train", type=int, default=2000)
ap.add_argument("--val", type=int, default=300)
ap.add_argument("--test", type=int, default=300)
ap.add_argument("--seed", type=int, default=11)
args, _ = ap.parse_known_args()

from isaacsim import SimulationApp  # noqa: E402

simulation_app = SimulationApp({"headless": True, "width": 640, "height": 640})
sys.path.insert(0, str(Path(__file__).resolve().parent))

import cv2  # noqa: E402
import numpy as np  # noqa: E402
import omni.replicator.core as rep  # noqa: E402
from isaacsim.core.api import World  # noqa: E402

from controllers.shelf_label_controller import CLASSES, ShelfLabelController  # noqa: E402
from tasks.shelf_scene_task import ShelfSceneTask  # noqa: E402

world = World(stage_units_in_meters=1.0)
world.add_task(ShelfSceneTask())
world.reset()
task = world.get_task("shelf_scene_task")
ctrl = ShelfLabelController()

rp = rep.create.render_product("/World/WristCam", (640, 640))
ann = {k: rep.AnnotatorRegistry.get_annotator(k) for k in ("rgb", "distance_to_image_plane", "bounding_box_2d_tight")}
for a in ann.values():
    a.attach(rp)
rep.orchestrator.set_capture_on_play(False)

out = Path(args.out)
rng = np.random.default_rng(args.seed)
splits = [("train", args.train, "NH"), ("val", args.val, "NH"),
          ("test_N", args.test, "N"), ("test_H", args.test, "H"), ("test_U", args.test, "U")]
for split, n, conds in splits:
    for d in ("images", "labels", "depth", "clear"):
        (out / d / split).mkdir(parents=True, exist_ok=True)
    meta = []
    for k in range(n):
        cond = conds[k % len(conds)]
        gt = task.randomize(rng, cond)
        rep.orchestrator.step(rt_subframes=4, delta_time=0.0)
        rgb = ann["rgb"].get_data()[:, :, :3]
        lines, dep = ctrl.forward(ann["bounding_box_2d_tight"].get_data(), ann["distance_to_image_plane"].get_data())
        name = f"{k:05d}"
        cv2.imwrite(str(out / "images" / split / f"{name}.jpg"), cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
        (out / "labels" / split / f"{name}.txt").write_text("\n".join(lines))
        np.save(out / "depth" / split / f"{name}.npy", dep)
        cv2.imwrite(str(out / "clear" / split / f"{name}.png"), task.clear_mask())
        meta.append({"name": name, "cond": cond, "gt": gt})
        if k % 200 == 0:
            print(f"[DATA] {split} {k}/{n}", flush=True)
    (out / "meta").mkdir(exist_ok=True)
    (out / "meta" / f"{split}.json").write_text(json.dumps(meta))
(out / "data.yaml").write_text(f"path: {out.resolve()}\ntrain: images/train\nval: images/val\nnames: {list(CLASSES)}\n")
print(f"[DATA] 끝: {out}", flush=True)
rep.orchestrator.wait_until_complete()
simulation_app.close()
