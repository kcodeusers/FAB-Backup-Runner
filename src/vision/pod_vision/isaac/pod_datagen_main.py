"""메인: Pod 6D 자세 학습 데이터 만들기 — PodDataTask(장면 · 무작위 배치) + PodLabelController(라벨) 연결

    ~/isaacsim/python.sh isaac/pod_datagen_main.py --out 폴더 [--train 3000 --val 500 --test 1000 --cond 100 --unseen 300]
    ~/isaacsim/python.sh isaac/pod_datagen_main.py --out 폴더 --train 20 --val 0 --test 0 --cond 0 --unseen 0 --overlay 20   # 시험

출력 OUT/
    images/<세트>/00000.jpg   RGB 640x400 (손목 Gemini 2 앞면 카메라, 화면 90° 돌아감 그대로)
    depth/<세트>/00000.npy    깊이 mm float16 (0.15 m 미만 = 0 무효, 센서 잡음 없음 — 평가 때 넣음)
    masks/<세트>/00000.png    대상 Pod 마스크
    meta/<세트>.jsonl         한 줄 = 한 장: K, T_cam_pod(OpenCV, 정답 6D), 키포인트 12개 [u, v, 보임], 박스, 장면, 조건
    overlay/                  확인용 (키포인트 · 박스를 그린 사진)
세트
    train / val / test : 장면(칸 · 포트 이름) 단위로 70 / 10 / 20 % 나눔 -> 같은 칸 사진이 학습과 시험에 같이 안 들어감
    test_unseen        : 선반 E4 (학습 · 검증에 없는 선반)
    cond_<조건>        : 시험 장면에서 조건 하나만 바꿈 (조명, 거리, 뒤집어 잡기, 큰 정차 오차, 옆 칸 가득, 큰 Pod 오차)
"""
import argparse
import json
import sys
import time
from pathlib import Path

ap = argparse.ArgumentParser()
ap.add_argument("--out", required=True)
ap.add_argument("--train", type=int, default=3000)
ap.add_argument("--val", type=int, default=500)
ap.add_argument("--test", type=int, default=1000)
ap.add_argument("--cond", type=int, default=100, help="조건별 시험 장 수")
ap.add_argument("--unseen", type=int, default=300)
ap.add_argument("--overlay", type=int, default=30, help="세트마다 확인용 그림 장 수")
ap.add_argument("--seed", type=int, default=7)
ap.add_argument("--only", default="", help="이 세트만 (쉼표)")
args, _ = ap.parse_known_args()

from isaacsim import SimulationApp  # noqa: E402

simulation_app = SimulationApp({"headless": True, "width": 640, "height": 400})
sys.path.insert(0, str(Path(__file__).resolve().parent))

import cv2  # noqa: E402
import numpy as np  # noqa: E402
import omni.replicator.core as rep  # noqa: E402
from isaacsim.core.api import World  # noqa: E402

from controllers.pod_label_controller import KP_NAMES, PodLabelController  # noqa: E402
from tasks.pod_data_task import IMG_H, IMG_W, PodDataTask  # noqa: E402

CONDS = {
    "light_low": {"light": 0.5}, "light_high": {"light": 1.5},
    "dist_near": {"dist": 0.20}, "dist_far": {"dist": 0.50},
    "flip": {"s": (-1,)}, "stop_big": {"stop_t": 0.045, "stop_yaw": 7.5},
    "crowded": {"bg_p": 1.0}, "pod_big": {"pod_t": 0.02, "pod_r": 6.0},
}


class PodDataGen:
    def __init__(self, out, seed):
        self.out = Path(out)
        self.rng = np.random.default_rng(seed)
        self.world = World(stage_units_in_meters=1.0)
        self.world.add_task(PodDataTask())
        self.world.reset()
        self.task = self.world.get_task("pod_data_task")
        self.ctrl = PodLabelController(PodDataTask.K(), IMG_W, IMG_H)
        rp = rep.create.render_product("/World/Rig/Cam", (IMG_W, IMG_H))
        self.ann = {"rgb": rep.AnnotatorRegistry.get_annotator("rgb"),
                    "depth": rep.AnnotatorRegistry.get_annotator("distance_to_image_plane"),
                    "sem": rep.AnnotatorRegistry.get_annotator("semantic_segmentation", init_params={"colorize": False})}
        for a in self.ann.values():
            a.attach(rp)
        rep.orchestrator.set_capture_on_play(False)
        self.split_places()

    def split_places(self):
        P = self.task.places
        unseen = [p for p in P if p[0].startswith(PodDataTask.TEST_ONLY_SHELF + "_")]
        rest = [p for p in P if p not in unseen]
        idx = np.random.default_rng(0).permutation(len(rest))
        n_tr, n_va = int(0.7 * len(rest)), int(0.1 * len(rest))
        self.sets = {"train": [rest[i] for i in idx[:n_tr]], "val": [rest[i] for i in idx[n_tr:n_tr + n_va]],
                     "test": [rest[i] for i in idx[n_tr + n_va:]], "test_unseen": unseen}
        (self.out).mkdir(parents=True, exist_ok=True)
        (self.out / "scenes.json").write_text(json.dumps({k: [p[0] for p in v] for k, v in self.sets.items()}, ensure_ascii=False, indent=1))
        print("[DATA] 장면 수 " + ", ".join(f"{k} {len(v)}" for k, v in self.sets.items()), flush=True)

    def shot(self, place, cond):
        gt = self.task.randomize(self.rng, place, cond)
        rep.orchestrator.step(rt_subframes=4, delta_time=0.0)
        rgb = self.ann["rgb"].get_data()[:, :, :3]
        dep = self.ann["depth"].get_data()
        s = self.ann["sem"].get_data()
        lab = self.ctrl.forward(gt["T_cam_pod"], dep, (s["data"], s["info"]["idToLabels"]))
        return rgb, gt, lab

    def run_set(self, name, places, n, cond, n_overlay):
        if n <= 0:
            return
        for d in ("images", "depth", "masks"):
            (self.out / d / name).mkdir(parents=True, exist_ok=True)
        (self.out / "overlay").mkdir(exist_ok=True)
        (self.out / "meta").mkdir(exist_ok=True)
        f = open(self.out / "meta" / f"{name}.jsonl", "w")
        k, tries, t0 = 0, 0, time.time()
        while k < n:
            tries += 1
            place = places[int(self.rng.integers(len(places)))]
            rgb, gt, lab = self.shot(place, cond)
            if lab is None or lab["n_vis"] < 4:            # 대상이 거의 안 보이면 버림 (손가락에 다 가림 등)
                continue
            fn = f"{k:05d}"
            bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
            cv2.imwrite(str(self.out / "images" / name / f"{fn}.jpg"), bgr, [cv2.IMWRITE_JPEG_QUALITY, 95])
            np.save(self.out / "depth" / name / f"{fn}.npy", lab["depth_mm"])
            cv2.imwrite(str(self.out / "masks" / name / f"{fn}.png"), lab["mask"])
            f.write(json.dumps({"file": fn, "K": PodDataTask.K(), "w": IMG_W, "h": IMG_H, "kps": lab["kps"],
                                "box": lab["box"], "n_vis": lab["n_vis"], "near_invalid": lab["near_invalid"],
                                "cond": name, **gt}) + "\n")
            if k < n_overlay:
                self.draw(bgr, lab, name, fn)
            k += 1
            if k % 100 == 0:
                print(f"[DATA] {name} {k}/{n} ({(time.time() - t0) / k:.2f} s/장, 버림 {tries - k})", flush=True)
        f.close()
        print(f"[DATA] {name} 끝 {n}장, 버림 {tries - n}, {time.time() - t0:.0f} s", flush=True)

    def draw(self, bgr, lab, name, fn):
        im = bgr.copy()
        x0, y0, x1, y1 = lab["box"]
        cv2.rectangle(im, (x0, y0), (x1, y1), (0, 200, 255), 1)
        cols = [(0, 255, 0)] * 4 + [(255, 120, 0)] * 4 + [(0, 0, 255)] * 4
        for i, (u, v, vis) in enumerate(lab["kps"]):
            if vis == 0:
                continue
            c = cols[i] if vis == 2 else (128, 128, 128)
            cv2.circle(im, (int(round(u)), int(round(v))), 3, c, -1)
            cv2.putText(im, str(i), (int(u) + 4, int(v) - 4), cv2.FONT_HERSHEY_SIMPLEX, 0.35, c, 1)
        cv2.imwrite(str(self.out / "overlay" / f"{name}_{fn}.jpg"), im)


def main():
    g = PodDataGen(args.out, args.seed)
    for _ in range(5):
        rep.orchestrator.step(rt_subframes=4, delta_time=0.0)
    plan = [("train", g.sets["train"], args.train, {}), ("val", g.sets["val"], args.val, {}),
            ("test", g.sets["test"], args.test, {}), ("test_unseen", g.sets["test_unseen"], args.unseen, {})]
    plan += [(f"cond_{c}", g.sets["test"], args.cond, v) for c, v in CONDS.items()]
    only = set(filter(None, args.only.split(",")))
    for name, places, n, cond in plan:
        if not only or name in only:
            g.run_set(name, places, n, cond, args.overlay)
    (g.out / "keypoints.json").write_text(json.dumps({"names": KP_NAMES}, ensure_ascii=False))
    print(f"[DATA] 끝: {g.out}", flush=True)
    rep.orchestrator.wait_until_complete()
    simulation_app.close()


if __name__ == "__main__":
    main()
