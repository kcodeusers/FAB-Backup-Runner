"""메인: 실제 로봇(PR #14) 그리퍼 Gemini 2 로 Pod 6D 학습 데이터 찍기
    PodRobotDataTask(장면 · 로봇 놓기) + PodViewController(정차 · 팔 자세) + PodLabelController(라벨) 연결

    ~/isaacsim/python.sh isaac/pod_robot_datagen_main.py --out data/pod_robot --preview 20      # 미리보기
    ~/isaacsim/python.sh isaac/pod_robot_datagen_main.py --out data/pod_robot                    # 전체 (6000 / 1000 / 2000 / 1000)

출력 OUT/ (pod_datagen_main 과 같은 형식 -> tools/pod_convert.py · pod_bench 그대로 사용)
    images/<세트>/00000.jpg  RGB 960x536 (센서 잡음 · 흔들림 블러 일부 넣음, meta 에 기록)
    depth/<세트>/00000.npy   깊이 mm float16, RGB 카메라 기준 (0.15 m 미만 0)
    masks/<세트>/00000.png   대상 Pod 마스크
    meta/<세트>.jsonl        K, T_cam_pod(OpenCV, 정답 6D), 키포인트 12 [u, v, 보임], 박스, 장소 · 종류, 정차 · 관절 · 각도 · 조명
    overlay/                 확인용 그림, sheet_<세트>.jpg 모아보기
세트: train / val / test = 장소(칸 · 포트) 이름 단위 70 / 10 / 20 %, test_unseen = 선반 E4. 로봇 자기 랙 S1~S4 는 모든 세트에
     (배경 = 그 세트 장소의 정차 자리)
"""
import argparse
import json
import math
import sys
import time
from pathlib import Path

ap = argparse.ArgumentParser()
ap.add_argument("--out", required=True)
ap.add_argument("--train", type=int, default=6000)
ap.add_argument("--val", type=int, default=1000)
ap.add_argument("--test", type=int, default=2000)
ap.add_argument("--unseen", type=int, default=1000)
ap.add_argument("--preview", type=int, default=0, help="이 장 수만 train 에서 찍고 모두 overlay (확인용)")
ap.add_argument("--overlay", type=int, default=60)
ap.add_argument("--seed", type=int, default=11)
ap.add_argument("--kind-weights", default="", help="장소 종류 비율 (예: stocker=0.3,port=0.4,shelf=0.3). 비우면 장소 수 비례 (1차: 선반 74 %%)")
ap.add_argument("--view-split-kinds", default="", help="이 종류는 장소 단위가 아니라 모든 세트에 넣음 (예: stocker,port) — "
                "스토커 2곳 · 포트 8곳뿐이라 장소로 나누면 학습에서 빠지는 곳이 생김 (1차: STK_IO0 가 test 에만)")
args, _ = ap.parse_known_args()

from isaacsim import SimulationApp  # noqa: E402

simulation_app = SimulationApp({"headless": True, "width": 960, "height": 536})
sys.path.insert(0, str(Path(__file__).resolve().parent))

import cv2  # noqa: E402
import numpy as np  # noqa: E402
import omni.replicator.core as rep  # noqa: E402
from isaacsim.core.api import World  # noqa: E402

from common import fabmover2 as G  # noqa: E402
from controllers.pod_label_controller import KP_NAMES, PodLabelController  # noqa: E402
from controllers.pod_view_controller import PodViewController  # noqa: E402
from tasks.pod_robot_data_task import CAM, IMG_H, IMG_W, PodRobotDataTask  # noqa: E402

COND = dict(stand=(0.75, 1.05), lat=0.25, stop_yaw=5.0, stop_t=0.05, back=(0.17, 0.60), p_insert=0.25,
            yaw=35.0, pitch=25.0, roll=10.0, cam_rot=6.0, shift=0.10, pod_t=0.010, pod_r=3.0, p_up=0.85)
P_RACK = 0.15          # 로봇 자기 랙 장면 비율


class PodRobotDataGen:
    def __init__(self, out, seed):
        self.out = Path(out)
        self.out.mkdir(parents=True, exist_ok=True)
        self.rng = np.random.default_rng(seed)
        self.world = World(stage_units_in_meters=1.0, physics_dt=1 / 60, rendering_dt=1 / 60)
        self.task = PodRobotDataTask()
        self.world.add_task(self.task)
        self.world.reset()
        for _ in range(10):
            self.world.step(render=False)
        self._calibrate()
        self.ctrl = PodViewController(self.task, self.ik, PodRobotDataTask.K(), IMG_W, IMG_H)
        self.lab = PodLabelController(PodRobotDataTask.K(), IMG_W, IMG_H)
        rp = rep.create.render_product(CAM, (IMG_W, IMG_H))
        self.ann = {"rgb": rep.AnnotatorRegistry.get_annotator("rgb"),
                    "depth": rep.AnnotatorRegistry.get_annotator("distance_to_image_plane"),
                    "sem": rep.AnnotatorRegistry.get_annotator("semantic_segmentation", init_params={"colorize": False})}
        for a in self.ann.values():
            a.attach(rp)
        rep.orchestrator.set_capture_on_play(False)
        self._split()
        self.fk_bad = 0
        self.lab_bad = 0

    def _calibrate(self):
        t = self.task
        lula, self.ik = G.ArmIK(), G.UrIK()
        t.pose_robot(t.robot_pose, G.HOME_Q, G.Q_INSERT)
        self.world.step(render=False)
        p_, q_ = t.inertia.get_world_pose()             # post_reset 때 읽은 값은 자리 잡기 전이라 여기서 다시
        T_root = np.eye(4)
        T_root[:3, :3], T_root[:3, 3] = G.rotz(t.robot_pose[2]), [t.robot_pose[0], t.robot_pose[1], 0.003]
        T_in = np.eye(4)
        T_in[:3, :3], T_in[:3, 3] = G.quat_to_R(q_), p_
        t.T_root_inertia = np.linalg.inv(T_root) @ T_in
        base = t.inertia_pose(t.robot_pose)
        print(f"[DATA] 차체 -> 팔 받침 {np.round(t.T_root_inertia[:3, 3], 4)}, 읽은 받침 {np.round(t.inertia.get_world_pose()[0], 4)}", flush=True)
        lula.set_base(*base)
        self.ik.set_base(*base)
        ok = self.ik.calibrate(lula.fk)

        def set_q(q):                                  # 차체가 고정이 아니라 팔 반동으로 밀림 -> 매번 차체도 제자리에
            t.pose_robot(t.robot_pose, q, G.Q_INSERT)
            self.world.step(render=False)
        names = ["arm_shoulder_link", "arm_upper_arm_link", "arm_forearm_link", "arm_wrist_1_link", "arm_wrist_2_link",
                 "arm_wrist_3_link", ("tool_adapter", 6), ("gripper_fixed", 6)]
        ok2 = self.ik.calibrate_links(set_q, t.link_world, names, t.arm_link_boxes(), G.HOME_Q)
        b0 = t.robot.get_world_pose()[0]
        print(f"[DATA] IK 맞춤 {ok}, 링크 맞춤 {ok2}, 팔 받침 {np.round(base[0], 3)}, base_link {np.round(b0, 3)}", flush=True)
        if not ok2:                                     # 링크별 어긋남 보기
            rng = np.random.default_rng(1)
            for q in [G.HOME_Q + rng.uniform(-0.25, 0.25, 6) for _ in range(3)]:
                set_q(q)
                T6 = self.ik.Tb @ self.ik.Bd @ G.ur_fk(q)
                for n in ("arm_wrist_3_link", "gripper_fixed", "tool_adapter"):
                    X = np.linalg.inv(T6) @ t.link_world(n)
                    print("   ", n, np.round(X[:3, 3], 4), flush=True)
                print("    base_link", np.round(t.robot.get_world_pose()[0], 4), flush=True)
        if not (ok and ok2):
            raise SystemExit("IK 맞춤 실패")

    def _split(self):
        P = self.task.places
        unseen = [p for p in P if p[0].startswith(PodRobotDataTask.TEST_ONLY_SHELF + "_")]
        shared = [p for p in P if p[1] in set(filter(None, args.view_split_kinds.split(",")))]
        rest = [p for p in P if p not in unseen and p not in shared]
        idx = np.random.default_rng(0).permutation(len(rest))
        n_tr, n_va = int(0.7 * len(rest)), int(0.1 * len(rest))
        self.sets = {"train": [rest[i] for i in idx[:n_tr]], "val": [rest[i] for i in idx[n_tr:n_tr + n_va]],
                     "test": [rest[i] for i in idx[n_tr + n_va:]], "test_unseen": unseen}
        for k in ("train", "val", "test"):
            self.sets[k] += shared
        (self.out / "scenes.json").write_text(json.dumps({k: [p[0] for p in v] for k, v in self.sets.items()},
                                                         ensure_ascii=False, indent=1))
        print("[DATA] 장소 수 " + ", ".join(f"{k} {len(v)}" for k, v in self.sets.items()), flush=True)

    def shot(self, places):
        rng = self.rng
        w = dict(kv.split("=") for kv in filter(None, args.kind_weights.split(",")))
        kinds = [k for k in w if any(p[1] == k for p in places)]
        if kinds:                                       # 종류를 비율로 고른 뒤 그 종류 안에서 장소
            pr = np.array([float(w[k]) for k in kinds])
            k = kinds[int(rng.choice(len(kinds), p=pr / pr.sum()))]
            places = [p for p in places if p[1] == k]
        pl = places[int(rng.integers(len(places)))]
        if rng.random() < P_RACK:
            slot = f"RACK_S{int(rng.integers(1, 5))}"
            v = self.ctrl.view(rng, (slot, "rack", None, None), COND, stop_from=pl)
            scene, kind = slot, "rack"
        else:
            v = self.ctrl.view(rng, pl, COND)
            scene, kind = pl[0], pl[1]
        if v is None:
            return None
        light = float(rng.uniform(0.3, 1.5))
        u = rng.uniform(0, 1)
        tint = (1.0, 1 - 0.10 * u, 1 - 0.22 * u) if rng.random() < 0.5 else (1 - 0.15 * u, 1 - 0.05 * u, 1.0)
        self.task.set_scene(rng, v["rp"], (v["T_w_pod"][:3, 3], v["pod_yaw"], scene[5:] if kind == "rack" else None),
                            bg_p=0.6, rack_p=0.6, light=light, tint=tint)
        self.task.pose_robot(v["rp"], v["q"], G.Q_INSERT)
        if not self.world.is_playing():
            self.world.play()
        self.world.step(render=False)
        rep.orchestrator.step(rt_subframes=4, delta_time=0.0, pause_timeline=False)
        Tc = self.task.cam_world()                     # 렌더한 뒤 Fabric 에서 읽음 (물리 -> 화면 갱신은 렌더 때)
        err = np.linalg.norm(Tc[:3, 3] - v["cam_pred"][:3, 3])
        if err > 0.003:
            self.fk_bad += 1
            if self.fk_bad <= 3:
                import omni.timeline
                print(f"   FK 차이 카메라 {err * 1000:.1f} mm, 차체 {np.round(v['rp'], 3)}, 재생중 {omni.timeline.get_timeline_interface().is_playing()}", flush=True)
            return None
        T_cv = np.diag([1.0, -1.0, -1.0, 1.0]) @ np.linalg.inv(Tc) @ v["T_w_pod"]
        rgb = self.ann["rgb"].get_data()[:, :, :3]
        dep = self.ann["depth"].get_data()
        s = self.ann["sem"].get_data()
        lab = self.lab.forward(T_cv, dep, (s["data"], s["info"]["idToLabels"]))
        if lab is None or lab["n_vis"] < 4:
            self.lab_bad += 1
            return None
        face = v["T_w_pod"][:3, :3] @ np.array([0, -0.1121, 0.107]) + v["T_w_pod"][:3, 3]
        gt = {"scene": scene, "kind": kind, "pod_state": self.task.pod_state.get("TARGET", ""), "light": round(light, 3), "tint": [round(x, 3) for x in tint],
              "dist": round(float(np.linalg.norm(face - Tc[:3, 3])), 4), "q": [round(float(x), 5) for x in v["q"]],
              "cam_fk_err_mm": round(float(err * 1000), 3), "T_cam_pod": T_cv.tolist(), "T_w_pod": v["T_w_pod"].tolist(),
              "T_w_cam_usd": Tc.tolist(), **v["info"]}
        return rgb, gt, lab

    def degrade(self, rgb):
        """센서 잡음 · 흔들림 블러 (조건으로 기록)"""
        rng = self.rng
        im = rgb.astype(np.float32)
        sig = float(rng.uniform(0, 4))
        im += rng.normal(0, sig, im.shape)
        blur = 0
        if rng.random() < 0.15:
            blur = int(rng.integers(3, 8))
            k = np.zeros((blur, blur), np.float32)
            k[blur // 2, :] = 1.0 / blur
            M = cv2.getRotationMatrix2D((blur / 2 - 0.5, blur / 2 - 0.5), float(rng.uniform(0, 180)), 1.0)
            k = cv2.warpAffine(k, M, (blur, blur))
            k /= max(k.sum(), 1e-6)
            im = cv2.filter2D(im, -1, k)
        return np.clip(im, 0, 255).astype(np.uint8), round(sig, 2), blur

    def run_set(self, name, places, n, n_overlay):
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
            r = self.shot(places)
            if tries % 50 == 0:
                print(f"[DATA] {name} 시도 {tries}, 저장 {k}, FK 어긋남 {self.fk_bad}, 라벨 버림 {self.lab_bad}, {self.ctrl.stats}", flush=True)
            if r is None:
                continue
            rgb, gt, lab = r
            rgb, sig, blur = self.degrade(rgb)
            fn = f"{k:05d}"
            bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
            cv2.imwrite(str(self.out / "images" / name / f"{fn}.jpg"), bgr, [cv2.IMWRITE_JPEG_QUALITY, 95])
            np.save(self.out / "depth" / name / f"{fn}.npy", lab["depth_mm"])
            cv2.imwrite(str(self.out / "masks" / name / f"{fn}.png"), lab["mask"])
            f.write(json.dumps({"file": fn, "K": PodRobotDataTask.K(), "w": IMG_W, "h": IMG_H, "kps": lab["kps"],
                                "box": lab["box"], "n_vis": lab["n_vis"], "near_invalid": lab["near_invalid"],
                                "cond": name, "noise": sig, "blur": blur, **gt}) + "\n")
            if k < n_overlay:
                self.draw(bgr, lab, gt, name, fn)
            k += 1
            if k % 100 == 0 or k == n:
                el = time.time() - t0
                print(f"[DATA] {name} {k}/{n} ({el / k:.2f} s/장, 버림 {tries - k}, FK 어긋남 {self.fk_bad}) "
                      f"{self.ctrl.stats}", flush=True)
        f.close()
        self.sheet(name)

    def draw(self, bgr, lab, gt, name, fn):
        im = bgr.copy()
        x0, y0, x1, y1 = lab["box"]
        cv2.rectangle(im, (x0, y0), (x1, y1), (0, 200, 255), 1)
        cols = [(0, 255, 0)] * 4 + [(255, 120, 0)] * 4 + [(0, 0, 255)] * 4
        for i, (u, v, vis) in enumerate(lab["kps"]):
            if vis == 0:
                continue
            c = cols[i] if vis == 2 else (150, 150, 150)
            cv2.circle(im, (int(round(u)), int(round(v))), 4, c, -1 if vis == 2 else 1)
            cv2.putText(im, str(i), (int(u) + 5, int(v) - 5), cv2.FONT_HERSHEY_SIMPLEX, 0.45, c, 1)
        cv2.putText(im, f"{gt['scene']} {gt.get('pod_state', '')} back {gt['back']:.2f} d {gt['dist']:.2f} s {gt['s']} L {gt['light']:.2f}",
                    (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
        cv2.imwrite(str(self.out / "overlay" / f"{name}_{fn}.jpg"), im)

    def sheet(self, name, n=30, cols=6):
        fs = sorted((self.out / "overlay").glob(f"{name}_*.jpg"))[:n]
        if not fs:
            return
        ims = [cv2.resize(cv2.imread(str(p)), (320, 179)) for p in fs]
        while len(ims) % cols:
            ims.append(np.zeros_like(ims[0]))
        rows = [np.hstack(ims[i:i + cols]) for i in range(0, len(ims), cols)]
        cv2.imwrite(str(self.out / f"sheet_{name}.jpg"), np.vstack(rows))


def main():
    g = PodRobotDataGen(args.out, args.seed)
    for _ in range(5):
        rep.orchestrator.step(rt_subframes=4, delta_time=0.0, pause_timeline=False)
    if args.preview:
        g.run_set("preview", g.sets["train"] + g.sets["test"], args.preview, args.preview)
    else:
        for name, n in (("train", args.train), ("val", args.val), ("test", args.test), ("test_unseen", args.unseen)):
            g.run_set(name, g.sets[name], n, args.overlay)
    (g.out / "keypoints.json").write_text(json.dumps({"names": KP_NAMES}, ensure_ascii=False))
    print(f"[DATA] 끝: {g.out}, 시점 통계 {g.ctrl.stats}, FK 어긋남 {g.fk_bad}", flush=True)
    rep.orchestrator.wait_until_complete()
    simulation_app.close()


if __name__ == "__main__":
    main()
