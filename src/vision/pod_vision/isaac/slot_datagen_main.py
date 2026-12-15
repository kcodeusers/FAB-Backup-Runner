"""메인: 빈 곳에 놓기 학습 데이터 — 놓을 칸(장비 포트 · 스토커 IO · 선반 칸)의 '놓일 자리' 키포인트 + 칸 상태
    pod_robot_datagen_main.PodRobotDataGen(장면 · 로봇 · 카메라 · 조명 무작위)을 그대로 쓰고, 대상 Pod 만 바꿈

    ~/isaacsim/python.sh isaac/slot_datagen_main.py --out data/slot_robot --preview 20       # 미리보기
    ~/isaacsim/python.sh isaac/slot_datagen_main.py --out data/slot_robot --train 2800 --val 400 --test 800 --unseen 0

라벨 (meta/<세트>.jsonl, pod_robot 과 같은 형식 + state)
    kps: 놓일 자리 키포인트 5개 = Pod 바닥판 아래 모서리 4 (앞왼, 앞오, 뒤오, 뒤왼) + 바닥 가운데 (칸 기준, Pod 로컬 z = 0)
         -> 칸이 비어 있으면 판(포트 · 선반) 위 점, 차 있으면 Pod 바닥 모서리. PnP / 평면 맞춤으로 놓을 6D
    state: empty(비었음) / occupied(Pod 있음)  — 차 있으면 놓지 않고 관제에 보고 (집기의 '자세 없음'과 같은 원칙)
    T_cam_slot: 정답 6D (OpenCV), 키포인트 보임 판정은 렌더 깊이로 (pod_label_controller 와 같은 규칙)
세트: pod_robot 과 같이 장소 단위 70 / 10 / 20 % (선반 E4 = test_unseen). --view-split-kinds stocker,port 면 그 종류는 모든 세트에
"""
import sys
import argparse

ap2 = argparse.ArgumentParser()
ap2.add_argument("--p-occupied", type=float, default=0.4, help="칸에 Pod 가 있는 장면 비율")
ap2.add_argument("--slot-kinds", default="port,stocker,shelf", help="놓을 칸 종류")
A2, _ = ap2.parse_known_args()

import pod_robot_datagen_main as PRD  # noqa: E402  (SimulationApp · 인자 해석)
import numpy as np  # noqa: E402
import cv2  # noqa: E402

from tasks.pod_robot_data_task import HIDDEN, PodRobotDataTask  # noqa: E402
from common import fabmover2 as G  # noqa: E402

BX, BY = 0.11625, 0.1271                       # foup_custom BasePlate 반 치수 (x 손잡이 방향, y 앞뒤)
SLOT_KP = np.array([[-BX, -BY, 0.0], [BX, -BY, 0.0], [BX, BY, 0.0], [-BX, BY, 0.0], [0.0, 0.0, 0.0]])
SLOT_KP_NAMES = ["front_left", "front_right", "back_right", "back_left", "center"]
SLOT_FLIP_IDX = [1, 0, 3, 2, 4]
OCC_TOL_M = 0.012


class SlotDataGen(PRD.PodRobotDataGen):
    def __init__(self, out, seed):
        super().__init__(out, seed)
        kinds = set(A2.slot_kinds.split(","))
        for k in self.sets:
            self.sets[k] = [p for p in self.sets[k] if p[1] in kinds]
        self.n_state = {"empty": 0, "occupied": 0}

    def shot(self, places):
        rng = self.rng
        w = dict(kv.split("=") for kv in filter(None, PRD.args.kind_weights.split(",")))
        kinds = [k for k in w if any(p[1] == k for p in places)]
        if kinds:
            pr = np.array([float(w[k]) for k in kinds])
            k = kinds[int(rng.choice(len(kinds), p=pr / pr.sum()))]
            places = [p for p in places if p[1] == k]
        pl = places[int(rng.integers(len(places)))]
        v = self.ctrl.view(rng, pl, PRD.COND)
        if v is None:
            return None
        state = "occupied" if rng.random() < A2.p_occupied else "empty"
        light = float(rng.uniform(0.3, 1.5))
        u = rng.uniform(0, 1)
        tint = (1.0, 1 - 0.10 * u, 1 - 0.22 * u) if rng.random() < 0.5 else (1 - 0.15 * u, 1 - 0.05 * u, 1.0)
        T_slot = np.eye(4)                                      # 놓일 자리 = 명목 칸 (Pod 를 흔든 자세가 아니라 칸 자체)
        T_slot[:3, :3], T_slot[:3, 3] = G.rotz(pl[3]), pl[2]
        self.task.set_scene(rng, v["rp"], (v["T_w_pod"][:3, 3], v["pod_yaw"], None), bg_p=0.6, rack_p=0.6, light=light, tint=tint)
        if state == "empty":
            self.task.target.set_world_pose(np.asarray(HIDDEN, float), np.array([1.0, 0, 0, 0]))
        self.task.pose_robot(v["rp"], v["q"], G.Q_INSERT)
        if not self.world.is_playing():
            self.world.play()
        self.world.step(render=False)
        PRD.rep.orchestrator.step(rt_subframes=4, delta_time=0.0, pause_timeline=False)
        Tc = self.task.cam_world()
        err = np.linalg.norm(Tc[:3, 3] - v["cam_pred"][:3, 3])
        if err > 0.003:
            self.fk_bad += 1
            return None
        T_cv = np.diag([1.0, -1.0, -1.0, 1.0]) @ np.linalg.inv(Tc) @ T_slot
        rgb = self.ann["rgb"].get_data()[:, :, :3]
        dep = self.ann["depth"].get_data()
        lab = self.label(T_cv, dep)
        if lab is None:
            self.lab_bad += 1
            return None
        self.n_state[state] += 1
        if sum(self.n_state.values()) % 100 == 0:
            print(f"[SLOT] 칸 상태 {self.n_state}", flush=True)
        gt = {"scene": pl[0], "kind": pl[1], "state": state, "pod_state": self.task.pod_state.get("TARGET", "") if state == "occupied" else "", "light": round(light, 3), "tint": [round(x, 3) for x in tint],
              "dist": round(float(np.linalg.norm(T_slot[:3, 3] - Tc[:3, 3])), 4), "q": [round(float(x), 5) for x in v["q"]],
              "cam_fk_err_mm": round(float(err * 1000), 3), "T_cam_slot": T_cv.tolist(), "T_w_slot": T_slot.tolist(),
              "T_cam_pod": T_cv.tolist(), "T_w_cam_usd": Tc.tolist(), **v["info"]}
        return rgb, gt, lab

    def label(self, T_cv, depth_m):
        P = (T_cv[:3, :3] @ SLOT_KP.T).T + T_cv[:3, 3]
        uv = (np.asarray(PodRobotDataTask.K()) @ P.T).T
        uv = uv[:, :2] / uv[:, 2:3]
        kps = []
        for (u, v), zz in zip(uv, P[:, 2]):
            iu, iv = int(round(u)), int(round(v))
            if zz <= 0 or not (0 <= iu < PRD.IMG_W and 0 <= iv < PRD.IMG_H):
                kps.append([float(u), float(v), 0])
                continue
            win = depth_m[max(iv - 2, 0):iv + 3, max(iu - 2, 0):iu + 3]
            kps.append([float(u), float(v), 2 if np.nanmax(win) >= zz - OCC_TOL_M else 1])
        inside = [k for k in kps if k[2] > 0]
        if len(inside) < 4:
            return None
        us, vs = [k[0] for k in inside], [k[1] for k in inside]
        pad = 25                                                  # 판 둘레가 보이게
        box = [int(max(min(us) - pad, 0)), int(max(min(vs) - pad, 0)), int(min(max(us) + pad, PRD.IMG_W)), int(min(max(vs) + pad, PRD.IMG_H))]
        dep = depth_m.astype(np.float32).copy()
        dep[~np.isfinite(dep) | (dep < 0.15)] = 0.0
        mask = np.zeros(depth_m.shape, np.uint8)
        cv2.fillConvexPoly(mask, np.round(uv[:4]).astype(np.int32), 255)
        return {"box": box, "kps": kps, "mask": mask, "depth_mm": (dep * 1000).astype(np.float16),
                "n_vis": int(sum(k[2] == 2 for k in kps)), "near_invalid": float((depth_m < 0.15).mean())}

    def draw(self, bgr, lab, gt, name, fn):
        im = bgr.copy()
        pts = [(int(round(u)), int(round(v))) for u, v, _ in lab["kps"]]
        c = (0, 220, 0) if gt["state"] == "empty" else (0, 0, 255)
        for i in range(4):
            cv2.line(im, pts[i], pts[(i + 1) % 4], c, 1)
        for i, (u, v, vis) in enumerate(lab["kps"]):
            if vis:
                cv2.circle(im, (int(round(u)), int(round(v))), 4, c if vis == 2 else (150, 150, 150), -1 if vis == 2 else 1)
        cv2.putText(im, f"{gt['scene']} {gt['state']} {gt.get('pod_state', '')} d {gt['dist']:.2f} L {gt['light']:.2f}", (8, 22),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
        cv2.imwrite(str(self.out / "overlay" / f"{name}_{fn}.jpg"), im)


if __name__ == "__main__":
    PRD.KP_NAMES = SLOT_KP_NAMES                                # keypoints.json 에 칸 키포인트 이름
    PRD.PodRobotDataGen = SlotDataGen                           # 같은 main 흐름(세트 · 미리보기 · 저장)을 그대로
    PRD.main()
