"""메인: 비전 닫힌 고리 시험 — 그리퍼 Gemini 2 로 찍고 -> 비전 방식이 Pod 자세 추정 -> 계획 -> 물리 재생 -> 판정
    FabmoverRackTask(장면, 선반 E3 1층 Pod 3개) + VisionLoopController(시험 판단) + RackShelfController(동작 계획) 연결

    (먼저 비전 서버) .venv_vision/bin/python tools/pod_bench/vision_server.py --weights runs/bench_v1 --dir 폴더 &
    ~/isaacsim/python.sh isaac/vision_loop_main.py --dir 폴더 --methods fixed,oracle,depth_icp,yolo11n_pose --trials 15 --out runs/loop_v1

시험: 선반 E3 1층 L0_0 · L0_1 · L0_2 의 Pod 를 (정차 + 칸) 오차(±30 mm, ±4°)만큼 옮겨 두고 -> 랙 아랫단 S1 로 적재
     시험 k 의 오차 · 칸은 방법끼리 같음 (공정 비교). 가운데 넣기(FAB_INSERT=center), 자기충돌 여유 10 mm
방법: fixed(비전 없음, 명목 자세) · oracle(정답 자세, 상한) · 비전 서버 방법 이름(vision_server.py 참고)
출력 OUT/시험.jsonl (한 줄 = 한 시험), OUT/관찰/<방법>_<k>.jpg (그리퍼 사진 + 정답 초록 / 추정 빨강), OUT/요약.json
"""
import argparse
import copy
import json
import os
import threading
import sys
import time
from pathlib import Path

ap = argparse.ArgumentParser()
ap.add_argument("--dir", required=True, help="비전 서버와 주고받는 폴더")
ap.add_argument("--methods", required=True)
ap.add_argument("--trials", type=int, default=15)
ap.add_argument("--out", required=True)
ap.add_argument("--record", default="", help="이 폴더에 시점 카메라 프레임 저장 (시험마다 하위 폴더, 느려짐)")
ap.add_argument("--err-t", type=float, default=0.03)
ap.add_argument("--err-yaw", type=float, default=4.0)
ap.add_argument("--back-pick", type=float, default=None, help="집는 쪽 넣기 전 · 빼기 후 거리 (m, 기본 계획기 0.19)")
ap.add_argument("--station", default="shelf:E3", help="정차 위치: shelf:E0~E4 · N0~N2, tool:DOX10 · LST10 · EOX10 · EPR10, stocker")
ap.add_argument("--picks", default="", help="집을 칸 (쉼표). 비우면 E3 기본 3칸 / 다른 정차 위치는 그 자리 전체")
ap.add_argument("--no-prefilter", action="store_true", help="시험 오차를 정답 계획으로 거르지 않음 (정답 자세 실패 = 팔이 못 닿는 경우로 따로 셈)")
ap.add_argument("--dump", default="", help="계획 입력(보정된 IK · 장애물 · 칸 · Pod 명목 자리) pickle 저장하고 끝 -> tools/template_grid.py")
ap.add_argument("--templates", default="", help="tools/template_grid.py 가 만든 격자 템플릿 pickle (있으면 이걸 씀)")
ap.add_argument("--flow", choices=["stop", "continuous"], default="stop",
                help="continuous: 관찰 자세(격자 템플릿 시작 자세)에서 찍자마자 고른 템플릿으로 출발, 맞추기 · 검사는 움직이는 동안 (스레드)")
ap.add_argument("--center-grip", action="store_true", help="잡을 때 평행 그리퍼 가운데 맞춤(손가락 방향 · yaw) 반영")
ap.add_argument("--v-line", type=float, default=0.10, help="격자 템플릿의 넣기 · 빼기 직선 최고 속도 (m/s, 계획 값 0.10)")
ap.add_argument("--planner", choices=["full", "template"], default="full",
                help="full: 시험마다 처음부터 계획, template: 칸마다 명목 계획 한 번 + 비전 자세만큼 옮김 (안 되면 full)")
args, _ = ap.parse_known_args()
os.environ["FAB_INSERT"] = "center"

from isaacsim import SimulationApp  # noqa: E402

simulation_app = SimulationApp({"headless": True, "width": 960, "height": 536})
sys.path.insert(0, str(Path(__file__).resolve().parent))

import cv2  # noqa: E402
import numpy as np  # noqa: E402
import omni.replicator.core as rep  # noqa: E402
from isaacsim.core.api import World  # noqa: E402
from isaacsim.core.prims import SingleRigidPrim, XFormPrim  # noqa: E402
from isaacsim.core.utils.viewports import set_camera_view  # noqa: E402
from pxr import UsdGeom  # noqa: E402

from common import fabmover2 as G  # noqa: E402
import controllers.rack_shelf_controller as RC  # noqa: E402
from controllers.pod_label_controller import KEYPOINTS  # noqa: E402
from controllers.rack_shelf_controller import PlanError, RackShelfController, Segment  # noqa: E402


class FromQ(RackShelfController):
    """시작 · 끝 자세를 정해 준 관절값으로 (연속 흐름에서 격자가 모두 안 될 때 관찰 자세에서 전체 계획)"""
    Q0 = None

    def _home_sols(self):
        return [np.asarray(FromQ.Q0, float)]
from controllers.template_pick_controller import TemplatePick  # noqa: E402
from controllers.vision_loop_controller import D_CV, T_of, VisionLoopController  # noqa: E402
from tasks.fabmover_rack_task import MANIP, FabmoverRackTask  # noqa: E402

import tasks.practice_sector_task as PST  # noqa: E402


def station_pose(st):
    """정차 위치 -> (로봇 x, y, yaw), 그 자리 칸 전체, task 의 shelf 인자. 장면의 nav_goal 과 같은 계산 (차체 yaw = 대상 정면 방향)"""
    if st.startswith("shelf:"):
        name, sx, sy, yaw = next(v for v in PST.SHELVES if v[0] == st[6:])
        g = PST._goal(sx, sy, yaw - 90.0)
        slots = [f"{name}_L{lv}_{i}" for lv in range(len(PST.SHELF_LEVELS)) for i in range(4)]
        return (g[0], g[1], np.radians(yaw - 90.0)), slots, name
    if st.startswith("tool:"):
        ports = PST.tool_ports(st[5:])
        g = PST._goal(ports[0][1][0], float(np.mean([p[1][1] for p in ports])), 0.0)
        return (g[0], g[1], 0.0), [p[0] for p in ports], st
    if st == "stocker":
        sw, sd, sh, sy = PST.STOCKER
        port_x = PST.ROOM[2] - PST.WALL_T / 2 - PST.WALL_GAP - sw / 2 - sw / 2 - 0.1 - 0.2
        g = PST._goal(port_x, sy, 180.0)
        return (g[0], g[1], np.pi), ["STK_IO0", "STK_IO1"], "stocker"
    raise KeyError(st)


ROBOT_POSE, PICKS, SHELF_ARG = station_pose(args.station)

if args.station == "shelf:E3" and not args.picks:
    ROBOT_POSE, PICKS = (5.05, 8.8, np.pi), ["E3_L0_0", "E3_L0_1", "E3_L0_2"]       # 지금까지 시험과 같게
if args.picks:
    PICKS = args.picks.split(",")
# 장비 · 스토커 포트는 카메라 위(그리퍼 180° 뒤집음)로만 집힘(아래면 카메라가 받침대에 닿음) -> 그 방향으로 넣을 수 있는 랙은 위층 S3 · S4 뿐 (2026-12-13)
DST = "RACK_S1" if args.station.startswith("shelf:") else "RACK_S4"
W_IMG, H_IMG = 960, 536
K = [[W_IMG * 2.97 / 5.539, 0, W_IMG / 2], [0, W_IMG * 2.97 / 5.539, H_IMG / 2], [0, 0, 1]]
HOME_IN_ROBOT = (np.array([0.0, 0.70, 0.0]), 0.85, 0.0)
OUT = Path(args.out)
(OUT / "관찰").mkdir(parents=True, exist_ok=True)
LOGF = open(OUT / "loop.log", "a")


def log(m):
    print(m, flush=True)
    LOGF.write(m + "\n")
    LOGF.flush()


world = World(stage_units_in_meters=1.0, physics_dt=1 / 60, rendering_dt=1 / 60)
task = FabmoverRackTask(ROBOT_POSE, SHELF_ARG, pick_slots=PICKS)
world.add_task(task)
world.reset()
for _ in range(30):
    world.step(render=False)

# ---- IK 맞춤 (fabmover_rack_main 과 같음) ----
lula, ik = G.ArmIK(), G.UrIK()
base = task.inertia.get_world_pose()
lula.set_base(*base)
ik.set_base(*base)
ok1 = ik.calibrate(lula.fk)


def _set_q(q):
    task.set_arm(q, G.Q_INSERT)
    world.step(render=False)


ok2 = ik.calibrate_links(_set_q, task.link_world, ["arm_shoulder_link", "arm_upper_arm_link", "arm_forearm_link", "arm_wrist_1_link",
                                                  "arm_wrist_2_link", "arm_wrist_3_link", ("tool_adapter", 6), ("gripper_fixed", 6)],
                         task.arm_link_boxes(), G.HOME_Q)
log(f"[VL] IK 맞춤 {ok1} / 링크 {ok2}, 가운데 넣기 {G.INSERT_MODE}, 방법 {args.methods}, 시험 {args.trials}회")
RC.MARGIN_SELF = 0.010
if args.back_pick:
    RC.BACK_PICK = args.back_pick
task.set_arm(G.HOME_Q, G.Q_INSERT)
for _ in range(5):
    world.step(render=False)
slots = task.rack_slots()
nominal = {n: (np.asarray(p, float), float(y)) for n, (p, y) in task.rack_pose.items()}
obst, arm_obst = task.obstacles()
R0 = G.rotz(ROBOT_POSE[2])
home = (np.asarray(base[0]) + R0 @ HOME_IN_ROBOT[0] + [0, 0, HOME_IN_ROBOT[1] - base[0][2]], ROBOT_POSE[2] + HOME_IN_ROBOT[2])
foup_rb = {n: SingleRigidPrim(f"/World/FOUPs/{n}") for n in PICKS}
for r_ in foup_rb.values():
    r_.initialize()

# ---- 카메라 ----
rp = rep.create.render_product(task.GEM_RGB, (W_IMG, H_IMG))
a_rgb = rep.AnnotatorRegistry.get_annotator("rgb")
a_dep = rep.AnnotatorRegistry.get_annotator("distance_to_image_plane")
a_rgb.attach(rp)
a_dep.attach(rp)
rep.orchestrator.set_capture_on_play(False)
xc = UsdGeom.XformCache()
M = np.array(xc.ComputeRelativeTransform(task.stage.GetPrimAtPath(task.GEM_RGB), task.stage.GetPrimAtPath(f"{MANIP}/links/gripper_fixed"))[0]).T
T_gf_cam = T_of(M[:3, 3], M[:3, :3] / np.linalg.norm(M[:3, :3], axis=0))
gfv = XFormPrim([f"{MANIP}/links/gripper_fixed"])
rec = None
if args.record:
    from PIL import Image, ImageDraw, ImageFont
    FONT = ImageFont.truetype("/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc", 24)
    set_camera_view(eye=[5.0, 6.5, 2.0], target=[5.5, 8.8, 0.65])
    rec = rep.AnnotatorRegistry.get_annotator("rgb")
    rec.attach(rep.create.render_product("/OmniverseKit_Persp", (960, 540)))


def render():
    if not world.is_playing():
        world.play()
    rep.orchestrator.step(rt_subframes=4, delta_time=0.0, pause_timeline=False)


def cam_world():
    p, q = gfv.get_world_poses(usd=False)
    return T_of(np.asarray(p[0]), G.quat_to_R(np.asarray(q[0]))) @ T_gf_cam


if args.dump:
    import pickle
    task.set_arm(G.HOME_Q, G.Q_INSERT)                 # 손목(FK) 기준 카메라 자세 (관찰 자세 고르기용)
    for _ in range(5):
        world.step(render=False)
    render()
    pw, Rw = ik.fk(task.get_observations()["arm_q"])
    T_wc = np.linalg.inv(T_of(pw, Rw)) @ cam_world()
    pickle.dump(dict(robot_pose=ROBOT_POSE, base=(np.asarray(base[0]), np.asarray(base[1])), Bd=ik.Bd, Tt=ik.Tt,
                     link_off=getattr(ik, "link_off", None), link_boxes=getattr(ik, "link_boxes", None), slots=slots,
                     foups=nominal, obst=obst, arm_obst=arm_obst, home_in_robot=HOME_IN_ROBOT, picks=PICKS, dst=DST,
                     T_wrist_cam=T_wc, K=K, img=(W_IMG, H_IMG)), open(args.dump, "wb"))
    log(f"[VL] 계획 입력 저장 {args.dump}")
    simulation_app.close()
    sys.exit(0)


def set_foup(n, p, yaw):
    task._kinematic(n, False)
    foup_rb[n].set_world_pose(np.asarray(p, float) + [0, 0, 0.001], np.array([np.cos(yaw / 2), 0, 0, np.sin(yaw / 2)]))
    foup_rb[n].set_linear_velocity(np.zeros(3))
    foup_rb[n].set_angular_velocity(np.zeros(3))


def overlay(img, T_true_cv, T_est_cv, txt, path):
    im = img.copy()
    for T, c in ((T_true_cv, (0, 255, 0)), (T_est_cv, (0, 0, 255))):
        if T is None:
            continue
        P = (T[:3, :3] @ KEYPOINTS.T).T + T[:3, 3]
        uv = (np.asarray(K) @ P.T).T
        uv = uv[:, :2] / np.maximum(uv[:, 2:], 1e-6)
        for u, v in uv:
            if abs(u) < 4000 and abs(v) < 4000:
                cv2.circle(im, (int(u), int(v)), 5, c, 2)
    cv2.putText(im, txt, (8, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
    cv2.imwrite(str(path), cv2.resize(im, (640, 357)))


def pose_err(Ta, Tb):
    dt = 1000 * np.linalg.norm(Ta[:3, 3] - Tb[:3, 3])
    c = (np.trace(Ta[:3, :3].T @ Tb[:3, :3]) - 1) / 2
    return float(dt), float(np.degrees(np.arccos(np.clip(c, -1, 1))))


vc = VisionLoopController(ik, args.dir, err_t=args.err_t, err_yaw=args.err_yaw)
# ---- 시험 고르기: 정답 자세로 계획이 되는 오차만 (팔이 못 닿는 경우를 비전 실패와 섞지 않음). 모든 방법이 같은 목록을 씀 ----
trial_f = OUT / "시험목록.json"
trials = json.loads(trial_f.read_text()) if trial_f.exists() else {}
for k in range(args.trials):
    if str(k) in trials:
        continue
    tgt = PICKS[k % len(PICKS)]
    if args.no_prefilter:
        trials[str(k)] = 0
        continue
    for j in range(20):
        tp, tyaw = vc.true_pose(nominal[tgt], k, j)
        foups = {n: nominal[n] for n in PICKS if n != tgt}
        foups[tgt] = (tp, tyaw)
        try:
            RackShelfController(ik, [(tgt, DST, slots[DST])], foups, obst, arm_obst, home, log=lambda *a: None, seed=0)
        except PlanError:
            continue
        trials[str(k)] = j
        break
    log(f"[VL] 시험 {k} ({tgt}) 오차 후보 {trials.get(str(k), '없음')}번 사용")
    trial_f.write_text(json.dumps(trials))
templates = {}
if args.planner == "template" and args.templates:    # 오프라인에서 만든 격자 템플릿 (tools/template_grid.py)
    import pickle
    from controllers.template_pick_controller import TemplateGrid
    GRID = pickle.load(open(args.templates, "rb"))
    if args.v_line != 0.10:                                     # 넣기 · 빼기 직선 속도만 바꿔 시간 다시 매김 (경로 모양 그대로, 최소 저크라 시간 ∝ 1/속도)
        for ents in GRID.values():
            for e in ents:
                for sg in e["segments"]:
                    if sg.label.endswith(("넣기", "빼기")):
                        sg.T *= 0.10 / args.v_line
                e["total_T"] = sum(sg.T for sg in e["segments"])
    for tgt in PICKS:
        if tgt in GRID:
            templates[tgt] = TemplateGrid(ik, dict(nominal), obst, arm_obst, home, tgt, GRID[tgt])
            log(f"[VL] {tgt} 격자 템플릿 {len(templates[tgt].items)}개 불러옴")
elif args.planner == "template":                     # 칸마다 한 번(시험 전에): 명목 자리로 seed 5개 계획해 가장 짧은 것 = 템플릿
    for tgt in PICKS:
        best, t0 = None, time.time()
        for sd in range(5):
            try:
                c0 = RackShelfController(ik, [(tgt, DST, slots[DST])], dict(nominal), obst, arm_obst, home, log=lambda *a: None, seed=sd)
            except PlanError:
                continue
            if best is None or c0.total_T < best.total_T:
                best = c0
        if best is None:
            log(f"[VL] {tgt} 템플릿 없음 (명목 계획 실패)")
            continue
        try:
            templates[tgt] = TemplatePick(best, tgt, nominal[tgt])
            log(f"[VL] {tgt} 템플릿 {best.total_T:.1f} s, 구간 {len(best.segments)}개, s={templates[tgt].s:+d} (만드는 데 {time.time() - t0:.0f} s)")
        except PlanError as e:
            log(f"[VL] {tgt} 템플릿 못 씀: {e}")
done_keys = set()
res_f = OUT / "시험.jsonl"
if res_f.exists():
    done_keys = {(d["method"], d["k"]) for d in map(json.loads, open(res_f))}
dt = 1 / 60
for method in args.methods.split(","):
    for k in range(args.trials):
        if (method, k) in done_keys:
            continue
        t_start = time.time()
        tgt = PICKS[k % len(PICKS)]
        for n in PICKS:
            set_foup(n, *nominal[n])
        if str(k) not in trials:
            continue
        tp, tyaw = vc.true_pose(nominal[tgt], k, trials[str(k)])
        set_foup(tgt, tp, tyaw)
        T_true = T_of(tp, G.rotz(tyaw))
        task.apply(G.HOME_Q, G.Q_INSERT)
        for _ in range(20):
            world.step(render=False)
        T_true = T_of(*[np.asarray(x) for x in (foup_rb[tgt].get_world_pose()[0], G.quat_to_R(foup_rb[tgt].get_world_pose()[1]))])
        out = {"method": method, "k": k, "slot": tgt, "err_true_mm": round(pose_err(T_true, T_of(nominal[tgt][0], G.rotz(nominal[tgt][1])))[0], 1)}
        # ---- 관찰 ----
        q_obs = vc.observe_q(nominal[tgt])
        T_est, note, vms, shots = None, "", None, 0
        for back in (vc.back_obs, vc.back_obs - 0.07):                 # H3 '다시 찍기' 면 조금 다가가서 한 번 더
            vc.back_obs, b0 = back, vc.back_obs
            q_obs = vc.observe_q(nominal[tgt])
            vc.back_obs = b0
            if args.flow == "continuous" and tgt in templates:          # 차체가 오는 동안 팔은 이미 관찰 자세 = 모든 격자 동작의 시작 자세
                q_obs = np.array(templates[tgt].items[0][1].base.q_start, float)
                if shots:                                              # 다시 찍기: 손목(wrist_1)만 4° 기울여 다른 각도에서 (끝나면 관찰 자세로 되돌아감, 약 1 s)
                    q_obs[3] += np.radians(4.0)
            if q_obs is None:
                note = "관찰 자세 IK 없음"
                break
            task.apply(q_obs, G.Q_INSERT)
            for _ in range(3):
                world.step(render=False)
            render()
            shots += 1
            rgb = np.asarray(a_rgb.get_data())[:, :, :3]
            dep = np.asarray(a_dep.get_data()).astype(np.float32)
            dep_mm = np.where(np.isfinite(dep) & (dep >= 0.15), dep * 1000, 0)
            Tc = cam_world()
            prior = D_CV @ np.linalg.inv(Tc) @ T_of(nominal[tgt][0], G.rotz(nominal[tgt][1]))
            T_true_cv = D_CV @ np.linalg.inv(Tc) @ T_true
            if method == "oracle":
                T_cv, vms, note = T_true_cv, 0.0, "정답"
            else:
                T_cv, vms, note = vc.request(f"{method.replace(':', '_').replace('|', '_')}_{k}_{shots}", method,
                                             cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR), dep_mm, K, prior)
            T_est = None if T_cv is None else Tc @ D_CV @ T_cv
            if T_est is not None or not str(note).startswith("다시 찍기"):
                break
        out.update(note=note, vision_ms=vms, shots=shots)
        if args.flow == "continuous" and tgt in templates and shots > 1:   # 기울인 자세 -> 관찰 자세 (다시 찍기 대가: 왕복 약 1 s 로 기록)
            task.apply(np.array(templates[tgt].items[0][1].base.q_start, float), G.Q_INSERT)
            for _ in range(3):
                world.step(render=False)
            out["reshot_extra_s"] = 1.0
        ov = OUT / "관찰" / f"{method.replace(':', '_').replace('|', '_')}_{k:02d}.jpg"
        if T_est is None:
            out.update(ok=False, why="자세 없음")
            overlay(cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR), T_true_cv, None, f"{method} k{k} no pose", ov)
        else:
            e_mm, e_deg = pose_err(T_est, T_true)
            out.update(est_err_mm=round(e_mm, 2), est_err_deg=round(e_deg, 3))
            overlay(cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR), T_true_cv, T_cv, f"{method} k{k} {e_mm:.1f}mm {e_deg:.2f}deg", ov)
            # ---- 계획 ----
            Re = T_est[:3, :3]
            foups = {n: nominal[n] for n in PICKS if n != tgt}
            foups[tgt] = (T_est[:3, 3].copy(), float(np.arctan2(Re[1, 0], Re[0, 0])))
            if args.flow != "continuous":
                task.apply(G.HOME_Q, G.Q_INSERT)
                world.step(render=False)
            ctrl = None
            out["planner"] = args.planner
            live = None                                                # 연속 흐름: 고른 템플릿 그대로 출발 + 스레드에서 맞추기
            if args.flow == "continuous" and tgt in templates:
                t0s = time.perf_counter()
                grid = templates[tgt]
                order_, _ = grid.order(foups[tgt])
                tp = grid.items[order_[0]][1]
                ctrl = copy.copy(tp.base)
                ctrl.segments = list(tp.base.segments)
                ctrl.reset()
                ctrl.events = []
                t_free = tp.t_free_quick(foups[tgt])
                res = {}

                def _job(tp=tp, est=foups[tgt], fo=dict(foups), res=res):
                    t1 = time.perf_counter()
                    try:
                        res["ctrl"] = tp.adapt_fast(est, fo)
                    except PlanError as e:
                        res["err"] = str(e)[:200]
                    res["ms"] = 1000 * (time.perf_counter() - t1)
                th = threading.Thread(target=_job, daemon=True)
                th.start()
                live = dict(th=th, res=res, t_free=t_free, q0=np.asarray(tp.base.q_start), order=order_, swapped=False, wait_steps=0, wall0=time.perf_counter())
                out.update(planner="continuous", select_ms=round(1000 * (time.perf_counter() - t0s), 2), t_free_s=round(t_free, 2),
                           grid_used=int(order_[0]))
            elif args.planner == "template":
                t0p = time.time()
                try:
                    if tgt not in templates:
                        raise PlanError("이 칸 템플릿 없음")
                    ctrl = templates[tgt].adapt(foups[tgt], foups)
                    out["adapt_timing"] = templates[tgt].timing
                    if getattr(templates[tgt], "used", None):
                        out["grid_used"] = templates[tgt].used
                    if templates[tgt].last_fix:
                        out.update(planner="template+경로 다시 이음", template_fix=templates[tgt].last_fix)
                    out["plan_ms"] = round(1000 * (time.time() - t0p), 1)
                except PlanError as e:
                    out.update(template_err=str(e)[:200], planner="template->full")
            t0p = time.time()
            for seed in range(3 if ctrl is None else 0):              # 계획기 무작위(RRT) 실패는 다른 seed 로 2번 더
                try:
                    ctrl = RackShelfController(ik, [(tgt, DST, slots[DST])], foups, obst, arm_obst, home, log=lambda *a: None, seed=seed)
                    out["plan_seed"] = seed
                    out["plan_ms"] = round(1000 * (time.time() - t0p), 1)
                    break
                except PlanError as e:
                    out.update(ok=False, why="계획 실패", plan_err=str(e)[:200])
            if ctrl is not None:
                qall = np.concatenate([sg.qs for sg in ctrl.segments])                 # 동작 품질: 시간 · 관절 이동량 · 멈춤 · 최대 속도
                vmax, _, _ = ctrl.profile()
                out.update(motion_T=round(ctrl.total_T, 1), joint_path_deg=round(float(np.degrees(np.abs(np.diff(qall, axis=0)).sum())), 0),
                           stops=len(ctrl.segments), vmax_deg_s=round(float(vmax.max()), 0))
                # ---- 물리 재생 ----
                if live is None:
                    task.apply(ctrl.q_start, G.Q_INSERT)
                    for _ in range(5):
                        world.step(render=False)
                hit, attached, f, after = None, False, 0, None
                fail_plan = False
                rdir = None
                if rec is not None:
                    rdir = Path(args.record) / f"{method.replace(':', '_').replace('|', '_')}_{k:02d}"
                    rdir.mkdir(parents=True, exist_ok=True)
                while f < 60 * 120:
                    if live is not None and not live["swapped"]:
                        if not live["th"].is_alive():                  # 맞추기 끝: 같은 시각 그대로 맞춘 동작으로 갈아탐 (앞부분은 0.1° 안으로 같음)
                            r_ = live["res"]
                            if "ctrl" in r_:
                                new = r_["ctrl"]
                                new.i_seg, new.t_seg, new.events = ctrl.i_seg, ctrl.t_seg, []
                                q_a = np.asarray(copy.copy(ctrl).forward(0.0)[0])
                                ctrl = new
                                q_b, _, _ = copy.copy(new).forward(0.0)
                                out.update(adapt_ms=round(r_["ms"], 1), swap_at_s=round(f * dt, 2),
                                           swap_jump_deg=round(float(np.degrees(np.abs(np.asarray(q_b) - q_a).max())), 3))
                            else:                                       # 드묾: 멈추고 다음 격자로 (현재 자세 -> 관찰 자세 -> 그 동작)
                                t_h = time.perf_counter()
                                q_now = np.asarray(arm_q_prev if f else ctrl.q_start)
                                alt, how = None, ""
                                try:
                                    alt, how = templates[tgt].adapt(foups[tgt], foups), "옆 격자"
                                except PlanError as e:
                                    out["grid_err"] = str(e)[:200]
                                    FromQ.Q0 = np.asarray(live["q0"])     # 격자 모두 안 됨: 관찰 자세에서 전체 계획 (드묾, 이때만 기다림)
                                    for seed in range(3):
                                        try:
                                            alt = FromQ(ik, [(tgt, DST, slots[DST])], foups, obst, arm_obst, home, log=lambda *a: None, seed=seed)
                                            how = f"전체 계획 seed {seed}"
                                            break
                                        except PlanError as e2:
                                            out["plan_err"] = str(e2)[:200]
                                if alt is None:
                                    out.update(ok=False, why="계획 실패")
                                    fail_plan = True
                                    break
                                back_ = np.linspace(q_now, alt.q_start, 20)
                                alt.segments.insert(0, Segment("관찰 자세로 되돌아감", back_, np.full(20, G.Q_INSERT), 0.6))
                                alt.total_T = sum(sg.T for sg in alt.segments)
                                alt.reset()
                                alt.events = []
                                ctrl = alt
                                out.update(adapt_err=r_.get("err"), fallback=how, fallback_ms=round(1000 * (time.perf_counter() - t_h), 1))
                            live["swapped"] = True
                            out["wait_s"] = round(live["wait_steps"] * dt, 2)
                        elif f * dt >= live["t_free"] - dt:  # 바뀌는 곳에 닿음: 맞추기가 끝날 때까지 제자리 (대기 시간 기록)
                            live["wait_steps"] += 1
                            world.step(render=False)
                            time.sleep(dt)
                            continue
                        else:                                           # 실제 로봇처럼 실시간 속도로 (스레드가 같은 시간 동안 계산)
                            lag = live["wall0"] + f * dt - time.perf_counter()
                            if lag > 0:
                                time.sleep(lag)
                    arm_q, grip_q, label = ctrl.forward(dt)
                    arm_q_prev = arm_q
                    if not attached and hit is None:
                        hit = vc.insert_hit(arm_q, grip_q, T_true, label)
                        if hit:
                            out["hit_at"] = label
                    task.apply(arm_q, grip_q)
                    for kind, n in ctrl.events:
                        if kind == "attach":
                            pa, qa = foup_rb[tgt].get_world_pose()        # 잡는 순간 Pod 가 원래 자리에서 얼마나 밀렸나 (넣는 중 그리퍼가 밀었는지)
                            ya = G.quat_to_R(qa)
                            out["shift_at_attach_mm"] = round(1000 * float(np.linalg.norm(np.asarray(pa)[:2] - T_true[:3, 3][:2])), 1)
                            out["shift_at_attach_deg"] = round(float(np.degrees(np.arctan2(ya[1, 0], ya[0, 0]) - np.arctan2(T_true[1, 0], T_true[0, 0]))), 2)
                            if args.center_grip:                           # 평행 그리퍼가 닫히며 Pod 를 가운데로 미는 효과: 손가락 방향(Pod 좌우 x) · yaw 만 계획 자세로
                                Pe, ye = foups[tgt]                          #   (들어가는 깊이 y · 높이 z 어긋남은 그대로 = 실제로도 남음)
                                Rt = ya
                                xt = Rt[:, 0]
                                dpx = float(np.dot(np.asarray(Pe) - np.asarray(pa), xt))
                                pc = np.asarray(pa) + dpx * xt
                                foup_rb[tgt].set_world_pose(pc, np.array([np.cos(ye / 2), 0, 0, np.sin(ye / 2)]))
                                out["center_x_mm"] = round(1000 * dpx, 2)
                                out["center_yaw_deg"] = round(float(np.degrees((ye - np.arctan2(Rt[1, 0], Rt[0, 0]) + np.pi) % (2 * np.pi) - np.pi)), 2)
                            task.attach(n)
                            attached = True
                        else:
                            task.detach(n)
                            after = f
                    ctrl.events.clear()
                    world.step(render=rec is not None and f % 2 == 0)
                    if rec is not None and f % 2 == 0 and np.asarray(rec.get_data()).size:
                        im = Image.fromarray(np.asarray(rec.get_data())[:, :, :3])          # 한글 구간 이름은 PIL 글꼴로
                        dr = ImageDraw.Draw(im)
                        dr.rectangle([0, 0, 960, 40], fill=(20, 20, 20))
                        dr.text((10, 5), f"{method}  t={f * dt:5.1f}s  {label}", font=FONT, fill=(255, 255, 255))
                        im.convert("RGB").save(str(rdir / f"{f // 2:05d}.jpg"), quality=90)
                    f += 1
                    if after is not None and f > after + 40:
                        break
                    if ctrl.done:
                        break
                p, q = foup_rb[tgt].get_world_pose()
                dxy, dz, dyaw = vc.place_error(p, G.quat_to_R(q), slots[DST])
                if fail_plan:
                    dxy, after = 999.0, None
                good = hit is None and after is not None and dxy <= 15 and abs(dyaw) <= 3
                out.update(ok=bool(good), insert_hit=hit, placed=after is not None, place_xy_mm=round(dxy, 1),
                           place_z_mm=round(dz, 1), place_yaw_deg=round(dyaw, 2), plan_T=round(ctrl.total_T, 1),
                           why="" if good else ("계획 실패" if fail_plan else ("넣기 충돌" if hit else ("못 놓음" if after is None else "놓기 오차 큼"))))
                task.attached.clear()
        out["wall_s"] = round(time.time() - t_start, 1)
        with open(res_f, "a") as fo:
            fo.write(json.dumps(out, ensure_ascii=False) + "\n")
        log(f"[VL] {method} k{k} {tgt} {'성공' if out['ok'] else '실패 ' + out['why']} | 추정 {out.get('est_err_mm', '-')} mm "
            f"{out.get('est_err_deg', '-')}° | 놓기 {out.get('place_xy_mm', '-')} mm {out.get('place_yaw_deg', '-')}° | {note} | {out['wall_s']} s")

# ---- 요약 ----
rows = [json.loads(l) for l in open(res_f)]
summ = {}
for m in dict.fromkeys(d["method"] for d in rows):
    R_ = [d for d in rows if d["method"] == m]
    e = [d["est_err_mm"] for d in R_ if "est_err_mm" in d]
    summ[m] = {"시험": len(R_), "성공률": round(np.mean([d["ok"] for d in R_]), 3),
               "자세 없음": sum(d.get("why") == "자세 없음" for d in R_), "계획 실패": sum(d.get("why") == "계획 실패" for d in R_),
               "넣기 충돌": sum(d.get("why") == "넣기 충돌" for d in R_), "놓기 오차 큼": sum(d.get("why") == "놓기 오차 큼" for d in R_),
               "추정 오차 중앙 mm": round(float(np.median(e)), 2) if e else None,
               "비전 ms 중앙": round(float(np.median([d["vision_ms"] for d in R_ if d.get("vision_ms") is not None])), 1)
               if any(d.get("vision_ms") is not None for d in R_) else None,
               "계획 ms 중앙": round(float(np.median([d["plan_ms"] for d in R_ if "plan_ms" in d])), 1) if any("plan_ms" in d for d in R_) else None,
               "템플릿 -> 전체 계획": sum(d.get("planner") == "template->full" for d in R_),
               "템플릿 + 일부 다시 이음": sum(d.get("planner") == "template+경로 다시 이음" for d in R_),
               "동작 시간 중앙 s": round(float(np.median([d["motion_T"] for d in R_ if "motion_T" in d])), 1) if any("motion_T" in d for d in R_) else None,
               "관절 이동량 중앙 °": round(float(np.median([d["joint_path_deg"] for d in R_ if "joint_path_deg" in d])), 0) if any("joint_path_deg" in d for d in R_) else None,
               "사진→출발 ms 중앙(비전+고르기)": round(float(np.median([(d.get("vision_ms") or 0) + d["select_ms"] for d in R_ if "select_ms" in d])), 1) if any("select_ms" in d for d in R_) else None,
               "갈아탈 때 튐 ° 최대": max([d.get("swap_jump_deg", 0) for d in R_ if "select_ms" in d], default=None),
               "출발 후 대기 s 최대": max([d.get("wait_s", 0) for d in R_ if "select_ms" in d], default=None),
               "맞추기 ms 중앙(움직이는 중)": round(float(np.median([d["adapt_ms"] for d in R_ if "adapt_ms" in d])), 0) if any("adapt_ms" in d for d in R_) else None,
               "멈춤(구간) 중앙": float(np.median([d["stops"] for d in R_ if "stops" in d])) if any("stops" in d for d in R_) else None}
(OUT / "요약.json").write_text(json.dumps(summ, ensure_ascii=False, indent=1))
log("[VL] 요약 " + json.dumps(summ, ensure_ascii=False))
simulation_app.close()
