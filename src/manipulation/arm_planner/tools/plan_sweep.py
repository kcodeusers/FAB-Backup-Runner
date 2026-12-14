"""계획 일반화 시험: Isaac 없이 여러 경우(정차 오차 · 옮길 순서 · 목적지 칸)를 한꺼번에 계획해 봄

    1) Isaac 에서 계획 입력을 한 번 저장
       ~/isaacsim/python.sh isaac/fabmover_rack_main.py --headless --plan-only --dump 입력.pkl
    2) 여러 경우 계획 (보통 파이썬, numpy 만 씀)
       python3 tools/plan_sweep.py 입력.pkl --out 결과.csv [--n 200] [--seed 0]

정차 오차: 차체를 (dx, dy, dyaw) 만큼 움직였다고 보고, 차체에 붙은 것(팔 받침 · 랙 FOUP · 차체/랙 충돌 상자 · 대기 자세)을
    차체 원점 기준으로 같이 옮김. 선반은 그대로
검사 항목 (경우마다): 계획 성공, 관절 최대 |q| (하드 한계 80 % 안), 관절 튐, FOUP 기울기(계획 안에서), 총 시간,
    실제 겉모양 메시 자기간섭 · 차체 간섭(tools/self_interference.py), 정적 토크 %(tools/torque_check.py, FOUP 5 kg 기준)
"""
import argparse
import csv
import itertools
import pickle
import sys
import time
import types
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1] / "isaac"
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(Path(__file__).resolve().parent))
# 컨트롤러가 상속하는 Isaac BaseController 만 가짜로 (계획에는 안 씀)
for m in ("isaacsim", "isaacsim.core", "isaacsim.core.api", "isaacsim.core.api.controllers"):
    sys.modules.setdefault(m, types.ModuleType(m))


class _Base:
    def __init__(self, name=""):
        self.name = name


sys.modules["isaacsim.core.api.controllers"].BaseController = _Base

from common import fabmover2 as G  # noqa: E402
from controllers.rack_shelf_controller import PlanError, RackShelfController  # noqa: E402

RACK_NAMES = ["RACK_S1", "RACK_S2", "RACK_S3", "RACK_S4"]


def rz(a):
    return G.rotz(a)


def move_robot(D, dx, dy, dyaw):
    """차체에 붙은 것들을 차체 원점 기준 (dx, dy, dyaw) 만큼 옮긴 입력"""
    rx, ry, _ = D["robot_pose"]
    o = np.array([rx, ry, 0.0])
    Rd, t = rz(dyaw), np.array([dx, dy, 0.0])

    def P(p):
        return o + Rd @ (np.asarray(p, float) - o) + t

    bp, bq = D["base"]
    Rb = Rd @ G.quat_to_R(bq)
    base = (P(bp), G.R_to_quat(Rb))
    foups = {n: (P(p), y + dyaw) for n, (p, y) in D["foups"].items()}

    def mv(lst):
        out = []
        for nm, (c, R, h) in lst:
            if nm.startswith("FABMOVER"):
                out.append((nm, (P(c), Rd @ R, h)))
            else:
                out.append((nm, (c, R, h)))
        return out

    yaw = D["robot_pose"][2] + dyaw
    hp, hz, hyaw = D["home_in_robot"]
    home = (base[0] + rz(yaw) @ hp + [0, 0, hz - base[0][2]], yaw + hyaw)
    return base, foups, mv(D["obst"]), mv(D["arm_obst"]), home


def make_ik(D, base):
    ik = G.UrIK()
    ik.Bd, ik.Tt = D["Bd"], D["Tt"]
    if D.get("link_off"):
        ik.link_off, ik.link_boxes = D["link_off"], D["link_boxes"]
    ik.set_base(*base)
    return ik


def check(ctrl):
    """계획 결과 검사: 관절 한계 · 튐 · 이웃 점 사이 최대 변화"""
    qs = np.concatenate([sg.qs for sg in ctrl.segments])
    qmax = np.abs(qs).max(axis=0)
    jump = np.abs(np.diff(qs, axis=0)).max() if len(qs) > 1 else 0.0
    # 구간 경계 이음새: 앞 구간 끝 = 뒤 구간 시작
    seam = max((np.abs(a.qs[-1] - b.qs[0]).max() for a, b in zip(ctrl.segments, ctrl.segments[1:])), default=0.0)
    return qmax, jump, seam


def run_case(D, dx, dy, dyaw, jobs):
    base, foups, obst, arm_obst, home = move_robot(D, dx, dy, dyaw)
    ik = make_ik(D, base)
    J = [(n, d, D["slots"][d]) for n, d in jobs]
    t0 = time.time()
    logs = []
    try:
        ctrl = RackShelfController(ik, J, foups, obst, arm_obst, home, log=logs.append)
    except PlanError as e:
        return dict(ok=False, why=" | ".join(x.strip() for x in str(e).split("\n")[:5]), sec=time.time() - t0)
    qmax, jump, seam = check(ctrl)
    if SAVE_DIR:
        name = f"plan_{abs(hash((round(dx, 4), round(dy, 4), round(dyaw, 5), tuple(jobs)))) % 10**10}.pkl"
        pickle.dump(dict(dx=dx, dy=dy, dyaw=dyaw, jobs=jobs, assign=[(n, d) for n, d, _ in ctrl.jobs], q_start=ctrl.q_start, segments=ctrl.segments, total_T=ctrl.total_T,
                         stats=ctrl.stats), open(Path(SAVE_DIR) / name, "wb"))
    over = np.any(qmax > G.JOINT_LIM + 1e-6)
    # 두 번째 검사 (계획기와 다른 모델): 실제 겉모양 메시 자기간섭 · 차체 간섭, 정적 토크 (2026-12-12 #26)
    inter, tau = _second_check(D, dx, dy, dyaw, ctrl)
    why = "관절 한계 넘음" if over else ("이음새 튐" if seam >= np.radians(0.5) else (f"메시 간섭 {inter}" if inter else ""))
    return dict(ok=not why, why=why, tau=tau,
                T=ctrl.total_T, qmax=np.degrees(qmax).round(0).astype(int).tolist(), jump=np.degrees(jump), seam=np.degrees(seam),
                sec=time.time() - t0, swap=ctrl.stats.get("칸 바꿈", 0), plan=" / ".join(l.replace("[PLAN] ", "") for l in logs), file=name if SAVE_DIR else "")


MESHES = ROOT / "common" / "link_meshes.npz"


def _second_check(D, dx, dy, dyaw, ctrl):
    """(간섭 요약 문자열 or "", 관절별 정적 토크 / 한계 최대 %) — 링크 메시가 없거나 link_off 에 손목3 · 그리퍼가 없으면 건너뜀"""
    lo = D.get("link_off") or {}
    if not MESHES.exists() or "gripper_fixed" not in lo:
        return "", ""
    import self_interference as SI
    import torque_check as TC
    PF = dict(segments=ctrl.segments)
    ck = SI.Checker(D, dict(np.load(MESHES)), dx, dy, dyaw)
    hits = SI.check_plan(ck, PF, fps=10)
    inter = "; ".join(f"{a}-{b}@{lab}" for (k, a, b, lab) in list(hits)[:3]) + (f" 외 {len(hits) - 3}" if len(hits) > 3 else "")
    mid = (G.Q_INSERT + G.Q_SQUEEZE) / 2
    worst = np.zeros(6)
    for sg in ctrl.segments:
        for i in range(0, len(sg.qs), max(1, len(sg.qs) // 8)):
            worst = np.maximum(worst, TC.torques(ck.ik, sg.qs[i], 5.0, sg.grips[i] > mid))
    return (inter if hits else ""), (worst / TC.TAU_MAX * 100).round(0).astype(int).tolist()


def cases(D, n, seed):
    """기본(가운데 두 칸) / 정차 오차 / 옮길 순서 24가지 / 무작위.
    무작위: 같은 층 이웃 두 칸 묶음(0-1, 1-2, 2-3)을 고르고, 차체는 그 묶음 가운데 앞에 정차(+ 정차 오차) — 실제 AMR 이 하는 방식"""
    rng = np.random.default_rng(seed)
    sl = D["slots"]
    rx, ry, _ = D["robot_pose"]
    l0 = sorted(k for k in sl if "_L0_" in k)
    l1 = sorted(k for k in sl if "_L1_" in k)
    base_jobs = [("RACK_S1", l0[1]), ("RACK_S2", l0[2]), ("RACK_S3", l1[1]), ("RACK_S4", l1[2])]
    out = [("기본", 0, 0, 0, base_jobs)]
    for dx, dy, dyaw in itertools.product((-0.03, 0, 0.03), (-0.03, 0, 0.03), (-2, 0, 2)):
        if (dx, dy, dyaw) != (0, 0, 0):
            out.append(("정차오차", dx, dy, np.radians(dyaw), base_jobs))
    for perm in itertools.permutations(range(4)):
        out.append(("순서", 0, 0, 0, [base_jobs[i] for i in perm]))
    for _ in range(n):
        k = int(rng.integers(0, 3))
        dst = [l0[k], l0[k + 1], l1[k], l1[k + 1]]
        cy = np.mean([sl[d][0][1] for d in dst])
        src = list(rng.permutation(RACK_NAMES))
        rng.shuffle(dst)
        jobs = list(zip(src, dst))
        # 차체 y 가 바뀌면 세계 기준으로 옮김: move_robot 의 dy 는 세계 y (차체 yaw π 라도 세계 기준으로 더함)
        out.append((f"무작위{k}{k + 1}", rng.uniform(-0.03, 0.03), cy - ry + rng.uniform(-0.03, 0.03),
                    np.radians(rng.uniform(-2, 2)), jobs))
    return out


_D = None
SAVE_DIR = ""


def _work(arg):
    i, (kind, dx, dy, dyaw, jobs) = arg
    return i, (kind, dx, dy, dyaw, jobs), run_case(_D, dx, dy, dyaw, jobs)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("dump")
    ap.add_argument("--out", default="sweep.csv")
    ap.add_argument("--n", type=int, default=100)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--only", default="", help="이 종류만 (기본/정차오차/순서/무작위)")
    ap.add_argument("--idx", default="", help="이 번호 경우만 (쉼표, 같은 --n --seed 기준)")
    ap.add_argument("--jobs", type=int, default=16, help="동시에 돌릴 프로세스 수")
    ap.add_argument("--save-plans", default="", help="성공한 계획을 pickle 로 저장할 폴더 (Isaac 물리 검증에서 --plan-file 로 씀)")
    a = ap.parse_args()
    global SAVE_DIR
    SAVE_DIR = a.save_plans
    if SAVE_DIR:
        Path(SAVE_DIR).mkdir(parents=True, exist_ok=True)
    D = pickle.load(open(a.dump, "rb"))
    cs = cases(D, a.n, a.seed)
    if a.only:
        cs = [c for c in cs if c[0] in a.only.split(",")]
    if a.idx:
        keep = {int(k) for k in a.idx.split(",")}
        cs = [c for i, c in enumerate(cs) if i in keep]
    n_ok = 0
    global _D
    _D = D
    from multiprocessing import Pool
    with open(a.out, "w", newline="") as f, Pool(a.jobs) as pool:
        w = csv.writer(f)
        w.writerow(["i", "종류", "dx", "dy", "dyaw_deg", "jobs", "ok", "이유", "T", "qmax", "seam", "sec", "칸바꿈", "토크%", "plan", "file"])
        for i, (kind, dx, dy, dyaw, jobs), r in pool.imap(_work, enumerate(cs)):
            n_ok += r["ok"]
            js = ",".join(f"{s}:{d}" for s, d in jobs)
            w.writerow([i, kind, f"{dx:.3f}", f"{dy:.3f}", f"{np.degrees(dyaw):.2f}", js, int(r["ok"]), r["why"],
                        f"{r.get('T', 0):.1f}", r.get("qmax", ""), f"{r.get('seam', 0):.2f}", f"{r['sec']:.1f}", r.get("swap", 0), r.get("tau", ""), r.get("plan", ""), r.get("file", "")])
            f.flush()
            print(f"[{i:3d}/{len(cs)}] {kind:4s} d=({dx:+.3f},{dy:+.3f},{np.degrees(dyaw):+.1f}°) {'OK ' if r['ok'] else 'NG '}"
                  f"T={r.get('T', 0):6.1f} {r['sec']:5.1f}s {r['why'][:160]}", flush=True)
    print(f"[SWEEP] 성공 {n_ok}/{len(cs)}", flush=True)


if __name__ == "__main__":
    main()
