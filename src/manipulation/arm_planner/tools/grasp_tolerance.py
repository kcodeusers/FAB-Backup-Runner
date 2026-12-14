"""Phase 0: 그리퍼가 견디는 Pod 자세 오차 재기 (Isaac 없이, 기하 계산)

비전이 Pod 자세를 e 만큼 틀리게 알려 줬다고 보고(진짜 Pod 는 그대로), 계획기가 그 틀린 자세 기준으로
    넣기(물러난 곳 BACK -> 0, 넣는 폭) -> 오므리며 옆으로(Y_INSERT -> Y_GRIP) 를 했을 때
진짜 Pod 의 몸체 · 손잡이(막대 · 위아래 팔)와 그리퍼(손가락 끝 · 뿌리 · 몸체 · 카메라)가 닿는지, 얼마나 떨어지는지 잼.

    python3 tools/grasp_tolerance.py --out 폴더            # 축별 훑기 (x y z roll pitch yaw) + 복합 무작위
    FAB_INSERT=center python3 tools/grasp_tolerance.py ... # 손잡이 틈 가운데로 넣기
    FAB_CAMERA=front ...                                    # 카메라 상자도 같이 검사

판정 (한 오차값마다)
    넣기 충돌: 넣는 동안 그리퍼 상자가 Pod 어느 부분과 겹침 -> 실패
    오므리기 충돌: 손가락이 손잡이 막대 · 팔과 겹침 -> 실패 (몸체 옆면에 닿는 건 정상: 잡는 면)
    밀림: 오므릴 때 고정 손가락이 몸체를 계획보다 더 미는 거리 (Pod 가 받침 위에서 옆으로 밀려야 함 — 핀이 있으면 실패 가능)
    운반 자세 오차: 잡은 뒤 그리퍼 기준 Pod 자세가 계획과 다른 정도 (옆 방향은 고정 손가락에 붙어 없어진다고 봄)
        -> 운반 중 Pod ~ 주변 여유 4 mm 를 얼마나 먹는지 (끝점 기준: 위치 + 각도 x 0.2 m)
좌표: Pod 로컬 (x 오른쪽 = 손잡이 쪽, y 앞 -> 뒤 = 손가락 넣는 방향, z 위), 원점 바닥 가운데. 오차 e 도 이 좌표.
한계: 상자 근사(손가락 · 뿌리 · 몸체 · Pod 부품), 마찰 · 힘 · 핀 없음, 계획기 경로(손목 직선) 그대로
"""
import argparse
import csv
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "isaac"))
from common import fabmover2 as G  # noqa: E402

# Pod (assets/foup/foup_custom.usda, tools/make_foup.py): 몸체 옆면 x 0.10625, 손잡이 틈 45, 막대 15, 손잡이 폭(앞뒤) 22, 열림 110, 가운데 높이 0.105
SHELL_X, DEPTH_Y, HEIGHT = 0.10625, 0.127, 0.213
GAP, BAR, HW, OPEN, HC = 0.045, 0.015, 0.022, 0.110, 0.105


def pod_parts():
    """{이름: (lo, hi)} Pod 로컬"""
    P = {"body": ([-SHELL_X, -DEPTH_Y, 0.0], [SHELL_X, DEPTH_Y, HEIGHT])}
    for nm, s in (("R", 1), ("L", -1)):
        xb = sorted([s * (SHELL_X + GAP), s * (SHELL_X + GAP + BAR)])
        xa = sorted([s * SHELL_X, s * (SHELL_X + GAP + BAR)])
        P[f"bar_{nm}"] = ([xb[0], -HW / 2, HC - OPEN / 2 - BAR], [xb[1], HW / 2, HC + OPEN / 2 + BAR])
        P[f"top_{nm}"] = ([xa[0], -HW / 2, HC + OPEN / 2], [xa[1], HW / 2, HC + OPEN / 2 + BAR])
        P[f"bot_{nm}"] = ([xa[0], -HW / 2, HC - OPEN / 2 - BAR], [xa[1], HW / 2, HC - OPEN / 2])
    return {k: (np.array(a), np.array(b)) for k, (a, b) in P.items()}


PARTS = pod_parts()
TIPS = ("fixed_tip", "moving_tip", "left_tip", "right_tip")


def rot(rx, ry, rz):
    cx, sx, cy, sy, cz, sz = np.cos(rx), np.sin(rx), np.cos(ry), np.sin(ry), np.cos(rz), np.sin(rz)
    Rx = np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]])
    Ry = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])
    Rz = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def wrist_in_pod(s, y, back, dz=0.0):
    """계획기와 같은 식: Pod(원점, yaw 0) 기준 손목 (p, R)"""
    return G.wrist_target(np.array([0.0, 0.0, dz]), 0.0, s, y, back)


def clearance(a, b, hi=0.05):
    """두 OBB 사이 거리 (겹치면 음수 근사: 겹침 깊이 탐색 생략, -1e-3). SAT margin 이분 탐색"""
    if G.obb_overlap(a, b, 0.0):
        return -1e-3
    lo_, hi_ = 0.0, hi
    if not G.obb_overlap(a, b, hi_):
        return hi_
    for _ in range(18):
        m = (lo_ + hi_) / 2
        if G.obb_overlap(a, b, m):
            hi_ = m
        else:
            lo_ = m
    return lo_


def pen_depth(a, b, step=0.0005, lim=0.03):
    """겹친 상자를 b 의 -x/+x ... 로 밀어 떨어뜨리는 최소 거리 대신: a 를 Pod x 축으로 옮겨 볼 때 필요한 거리 (밀림 추정)"""
    for k in range(int(lim / step) + 1):
        d = k * step
        for sg in (1, -1):
            c = a[0] + sg * d * np.array([1.0, 0, 0])
            if not G.obb_overlap((c, a[1], a[2]), b, 0.0):
                return d
    return lim


def boxes_in_pod(E, s, y, back, q):
    """그리퍼 상자들을 진짜 Pod 좌표 OBB 로: 진짜 Pod 기준 손목 = E @ (추정 Pod 기준 손목)"""
    p, R = wrist_in_pod(s, y, back)
    Re, te = E
    pw, Rw = Re @ p + te, Re @ R
    return {n: G.box_to_obb(a, b, Rw, pw) for n, (a, b) in G.gripper_boxes(q).items()}


def evaluate(e, s, n_ins=12, n_grip=6):
    """e = (dx, dy, dz, roll, pitch, yaw) [m, rad] 추정 오차 -> 결과 dict"""
    E = (rot(*e[3:]), np.asarray(e[:3], float))
    parts = {k: G.box_to_obb(a, b) for k, (a, b) in PARTS.items()}
    out = {"ins_min": 1.0, "ins_hit": "", "grip_hit": "", "push": 0.0}
    for t in np.linspace(0, 1, n_ins):                       # 넣기: 물러난 곳 -> 넣은 곳
        bx = boxes_in_pod(E, s, G.Y_INSERT, (1 - t) * G.BACK_REF, G.Q_INSERT)
        for bn, ob in bx.items():
            for pn, op in parts.items():
                c = clearance(ob, op)
                if c < out["ins_min"]:
                    out["ins_min"], out["ins_min_pair"] = c, f"{bn}-{pn}"
                if c < 0 and not out["ins_hit"]:
                    out["ins_hit"] = f"{bn}-{pn} @{t:.2f}"
    for t in np.linspace(0, 1, n_grip)[1:]:                  # 오므리며 옆으로 (몸체에 닿는 손가락 끝은 정상)
        y = G.Y_INSERT + t * (G.Y_GRIP - G.Y_INSERT)
        q = G.Q_INSERT + t * (G.Q_SQUEEZE - G.Q_INSERT)
        bx = boxes_in_pod(E, s, y, 0.0, q)
        for bn, ob in bx.items():
            for pn, op in parts.items():
                if pn == "body" and bn in TIPS:
                    if t == 1.0 and G.obb_overlap(ob, op, 0.0):
                        out["push"] = max(out["push"], pen_depth(ob, op) - 0.002 * (bn != "fixed_tip"))
                    continue
                if G.obb_overlap(ob, op, 0.0) and not out["grip_hit"]:
                    out["grip_hit"] = f"{bn}-{pn} @{t:.2f}"
    # 잡은 뒤 운반 자세 오차: 옆(x)은 고정 손가락에 붙어 사라짐, 나머지(y, z, 각도)는 남음
    res_t = np.array([0.0, e[1], e[2]])
    res_r = np.array(e[3:])
    out["carry_mm"] = 1000 * (np.linalg.norm(res_t) + 0.2 * np.linalg.norm(res_r))
    out["ok"] = not out["ins_hit"] and not out["grip_hit"]
    return out


AXES = ["x", "y", "z", "roll", "pitch", "yaw"]
VALS_T = [0, 1, 2, 3, 5, 7, 10, 15]          # mm (±)
VALS_R = [0, 0.5, 1, 2, 3, 5, 7]             # ° (±)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--random", type=int, default=2000, help="복합 오차 무작위 시험 수")
    ap.add_argument("--rand-t", type=float, default=3.0, help="복합: 위치 오차 표준편차 mm")
    ap.add_argument("--rand-r", type=float, default=1.0, help="복합: 각도 오차 표준편차 °")
    a = ap.parse_args()
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    G.BACK_REF = 0.19                           # 계획기 BACK (controllers/rack_shelf_controller.py)
    rows, summary = [], {"insert_mode": G.INSERT_MODE, "camera": G.CAMERA,
                         "fixed_clear_mm": G.FIXED_CLEAR * 1000, "moving_clear_mm": G.MOVING_CLEAR * 1000}
    for s in (1, -1):
        for i, ax in enumerate(AXES):
            vals = VALS_T if i < 3 else VALS_R
            lim = {}
            for sg in (1, -1):
                ok_upto = 0.0
                for v in vals:
                    e = np.zeros(6)
                    e[i] = sg * (v / 1000 if i < 3 else np.radians(v))
                    r = evaluate(e, s)
                    rows.append(dict(s=s, axis=ax, value=sg * v, ok=r["ok"], ins_min_mm=round(1000 * r["ins_min"], 2),
                                     ins_min_pair=r.get("ins_min_pair", ""), ins_hit=r["ins_hit"], grip_hit=r["grip_hit"],
                                     push_mm=round(1000 * r["push"], 2), carry_mm=round(r["carry_mm"], 2)))
                    if r["ok"]:
                        ok_upto = v
                    else:
                        break
                lim["+" if sg > 0 else "-"] = ok_upto
            summary[f"s{s:+d}_{ax}"] = lim
            print(f"s={s:+d} {ax:5s} 견딤 + {lim['+']} / - {lim['-']} {'mm' if i < 3 else '°'}", flush=True)
    with open(out / "축별.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    rng = np.random.default_rng(0)
    rr = []
    for k in range(a.random):
        e = np.r_[rng.normal(0, a.rand_t / 1000, 3), np.radians(rng.normal(0, a.rand_r, 3))]
        s = 1 if k % 2 == 0 else -1
        r = evaluate(e, s, n_ins=8, n_grip=4)
        rr.append((r["ok"], r["carry_mm"], r["push"] * 1000))
    ok = np.array([x[0] for x in rr])
    carry = np.array([x[1] for x in rr])
    summary["random"] = dict(n=a.random, sd_t_mm=a.rand_t, sd_r_deg=a.rand_r, success=float(ok.mean()),
                             carry_p95_mm=float(np.percentile(carry, 95)), carry_over_4mm=float((carry > 4).mean()))
    print(f"복합 무작위 (위치 σ {a.rand_t} mm, 각도 σ {a.rand_r}°): 넣기 · 오므리기 성공 {ok.mean() * 100:.1f} %, "
          f"운반 자세 오차 P95 {np.percentile(carry, 95):.1f} mm, 4 mm 넘음 {(carry > 4).mean() * 100:.1f} %", flush=True)
    json.dump(summary, open(out / "요약.json", "w"), ensure_ascii=False, indent=1)


if __name__ == "__main__":
    main()
