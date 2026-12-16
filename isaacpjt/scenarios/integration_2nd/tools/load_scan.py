"""세 대 적재 접근 구간 요약 (2026-12-16): 로봇별 도킹 끝 시각, 접근점 2.5 m 안에서 제자리 회전한 각도 · 거의 서 있던 시간, 로봇끼리 가장 좁은 틈
   python3 tools/load_scan.py runs/fleet/cut_이름 [더...]"""
import glob
import json
import sys
from pathlib import Path

import numpy as np

FP = np.array([[0.587, 0.37], [0.587, -0.37], [-1.192, -0.37], [-1.192, 0.37]])


def poly(x, y, th):
    c, s = np.cos(th), np.sin(th)
    return FP @ np.array([[c, s], [-s, c]]) + [x, y]


def pgap(A, B):
    def pt(p, q, r):
        t = np.clip(np.dot(p - q, r - q) / max(np.dot(r - q, r - q), 1e-12), 0, 1)
        return np.linalg.norm(p - (q + t * (r - q)))
    return min(min(pt(A[i], B[j], B[(j + 1) % 4]), pt(B[j], A[i], A[(i + 1) % 4])) for i in range(4) for j in range(4))


for O in sys.argv[1:]:
    R = {}
    for f in sorted(glob.glob(O + "/**/asset_physics.jsonl", recursive=True)):
        name = "amr_01" if "/peers/" not in f else f.split("/peers/")[1].split("/")[0]
        A = []
        for x in open(f):
            try:
                r = json.loads(x)
            except ValueError:
                continue
            if "yaw" in r and "velocity" in r:
                A.append((r["t"], r["position"][0], r["position"][1], r["yaw"], np.hypot(*r["velocity"][:2])))
        if len(A) > 10:
            R[name] = np.array(A)
    print("==", Path(O).name)
    for f in sorted(glob.glob(O + "/**/state.jsonl", recursive=True)):
        name, T, prev, ap = None, {}, None, None
        for x in open(f):
            try:
                d = json.loads(x)
            except ValueError:
                continue
            name = d.get("robot_id") or name
            s = d.get("state")
            if s and s != prev:
                T.setdefault(s, d["stamp"])
                prev = s
        A = R.get(name)
        if A is None or name == "amr_04":
            continue
        end = T.get("WAIT_WORK_PERMIT", T.get("ARM_HOLD", A[-1, 0]))
        q = A[A[:, 0] <= T.get("DOCKING", end)]
        tgt = q[-1, 1:3]                                       # 도킹 시작 자리 = 접근점
        near = q[np.hypot(q[:, 1] - tgt[0], q[:, 2] - tgt[1]) < 2.5]
        dyaw = np.abs(np.diff(np.unwrap(near[:, 3])))
        still = near[:-1, 4] < 0.05
        print(f"  {name}: 도킹 시작 {T.get('DOCKING', -1):.1f} s, 도킹 끝 {T.get('WAIT_WORK_PERMIT', T.get('ARM_HOLD', -1)):.1f} s | 접근점 2.5 m 안: 머문 {len(near) * 0.05:.1f} s, "
              f"거의 선 채 {still.sum() * 0.05:.1f} s (그중 제자리 회전 {np.degrees(dyaw[still].sum()):.0f}°), 전체 회전 {np.degrees(dyaw.sum()):.0f}° | 끝 상태 {prev}")
    ns = sorted(n for n in R if n != "amr_04")
    for i in range(len(ns)):
        for j in range(i + 1, len(ns)):
            a, b = R[ns[i]], R[ns[j]]
            n = min(len(a), len(b))
            best = min((pgap(poly(*a[k, 1:4]), poly(*b[k, 1:4])), a[k, 0]) for k in range(0, n, 5))
            print(f"  {ns[i]}-{ns[j]} 가장 좁은 틈 {best[0]:.2f} m (t={best[1]:.0f} s)")
