"""주행 중 장비 · 벽에 닿았는지 찾기 (2026-12-16): 명령 속도는 그대로인데 실제 속도가 0.05 s 사이에 뚝 떨어진 순간
   python3 tools/contact_scan.py runs/fleet/이름 [더...]
지도(integration/fleet/nav_map_dual.json) 상자와 차체 발자국의 가장 좁았던 틈도 같이 냄"""
import glob
import json
import sys
from pathlib import Path

import numpy as np

SEMI = Path(__file__).resolve().parents[1]
FP = np.array([[0.587, 0.37], [0.587, -0.37], [-1.192, -0.37], [-1.192, 0.37]])
BOX = [b for b in json.loads((SEMI / "integration/fleet/nav_map_dual.json").read_text())["boxes"] if b["max"][2] > 0.05 and b["min"][2] < 1.4]


def gap(P, b):
    x0, y0, x1, y1 = b["min"][0], b["min"][1], b["max"][0], b["max"][1]
    R = np.array([[x0, y0], [x1, y0], [x1, y1], [x0, y1]])
    if any(x0 <= p[0] <= x1 and y0 <= p[1] <= y1 for p in P):
        return 0.0

    def pt(p, q, r):
        t = np.clip(np.dot(p - q, r - q) / max(np.dot(r - q, r - q), 1e-12), 0, 1)
        return np.linalg.norm(p - (q + t * (r - q)))
    return min(min(pt(P[i], R[j], R[(j + 1) % 4]), pt(R[j], P[i], P[(i + 1) % 4])) for i in range(4) for j in range(4))


for O in sys.argv[1:]:
    for f in sorted(glob.glob(O + "/**/asset_physics.jsonl", recursive=True)):
        name = "amr_01" if "/peers/" not in f else f.split("/peers/")[1].split("/")[0]
        A = []
        for x in open(f):
            try:
                r = json.loads(x)
            except ValueError:
                continue
            if "velocity" in r and "shaped" in r and "yaw" in r:
                A.append((r["t"], r["position"][0], r["position"][1], r["yaw"], np.hypot(*r["shaped"][:2]), np.hypot(*r["velocity"][:2]),
                          np.degrees(np.arctan2(r["velocity"][1], r["velocity"][0]) - r["yaw"])))
        if len(A) < 10:
            continue
        A = np.array(A)
        acc = np.diff(A[:, 5]) / np.maximum(np.diff(A[:, 0]), 1e-6)
        hits, seen = [k for k in np.where(acc < -4.0)[0] if A[k, 4] > 0.3], []
        for k in hits:
            if not seen or A[k, 0] - A[seen[-1], 0] > 3:
                seen.append(k)
        best = (9.0, 0, "")
        for k in range(0, len(A), 4):
            if A[k, 5] < 0.2:                                # 달리는 중만 (도킹 · 정차는 자리에 붙는 것이 정상)
                continue
            c, s = np.cos(A[k, 3]), np.sin(A[k, 3])
            P = FP @ np.array([[c, s], [-s, c]]) + A[k, 1:3]
            for b in BOX:
                if b["min"][0] - 2 < A[k, 1] < b["max"][0] + 2 and b["min"][1] - 2 < A[k, 2] < b["max"][1] + 2:
                    g = gap(P, b)
                    if g < best[0]:
                        crab = (A[k, 6] + 180) % 360 - 180
                        best = (g, k, f"{b['name']} t={A[k, 0]:.1f}s ({A[k, 1]:.2f},{A[k, 2]:.2f}) 속도 {A[k, 5]:.2f}, 진행 방향과 차체 방향의 차 {crab:+.0f}°")
        print(f"{Path(O).name} {name}: 닿은 흔적 {len(seen)}번", "; ".join(f"t={A[k, 0]:.1f}s ({A[k, 1]:.2f},{A[k, 2]:.2f}) {A[k, 5]:.2f}->{A[k + 1, 5]:.2f}" for k in seen),
              f"| 달리는 중 지도 상자와 가장 좁은 틈 {best[0]:.2f} m: {best[2]}")
