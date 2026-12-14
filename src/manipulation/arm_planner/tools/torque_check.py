"""계획 검증: 정적(중력) 관절 토크 + 가반하중 (Isaac 없이)

    python3 tools/torque_check.py 입력.pkl 계획.pkl [--foup-kg 5]

가정 (모두 실측 아님, 결과 해석할 때 같이 볼 것)
- UR16e 링크 질량 · 무게중심: UR 공개 DH 동역학 값 (기억에 의존한 값 -> 공식 문서로 다시 확인 필요)
- 관절 토크 한계: UR10e/16e 계열 330, 330, 150, 56, 56, 56 Nm (확인 필요)
- 그리퍼 고정부 4.553 kg (팀 robot.usda 가정, 무게중심 gripper_fixed 좌표 (0, -0.034, 0.148)), 가동부 0.67 kg, 어댑터 0.45 kg
- FOUP 5 kg (사용자 기준, 팀 가정 3.62). --foup-kg 로 바꿔 봄
- 정적 + 가감속: 링크 · 공구 · FOUP 를 무게중심 점 질량으로 보고 뉴턴-오일러 (자기 회전 관성은 빠짐)
"""
import argparse
import pickle
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
sys.argv, _argv = sys.argv[:1], sys.argv
import plan_sweep as PS  # noqa: E402
sys.argv = _argv
from common import fabmover2 as G  # noqa: E402
from controllers.rack_shelf_controller import minjerk, sample  # noqa: E402

from common.arm_load import (ADAPTER_M, GRIP_M, TAU_MAX, joint_loads, mass_points)  # noqa: E402,F401


def torques(ik, q, foup_kg, carried):
    return joint_loads(*mass_points(ik, q, foup_kg, carried))[0]


def replay(PF, dt=1 / 60):
    """컨트롤러 forward 와 같은 시간 진행: 구간마다 최소 저크 -> [(t, q, grip, 구간 이름)]"""
    out, t0 = [], 0.0
    for sg in PF["segments"]:
        n = max(2, int(round(sg.T / dt)) + 1)
        for k in range(n):
            u = k / (n - 1)
            x = minjerk(u) * (len(sg.qs) - 1)
            out.append((t0 + u * sg.T, sample(sg.qs, x), float(np.interp(x, np.arange(len(sg.grips)), sg.grips)), sg.label))
        t0 += sg.T
    return out


def dynamic_profile(ik, PF, foup_kg, dt=1 / 60):
    """재생 시간대로 정적 + 가감속 토크 · 반력. 반환: {구간: (최대 τ 6, 최대 F 6, 정적 τ 6)}"""
    mid = (G.Q_INSERT + G.Q_SQUEEZE) / 2
    R = replay(PF, dt)
    P = [mass_points(ik, q, foup_kg, gq > mid) for _, q, gq, _ in R]
    res = {}
    for i in range(1, len(R) - 1):
        pts, frames = P[i]
        if len(P[i - 1][0]) != len(pts) or len(P[i + 1][0]) != len(pts):
            continue                                            # 잡기 · 놓기 순간(점 개수 바뀜)은 건너뜀
        h1, h2 = R[i][0] - R[i - 1][0], R[i + 1][0] - R[i][0]
        if h1 <= 1e-6 or h2 <= 1e-6:
            continue
        acc = [2 * ((P[i + 1][0][k][1] - c) / h2 - (c - P[i - 1][0][k][1]) / h1) / (h1 + h2) for k, (_, c, _) in enumerate(pts)]
        td, fd = joint_loads(pts, frames, acc)
        ts, _ = joint_loads(pts, frames)
        lab = R[i][3]
        a0 = res.get(lab, (np.zeros(6), np.zeros(6), np.zeros(6)))
        res[lab] = (np.maximum(a0[0], td), np.maximum(a0[1], fd), np.maximum(a0[2], ts))
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("dump")
    ap.add_argument("plans", nargs="+")
    ap.add_argument("--foup-kg", type=float, default=5.0)
    ap.add_argument("--csv", default="", help="구간별 토크 · 반력 표 저장")
    a = ap.parse_args()
    D = pickle.load(open(a.dump, "rb"))
    mid = (G.Q_INSERT + G.Q_SQUEEZE) / 2
    for pf in a.plans:
        PF = pickle.load(open(pf, "rb"))
        base, *_ = PS.move_robot(D, PF.get("dx", 0), PF.get("dy", 0), PF.get("dyaw", 0))
        ik = PS.make_ik(D, base)
        prof = dynamic_profile(ik, PF, a.foup_kg)
        worst, where, fmax, smax = np.zeros(6), [""] * 6, np.zeros(6), np.zeros(6)
        for lab, (td, fd, ts) in prof.items():
            fmax, smax = np.maximum(fmax, fd), np.maximum(smax, ts)
            for j in range(6):
                if td[j] > worst[j]:
                    worst[j], where[j] = td[j], lab
        r = worst / TAU_MAX
        print(f"== {Path(pf).name} (FOUP {a.foup_kg} kg)  정적+가감속 토크, 관절 반력")
        for j in range(6):
            print(f"   관절{j + 1}: 토크 최대 {worst[j]:6.1f} Nm (정적만 {smax[j]:6.1f}) / 한계 {TAU_MAX[j]:.0f} = {r[j] * 100:4.0f} %"
                  f"  반력 최대 {fmax[j]:5.0f} N  ('{where[j]}')")
        if a.csv:
            import csv
            with open(a.csv, "w", newline="") as f:
                w = csv.writer(f)
                w.writerow(["구간"] + [f"토크{j + 1}_Nm" for j in range(6)] + [f"정적{j + 1}_Nm" for j in range(6)] + [f"반력{j + 1}_N" for j in range(6)])
                for lab, (td, fd, ts) in prof.items():
                    w.writerow([lab] + [f"{v:.1f}" for v in td] + [f"{v:.1f}" for v in ts] + [f"{v:.0f}" for v in fd])
        payload = GRIP_M + ADAPTER_M + a.foup_kg
        print(f"   공구+FOUP {payload:.2f} kg (UR16e 정격 16 kg 의 {payload / 16 * 100:.0f} %, 무게중심 거리 감액은 따로 확인)")


if __name__ == "__main__":
    main()
