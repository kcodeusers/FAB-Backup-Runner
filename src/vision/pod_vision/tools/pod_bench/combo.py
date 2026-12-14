"""2차 조합 실험 (CPU) — 이미 나온 AI 예측(키포인트)에 영상처리 단계를 더하거나 두 모델을 묶음

    .venv_vision/bin/python tools/pod_bench/combo.py --data data/pod_robot --out runs/bench_v2 --kp two_stage_yolo,yolo11s_pose,keypoint_rcnn
    B1  subpix_<kp>       : AI 키포인트 둘레에서 cornerSubPix 로 모서리를 다시 찾아 PnP (3 px 넘게 움직이면 원래 점)
    C1  subpix_<kp>+icp   : B1 자세 -> 깊이 ICP 다듬기 (가장 정밀하게 쌓은 조합)
    C2  ens_<a>+<b>       : 두 모델 키포인트 평균(둘 다 보인 점) -> PnP. 시간은 두 모델 합
    C3  cond_<kp>         : 평소엔 AI 만. PnP 재투영 오차 > 2 px 이거나 보인 점 < 6 일 때만 깊이 ICP (속도 · 정확도 같이)
    C4  fallback_<kp>     : C3 + AI 가 자세를 못 내면(Pod 가 덜 보임) 명목 자세에서 깊이 ICP 로 대신 (v2: 실패 대부분이 '자세 없음')
    결과 pred/<이름>_<split>.jsonl (bench 와 같은 형식) + report/조합.md · 조합.json
"""
import argparse
import json
import sys
import time
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import bench as B  # noqa: E402
from classical import icp_pose  # noqa: E402
from common import KP3D, load, pnp  # noqa: E402

SPLITS = ("test", "test_unseen")


def reproj(T, uv, ok, K):
    if T is None:
        return 1e9
    P = (np.asarray(T)[:3, :3] @ KP3D.T).T + np.asarray(T)[:3, 3]
    q = (np.asarray(K) @ P.T).T
    q = q[:, :2] / q[:, 2:]
    m = np.asarray(ok, bool)
    return float(np.linalg.norm(q[m] - np.asarray(uv)[m], axis=1).mean()) if m.any() else 1e9


def subpix(img, uv, ok):
    g = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    uv = np.asarray(uv, np.float32).copy()
    m = np.asarray(ok, bool) & (uv[:, 0] > 6) & (uv[:, 1] > 6) & (uv[:, 0] < g.shape[1] - 6) & (uv[:, 1] < g.shape[0] - 6)
    if not m.any():
        return uv
    c = uv[m].reshape(-1, 1, 2).copy()
    cv2.cornerSubPix(g, c, (4, 4), (-1, -1), (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.01))
    c = c.reshape(-1, 2)
    keep = np.linalg.norm(c - uv[m], axis=1) <= 3.0
    sub = uv[m]
    sub[keep] = c[keep]
    uv[m] = sub
    return uv


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--kp", required=True, help="키포인트 AI 이름들 (앞 두 개로 C2 앙상블)")
    a = ap.parse_args()
    data, out = Path(a.data).resolve(), Path(a.out).resolve()
    B.LOG = out / "bench.log"
    kps = [k for k in a.kp.split(",") if B.read_pred(out, k, "test") is not None]
    names = []
    for sp in SPLITS:
        P = {k: {p["file"]: p for p in B.read_pred(out, k, sp)} for k in kps}
        for k in kps:
            def b1(img, r, sp_, k=k):
                p = P[k][r["file"]]
                if not p.get("uv"):
                    return {"T": None, "ms_add": p["ms"]}
                uv = subpix(img, p["uv"], p["ok"])
                return {"T": pnp(uv, p["ok"], r["K"]), "ms_add": p["ms"]}

            def c1(img, r, sp_, k=k):
                p = P[k][r["file"]]
                if not p.get("uv"):
                    return {"T": None, "ms_add": p["ms"]}
                T0 = pnp(subpix(img, p["uv"], p["ok"]), p["ok"], r["K"])
                if T0 is None:
                    return {"T": None, "ms_add": p["ms"]}
                T = icp_pose(B.depth_of(data, sp_, r), r["K"], T0)
                return {"T": T if T is not None else T0, "ms_add": p["ms"]}

            def c3(img, r, sp_, k=k):
                p = P[k][r["file"]]
                if p.get("T") is None:
                    return {"T": None, "ms_add": p["ms"]}
                T0 = np.asarray(p["T"])
                if reproj(T0, p["uv"], p["ok"], r["K"]) <= 2.0 and sum(p["ok"]) >= 6:
                    return {"T": T0, "ms_add": p["ms"], "icp": False}
                T = icp_pose(B.depth_of(data, sp_, r), r["K"], T0)
                return {"T": T if T is not None else T0, "ms_add": p["ms"], "icp": True}
            def c4(img, r, sp_, k=k):
                """C3 + AI 자세가 없으면 명목(사전) 자세에서 깊이 ICP 로 대신"""
                p = P[k][r["file"]]
                if p.get("T") is None:
                    return {"T": icp_pose(B.depth_of(data, sp_, r), r["K"], B.prior_pose(r, sp_)), "ms_add": p["ms"], "icp": True}
                return c3(img, r, sp_, k)
            for nm, fn in ((f"subpix_{k}", b1), (f"subpix_{k}+icp", c1), (f"cond_{k}", c3), (f"fallback_{k}", c4)):
                B.run_predict(nm, data, out, fn, splits=(sp,))
                names.append(nm)
        if len(kps) >= 2:
            ka, kb = kps[:2]

            def c2(img, r, sp_):
                pa, pb = P[ka][r["file"]], P[kb][r["file"]]
                ms = pa["ms"] + pb["ms"]
                if not pa.get("uv") and not pb.get("uv"):
                    return {"T": None, "ms_add": ms}
                if not pa.get("uv") or not pb.get("uv"):
                    q = pa if pa.get("uv") else pb
                    return {"T": q.get("T"), "ms_add": ms}
                ua, ub = np.asarray(pa["uv"]), np.asarray(pb["uv"])
                oa, ob = np.asarray(pa["ok"], bool), np.asarray(pb["ok"], bool)
                uv = np.where((oa & ob)[:, None], (ua + ub) / 2, np.where(oa[:, None], ua, ub))
                return {"T": pnp(uv, oa | ob, r["K"]), "ms_add": ms}
            nm = f"ens_{ka}+{kb}"
            B.run_predict(nm, data, out, c2, splits=(sp,))
            names.append(nm)
    # ---- 표 ----
    res, L = {}, ["| 방법 | split | 성공률(Phase0) | 중앙 mm | P95 mm | P95 ° | 1장 ms |", "|---|---|---|---|---|---|---|"]
    for nm in kps + list(dict.fromkeys(names)):
        for sp in SPLITS:
            rows, pr = load(data, sp), B.read_pred(out, nm, sp)
            if pr is None:
                continue
            errs, ok, ms, _ = B.score(rows, pr)
            s = B.summarize(errs, ok, ms, len(rows))
            if nm.startswith(("cond_", "fallback_")):
                s["ICP 돈 비율"] = round(float(np.mean([p.get("icp", False) for p in pr])), 3)
            res[f"{nm}|{sp}"] = s
            L.append(f"| {nm} | {sp} | {s['성공률(Phase0)'] * 100:.1f} % | {s.get('중앙 mm', '-')} | {s.get('P95 mm', '-')} | "
                     f"{s.get('P95 °', '-')} | {s['1장 ms(중앙)']} |")
    (out / "report").mkdir(exist_ok=True)
    (out / "report/조합.json").write_text(json.dumps(res, ensure_ascii=False, indent=1))
    (out / "report/조합.md").write_text("# 2차 조합 실험 (CPU)\n\n" + "\n".join(L) + "\n")
    print("\n".join(L))


if __name__ == "__main__":
    main()
