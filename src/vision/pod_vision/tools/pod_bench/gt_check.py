"""점검: 정답 키포인트(+ 잡음)로 PnP -> 정답 6D 와 맞는지. 라벨 · K · 좌표계가 맞는지 확인 + 픽셀 잡음이 6D 오차로 얼마나 커지는지"""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
from common import load, pnp, pose_err, summary  # noqa: E402

data, split = sys.argv[1], sys.argv[2] if len(sys.argv) > 2 else "train"
rows = load(data, split)
rng = np.random.default_rng(0)
for px in (0.0, 1.0, 2.0, 4.0):
    errs = []
    for r in rows:
        k = np.array(r["kps"])
        uv = k[:, :2] + rng.normal(0, px, (len(k), 2))
        T = pnp(uv, k[:, 2] == 2, r["K"])
        errs.append(None if T is None else pose_err(T, r["T_cam_pod"]))
    print(f"{split} 키포인트 잡음 {px} px:", summary(errs, len(rows)))
