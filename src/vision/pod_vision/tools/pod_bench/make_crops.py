"""투스테이지 2단계용 데이터: 정답 상자 둘레를 정사각형으로 잘라 640 으로 키운 사진 + 키포인트 (YOLO pose 형식)

    .venv_vision/bin/python tools/pod_bench/make_crops.py --data data/pod_robot
    1단계(상자 찾기)가 조금 틀려도 2단계가 버티도록, 상자 크기 x1.15~1.5 · 중심 ±10 % 로 흔들어 자름 (사진마다 2장)
    잘라내는 규칙은 crop_box() 하나로, 추론(stage2_pred)에서도 같은 함수(흔들기 없이 x1.3)를 씀
"""
import argparse
import shutil
from pathlib import Path

import cv2
import numpy as np

S = 640


def crop_box(box, w, h, scale=1.3, shift=(0.0, 0.0)):
    """상자 [x0,y0,x1,y1] -> 정사각형 자르기 (cx, cy, 한 변) — 사진 밖으로 나가도 됨(회색 채움)"""
    x0, y0, x1, y1 = box
    bw, bh = x1 - x0, y1 - y0
    side = max(bw, bh) * scale
    return (x0 + x1) / 2 + shift[0] * bw, (y0 + y1) / 2 + shift[1] * bh, max(side, 32)


def do_crop(img, c):
    """-> (S x S 사진, 원래 좌표로 되돌리는 (ox, oy, k): u = ox + u_c / k)"""
    cx, cy, side = c
    k = S / side
    M = np.array([[k, 0, S / 2 - k * cx], [0, k, S / 2 - k * cy]], np.float32)
    out = cv2.warpAffine(img, M, (S, S), flags=cv2.INTER_LINEAR, borderValue=(114, 114, 114))
    return out, (cx - S / 2 / k, cy - S / 2 / k, k)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", required=True)
    ap.add_argument("--per", type=int, default=2)
    a = ap.parse_args()
    src = Path(a.data) / "yolo"
    dst = Path(a.data) / "yolo_crop"
    rng = np.random.default_rng(0)
    for sp in ("train", "val", "test"):
        (dst / "images" / sp).mkdir(parents=True, exist_ok=True)
        (dst / "labels" / sp).mkdir(parents=True, exist_ok=True)
        n = 0
        for lf in sorted((src / "labels" / sp).glob("*.txt")):
            img = cv2.imread(str(src / "images" / sp / (lf.stem + ".jpg")))
            h, w = img.shape[:2]
            v = np.array(lf.read_text().split()[1:], float)
            bx = v[:4] * [w, h, w, h]
            box = [bx[0] - bx[2] / 2, bx[1] - bx[3] / 2, bx[0] + bx[2] / 2, bx[1] + bx[3] / 2]
            kp = v[4:].reshape(-1, 3) * [w, h, 1]
            for j in range(a.per if sp == "train" else 1):
                if sp == "train":
                    c = crop_box(box, w, h, rng.uniform(1.15, 1.5), rng.uniform(-0.1, 0.1, 2))
                else:
                    c = crop_box(box, w, h)
                im, (ox, oy, k) = do_crop(img, c)
                uv = (kp[:, :2] - [ox, oy]) * k
                vis = kp[:, 2].copy()
                vis[(uv[:, 0] < 0) | (uv[:, 0] >= S) | (uv[:, 1] < 0) | (uv[:, 1] >= S)] = 0
                uv[vis == 0] = 0
                b = np.clip((np.array(box) - [ox, oy, ox, oy]) * k, 0, S)
                lab = [0, (b[0] + b[2]) / 2 / S, (b[1] + b[3]) / 2 / S, (b[2] - b[0]) / S, (b[3] - b[1]) / S]
                for (u, vv), s in zip(uv, vis):
                    lab += [u / S, vv / S, int(s)]
                name = f"{lf.stem}_{j}"
                cv2.imwrite(str(dst / "images" / sp / f"{name}.jpg"), im, [cv2.IMWRITE_JPEG_QUALITY, 95])
                (dst / "labels" / sp / f"{name}.txt").write_text(" ".join(f"{x:.6f}" if isinstance(x, float) else str(x) for x in lab) + "\n")
                n += 1
        print(sp, n, flush=True)
    y = (src / "data.yaml").read_text().replace(str(src.resolve()), str(dst.resolve()))
    (dst / "data.yaml").write_text(y)
    print("끝", dst)


if __name__ == "__main__":
    main()
