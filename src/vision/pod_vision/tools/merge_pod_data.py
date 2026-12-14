"""Pod 데이터 여러 개를 하나로 (사진 · 깊이 · 마스크는 링크, meta 는 파일 이름 앞에 접두어)

    python3 tools/merge_pod_data.py --out data/pod_robot_v2 data/pod_robot:a data/pod_robot2:b
세트 이름이 같은 것끼리 합침 (train / val / test / test_unseen). 그 뒤 tools/pod_convert.py --data 합친 폴더
"""
import argparse
import json
import os
from pathlib import Path


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("srcs", nargs="+", help="폴더:접두어")
    a = ap.parse_args()
    out = Path(a.out).resolve()
    (out / "meta").mkdir(parents=True, exist_ok=True)
    rows = {}
    for sp in a.srcs:
        src, pre = sp.rsplit(":", 1)
        src = Path(src).resolve()
        for m in sorted((src / "meta").glob("*.jsonl")):
            s = m.stem
            for line in open(m):
                r = json.loads(line)
                old = r["file"]
                r["file"], r["source"] = f"{pre}_{old}", src.name
                for d, ext in (("images", ".jpg"), ("depth", ".npy"), ("masks", ".png")):
                    f = src / d / s / f"{old}{ext}"
                    if f.exists():
                        t = out / d / s / f"{r['file']}{ext}"
                        t.parent.mkdir(parents=True, exist_ok=True)
                        if not t.exists():
                            os.symlink(f, t)
                rows.setdefault(s, []).append(r)
    for s, rr in rows.items():
        with open(out / "meta" / f"{s}.jsonl", "w") as f:
            for r in rr:
                f.write(json.dumps(r, ensure_ascii=False) + "\n")
        print(s, len(rr))
    for f in ("keypoints.json",):
        src0 = Path(a.srcs[0].rsplit(":", 1)[0]) / f
        if src0.exists():
            (out / f).write_text(src0.read_text())


if __name__ == "__main__":
    main()
