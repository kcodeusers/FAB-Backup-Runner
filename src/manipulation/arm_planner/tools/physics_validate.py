"""물리 검증 반복: plan_sweep.py --save-plans 로 저장한 계획들을 Isaac 물리에서 하나씩 재생하고 판정을 모음

    python3 tools/physics_validate.py 계획폴더 --out 결과.csv [--limit 20] [--record-fail 폴더]
    각 계획: fabmover_rack_main.py --headless --plan-file ... --robot-x/y/dyaw --jobs  (계획한 정차 자세 그대로)
    결과 csv: 파일, 정차 오차, 작업, 판정, 위치 오차 최대, 문제 건수, 첫 문제
"""
import argparse
import csv
import pickle
import re
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "isaac"))
PY = Path.home() / "isaacsim/python.sh"
X0, Y0 = 5.05, 8.8


EXTRA = []        # main 에 그대로 넘길 인자 (예: --rack-shift 0.12)


def run(pf, logdir, record=None, timeout=3600):
    import types
    for m in ("isaacsim", "isaacsim.core", "isaacsim.core.api", "isaacsim.core.api.controllers"):
        sys.modules.setdefault(m, types.ModuleType(m))
    if not hasattr(sys.modules["isaacsim.core.api.controllers"], "BaseController"):
        sys.modules["isaacsim.core.api.controllers"].BaseController = object
    P = pickle.load(open(pf, "rb"))
    import numpy as np
    jobs = ",".join(f"{s}:{d}" for s, d in P["jobs"])
    log = Path(logdir) / (Path(pf).stem + ".log")
    cmd = [str(PY), str(ROOT / "isaac/fabmover_rack_main.py"), "--headless", "--plan-file", str(pf),
           "--robot-x", f"{X0 + P['dx']:.5f}", "--robot-y", f"{Y0 + P['dy']:.5f}", "--robot-dyaw", f"{np.degrees(P['dyaw']):.4f}",
           "--jobs", jobs, "--log", str(log)] + EXTRA
    if record:
        cmd += ["--record", record]
    t0 = time.time()
    try:
        subprocess.run(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=timeout, cwd=ROOT)
    except subprocess.TimeoutExpired:
        pass
    txt = log.read_text() if log.exists() else ""
    verdict = "통과" if "판정: 통과" in txt else ("실패" if "판정: 실패" in txt else "끝 못 봄")
    errs = [float(x) for x in re.findall(r"위치 오차 x ([+-][\d.]+)", txt)]
    probs = [l for l in txt.splitlines() if "!!" in l]
    return dict(file=Path(pf).name, dx=P["dx"], dy=P["dy"], dyaw=float(np.degrees(P["dyaw"])), jobs=jobs, T=P["total_T"],
                verdict=verdict, n_prob=len(probs), first=(probs[0][:160] if probs else ""), sec=time.time() - t0,
                final=" | ".join(l[5:] for l in txt.splitlines() if "->" in l and "위치 오차" in l))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("plans")
    ap.add_argument("--out", default="physics.csv")
    ap.add_argument("--limit", type=int, default=0)
    ap.add_argument("--logdir", default="")
    ap.add_argument("--follow", action="store_true", help="plan_sweep 이 아직 계획 중이면 새 계획 파일을 기다렸다가 계속 검증")
    ap.add_argument("--until", default="", help="이 시각(HH:MM)이 지나면 새 검증을 시작하지 않음")
    ap.add_argument("--rack-shift", type=float, default=0.0, help="계획을 만든 랙 배치와 같게 (main --rack-shift)")
    a = ap.parse_args()
    if a.rack_shift:
        EXTRA[:] = ["--rack-shift", str(a.rack_shift)]
    files = sorted(Path(a.plans).glob("plan_*.pkl"))
    if a.limit:
        files = files[:a.limit]
    logdir = Path(a.logdir or Path(a.out).with_suffix(""))
    logdir.mkdir(parents=True, exist_ok=True)
    n_ok = 0
    with open(a.out, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["i", "file", "dx", "dy", "dyaw", "jobs", "T", "판정", "문제", "첫 문제", "놓인 결과", "sec"])
        done, i = set(), 0
        while True:
            if a.until and time.strftime("%H:%M") >= a.until and time.strftime("%H:%M") < "12:00":
                print(f"[PHYS] {a.until} 지나 멈춤", flush=True)
                break
            todo = [p for p in sorted(Path(a.plans).glob("plan_*.pkl")) if p not in done]
            if not todo:
                running = subprocess.run(["pgrep", "-f", "tools/plan_sweep.py"], capture_output=True).stdout.strip()
                if a.follow and running:
                    time.sleep(30)
                    continue
                break
            pf = todo[0]
            done.add(pf)
            if (logdir / (pf.stem + ".log")).exists():      # 이미 (다른 검증기가) 돌린 것
                continue
            try:                                    # 선점: 같은 logdir 을 쓰는 다른 검증기와 겹치지 않게
                open(logdir / (pf.stem + ".claim"), "x").close()
            except FileExistsError:
                continue
            r = run(pf, logdir)
            n_ok += r["verdict"] == "통과"
            w.writerow([i + 1, r["file"], f"{r['dx']:+.3f}", f"{r['dy']:+.3f}", f"{r['dyaw']:+.2f}", r["jobs"], f"{r['T']:.1f}",
                        r["verdict"], r["n_prob"], r["first"], r["final"], f"{r['sec']:.0f}"])
            f.flush()
            i += 1
            print(f"[{i}] {r['verdict']} {r['file']} d=({r['dx']:+.3f},{r['dy']:+.3f},{r['dyaw']:+.1f}°) "
                  f"T={r['T']:.0f}s 문제 {r['n_prob']} {r['first'][:100]}", flush=True)
    print(f"[PHYS] 통과 {n_ok}/{i}", flush=True)


if __name__ == "__main__":
    main()
