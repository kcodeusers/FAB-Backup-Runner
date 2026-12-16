"""같은 모양 · 같은 간격의 옆 선반 계획을 옮겨 쓰기 (2026-12-16). 다시 계산 안 함, 좌표(평행 이동) · 이름만 바꿈

    python3 tools/clone_shelf_plans.py E2 E3 [--dir runs/stations_dual_home] [--dry]
    python3 tools/clone_shelf_plans.py E2_B E3_B

왜: s5(E3) · d2(E3_B) 는 장면에 Pod 가 없어 계획 생성기(tools/shelf_col_stations.py: 놓인 Pod 기준)가 3칸만 만들었다 (각 5칸, 합 10칸 없음).
    동쪽 벽 선반 E0~E4 는 간격 2.1 m 로 나란하고 모양이 같으며, E2 는 E3 처럼 양옆이 선반이라 주변 조건도 같다.
    팔 궤적(관절값)은 차체 기준이라 그대로 쓴다 (tools/mirror_stations.py 와 같은 원리, 여기는 회전 없이 이동만).
기존 대상 파일은 지우지 않고 <dir>/_replaced_<대상>_<날짜>/ 로 옮겨 둔다.
"""
import argparse
import dataclasses
import json
import os
import pickle
import re
import shutil
import sys
import time
from pathlib import Path

import numpy as np

SEMI = Path(__file__).resolve().parents[1]
os.environ.setdefault("FAB_INSERT", "center")
sys.path[:0] = [str(SEMI / "tools"), str(SEMI / "isaac")]
import plan_sweep  # noqa: E402,F401  (pickle 안의 Segment 클래스)

ap = argparse.ArgumentParser()
ap.add_argument("old")
ap.add_argument("new")
ap.add_argument("--dir", default="runs/stations_dual_home")
ap.add_argument("--dry", action="store_true")
a = ap.parse_args()
D = SEMI / a.dir
PT = json.loads((SEMI / "docs/maps/fab_practice_dual_plain_points.json").read_text())
SH = {s["name"]: s for s in PT["shelves"]}
shift = np.array([*np.subtract(SH[a.new]["center"], SH[a.old]["center"]), 0.0])
pat = re.compile(rf"(?<![A-Za-z0-9]){re.escape(a.old)}(?=_(?:L\d|C\d)|[/ ]|$)")     # E2 는 바꾸되 E2_B 는 안 바꿈
print(f"{a.old} -> {a.new}: 이동 {shift[:2].tolist()} m, 폴더 {a.dir}")


def S(v):
    if isinstance(v, str):
        return pat.sub(a.new, v)
    if dataclasses.is_dataclass(v) and not isinstance(v, type):
        return dataclasses.replace(v, **{f.name: S(getattr(v, f.name)) for f in dataclasses.fields(v)})
    if isinstance(v, dict):
        return {S(k): S(x) for k, x in v.items()}
    if isinstance(v, list):
        return [S(x) for x in v]
    if isinstance(v, tuple):
        return tuple(S(x) for x in v)
    return v


def P(p):
    return np.asarray(p, float) + shift[:len(np.asarray(p))]


def inp(X):
    X = S(X)
    x, y, yaw = X["robot_pose"]
    X["robot_pose"] = (float(x + shift[0]), float(y + shift[1]), yaw)
    X["base"] = (P(X["base"][0]), X["base"][1])
    for k in ("slots", "foups"):
        X[k] = {n: (P(p), yw) for n, (p, yw) in X[k].items()}
    for k in ("obst", "arm_obst"):
        if k in X:
            X[k] = [(nm, (P(c), R, h)) for nm, (c, R, h) in X[k]]
    return X


def grid(G):
    return {k: [dict(c, pose=(P(c["pose"][0]), c["pose"][1])) for c in v] for k, v in S(G).items()}


def world_keys(v, path="", out=None):
    """그대로 옮기는 파일에 세계 좌표처럼 보이는 것이 숨어 있나 (이름에 pose · xyz · world · center 가 든 키)"""
    out = [] if out is None else out
    if isinstance(v, dict):
        for k, x in v.items():
            if isinstance(k, str) and re.search(r"pose|xyz|world|center|robot", k):
                out.append(f"{path}/{k}")
            world_keys(x, f"{path}/{k}", out)
    elif isinstance(v, (list, tuple)) and v and isinstance(v[0], (dict, list, tuple)):
        world_keys(v[0], path + "[0]", out)
    elif dataclasses.is_dataclass(v) and not isinstance(v, type):
        for f in dataclasses.fields(v):
            if re.search(r"pose|xyz|world|center", f.name):
                out.append(f"{path}.{f.name}")
    return out


src = sorted(f for f in D.iterdir() if re.match(rf"shelf_{re.escape(a.old)}_C\d", f.name) and not f.is_dir())
old_dst = sorted(f for f in D.iterdir() if re.match(rf"shelf_{re.escape(a.new)}_C\d", f.name) and not f.is_dir())
n, warn = dict(입력=0, 격자=0, 그대로=0, 글=0), {}
bak = D / f"_replaced_{a.new}_{time.strftime('%Y%m%d_%H%M%S')}"
if not a.dry and old_dst:
    bak.mkdir()
    for f in old_dst:
        shutil.move(str(f), str(bak / f.name))
    print(f"기존 {a.new} 파일 {len(old_dst)}개 -> {bak.relative_to(SEMI)}")
for f in src:
    o = D / pat.sub(a.new, f.name)
    if f.suffix == ".pkl":
        X = pickle.load(open(f, "rb"))
        if isinstance(X, dict) and "robot_pose" in X:
            X, kind = inp(X), "입력"
        elif isinstance(X, dict) and X and isinstance(next(iter(X.values())), list) and next(iter(X.values())) \
                and isinstance(next(iter(X.values()))[0], dict) and "pose" in next(iter(X.values()))[0]:
            X, kind = grid(X), "격자"
        else:
            w = world_keys(X)
            if w:
                warn.setdefault(re.sub(r"shelf_.*?_C\d", "", f.name), set()).update(x.split("/")[-1].split(".")[-1] for x in w)
            X, kind = S(X), "그대로"
        if not a.dry:
            pickle.dump(X, open(o, "wb"))
    else:
        kind = "글"
        if not a.dry:
            o.write_text(pat.sub(a.new, f.read_text()))
    n[kind] += 1
print(f"옮김: 계획 입력 {n['입력']} · 격자 {n['격자']} · 관절 궤적 등 {n['그대로']} · 로그/json {n['글']} (원본 {len(src)}개){' [시험만, 안 씀]' if a.dry else ''}")
for k, v in sorted(warn.items()):
    print(f"  확인 필요 - 그대로 옮긴 파일에 좌표처럼 보이는 키: *{k}: {sorted(v)}")
if not a.dry:
    scene = {s_["name"]: s_["xyz"] for s_ in SH[a.new]["slots"]}
    worst, cnt, names = 0.0, 0, set()
    for f in sorted(D.glob(f"shelf_{a.new}_C*.pkl")):
        X = pickle.load(open(f, "rb"))
        if isinstance(X, dict) and "robot_pose" in X:
            for nm, (p, _) in X["foups"].items():
                if nm in scene:
                    worst, cnt = max(worst, float(np.linalg.norm(np.asarray(p)[:2] - np.asarray(scene[nm])[:2]))), cnt + 1
                    names.add(nm)
    print(f"확인: Pod 자리 {cnt}개를 장면 좌표와 대조, 최대 차이 {worst * 1000:.1f} mm, 칸 {len(names)}/8 {sorted(x.split(a.new + '_')[1] for x in names)}")
