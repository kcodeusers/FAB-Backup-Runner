"""v3: 가운데 구역을 가로지를 때 통로(위 · 틈 · 아래)를 '예상 시간'으로 고른다 (dual 맵 기본 켬, FBR_CORR_TIME=0 이면 끔).

칸 단위 비용을 흔드는 대신(1차 시도 FBR_TIMECOST 탈락), 통로 단위로 결정한다.
  1) 평소 비용으로 경로 A 를 짠다. A 가 가운데 구역(x −10…−4)을 어느 통로로 지나는지 본다.
  2) 그 통로를 막아(+BLOCK) 다른 통로로 가는 경로 B 를 짠다.
  3) 두 경로의 예상 시간 T 를 비교한다.
       T = Σ 구간 길이 / 실측 속도(벽 여유별)                       ← 1단계: 실측 기반 칸 비용
         + 꺾임 각 / 회전 속도 × TURN_K
         + 정체 지연(초): 경로 위 다른 AMR (서 있음 · 양보 · 느림 · 마주 옴)  ← 2단계: 정체 = 예상 지연 초
         + 사람 지연(초): 경로 옆 서 있는 사람 · 걷는 사람 · 사람 흐름 띠     ← 3단계: 사람 구역 비용
  4) 지금 고른 통로가 있으면 새 쪽이 HYST_S(3 s) 넘게 빠를 때만 바꾼다. 통로에 들어가면 고정.  ← 4단계
속도 표 (2026-12-15 밤 실측, v2 시드 1–3 × 15분):
  - 벽 여유별 자유 주행 평균(tmp/tools_v3/v3/meas_*.json): <0.7 m 0.36, 0.7–1.3 m 0.55–0.69, 1.3–2.0 m 0.74–0.82 m/s.
  - 넓은 곳(>2 m)은 정차 접근 · 정렬 프레임이 섞여 평균이 낮게(0.25) 나와 쓰지 않고, 통로 통과 실측
    (아래 6 m 7.5 s = 0.8 m/s, 위 9.2 s = 0.65 m/s)을 쓴다.
"""
from __future__ import annotations

import math
import os

import numpy as np

from .planner import corridor_cost

# dual 맵은 기본 켬 (2026-12-16 형님 결정: v2 동작 그대로, 통로가 막힐 때만 다른 통로로). 끄려면 FBR_CORR_TIME=0
ON = os.environ.get("FBR_CORR_TIME", "1" if os.environ.get("FBR_MAP") == "dual" else "0") == "1"
HYST_S = float(os.environ.get("FBR_CORR_HYST", "3.0"))
TURN_K = float(os.environ.get("FBR_CORR_TURN_K", "0.5"))
BLOCK = 60.0
MAIN = ("위", "아래")                     # 고르는 두 통로 (틈12 · 틈8 은 좁고 작업대 옆이라 대안에서 뺌)

X0, X1 = -10.0, -4.0                     # 가운데 구역
BANDS = (("위", 14.5, 99.0), ("틈12", 11.3, 12.7), ("틈8", 7.4, 8.7), ("아래", -99.0, 5.0))

# 벽 여유 d (m) 구간별 실측 자유 주행 속도 (m/s). measure.py 결과로 채움.
SPEED = ((0.7, 0.36), (1.3, 0.62), (2.0, 0.78), (99.0, 0.8))

JAM_STOP_S = 6.0        # 경로 위에 서 있는 · 양보 중인 AMR (비켜 줄 때까지)
JAM_SLOW_S = 3.0        # 경로 위 느린(0.3 m/s 미만) AMR
ONCOMING_S = 4.0        # 넓은 곳에서 마주 오는 AMR
DEADLOCK_S = 30.0       # 좁은 곳(벽 여유 < r_soft)에 서 있거나 마주 오는 AMR: 비켜 지나갈 수 없어 교착 → 실측 약 35 s (Isaac 12-16 시드 4)
FOLLOW_S = 1.0          # 같은 방향 앞차
PERSON_STAND_S = 8.0    # 경로 옆 서 있는 사람 (STAND_PAD 0.2 m 지키며 기다림)
PERSON_MOVE_S = 2.0     # 경로 옆 걷는 사람
FLOW_S_PER_M = 1.0      # 사람 흐름 띠 안을 지나는 1 m 당


def band_of(path):
    if path is None or len(path) < 2:      # 빈 경로(시작 칸이 막힘 등) → 통로 판단 없음, 기존처럼 빈 계획 그대로
        return None
    ys = [p[1] for p in _sample(path) if X0 <= p[0] <= X1]
    if len(ys) < 5:
        return None
    xs = [p[0] for p in _sample(path) if X0 <= p[0] <= X1]
    if max(xs) - min(xs) < 3.0:            # 가로지르지 않음
        return None
    y = float(np.median(ys))
    for name, lo, hi in BANDS:
        if lo <= y <= hi:
            return name
    return None


def _sample(path, step=0.2):
    pts = np.asarray(path, float)[:, :2]
    out = [pts[0]]
    for a, b in zip(pts[:-1], pts[1:]):
        k = max(1, int(np.hypot(*(b - a)) / step))
        out += [a + (b - a) * (i / k) for i in range(1, k + 1)]
    return np.array(out)


def _speed(d):
    for lim, v in SPEED:
        if d < lim:
            return v
    return SPEED[-1][1]


def band_mask(g, name, pad=0.0):
    lo, hi = next((lo, hi) for n, lo, hi in BANDS if n == name)
    xs = g.x0 + (np.arange(g.nx) + 0.5) * g.res
    ys = g.y0 + (np.arange(g.ny) + 0.5) * g.res
    mx = (xs >= X0 + 1.0) & (xs <= X1 - 1.0)
    my = (ys >= lo - pad) & (ys <= hi + pad)
    return mx[:, None] & my[None, :]


def est_time(nav, path, pose):
    """경로 예상 시간 (초)과 내역."""
    if not path or len(path) < 2:
        return math.inf, {}
    gp = nav.gp
    S = _sample(path)
    d = gp.dist if gp.dist is not None else gp._coarse_dist()
    i, j = gp.g.idx(S[:, 0], S[:, 1])
    i = np.clip(i, 0, gp.g.nx - 1)
    j = np.clip(j, 0, gp.g.ny - 1)
    dd = d[i, j]
    seg = np.hypot(*np.diff(S, axis=0).T)
    move = float(sum(L / _speed(x) for L, x in zip(seg, dd[1:])))
    P = np.asarray(path, float)[:, :2]
    turn = 0.0
    for a, b, c in zip(P[:-2], P[1:-1], P[2:]):
        h1 = math.atan2(b[1] - a[1], b[0] - a[0])
        h2 = math.atan2(c[1] - b[1], c[0] - b[0])
        turn += abs((h2 - h1 + math.pi) % (2 * math.pi) - math.pi)
    w = max(getattr(nav.robot, "w_max", 0.7), 0.1)
    t_turn = TURN_K * turn / w
    jam = 0.0
    tr = nav.traffic
    if tr is not None:
        hd = S[min(len(S) - 1, 5)] - S[0]
        for n, s in tr.shared.items():
            if n == nav.name or s.state in ("IDLE", "WORK", "ARRIVED"):
                continue
            o = np.asarray(s.pose[:2], float)
            k = int(np.argmin(np.hypot(*(S - o).T)))
            if math.hypot(*(S[k] - o)) > 0.9 or k < 3:     # 경로에서 멀거나 바로 옆(교통 관리가 다룸)
                continue
            narrow = dd[k] < gp.r_soft
            if s.state == "YIELD" or abs(s.v) < 0.05:
                jam += DEADLOCK_S if narrow else JAM_STOP_S
            elif abs(s.v) < 0.3:
                jam += JAM_SLOW_S
            else:
                sp = s.plan[1] if s.plan and len(s.plan) > 1 else None
                if sp is not None:
                    od = np.asarray(sp[:2], float) - o
                    pd = S[min(len(S) - 1, k + 3)] - S[max(0, k - 3)]
                    if float(np.dot(od, pd)) < 0:
                        jam += DEADLOCK_S if narrow else ONCOMING_S
                    else:
                        jam += FOLLOW_S
        del hd
    ppl = 0.0
    for t in nav.standing_people():
        if np.min(np.hypot(S[:, 0] - t.x, S[:, 1] - t.y)) < 1.0 + nav.STAND_PAD:
            ppl += PERSON_STAND_S
    for t in nav.perception.tracks:
        if t.moving and np.min(np.hypot(S[:, 0] - t.x, S[:, 1] - t.y)) < 1.2:
            ppl += PERSON_MOVE_S
    if nav.flow:
        fp = np.array([(fx, fy) for _, fx, fy in nav.flow])
        near = np.array([np.min(np.hypot(fp[:, 0] - x, fp[:, 1] - y)) < 0.8 for x, y in S[1:]])
        ppl += FLOW_S_PER_M * float(seg[near].sum()) if near.any() else 0.0
    T = move + t_turn + jam + ppl
    return T, {"move": round(move, 1), "turn": round(t_turn, 1), "jam": round(jam, 1), "ppl": round(ppl, 1)}


def _path_avoid(gp, start, mask):
    """막은 통로를 시선 단축(벽만 봄)이 다시 가로지르지 않게 한 경로."""
    orig = gp._clear_line

    def clear(a, b, r):
        if not orig(a, b, r):
            return False
        n = max(2, int(math.dist(a, b) / gp.g.res))
        xs, ys = np.linspace(a[0], b[0], n), np.linspace(a[1], b[1], n)
        i, j = gp.g.idx(xs, ys)
        ok = gp.g.inside(i, j)
        return not mask[i[ok], j[ok]].any()
    gp._clear_line = clear
    try:
        return gp.path(start)
    finally:
        del gp._clear_line


def _save(gp):
    return gp.field, gp.filled, gp.free, gp.goal, gp.dist


def _restore(gp, st):
    gp.field, gp.filled, gp.free, gp.goal, gp.dist = st


def plan(nav, t, pose, target, extra):
    """통로 선택을 넣은 경로. nav.gp 의 비용장도 고른 경로 것으로 남긴다."""
    gp = nav.gp
    gp.plan_field(target[:2], extra)
    A = gp.path(pose[:2])
    if not A:                              # 빈 경로는 navigator 가 기존처럼 처리
        return A
    bA = band_of(A)
    st = nav.__dict__.setdefault("corr", {"choice": None, "target": None, "log": []})
    tkey = (round(float(target[0]), 1), round(float(target[1]), 1))
    if st["target"] != tkey:
        st["choice"], st["target"] = None, tkey
    if bA not in MAIN:                     # 가운데 틈(좁고 작업대 옆)은 고르지도 바꾸지도 않음
        return A
    # 이미 그 통로 안이면 고정 (흔들림 방지). 단 앞이 좁은 곳 교착(마주 오는 · 서 있는 AMR)이면 다시 고름
    if st["choice"] is not None and X0 <= pose[0] <= X1:
        lo, hi = next((lo, hi) for n, lo, hi in BANDS if n == st["choice"])
        if lo - 0.5 <= pose[1] <= hi + 0.5 and est_time(nav, A, pose)[1].get("jam", 0) < DEADLOCK_S:
            return A
    sA = _save(gp)
    other = MAIN[1 - MAIN.index(bA)]
    blk = BLOCK * sum(band_mask(gp.g, n, pad=0.3) for n, _, _ in BANDS if n != other)
    gp.plan_field(target[:2], blk if extra is None else extra + blk)
    B = _path_avoid(gp, pose[:2], blk > 0)
    bB = band_of(B)
    if bB != other:
        _restore(gp, sA)
        return A
    TA, iA = est_time(nav, A, pose)
    TB, iB = est_time(nav, B, pose)
    cur = st["choice"]
    pick = "A" if TA <= TB else "B"
    if cur == bA and pick == "B" and TB > TA - HYST_S:
        pick = "A"
    elif cur == bB and pick == "A" and TA > TB - HYST_S:
        pick = "B"
    elif cur is None or cur not in (bA, bB):
        # 처음 고를 때도 평소 경로(A)를 바꾸려면 HYST_S 넘게 빨라야
        if pick == "B" and TB > TA - HYST_S:
            pick = "A"
    chosen = bA if pick == "A" else bB
    s = nav.stats.setdefault("corr", {"decide": 0, "switch": 0, "by_band": {}, "jam_alt": 0})
    s["decide"] += 1
    if cur is not None and chosen != cur:
        s["switch"] += 1
    if chosen != cur and pick == "B" and (iA.get("jam", 0) + iA.get("ppl", 0)) > 0:
        s["jam_alt"] += 1                     # 평소 통로가 정체(AMR · 사람)라 다른 통로로
        k_ = f"{bA}정체→{chosen}"
        s[k_] = s.get(k_, 0) + 1
    if chosen != cur:
        s["by_band"][f"{bA}→{chosen}" if pick == "B" else chosen] = s["by_band"].get(
            f"{bA}→{chosen}" if pick == "B" else chosen, 0) + 1
        st["log"].append((round(t, 1), bA, round(TA, 1), iA, bB, round(TB, 1), iB, chosen))
        del st["log"][:-50]
    st["choice"] = chosen
    if pick == "A":
        _restore(gp, sA)
        return A
    return B


__all__ = ["ON", "plan", "est_time", "band_of", "corridor_cost"]
