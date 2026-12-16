"""메카넘 병진(옆·대각) 주행 모드 — 오프라인 비교용 (FBR_HOLO=1).

기존 fbr_nav 판단(경로 · 교통 양보 · 보호 정지 · 지역 회피 · 도킹 상태 기계)은 그대로 먼저 돌리고,
그 판단이 '가도 된다'일 때만 이동 명령을 차체 기준 (vx, vy, w) 로 바꾼다:
  - DRIVE    : 경로 위 앞쪽 점(lookahead) 쪽으로 차체 방향과 상관없이 직선 이동, 동시에 도착 방향(도킹 방향)으로 회전
  - APPROACH : 접근점으로 옆·대각 이동하면서 도킹 방향 맞춤 → 제자리 회전(ALIGN)이 거의 사라짐
안전: 지금 명령으로 멈출 때까지(정지 거리 + 여유) 몸 외곽이 지도·사람·다른 AMR 에 닿으면 병진을 쓰지 않고
기존(직진+회전) 명령으로 돌아간다. 교통 양보 · 보호 정지 · 막힘이면 기존 정지 명령 그대로.

속도 제한은 팀 메카넘 런타임과 같게: 병진 크기(vector_norm) ≤ v_max, 축마다 가속 robot.acc(FBR_AXIS_ACC=1 이면 0.3/√2), 회전 w_max · acc_w.
"""
from __future__ import annotations

import math
import os

import numpy as np

# dual 최종맵은 병진 혼합이 기본 (2026-12-15 최종 결정 B: 시드 1–6 × 30분 간격위반 0 · 운반 170→181). FBR_HOLO=0 으로 끔
ON = os.environ.get("FBR_HOLO", "1" if os.environ.get("FBR_MAP") == "dual" else "0") == "1"
LOOK = 1.0          # 경로 앞쪽 점 거리 m
V_LAT = float(os.environ.get("FBR_VLAT", "1.0"))   # 옆·대각(병진) 이동 최고 속도 — 직진은 robot.v_max (형님 12-15: 직진 1.5, 병진 1.0)
# 접근점 이만큼 안에서 도킹 방향으로 돌기 시작 (그 전엔 진행 방향 = 몸 방향, 통로에 몸을 길게).
# 12-16 형님: 장비 앞 제자리 회전(정렬 평균 6 s · 59°) 대신 오면서 미리 돌기 → 2 → 4 m. 회전 쓸림은 _safe 가 확인
TURN_NEAR = float(os.environ.get("FBR_TURN_NEAR", "4.0"))
TURN_WALL = 0.20    # 미리 돌기 구간에선 몸 둘레 이만큼만 비어도 병진 (OPEN_WALL 대신; 쓸림은 _safe)
AMR_GAP = 0.30      # 다른 AMR 과 몸 원 사이 여유 (지역 회피 amr_extra 와 같음)
PERSON_GAP = 0.20   # 사람 원과 여유 (STAND_PAD 0.2 와 같음)
OPEN_WALL = float(os.environ.get("FBR_HOLO_WALL", "0.35"))   # 병진은 몸 둘레가 이만큼 비었을 때만 (좁은 곳은 기존 직진+회전)
OPEN_AMR = float(os.environ.get("FBR_HOLO_AMR", "1.5"))      # 다른 AMR 이 이 거리 안이면 병진 안 씀 (교통 예측이 몸 방향 기준)


# ---- 사람 앞 옆으로 비키기 (실험, FBR_SIDESTEP=1, 기본 꺼짐) --------------------------------------------
# 근거 (tmp/REFERENCES.md):
#  - 같은 쪽으로 피하면 막힘 → 사람 옆 움직임의 반대쪽으로 (Nakao 외 IMECS 2010, Tamura·Asama)
#  - 일찍 한쪽을 정해 분명히 보여 주고 유지 (legible · proactive, arXiv 2404.03734) → COMMIT_S 동안 같은 쪽
#  - 사람 움직임을 그때그때 반대로 따라 하면 '서로 같은 쪽으로 엇갈림'(sidewalk salsa, arXiv 2508.21690)
#  - 멈추기보다 옆으로 비켜 지나가기가 안전감 · 매끄러움 평가가 좋음 (arXiv 2605.26710)
# 사람이 뒷걸음치면(로봇 쪽에서 멀어지면) 로봇은 물러나지 않고 옆으로 비킨 채 앞으로 지나간다.
PPL_R = float(os.environ.get("FBR_PPL_R", "3.0"))   # 사람 근처 감속 (navigator 와 같은 값)
PPL_V = float(os.environ.get("FBR_PPL_V", "0.5"))
# dual 기본 켬 (2026-12-16 형님 결정: 운반이 조금 줄어도 겹칠 때 서로 비켜 지나가는 게 낫다). 끄려면 FBR_SIDESTEP=0
SIDESTEP = os.environ.get("FBR_SIDESTEP", "1" if os.environ.get("FBR_MAP") == "dual" else "0") == "1"
SS_R = 2.5           # 이 거리 안 걷는 사람만
SS_COMMIT = 1.5      # 정한 쪽 유지 시간 s
SS_LAT = 0.7         # 속도 중 옆 성분 비율 (나머지는 앞으로)


def _sidestep(nav, t, pose, hd, movers):
    """비킬 옆 방향(세계 단위 벡터)과 사람, 없으면 None."""
    x, y = pose[0], pose[1]
    fx, fy = math.cos(hd), math.sin(hd)
    nxv, nyv = -fy, fx                                    # 진행 방향 왼쪽
    best = None
    for m in movers:
        if math.hypot(m.vx, m.vy) < 0.1:
            continue
        rx, ry = m.x - x, m.y - y
        d = math.hypot(rx, ry)
        ahead = rx * fx + ry * fy
        if d > SS_R or ahead < 0.2:
            continue
        lat = rx * nxv + ry * nyv                          # 사람이 경로 왼쪽(+) / 오른쪽(−)
        if abs(lat) > 1.6:                                 # 경로에서 충분히 떨어져 있음
            continue
        if best is None or d < best[0]:
            best = (d, m, lat)
    st = nav.__dict__.setdefault("_ss", {"side": 0, "until": -1.0})
    if best is None:
        if t > st["until"]:
            st["side"] = 0
        return None
    d, m, lat = best
    if st["side"] == 0 or t > st["until"]:
        vlat = m.vx * nxv + m.vy * nyv                     # 사람 옆 움직임 (+ 왼쪽으로)
        if abs(vlat) > 0.1:
            side = -1 if vlat > 0 else 1                   # 사람 옆 움직임의 반대쪽
        elif abs(lat) > 0.15:
            side = -1 if lat > 0 else 1                    # 사람이 없는 쪽
        else:
            side = -1                                      # 정면이면 오른쪽 (일찍 정해 유지)
        if side != st["side"]:
            nav.stats["sidestep_n"] = nav.stats.get("sidestep_n", 0) + 1
        st["side"] = side
    st["until"] = t + SS_COMMIT
    return (st["side"] * nxv, st["side"] * nyv)


VO_R = 3.0           # 이 거리 안 걷는 사람이 있으면 (어느 방향이든) 속도 선택
VO_T = 2.0           # 예측 시간 s
VO_GAP = 0.30        # 걷는 사람과 몸 원 사이 여유 (MOVER_PAD 0.3)


def _vo_vel(nav, t, pose, hd, sp, movers):
    """사람 속도 장애물(VO) 밖에서 목표 쪽으로 가장 빨리 가는 세계 속도. 앞 · 옆 · 뒤 어느 방향 사람이든.
    정한 옆쪽(왼/오)은 SS_COMMIT 동안 유지(sidewalk salsa 방지). 안전한 속도가 없으면 None (기존 판단에 맡김)."""
    x, y, th = pose
    ppl = [m for m in movers if math.hypot(m.vx, m.vy) >= 0.1 and math.hypot(m.x - x, m.y - y) < VO_R]
    st = nav.__dict__.setdefault("_ss", {"side": 0, "until": -1.0})
    if not ppl:
        return None
    lp = nav.lp
    tt = np.arange(1, int(VO_T / 0.2) + 1) * 0.2
    c0 = lp.circles_world(np.array(pose)) - np.array([x, y])          # 몸 원 (자세 고정 가정)
    best, bs = None, -1e9
    for da in (0, 20, -20, 40, -40, 60, -60, 90, -90):
        a = hd + math.radians(da)
        for k in (1.0, 0.7, 0.4):
            vx, vy = sp * k * math.cos(a), sp * k * math.sin(a)
            ok = True
            for m in ppl:
                rx = x + vx * tt[:, None] + c0[None, :, 0] - (m.x + m.vx * tt[:, None])
                ry = y + vy * tt[:, None] + c0[None, :, 1] - (m.y + m.vy * tt[:, None])
                if (np.hypot(rx, ry) - lp.cr - m.r < VO_GAP).any():
                    ok = False
                    break
            if not ok:
                continue
            side = 0 if da == 0 else (1 if da > 0 else -1)
            sc = sp * k * math.cos(math.radians(da)) - (0.3 if st["side"] and side and side != st["side"] and t < st["until"] else 0.0)
            if sc > bs:
                bs, best = sc, (vx, vy, side, da)
    if best is None:
        return None
    vx, vy, side, da = best
    if side and side != st["side"]:
        nav.stats["sidestep_n"] = nav.stats.get("sidestep_n", 0) + 1
    if side:
        st["side"], st["until"] = side, t + SS_COMMIT
    return vx, vy, da


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def _look_point(nav, pose):
    x, y = pose[0], pose[1]
    tgt = nav._target()
    pts = [p for p in (nav.plan or [])[1:]] + [tgt[:2]]
    for p in pts:
        if math.dist((x, y), p[:2]) >= LOOK:
            return p[:2]
    return tgt[:2]


def _safe(nav, pose, vx, vy, w, movers):
    """지금 (세계 vx, vy, w) 로 정지 거리만큼 갔을 때 몸이 닿는지."""
    sp = math.hypot(vx, vy)
    if sp < 0.03:
        return True
    a = nav.robot.acc
    T = sp / max(a, 1e-3) * 0.5 + 0.4                   # 정지까지(평균 속도 절반) + 지연
    n = max(3, int(T / 0.1))
    tt = (np.arange(n) + 1) * 0.1
    x, y, th = pose
    P = np.stack([x + vx * tt, y + vy * tt, th + w * tt], -1)
    lp = nav.lp
    R = lp.rect_world(P)
    dr = nav.cm.dist_at(R[..., 0], R[..., 1]).min(axis=1)
    d0 = float(nav.cm.dist_at(*lp.rect_world(np.array(pose)).T).min())
    if dr.min() < 0.05 and dr.min() < d0 - 0.005:
        return False
    C = lp.circles_world(P)
    for m in movers:
        mx, my = m.x + m.vx * tt[:, None], m.y + m.vy * tt[:, None]
        if (np.hypot(C[..., 0] - mx, C[..., 1] - my) - lp.cr - m.r < PERSON_GAP * 0.5).any():
            return False
    if nav.traffic:
        tr = nav.traffic
        for o in tr.others_now_all(nav.name):                  # 서 있는 차 (지금 자리)
            oc = lp.circles_world(np.array(o))
            dd = np.linalg.norm(C[:, :, None, :] - oc[None, None, :, :], axis=-1) - 2 * lp.cr
            if (dd < AMR_GAP).any():
                return False
        for o in tr.others_pred(nav.name):                     # 움직이는 차 (같은 시각 예측 자세)
            idx = np.minimum(len(o) - 1, np.round(tt / tr.dt).astype(int))
            oc = lp.circles_world(np.asarray(o)[idx])           # (n, 6, 2)
            dd = np.linalg.norm(C[:, :, None, :] - oc[:, None, :, :], axis=-1) - 2 * lp.cr
            if (dd < AMR_GAP).any():
                return False
    return True


def _now_gap(lp, pose, oc):
    c0 = lp.circles_world(np.array(pose))
    return float((np.linalg.norm(c0[:, None, :] - oc[None, :, :], axis=-1) - 2 * lp.cr).min())


DG_R = 2.5          # 이 거리 안 걷는 사람과 겹칠 때만
DG_GAP = 0.30       # 사람 몸 원과 여유 (MOVER_PAD)
DG_T = 2.0          # 예측 s


def _conflict(lp, pose, vx, vy, ppl, gap):
    """몸 방향 고정(w=0)으로 (vx, vy) 로 DG_T 동안 갈 때 사람(등속)과 gap 안으로 들어가면 True."""
    tt = np.arange(1, int(DG_T / 0.2) + 1) * 0.2
    x, y = pose[0], pose[1]
    c0 = lp.circles_world(np.array(pose)) - np.array([x, y])
    for m in ppl:
        rx = x + vx * tt[:, None] + c0[None, :, 0] - (m.x + m.vx * tt[:, None])
        ry = y + vy * tt[:, None] + c0[None, :, 1] - (m.y + m.vy * tt[:, None])
        if (np.hypot(rx, ry) - lp.cr - m.r < gap).any():
            return True
    return False


def _dodge(nav, t, pose, v, w, dt):
    """작업자가 어느 방향에서 오든, 경로와 겹치면 멈추지 않고 사람 움직임 반대쪽 옆으로 병진해 지나간다 (FBR_SIDESTEP=1).
    - 몸 방향은 그대로(w=0) 두고 옆 · 대각으로만 → 예측이 정확 (1차 VO 의 회전 오차 문제 해결)
    - 옆쪽은 사람 옆 움직임의 반대, 사람이 뒷걸음 · 정지에 가까우면 사람이 없는 쪽. SS_COMMIT 동안 유지
    - 사람과 0.3 m, 벽 · AMR 은 _safe 로 확인. 안전한 속도가 없으면 None (기존 판단: 감속 · 정지)
    반환: (차체 vx, w) 또는 None"""
    info = nav.info or {}
    if nav.state != "DRIVE" or getattr(nav, "holding", False) or info.get("yield"):
        return None
    x, y, th = pose
    ppl = [m for m in nav.movers() if math.hypot(m.vx, m.vy) >= 0.1 and math.hypot(m.x - x, m.y - y) < DG_R]
    if not ppl:
        return None
    px, py = _look_point(nav, pose)
    hd = math.atan2(py - y, px - x)
    sp = min(PPL_V, nav.robot.v_max)
    lp = nav.lp
    fx, fy = math.cos(hd), math.sin(hd)
    if not _conflict(lp, pose, sp * fx, sp * fy, ppl, DG_GAP):
        return None                                        # 그대로 가도 안 겹침 → 기존 판단
    st = nav.__dict__.setdefault("_ss", {"side": 0, "until": -1.0})
    if st["side"] == 0 or t > st["until"]:
        m = min(ppl, key=lambda m: math.hypot(m.x - x, m.y - y))
        nxv, nyv = -fy, fx
        vlat = m.vx * nxv + m.vy * nyv
        lat = (m.x - x) * nxv + (m.y - y) * nyv
        side = (-1 if vlat > 0 else 1) if abs(vlat) > 0.1 else (-1 if lat > 0 else 1)
        if side != st["side"]:
            nav.stats["sidestep_n"] = nav.stats.get("sidestep_n", 0) + 1
        st["side"] = side
    best = None
    for side in (st["side"], -st["side"]):
        for da in (30, 45, 60, 90):
            for k in (1.0, 0.7, 0.4):
                a_ = hd + side * math.radians(da)
                vx, vy = sp * k * math.cos(a_), sp * k * math.sin(a_)
                if _conflict(lp, pose, vx, vy, ppl, DG_GAP):
                    continue
                sc = sp * k * math.cos(math.radians(da)) - (0.2 if side != st["side"] else 0.0)
                if best is None or sc > best[0]:
                    best = (sc, vx, vy, side)
        if best is not None and best[3] == st["side"]:
            break
    if best is None:
        return None
    _, wx, wy = best[:3]
    if best[3] != st["side"]:
        st["side"] = best[3]
        nav.stats["sidestep_n"] = nav.stats.get("sidestep_n", 0) + 1
    st["until"] = t + SS_COMMIT
    a = nav.robot.acc
    vy0 = getattr(nav, "vy", 0.0)
    c, s_ = math.cos(th), math.sin(th)
    bx, by = c * wx + s_ * wy, -s_ * wx + c * wy
    nvx = v + max(-a * dt, min(a * dt, bx - v))
    nvy = vy0 + max(-a * dt, min(a * dt, by - vy0))
    nw = w - math.copysign(min(abs(w), nav.robot.acc_w * dt), w)      # 회전은 멈춤 쪽으로
    gx, gy = c * nvx - s_ * nvy, s_ * nvx + c * nvy
    if _conflict(lp, pose, gx, gy, ppl, DG_GAP * 0.5) or not _safe(nav, pose, gx, gy, nw, nav.movers()):
        return None
    nav.vy = nvy
    if t - nav.__dict__.get("_dodge_last_t", -9.0) > 1.0:
        print(f"[AMR비킴] t={t:.1f} {nav.name} {'왼쪽' if st['side'] > 0 else '오른쪽'}으로 ({x:.1f},{y:.1f})", flush=True)
    nav._dodge_last_t = t
    nav.stats["sidestep_s"] = nav.stats.get("sidestep_s", 0.0) + dt
    return (nvx, nw)


YIELD_ASIDE = os.environ.get("FBR_YIELD_ASIDE", "1") == "1"
YA_V = 0.3          # 양보하며 비켜설 때 병진 속도
YA_CLEAR = AMR_GAP + 0.25   # 상대 예측 궤적과 이만큼 떨어지면 멈춰 기다림
YA_FREE = AMR_GAP + 0.2     # 비켜서는 동안 모든 AMR 과 이 간격 유지 (원 근사 보정 여유 포함)
YA_MAX_S = 4.0              # 한 번 양보에 비켜서기 최대 시간


def _ya_gap(nav, P):
    """자세들 P (n,3) 에서 다른 AMR 전부(지금 자리 · 같은 시각 예측)와의 최소 원 간격."""
    lp, tr = nav.lp, nav.traffic
    C = lp.circles_world(P)                                     # (n,k,2)
    g = 9.0
    for o in tr.others_now_all(nav.name):
        oc = lp.circles_world(np.array(o))
        g = min(g, float((np.linalg.norm(C[:, :, None, :] - oc[None, None], axis=-1) - 2 * lp.cr).min()))
    n = len(P)
    for o in tr.others_pred(nav.name):
        o = np.asarray(o)
        idx = np.minimum(len(o) - 1, np.round((np.arange(n) + 1) * 0.1 / tr.dt).astype(int))
        oc = lp.circles_world(o[idx])
        g = min(g, float((np.linalg.norm(C[:, :, None, :] - oc[:, None], axis=-1) - 2 * lp.cr).min()))
    return g


def _yield_aside(nav, t, pose, v, w, dt):
    """AMR끼리: 양보하는 쪽이 그 자리에 서 있지 않고, 우선 AMR 이 지나갈 길에서 옆으로 병진해 비켜선다 (FBR_SIDESTEP).
    보수적으로: 지금 모든 AMR 과 YA_FREE 이상 떨어져 있을 때만, 1.5 s 굴려 봐도 YA_FREE 유지 · 벽 여유 · 상대 길에서 멀어질 때만,
    한 번에 YA_MAX_S 까지. 몸 방향 고정."""
    tr = nav.traffic
    if not YIELD_ASIDE or tr is None or not getattr(nav, "holding", False) or nav.state != "DRIVE":
        nav._ya_t0 = None
        return None
    hi = tr.yield_to.get(nav.name)
    if hi is None or hi not in tr.pred:
        return None
    t0 = nav.__dict__.get("_ya_t0")
    if t0 is None:
        nav._ya_t0 = t0 = t
    if t - t0 > YA_MAX_S:
        return None
    lp = nav.lp
    hp = np.asarray(tr.pred[hi])
    oc = lp.circles_world(hp)
    def path_gap(P):
        c0 = lp.circles_world(np.array(P))
        return float((np.linalg.norm(c0[None, :, None, :] - oc[:, None, :, :], axis=-1) - 2 * lp.cr).min())
    g0 = path_gap(pose)
    if g0 >= YA_CLEAR:
        return None
    if _ya_gap(nav, np.array([pose])) < YA_FREE:                 # 이미 가까우면 움직이지 않음 (보호 정지에 맡김)
        return None
    d = np.linalg.norm(lp.circles_world(np.array(pose))[None, :, None, :] - oc[:, None, :, :], axis=-1)
    q = hp[int(np.unravel_index(np.argmin(d), d.shape)[0])]
    x, y, th = pose
    ax, ay = x - q[0], y - q[1]
    L = math.hypot(ax, ay)
    if L < 1e-3:
        return None
    a = nav.robot.acc
    vy0 = getattr(nav, "vy", 0.0)
    c, s_ = math.cos(th), math.sin(th)
    tt = (np.arange(15) + 1) * 0.1
    for da in (0, 30, -30, 60, -60):
        ang = math.atan2(ay, ax) + math.radians(da)
        wx, wy = YA_V * math.cos(ang), YA_V * math.sin(ang)
        P = np.stack([x + wx * tt, y + wy * tt, np.full_like(tt, th)], -1)
        if float(nav.cm.dist_at(*lp.rect_world(P).reshape(-1, 2).T).min()) < 0.15:
            continue
        if _ya_gap(nav, P) < YA_FREE:
            continue
        if path_gap(P[-1]) < g0 + 0.1:                         # 상대 길에서 실제로 멀어져야
            continue
        bx, by = c * wx + s_ * wy, -s_ * wx + c * wy
        nvx = v + max(-a * dt, min(a * dt, bx - v))
        nvy = vy0 + max(-a * dt, min(a * dt, by - vy0))
        nw = w - math.copysign(min(abs(w), nav.robot.acc_w * dt), w)
        gx, gy = c * nvx - s_ * nvy, s_ * nvx + c * nvy
        if not _safe(nav, pose, gx, gy, nw, nav.movers()):
            continue
        nav.vy = nvy
        if t - nav.__dict__.get("_ya_last_t", -9.0) > 1.0:
            print(f"[AMR양보비킴] t={t:.1f} {nav.name} ← {hi} ({x:.1f},{y:.1f}) 길까지 {g0:.2f}", flush=True)
            nav.stats["yield_aside_n"] = nav.stats.get("yield_aside_n", 0) + 1
        nav._ya_last_t = t
        nav.stats["yield_aside_s"] = nav.stats.get("yield_aside_s", 0.0) + dt
        return (nvx, nw)
    return None


def apply(nav, t, pose, v, w, out, dt):
    """nav.step 결과 out=(v, w) 를 병진 명령으로 바꿀 수 있으면 바꾼다. nav.vy(차체 옆 속도)를 갱신하고 (vx, w) 반환."""
    vy = getattr(nav, "vy", 0.0)
    a = nav.robot.acc                     # 축당 가속 (FBR_AXIS_ACC=1 이면 robot_model 이 팀 런타임처럼 0.3/√2 로 둠)
    info = nav.info or {}
    ok_state = nav.state in ("DRIVE", "APPROACH") and not getattr(nav, "holding", False) \
        and not info.get("estop") and not info.get("blocked") and not info.get("yield") \
        and not str(getattr(nav, "_why", "")).startswith(("직진막힘", "회전막힘", "보호정지", "guard"))
    x, y, th = pose
    if ok_state and nav.state == "APPROACH" and nav.goal is not None and abs(vy) < 0.02 \
            and math.dist((x, y), nav._target()[:2]) < 0.10:
        # 접근점에 이미 섰고 남은 건 제자리 회전뿐: 병진 쪽(최단 방향)과 기존 쪽(회전 쓸림이 안전한 방향)이
        # 번갈아 반대로 돌며 제자리에서 수십 초 흔들리던 문제(dual B 시드 2, s2 접근점 90 s) → 회전은 기존 판단에 맡김
        nav.stats["holo_rot_base_s"] = nav.stats.get("holo_rot_base_s", 0.0) + dt
        ok_state = False
    if SIDESTEP and not info.get("estop"):
        r_ = _yield_aside(nav, t, pose, v, w, dt)
        if r_ is not None:
            return r_
        r_ = _dodge(nav, t, pose, v, w, dt)
        if r_ is not None:
            return r_
    if SIDESTEP and nav.state == "DRIVE":                 # 진단: 걷는 사람이 앞에 있을 때 병진이 왜 안 되나
        if any(math.hypot(m.vx, m.vy) >= 0.1 and math.hypot(m.x - x, m.y - y) < SS_R for m in nav.movers()):
            why = "ok" if ok_state else ("estop" if info.get("estop") else "blocked" if info.get("blocked") else
                                         "yield" if info.get("yield") else "hold" if getattr(nav, "holding", False) else
                                         str(getattr(nav, "_why", ""))[:6])
            d_ = nav.stats.setdefault("ss_gate_s", {})
            d_[why] = round(d_.get(why, 0.0) + dt, 2)
    if ok_state:
        lp = nav.lp
        clr = float(nav.cm.dist_at(*lp.rect_world(np.array(pose)).T).min())
        near_amr = 9.0
        if nav.traffic:
            for o in nav.traffic.others_now_all(nav.name):
                near_amr = min(near_amr, _now_gap(lp, pose, lp.circles_world(np.array(o))))
        near_goal = nav.state == "DRIVE" and math.dist((x, y), nav._target()[:2]) < TURN_NEAR
        ok_state = (clr > OPEN_WALL or nav.state == "APPROACH" or (near_goal and clr > TURN_WALL)) and near_amr > OPEN_AMR
        if not ok_state:
            nav.stats["holo_gate_s"] = nav.stats.get("holo_gate_s", 0.0) + dt
    if ok_state:
        tgt = nav._target()
        dist = math.dist((x, y), tgt[:2])
        if nav.state == "APPROACH":
            px, py = tgt[:2]
            cap = min(0.3, math.sqrt(2 * a * dist) + 0.02)
        else:
            px, py = _look_point(nav, pose)
            cap = max(0.25, min(nav.robot.v_max, math.sqrt(2 * a * max(dist - 0.05, 0.0)) + 0.05))
        movers = nav.movers()
        if any(math.hypot(m.x - x, m.y - y) < PPL_R for m in movers):
            cap = min(cap, PPL_V)
        hd = math.atan2(py - y, px - x)
        dd = math.dist((x, y), (px, py))
        sp = cap if dd > 0.02 else 0.0
        side = None
        vo = None                                           # (1차 VO 는 탈락 — 아래 _dodge 가 대신)
        gyaw = nav.goal[2] if nav.goal is not None else th
        # 멀리서는 몸을 진행 방향으로(통로에 길게, 앞 카메라가 앞을 봄), 접근점 TURN_NEAR 안에서 도킹 방향으로 돌면서 들어감
        want = gyaw if (nav.state == "APPROACH" or dist < TURN_NEAR) else hd
        err = wrap(want - th)
        wt = max(-nav.robot.w_max, min(nav.robot.w_max, 1.2 * err))
        # 세계 → 차체 목표 속도
        c, s = math.cos(th), math.sin(th)
        wx, wy = sp * math.cos(hd), sp * math.sin(hd)
        if vo is not None:                                  # 사람 VO 밖 속도 (방향이 바뀌었으면 비킴)
            wx, wy = vo[0], vo[1]
            side = vo[2] if vo[2] != 0 else None
        bx, by = c * wx + s * wy, -s * wx + c * wy
        nvx = v + max(-a * dt, min(a * dt, bx - v))
        nvy = vy + max(-a * dt, min(a * dt, by - vy))
        n = math.hypot(nvx, nvy)
        vlim = nav.robot.v_max if abs(nvy) < 0.05 else min(nav.robot.v_max, V_LAT)   # 옆 성분이 있으면 병진 상한
        if n > vlim:
            k = max(vlim / n, 1.0 - a * dt / max(n, 1e-6))       # 직진→병진 넘어갈 때도 감속 한계 안에서 줄임
            nvx, nvy = nvx * k, nvy * k
        nw = w + max(-nav.robot.acc_w * dt, min(nav.robot.acc_w * dt, wt - w))
        gx, gy = c * nvx - s * nvy, s * nvx + c * nvy
        if _safe(nav, pose, gx, gy, nw, movers):
            nav.vy = nvy
            nav.stats["holo_s"] = nav.stats.get("holo_s", 0.0) + dt
            if side is not None:
                nav.stats["sidestep_s"] = nav.stats.get("sidestep_s", 0.0) + dt
            if nav.state == "APPROACH" and dist < 0.06 and abs(err) < math.radians(3):
                nav.state = "ALIGN"
            return (nvx, nw)
        nav.stats["holo_fallback_s"] = nav.stats.get("holo_fallback_s", 0.0) + dt
    # 기존 명령으로: 옆 속도는 축 가속으로 0 까지 줄임 (안전 정지면 더 빨리)
    dec = nav.robot.e_stop_dec if info.get("estop") or info.get("blocked") else a
    nav.vy = vy - math.copysign(min(abs(vy), dec * dt), vy)
    return out
