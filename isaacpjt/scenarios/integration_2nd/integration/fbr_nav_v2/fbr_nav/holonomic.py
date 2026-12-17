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

from . import goal_brake as GB

# dual 최종맵은 병진 혼합이 기본 (2026-12-15 최종 결정 B: 시드 1–6 × 30분 간격위반 0 · 운반 170→181). FBR_HOLO=0 으로 끔
ON = os.environ.get("FBR_HOLO", "1" if os.environ.get("FBR_MAP") == "dual" else "0") == "1"
LOOK = 1.0          # 경로 앞쪽 점 거리 m
V_LAT = float(os.environ.get("FBR_VLAT", "1.0"))   # 옆·대각(병진) 이동 최고 속도 — 직진은 robot.v_max (형님 12-15: 직진 1.5, 병진 1.0)
# 접근점 이만큼 안에서 도킹 방향으로 돌기 시작 (그 전엔 진행 방향 = 몸 방향, 통로에 몸을 길게).
# 12-16 형님: 장비 앞 제자리 회전(정렬 평균 6 s · 59°) 대신 오면서 미리 돌기 → 2 → 4 m. 회전 쓸림은 _safe 가 확인
# semi_fab: 통합 실행은 FBR_HOLO_TURN_NEAR(먼저 봄)로 7 m 를 씀. 없으면 팀 이름 FBR_TURN_NEAR, 그것도 없으면 4.0
TURN_NEAR = float(os.environ.get("FBR_HOLO_TURN_NEAR") or os.environ.get("FBR_TURN_NEAR", "4.0"))
TURN_WALL = 0.20    # 미리 돌기 구간에선 몸 둘레 이만큼만 비어도 병진 (OPEN_WALL 대신; 쓸림은 _safe)
AMR_GAP = 0.30      # 다른 AMR 과 몸 원 사이 여유 (지역 회피 amr_extra 와 같음)
PERSON_GAP = 0.20   # 사람 원과 여유 (STAND_PAD 0.2 와 같음)
OPEN_WALL = float(os.environ.get("FBR_HOLO_WALL", "0.35"))   # 병진은 몸 둘레가 이만큼 비었을 때만 (좁은 곳은 기존 직진+회전)
OPEN_AMR = float(os.environ.get("FBR_HOLO_AMR", "1.5"))      # 다른 AMR 이 이 거리 안이면 병진 안 씀 (교통 예측이 몸 방향 기준)


# 가면서 미리 돌기 (semi_fab 2026-12-16, FAB_HOLO_PRETURN=1). 나란한 선반(간격 2.1 m)에 세 대가 가면 접근점에서 서서 180° 도는데,
# 옆 로봇이 OPEN_AMR(1.5 m) 안이라 병진이 꺼지고 기존 제자리 회전(ALIGN)으로 넘어가 서로의 회전 자리를 막음 (cut_l3_t2: 61 s 서서 439° 회전).
# -> (1) 접근점 TURN_NEAR 안에서 도킹 방향으로 돌되, PRE_DONE 앞에서 회전이 끝나도록 이동 속도를 맞춤
#    (2) 이미 도킹 방향으로 선 차는 회전 없이 미끄러지기만 하므로 옆 로봇이 OPEN_AMR_ALIGNED 까지 가까워도 병진 유지 (닿는지는 _safe 가 그대로 봄)
PRE_TURN = os.environ.get("FAB_HOLO_PRETURN", "0") == "1"
PRE_DONE = float(os.environ.get("FAB_HOLO_PRE_DONE", "2.5"))           # 접근점 이만큼 앞에서 회전을 끝냄 m
PRE_MINV = float(os.environ.get("FAB_HOLO_PRE_MINV", "0.5"))           # 미리 도는 동안 이동 속도 하한 m/s (stick_fix1 은 0.10 이어서 첫 로봇이 8 s 늦음)
ALIGNED = math.radians(float(os.environ.get("FAB_HOLO_ALIGNED_DEG", "12")))
OPEN_AMR_ALIGNED = float(os.environ.get("FAB_HOLO_AMR_ALIGNED", "0.45"))


# 옆 선반에 로봇이 선 자리로 들어가기 (semi_fab 2026-12-17, demo_1217_095515 amr_4 -> s2, 양옆 s1 · s3 에 로봇)
# 차체 회전 중심에서 뒤끝까지 1.19 m 라 제자리 회전은 지름 2.4 m 를 쓴다. 선반 간격은 2.1 m -> 양옆에 로봇이 서 있으면 그 사이에서는 못 돈다.
#  (1) CROWD_PRE: 목표 옆에 다른 로봇이 있으면 접근점 PRE_DONE(2.5 m) 앞에서 회전을 '끝내고' 들어간다 (속도 하한 PRE_MINV 를 0 으로 -> 필요하면 서서 돎)
#  (2) SPINOUT : 그래도 접근점 근처에 비뚤게 서서 못 돌면, 기다리지 않고 통로 쪽(목표 자세의 앞쪽)으로 옆걸음해 돌 자리가 나는 곳에서 돌고 다시 들어간다
CROWD_PRE = os.environ.get("FAB_HOLO_CROWD_PRE", "1") == "1"
CROWD_R = float(os.environ.get("FAB_HOLO_CROWD_R", "2.8"))             # 접근점에서 이 거리 안에 다른 로봇이 있으면 '옆에 로봇 있음'
SPINOUT = os.environ.get("FAB_HOLO_SPINOUT", "1") == "1"
SPIN_WAIT = float(os.environ.get("FAB_HOLO_SPIN_WAIT", "1.5"))         # 못 도는 채로 이만큼 서 있으면 물러남 s
SPIN_BACK = (0.8, 1.0, 1.3, 1.6, 2.0)                                  # 접근점에서 통로 쪽으로 물러날 거리 후보 m


def _crowded(nav):
    """목표 접근점 옆(CROWD_R 안)에 다른 로봇이 있나."""
    if not nav.traffic or nav.approach is None:
        return False
    ax_, ay_ = nav.approach[:2]
    return any(math.hypot(o[0] - ax_, o[1] - ay_) < CROWD_R for o in nav.traffic.others_now_all(nav.name))


def _spin_out(nav, t, pose, v, w, dt):
    """접근점 근처에서 도킹 방향으로 못 돌 때: 통로 쪽으로 옆걸음 -> 거기서 회전 -> (평소 흐름이) 방향 맞춘 채 다시 들어감.
    처리 중이면 (vx, w) 를, 아니면 None 을 돌려준다."""
    if not SPINOUT or nav.goal is None or nav.approach is None or nav.state not in ("DRIVE", "APPROACH"):
        nav._so = None
        nav._so_wait = 0.0
        return None
    x, y, th = pose
    gyaw = nav.goal[2]
    err = wrap(gyaw - th)
    vy = getattr(nav, "vy", 0.0)
    a = nav.robot.acc
    ax_, ay_ = nav.approach[:2]
    so = getattr(nav, "_so", None)
    if so is None:
        info = nav.info or {}
        still = math.hypot(v, vy) < 0.05 and abs(w) < 0.05
        if not (still and abs(err) > ALIGNED and math.dist((x, y), (ax_, ay_)) < 1.5 and not info.get("estop")
                and not info.get("yield") and t >= getattr(nav, "_so_until", -9.0)
                and _crowded(nav) and nav._sweep_hits(pose, err)):
            nav._so_wait = 0.0
            return None
        nav._so_wait = getattr(nav, "_so_wait", 0.0) + dt
        if nav._so_wait < SPIN_WAIT:
            return None
        nav._so_wait = 0.0
        pt = None
        for b in SPIN_BACK:
            px, py = ax_ + b * math.cos(gyaw), ay_ + b * math.sin(gyaw)
            if not nav._sweep_hits((px, py, th), err):
                pt = (px, py)
                break
        if pt is None:
            nav._so_until = t + 5.0
            return None
        so = nav._so = {"pt": pt, "t0": t, "phase": "out", "blk": 0.0}
        nav.stats["spin_out_n"] = nav.stats.get("spin_out_n", 0) + 1
        print(f"[물러나 돌기] t={t:.1f} {nav.name} ({x:.2f},{y:.2f},{math.degrees(th):.0f}) 여기서는 못 돎(옆 로봇) "
              f"-> ({pt[0]:.2f},{pt[1]:.2f}) 로 옆걸음해서 {math.degrees(err):+.0f} 도 돎", flush=True)
    if t - so["t0"] > 30.0 or so["blk"] > 6.0:
        print(f"[물러나 돌기] t={t:.1f} {nav.name} 그만둠 (단계 {so['phase']}, 막힘 {so['blk']:.1f} s)", flush=True)
        nav._so = None
        nav._so_until = t + 8.0
        return None
    nav.state = "DRIVE"                                   # 접근 단계의 제자리 회전 · 막힘 복구가 끼어들지 않게
    nav.stall_ref = (t, x, y, th)
    nav._brake_hold = True                                # 뒤의 직진 속도 올리기가 손대지 않게
    nav.stats["spin_out_s"] = nav.stats.get("spin_out_s", 0.0) + dt
    movers = nav.movers()
    c, s_ = math.cos(th), math.sin(th)

    def stop_lin():
        nav.vy = vy - math.copysign(min(abs(vy), a * dt), vy)
        return v - math.copysign(min(abs(v), a * dt), v)

    if so["phase"] == "out":
        px, py = so["pt"]
        d = math.dist((x, y), (px, py))
        if d < 0.08 or not nav._sweep_hits(pose, err):
            so["phase"] = "turn"
        else:
            sp = min(0.3, math.sqrt(2 * APPROACH_K * a * d) + 0.01)
            hd = math.atan2(py - y, px - x)
            wx, wy = sp * math.cos(hd), sp * math.sin(hd)
            bx, by = c * wx + s_ * wy, -s_ * wx + c * wy
            nvx = v + max(-a * dt, min(a * dt, bx - v))
            nvy = vy + max(-a * dt, min(a * dt, by - vy))
            nw = w - math.copysign(min(abs(w), nav.robot.acc_w * dt), w)
            gx, gy = c * nvx - s_ * nvy, s_ * nvx + c * nvy
            if _safe(nav, pose, gx, gy, nw, movers):
                nav.vy = nvy
                return (nvx, nw)
            so["blk"] += dt
            return (stop_lin(), nw)
    # turn: 멈춘 뒤 도킹 방향으로 제자리 회전
    nvx = stop_lin()
    wt = 0.0
    if math.hypot(v, vy) < 0.05:
        if abs(err) < ALIGNED * 0.6:
            if abs(w) < 0.1:
                print(f"[물러나 돌기] t={t:.1f} {nav.name} ({x:.2f},{y:.2f},{math.degrees(th):.0f}) 방향 맞춤, 다시 들어감 "
                      f"({t - so['t0']:.1f} s)", flush=True)
                nav._so = None
                nav.last_plan_t = -1e9
                return (nvx, w - math.copysign(min(abs(w), nav.robot.acc_w * dt), w))
        elif nav._sweep_hits(pose, err) or nav._sweep_hits_people(pose, err, movers):
            so["blk"] += dt
        else:
            wt = max(-nav.robot.w_max, min(nav.robot.w_max, 1.2 * err))
    return (nvx, w + max(-nav.robot.acc_w * dt, min(nav.robot.acc_w * dt, wt - w)))


TAIL_ON = os.environ.get("FAB_HOLO_TAIL", "0") == "1"
TAIL_GAP = float(os.environ.get("FAB_HOLO_TAIL_GAP", "0.20"))         # 돌면서 지날 때 장비와 남길 틈 m
TAIL_STEP = math.radians(float(os.environ.get("FAB_HOLO_TAIL_DEG", "35")))


# 접근점 10 cm 안에서 방향이 이미 거의 맞으면(NEAR_SLIDE_YAW 안) 병진으로 마저 붙임 (12-17 brake2: 방향 -89 도로 다 맞춘 채 9 cm 옆에 섰는데,
# 여기서 병진을 끄는 바람에 기존 판단이 '접근점 쪽으로 40 도 돌고 -> 직진 -> 다시 40 도 돌아옴'을 해서 8 s 를 씀). 방향이 많이 틀어졌을 때만 예전처럼 기존 판단에
NEAR_SLIDE = os.environ.get("FAB_HOLO_NEAR_SLIDE", "1") == "1"
AWAY_OK = os.environ.get("FAB_HOLO_AWAY_OK", "1") == "1"               # 서 있는 로봇에 이미 가까울 때, 멀어지는 움직임은 허용
W_PLAN = os.environ.get("FAB_HOLO_W_PLAN", "1") == "1"                  # 병진 중 회전: 남은 각도에 맞춰 미리 줄임
W_PLAN_K = float(os.environ.get("FAB_HOLO_W_PLAN_K", "1.0"))            # 계획 각감속 = K x 주행 쪽 각가속(0.12)
W_PLAN_LEAD = float(os.environ.get("FAB_HOLO_W_PLAN_LEAD", "0.3"))      # 명령이 늦게 걸리는 시간 s
NEAR_SLOW_D = float(os.environ.get("FAB_HOLO_NEAR_SLOW_D", "0.20"))     # 접근점 이 거리 안에서는 느린 비례 속도
NEAR_K = float(os.environ.get("FAB_HOLO_NEAR_K", "0.5"))                # 속도 = NEAR_K x 남은 거리
NEAR_SLIDE_YAW = math.radians(float(os.environ.get("FAB_HOLO_NEAR_SLIDE_DEG", "25")))
APPROACH_K = float(os.environ.get("FBR_HOLO_APPROACH_K", "0.35"))   # 접근 감속 계획 비율 (v2 원본 1.0)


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
                # 12-17 fast4_1 amr_02: s2 앞에서 꼬리가 s1 로봇 코 옆 0.16 m 에 끼었는데, 이미 AMR_GAP 안이라 멀어지는 옆걸음까지 막혀
                # 54 s 서 있었음 (옆 로봇도 나오지 못해 58 s). 벽과 같은 규칙: 지금보다 가까워지지 않는 움직임은 허용 (AWAY_OK)
                if not AWAY_OK:
                    return False
                d0 = float((np.linalg.norm(lp.circles_world(np.array(pose))[:, None, :] - oc[None, :, :], axis=-1) - 2 * lp.cr).min())
                if dd.min() < d0 - 0.005 or d0 >= AMR_GAP:
                    return False
        for o in tr.others_pred(nav.name):                     # 움직이는 차 (같은 시각 예측 자세)
            idx = np.minimum(len(o) - 1, np.round(tt / tr.dt).astype(int))
            oc = lp.circles_world(np.asarray(o)[idx])           # (n, 6, 2)
            dd = np.linalg.norm(C[:, :, None, :] - oc[:, None, :, :], axis=-1) - 2 * lp.cr
            if (dd < AMR_GAP).any():
                return False
    return True


# 멈추는 거리 지킴이 (semi_fab 2026-12-16, FAB_HOLO_BRAKE=1). video_spread amr_02: 장비 쪽으로 0.75 m/s 로 다가가다 틈 0.35 m 에서야
# 병진을 끄고 감속 명령을 냈지만, 로봇 런타임(에셋 runtime.limits: 가속 0.3 · 저크 0.3, 축당 /sqrt(2))은 그 명령을 평소 감속으로 다듬어
# 0.5 s 뒤에도 실제 0.93 m/s -> 장비에 받음. 주행 쪽 안전 검사는 '명령 속도'와 '바로 감속됨'을 가정함.
# -> 실제 속도(자세 변화로 잼)에서 런타임 한도대로 멈출 때까지의 차체 외곽을 그려 보고, 지도에 BRAKE_GAP 안으로 들어가면 지금부터 줄임
BRAKE_ON = os.environ.get("FAB_HOLO_BRAKE", "0") == "1"
BRAKE_GAP = float(os.environ.get("FAB_HOLO_BRAKE_GAP", "0.05"))     # 멈춘 자리에서 남길 틈 m (병진 모듈의 미리 보기 검사와 같은 5 cm)
BRAKE_J = float(os.environ.get("FAB_HOLO_BRAKE_JERK", str(0.3 / math.sqrt(2))))   # 런타임 축 저크 m/s3
BRAKE_LAG = float(os.environ.get("FAB_HOLO_BRAKE_LAG", "0.3"))      # 판단 -> 로봇 반응까지 s
BRAKE_TURN = os.environ.get("FAB_HOLO_BRAKE_TURN", "0") == "1"       # 줄이는 동안 회전을 허용할지 (기본: 안 돎)
BRAKE_MIN = 0.15                                                    # 이보다 느리면 간섭 안 함 (기어서 빠져나오기)


def _stop_path(sp, a, j, lag, step=0.1):
    """속도 sp 에서 (지연 lag 뒤) 저크 j 로 감속을 a 까지 올려 멈출 때까지 간 거리 열."""
    d, v, dec, out, t = 0.0, sp, 0.0, [], 0.0
    while v > 1e-3 and len(out) < 120:
        if t >= lag:
            dec = min(a, dec + j * step)
            v = max(0.0, v - dec * step)
        d += v * step
        t += step
        out.append(d)
    return np.array(out) if out else np.zeros(1)


def _brake_needed(nav, t, pose):
    """실제 속도로 지금 멈추기 시작해도 차체가 지도에 BRAKE_GAP 안으로 들어가는가. (필요 여부, 실제 속도, 가장 좁은 틈)"""
    x, y, th = pose
    prev = getattr(nav, "_brake_prev", None)
    nav._brake_prev = (t, x, y, th)
    if prev is None or not 1e-3 < t - prev[0] < 0.5:
        nav._brake_vel = (0.0, 0.0, 0.0)
        return False, 0.0, 9.0
    h = t - prev[0]
    ovx, ovy, ow = getattr(nav, "_brake_vel", (0.0, 0.0, 0.0))
    k = 0.5
    vx = ovx + k * ((x - prev[1]) / h - ovx)
    vy = ovy + k * ((y - prev[2]) / h - ovy)
    w = ow + k * (wrap(th - prev[3]) / h - ow)
    nav._brake_vel = (vx, vy, w)
    sp = math.hypot(vx, vy)
    if sp < BRAKE_MIN:
        return False, sp, 9.0
    D = _stop_path(sp, nav.robot.acc, BRAKE_J, BRAKE_LAG)
    tt = (np.arange(len(D)) + 1) * 0.1
    P = np.stack([x + vx / sp * D, y + vy / sp * D, th + w * np.minimum(tt, 1.0)], -1)
    lp = nav.lp
    dr = nav.cm.dist_at(*np.moveaxis(lp.rect_world(P), -1, 0)).min(axis=1)
    d0 = float(nav.cm.dist_at(*lp.rect_world(np.array(pose)).T).min())
    return bool(dr.min() < BRAKE_GAP and dr.min() < d0 - 0.005), sp, float(dr.min())


CURVE_ON = os.environ.get("FAB_HOLO_CURVE", "0") == "1"
CURVE_A = float(os.environ.get("FAB_HOLO_CURVE_A", "0.15"))         # 굽은 길에서 쓸 옆 가속 · 그 앞에서 줄일 감속 m/s2 (런타임 한도 0.21/축 보다 낮게: 저크 제한으로 늦게 따라옴)
CURVE_WIN = 0.75                                                     # 굽은 정도를 재는 길이 m (격자 경로의 잔 꺾임을 고르게)
CURVE_MIN = float(os.environ.get("FAB_HOLO_CURVE_MINV", "0.30"))


def _curve_cap(nav, pose, sp_act):
    """남은 경로의 굽은 곳을 그 속도로 돌 수 있게 미리 줄인 속도 한도.

    stick_tail_egress_r16 amr_03 (t=199~202 s): 0.95 m/s 로 가다 LST10_B 모서리를 도는 길을 못 따라가 0.76 m/s 로 받음.
    런타임 옆 가속 0.21 m/s2 로는 0.9 m/s 에서 도는 반지름이 3.9 m 인데 경로는 그보다 급하게 굽음. 직선으로 본 멈추는 거리 검사는
    진행 방향이 돌고 있어서 1.2 m 앞에서야 걸림 (멈추려면 2.8 m)."""
    pl = getattr(nav, "plan", None)
    if not pl or len(pl) < 4:
        return 9.0
    P = np.asarray(pl, float)[:, :2]
    k0 = int(np.argmin(np.hypot(P[:, 0] - pose[0], P[:, 1] - pose[1])))
    P = P[k0:]
    if len(P) < 4:
        return 9.0
    seg = np.hypot(*np.diff(P, axis=0).T)
    S = np.concatenate([[0.0], np.cumsum(seg)])
    if S[-1] < 2 * CURVE_WIN:
        return 9.0
    ss = np.arange(CURVE_WIN, min(S[-1] - CURVE_WIN, 8.0), 0.25)
    if len(ss) == 0:
        return 9.0

    def at(q):
        return np.stack([np.interp(q, S, P[:, 0]), np.interp(q, S, P[:, 1])], -1)

    A, B, C = at(ss - CURVE_WIN), at(ss), at(ss + CURVE_WIN)
    h1 = np.arctan2(B[:, 1] - A[:, 1], B[:, 0] - A[:, 0])
    h2 = np.arctan2(C[:, 1] - B[:, 1], C[:, 0] - B[:, 0])
    kap = np.abs(np.arctan2(np.sin(h2 - h1), np.cos(h2 - h1))) / CURVE_WIN
    vc = np.sqrt(CURVE_A / np.maximum(kap, 1e-3))                   # 그 굽은 곳을 돌 수 있는 속도
    room = np.maximum(ss - CURVE_WIN - sp_act * BRAKE_LAG - 0.2, 0.0)   # 굽기 시작하는 곳까지 줄일 수 있는 거리
    return float(max(CURVE_MIN, np.sqrt(vc ** 2 + 2 * CURVE_A * room).min()))


# 끼었을 때 옆으로 빠지기 (semi_fab 2026-12-17, FAB_HOLO_UNSTICK=1). fast4_3 amr_03: 대기 자리에서 나오다 옆에 대기 중인 amr_04 와 몸 원 틈
# 0.165 m 로 섬. 전진 · 후진 모두 틈을 3~6 mm 줄여서 안전 검사(가까워지면 금지)에 걸리고, 틈이 늘어나는 옆걸음(+0.10 m)은 '로봇이 1.5 m 안이면
# 병진 끔' 때문에 못 써서 150 s 넘게 섬. fast4_1 amr_02 의 가운데 선반 끼임과 같은 뿌리.
# -> 다른 로봇과 틈이 AMR_GAP 아래인 채 UNSTICK_WAIT 동안 못 움직이면, 틈이 가장 많이 늘어나는 방향으로 UNSTICK_OUT 까지 옆걸음.
UNSTICK = os.environ.get("FAB_HOLO_UNSTICK", "1") == "1"
UNSTICK_WAIT = float(os.environ.get("FAB_HOLO_UNSTICK_WAIT", "3.0"))
UNSTICK_OUT = float(os.environ.get("FAB_HOLO_UNSTICK_OUT", "0.45"))
UNSTICK_V = float(os.environ.get("FAB_HOLO_UNSTICK_V", "0.15"))


def _unstick(nav, t, pose, v, w, dt):
    us = getattr(nav, "_us", None)
    if not UNSTICK or not nav.traffic or nav.goal is None or nav.state not in ("DRIVE", "BACKUP", "RETREAT", "APPROACH"):
        nav._us = None
        nav._us_wait = 0.0
        return None
    lp = nav.lp
    ocs = [lp.circles_world(np.array(o)) for o in nav.traffic.others_now_all(nav.name)]
    if not ocs:
        nav._us = None
        nav._us_wait = 0.0
        return None
    oc = np.concatenate(ocs)
    x, y, th = pose
    vy = getattr(nav, "vy", 0.0)
    a = nav.robot.acc
    gap = _now_gap(lp, pose, oc)
    movers = nav.movers()
    if us is None:
        still = abs(v) < 0.03 and abs(vy) < 0.03 and abs(w) < 0.05
        nav._us_wait = getattr(nav, "_us_wait", 0.0) + dt if (gap < AMR_GAP and still) else 0.0
        if nav._us_wait < UNSTICK_WAIT or t < getattr(nav, "_us_until", -1e9):
            return None
        best = None
        for k in range(12):
            h = k * math.pi / 6
            ux, uy = math.cos(h), math.sin(h)
            g1 = _now_gap(lp, (x + 0.15 * ux, y + 0.15 * uy, th), oc)
            if g1 > gap + 0.03 and (best is None or g1 > best[0]) and _safe(nav, pose, UNSTICK_V * ux, UNSTICK_V * uy, 0.0, movers):
                best = (g1, ux, uy)
        if best is None:
            nav._us_wait = 0.0
            return None
        us = nav._us = {"u": best[1:], "t0": t, "from": (x, y), "blk": 0.0, "g0": gap}
        nav.stats["unstick_n"] = nav.stats.get("unstick_n", 0) + 1
        print(f"[끼임 풀기] t={t:.1f} {nav.name} ({x:.2f},{y:.2f},{math.degrees(th):.0f}) 옆 로봇과 틈 {gap:.2f} m 로 {nav._us_wait:.0f} s 섬 "
              f"-> ({best[1]:+.2f},{best[2]:+.2f}) 방향으로 옆걸음", flush=True)
    moved = math.dist((x, y), us["from"])
    if gap >= UNSTICK_OUT or moved > 0.6 or t - us["t0"] > 8.0 or us["blk"] > 2.0:
        print(f"[끼임 풀기] t={t:.1f} {nav.name} 끝: 틈 {us['g0']:.2f} -> {gap:.2f} m, {moved:.2f} m 움직임, {t - us['t0']:.1f} s"
              f"{' (막힘)' if us['blk'] > 2.0 else ''}", flush=True)
        nav._us = None
        nav._us_wait = 0.0
        nav._us_until = t + 5.0
        if nav.state == "BACKUP":
            nav.state = "DRIVE"
        nav.last_plan_t = -1e9
        return None
    nav.stall_ref = (t, x, y, th)
    nav._brake_hold = True
    nav.stats["unstick_s"] = nav.stats.get("unstick_s", 0.0) + dt
    c, s_ = math.cos(th), math.sin(th)
    wx, wy = UNSTICK_V * us["u"][0], UNSTICK_V * us["u"][1]
    bx, by = c * wx + s_ * wy, -s_ * wx + c * wy
    nvx = v + max(-a * dt, min(a * dt, bx - v))
    nvy = vy + max(-a * dt, min(a * dt, by - vy))
    nw = w - math.copysign(min(abs(w), nav.robot.acc_w * dt), w)
    if _safe(nav, pose, c * nvx - s_ * nvy, s_ * nvx + c * nvy, nw, movers):
        nav.vy = nvy
        return (nvx, nw)
    us["blk"] += dt
    nav.vy = vy - math.copysign(min(abs(vy), a * dt), vy)
    return (v - math.copysign(min(abs(v), a * dt), v), nw)


def _now_gap(lp, pose, oc):
    c0 = lp.circles_world(np.array(pose))
    return float((np.linalg.norm(c0[:, None, :] - oc[None, :, :], axis=-1) - 2 * lp.cr).min())


CLEAR_ON = os.environ.get("FAB_HOLO_CLEAR", "0") == "1"
CLEAR_LO = float(os.environ.get("FAB_HOLO_CLEAR_LO", "0.12"))        # 길 위 차체 틈이 이 아래면 CLEAR_V 로
CLEAR_HI = float(os.environ.get("FAB_HOLO_CLEAR_HI", "0.50"))        # 이 위면 제한 없음
CLEAR_V = float(os.environ.get("FAB_HOLO_CLEAR_V", "0.35"))


def _clear_cap(nav, pose, sp_act):
    """남은 경로 위에 차체를 놓아 봤을 때 좁은 곳을 그 틈에 맞는 속도로 지나게 미리 줄인 한도.

    split55_hz10 amr_03 (t=326~332 s): LST10 과 LST10_B 사이 0.94 m 틈(차체 0.74 m, 양쪽 10 cm)으로 길이 났고 1.0 m/s 로 들어가다 받음.
    길 짜기는 반지름 0.47 m 원으로만 보고 속도는 틈과 무관. 직선으로 본 멈추는 거리 검사는 굽으며 들어가는 중이라 1.7 m 앞에서야 걸림."""
    pl = getattr(nav, "plan", None)
    if not pl or len(pl) < 3:
        return 9.0
    P = np.asarray(pl, float)[:, :2]
    k0 = int(np.argmin(np.hypot(P[:, 0] - pose[0], P[:, 1] - pose[1])))
    P = P[k0:]
    if len(P) < 3:
        return 9.0
    S = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(P, axis=0).T))])
    ss = np.arange(0.3, min(S[-1], 7.0), 0.3)
    if len(ss) < 2:
        return 9.0
    X, Y = np.interp(ss, S, P[:, 0]), np.interp(ss, S, P[:, 1])
    hd = np.arctan2(np.gradient(Y), np.gradient(X))
    lp = nav.lp
    c = np.full(len(ss), 9.0)
    for yaw in (hd, np.full(len(ss), pose[2])):                      # 길 방향으로 선 차체 · 지금 방향 그대로인 차체 둘 다
        R = lp.rect_world(np.stack([X, Y, yaw], -1))
        c = np.minimum(c, nav.cm.dist_at(R[..., 0], R[..., 1]).min(axis=1))
    vmax = nav.robot.v_max
    vc = CLEAR_V + (vmax - CLEAR_V) * np.clip((c - CLEAR_LO) / (CLEAR_HI - CLEAR_LO), 0.0, 1.0)
    room = np.maximum(ss - sp_act * BRAKE_LAG - 0.3, 0.0)
    return float(np.sqrt(vc ** 2 + 2 * CURVE_A * room).min())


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
    """_apply_holo 결과에 길 기준 속도 한도(굽은 곳 · 좁은 곳)를 씌운다. 병진을 쓰지 않는 구간(기존 주행 명령)에도 적용."""
    r = _apply_holo(nav, t, pose, v, w, out, dt)
    if not (CLEAR_ON or CURVE_ON) or nav.state != "DRIVE":
        return r
    sp_act = math.hypot(*getattr(nav, "_brake_vel", (0.0, 0.0, 0.0))[:2])
    cap = min(_clear_cap(nav, pose, sp_act) if CLEAR_ON else 9.0, _curve_cap(nav, pose, sp_act) if CURVE_ON else 9.0)
    vy = getattr(nav, "vy", 0.0)
    sp = math.hypot(r[0], vy)
    if sp > cap > 0:
        k = cap / sp
        nav.vy = vy * k
        nav._brake_hold = True                                   # 뒤의 직진 속도 올리기(split_speed)가 다시 올리지 않게
        nav.stats["path_cap_s"] = nav.stats.get("path_cap_s", 0.0) + dt
        if t - getattr(nav, "_cap_log", -9.0) > 2.0:
            nav._cap_log = t
            print(f"[길 속도] t={t:.1f} {nav.name} ({pose[0]:.2f},{pose[1]:.2f}) 명령 {sp:.2f} -> {cap:.2f} m/s", flush=True)
        return (r[0] * k, r[1])
    return r


def _apply_holo(nav, t, pose, v, w, out, dt):
    """nav.step 결과 out=(v, w) 를 병진 명령으로 바꿀 수 있으면 바꾼다. nav.vy(차체 옆 속도)를 갱신하고 (vx, w) 반환."""
    vy = getattr(nav, "vy", 0.0)
    a = nav.robot.acc                     # 축당 가속 (FBR_AXIS_ACC=1 이면 robot_model 이 팀 런타임처럼 0.3/√2 로 둠)
    info = nav.info or {}
    ok_state = nav.state in ("DRIVE", "APPROACH") and not getattr(nav, "holding", False) \
        and not info.get("estop") and not info.get("blocked") and not info.get("yield") \
        and not str(getattr(nav, "_why", "")).startswith(("직진막힘", "회전막힘", "보호정지", "guard"))
    x, y, th = pose
    nav._brake_hold = False
    if BRAKE_ON and nav.state == "DRIVE":
        need, sp_act, gap_stop = _brake_needed(nav, t, pose)
        nav._brake_hold = need
        if need:
            # 두 축 모두 한도대로 줄임 (회전은 기존 판단). 멈출 자리가 다시 비면 아래 평소 흐름으로 돌아감
            nav.stats["holo_brake_s"] = nav.stats.get("holo_brake_s", 0.0) + dt
            if t - getattr(nav, "_brake_log", -9.0) > 1.0:
                nav._brake_log = t
                print(f"[병진] 멈추는 거리 지킴 t={t:.1f} {nav.name} ({x:.2f},{y:.2f}) 실제 {sp_act:.2f} m/s, 멈출 자리 틈 {gap_stop:.2f} m", flush=True)
            # 12-17 demo_1217_011306 · 012221 amr_02: 줄이는 동안 회전(out[1], 0.35 rad/s)은 그대로 두고 차체 기준 속도만 줄여서,
            # 몸이 왼쪽으로 54 도 도는 동안 가던 방향도 같이 돌아 장비(tool3) 모서리로 들어감. 멈출 자리 예측은 '가던 방향 그대로'를 가정함
            # -> 줄이는 동안에는 돌지 않음 (BRAKE_TURN=1 이면 예전처럼 돎)
            nav.vy = vy - math.copysign(min(abs(vy), a * dt), vy)
            return (v - math.copysign(min(abs(v), a * dt), v), out[1] if BRAKE_TURN else 0.0)
    r_ = _spin_out(nav, t, pose, v, w, dt)
    if r_ is not None:
        return r_
    if getattr(nav, "_so", None) is None:
        r_ = _unstick(nav, t, pose, v, w, dt)
        if r_ is not None:
            return r_
    if ok_state and nav.state == "APPROACH" and nav.goal is not None and abs(vy) < 0.02 \
            and math.dist((x, y), nav._target()[:2]) < 0.10 \
            and not (NEAR_SLIDE and abs(wrap(nav.goal[2] - th)) < NEAR_SLIDE_YAW):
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
        amr_ok = near_amr > OPEN_AMR
        if PRE_TURN and not amr_ok and nav.goal is not None and near_amr > OPEN_AMR_ALIGNED \
                and abs(wrap(nav.goal[2] - th)) < ALIGNED and math.dist((x, y), nav._target()[:2]) < TURN_NEAR:
            amr_ok = True
            nav.stats["holo_aligned_s"] = nav.stats.get("holo_aligned_s", 0.0) + dt
        near_goal = nav.state == "DRIVE" and math.dist((x, y), nav._target()[:2]) < TURN_NEAR
        ok_state = (clr > OPEN_WALL or nav.state == "APPROACH" or (near_goal and clr > TURN_WALL)) and amr_ok
        if not ok_state:
            nav.stats["holo_gate_s"] = nav.stats.get("holo_gate_s", 0.0) + dt
    if ok_state:
        tgt = nav._target()
        dist = math.dist((x, y), tgt[:2])
        if nav.state == "APPROACH":
            px, py = tgt[:2]
            # semi_fab 고침 (2026-12-15, cut_t7_holo): 통합 경로에서 접근점을 ±0.3 m 로 3번 지나치고, 도착 판정 뒤에도 0.2 m · 10° 더 밀려
            # 비뚤게 도킹을 시작함. 원인은 제자리 회전과 같음 - 감속을 한도(a) 그대로 계획하는데 로봇 쪽 명령 다듬기(저크 제한)가 늦게 따라옴
            # -> 감속 계획을 낮추고(APPROACH_K), 아래에서 명령 속도가 거의 0 일 때만 도착 단계로 넘김
            cap = min(0.3, math.sqrt(2 * APPROACH_K * a * dist) + 0.01)
            if NEAR_SLIDE and dist < NEAR_SLOW_D:
                # 12-17 brake3: 8 cm 남았을 때 0.12 m/s 를 명령 -> 로봇이 약 1 s 늦게 따라와 접근점 둘레를 반지름 8 cm 로 20 s 동안 맴돎.
                # 가까이에서는 거리에 비례한 느린 속도로 (시간 상수 1 / NEAR_K = 2 s > 늦는 시간)
                cap = min(cap, NEAR_K * dist + 0.005)
        else:
            px, py = _look_point(nav, pose)
            cap = max(GB.floor(dist), min(nav.robot.v_max, GB.cap(a, dist, math.hypot(v, vy), 0.05, 0.05)))
        movers = nav.movers()
        if any(math.hypot(m.x - x, m.y - y) < PPL_R for m in movers):
            cap = min(cap, PPL_V)
        hd = math.atan2(py - y, px - x)
        dd = math.dist((x, y), (px, py))
        if CURVE_ON and nav.state == "DRIVE":
            cc = _curve_cap(nav, pose, math.hypot(*getattr(nav, "_brake_vel", (0.0, 0.0, 0.0))[:2]))
            if cc < cap:
                cap = cc
                nav.stats["holo_curve_s"] = nav.stats.get("holo_curve_s", 0.0) + dt
        sp = cap if dd > 0.02 else 0.0
        side = None
        vo = None                                           # (1차 VO 는 탈락 — 아래 _dodge 가 대신)
        gyaw = nav.goal[2] if nav.goal is not None else th
        # 멀리서는 몸을 진행 방향으로(통로에 길게, 앞 카메라가 앞을 봄), 접근점 TURN_NEAR 안에서 도킹 방향으로 돌면서 들어감
        want = gyaw if (nav.state == "APPROACH" or dist < TURN_NEAR) else hd
        if TAIL_ON and nav.state == "DRIVE" and want != hd:
            # 꼬리 지킴: 도킹 방향으로 조금 더 돈 자세(최대 TAIL_STEP)로 앞 1.5 m 를 갔을 때 차체 외곽이 지도에 TAIL_GAP 안으로 들어가면
            # 지금은 돌지 않고 진행 방향으로 몸을 맞춤 (stick_fix1: tool6 앞에서 14° 틀어진 채 0.72 m/s 로 장비 3 cm 옆을 지남)
            stp = max(-TAIL_STEP, min(TAIL_STEP, wrap(want - th)))
            ss = np.linspace(0.0, 1.5, 6)
            Pt = np.stack([x + ss * math.cos(hd), y + ss * math.sin(hd), np.full(6, th + stp)], -1)
            Rt = nav.lp.rect_world(Pt)
            if float(nav.cm.dist_at(Rt[..., 0], Rt[..., 1]).min()) < TAIL_GAP:
                want = hd
                nav.stats["holo_tail_s"] = nav.stats.get("holo_tail_s", 0.0) + dt
        err = wrap(want - th)
        if PRE_TURN and nav.state == "DRIVE" and dist < TURN_NEAR and abs(err) > ALIGNED:
            # 남은 회전 시간 안에 PRE_DONE 앞까지만 가도록 (돌기 전에 선반 줄에 들어서지 않게)
            # PRE_MINV 아래로는 안 늦춤: 다 못 돌아도 그대로 들어가고 남은 회전은 접근점에서 (사용자 12-16: 적당히 돌고 병목만 없게)
            lo = PRE_MINV
            if CROWD_PRE and _crowded(nav) and not (dist < PRE_DONE and nav._sweep_hits(pose, err)):
                # 목표 옆 선반에 로봇이 서 있음: 선반 줄 안에서는 못 도니 PRE_DONE 앞에서 회전을 끝낸다 (필요하면 서서 돎).
                # 이미 PRE_DONE 안에 들어와 있고 여기서 돌면 스치는 경우만 예전처럼 계속 감 (그 뒤는 _spin_out 이 맡음)
                lo = 0.0
                nav.stats["holo_crowd_pre_s"] = nav.stats.get("holo_crowd_pre_s", 0.0) + dt
            sp = min(sp, max(lo, (dist - PRE_DONE) / (abs(err) / max(nav.robot.w_max, 1e-3) + 1.5)))
        wt = max(-nav.robot.w_max, min(nav.robot.w_max, 1.2 * err))
        if W_PLAN:
            # 빠르게 돌다 끝에서만 천천히: 남은 각도로 회전 속도 한도를 정함 (12-17 brake4: 비례 제어만으로는 17 도 남았을 때부터 줄이기 시작하는데
            # 각가속 한도(0.12)로는 0.35 rad/s 를 멈추는 데 29 도가 필요 -> 13 도 넘쳤다 돌아오느라 3 s 를 씀)
            lim = math.sqrt(2 * W_PLAN_K * nav.robot.acc_w * max(abs(err) - W_PLAN_LEAD * abs(w), 0.0)) + 0.02
            wt = math.copysign(min(abs(wt), lim), err)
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
            if nav.state == "APPROACH" and dist < 0.06 and abs(err) < math.radians(3) and math.hypot(nvx, nvy) < 0.03 and abs(nw) < 0.05:
                nav.state = "ALIGN"
            return (nvx, nw)
        nav.stats["holo_fallback_s"] = nav.stats.get("holo_fallback_s", 0.0) + dt
    # 기존 명령으로: 옆 속도는 축 가속으로 0 까지 줄임 (안전 정지면 더 빨리)
    dec = nav.robot.e_stop_dec if info.get("estop") or info.get("blocked") else a
    nav.vy = vy - math.copysign(min(abs(vy), dec * dt), vy)
    return out
