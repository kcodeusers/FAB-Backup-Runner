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
TURN_NEAR = float(os.environ.get("FBR_HOLO_TURN_NEAR", "2.0"))   # semi_fab 12-16: 환경값으로 (가면서 미리 돌기 실험) | 원래 2.0     # 접근점 이만큼 안에서만 도킹 방향으로 돌기 시작 (그 전엔 진행 방향 = 몸 방향, 통로에 몸을 길게)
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


TAIL_ON = os.environ.get("FAB_HOLO_TAIL", "0") == "1"
TAIL_GAP = float(os.environ.get("FAB_HOLO_TAIL_GAP", "0.20"))         # 돌면서 지날 때 장비와 남길 틈 m
TAIL_STEP = math.radians(float(os.environ.get("FAB_HOLO_TAIL_DEG", "35")))


APPROACH_K = float(os.environ.get("FBR_HOLO_APPROACH_K", "0.35"))   # 접근 감속 계획 비율 (v2 원본 1.0)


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


# 멈추는 거리 지킴이 (semi_fab 2026-12-16, FAB_HOLO_BRAKE=1). video_spread amr_02: 장비 쪽으로 0.75 m/s 로 다가가다 틈 0.35 m 에서야
# 병진을 끄고 감속 명령을 냈지만, 로봇 런타임(에셋 runtime.limits: 가속 0.3 · 저크 0.3, 축당 /sqrt(2))은 그 명령을 평소 감속으로 다듬어
# 0.5 s 뒤에도 실제 0.93 m/s -> 장비에 받음. 주행 쪽 안전 검사는 '명령 속도'와 '바로 감속됨'을 가정함.
# -> 실제 속도(자세 변화로 잼)에서 런타임 한도대로 멈출 때까지의 차체 외곽을 그려 보고, 지도에 BRAKE_GAP 안으로 들어가면 지금부터 줄임
BRAKE_ON = os.environ.get("FAB_HOLO_BRAKE", "0") == "1"
BRAKE_GAP = float(os.environ.get("FAB_HOLO_BRAKE_GAP", "0.05"))     # 멈춘 자리에서 남길 틈 m (병진 모듈의 미리 보기 검사와 같은 5 cm)
BRAKE_J = float(os.environ.get("FAB_HOLO_BRAKE_JERK", str(0.3 / math.sqrt(2))))   # 런타임 축 저크 m/s3
BRAKE_LAG = float(os.environ.get("FAB_HOLO_BRAKE_LAG", "0.3"))      # 판단 -> 로봇 반응까지 s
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
            nav.vy = vy - math.copysign(min(abs(vy), a * dt), vy)
            return (v - math.copysign(min(abs(v), a * dt), v), out[1])
    if ok_state and nav.state == "APPROACH" and nav.goal is not None and abs(vy) < 0.02 \
            and math.dist((x, y), nav._target()[:2]) < 0.10:
        # 접근점에 이미 섰고 남은 건 제자리 회전뿐: 병진 쪽(최단 방향)과 기존 쪽(회전 쓸림이 안전한 방향)이
        # 번갈아 반대로 돌며 제자리에서 수십 초 흔들리던 문제(dual B 시드 2, s2 접근점 90 s) → 회전은 기존 판단에 맡김
        nav.stats["holo_rot_base_s"] = nav.stats.get("holo_rot_base_s", 0.0) + dt
        ok_state = False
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
        ok_state = (clr > OPEN_WALL or nav.state == "APPROACH") and amr_ok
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
        else:
            px, py = _look_point(nav, pose)
            cap = max(0.25, min(nav.robot.v_max, math.sqrt(2 * a * max(dist - 0.05, 0.0)) + 0.05))
        movers = nav.movers()
        if any(math.hypot(m.x - x, m.y - y) < 3.0 for m in movers):
            cap = min(cap, 0.5)
        hd = math.atan2(py - y, px - x)
        dd = math.dist((x, y), (px, py))
        if CURVE_ON and nav.state == "DRIVE":
            cc = _curve_cap(nav, pose, math.hypot(*getattr(nav, "_brake_vel", (0.0, 0.0, 0.0))[:2]))
            if cc < cap:
                cap = cc
                nav.stats["holo_curve_s"] = nav.stats.get("holo_curve_s", 0.0) + dt
        sp = cap if dd > 0.02 else 0.0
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
            sp = min(sp, max(PRE_MINV, (dist - PRE_DONE) / (abs(err) / max(nav.robot.w_max, 1e-3) + 1.5)))
        wt = max(-nav.robot.w_max, min(nav.robot.w_max, 1.2 * err))
        # 세계 → 차체 목표 속도
        c, s = math.cos(th), math.sin(th)
        wx, wy = sp * math.cos(hd), sp * math.sin(hd)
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
            if nav.state == "APPROACH" and dist < 0.06 and abs(err) < math.radians(3) and math.hypot(nvx, nvy) < 0.03 and abs(nw) < 0.05:
                nav.state = "ALIGN"
            return (nvx, nw)
        nav.stats["holo_fallback_s"] = nav.stats.get("holo_fallback_s", 0.0) + dt
    # 기존 명령으로: 옆 속도는 축 가속으로 0 까지 줄임 (안전 정지면 더 빨리)
    dec = nav.robot.e_stop_dec if info.get("estop") or info.get("blocked") else a
    nav.vy = vy - math.copysign(min(abs(vy), dec * dt), vy)
    return out
