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
TURN_NEAR = 2.0     # 접근점 이만큼 안에서만 도킹 방향으로 돌기 시작 (그 전엔 진행 방향 = 몸 방향, 통로에 몸을 길게)
AMR_GAP = 0.30      # 다른 AMR 과 몸 원 사이 여유 (지역 회피 amr_extra 와 같음)
PERSON_GAP = 0.20   # 사람 원과 여유 (STAND_PAD 0.2 와 같음)
OPEN_WALL = float(os.environ.get("FBR_HOLO_WALL", "0.35"))   # 병진은 몸 둘레가 이만큼 비었을 때만 (좁은 곳은 기존 직진+회전)
OPEN_AMR = float(os.environ.get("FBR_HOLO_AMR", "1.5"))      # 다른 AMR 이 이 거리 안이면 병진 안 씀 (교통 예측이 몸 방향 기준)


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
    if ok_state:
        lp = nav.lp
        clr = float(nav.cm.dist_at(*lp.rect_world(np.array(pose)).T).min())
        near_amr = 9.0
        if nav.traffic:
            for o in nav.traffic.others_now_all(nav.name):
                near_amr = min(near_amr, _now_gap(lp, pose, lp.circles_world(np.array(o))))
        ok_state = (clr > OPEN_WALL or nav.state == "APPROACH") and near_amr > OPEN_AMR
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
        if any(math.hypot(m.x - x, m.y - y) < 3.0 for m in movers):
            cap = min(cap, 0.5)
        hd = math.atan2(py - y, px - x)
        dd = math.dist((x, y), (px, py))
        sp = cap if dd > 0.02 else 0.0
        gyaw = nav.goal[2] if nav.goal is not None else th
        # 멀리서는 몸을 진행 방향으로(통로에 길게, 앞 카메라가 앞을 봄), 접근점 TURN_NEAR 안에서 도킹 방향으로 돌면서 들어감
        want = gyaw if (nav.state == "APPROACH" or dist < TURN_NEAR) else hd
        err = wrap(want - th)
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
            if nav.state == "APPROACH" and dist < 0.06 and abs(err) < math.radians(3):
                nav.state = "ALIGN"
            return (nvx, nw)
        nav.stats["holo_fallback_s"] = nav.stats.get("holo_fallback_s", 0.0) + dt
    # 기존 명령으로: 옆 속도는 축 가속으로 0 까지 줄임 (안전 정지면 더 빨리)
    dec = nav.robot.e_stop_dec if info.get("estop") or info.get("blocked") else a
    nav.vy = vy - math.copysign(min(abs(vy), dec * dt), vy)
    return out
