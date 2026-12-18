"""직진 / 병진 속도 분리 (2026-12-15 결정: 순수 직진만 1.5 m/s, 병진 · 회전이 섞이면 1.0 m/s).

팀 메카넘 런타임(robot.json runtime.limits)은 옆 속도와 회전이 '정확히 0' 인 순수 직진만 forward_only_speed(1.5) 까지
허용하고, 나머지는 translation_speed(1.0) 로 자른다. fbr_nav 의 판단(전역 경로 · 지역 회피 · 교통 · 보호 정지 · guard ·
병진 모드)은 지금처럼 v_max(1.0) 기준으로 먼저 돌고, 이 모듈은 그 결과 뒤에(navigator.step: guard → holo → split)
'곧은 길이 길게 열려 있을 때만' 직진 속도를 1.0 위로 올린다.

1.0 위로 올리는 조건 (모두 만족):
  - DRIVE 상태, 양보 대기 · 정지 · 막힘 · 보호 정지 · guard 아님, 기본 판단이 거의 최고 속도로 가려 함
  - 옆 속도 vy = 0 (병진 모드가 옆으로 움직이는 중이 아님)
  - 앞쪽 경로가 곧음: 경로를 따라 8 m 앞 점으로 그은 직선에서 경로가 옆 0.15 m 안에 머무는 길이 L ≥ 1 m
  - 차 방향과 그 직선 방향 오차 < 3° (새로 올릴 때는 < 1°), 차 방향 그대로 가도 L 안에서 경로 옆 0.15 m 안
  - 사람 · 다른 AMR 이 R 안에 없음: R = 3 m + (1.5 에서 1.0 까지 줄이는 거리) — 조건이 깨진 뒤 1.0 까지 줄이는 동안에도
    3 m 여유가 남게 (지시는 3 m, 여기서는 더 보수적으로)
  - 지금 속도에서 멈추는 거리 + 0.3 m 앞까지 차체가 지도 · 감지 물체에 0.05 m 안으로 안 들어감, guard 검사 통과
출력: (min(v + a·dt, v_fwd, √(1.0² + 2a·(L − 0.5))), 0.0) — 회전은 정확히 0, 옆 속도 0.
직진 진입 정렬: 길은 곧고(L ≥ 4 m) 주변이 비었는데 차 방향만 0.3–20° 어긋나 있으면 1.0 이하 속도에서 회전만 경로
방향으로 맞춘다(지역 회피가 격자 경로를 따라가며 비스듬히 붙어 가는 것을 바로잡아야 순수 직진 조건이 나온다).
조건이 깨졌는데 v > 1.0 이면: 회전 · 옆 속도 0 으로 가속 한계(a) 안에서 1.0 까지 줄인다
(기본 판단이 더 세게 서려 하면(보호 정지 · 막힘) 그 값을 따른다).

끄기: FBR_SPLIT=0. robot.v_fwd ≤ v_max 면(차동 · 설정 없음) 아무것도 안 함.
"""
from __future__ import annotations

import math
import os

import numpy as np

from . import goal_brake as GB

ON = os.environ.get("FBR_SPLIT", "1") == "1"
HEAD_TOL = math.radians(3.0)
LAT_TOL = 0.15        # 앞쪽 경로가 차 방향 직선에서 벗어나도 되는 옆 거리 m
CLEAR_R = 3.0         # 사람 · 다른 AMR 이 없어야 하는 거리 m (지시값)
CLEAR_PLUS_DEC = os.environ.get("FBR_SPLIT_R", "3") != "3"   # FBR_SPLIT_R=dec 이면 + 1.5→1.0 감속 거리(축 가속 0.212 면 +2.9 m)
END_MARGIN = 0.5      # 직선 끝 0.5 m 앞에서 1.0 이 되게
LOOK_MAX = 20.0       # 직선 길이 계산 최대 m
AIM = 8.0             # 직진 진입 정렬이 겨누는 경로 앞 점 거리 m


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def active(nav) -> bool:
    return ON and nav.robot.v_fwd > nav.robot.v_max + 1e-6


def v_pred(robot) -> float:
    """교통 예측에 쓸 공칭 속도: 1.5 가 나올 수 있으면 1.5 (상대가 더 빨리 올 수 있다고 보수적으로)."""
    return max(robot.v_max, robot.v_fwd) if ON else robot.v_max


def straight_len(nav, pose) -> float:
    """지금 자세의 차 방향 직선을 따라, 앞쪽 계획 경로가 옆 LAT_TOL 안에 머무는 거리 (경로 끝이면 거기까지)."""
    plan = nav.plan or []
    if len(plan) < 2:
        return 0.0
    x, y, th = pose
    c, s = math.cos(th), math.sin(th)
    pts = [(x, y)] + [tuple(p[:2]) for p in plan[1:]]
    best = 0.0
    for (ax, ay), (bx, by) in zip(pts[:-1], pts[1:]):
        L = math.hypot(bx - ax, by - ay)
        n = max(1, int(L / 0.1))
        for k in range(1, n + 1):
            px, py = ax + (bx - ax) * k / n, ay + (by - ay) * k / n
            dx, dy = px - x, py - y
            along, lat = c * dx + s * dy, -s * dx + c * dy
            if along < 0.3 and best < 0.3:             # 이미 지나온 · 바로 발밑 점 (격자 경로 잔떨림) 은 안 봄
                continue
            if abs(lat) > LAT_TOL or along < best - 0.05:
                return best
            best = max(best, along)
            if best >= LOOK_MAX:
                return best
    return best


def _path_line(nav, pose):
    """(경로 앞쪽 곧은 구간 방향, 그 길이): 로봇에서 경로를 따라 AIM 앞 점으로 그은 직선에서 경로가 옆 LAT_TOL 안에
    머무는 길이. 차 방향과 상관없는 '길 자체가 곧은가'."""
    plan = nav.plan or []
    x, y, th = pose
    pts = [(x, y)] + [tuple(p[:2]) for p in plan[1:]]
    if len(pts) < 2:
        return th, 0.0
    acc, aim = 0.0, None
    for (ax, ay), (bx, by) in zip(pts[:-1], pts[1:]):
        seg = math.hypot(bx - ax, by - ay)
        if acc + seg >= 1.0 and seg > 1e-9:
            # 다음 꺾임점이 1 m 넘게 남았으면 그 점을 겨눔 (8 m 앞 점은 꺾임 모서리를 가로질러 곧은 길이를 짧게 봤음)
            u = min(1.0, (AIM - acc) / seg)
            aim = (ax + (bx - ax) * u, ay + (by - ay) * u)
            break
        if acc + seg >= AIM and seg > 1e-9:
            u = (AIM - acc) / seg
            aim = (ax + (bx - ax) * u, ay + (by - ay) * u)
            break
        acc += seg
    if aim is None:
        aim = pts[-1]
    if math.dist(aim, (x, y)) < 0.3:
        return th, 0.0
    hd = math.atan2(aim[1] - y, aim[0] - x)
    return hd, straight_len(nav, (x, y, hd))


def _clear_of_people_and_amrs(nav, pose, R) -> bool:
    x, y = pose[0], pose[1]
    lp = nav.lp
    c0 = lp.circles_world(np.array(pose))
    for m in nav.movers():
        if (np.hypot(c0[:, 0] - m.x, c0[:, 1] - m.y) - lp.cr - m.r).min() < R:
            return False
    for tr in nav.perception.tracks:                       # 사람으로 확정 안 된 움직이는 · 작은 덩어리도
        if math.hypot(tr.x - x, tr.y - y) < R + lp.cr + 1.2:
            if (np.hypot(c0[:, 0] - tr.x, c0[:, 1] - tr.y) - lp.cr - tr.r).min() < R:
                return False
    if nav.traffic:
        for o in nav.traffic.others_now_all(nav.name):
            oc = lp.circles_world(np.array(o))
            if (np.linalg.norm(c0[:, None, :] - oc[None, :, :], axis=-1) - 2 * lp.cr).min() < R:
                return False
    return True


def _stop_path_clear(nav, pose, v) -> bool:
    """지금 방향으로 멈출 때까지(v²/2a + 0.3 m) 차체 외곽이 지도 · 감지 물체에 0.05 m 안으로 안 들어가는지."""
    a = max(nav.robot.acc, 1e-3)
    d = v * v / (2 * a) + 0.3
    x, y, th = pose
    u = np.linspace(0.0, d, max(4, int(d / 0.2) + 1))
    P = np.stack([x + u * math.cos(th), y + u * math.sin(th), np.full_like(u, th)], -1)
    R = nav.lp.rect_world(P)
    dr = nav.cm.dist_at(R[..., 0], R[..., 1]).min(axis=1)
    return bool(dr.min() > 0.05)


def eligible(nav, pose, v, out) -> tuple[bool, float, str]:
    """(올려도 되나, 직선 길이 L, 안 되는 이유)."""
    info = nav.info or {}
    if nav.state != "DRIVE":
        return False, 0.0, "state"
    if getattr(nav, "holding", False) or info.get("yield") or info.get("estop") or info.get("blocked") or info.get("guard"):
        return False, 0.0, "hold"
    if str(getattr(nav, "_why", "")).startswith(("직진막힘", "회전막힘", "보호정지", "guard")):
        return False, 0.0, "why"
    if abs(getattr(nav, "vy", 0.0)) > nav.robot.acc * 0.1:          # 옆 속도가 한 주기 감속으로 0 이 될 만큼 작아야 (병진 모드에서 몸이 진행 방향을 본 뒤)
        return False, 0.0, "vy"
    if out[0] < min(max(v, 0.0), nav.robot.v_max) - 0.05 or out[0] < 0.5 * nav.robot.v_max:
        return False, 0.0, "slow"                        # 기본 판단이 줄이려 함 (사람 근처 0.5 · 목표 근처 감속 등)
    # 경로 앞쪽 곧은 구간: 로봇에서 경로를 따라 AIM 앞 점으로 그은 직선, 경로가 그 직선 옆 LAT_TOL 안에 머무는 길이 L
    hd, L = _path_line(nav, pose)
    if L < END_MARGIN + 0.5:
        return False, L, "short"
    err = abs(wrap(hd - pose[2]))
    tol = HEAD_TOL
    if err >= tol:
        return False, L, "heading"
    L = min(L, straight_len(nav, pose))                 # 차 방향 그대로 가도 경로 옆 0.15 m 안인 길이
    if L < END_MARGIN + 0.5:
        return False, L, "drift"
    vm, vf, a = nav.robot.v_max, nav.robot.v_fwd, max(nav.robot.acc, 1e-3)
    R = CLEAR_R + (max(0.0, (vf * vf - vm * vm) / (2 * a)) if CLEAR_PLUS_DEC else 0.0)
    if not _clear_of_people_and_amrs(nav, pose, R):
        return False, L, "near"
    if not _stop_path_clear(nav, pose, max(v, vm)):
        return False, L, "stopdist"
    return True, L, ""


def apply(nav, t, pose, v, w, out, dt):
    """navigator.step 끝: out=(v, w) → 순수 직진이면 1.0 위로, 아니면 1.0 위 속도를 1.0 까지 줄임."""
    if not active(nav):
        return out
    vm, vf, a = nav.robot.v_max, nav.robot.v_fwd, nav.robot.acc
    ok, L, why = eligible(nav, pose, v, out)
    if not ok and nav.state == "DRIVE" and v >= 0.9 * vm:         # 최고 속도 근처인데 못 올린 이유 (시간 s)
        sw = nav.stats.setdefault("split_no_s", {})
        sw[why] = sw.get(why, 0.0) + dt
    if ok:
        cap = math.sqrt(vm * vm + 2 * a * max(L - END_MARGIN, 0.0))
        tgt = nav._target()                               # 목표 쪽: 기본 판단과 같은 감속 곡선 (목표를 지나치지 않게)
        cap = min(cap, GB.cap(a, math.dist(pose[:2], tgt[:2]), v, 0.1, 0.05))
        vt = min(max(v, out[0]) + a * dt, vf, cap)
        vt = max(vt, min(out[0], vm))
        movers = nav.movers()
        others = nav.traffic.others_now_all(nav.name) if nav.traffic else []
        if vt > vm and not nav._hazard(pose, v, w, vt, 0.0, movers, others):
            nav.vy = 0.0
            nav.stats["split_fwd_s"] = nav.stats.get("split_fwd_s", 0.0) + dt
            return (vt, 0.0)
        why = "hazard"
    if why in ("heading", "drift") and v <= vm + 1e-3 and out[0] >= 0.5 * vm:
        # 직진 진입 정렬: 길은 곧고 긴데 차 방향만 3° 넘게 어긋나 있으면(지역 회피가 경로에 비스듬히 붙어 감)
        # 1.0 이하로 가면서 회전만 경로 방향으로 맞춘다 → 다음 주기부터 순수 직진 조건을 만족
        hd, Lp = _path_line(nav, pose)
        err = wrap(hd - pose[2])
        if Lp >= 4.0 and math.radians(0.3) <= abs(err) <= math.radians(20) and \
                _clear_of_people_and_amrs(nav, pose, CLEAR_R):
            wt = max(-nav.robot.w_max, min(nav.robot.w_max, 1.5 * err))
            nw = w + max(-nav.robot.acc_w * dt, min(nav.robot.acc_w * dt, wt - w))
            movers = nav.movers()
            others = nav.traffic.others_now_all(nav.name) if nav.traffic else []
            if not nav._hazard(pose, v, w, out[0], nw, movers, others):
                nav.stats["split_align_s"] = nav.stats.get("split_align_s", 0.0) + dt
                return (out[0], nw)
    if v > vm + 1e-3:
        # 1.0 위에서 조건이 깨짐 → 회전 · 옆 속도 0 으로 1.0 까지 줄임. 기본 판단이 더 세게 서려 하면 그대로.
        nav.stats["split_down_s"] = nav.stats.get("split_down_s", 0.0) + dt
        nav.stats.setdefault("split_down_why", {})
        nav.stats["split_down_why"][why] = nav.stats["split_down_why"].get(why, 0) + 1
        nav.vy = 0.0
        vt = max(vm, v - a * dt)
        if out[0] < vt:
            vt = out[0]
        return (vt, 0.0)
    return out
