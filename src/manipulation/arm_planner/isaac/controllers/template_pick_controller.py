"""Controller: 템플릿 집기 — 칸마다 명목 자리로 한 번 계획해 둔 동작을, 비전이 준 Pod 자세만큼 옮겨서 다시 씀

    왜: 넣기 · 잡기 · 들기 · 빼기는 Pod 기준으로 늘 같은 직선 동작인데, 매번 처음부터 계획하면
        (IK 해 묶음 · s · RRT 를 새로 고름) 추정 오차 1 mm 에도 결과가 뒤집힘 (2026-12-13 닫힌 고리 시험 9번:
        9.7 mm 틀린 추정은 계획되고 0.99 mm 틀린 추정은 실패)
    어떻게:
      1. 명목 계획(RackShelfController, Pod 가 명목 자리에 있다고 보고)을 칸마다 한 번 만들어 둠
      2. 비전 추정 자세로 D = T_est · T_nom⁻¹ (세계 기준 강체 이동) 을 구해
         '<Pod> 넣기 · 잡기 · 들기 · 빼기' 구간의 손목 자세를 모두 D 만큼 옮기고, **명목 관절값에 가장 가까운 IK 해**로 다시 풂
         (같은 해 묶음 유지 → 오차가 작을수록 명목 동작과 비슷 = 연속)
      3. 보정 동작을 따로 넣지 않음 (멈춤이 하나 더 생겨 동작이 어색해짐): 명목 '다가가기' 경로를 끝으로 갈수록 휘어
         옮긴 넣기 시작에 바로 닿게, '옮기기' 경로는 시작만 옮긴 빼기 끝에 맞추고 원래 경로로 돌아가게.
         구간 수 · 멈춤 수가 명목 계획과 같음. 휜 경로가 선반 · 옆 Pod 에 닿으면 그 블록만 경로 탐색으로 다시 이음
         (2026-12-13: 통째로 전체 계획으로 넘기면 15번 중 6번, 0.9 s). 나머지(랙에 넣기 · 놓기 · 손 빼기 · 복귀)는 그대로
      4. 바뀐 구간만 계획기와 같은 충돌 · 관절 한계 · 토크 검사. 실패하면 PlanError → 메인이 전체 계획기로 넘김
"""
import copy
import dataclasses

import numpy as np

from common import fabmover2 as G
import controllers.rack_shelf_controller as RC
from controllers.rack_shelf_controller import Collider, PlanError, RackShelfController, Segment

PICK_STEPS = ("넣기", "잡기", "들기", "빼기")
SKIP_RAD = np.radians(0.1)        # 휜 경로에서 명목과 이만큼 안으로 같은 점은 다시 검사 안 함
MAX_STEP = np.radians(8.0)        # 옮긴 구간에서 이웃 점 사이 관절 변화 한도 (해 묶음이 튀면 실패로)


def _minjerk_inv(x):
    """최소 저크 위치 비율 x(0~1) 에 닿는 시간 비율"""
    lo, hi = 0.0, 1.0
    for _ in range(30):
        m = (lo + hi) / 2
        if 10 * m ** 3 - 15 * m ** 4 + 6 * m ** 5 < x:
            lo = m
        else:
            hi = m
    return lo


def T_of(p, yaw):
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = G.rotz(yaw), np.asarray(p, float)
    return T


class TemplatePick:
    def __init__(self, nominal_ctrl, name, nominal_pose):
        self.base, self.name = nominal_ctrl, name
        self.nominal = (np.asarray(nominal_pose[0], float), float(nominal_pose[1]))
        labels = [sg.label for sg in nominal_ctrl.segments]
        self.i_pick = [i for i, l in enumerate(labels) if l in [f"{name} {s}" for s in PICK_STEPS]]
        if len(self.i_pick) != 4 or self.i_pick != list(range(self.i_pick[0], self.i_pick[0] + 4)):
            raise PlanError(f"명목 계획에 넣기~빼기 4구간이 연속으로 없음 {labels}")
        self.s = self._find_s()

    def _find_s(self):
        """명목 계획이 쓴 손 방향 s: 잡기 끝 자세에서 Pod 를 되돌려 명목 자리와 맞는 쪽"""
        q = self.base.segments[self.i_pick[1]].qs[-1]
        best = None
        for s in (1, -1):                                   # 위치만 보면 s=±1 이 같은 자리(뒤집힌 Pod)라 똑바로 선 것까지 봄
            P, yaw, Rf = self.base._foup_from_wrist(q, s, G.Y_GRIP)
            e = np.linalg.norm(np.asarray(P)[:2] - self.nominal[0][:2]) + (1.0 - float(Rf[2, 2]))
            if best is None or e < best[0]:
                best = (e, s)
        return best[1]

    def _warp(self, block, q_new, at_end, ctx, g):
        """block(연속 Segment 들)의 끝(at_end) 또는 시작을 q_new 로 옮김: 차이를 경로 전체에 부드럽게(smoothstep) 나눔.
        닿으면 그 블록만 계획기 경로 탐색(_transit)으로 다시 이음 (넣기~빼기 · 랙 쪽은 그대로)"""
        b = self.base
        n = sum(len(sg.qs) for sg in block)
        d = q_new - (block[-1].qs[-1] if at_end else block[0].qs[0])
        out, k = [], 0
        t_before = 0.0
        try:
            for sg in block:
                u = (k + np.arange(len(sg.qs)))[:, None] / max(1, n - 1)
                w = u * u * (3 - 2 * u)
                w = w if at_end else 1 - w
                sg2 = dataclasses.replace(sg, qs=sg.qs + w * d)
                big = np.abs(w * d).max(axis=1) > SKIP_RAD          # 명목과 0.1° 안으로 같은 점은 이미 검사한 자세 -> 건너뜀
                self.n_check += int(big.sum())
                if at_end and getattr(self, "t_free", None) is None:
                    if big.any():                               # 이 점까지는 템플릿 그대로 = 검사 없이 먼저 출발해도 되는 시간
                        x = np.argmax(big) / max(1, len(sg.qs) - 1)
                        self.t_free = t_before + sg.T * _minjerk_inv(x)
                    else:
                        t_before += sg.T
                if big.any():
                    b._check(sg2.qs[big], sg2.grips[big], ctx, sg.label)
                out.append(sg2)
                k += len(sg.qs)
            return out
        except PlanError as e:
            if getattr(self, "no_transit", False):
                raise
            self.last_fix.append(f"{block[0].label}: {e}")
        q0 = q_new if not at_end else block[0].qs[0]
        q1 = q_new if at_end else block[-1].qs[-1]
        label = block[0].label.split(" (")[0]
        return b._transit(q0, q1, g, ctx, label)

    def t_free_quick(self, est_pose):
        """검사 없이 빠르게: 출발 후 템플릿과 달라지는 첫 지점까지 걸리는 시간 (s). 이때까지는 템플릿 그대로 움직여도 됨"""
        b, ik = self.base, self.base.ik
        D = T_of(*est_pose) @ np.linalg.inv(T_of(*self.nominal))
        q = b.segments[self.i_pick[0]].qs[0]
        p, R = ik.fk(q)
        W = np.eye(4)
        W[:3, :3], W[:3, 3] = R, p
        W2 = D @ W
        q2, _ = ik.solve_near(W2[:3, 3], W2[:3, :3], q, limit=G.JOINT_LIM)
        if q2 is None:
            return 0.0
        A = [self.i_pick[0] - 1]
        while A[0] - 1 >= 0 and b.segments[A[0] - 1].label.startswith(f"{self.name} 다가가기"):
            A.insert(0, A[0] - 1)
        d = q2 - b.segments[A[-1]].qs[-1]
        n = sum(len(b.segments[i].qs) for i in A)
        t, k = sum(b.segments[i].T for i in range(A[0])), 0
        for i in A:
            sg = b.segments[i]
            u = (k + np.arange(len(sg.qs)))[:, None] / max(1, n - 1)
            big = np.abs(u * u * (3 - 2 * u) * d).max(axis=1) > SKIP_RAD
            if big.any():
                return t + sg.T * _minjerk_inv(np.argmax(big) / max(1, len(sg.qs) - 1))
            t += sg.T
            k += len(sg.qs)
        return t

    def adapt_fast(self, est_pose, foups):
        """길 찾기로 넘어가지 않는 판 (격자에서 옆 템플릿을 대신 씀)"""
        self.no_transit = True
        try:
            return self.adapt(est_pose, foups)
        finally:
            self.no_transit = False

    def adapt(self, est_pose, foups):
        """est_pose: (p, yaw) 비전이 본 Pod. foups: 다른 Pod 들 포함 {이름: (p, yaw)} (est 반영)
        -> 재생할 controller (명목 controller 복사본, 구간만 바꿈)"""
        import time
        t0 = time.perf_counter()
        self.n_check = 0
        b, ik = self.base, self.base.ik
        D = T_of(*est_pose) @ np.linalg.inv(T_of(*self.nominal))
        c_pick = b._ctx(self.name, foups, False, self.s, est_pose)
        c_carry = b._ctx(self.name, foups, True, self.s)
        new = []
        prev = None
        for i in self.i_pick:
            sg = b.segments[i]
            qs = []
            for k, q in enumerate(sg.qs):
                p, R = ik.fk(q)
                W = np.eye(4)
                W[:3, :3], W[:3, 3] = R, p
                W2 = D @ W
                q2, _ = ik.solve_near(W2[:3, 3], W2[:3, :3], q, limit=G.JOINT_LIM)
                if q2 is None:
                    raise PlanError(f"템플릿: IK 없음 ({sg.label} {k})")
                if prev is not None and np.abs(q2 - prev).max() > MAX_STEP:
                    raise PlanError(f"템플릿: 관절 튐 {np.degrees(np.abs(q2 - prev).max()):.0f}° ({sg.label} {k})")
                qs.append(q2)
                prev = q2
            qs = np.array(qs)
            carried = sg.label.endswith(("들기", "빼기"))
            if not sg.label.endswith("잡기"):                 # 잡기(오므리기)는 계획기도 검사 안 함 (손가락이 몸체에 닿는 게 정상)
                b._check(qs, sg.grips, c_carry if carried else c_pick, sg.label)
                self.n_check += len(qs)
            new.append(dataclasses.replace(sg, qs=qs))
        i0, i1 = self.i_pick[0], self.i_pick[-1]
        # 보정 동작을 따로 넣지 않고(멈춤이 하나 더 생김) 앞 · 뒤 경로에 녹임:
        #   다가가기: 끝으로 갈수록 차이를 0 -> 1 로 더해 옮긴 넣기 시작에 바로 닿음 (최소 저크라 속도 0 에서 시작 · 끝 그대로)
        #   옮기기:  시작에서 차이 1 -> 0 으로 줄여 원래 경로로 돌아감
        A = [i0 - 1]                                        # 다가가기 · 옮기기는 여러 조각일 수 있음 ("(1/2)" ...)
        while A[0] - 1 >= 0 and b.segments[A[0] - 1].label.startswith(f"{self.name} 다가가기"):
            A.insert(0, A[0] - 1)
        C = [i1 + 1]
        while C[-1] + 1 < len(b.segments) and b.segments[C[-1] + 1].label.startswith(f"{self.name} 옮기기"):
            C.append(C[-1] + 1)
        self.last_fix = []
        t1 = time.perf_counter()
        self.t_free = None
        appr = self._warp([b.segments[i] for i in A], new[0].qs[0], at_end=True, ctx=c_pick, g=G.Q_INSERT)
        t_free = (self.t_free if self.t_free is not None else sum(sg.T for sg in appr)) + sum(b.segments[i].T for i in range(A[0]))
        carry = self._warp([b.segments[i] for i in C], new[-1].qs[-1], at_end=False, ctx=c_carry, g=G.Q_SQUEEZE)
        segs = list(b.segments[:A[0]]) + appr + new + carry + list(b.segments[C[-1] + 1:])
        t2 = time.perf_counter()
        for sg in segs:
            b._limit_seg(sg)
        ctrl = copy.copy(b)
        ctrl.segments = segs
        ctrl.total_T = sum(sg.T for sg in segs)
        ctrl.reset()
        ctrl.events = []
        self.timing = {"넣기~빼기 IK+검사 ms": round(1000 * (t1 - t0), 1), "앞뒤 경로 맞추기 ms": round(1000 * (t2 - t1), 1),
                       "시간 다시 매기기 ms": round(1000 * (time.perf_counter() - t2), 1), "검사한 자세": self.n_check,
                       "출발 후 바뀌는 곳까지 s": round(float(t_free), 2)}
        return ctrl


def shell_controller(ik, foups, obstacles, arm_obstacles, home, plan):
    """계획 없이(길 찾기 안 함) 저장된 동작으로 RackShelfController 를 만듦 — 검사 · 재생 함수만 씀"""
    c = RackShelfController.__new__(RackShelfController)
    c.ik, c.jobs, c.log = ik, [], (lambda *a: None)
    c.foups0 = {k: (np.asarray(p, float), float(y)) for k, (p, y) in foups.items()}
    c.obs, c.arm_obs = Collider(obstacles), Collider(arm_obstacles)
    c.arm_base = ik.Tb[:3, 3].copy()
    c.home_pose, c.rng, c.return_home, c.swap_same_level = home, np.random.default_rng(0), True, True
    c.use_links = hasattr(ik, "link_off")
    c.selfc = None
    if c.use_links:
        from common.self_collision import SelfCollider
        sc = SelfCollider(ik, clear=RC.MARGIN_SELF)
        c.selfc = sc if sc.ok() else None
    c.stats = {"검사한 자세": 0, "RRT 노드": 0, "백트래킹": 0, "칸 바꿈": 0}
    c.segments, c.q_start = list(plan["segments"]), plan["q_start"]
    for sg in c.segments:
        sg.limited = True
    c.total_T = sum(sg.T for sg in c.segments)
    c.reset()
    return c


class TemplateGrid:
    """칸 하나의 격자 템플릿들. adapt: 비전 자세에 가까운 순으로 3개까지 시도 (남는 차이만 맞춤, 길 찾기 없음)"""
    def __init__(self, ik, foups, obstacles, arm_obstacles, home, name, entries):
        self.name, self.items = name, []
        for e in entries:
            c = shell_controller(ik, foups, obstacles, arm_obstacles, home, e)
            try:
                self.items.append((e["pose"], TemplatePick(c, name, e["pose"])))
            except PlanError:
                pass
        self.timing, self.last_fix, self.used = {}, [], None

    def order(self, est_pose):
        """비전 자세에 가깝고 동작이 짧은 순으로 격자 번호"""
        p, yaw = np.asarray(est_pose[0], float), float(est_pose[1])
        Tmin = min(tp.base.total_T for _, tp in self.items)
        dist = [np.hypot(*(p[:2] - np.asarray(q[0])[:2])) / 0.010 + abs((yaw - q[1] + np.pi) % (2 * np.pi) - np.pi) / np.radians(1.25)
                + (tp.base.total_T - Tmin) / 5.0 for q, tp in self.items]
        return list(np.argsort(dist)), dist

    def adapt(self, est_pose, foups, tries=3):
        p, yaw = np.asarray(est_pose[0], float), float(est_pose[1])
        Tmin = min(tp.base.total_T for _, tp in self.items)
        dist = [np.hypot(*(p[:2] - np.asarray(q[0])[:2])) / 0.010 + abs((yaw - q[1] + np.pi) % (2 * np.pi) - np.pi) / np.radians(1.25)
                + (tp.base.total_T - Tmin) / 5.0                 # 동작이 5 s 길면 반 칸 더 먼 것과 같게 (가까운 것 중 짧은 동작)
                for q, tp in self.items]
        errs = []
        for i in np.argsort(dist)[:tries]:
            tp = self.items[i][1]
            try:
                ctrl = tp.adapt_fast(est_pose, foups)
                self.timing, self.last_fix, self.skipped = dict(tp.timing, 앞서_안된_격자=len(errs)), [], errs
                self.used = (round(float(dist[i]), 2), int(i))
                return ctrl
            except PlanError as e:
                errs.append(str(e)[:120])
        raise PlanError("격자 템플릿 모두 안 됨: " + " / ".join(errs))

