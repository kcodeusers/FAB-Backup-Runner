"""FABMOVER 랙 FOUP -> 선반 빈칸 픽앤플레이스 판단 (v2, 2026-12-12)

계획(plan) 을 시작 전에 다 만들고(UR 해석 IK · 충돌 검사 · 경로 탐색), 실행 중에는 시간에 따라 관절값만 냄
    한 FOUP 옮기기 = 다가가기 -> 손잡이 틈에 손가락 넣기 -> 오므리며 고정 손가락 쪽으로 붙이기(잡기) -> 들기 -> 빼기
                    -> 옮기기 -> 넣기 -> 내리기 -> 벌리며 떼기(놓기) -> 손 빼기
    넣기 · 빼기 · 들기 · 내리기: 손목 직선 경로 (1 cm 마다 IK)
    다가가기 · 옮기기 (경로 탐색):
        FOUP 을 세운 채 수평으로 잡는 자세는 UR 에서 항상 관절2+3+4 = 일정, 관절6 = 일정 ("세운 자세 묶음")
        -> 묶음 안에서는 (관절1, 2, 3, 5) 4개만 자유. 이 4차원 공간의 어떤 점도 FOUP 이 정확히 수평
        옮기기(짐 있음): 이 4차원 공간에서 RRT-Connect -> 기울어짐이 구조적으로 0
        다가가기(빈손): 같은 묶음이면 4차원, 아니면 6차원 관절 공간에서 RRT-Connect
        찾은 경로는 지름길 줄이기 -> 이동 평균으로 모서리 다듬기 -> 길이 기준 고르게 다시 나눔 -> 한 번의 최소 저크 시간
        (v1 은 경유점마다 멈췄다 감. v2 는 옮기기 한 번이 멈춤 없이 이어짐)
    작업 순서대로 탐색, 막히면 앞 작업의 다른 해(손목 방향 s · IK 해)로 되돌아감(백트래킹)
    충돌: 그리퍼(실측 상자) · 옮기는 FOUP · 팔(팀 충돌 메시 외곽 상자)을 선반 · 랙 · 차체 · 다른 FOUP 과 분리축 검사
    관절: 하드 한계의 80 % 안(G.JOINT_LIM), 속도는 W_MAX(정격의 1/3 ~ 1/2) 이하
v1(경유점 후보 나열) 은 controllers/archive/rack_shelf_controller_v1_20261212.py
"""
from dataclasses import dataclass, field

import numpy as np
from isaacsim.core.api.controllers import BaseController

from common import fabmover2 as G
from common.arm_load import static_ratio

LIFT = 0.015            # 받침에서 띄우는 높이 (선반 핀 8 mm 위)
BACK = 0.19             # 넣기 전 물러난 거리 (손가락 끝이 FOUP 앞면보다 3.3 cm 앞)
BACK_PICK = BACK        # 집는 쪽(선반 · 장비 Pod) 넣기 전 · 빼기 후 거리. 템플릿은 0.30 으로 늘림 (선반 근처를 Pod 기준 직선으로, 2026-12-13)
RETREATS = (0.12, 0.08, 0.04, 0.0)   # 놓은 뒤 더 물러남 (3 cm 만 빼고 돌면 손가락 끝이 방금 놓은 FOUP 을 침). 특이점이면 줄임
STEP = 0.01             # 직선 경로 IK 간격 (m)
JSTEP = np.radians(1.5)  # 관절 경로 검사 간격
V_LINE = 0.10           # 넣기 · 빼기 속도 (m/s)
V_UPDOWN = 0.04         # 들기 · 내리기 속도
W_MAX = np.radians([45, 45, 55, 70, 70, 90])   # 빈손 관절 최고 속도 (UR16e 정격 120/180°/s 의 1/3 ~ 1/2)
CARRY_SCALE = 0.7       # 짐 들고는 W_MAX · A_MAX 의 70 %
A_MAX = np.radians([150, 150, 200, 250, 250, 300])   # 관절 최고 가속도 (°/s²). 넘으면 그 구간 시간을 늘림
MJ_PEAK = 1.875         # 최소 저크 곡선의 최고 속도 / 평균 속도
T_GRIP = 1.0            # 오므리기 · 벌리기 시간
T_MIN = 0.5
JUMP = np.radians(10.0)  # 직선 경로 1 cm 에서 이보다 크게 바뀌면 갈래가 바뀐 것
MARGIN_GRIP = 0.008     # 그리퍼 ~ 주변 여유
MARGIN_FOUP = 0.004     # 옮기는 FOUP ~ 주변 여유 (바닥은 7 mm 줄여 받침 · 핀 위에 앉은 상태 허용)
MARGIN_ARM = 0.01       # 팔 ~ 주변 여유 (팔 상자는 충돌 메시 외곽이라 이미 넉넉함)
import os as _os
# 잡는 방향: s=+1 이면 손목 +x(몸체 +x 면)가 위, s=-1 이면 아래. 카메라를 몸체 위에 달면 카메라 면이 항상 위로 오게 고정 (FAB_GRIP_S)
S_ALLOWED = tuple(int(v) for v in _os.environ.get("FAB_GRIP_S", "1,-1").split(","))
if _os.environ.get("FAB_J2_LIM"):      # 격자 만들 때만: 어깨(관절2)를 이 각도(°) 안으로 — 뒤로 크게 젖힌 자세(-160° 대)는 랙에 8 mm 어긋나게 놓임 (동쪽 선반 첫 열, 2026-12-14)
    G.JOINT_LIM[1] = np.radians(float(_os.environ["FAB_J2_LIM"]))
MARGIN_SELF = 0.015     # 팔 자기충돌 여유: 계획은 겉모양 메시 15 mm, 검증(tools/self_interference.py)은 5 mm (2026-12-12 #26)
TAU_USE = 0.80          # 관절 정적 토크 / 한계 상한 (관절 각도 80 % 규칙과 같은 뜻, common/arm_load.py 가정 질량)
EASE_ELBOW = 1.0        # 대안 점수: 팔꿈치가 권장(144°) 넘은 만큼(rad) 시간 비율 벌점
EASE_TAU = 1.0          # 대안 점수: 토크 비율 0.6 넘은 만큼 시간 비율 벌점
RRT_ITERS = 3000
RRT_STEP = np.radians(10.0)
RRT_TRIES = 4          # 경로 탐색을 여러 번 해 가장 짧은 것
N_OPT = 6               # 작업마다 남겨 두는 대안 수 (백트래킹용)
N_PLACE_PRE = int(_os.environ.get("FAB_PLACE_PRE", "3"))   # 목적지 넣기 전 자세 후보를 가까운 순으로 몇 개까지 볼지 (랙 아래층 S2 는 먼 후보만 됨, 2026-12-14)


def minjerk(u):
    u = min(max(u, 0.0), 1.0)
    return u * u * u * (10 - 15 * u + 6 * u * u)


def sample(pts, x):
    """점 열 pts 의 실수 위치 x 값. Catmull-Rom (속도 연속) — 선형 보간은 점마다 꺾여 가속도가 튐"""
    n = len(pts)
    if n == 1:
        return pts[0]
    i = min(int(x), n - 2)
    t = x - i
    p0, p1, p2, p3 = pts[max(i - 1, 0)], pts[i], pts[i + 1], pts[min(i + 2, n - 1)]
    t2, t3 = t * t, t * t * t
    return 0.5 * ((2 * p1) + (-p0 + p2) * t + (2 * p0 - 5 * p1 + 4 * p2 - p3) * t2 + (-p0 + 3 * p1 - 3 * p2 + p3) * t3)


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def fam(q):
    """세운 자세 묶음: (관절2+3+4, 관절6)"""
    return np.array([q[1] + q[2] + q[3], q[5]])


def u_of(q):
    return np.asarray(q, float)[[0, 1, 2, 4]]


def q_of(u, f):
    return np.array([u[0], u[1], u[2], f[0] - u[1] - u[2], u[3], f[1]])


@dataclass
class Segment:
    label: str
    qs: np.ndarray                   # (N, 6) — forward() 가 최소 저크로 이 점들을 따라감 (점 간격이 고르면 속도도 고름)
    grips: np.ndarray                # (N,)
    T: float
    event: tuple = None              # ("attach"|"detach", FOUP 이름) — 구간 끝에서
    foups: list = field(default_factory=list)


class PlanError(Exception):
    pass


def _short(n):
    """arm_upper_arm_link -> upper_arm (replace("arm_") 는 forearm 의 arm_ 까지 지워 'forelink' 가 됐음)"""
    n = n[4:] if n.startswith("arm_") else n
    return n[:-5] if n.endswith("_link") else n


_BISECT = {}


def _bisect_order(n):
    """1..n-1 을 끝점 먼저, 그다음 이분 순서로 (0 은 이미 검사한 시작점이라 뺌)"""
    if n not in _BISECT:
        out, seen, q = [n - 1], {0, n - 1}, [(0, n - 1)]
        while q:
            nq = []
            for lo, hi in q:
                if hi - lo < 2:
                    continue
                m = (lo + hi) // 2
                if m not in seen:
                    seen.add(m)
                    out.append(m)
                nq += [(lo, m), (m, hi)]
            q = nq
        _BISECT[n] = out
    return _BISECT[n]


class Collider:
    """장애물 상자 묶음: 세계 축 정렬 상자로 한꺼번에 거른 뒤 분리축 검사"""

    def __init__(self, items):
        self.names = [n for n, _ in items]
        self.obbs = [o for _, o in items]
        self.C = np.array([o[0] for o in self.obbs]).reshape(-1, 3)
        self.E = np.array([np.abs(o[1]) @ o[2] for o in self.obbs]).reshape(-1, 3)

    def hit_many(self, boxes, margin):
        """[(이름, obb)] 여러 상자를 한 번에: 세계 축 정렬 상자 거르기를 (상자 x 장애물) 행렬로 -> 처음 닿는 (상자 이름, 장애물 이름)"""
        if not self.obbs or not boxes:
            return None
        c = np.array([b[1][0] for b in boxes])
        e = np.array([np.abs(b[1][1]) @ b[1][2] for b in boxes])
        m = np.all(np.abs(self.C[None] - c[:, None]) <= self.E[None] + e[:, None] + margin, axis=2)
        for k, i in zip(*np.nonzero(m)):
            if G.obb_overlap(boxes[k][1], self.obbs[i], margin):
                return boxes[k][0], self.names[i]
        return None

    def hit(self, box, margin):
        if not self.obbs:
            return None
        c, R, h = box
        e = np.abs(R) @ h
        m = np.all(np.abs(self.C - c) <= self.E + e + margin, axis=1)
        for i in np.flatnonzero(m):
            if G.obb_overlap(box, self.obbs[i], margin):
                return self.names[i]
        return None


class RackShelfController(BaseController):
    def __init__(self, ik, jobs, foups, obstacles, arm_obstacles, home_pose, log=print, seed=0, return_home=True,
                 swap_same_level=True):
        """ik: G.UrIK (세계 기준, calibrate_links 했으면 실제 팔 메시 상자 사용), jobs: [(FOUP, 목적지 이름, (p, yaw))]
        foups: {이름: (p 바닥 가운데, yaw)} 지금 자리, obstacles: [(이름, obb)] 그리퍼 · FOUP 이 피할 것
        arm_obstacles: 팔 링크가 피할 것, home_pose: (P, yaw) 시작 · 대기 때 손이 "잡고 있는" 가상 FOUP 자세
        swap_same_level: 정한 칸이 막히면 같은 층의 다른 목적지 칸과 바꿔 봄 (층마다 개수는 그대로).
          실제로 쓴 배정은 self.jobs 에 다시 들어감 (sweep4 실패 2/111 = 아래 랙 → 엇갈린 칸, 2026-12-12)"""
        super().__init__(name="rack_shelf")
        self.ik, self.jobs, self.log = ik, jobs, log
        self.foups0 = {k: (np.asarray(p, float), float(y)) for k, (p, y) in foups.items()}
        self.obs, self.arm_obs = Collider(obstacles), Collider(arm_obstacles)
        self.arm_base = ik.Tb[:3, 3].copy()
        self.home_pose = home_pose
        self.rng = np.random.default_rng(seed)
        self.return_home = return_home
        self.swap_same_level = swap_same_level
        self.use_links = hasattr(ik, "link_off")
        self.selfc = None
        if self.use_links:
            from common.self_collision import SelfCollider
            sc = SelfCollider(ik, clear=MARGIN_SELF)
            self.selfc = sc if sc.ok() else None
        self.stats = {"검사한 자세": 0, "RRT 노드": 0, "백트래킹": 0, "칸 바꿈": 0}
        self._plan_all()
        self._limit_accel()
        self.total_T = sum(sg.T for sg in self.segments)
        self.t_seg, self.i_seg = 0.0, 0
        self.events = []
        self.done = False

    # ================= 기하 =================
    def _pose(self, P, yaw, s, y, back=0.0, dz=0.0):
        return G.wrist_target(np.asarray(P, float) + [0, 0, dz], yaw, s, y, back)

    def _sols(self, p, R, ref, family=None):
        """해 목록 (ref 쪽으로 감은 값, 관절 한계 80 % 안). family 를 주면 그 묶음(2π 차이 없이 같은 값)만, 가까운 순"""
        out = []
        for q, _ in self.ik.solve(p, R):
            q = ref + wrap(q - ref)
            if family is not None:
                d = fam(q) - family
                if abs(wrap(d[0])) > 1e-3 or abs(wrap(d[1])) > 1e-3:
                    continue
                q[3] -= round(d[0] / (2 * np.pi)) * 2 * np.pi      # 합이 2π 다르면 관절4 로 맞춤
                q[5] -= round(d[1] / (2 * np.pi)) * 2 * np.pi
            if np.any(np.abs(q) > G.JOINT_LIM):
                if family is not None:
                    continue
                q = np.where(q > G.JOINT_LIM, q - 2 * np.pi, np.where(q < -G.JOINT_LIM, q + 2 * np.pi, q))   # 한 바퀴 반대쪽 표현
                if np.any(np.abs(q) > G.JOINT_LIM):
                    continue
            out.append(q)
        out.sort(key=lambda q: np.abs(q - ref).max())
        return out

    def _foup_from_wrist(self, q, s, y):
        p, R = self.ik.fk(q)
        Rfw, pfw = G.foup_in_wrist(s, y)
        Rf = R @ Rfw
        return p + R @ pfw, float(np.arctan2(Rf[1, 0], Rf[0, 0])), Rf

    def _foup_obb(self, P, yaw, shrink_bottom=0.0):
        lo, hi = G.FOUP_BOX
        return G.box_to_obb(np.asarray(lo) + [0, 0, shrink_bottom], hi, G.rotz(yaw), np.asarray(P, float))

    def _foup_parts(self, P, yaw):
        R, t = G.rotz(yaw), np.asarray(P, float)
        parts = [([-0.11625, -0.127, 0.0], [0.11625, 0.127, 0.015]),                       # 바닥판
                 ([-G.BODY_HALF_W, -0.112, 0.015], [G.BODY_HALF_W, 0.112, 0.213])]           # 몸체 + 문
        for lo, hi in (([0.15125, -0.011, 0.0425], [0.16625, 0.011, 0.1675]),               # 막대
                       ([0.10625, -0.011, 0.035], [0.15875, 0.011, 0.05]),                  # 아래 팔
                       ([0.10625, -0.011, 0.16], [0.15875, 0.011, 0.175])):                 # 위 팔
            parts.append((np.array(lo), np.array(hi)))
            parts.append((np.array([-hi[0], lo[1], lo[2]]), np.array([-lo[0], hi[1], hi[2]])))
        return Collider([("잡을 FOUP", G.box_to_obb(a, b, R, t)) for a, b in parts])

    def _arm_obbs(self, q):
        """팔 링크 상자: calibrate_links 했으면 팀 충돌 메시 외곽, 아니면 DH 막대 근사"""
        if self.use_links:
            # 툴 어댑터 · 그리퍼 고정부 실제 메시는 자기충돌(SelfCollider)에만. 주변 검사는 맞춰 둔 그리퍼 상자(gripper_boxes)로
            return [(_short(n), o) for n, o in self.ik.link_obbs(q)
                    if n not in ("arm_shoulder_link", "tool_adapter", "gripper_fixed", "gripper_moving")]
        T = self.ik.Tb @ self.ik.Bd
        pts = []
        for i in range(6):
            T = T @ G._dh(q[i], G.UR_D[i], G.UR_A[i], G.UR_ALPHA[i])
            pts.append(T[:3, 3].copy())
        out = []
        for a, b, nm in ((pts[0], pts[1], "upper_arm"), (pts[1], pts[2], "forearm"), (pts[2], pts[3], "wrist_1"), (pts[3], pts[4], "wrist_2")):
            d = b - a
            L = np.linalg.norm(d)
            x = d / max(L, 1e-9)
            tmp = np.array([0, 0, 1.0]) if abs(x[2]) < 0.9 else np.array([1.0, 0, 0])
            y = np.cross(x, tmp)
            y /= np.linalg.norm(y)
            out.append((nm, G.obb((a + b) / 2, np.column_stack([x, y, np.cross(x, y)]), [L / 2 + 0.05, 0.065, 0.065])))
        return out

    # ================= 충돌 검사 =================
    def _bad(self, q, g, ctx):
        """한 자세 검사 -> 이유 문자열 or None. ctx: dict(carried, s, others, target)"""
        self.stats["검사한 자세"] += 1
        if np.any(np.abs(q) > G.JOINT_LIM + 1e-9):
            return "관절 한계(80 %) 넘음"
        p, R = self.ik.fk(q)
        others, target = ctx["others"], ctx.get("target")
        grip = [(bn, G.box_to_obb(a, b, R, p)) for bn, (a, b) in G.gripper_boxes(g).items()]
        h = self.obs.hit_many(grip, MARGIN_GRIP) or others.hit_many(grip, MARGIN_GRIP) or \
            (target.hit_many(grip, 0.002) if target is not None else None)
        if h:
            return f"그리퍼 {h[0]} - {h[1]}"
        arm = self._arm_obbs(q)
        h = self.arm_obs.hit_many(arm, MARGIN_ARM) or others.hit_many(arm, MARGIN_ARM)
        if h:
            return f"팔 {h[0]} - {h[1]}"
        self._q_now = q
        h = self._self_hit(arm, grip)
        if h:
            return f"자기충돌 {h}"
        r = static_ratio(self.ik, q, ctx["carried"])
        if np.any(r > TAU_USE):
            j = int(np.argmax(r))
            return f"관절{j + 1} 토크 {r[j] * 100:.0f} % (> {TAU_USE * 100:.0f} %)"
        if ctx["carried"]:
            P, yaw, Rf = self._foup_from_wrist(q, ctx["s"], G.Y_GRIP)
            if Rf[2, 2] < np.cos(np.radians(0.5)):
                return f"FOUP 기울어짐 {np.degrees(np.arccos(min(1.0, Rf[2, 2]))):.1f}°"
            fo = self._foup_obb(P, yaw, 0.007)
            h = self.obs.hit(fo, MARGIN_FOUP) or others.hit(fo, MARGIN_FOUP)
            if h:
                return f"옮기는 FOUP - {h}"
            for an, ab in arm:
                if an != "wrist_2" and G.obb_overlap(fo, ab, 0.0):
                    return f"옮기는 FOUP - 팔 {an}"
        return None

    def _self_hit(self, arm, grip):
        """팔 자기충돌: 이웃이 아닌 링크끼리 + 그리퍼와 위팔 · 아래팔 · 손목1 (2026-12-12 화면에서 손목이 위팔에 파묻힘)"""
        if self.selfc is not None:                          # 실제 겉모양 메시 기준 (common/self_collision.py)
            h = self.selfc.hit(self._q_now)
            return None if h is None else f"{h[0]} - {h[1]}"
        if not self.use_links:
            return None
        rank = {"upper_arm": 1, "forearm": 2, "wrist_1": 3, "wrist_2": 4, "wrist_3": 5, "tool_adapter": 6, "gripper_fixed": 7}
        parts = [(rank[n], n, o) for n, o in arm if n in rank] + [(7, "그리퍼 " + n, o) for n, o in grip]
        for i in range(len(parts)):
            for j in range(i + 1, len(parts)):
                (ra, na, oa), (rb, nb, ob) = parts[i], parts[j]
                if abs(ra - rb) < 2:
                    continue
                if G.obb_overlap(oa, ob, MARGIN_SELF):
                    return f"{na} - {nb}"
        return None

    def _check(self, qs, grips, ctx, label):
        for k, (q, g) in enumerate(zip(qs, grips)):
            why = self._bad(q, g, ctx)
            if why:
                raise PlanError(f"{why} ({label} {k}/{len(qs)})")

    def _ctx(self, name, foups, carried, s, target_at=None):
        others = Collider([(f"FOUP {n}", self._foup_obb(p, y)) for n, (p, y) in foups.items() if n != name])
        target = None if target_at is None else self._foup_parts(*target_at)
        return dict(carried=carried, s=s, others=others, target=target)

    # ================= 직선 구간 =================
    def _line(self, q0, P, yaw, s, y, b0, b1, z0, z1, grip, label, ctx, v, event=None):
        """손목 직선: FOUP(가상) 자세 P, yaw 기준 뒤로 b, 위로 z 만큼. -> (Segment, 끝 q)"""
        n = max(2, int(np.ceil(max(abs(b1 - b0), abs(z1 - z0)) / STEP)) + 1)
        us = np.linspace(0, 1, n)
        qs, ref = [], q0
        for k, u in enumerate(us):
            p, R = self._pose(P, yaw, s, y, b0 + (b1 - b0) * u, z0 + (z1 - z0) * u)
            sol = self._sols(p, R, ref, fam(ref))
            if not sol:
                d = p - self.arm_base
                raise PlanError(f"IK 없음 ({label} {k}/{n}: 손목 반지름 {np.hypot(d[0], d[1]):.2f} 높이 {d[2]:+.2f})")
            if k > 0 and np.abs(sol[0] - ref).max() > JUMP:
                raise PlanError(f"관절 튐 {np.degrees(np.abs(sol[0] - ref).max()):.0f}° ({label})")
            qs.append(sol[0])
            ref = sol[0]
        qs = np.array(qs)
        grips = np.full(n, grip)
        self._check(qs, grips, ctx, label)
        L = max(abs(b1 - b0), abs(z1 - z0))
        return Segment(label, qs, grips, self._timing(qs, ctx["carried"], L, v), event), qs[-1]

    def _grip_move(self, q0, P, yaw, s, y0, y1, g0, g1, label, event=None):
        """오므리기 · 벌리기: 손가락 벌림과 함께 손목을 집는 축으로 5 mm 옮김"""
        us = np.linspace(0, 1, 6)
        qs, ref = [], q0
        for u in us:
            p, R = self._pose(P, yaw, s, y0 + (y1 - y0) * u)
            sol = self._sols(p, R, ref, fam(ref))
            if not sol:
                raise PlanError(f"IK 없음 ({label})")
            qs.append(sol[0])
            ref = sol[0]
        return Segment(label, np.array(qs), g0 + (g1 - g0) * us, T_GRIP, event), qs[-1]

    def _timing(self, qs, carried, length=0.0, v=1.0):
        w = W_MAX * (CARRY_SCALE if carried else 1.0)
        dq = np.abs(np.diff(qs, axis=0)).sum(axis=0) if len(qs) > 1 else np.zeros(6)
        return max(T_MIN, MJ_PEAK * max(float(np.max(dq / w)), length / v))

    # ================= 관절 경로 탐색 =================
    def _transit(self, q0, q1, g, ctx, label):
        """q0 -> q1 충돌 없는 관절 경로 Segment. 짐이 있거나 같은 묶음이면 세운 자세 4차원 공간에서"""
        same = bool(np.all(np.abs(fam(q0) - fam(q1)) < 1e-3))   # _sols 와 같은 허용값. allclose(atol=1e-6) 은 합이 0 근처일 때 IK 오차(5e-6 rad)에도 "다름" (랙 S2 못 넣던 원인, 2026-12-14)
        if ctx["carried"] and not same:
            raise PlanError(f"옮기는 중 묶음이 다름 ({label})")
        if same:
            f = fam(q0)
            a, b, to_q = u_of(q0), u_of(q1), (lambda x, f=f: q_of(x, f))
            lim = G.JOINT_LIM[[0, 1, 2, 4]]
        else:
            a, b, to_q = np.asarray(q0, float), np.asarray(q1, float), (lambda x: x)
            lim = G.JOINT_LIM
        lo, hi = -lim, lim
        span = np.radians(150)
        lo = np.maximum(lo, np.minimum(a, b) - span)        # 어깨가 엉뚱하게 한 바퀴 돌지 않게 탐색 범위를 두 끝 근처로
        hi = np.minimum(hi, np.maximum(a, b) + span)
        why = {}

        def ok(x):
            r = self._bad(to_q(x), g, ctx)
            if r:
                why[r] = why.get(r, 0) + 1
            return r is None

        def edge(x, y):
            # 검사 순서만 이분(끝 -> 가운데 -> 1/4 ...): 닿는 곳을 일찍 찾음. 검사하는 점 집합은 같아 결과 동일
            n = max(2, int(np.ceil(np.abs(y - x).max() / JSTEP)) + 1)
            return all(ok(x + (y - x) * (k / (n - 1))) for k in _bisect_order(n))

        if not ok(a) or not ok(b):
            raise PlanError(f"끝 자세가 닿음: {next(iter(why), '')} ({label})")
        best = None
        for _ in range(RRT_TRIES):                              # 여러 번 찾아 (지름길 줄인 뒤) 시간 기준 가장 짧은 경로
            path = self._rrt(a, b, ok, edge, lo, hi)
            if path is None:
                break
            path = self._shortcut(path, edge)
            w = W_MAX[[0, 1, 2, 4]] if len(a) == 4 else W_MAX
            L = sum(float(np.max(np.abs(y - x) / w)) for x, y in zip(path, path[1:]))
            if best is None or L < best[0]:
                best = (L, path)
            if len(path) == 2:
                break
        if best is None:
            top = sorted(why.items(), key=lambda kv: -kv[1])[:2]
            raise PlanError(f"경로 없음 ({label}): " + ", ".join(f"{k} x{v}" for k, v in top))
        path = best[1]
        dense = self._smooth(path, ok)
        pieces = [dense] if dense is not None else \
            [self._resample(self._densify([x, y]), np.ones(len(x))) for x, y in zip(path, path[1:])]
        out = []
        for i, pc in enumerate(pieces):
            qs = np.array([to_q(x) for x in pc])
            lab = label if len(pieces) == 1 else f"{label} ({i + 1}/{len(pieces)})"
            out.append(Segment(lab, qs, np.full(len(qs), g), self._timing_path(qs, ctx["carried"])))
        return out

    def _rrt(self, a, b, ok, edge, lo, hi):
        if edge(a, b):
            return [a, b]
        trees = [[a], [b]]
        parents = [[-1], [-1]]
        for it in range(RRT_ITERS):
            r = self.rng.uniform(lo, hi)
            ta, tb = (0, 1) if it % 2 == 0 else (1, 0)
            new = self._extend(trees[ta], parents[ta], r, ok, edge)
            if new is None:
                continue
            while True:                                         # 반대 나무를 new 쪽으로 계속 뻗음
                k = self._extend(trees[tb], parents[tb], trees[ta][new], ok, edge)
                if k is None:
                    break
                if np.abs(trees[tb][k] - trees[ta][new]).max() < 1e-9:
                    pa = self._trace(trees[ta], parents[ta], new)
                    pb = self._trace(trees[tb], parents[tb], k)
                    path = pa + pb[::-1][1:]
                    self.stats["RRT 노드"] += len(trees[0]) + len(trees[1])
                    return path if ta == 0 else path[::-1]
        self.stats["RRT 노드"] += len(trees[0]) + len(trees[1])
        return None

    def _extend(self, nodes, parents, target, ok, edge):
        arr = np.array(nodes)
        i = int(np.argmin(np.abs(arr - target).max(axis=1)))
        d = target - nodes[i]
        m = np.abs(d).max()
        x = np.array(target, float) if m <= RRT_STEP else nodes[i] + d * (RRT_STEP / m)
        if not edge(nodes[i], x):
            return None
        nodes.append(x)
        parents.append(i)
        return len(nodes) - 1

    @staticmethod
    def _trace(nodes, parents, k):
        """뿌리 -> k 순서"""
        out = []
        while k >= 0:
            out.append(nodes[k])
            k = parents[k]
        return out[::-1]

    def _shortcut(self, path, edge):
        path = list(path)
        for _ in range(250):
            if len(path) <= 2:
                break
            i, j = sorted(self.rng.choice(len(path), 2, replace=False))
            if j - i < 2:
                continue
            if edge(path[i], path[j]):
                path = path[:i + 1] + path[j:]
        return path

    def _densify(self, path, step=np.radians(1.0)):
        out = [path[0]]
        for x, y in zip(path, path[1:]):
            n = max(1, int(np.ceil(np.abs(y - x).max() / step)))
            out += [x + (y - x) * u for u in np.linspace(0, 1, n + 1)[1:]]
        return np.array(out)

    def _resample(self, pts, w):
        """시간 기준 길이(관절별 |dq|/w 의 최대)로 고르게 다시 나눔 -> forward 의 최소 저크가 경로 전체에 고르게 걸림"""
        d = np.abs(np.diff(pts, axis=0)) / w
        ds = np.concatenate([[0.0], np.cumsum(d.max(axis=1))])
        if ds[-1] < 1e-9:
            return pts[[0, -1]]
        n = max(2, int(np.ceil(ds[-1] / 0.02)) + 1)          # 0.02 s 분량마다 한 점
        t = np.linspace(0, ds[-1], n)
        return np.array([np.interp(t, ds, pts[:, j]) for j in range(pts.shape[1])]).T

    def _smooth(self, path, ok):
        """모서리 다듬기: 꺾인 경로를 3차 B-스플라인(가속도까지 연속)으로. 스플라인은 꺾인 점을 안쪽으로 깎으므로
        닿으면 조절점을 더 촘촘히 넣어(경로에 더 붙게) 다시. 끝까지 닿으면 꺾인 경로 그대로"""
        from scipy.interpolate import BSpline
        path = np.array(path)
        w = W_MAX[[0, 1, 2, 4]] if path.shape[1] == 4 else W_MAX
        if len(path) <= 2:
            return self._resample(self._densify(path), w)
        ctrl = path
        for _ in range(4):
            m = len(ctrl)
            k = min(3, m - 1)
            t = np.concatenate([np.zeros(k), np.linspace(0, 1, m - k + 1), np.ones(k)])
            spl = BSpline(t, ctrl, k)
            L = np.abs(np.diff(ctrl, axis=0)).max(axis=1).sum()
            pts = spl(np.linspace(0, 1, max(20, int(np.ceil(L / np.radians(0.5))))))
            if all(ok(v) for v in pts[1:-1]):
                return self._resample(pts, w)
            dense = [ctrl[0]]                                    # 조절점 촘촘히: 변마다 1/4 · 1/2 · 3/4 점 추가
            for x, y in zip(ctrl, ctrl[1:]):
                dense += [x + (y - x) * u for u in (0.25, 0.5, 0.75, 1.0)]
            ctrl = np.array(dense)
        self.stats["다듬기 실패"] = self.stats.get("다듬기 실패", 0) + 1
        return None                                            # -> 꺾인 점마다 멈추는 조각들로

    def _timing_path(self, qs, carried):
        w = W_MAX * (CARRY_SCALE if carried else 1.0)
        d = np.abs(np.diff(qs, axis=0)) / w
        S = float(d.max(axis=1).sum()) if len(qs) > 1 else 0.0
        return max(T_MIN, MJ_PEAK * S)

    # ================= 작업 계획 =================
    def _job_options(self, name, dst_name, dst, q_now, foups):
        """이 작업을 하는 방법 후보들 [(시간, [Segment], 끝 q, s)] (빠른 순, 최대 N_OPT)"""
        P0, yaw0 = foups[name]
        P1, yaw1 = np.asarray(dst[0], float), float(dst[1])
        opts, reasons = [], []
        # 2번째 바퀴(alt): 첫 바퀴가 전부 실패했을 때만, 같은 자세의 관절1 한 바퀴 반대쪽 표현으로 다시.
        # 랙에서 집을 때 지금 자세에 가까운 표현(예 273°)은 넣는 직선 도중 관절 한계를 넘어 '관절 튐'이 됨 (-87° 면 됨. 선반 반납, 2026-12-14)
        # 3번째 바퀴(bp 짧게): 그래도 없으면 집기 전 물러난 거리를 3 cm 줄임. 랙 S3 에서 집을 때 19 cm 물러난 자세가 팔이 닿는 경계라
        # Pod 가 차체 뒤쪽으로 1 mm 만 어긋나도 그 자세의 해 절반이 사라짐 (어긋나게 실린 Pod 반납 실패, 2026-12-14)
        for alt, bp, s in [(a_, b_, s_) for a_, b_ in ((False, BACK_PICK), (True, BACK_PICK), (True, BACK_PICK - 0.03)) for s_ in S_ALLOWED]:
            if alt and opts:
                break
            p, R = self._pose(P0, yaw0, s, G.Y_INSERT, bp)
            sols = self._sols(p, R, q_now)
            if alt:
                # 관절1 · 5 · 6 의 한 바퀴 다른 표현 (관절5 -258° 는 다가가는 길이 막히고 102° 는 열림: 랙 S2 반납)
                turns = [np.array([a1, 0, 0, 0, a5, a6]) * 2 * np.pi for a1 in (0, -1, 1) for a5 in (0, -1, 1) for a6 in (0, -1, 1) if (a1, a5, a6) != (0, 0, 0)]
                sols = [q + t for q in sols for t in turns if np.all(np.abs(q + t) <= G.JOINT_LIM)]
                sols.sort(key=lambda q: np.abs(q - q_now).max())
            for q_pre in sols:
                try:
                    segs = []
                    c_pick = self._ctx(name, foups, False, s, (P0, yaw0))
                    c_carry = self._ctx(name, foups, True, s)
                    # 잡기 쪽 직선들 (경로 탐색보다 싸서 먼저)
                    sg, q = self._line(q_pre, P0, yaw0, s, G.Y_INSERT, bp, 0.0, 0, 0, G.Q_INSERT, f"{name} 넣기", c_pick, V_LINE)
                    segs.append(sg)
                    sg, q = self._grip_move(q, P0, yaw0, s, G.Y_INSERT, G.Y_GRIP, G.Q_INSERT, G.Q_SQUEEZE, f"{name} 잡기", ("attach", name))
                    segs.append(sg)
                    sg, q = self._line(q, P0, yaw0, s, G.Y_GRIP, 0, 0, 0, LIFT, G.Q_SQUEEZE, f"{name} 들기", c_carry, V_UPDOWN)
                    segs.append(sg)
                    sg, q_out = self._line(q, P0, yaw0, s, G.Y_GRIP, 0, bp, LIFT, LIFT, G.Q_SQUEEZE, f"{name} 빼기", c_carry, V_LINE)
                    segs.append(sg)
                    # 목적지 넣기 전 (같은 묶음)
                    p1, R1 = self._pose(P1, yaw1, s, G.Y_GRIP, BACK, LIFT)
                    place_pres = self._sols(p1, R1, q_out, fam(q_out))
                    if not place_pres:
                        raise PlanError("목적지 넣기 전 자세에 같은 묶음 해 없음")
                    err, after, carry = None, None, None
                    for q_pp in place_pres[:N_PLACE_PRE]:
                        try:
                            after = self._place(name, foups, s, P1, yaw1, q_pp)
                            carry = self._transit(q_out, q_pp, G.Q_SQUEEZE, c_carry, f"{name} 옮기기")
                            err = None
                            break
                        except PlanError as e:
                            err = e
                    if err is not None:
                        raise err
                    approach = self._transit(q_now, q_pre, G.Q_INSERT, c_pick, f"{name} 다가가기")
                    allsegs = approach + segs + carry + after[0]
                    for x in allsegs:
                        self._limit_seg(x)                      # 후보 비교도 가속도 제한 뒤 시간으로
                    T = sum(x.T for x in allsegs)
                    opts.append((T * self._ease_penalty(allsegs), allsegs, after[1], s))
                except PlanError as e:
                    reasons.append(f"s={s:+d} 해 {np.degrees(q_pre).round().astype(int).tolist()}: {e}")
                if len(opts) >= N_OPT:
                    break
            if len(opts) >= N_OPT:
                break
        opts.sort(key=lambda o: o[0])
        return opts, reasons

    def _ease_penalty(self, segs):
        """집기 · 넣기 쉬운 쪽 우선: 시간에 곱할 벌점 (1 = 벌점 없음). 팔꿈치 권장 넘음 · 토크 여유 작음"""
        mid = (G.Q_INSERT + G.Q_SQUEEZE) / 2
        el, tr = 0.0, 0.0
        for sg in segs:
            for i in range(0, len(sg.qs), max(1, len(sg.qs) // 6)):
                q = sg.qs[i]
                el = max(el, abs(q[2]) - G.JOINT_LIM_REC[2])
                tr = max(tr, float(static_ratio(self.ik, q, sg.grips[i] > mid).max()))
        return 1.0 + EASE_ELBOW * max(0.0, el) + EASE_TAU * max(0.0, tr - 0.6)

    def _place(self, name, foups, s, P1, yaw1, q_pp):
        """목적지에서: 넣기 -> 내리기(끝에서 떼기) -> 놓기 -> 손 빼기. -> ([Segment], 끝 q)"""
        segs = []
        placed = dict(foups)
        c_carry = self._ctx(name, foups, True, s)
        sg, q = self._line(q_pp, P1, yaw1, s, G.Y_GRIP, BACK, 0.0, LIFT, LIFT, G.Q_SQUEEZE, f"{name} 선반 넣기", c_carry, V_LINE)
        segs.append(sg)
        sg, q = self._line(q, P1, yaw1, s, G.Y_GRIP, 0, 0, LIFT, 0.0, G.Q_SQUEEZE, f"{name} 내리기", c_carry, V_UPDOWN, ("detach", name))
        segs.append(sg)
        sg, q = self._grip_move(q, P1, yaw1, s, G.Y_GRIP, G.Y_INSERT, G.Q_SQUEEZE, G.Q_INSERT, f"{name} 놓기")
        segs.append(sg)
        placed[name] = (P1, yaw1)
        c_out = self._ctx(name, placed, False, s, (P1, yaw1))
        err = None
        for rt in RETREATS:
            try:
                sg, q2 = self._line(q, P1, yaw1, s, G.Y_INSERT, 0.0, BACK + rt, 0, 0, G.Q_INSERT, f"{name} 손 빼기", c_out, V_LINE)
                segs.append(sg)
                return segs, q2
            except PlanError as e:
                err = e
        raise err

    def _home_sols(self):
        out = []
        for s in (1, -1):
            p, R = G.wrist_target(self.home_pose[0], self.home_pose[1], s, G.Y_INSERT)
            out += self._sols(p, R, np.zeros(6))
        out.sort(key=lambda q: np.abs(q).max())
        return out

    def _plan_all(self):
        homes = self._home_sols()
        if not homes:
            raise PlanError("대기 자세 IK 없음")
        ctx0 = self._ctx(None, self.foups0, False, 1)
        homes = [h for h in homes if self._bad(h, G.Q_INSERT, ctx0) is None]
        if not homes:
            raise PlanError("대기 자세가 모두 닿음")
        last_reasons = []
        for q_home in homes[:4]:
            res = self._dfs(0, q_home, dict(self.foups0), last_reasons, ())
            if res is None:
                continue
            segs, q_end, assign = res
            if [d for _, d, _ in assign] != [d for _, d, _ in self.jobs]:
                self.stats["칸 바꿈"] += 1
                self.log("[PLAN] 칸 배정 바꿈: " + ", ".join(f"{n}->{d}" for n, d, _ in assign))
            self.jobs = list(assign)
            if self.return_home:
                fin = dict(self.foups0)
                for n, d, (p, y) in self.jobs:
                    fin[n] = (np.asarray(p, float), float(y))
                for qh in sorted(homes, key=lambda h: np.abs(h - q_end).max()):
                    try:
                        segs += self._transit(q_end, qh, G.Q_INSERT, self._ctx(None, fin, False, 1), "대기 자세로")
                        break
                    except PlanError as e:
                        self.log(f"[PLAN] 대기 자세 복귀 후보 실패: {e}")
            self.q_start = q_home
            self.segments = segs
            return
        raise PlanError("모든 시작 자세에서 실패\n    " + "\n    ".join(last_reasons[:12]))

    def _dst_candidates(self, k, used):
        """작업 k 의 목적지 후보: 정한 칸 먼저, 그다음 같은 층(높이 5 cm 안)의 아직 안 쓴 칸"""
        name, d0, p0 = self.jobs[k]
        pool = [(d, p) for _, d, p in self.jobs if d not in used]
        first = [(d, p) for d, p in pool if d == d0]
        if not self.swap_same_level:
            return first
        z0 = float(np.asarray(p0[0])[2])
        return first + [(d, p) for d, p in pool if d != d0 and abs(float(np.asarray(p[0])[2]) - z0) < 0.05]

    def _dfs(self, k, q_now, foups, last_reasons, used):
        if k == len(self.jobs):
            return [], q_now, []
        name = self.jobs[k][0]
        for dst_name, dst in self._dst_candidates(k, used):
            opts, reasons = self._job_options(name, dst_name, dst, q_now, foups)
            if not opts:
                last_reasons[:] = [f"{name} -> {dst_name}: 모든 경우 실패"] + reasons
                self.log(f"[PLAN] {name} -> {dst_name}: 실패 ({len(reasons)}가지) — 다른 칸 · 앞 작업으로")
                continue
            for T, segs, q_end, s in opts:
                self.log(f"[PLAN] {name} -> {dst_name}: s={s:+d}, 구간 {len(segs)}개, {T:.1f} s")
                nxt = dict(foups)
                nxt[name] = (np.asarray(dst[0], float), float(dst[1]))
                rest = self._dfs(k + 1, q_end, nxt, last_reasons, used + (dst_name,))
                if rest is not None:
                    return segs + rest[0], rest[1], [(name, dst_name, dst)] + rest[2]
                self.stats["백트래킹"] += 1
        return None

    def _seg_va(self, sg, dt=1 / 120):
        """구간 하나를 재생 시간으로 샘플해 관절별 최대 속도 · 가속도 (rad/s, rad/s²)"""
        n = max(3, int(np.ceil(sg.T / dt)) + 1)
        ts = np.linspace(0, sg.T, n)
        xs = np.array([minjerk(t / sg.T) for t in ts]) * (len(sg.qs) - 1)
        q = np.array([sample(sg.qs, x) for x in xs])
        h = ts[1] - ts[0]
        v = np.diff(q, axis=0) / h
        a = np.diff(v, axis=0) / h
        return np.abs(v).max(axis=0), np.abs(a).max(axis=0)

    def _limit_accel(self):
        for sg in self.segments:
            self._limit_seg(sg)

    def _limit_seg(self, sg):
        """관절 가속도가 A_MAX 를 넘으면 시간을 늘림 (가속도 ∝ 1/T²). 짐 들고는 A_MAX 의 70 %"""
        if getattr(sg, "limited", False):
            return
        sg.limited = True
        if True:
            carried = sg.grips[0] > (G.Q_INSERT + G.Q_SQUEEZE) / 2 and sg.grips[-1] > (G.Q_INSERT + G.Q_SQUEEZE) / 2
            amax = A_MAX * (CARRY_SCALE if carried else 1.0)
            for _ in range(6):
                v, a = self._seg_va(sg)
                r = float(np.max(a / amax))
                if r <= 1.0:
                    break
                sg.T *= np.sqrt(r) * 1.02

    # ================= 검증 =================
    def profile(self, dt=1 / 60):
        """재생과 같은 시간으로 관절 속도 · 가속도 · 값 최댓값 (°/s, °/s², °)"""
        keep = (self.t_seg, self.i_seg, self.done, list(self.events))
        self.reset()
        qs = []
        while not self.done:
            qs.append(self.forward(dt)[0])
        self.t_seg, self.i_seg, self.done, self.events = keep
        qs = np.array(qs)
        v = np.diff(qs, axis=0) / dt
        a = np.diff(v, axis=0) / dt
        return np.degrees(np.abs(v).max(axis=0)), np.degrees(np.abs(a).max(axis=0)), np.degrees(np.abs(qs).max(axis=0))

    # ================= 실행 =================
    def forward(self, dt):
        """-> (팔 관절 6, 그리퍼 q, 지금 구간 이름). 구간 끝 사건은 self.events 에"""
        if self.i_seg >= len(self.segments):
            self.done = True
            sg = self.segments[-1]
            return sg.qs[-1], sg.grips[-1], "끝"
        sg = self.segments[self.i_seg]
        self.t_seg += dt
        x = minjerk(self.t_seg / sg.T) * (len(sg.qs) - 1)
        q, g = sample(sg.qs, x), float(sample(sg.grips, x))
        label = sg.label
        if self.t_seg >= sg.T:
            if sg.event:
                self.events.append(sg.event)
            self.i_seg += 1
            self.t_seg = 0.0
            q, g = sg.qs[-1], sg.grips[-1]
        return q, g, label

    def reset(self):
        self.t_seg, self.i_seg, self.done = 0.0, 0, False
        self.events = []
