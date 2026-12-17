"""AMR 한 대의 주행 두뇌: 감지 → (필요할 때만) 전역 재계획 → 지역 회피 → 안전 정지 → 도킹.

    nav = Navigator("fabmover_01", mode="fusion", traffic=tm)
    nav.set_goal((5.065, 4.6, math.pi/2))
    # 매 센서 프레임
    nav.perception.lidar(lidar, pose, ranges, angle_min, angle_inc, t)
    nav.perception.depth(cam, pose, depth_img, t)
    # 10 Hz 제어
    v, w = nav.step(t, pose, v_now, w_now)

상태
  UNDOCK  장비 앞처럼 회전할 자리가 없으면 먼저 직진/후진으로 빠져나옴
  DRIVE   비용장 + 지역 회피로 접근점까지 (장애물 생기면 그 자리에서 우회 경로)
  ALIGN   접근점에서 목표 방향으로 제자리 회전 (회전해도 안전한 자리로 접근점을 잡아 둠)
  DOCK    목표 정차 위치까지 저속 직선 진입 (0.3 m/s)
  YIELD   다른 AMR에게 양보 대기 / RETREAT 교착 풀려고 옆으로 비킴
  ARRIVED 도착
전역 재계획 조건: 목표 바뀜 · 새 동적 장애물(격자 버전 변경) 후 경로가 막힘 · 교통 띠 바뀜 · 1초 주기
"""
from __future__ import annotations

import copy
import math
import os
import time

import numpy as np

from .costmap import CostMap
from .local_planner import LocalPlanner, Moving
from .perception import Perception
from .planner import GlobalPlanner, corridor_cost
from . import corr_time as CT
from .robot_model import RobotModel, load_robot
from .traffic import Shared, TrafficManager, predict
from . import holonomic as HOLO
from . import split_speed as SPLIT
from . import goal_brake as GB


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


W_PROF_K = float(os.environ.get("FBR_WPROF_K", "0.5"))      # 제자리 회전 감속 계획 비율 (팀 원본 0.8) - _w_prof 참고

# 전역 경로 벽 근접 가중 (칸 비용 1 + W_PROX·근접²). 시험용 덮어쓰기 FBR_WPROX
W_PROX = float(os.environ.get("FBR_WPROX", "3.0"))
# semi_fab 2026-12-16 길 짜기 여유 (FAB_PLAN_*). 팀 planner.py 는 그대로 두고 여기서 물려받아 고침
#   R_HARD_EXTRA: 차체 반폭에 더하는 금지 반지름 (기본 0.10 = 팀 값). 장비 면에 바짝 붙은 길(틈 0~3 cm 로 스침)을 띄움
#   PLAN_SOFT: 길을 곧게 펴는 단계(_shortcut)가 고정 지도만 보고 '다른 로봇 자리 · 도킹 줄' 비용을 무시하던 것을 막음
#              (split55_hz2 t=178 s: 도킹한 amr_01 의 도킹 줄을 가로질러 2 cm 앞을 지남. 비용 40 을 줬지만 펴는 단계에서 직선으로 이어 버림)
ALIGN_LONG = os.environ.get("FAB_ALIGN_LONG", "1") == "1"     # 정렬 회전이 막히면 반대(먼) 쪽으로 돌기
APPR_SLIDE = os.environ.get("FAB_APPR_SLIDE", "1") == "1"    # 접근점에서 돌 자리가 있으면 옆걸음으로 들어가서 돎
R_HARD_EXTRA = float(os.environ.get("FAB_PLAN_RHARD_EXTRA", "0.10"))
PLAN_SOFT = os.environ.get("FAB_PLAN_SOFT", "0") == "1"
PLAN_BODY = os.environ.get("FAB_PLAN_BODY", "0") == "1"
PLAN_BODY_GAP = float(os.environ.get("FAB_PLAN_BODY_GAP", "0.08"))
_nb = [float(v) for v in os.environ.get("FAB_NAV_BOUNDS", "").split(",") if v.strip()]
NAV_BOUNDS = _nb if len(_nb) == 4 else None            # 실행기 허용 구역 [x0, x1, y0, y1] (런처가 작업표의 reservation 에서 넣어 줌)
NAV_BOUNDS_MARGIN = float(os.environ.get("FAB_NAV_BOUNDS_MARGIN", "0.4"))
BACKUP_V = float(os.environ.get("FBR_BACKUP_V", "0.45"))              # 지나온 길 되짚어 빠지는 속도 m/s (12-17: 0.25 -> 0.45)
PLAN_SOFT_CUT = float(os.environ.get("FAB_PLAN_SOFT_CUT", "8.0"))

# 지역 회피의 기준 방향: 경로 위 당근점(CARROT_M 앞) 쪽 (FBR_REF=plan 이면 예전: 계획 시작점 → 다음 점 방향)
TIME_COST = os.environ.get("FBR_TIMECOST", "0") == "1"    # 시간 기반 통로 선택 (위 정체 · 아래 뚫림이면 아래)
WIDE_GAIN = float(os.environ.get("FBR_WIDE_GAIN", "0.18"))
JAM_W = float(os.environ.get("FBR_JAM_W", "6.0"))
HYST = 0.1
REF_CARROT = os.environ.get("FBR_REF", "plan") == "carrot"   # 당근점은 시험용: 방향 오차 거의 안 줄고(12°→11°) 연습 맵 시험이 해시 시드 따라 실패
CARROT_M = float(os.environ.get("FBR_CARROT", "1.5"))
# 사람 근처 감속: 다가오는 움직이는 물체가 PPL_R 안이면 PPL_V 까지 (시험용 덮어쓰기 FBR_PPL_R · FBR_PPL_V)
PPL_R = float(os.environ.get("FBR_PPL_R", "3.0"))
PPL_V = float(os.environ.get("FBR_PPL_V", "0.5"))

class _SoftAwarePlanner(GlobalPlanner):
    """곧게 펼 때 추가 비용(다른 로봇 자리 · 도킹 줄 · 사람 띠)이 큰 칸을 직선으로 가로지르지 않게 함."""

    def plan_field(self, goal_xy, extra=None):
        self._extra = extra
        return super().plan_field(goal_xy, extra)

    def _clear_line(self, a, b, r):
        if not super()._clear_line(a, b, r):
            return False
        if PLAN_BODY and not self._body_line(a, b):
            return False
        e = getattr(self, "_extra", None)
        if e is None:
            return True
        n = max(2, int(math.dist(a, b) / self.g.res))
        i, j = self.g.idx(np.linspace(a[0], b[0], n), np.linspace(a[1], b[1], n))
        i, j = np.clip(i, 0, self.g.nx - 1), np.clip(j, 0, self.g.ny - 1)
        v = e[i, j]
        return bool(v.max() <= max(PLAN_SOFT_CUT, float(v[0]), float(v[-1])) + 1e-6)   # 이미 비싼 곳에서 나오는 · 들어가는 선은 허용

    # ---- 차체 모양(직사각형: 앞 0.59 · 뒤 1.19 · 폭 0.74 m) 반영 (FAB_PLAN_BODY=1). 길 찾기는 반지름 r_hard 원으로만 봄 ----
    def _body_line(self, a, b):
        """a->b 직선을 그 방향으로 선 차체로 따라가 봤을 때 외곽이 지도에 PLAN_BODY_GAP 안으로 들어가지 않는가."""
        lp = getattr(self, "_lp", None)
        L = math.dist(a, b)
        if lp is None or L < 0.3:
            return True
        n = max(2, int(L / 0.2) + 1)
        P = np.stack([np.linspace(a[0], b[0], n), np.linspace(a[1], b[1], n), np.full(n, math.atan2(b[1] - a[1], b[0] - a[0]))], -1)
        R = lp.rect_world(P)
        return bool(self.cm.dist_at(R[..., 0], R[..., 1]).min() > PLAN_BODY_GAP)

    def _turn_ok(self, prev, p, q):
        """prev->p 로 와서 p->q 로 꺾을 때, p 에서 차체가 도는 동안 꼬리가 지도를 쓸지 않는가."""
        lp = getattr(self, "_lp", None)
        if lp is None or prev is None or math.dist(prev, p) < 0.05 or math.dist(p, q) < 0.05:
            return True
        y0 = math.atan2(p[1] - prev[1], p[0] - prev[0])
        dy = math.atan2(math.sin(math.atan2(q[1] - p[1], q[0] - p[0]) - y0), math.cos(math.atan2(q[1] - p[1], q[0] - p[0]) - y0))
        if abs(dy) < math.radians(12):
            return True
        k = int(abs(dy) / math.radians(8)) + 2
        P = np.stack([np.full(k, p[0]), np.full(k, p[1]), y0 + np.linspace(0.0, dy, k)], -1)
        R = lp.rect_world(P)
        return bool(self.cm.dist_at(R[..., 0], R[..., 1]).min() > PLAN_BODY_GAP)

    def _shortcut(self, pts):
        if not PLAN_BODY:
            return super()._shortcut(pts)
        if len(pts) <= 2:
            return pts
        out, i = [pts[0]], 0
        while i < len(pts) - 1:
            j = len(pts) - 1
            prev = out[-2] if len(out) >= 2 else None
            while j > i + 1 and not (self._clear_line(pts[i], pts[j], self.r_hard + 0.25) and self._turn_ok(prev, pts[i], pts[j])):
                j -= 1
            out.append(pts[j])
            i = j
        return out


class Navigator:
    # 명령 소비자가 차체 옆 속도(nav.vy → Twist.linear.y)를 실제로 보내는지. 기본 False:
    # 옆 속도를 버리는 소비자(예: integ/fbr_nav_node.py 는 linear.x · angular.z 만 발행)에서 병진이 켜지면
    # 검사한 궤적과 실제 움직임이 달라진다 → 그런 곳에선 병진을 쓰지 않는다. NavFleet(시뮬 · Isaac)은 vy 까지 적분하므로 True.
    lateral_cmd = False

    def __init__(self, name: str, mode: str = "fusion", robot: RobotModel | None = None,
                 traffic: TrafficManager | None = None, replan_period=1.0):
        self.name = name
        # 로봇마다 사본: 적재 무게에 따라 가감속을 바꾸므로 (함대가 한 객체를 같이 쓰면 서로 영향)
        self.robot = copy.copy(robot or load_robot())
        self.base_dyn = (self.robot.v_max, self.robot.acc, self.robot.acc_w)
        self.payload_kg = 0.0
        self.cm = CostMap(robot_height=self.robot.height)
        self.perception = Perception(self.robot, mode, self.cm)
        self.gp = (_SoftAwarePlanner if (PLAN_SOFT or PLAN_BODY) else GlobalPlanner)(self.cm, r_hard=self.robot.half_w + R_HARD_EXTRA, w_prox=W_PROX)
        self.lp = LocalPlanner(self.robot, self.cm, self.gp)
        self.gp._lp = self.lp                        # 길 펴기에서 실제 차체 외곽(rect_world)으로 검사 (FAB_PLAN_BODY)
        self.traffic = traffic
        self.replan_period = replan_period
        self.state = "IDLE"
        self.goal = None
        self.approach = None
        self.plan: list = []
        self.last_plan_t = -1e9
        self.plan_version = -1
        self.corr_key = None
        self.hot = False
        self.loaded = False
        # estops = 안전정지 '제어 주기 수'(0.1 s), estop_ev = 안전정지 '횟수'(들어간 순간만 셈)
        # stops/stop_s = 주행 중 멈춤 횟수·시간 (0.5 s 넘게 선 경우, 제자리 회전·정렬·도킹 제외), dist = 달린 거리
        self.stats = {"replans": 0, "plan_ms": [], "step_ms": [], "estops": 0, "yield_s": 0.0, "blocked_s": 0.0,
                      "recoveries": 0, "estop_ev": 0, "stops": 0, "stop_s": 0.0, "dist": 0.0, "drive_s": 0.0}
        self._estop_on = False
        self._still_s = 0.0
        self.retreat_goal = None
        self.t_last = None
        self.info = {}
        self.undock_dir = None
        self.flow: list = []           # 최근 30 s 동안 움직이는 물체(사람·카트)가 지나간 자리 (t, x, y)
        self.flow_t = -1e9
        self.stall_ref = None          # (t, x, y, th) 마지막으로 '움직였다'고 본 시각·자세
        self.escape_until = -1e9       # 이 시각까지 막힘 탈출 기동
        self.depart = None             # 이번 목표를 받은 자리 (나가는 차 판단)
        self.trail: list = []          # 지나온 자리 (x, y, 진행 부호) — 막히면 되짚어 빠져나온다
        self.dyn_wait_t = -1e9         # 마지막으로 '사람·물체가 비키기를 기다린' 시각
        self.last_stall = None         # (t, x, y) 직전 복구

    # ---- 목표 -----------------------------------------------------------------
    LOAD_MAX_KG = 20.0             # POD 4칸 × FOUP 5 kg

    def set_payload(self, kg):
        """적재 무게(kg)에 맞춰 가감속·최고속도를 보수적으로. 사양에 적재 한계가 없어 제안값:
        만재(20 kg)일 때 가감속·각가속 ×0.7, 최고속도 ×0.8 (웨이퍼 보호, 급정지 감속은 안전장치라 그대로)."""
        kg = max(0.0, min(self.LOAD_MAX_KG, float(kg)))
        self.payload_kg = kg
        f = kg / self.LOAD_MAX_KG
        v, a, aw = self.base_dyn
        self.robot.v_max, self.robot.acc, self.robot.acc_w = v * (1 - 0.2 * f), a * (1 - 0.3 * f), aw * (1 - 0.3 * f)
        self.loaded = kg > 0

    def set_goal(self, goal, hot=False, loaded=False, payload_kg=None, approach_only=False):
        """approach_only: 팀 실행기 연동 — 목표 자세(팀 approach)까지 가서 그 방향으로 서면 끝(ARRIVED).
        마지막 도킹(approach → dock)은 팀 실행기가 한다."""
        self.goal = tuple(goal)
        self.approach_only = bool(approach_only)
        if payload_kg is not None:
            self.set_payload(payload_kg)
        elif loaded != (self.payload_kg > 0):
            self.set_payload(10.0 if loaded else 0.0)    # 무게를 모르면 절반 적재로 가정
        self.hot, self.loaded = hot, self.payload_kg > 0
        self.approach = tuple(goal) if self.approach_only else self._approach_point(goal)
        self.state = "UNDOCK"
        self.depart = None
        self.undock_dir = None
        self.last_plan_t = -1e9
        self.stall_ref = None
        self.escape_until = -1e9
        self.failed_approaches = []

    def _rot_clear(self, x, y, extra=0.05):
        # 제자리 회전 원 안에 장애물이 없어야 (정적 + 지금 아는 동적)
        return float(self.cm.dist_at(x, y)) > self.robot.radius_turn + extra

    def _approach_point(self, goal, exclude=()):
        """도킹 직선의 시작점(접근점). 조건: 그 자리에서 제자리 회전 가능 + 접근점→목표 직선이 정적 장애물에 안 걸림.

        후보: 목표 뒤쪽(앞으로 진입) + 목표 앞쪽(후진 진입, 뒤가 벽에 붙은 home 같은 자리).
        점수: 옆 비킴(off)은 도킹 길이(d)에 대한 각도로 벌점 → 옆으로 비킨 접근점이면 도킹 길이를 길게 잡아
        긴 차체가 직선에 붙을 여유를 준다(짧은 거리에서 0.8 m 옆으로 꺾어 들어가 30° 비뚤게 서던 문제).
        """
        gx, gy, gyaw = goal
        c, s = math.cos(gyaw), math.sin(gyaw)
        if self.cm.dist is None:
            self.cm.update(0.0)
        best, bs = None, 1e9
        here = getattr(self, "_here", None)
        offs = [0.0, -0.3, 0.3, -0.5, 0.5, -0.8, 0.8, -1.0, 1.0, -1.2, 1.2, -1.5, 1.5]
        # 다른 AMR(격자에서는 지워 둠)이 서 있는 자리도 회전 원에 걸리면 안 됨 (home 에 선 AMR 옆에서
        # Stop00 접근점 회전이 영원히 막히던 문제)
        oc = None
        if self.traffic:
            others = self.traffic.others_now_all(self.name)
            if others:
                oc = np.concatenate([self.lp.circles_world(np.array(o)) for o in others])
        for sgn, pen in ((1, 0.0), (-1, 0.8)):            # +1 목표 뒤에서 전진 진입, −1 목표 앞에서 후진 진입
            for off in offs:
                for d in np.arange(1.3, 6.01, 0.1):
                    sc = pen + 0.3 * d + 3.0 * abs(off) / d
                    if here is not None:
                        # 지금 자리에서 가까운 쪽 진입을 고른다: 좁은 E열에서 북쪽에서 내려왔는데 남쪽 접근점을 골라
                        # 정차칸 옆을 지나 돌아 들어가느라 156 s 걸린 운반
                        xa, ya = gx - sgn * d * c - off * s, gy - sgn * d * s + off * c
                        sc += self.APPROACH_DIST_W * math.dist(here, (xa, ya))
                    if sc >= bs and d > 3.0 * abs(off) ** 0.5 + 1.3 and here is None:
                        break
                    if sc >= bs:
                        continue
                    # 옆으로 비킨 만큼 도킹 직선이 길어야 ±25° 조향 제한 안에서 줄에 붙는다
                    # (0.5 m 옆·1.3 m 길이로 후진 진입해 매번 10° 비뚤게 서던 서쪽 칸)
                    if d < 1.3 + 1.5 * abs(off):
                        continue
                    x, y = gx - sgn * d * c - off * s, gy - sgn * d * s + off * c
                    if not self._rot_clear(x, y):
                        continue
                    if oc is not None and (np.hypot(oc[:, 0] - x, oc[:, 1] - y) - self.lp.cr).min() < self.robot.radius_turn + 0.1:
                        continue
                    if any(math.dist((x, y), e[:2]) < 0.5 for e in exclude):
                        continue
                    u = np.linspace(0, 1, 20)
                    if (self.cm.dist_at(x + (gx - x) * u, y + (gy - y) * u) < self.robot.half_w + 0.05).any():
                        continue
                    best, bs = (float(x), float(y), gyaw), sc
        return best or (gx - 1.5 * c, gy - 1.5 * s, gyaw)

    # ---- 공유 정보 ------------------------------------------------------------
    def shared(self, pose, v) -> Shared:
        rem = 0.0
        pts = [pose[:2]] + list(self.plan[1:])
        for a, b in zip(pts, pts[1:]):
            rem += math.dist(a, b)
        if getattr(self, "holding", False) and self.state == "DRIVE":
            sh = Shared(self.name, tuple(pose), v, list(self.plan), self.hot, self.loaded, rem, "YIELD")
            sh.leaving = self.depart is not None and math.dist(pose[:2], self.depart) < 3.0
            return sh
        st = {"DRIVE": "DRIVE", "UNDOCK": "DRIVE", "APPROACH": "DRIVE", "ALIGN": "DRIVE", "DOCK": "DRIVE", "RETREAT": "DRIVE", "BACKUP": "DRIVE"}.get(self.state, self.state)
        plan = list(self.plan)
        if self.state in ("DOCK", "ALIGN", "APPROACH") and self.goal:
            plan = [pose[:2], self.goal[:2]]
        vy = getattr(self, "vy", 0.0)
        holo = HOLO.ON and self.lateral_cmd and st == "DRIVE" and self.state == "DRIVE" and abs(vy) > 0.05
        if holo:                                     # 병진 중: 예측 속도 = 속도 벡터 크기, 몸 방향 고정 (traffic.predict)
            v = math.hypot(v, vy)
        sh = Shared(self.name, tuple(pose), v, plan, self.hot, self.loaded, rem, st, holo=holo)
        if self.state == "ARRIVED" and getattr(self, "approach_only", False) and self.goal is not None:
            sh.lane = tuple(self.goal)                       # semi_fab 12-16: 팀 실행기가 오가는 도킹 줄 (traffic._lanes)
        sh.leaving = self.state in ("UNDOCK", "DRIVE", "RETREAT", "BACKUP") and self.depart is not None \
            and math.dist(pose[:2], self.depart) < 3.0
        return sh

    # ---- 계획 -----------------------------------------------------------------
    def _target(self):
        if self.state == "RETREAT" and self.retreat_goal:
            return self.retreat_goal
        return self.approach

    def _time_cost(self, pose):
        """경로 비용을 '시간'에 가깝게 (dual, FBR_TIMECOST=1).
        - 넓은 통로(벽에서 r_soft 넘게 떨어진 칸): 병진 · 직진 1.5 가 나와 같은 거리를 더 빨리 감 → 칸 비용 × (1 − WIDE_GAIN).
          근거: B 에서 아래(넓은) 통로 6 m 를 7.5 s, 위(좁은) 통로를 9.2 s 에 지남 (시드 1–3 × 15분) → 0.82.
        - 정체: 다른 AMR 이 느리게 가는(0.3 m/s 미만, 줄 서기 · 양보) 예측 궤적 둘레는 기다릴 시간만큼 비쌈.
        - 서 있는 사람 둘레도 비켜 줄 때까지 기다릴 수 있어 비쌈.
        - 흔들림 방지: 직전 경로 둘레를 조금 싸게 (위 ↔ 아래를 재계획마다 바꾸지 않게)."""
        g = self.gp.g
        d = self.gp._coarse_dist()
        e = np.where(d >= self.gp.r_soft, -WIDE_GAIN, 0.0)
        if self.traffic:
            for n, o in self.traffic.pred.items():
                s = self.traffic.shared.get(n)
                if n == self.name or s is None or s.state in ("ARRIVED", "IDLE", "WORK"):
                    continue
                if abs(s.v) < 0.3:
                    e = e + corridor_cost(g, np.asarray(o)[:, :2], 1.2, JAM_W)
        sp = self.standing_people()
        if sp:
            e = e + corridor_cost(g, np.array([(tr.x, tr.y) for tr in sp]), 1.5, JAM_W)
        if self.plan is not None and len(self.plan) > 1:
            pts = np.asarray(self.plan, float)
            seg = [pts[0]]
            for a_, b_ in zip(pts[:-1], pts[1:]):
                k = max(1, int(np.hypot(*(b_ - a_)) / 0.2))
                seg += [a_ + (b_ - a_) * (i / k) for i in range(1, k + 1)]
            e = e - corridor_cost(g, np.array(seg), 0.6, HYST)
        return e

    def _carrot_heading(self, pose, ahead=CARROT_M):
        """경로 위 '당근' 방향: 지금 자리를 경로(꺾은선)에 투영한 점에서 경로를 따라 ahead m 앞 점 쪽.
        예전 기준(계획 시작점 → 다음 점 방향)은 로봇이 선에서 비켜나 있어도 평행하게만 가게 해서, 곧은 길에서도
        차 방향이 경로와 계속 어긋나고(중앙 12°) 순수 직진(1.5 m/s) 조건이 거의 안 나왔다 (dual 2026-12-15)."""
        x, y = pose[0], pose[1]
        pts = [tuple(p[:2]) for p in self.plan]
        best, bi, bu = 1e9, 0, 0.0
        for i, (a, b) in enumerate(zip(pts[:-1], pts[1:])):
            dx, dy = b[0] - a[0], b[1] - a[1]
            L2 = dx * dx + dy * dy
            u = 0.0 if L2 < 1e-12 else max(0.0, min(1.0, ((x - a[0]) * dx + (y - a[1]) * dy) / L2))
            d = math.hypot(a[0] + u * dx - x, a[1] + u * dy - y)
            if d < best:
                best, bi, bu = d, i, u
        rem = ahead
        a, b = pts[bi], pts[bi + 1]
        px, py = a[0] + bu * (b[0] - a[0]), a[1] + bu * (b[1] - a[1])
        i = bi
        while True:
            b = pts[i + 1]
            seg = math.hypot(b[0] - px, b[1] - py)
            if seg >= rem or i + 2 >= len(pts):
                u = 1.0 if seg < 1e-9 else min(1.0, rem / seg)
                cx, cy = px + (b[0] - px) * u, py + (b[1] - py) * u
                break
            rem -= seg
            px, py = b
            i += 1
        if math.hypot(cx - x, cy - y) < 0.05:
            return pose[2]
        return math.atan2(cy - y, cx - x)

    def _replan(self, t, pose, force=False):
        target = self._target()
        corr = self.traffic.corridor_of(self.name) if self.traffic else None
        key = None if corr is None else (len(corr), round(float(corr[-1, 0]), 1), round(float(corr[-1, 1]), 1))
        need = force or (t - self.last_plan_t > self.replan_period) or key != self.corr_key
        if not need and self.cm.version != self.plan_version:
            need = self.gp.path_blocked([pose[:2]] + self.plan[1:4], self.robot.half_w + 0.05)
        if not need:
            return False
        t0 = time.perf_counter()
        extra = corridor_cost(self.gp.g, corr, 1.2, 25.0) if corr is not None else None
        # 다른 AMR 지금 자리: 격자에서는 지웠으니(set_mask) 전역 계획에선 비싸게 해서 옆으로 돌아가게
        if self.traffic:
            pts = [self.lp.circles_world(np.array(p)) for p in self.traffic.others_now(self.name)]
            if pts:
                e3 = corridor_cost(self.gp.g, np.concatenate(pts), self.lp.cr + self.robot.half_w + 0.35, 40.0)
                extra = e3 if extra is None else extra + e3
        # 움직이는 장애물이 1.5초 동안 갈 자리도 비싸게 (사람 앞으로 끼어들지 않게, 뒤로 돌아가게)
        mv = [tr for tr in self.perception.tracks if tr.moving]
        if mv:
            pts = np.array([(tr.x + tr.vx * k * 0.25, tr.y + tr.vy * k * 0.25) for tr in mv for k in range(7)])
            e2 = corridor_cost(self.gp.g, pts, 0.9, 6.0)
            extra = e2 if extra is None else extra + e2
        # 사람이 계속 오가는 띠(최근 30 s 이동 흔적)도 비싸게: 띠를 피해 돌아갈 길이 있으면 그쪽으로,
        # 없으면 띠를 가장 짧게(수직으로) 건너게 한다. 띠 한가운데서 서서 사람과 계속 마주치던 문제.
        if self.flow:
            fp = np.array([(fx, fy) for _, fx, fy in self.flow])
            e4 = corridor_cost(self.gp.g, fp, 0.8, self.flow_weight)
            extra = e4 if extra is None else extra + e4
        if TIME_COST:
            e5 = self._time_cost(pose)
            extra = e5 if extra is None else extra + e5
        if CT.ON:
            self.plan = CT.plan(self, t, pose, target, extra)
        else:
            self.gp.plan_field(target[:2], extra)
            self.plan = self.gp.path(pose[:2])
        self.stats["plan_ms"].append((time.perf_counter() - t0) * 1e3)
        self.stats["replans"] += 1
        self.last_plan_t = t
        self.plan_version = self.cm.version
        self.corr_key = key
        return True

    # ---- 막힘 감지 · 복구 -------------------------------------------------------
    # semi_fab 12-17: 서로 막혔을 때 빠져나오는 게 느림 (demo_1217_164540 amr_03·04 가 출발 직후 15 s 서 있음) -> 기다림 4 -> 2.5 s
    STALL_S = float(os.environ.get("FBR_STALL_S", "2.5"))

    def _check_stall(self, t, pose):
        """움직이라는 상태인데 STALL_S 동안 5 cm·5° 도 못 움직이면 복구.
        (양보 대기·안전정지 직후처럼 일부러 서 있는 경우는 제외 — 상대가 지나가면 풀린다)"""
        x, y, th = pose
        holding = getattr(self, "holding", False) and self.state == "DRIVE"
        if self.state in ("IDLE", "ARRIVED") or self.goal is None or holding:
            self.stall_ref = (t, x, y, th)
            return
        r = self.stall_ref
        if r is None or math.dist((x, y), r[1:3]) > 0.05 or abs(wrap(th - r[3])) > math.radians(5):
            self.stall_ref = (t, x, y, th)
            return
        if t - r[0] < self.STALL_S or t < self.escape_until:
            return
        # 사람·물체·다른 AMR 이 비키기를 기다리는 중이면 더 참는다 (곧 비킨다; 접근점을 바꾸면 더 멀리 돌아감)
        if t - self.dyn_wait_t < 0.5 and t - r[0] < self.DYN_PATIENCE_S:
            return
        self.stats["recoveries"] += 1
        self.stall_ref = (t, x, y, th)
        again = self.last_stall is not None and t - self.last_stall[0] < 20.0 and \
            math.dist((x, y), self.last_stall[1:]) < 0.8
        self.last_stall = (t, x, y)
        if again and self.state in ("DRIVE", "RETREAT") and len(self.trail) >= 2:
            # 같은 자리에서 또 막힘(구석에 낀 지역 최소점) → 지나온 길을 되짚어 1.5 m 빠져나온 뒤 다시 계획
            self.state = "BACKUP"
            self.backup = {"t0": t, "from": (x, y)}
            return
        if self.state in ("DOCK", "ALIGN", "APPROACH", "UNDOCK"):
            # 도킹 직선이 막혔거나 회전 자리가 없음 → 넓은 쪽으로 잠깐 빠졌다가 접근점부터 다시.
            # 같은 접근점에서 두 번 막히면 다른 접근점(반대 방향 진입 포함)으로 바꾼다.
            if self.state != "UNDOCK":
                self.failed_approaches = getattr(self, "failed_approaches", []) + [self.approach]
                # 처음엔 지금 상황(새로 와 선 AMR 포함)으로 다시 고르고, 두 번째부터는 막혔던 점(최근 4개)을 다 뺀다
                # (막힌 두 점을 번갈아 고르며 300 s 맴돌던 문제)
                self.approach = self.approach if getattr(self, "approach_only", False) else self._approach_point(
                    self.goal, exclude=self.failed_approaches[-4:] if len(self.failed_approaches) >= 2 else ())
            self.state = "DRIVE"
            self.undock_dir = None
        # DRIVE: 지역 최소점(제자리 0 속도가 최선) → 잠깐 탈출 기동 (후진·호 포함, 여유 넓히는 쪽)
        self.escape_until = t + 2.5
        self.last_plan_t = -1e9

    flow_weight = 4.0
    DYN_PATIENCE_S = float(os.environ.get("FBR_DYN_PATIENCE_S", "8.0"))   # 12-17: 15 -> 8 s

    def _record_trail(self, pose, v):
        if self.state in ("BACKUP", "IDLE", "ARRIVED") or abs(v) < 0.02:
            return
        if not self.trail or math.dist(pose[:2], self.trail[-1][:2]) > 0.15:
            self.trail.append((pose[0], pose[1], 1 if v > 0 else -1))
            if len(self.trail) > 80:
                del self.trail[:20]

    def _backup(self, t, pose, v, w, dt):
        """지나온 길 되짚기: 왔던 방향 반대로(전진해 왔으면 후진) 순수 추종."""
        x, y, th = pose
        b = self.backup
        while self.trail and math.dist((x, y), self.trail[-1][:2]) < 0.35:
            sgn = self.trail.pop()[2]
            b["sgn"] = sgn
        done = (not self.trail or math.dist((x, y), b["from"]) > 1.5 or t - b["t0"] > 12.0)
        if done:
            self.state = "DRIVE"
            self.escape_until = t + 1.0
            self.last_plan_t = -1e9
            return self.lp._brake(v, w)
        # 0.6 m 이상 떨어진 지난 자리를 목표로 순수 추종 (뒤에 있으면 후진 호, 앞이면 전진 호)
        tgt = self.trail[-1]
        for q in reversed(self.trail):
            tgt = q
            if math.dist((x, y), q[:2]) >= 0.6:
                break
        dx, dy = tgt[0] - x, tgt[1] - y
        lx = math.cos(th) * dx + math.sin(th) * dy
        ly = -math.sin(th) * dx + math.cos(th) * dy
        L2 = max(lx * lx + ly * ly, 1e-6)
        vt = -BACKUP_V if lx < 0 else BACKUP_V
        k = 2 * ly / L2
        wt = max(-self.robot.w_max, min(self.robot.w_max, vt * k))
        if abs(vt * k) > self.robot.w_max:                 # 너무 급한 호 → 속도를 줄여 같은 곡률 유지
            vt = vt * self.robot.w_max / abs(vt * k)
        # 되짚는 길은 DWA 여유(6 cm)를 안 거친다 → 감지 물체(서 있는 사람 등) 15 cm 안으로 붙거나 스치며
        # 지나가게 되면 그만두고 평소 주행으로 (격자 5 cm 라 '가까워짐'만 보면 나란히 스치는 걸 못 잡음)
        tt = np.array([0.0, 0.4, 0.8, 1.2])
        P = np.stack([x + vt * tt * np.cos(th + wt * tt / 2), y + vt * tt * np.sin(th + wt * tt / 2), th + wt * tt], -1)
        d = self._dyn_dist(self.lp.rect_world(P))
        if ((d[1:] < 0.15) & (d[1:] <= d[0] + 1e-6)).any():
            self.state = "DRIVE"
            self.escape_until = t + 1.0
            self.last_plan_t = -1e9
            return self.lp._brake(v, w)
        return self._ramp(v, w, vt, wt, dt)

    def _record_flow(self, t):
        if t - self.flow_t < 0.5:
            return
        self.flow_t = t
        self.flow = [f for f in self.flow if t - f[0] < 30.0]
        self.flow += [(t, tr.x, tr.y) for tr in self.perception.tracks if tr.moving]

    def movers(self):
        # 움직이는 물체(걷는 사람) 예측 반경에 MOVER_PAD 여유 → 주행 중 사람과 0.3 m 이상
        # 멈춰 선 사람(한 번이라도 움직인 추적)도 STAND_PAD 만큼 둠: 전엔 정지 물체로만 봐 안전정지 0.05 m 까지 다가감
        # (Isaac 2차 통합 연속 8회차: 장비 접근점에 선 작업자 옆에서 제자리 회전, 사람 원 0.25 m 와 2 cm 겹침, 2026-12-15)
        out = []
        for tr in self.perception.tracks:
            if tr.moving:
                out.append(Moving(tr.x, tr.y, tr.vx, tr.vy, tr.r + self.MOVER_PAD))
        if self.STAND_PAD > 0:
            for tr in self.standing_people():                 # 여유를 자동으로 줄이지 않음 (2026-12-15 결정)
                out.append(Moving(tr.x, tr.y, 0.0, 0.0, tr.r + self.STAND_PAD))
        return out

    # 사람 기억: 움직이던 추적의 마지막 자리 (모든 로봇이 같이 씀: fbr_nav 노드 한 프로세스에 로봇 여럿).
    # 추적 id 는 멈추거나 가려지면 바뀌므로 id 대신 자리로 이어 붙임. 다른 AMR 이 본 걷는 사람도 사람으로 침
    # (Isaac 연속 10회차: 작업자가 걸어와 선 것을 이 로봇은 못 봐 그냥 물체로 보고 도킹 줄 옆 3 cm 로 지나감)
    PEOPLE_MEM_S = 600.0
    PEOPLE_JOIN_M = 0.5

    def person_blocked(self, pose, near=0.3):
        """도착 못 한 채 멈춘 사람 여유(STAND_PAD) 근처에 서 있으면 True — 사람 때문에 기다리는 중 (알림용)."""
        if self.state in ("ARRIVED", "IDLE"):
            return False
        return any(self._foot_dist(pose, tr.x, tr.y) < tr.r + self.STAND_PAD + near for tr in self.standing_people())

    PEOPLE_MIN_TRAVEL_M = 0.5    # 14회차: 0.7 m 걸어 도킹 뒤에 선 작업자를 못 잡아 1.9 cm 까지 후진

    def _foot_dist(self, pose, x, y):
        """점(x, y) 에서 차체 외곽 사각형까지 거리 (안이면 0)."""
        c = np.asarray(self.robot.corners(pose), float)
        p = np.array([x, y], float)
        best = 9.0
        inside = True
        for k in range(len(c)):
            a, b = c[k], c[(k + 1) % len(c)]
            ab = b - a
            u = float(np.clip(np.dot(p - a, ab) / max(float(np.dot(ab, ab)), 1e-12), 0.0, 1.0))
            best = min(best, float(np.linalg.norm(a + u * ab - p)))
            if ab[0] * (p - a)[1] - ab[1] * (p - a)[0] < 0:
                inside = False
        return 0.0 if inside else best

    def standing_people(self, t=None):
        t = (self.t_last or 0.0) if t is None else t                 # fbr_nav_node 는 도킹 중(주행 안 함)에도 시각을 넘김
        owner = self.traffic if self.traffic is not None else self        # 같은 함대(교통 관리자)의 로봇끼리만 공유
        mem = owner.__dict__.setdefault("_people_mem", [])
        start = self.__dict__.setdefault("_track_start", {})
        live = {tr.id for tr in self.perception.tracks}
        for k in [k for k in start if k not in live]:
            del start[k]
        dt = max(0.0, t - self.__dict__.get("_people_t", t))
        self._people_t = t
        for tr in self.perception.tracks:
            st = start.setdefault(tr.id, [tr.x, tr.y, 0.0, tr.x, tr.y])     # 처음 자리, 꾸준히 움직인 시간, 직전 자리
            jump = math.hypot(tr.x - st[3], tr.y - st[4]) > max(0.3, 2.0 * dt)   # 추적 번호가 다른 물체로 건너뜀
            st[3], st[4] = tr.x, tr.y
            if jump or not tr.moving:
                st[0], st[1], st[2] = tr.x, tr.y, 0.0 if jump else st[2]
                if jump:
                    continue
            else:
                st[2] += dt
            # 꾸준히 걸어간 것(1.5 s 넘게 움직이며 처음 자리에서 1 m 넘게)만 사람: 정지 물체도 로봇이 움직이며
            # 보는 면이 바뀌면 추적 중심이 흔들리거나 추적 번호가 옆 물체로 건너뛰어 '움직임'으로 잡힘
            # → 카트 · 탁자 다리를 사람으로 넓혀 길이 막힘 (test_isaac_fleet_glue, 해시 시드에 따라)
            if tr.moving and st[2] >= 1.0 and math.hypot(tr.x - st[0], tr.y - st[1]) > self.PEOPLE_MIN_TRAVEL_M:
                for m in mem:
                    if math.hypot(m[1] - tr.x, m[2] - tr.y) < self.PEOPLE_JOIN_M:
                        m[:] = [t, tr.x, tr.y]
                        break
                else:
                    mem.append([t, tr.x, tr.y])
        mem[:] = [m for m in mem if t - m[0] < self.PEOPLE_MEM_S and m[0] <= t + 1.0]
        if self.PERSON_ANY_SMALL:
            return [tr for tr in self.perception.tracks if not tr.moving and tr.r <= self.PERSON_R_ANY]
        return [tr for tr in self.perception.tracks if not tr.moving and tr.r <= 0.35 and     # 사람 크기만 (큰 덩어리 = 물체)
                any(math.hypot(m[1] - tr.x, m[2] - tr.y) < self.PEOPLE_JOIN_M for m in mem)]

    # 지도에 없는 사람 크기 덩어리(반경 0.35 m 이하)는 걷는 걸 본 적 없어도 사람으로 (STAND_PAD 여유).
    # dual 맵은 장애물이 작업자뿐(형님 결정)이라 카트 · 탁자 다리 오인 걱정이 없다. 작업대 앞에 계속 서 있던 작업자를
    # 처음 보는 로봇이 '물체'로 보고 0.06 m 여유로 0.09 m 앞까지 붙던 문제 (dual 시뮬 2026-12-15, tool7 접근점).
    # 실제 로봇에선 카메라 사람 인식이 이 역할. practice 맵(카트·탁자 있음)은 기존대로 꺼 둠.
    # 서 있는 작업자(0.5 × 0.4 m) 추적 반경이 보는 면에 따라 0.36–0.37 로 나와 0.35 기준에서 빠지던 문제
    # (dual 기준 시드 1 t=428: 사람 판정 안 돼 사람 여유 없이 차체 뒤끝이 0.09 m 까지, 2026-12-15) → dual 0.45
    PERSON_R_ANY = float(os.environ.get("FBR_PERSON_R", "0.45" if os.environ.get("FBR_MAP") == "dual" else "0.35"))
    PERSON_ANY_SMALL = os.environ.get("FBR_PERSON_ANY", "1" if os.environ.get("FBR_MAP") == "dual" else "0") == "1"

    # 기본 0.2 m (2026-12-15 결정: 안전 우선). 멈춘 사람 옆을 지나야 하는 자리에서는 그 사람이 비킬 때까지 기다린다
    # (person_blocked() 가 True → 실행기 blocked_by_person 알림). 여유를 자동으로 줄이지 않음.
    # 오프라인 3시드 × 20분: 끔 대비 사람 0.3 m 안 (주행 중) 32 → 22, 운반 101 → 104, 충돌 0
    STAND_PAD = float(os.environ.get("FBR_STAND_PAD", "0.2"))

    MOVER_PAD = 0.3
    REDOCK = True
    DOCK_V = 0.3                   # 도킹 직선 최고 속도 (m/s). 팀 실행기 최종 도킹은 0.04 — dual 시뮬은 그 값을 넣어 시간 현실화
    DIRECT_DOCK = True
    APPROACH_DIST_W = 0.15

    # ---- 제어 한 번 (10 Hz) ----------------------------------------------------
    def step(self, t, pose, v, w):
        t0 = time.perf_counter()
        # 쉬었다 다시 부를 때(작업 대기 뒤 첫 명령) t - t_last 가 수십 초라 가속 창이 무한대가 되어 0→0.9 m/s 로 튀던 문제
        dt = 0.1 if self.t_last is None else min(0.2, max(1e-3, t - self.t_last))
        self.t_last = t
        self._here = (pose[0], pose[1])
        self._pose_now = tuple(pose)
        if self.traffic:
            self.cm.set_mask([self.robot.corners(s.pose) for n, s in self.traffic.shared.items() if n != self.name])
        self.cm.clear_own(self.robot.corners(pose))
        self.perception.update(t)
        self._record_flow(t)
        self._check_stall(t, pose)
        # 비켜 서기가 15 s 안에 안 되면(그 자리가 막힘) 그만두고, 다음 교착 땐 상대가 비키게 알린다.
        # (_step 앞쪽의 보호 정지에서 먼저 돌아가 버려 RETREAT 안의 시간 확인까지 못 가던 문제)
        r0 = self.traffic.retreat.get(self.name, (t,))[0] if self.traffic else t   # 교통이 비키라고 정한 시각
        if self.state == "RETREAT" and (t - r0 > 15.0 or t - getattr(self, "retreat_t0", t) > 15.0):
            self.state = "DRIVE"
            if self.traffic:
                self.traffic.retreat_done(self.name, failed=True)
            self._replan(t, pose, force=True)
        self.info = {}
        self._record_trail(pose, v)
        s0 = self.state
        self._why = "기타"
        out = self._step(t, pose, v, w, dt)
        o0 = out
        if s0 not in ("IDLE", "ARRIVED", "FAILED"):
            ss = self.stats.setdefault("state_s", {})
            ss[s0] = ss.get(s0, 0.0) + dt
            if s0 in ("APPROACH", "ALIGN", "DOCK"):
                k = s0 + ("_정지_" + self._why if abs(out[0]) < 0.02 and abs(out[1]) < 0.02 else "_회전" if abs(out[0]) < 0.02 else "_이동")
                ss[k] = ss.get(k, 0.0) + dt
        out = self._guard(pose, v, w, out, dt)
        if HOLO.ON and self.lateral_cmd:              # 메카넘 병진(옆·대각): 명령 소비자가 옆 속도(nav.vy)를 실제로 낼 때만
            out = HOLO.apply(self, t, pose, v, w, out, dt)
        if SPLIT.active(self) and not getattr(self, "_brake_hold", False):   # semi_fab 12-16: 멈추는 거리 지킴 중에는 다시 올리지 않음                        # 순수 직진만 1.5 m/s, 그 밖은 1.0 (guard → holo → split)
            out = SPLIT.apply(self, t, pose, v, w, out, dt)
        if out != o0 and abs(out[0]) < abs(o0[0]) - 1e-3:
            self._why = "guard"
        self._kpi(out, v, dt)
        self.stats["step_ms"].append((time.perf_counter() - t0) * 1e3)
        if len(self.stats["step_ms"]) > 2000:
            del self.stats["step_ms"][:1000]
            del self.stats["plan_ms"][:max(0, len(self.stats["plan_ms"]) - 500)]
        return out

    def _kpi(self, out, v, dt):
        st = self.stats
        e = bool(self.info.get("estop"))
        if e and not self._estop_on:
            st["estop_ev"] += 1
        self._estop_on = e
        st["dist"] += abs(v) * dt
        if self.state in ("UNDOCK", "DRIVE", "APPROACH", "RETREAT", "BACKUP"):
            st["drive_s"] += dt
            if abs(out[0]) < 0.02 and abs(out[1]) < 0.05 and abs(v) < 0.05:
                prev = self._still_s
                self._still_s += dt
                if self._still_s >= 0.5:
                    if prev < 0.5:
                        st["stops"] += 1
                        st["stop_s"] += self._still_s
                        inf = self.info
                        why = ("guard" if inf.get("guard") else "yield" if inf.get("yield") else
                               "estop" if inf.get("estop") else "blocked" if inf.get("blocked") else
                               "escape" if inf.get("escape") else self.state.lower() if self.state != "DRIVE" else "dwa0")
                        sw = st.setdefault("stop_why", {})
                        sw[why] = sw.get(why, 0) + 1
                    else:
                        st["stop_s"] += dt
            else:
                self._still_s = 0.0
        else:
            self._still_s = 0.0

    def _step(self, t, pose, v, w, dt):
        x, y, th = pose
        st = (x, y, th, v, w)
        movers = self.movers()
        others = self.traffic.others_pred(self.name) if self.traffic else []
        if self.state in ("IDLE", "ARRIVED") or self.goal is None:
            return self.lp._brake(v, w)

        # 안전 정지: 다른 모든 판단보다 먼저 (도킹·정렬은 일부러 장비에 붙는 단계라 동적 장애물만 따로 봄)
        # 보호 필드에는 다른 AMR 몸(원 6개)도 넣는다 (지역 회피 결과와 상관없이 마지막 안전장치)
        amr_now = []
        if self.traffic:
            for o in self.traffic.others_now_all(self.name):
                for cx_, cy_ in self.lp.circles_world(np.array(o)):
                    amr_now.append(Moving(float(cx_), float(cy_), 0.0, 0.0, self.lp.cr + 0.10))
        if self.state not in ("DOCK", "ALIGN") and self.lp.protective_stop(st, movers + amr_now):
            self.stats["estops"] += 1
            self._why = "보호정지"
            self.info = {"estop": True}
            dv = self.robot.e_stop_dec * dt
            return (v - math.copysign(min(abs(v), dv), v), 0.0)

        if self.traffic and self.name in self.traffic.retreat and self.state not in ("RETREAT", "DOCK"):
            self._start_retreat(pose)

        if self.state == "UNDOCK":
            if self.undock_dir is None:
                self.undock_dir, self.undock_from = self._undock_direction(pose), (x, y)
                self.depart = (x, y)
            moved = math.dist((x, y), self.undock_from)
            if self.undock_dir == 0 or self._rot_clear(x, y, 0.0) or moved > 3.0:
                self.state = "DRIVE"
            else:
                vt = 0.4 * self.undock_dir if self.undock_dir > 0 else -self.robot.v_rev
                if self._dock_blocked(pose, 0.8 * self.undock_dir):
                    self.stats["blocked_s"] += dt
                    return self._ramp(v, w, 0.0, 0.0, dt)
                return self._ramp(v, w, vt, 0.0, dt)

        if self.state == "BACKUP":
            return self._backup(t, pose, v, w, dt)

        if self.state in ("DRIVE", "RETREAT"):
            target = self._target()
            dist = math.dist((x, y), target[:2])
            if self.state == "RETREAT":
                hi = self.traffic.retreat.get(self.name, (0, None))[1] if self.traffic else None
                if dist < 0.3 or (self.traffic and self.name not in self.traffic.yield_to) \
                        or t - getattr(self, "retreat_t0", t) > 15.0:
                    self.state = "DRIVE"
                    if self.traffic:
                        self.traffic.retreat_done(self.name)
                    self._replan(t, pose, force=True)
            elif dist < 1.5 and t >= self.escape_until and self._direct_dock_ok(pose):
                self.stats["direct_dock"] = self.stats.get("direct_dock", 0) + 1
                self.state = "DOCK"
                self.holding = False
                return self._ramp(v, w, min(abs(v), 0.4), 0.0, dt)
            elif dist < 0.6 and t >= self.escape_until and (dist < 0.15 or self._approach_turn_ok(pose)):
                self.state = "APPROACH"
                self.appr_block_s = 0.0
                self.holding = False
                return self.lp._brake(v, w)
            self._replan(t, pose)
            # 양보: 다시 짠 경로로도 시간상 겹치면 대기
            if self.traffic and self.state == "DRIVE" and self.name in self.traffic.yield_to:
                me = Shared(self.name, pose, v, self.plan, state="DRIVE")
                mp = predict(me, self.traffic.n, self.traffic.dt, SPLIT.v_pred(self.robot), self.robot.acc, self.robot.w_max)
                if self.traffic.must_hold(self.name, mp):
                    self.stats["yield_s"] += dt
                    self.info = {"yield": True}
                    self.holding = True
                    return self._ramp(v, w, 0.0, 0.0, dt, dec=self.robot.acc * 2)
            self.holding = False
            ref = None
            if len(self.plan) >= 2:
                if REF_CARROT:
                    ref = self._carrot_heading(pose)
                else:
                    a = self.plan[0]
                    b = self.plan[1]
                    ref = math.atan2(b[1] - a[1], b[0] - a[0])
            cap = max(GB.floor(dist), min(self.robot.v_max, GB.cap(self.robot.acc, dist, math.hypot(v, getattr(self, "vy", 0.0)), 0.1, 0.05)))
            # 속도 구역: 움직이는 물체(사람·카트)가 3 m 안이면 0.5 m/s 로 (갑자기 방향 바꿔도 설 수 있게)
            # 단, 멀어지는 물체는 제외 (지나간 사람 뒤로 빨리 건너가야 다음에 돌아오기 전에 띠를 벗어난다)
            def closing(m):
                dx, dy = x - m.x, y - m.y
                d = math.hypot(dx, dy)
                return d < 1.5 or (m.vx * dx + m.vy * dy) / max(d, 1e-6) > 0.1
            if any(math.hypot(m.x - x, m.y - y) < PPL_R and closing(m) for m in movers):
                cap = min(cap, PPL_V)
            escape = t < self.escape_until
            (vc, wc), info = self.lp.choose(st, movers, others, ref_heading=ref, v_cap=cap, escape_mode=escape)
            info["escape"] = escape
            self.info = info
            if info["blocked"]:
                # 피할 궤적이 하나도 없음 = 곧 부딪힘 → 편한 감속(0.3)이 아니라 안전정지 감속으로 바로 선다
                self.stats["blocked_s"] += dt
                if t - self.last_plan_t > 0.3:
                    self._replan(t, pose, force=True)
                return self._ramp(v, w, 0.0, 0.0, dt, dec=self.robot.e_stop_dec)
            return self._ramp(v, w, vc, wc, dt)

        if self.state == "APPROACH":
            if self._direct_dock_ok(pose):
                self.stats["direct_dock"] = self.stats.get("direct_dock", 0) + 1
                self.state = "DOCK"
                return self._ramp(v, w, min(abs(v), 0.3) * (1 if v >= 0 else -1), 0.0, dt)
            # 접근점까지 마지막 수십 cm: 방향 맞추고 저속 직진 (DWA 가 옆걸음 못 해서 맴도는 것 방지)
            ax_, ay_ = self.approach[:2]
            d = math.dist((x, y), (ax_, ay_))
            # 팀 실행기 연동이면 팀 도킹 진입 허용(12 mm)에 들도록 더 붙는다 → 팀 APPROACH_REFINEMENT 가 바로 끝남
            ao = getattr(self, "approach_only", False)
            tol = 0.010 if ao else 0.06
            if d < tol and (not ao or abs(v) < 0.02):
                self.state = "ALIGN"
                return self.lp._brake(v, w)
            hd = math.atan2(ay_ - y, ax_ - x)
            back = abs(wrap(hd - th)) > math.pi / 2 and d < 0.4
            if back:
                hd = wrap(hd + math.pi)
            err = wrap(hd - th)
            # 방향 차이가 크지 않고 아직 멀면 서지 않고 호를 그리며 맞춘다 (접근점 앞 정지·제자리 회전 줄이기)
            arc = abs(err) < math.radians(50) and d > 0.25 and not back and abs(v) > 0.05
            if abs(err) > math.radians(12) and not arc:
                if abs(v) > 0.03:
                    return self._ramp(v, w, 0.0, 0.0, dt)
                # 제자리 회전: 정렬(ALIGN)과 같이 사람 쓸림도 본다 (접근 중 회전으로 옆 작업자를 친 경우)
                people = self._sweep_hits_people(pose, err, self.movers())
                if self._sweep_hits(pose, err) or people:
                    self._why = "회전막힘" + ("_사람" if people else "")
                    self.stats["blocked_s"] += dt
                    self.dyn_wait_t = t
                    self.appr_block_s = getattr(self, "appr_block_s", 0.0) + dt
                    if not people and self.appr_block_s > 1.5 and d > 0.15:
                        # 회전 자리가 없음(좁은 E열에서 접근점 옆 0.5 m 에 서서 돌지 못해 30 s 기다리던 문제)
                        # → 다시 주행으로 접근점에 더 붙은 뒤 들어온다
                        self.appr_block_s = 0.0
                        self.state = "DRIVE"
                        self.last_plan_t = -1e9
                    return self.lp._brake(v, w)
                self.appr_block_s = 0.0
                wmax = self.robot.w_max if self._dyn_near(pose, 1.6) > 1.0 else 0.35
                return self._ramp(v, w, 0.0, math.copysign(min(wmax, self._w_prof(err)), err), dt)
            if ao:   # 마지막 몇 cm 는 넘지 않게 천천히 (정지 거리 = 제어 한 주기 + 감속)
                vt = min(0.3, 0.5 * math.sqrt(2 * self.robot.acc * max(d - 0.004, 0.0)) + 0.004) * (-1 if back else 1)
            else:
                vt = min(0.3, math.sqrt(2 * self.robot.acc * d) + 0.02) * (-1 if back else 1)
            if arc:
                vt *= max(0.3, math.cos(err))
                if self._sweep_hits(pose, 0.5 * err):
                    arc = False
                    vt = 0.0
            if self._dock_blocked(pose, d * (-1 if back else 1)):
                self._why = "직진막힘"
                self.stats["blocked_s"] += dt
                return self.lp._brake(v, w)
            wt = max(-self.robot.w_max, min(self.robot.w_max, 1.5 * err))
            # 접근점 마지막 저속 구간은 지역 회피(DWA)를 안 거쳐 사람 여유(STAND_PAD · MOVER_PAD)를 안 봤다
            # → 접근점에 선 작업자 몸 0.16 m 앞까지 0.07 m/s 로 밀고 들어감 (dual 시뮬 2026-12-15, tool7 앞)
            if self._creep_hits_people(pose, vt, wt, d, movers):
                self._why = "직진막힘_사람"
                self.stats["blocked_s"] += dt
                self.dyn_wait_t = t
                return self.lp._brake(v, w)
            return self._ramp(v, w, vt, wt, dt)

        if self.state == "ALIGN":
            err = wrap(self.goal[2] - th)
            if abs(err) < math.radians(3) and abs(w) < 0.05:
                self.state = "ARRIVED" if getattr(self, "approach_only", False) else "DOCK"
                return self.lp._brake(v, w)
            # 12-17 night_v1 amr_04 (tool4 접근점, 남쪽 벽 · 기둥까지 1.16 m < 꼬리 1.19 m): 가까운 쪽으로 돌면 꼬리가 벽을 쓸어 5분 넘게 서 있었음.
            # 가까운 쪽이 고정 물체에 막히고 먼 쪽(반대로 크게 도는 쪽)이 비어 있으면 그쪽으로 돎. 한 번 정하면 다 돌 때까지 유지
            ad = getattr(self, "_align_dir", None)
            if ad and ad[1] == self.goal and abs(err) > math.radians(10):
                if (err > 0) != (ad[0] > 0):
                    err += ad[0] * 2 * math.pi
            elif ad:
                self._align_dir = None
            elif (ALIGN_LONG and abs(err) > math.radians(10) and self._sweep_hits(pose, err)
                  and (not self._sweep_hits_dyn_only(pose, err) or getattr(self, "align_wait", 0.0) > 4.0)):   # 센서로 본 벽 때문이어도 4 s 넘게 막히면
                far = err - math.copysign(2 * math.pi, err)
                if not self._sweep_hits(pose, far) and not self._sweep_hits_people(pose, far, movers):
                    self._align_dir = (math.copysign(1.0, far), self.goal)
                    err = far
                    print(f"[정렬] {self.name} ({x:.2f},{y:.2f}) 가까운 쪽 회전이 막혀 반대로 {math.degrees(far):.0f} 도 돎", flush=True)
            people = self._sweep_hits_people(pose, err, movers)
            if people:
                self.dyn_wait_t = t
            if ((not self._rot_clear(x, y, -0.05) or self._amr_clear(self.lp.circles_world(np.array(pose))) < 2.0)
                    and self._sweep_hits(pose, err)) or people:
                if not people and self._sweep_hits_dyn_only(pose, err):
                    self.dyn_wait_t = t
                # 회전 자리 침범 → 잠깐 기다리고, 4초 넘게 막히면 돌면서 들어가는 도킹으로 넘어감
                self.stats["blocked_s"] += dt
                self.align_wait = getattr(self, "align_wait", 0.0) + dt
                # 사람·다른 AMR 때문이면 비킬 때까지 기다린다 (돌면서 들어가는 도킹은 긴 차체가 크게 휘둘려 위험)
                if self.align_wait > 4.0 and t - self.dyn_wait_t > 0.5 and not getattr(self, "approach_only", False):
                    self.align_wait = 0.0
                    self.state = "DOCK"
                return self.lp._brake(v, w)
            self.align_wait = 0.0
            wmax = self.robot.w_max if self._dyn_near(pose, 1.6) > 1.0 else 0.35    # 사람 가까이서는 천천히 돈다
            wt = math.copysign(min(wmax, self._w_prof(err)), err)
            return self._ramp(v, w, 0.0, wt, dt)

        if self.state == "DOCK":
            gx, gy, gyaw = self.goal
            c, s = math.cos(gyaw), math.sin(gyaw)
            along = (gx - x) * c + (gy - y) * s                 # 목표까지 남은 거리 (진입 방향)
            cross = -(gx - x) * s + (gy - y) * c               # 옆 오차
            if self.REDOCK and abs(along) < 0.03 and (abs(cross) > 0.06 or abs(wrap(th - gyaw)) > math.radians(4)):
                # 줄에서 벗어난 채 끝까지 옴(막힘·회피로 밀림) → 도착 처리하지 않고 접근점부터 다시
                self.stats["redock"] = self.stats.get("redock", 0) + 1
                self.failed_approaches = getattr(self, "failed_approaches", []) + [self.approach]
                self.approach = self.approach if getattr(self, "approach_only", False) else self._approach_point(self.goal)
                self.state = "DRIVE"
                self.escape_until = t + 1.0
                self.last_plan_t = -1e9
                return self.lp._brake(v, w)
            if abs(along) < 0.03:
                self.state = "ARRIVED"
                self.stats.setdefault("dock_err", []).append((round(along, 4), round(cross, 4), round(math.degrees(wrap(th - gyaw)), 2)))
                return self.lp._brake(v, w)
            # 줄에 맞게 섰고(옆 5 cm, 각 5° 안) 아직 1 m 넘게 남았고 주변 1.5 m 에 감지 물체가 없으면 0.6 m/s 까지
            # (접근점이 2–4 m 뒤라 0.3 m/s 고정이면 도킹만 운반당 7 s 넘게 걸림). 끝은 sqrt 감속으로 똑같이 들어간다.
            # 정차점 0.5 m 앞에서는 평소 도킹 속도 0.3 m/s 가 되도록 같은 감속(acc)으로 내려온다 (위치·각 정밀도).
            vcap = self.DOCK_V
            if self.DOCK_V >= 0.3 and along > 0.5 and abs(cross) < 0.05 and abs(wrap(th - gyaw)) < math.radians(5) \
                    and self._dyn_near(pose, 1.5) > 1.5:
                vcap = min(0.6 * self.robot.v_max, math.sqrt(0.09 + 2 * self.robot.acc * (along - 0.5)))
                vcap = max(0.3, vcap)
            vt = math.copysign(min(vcap, math.sqrt(2 * self.robot.acc * abs(along)) + min(0.02, vcap)), along)
            # 목표 직선 위 앞쪽 점을 따라감(pure pursuit) → 접근점이 옆으로 비켜 있어도 부드럽게 줄에 붙는다
            look = min(0.8, max(0.3, abs(along)))
            px, py = gx - c * max(abs(along) - look, 0.0) * math.copysign(1, along), gy - s * max(abs(along) - look, 0.0) * math.copysign(1, along)
            hd = math.atan2(py - y, px - x)
            if along < 0:
                hd = wrap(hd + math.pi)
            # 마지막 25 cm: 각 오차를 먼저 줄이고 옆 오차는 조금만. 후진 도킹이면 옆 오차를 줄이는 조향 방향이
            # 반대다 (예전엔 부호가 같아 후진 도킹 칸에서 각이 7–15° 틀어진 채 도착)
            wt = 1.5 * wrap(hd - th) if math.dist((x, y), (gx, gy)) > 0.25 else \
                1.5 * wrap(gyaw - th) + math.copysign(1, along) * math.atan2(1.2 * cross, 0.3) * 0.4
            # 도킹 중 몸을 크게 틀면 긴 차체 뒤쪽이 옆 물체로 휘둘린다 → 목표 방향 ±25° 안에서만 조향
            dev = wrap(th - gyaw)
            if abs(dev) > math.radians(25) and wt * dev > 0:
                wt = 0.0
            # 도킹 중 조향은 천천히: 0.4 rad/s 면 긴 차체 끝이 0.5 m/s 이하로 움직인다
            wt = max(-0.4, min(0.4, wt))
            if self._dock_blocked(pose, along):
                self.stats["blocked_s"] += dt
                self.dyn_wait_t = t
                return self.lp._brake(v, w)
            # 도킹은 장비에 일부러 붙는 단계라 정적 지도를 평소처럼 막힘으로 보지 않는다. 대신 조향하면서
            # 몸이 장비·벽을 '새로' 파고드는지는 본다 (옆으로 비킨 접근점에서 꺾어 들어가다 DOX10 을 친 S5)
            if self._dock_sweep_hits(pose, vt, wt):
                if not self._dock_sweep_hits(pose, vt, 0.0):
                    wt = 0.0
                else:
                    self.stats["blocked_s"] += dt
                    return self.lp._brake(v, w)
            return self._ramp(v, w, vt, wt, dt)
        return self.lp._brake(v, w)

    def _undock_direction(self, pose):
        """회전 공간이 없으면 앞/뒤 중 3 m 안에 회전 가능한 자리가 먼저 나오는 쪽 (+1 앞, −1 뒤, 0 필요 없음)."""
        x, y, th = pose
        if self._rot_clear(x, y, 0.0):
            return 0
        if self.gp.field is None or self.gp.goal != self._target()[:2]:
            self.gp.plan_field(self._target()[:2])
        best, bs = 0, 1e9
        for sgn in (1, -1):
            for u in np.arange(0.2, 3.01, 0.1):
                px, py = x + sgn * u * math.cos(th), y + sgn * u * math.sin(th)
                if float(self.cm.dist_at(px, py)) < self.robot.half_w + 0.1:
                    break                                   # 이 방향은 막힘
                if self._rot_clear(px, py, 0.0):
                    sc = u * (1.0 if sgn > 0 else 1.5) + float(self.gp.ctg(px, py))
                    if sc < bs:
                        best, bs = sgn, sc
                    break
        return best

    def _amr_clear(self, C):
        """내 원들(…, 6, 2) 과 다른 AMR 지금 몸 사이 최소 간격. 격자에서는 다른 AMR을 지워 두므로(set_mask)
        제자리 회전·도킹처럼 격자만 보는 동작은 이걸 따로 봐야 한다 (정렬 회전하다 옆 AMR을 친 S5 접촉)."""
        if not self.traffic:
            return 9.0
        others = self.traffic.others_now_all(self.name)
        if not others:
            return 9.0
        oc = np.concatenate([self.lp.circles_world(np.array(o)) for o in others])   # (k, 2)
        cc = C.reshape(-1, 2)
        return float(np.linalg.norm(cc[:, None] - oc[None], axis=-1).min() - 2 * self.lp.cr)

    def _sweep_hits(self, pose, err):
        x, y, th = pose
        n = max(12, int(abs(err) / math.radians(8)) + 2)        # 먼 쪽으로 도는 큰 각(180 도 넘음)도 8 도 간격으로
        angs = th + np.linspace(0, err, n)
        P = np.stack([np.full(n, x), np.full(n, y), angs], -1)
        C = self.lp.circles_world(P)
        if self._amr_clear(C) < self.lp.amr_extra:
            return True
        return bool((self.cm.dist_at(C[..., 0], C[..., 1]) - self.lp.cr < 0.03).any())

    PERSON_MARGIN = 0.25    # 제자리 회전 때 사람(감지 칸·추적)과 띄울 거리. 긴 차체 끝이 회전 중 빠르게 휘두름
    GUARD_T = 0.8

    def _guard(self, pose, v, w, out, dt):
        """마지막 안전장치 (모든 상태: 주행·회전·정렬·도킹·후진 포함).
        명령대로 0.8 s 움직일 때 실제 외곽 사각형이 감지된 물체(사람·카트, 지도 정적 물체 제외)나 움직이는 물체
        예측 위치에 0.05 m 안으로, 또는 다른 AMR 과 (0.3 m + 멈추는 거리) 안으로 '더 가까워지며' 들어가면 막는다.
        막히면 회전만 빼거나(직진/후진) 이동만 빼(제자리 회전) 안전한 쪽이 있으면 그걸로, 없으면 멈춘다.
        (도킹·정렬은 안전정지 검사를 건너뛰어 후진 도킹·제자리 회전 중 뒤에 선 작업자를 치던 문제)"""
        vc, wc = out
        if abs(vc) < 1e-3 and abs(wc) < 1e-3:       # 아주 느린 회전도 본다 (0.04 rad/s 로 조금씩 돌며 옆 AMR 에 붙던 문제)
            return out
        movers = self.movers()
        others = self.traffic.others_now_all(self.name) if self.traffic else []
        if not self._hazard(pose, v, w, vc, wc, movers, others):
            return out
        for alt in ((vc, 0.0), (0.0, wc)):
            if (abs(alt[0]) > 1e-3 or abs(alt[1]) > 1e-3) and alt != (vc, wc) and \
                    not self._hazard(pose, v, w, alt[0], alt[1], movers, others):
                return self._ramp(v, w, alt[0], alt[1], dt, dec=self.robot.e_stop_dec)
        self.stats["guard"] = self.stats.get("guard", 0) + 1
        self.dyn_wait_t = self.t_last if self.t_last is not None else 0.0
        self.info = dict(self.info, estop=abs(v) > 0.05 or abs(w) > 0.1, guard=True)
        dv, dw = self.robot.e_stop_dec * dt, 2.0 * self.robot.acc_w * dt
        return (v - math.copysign(min(abs(v), dv), v), w - math.copysign(min(abs(w), dw), w))

    def _hazard(self, pose, v, w, vc, wc, movers, others):
        x, y, th = pose
        n = 9
        tt = np.linspace(0, self.GUARD_T, n)
        ve = vc if abs(vc) > abs(v) or vc * v < 0 else v       # 가속 중이면 명령, 감속 중이면 지금 속도(보수적)
        we = wc if abs(wc) > abs(w) or wc * w < 0 else w
        ths = th + we * tt
        mid = th + we * tt / 2
        P = np.stack([x + ve * tt * np.cos(mid), y + ve * tt * np.sin(mid), ths], -1)
        R = self.lp.rect_world(P)
        d = self._dyn_dist(R)                                     # (n, 몸 둘레 점)
        for m in movers:
            mx, my = m.x + m.vx * tt[:, None], m.y + m.vy * tt[:, None]
            d = np.minimum(d, np.hypot(R[..., 0] - mx, R[..., 1] - my) - (m.r - 0.05))
        # 몸 둘레 점마다 본다: 한쪽 옆이 이미 5 cm 에 붙어 있으면 전체 최솟값이 그대로라 반대편(뒤)이
        # 서 있는 사람에게 다가가도 못 잡던 문제 (후진 중 작업자 충돌)
        if ((d[1:] < 0.05) & (d[1:] < d[0] - 1e-3)).any():      # 조금씩이라도 가까워지면 (아주 느린 회전으로 파고듦)
            return True
        if others:
            C = self.lp.circles_world(P)
            a = np.array([self._amr_clear(C[k:k + 1]) for k in (0, n // 2, n - 1)])
            need = 0.30 + v * v / (2 * self.robot.e_stop_dec) + abs(v) * 0.1 + 0.01   # 멈추는 동안 더 가는 거리까지
            if a[1:].min() < need and a[1:].min() < a[0] - 1e-3:
                return True
        return False

    def _dyn_dist(self, pts):
        """감지된(지도에 없는) 장애물까지 거리 (벽·선반 거리와 따로: 벽 옆에 선 사람도 가려지지 않게)."""
        i, j = self.cm.g.idx(pts[..., 0], pts[..., 1])
        i = np.clip(i, 0, self.cm.g.nx - 1)
        j = np.clip(j, 0, self.cm.g.ny - 1)
        return self.cm.ddist[i, j]

    def _dyn_near(self, pose, reach):
        R = self.lp.rect_world(np.array(pose))
        return float(self._dyn_dist(R).min()) if np.isfinite(self._dyn_dist(R).min()) else 9.0

    def _sweep_hits_people(self, pose, err, movers=()):
        """제자리 회전이 쓸고 갈 자리에 감지된 물체(사람 등)가 PERSON_MARGIN 안에 들어오는지.
        긴 차체 뒤끝은 회전 중 0.8 m/s 로 움직인다 → 지도 정적 물체보다 넓게 띄운다."""
        x, y, th = pose
        angs = th + np.linspace(0, err, 16)
        P = np.stack([np.full(16, x), np.full(16, y), angs], -1)
        R = self.lp.rect_world(P)
        d = self._dyn_dist(R)
        d0 = float(d[0].min())
        dm = float(d.min())
        if dm < self.PERSON_MARGIN and dm < d0 - 0.01:
            return True
        tr = abs(err) / 0.35 + 0.5
        for m in movers:
            for tk in (0.0, tr * 0.5, tr):
                mx, my = m.x + m.vx * tk, m.y + m.vy * tk
                if (np.hypot(R[..., 0] - mx, R[..., 1] - my) - m.r).min() < self.PERSON_MARGIN:
                    return True
        return False

    def _creep_hits_people(self, pose, vt, wt, d, movers=()):
        """접근점까지 저속 직진·호(vt, wt)로 남은 거리 d(+정지 여유)를 가는 동안 차체가 사람 원(반경에 여유 포함)에
        PERSON_MARGIN 보다 가까워지는지. 지금보다 멀어지는 경우(사람이 이미 붙어 있음)는 막지 않는다."""
        if not movers or abs(vt) < 1e-3:
            return False
        x, y, th = pose
        T = (d + 0.15) / max(abs(vt), 0.05)
        tt = np.linspace(0.0, min(T, 3.0), 10)
        ths = th + wt * tt
        u = np.minimum(np.abs(vt) * tt, d + 0.15) * math.copysign(1, vt)
        P = np.stack([x + u * np.cos(ths), y + u * np.sin(ths), ths], -1)
        R = self.lp.rect_world(P)
        for m in movers:
            dd = np.hypot(R[..., 0] - m.x, R[..., 1] - m.y).min(axis=1) - m.r
            if dd.min() < self.PERSON_MARGIN and dd.min() < dd[0] - 0.01:
                return True
        return False

    def _sweep_hits_dyn_only(self, pose, err):
        """회전이 막힌 이유가 감지된 물체·다른 AMR 뿐인지 (정적 지도만으로는 돌 수 있음)."""
        x, y, th = pose
        angs = th + np.linspace(0, err, 12)
        P = np.stack([np.full(12, x), np.full(12, y), angs], -1)
        C = self.lp.circles_world(P)
        i, j = self.cm.g.idx(C[..., 0], C[..., 1])
        ds = self.cm.static_dist[np.clip(i, 0, self.cm.g.nx - 1), np.clip(j, 0, self.cm.g.ny - 1)]
        return bool((ds - self.lp.cr >= 0.03).all())

    def _dock_sweep_hits(self, pose, vt, wt, T=0.6, n=7):
        x, y, th = pose
        tt = np.linspace(0, T, n)
        ths = th + wt * tt
        P = np.stack([x + vt * tt * np.cos(th + wt * tt / 2), y + vt * tt * np.sin(th + wt * tt / 2), ths], -1)
        C = self.lp.circles_world(P)
        d = (self.cm.dist_at(C[..., 0], C[..., 1]) - self.lp.cr).min(axis=1)
        return bool(d[1:].min() < 0.01 and d[1:].min() < d[0] - 0.005)

    def _approach_turn_ok(self, pose):
        """접근점 쪽으로 방향을 맞출 수 있나: 이미 거의 그쪽을 보거나(호로 맞춤) 제자리 회전 자리가 있음."""
        x, y, th = pose
        ax_, ay_ = self.approach[:2]
        hd = math.atan2(ay_ - y, ax_ - x)
        err = wrap(hd - th)
        if abs(err) > math.pi / 2 and math.dist((x, y), (ax_, ay_)) < 0.4:
            err = wrap(err + math.pi)
        if abs(err) < math.radians(50) or not self._sweep_hits(pose, err):
            return True
        # 메카넘: 지금 선 자리에서는 못 돌아도(옆 선반에 선 로봇에 0.3 m 안으로 스침) 접근점에서는 돌 자리가 있으면
        # 접근 단계로 넘긴다 -> 옆걸음으로 접근점에 들어가서 돈다. (12-17: s1·s3 에 로봇이 선 사이 s2 로 들어가던
        # amr_4 가 접근점 0.46 m 앞에서 20 초 서 있다가 뒤로 빠졌다 다시 들어감)
        if APPR_SLIDE and HOLO.ON and self.lateral_cmd and self.goal is not None:
            gy = self.goal[2]
            if not self._sweep_hits((ax_, ay_, th), wrap(gy - th)):
                return True
        return False

    def _direct_dock_ok(self, pose):
        """접근점에 서서 제자리 회전하지 않고 바로 도킹 줄로 붙어도 되나.

        도킹 줄(목표 직선) 위 진입 쪽에 있고, 옆 오차·각 오차가 작고, 남은 직선이 옆·각 오차를 줄일 만큼 길면
        DOCK 의 pure pursuit 가 ±25° 조향 안에서 줄에 붙는다 (접근 12 s + 정렬 7 s 가 운반 시간의 40%)."""
        if not self.DIRECT_DOCK or self.goal is None or self.approach is None or getattr(self, "approach_only", False):
            return False
        x, y, th = pose
        gx, gy, gyaw = self.goal
        c, s = math.cos(gyaw), math.sin(gyaw)
        along = (gx - x) * c + (gy - y) * s
        cross = -(gx - x) * s + (gy - y) * c
        a_al = (gx - self.approach[0]) * c + (gy - self.approach[1]) * s
        dev = abs(wrap(th - gyaw))
        if along * a_al <= 0 or abs(cross) > 0.5 or dev > math.radians(20):
            return False
        if abs(along) < 1.3 + 1.5 * abs(cross) + 1.5 * dev or abs(along) > abs(a_al) + 0.8:
            return False
        # 지금 자리에서 목표까지 직선이 정적 장애물에 안 걸림 (접근점에서 본 직선과 같은 기준)
        u = np.linspace(0, 1, 20)
        if (self.cm.dist_at(x + (gx - x) * u, y + (gy - y) * u) < self.robot.half_w + 0.05).any():
            return False
        if self._sweep_hits_people(pose, 0.0, self.movers()) or self._dock_blocked(pose, along):
            return False
        return True

    def _dock_blocked(self, pose, along):
        x, y, th = pose
        u = np.linspace(0, min(abs(along), 0.8), 8) * math.copysign(1, along)
        P = np.stack([x + u * math.cos(th), y + u * math.sin(th), np.full(8, th)], -1)
        C = self.lp.circles_world(P)
        # 다른 AMR: 지금보다 가까워지면서 여유(amr_extra) 안으로 들어가면 막힘
        a0, a1 = self._amr_clear(C[:1]), self._amr_clear(C[1:])
        if a1 < self.lp.amr_extra and a1 < a0 - 0.005:
            return True
        d = self.cm.dist_at(C[..., 0], C[..., 1]) - self.lp.cr
        # 정적 지도만 보면 장비 바로 앞이라 가깝다 → 동적 장애물만 본다
        dyn = self.cm.dyn if hasattr(self.cm, "dyn") else None
        if dyn is None or not dyn.any():
            return False
        i, j = self.cm.g.idx(C[..., 0], C[..., 1])
        i = np.clip(i, 0, self.cm.g.nx - 1)
        j = np.clip(j, 0, self.cm.g.ny - 1)
        di, dj = np.nonzero(dyn)
        dx, dy = self.cm.g.center(di, dj)
        dk = np.hypot(C[..., 0][..., None] - dx, C[..., 1][..., None] - dy).min(axis=(1, 2)) - self.lp.cr
        # 지금 이미 가까워도 진행하면서 더 멀어지면 막힌 게 아님 (옆 물체에 몸이 붙은 채 영원히 서 있던 문제)
        return bool(dk[1:].min() < 0.05 and dk[1:].min() < dk[0] - 0.005)

    def _start_retreat(self, pose):
        """옆 빈자리 찾기: 반경 1.5~3 m 원 위 후보 중 상대 띠에서 가장 멀고 회전 가능한 곳."""
        x, y, th = pose
        corr = self.traffic.corridor_of(self.name)
        best, bs = None, -1e9
        for r in (1.5, 2.2, 3.0):
            for a in np.linspace(-math.pi, math.pi, 16, endpoint=False):
                px, py = x + r * math.cos(a), y + r * math.sin(a)
                cl = float(self.cm.dist_at(px, py))
                if cl < self.robot.half_w + 0.3:
                    continue
                # 비켜 설 자리는 실행기의 허용 구역 안에서만 (FAB_NAV_BOUNDS, 2026-12-16): 구역을 모르고 밖으로 비켜 서다가
                # 실행기가 outside_reserved_corridor 로 멈춤 (remote1 amr_02 북쪽 y 16.69, drive1 amr_03 동쪽 x 4.40)
                if NAV_BOUNDS and not (NAV_BOUNDS[0] + NAV_BOUNDS_MARGIN <= px <= NAV_BOUNDS[1] - NAV_BOUNDS_MARGIN
                                       and NAV_BOUNDS[2] + NAV_BOUNDS_MARGIN <= py <= NAV_BOUNDS[3] - NAV_BOUNDS_MARGIN):
                    continue
                # 격자에서 지워 둔 다른 AMR 몸 위로 비켜 서면 안 됨
                if self._amr_clear(self.lp.circles_world(np.array([px, py, th]))[None]) < 0.6:
                    continue
                dc = float(np.min(np.hypot(corr[:, 0] - px, corr[:, 1] - py))) if corr is not None else 3.0
                sc = min(dc, 3.0) * 2 + min(cl, 1.5) - 0.3 * r
                if sc > bs:
                    best, bs = (px, py, th), sc
        if best is not None:
            self.retreat_goal = best
            if self.state != "RETREAT":            # 막힘 복구로 비켜 설 자리만 바꿀 땐 시작 시각 유지 (15 s 제한이 계속 미뤄지던 문제)
                self.retreat_t0 = self.t_last if self.t_last is not None else 0.0
            self.state = "RETREAT"
            self.last_plan_t = -1e9
        elif self.traffic:
            self.traffic.retreat_done(self.name)

    def _w_prof(self, err):
        """제자리 회전 속도: 각가속 한도(acc_w)의 80% 로 감속해 서는 곡선 (비례 1.2×err 는 끝 2 s 를 기어 감)."""
        # semi_fab 고침 (2026-12-15): 감속 계획 비율 0.8 -> 0.5 (FBR_WPROF_K).
        # 로봇 쪽 명령 다듬기(가속 0.2 + 저크 0.4)가 명령을 0.6 s 늦게 따라가, 0.8 로 계획하면 목표를 지나쳐 ±9° 로 끝없이 흔들림
        # (four_fabric_1 amr_02, tool7 접근점 280 s). 책상 재현: 처음 조건 420 가지 중 0.8 은 177 가지 흔들림, 0.6 이하는 0.
        # 각가속(acc_w) 자체를 낮추면 주행 중 선회가 둔해져 크게 돌다 예약 구역 밖으로 나감 (four_fabric_2) -> 여기만 고침
        k = W_PROF_K
        return min(1.2 * abs(err) + 0.05, math.sqrt(2 * k * self.robot.acc_w * abs(err))) if abs(err) < 0.05 else \
            math.sqrt(2 * k * self.robot.acc_w * abs(err)) + 0.02

    def _ramp(self, v, w, vt, wt, dt, dec=None):
        a = self.robot.acc if dec is None else dec
        v2 = v + max(-a * dt, min(a * dt, vt - v))
        w2 = w + max(-self.robot.acc_w * dt, min(self.robot.acc_w * dt, wt - w))
        return v2, w2
