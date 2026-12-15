"""센서 전원(렌더링) 관리 — 2026-12-15 형님 지시.

  - 팔 손목 카메라(Gemini2): 적재 작업에서 사진이 필요할 때만 켬 (싣기 load · 자리 확인 slotcheck · 관찰 조사 survey).
    주행 · 하역 · 대기 중엔 끔.
  - 주행 센서(라이다 2개 + 주행 카메라): 운행 중인 AMR 은 항상 켬.
  - 충전 패드에서 대기하는 AMR 1대: 주행 센서도 모두 끔. 교대로 운행에 들어갈 때 다시 켜고,
    충전에 들어간 차는 끔 (명령: dual_driver 가 /fabflow/<팔 이름>/sensor_power 로 보냄).

  '끔' = 그 센서의 렌더 프로덕트(HydraTexture) 갱신을 멈춤 → RTX 가 그 센서를 그리지 않음 (GPU · 렌더 시간 절약).
  다시 켠 직후엔 옛 프레임이 남아 있을 수 있어 WARM_S 동안은 '아직 준비 안 됨'으로 본다 (사진 · 주행 출발 대기).

  팀 원본(native_lidar.py · peer_robot_io.py · navigation_base.py)은 안 고친다: 모듈이 import 될 때
  NativeLidar.__init__ 를 감싸 로봇 이름별로 기억만 한다 (after_import).
"""
from __future__ import annotations

import importlib.abc
import importlib.util
import json
import sys
import time

WARM_S = 0.3            # 켠 뒤 이만큼(시뮬 초) 지나야 새 프레임으로 봄 (라이다 10–20 Hz 2–3 바퀴, 카메라 수 프레임)
LIDARS = {}             # 로봇 이름(amr_01) -> 팀 NativeLidar


# ---------------------------------------------------------------------------------------------
def after_import(modname, fn):
    """modname 이 처음 import 될 때 fn(module) 을 부른다. 이미 import 됐으면 바로 부른다.
    (SimulationApp · ROS 확장보다 먼저 팀 모듈을 import 하면 Isaac 이 죽어서, import 시점까지 미룸)"""
    if modname in sys.modules:
        fn(sys.modules[modname])
        return

    class _Finder(importlib.abc.MetaPathFinder):
        def find_spec(self, name, path, target=None):
            if name != modname:
                return None
            sys.meta_path.remove(self)
            spec = importlib.util.find_spec(name)
            if spec is None or spec.loader is None:
                return spec
            orig = spec.loader.exec_module

            def exec_module(module, orig=orig):
                orig(module)
                fn(module)
            spec.loader.exec_module = exec_module
            return spec

    sys.meta_path.insert(0, _Finder())


def register_lidars():
    """팀 NativeLidar 가 만들어질 때 bridge.ns(amr_01 …) 로 기억."""
    def patch(mod):
        cls = mod.NativeLidar
        if getattr(cls, "_fbr_power", False):
            return
        orig = cls.__init__

        def init(self, stage, robot_root, bridge, *a, **k):
            orig(self, stage, robot_root, bridge, *a, **k)
            LIDARS[str(bridge.ns)] = self
        cls.__init__ = init
        cls._fbr_power = True
    after_import("native_lidar", patch)


# ---------------------------------------------------------------------------------------------
def render_toggle(handle, on):
    """렌더 프로덕트 하나 켜기/끄기. 쓴 방법 이름을 돌려줌 (못 하면 None).
    handle: rep.create.render_product 결과(HydraTexture) 또는 isaacsim LidarRtx/Camera."""
    on = bool(on)
    for h in (handle, getattr(handle, "_render_product", None)):
        ht = getattr(h, "hydra_texture", None) if h is not None else None
        if ht is not None and hasattr(ht, "set_updates_enabled"):
            ht.set_updates_enabled(on)
            return "hydra_texture"
    fn = getattr(handle, "resume" if on else "pause", None)        # 렌더는 계속, 데이터 수집만 멈춤 (대체)
    if callable(fn):
        fn()
        return "pause_resume"
    return None


class Group:
    """센서 묶음 하나 (팔 카메라 / 주행 센서)."""

    def __init__(self, name, handles):
        self.name, self.handles = name, list(handles)
        self.on, self.since, self.how = True, 0.0, None

    def set(self, on, t):
        if bool(on) == self.on:
            return False
        hows = [render_toggle(h, on) for h in self.handles]
        self.how = sorted({h for h in hows if h}) or None
        self.on, self.since = bool(on), t
        return True

    def ready(self, t):
        return self.on and t - self.since >= WARM_S


class RobotPower:
    """로봇 한 대. arm_hook = 통합 ArmHook (job · rp · node · amr · rid). 매 물리 프레임 tick(t)."""

    ARM_OPS = ("load", "slotcheck", "survey")       # 손목 카메라로 사진을 찍는 팔 작업

    def __init__(self, arm_hook, always_arm=False, log=print, log_path=None):
        self.h, self.always_arm, self.log = arm_hook, always_arm, log
        self.arm = Group("arm_camera", [arm_hook.rp])
        self.nav = None                  # 라이다는 팀 런타임이 첫 프레임 전후에 만들어서 늦게 붙임
        self.extra_nav = []              # 주행 깊이 카메라 렌더 프로덕트 (nav_cameras.NavCameras.handles)
        self.nav_want = True
        self.nav_set_t = 0.0
        self.last_pub = -1e9
        self.on_s = dict(arm_camera=0.0, nav=0.0)
        self.t_prev = None
        self.f = open(log_path, "a", encoding="utf-8") if log_path else None
        from std_msgs.msg import String
        self.String = String
        n = arm_hook.node
        n.create_subscription(String, f"{arm_hook.amr}/sensor_power", self.on_cmd, 10)
        self.pub = n.create_publisher(String, f"{arm_hook.amr}/sensor_power/state", 10)

    def on_cmd(self, msg):
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        if "nav" in d:
            self.nav_want = bool(d["nav"])

    def _nav_group(self):
        if self.nav is None and self.h.rid in LIDARS:
            nl = LIDARS[self.h.rid]
            self.nav = Group("nav", [s for _, s in nl.entries] + list(self.extra_nav))
            self.record("붙임", group="nav", sensors=[sp["id"] for sp, _ in nl.entries], cameras=len(self.extra_nav))
        return self.nav

    def record(self, what, t=None, **kw):
        line = dict(t=None if t is None else round(t, 2), robot=self.h.rid, what=what, **kw)
        if self.f:
            self.f.write(json.dumps(line, ensure_ascii=False) + "\n")
            self.f.flush()

    def tick(self, t):
        j = self.h.job
        want_arm = self.always_arm or (j is not None and j.get("op") in self.ARM_OPS)
        if self.arm.set(want_arm, t):
            self.log(f"[전원] {self.h.amr} 팔 카메라 {'켬' if want_arm else '끔'} ({self.arm.how})")
            self.record("arm_camera", t, on=want_arm, how=self.arm.how, op=j.get("op") if j else None)
        nav = self._nav_group()
        if nav is not None and nav.set(self.nav_want, t):
            self.log(f"[전원] {self.h.amr} 주행 센서(라이다·깊이 카메라) {'켬' if self.nav_want else '끔 (충전 대기)'} ({nav.how})")
            self.record("nav", t, on=self.nav_want, how=nav.how)
            self.last_pub = -1e9
        if self.t_prev is not None:
            dt = max(0.0, t - self.t_prev)
            self.on_s["arm_camera"] += dt if self.arm.on else 0.0
            self.on_s["nav"] += dt if (nav is None or nav.on) else 0.0
        self.t_prev = t
        if time.monotonic() - self.last_pub >= 1.0:  # 상태: 벽시계 1 Hz + 바뀔 때 바로 (시뮬이 느려도 driver 가 받게)
            self.last_pub = time.monotonic()
            self.pub.publish(self.String(data=json.dumps(dict(
                t=round(t, 2), nav=nav.on if nav else True, nav_ready=nav.ready(t) if nav else True,
                nav_attached=nav is not None, arm_camera=self.arm.on, on_s={k: round(v, 1) for k, v in self.on_s.items()}))))

    def nav_on(self):
        return self.nav is None or self.nav.on

    def arm_ready(self, t):
        """사진을 찍어도 되는지 (켠 뒤 WARM_S 지남)."""
        return self.arm.ready(t)


