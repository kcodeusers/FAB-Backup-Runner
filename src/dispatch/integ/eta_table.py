"""관제 배차용 '정차까지 예상 시간' 표 (Isaac PC, fbr_nav 주행 노드 안에서 돎).

관제는 로봇 위치도, 사람·다른 로봇도 모른다. 그 정보는 주행 노드에 있으므로 여기서 초로 바꿔 보낸다.
    /fabflow/state            (브릿지가 내보내는 관제 상태) -> 정차 목록(접근점)을 읽음
    /fabflow/amr_N/nav_eta    로봇별 {"pose": [x, y, yaw], "busy": bool, "eta_s": {정차: 초}}
    /fabflow/nav_legs         정차 -> 정차 고정 시간 {"도착 정차": {"출발 정차": 초}}
시간 = fbr_nav v3 통로 고르기(corr_time.est_time)와 같은 식: 구간별 실측 속도 + 꺾임 + 로봇 정체 + 사람 지연, 여기에 도킹 시간.
비용장은 정차마다 한 번 계산해 두고(지도는 고정) 로봇 위치에서 경로만 뽑는다. 주행 제어를 막지 않게 별도 스레드.
끄기: FAB_ETA=0
"""
import copy
import json
import math
import os
import threading
import time

from std_msgs.msg import String

import fbr_nav.corr_time as CT

DOCK_S = float(os.environ.get("FAB_ETA_DOCK_S", "30"))        # 접근점 -> 도킹 완료 (실측 25~35 s)
PERIOD = float(os.environ.get("FAB_ETA_PERIOD", "2.0"))       # 보내는 주기 (벽시계 s)
REFRESH = float(os.environ.get("FAB_ETA_REFRESH", "120"))     # 비용장 다시 계산 주기 s


class EtaTable:
    def __init__(self, node):
        self.node = node
        self.stops = {}            # 정차 -> (x, y) 접근점
        self.fields = {}           # 정차 -> (저장한 비용장, 계산한 시각)
        self.legs = {}             # 도착 정차 -> {출발 정차: 초}
        self.eta = {}              # 로봇 -> (정차별 초, 계산한 위치)
        self.gp = None
        self.cost_ms = 0.0
        self.err = None
        self.pub = {n: node.create_publisher(String, f"/fabflow/amr_{int(n.rsplit('_', 1)[1])}/nav_eta", 5)
                    for n in node.robots}
        self.pub_legs = node.create_publisher(String, "/fabflow/nav_legs", 2)
        node.create_subscription(String, "/fabflow/state", self._state, 5)
        threading.Thread(target=self._loop, daemon=True).start()
        node.get_logger().info(f"[예상 시간] 관제용 표 준비 (주기 {PERIOD} s, 도킹 {DOCK_S} s)")

    def _state(self, m):
        if self.stops:
            return
        try:
            fac = json.loads(m.data).get("facilities") or {}
            stops = {s["station_id"]: (float(s["approach"][0]), float(s["approach"][1]))
                     for f in fac.values() for s in f.get("stops", []) if s.get("approach")}
        except Exception as e:                       # noqa: BLE001 - 관제 상태 형식이 달라도 주행은 계속
            self.err = f"관제 상태 읽기 실패: {e}"
            return
        if stops:
            self.stops = stops
            self.node.get_logger().info(f"[예상 시간] 관제 정차 {len(stops)}곳 받음")

    def _loop(self):
        n = 0
        while True:
            time.sleep(PERIOD)
            try:
                t0 = time.monotonic()
                self._step(n)
                self.cost_ms = (time.monotonic() - t0) * 1e3
                n += 1
                if n % 30 == 1 and self.fields:
                    self.node.get_logger().info(
                        f"[예상 시간] 비용장 {len(self.fields)}/{len(self.stops)}, 한 번 계산 {self.cost_ms:.0f} ms")
            except Exception as e:                   # noqa: BLE001
                if str(e) != self.err:
                    self.err = str(e)
                    self.node.get_logger().warning(f"[예상 시간] 계산 실패: {e!r}")

    def _field(self, sid, nav):
        gp = self.gp
        gp.plan_field(self.stops[sid], None)
        st = CT._save(gp)
        self.fields[sid] = (st, time.monotonic())
        leg = {}
        for other, xy in self.stops.items():         # 정차 -> 정차 (움직이는 것 빼고 길 · 꺾임만)
            if other == sid:
                continue
            path = gp.path(xy)
            if path and len(path) >= 2:
                T, info = CT.est_time(nav, path, (xy[0], xy[1], 0.0))
                if math.isfinite(T):
                    leg[other] = round(info.get("move", T) + info.get("turn", 0.0) + DOCK_S, 1)
            else:
                leg[other] = DOCK_S                  # 같은 자리(한 정차의 다른 칸)
        self.legs[sid] = leg

    def _step(self, n):
        node = self.node
        if not self.stops or len(node.pose) < len(node.robots):
            return
        navs = node.fleet.navs
        if self.gp is None:
            self.gp = copy.copy(navs[node.robots[0]].gp)      # 주행 쪽 계획기를 건드리지 않게 사본
        now = time.monotonic()
        todo = [s for s in self.stops if s not in self.fields]
        if todo:
            for sid in todo[:4]:
                self._field(sid, navs[node.robots[0]])
        else:
            old = min(self.fields, key=lambda s: self.fields[s][1])
            if now - self.fields[old][1] > REFRESH:
                self._field(old, navs[node.robots[0]])
        idle = [name for name in node.robots
                if not (node.job.get(name) and navs[name].state not in ("ARRIVED", "FAILED", "IDLE"))]
        for name in node.robots:                     # 일하는 로봇은 배차 대상이 아니라 표를 비움
            if name not in idle:
                self.eta.pop(name, None)
        if idle:                                     # 한 번에 한 대만 새로 계산 (정차 60곳 x 4대를 한꺼번에 하면 주행 제어가 밀림)
            name = idle[n % len(idle)]
            pose, eta = node.pose[name], {}
            for sid, (st, _) in list(self.fields.items()):
                CT._restore(self.gp, st)
                path = self.gp.path(pose[:2])
                if not path:
                    continue
                if len(path) < 2:
                    eta[sid] = DOCK_S
                    continue
                T, _ = CT.est_time(navs[name], path, pose)
                if math.isfinite(T):
                    eta[sid] = round(T + DOCK_S, 1)
                time.sleep(0)                        # 주행 제어 스레드에 양보
            self.eta[name] = (eta, pose[:2])
        for name in node.robots:
            pose = node.pose[name]
            eta, at = self.eta.get(name, ({}, pose[:2]))
            if math.hypot(pose[0] - at[0], pose[1] - at[1]) > 1.0:      # 계산한 뒤 1 m 넘게 움직였으면 옛 표는 안 보냄
                eta = {}
            self.pub[name].publish(String(data=json.dumps(
                {"pose": [round(pose[0], 2), round(pose[1], 2), round(pose[2], 3)], "busy": name not in idle, "eta_s": eta})))
        if n % 5 == 0 and self.legs:
            self.pub_legs.publish(String(data=json.dumps(self.legs)))


def attach(node):
    if os.environ.get("FAB_ETA", "1") == "0":
        return None
    return EtaTable(node)
