"""dual 맵 연속 운전 (Isaac): 3대 운행 + 1대 충전 교대. 오프라인 sim/dual_fleet.py 의 배차(DualDispatcher)를
Isaac 2차 통합 실행기에 그대로 붙인다 — 주행·도킹은 /fabflow/amr_N/run_job (DeviceJob), 팔은 /fabflow/amr_N/load ·
unload (LoadPods · UnloadPods, src/manipulation/load_server.py).

  # 1) Isaac (관제 모드, 4대) — 팔 정차는 이 운전이 쓰는 곳만
  FBR_MAP=dual python3 integ/run_fbr_trial.py --map dual --output ~/fbr_runs/dual/run1 \
      --trial-profile integ/config/fbr_dual_4amr.json --domain-id 171 --gui --contacts --fleet --integrated --workers 2 \
      --arm-stops tool1,tool2,tool3,tool5,tool6,tool7,tool8,s1,s2,s3,d1,d2
  # 2) 다른 터미널 (같은 ROS 도메인)
  source /opt/ros/jazzy/setup.bash && source <저장소>/install/setup.bash
  ROS_DOMAIN_ID=171 FBR_MAP=dual python3 integ/tools/dual_driver.py \
      --arm-stations ~/fbr_runs/dual/run1/profile/arm_stations.json --minutes 30 --log ~/fbr_runs/dual/run1/driver.jsonl

흐름 (AMR 한 대): 공정 전 스토커 s 에서 FOUP 싣기(LoadPods) → 장비 포트에 내리기(UnloadPods) → 공정 시간 뒤 그 포트에서
다시 싣기 → 반납 선반 d 에 내리기. 배터리(모사)가 40 % 밑이면 충전 패드에서 대기하던 차(90 % 이상)가 운행을 넘겨받고,
낮은 차는 실은 FOUP 을 다 내린 뒤 빈 충전 패드로 간다 (한 번에 한 대).
관제(app/backend) 코드는 건드리지 않는다 — 이 도구는 관제 대신 Isaac 시연용으로 명령을 낸다.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time
from pathlib import Path

os.environ.setdefault("FBR_MAP", "dual")
sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from isaac_control.dual_site import DualSite  # noqa: E402
from sim import dual_fleet as DF  # noqa: E402

POWER_WAIT_S = 15.0   # 주행 센서를 켠 뒤 Isaac 의 '준비됨'을 이만큼(벽시계) 기다림. 없으면(옛 Isaac) 그냥 출발
MAX_LOAD = 2          # 한 번에 싣는 FOUP (팔 한 개 약 1–2분 → 시연 흐름을 위해 2개까지)
ACTION_WAIT_S = 30.0  # 액션 서버가 뜰 때까지


def arm_name(robot_id):
    return "amr_" + str(int(robot_id.split("_")[1]))


def restrict(site: DualSite, arm_keys: set):
    """Isaac 에 팔 계획을 올린 정차만 남긴다 (충전 패드는 항상)."""
    for k in [k for k, s in site.stops.items() if s.kind != "charger" and (not s.arm_ok or s.arm_station not in arm_keys)]:
        del site.stops[k]
    return site


class Plan:
    """로봇 한 대의 지금 할 일 (Isaac 액션 순서)."""

    def __init__(self, station, kind):
        self.station, self.kind = station, kind
        self.stage = "drive"
        self.fut = None
        self.t0 = time.monotonic()


class Driver:
    def __init__(self, node, robots, n_run, arm_keys, seed, log_path, drain_scale):
        from rclpy.action import ActionClient
        from fab_interfaces.action import DeviceJob, LoadPods
        try:
            from fab_interfaces.action import UnloadPods
        except ImportError:  # noqa: F841
            UnloadPods = None
        if UnloadPods is None:
            raise SystemExit("fab_interfaces 에 UnloadPods 없음 (colcon build 다시)")
        self.DeviceJob, self.LoadPods, self.UnloadPods = DeviceJob, LoadPods, UnloadPods
        self.node = node
        self.site = restrict(DualSite(), arm_keys)
        self.robots = robots
        self.disp = DF.DualDispatcher(self.site, robots, seed=seed, n_run=n_run)
        DF.DRAIN_MOVE *= drain_scale
        DF.DRAIN_IDLE *= drain_scale
        self.cl = {}
        # 센서 전원: 충전 패드에서 대기하는 차는 주행 센서(라이다·카메라)를 끄고, 운행에 들어가면 켬 (Isaac sensor_power)
        from std_msgs.msg import String
        self.String = String
        self.pw_pub, self.pw_state, self.pw_want, self.pw_sent, self.pw_on_t = {}, {}, {}, {}, {}
        for r in robots:
            a = arm_name(r)
            self.pw_pub[r] = node.create_publisher(String, f"/fabflow/{a}/sensor_power", 10)
            node.create_subscription(String, f"/fabflow/{a}/sensor_power/state", lambda m, r=r: self.on_power(r, m), 10)
            self.pw_want[r], self.pw_sent[r], self.pw_on_t[r] = True, -1e9, 0.0
        for r in robots:
            a = arm_name(r)
            self.cl[r] = dict(job=ActionClient(node, DeviceJob, f"/fabflow/{a}/run_job"),
                              load=ActionClient(node, LoadPods, f"/fabflow/{a}/load"),
                              unload=ActionClient(node, UnloadPods, f"/fabflow/{a}/unload"))
        # 집을 수 있는 Pod (장면 이름): 스토커 s 열은 정차표 picks, 장비 포트는 내려놓은 뒤에 생김
        self.present = {k: [p["pick"] for p in self.site.picks(s)] for k, s in self.site.stops.items() if s.kind == "todo"}
        self.port_ready: dict[str, list] = {t: [] for t in self.disp.tools}     # [(끝나는 시각, 포트 이름)]
        self.rack: dict[str, dict] = {r: {} for r in robots}                     # 랙 칸 -> (Pod, 'new'|'fin', 장비)
        self.plan: dict[str, Plan | None] = {r: None for r in robots}
        self.hold_until = {r: 0.0 for r in robots}
        self.t0 = time.monotonic()
        self.sim_t = self.sim_t0 = None
        try:
            from rosgraph_msgs.msg import Clock
            node.create_subscription(Clock, "/clock", self.on_clock, 10)
        except ImportError:
            pass
        self.log_f = open(log_path, "a", encoding="utf-8") if log_path else None
        self.stats = dict(trips=0, fail=0, loaded=0, dropped=0, picked=0, returned=0, swaps=0)
        # 처음 장비마다 '끝나서 기다리는 FOUP' 1개 가정은 Isaac 장면에 없음 → 0 에서 시작
        for t in self.disp.done:
            self.disp.done[t] = 0

    # ---- 기록 --------------------------------------------------------------------------
    def now(self):
        """시뮬 시간(/clock) 기준 — 배터리·공정 시간·대기가 느린 Isaac 에서도 시뮬과 맞게. /clock 이 없으면 벽시계."""
        if self.sim_t is not None:
            return self.sim_t - self.sim_t0
        return time.monotonic() - self.t0

    def wall(self):
        return time.monotonic() - self.t0

    def on_clock(self, m):
        t = m.clock.sec + m.clock.nanosec * 1e-9
        if self.sim_t0 is None:
            self.sim_t0 = t
        self.sim_t = t

    def log(self, robot, msg, **kw):
        line = dict(t=round(self.now(), 1), robot=robot, msg=msg, **kw)
        self.node.get_logger().info(f"[{line['t']:7.1f}] {robot} {msg} {kw if kw else ''}")
        if self.log_f:
            self.log_f.write(json.dumps(line, ensure_ascii=False) + "\n")
            self.log_f.flush()

    def wait_servers(self):
        import rclpy
        end = time.monotonic() + ACTION_WAIT_S
        for r, c in self.cl.items():
            for k, cl in c.items():
                while not cl.server_is_ready() and time.monotonic() < end:
                    rclpy.spin_once(self.node, timeout_sec=0.2)
                if not cl.server_is_ready():
                    raise SystemExit(f"액션 서버 없음: {r} {k} (Isaac · 실행기 · load_server 가 떴는지, ROS_DOMAIN_ID 확인)")

    # ---- 배차 ---------------------------------------------------------------------------
    def pose_of(self, r):
        a = self.disp.agents[r]
        s = a.at or a.target
        return self.site.stops[s].dock if s in self.site.stops else None

    def sync_tools(self):
        """장비 포트: 공정 시간이 지난 Pod 수 = 회수 가능 (배차기의 done)."""
        t = self.now()
        for tl, q in self.port_ready.items():
            self.disp.done[tl] = sum(1 for e, _ in q if e <= t)
            self.disp.proc[tl] = []

    # ---- 센서 전원 ------------------------------------------------------------------------
    def on_power(self, r, m):
        try:
            self.pw_state[r] = dict(json.loads(m.data), _rx=self.wall())
        except ValueError:
            pass

    def power(self):
        """충전 패드에서 쉬는 차(role=charge, 패드 도착, 할 일 없음)만 주행 센서 끔. 나머지는 켬."""
        for r in self.robots:
            a = self.disp.agents[r]
            want = not (a.role == "charge" and a.at and a.at.endswith("_charger") and self.plan[r] is None)
            if want != self.pw_want[r]:
                self.pw_want[r] = want
                self.pw_sent[r] = -1e9
                if want:
                    self.pw_on_t[r] = self.wall()
                self.log(r, f"주행 센서 {'켬 (운행 투입)' if want else '끔 (충전 대기)'}", battery=round(a.battery))
            if self.wall() - self.pw_sent[r] >= 2.0:         # 벽시계 2 s 마다 다시 보냄
                self.pw_sent[r] = self.wall()
                self.pw_pub[r].publish(self.String(data=json.dumps(dict(nav=want))))

    def nav_ready(self, r):
        """운행에 들어가기 전 주행 센서가 켜져 새 스캔이 나오는지. Isaac 상태를 못 받으면 POWER_WAIT_S 뒤 그냥 진행."""
        if not self.pw_want[r]:
            return False
        s = self.pw_state.get(r)
        if s and s["_rx"] >= self.pw_on_t[r] and s.get("nav_ready", True):
            return True
        return self.wall() - self.pw_on_t[r] >= POWER_WAIT_S and (s is None or self.wall() - s["_rx"] > 5.0)

    def step(self):
        t = self.now()
        moving = {r for r, p in self.plan.items() if p and p.stage == "drive"}
        msg = self.disp.advance(t, moving)
        if msg:
            self.stats["swaps"] += 1
            self.log("fleet", msg, battery={r: round(a.battery) for r, a in self.disp.agents.items()})
        self.sync_tools()
        self.power()
        for r in self.robots:
            p = self.plan[r]
            if p is None:
                if self.now() >= self.hold_until[r] and self.nav_ready(r):
                    self.start_next(r)
            elif p.fut is not None and p.fut.done():
                self.on_done(r, p)

    def start_next(self, r):
        a = self.disp.agents[r]
        if a.role == "charge" and a.at and a.at.endswith("_charger"):
            return
        task = self.disp.next_task(r, self.pose_of(r))
        if task is None:
            return
        s, kind = task
        p = self.plan[r] = Plan(s, kind)
        g = self.DeviceJob.Goal(job_id=f"{r}-{int(self.now() * 10)}-go", pod="", source="", destination=s, seconds=1.0)   # 팀 DeviceJobServer 는 seconds<=0 을 거부
        p.fut = self.cl[r]["job"].send_goal_async(g)
        p.stage = "drive"
        self.log(r, f"출발 → {s} ({kind})", battery=round(a.battery), carrying=a.carrying)

    def on_done(self, r, p):
        res = p.fut.result()
        if hasattr(res, "accepted"):                       # 목표 접수 응답 → 결과 기다림
            if not res.accepted:
                return self.fail(r, p, "목표 거부")
            p.fut = res.get_result_async()
            return
        result = res.result
        if p.stage == "drive":
            if not getattr(result, "completed", False):
                return self.fail(r, p, "주행 실패/취소")
            self.disp.agents[r].at, self.disp.agents[r].target = p.station, None
            return self.arm_work(r, p)
        # 팔 작업 끝
        self.after_arm(r, p, result)

    def fail(self, r, p, why):
        self.stats["fail"] += 1
        self.log(r, f"실패 {p.station} {p.stage}: {why}")
        self.disp.abort(r)
        self.plan[r] = None
        self.hold_until[r] = self.now() + 5.0        # 실패 뒤 5 s 쉼 (거부가 바로 반복되지 않게)

    # ---- 팔 ----------------------------------------------------------------------------
    def arm_work(self, r, p):
        st = self.site.stops[p.station]
        a = self.disp.agents[r]
        jid = f"{r}-{int(self.now() * 10)}"
        if st.kind == "charger":
            self.log(r, f"충전 패드 {st.site} 도착", battery=round(a.battery))
            self.plan[r] = None
            return
        if st.kind == "todo":                                # 공정 전 FOUP 싣기
            free = 4 - len(self.rack[r])
            pods = self.present.get(p.station, [])[:min(MAX_LOAD, free)]
            if not pods:
                self.log(r, f"{st.site} 실을 Pod 없음 → 이 열은 배차에서 뺌")
                self.site.stops.pop(p.station, None)
                self.plan[r] = None
                return
            p.stage, p.pods = "load", pods
            p.fut = self.cl[r]["load"].send_goal_async(self.LoadPods.Goal(job_id=jid, station=st.arm_station, pods=pods, rack_slots=[]))
        elif st.kind == "tool":
            drop = [s for s, (_, k, tl) in self.rack[r].items() if k == "new" and tl == st.site]
            ready = [port for e, port in self.port_ready[st.site] if e <= self.now()]
            free = 4 - len(self.rack[r]) + len(drop)
            take = ready[:max(0, min(free, MAX_LOAD))]
            p.take = take
            if drop:
                p.stage, p.slots = "unload", drop
                p.fut = self.cl[r]["unload"].send_goal_async(self.UnloadPods.Goal(job_id=jid, station=st.arm_station,
                                                                                  rack_slots=drop, ports=[""] * len(drop)))
            elif take:
                self.pickup(r, p, jid)
            else:
                self.finish_tool(r, p)
        else:                                                # 반납 선반 d: 공정 끝난 FOUP 내리기
            fin = [s for s, (_, k, _) in self.rack[r].items() if k == "fin"]
            if not fin:
                self.plan[r] = None
                return
            p.stage, p.slots = "return", fin
            p.fut = self.cl[r]["unload"].send_goal_async(self.UnloadPods.Goal(job_id=jid, station=st.arm_station,
                                                                              rack_slots=fin, ports=[""] * len(fin)))

    def pickup(self, r, p, jid):
        st = self.site.stops[p.station]
        p.stage = "pickup"
        p.fut = self.cl[r]["load"].send_goal_async(self.LoadPods.Goal(job_id=jid + "p", station=st.arm_station, pods=p.take, rack_slots=[]))

    def after_arm(self, r, p, res):
        st = self.site.stops[p.station]
        a = self.disp.agents[r]
        if p.stage == "load":
            got = list(zip(res.loaded_pods, res.loaded_slots))
            self.present[p.station] = [x for x in self.present[p.station] if x not in p.pods]   # 실패한 것도 다시 안 집음
            if not self.present[p.station]:
                self.site.stops.pop(p.station, None)                 # 빈 열은 배차에서 뺌
            tools = [t for t in self.disp.tools if len(self.port_ready[t]) + self.pending_to(t) < 2] or self.disp.tools
            for k, (pod, slot) in enumerate(got):
                tl = tools[int(self.disp.rng.integers(len(tools)))]
                self.rack[r][slot.replace("RACK_", "")] = (pod, "new", tl)
            a.new = sum(1 for v in self.rack[r].values() if v[1] == "new")
            a.deliver = self.deliver_of(r)
            self.stats["loaded"] += len(got)
            self.log(r, f"{st.site} 적재 {len(got)}/{len(p.pods)}", rack=self.rack_view(r), why=list(res.reasons))
            return self.done(r)
        if p.stage == "unload":
            for slot, port in zip(res.unloaded_slots, res.ports):
                self.rack[r].pop(slot.replace("RACK_", ""), None)
                self.port_ready[st.site].append((self.now() + float(self.disp.rng.uniform(*DF.PROC_S)), port))
            self.stats["dropped"] += len(res.unloaded_slots)
            a.new = sum(1 for v in self.rack[r].values() if v[1] == "new")
            a.deliver = self.deliver_of(r)
            self.log(r, f"{st.site} 장비 포트에 내림 {list(res.ports)}", why=list(res.reasons))
            if getattr(p, "take", None):
                return self.pickup(r, p, f"{r}-{int(self.now() * 10)}")
            return self.finish_tool(r, p)
        if p.stage == "pickup":
            got = list(zip(res.loaded_pods, res.loaded_slots))
            q = self.port_ready[st.site]
            self.port_ready[st.site] = [(e, port) for e, port in q if port not in p.take]
            for pod, slot in got:
                self.rack[r][slot.replace("RACK_", "")] = (pod, "fin", st.site)
            self.stats["picked"] += len(got)
            self.log(r, f"{st.site} 공정 끝난 FOUP 회수 {len(got)}", why=list(res.reasons))
            return self.finish_tool(r, p)
        if p.stage == "return":
            for slot in res.unloaded_slots:
                self.rack[r].pop(slot.replace("RACK_", ""), None)
            self.stats["returned"] += len(res.unloaded_slots)
            self.log(r, f"{st.site} 반납 {len(res.unloaded_slots)}", why=list(res.reasons))
            return self.done(r)

    def finish_tool(self, r, p):
        return self.done(r)

    def done(self, r):
        a = self.disp.agents[r]
        a.fin = sum(1 for v in self.rack[r].values() if v[1] == "fin")
        a.new = sum(1 for v in self.rack[r].values() if v[1] == "new")
        a.deliver = self.deliver_of(r)
        self.stats["trips"] += 1
        self.plan[r] = None

    def deliver_of(self, r):
        out: dict[str, int] = {}
        for _, k, tl in self.rack[r].values():
            if k == "new":
                out[tl] = out.get(tl, 0) + 1
        return list(out.items())

    def pending_to(self, tool):
        return sum(1 for rk in self.rack.values() for _, k, tl in rk.values() if k == "new" and tl == tool)

    def rack_view(self, r):
        return {s: f"{pod}({k})" for s, (pod, k, _) in self.rack[r].items()}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--arm-stations", type=Path, required=True, help="Isaac 실행 폴더의 profile/arm_stations.json")
    ap.add_argument("--robots", default="amr_01,amr_02,amr_03,amr_04")
    ap.add_argument("--run", type=int, default=3, help="운행 대수 (나머지는 충전 교대)")
    ap.add_argument("--minutes", type=float, default=30.0)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--drain-scale", type=float, default=1.0, help="배터리 소모 배율 (교대를 빨리 보려면 3)")
    ap.add_argument("--log", type=Path, default=None)
    a = ap.parse_args()
    arm_keys = set(json.loads(a.arm_stations.read_text()))
    import rclpy
    rclpy.init()
    node = rclpy.create_node("fbr_dual_driver")
    robots = a.robots.split(",")
    d = Driver(node, robots, a.run, arm_keys, a.seed, a.log, a.drain_scale)
    stops = {k: s.kind for k, s in d.site.stops.items()}
    d.log("fleet", "시작", stops={k: sum(1 for v in stops.values() if v == k) for k in set(stops.values())},
          run=robots[:a.run], charge=robots[a.run:])
    d.wait_servers()
    end = a.minutes * 60                     # 시뮬 시간 기준 (/clock 없으면 벽시계)
    try:
        while d.now() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
            d.step()
    except KeyboardInterrupt:
        pass
    d.log("fleet", "끝", **d.stats, battery={r: round(x.battery) for r, x in d.disp.agents.items()})
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
