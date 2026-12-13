"""OHT 레일 셀 점유 시뮬 (셀 1 m, 0.5 s마다 한 칸 = 2 m/s).

- 셀 하나에 1대, 앞 셀이 차 있으면 정지 → 호이스트 정차·고장 차량 뒤로 줄이 생긴다.
- 합류점에서 같은 셀을 다투면 핫 랏 차량 → 오래 기다린 차량 순 (Park 외 WSC 2025 합류점 제어의 단순화).
- 배경 OHT(다른 라인 차량)는 무작위 목적지를 돌며 50% 확률로 16 s 호이스트.
"""
from __future__ import annotations

import random

from fbr_dispatch.model import OhtSignal

HOIST = 16.0


class RailSim:
    def __init__(self, net, rng: random.Random, line_ids, n_background: int, stop_window=None,
                 hoist: float = HOIST, bay_cap: int = 15, keep_start: bool = False):
        self.hoist = hoist
        self.net, self.rng = net, rng
        self.v: dict[str, dict] = {}
        self.occ: dict[int, str] = {}
        usd = list(net.usd_vehicles.values())
        ids = list(line_ids) + [f"bg_{i:02d}" for i in range(n_background)]
        for i, vid in enumerate(ids):
            if usd:
                cell = net.nearest_cell(usd[i % len(usd)])
            else:
                cell = rng.randrange(len(net.cell_xy))   # USD 차량 위치가 없으면 무작위 배치
            while cell in self.occ:
                cell = net.next[cell][0]
            self.occ[cell] = vid
            self.v[vid] = {"cell": cell, "target": None, "hold": 0.0, "prio": 1, "waited": 0.0,
                           "bg": vid.startswith("bg_"), "state": "MOVING", "blocked": False, "dwell": 0}
        self.stop_window = stop_window  # (start, end)
        # 생성 팹: 베이 루프마다 차량 상한(TSMC: 인트라베이 최대 15대)과 빈 차 '홈 베이'(균등 배치)
        self.bay_cap = bay_cap
        bays = sorted({st["bay"] for st in getattr(net, "stations", {}).values()})
        self.bay_count = {b: 0 for b in bays}
        self.home_cell = {}
        for i, vid in enumerate(ids):
            if bays:
                home = bays[i % len(bays)]
                if keep_start and net.zone[self.v[vid]["cell"]] in bays:
                    home = net.zone[self.v[vid]["cell"]]   # USD 차량 위치 그대로, 그 베이가 홈
                self.v[vid]["home"] = home
                stk = f"{home}_STK"
                self.home_cell[home] = net.station_cell[stk] if stk in net.station_cell else \
                    next(c for c, z in enumerate(net.zone) if z == home)
                if keep_start:
                    continue
                # 시작 위치도 홈 베이 루프 안 빈 셀로
                del self.occ[self.v[vid]["cell"]]
                free = [c for c, z in enumerate(net.zone) if z == home and c not in self.occ]
                cell = rng.choice(free)
                self.occ[cell] = vid
                self.v[vid]["cell"] = cell
        # 인터베이 링 점유 상한 (링이 꽉 차면 교착) — OCS 구역 진입 제어의 단순화
        ib_cells = sum(1 for z in net.zone if z.startswith("ib"))
        self.ib_soft = int(ib_cells * 0.4)   # 빈 차의 링 진입 상한
        self.ib_hard = int(ib_cells * 0.6)   # 작업 차(목적지 있음)의 링 진입 상한
        self.ib_count = sum(1 for st in self.v.values() if net.zone[st["cell"]].startswith("ib"))
        # 인터베이 구간별 상한: 구간이 끝까지 차서 고리 교착이 나지 않게 한 칸은 비워 둔다
        sizes = {}
        for z in net.zone:
            sizes[z] = sizes.get(z, 0) + 1
        self.sec_cap = {z: max(1, n - 1) for z, n in sizes.items() if z.startswith("ib")}
        self.sec_count = {z: 0 for z in self.sec_cap}
        for st in self.v.values():
            z = net.zone[st["cell"]]
            if z in self.sec_count:
                self.sec_count[z] += 1
        for st in self.v.values():
            z = net.zone[st["cell"]]
            if z in self.bay_count:
                self.bay_count[z] += 1
        self.stopped_vid = None

    # ---- 라인 OHT 제어 -----------------------------------------------------
    def set_target(self, vid, cell, hot=False):
        st = self.v[vid]
        st["target"], st["prio"] = cell, 0 if hot else 1

    def clear(self, vid):
        self.v[vid].update(target=None, prio=1)

    def at_target(self, vid) -> bool:
        st = self.v[vid]
        return st["target"] is not None and st["cell"] == st["target"]

    def hold(self, vid, until, state="HOISTING"):
        self.v[vid].update(hold=until, state=state)

    def cell(self, vid) -> int:
        return self.v[vid]["cell"]

    # ---- 진행 ---------------------------------------------------------------
    def step(self, t: float):
        self._stop_event(t)
        for sub in (0.0, 0.5):
            self._substep(t + sub)

    def _stop_event(self, t):
        if not self.stop_window:
            return
        start, end = self.stop_window
        if self.stopped_vid is None and start <= t < end:
            bgs = [k for k, s in self.v.items() if s["bg"]]
            if bgs:
                cmos = [k for k in bgs if self.net.zone[self.v[k]["cell"]] == "cmos"]
                self.stopped_vid = (cmos or bgs)[0]
                self.hold(self.stopped_vid, end, "STOPPED")

    def _substep(self, t):
        want = {}
        for vid, st in self.v.items():
            st["blocked"] = False
            if t < st["hold"]:
                continue
            if st["dwell"] > 0:          # 곡선 셀: 2.5 m/s라 한 번 더 머문다
                st["dwell"] -= 1
                continue
            if st["state"] != "MOVING":
                st["state"] = "MOVING"
            if st["bg"]:
                if st["target"] is None or st["cell"] == st["target"]:
                    if st["target"] is not None and self.rng.random() < 0.5:
                        st["target"] = None
                        self.hold(vid, t + self.hoist)
                        continue
                    st["target"] = self.rng.randrange(len(self.net.cell_xy))
            if st["target"] is not None:
                if st["cell"] == st["target"]:
                    continue
                nxt = self.net.next_hop(st["cell"], st["target"])
            elif st.get("home"):
                # 빈 OHT: 홈 베이로 가서 베이 루프를 돌며 대기 (인터베이를 막지 않음)
                home = st["home"]
                opts = self.net.next[st["cell"]]
                if self.net.zone[st["cell"]] == home:
                    stay = [n for n in opts if self.net.zone[n] == home]
                    nxt = stay[0] if stay else opts[0]
                else:
                    nxt = self.net.next_hop(st["cell"], self.home_cell[home])
            else:
                nxt = self.rng.choice(self.net.next[st["cell"]])
            if nxt is not None:
                want[vid] = nxt
        moved = set()
        changed = True
        while changed:
            changed = False
            # 핫 랏 → 오래 기다린 차량 먼저
            for vid in sorted(want, key=lambda k: (self.v[k]["prio"], -self.v[k]["waited"])):
                if vid in moved:
                    continue
                nxt = want[vid]
                if nxt in self.occ:
                    continue
                st = self.v[vid]
                z_from, z_to = self.net.zone[st["cell"]], self.net.zone[nxt]
                if self.bay_count and z_to != z_from:
                    to_ib, from_ib = z_to.startswith("ib"), z_from.startswith("ib")
                    if to_ib and not from_ib:
                        cap = self.ib_hard if st["target"] is not None else self.ib_soft
                        if self.ib_count >= cap:
                            continue  # 링이 붐빔: 베이 출구에서 대기
                    if z_to in self.bay_count and self.bay_count[z_to] >= self.bay_cap:
                        continue      # 베이 상한: 입구에서 대기
                    if z_to in self.sec_count and self.sec_count[z_to] >= self.sec_cap[z_to]:
                        continue      # 인터베이 구간 상한
                    if z_to in self.sec_count:
                        self.sec_count[z_to] += 1
                    if z_from in self.sec_count:
                        self.sec_count[z_from] -= 1
                    if to_ib and not from_ib:
                        self.ib_count += 1
                    if from_ib and not to_ib:
                        self.ib_count -= 1
                    if z_to in self.bay_count:
                        self.bay_count[z_to] += 1
                    if z_from in self.bay_count:
                        self.bay_count[z_from] -= 1
                del self.occ[st["cell"]]
                self.occ[nxt] = vid
                st["cell"], st["waited"] = nxt, 0.0
                st["dwell"] = 1 if self.net.cell_curve[nxt] else 0
                moved.add(vid)
                changed = True
        for vid in want.keys() - moved:
            self.v[vid]["waited"] += 0.5
            self.v[vid]["blocked"] = True

    def signals(self) -> list[OhtSignal]:
        out = []
        for vid, st in self.v.items():
            zone = self.net.zone[st["cell"]]
            seg = f"merge:{zone}" if st["cell"] in self.net.merge_entry and st["blocked"] else zone
            state = st["state"] if st["state"] in ("HOISTING", "STOPPED") else \
                ("QUEUED" if st["blocked"] and st["target"] is not None else "MOVING")
            out.append(OhtSignal(vid, seg, state, cell=st["cell"],
                                 until=st["hold"] if state in ("HOISTING", "STOPPED") else 0.0))
        return out
