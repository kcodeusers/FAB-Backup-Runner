"""시뮬 상태 → 화면용 프레임 (2D 뷰어·3D HTML이 같이 씀).

OHT 한 대: [x, y, 방향(도), 상태, 호이스트 내림 비율(0~1), 막힘(0 없음/1 앞차/2 ZCU 합류 대기)]
상태: IDLE(빈 차 순환) EMPTY(픽업하러 감) CARRY(FOUP 운반) HOT(핫 랏) HOIST(수직 적재·하역) STOPPED(고장)
"""
from __future__ import annotations

import math

STATES = ["IDLE", "EMPTY", "CARRY", "HOT", "HOIST", "STOPPED", "STAGE"]


def _along(pts, s):
    for a, b in zip(pts, pts[1:]):
        L = math.dist(a, b)
        if L > 1e-9 and s <= L:
            u = s / L
            return (a[0] + (b[0] - a[0]) * u, a[1] + (b[1] - a[1]) * u,
                    math.degrees(math.atan2(b[1] - a[1], b[0] - a[0])))
        s -= L
    a, b = (pts[-2], pts[-1]) if len(pts) > 1 else (pts[-1], pts[-1])
    return b[0], b[1], math.degrees(math.atan2(b[1] - a[1], b[0] - a[0])) if a != b else 90.0


class Recorder:
    def __init__(self, sim):
        self.sim = sim
        self.amr_xy = {v: (*sim.layout.point(s["at"]), 90.0) for v, s in sim.vstate.items()
                       if v.startswith("amr")}

    def oht(self, vid):
        sim = self.sim
        o = sim.fleet.v[vid]
        T = sim.T
        x, y = T.xy(o.e, o.s)
        st = sim.vstate[vid]
        job = sim.d.pool.jobs.get(st["job"]) if st["job"] else None
        hot = bool(job and job.priority.value == 0)
        if o.mode == "DOWN":
            s = "STOPPED"
        elif o.mode == "HOIST":
            s = "HOIST"
        elif st["phase"] == "idle":
            s = "IDLE"
        elif st["phase"] in ("to_drop", "drop"):
            s = "HOT" if hot else "CARRY"
        else:
            s = "HOT" if hot else "EMPTY"
        _, lvl = sim.fleet.hoist_level(o, sim.t)
        blk = 0
        if o.v < 0.05 and o.why == "leader":
            blk = 1
        elif o.v < 0.05 and o.why == "zone":
            blk = 2
        return [x, y, T.heading(o.e), s, lvl, blk, int(o.carry)]

    def amr(self, vid):
        """[x, y, 방향, 상태, 실은 FOUP 수]"""
        sim = self.sim
        st = sim.vstate[vid]
        ph = st["phase"]
        load = st.get("load") or []
        if ph in ("move", "to_stage") and st.get("t0") is not None:
            src = st.get("src") or st["at"]
            dst = st["dst"] if ph == "move" else st["target"]
            pts, L = sim.layout.amr_route(src, dst)
            t0, t1 = st["t0"], max(st["until"], st["t0"] + 1)
            u = min(1.0, max(0.0, (sim.t - t0) / (t1 - t0)))
            self.amr_xy[vid] = _along(pts, u * L)
        else:
            p = sim.layout.point(st["at"])
            self.amr_xy[vid] = (p[0], p[1], self.amr_xy[vid][2])
        x, y, h = self.amr_xy[vid]
        hot = any(l.hot for _, l in load)
        if ph == "handle":
            s = "HOIST"
        elif ph == "to_stage":
            s = "STAGE"
        elif ph == "move":
            s = "HOT" if hot else ("CARRY" if load else "EMPTY")
        else:
            s = "IDLE"
        return [x, y, h, s, len(load)]

    def frame(self):
        sim = self.sim
        return {"t": sim.t,
                "oht": {v: self.oht(v) for v in sim.fleet.v},
                "amr": {v: self.amr(v) for v in sim.vstate if v.startswith("amr")},
                "risk": {b: r for b, r in sim.bay_risk.items() if r > 0.05},
                "moves": sim.log["moves"], "amr_moves": sim.log["amr_moves"]}
