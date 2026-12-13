"""시뮬 상태 → 화면용 차량 위치·상태 (2D 뷰어와 3D 재생 기록이 같이 씀)."""
from __future__ import annotations

import math


def _along(pts, s):
    """폴리라인 pts 위에서 시작점부터 거리 s인 점과 진행 방향(도)."""
    for a, b in zip(pts, pts[1:]):
        L = math.dist(a, b)
        if L > 1e-9 and s <= L:
            u = s / L
            return (a[0] + (b[0] - a[0]) * u, a[1] + (b[1] - a[1]) * u), math.degrees(math.atan2(b[1] - a[1], b[0] - a[0]))
        s -= L
    a, b = pts[-2] if len(pts) > 1 else pts[-1], pts[-1]
    return b, math.degrees(math.atan2(b[1] - a[1], b[0] - a[0])) if a != b else 0.0


class Tracker:
    def __init__(self, sim):
        self.sim = sim
        self.amr = {v: (sim.layout.point(s["at"]), 90.0) for v, s in sim.vstate.items() if v.startswith("amr")}
        self.moves = {}
        self.oht_heading = {}

    def _amr(self, vid, st):
        sim = self.sim
        tgt = None
        if st["phase"] == "to_stage":
            tgt = st.get("target")
        elif st["phase"] in ("to_pick", "to_drop"):
            job = sim.d.pool.jobs.get(st["job"])
            if job is not None:
                tgt = job.source if st["phase"] == "to_pick" else job.destination
        if tgt is None:
            self.moves.pop(vid, None)
            if st["phase"] in ("pick", "drop", "idle"):
                self.amr[vid] = (sim.layout.point(st["at"]), self.amr[vid][1])
            return self.amr[vid]
        mv = self.moves.get(vid)
        if mv is None or mv[3] != (st["phase"], tgt):
            start = self.amr[vid][0]
            if hasattr(sim.layout, "lanes") and sim.layout.lanes is not None:
                pts, L = sim.layout.lanes.route(start, sim.layout.point(tgt))
            else:
                end = sim.layout.point(tgt)
                pts = [start, (end[0], start[1]), end]
                L = abs(end[0] - start[0]) + abs(end[1] - start[1])
            mv = (pts, L, (sim.t, max(st["until"], sim.t + 1)), (st["phase"], tgt))
            self.moves[vid] = mv
        pts, L, (t0, t1), _ = mv
        u = min(1.0, max(0.0, (sim.t - t0) / (t1 - t0)))
        self.amr[vid] = _along(pts, u * L)
        return self.amr[vid]

    def state(self, vid, st):
        sim = self.sim
        if vid in sim.broken:
            return "STOPPED"
        lot = st.get("lot")
        if st["phase"] in ("pick", "drop"):
            return "HOIST"
        if st["phase"] == "to_drop":
            return "HOT" if lot is not None and lot.hot else "CARRY"
        if st["phase"] == "to_pick":
            return "EMPTY"
        if st["phase"] == "to_stage":
            return "STAGE"
        return "IDLE"

    def frame(self):
        """{'oht': {id: (x, y, heading, state, blocked)}, 'amr': {id: (x, y, heading, state)}}"""
        sim, net = self.sim, self.sim.net
        oht = {}
        for vid, rv in sim.rail.v.items():
            c = rv["cell"]
            nx = net.next[c][0] if net.next[c] else c
            a, b = net.cell_xy[c], net.cell_xy[nx]
            if a != b:
                self.oht_heading[vid] = math.degrees(math.atan2(b[1] - a[1], b[0] - a[0]))
            st = sim.vstate.get(vid, {"phase": "idle"})
            oht[vid] = (a[0], a[1], self.oht_heading.get(vid, 0.0), self.state(vid, st), bool(rv["blocked"]))
        amr = {}
        for vid, st in sim.vstate.items():
            if vid.startswith("amr"):
                (x, y), h = self._amr(vid, st)
                amr[vid] = (x, y, h, self.state(vid, st))
        return {"t": sim.t, "oht": oht, "amr": amr}
