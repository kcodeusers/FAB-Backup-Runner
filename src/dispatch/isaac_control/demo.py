"""Isaac·ROS 없이 관제 → AMR 명령 흐름을 확인하는 데모 (가짜 AMR 2대).

    python3 -m isaac_control.demo            # 터미널에 시간순 로그
    python3 -m isaac_control.demo --view     # 실습 섹터 평면도 위에 움직이는 화면
    python3 -m isaac_control.demo --save demo.gif

시나리오: 일반 요청 4건 + 예약 요청 1건(장비 2분 뒤 완료) + 30초에 핫 랏 1건.
보이는 것: 가까운 AMR이 출발 / 핫 랏이 먼저 / 예약 요청은 준비 시각에 맞춰 미리 출발 /
          완료한 AMR은 그 자리에서 다음 우선순위 작업으로.
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from isaac_control.commander import Commander
from isaac_control.mock_robot import MockRobot
from isaac_control.motion import slot_world
from isaac_control.practice_map import DEFAULT_START, PracticeMap

START = DEFAULT_START
# (시각 s, FOUP, 목적지 포트, 핫 랏, 준비까지 남은 시간 s)
SCENARIO = [
    (0, "E0_L0_0", "DOX10.LP0", False, 0),
    (0, "N0_L0_0", "EPR10.LP0", False, 0),
    (5, "E4_L1_0", "STK.IO1", False, 0),
    (100, "EOX10_LP1", "E3.L0_0", False, 90),   # 장비 EOX10 공정이 90초 뒤 끝남 → 예약 배차
    (20, "E1_L0_1", "N1.L0_0", False, 0),
    (30, "STK_IO0", "LST10.LP1", True, 0),      # 핫 랏
]


class Demo:
    def __init__(self, scenario=SCENARIO, dt=0.5, quiet=False):
        self.map = PracticeMap()
        self.t, self.dt = 0.0, dt
        self.lines: list[str] = []
        log = (lambda s: self.lines.append(f"{self.t:6.1f}s {s}")) if quiet else \
              (lambda s: print(f"{self.t:6.1f}s {s}"))
        self.log = log
        self.robots = {n: MockRobot(n, p, self._status) for n, p in START.items()}
        self.c = Commander(self.map, START, self._send, log)
        self.todo = sorted(scenario)
        self.inbox = []

    def _send(self, cmd):
        extra = {"MOVE": f" → {cmd.stop}", "CANCEL": f" ({cmd.job_id} 회수)"}.get(
            cmd.type, f" {cmd.foup} {cmd.port} POD {cmd.slot}")
        self.log(f"   관제 → {cmd.robot}: {cmd.type}{extra}")
        self.robots[cmd.robot].handle(cmd, self.t)

    def _status(self, st):
        self.inbox.append(st)

    def step(self):
        while self.todo and self.todo[0][0] <= self.t:
            _, foup, to, hot, ready = self.todo.pop(0)
            self.c.request(foup, to, self.t, hot=hot, ready_in=ready)
        for r in self.robots.values():
            r.step(self.t)
        for st in self.inbox:
            if st.state == "DONE":
                self.log(f"   {st.robot} → 관제: DONE ({st.cmd_id})")
            self.c.on_status(st, self.t)
        self.inbox.clear()
        if self.c.need_plan or int(self.t / self.dt) % int(2 / self.dt) == 0:
            self.c.tick(self.t)
        self.t += self.dt

    def finished(self):
        busy = any(r.job for r in self.c.robots.values()) or self.c.d.pool.open_jobs()
        return not self.todo and not busy


def view(demo: Demo, save: str | None, frames: int, speed: int):
    import matplotlib
    if save:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation, PillowWriter
    for name in ("Malgun Gothic", "AppleGothic", "NanumGothic", "Noto Sans CJK KR"):
        if any(f.name == name for f in matplotlib.font_manager.fontManager.ttflist):
            plt.rcParams["font.family"] = name
            break
    plt.rcParams["axes.unicode_minus"] = False
    m = demo.map
    fig, ax = plt.subplots(figsize=(8, 10))
    ax.add_patch(plt.Rectangle((-7, -2), 14, 20, fill=False, lw=2))
    kind_col = {"tool": "#8e44ad", "shelf": "#7f8c8d", "stocker": "#2c3e50"}
    for n, p in m.ports.items():
        ax.plot(p["xyz"][0], p["xyz"][1], "s", ms=5, color=kind_col[p["kind"]], alpha=0.5)
    for n, s in m.stops.items():
        ax.add_patch(plt.Rectangle((s["x"] - 0.4, s["y"] - 0.4), 0.8, 0.8, fill=False, ls="--", color="#2980b9"))
        ax.text(s["x"], s["y"] - 0.65, n, ha="center", fontsize=6, color="#2980b9")
    for tool in {k.split(".")[0] for k, p in m.ports.items() if p["kind"] == "tool"}:
        p = m.ports[f"{tool}.LP0"]["xyz"]
        ax.text(p[0] - 1.6, p[1] + 0.3, tool, fontsize=8, ha="center")
    ax.text(5.7, 14.6, "STK", fontsize=8, ha="center")
    ax.axvline(m.aisle["x"], color="#ecf0f1", lw=8, zorder=0)
    foup_dots = ax.scatter([], [], s=45, color="#f1c40f", zorder=4, edgecolors="black", linewidths=0.4)
    bodies = {n: ax.add_patch(plt.Polygon([[0, 0]] * 4, closed=True, color=c, alpha=0.85, zorder=3))
              for n, c in zip(demo.robots, ("#e67e22", "#16a085"))}
    labels = {n: ax.text(0, 0, n[-2:], fontsize=8, ha="center", va="center", zorder=5, color="white") for n in demo.robots}
    info = ax.text(-6.8, 17.6, "", fontsize=8, va="top")
    logbox = ax.text(-6.8, -2.3, "", fontsize=7, va="top")
    hot_foups = {f for _, f, _, h, _ in SCENARIO if h}
    ax.set_xlim(-7.5, 7.5); ax.set_ylim(-5.5, 18.5); ax.set_aspect("equal")
    ax.set_title("실습 섹터 · 관제 → AMR 명령 (가짜 AMR, Isaac 없이)\n노랑=FOUP  분홍=핫 랏 FOUP  점선=정차 위치  회색 띠=가운데 통로", fontsize=9)

    import math
    def update(_):
        for _ in range(speed):
            demo.step()
        xs, cs = [], []
        carried = {}
        for n, r in demo.robots.items():
            x, y, yaw = r.pose
            c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
            pts = [(x + c * dx - s * dy, y + s * dx + c * dy) for dx, dy in
                   ((0.575, 0.37), (-0.575, 0.37), (-0.575, -0.37), (0.575, -0.37))]
            bodies[n].set_xy(pts)
            labels[n].set_position((x, y))
            for slot, f in r.rack.items():
                carried[f] = slot_world(r.pose, m.rack_slots[slot])[:2]
        for f, port in demo.c.foup_at.items():
            xs.append(m.ports[port]["xyz"][:2]); cs.append("#e84393" if f in hot_foups else "#f1c40f")
        for f, p in carried.items():
            xs.append(p); cs.append("#e84393" if f in hot_foups else "#f1c40f")
        foup_dots.set_offsets(xs)
        foup_dots.set_facecolors(cs)
        snap = demo.c.snapshot()
        info.set_text(f"t={demo.t:5.1f}s   대기 작업 {len(snap['waiting'])}\n" + "\n".join(
            f"{n}: {v['job'] or '대기'} {v['cmd'] or ''} POD {list(v['rack'].values()) or '-'}"
            for n, v in snap["robots"].items()))
        logbox.set_text("\n".join(demo.lines[-6:]))
        return []

    anim = FuncAnimation(fig, update, frames=frames, interval=50, repeat=False)
    if save:
        anim.save(save, writer=PillowWriter(fps=20), dpi=80)
        print("저장:", save)
    else:
        plt.show()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--view", action="store_true", help="평면도 애니메이션")
    ap.add_argument("--save", default=None, help="GIF로 저장 (예: demo.gif)")
    ap.add_argument("--speed", type=int, default=4, help="프레임당 시뮬 스텝 수 (0.5 s 단위)")
    ap.add_argument("--frames", type=int, default=600)
    a = ap.parse_args()
    if a.view or a.save:
        view(Demo(quiet=True), a.save, a.frames, a.speed)
        return
    d = Demo()
    while not d.finished() and d.t < 1800:
        d.step()
    print(f"\n끝: {d.t:.0f}s, 명령 {d.c.n_cmd}개, 최종 FOUP 위치 일부:",
          {f: d.c.foup_at[f] for _, f, *_ in SCENARIO})


if __name__ == "__main__":
    main()
