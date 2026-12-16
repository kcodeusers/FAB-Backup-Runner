"""fbr_nav 알고리즘만 Isaac 화면에서 돌려 보기 — 최종 dual 맵, FABMOVER 4대(3 운행 + 1 충전 교대), 구역별 작업자 1명.

1차 단독 실행기(isaac_amr_executor --avoid)와 같은 방식: 팀 실행기 · 팔 · 비전 · 관제 · integ 없음, 물리(timeline) 안 돌림.
판단 · 배차 · 도킹 흉내 · 충전 교대 · 작업자는 오프라인 시뮬 sim.dual_fleet.run() 을 그대로 쓰고(같은 시드면 같은 결과),
매 주기 결과 자세를 Isaac 장면의 로봇 · 작업자 상자에 옮기고 계획 경로 · 감지 칸을 그린다(isaac_nav.DebugDraw).
센서는 오프라인과 같은 raycast: 라이다 앞뒤 2 + 주행 깊이 카메라 앞뒤 중앙 2(camera_front · camera_rear, sensors.json).
팔 작업은 dual_fleet 의 시간 대기.

    # Isaac Sim 5.1 파이썬 (저장소 루트에서)
    FBR_MAP=dual ~/isaacsim/python.sh src/dispatch/isaac_control/isaac_dual_view.py --minutes 5 --seed 1 \\
        --out ~/fbr_runs/dualview/holo_s1
    # dual 은 병진이 기본으로 켜짐. 병진 끄고(직진+회전, 직진만 1.5): FBR_HOLO=0 / 1.0 고정 비교: FBR_SPLIT=0

출력(--out): summary.json (dual_fleet 요약 + 주행 방식 시간 + 감지 칸 출처 + 실시간 배율), frames.jsonl (1 s 마다),
shot_*.png (--shots 시각마다 화면).
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve()
DISPATCH = HERE.parents[1]
REPO = HERE.parents[3]

ap = argparse.ArgumentParser()
ap.add_argument("--scene", default=str(REPO / "isaacpjt/fab_scene/fab_practice_fabmover_dual.usda"))
ap.add_argument("--robot-usd", default=str(REPO / "isaacpjt/amr_arm/robot.usda"))
ap.add_argument("--minutes", type=float, default=5.0, help="시뮬 시간 (분)")
ap.add_argument("--seed", type=int, default=1)
ap.add_argument("--robots", type=int, default=4)
ap.add_argument("--run", type=int, default=3, help="운행 대수 (나머지는 충전 대기)")
ap.add_argument("--workers", type=int, default=2, help="작업자 수 (구역마다 1명 → 2)")
ap.add_argument("--speed", type=float, default=1.0, help="화면 속도 배율 (시뮬 s / 벽시계 s 상한). 0 = 최대한 빠르게")
ap.add_argument("--draw-hz", type=float, default=5.0, help="경로 · 감지 칸 그리기 주기 (시뮬 Hz)")
ap.add_argument("--shots", default="30,120,240", help="화면 저장 시뮬 시각 s (쉼표). 빈 값 = 안 함")
ap.add_argument("--out", type=Path, default=None)
ap.add_argument("--headless", action="store_true")
args, _ = ap.parse_known_args()

os.environ.setdefault("FBR_MAP", "dual")
sys.path.insert(0, str(DISPATCH))

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({"headless": args.headless})

import numpy as np  # noqa: E402
from isaacsim.core.utils.stage import get_current_stage, open_stage  # noqa: E402
from isaacsim.core.utils.viewports import set_camera_view  # noqa: E402
from pxr import Gf, UsdGeom  # noqa: E402

from fbr_nav import holonomic as HOLO, split_speed as SPLIT  # noqa: E402
from fbr_nav.costmap import CAM, LIDAR  # noqa: E402
from isaac_control.isaac_nav import DebugDraw, ObstacleSpawner  # noqa: E402
from sim import dual_fleet  # noqa: E402


class Body:
    """로봇 prim 을 세션 레이어에서 (x, y, yaw°) 로 놓는다 (원래 xform 무시, robot.usd 는 X 전방)."""

    def __init__(self, stage, path, usd):
        prim = stage.GetPrimAtPath(path)
        if not prim or not prim.IsValid():
            prim = UsdGeom.Xform.Define(stage, path).GetPrim()
            prim.GetReferences().AddReference(usd)
        xf = UsdGeom.Xformable(prim)
        self.t = xf.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble, "fabctl")
        self.r = xf.AddRotateZOp(UsdGeom.XformOp.PrecisionDouble, "fabctl")
        xf.SetXformOpOrder([self.t, self.r], xf.GetResetXformStack())

    def set(self, x, y, yaw_deg):
        self.t.Set(Gf.Vec3d(x, y, 0.003))
        self.r.Set(float(yaw_deg))


def main():
    if not open_stage(args.scene):
        raise RuntimeError(f"USD 장면을 열 수 없습니다: {args.scene}")
    stage = get_current_stage()
    stage.SetEditTarget(stage.GetSessionLayer())          # 팀 USD 파일은 건드리지 않음
    set_camera_view(eye=[-7.0, -10.0, 26.0], target=[-7.0, 9.0, 0.0])
    for _ in range(10):
        app.update()
    names = [f"amr_{k + 1:02d}" for k in range(args.robots)]
    bodies = {n: Body(stage, f"/World/FABMOVER_{k + 1:02d}", args.robot_usd) for k, n in enumerate(names)}
    S = dict(spawner=None, draw=None, next_draw=0.0, next_row=0.0, wall0=None, sim0=0.0, rows=[],
             shots=sorted(float(s) for s in args.shots.split(",") if s.strip()),
             mode_s={n: dict(holo=0.0, fwd15=0.0, drive=0.0) for n in names}, vmax=0.0,
             cells=dict(lidar_only=0, cam_only=0, both=0), last_t=None)
    if args.out:
        args.out.mkdir(parents=True, exist_ok=True)
        fr = open(args.out / "frames.jsonl", "w")
    else:
        fr = None

    def shot(t):
        if not args.out:
            return
        try:
            from omni.kit.viewport.utility import capture_viewport_to_file, get_active_viewport
            capture_viewport_to_file(get_active_viewport(), str(args.out / f"shot_{int(t):04d}.png"))
        except Exception as e:  # noqa: BLE001
            print(f"[dual_view] 화면 저장 실패: {e}", flush=True)

    def on_frame(t, pose, fleet, movers, phase):
        if not app.is_running():
            return False
        if S["spawner"] is None:
            S["spawner"] = ObstacleSpawner(stage, movers)
            S["draw"] = DebugDraw(stage, names)
            S["wall0"], S["sim0"] = time.monotonic(), t
        dt = 0.0 if S["last_t"] is None else t - S["last_t"]
        S["last_t"] = t
        for n in names:
            x, y, yd = pose[n]
            bodies[n].set(x, y, yd)
            v, w = fleet.vel[n]
            vy = getattr(fleet.navs[n], "vy", 0.0)
            S["vmax"] = max(S["vmax"], math.hypot(v, vy))
            if abs(v) > 0.05 or abs(vy) > 0.05 or abs(w) > 0.05:
                S["mode_s"][n]["drive"] += dt
                if abs(vy) > 0.02:
                    S["mode_s"][n]["holo"] += dt
                if v > fleet.navs[n].robot.v_max + 1e-3:
                    S["mode_s"][n]["fwd15"] += dt
        S["spawner"].update(t)
        if t >= S["next_draw"]:
            S["next_draw"] = t + 1.0 / max(args.draw_hz, 0.1)
            S["draw"].update(fleet)
            for nv in fleet.navs.values():                   # 확정 동적 칸이 어느 센서로 보였나 (라이다만 / 카메라만 / 둘 다)
                dyn = getattr(nv.cm, "dyn", None)
                if dyn is not None and dyn.any():
                    src = nv.cm.src[dyn]
                    S["cells"]["lidar_only"] += int((src == LIDAR).sum())
                    S["cells"]["cam_only"] += int((src == CAM).sum())
                    S["cells"]["both"] += int((src == (LIDAR | CAM)).sum())
        app.update()
        wall = time.monotonic() - S["wall0"]
        if args.speed > 0:                                   # 화면이 너무 빠르면 기다림 (시뮬 s / 벽시계 s ≤ speed)
            due = S["wall0"] + (t - S["sim0"]) / args.speed  # 이 프레임의 목표 벽시계 시각까지 짧게 나눠 기다림
            while (left := due - time.monotonic()) > 0:      # (느린 재생 --speed 0.1 도 상한을 지킴)
                time.sleep(min(left, 0.05))
        if t >= S["next_row"]:
            S["next_row"] = t + 1.0
            row = dict(t=round(t, 1), wall=round(wall, 1), rt=round((t - S["sim0"]) / wall, 3) if wall > 0 else None,
                       robots={n: dict(pose=[round(q, 2) for q in pose[n]], v=round(fleet.vel[n][0], 2),
                                       w=round(fleet.vel[n][1], 3), vy=round(getattr(fleet.navs[n], "vy", 0.0), 2),
                                       state=fleet.navs[n].state, phase=phase.get(n)) for n in names})
            if fr:
                fr.write(json.dumps(row, ensure_ascii=False) + "\n")
                fr.flush()
            if int(t) % 10 == 0:
                print(f"[dual_view] t={t:6.1f} 실시간배율 {row['rt']} " +
                      " ".join(f"{n}:{r['state']}/{r['phase']} v{r['v']} vy{r['vy']}" for n, r in row["robots"].items()),
                      flush=True)
        while S["shots"] and t >= S["shots"][0]:
            shot(S["shots"].pop(0))
        return None

    summ, trips, events, movers = dual_fleet.run(args.seed, args.minutes, n_robots=args.robots, n_run=args.run,
                                                 workers=args.workers, on_frame=on_frame)
    wall = time.monotonic() - (S["wall0"] or time.monotonic())
    drive = sum(m["drive"] for m in S["mode_s"].values())
    summ["isaac_view"] = dict(
        # 환경변수 글자가 아니라 실제로 쓴 설정 (dual 은 FBR_HOLO 를 안 줘도 병진이 켜짐)
        FBR_HOLO=str(int(HOLO.ON)), FBR_SPLIT=str(int(SPLIT.ON)), FBR_SIDESTEP=str(int(HOLO.SIDESTEP)),
        FBR_PARK=str(int(dual_fleet.PARK_ON)),
        실시간배율=round((S["last_t"] or 0) / wall, 3) if wall > 0 else None, 벽시계s=round(wall, 1),
        주행s=round(drive, 1), 병진s=round(sum(m["holo"] for m in S["mode_s"].values()), 1),
        직진1초과s=round(sum(m["fwd15"] for m in S["mode_s"].values()), 1),
        병진비율=round(sum(m["holo"] for m in S["mode_s"].values()) / drive, 3) if drive else None,
        최고속도=round(S["vmax"], 3), 대별=S["mode_s"], 감지칸출처=S["cells"])
    print(json.dumps(summ, ensure_ascii=False), flush=True)
    if args.out:
        (args.out / "summary.json").write_text(json.dumps(summ, ensure_ascii=False, indent=1))
        (args.out / "events.txt").write_text("\n".join(f"[{t:7.1f}] {e}" for t, e in events))
        (args.out / "trips.jsonl").write_text("\n".join(json.dumps(r, ensure_ascii=False) for r in trips))
    if fr:
        fr.close()
    if not args.headless:
        print("[dual_view] 끝 — 창을 닫으면 종료", flush=True)
        while app.is_running():
            app.update()
    app.close()


if __name__ == "__main__":
    main()
