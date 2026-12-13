"""이산 시뮬 결과를 팀 3D 팹(fab_nnfc.usd)에서 재생: OHT 24대는 레일 위, AMR은 바닥 통로 위로 움직인다.

    # 1) 노트북/PC에서 기록 만들기 (Isaac 필요 없음, 몇 초)
    cd src/dispatch
    python3 sim/record_run.py --mode C --minutes 20 --out results/nnfc_C.json
    # 2) Isaac Sim 파이썬으로 재생 (저장소 루트 기준)
    ~/isaacsim/python.sh src/dispatch/isaac_control/isaac_fab_replay.py --record src/dispatch/results/nnfc_C.json --speed 1

차량 위 구슬 색: 회색 대기 / 파랑 집으러 감 / 초록 운반 / 자홍 핫 랏 / 노랑 호이스트·적재 / 빨강 고장.
팀 USD 파일은 저장하지 않는다 (세션 레이어만 수정). 물리는 돌리지 않는다 (위치를 직접 놓는 재생).
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from time import monotonic

HERE = Path(__file__).resolve()
REPO = HERE.parents[3]

ap = argparse.ArgumentParser()
ap.add_argument("--record", required=True)
ap.add_argument("--scene", default=str(REPO / "isaacpjt/fab_scene/fab_nnfc.usd"))
ap.add_argument("--speed", type=float, default=1.0, help="재생 배속 (1 = 실제 시간)")
ap.add_argument("--loop", action="store_true")
ap.add_argument("--headless", action="store_true")
args, _ = ap.parse_known_args()

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({"headless": args.headless})

from isaacsim.core.utils.stage import get_current_stage, open_stage  # noqa: E402
from isaacsim.core.utils.viewports import set_camera_view  # noqa: E402
from pxr import Gf, Sdf, UsdGeom  # noqa: E402

COLORS = {"IDLE": (0.6, 0.6, 0.6), "EMPTY": (0.1, 0.45, 0.95), "STAGE": (0.1, 0.45, 0.95),
          "CARRY": (0.1, 0.8, 0.3), "HOT": (0.95, 0.2, 0.6), "HOIST": (1.0, 0.85, 0.1), "STOPPED": (0.95, 0.1, 0.1)}
ROOT = "/World/FabReplay"


class Mover:
    """USD에 이미 있는 translate/orient 를 세션 레이어에서 덮어쓴다 (스케일 유지)."""

    def __init__(self, prim, marker_path, marker_z):
        xf = UsdGeom.Xformable(prim)
        ops = {op.GetOpName(): op for op in xf.GetOrderedXformOps()}
        self.t = ops.get("xformOp:translate") or xf.AddTranslateOp()
        self.o = ops.get("xformOp:orient") or xf.AddOrientOp()
        self.z = self.t.Get()[2] if self.t.Get() is not None else 0.0
        self.quat_t = Gf.Quatd if "quatd" in str(self.o.GetAttr().GetTypeName()) else Gf.Quatf
        m = UsdGeom.Sphere.Define(prim.GetStage(), marker_path)
        m.CreateRadiusAttr(0.18)
        self.mt = m.AddTranslateOp()
        self.mc = m.CreateDisplayColorAttr()
        self.marker_z = marker_z
        self.state = None

    def set(self, x, y, yaw, state):
        self.t.Set(Gf.Vec3d(x, y, self.z))
        h = math.radians(yaw) / 2
        self.o.Set(self.quat_t(math.cos(h), 0.0, 0.0, math.sin(h)))
        self.mt.Set(Gf.Vec3d(x, y, self.marker_z))
        if state != self.state:
            self.mc.Set([Gf.Vec3f(*COLORS.get(state, (1, 1, 1)))])
            self.state = state


def lerp_angle(a, b, u):
    d = (b - a + 180) % 360 - 180
    return a + d * u


def main():
    rec = json.loads(Path(args.record).read_text(encoding="utf-8"))
    frames = rec["frames"]
    if not open_stage(args.scene):
        raise RuntimeError(f"USD 장면을 열 수 없습니다: {args.scene}")
    stage = get_current_stage()
    stage.SetEditTarget(stage.GetSessionLayer())
    UsdGeom.Xform.Define(stage, ROOT)
    movers = {}
    for vid, path in rec["oht_prims"].items():
        prim = stage.GetPrimAtPath(path)
        if prim and prim.IsValid():
            movers[vid] = Mover(prim, f"{ROOT}/{vid}_mark", 3.95)
    amr_ids = sorted(frames[0]["amr"])
    for i, vid in enumerate(amr_ids):
        path = f"/World/AMR{i + 1}"
        prim = stage.GetPrimAtPath(path)
        if not prim or not prim.IsValid():
            prim = stage.DefinePrim(path, "Xform")
            prim.GetReferences().AddInternalReference(Sdf.Path("/World/AMR1"))
        movers[vid] = Mover(prim, f"{ROOT}/{vid}_mark", 1.1)
    set_camera_view(eye=[0.0, -42.0, 38.0], target=[0.0, 0.0, 0.0])
    print(f"[재생] {args.record}: 모드 {rec['mode']}, OHT {len(rec['oht_prims'])}대, AMR {len(amr_ids)}대, "
          f"{len(frames)}초 기록, {args.speed}배속")
    print(f"[재생] 이 기록의 KPI: {rec['kpi']}")
    start = monotonic()
    last_log = -1
    while app.is_running():
        t = (monotonic() - start) * args.speed
        if t >= len(frames) - 1:
            if not args.loop:
                t = len(frames) - 1.001
            else:
                start = monotonic()
                t = 0.0
        i = int(t)
        u = t - i
        f0, f1 = frames[i], frames[min(i + 1, len(frames) - 1)]
        for kind in ("oht", "amr"):
            for vid, a in f0[kind].items():
                m = movers.get(vid)
                if m is None:
                    continue
                b = f1[kind].get(vid, a)
                # 레일 셀이 끊기는 곳(다른 엣지로 점프)은 보간하지 않음
                jump = math.dist(a[:2], b[:2]) > 6
                x = a[0] if jump else a[0] + (b[0] - a[0]) * u
                y = a[1] if jump else a[1] + (b[1] - a[1]) * u
                m.set(x, y, lerp_angle(a[2], b[2], u), a[3])
        if int(t) // 30 != last_log:
            last_log = int(t) // 30
            print(f"[재생] t={int(t)//60}:{int(t)%60:02d}  운반 {f0['moves']}건 (AMR {f0['amr_moves']})  "
                  f"정체 위험 베이 {f0.get('risk', {})}")
        app.update()
    app.close()


if __name__ == "__main__":
    main()
