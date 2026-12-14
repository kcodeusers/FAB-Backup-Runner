"""팀 robot.usda 에서 팔 · 그리퍼 링크의 겉모양(visual) 메시 꼭짓점을 링크 좌표로 뽑아 npz 저장 (헤드리스 Isaac, 장면 없이 USD 만 읽음)
    ~/isaacsim/python.sh tools/extract_link_meshes.py 출력.npz
자기간섭 검사(tools/self_interference.py)는 이 점들 사이 최소 거리로 판정 — 충돌 메시(조각 1개 convex)는 너무 뭉툭해 과검출"""
import os
import sys
import numpy as np
try:                                   # usd-core 가 있으면 Isaac 없이 (.venv_vision/bin/python)
    from pxr import Usd, UsdGeom
    app = None
except ImportError:
    from isaacsim import SimulationApp
    app = SimulationApp({"headless": True})
    from pxr import Usd, UsdGeom  # noqa: E402

ROBOT = sys.argv[2] if len(sys.argv) > 2 else os.path.expanduser("~/workspace/FAB-Backup-Runner/isaacpjt/amr_arm/robot.usda")
LINKS = ["arm_shoulder_link", "arm_upper_arm_link", "arm_forearm_link", "arm_wrist_1_link", "arm_wrist_2_link",
         "arm_wrist_3_link", "tool_adapter", "gripper_fixed", "gripper_moving"]
st = Usd.Stage.Open(ROBOT)
root = st.GetDefaultPrim()
out = {}
for ln in LINKS:
    link = None
    for p in Usd.PrimRange(root):
        if p.GetName() == ln and "links" in str(p.GetPath()):
            link = p
            break
    if link is None:
        print("없음", ln)
        continue
    Tl = np.array(UsdGeom.Xformable(link).ComputeLocalToWorldTransform(Usd.TimeCode.Default())).T
    pts = []
    for p in Usd.PrimRange(link, Usd.TraverseInstanceProxies()):
        if not (p.IsA(UsdGeom.Mesh) or p.IsA(UsdGeom.Cube)) or "collision" in str(p.GetPath()).lower():
            continue
        if UsdGeom.Imageable(p).ComputeVisibility() == "invisible":
            continue
        if p.IsA(UsdGeom.Cube):          # 카메라 받침 판 등 (2026-12-12 새 로봇): 겉면 점 4 mm 간격
            h = UsdGeom.Cube(p).GetSizeAttr().Get() / 2
            g = np.linspace(-h, h, 9)
            X, Y, Z = np.meshgrid(g, g, g, indexing="ij")
            v = np.stack([X.ravel(), Y.ravel(), Z.ravel()], 1)
            v = v[np.any(np.isclose(np.abs(v), h), axis=1)]
        else:
            v = UsdGeom.Mesh(p).GetPointsAttr().Get()
            if v is None:
                continue
            v = np.asarray(v, float)
        Tm = np.array(UsdGeom.Xformable(p).ComputeLocalToWorldTransform(Usd.TimeCode.Default())).T
        M = np.linalg.inv(Tl) @ Tm
        pts.append(v @ M[:3, :3].T + M[:3, 3])
    if pts:
        P = np.vstack(pts)
        out[ln] = P
        print(ln, str(link.GetPath()), len(P), "점, 크기", np.round(P.max(0) - P.min(0), 3))
np.savez(sys.argv[1], **out)
if app is not None:
    app.close()
