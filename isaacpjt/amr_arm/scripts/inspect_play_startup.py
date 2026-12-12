"""Observe native timeline PLAY without World/reset or any joint commands.

Diagnostic only. Source USD and gains remain unchanged. Tensor access reads
PhysX joint state and gains; no controller/targets/poses are applied.
"""
import argparse
import json
from pathlib import Path

p = argparse.ArgumentParser()
p.add_argument('--stage', type=Path, required=True)
p.add_argument('--out', type=Path, required=True)
p.add_argument('--updates', type=int, default=360)
p.add_argument('--align-arm-initial-state', action='store_true',
               help='Diagnostic comparison in anonymous memory only, before PLAY')
a, _ = p.parse_known_args()
from isaacsim import SimulationApp
app = SimulationApp({'headless': True, 'width': 1100, 'height': 800})

import numpy as np
import omni.usd
import omni.timeline
import omni.physics.tensors as tensors
from pxr import UsdPhysics, UsdGeom, PhysxSchema
from isaacsim.core.utils.viewports import set_camera_view
from omni.kit.viewport.utility import get_active_viewport, capture_viewport_to_file

a.out.mkdir(parents=True, exist_ok=False)
ctx = omni.usd.get_context()
ctx.new_stage()
stage = ctx.get_stage()
stage.GetRootLayer().subLayerPaths = [str(a.stage.resolve())]
for _ in range(12): app.update()
roots = [str(p.GetPath()) for p in stage.Traverse() if p.HasAPI(UsdPhysics.ArticulationRootAPI)
         and p.GetName() == 'base_link']
assert len(roots) == 1, roots
drives = {}
for prim in stage.Traverse():
    if prim.IsA(UsdPhysics.RevoluteJoint) and prim.GetName().startswith('arm_'):
        drives[str(prim.GetPath())] = dict(applied_schemas=prim.GetAppliedSchemas(),
            attributes={x.GetName(): x.Get() for x in prim.GetAttributes()
                        if x.HasAuthoredValueOpinion() and x.GetName().startswith('drive:')})
        if a.align_arm_initial_state:
            # Initialize once BEFORE simulation, never overwrite a moving pose.
            initial = PhysxSchema.JointStateAPI.Apply(prim, 'angular')
            initial.CreatePositionAttr(UsdPhysics.DriveAPI(prim,'angular').GetTargetPositionAttr().Get())
            initial.CreateVelocityAttr(0.)
set_camera_view(eye=[3., 3., 2.6], target=[0., 0., .7])
capture_viewport_to_file(get_active_viewport(),str(a.out/'before_play.png'))
for _ in range(12): app.update()
timeline = omni.timeline.get_timeline_interface()
timeline.play()
for _ in range(3): app.update()
sim = tensors.create_simulation_view('numpy')
view = sim.create_articulation_view(roots[0])
names = list(view.shared_metatype.dof_names)
result = dict(source=str(a.stage.resolve()),no_world_reset=True,no_joint_commands=True,
    diagnostic_arm_initial_state_overlay=a.align_arm_initial_state,
    meters_per_unit=UsdGeom.GetStageMetersPerUnit(stage),authored_drives=drives,dof_names=names,
    runtime_stiffness=view.get_dof_stiffnesses().tolist(),
    runtime_damping=view.get_dof_dampings().tolist(),
    runtime_max_force=view.get_dof_max_forces().tolist())
f = (a.out/'joints.jsonl').open('w')
try:
    for i in range(a.updates):
        app.update()
        if i % 6 == 0:
            f.write(json.dumps(dict(update=i,timeline_time=timeline.get_current_time(),
                positions=view.get_dof_positions().tolist(),velocities=view.get_dof_velocities().tolist(),
                root_transform=view.get_root_transforms().tolist()))+'\n')
        if i in (30,a.updates-12):
            capture_viewport_to_file(get_active_viewport(),str(a.out/f'play_{i}.png'))
    for _ in range(12):app.update()
finally:
    f.close()
    (a.out/'drives.json').write_text(json.dumps(result,indent=2)+'\n')
    timeline.stop()
    app.close()
