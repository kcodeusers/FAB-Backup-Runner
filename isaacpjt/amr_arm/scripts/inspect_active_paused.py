"""Launch Isaac GUI and capture the actual viewport without playing physics.

Run with the installed Isaac python.sh. The window stays open for user review.
Review cameras/light are session-layer edits; asset files are never saved here.
"""
from pathlib import Path
import argparse,json,time,sys
sys.dont_write_bytecode=True
parser=argparse.ArgumentParser();parser.add_argument('--stage',type=Path);parser.add_argument('--evidence',type=Path);args=parser.parse_args()
ROOT=Path(__file__).resolve().parents[1];scene=(args.stage or ROOT/'scene.usda').resolve();out=(args.evidence or ROOT/'evidence').resolve();out.mkdir(parents=True,exist_ok=True)
from isaacsim import SimulationApp
app=SimulationApp({'headless':False,'width':1600,'height':1000,'renderer':'RayTracedLighting','fast_shutdown':False})
try:
 import asyncio,omni.usd,omni.timeline,omni.kit.app,omni.ui as ui
 from omni.kit.viewport.utility import get_active_viewport,capture_viewport_to_file,next_viewport_frame_async
 from pxr import Usd,UsdGeom,UsdLux,Gf
 timeline=omni.timeline.get_timeline_interface();timeline.pause();ctx=omni.usd.get_context();assert ctx.open_stage(str(scene));print('ISAAC_STAGE_OPEN_PAUSED',scene,flush=True)
 for _ in range(160):app.update()
 timeline.pause();stage=ctx.get_stage();assert stage and not timeline.is_playing();stage.SetEditTarget(stage.GetSessionLayer())
 eye=Gf.Vec3d(-2.,-2.7,2.0);target=Gf.Vec3d(-.13,0,.68);matrix=Gf.Matrix4d().SetLookAt(eye,target,Gf.Vec3d(0,0,1)).GetInverse();camera=UsdGeom.Camera.Define(stage,'/World/PausedReviewCamera');xf=UsdGeom.Xformable(camera);xf.ClearXformOpOrder();xf.AddTransformOp().Set(matrix);camera.CreateFocalLengthAttr(40);camera.CreateHorizontalApertureAttr(36);camera.CreateVerticalApertureAttr(22.5);camera.CreateClippingRangeAttr(Gf.Vec2f(.05,100))
 viewport=get_active_viewport();assert viewport;viewport.camera_path=str(camera.GetPath());viewport.set_texture_resolution((1600,1000))
 panel=ui.Window('FABMOVER local review - PAUSED',width=650,height=110)
 with panel.frame:
  with ui.VStack():
   ui.Label('ACTIVE LOCAL USD | 4 nav cameras + 2 LiDAR | custom 245 mm head')
   ui.Label('PAUSED DISPLAY INSPECTION ONLY - no driving, grasp or vibration test')
   ui.Label('No asset save / commit / push / PR from this inspection')
 for _ in range(120):app.update()
 async def capture():
  assert not timeline.is_playing()
  await next_viewport_frame_async(viewport)
  shot=capture_viewport_to_file(viewport,file_path=str(out/'actual_isaac_paused_20261212.png'))
  await shot.wait_for_result(completion_frames=30)
  for _ in range(10):await omni.kit.app.get_app().next_update_async()
  assert (out/'actual_isaac_paused_20261212.png').exists()
  robot=stage.GetPrimAtPath('/World/fabmover_01');cams=[str(p.GetPath()) for p in Usd.PrimRange(robot) if p.IsA(UsdGeom.Camera)]
  report={'scope':'actual Isaac GUI viewport inspection while timeline paused;not a driving/physics or sensor-output validation','stage':str(scene),'timeline_playing':timeline.is_playing(),'timeline_time_s':timeline.get_current_time(),'native_camera_prims_under_robot':cams,'physics_play_called':False,'world_step_called':False,'asset_files_saved':False,'capture':'actual_isaac_paused_20261212.png','window_left_open_for_user':True}
  assert not report['timeline_playing'];(out/'actual_isaac_paused_check_20261212.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n');print('PAUSED_CAPTURE_READY',json.dumps(report),flush=True)
 task=asyncio.ensure_future(capture())
 while app.is_running() and not task.done():app.update()
 if task.done():task.result()
 print('READY_FOR_USER_REVIEW_WINDOW_OPEN',flush=True)
 while app.is_running():app.update();time.sleep(.01)
finally:app.close()
