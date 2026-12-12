"""Executed inside the full Isaac GUI. No SimulationApp, play or physics step."""
import asyncio,json,hashlib
from pathlib import Path
import omni.usd,omni.timeline,omni.kit.app
from omni.kit.viewport.utility import get_active_viewport,capture_viewport_to_file,next_viewport_frame_async
from pxr import UsdGeom,Gf
ROOT=Path(__file__).resolve().parents[1]

async def open_paused():
 timeline=omni.timeline.get_timeline_interface();timeline.pause()
 ctx=omni.usd.get_context();result=await ctx.open_stage_async(str(ROOT/'scene.usda'));assert result[0]
 for _ in range(80):await omni.kit.app.get_app().next_update_async()
 timeline.pause();stage=ctx.get_stage();stage.SetEditTarget(stage.GetSessionLayer())
 cam=UsdGeom.Camera.Define(stage,'/World/PausedReviewCamera');x=UsdGeom.Xformable(cam);x.ClearXformOpOrder();x.AddTransformOp().Set(Gf.Matrix4d().SetLookAt(Gf.Vec3d(-2,-2.7,2),Gf.Vec3d(-.13,0,.68),Gf.Vec3d(0,0,1)).GetInverse());cam.CreateFocalLengthAttr(40);cam.CreateHorizontalApertureAttr(36);cam.CreateVerticalApertureAttr(22.5)
 cam.CreateClippingRangeAttr(Gf.Vec2f(.01,100))
 viewport=get_active_viewport();assert viewport;viewport.camera_path=str(cam.GetPath());viewport.set_texture_resolution((1600,1000))
 for _ in range(180):await omni.kit.app.get_app().next_update_async()
 assert not timeline.is_playing()
 async def capture(name):
  assert not timeline.is_playing()
  await next_viewport_frame_async(viewport)
  shot=capture_viewport_to_file(viewport,file_path=str(ROOT/'evidence'/name))
  await shot.wait_for_result(completion_frames=30)
  assert (ROOT/'evidence'/name).exists()
 empty=not stage.GetPrimAtPath('/World/fabmover_01/links/carrier_S1').IsActive()
 label='empty_pod' if empty else 'centered'
 whole='actual_isaac_'+label+'_rack_20261212.png';await capture(whole)
 tool=stage.GetPrimAtPath('/World/fabmover_01/Manipulator/links/gripper_fixed');assert tool
 T=UsdGeom.XformCache().GetLocalToWorldTransform(tool)
 eye=T.Transform(Gf.Vec3d(.70,-.50,.42));target=T.Transform(Gf.Vec3d(.015,.0175,.20));up=T.TransformDir(Gf.Vec3d(0,0,1))
 x.GetOrderedXformOps()[0].Set(Gf.Matrix4d().SetLookAt(eye,target,up).GetInverse())
 for _ in range(90):await omni.kit.app.get_app().next_update_async()
 detail='actual_isaac_'+label+'_tool_20261212.png';await capture(detail)
 x.GetOrderedXformOps()[0].Set(Gf.Matrix4d().SetLookAt(Gf.Vec3d(-2,-2.7,2),Gf.Vec3d(-.13,0,.68),Gf.Vec3d(0,0,1)).GetInverse())
 assert not timeline.is_playing() and timeline.get_current_time()==0
 data={'launch_mode':'full Isaac GUI,session-layer review camera','stage':str(ROOT/'scene.usda'),'timeline_playing':timeline.is_playing(),'timeline_time_s':timeline.get_current_time(),'physics_play_called':False,'world_step_called':False,'asset_saved':False,'captures':[whole,detail],'latest_layer_sha256':hashlib.sha256((ROOT/'layers'/('empty_pod_20261212.usda' if empty else 'centering_rack_20261212.usda')).read_bytes()).hexdigest(),'built_in_test_FOUPs':0 if empty else 4,'window_left_open_for_user':True,'status':label+' revision opened paused;not dynamics or sensor-output validation'}
 (ROOT/'evidence'/('actual_isaac_'+label+'_check_20261212.json')).write_text(json.dumps(data,ensure_ascii=False,indent=2)+'\n');print('FULL_GUI_PAUSED_READY',json.dumps(data),flush=True)

review_task=asyncio.ensure_future(open_paused())
