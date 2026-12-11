"""Author official native sensor references and static mount/optical contracts.
Does not run Isaac, rendering, ROS2 or any validation scenario.
"""
from pathlib import Path
import sys,json,math
import numpy as np
from scipy.spatial.transform import Rotation
from pxr import Usd,UsdGeom,UsdPhysics,UsdLux,Gf,Sdf
OUT=Path(__file__).resolve().parents[1]
def quat(R):
    x,y,z,w=Rotation.from_matrix(R).as_quat();return Gf.Quatf(float(w),Gf.Vec3f(float(x),float(y),float(z)))
def pose(p,xyz,rpy):
    xf=UsdGeom.Xformable(p);xf.AddTranslateOp().Set(Gf.Vec3d(*xyz));xf.AddOrientOp().Set(quat(Rotation.from_euler('xyz',rpy).as_matrix()))
def matrix(p):return np.asarray(UsdGeom.XformCache().GetLocalToWorldTransform(p)).T
s=Usd.Stage.CreateNew(str(OUT/'layers/navigation_sensors.usda'));UsdGeom.SetStageMetersPerUnit(s,1);UsdGeom.SetStageUpAxis(s,'Z')
root=UsdGeom.Xform.Define(s,'/FABMOVER');s.SetDefaultPrim(root.GetPrim())
base='/FABMOVER/links/base_link';lidars=[];cameras=[]
for name,xyz,yaw in [('front',[.600,.310,.190],math.pi/4),('rear',[-.600,-.310,.190],5*math.pi/4)]:
    path=base+'/sensors/lidar_'+name;mount=UsdGeom.Xform.Define(s,path);pose(mount.GetPrim(),xyz,[0,0,yaw])
    native=UsdGeom.Xform.Define(s,path+'/microScan3');native.GetPrim().GetReferences().AddReference('../external/isaac51/Isaac/Sensors/SICK/microScan3/SICK_microScan3.usd')
    native.GetPrim().GetVariantSet('sensor').SetVariantSelection('Profile_6')
    omni=next(p for p in Usd.PrimRange(native.GetPrim()) if p.GetTypeName()=='OmniLidar')
    values={k:omni.GetAttribute('omni:sensor:Core:'+k).Get() for k in ['scanRateBaseHz','nearRangeM','farRangeM']}
    lidars.append({'id':'lidar_'+name,'mount_path':path,'native_sensor_prim':str(omni.GetPath()),'frame':'lidar_'+name+'_frame',
        'mount_xyz_m':xyz,'mount_rpy_rad':[0,0,yaw],'base_T_sensor':matrix(omni).tolist(),'model':'SICK microScan3 functional substitute, not confirmed BEC BOM',
        'native_variant':'Profile_6','native_authored_values':values,'protective_field_profile_m':9.,'measurement_range_is_not_protective_field':True,
        'points_and_scan_runtime_status':'not_tested','proposed_publish_hz':20,'source':'official Isaac5.1 native OmniLidar/case profiles'})
for name,xyz,yaw in [('front',[.588,0,.505],0.),('rear',[-.588,0,.505],math.pi)]:
    path=base+'/sensors/camera_'+name;mount=UsdGeom.Xform.Define(s,path);pose(mount.GetPrim(),xyz,[0,math.radians(8),yaw])
    native=UsdGeom.Xform.Define(s,path+'/D455');native.GetPrim().GetReferences().AddReference('../external/isaac51/Isaac/Sensors/Intel/RealSense/rsd455.usd','/Root/RSD455')
    # Sensors are rigidly mounted visual/sensor hierarchies, with their mass lumped
    # into the chassis. Remove native nested dynamic bodies and unused IR/IMU.
    deactivate=[]
    for p in list(Usd.PrimRange(native.GetPrim())):
        for api in [UsdPhysics.RigidBodyAPI,UsdPhysics.MassAPI,UsdPhysics.CollisionAPI]:
            if p.HasAPI(api):p.RemoveAPI(api)
        if any(t in p.GetName() for t in ['OV9782_Left','OV9782_Right']) or 'Imu' in p.GetTypeName():deactivate.append(p.GetPath())
    for path_to_disable in deactivate:
        p=s.GetPrimAtPath(path_to_disable)
        if p:p.SetActive(False)
    streams={}
    for stream,leaf in [('color','Camera_OmniVision_OV9782_Color'),('depth','Camera_Pseudo_Depth')]:
        p=s.GetPrimAtPath(path+'/D455/'+leaf);cam=UsdGeom.Camera(p)
        original={'focalLength':cam.GetFocalLengthAttr().Get(),'horizontalAperture':cam.GetHorizontalApertureAttr().Get(),'verticalAperture':cam.GetVerticalApertureAttr().Get()}
        f=float(cam.GetFocalLengthAttr().Get());h=float(cam.GetHorizontalApertureAttr().Get())
        # Keep native RGB optics. Depth uses nominal87deg HFOV as an explicit
        # ideal-pinhole proposal; vertical aperture follows square pixels at16:9.
        if stream=='depth':h=2*f*math.tan(math.radians(87)/2)
        cam.CreateHorizontalApertureAttr(h);cam.CreateVerticalApertureAttr(h*360/640);cam.CreateFStopAttr(0.)
        cam.CreateClippingRangeAttr(Gf.Vec2f(.05,20. if stream=='depth' else 50.))
        p.CreateAttribute('cameraProjectionType',Sdf.ValueTypeNames.String).Set('pinhole')
        native_T=matrix(p);optical_T=native_T@np.diag([1,-1,-1,1]);fx=640*f/h
        streams[stream]={'camera_prim':str(p.GetPath()),'frame':'camera_'+name+'_'+stream+'_optical_frame','resolution':[640,360],'frequency_hz':15,
            'encoding':'rgb8' if stream=='color' else '32FC1','K':[[fx,0,320],[0,fx,180],[0,0,1]],'distortion_model':'plumb_bob','D':[0.,0.,0.,0.,0.],
            'projection':'ideal pinhole; not physical stereo/distortion/noise accuracy','original_native_optics':original,
            'authored_optics':{'focalLength':f,'horizontalAperture':h,'verticalAperture':h*360/640},
            'horizontal_fov_deg':math.degrees(2*math.atan(h/(2*f))),'vertical_fov_deg':math.degrees(2*math.atan(h*360/640/(2*f))),
            'base_T_optical':optical_T.tolist(),'depth_definition':'optical Z metres' if stream=='depth' else None,
            'clip_range_m':[.05,20. if stream=='depth' else 50.]}
    cameras.append({'id':'camera_'+name,'mount_path':path,'mount_xyz_m':xyz,'mount_rpy_rad':[0,math.radians(8),yaw],
        'model':'RealSense D455 functional substitute, not confirmed BEC BOM','streams':streams,'aligned_RGB_depth':False,
        'alignment_note':'Native RGB/depth extrinsic retained. Separate CameraInfo/optical TF; no alignment claim.',
        'depth_working_range_reference_m':[.6,6.],'IMU_and_IR_streams':'not activated / not claimed','runtime_status':'not_tested'})
s.GetRootLayer().Save()
(OUT/'config/sensors.json').write_text(json.dumps({'sensor_BOM_status':'simulation proposal, not BEC factory BOM','lidars':lidars,'cameras':cameras,
    'USD_camera_axes':'-Z forward,+Y up','ROS_optical_axes':'+Z forward,+X right,+Y down','runtime_sensor_and_ROS2_validation':'not_tested_by_user_request',
    'full_360_visibility_verified':False,'source_path_discrepancy':'Docs label intel/RealSense; actual official asset URL uses Intel/RealSense (case-sensitive).',
    'masses':'lumped assumed sensor mass in base_link; native nested rigid bodies removed','shared_navigation_configuration_changed':False},ensure_ascii=False,indent=2)+'\n')

# Independent authoring scene: opens the asset with floor/light, stays still
# until the user starts a later runtime or presses play.
scene=Usd.Stage.CreateNew(str(OUT/'scene.usda'));UsdGeom.SetStageMetersPerUnit(scene,1);UsdGeom.SetStageUpAxis(scene,'Z')
world=UsdGeom.Xform.Define(scene,'/World');scene.SetDefaultPrim(world.GetPrim())
robot=UsdGeom.Xform.Define(scene,'/World/fabmover_01');robot.GetPrim().GetReferences().AddReference('./robot.usd');pose(robot.GetPrim(),[0,0,.003],[0,0,0])
phy=UsdPhysics.Scene.Define(scene,'/World/PhysicsScene');phy.CreateGravityDirectionAttr(Gf.Vec3f(0,0,-1));phy.CreateGravityMagnitudeAttr(9.81)
ground=UsdGeom.Cube.Define(scene,'/World/Floor');ground.CreateSizeAttr(1);pose(ground.GetPrim(),[0,0,-.025],[0,0,0]);UsdGeom.Xformable(ground).AddScaleOp().Set(Gf.Vec3f(8,8,.05));ground.CreateDisplayColorAttr([Gf.Vec3f(.23,.26,.29)]);UsdPhysics.CollisionAPI.Apply(ground.GetPrim())
light=UsdLux.DomeLight.Define(scene,'/World/Light');light.CreateIntensityAttr(500)
cam=UsdGeom.Camera.Define(scene,'/World/Overview');cam.CreateFocalLengthAttr(35.);cam.CreateHorizontalApertureAttr(36.);cam.CreateClippingRangeAttr(Gf.Vec2f(.01,100))
UsdGeom.Xformable(cam).AddTransformOp().Set(Gf.Matrix4d().SetLookAt(Gf.Vec3d(2.5,-3.,2.1),Gf.Vec3d(0,0,.85),Gf.Vec3d(0,0,1)).GetInverse())
scene.GetRootLayer().Save()
print('AUTHORED native references:',len(lidars),'SICK +',len(cameras),'D455; no Isaac execution')
