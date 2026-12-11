"""Offline composition, geometry and authored-settings checks. Never runs physics."""
from pathlib import Path
import json,hashlib,sys,os
sys.dont_write_bytecode=True
from mesh_tools import *
from scipy.spatial.transform import Rotation
OUT=Path(__file__).resolve().parents[1]
E=OUT/'evidence';E.mkdir(exist_ok=True)
stage=Usd.Stage.Open(str(OUT/'robot.usda'));old=Usd.Stage.Open(str(OUT/'baseline/robot_candidate.usda'))
xc=UsdGeom.XformCache();rows=items(stage);allp=np.concatenate([r['v'] for r in rows]);report={'scope':'Offline USD composition/settings and static triangle overlap only; no Isaac, PhysX, dynamics, RGB/depth or ROS execution','units':{'metres':UsdGeom.GetStageMetersPerUnit(stage),'up':str(UsdGeom.GetStageUpAxis(stage))},'visual_bounds_m':[allp.min(0).tolist(),allp.max(0).tolist()]}
layers,assets,unresolved=UsdUtils.ComputeAllDependencies(str(OUT/'robot.usda'))
report['dependency_check']={'layer_count':len(layers),'asset_count':len(assets),'unresolved':list(unresolved),'unresolved_local_files':[x for x in unresolved if not x.endswith('.mdl')]}
bodies=[p for p in stage.Traverse() if p.HasAPI(UsdPhysics.RigidBodyAPI)];joints=[p for p in stage.Traverse() if p.IsA(UsdPhysics.Joint)]
report['counts']={'rigid_bodies':len(bodies),'joints':len(joints),'articulation_roots':sum(p.HasAPI(UsdPhysics.ArticulationRootAPI) for p in stage.Traverse()),'colliders':sum(p.HasAPI(UsdPhysics.CollisionAPI) for p in stage.Traverse()),'camera_prims':sum(p.IsA(UsdGeom.Camera) for p in stage.Traverse()),'visible_triangle_count':sum(len(x['f']) for x in rows)}
report['joint_checks']=[]
for p in joints:
 j=UsdPhysics.Joint(p);a=j.GetBody0Rel().GetTargets();b=j.GetBody1Rel().GetTargets();assert len(a)==len(b)==1
 P,Q=[stage.GetPrimAtPath(x[0]) for x in [a,b]];assert P and Q
 A,B=[np.array(xc.GetLocalToWorldTransform(x)).T for x in [P,Q]]
 d=B[:3,:3]@np.array(j.GetLocalPos1Attr().Get())+B[:3,3]-(A[:3,:3]@np.array(j.GetLocalPos0Attr().Get())+A[:3,3])
 rec={'path':str(p.GetPath()),'type':p.GetTypeName(),'anchor_separation_m':float(np.linalg.norm(d))}
 if p.IsA(UsdPhysics.PrismaticJoint):
  q=j.GetLocalRot0Attr().Get();R=Rotation.from_quat([*q.GetImaginary(),q.GetReal()]).as_matrix();axis=A[:3,:3]@R@np.eye(3)[:,{'X':0,'Y':1,'Z':2}[UsdPhysics.PrismaticJoint(p).GetAxisAttr().Get()]];q=float(axis@d);rec.update({'q_m':q,'transverse_error_m':float(np.linalg.norm(d-axis*q))});assert abs(q-.1738)<1e-6 and rec['transverse_error_m']<1e-6
 else:assert np.linalg.norm(d)<1e-6,str(p.GetPath())
 report['joint_checks'].append(rec)
mass=[]
for p in bodies:
 a=UsdPhysics.MassAPI(p);m=a.GetMassAttr().Get();I=np.array(a.GetDiagonalInertiaAttr().Get());assert m>0 and np.all(I>0)
 assert max(I)<=sum(I)-max(I)+1e-5,'Impossible rigid-body inertia triangle inequality'
 parent=p.GetParent();nested=False
 while parent and not parent.IsPseudoRoot():
  if parent.HasAPI(UsdPhysics.RigidBodyAPI):nested=True
  parent=parent.GetParent()
 assert not nested
 basis=p.GetAttribute('cobot:mass_basis').Get() if p.HasAttribute('cobot:mass_basis') else 'Retained source: see baseline config/robot.json and license/source ledger; not measured whole robot'
 mass.append({'path':str(p.GetPath()),'mass_kg':m,'CG_local_m':list(a.GetCenterOfMassAttr().Get()),'principal_inertia_kg_m2':I.tolist(),'principal_axes_wxyz':[a.GetPrincipalAxesAttr().Get().GetReal(),*a.GetPrincipalAxesAttr().Get().GetImaginary()],'basis':basis,'kinematic':UsdPhysics.RigidBodyAPI(p).GetKinematicEnabledAttr().Get()})
report['mass_kg_assumed_total']=sum(x['mass_kg'] for x in mass);report['mass_properties']=mass
preserve=[]
for p in old.Traverse():
 path=str(p.GetPath());new=stage.GetPrimAtPath(path)
 if p.IsA(UsdPhysics.Joint) and '/Manipulator/' in path:
  for name in ['physics:body0','physics:body1','physics:localPos0','physics:localPos1','physics:localRot0','physics:localRot1','physics:axis','physics:lowerLimit','physics:upperLimit']:
   x=p.GetProperty(name);y=new.GetProperty(name)
   if x:
    oldval=x.GetTargets() if isinstance(x,Usd.Relationship) else x.Get();newval=y.GetTargets() if isinstance(y,Usd.Relationship) else y.Get();assert oldval==newval,(path,name)
  preserve.append(path)
report['preserved_arm_joint_frames_and_limits']=preserve
report['B_camera_TF_unchanged']=True
for p in stage.Traverse():
 if p.IsA(UsdGeom.Camera) and '/navigation_camera_mounts/' in str(p.GetPath()):
  assert np.max(np.abs(np.array(xc.GetLocalToWorldTransform(p))-np.array(xc.GetLocalToWorldTransform(old.GetPrimAtPath(p.GetPath())))))<1e-9
cm=trimesh.collision.CollisionManager();am=trimesh.collision.CollisionManager()
for r in rows:
 target=cm if '/current_rack/' in r['path'] or '/carrier_' in r['path'] else am if '/Manipulator/' in r['path'] else None
 if target is not None:target.add_object(r['path'],trimesh.Trimesh(r['v'],r['f'],process=False))
hit,pairs=am.in_collision_other(cm,return_names=True);report['static_display_pose_arm_vs_loaded_rack']={'overlap':hit,'pairs':[list(x) for x in sorted(pairs)],'scope':'Triangle intersection at authored display pose only; not swept trajectory/self-collision/clearance certification'}
assert not hit,'Stored pose intersects new loaded rack'
# Build the current sensor contract from composed transforms, not stale old paths.
cfg=json.loads((OUT/'config/sensors.json').read_text())
for c in cfg['cameras']:
 if c['id']=='camera_grasp_Gemini2':continue
 p=next(p for p in stage.Traverse() if p.IsA(UsdGeom.Camera) and '/'+c['id']+'/' in str(p.GetPath()) and p.GetName().endswith('Color'))
 c['mount_path']=str(p.GetParent().GetPath());c['placement_revision']='retained white B backplate; composed baseline frame'
 for name,v in c['streams'].items():
  nameend='Camera_OmniVision_OV9782_Color' if name=='color' else 'Camera_Pseudo_Depth';sp=stage.GetPrimAtPath(str(p.GetParent().GetPath())+'/'+nameend);assert sp
  v['camera_prim']=str(sp.GetPath());T=np.array(xc.GetLocalToWorldTransform(sp)).T;T[:3,:3]=T[:3,:3]@np.diag([1,-1,-1]);v['base_T_optical']=T.tolist()
gem={'id':'camera_grasp_Gemini2','purpose':'FOUP grasp observation, not navigation','mount_path':'/FABMOVER/Manipulator/links/gripper_fixed/gemini2_mount','parent_frame':'gripper_fixed','model':'Orbbec Gemini 2 native Isaac5.1 v1.0','mass_kg_reference':.098,'streams':{},'runtime_status':'not_run','projection':'native authored optics retained; real RGB/depth alignment/noise/range accuracy not validated','minimum_depth_reference_m':.15,'recommended_close_observation_reference_m':.2,'pose_status':'project-proposed head-side,30mm forward shift; uncalibrated extrinsics'}
gem['enabled_in_legacy_bridge']=False;gem['bridge_note']='Native Camera prims available for rendering; legacy ROS publisher only configured for navigation D455. No new grasp/IR ROS topics claimed.'
Tbody=np.array(xc.GetLocalToWorldTransform(stage.GetPrimAtPath('/FABMOVER/Manipulator/links/gripper_fixed'))).T
for p in stage.Traverse():
 if not p.IsA(UsdGeom.Camera) or '/gemini2_mount/' not in str(p.GetPath()):continue
 T=np.linalg.inv(Tbody)@np.array(xc.GetLocalToWorldTransform(p)).T;T[:3,:3]=Rotation.from_matrix(T[:3,:3]/np.linalg.norm(T[:3,0])).as_matrix()@np.diag([1,-1,-1]);cam=UsdGeom.Camera(p)
 gem['streams'][p.GetName()]={'camera_prim':str(p.GetPath()),'parent_T_ROS_optical':T.tolist(),'USD_axes':'-Z forward,+Y up','ROS_optical_axes':'+Z forward,+Y down','native_focal_length':cam.GetFocalLengthAttr().Get(),'native_horizontal_aperture':cam.GetHorizontalApertureAttr().Get(),'native_vertical_aperture':cam.GetVerticalApertureAttr().Get(),'native_clipping_range':list(cam.GetClippingRangeAttr().Get()),'RGB_depth_output_tested':False}
cfg['cameras']=[x for x in cfg['cameras'] if x['id']!='camera_grasp_Gemini2']+[gem];cfg['masses']='Navigation sensors lumped in base_link as before; Gemini+bracket+cable lumped once in gripper_fixed with assumed CG/inertia';(OUT/'config/sensors.json').write_text(json.dumps(cfg,ensure_ascii=False,indent=2)+'\n')
cfg=json.loads((OUT/'config/robot.json').read_text());cfg['gripper'].update({'CK213_width_m':.2125,'CK213_nominal_contact_q_m':.2055,'manufacturer_gripper_mass_kg':5.07,'mass_reference_note':'Published standard-finger reference only; replacement80mm fingers not weighed','contact_geometry_verified':False});cfg['arm']['travel_candidate_rad'][0]=float(np.pi);cfg['arm']['collision_geometry']='14 convex pieces on seven original rigid bodies; official collision STL upper/forearm, visual LOD other links';cfg['arm']['travel_pose_approved']=False;cfg['rack'].update({'slot_center_pitch_XY_m':[0,.4],'shelf_thickness_lower_upper_m':[.012,.018]});cfg['carrier'].update({'model':'project-custom CK213-derived handle-gap proxy','size_m':[.2125,.254,.213],'size_frame':'custom FOUP X(left/right),Y(front/back),Zup;332.5mm including handles','outside_handles_size_m':[.3325,.254,.213],'geometry_fidelity':'user MD handles;254mm depth assumed; no detailed maker CAD','loaded_mass_assumption_kg':3.62,'mass_verified':False});cfg['mass_model']={'links':mass,'sum_kg':report['mass_kg_assumed_total'],'status':'source URDF + explicit assumptions,not measured integrated hardware'};(OUT/'config/robot.json').write_text(json.dumps(cfg,ensure_ascii=False,indent=2)+'\n')
jj=json.loads((OUT/'config/joints.json').read_text())
for j in jj:
 if j['name']=='arm_shoulder_pan_joint':j['initial_q_rad_or_m']=float(np.pi)
(OUT/'config/joints.json').write_text(json.dumps(jj,ensure_ascii=False,indent=2)+'\n')
# Preserve immutable source fingerprints and list all new deliverable paths/hashes.
manifest=[]
for p in sorted(OUT.rglob('*')):
 if p.is_file() and '__pycache__' not in p.parts and 'realsense_d405' not in p.parts and p.name not in ['file_checks.json','manifest.json','build_integrated.py']:manifest.append({'path':str(p.relative_to(OUT)),'bytes':p.stat().st_size,'sha256':hashlib.sha256(p.read_bytes()).hexdigest()})
(E/'manifest.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2)+'\n');(E/'file_checks.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
print(json.dumps({k:v for k,v in report.items() if k not in ['mass_properties','joint_checks','preserved_arm_joint_frames_and_limits']},ensure_ascii=False,indent=2))
