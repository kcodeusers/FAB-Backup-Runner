"""Read-only active geometry/config checks; emits evidence only. Never runs physics."""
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
    oldval=x.GetTargets() if isinstance(x,Usd.Relationship) else x.Get();newval=y.GetTargets() if isinstance(y,Usd.Relationship) else y.Get()
    if path.endswith('/Manipulator/joints/arm_mount') and name=='physics:localPos0':
     assert np.max(abs(np.array(newval)-[-.47,0,.435]))<1e-6
    else:assert oldval==newval,(path,name)
  preserve.append(path)
report['preserved_arm_joint_frames_and_limits_except_requested_base_anchor']=preserve
cm=trimesh.collision.CollisionManager();am=trimesh.collision.CollisionManager()
for r in rows:
 target=cm if '/current_rack/' in r['path'] or '/carrier_' in r['path'] else am if '/Manipulator/' in r['path'] else None
 if target is not None:target.add_object(r['path'],trimesh.Trimesh(r['v'],r['f'],process=False))
hit,pairs=am.in_collision_other(cm,return_names=True);report['static_display_pose_arm_vs_empty_rack']={'overlap':hit,'pairs':[list(x) for x in sorted(pairs)],'scope':'Triangle intersection at authored display pose only; not swept trajectory/self-collision/clearance certification'}
assert not hit,'Stored pose intersects empty rack'

# Validate the active revision. Configuration is authored by integration, never
# silently restored to an old layout by this checker.
cfg=json.loads((OUT/'config/robot.json').read_text());sensors=json.loads((OUT/'config/sensors.json').read_text())
assert not stage.GetCompositionErrors()
assert report['counts']['rigid_bodies']==17 and report['counts']['joints']==16 and report['counts']['articulation_roots']==1 and report['counts']['camera_prims']==12
assert set(unresolved)<=set(['OmniPBR.mdl','OmniGlass.mdl'])
assert sum(p.GetTypeName()=='OmniLidar' for p in stage.Traverse())==2
for r in mass:
 ledger=next(x for x in cfg['mass_model']['links'] if x['path']==r['path']);assert abs(r['mass_kg']-ledger['mass_kg'])<1e-6
 assert np.max(abs(np.array(r['CG_local_m'])-ledger['CG_local_m']))<1e-6
root='/FABMOVER';body=root+'/links/base_link';gf=root+'/Manipulator/links/gripper_fixed'
slotchecks=[]
assert cfg['carrier']['count']==0 and cfg['rack']['capacity']==4 and not cfg['retention_joints']
for slot in cfg['rack']['slots']:
 sid=slot['id'];origin=np.array(slot['support_xyz_m'])
 carrier=stage.GetPrimAtPath(root+'/links/carrier_'+sid);lock=stage.GetPrimAtPath(root+'/joints/'+sid+'_VIRTUAL_TRANSPORT_LOCK')
 assert carrier and not carrier.IsActive() and lock and not lock.IsActive()
 for kind in ['visual','collision']:
  p=stage.GetPrimAtPath(body+'/current_rack/'+kind+'/'+sid+'_tray');T=np.array(xc.GetLocalToWorldTransform(p)).T
  assert np.max(abs(T[:2,3]-origin[:2]))<1e-6
  halfheight=np.linalg.norm(T[:3,2])*UsdGeom.Cube(p).GetSizeAttr().Get()/2
  assert abs(T[2,3]+halfheight-origin[2])<1e-6
 slotchecks.append({'id':sid,'support_origin_m':origin.tolist(),'occupied':False})
assert not any('/carrier_' in str(p.GetPath()) or 'VIRTUAL_TRANSPORT_LOCK' in str(p.GetPath()) for p in stage.Traverse())
headchecks=[]
for kind in ['visual','collision_current']:
 for name in ['housing','cover']:
  path=gf+'/'+kind+'/'+name;g=UsdGeom.Mesh(stage.GetPrimAtPath(path));v=np.array(g.GetPointsAttr().Get());assert abs(v[:,1].min()+.105)<1e-6 and abs(v[:,1].max()-.14)<1e-6
  indices=g.GetFaceVertexIndicesAttr().Get();assert sum(g.GetFaceVertexCountsAttr().Get())==len(indices) and max(indices)<len(v)
  headchecks.append({'path':path,'tool_Y_bounds_m':[float(v[:,1].min()),float(v[:,1].max())]})
assert not stage.GetPrimAtPath(body+'/collision/chassis_body').IsActive()
assert not stage.GetPrimAtPath(body+'/navigation_camera_mounts').IsActive()
assert not stage.GetPrimAtPath(gf+'/gemini2_bracket').IsActive()
nav=[x for x in sensors['cameras'] if x.get('enabled_in_legacy_bridge',True)];assert len(nav)==4
for row in nav:
 for setting in row['streams'].values():
  p=stage.GetPrimAtPath(setting['camera_prim']);assert p and p.IsA(UsdGeom.Camera)
  T=np.array(xc.GetLocalToWorldTransform(p)).T;R=Rotation.from_matrix(T[:3,:3]/np.linalg.norm(T[:3,0])).as_matrix()@np.diag([1,-1,-1]);expected=np.array(setting['base_T_optical'])
  assert np.max(abs(T[:3,3]-expected[:3,3]))<1e-6 and np.max(abs(R-expected[:3,:3]))<1e-6
  camera=UsdGeom.Camera(p);w,h=setting['resolution'];K=np.array(setting['K']);assert abs(K[0,0]-w*camera.GetFocalLengthAttr().Get()/camera.GetHorizontalApertureAttr().Get())<1e-3
  assert abs(K[1,1]-h*camera.GetFocalLengthAttr().Get()/camera.GetVerticalApertureAttr().Get())<1e-3
for row in sensors['lidars']:
 p=stage.GetPrimAtPath(row['native_sensor_prim']);assert p and p.GetTypeName()=='OmniLidar';assert abs(xc.GetLocalToWorldTransform(p).ExtractTranslation()[2]-.17)<1e-6
camera_cm=trimesh.collision.CollisionManager();jaws_cm=trimesh.collision.CollisionManager()
for r in rows:
 path=r['path']
 if '/gemini2_mount/' in path:camera_cm.add_object(path,trimesh.Trimesh(r['v'],r['f'],process=False))
 if '/gripper_' in path and ('/visual/' in path or '/visual_current/' in path):jaws_cm.add_object(path,trimesh.Trimesh(r['v'],r['f'],process=False))
hit,pairs=camera_cm.in_collision_other(jaws_cm,return_names=True);assert not hit,pairs
report.update({'current_revision':'requested lower rack:X360,Y+-200;armX-470;body collider offset corrected,local2026-12-12','slots':slotchecks,'head_checks':headchecks,'old_chassis_box_removed':True,'navigation_camera_count':len(nav),'native_OmniLidar':2,'display_Gemini_vs_gripper_overlap':hit,'full_stroke_IK_dynamics_and_wafer_protection':'not_verified_user_paused'})
# Actual geometry checks for the follow-up revision, not only expected config values.
tool_inv=np.linalg.inv(np.array(xc.GetLocalToWorldTransform(stage.GetPrimAtPath(gf))).T)
metal=[]
for r in rows:
 if r['path'].endswith(('/visual_current/fixed_metal','/visual_current/moving_metal')):
  metal.append(r['v']@tool_inv[:3,:3].T+tool_inv[:3,3])
metal=np.concatenate(metal);pair_center=float((metal[:,1].min()+metal[:,1].max())/2)
assert abs(pair_center-.0175)<1e-6
for link in ['gripper_fixed','gripper_moving']:
 parent=root+'/Manipulator/links/'+link
 transforms=[np.array(UsdGeom.Xformable(stage.GetPrimAtPath(parent+'/'+kind)).GetLocalTransformation()) for kind in ['visual_current','collision_current']]
 assert np.max(abs(transforms[0]-transforms[1]))<1e-9
 assert abs(transforms[0][3,1]+.02265)<1e-8
mount=stage.GetPrimAtPath(gf+'/gemini2_mount');R=np.array(UsdGeom.Xformable(mount).GetLocalTransformation()).T[:3,:3]
assert np.max(abs(R-np.array([[0,1,0],[-1,0,0],[0,0,1]])))<1e-8
rack=np.concatenate([r['v'] for r in rows if '/current_rack/' in r['path']]);rackwidth=float(np.ptp(rack[:,1]));assert abs(rackwidth-cfg['rack']['rack_outer_width_m'])<1e-6
assert abs(rackwidth-.740)<1e-6
for slot in cfg['rack']['slots']:
 assert abs(slot['support_xyz_m'][0]-.36)<1e-8 and abs(abs(slot['support_xyz_m'][1])-.20)<1e-8
assert np.max(abs(np.array(xc.GetLocalToWorldTransform(stage.GetPrimAtPath(root+'/Manipulator')).ExtractTranslation())-[-.47,0,.435]))<1e-6
# Check housing/cover in the fixed-jaw frame. Local mesh points alone miss the inherited group offset.
collider_alignment=[]
for name in ['housing','cover']:
 bounds=[]
 for kind in ['visual','collision_current']:
  p=stage.GetPrimAtPath(gf+'/'+kind+'/'+name);v=np.array(UsdGeom.Mesh(p).GetPointsAttr().Get());T=tool_inv@np.array(xc.GetLocalToWorldTransform(p)).T;v=v@T[:3,:3].T+T[:3,3];bounds.append([float(v[:,1].min()),float(v[:,1].max())])
 assert np.max(abs(np.array(bounds[0])-bounds[1]))<1e-6
 collider_alignment.append({'name':name,'visual_Y_m':bounds[0],'collision_Y_m':bounds[1]})
report['body_collider_alignment']=collider_alignment
for p in stage.Traverse():
 for rel in p.GetRelationships():
  if rel.GetName().startswith('material:binding'):
   assert all(stage.GetPrimAtPath(t) for t in rel.GetTargets()),(p.GetPath(),rel.GetTargets())
report['centering_rack_checks']={'finger_pair_center_toolY_m':pair_center,'head_center_toolY_m':.0175,'initial_gap_only':True,'camera_body_square_to_head':True,'rack_width_m':rackwidth,'built_in_FOUP_count':0,'slot_capacity':4,'loaded_handle_clearance':'layout reference only;no active FOUPs','approach_path_and_full_stroke':'not tested'}
E.mkdir(exist_ok=True);(E/'file_checks.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
print(json.dumps({k:v for k,v in report.items() if k not in ['joint_checks','mass_properties','preserved_arm_joint_frames_and_limits','head_checks']},ensure_ascii=False,indent=2))
