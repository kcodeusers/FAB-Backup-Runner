"""Author a new FABMOVER-inspired USD. No LD/MiR chassis, no Isaac execution.

File/geometry preparation only. Runtime, contact, IK and sensor verification is
explicitly deferred by the user. Source CAD and prior reports remain intact.
"""
from pathlib import Path
import sys,json,hashlib,shutil,xml.etree.ElementTree as ET,math,os
sys.dont_write_bytecode=True
import numpy as np
from scipy.spatial.transform import Rotation
from pxr import Usd,UsdGeom,UsdPhysics,UsdShade,UsdLux,Gf,Sdf,Vt

OUT=Path(__file__).resolve().parents[1]
if not os.environ.get('COBOT3_SOURCE_ROOT'):raise SystemExit('Set COBOT3_SOURCE_ROOT to the preserved Cobot3 workspace; raw CAD/NPZ inputs are not bundled. See docs/PACKAGING.md.')
ROOT=Path(os.environ['COBOT3_SOURCE_ROOT']).expanduser().resolve()
OLD=ROOT/'output/robot_asset_review_20261211'
FIT=ROOT/'output/ur16e_2fgp20_ck213_fit_20261211'
for name in ['assets','layers','config','licenses','evidence']:(OUT/name).mkdir(exist_ok=True)
def tf(xyz=(0,0,0),rpy=(0,0,0)):
    t=np.eye(4);t[:3,:3]=Rotation.from_euler('xyz',rpy).as_matrix();t[:3,3]=xyz;return t
def origin(e):return np.eye(4) if e is None else tf(np.fromstring(e.get('xyz','0 0 0'),sep=' '),np.fromstring(e.get('rpy','0 0 0'),sep=' '))
def apply(v,t):return np.asarray(v)@t[:3,:3].T+t[:3,3]
def vec(v):return Gf.Vec3f(*map(float,v))
def quat(R):
    x,y,z,w=Rotation.from_matrix(R).as_quat();return Gf.Quatf(float(w),vec([x,y,z]))
def pose(p,t):
    xf=UsdGeom.Xformable(p);xf.AddTranslateOp().Set(Gf.Vec3d(*map(float,t[:3,3])));xf.AddOrientOp().Set(quat(t[:3,:3]))
def note(p,k,value):p.CreateAttribute('cobot:'+k,Sdf.ValueTypeNames.String,custom=True).Set(str(value))
def physx(p,api,attrs):
    p.AddAppliedSchema(api)
    for n,v in attrs.items():
        typ=Sdf.ValueTypeNames.Bool if isinstance(v,bool) else Sdf.ValueTypeNames.Int if isinstance(v,int) else Sdf.ValueTypeNames.Token if isinstance(v,str) else Sdf.ValueTypeNames.Float
        p.CreateAttribute(n,typ).Set(v)
def box_vertices(size,center=(0,0,0)):
    size=np.array(size);c=np.array(center);v=np.array([[x,y,z] for x in [-.5,.5] for y in [-.5,.5] for z in [-.5,.5]])*size+c
    f=np.array([[0,1,3],[0,3,2],[4,6,7],[4,7,5],[0,4,5],[0,5,1],[2,3,7],[2,7,6],[0,2,6],[0,6,4],[1,5,7],[1,7,3]])
    return v,f
def mesh(stage,path,v,f,color,source):
    g=UsdGeom.Mesh.Define(stage,path);v=np.asarray(v,dtype=np.float32);f=np.asarray(f,dtype=np.int32)
    g.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(v));g.CreateFaceVertexCountsAttr([3]*len(f));g.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(f.ravel()))
    g.CreateExtentAttr([vec(v.min(0)),vec(v.max(0))]);g.CreateSubdivisionSchemeAttr('none');g.CreateDoubleSidedAttr(True);g.CreateDisplayColorAttr([vec(color)])
    note(g.GetPrim(),'source',source);return g.GetPrim()
def mass(p,m,size=None,com=(0,0,0),I=None,status='ASSUMED mass distribution'):
    if I is None:
        x,y,z=size;I=np.diag([m*(y*y+z*z)/12,m*(x*x+z*z)/12,m*(x*x+y*y)/12])
    vals,R=np.linalg.eigh(I)
    if np.linalg.det(R)<0:R[:,0]*=-1
    a=UsdPhysics.MassAPI.Apply(p);a.CreateMassAttr(float(m));a.CreateCenterOfMassAttr(vec(com));a.CreateDiagonalInertiaAttr(vec(vals));a.CreatePrincipalAxesAttr(quat(R));note(p,'mass_basis',status)
def material(stage,path,color,rough=.5):
    m=UsdShade.Material.Define(stage,path);sh=UsdShade.Shader.Define(stage,path+'/Surface');sh.CreateIdAttr('UsdPreviewSurface')
    sh.CreateInput('diffuseColor',Sdf.ValueTypeNames.Color3f).Set(vec(color));sh.CreateInput('roughness',Sdf.ValueTypeNames.Float).Set(rough)
    m.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(),'surface');return m
def bind(p,mat):UsdShade.MaterialBindingAPI.Apply(p).Bind(mat)
def physics_material(stage,name,mu_s,mu_d,combine='min'):
    m=UsdShade.Material.Define(stage,'/FABMOVER/materials/'+name);a=UsdPhysics.MaterialAPI.Apply(m.GetPrim());a.CreateStaticFrictionAttr(mu_s);a.CreateDynamicFrictionAttr(mu_d);a.CreateRestitutionAttr(0.)
    physx(m.GetPrim(),'PhysxMaterialAPI',{'physxMaterial:frictionCombineMode':combine});return m

urdf=ET.parse(OLD/'ur16e/derived/ur16e_expanded.urdf').getroot();joints=urdf.findall('joint');moving=[j for j in joints if j.get('type')=='revolute'];arm_names=[j.get('name') for j in moving]
def fk(q,mount):
    poses={'mount':tf(mount)};qmap=dict(zip(arm_names,q))
    for j in joints:
        T=origin(j.find('origin'));v=np.eye(4)
        if j.get('name') in qmap:v[:3,:3]=Rotation.from_rotvec(np.fromstring(j.find('axis').get('xyz'),sep=' ')*qmap[j.get('name')]).as_matrix()
        poses[j.find('child').get('link')]=poses[j.find('parent').get('link')]@T@v
    return poses
meta=json.loads((OLD/'ur16e/derived/scene_metadata.json').read_text());data=np.load(OLD/'ur16e/derived/scene_meshes.npz')
measure=json.loads((OLD/'ur16e/measurements.json').read_text());old_poses=fk(measure['display_joint_angles_rad'],[0,0,measure['arm_mount_height_m']])
arm_parts={};input_meshes=[]
for i,row in enumerate(meta):
    if row['group']!='arm':continue
    # Longest prefix avoids assigning base_link_inertia geometry to its dummy parent.
    link=next(n for n in sorted(old_poses,key=len,reverse=True) if row['name'].startswith(n+'_'))
    arm_parts.setdefault(link,[]).append({'v':apply(data[f'{i}_v'],np.linalg.inv(old_poses[link])),'f':data[f'{i}_f'],'color':row['color'],'name':row['name']})
    input_meshes.append(row['name'])

geometry=Usd.Stage.CreateNew(str(OUT/'assets/components.usdc'));UsdGeom.SetStageMetersPerUnit(geometry,1);UsdGeom.SetStageUpAxis(geometry,'Z')
gr=UsdGeom.Xform.Define(geometry,'/Geometry');geometry.SetDefaultPrim(gr.GetPrim())
for link,parts in arm_parts.items():
    UsdGeom.Xform.Define(geometry,'/Geometry/UR16e/'+link)
    for i,e in enumerate(parts):
        p=mesh(geometry,f'/Geometry/UR16e/{link}/part_{i}',e['v'],e['f'],e['color'],'Reused UR official source visual LOD, native link frame, unchanged scale')
        bind(p,material(geometry,str(p.GetPath())+'/Material',e['color'],.33))

# STEP split groups already exist; use those groups, not a different OnRobot model.
source_grip=np.load(FIT/'derived/gripper_meshes.npz');lod_stats={}
def simplify(v,f,target):
    if len(f)<=target:return v,f
    import vtk
    from vtk.util.numpy_support import numpy_to_vtk,numpy_to_vtkIdTypeArray,vtk_to_numpy
    pd=vtk.vtkPolyData();pts=vtk.vtkPoints();pts.SetData(numpy_to_vtk(np.asarray(v,dtype=np.float64),deep=True));pd.SetPoints(pts)
    cells=vtk.vtkCellArray();cells.SetCells(len(f),numpy_to_vtkIdTypeArray(np.column_stack([np.full(len(f),3),f]).astype(np.int64).ravel(),deep=True));pd.SetPolys(cells)
    clean=vtk.vtkCleanPolyData();clean.SetInputData(pd);clean.ToleranceIsAbsoluteOn();clean.SetAbsoluteTolerance(1e-8);clean.Update()
    pd=clean.GetOutput()
    cf=vtk_to_numpy(pd.GetPolys().GetData()).reshape(-1,4)[:,1:]
    _,unique=np.unique(np.sort(cf,axis=1),axis=0,return_index=True);cf=cf[np.sort(unique)]
    cells=vtk.vtkCellArray();cells.SetCells(len(cf),numpy_to_vtkIdTypeArray(np.column_stack([np.full(len(cf),3),cf]).astype(np.int64).ravel(),deep=True));pd.SetPolys(cells)
    dec=vtk.vtkQuadricDecimation();dec.SetInputData(pd);dec.SetTargetReduction(max(0.,1-target/len(cf)));dec.Update();out=dec.GetOutput()
    vv=vtk_to_numpy(out.GetPoints().GetData());ff=vtk_to_numpy(out.GetPolys().GetData()).reshape(-1,4)[:,1:]
    # Preserve physical outer bounds without changing scale.
    return np.clip(vv,np.min(v,0),np.max(v,0)),ff
colors={'housing':(.17,.20,.24),'cover':(.19,.23,.28),'quick_changer':(.2,.5,.69),'fixed_metal':(.65,.68,.72),'moving_metal':(.65,.68,.72),'fixed_pads':(.06,.08,.10),'moving_pads':(.06,.08,.10)}
for name,color in colors.items():
    v=source_grip[name+'_v'];f=source_grip[name+'_f'];vv,ff=simplify(v,f,8000 if 'pads' not in name else 4000)
    p=mesh(geometry,'/Geometry/OnRobot_2FGP20/'+name,vv,ff,color,'OnRobot original STEP split group; mm/Y-up to tool metres conversion recorded in source_manifest')
    bind(p,material(geometry,str(p.GetPath())+'/Material',color,.4));lod_stats[name]={'source_triangles':len(f),'derived_triangles':len(ff),'bounds_m':[vv.min(0).tolist(),vv.max(0).tolist()]}
geometry.GetRootLayer().Save()

core=Usd.Stage.CreateNew(str(OUT/'layers/robot_core.usdc'));UsdGeom.SetStageMetersPerUnit(core,1);UsdGeom.SetStageUpAxis(core,'Z');UsdPhysics.SetStageKilogramsPerUnit(core,1)
root=UsdGeom.Xform.Define(core,'/FABMOVER');core.SetDefaultPrim(root.GetPrim())
note(root.GetPrim(),'identity','FABMOVER-inspired approximate chassis + UR16e + actual STEP-derived 2FGP20 + 2x2 fixed rack')
note(root.GetPrim(),'runtime_status','NOT_TESTED: user explicitly deferred Isaac, sensors, ROS2, driving and grasp verification')
note(root.GetPrim(),'geometry_fidelity','Approximate FABMOVER chassis/rack; original UR meshes and 2FGP20 STEP-derived groups; CK213 envelope proxy')
note(root.GetPrim(),'transport_retention','simulated_fixed_attachment; not physical latch/grasp or wafer protection validation')
contact=physics_material(core,'contact_assumed',.65,.5);slide=physics_material(core,'support_omni_assumed',0.,0.);padmat=physics_material(core,'pad_assumed',.5,.4)
palette={'white':(.78,.81,.83),'dark':(.07,.09,.11),'teal':(.01,.52,.48),'metal':(.38,.44,.48),'rack':(.20,.44,.48),'red':(.75,.03,.03),'rubber':(.06,.07,.08)}
mats={k:material(core,'/FABMOVER/looks/'+k,c) for k,c in palette.items()}
body_poses={};mass_rows=[];joint_rows=[]
def body(name,T,m,size=None,com=(0,0,0),I=None,status='ASSUMED'):
    p=UsdGeom.Xform.Define(core,'/FABMOVER/links/'+name).GetPrim();pose(p,T);UsdPhysics.RigidBodyAPI.Apply(p);mass(p,m,size,com,I,status);body_poses[name]=T
    mass_rows.append({'link':name,'mass_kg':float(m),'basis':status});return p
def visual_ref(owner,path,prim_path):
    UsdGeom.Scope.Define(core,owner+'/visual')
    p=core.OverridePrim(owner+'/visual/'+path);p.GetReferences().AddReference('../assets/components.usdc',prim_path);p.SetInstanceable(True);return p
def primitive(owner,name,size,xyz,color='white',collision=True,mat=None,Trot=None):
    v,f=box_vertices(size);T=tf(xyz)
    if Trot is not None:T[:3,:3]=Trot
    p=mesh(core,owner+'/visual/'+name,apply(v,T),f,palette[color],'New approximate/custom geometry; not manufacturer CAD');bind(p,mats[color])
    if collision:collider_box(owner,name,size,T,mat or contact)
    return p
def collider_box(owner,name,size,T,mat):
    g=UsdGeom.Cube.Define(core,owner+'/collision/'+name);g.CreateSizeAttr(1);pose(g.GetPrim(),T);UsdGeom.Xformable(g).AddScaleOp().Set(vec(size));UsdGeom.Imageable(g).CreateVisibilityAttr('invisible')
    UsdPhysics.CollisionAPI.Apply(g.GetPrim());UsdShade.MaterialBindingAPI.Apply(g.GetPrim()).Bind(mat,materialPurpose='physics');physx(g.GetPrim(),'PhysxCollisionAPI',{'physxCollision:contactOffset':.001,'physxCollision:restOffset':0.})
def cylinder(owner,name,r,length,axis,xyz,color='rubber',collision=True,mat=None):
    g=UsdGeom.Cylinder.Define(core,owner+'/visual/'+name);g.CreateRadiusAttr(r);g.CreateHeightAttr(length);g.CreateAxisAttr(axis);pose(g.GetPrim(),tf(xyz));bind(g.GetPrim(),mats[color]);g.CreateDisplayColorAttr([vec(palette[color])])
    if collision:
        q=UsdGeom.Cylinder.Define(core,owner+'/collision/'+name);q.CreateRadiusAttr(r);q.CreateHeightAttr(length);q.CreateAxisAttr(axis);pose(q.GetPrim(),tf(xyz));UsdPhysics.CollisionAPI.Apply(q.GetPrim());UsdGeom.Imageable(q).CreateVisibilityAttr('invisible');UsdShade.MaterialBindingAPI.Apply(q.GetPrim()).Bind(mat or contact,materialPurpose='physics')
def joint(name,parent,child,kind,T,axis=(0,0,1),limits=None,drive=None,initial_q=0):
    ctor={'fixed':UsdPhysics.FixedJoint,'revolute':UsdPhysics.RevoluteJoint,'prismatic':UsdPhysics.PrismaticJoint}[kind];j=ctor.Define(core,'/FABMOVER/joints/'+name)
    j.CreateBody0Rel().SetTargets(['/FABMOVER/links/'+parent]);j.CreateBody1Rel().SetTargets(['/FABMOVER/links/'+child]);j.CreateCollisionEnabledAttr(False)
    aa=np.asarray(axis,dtype=float);aa/=np.linalg.norm(aa);zz=np.array([0.,0,1]);cross=np.cross(zz,aa);ang=np.arccos(np.clip(zz@aa,-1,1));R=np.eye(3) if ang<1e-9 else Rotation.from_rotvec((cross/np.linalg.norm(cross) if np.linalg.norm(cross)>1e-9 else np.array([1.,0,0]))*ang).as_matrix()
    j.CreateLocalPos0Attr(vec(T[:3,3]));j.CreateLocalPos1Attr(vec([0,0,0]));j.CreateLocalRot0Attr(quat(T[:3,:3]@R));j.CreateLocalRot1Attr(quat(R))
    if kind!='fixed':
        j.CreateAxisAttr('Z')
        if limits:
            factor=180/np.pi if kind=='revolute' else 1;j.CreateLowerLimitAttr(limits[0]*factor);j.CreateUpperLimitAttr(limits[1]*factor)
        if drive:
            d=UsdPhysics.DriveAPI.Apply(j.GetPrim(),'angular' if kind=='revolute' else 'linear');d.CreateTypeAttr('force');d.CreateStiffnessAttr(drive['K']);d.CreateDampingAttr(drive['D']);d.CreateMaxForceAttr(drive['max'])
            d.CreateTargetPositionAttr(initial_q*(180/np.pi if kind=='revolute' else 1));d.CreateTargetVelocityAttr(0.)
    note(j.GetPrim(),'initial_q_rad_or_m',initial_q);joint_rows.append({'name':name,'parent':parent,'child':child,'type':kind,'axis_parent_joint':list(map(float,axis)),'limits_rad_or_m':limits,'initial_q_rad_or_m':initial_q})

# Independently authored mobile base; no legacy chassis USD is referenced or copied.
bare_mass=190.;base_mass=222.6
base=body('base_link',np.eye(4),base_mass,[1.15,.695,.43],com=[.02,0,.30],status='ASSUMED: bare platform 190kg (including wheels/supports), rack18kg, pedestal10kg, electronics12kg, sensors2.6kg; base link excludes moving/support mass10kg')
bp=str(base.GetPath());UsdPhysics.ArticulationRootAPI.Apply(base)
physx(base,'PhysxArticulationAPI',{'physxArticulation:enabledSelfCollisions':True,'physxArticulation:solverPositionIterationCount':32,'physxArticulation:solverVelocityIterationCount':4})
primitive(bp,'lower_skirt',[1.15,.695,.115],[0,0,.125],'dark',False)
primitive(bp,'main_chassis',[1.10,.665,.235],[0,0,.30],'white',False)
collider_box(bp,'chassis_body',[1.04,.62,.25],tf([0,0,.275]),contact)
primitive(bp,'upper_deck',[1.11,.675,.018],[0,0,.426],'metal')
for sign in [-1,1]:
    primitive(bp,'teal_side_'+str(sign).replace('-','n'),[.88,.009,.025],[0,sign*.336,.39],'teal',False)
    primitive(bp,'bumper_'+str(sign).replace('-','n'),[.018,.63,.07],[sign*.565,0,.08],'dark',False)
    cylinder(bp,'estop_'+str(sign).replace('-','n'),.022,.014,'Z',[sign*.49,-sign*.27,.446],'red',False)
    side='left' if sign==1 else 'right';T=tf([0,sign*.24,.1]);p=body(side+'_wheel',T,3.,[.20,.045,.20],status='ASSUMED drive wheel mass/inertia')
    cylinder(str(p.GetPath()),'tire',.10,.045,'Y',[0,0,0]);joint(side+'_wheel_joint','base_link',side+'_wheel','revolute',T,axis=[0,1,0],drive={'K':0.,'D':50*np.pi/180,'max':20.})
for i,(x,y) in enumerate([(x,y) for x in [-.40,.40] for y in [-.245,.245]]):
    name=f'support_{i}';T=tf([x,y,.06]);p=body(name,T,1.,[.12,.04,.12],status='ASSUMED simplified omnidirectional ground support; not a real caster/suspension')
    cylinder(str(p.GetPath()),'caster_visual',.06,.035,'Y',[0,0,0],collision=False)
    q=UsdGeom.Sphere.Define(core,str(p.GetPath())+'/collision/omni_support');q.CreateRadiusAttr(.06);UsdPhysics.CollisionAPI.Apply(q.GetPrim());UsdShade.MaterialBindingAPI.Apply(q.GetPrim()).Bind(slide,materialPurpose='physics');UsdGeom.Imageable(q).CreateVisibilityAttr('invisible')
    joint(name+'_mount','base_link',name,'fixed',T)

mount=[-.370,0,.970]
primitive(bp,'arm_pedestal',[.23,.25,.535],[-.370,0,.7025],'metal')
primitive(bp,'arm_mount_plate',[.27,.28,.025],[-.370,0,.9575],'white')
# Open-faced fixed 2x2 rack at the opposite end; rear braces only.
rack_center=.335;rack_depth=.320;rack_width=.660;levels=[.530,1.010];columns=[-.170,.170]
for i,y in enumerate([-.320,0,.320]):primitive(bp,f'rack_rear_post_{i}',[.025,.025,.89],[.500,y,.865],'rack')
for i,z in enumerate([.49,.97,1.30]):primitive(bp,f'rack_rear_brace_{i}',[.025,.66,.025],[.500,0,z],'rack')
slots=[]
for level,z in enumerate(levels):
    primitive(bp,f'fixed_shelf_{level+1}',[rack_depth,rack_width,.012],[rack_center,0,z-.006],'rack')
    for col,y in enumerate(columns):
        sid=f'S{level*2+col+1}';slots.append({'id':sid,'level':level+1,'column':col+1,'support_xyz_m':[rack_center,y,z],'carrier_center_m':[rack_center,y,z+.1065],
            'open_face_direction':[-1,0,0],'vertical_lift_proposal_m':.017,'withdrawal_proposal_m':.31125,'path_IK_or_collision_tested':False})
        for sign in [-1,1]:
            primitive(bp,sid+'_guide_'+str(sign).replace('-','n'),[.27,.008,.012],[rack_center,y+sign*.124,z+.006],'teal')
        primitive(bp,sid+'_rear_stop',[.01,.15,.012],[.482,y,z+.006],'teal')
        # Visible releaseable pin. Fixed retention below is an explicitly virtual substitute.
        cylinder(bp,sid+'_release_pin',.008,.012,'Z',[.192,y,z+.006],'red',collision=False)
        frame=UsdGeom.Xform.Define(core,bp+'/rack_frames/'+sid);pose(frame.GetPrim(),tf([rack_center,y,z]));note(frame.GetPrim(),'status','PROPOSED slot frame; not calibrated loadport/CK213 kinematic interface')
        name='carrier_'+sid;T=tf([rack_center,y,z+.1065]);cp=body(name,T,3.62,[.2525,.2242,.213],status='ASSUMED loaded CK213 mass3.62kg; published product2.93kg; actual full-load/CG unknown')
        owner=str(cp.GetPath());primitive(owner,'body',[.2405,.2242,.213],[-.006,0,0],'white',mat=padmat);primitive(owner,'door',[.012,.2042,.193],[.12025,0,0],'metal',mat=padmat)
        joint(sid+'_VIRTUAL_TRANSPORT_LOCK','base_link',name,'fixed',T);note(core.GetPrimAtPath('/FABMOVER/joints/'+sid+'_VIRTUAL_TRANSPORT_LOCK'),'retention','SIMULATED_FIXED_ATTACHMENT; release explicitly before a future pick test')

# Reuse official arm transforms/inertias, not a relabelled different robot.
travel_q=np.deg2rad([0,-110,140,-120,-90,0]);poses=fk(travel_q,mount)
for name in ['arm_base_link_inertia']+[j.find('child').get('link') for j in moving]:
    link=urdf.find(f'link[@name="{name}"]');ii=link.find('inertial');v=ii.find('inertia');I=np.array([[float(v.get('ixx')),float(v.get('ixy')),float(v.get('ixz'))],[float(v.get('ixy')),float(v.get('iyy')),float(v.get('iyz'))],[float(v.get('ixz')),float(v.get('iyz')),float(v.get('izz'))]])
    it=origin(ii.find('origin'));I=it[:3,:3]@I@it[:3,:3].T
    p=body(name,poses[name],float(ii.find('mass').get('value')),com=it[:3,3],I=I,status='UR official description inertial data; not measured integrated hardware')
    owner=str(p.GetPath());visual_ref(owner,'UR16e','/Geometry/UR16e/'+name)
    # Missing original collision dependencies are replaced with explicit convex visual-LOD approximations.
    parts=arm_parts.get(name,[])
    if parts:
        verts=np.concatenate([e['v'] for e in parts]);faces=[];offset=0
        for e in parts:faces.append(e['f']+offset);offset+=len(e['v'])
        cp=mesh(core,owner+'/collision/visual_convex_approx',verts,np.concatenate(faces),(.5,.5,.5),'Approximate collision from reused UR visual LOD; not original missing collision STL')
        UsdPhysics.CollisionAPI.Apply(cp);UsdPhysics.MeshCollisionAPI.Apply(cp).CreateApproximationAttr('convexHull');UsdGeom.Imageable(cp).CreateVisibilityAttr('invisible');UsdShade.MaterialBindingAPI.Apply(cp).Bind(contact,materialPurpose='physics')
joint('arm_mount','base_link','arm_base_link_inertia','fixed',poses['arm_base_link_inertia'])
for i,j in enumerate(moving):
    lim=j.find('limit');joint(j.get('name'),j.find('parent').get('link'),j.find('child').get('link'),'revolute',origin(j.find('origin')),
        np.fromstring(j.find('axis').get('xyz'),sep=' '),[float(lim.get('lower')),float(lim.get('upper'))],{'K':12000*np.pi/180,'D':1200*np.pi/180,'max':float(lim.get('effort'))},float(travel_q[i]))
tool_rel=np.linalg.inv(poses['arm_wrist_3_link'])@poses['arm_tool0']
frame=UsdGeom.Xform.Define(core,'/FABMOVER/links/arm_wrist_3_link/tool0');pose(frame.GetPrim(),tool_rel)
adapter=body('tool_adapter',poses['arm_tool0'],.45,[.075,.075,.02],com=[0,0,.01],status='ASSUMED adapter+quick-changer allowance mass, not confirmed compatible mounting hardware')
primitive(str(adapter.GetPath()),'adapter_plate',[.075,.075,.02],[0,0,.01],'metal');joint('adapter_mount','arm_wrist_3_link','tool_adapter','fixed',tool_rel)
grip_pose=poses['arm_tool0']@tf([0,0,.02]);gp=body('gripper_fixed',grip_pose,4.40,[.188,.4012,.3488],com=[0,-.025,.15],status='ASSUMED split of published total2FGP20 5.07kg: fixed4.40+moving0.67; CG/inertia approximate')
go=str(gp.GetPath())
for name in ['housing','cover','quick_changer','fixed_metal','fixed_pads']:visual_ref(go,name,'/Geometry/OnRobot_2FGP20/'+name)
collider_box(go,'housing',[.188,.4012,.09535],tf([0,-.0494,.081123]),contact)
collider_box(go,'fixed_finger_back',[.186,.005,.220],tf([0,.17075,.2388]),contact)
collider_box(go,'fixed_finger_top',[.186,.08075,.007],tf([0,.132875,.1253]),contact)
collider_box(go,'fixed_pad',[.186,.006,.186],tf([0,.16525,.2557]),padmat)
joint('gripper_mount','tool_adapter','gripper_fixed','fixed',tf([0,0,.02]))
gap_initial=.2442;stroke=.418-gap_initial;moving_origin=tf([0,.0065,0]);moving_pose=grip_pose@tf([0,.0065+stroke,0])
mp=body('gripper_moving',moving_pose,.67,[.186,.08075,.227],com=[0,-.261,.216],status='ASSUMED moving jaw mass/CG; source CAD geometry, not density-derived material assignment')
mo=str(mp.GetPath())
for name in ['moving_metal','moving_pads']:visual_ref(mo,name,'/Geometry/OnRobot_2FGP20/'+name)
collider_box(mo,'moving_finger_back',[.186,.005,.220],tf([0,-.27075,.2388]),contact)
collider_box(mo,'moving_finger_top',[.186,.08075,.007],tf([0,-.232875,.1253]),contact)
collider_box(mo,'moving_pad',[.186,.006,.186],tf([0,-.26525,.2557]),padmat)
joint('gripper_stroke_joint','gripper_fixed','gripper_moving','prismatic',moving_origin,[0,1,0],[0,.260],{'K':4000.,'D':150.,'max':50.},stroke)
note(core.GetPrimAtPath('/FABMOVER/joints/gripper_stroke_joint'),'gap_mapping','padded_gap_m=0.418-q_m; source CAD gap0.4245 corrected by +0.0065m jaw translation, no mesh scaling')
core.GetRootLayer().Save()

config={'identity':'FABMOVER-inspired + UR16e + OnRobot2FGP20 + 4 CK213 proxies','robot_prim':'/FABMOVER','geometry_fidelity':'approximate_chassis_and_rack',
    'units':{'length':'m','mass':'kg','time':'s','up_axis':'Z','base_axes':'+X forward / +Y left / +Z up','base_link_origin':'ground-plane projection of drive axle midpoint at nominal level contact'},
    'base':{'size_proposal_m':[1.15,.695,.435],'bare_mass_assumption_kg':190.,'drive':'differential','wheel_radius_assumption_m':.10,'wheel_track_assumption_m':.480,
       'support_model':'4 fixed low-friction support spheres with caster visuals; no swivel/rolling/suspension model','drive_joint_names':['left_wheel_joint','right_wheel_joint'],
       'wheel_drive_damping_assumption_SI_Nms_rad':50.,'wheel_max_torque_assumption_Nm':20.,'cmd_vel_limits_proposal':{'linear_m_s':.20,'angular_rad_s':.40,'command_timeout_s':.5}},
    'arm':{'model':'UR16e','mount_proposal_m':mount,'joint_names':arm_names,'travel_candidate_rad':travel_q.tolist(),'travel_pose_approved':False,
       'manufacturer_mass_reference_kg':33.1,'URDF_declared_mass_sum_kg':sum(x['mass_kg'] for x in mass_rows if x['link'].startswith('arm_')),
       'drive_K_SI_assumed_Nm_rad':12000,'drive_D_SI_assumed_Nms_rad':1200,'collision_geometry':'approximate convex visual LOD; original URDF missing collision files not silently assumed present'},
    'gripper':{'model':'OnRobot2FGP20','joint':'gripper_stroke_joint','mechanism':'one fixed jaw + one translating jaw','gap_mapping':'gap_m=0.418-q_m','q_limits_m':[0,.260],
       'CAD_source_gap_m':.4245,'moving_jaw_zero_shift_m':.0065,'initial_gap_m':gap_initial,'CK213_width_m':.2242,'CK213_nominal_contact_q_m':.1938,
       'pinch_axis_tool':'Y','fixed_pad_inner_tool_y_m':.16225,'carrier_center_y_at_gap':'0.16225-gap_m/2','adapter_thickness_assumed_m':.020,
       'manufacturer_gripper_mass_kg':5.07,'adapter_changer_additional_mass_assumed_kg':.45,'joint_force_limit_assumed_N':50.,'allowable_CK213_compression_known':False,
       'manufacturer_mount_interface_verified':False,'contact_geometry_verified':False,'grasp_verified':False,'vacuum_configuration':'excluded; no vacuum lifting assumption'},
    'rack':{'layout':'2 levels x 2 columns','fixed_shelves':True,'width_depth_proposal_m':[rack_width,rack_depth],'level_pitch_proposal_m':.480,'shelf_thickness_m':.012,'slots':slots,
       'open_face_towards_arm':True,'drawers':False,'mount_and_structural_strength_verified':False,'contact_geometry_verified':False},
    'carrier':{'model':'CK213','size_m':[.2525,.2242,.213],'published_product_mass_kg':2.93,'loaded_mass_assumption_kg':3.62,'count':4,'geometry_fidelity':'envelope_proxy_not_manufacturer_CAD'},
    'transport_retention':'simulated_fixed_attachment','retention_joints':[s['id']+'_VIRTUAL_TRANSPORT_LOCK' for s in slots],
    'mass_model':{'links':mass_rows,'sum_kg':sum(x['mass_kg'] for x in mass_rows),'status':'source approximations + explicit assumptions; not measured whole robot'},
    'runtime_validation':'not_tested_by_user_request','approved_docking_workspace':None,'whole_robot_ISO_class':None,'suspension':'not implemented; FABMOVER exact suspension not confirmed',
    'shared_fab_configuration_changed':False,'geometry_LOD':lod_stats}
(OUT/'config/robot.json').write_text(json.dumps(config,ensure_ascii=False,indent=2)+'\n');(OUT/'config/joints.json').write_text(json.dumps(joint_rows,ensure_ascii=False,indent=2)+'\n')
main=Sdf.Layer.CreateNew(str(OUT/'robot.usd'));main.subLayerPaths=['layers/navigation_sensors.usda','layers/robot_core.usdc'];main.defaultPrim='FABMOVER'
main.pseudoRoot.SetInfo('metersPerUnit',1.);main.pseudoRoot.SetInfo('upAxis','Z');main.customLayerData={'status':'AUTHORING_ONLY_RUNTIME_NOT_TESTED','role':'Independent FABMOVER-inspired four-slot mobile manipulator','not_manufacturer_digital_twin':True};main.Save()
print(json.dumps({'base':'new approximate FABMOVER chassis','rigid_bodies':len(mass_rows),'joints':len(joint_rows),'moving_DOF':sum(x['type']!='fixed' for x in joint_rows),'declared_total_mass_assumption_kg':config['mass_model']['sum_kg'],'main_USD':str(OUT/'robot.usd')},ensure_ascii=False))
