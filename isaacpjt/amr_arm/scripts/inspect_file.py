"""USD authoring integrity and CPU geometry illustration only; no Isaac runtime."""
from pathlib import Path
import sys,json,hashlib,ast,os
sys.dont_write_bytecode=True
import numpy as np
from pxr import Usd,UsdGeom,UsdPhysics,UsdShade
from PIL import Image,ImageDraw,ImageFont
OUT=Path(__file__).resolve().parents[1]
if not os.environ.get('COBOT3_SOURCE_ROOT'):raise SystemExit('This original authoring inspection also checks preserved source hashes. Set COBOT3_SOURCE_ROOT; see docs/PACKAGING.md.')
ROOT=Path(os.environ['COBOT3_SOURCE_ROOT']).expanduser().resolve()
sys.path.insert(0,str(Path(__file__).resolve().parent))
from raster_preview import rasterize
stage=Usd.Stage.Open(str(OUT/'robot.usd'));assert stage and stage.GetDefaultPrim().GetPath()=='/FABMOVER'
def round_mesh(r,h=None):
    if h is None:
        a=np.linspace(0,np.pi,13);b=np.linspace(0,2*np.pi,25)[:-1]
        v=np.array([[r*np.sin(x)*np.cos(y),r*np.sin(x)*np.sin(y),r*np.cos(x)] for x in a for y in b]);f=[]
        for i in range(12):
            for j in range(24):
                a=i*24+j;b=i*24+(j+1)%24;c=(i+1)*24+j;d=(i+1)*24+(j+1)%24;f.extend([[a,b,d],[a,d,c]])
    else:
        v=np.array([[r*np.cos(t),r*np.sin(t),z] for z in [-h/2,h/2] for t in np.arange(24)*2*np.pi/24]+[[0,0,-h/2],[0,0,h/2]]);f=[]
        for j in range(24):
            k=(j+1)%24;f.extend([[j,k,24+k],[j,24+k,24+j],[48,k,j],[49,24+j,24+k]])
    return np.asarray(v),np.asarray(f)
cache=UsdGeom.XformCache();items=[];bounds={};rigid=[];joints=[];roots=[];cameras=[];lidars=[];visual_mesh_paths=[];unbound=[]
for p in Usd.PrimRange(stage.GetDefaultPrim(),Usd.TraverseInstanceProxies()):
    if p.HasAPI(UsdPhysics.RigidBodyAPI):rigid.append(str(p.GetPath()))
    if p.HasAPI(UsdPhysics.ArticulationRootAPI):roots.append(str(p.GetPath()))
    if p.IsA(UsdPhysics.Joint):joints.append(str(p.GetPath()))
    if p.IsA(UsdGeom.Camera):cameras.append(str(p.GetPath()))
    if p.GetTypeName()=='OmniLidar':lidars.append(str(p.GetPath()))
    if not p.IsA(UsdGeom.Gprim):continue
    if UsdGeom.Imageable(p).ComputeVisibility()=='invisible':continue
    if p.IsA(UsdGeom.Mesh):
        visual_mesh_paths.append(str(p.GetPath()))
        g=UsdGeom.Mesh(p);v=np.asarray(g.GetPointsAttr().Get(),dtype=float);counts=np.asarray(g.GetFaceVertexCountsAttr().Get());indices=np.asarray(g.GetFaceVertexIndicesAttr().Get());f=[];offset=0
        for n in counts:
            face=indices[offset:offset+n];offset+=n
            for i in range(1,n-1):f.append([face[0],face[i],face[i+1]])
        f=np.asarray(f,dtype=int)
    elif p.IsA(UsdGeom.Cylinder):
        g=UsdGeom.Cylinder(p);v,f=round_mesh(g.GetRadiusAttr().Get(),g.GetHeightAttr().Get());axis=g.GetAxisAttr().Get()
        if axis=='Y':v=v[:,[0,2,1]]
        elif axis=='X':v=v[:,[2,1,0]]
    elif p.IsA(UsdGeom.Cube):
        v=np.array([[x,y,z] for x in [-.5,.5] for y in [-.5,.5] for z in [-.5,.5]])*UsdGeom.Cube(p).GetSizeAttr().Get();f=np.array([[0,1,3],[0,3,2],[4,6,7],[4,7,5],[0,4,5],[0,5,1],[2,3,7],[2,7,6],[0,2,6],[0,6,4],[1,5,7],[1,7,3]])
    elif p.IsA(UsdGeom.Sphere):
        v,f=round_mesh(UsdGeom.Sphere(p).GetRadiusAttr().Get())
    else:continue
    if not len(v) or not len(f):continue
    T=np.asarray(cache.GetLocalToWorldTransform(p)).T;v=v@T[:3,:3].T+T[:3,3]
    color=np.array([.5,.55,.57]);dc=UsdGeom.Gprim(p).GetDisplayColorAttr().Get()
    if dc is not None and len(dc):color=np.asarray(dc[0])
    material,_=UsdShade.MaterialBindingAPI(p).ComputeBoundMaterial()
    if material:
        surface=material.ComputeSurfaceSource()
        if surface and surface[0]:
            diffuse=surface[0].GetInput('diffuseColor')
            if diffuse and diffuse.Get() is not None:color=np.asarray(diffuse.Get())
    elif '/visual/' in str(p.GetPath()):unbound.append(str(p.GetPath()))
    items.append({'v':v,'f':f,'color':color})
    link=str(p.GetPath()).split('/')[3] if str(p.GetPath()).startswith('/FABMOVER/links/') else str(p.GetPath())
    lo,hi=v.min(0),v.max(0)
    if link not in bounds:bounds[link]=[lo,hi]
    else:bounds[link]=[np.minimum(bounds[link][0],lo),np.maximum(bounds[link][1],hi)]
allv=np.concatenate([e['v'] for e in items]);lo=allv.min(0);hi=allv.max(0)
assert len(rigid)==21 and len(joints)==20 and len(roots)==1
assert len(cameras)==4 and len(lidars)==2
assert any('/arm_upper_arm_link/visual/' in p for p in visual_mesh_paths),'Missing UR16e mesh composition'
assert sum('/gripper_' in p for p in visual_mesh_paths)==7,'Missing STEP group composition'
assert not unbound,unbound
assert not stage.GetCompositionErrors(),stage.GetCompositionErrors()
checks=[]
for row in json.loads((OUT/'config/source_snapshot.json').read_text())['files']:
    p=ROOT/row['path'];checks.append({'path':row['path'],'unchanged':hashlib.sha256(p.read_bytes()).hexdigest()==row['sha256']})
assert all(row['unchanged'] for row in checks)
syntax=[]
for p in (OUT/'scripts').glob('*.py'):ast.parse(p.read_text());syntax.append(p.name)
layers=[str(Path(l.realPath).relative_to(OUT)) for l in stage.GetUsedLayers() if l.realPath and Path(l.realPath).is_relative_to(OUT)]
report={'scope':'file authoring integrity only; NOT Isaac runtime or physical/collision validation','units_m':UsdGeom.GetStageMetersPerUnit(stage),'up_axis':UsdGeom.GetStageUpAxis(stage),
    'root':str(stage.GetDefaultPrim().GetPath()),'rigid_body_count':len(rigid),'joint_count':len(joints),'articulation_roots':roots,
    'active_camera_prims':cameras,'native_OmniLidar_prims':lidars,'used_local_layers':layers,'visible_mesh_count':len(visual_mesh_paths),'gripper_STEP_visible_group_count':sum('/gripper_' in p for p in visual_mesh_paths),'material_binding_errors':unbound,'composition_errors':[],
    'authored_initial_visual_bbox_m':{'min':lo.tolist(),'max':hi.tolist(),'size':(hi-lo).tolist(),'interpretation':'initial authored pose only; includes sensors/tool; NOT collision clearance, swept footprint, or approved navigation footprint'},
    'visual_bounds_by_link_m':{k:[a.tolist(),b.tolist()] for k,(a,b) in bounds.items()},'source_integrity':checks,'python_syntax_only':syntax,
    'runtime_validation':'not_tested_by_user_request','IK_and_interference':'not_tested_by_user_request'}
(OUT/'evidence/file_authoring.json').write_text(json.dumps(report,indent=2,ensure_ascii=False)+'\n')
print(json.dumps({k:report[k] for k in ['rigid_body_count','joint_count','articulation_roots','authored_initial_visual_bbox_m']},indent=2))
canvas=Image.new('RGB',(1400,895),'white');draw=ImageDraw.Draw(canvas)
font=ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf',19)
for i,az in enumerate([-135,40]):
    image=Image.fromarray(rasterize(items,width=700,height=730,azimuth=az,elevation=32))
    canvas.paste(image,(i*700,65));draw.text((30+i*700,42),f'Geometry view {i+1} | metres | same authored pose',font=font,fill='#344750')
draw.text((30,12),'USD AUTHORING PREVIEW - CPU geometry projection, NOT an Isaac Sim screenshot',font=font,fill='#a63a20')
draw.text((30,798),'UR16e + 2FGP20 / SINGLE LEVEL 2 x 2 / ARM + POD SUPPORT PLANE Z = 0.435 m',font=font,fill='#344750')
draw.text((30,825),'LAYOUT PREVIEW: holding pose only; grasp/placement interference checks in progress.',font=font,fill='#a63a20')
small=ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf',13)
draw.text((30,860),'UR geometry: © 2023 Universal Robots A/S. Use hereof is subject to Universal Robots A/S Terms and Conditions for Use of Graphical Documentation.',font=small,fill='#45545c')
canvas.save(OUT/'evidence/asset_preview.png')
