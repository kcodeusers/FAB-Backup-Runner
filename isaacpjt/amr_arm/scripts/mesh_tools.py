import sys,os
sys.dont_write_bytecode=True
# Optional local preparation environments; standard packages take over elsewhere.
sys.path[:0]=[p for p in ['/tmp/cobot3_usd_runtime','/tmp/cobot3_fit_runtime'] if os.path.isdir(p)]
import numpy as np,trimesh
from pxr import Usd,UsdGeom,UsdPhysics,UsdShade,Gf,Sdf,UsdUtils
def items(stage):
    cache=UsdGeom.XformCache(); out=[]
    for p in Usd.PrimRange(stage.GetDefaultPrim(),Usd.TraverseInstanceProxies()):
        if not p.IsA(UsdGeom.Gprim) or UsdGeom.Imageable(p).ComputeVisibility()=='invisible': continue
        if p.IsA(UsdGeom.Mesh):
            m=UsdGeom.Mesh(p);v=np.array(m.GetPointsAttr().Get(),float);ind=np.array(m.GetFaceVertexIndicesAttr().Get());counts=m.GetFaceVertexCountsAttr().Get();f=[];offset=0
            for n in counts:
                row=ind[offset:offset+n];offset+=n
                f.extend([[row[0],row[k],row[k+1]] for k in range(1,n-1)])
            f=np.array(f,int)
        elif p.IsA(UsdGeom.Cube):
            m=trimesh.creation.box(extents=[UsdGeom.Cube(p).GetSizeAttr().Get()]*3);v,f=m.vertices,m.faces
        elif p.IsA(UsdGeom.Cylinder):
            g=UsdGeom.Cylinder(p);m=trimesh.creation.cylinder(radius=g.GetRadiusAttr().Get(),height=g.GetHeightAttr().Get(),sections=24);v=np.array(m.vertices);f=m.faces
            if g.GetAxisAttr().Get()=='Y':v=v[:,[0,2,1]]
            elif g.GetAxisAttr().Get()=='X':v=v[:,[2,1,0]]
        elif p.IsA(UsdGeom.Sphere):
            m=trimesh.creation.icosphere(subdivisions=2,radius=UsdGeom.Sphere(p).GetRadiusAttr().Get());v,f=m.vertices,m.faces
        else: continue
        if not len(v) or not len(f):continue
        T=np.array(cache.GetLocalToWorldTransform(p)).T;v=np.asarray(v)@T[:3,:3].T+T[:3,3]
        col=np.array([.6,.65,.68]);mat,_=UsdShade.MaterialBindingAPI(p).ComputeBoundMaterial()
        if mat:
            surf=mat.ComputeSurfaceSource()
            if surf and surf[0]:
                dc=surf[0].GetInput('diffuseColor')
                if dc and dc.Get() is not None:col=np.array(dc.Get())
        out.append({'v':v,'f':np.asarray(f,int),'color':col,'path':str(p.GetPath())})
    return out
