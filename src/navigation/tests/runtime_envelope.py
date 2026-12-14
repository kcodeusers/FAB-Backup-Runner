"""Read-only, sampled whole-asset projection; no ROS or control output."""
import itertools,json,math,time
import numpy as np
from pxr import Usd,UsdGeom,Gf

def hull(points):
    points=sorted(set(points))
    if len(points)<3:return points
    def cross(a,b,c):return (b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0])
    lower=[];upper=[]
    for p in points:
        while len(lower)>=2 and cross(lower[-2],lower[-1],p)<=0:lower.pop()
        lower.append(p)
    for p in reversed(points):
        while len(upper)>=2 and cross(upper[-2],upper[-1],p)<=0:upper.pop()
        upper.append(p)
    return lower[:-1]+upper[:-1]

class RuntimeEnvelope:
    def __init__(self,stage,targets,task,out):
        self.stage=stage;self.targets=targets;self.task=task;self.epoch=0
        self.parts={ns:[p for p in Usd.PrimRange(stage.GetPrimAtPath(root)) if p.IsA(UsdGeom.Boundable)] for ns,(root,robot,wi) in targets.items()}
        self.f=(out/'geometry_envelopes.jsonl').open('w')
    def reset(self):self.epoch+=1
    def update(self,t,frame):
        if frame%6:return
        start=time.monotonic();cache=UsdGeom.BBoxCache(Usd.TimeCode.Default(),['default','render','proxy'],useExtentsHint=False,ignoreVisibility=True);xf=UsdGeom.XformCache();robots={}
        try:
            for ns,(root,robot,wi) in self.targets.items():
                points=[];z=[];count=0
                for p in self.parts[ns]:
                    b=cache.ComputeWorldBound(p);r=b.GetRange()
                    if r.IsEmpty():continue
                    count+=1;matrix=b.GetMatrix();lo=r.GetMin();hi=r.GetMax()
                    for xyz in itertools.product(*[(lo[i],hi[i]) for i in range(3)]):
                        v=matrix.Transform(Gf.Vec3d(*xyz));points.append((float(v[0]),float(v[1])));z.append(float(v[2]))
                o=self.task.read_robot(robot,wi);q=o['orientation'];yaw=math.atan2(2*(q[0]*q[3]+q[1]*q[2]),1-2*(q[2]**2+q[3]**2));base=xf.GetLocalToWorldTransform(self.stage.GetPrimAtPath(root+'/links/base_link'));p=base.ExtractTranslation();uq=base.ExtractRotationQuat();im=uq.GetImaginary();w=uq.GetReal();uy=math.atan2(2*(w*im[2]+im[0]*im[1]),1-2*(im[1]**2+im[2]**2))
                robots[ns]=dict(world_xy_convex_bound=hull(points),world_z_minmax=[min(z),max(z)] if z else None,active_boundable_parts=count,physics_position=o['position'].tolist(),physics_yaw=yaw,usd_base_position=list(p),usd_base_minus_physics_position_m=float(np.linalg.norm(np.array(p)-o['position'])),usd_minus_physics_yaw_rad=math.atan2(math.sin(uy-yaw),math.cos(uy-yaw)),actual_planar_speed_mps=float(np.linalg.norm(o['linear_velocity'][:2])),actual_yaw_rate_rps=float(o['angular_velocity'][2]))
            row=dict(sim=t,epoch=self.epoch,robots=robots,evaluation_cpu_wall_s=time.monotonic()-start,scope='20Hz active USD part bounding boxes projected to convex horizontal bound; includes hidden collision shapes; a conservative sampled projection, not exact continuous 3-D mesh distance')
        except Exception as exc:row=dict(sim=t,measurement_error=str(exc),control_action='none')
        self.f.write(json.dumps(row)+'\n');self.f.flush()
    def close(self):self.f.close()
