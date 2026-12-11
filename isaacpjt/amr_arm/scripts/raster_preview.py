"""OpenGL 없이 실제 삼각형의 깊이를 비교하는 정사영 CPU 렌더러."""
import numpy as np

def rasterize(items,width=1100,height=1200,azimuth=-48,elevation=22):
    az,el=np.deg2rad([azimuth,elevation])
    view=np.array([np.cos(az)*np.cos(el),np.sin(az)*np.cos(el),np.sin(el)])
    right=np.array([-np.sin(az),np.cos(az),0]);up=np.cross(view,right)
    basis=np.stack([right,up,view],axis=1)
    allp=np.concatenate([e['v']@basis for e in items])
    lo=allp[:,:2].min(0);hi=allp[:,:2].max(0);mid=(lo+hi)/2
    scale=min((width-90)/(hi[0]-lo[0]),(height-90)/(hi[1]-lo[1]))
    img=np.full((height,width,3),249,dtype=np.uint8);depth=np.full((height,width),-np.inf,dtype=np.float32)
    light=np.array([.35,-.55,.9]);light/=np.linalg.norm(light)
    for e in items:
        p=e['v']@basis;p[:,0]=(p[:,0]-mid[0])*scale+width/2;p[:,1]=height/2-(p[:,1]-mid[1])*scale
        tris=p[e['f']];world=e['v'][e['f']]
        normals=np.cross(world[:,1]-world[:,0],world[:,2]-world[:,0]);normals/=np.maximum(np.linalg.norm(normals,axis=1)[:,None],1e-15)
        intensity=.6+.4*np.abs(normals@light)
        colors=np.clip(np.asarray(e['color'])*intensity[:,None]*255+8,0,255).astype(np.uint8)
        for t,color in zip(tris,colors):
            x0,y0,z0=t[0];x1,y1,z1=t[1];x2,y2,z2=t[2]
            den=(y1-y2)*(x0-x2)+(x2-x1)*(y0-y2)
            if abs(den)<1e-8:continue
            xa=max(0,int(np.floor(t[:,0].min())));xb=min(width-1,int(np.ceil(t[:,0].max())))
            ya=max(0,int(np.floor(t[:,1].min())));yb=min(height-1,int(np.ceil(t[:,1].max())))
            if xa>xb or ya>yb:continue
            yy,xx=np.ogrid[ya:yb+1,xa:xb+1];xx=xx+.5;yy=yy+.5
            a=((y1-y2)*(xx-x2)+(x2-x1)*(yy-y2))/den
            b=((y2-y0)*(xx-x2)+(x0-x2)*(yy-y2))/den;c=1-a-b
            zz=a*z0+b*z1+c*z2
            section=depth[ya:yb+1,xa:xb+1]
            mask=(a>=-1e-6)&(b>=-1e-6)&(c>=-1e-6)&(zz>section)
            section[mask]=zz[mask];img[ya:yb+1,xa:xb+1][mask]=color
    return img
