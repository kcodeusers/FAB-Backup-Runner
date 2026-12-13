"""Offline static-map overlap audit and evidence plot; no commands or asset edits."""
import argparse,json,math
from pathlib import Path
import numpy as np
from PIL import Image,ImageDraw
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon
p=argparse.ArgumentParser();p.add_argument('root',type=Path);p.add_argument('--output-dir',type=Path);a=p.parse_args();r=a.root/'run';dest=a.output_dir or a.root;dest.mkdir(parents=True,exist_ok=True)
cfg=json.loads((a.root/'profile/config/smoke.json').read_text())
physics=[json.loads(l) for l in (r/'asset_physics.jsonl').read_text().splitlines() if '"yaw"' in l]
state=[json.loads(l) for l in (r/'state.jsonl').read_text().splitlines()]
events=[s for s in state if 'event' in s]
img=Image.open(r/'fabmover_map.pgm');grid=np.asarray(img);height,width=grid.shape
# This trial's frozen YAML: 0.15 m, origin [-7,-2,0]. Assert rather than assume a different map.
import yaml
map_cfg=yaml.safe_load((r/'map.yaml').read_text());assert map_cfg['resolution']==.15 and map_cfg['origin']==[-7.,-2.,0.]
resolution=map_cfg['resolution'];ox,oy,_=map_cfg['origin']
def corners(s):
 c,t=math.cos(s['yaw']),math.sin(s['yaw']);x,y=s['position'][:2]
 return [(x+c*u-t*v,y+t*u+c*v) for u,v in cfg['footprint_m']]
overlaps=[];outside=0
for i,s in enumerate(physics):
 points=corners(s);pix=[(math.floor((x-ox)/resolution),height-1-math.floor((y-oy)/resolution)) for x,y in points]
 if any(x<0 or x>=width or y<0 or y>=height for x,y in pix):outside+=1
 mask=Image.new('1',(width,height));ImageDraw.Draw(mask).polygon(pix,fill=1)
 if np.any((grid<200)&np.asarray(mask,dtype=bool)):overlaps.append({'sample':i,'t':s['t']})
# Independent exact convex polygon/occupied-cell rectangle test (SAT).
cell_row,cell_col=np.where(grid<200)
centers=np.column_stack((ox+(cell_col+.5)*resolution,oy+(height-1-cell_row+.5)*resolution))
exact_overlaps=[]
for i,s in enumerate(physics):
 poly=np.array(corners(s));low=poly.min(axis=0);high=poly.max(axis=0);half=resolution/2
 near=centers[np.all(centers+half>=low,axis=1)&np.all(centers-half<=high,axis=1)]
 t=s['yaw'];axes=[np.array([1.,0.]),np.array([0.,1.]),np.array([math.cos(t),math.sin(t)]),np.array([-math.sin(t),math.cos(t)])]
 hits=np.ones(len(near),dtype=bool)
 for axis in axes:
  pmin,pmax=(poly@axis).min(),(poly@axis).max();c=near@axis;radius=half*np.abs(axis).sum();hits&=(c+radius>=pmin)&(c-radius<=pmax)
 if hits.any():exact_overlaps.append({'sample':i,'t':s['t']})
audit={'raster_convention':'Nav2 worldToMap: floor world grid indices before image Y inversion','exact_polygon_overlap_samples':len(exact_overlaps),'map':map_cfg,'position_source':'simulator_ground_truth','scope':'static supplied map raster overlap, not dynamic obstacle sensing or exact USD collision proof','samples':len(physics),'occupied_overlap_samples':len(overlaps),'out_of_map_footprint_samples':outside,'first_overlaps':overlaps[:5],'passed':not overlaps and not outside and not exact_overlaps}
(dest/'footprint_verification.json').write_text(json.dumps(audit,indent=2)+'\n')
fig,ax=plt.subplots(figsize=(8,10));ax.imshow(grid,cmap='gray',vmin=0,vmax=255,extent=[ox,ox+width*resolution,oy,oy+height*resolution],origin='upper')
colors=['#1677c8','#d95f02','#009e73']
for leg in range(len(cfg['stations'])):
 es=[e for e in events if e.get('leg')==leg];start=next(e['stamp'] for e in es if e['event']=='move_accepted');end=next(e['stamp'] for e in es if e['event']=='mock_arm_finished')
 ps=[s for s in physics if start<=s['t']<=end];ax.plot([s['position'][0] for s in ps],[s['position'][1] for s in ps],color=colors[leg%3],lw=1.8,label=f'Leg {leg+1}: '+cfg['stations'][leg]['station_id'])
for i,st in enumerate(cfg['stations'][:2]):
 x,y,yaw=st['dock'];poly=corners({'position':[x,y,0],'yaw':yaw});ax.add_patch(Polygon(poly,closed=True,fill=False,ec=colors[i],lw=1.6))
 ax.plot(*st['approach'][:2],marker='x',color=colors[i]);ax.text(x+(.7 if i==0 or st.get('facility_id')=='s1' else -3.4),y+.4,{'pickup_LST10_LP0':'tool3 LP0','stocker_IO1':'tool5 IO1 (old ID)'}.get(st['station_id'],st['station_id']),fontsize=10,color=colors[i],bbox=dict(facecolor='white',alpha=.85,edgecolor='none'))
ax.set(xlabel='map X (m)',ylabel='map Y (m)',title='Actual FABMOVER empty robot: physics trajectory\nSupplied FAB map / simulator ground truth / mock arm wait')
ax.set_aspect('equal');ax.grid(alpha=.2);ax.legend(loc='lower right');fig.tight_layout();fig.savefig(dest/'empty_robot_route.png',dpi=160);plt.close(fig)
print(json.dumps(audit,indent=2))
