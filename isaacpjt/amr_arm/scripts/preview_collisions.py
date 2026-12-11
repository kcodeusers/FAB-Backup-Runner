from mesh_tools import *
from pathlib import Path
from PIL import Image,ImageDraw,ImageFont
from raster_preview import rasterize
O=Path(__file__).resolve().parents[1];E=O/'evidence'
font=lambda n:ImageFont.truetype('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc',n)
canvas=Image.new('RGB',(1600,980),'white');d=ImageDraw.Draw(canvas)
d.text((20,15),'2FGP20 충돌체 수정 전후 · 시각 메시 + 초록 충돌 경계',font=font(30),fill='#173b4f')
d.text((20,65),'실제 합성 USD 형상 정사영 / 물리 접촉·파지 시험 아님',font=font(22),fill='#9a4e2b')
for i,name in enumerate(['baseline/robot_candidate.usda','robot.usda']):
 s=Usd.Stage.Open(str(O/name));s.SetEditTarget(s.GetSessionLayer());xc=UsdGeom.XformCache();P='/FABMOVER/Manipulator/links/gripper_fixed';T=np.linalg.inv(np.array(xc.GetLocalToWorldTransform(s.GetPrimAtPath(P))).T)
 visuals=[r for r in items(s) if any('/'+b+'/' in r['path'] for b in ['gripper_fixed','gripper_moving']) and '/visual' in r['path']]
 paths=[]
 for p in s.Traverse():
  if p.HasAPI(UsdPhysics.CollisionAPI) and any('/'+b+'/' in str(p.GetPath()) for b in ['gripper_fixed','gripper_moving']) and '/gemini2_' not in str(p.GetPath()):
   UsdGeom.Imageable(p).CreateVisibilityAttr('inherited');paths.append(str(p.GetPath()))
 coll=[r for r in items(s) if r['path'] in paths]
 for r in visuals+coll:r['v']=r['v']@T[:3,:3].T+T[:3,3]
 az,el=np.deg2rad([-48,15]);view=np.array([np.cos(az)*np.cos(el),np.sin(az)*np.cos(el),np.sin(el)]);right=np.array([-np.sin(az),np.cos(az),0]);basis=np.stack([right,np.cross(view,right),view],axis=1)
 allp=np.concatenate([r['v']@basis for r in visuals]);lo=allp[:,:2].min(0);hi=allp[:,:2].max(0);mid=(lo+hi)/2;scale=min((800-90)/(hi[0]-lo[0]),(720-90)/(hi[1]-lo[1]))
 image=Image.fromarray(rasterize(visuals,800,720,azimuth=-48,elevation=15));draw=ImageDraw.Draw(image)
 for r in coll:
  v=r['v']@basis;pix=np.column_stack([(v[:,0]-mid[0])*scale+400,360-(v[:,1]-mid[1])*scale]);edges=set()
  for tri in r['f']:
   for a,b in [(tri[0],tri[1]),(tri[1],tri[2]),(tri[2],tri[0])]:edges.add(tuple(sorted([int(a),int(b)])))
  for a,b in edges:draw.line([tuple(pix[a]),tuple(pix[b])],fill='#20a66b',width=1)
 canvas.paste(image,(i*800,150));d.text((i*800+25,111),'이전 표준 손가락 / 단순 hull' if i==0 else '현재 80 mm / 뿌리·테이퍼·직선·패드 분리',font=font(22),fill='#365667')
d.text((20,897),'초록 선은 보이지 않는 면까지 투영한 경계이며 침투 깊이·정밀 형상 오차가 아닙니다. jaw 사이 공간은 통째로 메우지 않습니다.',font=font(20),fill='#365667')
d.text((20,941),'FOUP: 몸체+손잡이 7조각, 제조사 상세 CAD 미확보. UR16e: 링크별 14 convex 조각; 관절·질량은 README 참조.',font=font(20),fill='#9a4e2b')
canvas.save(E/'collision_before_after.png');canvas.crop((800,140,1600,875)).save(E/'contact_detail.png');print('SAVED collision overlays')
