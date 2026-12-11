"""Actual USD geometry, CPU orthographic projection. Not an Isaac screenshot."""
from mesh_tools import *
from pathlib import Path
from PIL import Image,ImageDraw,ImageFont
from raster_preview import rasterize
OUT=Path(__file__).resolve().parents[1];E=OUT/'evidence';E.mkdir(exist_ok=True)
font=lambda n:ImageFont.truetype('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc',n)
bold=lambda n:ImageFont.truetype('/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc',n)
s=Usd.Stage.Open(str(OUT/'robot.usda'));old=Usd.Stage.Open(str(OUT/'baseline/robot_candidate.usda'));xc=UsdGeom.XformCache()
rows=items(s);before=items(old)
# Preview-only LOD of high-density native sensor meshes, if available.
for row in rows+before:
 if len(row['f'])>16000:
  try:
   m=trimesh.Trimesh(row['v'],row['f'],process=False).simplify_quadric_decimation(face_count=12000);row['v']=m.vertices;row['f']=m.faces
  except ImportError:pass
canvas=Image.new('RGB',(1800,1120),'white');d=ImageDraw.Draw(canvas)
d.text((28,18),'FABMOVER 참고 차체 · 최신 설계 통합본',font=bold(32),fill='#173b4f')
d.text((28,68),'실제 USD 메시 CPU 투영 / 센서 메시 미리보기 LOD · 실제 Isaac 화면·동역학 검증 아님',font=font(21),fill='#9a4e2b')
for i,(rr,title) in enumerate([(before,'이전: 1단 평면 2×2 / 기존 손가락'),(rows,'수정: 2단×2열 총 4개 / 80 mm 손가락 / Gemini 2')]):
 d.text((i*900+25,119),title,font=bold(24),fill='#365667')
 canvas.paste(Image.fromarray(rasterize(rr,900,805,azimuth=-132,elevation=23)),(i*900,168))
d.text((28,989),'낮은 팔 장착면 유지: 435 mm / 상단 받침면: 825 mm / 랙 폭: 820 mm (모두 프로젝트 배치값)',font=font(23),fill='#365667')
d.text((28,1031),'표시 자세: 새 상단 FOUP와의 겹침을 피하도록 어깨 회전 180° · 주행·파지 자세 승인/전 경로 검사 미실행',font=font(21),fill='#9a4e2b')
d.text((28,1081),'UR geometry © Universal Robots A/S. Vendor/NVIDIA terms in licenses/.',font=font(15),fill='#6b7f89')
canvas.save(E/'robot_before_after.png');print('SAVED robot_before_after',flush=True)
T=np.linalg.inv(np.array(xc.GetLocalToWorldTransform(s.GetPrimAtPath('/FABMOVER/Manipulator/links/gripper_fixed'))).T)
tool=[]
for r in rows:
 if '/gripper_fixed/' not in r['path'] and '/gripper_moving/' not in r['path']:continue
 tool.append(dict(r,v=r['v']@T[:3,:3].T+T[:3,3]))
canvas=Image.new('RGB',(1650,1000),'white');d=ImageDraw.Draw(canvas)
d.text((25,15),'80 mm 교체 손가락 + 접촉 패드 + 헤드 측면 Gemini 2',font=bold(29),fill='#173b4f')
d.text((25,62),'실제 통합 USD 메시 CPU 투영 · 원래 장착 뿌리 유지 / 갈고리·AGE-Z 없음',font=font(21),fill='#9a4e2b')
canvas.paste(Image.fromarray(rasterize(tool,1000,770,azimuth=-50,elevation=20)),(0,110))
texts=[('교체부', '금속 손가락 폭 80 mm'),('파지', '기존 뿌리 + 테이퍼 + 직선 팁'),('패드', '폭 80 / 가정 두께 6 mm'),('관찰 카메라', 'Gemini 2 약 90×25×30 mm'),('설치', '흰색 L 브래킷 / 고정 jaw 부모'),('광학 위치', '이전 예시 대비 전방 +30 mm'),('한계', '반대쪽 손잡이·패드 접촉면 가림')]
for i,(a,b) in enumerate(texts):
 y=145+i*90;d.text((1040,y),a,font=bold(23),fill='#25775b');d.text((1040,y+35),b,font=font(19),fill='#365667')
d.text((28,917),'광학 중심·브래킷은 프로젝트 배치 제안이며 제조사 장착 CAD/실측 아님. RGB·깊이 실제 출력 검증 미실행.',font=font(21),fill='#9a4e2b')
d.text((28,965),'UR/OnRobot/Orbbec/NVIDIA source terms preserved; geometry modifications are project derivatives.',font=font(15),fill='#6b7f89')
canvas.save(E/'gripper_gemini2_detail.png');print('SAVED gripper_gemini2_detail',flush=True)
