"""Current USD mesh projections; does not start Isaac or a physics timeline."""
from pathlib import Path
import sys,json
sys.dont_write_bytecode=True
from mesh_tools import *
from raster_preview import rasterize
from PIL import Image,ImageDraw,ImageFont
OUT=Path(__file__).resolve().parents[1];E=OUT/'evidence';E.mkdir(exist_ok=True)
font=lambda n:ImageFont.truetype('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc',n)
bold=lambda n:ImageFont.truetype('/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc',n)
s=Usd.Stage.Open(str(OUT/'robot.usda'));rows=items(s)
im=Image.new('RGB',(2000,1260),'white');d=ImageDraw.Draw(im)
d.text((25,16),'FABMOVER 참고 로봇 · 승인 변경을 정식 USD에 통합한 로컬 검토본',font=bold(32),fill='#173b4f')
d.text((25,67),'실제 USD 메시 CPU 정사영 / 실제 Isaac 화면 아님 / 주행·파지 동역학 미실행 / Git·PR 업로드 없음',font=font(23),fill='#9a4e2b')
for i,(az,title) in enumerate([(-132,'팔·하단 적재부·측면 센서 보기'),(40,'반대쪽에서 본 2단 랙·센서 장착')]):
 d.text((i*1000+25,121),title,font=bold(25),fill='#365667')
 im.paste(Image.fromarray(rasterize(rows,1000,895,azimuth=az,elevation=23)),(i*1000,171))
d.text((25,1084),'하단 S1·S2 + 받침·충돌체: +X 10 mm (X250→260 mm) / 상단·낮은 팔 장착면은 유지',font=font(25),fill='#25775b')
d.text((25,1125),'그리퍼 검은 헤드401.2→245 mm / 손가락 폭80 mm 유지 / Gemini 2는 긴 측면 + 흰색 브래킷',font=font(25),fill='#365667')
d.text((25,1166),'주행 D455 전방2·후방2 / 대각 LiDAR2·스캔 높이170 mm / 본체1,150×695×435 mm 유지',font=font(25),fill='#365667')
d.text((25,1211),'센서/체결부의 미공개 치수는 프로젝트 가정. 수정 헤드의 실물 제작성·전체 스트로크·질량·웨이퍼 보호 성능은 미검증.',font=font(21),fill='#9a4e2b')
im.save(E/'robot_formal_revision_20261212.png');print('SAVED whole robot',flush=True)
c=UsdGeom.XformCache();T=np.linalg.inv(np.array(c.GetLocalToWorldTransform(s.GetPrimAtPath('/FABMOVER/Manipulator/links/gripper_fixed'))).T)
tool=[dict(r,v=r['v']@T[:3,:3].T+T[:3,3]) for r in rows if '/gripper_fixed/' in r['path'] or '/gripper_moving/' in r['path']]
base=[r for r in rows if '/links/base_link/' in r['path'] and '/current_rack/' not in r['path'] and '/flat_arm_mount' not in r['path']]
im=Image.new('RGB',(1800,1060),'white');d=ImageDraw.Draw(im)
d.text((25,15),'정식 에셋의 그리퍼·관찰 카메라 및 차체 주행 센서 확대',font=bold(30),fill='#173b4f')
d.text((25,63),'현재 저장된 USD 메시 CPU 투영 / 센서 하우징·체결부는 확인 범위에 맞춘 프록시 포함',font=font(23),fill='#9a4e2b')
d.text((25,111),'245 mm 헤드 + 긴 측면 Gemini 2',font=bold(24),fill='#365667');d.text((925,111),'상단 모서리 D455 + 하단 LiDAR',font=bold(24),fill='#365667')
im.paste(Image.fromarray(rasterize(tool,900,735,azimuth=-45,elevation=18)),(0,160));im.paste(Image.fromarray(rasterize(base,900,735,azimuth=-132,elevation=18)),(900,160))
d.text((25,922),'손목/그리퍼의 기존 관절·손가락 개방량은 유지. 잘라낸 헤드의 기존 충돌체도 같은 구간으로 수정했습니다.',font=font(23),fill='#365667')
d.text((25,965),'D455 4개는 설명서의 미상105×78° 카메라를 대신한 기능 대체 모델. 기존 RGB/깊이 광학·native 센서 prim을 재사용합니다.',font=font(21),fill='#365667')
d.text((25,1010),'CAD/라이선스/원본 에셋 보존. 실제 스캔·RGB/깊이·전체 접근 경로·파지·주행·진동 검증 미실행.',font=font(22),fill='#9a4e2b')
im.save(E/'mounts_formal_revision_20261212.png');print('SAVED details',flush=True)
