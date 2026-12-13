"""팀 3D 팹(fab_nnfc.usd) 구조 그대로 3D 재생 화면(HTML 한 파일)을 만든다. 브라우저로 열면 끝 (설치·인터넷 불필요).

    python3 tools/make_3d_view.py                                  # 기본: OHT 고장 2회, 20분, A·C 둘 다
    python3 tools/make_3d_view.py --breakdowns 12 --out results/fab3d_bd.html
    xdg-open results/fab3d.html

화면: 마우스 왼쪽 끌기 = 회전, 오른쪽 끌기 = 이동, 휠 = 확대. 기본 1배속(실제 시간), 속도·시점 조절 가능.
"""
import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from sim.record_run import record  # noqa: E402

STATES = ["IDLE", "EMPTY", "STAGE", "CARRY", "HOT", "HOIST", "STOPPED"]


def pack(rec):
    ohts = sorted(rec["frames"][0]["oht"])
    amrs = sorted(rec["frames"][0]["amr"])
    frames = []
    for f in rec["frames"]:
        o = []
        for k in ohts:
            x, y, h, s, b = f["oht"][k]
            o += [x, y, h, STATES.index(s), b]
        a = []
        for k in amrs:
            x, y, h, s = f["amr"][k]
            a += [x, y, h, STATES.index(s)]
        frames.append([f["t"], f["moves"], f["amr_moves"], o, a, f.get("risk", {})])
    return {"mode": rec["mode"], "kpi": rec["kpi"], "ohts": ohts, "amrs": amrs,
            "usd": [rec["oht_prims"][k].rsplit("/", 1)[-1] for k in ohts], "frames": frames}


def geometry(fab_json):
    g = json.loads(Path(fab_json).read_text(encoding="utf-8"))
    N = g["nodes"]
    return {
        "rail_z": g.get("rail_z", 3.5), "room": g.get("room"),
        "edges": [[*N[e["from"]], *N[e["to"]], 1 if e["zone"].startswith("ib") else 0] for e in g["edges"]],
        "merges": [N[n] for n in g["merges"].values()],
        "stations": [{"n": k, "t": s["type"], "b": s["bay"], "box": s.get("box"), "lp": s["floor"],
                      "hp": N[s["node"]], "gap": s.get("rail_gap", 0)} for k, s in g["stations"].items()],
        "lanes": {k: [v[0][0], v[0][1], v[1][0], v[1][1]] for k, v in g["amr"]["lanes"].items()},
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--fab", default="nnfc")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--minutes", type=float, default=20)
    ap.add_argument("--breakdowns", type=int, default=2)
    ap.add_argument("--out", default=str(ROOT / "results" / "fab3d.html"))
    a = ap.parse_args()
    runs = {}
    for m in ("A", "C"):
        print(f"모드 {m} 기록 중...")
        runs[m] = pack(record(a.fab, m, a.seed, 900, a.minutes, a.breakdowns))
    data = {"geo": geometry(ROOT / "data" / f"fab_{a.fab}.json"), "runs": runs, "states": STATES,
            "title": f"팀 3D 팹 (fab_nnfc.usd) · 시드 {a.seed} · OHT 고장 {a.breakdowns}회 · {a.minutes:.0f}분"}
    three = (ROOT / "tools" / "vendor" / "three.min.js").read_text(encoding="utf-8")
    html = TEMPLATE.replace("/*THREE*/", three).replace("/*DATA*/", json.dumps(data, separators=(",", ":"), ensure_ascii=False))
    Path(a.out).parent.mkdir(parents=True, exist_ok=True)
    Path(a.out).write_text(html, encoding="utf-8")
    print(f"저장: {a.out} ({len(html) / 1e6:.1f} MB) — 브라우저로 여세요")


TEMPLATE = r"""<!DOCTYPE html>
<html lang="ko"><head><meta charset="utf-8"><title>FAB Backup Runner · 3D 관제 재생</title>
<style>
html,body{margin:0;height:100%;overflow:hidden;background:#f4f6f8;font-family:system-ui,"Noto Sans KR","Malgun Gothic",sans-serif}
#ui{position:absolute;left:12px;top:12px;background:rgba(255,255,255,.94);border-radius:10px;padding:12px 14px;width:330px;
box-shadow:0 2px 10px rgba(0,0,0,.12);font-size:13px;line-height:1.5}
#ui h1{font-size:14px;margin:0 0 6px}
button,select{font:inherit;padding:3px 9px;margin:2px 2px 2px 0;border:1px solid #bbb;border-radius:6px;background:#fff;cursor:pointer}
button.on{background:#1f6feb;color:#fff;border-color:#1f6feb}
#t{width:100%}
.lg span{display:inline-block;width:10px;height:10px;border-radius:2px;margin:0 4px 0 8px;vertical-align:-1px}
.lg span:first-child{margin-left:0}
#stats b{font-variant-numeric:tabular-nums}
#jam{font-size:12px;color:#444}
.sub{color:#666;font-size:12px}
</style></head><body>
<div id="ui">
<h1 id="title"></h1>
<div><button id="mA">모드 A · OHT만</button><button id="mC" class="on">모드 C · 통합 관제</button></div>
<div><button id="play">⏸ 일시정지</button>
 속도 <select id="spd"><option>0.25</option><option>0.5</option><option selected>1</option><option>2</option><option>5</option><option>10</option></select>배
 <button id="view">위에서 보기</button></div>
<input id="t" type="range" min="0" value="0" step="0.1">
<div id="stats"></div>
<div id="jam"></div>
<div class="lg sub"><span style="background:#9aa3ab"></span>대기<span style="background:#2e86de"></span>집으러 감<span style="background:#27ae60"></span>운반<span style="background:#e84393"></span>핫 랏<br>
<span style="background:#f1c40f"></span>호이스트<span style="background:#e74c3c"></span>고장<span style="background:#111"></span>앞 차에 막힘(검은 기둥)<span style="background:#f39c12"></span>AMR</div>
<div class="sub">빨간 실선 = 인터베이, 회색 = 베이 루프, 주황 구 = 합류점, 화살표 = 진행 방향.<br>
보라 점선 = 레일 바로 아래가 아닌 로드포트(USD 기준). 베이 바닥이 붉을수록 관제 정체 예측↑(C).<br>
마우스: 왼쪽 끌기 회전 · 오른쪽 끌기 이동 · 휠 확대</div>
</div>
<script>/*THREE*/</script>
<script>
const D=/*DATA*/;
const G=D.geo, ST=D.states;
const COL={IDLE:0x9aa3ab,EMPTY:0x2e86de,STAGE:0x2e86de,CARRY:0x27ae60,HOT:0xe84393,HOIST:0xf1c40f,STOPPED:0xe74c3c};
const TYPE={photo:0x8e44ad,etch:0x2980b9,depo:0x27ae60,diffusion:0xe67e22,cmp:0x16a085,metrology:0x7f8c8d,clean:0xbdc3c7,stocker:0x2c3e50};
document.getElementById('title').textContent=D.title;
const W=(x,y,z)=>new THREE.Vector3(x,z,-y);          // USD(Z 위) → three(Y 위)
const renderer=new THREE.WebGLRenderer({antialias:true});renderer.setPixelRatio(devicePixelRatio);
document.body.appendChild(renderer.domElement);
const scene=new THREE.Scene();scene.background=new THREE.Color(0xeef1f4);
const cam=new THREE.PerspectiveCamera(45,1,0.1,500);
scene.add(new THREE.HemisphereLight(0xffffff,0x99a,0.9));const dl=new THREE.DirectionalLight(0xffffff,0.6);dl.position.set(30,60,20);scene.add(dl);
function box(x0,y0,x1,y1,z0,z1,color,op=1){const m=new THREE.Mesh(new THREE.BoxGeometry(Math.max(.02,x1-x0),Math.max(.02,z1-z0),Math.max(.02,y1-y0)),
 new THREE.MeshLambertMaterial({color,transparent:op<1,opacity:op}));m.position.copy(W((x0+x1)/2,(y0+y1)/2,(z0+z1)/2));scene.add(m);return m}
// 바닥·통로
const R=G.room||[-33,-20,33,20];box(R[0],R[1],R[2],R[3],-0.05,0,0xffffff);
for(const k in G.lanes){const l=G.lanes[k];box(l[0],l[1],l[2],l[3],0,0.01,0xbfeccf)}
// 베이 바닥 (정체 위험 표시용)
const bays={};for(const s of G.stations){if(!s.box)continue;const b=bays[s.b]||(bays[s.b]=[1e9,1e9,-1e9,-1e9]);
 b[0]=Math.min(b[0],s.box[0]);b[1]=Math.min(b[1],s.box[1]);b[2]=Math.max(b[2],s.box[2]);b[3]=Math.max(b[3],s.box[3])}
const bayMesh={};for(const k in bays){const b=bays[k];bayMesh[k]=box(b[0]-1,b[1]-1,b[2]+1,b[3]+1,0.012,0.02,0xe74c3c,0.0)}
// 장비·스토커·로드포트
for(const s of G.stations){if(s.box)box(s.box[0],s.box[1],s.box[2],s.box[3],0,Math.min(s.box[4],2.6),TYPE[s.t]||0x888888,s.t==='stocker'?0.95:0.55);
 const lp=box(s.lp[0]-.22,s.lp[1]-.22,s.lp[0]+.22,s.lp[1]+.22,0,0.9,0xd5d8dc);
 if(s.gap>0.5){const g=new THREE.BufferGeometry().setFromPoints([W(s.lp[0],s.lp[1],0.9),W(s.hp[0],s.hp[1],G.rail_z)]);
  const l=new THREE.Line(g,new THREE.LineDashedMaterial({color:0x8e44ad,dashSize:.2,gapSize:.15}));l.computeLineDistances();scene.add(l)}}
// 레일 (위치·방향 USD 그대로)
const RZ=G.rail_z;
for(const e of G.edges){const [x0,y0,x1,y1,ib]=e;const L=Math.hypot(x1-x0,y1-y0);if(L<1e-3)continue;
 const m=new THREE.Mesh(new THREE.BoxGeometry(L,.06,.09),new THREE.MeshLambertMaterial({color:ib?0xc0392b:0x7f8c8d}));
 m.position.copy(W((x0+x1)/2,(y0+y1)/2,RZ));m.rotation.y=Math.atan2(y1-y0,x1-x0);scene.add(m);
 if(L>1.2){const c=new THREE.Mesh(new THREE.ConeGeometry(.12,.35,8),new THREE.MeshLambertMaterial({color:ib?0xc0392b:0x555555}));
  c.position.copy(W((x0+x1)/2,(y0+y1)/2,RZ+.12));c.rotation.z=-Math.PI/2;const p=new THREE.Object3D();p.position.copy(c.position);c.position.set(0,0,0);
  p.add(c);p.rotation.y=Math.atan2(y1-y0,x1-x0);scene.add(p)}}
for(const m of G.merges){const s=new THREE.Mesh(new THREE.SphereGeometry(.22,12,8),new THREE.MeshLambertMaterial({color:0xf39c12}));s.position.copy(W(m[0],m[1],RZ));scene.add(s)}
// 차량
let run=D.runs.C;const veh={oht:[],amr:[]};
function mkOHT(){const g=new THREE.Group();const body=new THREE.Mesh(new THREE.BoxGeometry(.9,.55,.5),new THREE.MeshLambertMaterial({color:0x9aa3ab}));
 body.position.y=-.35;g.add(body);const hoist=new THREE.Mesh(new THREE.CylinderGeometry(.05,.05,1,6),new THREE.MeshLambertMaterial({color:0xf1c40f}));g.add(hoist);
 const jam=new THREE.Mesh(new THREE.CylinderGeometry(.09,.09,1.1,6),new THREE.MeshBasicMaterial({color:0x111111}));jam.position.y=.6;g.add(jam);
 scene.add(g);return {g,body,hoist,jam}}
function mkAMR(){const g=new THREE.Group();const b=new THREE.Mesh(new THREE.BoxGeometry(.8,.4,.6),new THREE.MeshLambertMaterial({color:0xf39c12}));b.position.y=.2;g.add(b);
 const top=new THREE.Mesh(new THREE.BoxGeometry(.4,.3,.4),new THREE.MeshLambertMaterial({color:0x9aa3ab}));top.position.y=.55;g.add(top);scene.add(g);return {g,top}}
function build(){for(const v of veh.oht)scene.remove(v.g);for(const v of veh.amr)scene.remove(v.g);
 veh.oht=run.ohts.map(mkOHT);veh.amr=run.amrs.map(mkAMR);T.max=run.frames.length-1}
const lerpA=(a,b,u)=>{const d=((b-a+540)%360)-180;return a+d*u};
function place(t){t=Math.max(0,Math.min(t,run.frames.length-1.001));const i=Math.min(Math.floor(t),run.frames.length-2),u=t-i,f0=run.frames[i],f1=run.frames[i+1];
 let blocked=0,hoist=0,stop=0;const jam={};
 run.ohts.forEach((id,k)=>{const o=5*k,a=f0[3],b=f1[3];const jump=Math.hypot(b[o]-a[o],b[o+1]-a[o+1])>4;
  const x=jump?a[o]:a[o]+(b[o]-a[o])*u,y=jump?a[o+1]:a[o+1]+(b[o+1]-a[o+1])*u,h=lerpA(a[o+2],b[o+2],u),s=ST[a[o+3]];
  const v=veh.oht[k];v.g.position.copy(W(x,y,RZ));v.g.rotation.y=h*Math.PI/180;v.body.material.color.setHex(COL[s]);
  const H=RZ-0.35-1.0;v.hoist.visible=s==='HOIST';v.hoist.scale.y=H;v.hoist.position.y=-0.6-H/2;
  v.jam.visible=!!a[o+4];if(a[o+4]){blocked++;const bay=nearestBay(x,y);jam[bay]=(jam[bay]||0)+1}
  if(s==='HOIST')hoist++;if(s==='STOPPED')stop++});
 run.amrs.forEach((id,k)=>{const o=4*k,a=f0[4],b=f1[4];const x=a[o]+(b[o]-a[o])*u,y=a[o+1]+(b[o+1]-a[o+1])*u,h=lerpA(a[o+2],b[o+2],u),s=ST[a[o+3]];
  const v=veh.amr[k];v.g.position.copy(W(x,y,0));v.g.rotation.y=h*Math.PI/180;v.top.material.color.setHex(COL[s])});
 for(const k in bayMesh){const r=f0[5][k]||0;bayMesh[k].material.opacity=Math.min(.45,r*.6)}
 const mm=Math.floor(f0[0]/60),ss=Math.floor(f0[0]%60);
 document.getElementById('stats').innerHTML=`<b>${run.mode==='C'?'모드 C · OHT+AMR 통합 관제':'모드 A · OHT만, 가까운 빈 차'}</b><br>
 시각 <b>${mm}:${String(ss).padStart(2,'0')}</b> · 운반 완료 <b>${f0[1]}</b>건 (AMR <b>${f0[2]}</b>)<br>
 막힌 OHT <b>${blocked}</b>대 · 호이스트 중 <b>${hoist}</b> · 고장 정차 <b>${stop}</b>`;
 const js=Object.entries(jam).sort((a,b)=>b[1]-a[1]);document.getElementById('jam').textContent=js.length?'막힘 위치: '+js.map(([k,n])=>`${k} ${n}대`).join(', '):'막힘 없음';}
const bayC=Object.entries(bays).map(([k,b])=>[k,(b[0]+b[2])/2,(b[1]+b[3])/2]);
function nearestBay(x,y){if(Math.abs(y)<3.2)return '인터베이';let best='',d=1e9;for(const [k,cx,cy] of bayC){const e=(x-cx)**2+(y-cy)**2;if(e<d){d=e;best=k}}return best}
// 카메라 조작 (회전·이동·확대)
let th=-0.6,ph=0.95,dist=70;const tgt=new THREE.Vector3(0,0,0);
function setCam(){cam.position.set(tgt.x+dist*Math.sin(ph)*Math.sin(th),tgt.y+dist*Math.cos(ph),tgt.z+dist*Math.sin(ph)*Math.cos(th));cam.lookAt(tgt)}
let drag=null;renderer.domElement.addEventListener('contextmenu',e=>e.preventDefault());
renderer.domElement.addEventListener('pointerdown',e=>{drag={b:e.button,x:e.clientX,y:e.clientY}});
addEventListener('pointerup',()=>drag=null);
addEventListener('pointermove',e=>{if(!drag)return;const dx=e.clientX-drag.x,dy=e.clientY-drag.y;drag.x=e.clientX;drag.y=e.clientY;
 if(drag.b===0){th-=dx*.005;ph=Math.min(1.5,Math.max(.05,ph-dy*.005))}else{const s=dist*.0015;
 tgt.x-=(dx*Math.cos(th)+dy*Math.sin(th)*Math.cos(ph))*s;tgt.z-=(-dx*Math.sin(th)+dy*Math.cos(th)*Math.cos(ph))*s}setCam()});
renderer.domElement.addEventListener('wheel',e=>{dist=Math.min(200,Math.max(4,dist*(1+Math.sign(e.deltaY)*.1)));setCam();e.preventDefault()},{passive:false});
document.getElementById('view').onclick=()=>{if(ph>0.1){th=0;ph=0.06;dist=75}else{th=-0.6;ph=0.95;dist=70}setCam()};
function resize(){renderer.setSize(innerWidth,innerHeight);cam.aspect=innerWidth/innerHeight;cam.updateProjectionMatrix()}addEventListener('resize',resize);resize();setCam();
// 재생
const T=document.getElementById('t');let t=0,playing=true,last=performance.now();
document.getElementById('play').onclick=e=>{playing=!playing;e.target.textContent=playing?'⏸ 일시정지':'▶ 재생'};
T.oninput=()=>{t=+T.value};
function setMode(m){run=D.runs[m];document.getElementById('mA').classList.toggle('on',m==='A');document.getElementById('mC').classList.toggle('on',m==='C');build();t=Math.min(t,T.max)}
document.getElementById('mA').onclick=()=>setMode('A');document.getElementById('mC').onclick=()=>setMode('C');
build();
function loop(now){const dt=Math.max(0,Math.min(0.5,(now-last)/1000));last=now;if(playing){t+=dt*+document.getElementById('spd').value;if(t>=run.frames.length-1.01)t=0;T.value=t}
 place(t);renderer.render(scene,cam);requestAnimationFrame(loop)}requestAnimationFrame(loop);
</script></body></html>
"""

if __name__ == "__main__":
    main()
