"""SMAT2022 테스트베드 3D 재생 화면 — HTML 한 파일 (설치·인터넷 불필요).

    python3 -m realfab.make3d                              # 모드 A·C 각 10분, OHT 고장 2회
    python3 -m realfab.make3d --rail-block --seed 10 --breakdowns 0 --out results/real3d_rail_block.html
    python3 -m realfab.make3d --minutes 5 --oht 200 --out results/real3d_lean.html
    xdg-open results/real3d.html

화면: 왼쪽 끌기 회전 · 오른쪽 끌기 이동 · 휠 확대 · 베이 고르면 그 베이로 카메라 이동. 기본 1배속(실제 시간).
OHT가 포트 위에 서서 호이스트(벨트+그리퍼)를 수직으로 내려 FOUP를 집고/내려놓는 과정이 단계별 시간 그대로 보인다.
"""
import argparse
import json
import math
import random
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from realfab.compare import SCENARIOS  # noqa: E402
from realfab.fab import RealConfig, RealFabSim  # noqa: E402
from realfab.record import STATES, Recorder  # noqa: E402
from realfab.report_json import dumps  # noqa: E402
from realfab.report_stats import ci  # noqa: E402
from realfab.verify import paired_delta  # noqa: E402

PHASES = {"": 0, "E84": 0, "DOWN": 1, "GRIP": 2, "UP": 3}


def record(mode, seed=0, n_oht=None, skip=900.0, minutes=10.0, breakdowns=2, *, rail_block=False):
    scenario = SCENARIOS["rail_block"] if rail_block else {}
    sim = RealFabSim(RealConfig(seed=seed, mode=mode, n_oht=n_oht, warmup=skip,
                               duration=minutes * 60, **scenario))
    blocked_bays = [bay for _, _, bay in sim._block_plan]
    r = random.Random(seed + 99)
    sim.breakdowns = sorted(r.uniform(skip + 20, skip + min(300, minutes * 30)) for _ in range(breakdowns))
    while sim.t < skip:
        sim.step()
    rec = Recorder(sim)
    ohts = sorted(sim.fleet.v)
    amrs = sorted(v for v in sim.vstate if v.startswith("amr"))
    frames, kp = [], []                 # kp: 초마다 누적 생산·운반 지표
    tools = [t for t in sim.tools.values()]
    end = skip + minutes * 60
    while sim.t < end:
        sim.step()
        f = rec.frame()
        o = []
        for k in ohts:
            x, y, h, s, lvl, blk, carry = f["oht"][k]
            ov = sim.fleet.v[k]
            ph, _ = sim.fleet.hoist_level(ov, sim.t)
            ph = PHASES.get(ph, 0)
            if ph == 0 and ov.mode == "HOIST" and ov.hoist and sim.t >= ov.hoist[-2][1]:
                ph = 4                                   # 마지막 E84 (호이스트 다 올라옴)
            o += [round(x * 10), round(y * 10), round(h), STATES.index(s), round(lvl * 100), blk, carry, ph]
        a = []
        for k in amrs:
            x, y, h, s, n = f["amr"][k]
            a += [round(x * 10), round(y * 10), round(h), STATES.index(s), n]
        frames.append([round(sim.t - skip), f["moves"], f["amr_moves"], o, a,
                       {b: round(v, 2) for b, v in f["risk"].items()}])
        L = sim.log
        kp.append([L["steps_done"], L["moves"], L["amr_moves"], len(L["deliv"]), round(sum(L["deliv"])),
                   len(L["hot_deliv"]), round(sum(L["hot_deliv"])), round(sum(t.trans_t for t in tools)),
                   round(sum(t.busy_t for t in tools)), L.get("amr_handoff", 0), L["qviol"]])
    return {"mode": mode, "kpi": {k: (round(v, 1) if isinstance(v, float) else v) for k, v in sim.kpis().items()},
            "n_oht": len(ohts), "amrs": len(amrs), "n_tools": len(tools), "frames": frames, "kp": kp,
            "blocked_bays": blocked_bays}


def verify_results(path):
    """저장된 검증 결과를 모드별 평균과 신뢰구간으로 싣는다."""
    p = Path(path)
    if not p.exists():
        return None
    res = json.loads(p.read_text(encoding="utf-8"))
    for name in ("verify_exceptions.json", "verify_oht_short.json"):   # 따로 돌린 검증 (같은 시나리오면 위 파일 우선)
        ex = p.with_name(name)
        if ex.exists():
            for k, v in json.loads(ex.read_text(encoding="utf-8")).items():
                res.setdefault(k, v)
    keys = ["delivery_avg_s", "delivery_p95_s", "hot_delivery_avg_s", "tool_wait_transport_h", "steps_per_h"]
    out = {}
    for scen, by in res.items():
        out[scen] = {}
        for v, rs in by.items():
            out[scen][v] = {}
            for k in keys:
                values = (row.get(k) for row in rs.values())
                xs = [x for x in values if x is not None and math.isfinite(x)]
                if not xs:
                    out[scen][v][k] = None
                    continue
                m, h = ci(xs)
                out[scen][v][k] = [round(m, 1), round(h, 1) if math.isfinite(h) else None]
        out[scen]["pairs"] = {}
        for baseline in ("A", "S"):
            if "C" not in by or baseline not in by:
                continue
            seeds = sorted(by["C"].keys() & by[baseline].keys())
            comparisons = out[scen]["pairs"][baseline] = {}
            for key in ("delivery_avg_s", "delivery_p95_s", "steps_per_h", "qtime_violations"):
                differences = paired_delta(by["C"], by[baseline], seeds, key)
                if not differences:
                    continue
                mean, half_width = ci(differences)
                has_ci = math.isfinite(half_width)
                comparisons[key] = [round(mean, 1), round(half_width, 1) if has_ci else None,
                                    has_ci and abs(mean) > half_width, len(differences)]
    return out


def long_results(path):
    """저장된 비교 결과가 있으면 3D 화면 아래 표에 같이 싣는다."""
    p = Path(path)
    if not p.exists():
        return None
    res = json.loads(p.read_text(encoding="utf-8"))
    keys = ["delivery_avg_s", "delivery_p95_s", "hot_delivery_avg_s", "tool_wait_transport_h", "steps_per_h",
            "qtime_violations", "amr_handoff"]
    out = {}
    for scen, by in res.items():
        out[scen] = {}
        for mode, rows in by.items():
            if not rows:
                continue
            metrics = out[scen][mode] = {}
            for key in keys:
                values = [row.get(key, 0) for row in rows]
                metrics[key] = (round(sum(values) / len(values), 1)
                                if all(x is not None and math.isfinite(x) for x in values) else None)
    return out


def geometry(sim_track, layout):
    T = sim_track
    eqs = T.g["equipment"]
    return {
        "edges": [[round(a[0], 2), round(a[1], 2), round(b[0], 2), round(b[1], 2),
                   (2 if T.e_curve[i] else 1 if T.e_bay[i].startswith("InterBay") else 0)]
                  for i, (a, b) in enumerate(T.e_xy)],
        "merges": [[round(T.nodes[n][0], 2), round(T.nodes[n][1], 2)] for n in sorted(T.merge_nodes)],
        "eq": [[*[round(v, 2) for v in e["box"]], {"tool": 0, "stocker": 1}.get(e["kind"], 2)] for e in eqs],
        "lp": [[round(c, 2) for c in T.xy(*p)] for e in eqs for p in e["ports"]],
        "bays": {b: [round(a[0], 1), round(a[1], 1), round(a[2], 1)] for b, a in layout.aisles.items()},
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--oht", type=int, default=None)
    ap.add_argument("--minutes", type=float, default=10)
    ap.add_argument("--breakdowns", type=int, default=2)
    ap.add_argument("--rail-block", action="store_true", help="레일 차단 시나리오를 재생")
    ap.add_argument("--modes", default="AC")
    ap.add_argument("--out", default=str(ROOT / "results" / "real3d.html"))
    a = ap.parse_args()
    runs = {}
    for m in a.modes:
        print(f"모드 {m} 기록 중 ({a.minutes:.0f}분)...", flush=True)
        runs[m] = record(m, a.seed, a.oht, 900, a.minutes, a.breakdowns, rail_block=a.rail_block)
    sim = RealFabSim(RealConfig(mode="A"))
    first = runs[a.modes[0]]
    blocked = f" · 레일 차단 {', '.join(first['blocked_bays'])}" if first["blocked_bays"] else ""
    data = {"geo": geometry(sim.T, sim.layout), "runs": runs, "states": STATES,
            "title": f"SMAT2022 DS4 · 레일 11.2 km · 장비 {len(sim.tools):,}대 · OHT {first['n_oht']}대 · "
                     f"FOUP {sim.cfg.hoist.foup_mass:g} kg · 시드 {a.seed} · 예약 고장 {a.breakdowns}회"
                     f"{blocked} · {a.minutes:.0f}분",
            "hoist": sim.cfg.hoist.phases(), "long": long_results(ROOT / "results" / "compare_real.json"),
            "verify": verify_results(ROOT / "results" / "verify_real.json")}
    three = (ROOT / "tools" / "vendor" / "three.min.js").read_text(encoding="utf-8")
    # JSON 데이터 블록 안에서 HTML 태그가 시작되지 않게 한다.
    payload = dumps(data, separators=(",", ":")).replace("<", "\\u003c")
    html = TEMPLATE.replace("/*THREE*/", three, 1).replace("/*DATA*/", payload, 1)
    Path(a.out).parent.mkdir(parents=True, exist_ok=True)
    Path(a.out).write_text(html, encoding="utf-8")
    print(f"저장: {a.out} ({len(html) / 1e6:.1f} MB) — 브라우저로 여세요")


TEMPLATE = r"""<!DOCTYPE html>
<html lang="ko"><head><meta charset="utf-8"><title>FAB Backup Runner · DS4 3D 관제 재생</title>
<style>
html,body{margin:0;height:100%;overflow:hidden;background:#eef1f4;font-family:system-ui,"Noto Sans KR","Malgun Gothic",sans-serif}
#ui,.info-popup{background:rgba(255,255,255,.97);border:1px solid #d4dbe3;border-radius:10px;
box-shadow:0 2px 10px rgba(0,0,0,.12);font-size:13px;line-height:1.5}
#ui{position:absolute;left:8px;bottom:8px;max-width:calc(100% - 16px);box-sizing:border-box;padding:6px 10px}
.controls{display:flex;align-items:center;flex-wrap:wrap;gap:2px 8px}
.controls>div{display:flex;align-items:center;flex-wrap:wrap;gap:2px}
.info-popup{position:fixed;inset:8px 8px auto auto;margin:0;padding:12px 14px;box-sizing:border-box;
width:min(480px,calc(100% - 16px));max-height:min(70%,calc(100% - 16px));overflow:auto;color:#17212d}
.popup-header{display:flex;align-items:center;justify-content:space-between;gap:8px}
.popup-header h2,#title{font-size:14px;margin:0 0 6px}
button,select{font:inherit;padding:3px 8px;margin:2px 2px 2px 0;border:1px solid #bbb;border-radius:6px;background:#fff;cursor:pointer}
button.on{background:#1f6feb;color:#fff;border-color:#1f6feb}
#t{width:100%}
.lg span{display:inline-block;width:10px;height:10px;border-radius:2px;margin:0 4px 0 8px;vertical-align:-1px}
.lg span:first-child{margin-left:0}
#stats b{font-variant-numeric:tabular-nums}
#jam{font-size:12px;color:#444}
.sub{color:#666;font-size:12px}
#kpi h2{font-size:14px;margin:0 0 6px}#kpi h3{font-size:13px;margin:10px 0 4px}
#kpi table{border-collapse:collapse;width:100%;font-variant-numeric:tabular-nums}
#kpi td,#kpi th{padding:2px 4px;text-align:right;border-bottom:1px solid #eef}
#kpi td:first-child,#kpi th:first-child{text-align:left}
#kpi th{font-weight:600;color:#444}
.good{color:#1a7f37;font-weight:600}.bad{color:#c0392b;font-weight:600}
.cA{color:#6b7785}.cC{color:#1f6feb}
#kpi canvas{width:100%;height:120px;display:block;margin-top:2px}
</style></head><body>
<div id="ui" role="group" aria-label="시뮬레이션 재생 조작">
<div class="controls">
<div><button id="mA">모드 A · OHT만</button><button id="mC" class="on">모드 C · 통합 관제 (AMR 상시)</button></div>
<div><button id="play">⏸ 일시정지</button>
 속도 <select id="spd"><option>0.25</option><option>0.5</option><option selected>1</option><option>2</option><option>5</option><option>10</option><option>30</option></select>배
 <button id="view">위에서 보기</button></div>
<div>카메라 <select id="bay"></select> <button id="jamgo">가장 막힌 곳</button></div>
<div><button type="button" popovertarget="replay-info">시연 정보</button>
<button type="button" popovertarget="kpi">생산·운반 지표</button></div>
</div>
<input id="t" type="range" aria-label="재생 위치" min="0" value="0" step="0.1">
</div>
<section id="replay-info" class="info-popup" popover aria-labelledby="replay-info-title">
<div class="popup-header"><h2 id="replay-info-title">시연 정보</h2>
<button type="button" popovertarget="replay-info" popovertargetaction="hide">닫기</button></div>
<p id="title"></p>
<div id="stats"></div>
<div id="jam"></div>
<div class="lg sub"><span style="background:#aab3bc"></span>빈 차 순환<span style="background:#2e86de"></span>픽업하러 감<span style="background:#27ae60"></span>FOUP 운반<span style="background:#e84393"></span>핫 랏<br>
<span style="background:#f1c40f"></span>호이스트(수직 적재·하역)<span style="background:#111"></span>고장<span style="background:#ff8c00"></span>앞차 막힘<span style="background:#e74c3c"></span>합류(ZCU) 대기<span style="background:#f39c12;border-radius:50%"></span>AMR (위 흰 상자 = 실은 FOUP, 최대 4)</div>
<div class="sub">진한 레일 = 인터베이(2단), 회색 = 인트라베이, 빨강 = 곡선(1 m/s), 주황 점 = 합류점.<br>
호이스트 단계: <span id="hs"></span><br>
베이 바닥이 붉을수록 관제의 정체 예측↑(모드 C).<br>마우스: 왼쪽 끌기 회전 · 오른쪽 끌기 이동 · 휠 확대</div>
</section>
<section id="kpi" class="info-popup" popover aria-labelledby="kpi-title">
<div class="popup-header"><h2 id="kpi-title">생산·운반 지표 — 같은 시각 A vs C</h2>
<button type="button" popovertarget="kpi" popovertargetaction="hide">닫기</button></div>
<div class="sub">같은 팹과 공정 투입 시드로 기록한 재생입니다. 선택한 시각까지의 누적값을 표시합니다.</div>
<table id="kt"></table>
<h3>누적 공정 스텝 완료 (생산량)</h3><canvas id="ch1"></canvas>
<h3>평균 운반 시간 (요청→하역, 누적 평균 s)</h3><canvas id="ch2"></canvas>
<div class="sub"><span class="cA">━ A · OHT만</span> &nbsp; <span class="cC">━ C · 통합 관제</span> &nbsp; 세로선 = 지금 시각</div>
<div id="long"></div>
</section>
<script>/*THREE*/</script>
<script type="application/json" id="replay-data">/*DATA*/</script>
<script>
const D=JSON.parse(document.getElementById('replay-data').textContent);
const G=D.geo, ST=D.states, RZ=3.6, LPZ=0.9;          // 시각화용 레일·로드포트 높이 (m)
const COL={IDLE:0xaab3bc,EMPTY:0x2e86de,STAGE:0x2e86de,CARRY:0x27ae60,HOT:0xe84393,HOIST:0xf1c40f,STOPPED:0x111111};
document.getElementById('title').textContent=D.title;
document.getElementById('hs').textContent=D.hoist.map(([n,d])=>({E84:'E84 신호',DOWN:'하강',GRIP:'그립',UP:'상승'}[n]||n)+' '+d+'s').join(' → ');
const W=(x,y,z)=>new THREE.Vector3(x,z,-y);
const renderer=new THREE.WebGLRenderer({antialias:true});renderer.setPixelRatio(Math.min(2,devicePixelRatio));
document.body.appendChild(renderer.domElement);
const scene=new THREE.Scene();scene.background=new THREE.Color(0xeef1f4);
const cam=new THREE.PerspectiveCamera(45,1,0.1,2000);
scene.add(new THREE.HemisphereLight(0xffffff,0x99a,0.95));const dl=new THREE.DirectionalLight(0xffffff,0.55);dl.position.set(100,200,60);scene.add(dl);
const M=new THREE.Matrix4(),Q=new THREE.Quaternion(),S=new THREE.Vector3(),P=new THREE.Vector3(),UP=new THREE.Vector3(0,1,0),C=new THREE.Color();
function inst(geo,color,n){const m=new THREE.InstancedMesh(geo,new THREE.MeshLambertMaterial({color}),n);m.instanceMatrix.setUsage(THREE.DynamicDrawUsage);scene.add(m);return m}
function setI(m,i,x,y,z,sx,sy,sz,rot){P.copy(W(x,y,z));Q.setFromAxisAngle(UP,rot||0);S.set(sx,sy,sz);M.compose(P,Q,S);m.setMatrixAt(i,M)}
// 바닥
const fl=new THREE.Mesh(new THREE.BoxGeometry(310,0.1,160),new THREE.MeshLambertMaterial({color:0xffffff}));fl.position.copy(W(150,70,-0.05));scene.add(fl);
// 베이 바닥 (정체 위험)
const bayMesh={};for(const b in G.bays){const [xc,y0,y1]=G.bays[b];const m=new THREE.Mesh(new THREE.BoxGeometry(6.5,0.02,y1-y0),
 new THREE.MeshBasicMaterial({color:0xe74c3c,transparent:true,opacity:0}));m.position.copy(W(xc,(y0+y1)/2,0.02));scene.add(m);bayMesh[b]=m}
// 장비·스토커·로드포트
const EQ=inst(new THREE.BoxGeometry(1,1,1),0xffffff,G.eq.length);
G.eq.forEach((e,i)=>{const [x,y,w,h,k]=e;const H=k===1?3.0:2.2;setI(EQ,i,x,y,H/2,w,H,h);EQ.setColorAt(i,C.setHex(k===1?0x6fb57a:k===2?0xf0b35a:0xd6dbe1))});
const LP=inst(new THREE.BoxGeometry(.4,LPZ,.4),0xb9c0c8,G.lp.length);G.lp.forEach((p,i)=>setI(LP,i,p[0],p[1],LPZ/2,1,1,1));
// 레일 (SMAT2022 좌표 그대로)
const RL=inst(new THREE.BoxGeometry(1,1,1),0xffffff,G.edges.length);
G.edges.forEach((e,i)=>{const [x0,y0,x1,y1,k]=e;const L=Math.max(.02,Math.hypot(x1-x0,y1-y0));
 setI(RL,i,(x0+x1)/2,(y0+y1)/2,RZ,L,.08,.12,Math.atan2(y1-y0,x1-x0));RL.setColorAt(i,C.setHex(k===2?0xd9534f:k===1?0x34495e:0x8a96a3))});
const MG=inst(new THREE.SphereGeometry(.16,8,6),0xf39c12,G.merges.length);G.merges.forEach((p,i)=>setI(MG,i,p[0],p[1],RZ+.05,1,1,1));
// 차량 (InstancedMesh: 몸체·벨트·그리퍼·FOUP·막힘 표시)
let run,N=0,NA=0,OB,BELT,GR,FP,MK,AM,AF;
function build(){for(const m of [OB,BELT,GR,FP,MK,AM,AF])if(m)scene.remove(m);N=run.n_oht;NA=run.amrs;
 OB=inst(new THREE.BoxGeometry(.78,.45,.5),0xffffff,N);BELT=inst(new THREE.BoxGeometry(.04,1,.04),0x555555,N);
 GR=inst(new THREE.BoxGeometry(.42,.08,.42),0x333333,N);FP=inst(new THREE.BoxGeometry(.38,.33,.42),0xdfe6ec,N);
 MK=inst(new THREE.SphereGeometry(.22,10,8),0xffffff,N);AM=inst(new THREE.BoxGeometry(.9,.45,.65),0xf39c12,Math.max(1,NA));AF=inst(new THREE.BoxGeometry(.36,.3,.4),0xdfe6ec,Math.max(1,NA*4));
 if(!NA){setI(AM,0,0,0,-10,0,0,0);setI(AF,0,0,0,-10,0,0,0)}T.max=run.frames.length-1}
const lerpA=(a,b,u)=>{const d=((b-a+540)%360)-180;return a+d*u};
let lastJam=null;
function place(t){const last=run.frames.length-1;t=Math.max(0,Math.min(t,last));const i=Math.floor(t),u=t-i,f0=run.frames[i],f1=run.frames[Math.min(i+1,last)];
 const A=f0[3],B=f1[3];let nb=0,nz=0,nh=0,ns=0;const jam={};
 for(let k=0;k<N;k++){const o=8*k;let x=A[o]/10,y=A[o+1]/10;const bx=B[o]/10,by=B[o+1]/10;
  if(Math.hypot(bx-x,by-y)<6){x+=(bx-x)*u;y+=(by-y)*u}
  const h=lerpA(A[o+2],B[o+2],u)*Math.PI/180,s=ST[A[o+3]],blk=A[o+5],carry=A[o+6],ph=A[o+7];
  let lvl=A[o+4]/100;if(s==='HOIST'&&B[o+3]===A[o+3])lvl+= (B[o+4]/100-lvl)*u;
  setI(OB,k,x,y,RZ-.35,1,1,1,h);OB.setColorAt(k,C.setHex(COL[s]));
  const zTop=RZ-.6,zBot=LPZ+.42,zg=zTop-(zTop-zBot)*lvl;           // 그리퍼 높이 (호이스트가 수직으로 내려감)
  if(s==='HOIST'){nh++;setI(BELT,k,x,y,(RZ-.58+zg)/2,1,Math.max(.01,RZ-.58-zg),1,h);setI(GR,k,x,y,zg,1,1,1,h)}
  else{setI(BELT,k,0,0,-20,0,0,0);setI(GR,k,x,y,zTop,1,1,1,h)}
  // FOUP: 운반 중엔 차량 아래, 호이스트 중엔 단계에 따라 그리퍼에 매달리거나 로드포트 위
  let foup=null;
  if(s==='HOIST'){const pick=!carry; const attached=pick?ph>=3:ph<=2;foup=attached?zg-.2:LPZ+.17}
  else if(carry)foup=zTop-.2;
  if(foup===null)setI(FP,k,0,0,-20,0,0,0);else setI(FP,k,x,y,foup,1,1,1,h);
  if(blk){setI(MK,k,x,y,RZ+.45,1,1,1);MK.setColorAt(k,C.setHex(blk===2?0xe74c3c:0xff8c00));if(blk===1)nb++;else nz++;
   const bay=nearestBay(x,y);jam[bay]=(jam[bay]||0)+1}else setI(MK,k,0,0,-20,0,0,0);
  if(s==='STOPPED')ns++}
 for(const m of [OB,BELT,GR,FP,MK]){m.instanceMatrix.needsUpdate=true;if(m.instanceColor)m.instanceColor.needsUpdate=true}
 const a0=f0[4],a1=f1[4];
 for(let k=0;k<NA;k++){const o=5*k;const x=(a0[o]+(a1[o]-a0[o])*u)/10,y=(a0[o+1]+(a1[o+1]-a0[o+1])*u)/10,h=lerpA(a0[o+2],a1[o+2],u)*Math.PI/180;
  setI(AM,k,x,y,.25,1,1,1,h);const n=a0[o+4];   // 실은 FOUP (최대 4칸, 2×2)
  for(let q=0;q<4;q++){if(q<n){const dx=(q%2?.2:-.2),dy=(q<2?.17:-.17),c=Math.cos(h),s_=Math.sin(h);
   setI(AF,4*k+q,x+dx*c-dy*s_,y+dx*s_+dy*c,.63,1,1,1,h)}else setI(AF,4*k+q,0,0,-10,0,0,0)}AM.setColorAt(k,C.setHex(COL[ST[a0[o+3]]]===COL.IDLE?0xf39c12:COL[ST[a0[o+3]]]))}
 AM.instanceMatrix.needsUpdate=true;AF.instanceMatrix.needsUpdate=true;if(AM.instanceColor)AM.instanceColor.needsUpdate=true;
 for(const b in bayMesh){bayMesh[b].material.opacity=Math.min(.3,(f0[5][b]||0)*.35)}
 const mm=Math.floor(f0[0]/60),ss=Math.floor(f0[0]%60);
 document.getElementById('stats').innerHTML=`<b>${run.mode==='C'?'모드 C · OHT+AMR 통합 관제':'모드 A · OHT만, 가까운 빈 차'}</b><br>
 시각 <b>${mm}:${String(ss).padStart(2,'0')}</b> · 운반 완료 <b>${f0[1]}</b>건 (AMR <b>${f0[2]}</b>)<br>
 호이스트 중 <b>${nh}</b> · 앞차 막힘 <b>${nb}</b> · 합류 대기 <b>${nz}</b> · 고장 <b>${ns}</b>`;
 const js=Object.entries(jam).sort((a,b)=>b[1]-a[1]);lastJam=js.length?js[0][0]:null;
 document.getElementById('jam').textContent=js.length?'막힘 위치: '+js.slice(0,6).map(([k,n])=>`${k} ${n}대`).join(', '):'막힘 없음'}
const bayList=Object.entries(G.bays);
function nearestBay(x,y){for(const [b,[xc,y0,y1]] of bayList){if(Math.abs(x-xc)<7&&y>=y0&&y<=y1)return b}
 return y<36?'인터베이1':y<105?'인터베이2':'인터베이3'}
// 카메라
let th=-0.5,ph=0.9,dist=230;const tgt=W(150,70,0);
function setCam(){cam.position.set(tgt.x+dist*Math.sin(ph)*Math.sin(th),tgt.y+dist*Math.cos(ph),tgt.z+dist*Math.sin(ph)*Math.cos(th));cam.lookAt(tgt)}
function goTo(x,y,d){tgt.copy(W(x,y,0));dist=d;th=-0.5;ph=0.95;setCam()}
const sel=document.getElementById('bay');sel.add(new Option('팹 전체',''));
for(const [b] of bayList)sel.add(new Option(b,b));
sel.onchange=()=>{const b=sel.value;if(!b){tgt.copy(W(150,70,0));dist=230;setCam();return}const [xc,y0,y1]=G.bays[b];goTo(xc,(y0+y1)/2,45)};
const blockedBay=D.runs.C?.blocked_bays?.[0]||D.runs.A?.blocked_bays?.[0];
if(blockedBay&&Object.hasOwn(G.bays,blockedBay)){sel.value=blockedBay;sel.onchange()}
document.getElementById('jamgo').onclick=()=>{if(!lastJam)return;if(G.bays[lastJam]){sel.value=lastJam;sel.onchange()}else{const y={'인터베이1':2,'인터베이2':71,'인터베이3':139}[lastJam];goTo(150,y,60)}};
let drag=null;renderer.domElement.addEventListener('contextmenu',e=>e.preventDefault());
renderer.domElement.addEventListener('pointerdown',e=>{drag={b:e.button,x:e.clientX,y:e.clientY}});
addEventListener('pointerup',()=>drag=null);
addEventListener('pointermove',e=>{if(!drag)return;const dx=e.clientX-drag.x,dy=e.clientY-drag.y;drag.x=e.clientX;drag.y=e.clientY;
 if(drag.b===0){th-=dx*.005;ph=Math.min(1.5,Math.max(.05,ph-dy*.005))}else{const s=dist*.0015;
 tgt.x-=(dx*Math.cos(th)+dy*Math.sin(th)*Math.cos(ph))*s;tgt.z-=(-dx*Math.sin(th)+dy*Math.cos(th)*Math.cos(ph))*s}setCam()});
renderer.domElement.addEventListener('wheel',e=>{dist=Math.min(600,Math.max(3,dist*(1+Math.sign(e.deltaY)*.1)));setCam();e.preventDefault()},{passive:false});
document.getElementById('view').onclick=()=>{if(ph>0.1){th=0;ph=0.06}else{th=-0.5;ph=0.9}setCam()};
function resize(){renderer.setSize(innerWidth,innerHeight);cam.aspect=innerWidth/innerHeight;cam.updateProjectionMatrix()}addEventListener('resize',resize);resize();setCam();
// 재생
const T=document.getElementById('t');let t=0,playing=true,last=performance.now();
document.getElementById('play').onclick=e=>{playing=!playing;e.target.textContent=playing?'⏸ 일시정지':'▶ 재생'};
T.oninput=()=>{t=+T.value};
const modes=Object.keys(D.runs);
function setMode(m){if(!D.runs[m])return;run=D.runs[m];for(const k of 'AC'){const b=document.getElementById('m'+k);b.classList.toggle('on',k===m);b.disabled=!D.runs[k]}build();t=Math.min(t,T.max)}
document.getElementById('mA').onclick=()=>setMode('A');document.getElementById('mC').onclick=()=>setMode('C');
setMode(modes.includes('C')?'C':modes[0]);
// ---- 생산·운반 지표 패널 ----
const KN=['steps','moves','amr','nd','sd','nh','sh','trans','busy','handoff','qv'];
function kAt(m,t){const r=D.runs[m];if(!r||!r.kp)return null;const a=r.kp[Math.max(0,Math.min(r.kp.length-1,Math.floor(t)))];const o={};KN.forEach((k,i)=>o[k]=a[i]);o.sec=Math.max(1,Math.floor(t)+1);o.nt=r.n_tools;return o}
const fmt=(v,d=0)=>v==null||isNaN(v)?'-':v.toLocaleString('ko-KR',{maximumFractionDigits:d,minimumFractionDigits:d});
function htmlText(value){const el=document.createElement('span');el.textContent=value;return el.innerHTML}
const scenarioNames={base:'기본 (base)',hynix_density:'하이닉스 밀도 (hynix_density)',breakdown:'예약 OHT 고장 (breakdown)',
 oht_fail:'무작위 OHT 고장 (oht_fail)',rail_block:'레일 차단 (rail_block)',exceptions:'복합 예외 (exceptions)',
 oht_250:'OHT 250대 (oht_250)',oht_150:'OHT 150대 (oht_150)'};
const scenarioLabel=id=>htmlText(Object.hasOwn(scenarioNames,id)?scenarioNames[id]:id);
const signed=(n,d)=>n>0?'+'+fmt(n,d):fmt(n,d);
function pct(a,c,lowerBetter){if(a==null||c==null||!isFinite(a)||!isFinite(c)||Math.abs(a)<1e-9)return '';const d=100*(c-a)/a;
 const good=lowerBetter?d<0:d>0;return `<span class="${Math.abs(d)<0.5?'':good?'good':'bad'}">${d>0?'+':''}${d.toFixed(1)}%</span>`}
function rows(t){const A=kAt('A',t),Cc=kAt('C',t);const R=[
 ['공정 스텝 완료 (누적, 생산량)',x=>x.steps,0,false],
 ['  ↳ 시간당 환산 (건/h)',x=>x.steps*3600/x.sec,0,false],
 ['장비 가동률 (%)',x=>100*x.busy/(x.nt*x.sec),1,false],
 ['장비 운반 대기 (장비·분)',x=>x.trans/60,0,true],
 ['운반 완료 (건)',x=>x.moves,0,false],
 ['평균 운반 시간 (s)',x=>x.nd?x.sd/x.nd:NaN,1,true],
 ['핫 랏 평균 운반 (s)',x=>x.nh?x.sh/x.nh:NaN,1,true],
 ['AMR 운반 (건)',x=>x.amr,0,false],
 ['정체 시 OHT→AMR 인계 (건)',x=>x.handoff,0,false],
 ['Q-time 위반 (건)',x=>x.qv,0,true]];
 let h='<tr><th>지표</th><th class="cA">A</th><th class="cC">C</th><th>C vs A</th></tr>';
 for(const [n,f,d,lb] of R){const a=A?f(A):null,c=Cc?f(Cc):null;const skipPct=n.startsWith('AMR')||n.startsWith('정체')||n.startsWith('운반 완료');
  const delta=n.startsWith('Q-time')?(a==null||c==null?'':signed(c-a,0)+'건'):skipPct?'':pct(a,c,lb);
  h+=`<tr><td>${n}</td><td>${fmt(a,d)}</td><td>${fmt(c,d)}</td><td>${delta}</td></tr>`}
 document.getElementById('kt').innerHTML=h}
function series(m,f){const r=D.runs[m];if(!r||!r.kp)return null;return r.kp.map((a,i)=>{const o={};KN.forEach((k,j)=>o[k]=a[j]);o.sec=i+1;o.nt=r.n_tools;return f(o)})}
const SER={c1:{A:series('A',x=>x.steps),C:series('C',x=>x.steps)},c2:{A:series('A',x=>x.nd>=5?x.sd/x.nd:null),C:series('C',x=>x.nd>=5?x.sd/x.nd:null)}};
function chart(id,S,t){const cv=document.getElementById(id),dp=devicePixelRatio||1,w=cv.clientWidth,h=cv.clientHeight;
 if(cv.width!==w*dp){cv.width=w*dp;cv.height=h*dp}const g=cv.getContext('2d');g.setTransform(dp,0,0,dp,0,0);g.clearRect(0,0,w,h);
 const all=[...(S.A||[]),...(S.C||[])].filter(v=>v!=null);if(!all.length)return;let lo=Math.min(...all),hi=Math.max(...all);if(hi-lo<1e-6)hi=lo+1;
 const n=Math.max(S.A?S.A.length:0,S.C?S.C.length:0),L=40,Rr=6,Tt=6,B=16;const X=i=>L+(w-L-Rr)*i/Math.max(1,n-1),Y=v=>Tt+(h-Tt-B)*(1-(v-lo)/(hi-lo));
 g.strokeStyle='#e3e7ec';g.lineWidth=1;g.fillStyle='#666';g.font='10px system-ui';
 for(let k=0;k<=2;k++){const v=lo+(hi-lo)*k/2,y=Y(v);g.beginPath();g.moveTo(L,y);g.lineTo(w-Rr,y);g.stroke();g.fillText(fmt(v,0),2,y+3)}
 g.fillText('0분',L,h-3);g.fillText(Math.round(n/60)+'분',w-Rr-22,h-3);
 for(const [m,c] of [['A','#6b7785'],['C','#1f6feb']]){const s=S[m];if(!s)continue;g.strokeStyle=c;g.lineWidth=2;g.beginPath();let st=false;
  s.forEach((v,i)=>{if(v==null)return;if(!st){g.moveTo(X(i),Y(v));st=true}else g.lineTo(X(i),Y(v))});g.stroke()}
 g.strokeStyle='#e67e22';g.lineWidth=1.5;g.beginPath();g.moveTo(X(t),Tt);g.lineTo(X(t),h-B);g.stroke()}
(function(){const V=D.verify;if(!V)return;
 const K=[['delivery_avg_s','운반 평균 s',1],['delivery_p95_s','운반 p95 s',0],['hot_delivery_avg_s','핫 랏 s',1],['tool_wait_transport_h','장비 운반 대기 h',1],['steps_per_h','공정 스텝/h',0]];
 let h='<h3>저장된 검증 — 평균 ± 95% 신뢰구간 (realfab.verify)</h3>'+
 '<div class="sub">짝비교의 *는 95% 신뢰구간이 0을 포함하지 않음을 뜻합니다.</div>';
 const modes=['A','S','B','C0','C'];
 const paired=[['delivery_avg_s','운반 평균','%'],['delivery_p95_s','운반 p95','%'],
  ['steps_per_h','공정 스텝/h','%'],['qtime_violations','Q-time 위반','건']];
 for(const [sc,r] of Object.entries(V)){
  h+=`<div class="sub" style="margin-top:4px"><b>${scenarioLabel(sc)}</b></div><table><tr><th>지표</th><th>A</th><th>S</th><th>B</th><th>C0</th><th class="cC">C</th></tr>`;
  for(const [k,n,d] of K)h+=`<tr><td>${n}</td>`+modes.map(v=>{const x=r[v]?.[k];return `<td${v==='C'?' class="cC"':''}>${x?fmt(x[0],d)+(x[1]==null?' <span class="sub">CI 없음</span>':'<span class="sub">±'+fmt(x[1],d)+'</span>'):'-'}</td>`}).join('')+'</tr>';
  h+='</table><table><tr><th>짝비교</th><th>C vs A</th><th>C vs S</th></tr>';
  for(const [k,n,u] of paired){
   const cells=['A','S'].map(v=>{
    const x=r.pairs[v]?.[k];if(!x)return '<td>-</td>';
    const [m,ci,significant,count]=x;
    return `<td>${signed(m,1)}${ci==null?'':' ± '+fmt(ci,1)}${u}${significant?'*':''} <span class="sub">(n=${count})</span></td>`;
   });
   h+=`<tr><td>${n}</td>${cells.join('')}</tr>`;
  }
  h+='</table>';
 }
 document.getElementById('long').innerHTML=h})();
(function(){if(D.verify)return;const Lr=D.long;if(!Lr)return;
 const K=[['delivery_avg_s','운반 평균 s',1,true],['delivery_p95_s','운반 p95 s',0,true],['hot_delivery_avg_s','핫 랏 s',1,true],
  ['tool_wait_transport_h','장비 운반 대기 h',1,true],['steps_per_h','공정 스텝/h',0,false]];
 let h='<h3>저장된 비교 — 평균 (realfab.compare)</h3><div class="sub">실행 조건 미기록</div>';
 for(const sc in Lr){const a=Lr[sc].A,c=Lr[sc].C;if(!a||!c)continue;h+=`<div class="sub" style="margin-top:4px"><b>${scenarioLabel(sc)}</b></div><table>`;
  for(const [k,n,d,lb] of K)h+=`<tr><td>${n}</td><td class="cA">${fmt(a[k],d)}</td><td class="cC">${fmt(c[k],d)}</td><td>${pct(a[k],c[k],lb)}</td></tr>`;h+='</table>'}
 document.getElementById('long').innerHTML=h})();
let kpiLast=-1;
const kpiPanel=document.getElementById('kpi');
kpiPanel.addEventListener('toggle',()=>{kpiLast=-1;updKpi(t)});
function updKpi(t){if(!kpiPanel.matches(':popover-open'))return;const s=Math.floor(t);if(s===kpiLast)return;kpiLast=s;rows(t);chart('ch1',SER.c1,t);chart('ch2',SER.c2,t)}
function loop(now){const dt=Math.max(0,Math.min(0.5,(now-last)/1000));last=now;if(playing){t+=dt*+document.getElementById('spd').value;if(t>=run.frames.length-1.01)t=0;T.value=t}
 place(t);updKpi(t);renderer.render(scene,cam);requestAnimationFrame(loop)}requestAnimationFrame(loop);
</script></body></html>
"""

if __name__ == "__main__":
    main()
