"""원본 저장 결과(verify_real.json)와 수정본 결과를 원본 문서와 같은 방식(같은 시드 짝비교 t 95% CI)으로 표로 만든다."""
import json, math, statistics, sys
from scipy import stats
orig = json.load(open(sys.argv[1])); new = json.load(open(sys.argv[2]))
SC = [("base","평상시 (OHT 500대)"),("hynix_density","하이닉스 밀도 (OHT 374대)"),("breakdown","OHT 고장 4회 (각 5분)"),
      ("oht_fail","OHT 무작위 고장"),("rail_block","레일 30분 차단"),("exceptions","복합 예외"),("oht_250","OHT 부족 250대"),("oht_150","OHT 부족 150대")]
def seeds(R): return sorted(R["A"].keys(), key=int)
def mean(R,v,k): 
    xs=[R[v][s].get(k) for s in seeds(R)]; xs=[x for x in xs if x is not None and not (isinstance(x,float) and math.isnan(x))]
    return statistics.mean(xs) if xs else float("nan")
def pair(R,x,y,k,abs_=False):
    d=[]
    for s in seeds(R):
        a,b=R[x][s].get(k),R[y][s].get(k)
        if a is None or b is None or (isinstance(a,float) and math.isnan(a)) or (isinstance(b,float) and math.isnan(b)): continue
        if abs_: d.append(a-b)
        elif b: d.append(100*(a-b)/b)
    if len(d)<2: return float("nan"),float("nan"),len(d)
    m=statistics.mean(d); h=stats.t.ppf(0.975,len(d)-1)*statistics.stdev(d)/math.sqrt(len(d)); return m,h,len(d)
def fmt(m,h,u="%"):
    if math.isnan(m): return "—"
    return f"{m:+.1f}±{h:.1f}{u}{'*' if abs(m)>h else ''}"
def worst(R,v): return max(R[v][s]["delivery_p95_s"] for s in seeds(R))
out=[]
out.append("| 시나리오 | 운반 평균 A → C (원본 저장값) | 운반 평균 A → C (수정본) | p95 C vs A 원본 → 수정본 | C0 vs A 원본 → 수정본 | 생산량 C vs A 수정본 | AMR 건/h C 원본 → 수정본 |")
out.append("|---|---|---|---|---|---|---|")
for sc,name in SC:
    if sc not in new: continue
    O,N=orig[sc],new[sc]
    o=pair(O,"C","A","delivery_avg_s"); n=pair(N,"C","A","delivery_avg_s")
    out.append(f"| {name} | {mean(O,'A','delivery_avg_s'):.1f} → {mean(O,'C','delivery_avg_s'):.1f} ({fmt(o[0],o[1])}) | "
               f"{mean(N,'A','delivery_avg_s'):.1f} → {mean(N,'C','delivery_avg_s'):.1f} ({fmt(n[0],n[1])}) | "
               f"{fmt(*pair(O,'C','A','delivery_p95_s')[:2])} → {fmt(*pair(N,'C','A','delivery_p95_s')[:2])} | "
               f"{fmt(*pair(O,'C0','A','delivery_avg_s')[:2])} → {fmt(*pair(N,'C0','A','delivery_avg_s')[:2])} | "
               f"{fmt(*pair(N,'C','A','steps_per_h')[:2])} | {mean(O,'C','amr_moves'):.1f} → {mean(N,'C','amr_moves'):.1f} |")
out.append("")
KEYS=[("delivery_avg_s","운반 평균 (s)",False),("delivery_p95_s","운반 p95 (s)",False),("hot_delivery_avg_s","핫 랏 운반 평균 (s)",False),
      ("tool_wait_transport_h","장비가 운반 기다린 시간 (장비·h/h)",False),("steps_per_h","생산량 (공정 스텝/h)",False),("qtime_violations","Q-time 위반 (건)",True),
      ("oht_empty_travel_s","OHT 빈 차 이동 (s)",False),("oht_loaded_travel_s","OHT 실은 채 이동 (s)",False),("amr_moves","AMR 운반 (건/h)",None)]
PAIRS=[("C","A"),("C","S"),("C","B"),("C0","A")]
for sc,name in SC:
    if sc not in new: continue
    N=new[sc]; out.append(f"#### {name} — 수정본"); out.append("")
    out.append("| 지표 | A | S | B | C0 | C | "+" | ".join(f"{x} vs {y}" for x,y in PAIRS)+" |")
    out.append("|"+"---|"*(6+len(PAIRS)))
    for k,kn,ab in KEYS:
        row=f"| {kn} | "+" | ".join(f"{mean(N,v,k):.1f}" if k!="tool_wait_transport_h" else f"{mean(N,v,k):.2f}" for v in ["A","S","B","C0","C"])+" | "
        if ab is None: row+=" | ".join("" for _ in PAIRS)
        else: row+=" | ".join(fmt(*pair(N,x,y,k,ab)[:2],u=("건" if ab else "%")) for x,y in PAIRS)
        out.append(row+" |")
    out.append("| 최악 시드 p95 (s) | "+" | ".join(f"{worst(N,v):.0f}" for v in ["A","S","B","C0","C"])+" |"+" |"*len(PAIRS))
    out.append("")
print("\n".join(out))
