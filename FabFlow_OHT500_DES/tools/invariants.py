"""독립 불변식 검사: 매 OHT 스텝 뒤 차량 겹침·속도 제한·ZCU 단독 점유를 검사한다.
사용: cd <코드 폴더> && PYTHONHASHSEED=0 python3 invariants.py <scenario> <mode> <seed> <minutes>"""
import sys, os, json, collections
sys.path.insert(0, os.getcwd())
from realfab.compare import SCENARIOS
from realfab.fab import RealConfig, RealFabSim
from realfab.verify import VARIANTS
from realfab import oht as OH

scen, var, seed, minutes = sys.argv[1], sys.argv[2], int(sys.argv[3]), float(sys.argv[4])
viol = collections.Counter(); worst = collections.defaultdict(float); steps = [0]
orig_step = OH.OhtFleet.step
def step(self, now):
    orig_step(self, now)
    steps[0] += 1
    T = self.T
    by_e = collections.defaultdict(list)
    zone_in = collections.defaultdict(set)
    for o in self.v.values():
        by_e[o.e].append(o.s)
        lim = T.e_vmax[o.e]
        if o.v > lim + 0.05:
            # 곡선 진입 직후 감속 중일 수 있어 진입 엣지와 직전 최대를 구분하지 않고 그대로 센다
            viol["speed_over_edge_limit"] += 1; worst["speed_over_m_s"] = max(worst["speed_over_m_s"], o.v - lim)
        if o.v > T.vmax + 1e-6:
            viol["speed_over_vmax"] += 1
        z = self.edge_zone[o.e]
        if z >= 0:
            zone_in[z].add(o.id)
    for e, ss in by_e.items():
        ss.sort()
        for a, b in zip(ss, ss[1:]):
            gap = b - a
            if gap < self.L - 1e-3:
                viol["vehicle_overlap"] += 1; worst["overlap_m"] = max(worst["overlap_m"], self.L - gap)
            elif gap < self.L + self.gap0 - 1e-3:
                viol["gap_below_min"] += 1; worst["gap_short_m"] = max(worst["gap_short_m"], self.L + self.gap0 - gap)
    for z, ids in zone_in.items():
        if len(ids) > 1:
            viol["zcu_multi_occupancy"] += 1
OH.OhtFleet.step = step
cfg = RealConfig(seed=seed, duration=minutes * 60, **VARIANTS[var], **SCENARIOS[scen])
sim = RealFabSim(cfg)
n0 = len(sim.lots)
k = sim.run()
print(json.dumps({"scenario": scen, "mode": var, "seed": seed, "minutes": minutes, "oht_steps_checked": steps[0],
                  "violations": dict(viol), "worst": dict(worst), "lots_start": n0, "lots_end": len(sim.lots),
                  "delivery_avg_s": k["delivery_avg_s"], "moves_per_h": k["moves_per_h"]}, ensure_ascii=False))
