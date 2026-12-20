"""OHT 픽업 ETA 정확도: 출발 시점 예측(pickup_eta - 출발) vs 실제(포트 도착 - 출발). 모드 C.
사용: cd <코드> && PYTHONHASHSEED=0 python3 eta_accuracy.py <scenario> <seed> <minutes>"""
import sys, os, json, statistics
sys.path.insert(0, os.getcwd())
from realfab.compare import SCENARIOS
from realfab.fab import RealConfig, RealFabSim
from realfab.verify import VARIANTS
from fbr_dispatch import dispatcher as D
scen, seed, minutes = sys.argv[1], int(sys.argv[2]), float(sys.argv[3])
starts, rec = {}, []
SIM = [None]
o_start, o_pick = D.Dispatcher.start, D.Dispatcher.picked_up
def start(self, job_id, now):
    j = self.pool.jobs[job_id]
    if j.vehicle and j.vehicle.startswith("oht") and j.pickup_eta is not None:
        starts[job_id] = (now, j.pickup_eta, j.vehicle)
    return o_start(self, job_id, now)
def picked(self, job_id, now):
    j = self.pool.jobs[job_id]
    s = starts.get(job_id)
    sim = SIM[0]
    if s and s[2] == j.vehicle and sim is not None and sim.t >= sim.cfg.warmup:
        st = sim.vstate.get(j.vehicle, {})
        arr = st.get("t_arr")
        if arr is not None and arr >= s[0]:
            rec.append((s[1] - s[0], arr - s[0]))
    return o_pick(self, job_id, now)
D.Dispatcher.start, D.Dispatcher.picked_up = start, picked
cfg = RealConfig(seed=seed, duration=minutes * 60, **VARIANTS["C"], **SCENARIOS[scen])
sim = RealFabSim(cfg); SIM[0] = sim
k = sim.run()
err = [p - a for p, a in rec]
act = [a for _, a in rec]
print(json.dumps({"scenario": scen, "seed": seed, "n": len(rec), "actual_mean_s": statistics.mean(act),
                  "pred_minus_actual_mean_s": statistics.mean(err), "mae_s": statistics.mean(abs(e) for e in err),
                  "under_pred_share": sum(e < -5 for e in err) / len(err), "over_pred_share": sum(e > 5 for e in err) / len(err),
                  "delivery_avg_s": k["delivery_avg_s"]}))
