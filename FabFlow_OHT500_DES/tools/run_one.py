"""1회 실행 = 1프로세스 (run_sens.sh 가 사용). 결과를 jsonl 한 줄로 덧붙인다.
verify --set 은 n_amr 등 모드 정의 키를 막으므로, 민감도용으로 RealConfig 에 직접 넣는다.
사용: PYTHONHASHSEED=0 DES_SET="n_amr=10" python3 tools/run_one.py base C 10 60 out.jsonl"""
import json, os, sys
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from realfab.compare import SCENARIOS
from realfab.fab import RealConfig, RealFabSim
from realfab.verify import VARIANTS, _set
scen, var, seed, minutes, out = sys.argv[1], sys.argv[2], int(sys.argv[3]), float(sys.argv[4]), sys.argv[5]
kv = [x for x in os.environ.get("DES_SET", "").split() if x]
cfg = _set(RealConfig(seed=seed, duration=minutes * 60, **VARIANTS[var], **SCENARIOS[scen]), kv)
k = RealFabSim(cfg).run()
with open(out, "a") as f:
    f.write(json.dumps({"scen": scen, "var": var, "seed": seed, "set": kv, "k": k}, allow_nan=True) + "\n")
