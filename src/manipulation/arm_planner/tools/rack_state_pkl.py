"""랙 아래층 칸용 계획 입력: 위층이 찬 상태에서 S2, 그다음 S1 에 넣기 (적재 순서 S4 -> S3 -> S2 -> S1)

    python3 tools/rack_state_pkl.py stocker tool_EOX10 ...     # {이름}_S3s4_tb.pkl -> {이름}_S2s43_tb.pkl · {이름}_S1s432_tb.pkl

    2026-12-14: 계획기 묶음 비교 버그(allclose atol 1e-6)를 고친 뒤 포트 -> S2 · S1 이 바로 계획됨 (다시 잡기 · 랙 높이 변경 불필요)
"""
import pickle
import sys
from pathlib import Path

import numpy as np

D0 = Path(__file__).resolve().parents[1] / "runs/stations"
STATES = (("S2s43", "RACK_S2", ("S4", "S3")), ("S1s432", "RACK_S1", ("S4", "S3", "S2")))

for st in sys.argv[1:]:
    for suf, dst, loaded in STATES:
        D = pickle.load(open(D0 / f"{st}_S3s4_tb.pkl", "rb"))
        for k in loaded:
            s = D["slots"][f"RACK_{k}"]
            D["foups"][f"LOADED_{k}"] = (np.array(s[0], float).copy(), float(s[1]))
        D["dst"] = dst
        pickle.dump(D, open(D0 / f"{st}_{suf}_tb.pkl", "wb"))
        print(st, suf, dst, sorted(k for k in D["foups"] if k.startswith("LOADED")))
