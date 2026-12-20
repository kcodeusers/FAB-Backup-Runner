#!/bin/bash
# 이어서 돌리기 가능한 민감도 러너 (끝난 판은 건너뜀)
# 사용: tools/run_sens.sh <out.jsonl> <시나리오,..> <모드,..> "<DES_SET 값들>"   (환경변수 JOBS=동시 실행 수, 기본 코어 수)
cd "$(dirname "$0")/.."; out=$1; export DES_SET="$4"; touch "$out"
python3 - "$out" "$2" "$3" <<'PY' | xargs -P "${JOBS:-$(nproc)}" -n 3 sh -c 'PYTHONHASHSEED=0 python3 tools/run_one.py $0 $1 $2 60 '"$out"
import json, sys
out, sc, vs = sys.argv[1], sys.argv[2].split(","), sys.argv[3].split(",")
done = {(d["scen"], d["var"], d["seed"]) for d in map(json.loads, open(out))}
for s in sc:
    for seed in range(10, 18):
        for v in vs:
            if (s, v, seed) not in done: print(s, v, seed)
PY
