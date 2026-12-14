#!/bin/bash
# shelf_unit.sh 재시도판: 넣기 앞 후보를 8개로 늘려 다시 계획하고, 그래도 관찰 자세가 없는 칸은 빼고 격자를 만든다. 결과 한 줄 출력
cd ~/workspace/semi_fab/runs/stations
n=$1
export FAB_GRIP_S=1 FAB_PLACE_PRE=8
python3 ../../tools/obs_from_plan.py ${n}.pkl > ${n}_obsplan.log 2>&1
slots=$(python3 -c "import json,sys;print(','.join(json.load(open('${n}_obs.json')).keys()))")
[ -z "$slots" ] && { echo "$n | 관찰 자세 없음"; exit 0; }
python3 ../../tools/template_grid.py ${n}.pkl --out ${n}_grid.tmp --procs 1 --obs-q ${n}_obs.json --slots $slots --grid-mm=0 --grid-yaw 0 --seeds 1 > ${n}_grid.log 2>&1
r=$(tail -1 ${n}_grid.log)
if [ $(stat -c %s ${n}_grid.tmp 2>/dev/null || echo 0) -gt 1000 ]; then mv ${n}_grid.tmp ${n}_grid.pkl; else rm -f ${n}_grid.tmp; fi
echo "$n | 칸 $slots | $r"
