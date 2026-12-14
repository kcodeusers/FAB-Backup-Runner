#!/bin/bash
# shelf_unit2.sh 와 같되 어깨(관절2)를 ±130° 로 제한해 후보 격자(<이름>_grid.j2.pkl)를 만든다. 설치는 따로 (Isaac 확인 뒤)
cd ~/workspace/semi_fab/runs/stations
n=$1
export FAB_GRIP_S=1 FAB_PLACE_PRE=8 FAB_J2_LIM=130
mkdir -p j2; cp ${n}.pkl j2/${n}.pkl; cd j2
python3 ../../../tools/obs_from_plan.py ${n}.pkl > ${n}_obsplan.log 2>&1
slots=$(python3 -c "import json;print(','.join(json.load(open('${n}_obs.json')).keys()))")
[ -z "$slots" ] && { echo "$n | 관찰 자세 없음 | $(tail -1 ${n}_obsplan.log | cut -c1-150)"; exit 0; }
python3 ../../../tools/template_grid.py ${n}.pkl --out ${n}_grid.pkl --procs 1 --obs-q ${n}_obs.json --slots $slots --grid-mm=0 --grid-yaw 0 --seeds 1 > ${n}_grid.log 2>&1
echo "$n | 칸 $slots | $(tail -1 ${n}_grid.log)"
