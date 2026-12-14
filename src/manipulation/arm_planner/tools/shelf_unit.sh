#!/bin/bash
# 정차 입력 하나(이름 = pkl 줄기, 예 shelf_N0_C1_S3s4_tb): 관찰 자세(계획의 넣기 시작) -> 격자 1점. 결과 한 줄 출력
cd ~/workspace/semi_fab/runs/stations
n=$1
export FAB_GRIP_S=1
python3 ../../tools/obs_from_plan.py ${n}.pkl > ${n}_obsplan.log 2>&1
python3 ../../tools/template_grid.py ${n}.pkl --out ${n}_grid.tmp --procs 1 --obs-q ${n}_obs.json --grid-mm=0 --grid-yaw 0 --seeds 1 > ${n}_grid.log 2>&1
r=$(tail -1 ${n}_grid.log)
if [ $(stat -c %s ${n}_grid.tmp 2>/dev/null || echo 0) -gt 1000 ]; then mv ${n}_grid.tmp ${n}_grid.pkl; else rm -f ${n}_grid.tmp; fi
echo "$n | $(grep -v PLAN ${n}_obsplan.log | tail -1 | cut -c1-150) | $r"
