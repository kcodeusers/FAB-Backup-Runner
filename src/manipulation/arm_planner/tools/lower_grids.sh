#!/bin/bash
# 랙 아래층(S2 · S1) 격자: 스토커 + 장비 4곳 + s1 위층 4칸. 인자 = 한 번에 쓸 프로세스 수
cd ~/workspace/semi_fab/runs/stations
P=${1:-5}
one() { # 이름 관찰자세 접미사
  nice -n 10 python3 ../../tools/template_grid.py $1_$3_tb.pkl --out $1_$3_tb_grid.pkl --procs $P --obs-q $2 --grid-mm=-20,0,20 --grid-yaw 0 --seeds 1 > $1_$3_tb_grid.log 2>&1
  echo "$1 $3 $(tail -1 $1_$3_tb_grid.log)"
}
for st in stocker tool_EPR10 tool_EOX10 tool_DOX10 tool_LST10; do
  one $st ${st}_obs.json S2s43 & one $st ${st}_obs.json S1s432 & wait
done
export FAB_GRIP_S=1
for k in 0 1 2 3; do
  one shelf_N0_L1_$k shelf_N0_L1_${k}_obs_ins.json S2s43 & one shelf_N0_L1_$k shelf_N0_L1_${k}_obs_ins.json S1s432 & wait
done
echo "아래층 격자 끝 $(date +%H:%M)"
