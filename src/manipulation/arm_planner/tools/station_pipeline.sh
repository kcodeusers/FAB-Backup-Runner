#!/bin/bash
# 정차 위치 하나: 관찰 자세 찾기 -> 계획 되는지 확인 -> 격자 9개 (x · y ±20 mm, yaw 0) 만들기. CPU 만 씀
# bash tools/station_pipeline.sh runs/stations/tool_EOX10.pkl
set -u
IN=$1; B=${IN%.pkl}
python3 tools/obs_pose_search.py "$IN" --out ${B}_cands.json --top 6 > ${B}_search.log 2>&1
python3 tools/obs_pose_verify.py "$IN" ${B}_cands.json --out ${B}_obs.json --procs 12 > ${B}_verify.log 2>&1
python3 tools/template_grid.py "$IN" --out ${B}_grid.pkl --procs 12 --obs-q ${B}_obs.json --grid-mm=-20,0,20 --grid-yaw 0 --seeds 1 > ${B}_grid.log 2>&1
echo "$(basename $B): $(grep '^=>' ${B}_verify.log | tr '\n' ' ') | $(tail -1 ${B}_grid.log)"
