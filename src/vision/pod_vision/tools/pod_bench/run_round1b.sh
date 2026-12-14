#!/bin/bash
# 1차 뒷부분: run_round1.sh 가 끝나면 RF-DETR 6회(배치 4x4) 학습 + 보고서 다시 + 닫힌 고리에 RF-DETR 이어 붙이기
#            그동안 CPU 로 2차 조합(combo.py) 같이 돌림
cd ~/workspace/semi_fab
for p in "$@"; do while kill -0 $p 2>/dev/null; do sleep 30; done; done
echo "[R1b] $(date +%T) 시작"
( nice -n 5 .venv_vision/bin/python tools/pod_bench/combo.py --data data/pod_robot --out runs/bench_v2 \
      --kp two_stage_yolo,yolo11s_pose,keypoint_rcnn > runs/bench_v2/combo.out 2>&1; echo "[R1b] $(date +%T) combo exit $?" ) &
CB=$!
timeout 12000 .venv_vision/bin/python tools/pod_bench/bench.py --data data/pod_robot --out runs/bench_v2 \
    --yolo-model yolo11s-pose.pt --rfdetr-epochs 6 rfdetr report >> runs_bench_v2.out 2>&1
echo "[R1b] $(date +%T) bench exit $?"
grep -E "=====|\[ERROR\]" runs/bench_v2/bench.log | tail -6 | cut -c1-200
S=runs/loop_v2/srv; rm -f $S/stop
.venv_vision/bin/python tools/pod_bench/vision_server.py --weights runs/bench_v2 --dir $S > runs/loop_v2/server_b.log 2>&1 &
SV=$!
sleep 5
timeout 6000 ~/isaacsim/python.sh isaac/vision_loop_main.py --dir $S --methods rfdetr_keypoint --trials 15 --out runs/loop_v2 >> runs/loop_v2.out 2>&1
echo "[R1b] $(date +%T) loop exit $?"
touch $S/stop; sleep 3; kill $SV 2>/dev/null
wait $CB
grep "\[VL\] 요약" runs/loop_v2.out | tail -1 | cut -c1-3000
