#!/bin/bash
# run_round1b 가 끝나면: 속도 비교(고친 판) -> 닫힌 고리 C4(F:yolo11s_pose) -> H2 시연 영상 1회
cd ~/workspace/semi_fab
for p in "$@"; do while kill -0 $p 2>/dev/null; do sleep 30; done; done
echo "[R2] $(date +%T) 속도"
timeout 4000 .venv_vision/bin/python tools/pod_bench/speed.py --data data/pod_robot --out runs/bench_v2 --n 400 > runs/bench_v2/speed.out 2>&1
echo "[R2] $(date +%T) speed exit $?"; tail -10 runs/bench_v2/speed.out
S=runs/loop_v2/srv; rm -f $S/stop
.venv_vision/bin/python tools/pod_bench/vision_server.py --weights runs/bench_v2 --dir $S > runs/loop_v2/server_c.log 2>&1 &
SV=$!
sleep 5
timeout 4000 ~/isaacsim/python.sh isaac/vision_loop_main.py --dir $S --methods F:yolo11s_pose --trials 15 --out runs/loop_v2 >> runs/loop_v2.out 2>&1
echo "[R2] $(date +%T) loop C4 exit $?"
mkdir -p runs/loop_demo
timeout 2000 ~/isaacsim/python.sh isaac/vision_loop_main.py --dir $S --methods H2:yolo11s_pose --trials 1 --out runs/loop_demo \
    --record runs/loop_demo/frames > runs/loop_demo.out 2>&1
echo "[R2] $(date +%T) demo exit $?"
touch $S/stop; sleep 3; kill $SV 2>/dev/null
grep "\[VL\] 요약" runs/loop_v2.out | tail -1 | cut -c1-3000
