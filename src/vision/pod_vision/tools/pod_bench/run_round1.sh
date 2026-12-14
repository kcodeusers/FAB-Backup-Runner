#!/bin/bash
# 1차 끝까지 자동 연결 (정오 마감용으로 줄인 판, 2026-12-13)
#   지금 도는 v2 학습(YOLO11s · Keypoint R-CNN)은 그대로 두고, RF-DETR 이 시작되면 그 프로그램을 멈춤
#   -> RF-DETR 6회 + 투스테이지 + 하이브리드 + 보고서 -> 속도(FP16 · TensorRT) -> Isaac 닫힌 고리 8방법 x 15회
# 사용: bash tools/pod_bench/run_round1.sh 학습파이썬PID 학습timeoutPID
cd ~/workspace/semi_fab
PY=$1; TO=$2
LOG=runs/bench_v2/bench.log
while kill -0 $PY 2>/dev/null; do
    if grep -q "===== rfdetr 시작" $LOG; then
        echo "[R1] $(date +%T) RF-DETR 12회 시작 확인 -> 멈추고 6회로 다시"
        kill $TO $PY 2>/dev/null
        while kill -0 $PY 2>/dev/null; do sleep 2; done
        sleep 5
        rm -rf runs/bench_v2/weights/rfdetr
        break
    fi
    sleep 20
done
echo "[R1] $(date +%T) RF-DETR 6회 + 투스테이지 + 하이브리드 + 보고서"
timeout 20000 .venv_vision/bin/python tools/pod_bench/bench.py --data data/pod_robot --out runs/bench_v2 \
    --yolo-model yolo11s-pose.pt --yolo-epochs 120 --rcnn-epochs 20 --rfdetr-epochs 6 rfdetr two hybrid report >> runs_bench_v2.out 2>&1
echo "[R1] $(date +%T) bench exit $?"
grep -E "=====|\[ERROR\]|\[HYBRID\]" $LOG | tail -12 | cut -c1-200
echo "[R1] $(date +%T) 속도 비교"
timeout 5000 .venv_vision/bin/python tools/pod_bench/speed.py --data data/pod_robot --out runs/bench_v2 --n 400 > runs/bench_v2/speed.out 2>&1
echo "[R1] $(date +%T) speed exit $?"
tail -12 runs/bench_v2/speed.out
# ---- 닫힌 고리 방법 고르기: 정답 · 명목 + 키포인트 AI 상위 3 + 깊이 ICP + H2(1위 AI -> ICP) + H3(H2 와 ICP 교차) = 8 ----
M=$(.venv_vision/bin/python - <<'EOF'
import json
d = json.load(open("runs/bench_v2/report/결과.json"))["단독·하이브리드"]
kp = [n for n in ("yolo11s_pose", "two_stage_yolo", "keypoint_rcnn", "rfdetr_keypoint") if f"{n}|test" in d]
kp.sort(key=lambda n: -d[f"{n}|test"]["성공률(Phase0)"])
top = kp[:3]
print(",".join(["oracle", "fixed"] + top + ["depth_icp", f"H2:{top[0]}", f"H3:H2:{top[0]}|depth_icp"]))
EOF
)
echo "[R1] $(date +%T) 닫힌 고리 방법: $M"
S=runs/loop_v2/srv; mkdir -p $S; rm -f $S/stop $S/ready
.venv_vision/bin/python tools/pod_bench/vision_server.py --weights runs/bench_v2 --dir $S > runs/loop_v2/server.log 2>&1 &
SV=$!
sleep 5
timeout 20000 ~/isaacsim/python.sh isaac/vision_loop_main.py --dir $S --methods "$M" --trials 15 --out runs/loop_v2 > runs/loop_v2.out 2>&1
echo "[R1] $(date +%T) loop exit $?"
touch $S/stop; sleep 3; kill $SV 2>/dev/null
grep "\[VL\] 요약" runs/loop_v2.out | cut -c1-3000
