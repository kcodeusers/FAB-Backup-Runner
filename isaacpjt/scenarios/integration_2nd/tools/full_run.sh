#!/bin/bash
# 독립 시험: tools/full_run.sh 이름 "환경변수들"
# 관제 운전: FAB_URL=http://관제주소:8000 tools/full_run.sh --control 이름 [--gui]
cd "$(dirname "$0")/.." || exit 1

if [[ ${1:-} == --control ]]; then
    if [[ -z ${2:-} || $2 == -* ]]; then
        printf '사용법: FAB_URL=http://관제주소:8000 bash tools/full_run.sh --control 실행이름 [--gui]\n' >&2
        exit 2
    fi
    : "${FAB_URL:?관제 주소를 FAB_URL에 지정하세요}"
    output="$PWD/runs/fleet/$2"
    shift 2
    command=(python3 -B ../../../run/dual_trial.py isaac --full-site --amrs 4
             --low-resource --with-bridges --output "$output")
    if [[ -n ${METHOD:-} ]]; then
        command+=(--method "$METHOD")
    fi
    if [[ -n ${WALL:-} ]]; then
        command=(timeout -s INT "$WALL" "${command[@]}")
    fi
    exec "${command[@]}" "$@"
fi

export FAB_COLOR=1 FAB_LAYOUT=dual FAB_SLOT_WEIGHTS=$PWD/runs/slot_color_v1/weights/yolo/weights/best.pt FAB_LIDAR=0
O=runs/fleet/$1; t0=$(date +%s); echo "$1 시작 $(date +%T)"
env $2 timeout -s INT ${WALL:-4200} python3 tools/run_fleet_trial.py --domain-id ${DOMAIN:-179} --output $O --fleet ${FLEET:-integration/fleet/four_cam.json} --weights runs/pod_color_v1 --slot-check ${METHOD:+--method $METHOD} > $O.log 2>&1
echo "끝 $(date +%T), 실제 $(( $(date +%s) - t0 )) s"
for f in $(find $O -name state.jsonl); do tail -1 $f | python3 -c "import json,sys; d=json.loads(sys.stdin.read()); print('  ', {k:d.get(k) for k in ('stamp','robot_id','state','station_id')})"; done
echo "  팔 작업: 성공 $(grep -h "결과 " $O/run/arm.log | grep -c "'ok': True\|'pick'\|'unload'") 줄, 실패 $(grep -h "FAULT\|실패\|Traceback" $O/run/arm.log | wc -l) 줄"
grep -h "결과 " $O/run/arm.log | grep -o "vision': 'AI -> ICP ([0-9.]* mm" | grep -o "[0-9.]* mm" | tr '\n' ' '; echo
grep -h "FAULT\|실패\|Traceback" $O/run/arm.log | head -4 | cut -c1-200
python3 - $O <<'P'
import json, sys
L = [json.loads(x) for x in open(sys.argv[1] + "/run/frames.jsonl")]
g = [r for r in L if r.get("seg")]
print(f"  전체: 실제 {len(g)} s, 시뮬 {L[-1]['sim']:.0f} s, 평균 배속 {L[-1]['sim'] / max(1, len(L)):.2f}")
for lo, hi in [(10, 60), (60, 110), (110, 150), (150, 200), (200, 280), (280, 400), (400, 600)]:
    q = [r for r in g if lo <= r["sim"] < hi]
    if len(q) < 5:
        continue
    fps = sum(r["fps"] for r in q) / len(q)
    print(f"  시뮬 {lo}~{hi}: 실제 {len(q)} s, 한 장 {1000 / fps:.1f} ms, 배속 {(hi - lo) / len(q) if q[-1]['sim'] > hi - 2 else sum(r['rtf'] for r in q) / len(q):.2f} |", ", ".join(f"{k} {sum(r['seg'].get(k, 0) for r in q) / len(q):.1f}" for k in sorted({k for r in q for k in r["seg"]})))
P
grep -h "fail" $O/run/executor.log $O/peers/*/run/executor.log 2>/dev/null | tail -3 | cut -c1-170
