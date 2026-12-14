"""Isaac 연속 운반 시험 클라이언트: 실행기(--obstacles workers)에 끊김 없이 운반 명령을 보내고 지표를 쌓는다.

    # 터미널 1 (저장소 루트) — 회피 주행 + 작업자 2명·카트·트레이
    ~/isaacsim/python.sh src/dispatch/isaac_control/isaac_amr_executor.py --robots 2 --avoid fusion --obstacles workers --seed 1
    # 터미널 2
    source /opt/ros/jazzy/setup.bash && cd src/dispatch
    python3 -m isaac_control.continuous_test --minutes 25 --log /tmp/cont_isaac.jsonl

배정 규칙은 시뮬(sim/continuous.py)과 같다 (isaac_control/continuous_jobs.py): 스토커 최대 적재 → 장비 배달·회수 → 스토커.
싣기·내리기는 팔 없이 시간만 기다린다(6 s + FOUP 당 5 s, 실행기 시간). MOVE 에 payload_kg 를 실어 보낸다.
지표: 운반 수, 운반 시간 평균/최악, 운반당 멈춤·급정지·양보, AMR 최소 간격, 충돌·접촉(실행기 안전 감시), 멈춤 감시.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from isaac_control.avoid_test import gap  # noqa: E402
from isaac_control.continuous_jobs import Dispatcher  # noqa: E402
from isaac_control.practice_map import PracticeMap  # noqa: E402
from isaac_control.protocol import CANCEL, DONE, FAILED, TOPIC_CMD, TOPIC_STATUS, Command  # noqa: E402

TRIP_TIMEOUT = 300.0
STALL_S = 30.0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--minutes", type=float, default=25.0, help="실행기 시간 기준")
    ap.add_argument("--seed", type=int, default=1, help="배정 난수 시드")
    ap.add_argument("--log", help="운반·사건 기록 JSONL")
    a = ap.parse_args()

    import rclpy
    from std_msgs.msg import String
    rclpy.init()
    node = rclpy.create_node("fab_continuous_test")
    pub = node.create_publisher(String, TOPIC_CMD, 10)
    last: dict[str, dict] = {}
    finished: dict[str, str] = {}          # cmd_id → DONE/FAILED

    def on_status(msg):
        s = json.loads(msg.data)
        last[s["robot"]] = s
        if s.get("cmd_id") and s["state"] in (DONE, FAILED):
            finished[s["cmd_id"]] = s["state"]

    node.create_subscription(String, TOPIC_STATUS, on_status, 50)
    w0 = time.time()
    while time.time() - w0 < 10 and len(last) < 2:
        rclpy.spin_once(node, timeout_sec=0.1)
    if len(last) < 2:
        sys.exit("실행기 상태가 안 들어옴: 터미널 1 에서 isaac_amr_executor.py --robots 2 --avoid fusion --obstacles workers 를 먼저 켜세요")
    if not all((s.get("nav") or {}).get("safety") is not None for s in last.values()):
        print("주의: 상태에 nav.safety 가 없음 → 실행기가 --avoid off 이거나 옛 버전 (충돌 지표 없음)")

    pm = PracticeMap()
    names = sorted(last)
    stops = {s: pm.pose(s) for s in list(pm.stops) + ["home", "charger"]}
    start_at = {}
    for n in names:
        for s, q in stops.items():
            if math.dist((last[n]["x"], last[n]["y"]), q[:2]) < 0.3:
                start_at[n] = s
    disp = Dispatcher(names, stops, gap, a.seed, start_at)
    logf = open(a.log, "w") if a.log else None

    def log(rec):
        if logf:
            logf.write(json.dumps(rec, ensure_ascii=False) + "\n")
            logf.flush()

    t_start = last[names[0]]["t"]
    ready = {n: t_start + 1.0 + 2.0 * k for k, n in enumerate(names)}
    trip, trips = {}, []
    min_gap, stalls, seq = 9.0, 0, 0
    T_END = t_start + a.minutes * 60.0
    last_print = 0.0

    def now():
        return max(s["t"] for s in last.values())

    while now() < T_END and rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.05)
        t = now()
        if all(n in last for n in names[:2]) and len(names) >= 2:
            min_gap = min(min_gap, gap(last[names[0]], last[names[1]]))
        for n in names:
            st = last[n]
            nv = st.get("nav") or {}
            if n in trip:
                tr = trip[n]
                res = finished.pop(tr["cid"], None)
                timeout = t - tr["t0"] > TRIP_TIMEOUT
                if res or timeout:
                    ok = res == DONE
                    if timeout and not res:
                        pub.publish(String(data=Command(f"cancel{seq}", n, CANCEL).to_json()))
                        seq += 1
                    b = tr["nav0"]
                    rec = {"robot": n, "stop": tr["stop"], "kind": tr["kind"], "kg": tr["kg"], "ok": ok,
                           "s": round(t - tr["t0"], 1), "dist": round(nv.get("dist", 0) - b.get("dist", 0), 2),
                           "stops": nv.get("stops", 0) - b.get("stops", 0),
                           "stop_s": round(nv.get("stop_s", 0) - b.get("stop_s", 0), 1),
                           "estop_ev": nv.get("estop_ev", 0) - b.get("estop_ev", 0),
                           "yield_s": round(nv.get("yield_s", 0) - b.get("yield_s", 0), 1)}
                    trips.append(rec)
                    log({"t": round(t, 1), "trip": rec})
                    del trip[n]
                    if ok:
                        wsec, note = disp.arrive(n)
                        ready[n] = t + wsec
                        print(f"[{t - t_start:7.1f}] {n} → {rec['stop']} {rec['s']} s 멈춤 {rec['stops']} 급정지 {rec['estop_ev']} | {note}",
                              flush=True)
                    else:
                        disp.abort(n)
                        ready[n] = t + 2.0
                        print(f"[{t - t_start:7.1f}] [시간초과/실패] {n} → {rec['stop']} ({st['x']:.2f},{st['y']:.2f}) {nv.get('state')}",
                              flush=True)
                    continue
                d = math.dist((st["x"], st["y"]), stops[tr["stop"]][:2])
                if d < tr["best"] - 0.3:
                    tr["best"], tr["best_t"] = d, t
                elif t - tr["best_t"] > STALL_S:
                    stalls += 1
                    tr["best_t"] = t
                    msg = (f"[멈춤감시] {n} → {tr['stop']} 30 s 진전 없음 ({st['x']:.2f},{st['y']:.2f},{st['yaw']:.0f}) "
                           f"{nv.get('state')} 양보 {nv.get('yield_to')}")
                    print(f"[{t - t_start:7.1f}] {msg}", flush=True)
                    log({"t": round(t, 1), "event": msg})
                continue
            if t < ready[n]:
                continue
            task = disp.next_task(n, (st["x"], st["y"], st["yaw"]))
            if task is None:
                ready[n] = t + 2.0
                continue
            s, kind = task
            if kind == "LOAD_HERE":
                wsec, note = disp.arrive(n)
                ready[n] = t + wsec
                print(f"[{t - t_start:7.1f}] {n} {s} {note}", flush=True)
                continue
            cid = f"cont{seq}_{n[-2:]}"
            seq += 1
            kg = disp.agents[n].payload_kg
            pub.publish(String(data=Command(cid, n, "MOVE", stop=s, payload_kg=kg).to_json()))
            trip[n] = {"cid": cid, "t0": t, "stop": s, "kind": kind, "kg": kg, "nav0": dict(nv),
                       "best": math.dist((st["x"], st["y"]), stops[s][:2]), "best_t": t}
        if time.time() - last_print > 60:
            last_print = time.time()
            ok = [r for r in trips if r["ok"]]
            saf = (last[names[0]].get("nav") or {}).get("safety", {})
            print(f"--- {(t - t_start) / 60:.1f}분: 운반 {len(ok)} 실패 {len(trips) - len(ok)} AMR 최소 간격 {min_gap:.2f} m "
                  f"충돌 {saf.get('collisions')} 접촉 {saf.get('contacts')} 멈춤감시 {stalls}", flush=True)

    ok = [r for r in trips if r["ok"]]
    n = max(len(ok), 1)
    s = [r["s"] for r in ok]
    saf = (last[names[0]].get("nav") or {}).get("safety", {})
    summ = {"분": round((now() - t_start) / 60, 1), "운반": len(ok), "실패": len(trips) - len(ok),
            "운반시간 평균": round(sum(s) / n, 1), "최악": max(s, default=0),
            "평균속도": round(sum(r["dist"] for r in ok) / max(sum(s), 1e-6), 3),
            "멈춤/운반": round(sum(r["stops"] for r in ok) / n, 2), "멈춤s/운반": round(sum(r["stop_s"] for r in ok) / n, 1),
            "급정지/운반": round(sum(r["estop_ev"] for r in ok) / n, 2), "양보s/운반": round(sum(r["yield_s"] for r in ok) / n, 1),
            "AMR최소간격(상태 5Hz)": round(min_gap, 2), "실행기 안전감시": saf, "멈춤감시": stalls}
    print("요약", json.dumps(summ, ensure_ascii=False))
    log({"summary": summ})
    for n in names:                                # 끝나면 진행 중 명령 취소
        pub.publish(String(data=Command(f"cancel_end_{n[-2:]}", n, CANCEL).to_json()))
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
