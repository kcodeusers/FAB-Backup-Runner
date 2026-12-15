"""관제(FAB_FLEET=1) 2대 동시 배차 시험 도구: 로컬 시험용 API 를 띄우고 Pod 를 등록한 뒤 두 AMR 에 동시에 운반을 낸다.

  python3 integ/tools/fleet_demo.py secrets OUT/secrets.json        시험용 운영자 암호 · bridge 토큰 만들기 (저장소 밖에 둘 것)
  python3 integ/tools/fleet_demo.py api OUT/secrets.json OUT/fleet.sqlite3 [--port 8010]   관제 API 띄우기 (foreground)
  python3 integ/tools/fleet_demo.py trips OUT/secrets.json [--port 8010] --trip amr_1:P1:s1:Slot_4:tool1:LP0:S4 --trip amr_2:...
  python3 integ/tools/fleet_demo.py watch OUT/secrets.json [--port 8010]    장치 단계 · Pod 위치를 5 s 마다 출력
  python3 integ/tools/fleet_demo.py auto OUT/secrets.json --pod P1:s1:Slot_4 --pod P2:s7:Slot_4 --tools tool1,tool2,tool3,tool4 --minutes 70
      연속 운전: 노는 AMR 마다 운반을 냄 (먼저 스토커 Pod → 빈 장비, 그 뒤 장비 Pod → 다른 빈 장비).
      관제에는 Pod 를 장비에서 빼는 API 가 없어서 장비끼리 옮기며 계속 돌림
"""
import argparse
import base64
import json
import os
import secrets
import subprocess
import sys
import time
from pathlib import Path
from urllib.error import HTTPError
from urllib.request import Request, urlopen

BACKEND = Path(__file__).resolve().parents[4] / "app/backend"


def call(port, sec, method, path, body=None):
    auth = base64.b64encode(f"operator:{sec['operator']}".encode()).decode()
    req = Request(f"http://127.0.0.1:{port}/api{path}", json.dumps(body).encode() if body is not None else None,
                  {"Content-Type": "application/json", "Authorization": f"Basic {auth}"}, method=method)
    try:
        with urlopen(req, timeout=5) as r:
            return json.load(r)
    except HTTPError as e:
        return {"error": e.code, "detail": e.read().decode()[:300]}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=["secrets", "api", "trips", "watch", "auto"])
    ap.add_argument("secrets_file", type=Path)
    ap.add_argument("db", nargs="?", type=Path)
    ap.add_argument("--port", type=int, default=8010)
    ap.add_argument("--amrs", default="amr_1,amr_2")
    ap.add_argument("--trip", action="append", default=[])
    ap.add_argument("--pod", action="append", default=[])
    ap.add_argument("--tools", default="tool1,tool2,tool3,tool4")
    ap.add_argument("--minutes", type=float, default=60.0)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--pick", choices=["random", "far"], default="random",
                    help="far: 목록 순서(통로 위치)에서 가장 먼 장비로 → 두 대가 같은 통로를 마주 보고 지나감")
    a = ap.parse_args()
    if a.cmd == "secrets":
        amrs = a.amrs.split(",")
        sec = {"operator": secrets.token_urlsafe(24), "tokens": {n: secrets.token_urlsafe(24) for n in amrs}}
        a.secrets_file.write_text(json.dumps(sec))
        os.chmod(a.secrets_file, 0o600)
        (a.secrets_file.parent / "bridge_tokens.json").write_text(json.dumps(sec["tokens"]))
        os.chmod(a.secrets_file.parent / "bridge_tokens.json", 0o600)
        print("시험용 암호 · 토큰 만듦:", a.secrets_file)
        return 0
    sec = json.loads(a.secrets_file.read_text())
    if a.cmd == "api":
        env = dict(os.environ, FAB_FLEET="1", FAB_MAP_PROFILE="legacy", FAB_AUTO_DISPATCH="0",
                   FAB_AMRS=",".join(sec["tokens"]), FAB_DB=str(a.db),
                   FAB_OPERATOR_PASSWORD=sec["operator"], FAB_BRIDGE_TOKENS=json.dumps(sec["tokens"]))
        env.pop("FAB_STATIONS", None)
        env.pop("FAB_MIRROR_STATIONS", None)
        env.pop("FAB_TEAM_ROUTE", None)
        return subprocess.call(["uv", "run", "--with", "PyYAML", "uvicorn", "app.main:app", "--host", "127.0.0.1", "--port", str(a.port)],
                               cwd=BACKEND, env=env)
    if a.cmd == "trips":
        for t in a.trip:
            dev, pod, src, sport, dst, dport, slot = t.split(":")
            r = call(a.port, sec, "POST", "/control/fleet/pods", {"pod": pod, "facility": src, "port": sport})
            print("등록", pod, src, sport, r.get("error"), r.get("detail", ""))
        for t in a.trip:
            dev, pod, src, sport, dst, dport, slot = t.split(":")
            r = call(a.port, sec, "POST", "/control/fleet/trips", {"device": dev, "pod": pod, "destination": dst, "port": dport, "rack_slot": slot})
            print("운반", dev, pod, src, "→", dst, dport, slot, r.get("error"), r.get("detail", ""))
        return 0
    if a.cmd == "auto":
        return auto(a, sec)
    last = None
    while True:
        st = call(a.port, sec, "GET", "/control/overview")
        line = json.dumps({n: (d.get("phase"), d.get("online"), d.get("docked_at")) for n, d in st.get("devices", {}).items()}, ensure_ascii=False) \
            + " pods " + json.dumps(st.get("pod_slots", {}), ensure_ascii=False)
        if line != last:
            print(time.strftime("%H:%M:%S"), line, flush=True)
            last = line
        time.sleep(5)


def auto(a, sec):
    import random
    rng = random.Random(a.seed)
    for spec in a.pod:
        pod, fac, port = spec.split(":")
        r = call(a.port, sec, "POST", "/control/fleet/pods", {"pod": pod, "facility": fac, "port": port})
        print("등록", pod, fac, port, r.get("error"), r.get("detail", ""), flush=True)
    tools = a.tools.split(",")
    t_end = time.time() + 60 * a.minutes
    n_trips, last = 0, None
    while time.time() < t_end:
        st = call(a.port, sec, "GET", "/control/overview")
        if "devices" not in st:
            time.sleep(3)
            continue
        fs, slots = st["facility_status"], st["pod_slots"]
        busy_pods = {p for p, w in slots.items() if w["facility"] not in fs}       # AMR 위 · 확인 필요
        for dev, d in st["devices"].items():
            if not d.get("ready_for_trip"):
                continue
            def free(f):
                return fs[f]["reserved_by"] in (None, dev) and fs[f]["docked_by"] in (None, dev)
            cands = [(p, w) for p, w in slots.items() if p not in busy_pods and w["facility"] in fs and free(w["facility"])
                     and p in fs[w["facility"]]["pickup_pods"]]
            stock = [c for c in cands if fs[c[1]["facility"]]["kind"] == "stocker"]
            cands = stock or cands                                    # 스토커 먼저
            dests = [t for t in tools if not fs[t]["occupied"] and free(t)]
            rng.shuffle(cands)
            for pod, w in cands:
                ds = [t for t in dests if t != w["facility"]]
                if not ds:
                    continue
                if a.pick == "far" and w["facility"] in tools:
                    i0 = tools.index(w["facility"])
                    far = max(abs(tools.index(t) - i0) for t in ds)
                    dst = rng.choice([t for t in ds if abs(tools.index(t) - i0) == far])
                else:
                    dst = rng.choice(ds)
                r = call(a.port, sec, "POST", "/control/fleet/trips",
                         {"device": dev, "pod": pod, "destination": dst, "port": "LP0", "rack_slot": "S4"})
                ok = "error" not in r
                n_trips += ok
                if ok:                                          # 같은 돌기 안에서 다른 AMR 에 같은 Pod · 장비를 또 내지 않게
                    busy_pods.add(pod)
                    fs[dst]["reserved_by"] = fs[w["facility"]]["reserved_by"] = dev
                print(time.strftime("%H:%M:%S"), "운반" if ok else "거부", dev, pod, w["facility"], w["port"], "→", dst,
                      "" if ok else r.get("detail", ""), flush=True)
                break
        line = json.dumps({n: d.get("phase") for n, d in st["devices"].items()}) + " " + \
            json.dumps({p: w["facility"] for p, w in slots.items()}, ensure_ascii=False)
        if line != last:
            print(time.strftime("%H:%M:%S"), line, flush=True)
            last = line
        time.sleep(3)
    print("운반 요청", n_trips, flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
