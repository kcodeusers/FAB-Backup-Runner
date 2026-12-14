"""관제(FAB_FLEET=1) 2대 동시 배차 시험 도구: 로컬 시험용 API 를 띄우고 Pod 를 등록한 뒤 두 AMR 에 동시에 운반을 낸다.

  python3 integ/tools/fleet_demo.py secrets OUT/secrets.json        시험용 운영자 암호 · bridge 토큰 만들기 (저장소 밖에 둘 것)
  python3 integ/tools/fleet_demo.py api OUT/secrets.json OUT/fleet.sqlite3 [--port 8010]   관제 API 띄우기 (foreground)
  python3 integ/tools/fleet_demo.py trips OUT/secrets.json [--port 8010] --trip amr_1:P1:s1:Slot_4:tool1:LP0:S4 --trip amr_2:...
  python3 integ/tools/fleet_demo.py watch OUT/secrets.json [--port 8010]    장치 단계 · Pod 위치를 5 s 마다 출력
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
    ap.add_argument("cmd", choices=["secrets", "api", "trips", "watch"])
    ap.add_argument("secrets_file", type=Path)
    ap.add_argument("db", nargs="?", type=Path)
    ap.add_argument("--port", type=int, default=8010)
    ap.add_argument("--amrs", default="amr_1,amr_2")
    ap.add_argument("--trip", action="append", default=[])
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
        env = dict(os.environ, FAB_FLEET="1", FAB_AMRS=",".join(sec["tokens"]), FAB_DB=str(a.db),
                   FAB_OPERATOR_PASSWORD=sec["operator"], FAB_BRIDGE_TOKENS=json.dumps(sec["tokens"]))
        return subprocess.call(["uv", "run", "uvicorn", "app.main:app", "--host", "127.0.0.1", "--port", str(a.port)],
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
    last = None
    while True:
        st = call(a.port, sec, "GET", "/control/overview")
        line = json.dumps({n: (d.get("phase"), d.get("online"), d.get("docked_at")) for n, d in st.get("devices", {}).items()}, ensure_ascii=False) \
            + " pods " + json.dumps(st.get("pod_slots", {}), ensure_ascii=False)
        if line != last:
            print(time.strftime("%H:%M:%S"), line, flush=True)
            last = line
        time.sleep(5)


if __name__ == "__main__":
    sys.exit(main())
