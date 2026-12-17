#!/usr/bin/env python3
"""관제 운전 설정 화면 (관제 노트북에서 실행).  http://127.0.0.1:8001

화면에서 로봇 대수 · 로봇당 Pod 수를 정하고 [시작]을 누르면
  1) 이 노트북의 관제 서버(8000)를 그 설정으로 다시 켜고
  2) 설정을 run_config.json 에 적음 -> Isaac 노트북의 대기 프로그램(tools/demo_agent.sh)이 읽고 같은 설정으로 Isaac 을 켬
아래쪽에는 관제 화면(8000)이 그대로 들어옵니다. 표준 라이브러리만 씀.

    python3 관제_런처.py            (끄기 Ctrl+C. 관제 서버도 같이 꺼짐)
"""
import json
import os
import signal
import subprocess
import urllib.error
import time
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

HERE = Path(__file__).resolve().parent
# 저장소 위치: FAB_REPO > 이 파일 옆의 FAB-Backup-Runner 폴더 > 이 파일이 저장소 안(app/launcher)에 있으면 그 저장소
REPO = Path(os.environ.get("FAB_REPO") or next((p for p in (HERE / "FAB-Backup-Runner", HERE.parents[1])
                                               if (p / "app/backend").is_dir()), HERE / "FAB-Backup-Runner"))
CONFIG = HERE / "run_config.json"
FRONT = REPO / "app/frontend"
PORT = int(os.environ.get("FAB_LAUNCHER_PORT", "8001"))
state = {"proc": None, "cfg": {"run_id": "", "state": "stop", "amrs": 4, "capacity": 1, "gui": True}}

PAGE = """<!doctype html><html lang="ko"><meta charset="utf-8"><title>FabFlow 운전 설정</title>
<style>
body{margin:0;font-family:system-ui,sans-serif;background:#f4f5f7;color:#1c2330}
#bar{display:flex;flex-wrap:wrap;gap:14px;align-items:center;padding:10px 16px;background:#fff;border-bottom:1px solid #d5d9e0}
#bar b{font-size:15px}label{font-size:13px}select,button{font-size:14px;padding:5px 10px}
button{border:1px solid #2b5fd9;background:#2b5fd9;color:#fff;border-radius:6px;cursor:pointer}
button.stop{background:#fff;color:#b3261e;border-color:#b3261e}button:disabled{opacity:.5;cursor:default}
#bar2{display:flex;flex-wrap:wrap;gap:10px;align-items:center;padding:7px 16px;background:#eef2fb;border-bottom:1px solid #d5d9e0;font-size:13px}
#bar2 label{margin-right:2px}#bst{color:#4a5568}
#st{font-size:13px;color:#4a5568}.ok{color:#1a7f37}.wait{color:#b26a00}
iframe{border:0;width:100%;height:calc(100vh - 150px);background:#fff}
#log{font:12px ui-monospace,monospace;white-space:pre-wrap;background:#10151f;color:#d6e2ff;margin:0;padding:6px 16px;max-height:92px;overflow:auto}
</style>
<div id="bar"><b>운전 설정</b>
<label>로봇 대수 <select id="amrs"><option>1<option>2<option>3<option selected>4</select></label>
<label>로봇당 Pod <select id="cap"><option selected>1<option>2<option>3<option>4</select></label>
<label><input type="checkbox" id="gui" checked> Isaac 화면 띄우기</label>
<button id="go">시작</button><button id="stop" class="stop">정지</button><span id="st">확인 중</span></div>
<div id="bar2"><b>Pod 한꺼번에 추가</b>
<span id="shelves"></span>
<label>선반마다 <select id="per"><option selected>1<option>2<option>3<option>4</select>개</label>
<button id="bulk">한꺼번에 추가</button><span id="bst"></span></div>
<pre id="log"></pre>
<iframe id="ui"></iframe>
<script>
const $=id=>document.getElementById(id);let shown="";
async function post(path,body){$("go").disabled=$("stop").disabled=true;
  try{await fetch(path,{method:"POST",headers:{"Content-Type":"application/json"},body:JSON.stringify(body||{})})}finally{$("go").disabled=$("stop").disabled=false}poll()}
$("go").onclick=()=>post("/start",{amrs:+$("amrs").value,capacity:+$("cap").value,gui:$("gui").checked});
$("stop").onclick=()=>post("/stop");
$("shelves").innerHTML=[1,2,3,4,5,6,7,8].map(i=>`<label><input type="checkbox" class="sh" value="s${i}" ${i<=4?"checked":""}> s${i}</label>`).join(" ");
$("bulk").onclick=async()=>{const shelves=[...document.querySelectorAll(".sh:checked")].map(x=>x.value);
  if(!shelves.length){$("bst").textContent="선반을 고르세요";return}
  $("bulk").disabled=true;try{await fetch("/bulk",{method:"POST",headers:{"Content-Type":"application/json"},body:JSON.stringify({shelves,per:+$("per").value})})}finally{setTimeout(()=>$("bulk").disabled=false,1500)}};
async function poll(){try{const s=await (await fetch("/status")).json();const c=s.config;
  if(c.error){$("st").innerHTML='<span class="wait">'+c.error+'</span>';return}
  let t=c.state==="run"?`설정: 로봇 ${c.amrs}대 · 로봇당 Pod ${c.capacity}개 — `:"정지 상태 — ";
  t+=s.api?'<span class="ok">관제 켜짐</span>':'<span class="wait">관제 꺼짐</span>';
  if(s.api)t+=s.isaac?' · <span class="ok">Isaac 연결됨</span>':' · <span class="wait">Isaac 연결 대기 (Isaac 노트북이 켜는 중, 1~2분)</span>';
  if(s.api&&s.devices)t+=` · 로봇 ${s.devices}대 등록`;
  $("st").innerHTML=t;$("bst").textContent=s.bulk||"";$("log").textContent=(s.log||[]).join("\\n");$("log").scrollTop=1e9;
  const want=s.api?c.run_id:"";if(want!==shown){shown=want;$("ui").src=want?`http://${location.hostname}:8000/?r=${want}`:"about:blank"}
}catch(e){$("st").textContent="런처 응답 없음"}}
setInterval(poll,2000);poll();
</script></html>"""


def api_state():
    try:
        with urllib.request.urlopen("http://127.0.0.1:8000/api/control/overview", timeout=1.5) as r:
            d = json.load(r)
        return True, bool(d.get("isaac_online")), len(d.get("devices", {}))
    except Exception:  # noqa: BLE001
        return False, False, 0


def stop_api():
    proc = state["proc"]
    if proc and proc.poll() is None:
        try:
            os.killpg(proc.pid, signal.SIGTERM)
            proc.wait(timeout=8)
        except Exception:  # noqa: BLE001
            try:
                os.killpg(proc.pid, signal.SIGKILL)
            except Exception:  # noqa: BLE001
                pass
    state["proc"] = None


def write_cfg(**change):
    state["cfg"].update(change)
    tmp = CONFIG.with_suffix(".tmp")
    tmp.write_text(json.dumps(state["cfg"]))
    tmp.replace(CONFIG)


def start(amrs, capacity, gui):
    amrs, capacity = max(1, min(4, int(amrs))), max(1, min(4, int(capacity)))
    was_running = state["cfg"].get("state") == "run"
    write_cfg(state="stop", run_id="")            # Isaac 쪽이 먼저 내려가게
    stop_api()
    if was_running:
        # 이전 Isaac 이 꺼지기 전에 새 관제가 켜지면, 이전 Isaac 이 새 관제에 먼저 붙어 '장면 주인'이 되고
        # 새 Isaac 은 409 로 막힘 (12-17 01:04). Isaac 노트북이 정리할 시간을 줌
        state["bulk"] = "이전 Isaac 정리 대기 (25초)"
        time.sleep(float(os.environ.get("FAB_LAUNCHER_SETTLE_S", "25")))
        state["bulk"] = ""
    for _ in range(16):                            # 방금 끈 관제가 포트를 놓을 때까지 잠깐 기다림
        if not api_state()[0]:
            break
        time.sleep(0.5)
    if api_state()[0]:                             # 런처가 켜지 않은 관제가 8000 을 쓰는 중
        write_cfg(error="8000 포트를 다른 관제가 쓰는 중입니다. 관제_끄기.sh 로 끄고 다시 시작하세요.")
        return
    state["cfg"].pop("error", None)
    run_id = time.strftime("%m%d_%H%M%S")
    (HERE / "db").mkdir(exist_ok=True)
    (HERE / "log").mkdir(exist_ok=True)
    env = dict(os.environ, FAB_AMR_CAPACITY=str(capacity), FAB_API_HOST="0.0.0.0",
               FAB_DB=str(HERE / "db" / f"{run_id}.sqlite3"),
               PATH=f"{Path.home()}/fab_control/bin:{os.environ.get('PATH', '')}")
    state["logfile"] = HERE / "log" / f"api_{run_id}.log"
    state["proc"] = subprocess.Popen(
        ["python3", "-B", "run/dual_trial.py", "api", "--amrs", str(amrs), "--full-site"], cwd=REPO, env=env,
        stdout=open(state["logfile"], "w"), stderr=subprocess.STDOUT, start_new_session=True)
    for _ in range(40):                            # 관제가 응답할 때까지 (처음엔 모듈을 받느라 오래 걸릴 수 있음)
        time.sleep(0.5)
        if api_state()[0] or state["proc"].poll() is not None:
            break
    write_cfg(state="run", run_id=run_id, amrs=amrs, capacity=capacity, gui=bool(gui))


API = "http://127.0.0.1:8000"
import threading as _th
START_LOCK = _th.Lock()
SLOTS = ("Slot_4", "Slot_5", "Slot_6", "Slot_0", "Slot_1", "Slot_2")     # Slot_4 가 지금까지 실행으로 확인한 칸


def call(path, body=None, method="GET"):
    req = urllib.request.Request(API + path, json.dumps(body).encode() if body is not None else None,
                                 {"Content-Type": "application/json"}, method=method)
    with urllib.request.urlopen(req, timeout=5) as r:
        return json.load(r)


def bulk(shelves, per):
    """고른 선반마다 per 개씩 Pod 을 추가합니다. 배차가 먼저 시작되면 그 선반은 편집이 막히므로, 추가하는 동안만 라인을 보류합니다."""
    say = lambda text: state.__setitem__("bulk", text)
    try:
        view = call("/api/control/overview")
        if not view.get("stock_edit_online"):
            return say("Isaac 이 아직 연결되지 않았습니다 (연결 뒤 다시)")
        was_paused = view.get("paused", False)
        used = set(view.get("pods", {}))
        todo = [(shelf, k) for k in range(per) for shelf in shelves]
        call("/api/control/line-paused", {"active": True}, "PUT")
        done, failed, number = 0, [], 1
        try:
            for shelf, _ in todo:
                view = call("/api/control/overview")
                free = (view["facility_status"].get(shelf) or {}).get("register_ports", [])
                port = next((slot for slot in SLOTS if slot in free), free[0] if free else None)
                if port is None:
                    failed.append(f"{shelf}: 빈 칸 없음")
                    continue
                while f"pod_{number:02d}" in used:
                    number += 1
                pod = f"pod_{number:02d}"
                used.add(pod)
                say(f"추가 중 {done + 1}/{len(todo)}: {pod} -> {shelf} {port}")
                try:
                    call("/api/control/fleet/stock-edits", {"action": "add", "pod": pod, "facility": shelf, "port": port}, "POST")
                except Exception as error:  # noqa: BLE001
                    failed.append(f"{shelf}: {getattr(error, 'reason', error)}")
                    continue
                for _ in range(40):                 # Isaac 이 Pod 을 만들고 확인할 때까지
                    time.sleep(0.5)
                    if pod in call("/api/control/overview").get("pods", {}):
                        done += 1
                        break
                else:
                    failed.append(f"{pod}: Isaac 확인을 못 받음")
        finally:
            if not was_paused:
                call("/api/control/line-paused", {"active": False}, "PUT")
        say(f"{done}개 추가됨" + (f", 실패 {len(failed)}: " + "; ".join(failed[:3]) if failed else ""))
    except Exception as error:  # noqa: BLE001
        say(f"추가 실패: {error}")


def tail_log():
    path = state.get("logfile")
    if not path or not Path(path).exists():
        return []
    lines = [x for x in Path(path).read_text(errors="replace").splitlines() if "[배차]" in x or "[여러 개 싣기]" in x]
    return lines[-6:]


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def send(self, body, kind="application/json", code=200):
        data = body if isinstance(body, bytes) else body.encode() if isinstance(body, str) else json.dumps(body, ensure_ascii=False).encode()
        self.send_response(code)
        self.send_header("Content-Type", kind if kind.startswith("image/") else kind + "; charset=utf-8")
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("Access-Control-Allow-Origin", "*")      # 관제(8000)에서 연 새 화면도 시작·정지를 부를 수 있게
        self.end_headers()
        self.wfile.write(data)

    def do_OPTIONS(self):
        self.send_response(204)
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header("Access-Control-Allow-Methods", "GET, POST, PUT, DELETE, OPTIONS")
        self.send_header("Access-Control-Allow-Headers", "Content-Type")
        self.end_headers()

    def proxy(self):
        """/api/... 를 이 노트북의 관제(8000)로 그대로 넘김 -> 새 화면을 8001 한 주소에서 쓸 수 있음 (관제가 꺼져 있어도 화면은 뜸)."""
        size = int(self.headers.get("Content-Length") or 0)
        req = urllib.request.Request(API + self.path, data=self.rfile.read(size) if size else None, method=self.command)
        if self.headers.get("Content-Type"):
            req.add_header("Content-Type", self.headers["Content-Type"])
        try:
            with urllib.request.urlopen(req, timeout=8) as r:
                self.send(r.read(), (r.headers.get("Content-Type") or "application/json").split(";")[0], r.status)
        except urllib.error.HTTPError as e:
            self.send(e.read(), (e.headers.get("Content-Type") or "application/json").split(";")[0], e.code)
        except Exception as e:
            self.send({"detail": f"관제 서버(8000)가 꺼져 있습니다: {type(e).__name__}"}, code=503)

    def static(self, name):
        f = FRONT / Path(name).name                              # 폴더 밖 경로 차단: 파일 이름만 씀
        kind = {".html": "text/html", ".css": "text/css", ".js": "application/javascript", ".png": "image/png"}.get(f.suffix)
        if kind is None or not f.is_file():
            return False
        self.send(f.read_bytes(), kind)
        return True

    do_PUT = do_DELETE = lambda self: self.proxy() if self.path.startswith("/api/") else self.send({"detail": "없는 주소"}, code=404)

    def do_GET(self):
        if self.path.startswith("/status"):
            api, isaac, devices = api_state()
            self.send({"config": state["cfg"], "api": api, "isaac": isaac, "devices": devices, "log": tail_log(), "bulk": state.get("bulk", "")})
        elif self.path.startswith("/config"):
            self.send(state["cfg"])
        elif self.path.startswith("/api/"):
            self.proxy()
        elif self.path.startswith("/classic"):
            self.send(PAGE, "text/html")                         # 예전 운전 설정 화면
        else:
            name = self.path.split("?")[0].strip("/") or "v2.html"   # 첫 화면 = 새 관제 화면(v2). 없으면 예전 화면
            if not self.static(name):
                self.send(PAGE, "text/html")

    def do_POST(self):
        if self.path.startswith("/api/"):
            return self.proxy()
        size = int(self.headers.get("Content-Length") or 0)
        try:
            body = json.loads(self.rfile.read(size) or b"{}")
        except ValueError:
            body = {}
        if self.path == "/start":
            # 시작은 20~45초 걸림 -> 따로 돌리고 바로 응답. 도는 중에 또 누르면 무시
            # (12-17 10:48: 시작을 두 번 눌러 두 번째가 첫 번째 관제를 '다른 관제'로 보고 정지 상태로 되돌림 -> Isaac 이 안 켜짐)
            import threading
            if START_LOCK.acquire(blocking=False):
                def job():
                    try:
                        start(body.get("amrs", 4), body.get("capacity", 1), body.get("gui", True))
                    finally:
                        state["bulk"] = ""
                        START_LOCK.release()
                state["bulk"] = "시작하는 중 (관제 켜는 중, 20초쯤)"
                threading.Thread(target=job, daemon=True).start()
        elif self.path == "/bulk":
            import threading
            shelves = [x for x in body.get("shelves", []) if isinstance(x, str)][:8]
            threading.Thread(target=bulk, args=(shelves, max(1, min(4, int(body.get("per", 1))))), daemon=True).start()
        elif self.path == "/stop":
            write_cfg(state="stop", run_id="")
            stop_api()
        self.send(state["cfg"])


def main():
    write_cfg()
    server = ThreadingHTTPServer(("0.0.0.0", PORT), Handler)
    print(f"운전 설정 화면: http://127.0.0.1:{PORT}  (끄기 Ctrl+C)", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        write_cfg(state="stop", run_id="")
        stop_api()


if __name__ == "__main__":
    main()
