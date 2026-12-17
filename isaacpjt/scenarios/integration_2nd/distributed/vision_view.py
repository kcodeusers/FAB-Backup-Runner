#!/usr/bin/env python3
"""AI 노트북 화면: 비전(YOLO)이 방금 본 사진과 인식 결과를 로봇별로 보여 줌 (2026-12-17).

비전 서버(vision_server.py)가 작업폴더/<로봇>/view_latest.jpg · view_latest.json 을 새로 쓸 때마다 화면이 바뀜.
브라우저로 보므로 같은 망의 다른 컴퓨터에서도 http://이 노트북 주소:8095/ 로 볼 수 있음.

    python3 distributed/vision_view.py 작업폴더 [--port 8095] [--no-open] [--depth amr_01 amr_02 ...]

--live: 손목 카메라 실시간 장면(/fabflow/amr_N/wrist/live, Isaac 을 FAB_WRIST_LIVE=1 로 켰을 때)도 같이 보여 줌. 로봇 이름은 amr_1 ...
--depth: 주행용 깊이 카메라(로봇마다 앞 · 뒤, /amr_0N/camera_front|rear/depth/image_raw)도 같이 보여 줌. ROS 환경(도메인 · 통신 범위)이
잡힌 터미널에서 켜야 함. 가까울수록 붉게, 멀수록 푸르게 칠함 (0.2 ~ 6 m).
"""
import argparse
import json
import subprocess
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

LIVE = {}                        # "amr_1" -> (받은 시각, 정보 dict, JPEG 바이트)
DEPTH = {}                       # "amr_01/front" -> (받은 시각, 높이, 너비, 깊이 바이트)
DEPTH_LOCK = threading.Lock()


def depth_png(h, w, raw):
    """깊이(32FC1, m) -> 색 그림 PNG. 추가 설치 없이 numpy + zlib 만 씀"""
    import struct
    import zlib
    import numpy as np
    d = np.frombuffer(raw, np.float32, h * w).reshape(h, w)
    ok = np.isfinite(d) & (d > 0.05)
    t = np.clip((np.where(ok, d, 6.0) - 0.2) / 5.8, 0, 1)
    rgb = np.stack([255 * np.clip(1.5 - 3 * t, 0, 1), 255 * np.clip(1.5 - np.abs(3 * t - 1.5), 0, 1), 255 * np.clip(3 * t - 1.5, 0, 1)], -1)
    rgb[~ok] = 25
    rows = np.concatenate([np.zeros((h, 1), np.uint8), rgb.astype(np.uint8).reshape(h, w * 3)], 1).tobytes()

    def chunk(kind, data):
        return struct.pack(">I", len(data)) + kind + data + struct.pack(">I", zlib.crc32(kind + data) & 0xffffffff)
    return (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0))
            + chunk(b"IDAT", zlib.compress(rows, 1)) + chunk(b"IEND", b""))


def start_depth(robots, live=()):
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)      # 종료 신호를 ROS 가 가로채지 않게 (안 그러면 안 꺼짐)
    node = rclpy.create_node("fabflow_camera_view")

    def keep(key):
        def cb(m):
            if m.encoding == "32FC1":
                with DEPTH_LOCK:
                    DEPTH[key] = (time.time(), m.height, m.width, bytes(m.data))
        return cb
    from std_msgs.msg import String

    def keep_live(m):
        try:
            import base64
            d = json.loads(m.data)
            jpg = base64.b64decode(d.pop("jpg"))
            with DEPTH_LOCK:
                LIVE[d["amr"]] = (time.time(), d, jpg)
        except Exception:
            pass
    for r in live:
        node.create_subscription(String, f"/fabflow/{r}/wrist/live", keep_live, qos_profile_sensor_data)
    for r in robots:
        for side in ("front", "rear"):
            node.create_subscription(Image, f"/{r}/camera_{side}/depth/image_raw", keep(f"{r}/{side}"), qos_profile_sensor_data)
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()
    print(f"[비전 화면] 깊이 카메라 {len(robots) * 2}대 구독: {' '.join(robots)} / 손목 실시간 {len(live)}대", flush=True)


PAGE = """<!doctype html><html lang="ko"><head><meta charset="utf-8"><title>AI 비전 결과</title><style>
body{margin:0;background:#0b1220;color:#e2e8f0;font-family:sans-serif}
h1{font-size:18px;margin:10px 14px}#g{display:grid;grid-template-columns:repeat(auto-fit,minmax(420px,1fr));gap:10px;padding:0 10px 10px}
.c{background:#111a2e;border:1px solid #24324f;border-radius:8px;overflow:hidden}.c.new{border-color:#22d3ee}
.h{display:flex;justify-content:space-between;padding:6px 10px;font-size:15px}.t{padding:6px 10px;font-size:13px;color:#94a3b8;min-height:34px}
img{width:100%;display:block;background:#000;aspect-ratio:16/9;object-fit:contain}.ok{color:#34d399}.no{color:#f87171}
.two{display:grid;grid-template-columns:1fr 1fr;gap:2px}.cap{font-size:12px;color:#94a3b8;padding:3px 8px}.job{font-size:14px}
#g{grid-template-columns:repeat(auto-fit,minmax(640px,1fr))}
#d{display:grid;grid-template-columns:repeat(auto-fit,minmax(300px,1fr));gap:10px;padding:0 10px 10px}
</style></head><body><h1>손목 카메라 · 작업 · YOLO 인식</h1><div id="g"></div>
<h1 id="dh" hidden>주행용 깊이 카메라 (가까움 붉은색 ~ 멂 푸른색)</h1><div id="d"></div><script>
const dg=document.getElementById('d');
async function dtick(){try{const r=await (await fetch('/depth')).json();document.getElementById('dh').hidden=!Object.keys(r).length;
for(const [k,age] of Object.entries(r)){const id='d_'+k.replace('/','_');let c=document.getElementById(id);
if(!c){c=document.createElement('div');c.id=id;c.className='c';c.innerHTML='<div class="h"><b>'+k.replace('/',' ')+'</b><span></span></div><img>';dg.append(c)}
c.querySelector('span').innerHTML=age===null?'<span class="no">안 들어옴</span>':age<3?'<span class="ok">수신 중</span>':'<span class="no">'+Math.round(age)+'초 전</span>';
if(age!==null&&age<3)c.querySelector('img').src='/depth/'+k+'?'+Date.now()}}catch(e){}
setTimeout(dtick,500)}dtick();
const g=document.getElementById('g'),seen={};
const OP={load:'싣기',unload:'내리기',stow:'팔 접기',survey:'살피기',slotcheck:'빈 칸 확인'};
const ST={plan_move:'움직임 계획',wait_plan:'계획 대기',after_move:'자세 잡음',shoot:'사진 찍기',wait_vision:'인식 대기 (YOLO)',slot_shoot:'빈 칸 찍기',slot_wait:'빈 칸 인식 대기',survey_shoot:'살피며 찍기',play:'팔 동작 중'};
async function tick(){try{const r=await (await fetch('/info')).json();
for(const [a,v] of Object.entries(r)){let c=document.getElementById(a);
if(!c){c=document.createElement('div');c.id=a;c.className='c';
c.innerHTML='<div class="h"><b>'+a+'</b><span class="job"></span></div><div class="two"><div><div class="cap">실시간 (손목 카메라)</div><img class="lv"></div><div><div class="cap">인식 결과 (YOLO · 자세)</div><img class="rs"></div></div><div class="t"></div>';g.append(c)}
const l=v.live,i=v.result,job=c.querySelector('.job'),lv=c.querySelector('.lv');
if(l&&l.age<3){job.innerHTML='<span class="ok">'+(OP[l.op]||l.op||'작업')+'</span> · '+(ST[l.stage]||l.stage||'')+(l.pod?' · '+l.pod:'');lv.src='/live/'+a+'?'+l.t;lv.style.opacity=1}
else{job.textContent=l?'대기 (마지막 작업 '+Math.round(l.age)+'초 전)':'대기';lv.style.opacity=l?.35:1}
const t=c.querySelector('.t');
if(!i){t.textContent='아직 인식한 사진 없음';continue}
const age=Math.max(0,Math.round(Date.now()/1000-i.wall));
t.innerHTML=(i.ok?'<span class="ok">자세 확정</span>':'<span class="no">다시 찍기</span>')+' · '+(i.label?i.label+' · ':'')+i.note+' · '+i.ms+' ms · '+age+'초 전';
c.classList.toggle('new',age<5);
if(seen[a]!==i.id){seen[a]=i.id;c.querySelector('.rs').src='/img/'+a+'?'+encodeURIComponent(i.id)}}}catch(e){}
setTimeout(tick,200)}tick()</script></body></html>"""


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("work")
    ap.add_argument("--port", type=int, default=8095)
    ap.add_argument("--no-open", action="store_true")
    ap.add_argument("--depth", nargs="*", default=[], help="깊이 카메라를 볼 로봇 (주행 이름 amr_01 ...)")
    ap.add_argument("--live", nargs="*", default=[], help="손목 카메라 실시간 장면을 볼 로봇 (amr_1 ...)")
    a = ap.parse_args()
    depth_keys = [f"{r}/{s_}" for r in a.depth for s_ in ("front", "rear")]
    if a.depth or a.live:
        try:
            start_depth(a.depth, a.live)
        except Exception as e:
            print(f"[비전 화면] 깊이 카메라를 못 붙임 (ROS 환경 확인): {e!r}", flush=True)
    W = Path(a.work).resolve()

    def robots():
        names = sorted(p.name for p in W.iterdir() if p.is_dir() and p.name.startswith("amr_")) if W.is_dir() else []
        return sorted(set(names) | set(a.live))

    def find(name, ext):
        """로봇 이름의 최신 결과 파일: 어느 폴더에 왔든 요청 이름으로 나눠 둔 view_<로봇>.* 중 가장 새것, 없으면 그 로봇 폴더의 view_latest.*"""
        got = [p for p in W.glob(f"*/view_{name}.{ext}")] + [p for p in [W / f"view_{name}.{ext}"] if p.exists()]
        if not got and (W / name / f"view_latest.{ext}").exists():
            got = [W / name / f"view_latest.{ext}"]
        return max(got, key=lambda p: p.stat().st_mtime) if got else None

    class H(BaseHTTPRequestHandler):
        def log_message(self, *_):
            pass

        def send(self, code, kind, body):
            self.send_response(code)
            self.send_header("Content-Type", kind)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            path = self.path.split("?")[0]
            if path == "/":
                return self.send(200, "text/html; charset=utf-8", PAGE.encode())
            if path == "/info":
                out = {}
                for r in robots():
                    try:
                        out[r] = json.loads(find(r, "json").read_text())
                    except (OSError, ValueError, AttributeError):
                        out[r] = None
                now = time.time()
                with DEPTH_LOCK:
                    out = {r: {"result": v, "live": (dict(LIVE[r][1], age=round(now - LIVE[r][0], 1)) if r in LIVE else None)} for r, v in out.items()}
                return self.send(200, "application/json", json.dumps(out, ensure_ascii=False).encode())
            if path == "/depth":
                now = time.time()
                with DEPTH_LOCK:
                    out = {k: (round(now - DEPTH[k][0], 1) if k in DEPTH else None) for k in depth_keys}
                return self.send(200, "application/json", json.dumps(out).encode())
            if path.startswith("/depth/") and path[7:] in depth_keys:
                with DEPTH_LOCK:
                    got = DEPTH.get(path[7:])
                if got:
                    return self.send(200, "image/png", depth_png(*got[1:]))
            if path.startswith("/img/") and path[5:] in robots():
                try:
                    return self.send(200, "image/jpeg", find(path[5:], "jpg").read_bytes())
                except (OSError, AttributeError):
                    pass
            if path.startswith("/live/"):
                with DEPTH_LOCK:
                    got = LIVE.get(path[6:])
                if got:
                    return self.send(200, "image/jpeg", got[2])
            self.send(404, "text/plain", b"not found")

    srv = ThreadingHTTPServer(("0.0.0.0", a.port), H)
    print(f"[비전 화면] http://127.0.0.1:{a.port}/  (작업폴더 {W})", flush=True)
    if not a.no_open:
        threading.Thread(target=lambda: (time.sleep(1), subprocess.run(["xdg-open", f"http://127.0.0.1:{a.port}/"],
                         stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)), daemon=True).start()
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
