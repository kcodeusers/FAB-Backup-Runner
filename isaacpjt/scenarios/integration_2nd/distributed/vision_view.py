#!/usr/bin/env python3
"""AI 노트북 화면: 비전(YOLO)이 방금 본 사진과 인식 결과를 로봇별로 보여 줌 (2026-12-17).

비전 서버(vision_server.py)가 작업폴더/<로봇>/view_latest.jpg · view_latest.json 을 새로 쓸 때마다 화면이 바뀜.
브라우저로 보므로 같은 망의 다른 컴퓨터에서도 http://이 노트북 주소:8095/ 로 볼 수 있음.

    python3 distributed/vision_view.py 작업폴더 [--port 8095] [--no-open] [--depth amr_01 amr_02 ...]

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


def start_depth(robots):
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
    for r in robots:
        for side in ("front", "rear"):
            node.create_subscription(Image, f"/{r}/camera_{side}/depth/image_raw", keep(f"{r}/{side}"), qos_profile_sensor_data)
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()
    print(f"[비전 화면] 깊이 카메라 {len(robots) * 2}대 구독: {' '.join(robots)}", flush=True)


PAGE = """<!doctype html><html lang="ko"><head><meta charset="utf-8"><title>AI 비전 결과</title><style>
body{margin:0;background:#0b1220;color:#e2e8f0;font-family:sans-serif}
h1{font-size:18px;margin:10px 14px}#g{display:grid;grid-template-columns:repeat(auto-fit,minmax(420px,1fr));gap:10px;padding:0 10px 10px}
.c{background:#111a2e;border:1px solid #24324f;border-radius:8px;overflow:hidden}.c.new{border-color:#22d3ee}
.h{display:flex;justify-content:space-between;padding:6px 10px;font-size:15px}.t{padding:6px 10px;font-size:13px;color:#94a3b8;min-height:34px}
img{width:100%;display:block;background:#000;aspect-ratio:16/9;object-fit:contain}.ok{color:#34d399}.no{color:#f87171}
#d{display:grid;grid-template-columns:repeat(auto-fit,minmax(300px,1fr));gap:10px;padding:0 10px 10px}
</style></head><body><h1>AI 비전 결과 (손목 카메라 · YOLO)</h1><div id="g"></div>
<h1 id="dh" hidden>주행용 깊이 카메라 (가까움 붉은색 ~ 멂 푸른색)</h1><div id="d"></div><script>
const dg=document.getElementById('d');
async function dtick(){try{const r=await (await fetch('/depth')).json();document.getElementById('dh').hidden=!Object.keys(r).length;
for(const [k,age] of Object.entries(r)){const id='d_'+k.replace('/','_');let c=document.getElementById(id);
if(!c){c=document.createElement('div');c.id=id;c.className='c';c.innerHTML='<div class="h"><b>'+k.replace('/',' ')+'</b><span></span></div><img>';dg.append(c)}
c.querySelector('span').innerHTML=age===null?'<span class="no">안 들어옴</span>':age<3?'<span class="ok">수신 중</span>':'<span class="no">'+Math.round(age)+'초 전</span>';
if(age!==null&&age<3)c.querySelector('img').src='/depth/'+k+'?'+Date.now()}}catch(e){}
setTimeout(dtick,500)}dtick();
const g=document.getElementById('g'),seen={};
async function tick(){try{const r=await (await fetch('/info')).json();
for(const [a,i] of Object.entries(r)){let c=document.getElementById(a);
if(!c){c=document.createElement('div');c.id=a;c.className='c';c.innerHTML='<div class="h"><b>'+a+'</b><span></span></div><img><div class="t"></div>';g.append(c)}
if(!i){c.querySelector('.t').textContent='아직 찍은 사진 없음';continue}
const age=Math.max(0,Math.round(Date.now()/1000-i.wall));
c.querySelector('span').innerHTML=(i.ok?'<span class="ok">인식</span>':'<span class="no">실패</span>')+' · '+i.ms+' ms · '+age+'초 전';
c.querySelector('.t').textContent=(i.label?i.label+' · ':'')+i.method+' · '+i.note;
c.classList.toggle('new',age<5);
if(seen[a]!==i.id){seen[a]=i.id;c.querySelector('img').src='/img/'+a+'?'+encodeURIComponent(i.id)}}}catch(e){}
setTimeout(tick,500)}tick()</script></body></html>"""


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("work")
    ap.add_argument("--port", type=int, default=8095)
    ap.add_argument("--no-open", action="store_true")
    ap.add_argument("--depth", nargs="*", default=[], help="깊이 카메라를 볼 로봇 (주행 이름 amr_01 ...)")
    a = ap.parse_args()
    depth_keys = [f"{r}/{s_}" for r in a.depth for s_ in ("front", "rear")]
    if a.depth:
        try:
            start_depth(a.depth)
        except Exception as e:
            print(f"[비전 화면] 깊이 카메라를 못 붙임 (ROS 환경 확인): {e!r}", flush=True)
    W = Path(a.work).resolve()

    def robots():
        names = sorted(p.name for p in W.iterdir() if p.is_dir() and p.name.startswith("amr_")) if W.is_dir() else []
        return names + (["vision"] if (W / "view_latest.json").exists() else [])      # 로봇별 폴더 없이 한 폴더를 같이 쓰는 실행

    def folder(name):
        return W if name == "vision" else W / name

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
                        out[r] = json.loads((folder(r) / "view_latest.json").read_text())
                    except (OSError, ValueError):
                        out[r] = None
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
                    return self.send(200, "image/jpeg", (folder(path[5:]) / "view_latest.jpg").read_bytes())
                except OSError:
                    pass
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
