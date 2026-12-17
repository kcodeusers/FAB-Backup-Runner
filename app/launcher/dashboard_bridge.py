"""Route the public dashboard address to Next.js, the launcher and FastAPI."""
from base64 import b64decode
from binascii import Error as Base64Error
from contextlib import closing
from hmac import compare_digest
from http.client import HTTPConnection, HTTPException
from http.server import BaseHTTPRequestHandler
import json
import os
from urllib.parse import urlsplit, urlunsplit


FASTAPI_PAGES = {"/docs", "/docs/oauth2-redirect", "/redoc", "/openapi.json"}
PAGE_ALIASES = {"/v2-2d.html": "/v2-2d", "/classic.html": "/classic"}
HOP_HEADERS = {
    "connection", "keep-alive", "proxy-authenticate", "proxy-authorization",
    "te", "trailer", "transfer-encoding", "upgrade",
}


class DashboardBridge(BaseHTTPRequestHandler):
    def __init__(self, *args, frontend_port, launcher, poses, **kwargs):
        self.frontend_port = frontend_port
        self.launcher = launcher
        self.poses = poses
        super().__init__(*args, **kwargs)

    def do_GET(self):
        self.serve_dashboard()

    def do_HEAD(self):
        self.serve_dashboard()

    def serve_dashboard(self):
        url = urlsplit(self.path)
        if url.path == "/telemetry/poses":
            self.reply_json(200, self.poses.snapshot())
        elif url.path in {"/launcher/status", "/config"}:
            status = self.launcher.status()
            self.reply_json(200, status if url.path == "/launcher/status" else status["config"])
        elif self.is_api(url.path) or url.path in FASTAPI_PAGES:
            self.relay_api(self.path)
        else:
            page = PAGE_ALIASES.get(url.path, url.path)
            if page.rstrip("/") == "/classic" and not self.require_operator():
                return
            target = urlunsplit(("", "", page, url.query, ""))
            with closing(HTTPConnection("127.0.0.1", self.frontend_port, timeout=10)) as connection:
                self.relay(target, connection, "Next.js 관제 화면 서버에 연결할 수 없습니다.")

    def do_POST(self):
        path = urlsplit(self.path).path
        if path in {"/launcher/start", "/launcher/stop"}:
            self.run_control(path.rsplit("/", 1)[-1])
        else:
            self.relay_if_api()

    def relay_if_api(self):
        if self.is_api(urlsplit(self.path).path):
            self.relay_api(self.path)
        else:
            self.reply_json(404, {"detail": "없는 주소입니다."})

    do_PUT = do_PATCH = do_DELETE = do_OPTIONS = relay_if_api

    @staticmethod
    def is_api(path):
        return path == "/api" or path.startswith("/api/")

    def run_control(self, operation):
        if not self.require_operator():
            return
        if self.headers.get_content_type() != "application/json":
            self.reply_json(415, {"detail": "JSON으로 관제 요청을 보내세요."})
            return
        try:
            length = self.body_length()
            if not 0 < length <= 4096:
                raise ValueError
            options = json.loads(self.rfile.read(length))
        except ValueError:
            options = None
        if not isinstance(options, dict):
            self.reply_json(400, {"detail": "올바른 관제 설정을 보내세요."})
            return
        if operation == "start":
            amrs = options.get("amrs", 4)
            capacity = options.get("capacity", 1)
            gui = options.get("gui", True)
            if (type(amrs) is not int or not 1 <= amrs <= 4 or
                    type(capacity) is not int or not 1 <= capacity <= 4 or type(gui) is not bool):
                self.reply_json(400, {"detail": "로봇 대수와 적재 수량은 1~4로 설정하세요."})
                return
            options = {"amrs": amrs, "capacity": capacity, "gui": gui}
        if self.launcher.request(operation, options):
            self.reply_json(202, self.launcher.status())
        else:
            self.reply_json(409, {"detail": "이전 운전 요청을 처리하는 중입니다."})

    def require_operator(self):
        password = os.getenv("FAB_OPERATOR_PASSWORD")
        if password is None or self.operator_matches(password):
            return True
        self.reply_json(401, {"detail": "관제 운영자 인증이 필요합니다."},
                        {"WWW-Authenticate": 'Basic realm="FabFlow"'})
        return False

    def operator_matches(self, password):
        scheme, _, token = self.headers.get("Authorization", "").partition(" ")
        if scheme.lower() != "basic":
            return False
        try:
            credentials = b64decode(token, validate=True)
        except (Base64Error, ValueError):
            return False
        return compare_digest(credentials, f"operator:{password}".encode())

    def body_length(self):
        if "Transfer-Encoding" in self.headers:
            raise ValueError
        length = int(self.headers.get("Content-Length", 0))
        if length < 0:
            raise ValueError
        return length

    def relay_api(self, path):
        with self.launcher.api_connection() as connection:
            self.relay(path, connection, "관제 API에 연결할 수 없습니다.")

    def relay(self, path, connection, unavailable):
        try:
            length = self.body_length()
        except ValueError:
            self.reply_json(400, {"detail": "올바른 요청 길이를 보내세요."})
            return
        excluded = HOP_HEADERS | {name.strip().lower() for name in self.headers.get("Connection", "").split(",")}
        request_headers = {name: value for name, value in self.headers.items() if name.lower() not in excluded}
        try:
            connection.connect()
            data = self.rfile.read(length) if length else None
            connection.request(self.command, path, body=data, headers=request_headers)
            response = connection.getresponse()
        except (OSError, HTTPException):
            self.reply_json(503, {"detail": unavailable})
            return
        with response:
            excluded = HOP_HEADERS | {"date", "server"} | {
                name.strip().lower() for name in response.getheader("Connection", "").split(",")
            }
            # Chunked upstream responses are decoded by HTTPConnection and closed at EOF here.
            if response.chunked:
                excluded.add("content-length")
            self.send_response(response.status)
            for name, value in response.getheaders():
                if name.lower() not in excluded:
                    self.send_header(name, value)
            try:
                self.end_headers()
                if self.command != "HEAD" and response.status not in {204, 304}:
                    while chunk := response.read1(65536):
                        self.wfile.write(chunk)
            except (OSError, HTTPException):
                self.close_connection = True

    def reply_json(self, status, value, headers=None):
        data = json.dumps(value, ensure_ascii=False).encode()
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        for name, value in (headers or {}).items():
            self.send_header(name, value)
        self.end_headers()
        if self.command != "HEAD":
            self.wfile.write(data)

    def log_message(self, *args):
        pass
