"""Manage the existing dual-site FastAPI process and Isaac run configuration."""
from contextlib import closing
from http.client import HTTPConnection, HTTPException
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import time
from threading import Event, Lock, Thread


class ApiConnection(HTTPConnection):
    def __init__(self, socket_path: Path, timeout: float):
        super().__init__("localhost", timeout=timeout)
        self.socket_path = socket_path

    def connect(self):
        sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        try:
            sock.settimeout(self.timeout)
            sock.connect(str(self.socket_path))
        except OSError:
            sock.close()
            raise
        self.sock = sock


class ControlLauncher:
    def __init__(self, repo: Path, state_dir: Path, api_socket: Path):
        self.repo = repo
        self.state_dir = state_dir
        self.api_socket = api_socket
        self.config_file = state_dir / "run_config.json"
        self.config = {"run_id": "", "state": "stop", "amrs": 4, "capacity": 1, "gui": True, "parked": 0, "workers": 0}
        self.process = None
        self.operation = None
        self.worker = None
        self.lock = Lock()
        self.closing = Event()
        self.restart_after = 0.0
        self._write_config()

    def api_connection(self, timeout=5):
        return closing(ApiConnection(self.api_socket, timeout))

    def status(self):
        with self.lock:
            if not self.operation and self.process and self.process.poll() is not None:
                self._mark_stopped(error="관제 프로세스가 종료되었습니다. 실행 로그를 확인하세요.")
                self._stop_process()
            return {"config": dict(self.config), "operation": self.operation}

    def request(self, operation, options):
        with self.lock:
            if self.closing.is_set() or self.operation:
                return False
            self.operation = operation
            self.worker = Thread(target=self._run, args=(operation, options))
            self.worker.start()
            return True

    def close(self):
        self.closing.set()
        with self.lock:
            worker = self.worker
        if worker:
            worker.join()
        try:
            self._write_config(state="stop", run_id="")
        finally:
            self._stop_process()

    def _write_config(self, **changes):
        updated = self.config | changes
        if updated.get("error") is None:
            updated.pop("error", None)
        temp = self.config_file.with_suffix(".tmp")
        temp.write_text(json.dumps(updated, ensure_ascii=False) + "\n")
        temp.replace(self.config_file)
        self.config = updated

    def _run(self, operation, options):
        try:
            if operation == "start":
                self._start(**options)
            else:
                with self.lock:
                    self._mark_stopped()
                self._stop_process()
        except (OSError, RuntimeError, ValueError) as error:
            self._stop_process()
            with self.lock:
                self._write_config(state="stop", run_id="", error=str(error))
        finally:
            with self.lock:
                self.operation = None

    def _mark_stopped(self, error=None):
        if self.config["state"] == "run":
            settle = float(os.getenv("FAB_LAUNCHER_SETTLE_S", "25"))
            self.restart_after = time.monotonic() + settle
        self._write_config(state="stop", run_id="", error=error)

    def _start(self, amrs, capacity, gui, parked=0, workers=0):
        with self.lock:
            self._mark_stopped()
        self._stop_process()
        if self.closing.wait(max(0, self.restart_after - time.monotonic())):
            return

        db_dir = self.state_dir / "db"
        log_dir = self.state_dir / "log"
        db_dir.mkdir(exist_ok=True)
        log_dir.mkdir(exist_ok=True)
        run_id = time.strftime("%m%d_%H%M%S")
        if (db_dir / f"{run_id}.sqlite3").exists() or (log_dir / f"api_{run_id}.log").exists():
            run_id = f"{run_id}_{time.time_ns() % 1_000_000_000:09d}"
        env = dict(os.environ, FAB_AMR_CAPACITY=str(capacity), FAB_API_SOCKET=str(self.api_socket),
                   FAB_LOAD_BACKEND_ENV="1", FAB_DB=str(db_dir / f"{run_id}.sqlite3"))
        env["PATH"] = f"{Path.home()}/fab_control/bin:{env.get('PATH', '')}"
        # MongoDB 도 SQLite 처럼 [시작]마다 빈 상태로 시작 (이전 운전 재고를 이어 쓰려면 런처를 FAB_MONGO_FRESH=0 으로 켬)
        env.setdefault("FAB_MONGO_FRESH", "1")
        log_path = log_dir / f"api_{run_id}.log"
        command = [
            "uv", "run", "--project", str(self.repo / "app" / "backend"), "--with", "PyYAML",
            "--with", "numpy==2.5.4", "python", "-B", "run/dual_trial.py", "api", "--amrs", str(amrs), "--full-site",
        ]
        with log_path.open("w") as log:
            self.process = subprocess.Popen(
                command,
                cwd=self.repo, env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
            )
        deadline = time.monotonic() + 60
        while time.monotonic() < deadline and not self.closing.is_set():
            if self.process.poll() is not None:
                break
            if self._api_ready():
                with self.lock:
                    self._write_config(state="run", run_id=run_id, amrs=amrs, capacity=capacity, gui=gui, parked=parked, workers=workers)
                return
            self.closing.wait(0.5)
        if not self.closing.is_set():
            raise RuntimeError(f"관제 서버를 시작할 수 없습니다. 실행 로그를 확인하세요. ({log_path.name})")

    def _api_ready(self):
        try:
            with self.api_connection(timeout=1) as connection:
                connection.request("GET", "/api/control/overview")
                with connection.getresponse() as response:
                    return response.status == 200 or (
                        response.status == 401 and response.getheader("WWW-Authenticate", "").startswith("Basic")
                    )
        except (OSError, HTTPException):
            return False

    def _stop_process(self):
        process = self.process
        if not process:
            return
        try:
            os.killpg(process.pid, signal.SIGTERM)
            process.wait(timeout=8)
        except ProcessLookupError:
            process.wait()
        except subprocess.TimeoutExpired:
            try:
                os.killpg(process.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            process.wait()
        finally:
            self.process = None
            self.api_socket.unlink(missing_ok=True)
