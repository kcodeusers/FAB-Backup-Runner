"""Run the regular Next.js production server on a private loopback port."""
from contextlib import contextmanager
from http.client import HTTPConnection, HTTPException
import os
from pathlib import Path
from queue import Empty, Queue
import re
import signal
import subprocess
import sys
from threading import Thread
import time


FRONTEND = Path(__file__).resolve().parents[1] / "frontend"
NEXT_CLI = FRONTEND / "node_modules" / "next" / "dist" / "bin" / "next"
LOCAL_URL = re.compile(r"Local:\s+http://127\.0\.0\.1:(\d+)")


def stop_process(process):
    if process.poll() is not None:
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


@contextmanager
def frontend_server():
    if not NEXT_CLI.is_file() or not (FRONTEND / ".next" / "BUILD_ID").is_file():
        raise RuntimeError("먼저 pnpm --dir app/frontend install --frozen-lockfile 및 build를 실행하세요.")

    ports = Queue()
    with subprocess.Popen(
        ["node", str(NEXT_CLI), "start", "--hostname", "127.0.0.1", "--port", "0"],
        cwd=FRONTEND, env=dict(os.environ, NEXT_TELEMETRY_DISABLED="1"),
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, start_new_session=True,
    ) as process:
        def read_output():
            for line in process.stdout:
                match = LOCAL_URL.search(line)
                if match:
                    ports.put(int(match[1]))
                elif "Network:" not in line:
                    print(line, end="", flush=True)
            ports.put(None)

        reader = Thread(target=read_output, daemon=True)
        reader.start()
        try:
            try:
                port = ports.get(timeout=15)
            except Empty:
                port = None
            if not port:
                raise RuntimeError("Next.js 내부 서버의 시작 주소를 확인할 수 없습니다.")
            deadline = time.monotonic() + 15
            while time.monotonic() < deadline and process.poll() is None:
                connection = HTTPConnection("127.0.0.1", port, timeout=1)
                try:
                    connection.request("HEAD", "/")
                    with connection.getresponse() as response:
                        if response.status == 200:
                            break
                except (OSError, HTTPException):
                    pass
                finally:
                    connection.close()
                time.sleep(0.1)
            else:
                raise RuntimeError("Next.js 관제 화면 서버가 응답하지 않습니다.")
            yield port
        finally:
            stop_process(process)
            reader.join(timeout=2)


def interrupt(_signum, _frame):
    raise KeyboardInterrupt


def main(command):
    # Allow the existing direct FastAPI entry point to keep its classic UI.
    previous_signal = signal.signal(signal.SIGTERM, interrupt)
    try:
        with frontend_server() as port:
            with subprocess.Popen(command, env=dict(os.environ, FAB_NEXT_PORT=str(port)),
                                  start_new_session=True) as process:
                try:
                    return process.wait()
                finally:
                    stop_process(process)
    except KeyboardInterrupt:
        return 0
    except (OSError, RuntimeError) as error:
        print(error, file=sys.stderr)
        return 1
    finally:
        signal.signal(signal.SIGTERM, previous_signal)


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
