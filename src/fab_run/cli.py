"""최종 통합 실행 명령 (ros2 launch launch/fab.launch.py 가 역할별로 부름).

    python3 -B src/fab_run/cli.py api    [--amrs N] [--full-site]
    python3 -B src/fab_run/cli.py bridge [--amrs N] [--amr amr_K]
    python3 -B src/fab_run/cli.py isaac  [--amrs N] [--full-site] [--low-resource] [--gui] [--with-bridges] [--method M] [--output DIR] [--prepare-only]
    python3 -B src/fab_run/cli.py wait-api URL [--timeout S]

옵션 · 기본값 · 환경 변수는 예전 run/dual_trial.py (+ run/auto_api.sh · api.sh · env.sh · auto_fleet.sh · bridge.sh · job_ros.sh) 와 같음.
run/dual_trial.py 는 이 파일을 그대로 부르는 예전 이름.
"""

import argparse
import os
from pathlib import Path
from shutil import which
import sys
import tempfile
import time
from urllib.error import HTTPError
import urllib.request

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from fab_run import env as fenv  # noqa: E402
from fab_run.trial import write_trial  # noqa: E402

REPO = fenv.REPO
FLEET = REPO / "src/fab_run/fleet.py"


def parser():
    p = argparse.ArgumentParser(description="Run the dual mecanum scene with a configurable fleet.")
    p.add_argument("mode", choices=("api", "bridge", "isaac"))
    p.add_argument("--output", type=Path, help="Isaac run output directory")
    p.add_argument("--prepare-only", action="store_true", help="Validate Isaac inputs without starting it")
    p.add_argument("--low-resource", action="store_true", help="Run headless with one vision worker and on-demand wrist cameras")
    p.add_argument("--gui", action="store_true", help="Show Isaac even in low-resource mode")
    p.add_argument("--method", help="Isaac vision method, for example H2C:yolo11s_pose")
    p.add_argument("--with-bridges", action="store_true", help="Start one control bridge for each AMR")
    p.add_argument("--full-site", action="store_true", help="Connect the 21 transport facilities in the dual map")
    p.add_argument("--amrs", type=int, default=1)
    p.add_argument("--given-inputs", action="store_true",
                   help="시험 설정을 만들지 않고 지정된 파일을 씀 (api: FAB_STATIONS와 MongoDB 설정 또는 FAB_DB, isaac: + FAB_FLEET_TRIAL · "
                        "FAB_ARM_STATIONS · FAB_TOOL_PORTS). 예전 'bash run/auto_api.sh' · 정차표를 준 'bash run/auto_fleet.sh'")
    p.add_argument("--amr", help="AMR owned by this bridge process")
    return p


def api_command(env):
    """예전 run/auto_api.sh -> run/api.sh -> run/env.sh."""
    if not env.get("FAB_STATIONS"):
        raise SystemExit("FAB_STATIONS: Set the verified dual station table shared with the launcher")
    env.update(FAB_FLEET="1", FAB_MAP_PROFILE="dual", FAB_AUTO_DISPATCH="1")
    env.setdefault("FAB_AMRS", "amr_1")
    env.setdefault("FAB_LOAD_BACKEND_ENV", "1")
    env["REPO"] = str(REPO)
    env.setdefault("ROS_DOMAIN_ID", "151")
    env.setdefault("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    uv = ["uv", "run", "--with", "PyYAML"]
    if env.get("FAB_DIRECT_ROS_TELEMETRY") == "1":
        env.pop("ROS_DISCOVERY_SERVER", None)
        paths = [str(REPO / "app")]
        if env.get("PYTHONPATH"):
            paths.append(env["PYTHONPATH"])
        env["PYTHONPATH"] = os.pathsep.join(paths)
        uv.extend(("--python", "/usr/bin/python3", "--with", "numpy==2.5.4"))
    frontend = []
    if env.get("FAB_API_SOCKET"):
        bind = ["--uds", env["FAB_API_SOCKET"]]
    else:
        bind = ["--host", env.get("FAB_API_HOST", "127.0.0.1"), "--port", env.get("FAB_API_PORT", "8000")]
        if (REPO / "app/frontend/.next/BUILD_ID").is_file():
            frontend = ["python3", "-B", str(REPO / "app/launcher/frontend_server.py")]
    return REPO / "app/backend", frontend + uv + ["uvicorn", "app.main:app", *bind]


def bridge_command(env):
    """예전 run/bridge.sh -> run/job_ros.sh."""
    env["REPO"] = str(REPO)
    env.setdefault("ROS_DOMAIN_ID", "151")
    env.setdefault("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    if not env.get("FAB_IFACE") and env.get("FAB_FLEET", "0") != "1" and not env.get("FAB_TEAM_ROUTE"):
        env["FAB_IFACE"] = f"/tmp/fabflow-python-jobs-{os.getuid()}/install"
    env.setdefault("FAB_URL", "http://127.0.0.1:8000")
    env.update(fenv.overlay_env(env))
    return REPO, ["/usr/bin/python3", "-B", str(REPO / "app/backend/bridge.py")]


def isaac_command(env, output, options):
    """예전 run/auto_fleet.sh -> integration_2nd/tools/run_control_trial.py (지금은 src/fab_run/fleet.py)."""
    command = ["python3", "-B", str(FLEET),
               "--domain-id", env.get("ROS_DOMAIN_ID", "151"),
               "--trial", env["FAB_FLEET_TRIAL"], "--arm-stations", env["FAB_ARM_STATIONS"],
               "--fab-tool-ports", env["FAB_TOOL_PORTS"], "--fleet-stations", env["FAB_STATIONS"],
               "--output", str(output),
               "--weights", os.environ.get("FAB_POD_WEIGHTS", "runs/pod_color_v1")]   # 새 Pod 모양 가중치로 바꿀 때 (12-17)
    if options.prepare_only:
        command.append("--prepare-only")
    if options.gui or (not options.prepare_only and not options.low_resource):
        command.append("--gui")
    if options.low_resource:
        command.extend(("--shared-vision", "--wrist-on-demand"))
    if options.method is not None:
        command.extend(("--method", options.method))
    if options.with_bridges:
        command.append("--with-bridges")
    return REPO, command


def main(argv=None):
    p = parser()
    options = p.parse_args(argv)
    if options.amrs < 1:
        p.error("--amrs는 1 이상의 정수여야 합니다.")
    fleet = tuple(f"amr_{index}" for index in range(1, options.amrs + 1))
    if options.amr and (options.mode != "bridge" or options.amr not in fleet):
        p.error("--amr must identify one of the configured AMRs and applies to bridge")
    if options.mode != "isaac" and (options.output or options.prepare_only or options.low_resource
                                    or options.gui or options.method is not None or options.with_bridges):
        p.error("Isaac launch options apply only to isaac")
    if options.mode == "bridge" and options.full_site:
        p.error("--full-site applies to api and isaac")

    env = os.environ.copy()
    if options.mode == "api" and not which("uv", path=env.get("PATH")):
        p.error("관제 API를 실행할 uv가 PATH에 없습니다. 관제 PC에 uv를 설치하세요.")
    if options.given_inputs:
        env.setdefault("ROS_DOMAIN_ID", "151")     # 예전 run/auto_api.sh(env.sh) · run/auto_fleet.sh 기본 도메인
    env = fenv.ros_defaults(env)
    env["FAB_AMRS"] = ",".join(fleet)

    if options.mode == "bridge":
        amr = options.amr or "amr_1"
        env.update(FAB_FLEET="1", FAB_BRIDGE_AMRS=amr, FAB_PUBLISH_STATE="1" if amr == "amr_1" else "0")
        cwd, command = bridge_command(env)
    else:
        directory = Path(tempfile.mkdtemp(prefix="fab-dual-trial-"))
        if options.given_inputs:
            env["FAB_AMRS"] = os.environ.get("FAB_AMRS", "amr_1")       # 예전 auto_api.sh 기본값
            needed = ("FAB_STATIONS", "FAB_FLEET_TRIAL", "FAB_ARM_STATIONS", "FAB_TOOL_PORTS") if options.mode == "isaac" else ()
            missing = [name for name in needed if not env.get(name)]
            if missing:
                p.error("--given-inputs 에 필요한 환경 변수: " + ", ".join(missing))
        else:
            try:
                env.update(write_trial(directory, options.amrs, options.full_site,
                                       configure_peers=options.mode == "isaac"))
            except ValueError as error:
                p.error(str(error))
        if options.mode == "api" and options.given_inputs:
            cwd, command = api_command(env)
        elif options.mode == "api":
            state_dir = Path(env.get("XDG_STATE_HOME") or (Path.home() / ".local/state")) / "fabflow"
            profile = "full" if options.full_site else "trial"
            env.setdefault("FAB_DB", str(state_dir / f"dual-{profile}-{options.amrs}amr.sqlite3"))
            cwd, command = api_command(env)
        else:
            output = options.output or directory / "run"
            print(f"Isaac output: {output.resolve()}", flush=True)
            cwd, command = isaac_command(env, output, options)
    os.chdir(cwd)
    os.execvpe(command[0], command, env)


def wait_api(argv):
    """Wait for the control API to answer, including its operator authentication challenge."""
    p = argparse.ArgumentParser(prog="cli.py wait-api")
    p.add_argument("url")
    p.add_argument("--timeout", type=float, default=60.0)
    a = p.parse_args(argv)
    deadline = time.monotonic() + a.timeout
    while time.monotonic() < deadline:
        ready = False
        try:
            with urllib.request.urlopen(a.url.rstrip("/") + "/api/control/overview", timeout=2) as response:
                ready = response.status == 200
        except HTTPError as error:
            with error:
                ready = error.code == 401 and error.headers.get("WWW-Authenticate", "").startswith("Basic ")
        except OSError:
            pass
        if ready:
            print(f"관제 API 준비됨: {a.url}", flush=True)
            return 0
        time.sleep(1.0)
    print(f"관제 API 가 {a.timeout:.0f} s 안에 준비되지 않음: {a.url}", file=sys.stderr, flush=True)
    return 1


if __name__ == "__main__":
    if sys.argv[1:2] == ["wait-api"]:
        try:
            raise SystemExit(wait_api(sys.argv[2:]))
        except KeyboardInterrupt:
            raise SystemExit(130) from None
    main()
