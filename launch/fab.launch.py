"""FAB-Backup-Runner 최종 통합 실행 (공식 진입점).

    ros2 launch launch/fab.launch.py                          # 한 PC: 관제 API -> (준비 확인) -> Isaac + 주행 + 비전 + AMR 브리지
    ros2 launch launch/fab.launch.py role:=control            # 관제 노트북: 관제 화면 + 런처 ([시작] 을 누르면 관제 API)
    ros2 launch launch/fab.launch.py role:=isaac url:=http://10.10.0.5:8000 split_nav:=remote split_vision:=remote
    ros2 launch launch/fab.launch.py role:=ai                 # AI · 주행 노트북: 주행(FBR) + 손목 비전 + 카메라 화면

역할 (role)
  all      api + isaac 을 한 PC 에서 (Isaac 은 관제 API 준비 확인 뒤 시작)
  control  관제 런처 app/launcher/ctl_launcher.py (화면 · /launcher/start|stop · 관제 API 를 [시작] 때 띄움)
  api      관제 API 만 (예전 run/dual_trial.py api)
  isaac    Isaac + 팔 실행기 + 주행 + AMR 브리지 (예전 run/dual_trial.py isaac / run/auto_fleet.sh). url 의 관제 API 준비 뒤 시작
  bridge   AMR 브리지 하나 (예전 run/dual_trial.py bridge --amr)
  ai       주행 판단 + 손목 비전 + 카메라 화면 (예전 distributed/laptop_ai.sh)

종료: Ctrl+C 하나로 전부. 역할의 본체(control: 런처, api: API, isaac: Isaac 실행, ai: 주행)가 끝나면 나머지도 같이 끝남.
예전 명령과의 대응은 launch/README.md.
"""

import os
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, LogInfo, OpaqueFunction, RegisterEventHandler
from launch.actions import ExecuteProcess
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration

REPO = Path(__file__).resolve().parents[1]
CLI = str(REPO / "src/fab_run/cli.py")
SECOND = REPO / "isaacpjt/scenarios/integration_2nd"

ARGS = [
    ("role", "all", "all | control | api | isaac | bridge | ai"),
    ("amrs", "1", "AMR 대수 (관제 · Isaac · 브리지 모두 같은 값)"),
    ("full_site", "true", "dual 팹 전체 설비(미완 s1~s8 · 장비 tool1~8 · 완료 d1~d5) 연결"),
    ("low_resource", "true", "Isaac 화면 없이 + 비전 한 프로세스 공유 + 손목 카메라는 찍을 때만"),
    ("gui", "false", "Isaac 화면 보이기 (low_resource 여도)"),
    ("with_bridges", "true", "Isaac 쪽에서 AMR 마다 관제 브리지를 띄움"),
    ("method", "", "비전 방식 (빈 값 = 실행기 기본 H2G:yolo11s_pose). 관제 운전 표준 H2C:yolo11s_pose"),
    ("output", "", "Isaac 실행 결과 폴더 (빈 값 = 임시 폴더)"),
    ("prepare_only", "false", "설정만 만들고 점검 (Isaac 안 띄움)"),
    ("url", "http://127.0.0.1:8000", "관제 API 주소 (Isaac · 브리지가 붙는 곳, FAB_URL)"),
    ("api_host", "127.0.0.1", "관제 API · 런처가 여는 주소 (FAB_API_HOST)"),
    ("api_port", "8000", "관제 API · 런처 포트 (FAB_API_PORT)"),
    ("api_wait_s", "60", "Isaac 시작 전 관제 API 준비를 기다리는 시간 (초)"),
    ("match_control", "true", "Isaac 이 관제 화면(런처)에서 [시작]한 설정(대수 amrs · 로봇당 Pod capacity · GUI)을 읽어 자동으로 맞춤. "
                              "런처 없이 관제 API 만 켠 경우는 launch 인자 그대로"),
    ("domain", "150", "ROS 도메인 (ROS_DOMAIN_ID)"),
    ("capacity", "1", "AMR 한 대가 싣는 Pod 수 1~4 (FAB_AMR_CAPACITY)"),
    ("given_inputs", "false", "시험 설정을 만들지 않고 환경 변수 FAB_STATIONS · FAB_FLEET_TRIAL · FAB_ARM_STATIONS · FAB_TOOL_PORTS 파일을 씀 "
                              "(예전 정차표를 준 run/auto_api.sh · run/auto_fleet.sh)"),
    ("db", "", "SQLite 관제 DB 파일 (MongoDB URI가 설정되지 않은 경우 사용)"),
    ("amr", "amr_1", "role:=bridge 일 때 맡을 AMR"),
    ("split_nav", "local", "local | remote: 주행 판단을 AI 노트북에서 (FAB_SPLIT_NAV)"),
    ("split_vision", "local", "local | remote: 손목 비전을 AI 노트북에서 (FAB_SPLIT_VISION)"),
    ("state_dir", "", "role:=control 의 런처 상태 폴더 (빈 값 = app/launcher)"),
    ("ros_telemetry", "false", "role:=control: 런처가 ROS 로 로봇 · Pod 자세를 읽음 (ctl_launcher.py --ros)"),
    ("robots", "auto", "role:=ai: 맡을 로봇 번호들. auto 면 Isaac 이 알려 주는 주행 설정(/fabflow/nav_config)을 따름 "
                       "(주행 · 카메라 화면은 그 로봇들, 비전 서버는 Isaac 창구가 쓰는 하나). 예전처럼 정하려면 \"1 2 3 4\""),
    ("ai_work", "~/fab_ai_work", "role:=ai: 기록 폴더"),
    ("vision_domain", "179", "role:=ai / split_vision:=remote: 손목 비전이 쓰는 ROS 도메인"),
    ("view_port", "8095", "role:=ai: 카메라 화면 포트"),
]


def truthy(value):
    return str(value).strip().lower() in ("1", "true", "yes", "on")


def common_env(c):
    env = {"ROS_DOMAIN_ID": c["domain"], "FAB_AMR_CAPACITY": c["capacity"], "PYTHONUNBUFFERED": "1"}
    if c["db"]:
        env["FAB_DB"] = os.path.expanduser(c["db"])
    return env


def fleet_flags(c):
    return (["--amrs", c["amrs"]] + (["--full-site"] if truthy(c["full_site"]) else [])
            + (["--given-inputs"] if truthy(c["given_inputs"]) else []))


def api_process(c):
    env = dict(common_env(c), FAB_API_HOST=c["api_host"], FAB_API_PORT=c["api_port"])
    if c["role"] == "all":
        split_nav = c["split_nav"] == "remote" or os.environ.get("FAB_SPLIT_NAV") == "remote"
        discovery = os.environ.get("FAB_DDS_RANGE") or ("SUBNET" if split_nav else "LOCALHOST")
        env.update(FAB_DIRECT_ROS_TELEMETRY="1", ROS_AUTOMATIC_DISCOVERY_RANGE=discovery,
                   RMW_IMPLEMENTATION="rmw_fastrtps_cpp", FASTDDS_BUILTIN_TRANSPORTS="UDPv4")
    return ExecuteProcess(cmd=["python3", "-B", CLI, "api", *fleet_flags(c)], name="api",
                          additional_env=env, output="both", sigterm_timeout="10")


def control_config(url):
    """관제 런처(app/launcher)가 [시작] 때 정한 설정. 런처 없이 API 만 켰거나 정지 상태면 None."""
    import json
    import urllib.request
    try:
        with urllib.request.urlopen(url.rstrip("/") + "/launcher/status", timeout=3) as response:
            status = json.load(response)
            config = (status.get("config") or {}) if isinstance(status, dict) else {}
    except (OSError, ValueError):
        return None
    return config if config.get("state") == "run" else None


def matched(c):
    """match_control:=true 면 관제 화면 설정으로 amrs · capacity · gui 를 덮어씀 (다르면 관제가 409 로 Isaac 을 거부하므로)."""
    if not truthy(c["match_control"]):
        return dict(c), []
    config = control_config(c["url"])
    if config is None:
        return dict(c), [LogInfo(msg="관제 화면(런처) 설정을 못 읽음 -> launch 인자 그대로 (amrs · capacity · gui)")]
    out, notes = dict(c), []
    for key, value in (("amrs", str(config.get("amrs", c["amrs"]))), ("capacity", str(config.get("capacity", c["capacity"]))),
                       ("gui", "true" if config.get("gui") else "false")):
        if str(out[key]).lower() != value.lower():
            notes.append(f"{key} {out[key]} -> {value}")
        out[key] = value
    if config.get("parked"):
        notes.append(f"관제 설정의 충전소 대기 로봇 {config['parked']}대는 이 실행에서 따로 처리하지 않음")
    text = "관제 화면 설정에 맞춤: 로봇 {amrs}대, 로봇당 Pod {capacity}개, GUI {gui}".format(**out)
    return out, [LogInfo(msg=text + (" (" + ", ".join(notes) + ")" if notes else ""))]


def isaac_process(c):
    env = dict(common_env(c), FAB_URL=c["url"])
    if c["split_nav"] == "remote":
        env["FAB_SPLIT_NAV"] = "remote"
    if c["split_vision"] == "remote":
        env.update(FAB_SPLIT_VISION="remote", FAB_VISION_PYTHON=str(SECOND / "distributed/vision_remote.py"),
                   FAB_VISION_DOMAIN=c["vision_domain"])
    command = ["python3", "-B", CLI, "isaac", *fleet_flags(c)]
    for flag, key in (("--low-resource", "low_resource"), ("--gui", "gui"), ("--with-bridges", "with_bridges"),
                      ("--prepare-only", "prepare_only")):
        if truthy(c[key]):
            command.append(flag)
    if c["method"]:
        command += ["--method", c["method"]]
    if c["output"]:
        command += ["--output", os.path.expanduser(c["output"])]
    return ExecuteProcess(cmd=command, name="isaac", additional_env=env, output="screen", sigterm_timeout="20")


def isaac_actions(c):
    """Isaac 쪽. 관제 API 준비 확인 -> (관제 화면 설정 읽어 맞춤) -> Isaac. 끝 조건은 Isaac 실행이 끝날 때."""
    if truthy(c["prepare_only"]):
        isaac = isaac_process(c)
        return [isaac], isaac
    wait = ExecuteProcess(cmd=["python3", "-B", CLI, "wait-api", c["url"], "--timeout", c["api_wait_s"]],
                          name="wait_api", output="screen")

    def isaac_done(event, _context):
        return [EmitEvent(event=Shutdown(reason="isaac 본체 종료"))]

    def after_wait(event, context):
        if context.is_shutdown:
            return []
        if event.returncode != 0:
            return [LogInfo(msg="관제 API 가 준비되지 않아 Isaac 을 시작하지 않습니다."), EmitEvent(event=Shutdown(reason="api not ready"))]
        settings, notes = (c, []) if c["role"] == "all" else matched(c)
        isaac = isaac_process(settings)
        return notes + [isaac, RegisterEventHandler(OnProcessExit(target_action=isaac, on_exit=isaac_done))]
    return [wait, RegisterEventHandler(OnProcessExit(target_action=wait, on_exit=after_wait))], None


def net_env(domain):
    """다른 노트북과 ROS 로 말하는 프로세스 (예전 laptop_*.sh 의 export 줄). ROS_DISCOVERY_SERVER 는 지움."""
    env = {k: v for k, v in os.environ.items() if k != "ROS_DISCOVERY_SERVER"}
    env.update(ROS_DOMAIN_ID=domain, ROS_AUTOMATIC_DISCOVERY_RANGE=os.environ.get("FAB_DDS_RANGE", "SUBNET"),
               RMW_IMPLEMENTATION="rmw_fastrtps_cpp", FASTDDS_BUILTIN_TRANSPORTS="UDPv4", PYTHONUNBUFFERED="1")
    return env


def ai_actions(c):
    """AI · 주행 노트북 (예전 distributed/laptop_ai.sh -> laptop_nav.sh · laptop_vision.sh).
    주행: Isaac 쪽이 /fabflow/nav_config 로 알려 주는 설정을 받아 FBR 주행을 띄움 (nav_remote_runner.py)
    비전: 로봇마다 비전 서버 + 비전 노드, 카메라 화면 하나. 비전용 파이썬이 없으면 카메라 화면만"""
    work = Path(os.path.expanduser(c["ai_work"]))
    work.mkdir(parents=True, exist_ok=True)
    auto = c["robots"].strip().lower() == "auto"
    numbers = [] if auto else c["robots"].split()
    nav_names = [f"amr_0{n}" for n in numbers]
    arm_names = [f"amr_{n}" for n in numbers]
    # auto: 비전 서버는 Isaac 쪽 창구(vision_remote.py)가 모든 로봇 요청을 보내는 이름 하나만 (FAB_VISION_AMR, 기본 amr_1)
    server_names = [os.environ.get("FAB_VISION_AMR", "amr_1")] if auto else arm_names
    vision_root = Path(os.environ.get("VISION_ROOT", REPO / "src/vision/pod_vision"))
    vpy = Path(os.environ.get("VISION_PY", vision_root / ".venv_vision/bin/python"))
    if not os.access(vpy, os.X_OK):
        vpy = SECOND / ".venv_vision/bin/python"
    who = "Isaac 주행 설정을 따름 (auto)" if auto else " ".join(nav_names)
    actions = [LogInfo(msg=f"AI · 주행 노트북: 주행 도메인 {c['domain']} / 로봇 {who} / 작업폴더 {work}"),
               ExecuteProcess(cmd=["/usr/bin/python3", "-B", str(SECOND / "distributed/nav_remote_runner.py"), "--root", str(REPO)],
                              name="nav", env=net_env(c["domain"]), output="screen", sigterm_timeout="10")]
    view = ["python3", "-B", str(SECOND / "distributed/vision_view.py"), str(work), "--port", c["view_port"],
            "--depth", *nav_names, "--live", *arm_names] + (["--follow-config"] if auto else [])
    if os.environ.get("FAB_AI_VISION", "1") != "0" and os.access(vpy, os.X_OK):
        actions.append(LogInfo(msg=f"비전(YOLO) 켬: {vpy}"))
        venv = dict(net_env(c["vision_domain"]), FAB_COLOR="1")
        for amr in server_names:
            folder = work / amr
            folder.mkdir(parents=True, exist_ok=True)
            for leftover in ("stop", "ready"):
                (folder / leftover).unlink(missing_ok=True)
            actions.append(ExecuteProcess(
                cmd=[str(vpy), str(vision_root / "tools/pod_bench/vision_server.py"),
                     "--weights", str(vision_root / os.environ.get("WEIGHTS", "runs/pod_designb_v1")),
                     "--dir", str(folder), "--warm", os.environ.get("METHOD", "H2C:yolo11s_pose")],
                cwd=str(SECOND), name=f"vision_{amr}", env=venv, output="screen", sigterm_timeout="10"))
            actions.append(ExecuteProcess(cmd=["python3", "-B", str(SECOND / "distributed/vision_node.py"), "--amr", amr, "--dir", str(folder)],
                                          cwd=str(SECOND), name=f"vision_node_{amr}", env=venv, output="screen"))
    else:
        actions.append(LogInfo(msg=f"비전(YOLO)은 안 켬: 비전용 파이썬이 없음 ({vpy}). 주행과 깊이 카메라 화면만. 켜려면 VISION_PY=파이썬경로"))
    actions.append(ExecuteProcess(cmd=view, cwd=str(SECOND), name="camera_view", env=net_env(c["domain"]), output="screen"))
    actions.append(LogInfo(msg=f"카메라 화면: http://127.0.0.1:{c['view_port']}/   (다른 컴퓨터에서는 http://이 노트북 주소:{c['view_port']}/)"))

    def stop_files(_event, _context):
        for amr in server_names:                    # 예전 laptop_vision.sh 의 끝내기: 작업폴더/<로봇>/stop
            if (work / amr).is_dir():
                (work / amr / "stop").write_text("stop")
    actions.append(RegisterEventHandler(OnShutdown(on_shutdown=stop_files)))
    return actions


def setup(context):
    c = {name: LaunchConfiguration(name).perform(context) for name, _, _ in ARGS}
    role = c["role"]
    actions, main = [], None
    if role == "control":
        command = ["python3", "-B", str(REPO / "app/launcher/ctl_launcher.py"), "--host", c["api_host"], "--port", c["api_port"]]
        if c["state_dir"]:
            command += ["--state-dir", os.path.expanduser(c["state_dir"])]
        if truthy(c["ros_telemetry"]):
            command.append("--ros")
        main = ExecuteProcess(cmd=command, name="control", additional_env=common_env(c), output="screen", sigterm_timeout="15")
        actions = [main]
    elif role == "api":
        main = api_process(c)
        actions = [main]
    elif role == "isaac":
        actions, main = isaac_actions(c)
    elif role == "all":
        rest, main = isaac_actions(c)      # 준비 확인을 거치면 main=None, Isaac 종료 처리는 isaac_actions 안에서
        actions = rest
        if not truthy(c["prepare_only"]):
            api = api_process(c)
            actions = [RegisterEventHandler(OnProcessExit(
                target_action=api, on_exit=[EmitEvent(event=Shutdown(reason="관제 API 종료"))])), api, *rest]
    elif role == "bridge":
        main = ExecuteProcess(cmd=["python3", "-B", CLI, "bridge", "--amrs", c["amrs"], "--amr", c["amr"]], name=f"bridge_{c['amr']}",
                              additional_env=dict(common_env(c), FAB_URL=c["url"]), output="screen", sigterm_timeout="10")
        actions = [main]
    elif role == "ai":
        actions = ai_actions(c)
        main = actions[1]
    else:
        raise RuntimeError(f"role 은 all | control | api | isaac | bridge | ai 중 하나: {role}")
    if main is not None:
        actions.append(RegisterEventHandler(OnProcessExit(
            target_action=main, on_exit=[EmitEvent(event=Shutdown(reason=f"{role} 본체 종료"))])))
    return actions


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument(name, default_value=default, description=text) for name, default, text in ARGS]
                             + [OpaqueFunction(function=setup)])
