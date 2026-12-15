"""1차 통합 시험 런처: 주행(팀 Nav2 + 바퀴 물리) + 적재(비전 + 팔) + LoadPods
팀 src/navigation/tests/run_navigation_trial.py 와 같은 순서로 띄우되, Isaac 은 내 integrated_main.py(팀 navigation_base 위에 팔),
실행기는 integration/executor_load.py(팀 실행기 상속, ARM_HOLD = LoadPods). 팀 파일은 run 폴더로 복사만 함

    python3 tools/run_integrated_trial.py --output runs/integrated/run1 [--gui]
결과: OUT/run/result.json (팀 형식), OUT/run/arm_results.json (적재), OUT/run/arm.log, OUT/run/*.log
"""
import argparse
import json
import os
import shlex
import signal
import shutil
import subprocess
import time
from pathlib import Path

SEMI = Path(__file__).resolve().parents[1]
HOME = Path.home()
TEAM = SEMI.parents[2]
NAV = TEAM / "src/navigation"
PROFILE_SRC = NAV / "tests/nav_profile"
ISAAC = Path(os.getenv("FAB_ISAAC_SIM", HOME / "isaacsim"))
_TEAM_INSTALL = TEAM / "install"      # 팀 저장소에서 colcon build 한 것 (UnloadPods 포함, 2026-12-14)
IFACE = Path(os.environ.get("FAB_IFACE", _TEAM_INSTALL))


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--output", type=Path, required=True)
    p.add_argument("--domain-id", type=int, default=178)
    p.add_argument("--trial", type=Path, default=SEMI / "integration/stocker_to_eox10.json")
    p.add_argument("--gui", action="store_true")
    p.add_argument("--survey", default="", help="관찰 자세 조사 json (integrated_main --survey)")
    p.add_argument("--shot-poses", default="", help="칸별 따로 찍는 자세 json (integrated_main --shot-poses)")
    p.add_argument("--follow", action="store_true", help="GUI 카메라가 로봇을 계속 따라감 (마우스로 시점 못 바꿈)")
    p.add_argument("--slot-check", action="store_true", help="하역 전 빈 칸 AI 자리 확인 (integrated_main --slot-check)")
    p.add_argument("--method", default="H2G:yolo11s_pose", help="비전 방식 (H2G: 의심이면 다시 찍기, H2C: + 명목 ICP 교차 확인)")
    p.add_argument("--weights", default="runs/bench_v2", help="Pod 모델 가중치 폴더 (그 아래 weights/yolo/weights/best.pt)")
    p.add_argument("--scene", type=Path, help="검증된 미러 장면 USD")
    p.add_argument("--map-yaml", type=Path, help="미러 장면의 Nav2 지도 YAML")
    p.add_argument("--arm-stations", type=Path, help="검증된 정차·팔 계획 JSON. 계획 파일은 절대 경로로 지정합니다.")
    p.add_argument("--fab-tool-ports", type=Path, help="Isaac 장비 투입·배출 팔 바인딩 JSON")
    a = p.parse_args()
    fleet_runtime = a.fab_tool_ports is not None
    if fleet_runtime and (not all((a.scene, a.map_yaml, a.arm_stations, a.trial))
                          or not os.getenv("FAB_OPERATOR_PASSWORD")):
        p.error("관제 운전에는 --scene, --map-yaml, --arm-stations, --trial, FAB_OPERATOR_PASSWORD가 필요합니다.")
    if fleet_runtime:
        for path in (a.scene, a.map_yaml, a.arm_stations, a.trial, a.fab_tool_ports):
            if not path.is_file():
                p.error(f"확인된 미러 설정 파일이 없습니다: {path}")

    out = a.output.resolve()
    out.mkdir(parents=True, exist_ok=False)
    profile, run = out / "profile", out / "run"
    (profile / "config").mkdir(parents=True)
    run.mkdir()
    # 팀 run_navigation_trial.py 와 같은 목록 (c40b4df: device_job_server · dock_obstacle_guard · motion_limiter 추가)
    for name in ["executor.py", "safety.py", "device_job_server.py", "dock_obstacle_guard.py", "observe.py",
                 "navigation.launch.py", "config/navigation.xml"]:
        if (PROFILE_SRC / name).exists():
            shutil.copyfile(PROFILE_SRC / name, profile / name)
    shutil.copyfile(NAV / "scripts/navigation_bridge.py", profile / "bridge.py")
    if (NAV / "scripts/motion_limiter.py").exists():
        shutil.copyfile(NAV / "scripts/motion_limiter.py", profile / "motion_limiter.py")
    cfg = json.loads((PROFILE_SRC / "config/smoke.json").read_text())
    cfg.update(status="integrated_arm_load_trial", base="actual_FABMOVER_with_arm_executor", wheel_separation_m=.48,
               footprint_m=[[.587, .370], [.587, -.370], [-1.192, -.370], [-1.192, .370]])
    team = json.loads((NAV / "tests/config/empty_robot_ports.json").read_text())       # 팀 최신 정면 도킹 설정 (정차 목록 · 정차 대조표만 뺌)
    for k in ("stations", "station_catalog", "status", "docking_scope"):
        team.pop(k, None)
    cfg.update(team)
    cfg.update({k: v for k, v in json.loads(a.trial.read_text()).items() if not k.startswith("_")})
    if fleet_runtime:
        backend = cfg.get("backend", {})
        if (backend.get("action_name") != "/fabflow/amr_1/run_job"
                or backend.get("empty_robot_trial") is not False
                or not backend.get("station_bindings") or not backend.get("required_destinations")):
            p.error("미러 도킹 시험 프로필의 backend 설정에 관제 AMR 1의 Action과 검증된 바인딩이 필요합니다.")
        backend["arm_stow_status_topic"] = "/fabflow/amr_1/arm/status"
    cfg["wall_watchdog_s"] = cfg["timeout_sim_s"] * 2 + 60
    (profile / "control.json").write_text(json.dumps(cfg["isaac_command_profile"], indent=2))
    (profile / "config/smoke.json").write_text(json.dumps(cfg, indent=2, ensure_ascii=False))
    if a.map_yaml:
        import yaml
        map_yaml = a.map_yaml.absolute()
        map_spec = yaml.safe_load(map_yaml.read_text())
        map_spec["image"] = str((map_yaml.parent / map_spec["image"]).resolve(strict=True))
        (run / "map.yaml").write_text(yaml.safe_dump(map_spec))
    else:
        maps = TEAM / "isaacpjt/fab_scene/maps"
        shutil.copyfile(maps / "fabmover_map.pgm", run / "fabmover_map.pgm")
        shutil.copyfile(maps / "fabmover_map.yaml", run / "map.yaml")
    if a.arm_stations:
        shutil.copyfile(a.arm_stations, profile / "arm_stations.json")
    else:
        stations = {}                                                     # 팔 정차 위치: 스토커 + 장비 4개 (격자 있는 랙 칸만)
        trial_arm = [x["arm"]["station"] for x in json.loads(a.trial.read_text())["stations"] if x.get("arm")]
        names = ["stocker", "tool_EOX10", "tool_DOX10", "tool_EPR10", "tool_LST10"]
        names += [n for n in trial_arm if n not in names and (SEMI / f"runs/stations/{n}_tb.pkl").exists()]   # 선반 칸 정차 등 (shelf_N0_L1_0 ...)
        for st in names:
            tp = {}                                                       # S3 는 S4 에 Pod 가 실린 상태로 만든 격자(_S3s4) 우선 (장비 점검 EOX10 LP1 349 s, 2026-12-13)
            tb = (SEMI / f"runs/stations/{st}_tb_grid.pkl").exists() and (SEMI / f"runs/stations/{st}_S3s4_tb_grid.pkl").exists()
            for d, sufs in (("RACK_S4", ("_tb",) if tb else ("",)), ("RACK_S3", ("_S3s4_tb",) if tb else ("_S3s4", "_S3"))):
                f = next((f"runs/stations/{st}{x}_grid.pkl" for x in sufs if (SEMI / f"runs/stations/{st}{x}_grid.pkl").exists()), None)
                if f:
                    tp[d] = f
            for d, x in (("RACK_S2", "_S2s43_tb"), ("RACK_S1", "_S1s432_tb")):   # 랙 아래층: 위층이 찬 상태로 만든 격자 (적재 순서 S4 -> S3 -> S2 -> S1, 2026-12-14)
                if tb and (SEMI / f"runs/stations/{st}{x}_grid.pkl").exists():
                    tp[d] = f"runs/stations/{st}{x}_grid.pkl"
            # 팀 로봇 팔 받침(z -5.4 mm, pitch 0.29°)으로 만든 입력 · 격자가 다 있으면 그것 (격자 맞춤이 옆 Pod 8 mm 차이로 실패, 2026-12-13)
            stations[st] = {"pkl": f"runs/stations/{st}{'_tb' if tb else ''}.pkl", "templates": tp}
        trial = json.loads(a.trial.read_text())
        for st, names in trial.get("_arm_empty", {}).items():            # 하역 시험: 처음부터 비워 둘 포트 {정차: [Pod 이름]}
            stations[st]["empty"] = names
        (profile / "arm_stations.json").write_text(json.dumps(stations, indent=2))
    vdir = run / "vision"
    vdir.mkdir()

    env = os.environ.copy()
    env.pop("ROS_DISCOVERY_SERVER", None)
    env.update(ROS_DOMAIN_ID=str(a.domain_id), ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST", RMW_IMPLEMENTATION="rmw_fastrtps_cpp",
               AMR_RUN_DIR=str(run), PYTHONUNBUFFERED="1", PYTHONDONTWRITEBYTECODE="1", ROS_LOG_DIR=str(run / "ros_logs"),
               FASTDDS_BUILTIN_TRANSPORTS="UDPv4")
    simenv = env.copy()
    for k in ["AMENT_PREFIX_PATH", "CMAKE_PREFIX_PATH", "COLCON_PREFIX_PATH", "PYTHONPATH", "LD_LIBRARY_PATH", "PYTHONHOME"]:
        simenv.pop(k, None)
    simenv.update(ROS_DISTRO="jazzy", LD_LIBRARY_PATH=str(ISAAC / "exts/isaacsim.ros2.bridge/jazzy/lib"))
    ros = f"source /opt/ros/jazzy/setup.bash\nsource {shlex.quote(str(IFACE / 'setup.bash'))}\n"
    procs, handles = [], []

    def start(name, cmd, e, cwd=None):
        h = (run / f"{name}.log").open("w")
        handles.append(h)
        pr = subprocess.Popen(cmd, env=e, stdout=h, stderr=subprocess.STDOUT, start_new_session=True, cwd=cwd)
        procs.append(pr)
        return pr

    try:
        vision = TEAM / "src/vision/pod_vision"
        vision_python = os.getenv("FAB_VISION_PYTHON", str(vision / ".venv_vision/bin/python"))
        start("vision", [vision_python, str(vision / "tools/pod_bench/vision_server.py"),
                         "--weights", str(vision / a.weights), "--dir", str(vdir), "--warm", a.method], env, cwd=vision)
        start("load_server", ["bash", "-c", ros + 'exec python3 -B "$1"', "x", str(TEAM / "src/manipulation/load_server.py")], env)
        sim_args = [str(ISAAC / "python.sh"), "-B", str(SEMI / "isaac/integrated_main.py"), "--ros", "--team-root", str(TEAM),
                    "--run-dir", str(run), "--control-profile", str(profile / "control.json"),
                    "--arm-stations", str(profile / "arm_stations.json"), "--vision-dir", str(vdir), "--arm-log", str(run / "arm.log"), "--method", a.method]
        for arg, path in (("--scene", a.scene), ("--fab-tool-ports", a.fab_tool_ports)):
            if path:
                sim_args += [arg, str(path.resolve())]
        if a.slot_check:
            sim_args.append("--slot-check")
        for k, v in (("--survey", a.survey), ("--shot-poses", a.shot_poses)):
            if v:
                sim_args += [k, str(Path(v).resolve())]
        if cfg.get("physics_candidate"):
            sim_args += ["--physics-candidate", cfg["physics_candidate"]]
        if a.gui:
            sim_args += ["--gui"] + (["--follow-camera"] if a.follow else [])   # 따라가기 카메라는 화면을 매 프레임 덮어써서 기본 끔
        sim = start("isaac", sim_args, simenv, cwd=SEMI)
        observed = run / "asset_physics.jsonl"
        deadline = time.monotonic() + 240
        while time.monotonic() < deadline:
            if sim.poll() is not None:
                raise RuntimeError("Isaac 이 첫 관측 전에 끝남 (run/isaac.log)")
            if observed.exists() and observed.stat().st_size > 0:
                break
            time.sleep(0.2)
        else:
            raise RuntimeError("Isaac 첫 관측 시간 초과")
        nav = start("nav2", ["bash", "-c", 'source /opt/ros/jazzy/setup.bash\nexec ros2 launch "$1"', "x", str(profile / "navigation.launch.py")], env)
        start("observer", ["bash", "-c", 'source /opt/ros/jazzy/setup.bash\nexec python3 -B "$1" --run-dir "$2"', "x", str(profile / "observe.py"), str(run)], env)
        start("nav_trace", ["bash", "-c", 'source /opt/ros/jazzy/setup.bash\nexec python3 -B "$1" "$2"', "x", str(NAV / "tests/trace_navigation.py"), str(run)], env)
        chk = start("tf_readiness", ["bash", "-c", 'source /opt/ros/jazzy/setup.bash\nexec python3 -B "$1" "$2"', "x", str(NAV / "tests/wait_for_tf.py"), cfg["robot_id"]], env)
        if chk.wait(timeout=30) != 0:
            raise RuntimeError("TF 준비 안 됨")
        if fleet_runtime:
            exe = start("executor", ["bash", "-c", ros + 'exec python3 -B "$1" --run-dir "$2" --backend', "x",
                                     str(profile / "executor.py"), str(run)], env)
        else:
            exe = start("executor", ["bash", "-c", ros + 'exec python3 -B "$1" --run-dir "$2" --profile "$3"', "x",
                                     str(SEMI / "integration/executor_load.py"), str(run), str(profile)], env)
        deadline = time.monotonic() + cfg["wall_watchdog_s"]
        while exe.poll() is None and time.monotonic() < deadline:
            if sim.poll() is not None or nav.poll() is not None:
                break
            time.sleep(0.5)
        if exe.poll() is not None:
            try:
                sim.wait(timeout=15)
            except subprocess.TimeoutExpired:
                pass
        summary = dict(output=str(out), executor_exit=exe.poll(), isaac_exit=sim.poll(), nav2_exit=nav.poll())
        (out / "process_result.json").write_text(json.dumps(summary, indent=2))
        print(json.dumps(summary, indent=2))
        return exe.returncode if exe.poll() is not None else 1
    finally:
        (vdir / "stop").write_text("stop")
        for pr in reversed(procs):
            if pr.poll() is None:
                os.killpg(pr.pid, signal.SIGINT)
        for pr in procs:
            try:
                pr.wait(timeout=15)
            except subprocess.TimeoutExpired:
                os.killpg(pr.pid, signal.SIGKILL)
                pr.wait()
        for h in handles:
            h.close()


if __name__ == "__main__":
    raise SystemExit(main())
