"""실행 환경 (예전 run/env.sh · run/job_ros.sh 를 파이썬으로 옮김).

ros_defaults(env)   ROS 도메인 · 통신 범위 · DDS 기본값 (run/dual_trial.py 와 같은 기본값: 도메인 150, LOCALHOST)
overlay_env(env)    /opt/ros/jazzy + fab_interfaces 파이썬 overlay 를 읽은 환경 (예전 run/job_ros.sh).
                    overlay 고르는 순서도 같음: FAB_IFACE -> 저장소 install-python -> 저장소 install
"""

import os
from pathlib import Path
import subprocess

REPO = Path(__file__).resolve().parents[2]
ROS_SETUP = Path("/opt/ros/jazzy/setup.bash")

_CHECK = r'''
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_prefix
from fab_interfaces.action import DeviceJob, FbrGoto, LoadPods, UnloadPods
from fab_interfaces.transport import JobClient, JobServer

prefix = Path(get_package_prefix("fab_interfaces")).resolve()
manifest = ET.parse(prefix / "share/fab_interfaces/package.xml")
if not prefix.is_relative_to(Path(sys.argv[1]).resolve()) or manifest.findtext("export/build_type") != "ament_python":
    sys.exit("선택한 overlay는 fab_interfaces ament_python 빌드가 아닙니다.")
'''


def ros_defaults(env):
    env.setdefault("ROS_DOMAIN_ID", "150")
    env.setdefault("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    env.setdefault("RMW_IMPLEMENTATION", "rmw_fastrtps_cpp")
    env.setdefault("FASTDDS_BUILTIN_TRANSPORTS", "UDPv4")
    return env


def overlay_path(env):
    if env.get("FAB_IFACE"):
        return Path(env["FAB_IFACE"])
    if (REPO / "install-python/setup.bash").is_file():
        return REPO / "install-python"
    return REPO / "install"


def sourced(env, *scripts):
    """bash 로 setup 파일들을 읽은 뒤의 환경 변수를 돌려줌."""
    command = "".join(f'source "{script}" && ' for script in scripts) + "env -0"
    out = subprocess.run(["bash", "-c", command], env=env, check=True, stdout=subprocess.PIPE).stdout
    return dict(item.split("=", 1) for item in out.decode().split("\0") if "=" in item)


def overlay_env(env=None, check=True):
    env = dict(os.environ if env is None else env)
    overlay = overlay_path(env)
    if not (overlay / "setup.bash").is_file():
        raise SystemExit(f"fab_interfaces overlay가 없습니다: {overlay}\ninstall-python에 빌드하거나 FAB_IFACE를 지정하세요.")
    result = sourced(env, ROS_SETUP, overlay / "setup.bash")
    if check and subprocess.run(["/usr/bin/python3", "-B", "-", str(overlay)], input=_CHECK.encode(), env=result).returncode:
        raise SystemExit(f"새 Python 작업 인터페이스를 불러오지 못했습니다: {overlay}\ninstall-python을 빌드한 뒤 새 터미널에서 실행하세요.")
    return result


def ros_env(env=None):
    """fab_interfaces 없이 ROS 만 읽은 환경 (예전 'source /opt/ros/jazzy/setup.bash; exec "$@"')."""
    return sourced(dict(os.environ if env is None else env), ROS_SETUP)
