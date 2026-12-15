#!/usr/bin/env bash
# 관제의 새 Python 작업 인터페이스를 로드한 환경에서 ROS 프로세스를 실행합니다.
set -eo pipefail

repo_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ -n "${FAB_IFACE:-}" ]]; then
  overlay="$FAB_IFACE"
elif [[ -f "$repo_dir/install-python/setup.bash" ]]; then
  overlay="$repo_dir/install-python"
else
  overlay="$repo_dir/install"
fi

if [[ ! -f "$overlay/setup.bash" ]]; then
  printf 'fab_interfaces overlay가 없습니다: %s\ninstall-python에 빌드하거나 FAB_IFACE를 지정하세요.\n' "$overlay" >&2
  exit 1
fi

source /opt/ros/jazzy/setup.bash
source "$overlay/setup.bash"
if ! /usr/bin/python3 -B - "$overlay" <<'PYTHON'
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_prefix
from fab_interfaces.action import DeviceJob, LoadPods, UnloadPods
from fab_interfaces.transport import JobClient, JobServer

prefix = Path(get_package_prefix("fab_interfaces")).resolve()
manifest = ET.parse(prefix / "share/fab_interfaces/package.xml")
if not prefix.is_relative_to(Path(sys.argv[1]).resolve()) or manifest.findtext("export/build_type") != "ament_python":
    sys.exit("선택한 overlay는 fab_interfaces ament_python 빌드가 아닙니다.")
PYTHON
then
  printf '새 Python 작업 인터페이스를 불러오지 못했습니다: %s\ninstall-python을 빌드한 뒤 새 터미널에서 실행하세요.\n' "$overlay" >&2
  exit 1
fi

if [[ "${1:-}" == "--check" ]]; then
  exit 0
fi
exec "$@"
