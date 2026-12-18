"""Run the dual mecanum scene with a configurable fleet.

예전 명령 이름 그대로 둔 입구. 내용은 src/fab_run/cli.py (설정 만들기는 src/fab_run/trial.py).
공식 실행은 ros2 launch launch/fab.launch.py (명령 대응표: launch/README.md).
"""

from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from fab_run.cli import main  # noqa: E402,F401
from fab_run.trial import PLANS, RACKS, REPO, spawn_poses, write_trial  # noqa: E402,F401


if __name__ == "__main__":
    main()
