"""Run the second integration's Isaac and FBR nodes with live fleet dispatch."""

from pathlib import Path
import sys


SCENARIO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SCENARIO.parent / "integration_1st/tools"))
from run_integrated_trial import main


if __name__ == "__main__":
    raise SystemExit(main(scenario=SCENARIO))
