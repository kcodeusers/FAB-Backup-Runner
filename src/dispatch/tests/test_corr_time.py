"""v3 통로 선택 (FBR_CORR_TIME): dual 맵에서 위 통로가 정체면 아래로, 아래가 정체면 위로.
지도는 import 때 정해지므로 FBR_MAP=dual 하위 프로세스로 확인한다."""
import json
import os
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]

SCRIPT = r"""
import json, sys
from fbr_nav.navigator import Navigator
from fbr_nav import corr_time as CT
from fbr_nav.traffic import TrafficManager, Shared
nav = Navigator("a"); nav.cm.update(0.0); tm = TrafficManager(nav.robot); nav.traffic = tm
start, goal = (-14.0, 10.0, 0.0), (0.0, 10.0)
def pick(t):
    nav.corr = {"choice": None, "target": None, "log": []}
    return CT.band_of(CT.plan(nav, t, start, goal, None))
out = {"free": pick(0.0)}
for name, y in (("top_jam", 15.6), ("bottom_jam", 3.0)):
    tm.shared.clear()
    tm.shared["b"] = Shared("b", (-7.0, y, 0.0), 0.0, [(-7.0, y), (-6.0, y)], state="YIELD")
    tm.shared["c"] = Shared("c", (-8.0, y, 0.0), 0.1, [(-8.0, y), (-6.0, y)], state="DRIVE")
    out[name] = pick(1.0)
print(json.dumps(out))
"""


def _run():
    env = dict(os.environ, FBR_MAP="dual", FBR_CORR_TIME="1", PYTHONHASHSEED="0", PYTHONPATH=str(ROOT))
    p = subprocess.run([sys.executable, "-c", SCRIPT], cwd=ROOT, env=env, capture_output=True, text=True, timeout=300)
    assert p.returncode == 0, p.stderr[-2000:]
    return json.loads(p.stdout.strip().splitlines()[-1])


def test_corridor_choice_by_time():
    r = _run()
    assert r["free"] in ("위", "아래")
    assert r["top_jam"] == "아래"          # 위 정체 → 아래
    assert r["bottom_jam"] == "위"         # 아래 정체 → 위
