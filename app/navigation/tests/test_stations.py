import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

SCRIPTS = Path(__file__).resolve().parents[1] / "scripts"
sys.path.insert(0, str(SCRIPTS))
from stations import load_stations, resolve_station


class StationTests(unittest.TestCase):
    def test_all_saved_approach_positions_are_preserved(self):
        expected = {
            "s1": (5.25, 2.5), "s2": (5.25, 4.6), "s3": (5.25, 6.7),
            "s4": (5.25, 8.8), "s5": (5.25, 10.9),
            "s6": (2.975, 16.25), "s7": (.875, 16.25), "s8": (-1.225, 16.25),
            "tool1": (3.9, 14.575), "tool2": (-3.05, 13.225),
            "tool3": (-2.3, 9.85), "tool4": (-2.9, 6.325), "tool5": (-1.1, 3.25),
        }
        stations = load_stations()
        self.assertEqual(set(stations), set(expected))
        for name, xy in expected.items():
            self.assertEqual((stations[name].x, stations[name].y), xy)

    def test_heading_faces_equipment(self):
        stations = load_stations()
        for name in ("s1", "s2", "s3", "s4", "s5", "tool1"):
            self.assertEqual(stations[name].yaw, 0)
        for name in ("s6", "s7", "s8"):
            self.assertAlmostEqual(stations[name].yaw, math.pi / 2)
        for name in ("tool2", "tool3", "tool4", "tool5"):
            self.assertAlmostEqual(stations[name].yaw, math.pi)

    def test_names_and_invalid_destination(self):
        stations = load_stations()
        self.assertEqual(resolve_station(stations, " TOOL1 ").name, "tool1")
        with self.assertRaisesRegex(ValueError, "알 수 없는 기물"):
            resolve_station(stations, "tool999")

    def test_invalid_coordinates_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "goals.json"
            for data in ({"frame_id": "odom", "goals": {"s1": {}}},
                         {"frame_id": "map", "goals": {"s1": {"x": float('nan'), "y": 0, "yaw_rad": 0}}}):
                path.write_text(json.dumps(data))
                with self.assertRaises(ValueError):
                    load_stations(path)

    def test_cli_dry_run_does_not_need_ros(self):
        result = subprocess.run([sys.executable, str(SCRIPTS / "go_to.py"), "--dry-run", "tool2"],
                                capture_output=True, text=True, check=True)
        payload = json.loads(result.stdout)
        self.assertEqual(payload["frame_id"], "map")
        self.assertEqual(payload["position"], {"x": -3.05, "y": 13.225, "z": 0.0})
        self.assertAlmostEqual(payload["orientation"]["z"], 1)

    def test_invalid_name_exits_before_sending(self):
        result = subprocess.run([sys.executable, str(SCRIPTS / "go_to.py"), "s99"], capture_output=True, text=True)
        self.assertEqual(result.returncode, 2)
        self.assertIn("알 수 없는 기물", result.stderr)


if __name__ == "__main__":
    unittest.main()
