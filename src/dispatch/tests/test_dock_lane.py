"""도킹 칸 사람 검사 (integ/dock_lane.py) — Isaac 연속 14회차 상황 재현."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "integ"))
from dock_lane import foot_dist, lane_people, near_people  # noqa: E402


def test_run14_worker_behind_reverse_dock_is_in_lane():
    # 14회차 시뮬 231 s: AMR (-1.575, 6.301, 0°) 이 -x 로 후진 도킹, 작업자 (-3.305, 6.317) 가 뒤 0.54 m 에 섬
    pose, dock = (-1.575, 6.301, 0.0), (-1.97, 6.30, 0.0)
    lane = lane_people(pose, dock, -1, [[-3.3047, 6.3172, 0.25]])
    assert len(lane) == 1 and abs(lane[0][3] - 0.538) < 0.01


def test_people_beside_or_ahead_not_in_reverse_lane():
    pose, dock = (0.0, 0.0, 0.0), (-0.4, 0.0, 0.0)
    assert lane_people(pose, dock, -1, [[1.5, 0.0, 0.25], [-1.5, 1.4, 0.25], [-3.5, 0.0, 0.25]]) == []


def test_forward_dock_lane_and_rotation_near():
    pose, dock = (0.0, 0.0, 1.5708), (0.0, 0.5, 1.5708)
    assert len(lane_people(pose, dock, 1, [[0.0, 1.2, 0.25]])) == 1
    assert foot_dist(pose, 0.0, 0.0) == 0.0
    assert near_people(pose, [[0.8, 0.0, 0.25]]) and not near_people(pose, [[1.2, 0.0, 0.25]])
