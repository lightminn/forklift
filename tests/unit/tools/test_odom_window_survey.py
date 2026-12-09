import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "tools"))
from odom_window_survey import penalty, predict_errors  # noqa: E402


def _path(n=20):
    s = np.linspace(0, 4, n)
    return np.column_stack((s, 0.3 * np.sin(s), np.arctan(0.3 * np.cos(s))))


def test_odometry_equal_to_truth_predicts_with_no_error():
    truth = _path()
    assert np.allclose(predict_errors(truth, truth), 0.0, atol=1e-12)


def test_a_rigid_offset_of_the_odometry_frame_does_not_count():
    truth = _path()
    a, dx, dy = 0.7, 3.0, -2.0
    c, s = math.cos(a), math.sin(a)
    odom = np.column_stack((c * truth[:, 0] - s * truth[:, 1] + dx, s * truth[:, 0] + c * truth[:, 1] + dy, truth[:, 2] + a))
    assert np.allclose(predict_errors(odom, truth), 0.0, atol=1e-9)


def test_a_short_increment_shows_as_a_longitudinal_error():
    truth = np.array([[0.0, 0.0, math.pi / 2], [0.0, 1.0, math.pi / 2]])
    odom = np.array([[0.0, 0.0, math.pi / 2], [0.0, 0.8, math.pi / 2]])
    assert np.allclose(predict_errors(odom, truth), [[0.0, -0.2, 0.0]], atol=1e-12)


def test_penalty_squares_the_variance_and_keeps_the_floor():
    assert math.isclose(float(penalty(0.25, 0.5, 0.5)), 0.95)
    assert math.isclose(float(penalty(0.25, 1.0, 0.5)), 0.9875)
    assert float(penalty(10.0, 0.5, 0.5)) == 0.5


def test_a_hold_reapproach_opens_a_hold_window():
    from odom_window_survey import hold_windows
    result = {"slam_summary": {"holds": [{"event": "hold", "time_s": 1.0, "phase": "observe"},
                                         {"event": "release", "time_s": 5.0, "phase": "transport"},
                                         {"event": "hold_reapproach", "time_s": 7.0, "phase": "approach"},
                                         {"event": "release_docking_retry", "time_s": 9.0, "phase": "approach"},
                                         {"event": "hold", "time_s": 11.0, "phase": "return_home"}]}}
    assert hold_windows(result, 20.0) == [(1.0, 5.0, "observe"), (7.0, 9.0, "approach"), (11.0, 20.0, "return_home")]


def test_the_sensor_frame_turns_a_heading_error_into_a_position_error():
    from odom_window_survey import to_frame
    truth = np.array([[0.0, 0.0, 0.0], [1.0, 0.0, 0.0]])
    odom = np.array([[0.0, 0.0, 0.0], [1.0, 0.0, 0.1]])
    near = predict_errors(to_frame(odom, 0.0), to_frame(truth, 0.0))
    far = predict_errors(to_frame(odom, 0.22), to_frame(truth, 0.22))
    assert np.allclose(near[0, :2], 0.0)
    assert math.isclose(far[0, 1], 0.22 * math.sin(0.1), rel_tol=1e-9)
