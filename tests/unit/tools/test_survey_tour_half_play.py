"""The tour planned for a truck with steering play (sim real defects plan 3.4): its curvature limit keeps its share of
what the wheels reach short of the half play, the replans inherit it, and a result already scaled is not scaled twice."""
import pytest

from tools import survey_tour as st

RESULT = {"travel_planner_config": {"curvature_limit_inv_m": 0.29, "clearance_m": 0.1},
          "chassis_model": {"drive_geometry": {"wheelbase_m": 0.66, "track_m": 0.53, "max_steering_rad": 0.2617993878}}}


def test_the_tour_limit_is_scaled_and_the_input_left_alone():
    scaled, record = st.with_half_play(RESULT, 0.0585)
    assert scaled["travel_planner_config"]["curvature_limit_inv_m"] == pytest.approx(0.29 * 0.7872, abs=5e-4)
    assert RESULT["travel_planner_config"]["curvature_limit_inv_m"] == 0.29  # a copy
    assert record == {"half_play_rad": 0.0585, "scale": pytest.approx(0.7872, abs=5e-4),
                      "planner_inv_m": scaled["travel_planner_config"]["curvature_limit_inv_m"]}


def test_no_half_play_changes_nothing_and_a_scaled_result_is_refused():
    same, record = st.with_half_play(RESULT, 0.0)
    assert same is RESULT and record is None
    with pytest.raises(ValueError, match="already"):
        st.with_half_play({**RESULT, "curvature_play": {"half_play_rad": 0.0585}}, 0.0585)
