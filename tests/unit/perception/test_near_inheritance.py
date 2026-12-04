"""A raised job's near capture inherits the far support evidence only for one hypothesis (A2b plan 2.5)."""

import math

import pytest

from forklift_core.perception import near_inheritance as NI
from forklift_core.perception.pocket_detector import ExpectedCandidate
from forklift_core.perception.pocket_observation import Pocket, PocketObservation

DEPTH = 0.8  # EPAL 6 x: the prior's overall depth


def _row(x, y=0.0, yaw=0.0, plane=0, inside=True, score=1.0):
    return ExpectedCandidate(plane, (x, y), yaw, 0.0, 0.0, score, inside)


def _observation(cx, cy=0.0, yaw=0.0):
    """A valid observation whose pockets imply the pallet centre (cx, cy) at ``yaw``."""
    fx, fy = cx - DEPTH / 2 * math.cos(yaw), cy - DEPTH / 2 * math.sin(yaw)
    lx, ly = -math.sin(yaw), math.cos(yaw)
    left = Pocket((fx + 0.19 * lx, fy + 0.19 * ly, 0.05), 0.2, 0.1)
    right = Pocket((fx - 0.19 * lx, fy - 0.19 * ly, 0.05), 0.2, 0.1)
    return PocketObservation(1, "synthetic", "base_link", "synthetic", "valid", left, right, yaw, None, None, None)


REF = (2.0, 0.0, 0.0)  # the far reference moved into the capture's base_link


def test_the_observation_implies_the_rows_centre_and_yaw():
    x, y, yaw = NI.implied_site(_observation(2.03, 0.01, 0.02), DEPTH)
    assert (x, y, yaw) == (pytest.approx(2.03), pytest.approx(0.01), pytest.approx(0.02))


def test_one_hypothesis_inside_keeps_the_far_evidence():
    rows = (_row(2.02), _row(2.04))  # the same front read twice: one component
    out = NI.inherit(rows, _observation(2.02), DEPTH, REF)
    assert out["verdict"] is None and out["kept"] is True
    assert out["adopted_row"] == 0 and out["components"] == [[0, 1]] and out["within"] == [0]


def test_a_chain_of_near_rows_is_one_component():
    rows = (_row(2.11), _row(2.15), _row(2.19))  # neighbours within 0.05, ends 0.08 apart
    out = NI.inherit(rows, _observation(2.11), DEPTH, REF)
    assert out["components"] == [[0, 1, 2]] and out["verdict"] is None


def test_a_component_wider_than_its_span_limit_is_unverified():
    rows = (_row(2.00), _row(2.045), _row(2.09), _row(2.135))  # chained, 0.135 wide
    out = NI.inherit(rows, _observation(2.00), DEPTH, REF)
    assert out["components"] == [[0, 1, 2, 3]]
    assert out["verdict"] == "support_unverified" and out["why"] == "component_span"


def test_a_second_hypothesis_inside_the_inheritance_radius_refuses():
    # one row inside the 0.15 first filter, another hypothesis 0.18 off: inside the 0.20 inheritance radius
    rows = (_row(2.0), _row(2.0, 0.18))
    out = NI.inherit(rows, _observation(2.0), DEPTH, REF)
    assert out["components"] == [[0], [1]] and out["within"] == [0, 1]
    assert out["verdict"] == "support_unverified" and out["why"] == "several_hypotheses"


def test_a_component_is_inside_when_any_of_its_rows_is():
    # Codex r2 P2: the rows 0.18, 0.22, 0.26 off form a component inside through its 0.18 row (not its mean)
    rows = (_row(2.0, 0.18), _row(2.0, 0.22), _row(2.0, 0.26))
    out = NI.inherit(rows, _observation(2.0, 0.18), DEPTH, REF)
    assert out["components"] == [[0, 1, 2]] and out["within"] == [0] and out["verdict"] is None


def test_rows_on_another_plane_are_another_component():
    rows = (_row(2.0, plane=0), _row(2.01, plane=1))
    out = NI.inherit(rows, _observation(2.0), DEPTH, REF)
    assert out["components"] == [[0], [1]] and out["verdict"] == "support_unverified"


def test_rows_far_apart_in_axis_are_not_linked():
    rows = (_row(2.0), _row(2.01, yaw=math.radians(20)))
    out = NI.inherit(rows, _observation(2.0), DEPTH, REF)
    assert out["components"] == [[0], [1]]
    # the second row is 20 deg off the reference axis: outside, so one hypothesis is inside
    assert out["within"] == [0] and out["verdict"] is None


def test_no_matching_row_or_two_matching_rows_is_unverified():
    out = NI.inherit((_row(2.1),), _observation(2.0), DEPTH, REF)
    assert out["verdict"] == "support_unverified" and out["why"] == "adopted_row_unidentified"
    out = NI.inherit((_row(2.0), _row(2.0, plane=1)), _observation(2.0), DEPTH, REF)
    assert out["adopted_row"] is None and out["why"] == "adopted_row_unidentified"


def test_the_adopted_rows_component_must_be_the_one_inside():
    # the adopted row sits outside the reference; another hypothesis is inside
    rows = (_row(2.5), _row(2.0, 0.3, plane=1), _row(2.05, plane=2))
    out = NI.inherit(rows, _observation(2.5), DEPTH, REF)
    assert out["within"] == [2] and out["verdict"] == "support_unverified" and out["why"] == "adopted_outside"


def test_the_match_tolerances_are_one_millimetre_and_a_hundredth_radian():
    assert NI.inherit((_row(2.0009),), _observation(2.0), DEPTH, REF)["adopted_row"] == 0
    assert NI.inherit((_row(2.0011),), _observation(2.0), DEPTH, REF)["adopted_row"] is None
    assert NI.inherit((_row(2.0, yaw=0.0099),), _observation(2.0), DEPTH, REF)["adopted_row"] == 0
    assert NI.inherit((_row(2.0, yaw=0.0101),), _observation(2.0), DEPTH, REF)["adopted_row"] is None


def test_the_record_is_plain_data():
    import json

    out = NI.inherit((_row(2.0), _row(2.04)), _observation(2.0), DEPTH, REF)
    assert json.loads(json.dumps(out)) == out
