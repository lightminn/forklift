"""docs/plans/2026-12-25-one-press-camera.md: the operating run from one start -- the pallet put on the map 5 cm and 3 degrees off
where it stands, the way to its front, the camera's read, in, up, carried, down and out."""

import json
import math

import pytest

pytest.importorskip("websockets")

from relook_hil import SURE_M, pallet_centre, relooking  # noqa: E402
from test_real_run_hil import mcu_model  # noqa: E402,F401

from forklift_core.localization.slam_pose import compose, invert  # noqa: E402

WHOLE_S = 1200
# (forward m, left m, turned deg) of the place on the map from the pallet's own
OFF = {"right_on": (0.0, 0.0, 0.0), "near_left": (-0.05, 0.05, 3.0), "far_right": (0.05, -0.05, -3.0),
       "left_turned_away": (0.0, 0.05, -3.0), "right_turned_away": (0.0, -0.05, 3.0),
       # a stand so little beside and turned that an insertion planned from it backs up past the trusted distance
       "a_little_left": (0.0, 0.006, -1.0), "a_little_right": (0.0, -0.006, 1.0),
       # as far off as the wrong read of test_real_run_operating_relook_moves.py, whose way ends at a gear change
       "read_12_cm_off": (0.12, 0.12, 0.0)}


def taken(mcu_model, tmp_path, off, went_on=(), **kw):
    with relooking(mcu_model, tmp_path, linked=True, whole=True, c_sure_m=SURE_M, c_far_frames=3, duration_s=WHOLE_S,
                   placed=off, **kw) as r:
        end, took = r.one_press(WHOLE_S, went_on=went_on)
        c = end.get("c_mission") or {}
        fit, looks, went = c.get("insert_end_fit") or {}, r.reads(), r.relook_rows()
        lift = next((t for t in r.rows("tick") if t.get("phase") == "lift"), None)
        rel = None if lift is None else compose(invert(tuple(lift["rear"])), tuple(pallet_centre()))
        print("ONE_PRESS", json.dumps({
            "off": off, **{k: bool(v) for k, v in kw.items()}, "reason": end["reason"], "took_s": round(took, 1),
            "looks": len(looks), "lens_m": [round(q["lens_to_face_m"], 3) for q in looks],
            "self_checks": [(q["kind"], q["how"]) for q in r.rows("self_check")],
            "moves": len([q for q in went if q["state"] == "moved"]),
            "came_up_again": [q["why"] for q in went if q["state"] == "going" and q.get("why")],
            "lines": next((q["lines"] for q in reversed(went) if q.get("lines")), []),
            "sideways_mm": None if rel is None else round(rel[1] * 1000, 1),
            "turned_deg": None if rel is None else round(math.degrees(rel[2]), 2), "fit": fit}))
        assert end["reason"] == "complete", end
        assert "d5_pocket" not in (r.c.status.get("bypassed") or []) and (went_on or r.reads("B") == [])
        waited = [q for q in went if q.get("called")]
        assert bool(waited) == (kw.get("foot_looks", 0) > 40) and not any(q["state"] == "person" for q in went), waited[-1:]
        if went_on:
            assert [q["reason"] for q in r.rows("mission_result")].count("blade_way_blocked") == 1
            assert "blade_way_blocked" in [q.get("why") for q in went if q["state"] == "going"]
        assert abs(rel[1]) < 0.02 and abs(math.degrees(rel[2])) < 2.0, rel
        if kw.get("deck"):  # the camera on the pallet: on the way in, and as the forks come out of it
            assert r.rows("deck_track") and r.rows("put_look") and len(r.rows("put_look_end")) == 1


@pytest.mark.parametrize("off", OFF.values(), ids=OFF.keys())
def test_one_start_takes_a_pallet_placed_a_little_off(mcu_model, tmp_path, off):
    taken(mcu_model, tmp_path, off)


def test_one_start_on_a_computer_four_times_slower_at_the_way(mcu_model, tmp_path):
    """The truck's computer plans about four times slower than this host, and the loop may lose half a second at a time to it
    while the truck stands and waits for the way."""
    taken(mcu_model, tmp_path, OFF["left_turned_away"], slow={"plan_x": 4.0, "stall_s": 0.5, "every_s": 3.0})


def test_something_seen_in_the_pocket_once_backs_off_and_is_read_again(mcu_model, tmp_path):
    """The truck, 2026-12-28 19:06: the way in ended on returns no thing stood at, and the truck waited for a person."""
    taken(mcu_model, tmp_path, OFF["right_on"], went_on=("blade_way_blocked",), thing_looks=1)


def test_a_foot_before_the_openings_for_three_looks_calls_nobody(mcu_model, tmp_path):
    """docs/plans/2026-12-29-looks-past-a-foot.md: looked at again from the same stand till it is gone, then in."""
    taken(mcu_model, tmp_path, OFF["right_on"], foot_looks=3)


def test_a_foot_before_the_openings_past_the_call_goes_in_by_itself(mcu_model, tmp_path):
    """docs/plans/2026-12-31-blocked-way-waits.md: the person is told to clear it after 30 s; the job stays and goes on by itself."""
    taken(mcu_model, tmp_path, OFF["right_on"], foot_looks=80)


@pytest.mark.parametrize("off_deg", [0.0, 1.0, -1.0])
def test_one_start_with_the_camera_on_the_pallet_in_and_out(mcu_model, tmp_path, monkeypatch, off_deg):
    """The insert steered by it (hwday_looks/insert_steer), the pallet put down looked at as the forks come out: records alone.
    ``off_deg``: the deck read's angle off by so much; which way the truck's is off, or whether, is not known."""
    monkeypatch.setenv("FK_DECK_DEG", str(off_deg))
    taken(mcu_model, tmp_path, OFF["right_on"], deck=True)
