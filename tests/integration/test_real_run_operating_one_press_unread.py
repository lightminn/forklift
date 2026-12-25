"""One start, the camera reading nothing at the pallet's front (docs/plans/2026-12-23-c-near-read.md 3; lead 2026-12-25): the
truck goes nearer by the place a person put on the map, and never reaches a pallet that stands nearer than that."""

import json

import pytest

pytest.importorskip("websockets")

from relook_hil import relooking  # noqa: E402
from test_real_run_hil import mcu_model  # noqa: E402,F401

LENS_TO_TIP_M = 0.374


def called(mcu_model, tmp_path, nearer_m, **kw):
    with relooking(mcu_model, tmp_path, linked=True, whole=True, c_sure_m=0.0, duration_s=600, placed=(nearer_m, 0.0, 0.0),
                   **kw) as r:
        end, took = r.one_press(600, called=True)
        lens = [round(q["lens_to_face_m"], 3) for q in r.reads()]
        steps = [round(q["step_m"], 3) for q in r.relook_rows() if q["state"] == "submitted"]
        print("UNREAD", json.dumps({"nearer_m": nearer_m, **kw, "why": end.get("why"), "took_s": round(took, 1),
                                    "lens_m": lens, "tip_to_face_m": round(min(lens) - LENS_TO_TIP_M, 3), "steps_m": steps}))
        assert r.reads("B") == [] and not r.rows("mission_result")[-1].get("c_mission"), end
        return end, lens, steps


@pytest.mark.parametrize("nearer_m", [0.0, 0.12, 0.25, 0.35])
def test_a_pallet_nearer_than_its_place_on_the_map_is_never_reached(mcu_model, tmp_path, nearer_m):
    end, lens, steps = called(mcu_model, tmp_path, nearer_m)
    assert end["why"] == "relook_spent" and steps[-1] < 0, (end, lens, steps)
    if nearer_m <= 0.12:  # nothing ends it sooner than the place it reads from, by the map
        assert min(lens) == pytest.approx(0.68 - nearer_m, abs=0.04), lens
    assert min(lens) - LENS_TO_TIP_M >= 0.15 - 0.03, lens


def test_with_no_depth_ahead_it_stays_and_calls(mcu_model, tmp_path):
    end, lens, steps = called(mcu_model, tmp_path, 0.0, no_depth=True)
    assert end["why"] == "ahead_unseen" and steps == [] and len(lens) == 3 and max(lens) - min(lens) < 0.01, (end, lens)
