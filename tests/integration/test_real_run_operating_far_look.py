"""One press, the pallet 10-20 cm and 10 degrees off its place on the map (lead 2026-12-29): from its first stand the truck looks
once and goes nearer, whether the camera reads nothing from there (``far`` 0, as the truck's 21 looks of 2026-12-28) or the place
but not the openings (15, as a read by the whole pallet would); it takes the pallet, and until the forks go in nothing of the
truck's blades comes nearer the pallet than 5 cm."""

import json
import math

import numpy as np
import pytest

pytest.importorskip("websockets")

from relook_hil import DEPTH, SURE_M, WIDTH, pallet_centre, relooking  # noqa: E402
from test_real_run_hil import mcu_model  # noqa: E402,F401

from forklift_core.live.fork_trial import NOMINAL_REAL_FORK  # noqa: E402
from forklift_core.localization.slam_pose import compose, invert  # noqa: E402

WHOLE_S = 1200
KEEP_M = 0.05
TIP_M = 1.29  # the fork tips from the rear axle
# (forward m, left m, turned deg) of the place on the map from the pallet's own
OFF = {"far": (0.20, 0.0, 0.0), "near": (-0.20, 0.0, 0.0), "left": (0.0, 0.20, 0.0), "right_turned": (0.0, -0.15, 10.0),
       "far_left_turned": (0.10, 0.10, -10.0), "near_right_turned": (-0.10, -0.10, 10.0)}


def blades_to_pallet_m(rear, tip_m=TIP_M):
    """The least way from the blades' outline, sampled every 2 cm, to the pallet."""
    half, xs = max(abs(y) + w / 2 for y, w in NOMINAL_REAL_FORK["blades"]), np.arange(0.0, tip_m + 0.01, 0.02).clip(max=tip_m)
    pts = [(x, y) for x in xs for y in (-half, half)] + [(tip_m, y) for y in np.linspace(-half, half, 15)]
    to = compose(invert(tuple(pallet_centre())), tuple(rear))
    c, s = math.cos(to[2]), math.sin(to[2])
    p = np.array([(to[0] + c * x - s * y, to[1] + s * x + c * y) for x, y in pts])
    out = np.maximum(np.abs(p) - [DEPTH / 2, WIDTH / 2], 0.0)
    return float(np.hypot(out[:, 0], out[:, 1]).min())


# The pallet 10-20 cm farther off than its place on the map, and a camera that reads nothing from past 0.75 m: the truck stands at the
# nearest its map lets it, 0.88 m from the pallet, backs off once and calls the person -- on main too (2026-12-29). A read by the
# whole pallet has it from the first stand.
TOO_FAR = pytest.mark.xfail(strict=False, reason="nothing read from the nearest stand the map allows")


@pytest.mark.parametrize("off, far", [pytest.param(k, n, marks=[TOO_FAR] if n == 0 and OFF[k][0] < 0 else []) for k in OFF for n in (0, 15)])
def test_off_its_place_it_goes_nearer_after_one_look_and_takes_it(mcu_model, tmp_path, off, far):  # noqa: F811
    with relooking(mcu_model, tmp_path, linked=True, whole=True, c_sure_m=SURE_M, c_far_frames=far, duration_s=WHOLE_S,
                   placed=OFF[off]) as r:
        end, took = r.one_press(WHOLE_S, went_on=("cusp_off_tolerance",))
        looks, went = r.reads(), r.relook_rows()
        ticks = r.rows("tick")
        first_in = next(i for i, t in enumerate(ticks) if t.get("phase") == "insert")
        near = min(blades_to_pallet_m(t["rear"]) for t in ticks[:first_in:5] if t.get("rear"))
        twice = sum(b["state"] == "observing" and a["state"] == "observing" for a, b in zip(went, went[1:]))
        print("FAR_LOOK", json.dumps({"off": off, "far": far, "reason": end["reason"], "took_s": round(took, 1), "near_m": round(near, 3),
                                      "lens_m": [round(q["lens_to_face_m"], 3) for q in looks], "seen": [q["seen"] for q in looks],
                                      "twice_from_a_stand": twice, "steps_m": [round(q["step_m"], 3) for q in went if q["state"] == "submitted"],
                                      "why": [q["why"] for q in went if q.get("why") and q["state"] in ("going", "person")]}))
        assert end["reason"] == "complete", end
        assert near >= KEEP_M, near
