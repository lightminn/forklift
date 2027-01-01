"""docs/plans/2026-12-28-steered-step.md: the operating run from one start, where the truck comes to stand beside or turned from
the pallet as it did on 2026-12-28 (``STOOD``: the 14 ways there of that day's two records): its last step to the pallet steered,
and with the file ``straight_step`` straight as before."""

import json
import math

import pytest

pytest.importorskip("websockets")

from relook_hil import LINK, SURE_M, pallet_centre, relooking  # noqa: E402
from test_real_run_hil import mcu_model  # noqa: E402,F401

from forklift_core.localization.slam_pose import compose, invert  # noqa: E402
from forklift_core.mission.core import MissionCore  # noqa: E402
from forklift_core.plant import steer_link  # noqa: E402

WHOLE_S = 1200
AXLE_TO_FACE_M, TO_CENTRE_M = 1.86, 0.15
# (m to the left of the pallet's axis, deg turned from it) of the axle where the truck came to stand
STOOD = {"16_m2": (-0.1026, -0.35), "16_m6": (-0.0053, -0.87), "16_m9": (0.0679, -1.25), "16_m12": (-0.0050, 0.44),
         "16_m16": (-0.0914, 2.37), "16_m19": (0.0300, -1.89), "16b_m1": (0.0038, -0.24), "18_m2": (0.0261, -2.27),
         "18_m5": (-0.0363, 1.89), "18_m8": (-0.0274, -0.01), "18_m11": (-0.0190, -0.22), "18_m14": (0.0037, 1.89),
         "18_m17": (0.0077, -0.54), "18_m20": (0.0126, -0.19)}


def link(gain=1.0, wave_deg=0.0):
    """The model's steering: the truck's own table, its wheels turning ``gain`` of that, or ``wave_deg`` more and less in turn
    every few degrees of the motor (0.035 1/m a degree)."""
    own = steer_link.load(LINK, use="loose")
    qs = [math.radians(q) for q in (-28.0, -20.0, -12.0, -4.0, 4.0, 12.0, 20.0, 28.0)]
    return "/".join(",".join(f"{q:.6f}:{gain * own.branch(b, q) + math.radians(wave_deg) * (-1) ** i + 2e-6 * b:.6f}" for i, q in enumerate(qs))
                    for b in (0, 1))


def stood(mcu_model, tmp_path, name, steers=True, **kw):
    """The pallet put on the map where the truck, standing square before that place, stands as it stood before the real one."""
    side, deg = STOOD[name]
    turn, reach = math.radians(deg), AXLE_TO_FACE_M + TO_CENTRE_M
    placed = (reach * math.cos(turn) - reach, side + reach * math.sin(turn), deg)
    with relooking(mcu_model, tmp_path, linked=True, whole=True, c_sure_m=SURE_M, c_far_frames=3, duration_s=WHOLE_S,
                   placed=placed, **kw) as r:
        end, took = r.one_press(WHOLE_S)
        went, ticks = r.relook_rows(), r.rows("tick")
        first, stand, now, asks, at, wheels = None, None, None, [], None, []  # the clocks of the ticks where it began to go in, and to look at its first stand
        for q in r.run.rows():
            now = q["ns"] if q.get("t") == "tick" else now
            stand = now if stand is None and q.get("t") == "c_relook" else stand
            at = q["state"] if q.get("t") == "c_relook" else at
            if q.get("t") == "tick" and at in ("submitted", "moved") and q.get("steer"):  # on the step, and stood after it
                (asks if at == "submitted" else wheels).append(q["steer"].get("asked_inv_m" if at == "submitted" else "wheel_inv_m"))
            first = now if first is None and q.get("t") == "tick" and q.get("phase") == "insert" else first
        lift = next((t for t in ticks if t.get("phase") == "lift"), None)
        rel = None if lift is None else compose(invert(tuple(lift["rear"])), tuple(pallet_centre()))
        print("STEERED_STEP", json.dumps({
            "stood": name, "straight": bool(kw.get("straight")), "link": "link" in kw, "reason": end["reason"], "took_s": round(took, 1),
            "to_insert_s": None if None in (first, stand) else round((first - stand) / 1e9, 1),
            "bends": [q.get("bend_inv_m") for q in went if q["state"] == "waiting"],
            "steered": [q.get("steered") for q in went if q["state"] == "moved"],
            "most_bent": max((abs(k) for k in asks if k is not None), default=None), "left_bent": next(iter(wheels), None),
            "steps": [q.get("step_m") for q in went if q["state"] == "moved"],
            "lines": next((q["lines"] for q in reversed(went) if q.get("lines")), []),
            "sideways_mm": None if rel is None else round(rel[1] * 1000, 1),
            "turned_deg": None if rel is None else round(math.degrees(rel[2]), 2)}))
        assert end["reason"] == "complete", end
        # as far aside and turned as C takes a load (35 mm, 2.9 degrees; lead 2026-12-28)
        assert abs(rel[1]) < MissionCore.C_SEAT_SIDE_M and abs(rel[2]) < MissionCore.C_SEAT_RAD, rel
        assert all(k is None or abs(k) <= 0.3 + 1e-6 for k in asks), max(abs(k) for k in asks if k is not None)
        if steers:
            assert any(q.get("steered") for q in went) is not bool(kw.get("straight"))


@pytest.mark.parametrize("straight", [False, True], ids=["steered", "straight"])
@pytest.mark.parametrize("name", ["16_m2", "18_m2", "16_m16", "18_m5", "18_m14", "16_m9"])  # the most beside, the most turned
def test_the_step_from_where_the_truck_stood(mcu_model, tmp_path, name, straight):  # noqa: F811
    # since 2026-12-31 (#1408) the truck stands 12 cm nearer before this step, which is 0.17 m for 0.29: over that no bend helps
    # 16_m16, before 0.04 1/m. All 14 ways end as far aside and turned as they did (2027-01-02: 5.8 mm for 5.1, at most 12.8 for 11.6)
    stood(mcu_model, tmp_path, name, steers=straight or name != "16_m16", straight=straight)


def test_a_steered_step_whose_wheels_turn_half_as_far(mcu_model, tmp_path):  # noqa: F811
    stood(mcu_model, tmp_path, "18_m5", link=link(gain=0.5))


def test_a_steered_step_whose_wheels_waver(mcu_model, tmp_path):  # noqa: F811
    stood(mcu_model, tmp_path, "18_m5", link=link(wave_deg=1.1))
