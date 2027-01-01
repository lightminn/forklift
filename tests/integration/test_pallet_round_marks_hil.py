"""The round tool with the drawn camera (made_camera.py), its pallet or its platform marked on the map as far off as a person may: 0, 15
and 30 cm along and aside and 0, 7.5 and 15 deg, all 27 with each other, each with signs of its own. To see where rounds end or stand long
(each round's evidence line says it: ``tries``, ``stood``, ``looks``); none of it is run with the others."""

import itertools
import random

import pytest
from test_goto_drive_hil import mcu_model, run  # noqa: F401
from test_pallet_round_hil import (
    ROUNDS,
    judge,
    round_,
)
from test_pallet_round_hil import (
    test_a_pallet_is_put_down_on_a_platform as put_on_a_platform,
)
from test_pallet_round_hil import (
    test_a_pallet_on_a_platform_is_picked_up_from_it_and_put_down_on_the_floor as picked_off_a_platform,
)

FLOOR = ("0", "0-near", "20", "30")  # the last two from the left or the right
OFF = list(itertools.product((0.0, 0.15, 0.3), (0.0, 0.15, 0.3), (0.0, 7.5, 15.0)))
CASES = {f"{where}|{a:g}|{b:g}|{w:g}": (where, a, b, w) for where in (*(f"floor-{r}" for r in FLOOR), "off-0.05", "off-0.12", "onto") for a, b, w in OFF}


@pytest.mark.slow
@pytest.mark.parametrize("name", CASES)
def test_marked_so_far_off(run, tmp_path, name):  # noqa: F811
    where, *by = CASES[name]
    rng = random.Random(name)
    by = tuple(v * rng.choice((-1.0, 1.0)) for v in by)
    kind, _, which = where.partition("-")
    print("MARKED", name, by, flush=True)
    if kind == "onto":  # the platform stands so far from where it is drawn, and the camera sees it
        put_on_a_platform(run, tmp_path, 0.05, 0.05, 1.0, by, True)
    elif kind == "off":
        picked_off_a_platform(run, tmp_path, float(which), 1.0, 320, by)
    else:
        goal, _, *rest = ROUNDS[which if which in ROUNDS else f"{which}-{rng.choice(('left', 'right'))}"]
        judge(*round_(run, tmp_path, (goal, by, *rest), seed=rng.randrange(1, 10000)))
