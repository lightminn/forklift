"""The steering's push past its command and the angle taken as it stands (``forklift_core.plant.steer_push``), on a
motor that stops short as the truck's did (docs/validation/2026-12-22-steer-short)."""
import csv
import math
from pathlib import Path

import pytest

from forklift_core.plant.steer_push import AS_IS_RAD, MOST_RAD, SteerPush

REPO = Path(__file__).resolve().parents[3]
MOVES = [r for r in csv.DictReader(open(REPO / "docs/validation/2026-12-22-steer-short/standing_moves.csv"))]
DT, RATE = 0.05, math.radians(20.0)


def motor(q, cmd, short, rolling=False):
    """One tick of a motor that stands once within ``short`` of its command (a quarter of it on rolling wheels)."""
    e, short = cmd - q, short * (0.25 if rolling else 1.0)
    return q if abs(e) <= short else q + math.copysign(min(abs(e) - short, RATE * DT), e)


def stand(want, q, short, seconds=8.0):
    p, t = SteerPush(), 0.0
    while t < seconds:
        q = motor(q, p.step(t, want, q, False), short)
        t += DT
        if abs(q - want) <= math.radians(1.0) or p.as_is:
            break
    return p, q, t


@pytest.mark.parametrize("move", MOVES, ids=lambda m: f"{m['log'][9:]}:{m['from_deg']}to{m['sent_deg']}")
def test_every_standing_move_of_the_truck_day_reaches_its_angle(move):
    d = math.radians
    want, start, short = d(float(move["sent_deg"])), d(float(move["from_deg"])), abs(d(float(move["short_deg"])))
    # the command alone leaves the motor where it stood that day (the four that stood past it: as far short)
    q = start
    for _ in range(200):
        q = motor(q, want, short)
    assert abs(q - want) == pytest.approx(short, abs=1e-6)
    p, q, t = stand(want, start, short)
    assert abs(q - want) <= d(1.0) and not p.as_is and t < 5.0
    assert abs(p.push) <= MOST_RAD


def test_a_motor_that_moves_no_further_is_taken_as_it_stands_but_not_from_too_far():
    d = math.radians
    p, q, t = stand(0.0, d(-5.0), d(60.0))
    assert p.as_is and q == d(-5.0) and 2.9 < t < 3.5 and p.push == pytest.approx(MOST_RAD)
    p, q, t = stand(0.0, d(-7.0), d(60.0))
    assert not p.as_is and t >= 8.0 and abs(q) > AS_IS_RAD
    # a new angle is a new move
    p, q, t = stand(0.0, d(-5.0), d(60.0))
    p.step(t, d(-9.0), q, False)
    assert not p.as_is and p.push == 0.0  # the other way: what was added goes


def test_rolling_wheels_take_the_push_back():
    """What frees a standing motor carries a rolling one past its angle: the addition goes, the angle comes back."""
    d = math.radians
    p, q, t = stand(0.0, d(-5.3), d(4.07))
    assert p.push > d(2.0)
    worst = 0.0
    for _ in range(60):
        q = motor(q, p.step(t, 0.0, q, True), d(4.07), rolling=True)
        worst, t = max(worst, abs(q)), t + DT
    assert worst <= d(3.0) and abs(q) <= d(1.1), (math.degrees(worst), math.degrees(q))


def test_nothing_measured_adds_nothing():
    p = SteerPush()
    assert [p.step(t / 10, 0.1, None, False) for t in range(60)] == [0.1] * 60 and not p.as_is
