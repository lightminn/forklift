"""The steering's push past its command and the angle taken as it stands (``forklift_core.plant.steer_push``), on a
motor that stops short as the truck's did (docs/validation/2026-12-22-steer-short)."""
import csv
import math
from pathlib import Path

import pytest

from forklift_core.plant.steer_push import AS_IS_RAD, MOST_RAD, SteerPush

REPO = Path(__file__).resolve().parents[3]
MOVES = list(csv.DictReader(
    (REPO / "docs/validation/2026-12-22-steer-short/standing_moves.csv").read_text(encoding="utf-8").splitlines()))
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


def test_a_motor_that_comes_no_nearer_is_taken_as_it_stands_but_not_from_too_far():
    d = math.radians
    p, q, t = stand(0.0, d(-5.0), d(60.0))
    assert p.as_is and q == d(-5.0) and 2.9 < t < 3.5 and p.push == pytest.approx(MOST_RAD)
    p, q, t = stand(0.0, d(-7.0), d(60.0))
    assert not p.as_is and t >= 8.0 and abs(q) > AS_IS_RAD


def test_what_was_waited_ends_with_the_move_it_was_waited_for():
    """Codex P2-2/P2-3: a new angle, wheels driven, no state or no arm in between -- the 3 s start again."""
    d = math.radians
    for how in ("angle", "driven", "gap", "restart"):
        p, q, t = stand(0.0, d(-5.0), d(60.0))
        assert p.as_is
        if how == "angle":
            assert p.step(t, d(-9.0), q, False) == d(-9.0)  # the other way: what was added goes
        elif how == "driven":
            p.step(t, 0.0, q, True)
            assert not p.as_is
            p.step(t + DT, 0.0, q, False)
        elif how == "gap":
            p.step(t + 2.0, 0.0, q, False)
        else:
            p.restart()
            p.step(t, 0.0, q, False)
        assert not p.as_is, how
    # wheels driven with the motor still for 3 s, then stopped: nothing was waited yet
    p = SteerPush()
    for k in range(80):
        p.step(k * DT, 0.0, d(-3.0), True)
    p.step(80 * DT, 0.0, d(-3.0), False)
    assert not p.as_is


def test_a_measured_angle_that_flickers_does_not_stop_the_push():
    """Codex P2-4: +-0.2 deg every 0.1 s is no way nearer."""
    d = math.radians
    p = SteerPush()
    for k in range(80):
        p.step(k * 0.1, 0.0, d(-1.8 if k % 2 else -2.2), False)
        if p.as_is:
            break
    assert p.as_is and k * 0.1 < 4.0 and p.push > d(3.0)


@pytest.mark.parametrize("rolling", [0.25, 0.5])
def test_the_standing_push_goes_once_the_wheels_are_driven(rolling):
    """What frees a standing motor carries a rolling one past its angle: the addition goes with the first speed."""
    d = math.radians
    p, q, t = stand(0.0, d(-5.3), d(5.36))
    assert p.push > d(3.0)
    worst = 0.0
    for k in range(200):
        cmd, t = p.step(t, 0.0, q, True), t + DT
        q = motor(q, cmd, d(5.36), rolling=k > 2) if rolling == 0.25 else motor(q, cmd, d(5.36) * (0.5 if k > 2 else 1.0))
        worst = max(worst, abs(q))
    assert worst <= d(2.5) and abs(q) <= d(1.1), (math.degrees(worst), math.degrees(q))


def test_the_whole_standing_push_goes_back_before_any_is_kept():
    """Codex r2 P2-3: a motor still short as the leg starts drives without the standing addition first."""
    d = math.radians
    p, q, t = stand(0.0, d(-5.0), d(60.0))
    assert p.push == pytest.approx(MOST_RAD)
    seen = []
    for _ in range(60):
        t += DT
        p.step(t, 0.0, q, True)
        seen.append(p.push)
    assert min(seen[:8]) < 1e-9 and d(2.0) < seen[-1] < d(3.0)  # gone in 0.3 s, then 1 deg/s for what stays missing


def test_nothing_measured_adds_nothing():
    p = SteerPush()
    assert [p.step(t / 10, 0.1, None, False) for t in range(60)] == [0.1] * 60 and not p.as_is
