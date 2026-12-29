"""A pallet let down onto a platform by the lift's drive time: when it counts as down, and the little way up before the
forks leave it. The rule and its values for the operating run and for ``tools/hwday/pallet_put.py`` alike (#1196). That
something holds the motor is ``live/timed_lift.py``'s ``HELD_MA`` for ``HELD_US``."""

from __future__ import annotations

from dataclasses import dataclass

ROOM_ABOVE_M = 0.0125  # above the blades in the bundled pallet's openings: raised by less, the forks do not lift it again
FLOAT_M = 0.010  # up again off the platform before the way out, not to drag it along
OVER_M, SLOW = 0.03, 0.85  # the count's own error: this much, and the lift as slow as this share of its table


def put_limit_m(table) -> float:
    """The highest platform a pallet is put down on: ``OVER_M`` under the forks at the very top, which holds the motor there."""
    return table.top_m - OVER_M


def raised_for_m(table, platform_m: float) -> float:
    """How high the forks go to put one down there: over it by the count's own error, or all the way to the top."""
    high = (platform_m + OVER_M) / SLOW
    return high if high <= table.raise_limit_m else table.top_m


def slack_m(high_m: float) -> float:
    """What the drive time alone may be off by after a way of ``high_m``."""
    return OVER_M + (1.0 / SLOW - 1.0) * high_m


@dataclass(frozen=True)
class OnPlatform:
    felt: bool  # something held the motor
    off_m: float  # where the count had the forks then, over the platform's height as told
    sure: bool  # felt, and there; else it counts as down with a word of caution


def on_platform(*, felt: bool, driven: bool, counted_m: float, platform_m: float, from_m: float) -> OnPlatform | None:
    """A lowering from ``from_m`` that was to end on a platform ``platform_m`` high. Wherever it was felt the pallet is
    down, and if it was not felt at all though all of the way was driven (``driven``). None: not known, a person looks."""
    if not (felt or driven):
        return None
    off = counted_m - platform_m
    return OnPlatform(bool(felt), off, bool(felt) and abs(off) <= slack_m(from_m))
