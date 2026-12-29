"""A pallet let down onto a platform by the lift's drive time: when it counts as down, and the little way up before the
forks leave it. The rule and its values for the operating run and for ``tools/hwday/pallet_put.py`` alike (#1196). That
the forks stand on something is told by the lift's current (``Touch``)."""

from __future__ import annotations

from dataclasses import dataclass

ROOM_ABOVE_M = 0.0125  # above the blades in the bundled pallet's openings: raised by less, the forks do not lift it again
FLOAT_M = 0.010  # up again off the platform before the way out, not to drag it along
OVER_M, SLOW = 0.03, 0.85  # the count's own error: this much, and the lift as slow as this share of its table


# All the way down (height 0) is the end of the lift's own rail: the blades do not reach the floor there but hang a little over it (user
# 2026-12-29). Onto a platform the blades meet it first, that much lower than its height, and what presses on then lifts the truck.
UNDER_BLADES_M = 0.004  # estimated: the camera had the forks 24 to 26 mm up as they met a 30 mm board, twice; never measured by ruler
# Lowering, the motor draws 0.5 to 0.7 A at duty 0.6, a pallet on the forks or not (0.91 A at the most, 850 rows), once its start is
# over; at the rail's end or on something it goes up from there without end, to 5.4 A in 0.4 s (truck 2026-12-29, twelve lowerings). Waited for 3 A
# as until then, the blades were pressed on a platform's edge until the truck's front came off the floor.
TOUCH_MA, TOUCH_US, START_US = 1200, 40_000, 200_000


class Touch:
    """Rows of one motor, in order: ``held`` once the lowering's current has been up for ``TOUCH_US``, its start left out."""

    def __init__(self, gap_us: int):
        self.gap_us, self.on_us, self.up_us, self.last_us = gap_us, None, None, None

    def row(self, now_us: int, lowering: bool, ma: float | None) -> bool:
        """``ma`` None: the current was not measured."""
        if self.last_us is not None and not 0 <= now_us - self.last_us <= self.gap_us:
            self.on_us = self.up_us = None
        self.last_us = now_us
        if not lowering:
            self.on_us = self.up_us = None
            return False
        self.on_us = now_us if self.on_us is None else self.on_us
        up = ma is not None and abs(ma) >= TOUCH_MA and now_us - self.on_us >= START_US
        self.up_us = None if not up else now_us if self.up_us is None else self.up_us
        return self.held

    @property
    def held(self) -> bool:
        return self.up_us is not None and self.last_us - self.up_us >= TOUCH_US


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
    off = counted_m - max(0.0, platform_m - UNDER_BLADES_M)
    return OnPlatform(bool(felt), off, bool(felt) and abs(off) <= slack_m(from_m))
