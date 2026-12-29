"""The fork height from the lift's drive time, for a lift without its encoder (docs/plans/2026-12-17-lift-by-drive-time.md
3). No input or output: the caller feeds every STATE and asks for the height.

The time is the board's own: the H duty STATE reports, over ``mcu_time_us``. The speeds are the site's
(``config/real/lift_timed.yaml``), measured at the press duties written beside them. An estimate is never an encoder value:
callers keep it apart from ``STATE.lift_m`` and say where it came from."""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path

import yaml

LIFT_TIMED_YAML = Path(__file__).resolve().parents[3] / "config" / "real" / "lift_timed.yaml"
H_CHANNEL = 3  # duty_e4: 0 L, 1 R, 2 M, 3 H
SPEED_ERROR = 0.15  # how far the real speed may be from the measured one (the plan's working figure)
LOWER_FACTOR = 1.4  # over 1.15 / 0.85: raised 15 % too far and lowering 15 % slow still reaches the floor
LOWER_EXTRA_S = 0.5
REPORT_GAP_US = 100_000  # STATE is 100 Hz: a longer hole is not filled in
DUTY_TOL_E4 = 50  # a reported duty further than this from the measured one: the speeds are another duty's
VOLTS_RATIO = (0.7, 1.3)  # a battery reading outside this is no battery of this truck: clipped

BOARD_DOWN_DUTY = 0.06  # the board's own lowering duty (board_config.c lift_lower): asked for as 0, it keeps the board's
# bottom-current stop, which a duty given by the host does without
# A press's soft start (lead 2026-12-21; a step to duty 0.5 once reset the Jetson, bench 2026-11-30): a larger duty is
# asked for from here up, in the DRIVEs, by the console and the autonomous loop alike -- the measured start delay has it
# in. It softens the start only: a stalled motor still draws its stall current at the duty reached.
PRESS_SOFT_DUTY = 0.35
PRESS_RAMP_PER_S = 1.0  # bench_limits.HOLD_SLEW_DEFAULT's rate
RAMP_LATE_S = 0.2  # how far a report may lag the ramp and still be a soft start


@dataclass(frozen=True)
class LiftPress:
    """What a press asks of the board (DRIVE flags bit1 / bit2, its duty in ``lift_m``)."""

    up_duty: float = 0.15
    down_duty: float = BOARD_DOWN_DUTY
    reverse: bool = False  # the motor is wired the other way: up is the board's lowering

    def frame(self, direction: int, held_s: float = math.inf) -> tuple[str, float]:
        """``(lift_mode, duty)`` of the port's command that moves the forks up (+1) or down (-1), ``held_s`` into the
        press."""
        duty = self.up_duty if direction > 0 else self.down_duty
        mode = "raise" if (direction > 0) != self.reverse else "lower"
        if direction < 0 and not self.reverse and duty == BOARD_DOWN_DUTY:
            return mode, 0.0
        return mode, min(duty, PRESS_SOFT_DUTY + PRESS_RAMP_PER_S * max(0.0, held_s))


@dataclass(frozen=True)
class LiftTimedTable:
    up_mps: float
    down_mps: float
    top_m: float
    up_duty: float = 0.15
    down_duty: float = BOARD_DOWN_DUTY
    reverse: bool = False
    loaded_up_mps: float | None = None  # None: the bare forks' speed
    loaded_down_mps: float | None = None
    start_delay_s: float = 0.0
    battery_v: float | None = None
    sink_m_per_min: float | None = None
    floor_delay_s: float = 0.0  # more of the same, once, for forks that stood on the floor: the slack wound off there

    def speed(self, direction: int, *, loaded: bool, volts: float | None) -> float:
        """The size of the fork speed going up (+1) or down (-1)."""
        empty, load = (self.up_mps, self.loaded_up_mps) if direction > 0 else (self.down_mps, self.loaded_down_mps)
        v = load if loaded and load is not None else empty
        if volts is None or self.battery_v is None or not math.isfinite(volts):
            return v
        return v * min(max(volts / self.battery_v, VOLTS_RATIO[0]), VOLTS_RATIO[1])

    @property
    def raise_limit_m(self) -> float:
        """The highest target that stays below the top when the lift runs :data:`SPEED_ERROR` fast."""
        return self.top_m / (1.0 + SPEED_ERROR)

    def drive_s(self, height_m: float, *, loaded: bool, lower: bool = True) -> float:
        """About how long raising to ``height_m`` takes, and (``lower``) lowering from it, the presses' gaps included."""
        out = 0.0
        for way, factor, extra in ((1, 1.0, 0.0), (-1, LOWER_FACTOR, LOWER_EXTRA_S))[:2 if lower else 1]:
            run = height_m / self.speed(way, loaded=loaded, volts=None) * factor + extra
            run += self.floor_delay_s if way > 0 else 0.0
            out += run + math.ceil(run / 2.5) * (self.start_delay_s + 0.5)
        return out

    def raise_s(self, rise_m: float, *, loaded: bool, volts: float | None) -> float:
        """The drive time of one press that raises the forks ``rise_m``, not from the floor (``floor_delay_s``)."""
        return self.start_delay_s + max(0.0, rise_m) / self.speed(1, loaded=loaded, volts=volts)

    def top_s(self, height_m: float, *, loaded: bool, volts: float | None) -> float:
        """The drive time that has the forks at the very top from ``height_m``, :data:`SPEED_ERROR` slow too: the motor is held
        there for what is over (1.0 s at 5.6 A on the truck, 2026-12-22, no fault)."""
        return self.raise_s((self.top_m - height_m) / (1.0 - SPEED_ERROR), loaded=loaded, volts=volts) + LOWER_EXTRA_S

    def lower_s(self, height_m: float, *, loaded: bool, volts: float | None) -> float:
        """The drive time of one press that puts forks estimated at ``height_m`` on the floor, errors included."""
        down = max(0.0, height_m) / self.speed(-1, loaded=loaded, volts=volts)
        return self.start_delay_s + down * LOWER_FACTOR + LOWER_EXTRA_S


class LiftTimedEstimator:
    """``duty_sign``: the board's sign of a raising duty in STATE (vehicle.yaml ``lift.duty_sign``)."""

    def __init__(self, table: LiftTimedTable, *, duty_sign: int = 1):
        if duty_sign not in (1, -1):
            raise ValueError("duty_sign must be +1 or -1")
        self.table, self.duty_sign = table, -int(duty_sign) if table.reverse else int(duty_sign)
        self.height_m: float | None = None
        self.travel_m = 0.0  # driven since the height was last set
        self.moved_m = 0.0  # all the way the forks were driven, at each moment's speed and battery, past either end too
        self.driven_m = 0.0  # the same with its sign, up less down
        self.uncertain = False  # driven while no report was seen, or the board restarted, since then
        self.duty_differs = False  # driven at another duty than the table's since then: the speeds do not hold
        self._last: tuple | None = None  # (boot_id, mcu_time_us, direction, arm_gen)
        self._press_us = 0
        self._slack_us = 0  # of floor_delay_s, still to be taken up before the forks leave the floor

    def set_height(self, height_m: float) -> None:
        """A height known otherwise: the floor the operator confirmed, or the last the encoder gave."""
        self.height_m, self.travel_m = float(height_m), 0.0
        self.uncertain = self.duty_differs = False
        self._at_floor()

    def _at_floor(self) -> None:
        self._slack_us = round(self.table.floor_delay_s * 1e6) if self.height_m is not None and self.height_m <= 0.0 else 0

    @property
    def error_m(self) -> float:
        return SPEED_ERROR * self.travel_m

    def feed(self, state, *, loaded: bool, volts: float | None = None) -> float | None:
        """One STATE, every one of them in order; the height at that STATE."""
        duty = int(state.duty_e4[H_CHANNEL]) * self.duty_sign
        way = (duty > 0) - (duty < 0)
        if way:
            want = self.table.up_duty if way > 0 else self.table.down_duty
            soft = PRESS_SOFT_DUTY + PRESS_RAMP_PER_S * max(0.0, self._press_us * 1e-6 - RAMP_LATE_S)
            if not 1e4 * min(want, soft) - DUTY_TOL_E4 <= abs(duty) <= 1e4 * want + DUTY_TOL_E4:
                self.duty_differs = True
        boot, now = int(state.boot_id), int(state.mcu_time_us)
        arm = int(state.arm_gen)
        last, self._last = self._last, (boot, now, way, arm)
        if last is None or last[0] != boot or now < last[1]:
            if last is not None:
                self.uncertain = True
            self._press_us = 0
            return self.height_m
        dt = now - last[1]
        if dt > REPORT_GAP_US or arm != last[3]:
            if way or last[2]:
                self.uncertain = True
            self._press_us = 0
            return self.height_m
        if way == 0 or way != last[2]:
            self._press_us = 0  # stopped, or a new press: driven from this report on
            return self.height_m
        delay = round(self.table.start_delay_s * 1e6)
        moved_us = max(0, self._press_us + dt - delay) - max(0, self._press_us - delay)
        self._press_us += dt
        if way > 0:
            taken = min(moved_us, self._slack_us)
            self._slack_us, moved_us = self._slack_us - taken, moved_us - taken
        step = moved_us * 1e-6 * self.table.speed(way, loaded=loaded, volts=volts)
        self.moved_m += step
        self.driven_m += way * step
        if self.height_m is not None and moved_us:
            self.height_m = min(max(self.height_m + way * step, 0.0), self.table.top_m)
            self.travel_m += step
            if way < 0:
                self._at_floor()
        return self.height_m


_KEYS = {"schema", "measured", "up_duty", "down_duty", "reverse", "empty", "loaded", "start_delay_s", "top_m", "battery_v", "sink_m_per_min"}
_OPTIONAL = {"floor_delay_s"}  # left out: 0


def _number(value, name: str, *, zero: bool = False) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) \
            or value < 0 or (value == 0 and not zero):
        raise ValueError(f"lift_timed: {name} must be a {'non-negative' if zero else 'positive'} number")
    return float(value)


def _speeds(entry, name: str) -> tuple[float, float]:
    if not isinstance(entry, dict) or set(entry) != {"up_mps", "down_mps"}:
        raise ValueError(f"lift_timed: {name} must have up_mps and down_mps")
    return _number(entry["up_mps"], f"{name}.up_mps"), _number(entry["down_mps"], f"{name}.down_mps")


def _read(text: str) -> tuple[dict, LiftPress]:
    try:
        data = yaml.safe_load(text)
    except yaml.YAMLError as error:
        raise ValueError(f"lift_timed: {error}") from error
    if not isinstance(data, dict) or data.get("schema") != "lift_timed/1" or set(data) - _OPTIONAL != _KEYS \
            or not isinstance(data["measured"], bool) or not isinstance(data["reverse"], bool):
        raise ValueError("lift_timed: not a lift_timed/1 file")
    duties = {k: _number(data[k], k) for k in ("up_duty", "down_duty")}
    if max(duties.values()) > 1.0:
        raise ValueError("lift_timed: a duty is at most 1")
    return data, LiftPress(**duties, reverse=data["reverse"])


def parse_lift_press(text: str) -> LiftPress:
    """The presses' duties, measured or not."""
    return _read(text)[1]


def parse_lift_timed(text: str) -> LiftTimedTable | None:
    """The table, None while the file says it is not measured; ValueError for anything wrong in it."""
    data, press = _read(text)
    if not data["measured"]:
        return None
    up, down = _speeds(data["empty"], "empty")
    l_up, l_down = (up, down) if data["loaded"] is None else _speeds(data["loaded"], "loaded")
    optional = {k: None if data[k] is None else _number(data[k], k, zero=k == "sink_m_per_min")
                for k in ("battery_v", "sink_m_per_min")}
    return LiftTimedTable(up_mps=up, down_mps=down, loaded_up_mps=l_up, loaded_down_mps=l_down,
                          start_delay_s=_number(data["start_delay_s"], "start_delay_s", zero=True),
                          floor_delay_s=_number(data.get("floor_delay_s", 0.0), "floor_delay_s", zero=True),
                          top_m=_number(data["top_m"], "top_m"), up_duty=press.up_duty, down_duty=press.down_duty,
                          reverse=press.reverse, **optional)


def load_lift_timed(path: Path | str = LIFT_TIMED_YAML) -> LiftTimedTable | None:
    return parse_lift_timed(Path(path).read_text(encoding="utf-8"))
