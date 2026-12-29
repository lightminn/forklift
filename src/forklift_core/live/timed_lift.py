"""The autonomous loop's lift when the board has no lift encoder (docs/plans/2026-12-17-lift-by-drive-time.md 4).

One place answers "how high are the forks" (:meth:`TimedLift.of`): the encoder while it reads, else the height estimated
from the drive time -- the one of that STATE, never the current one for an older STATE. :meth:`TimedLift.step` turns a
goal height into presses. A lift never read starts at 0: the operator starts with the forks down, and is told so. Later
the floor is known only from the operator's confirmation (:meth:`TimedLift.floor`): a press the board ended early is no
evidence of it. With no measured table nothing here is active."""

from __future__ import annotations

import math
from collections import OrderedDict

from forklift_core.mcu_link.messages import FaultFlag, Mode
from forklift_core.plant.lift_timed import (
    H_CHANNEL, LOWER_EXTRA_S, LOWER_FACTOR, REPORT_GAP_US, SPEED_ERROR, LiftPress, LiftTimedEstimator,
)
from forklift_core.plant.put_down import Touch

AT_GOAL_M = 0.004  # no press for less: a tick's worth of travel either way
RELEASE_US = 150_000  # H off this long between two presses: the board has had a frame without the bit
PRESS_US = 3_200_000  # a press asked for this long has ended on the board (its cap is 3 s), seen or not
EXTRA_PRESSES = 4  # presses the board ended early, over the ones the time needs
TIME_FACTOR = 2.0  # a drive asked for this much longer than its height needs at the measured speed is over
KEEP_STATES = 1000
NEAR_M = 0.02  # a way so short from a known height may end over the reckoned limit
# A lowering ends when the forks stand on something (``plant/put_down.py`` Touch); the way to the very top, when the motor is held there:
# the H current this high this long.
HELD_MA = 3000
HELD_US = 150_000
# The top holds the motor the same way: 0.6 to 1.5 A on the way up, 5.2 A there (truck 2026-12-22 to -29).
SHORT_OF_FLOOR_M = 0.02  # held further above the floor than this and the count's own error: told as a short drive


class TimedLift:
    def __init__(self, table, *, duty_sign: int = 1):
        self.table = table
        self.est = None if table is None else LiftTimedEstimator(table, duty_sign=duty_sign)
        self.press = LiftPress() if table is None else LiftPress(table.up_duty, table.down_duty, table.reverse)
        self.active = False
        self.lost = False  # the encoder read in this run and then stopped
        self.short = False  # the last drive ended before the time it needed
        self.landed_m: float | None = None  # the height counted where the last lowering was held; None: nothing held it
        self.sensed = False  # the lift's current was measured in the last lowering: not feeling the end says something
        self.support_m = 0.0  # what the forks are lowered onto, over the floor: held there is no short drive
        self._cut_arm: tuple | None = None
        self._read: float | None = None
        self._heights: OrderedDict = OrderedDict()
        self._drive: dict | None = None
        self._boot: int | None = None
        self.waived = False  # C11's reading against the tape was waived for this run (``lift_by_time``)
        self._loaded, self._volts = False, None

    @property
    def source(self) -> str:
        return "drive_time" if self.active else "encoder"

    @property
    def height_m(self) -> float | None:
        return self.est.height_m if self.active else self._read

    @property
    def error_m(self) -> float:
        return self.est.error_m if self.active else 0.0

    @property
    def unproven(self) -> bool:
        """The encoder reads now, in a run that started without it: nothing has held its reading against the tape."""
        return self.waived and not self.active

    def floor(self) -> float:
        """The operator confirmed the forks on the floor: in the question after a lowering, or by starting a mission."""
        return self.stands_at(0.0)

    def stands_at(self, height_m: float) -> float:
        """The operator confirmed the forks at that height (the floor, or the support a pallet was put down on).
        Returns how far the height given out was off. The forks did not move: the heights kept for the earlier STATEs
        move with it, or a stand would read as a lift that moved. While the encoder reads only the count behind it
        starts again."""
        self._drive, self.short, self.landed_m = None, False, None
        off = float(self.est.height_m or 0.0) - float(height_m) if self.active else 0.0
        if self.est is not None:
            self.est.set_height(height_m)
        if off:
            for key, h in self._heights.items():
                self._heights[key] = None if h is None else h - off
        return off

    def again(self) -> bool:
        """The drive that ended before its time goes on with what is left of it. False: there is none."""
        d, self.short = self._drive, False
        if d is not None and d["ended"]:
            moved = self.est.moved_m
            d.update(need_m=d["need_m"] - (moved - d["from_m"]), from_m=moved, phase="release", ran=False, presses=0,
                     ended=False, cut_us=None, spent_us=0, touch=Touch(REPORT_GAP_US))
            d["cap_us"] = self._cap_us(d)
        return d is not None

    def press_on(self) -> bool:
        """A lowering that is over, with nothing to say the forks stand on the floor: what is left of it, and the time
        over the height again (:data:`LOWER_EXTRA_S`)."""
        on, d = self.again(), self._drive
        if d is not None and d["way"] < 0:
            self.landed_m = None
            d["need_m"] = max(0.0, d["need_m"]) + LOWER_EXTRA_S * d["speed"]
            d["cap_us"] = self._cap_us(d)
        return on

    def let_go(self) -> None:
        """This tick's frame holds the axes for the loop's own reasons (a late map, a slow tick, the wheels): a press it
        ends is not one the board ended, and the time until the next :meth:`step` is not the drive's."""
        d = self._drive
        if d is None or d["ended"]:
            return
        d["held"] = True
        if d["phase"] == "press" and not d["sent"]:  # refused at its first byte: asked for afresh, soft start and all
            d.update(phase="release", presses=d["presses"] - 1)

    def wrote(self, press: bool) -> None:
        """A drive or a hold went out whole, with a press or without. Only a hold that went out ends a press."""
        d = self._drive
        if d is not None and d["phase"] == "press":
            if press:
                d["sent"] = True
            elif d["sent"] and (d["ran"] or d["cut_us"] is None):  # not run yet: the first hold is what may overtake it
                d["cut_us"] = d["at_us"]

    def observe(self, state, *, loaded: bool, volts: float | None = None) -> None:
        """Every STATE, in order."""
        self._loaded, self._volts = bool(loaded), volts
        reads = not (FaultFlag(int(state.fault_flags)) & FaultFlag.LIFT_SENSOR_INVALID) and math.isfinite(state.lift_m)
        arm = (int(state.boot_id), int(state.arm_gen))
        if self.est is None:
            self._read = float(state.lift_m) if reads else None
            return
        if not reads and state.mode == Mode.ARMED:
            self._cut_arm = arm  # the board keeps the axis cut for this arming
        if self._boot is not None and self._boot != arm[0]:
            self._drive = None  # its times are the last boot's
        self._boot = arm[0]
        was = self.active
        self.active = not reads or self._cut_arm == arm
        if self.active and not was:
            if self._read is not None and not self.waived:  # waived: a reading nothing has held against the tape
                self.est.set_height(max(0.0, self._read))  # the encoder's zero may sit a little off the floor
                self.lost = True
            elif self.est.height_m is None:
                self.est.set_height(0.0)  # never read: the forks start on the floor, as the operator is told
            self._drive = None
        self._read = float(state.lift_m) if reads and not self.active else None
        h = self.est.feed(state, loaded=self._loaded, volts=volts)
        if not self.active:
            self._drive = None
            return
        self._heights[(int(state.boot_id), int(state.mcu_time_us))] = h
        while len(self._heights) > KEEP_STATES:
            self._heights.popitem(last=False)
        d = self._drive
        if d is not None:
            self._track(d, state)

    def of(self, state) -> float:
        """The fork height at ``state``; NaN when it is not known."""
        key = (int(state.boot_id), int(state.mcu_time_us))
        if key in self._heights:
            h = self._heights[key]
        elif self.active and (not self._heights or key[1] > next(reversed(self._heights))[1]):
            h = self.est.height_m  # newer than the last one observed
        else:
            h = state.lift_m
        return math.nan if h is None else float(h)

    # ------------------------------------------------------------------ the presses
    def _goal(self, goal_m: float) -> float:
        """The very top is a goal of its own, driven to until it holds the motor. Any other stays where the count is sure to be
        below it, save a little way from where the forks are known to stand (off a high platform)."""
        g, limit = max(float(goal_m), 0.0), self.table.raise_limit_m
        if self._top(g):
            return self.table.top_m
        if g <= limit or self._drive is not None and self._drive["asked"] == g:
            return g if g <= limit else self._drive["goal"]
        near = self.est.height_m is not None and abs(g - self.est.height_m) <= NEAR_M and self.est.error_m <= AT_GOAL_M
        return g if near and g < self.table.top_m else limit

    def _top(self, goal_m: float) -> bool:
        return abs(float(goal_m) - self.table.top_m) < 1e-6

    def _start(self, goal: float, asked: float, now_us: int) -> dict:
        h = self.est.height_m
        way = 1 if goal > h else -1
        need, speed = abs(goal - h), self.table.speed(way, loaded=self._loaded, volts=self._volts)
        if goal == 0.0:
            need = need * LOWER_FACTOR + LOWER_EXTRA_S * speed  # to the floor whatever the errors of both ways
        elif way > 0 and self._top(goal):
            need = need / (1.0 - SPEED_ERROR) + LOWER_EXTRA_S * speed  # there though the lift is slow, felt or not
        each = max(0.5, PRESS_US * 1e-6 - 0.2 - self.table.start_delay_s)
        self.short, self.landed_m, self.sensed = False, None, False
        d = {"goal": goal, "asked": max(float(asked), 0.0), "way": way, "need_m": need, "from_m": self.est.moved_m, "phase": "release",
             "since_us": now_us, "ran": False, "presses": 0, "max": math.ceil(need / speed / each) + EXTRA_PRESSES,
             "ended": False, "held_us": None, "seen_us": None, "speed": speed, "held": False, "cut_us": None,
             "sent": False, "spent_us": 0, "at_us": now_us, "ma": [], "touch": Touch(REPORT_GAP_US)}
        d["cap_us"] = self._cap_us(d)
        return d

    def _cap_us(self, d: dict) -> int:
        """The time a drive may be asked for in all: from the height left and the measured speed, with every press's
        start and the gap before it (held ticks apart: :meth:`let_go`)."""
        return round(1e6 * (TIME_FACTOR * max(0.0, d["need_m"]) / d["speed"] + d["max"] * self.table.start_delay_s)
                     + d["max"] * 2 * RELEASE_US)

    def _track(self, d: dict, state) -> None:
        """One STATE of the drive under way."""
        now, on = int(state.mcu_time_us), int(state.duty_e4[H_CHANNEL]) != 0
        last, d["at_us"] = d.get("at_us", now), now
        if d["ended"]:
            return
        d["spent_us"] += 0 if d["held"] else max(0, now - last)
        if d["way"] < 0 and d["phase"] in ("press", "release") and (self._touched(d, state, on) or d["touch"].cut and not on):
            d.update(phase="off", since_us=now)  # the operator's look at the forks, not this, says it is the floor
            self.landed_m = float(self.est.height_m)
            self.short = d["goal"] > 0.0 or (not self.support_m > 0.0
                                             and self.est.height_m > self.est.error_m + SHORT_OF_FLOOR_M)
        elif (d["phase"] == "press" and d["way"] > 0 and self._top(d["goal"]) and self._held(d, state, on, self._top_ma(d))
              and self.est.height_m >= self.table.raise_limit_m - SHORT_OF_FLOOR_M):
            d.update(phase="off", since_us=now)
            self.est.set_height(self.table.top_m)
        elif d["phase"] == "press":
            if self.est.moved_m - d["from_m"] >= d["need_m"]:
                d.update(phase="off", since_us=now)
            elif (d["ran"] and not on) or now - d["since_us"] >= PRESS_US:
                # the board ended it, or a hold of the loop's that went out just before: that one is not counted
                ours = not on and d["cut_us"] is not None and now - d["cut_us"] <= RELEASE_US
                d.update(phase="release", since_us=now, presses=d["presses"] - ours, cut_us=None)
            elif not d["ran"] and not on and d["cut_us"] is not None and now - d["cut_us"] >= RELEASE_US:
                d.update(phase="release", since_us=d["cut_us"], presses=d["presses"] - 1)  # the hold overtook it
            d["ran"] = d["ran"] or on
        if d["phase"] in ("release", "off"):
            if on:
                d["since_us"] = now
            elif d["phase"] == "off" or self.est.moved_m - d["from_m"] >= d["need_m"]:
                d["ended"] = True
            elif d["presses"] >= d["max"] or d["spent_us"] >= d["cap_us"]:
                d["ended"], self.short = True, True

    def _touched(self, d: dict, state, on: bool) -> bool:
        """The lowering forks stand on something by this STATE."""
        sensed = not FaultFlag(int(state.fault_flags)) & FaultFlag.CURRENT_SENSE_INVALID  # else the last one, repeated
        self.sensed = self.sensed or on and sensed
        touch = d["touch"]
        return touch.row(int(state.mcu_time_us), on, int(getattr(state, "current_ma", (0, 0, 0, 0))[H_CHANNEL]) if sensed else None)

    def _held(self, d: dict, state, on: bool, least_ma: float = HELD_MA) -> bool:
        """The motor has been held for :data:`HELD_US` by this STATE, on currents measured without a hole."""
        now, last = int(state.mcu_time_us), d["seen_us"]
        d["seen_us"] = now
        if last is None or now - last > REPORT_GAP_US:
            d["held_us"] = None
        sensed = not FaultFlag(int(state.fault_flags)) & FaultFlag.CURRENT_SENSE_INVALID  # else the last one, repeated
        self.sensed = self.sensed or on and sensed
        ma = abs(int(getattr(state, "current_ma", (0, 0, 0, 0))[H_CHANNEL]))
        if on and sensed and d["way"] > 0:
            d["ma"].append(ma)
        if not on or not sensed or ma < least_ma:
            d["held_us"] = None
            return False
        if d["held_us"] is None:
            d["held_us"] = now
        return now - d["held_us"] >= HELD_US

    @staticmethod
    def _top_ma(d: dict) -> float:
        """A motor held at the top draws twice what this way up did, and :data:`HELD_MA`: what a loaded one draws was never
        measured. Not told apart, the drive goes on for its time, and is there by then."""
        ma = sorted(d["ma"])
        return max(HELD_MA, 2 * ma[len(ma) // 2]) if len(ma) >= 25 else math.inf

    def step(self, goal_m: float, state, way: int):
        """The frame that takes the forks to ``goal_m`` now, ``(lift_mode, duty)``; None: no press (there, between two,
        or the goal lies against ``way``, +1 up or -1 down: what the stage does). Asked only with the wheels standing."""
        if not self.active or self.est.height_m is None or self.done(goal_m, way):
            return None
        goal, now = self._goal(goal_m), int(state.mcu_time_us)
        d = self._drive
        if d is not None:
            d["held"] = False
        if d is None or d["goal"] != goal:
            d = self._drive = self._start(goal, goal_m, now)
            if int(state.duty_e4[H_CHANNEL]) == 0:
                d["since_us"] = now - RELEASE_US  # nothing was running: the first press needs no gap
        if d["ended"] or d["phase"] == "off":
            return None
        if d["phase"] == "press" and not d["ran"] and d["cut_us"] is not None:
            return None  # a hold followed it before the motor was seen on: it shows itself, or begins afresh
        if d["phase"] == "release":
            if int(state.duty_e4[H_CHANNEL]) != 0 or now - d["since_us"] < RELEASE_US:
                return None
            d.update(phase="press", since_us=now, ran=False, sent=False, presses=d["presses"] + 1, cut_us=None,
                     held_us=None, seen_us=None)
        return self.press.frame(d["way"], (now - d["since_us"]) * 1e-6)

    def done(self, goal_m: float, way: int) -> bool:
        """The drive to ``goal_m`` is over and H is off (``short``: it ended before its time), or none was needed
        (``way`` as ``step``: forks already past the goal are not brought back)."""
        if not self.active or self.est.height_m is None:
            return False
        goal, d = self._goal(goal_m), self._drive
        if d is not None and d["goal"] == goal and d["way"] == way:
            return d["ended"]
        return (goal - self.est.height_m) * way <= AT_GOAL_M

    def limit_s(self) -> float:
        """The longest the drive under way may be asked for (its last press ends at most :data:`PRESS_US` later)."""
        d = self._drive
        return 0.0 if d is None else (d["cap_us"] + PRESS_US) * 1e-6
