"""The lift's homing on the bench (lead 2026-12-02): there is no lower limit switch, so the bottom is where the lift
motor's KTH count slows (or stands) while the lift's current has risen.

One KTH measuring duty run on H (one arming), the duty from the host as a speed run's: down at a low speed (the speed
loop of bench_speed on the KTH cumulative count, its output capped low; the board's current limit, bench16, cuts it
further), the bottom judged, then the output brought down to the smallest step and over to the other side -- never a
zero COMMISSION in between, which would end the run (contract 8.3; Codex home design P1) -- up by a set count, and
down to the run's end zero. The origin is the count the lift rests at after the run (the console's rest position),
never the pressed bottom.

Bottom (lead 2026-12-03, from the user: the lift's bottom is plastic -- it does not stop dead but meets a growing
resistance, and the count goes on moving a little at the bottom): over at least ``still_s`` of consecutive valid
samples, the lift's mean current is at ``bottom_a`` or more or the board's current limit held at least half the
window's pairs, and

- "slowed": the window's motion (the count's path through a +-1 backlash: the sensor's dither is no motion, a
  reversal or a to-and-fro is) is under ``slow_ratio`` of this run's free descent -- measured, never borrowed from
  the asked speed: the fastest of the latest FREE_RECENT ``still_s`` blocks on the way down, once two or more were
  seen, kept from the first block under FREEZE_SHARE of them on (the lift began to slow) -- the speed just before
  anything slowed the lift, not a start's overshoot it settled from; each block's speed the median of its samples' pairwise
  slopes (one count off moves it little, also with sparse pairs), capped at the asked speed, counted once at
  FREE_FLOOR of the asked speed or more. Valid pairs the screen accepts none of for SCREEN_STALE_US are stale.
  Every sample passes a spike screen a sample or two late: a spike off the line between its neighbours is left out
  of the window, the blocks and the back-off's end, so one bad count neither passes the ratio nor becomes the judged
  count nor ends the back-off; a window or block with more than one sample left out is no evidence;
- "standing", without a measured free descent (a start at the bottom, a slow breakaway, a short approach, a lift
  too slow at this cap): after ``2 x still_s`` of board time from the first count, the count stays within
  STILL_COUNTS -- the old rule.

The free descent is what the lift reached: from a short approach it is below the asked speed, and a bottom that
creeps on faster than ``slow_ratio`` of it is not found (the run presses at the cap until its time) -- start well
above the bottom (two turns or more at the defaults) and from the same count each time.

A creep slower than the ratio with the current up is a bottom; a duty too low to draw current is not; a hand slowing
the lift to under the ratio with the current up is read as a bottom too (the rule cannot tell a hand from the
plastic -- run it with nothing held), and so is a load that jams the lift on its way down until the board's current
limit slows it under the ratio: any resistance that does that is taken for the bottom and gives an origin (a
decision, Codex soft r4 P2-2: the lead's rule counts the limit as the current's rise, and nothing tells the two
apart; the result's travel and currents show it). Nothing is judged in the run's end ramp (the slowing there is the ramp's own).
Every value is a starting proposal (lead: provisional, set after the user's measurements; the lift motor's stall
current at the cap is not measured yet, so ``bottom_a`` starts low) and a field on the screen.

The back-off's target is ``backoff`` counts up from the count at the judgement, whatever the lift pressed on after it
in the turn-round; the origin is the measured rest after that back-off, its ramp and settling. How far the plastic was
pressed at the judgement moves the origin by as much; with a very soft bottom the origin can sit below the first
contact (model: softness 1,200 counts, the origin about 890 counts under it). Judging at the first slowing rather
than at a full stall keeps that press small.

Directions: ``down_sign`` is the duty sign that lowers the lift (not yet measured on H: a field, kept visible);
``count_sign`` the count's sign for a positive duty. The protections stay the bench's own: STOP, link, overcurrent,
the driver's, time; a homing that finds no bottom by its time ends as such. One watch while running (lead
2026-12-03): in the first ``DIRECTION_S`` from the first valid count, a count that moves more than
``DIRECTION_COUNTS`` against the declared way down (``down_sign`` x ``count_sign``) ends the run at once as
``home_wrong_direction``. It reads the count only: it catches a count that answers the duty the other way round, not
a ``down_sign`` that is wrong while ``count_sign`` is right (then the count moves the declared way while the lift
rises); the lift's height has no measured origin or sign yet (s10_preconditions C11).
"""

from __future__ import annotations

from dataclasses import dataclass, field

from forklift_core.plant import bench_speed as bsp

CPR = 4096  # the KTH on the lift motor shaft (bench_limits.KTH_COUNTS_PER_TURN)
CAP_DEFAULT = 0.06
ILIM_DEFAULT_A = 1.5
RPS_DEFAULT = 2.0  # motor shaft rev/s, down and back
SECONDS_DEFAULT = 10.0
STILL_S_DEFAULT = 0.3
BACKOFF_TURNS_DEFAULT = 0.5  # 2048 counts
SLOW_RATIO_DEFAULT = 0.2  # the motion over still_s below this share of the free speed: slowed by the bottom
FREE_FLOOR = 0.25  # a free descent counts once it reaches this share of the asked speed
FREE_CAP = 1.0  # no block counts faster than the asked speed: a start's overshoot above it is no free descent (Codex
# soft r1 P2-2, r7 P2-1)
FREE_RECENT = 3  # the free descent is the fastest of this many latest blocks
FREEZE_SHARE = 0.7  # a block slower than this share of them: the lift began to slow, the free descent is kept
DROPPED_MAX = 1  # a window or block with more samples left out by the spike screen is no evidence (r7 P2-2)
LIMITED_SHARE = 0.5  # the board's current limit on at least this share of the window's pairs stands for the current
STILL_COUNTS = 8  # without a free descent: at most this many counts over still_s (the old standing rule)
COUNT_NOISE = 1  # counts the window's motion lets pass (the sensor's +-1)
BLOCK_MIN_SAMPLES = 5  # a block with fewer samples at distinct times sets no free descent (Codex soft r4 P2-1)
BLOCK_FIT = 0.1  # ... nor one with a sample off its line by more than this share of its travel (r5 P2)
BLOCK_FIT_MIN = 16  # ... or than this many counts, whichever is more
BLOCK_STEADY = 0.2  # ... nor one whose two halves' speeds differ by more than this share (not a steady descent)
SPIKE_COUNTS = 64  # a sample off the line between its neighbours by more than this is a spike, kept out of blocks
BOTTOM_A_DEFAULT = 0.3  # A: the lift's mean current over the still window at the bottom, at least (not measured)
GAP_S = 0.05  # two samples further apart than this (board time) break the stand-still window
GAP_US = 50_000  # the same in board microseconds (whole numbers: Codex soft r2 P3)
SCREEN_STALE_US = 150_000  # valid pairs the spike screen accepts none of for longer: the count is not known
CAP_MAX = 0.3
ILIM_MAX_A = 5.0  # the overcurrent latch
BACKOFF_TURNS_MAX = 10.0
SECONDS_MAX = 60.0
DIRECTION_S = 0.3  # the start's direction watch (lead 2026-12-03)
DIRECTION_COUNTS = 16  # counts against the way down in it: past a sensor's +-1 and a gear's backlash
WATCH_GAP_S = 0.05  # the origin's continuity watch: the longest board-time gap between two pairs after the bottom


def _backlash_path(xs: list, band: int) -> int:
    """The path length of ``xs`` seen through a backlash of +-``band``: a follower moves only when a value leaves
    the band about it, and then just to the band's edge."""
    y, path = xs[0], 0
    for x in xs[1:]:
        if x > y + band:
            path += x - band - y
            y = x - band
        elif x < y - band:
            path += y - (x + band)
            y = x + band
    return path


def _theil_sen(pts: list) -> float | None:
    slopes = [(y2 - y1) / (x2 - x1) for i, (x1, y1) in enumerate(pts) for x2, y2 in pts[i + 1:] if x2 > x1]
    return _median(slopes) if slopes else None


def _slope(samples: list) -> float | None:
    """A block's speed for the free descent, counts per second: the Theil-Sen slope of its (t_us, count) samples (the
    median of every pair's slope, the counts unwrapped from the first). None -- no free descent from this block --
    when the block is not a steady descent: its two halves' slopes differ by more than BLOCK_STEADY of the larger, or
    a sample sits off the whole line by more than BLOCK_FIT of the block's travel (or BLOCK_FIT_MIN counts). Where
    the speed changes in a block one count off could still move the median (Codex soft r5 P2); a steady block with a
    bad count under these bounds moves the speed by about BLOCK_FIT at most."""
    t0, c0 = samples[0]
    pts = [((t - t0) / 1e6, bsp.counts_diff(c, c0)) for t, c in samples]
    m = _theil_sen(pts)
    if m is None:
        return None
    mid = 0.5 * pts[-1][0]
    halves = [_theil_sen([p for p in pts if p[0] <= mid]), _theil_sen([p for p in pts if p[0] >= mid])]
    if None in halves or abs(halves[0] - halves[1]) > BLOCK_STEADY * max(abs(halves[0]), abs(halves[1])):
        return None
    b = _median([y - m * x for x, y in pts])
    travel = abs(m) * pts[-1][0]
    if max(abs(y - (m * x + b)) for x, y in pts) > max(BLOCK_FIT_MIN, BLOCK_FIT * travel):
        return None
    return m


def _median(xs: list) -> float:
    xs = sorted(xs)
    n = len(xs)
    return xs[n // 2] if n % 2 else 0.5 * (xs[n // 2 - 1] + xs[n // 2])


@dataclass
class HomeSettings:
    down_sign: int = -1
    count_sign: int = 1
    cap: float = CAP_DEFAULT
    ilim_a: float = ILIM_DEFAULT_A
    rps: float = RPS_DEFAULT
    still_s: float = STILL_S_DEFAULT
    slow_ratio: float = SLOW_RATIO_DEFAULT
    backoff_turns: float = BACKOFF_TURNS_DEFAULT
    bottom_a: float = BOTTOM_A_DEFAULT
    kp: float = bsp.KP_DEFAULT
    ki: float = bsp.KI_DEFAULT

    def __post_init__(self) -> None:
        if self.down_sign not in (1, -1) or self.count_sign not in (1, -1):
            raise ValueError("down_sign and count_sign: 1 or -1")
        if not bsp.CAP_MIN <= self.cap <= CAP_MAX:
            raise ValueError(f"cap: {bsp.CAP_MIN:g} to {CAP_MAX:g}")
        if not 0.05 <= self.ilim_a <= ILIM_MAX_A:
            raise ValueError(f"ilim: 0.05 to {ILIM_MAX_A:g} A (the overcurrent latch)")
        if not 0.05 <= self.rps <= 50.0:
            raise ValueError("rps: 0.05 to 50 rev/s")
        if not 0.05 <= self.still_s <= 5.0:
            raise ValueError("still_s: 0.05 to 5 s")
        if not 0.01 <= self.slow_ratio <= 0.9:
            raise ValueError("slow_ratio: 0.01 to 0.9")
        if not 1 / CPR <= self.backoff_turns <= BACKOFF_TURNS_MAX:
            raise ValueError(f"backoff_turns: one count to {BACKOFF_TURNS_MAX:g} turns")
        if not (0.0 <= self.kp <= bsp.KP_MAX and 0.0 <= self.ki <= bsp.KI_MAX):
            raise ValueError(f"kp 0 to {bsp.KP_MAX:g}, ki 0 to {bsp.KI_MAX:g}")
        if not 0.0 < self.bottom_a <= self.ilim_a:
            raise ValueError("bottom_a: above 0, at most the current limit")

    @property
    def backoff_counts(self) -> int:
        return max(1, round(self.backoff_turns * CPR))

    def record(self) -> dict:
        return {"down_sign": self.down_sign, "count_sign": self.count_sign, "cap": self.cap, "ilim_a": self.ilim_a,
                "rps": self.rps, "still_s": self.still_s, "slow_ratio": self.slow_ratio,
                "backoff_turns": self.backoff_turns, "backoff_counts": self.backoff_counts,
                "bottom_a": self.bottom_a, "kp": self.kp, "ki": self.ki}


@dataclass
class HomeController:
    s: HomeSettings
    phase: str = "down"  # down -> turn -> backoff -> stop (ramped to its end; see ``finished``)
    bottom_s: float | None = None  # host time from the first step to the bottom judgement
    bottom_count: int | None = None
    backoff_end_count: int | None = None
    peak_current_a: float | None = None  # over the valid driving samples fed in
    continuity_lost: bool = False  # a pair without a usable count after the bottom: no origin from this run
    host_finished: bool = False  # the caller ended the run on ``finished`` (not by its time or a stop: r2 P1-2)
    # the turn-round decided, the board not yet showing the new side's smallest step: the output stays that step
    # (Codex home r3-r5 P2)
    _side_pending: bool = False
    _watch_t: int | None = None  # the board time of the newest pair the origin's continuity watch saw (us)
    _rest_t0: int | None = None  # the board time of the newest pair when the rest began (us)
    _rest_h0: float | None = None  # the host time the rest began (s)
    count: int | None = None
    start_count: int | None = None  # the first valid count of the run
    start_t: float | None = None  # its board time
    wrong_direction: bool = False  # the start's direction watch fired
    bottom_window_a: float | None = None  # the window's mean current at the judgement
    free_cps: float | None = None  # the free descent: the fastest of the latest free blocks, two or more seen (counts/s)
    bottom_rule: str | None = None  # "slowed" (under the ratio of the free descent) or "standing" (none measured)
    bottom_ratio: float | None = None  # the window's motion over that speed at the judgement ("slowed")
    bottom_window_counts: int | None = None  # the window's count range (largest minus smallest) at the judgement
    _blk: list | None = None  # the open block's screened samples: non-overlapping still_s stretches going down
    _spk: list = field(default_factory=list)  # the spike screen: [anchor, its accepted, held samples]
    _last_us: int | None = None  # the last valid sample's board time (the gap check)
    _dropped: list = field(default_factory=list)  # board times of samples the screen left out (recent ones)
    _frozen: bool = False  # a block slowed under FREEZE_SHARE: the free descent no longer changes
    screened_count: int | None = None  # the last count the spike screen accepted
    _acc_us: int | None = None  # its board time
    _scr0_us: int | None = None  # the first valid pair since the screen last started (a gap or an unusable pair)
    _blocks: list = field(default_factory=list)  # the free blocks' down speeds, each at most FREE_CAP x the asked
    _start_us: int | None = None  # the board time of the first valid count
    limited: bool = False  # the board's current limit held the output on the newest pair (BENCH_STATE bit 6)
    limit: float | None = None  # the duty the board gave then
    # the run axis's duty in this arming's newest STATE (e4; the core's taken command): the turn-round and the end wait
    # until the board shows the smallest step on the old side, not only until it was queued (Codex home r1 P2-1)
    board_duty_e4: int | None = None
    count_invalid: bool = False  # the newest pair carried no usable count: the output is held (Codex home r1 P2-3)
    _window: list = field(default_factory=list)  # (t_us, count, current_a, limited): the screened samples going down
    _t0: float | None = None
    ctl: bsp.SpeedController = field(init=False)
    _out_dir: int = field(init=False)  # the side the last duty stood on

    def __post_init__(self) -> None:
        self.ctl = self._speed(self.s.down_sign)
        self._out_dir = self.ctl.dir

    def _speed(self, sign: int) -> bsp.SpeedController:
        return bsp.SpeedController(sign * self.s.rps, CPR, kp=self.s.kp, ki=self.s.ki, cap=self.s.cap,
                                   count_sign=self.s.count_sign)

    def sample(self, t_us: int, count: int | None, current_a: float, rx_s: float | None = None,
               raw_zero: bool = False, limited: bool = False) -> None:
        """One driving pair of this run: the board time, the KTH cumulative count (None when not VALID or unclean),
        the lift's current, whether the pair's raw frame was 0x0000, and whether the board's current limit held the
        output in it (BENCH_STATE bit 6, this run's). A 0x0000 frame is counted by the board
        under the bench's default kth_zero bypass, and a MISO stuck low reads as a count standing still (Codex home
        r1 P1-1): such a pair is no evidence -- the output is held, the bottom's window starts again, the back-off is
        not judged on it. On the way down it does not break the count's continuity (the bottom and the back-off are
        counted after it); after the bottom it does: a stretch of 0x0000 the board re-anchors on may have hidden whole
        turns of the back-off (Codex home r2 P1-1), so that run gives no origin. A stuck 0x0000 ends the run as lost
        feedback. A real stand-still exactly at raw angle 0 (1 in 4096) reads the same and is reported as no bottom."""
        t = t_us / 1e6
        a = abs(float(current_a))  # every driving pair's current counts, a usable count or not (r1 P2-4)
        self.peak_current_a = a if self.peak_current_a is None else max(self.peak_current_a, a)
        if count is None or raw_zero:
            self._window, self._blk, self._spk, self._last_us = [], None, [], None
            self._acc_us = self._scr0_us = None  # the screen starts again on the next valid pair
            self.count_invalid = True
            if self.phase != "down":
                self.continuity_lost = True  # an unusable or 0x0000 pair after the bottom (r2 P1-1)
            return
        self.count_invalid = False
        self.ctl.sample(t_us, count, rx_s)
        self.count = int(count)
        if self.start_count is None:
            self.start_count, self.start_t, self._start_us = self.count, t, int(t_us)
        down = self.s.down_sign * self.s.count_sign  # the count's sign going down
        if (self.phase == "down" and t - self.start_t <= DIRECTION_S
                and down * bsp.counts_diff(self.count, self.start_count) < -DIRECTION_COUNTS):
            self.wrong_direction = True
        tu = int(t_us)
        if self._last_us is not None and tu - self._last_us > GAP_US:
            self._window, self._blk, self._spk = [], None, []
            self._acc_us = self._scr0_us = None  # a gap: the screen starts again here (the gap itself is stale)
        self._last_us = tu
        if self._scr0_us is None:
            self._scr0_us = tu
        self._screen((tu, int(count), a, bool(limited)), down)

    def _screen(self, n: tuple, down: int) -> None:
        """Every sample on the way down goes into the bottom's window and the free descent's blocks a sample or two
        late, checked against the line from the last accepted sample to a later one: off it by more than SPIKE_COUNTS
        it is a spike and left out of both (one bad count would otherwise move a block's speed: Codex soft r2 P2-3 ..
        r5 P2; or pass the ratio and fix the back-off target on itself: r6 P2-1). A miss leaves the held sample
        undecided (the newest may be the bad one) until the next: then whichever of the two held lies on the line from
        the anchor to the newest is taken, the other left out. Both off it is a jump, not a spike: the window and the
        open block start again."""
        st = self._spk  # [anchor, anchor accepted?, held samples]
        if not st:
            self._spk = [n, False, []]
            return
        held = st[2]
        held.append(n)
        if len(held) < 2:
            return

        def on_line(x: tuple, a: tuple, b: tuple) -> bool:
            line = bsp.counts_diff(b[1], a[1]) * (x[0] - a[0]) / (b[0] - a[0])
            return abs(bsp.counts_diff(x[1], a[1]) - line) <= SPIKE_COUNTS

        anchor = st[0]
        if len(held) == 2:  # [h, newest]
            h = held[0]
            if not on_line(h, anchor, n):
                return  # undecided: h or the newest is off; wait for one more
            take = [h]
            left = []
        else:  # [h1, h2, newest] after a miss
            h1, h2 = held[0], held[1]
            if on_line(h1, anchor, n):
                h2_ok = on_line(h2, h1, n)
                take, left = [h1] + ([h2] if h2_ok else []), ([] if h2_ok else [h2])  # h2 was the spike if off
            elif on_line(h2, anchor, n):
                take, left = [h2], [h1]  # h1 was the spike
            else:  # a jump (or the anchor itself was off): start again from the newest
                self._window, self._blk = [], None
                self._spk = [n, False, []]
                return
        for x in left:
            self._dropped.append(x[0])
        if not st[1]:
            self._accept(anchor, down)
        for x in take:
            self._accept(x, down)
        self._spk = [take[-1], True, [n]]

    def _dropped_in(self, t0: int, t1: int) -> int:
        return sum(1 for t in self._dropped if t0 <= t <= t1)

    def _accept(self, smp: tuple, down: int) -> None:
        """An accepted sample: the screened count (the back-off's end is judged on it: Codex soft r7 P2-3) and, going
        down, the bottom's window (the shortest stretch at least still_s long) and the free descent's blocks. Each
        block's speed is the Theil-Sen slope of a steady block (``_slope``), capped at the asked speed. Once two or more
        were seen, the free descent is the fastest of the latest FREE_RECENT -- the speed the lift went, not a start's
        overshoot it settled from (Codex soft r7 P2-1, r8 P2-2), not the second fastest of a lift still accelerating
        (r6 P2-2) -- until a block comes in under FREEZE_SHARE of them: the lift began to slow (a bottom, a hand, a
        jam), and from there the free descent stays as it was, whatever the current did meanwhile (r9 P2-1)."""
        self.screened_count, self._acc_us = smp[1], smp[0]
        if self.phase != "down":
            return
        still_us = self._still_us
        self._dropped = [t for t in self._dropped if t >= smp[0] - 2 * still_us]
        self._window.append(smp)
        while len(self._window) > 2 and self._window[-1][0] - self._window[1][0] >= still_us:
            self._window.pop(0)
        if self._blk is None:
            self._blk = [smp]
            return
        self._blk.append(smp)
        blk = self._blk
        if smp[0] - blk[0][0] >= still_us:
            tc = [x[:2] for x in blk]
            m = (_slope(tc) if len({t for t, _c in tc}) >= BLOCK_MIN_SAMPLES
                 and self._dropped_in(blk[0][0], smp[0]) <= DROPPED_MAX else None)
            if m is not None and not self._frozen:
                v = min(down * m, FREE_CAP * self.s.rps * CPR)
                recent = max(self._blocks[-FREE_RECENT:]) if self._blocks else None
                if recent is not None and v < FREEZE_SHARE * recent:
                    self._frozen = True  # the lift began to slow: the free descent stays what it was before
                else:
                    self._blocks.append(v)
                    if len(self._blocks) >= 2:
                        self.free_cps = max(self._blocks[-FREE_RECENT:])
            self._blk = [smp]

    def watch(self, t_us: int, usable: bool) -> None:
        """The origin's continuity watch, on every pair of the arming on the lift's KTH (driving, braking, resting):
        after the bottom, a pair without a usable count (not VALID, unclean or 0x0000) or a board-time gap of more
        than WATCH_GAP_S between two pairs (pairs lost on the link: a 0x0000 stretch in them may have hidden a turn
        the board re-anchored across -- Codex home r3 P1, r4 P1) gives no origin from this run."""
        if self.bottom_count is not None and (
                not usable or (self._watch_t is not None and t_us - self._watch_t > WATCH_GAP_S * 1e6)):
            self.continuity_lost = True
        self._watch_t = int(t_us)

    def rest_begin(self, now_s: float) -> None:
        """The rest's observation begins at host time ``now_s``: the newest pair seen (the DISARMED one it began on)
        is its board-time start (Codex home r8 P1)."""
        self._rest_t0, self._rest_h0 = self._watch_t, now_s

    def watch_end(self, now_s: float) -> None:
        """The rest's observation closes at host time ``now_s``: from its start, the board time seen must have kept up
        with the host time gone, to within WATCH_GAP_S -- its last pairs lost, or late on the link (a whole pair or
        its BENCH_STATE alone), or the close itself late, leave the rest's end unwatched: no origin (Codex home r5-r8
        P1). A latency that stays the same moves both alike and passes."""
        if self.bottom_count is not None and (
                self._rest_t0 is None or self._rest_h0 is None or self._watch_t is None
                or self._watch_t - self._rest_t0 < (now_s - self._rest_h0 - WATCH_GAP_S) * 1e6):
            self.continuity_lost = True

    @property
    def side_pending(self) -> bool:
        """The turn-round allowed and the board not yet showing the new side's smallest step."""
        return self._side_pending

    @property
    def _still_us(self) -> int:
        return int(round(self.s.still_s * 1e6))

    @property
    def free_seen(self) -> bool:
        """A free descent measured: two blocks at FREE_FLOOR of the asked speed or more."""
        return self.free_cps is not None and self.free_cps >= FREE_FLOOR * self.s.rps * CPR

    def _at_bottom(self) -> bool:
        w = self._window
        if len(w) < 2 or w[-1][0] - w[0][0] < self._still_us:
            return False
        if self._dropped_in(w[0][0], w[-1][0]) > DROPPED_MAX:
            return False  # the screen kept leaving samples out: a to-and-fro it cut, not a stand (Codex soft r7 P2-2)
        span = (w[-1][0] - w[0][0]) / 1e6
        mean_a = sum(x[2] for x in w) / len(w)
        held = sum(1 for x in w if x[3]) >= LIMITED_SHARE * len(w)
        if not (mean_a >= self.s.bottom_a or held):
            return False
        c0 = w[0][1]
        rel = [bsp.counts_diff(x[1], c0) for x in w]
        rng = max(rel) - min(rel)  # the window's count range (reported)
        if self.free_seen:
            # slowed: the window's motion -- the path of the count through a +-COUNT_NOISE backlash, so the sensor's
            # dither is no motion, a slow steady descent keeps all but one count of its own (not a count off every
            # step: Codex soft r2 P2-1), and a reversal or a to-and-fro adds its whole travel (r1 P2-3) -- under the
            # ratio of the free descent
            ratio = _backlash_path(rel, COUNT_NOISE) / span / self.free_cps
            if ratio < self.s.slow_ratio:
                self.bottom_window_a, self.bottom_rule, self.bottom_ratio = mean_a, "slowed", ratio
                self.bottom_window_counts = rng
                return True
            return False
        # no free descent measured (a start at the bottom, a short approach, a lift too slow at this cap): the standing
        # rule, 2 x
        # still_s of board time after the first valid count (Codex soft r1 P2-1: a slow start with its breakaway
        # current is no bottom; r2 P3: elapsed time, not time observed)
        if self._start_us is None or w[-1][0] - self._start_us < 2 * self._still_us:
            return False
        if max(abs(r) for r in rel) <= STILL_COUNTS:
            self.bottom_window_a, self.bottom_rule, self.bottom_window_counts = mean_a, "standing", rng
            return True
        return False

    def stale(self, host_now_s: float) -> bool:
        """No usable speed now: none yet (the start holds its first smallest step), the newest pair's count unusable,
        no new pair for the speed loop's STALE_S, or valid pairs coming in that the spike screen has accepted none of
        for SCREEN_STALE_US (the console holds the duty, then ends the run as lost feedback: Codex soft r8 P2-1)."""
        return self.count_invalid or self._screened_out or self.ctl.stale(host_now_s)

    @property
    def _screened_out(self) -> bool:
        """Valid pairs coming in that the spike screen has accepted none of for SCREEN_STALE_US."""
        last = self._acc_us if self._acc_us is not None else self._scr0_us  # a jump keeps the clock running
        return last is not None and self._last_us is not None and self._last_us - last > SCREEN_STALE_US

    def _board_at_smallest(self) -> bool:
        """The board shows exactly the smallest step on the side the output stood on: it took the ramp's end. A 0 is
        no evidence (the board's current limit may hold a larger request at 0 -- Codex home r2 P2-1), nor is a pair
        with the current limit on (the caller leaves ``board_duty_e4`` None then)."""
        b = self.board_duty_e4
        return b is not None and b == self._out_dir

    @property
    def dir(self) -> int:
        """The side the last duty stood on (the console's never-0 command keeps it): the old side on the step the
        output reached 0, so the wire goes -1 then +1 across the turn-round, never from a larger step."""
        return self._out_dir

    @property
    def fault(self) -> str | None:
        return "home_wrong_direction" if self.wrong_direction else self.ctl.fault

    @property
    def finished(self) -> bool:
        """Backed off, ramped down and the board showing the smallest step: the caller ends the run (its end zero)."""
        return self.phase == "stop" and self.ctl._u <= 0.0 and self._board_at_smallest()

    def step(self, now_s: float, remaining_s: float, feedback_ok: bool = True) -> float:
        """The duty now (signed, its magnitude 0 .. cap; the caller never sends a 0 before the end)."""
        if self._t0 is None:
            self._t0 = now_s
        self.ctl.limited, self.ctl.limit = self.limited, self.limit
        # not in the run's end ramp: the lift slowing there is the ramp's own doing, and no back-off would fit
        if self.phase == "down" and feedback_ok and self.ctl.ramp_from_s is None and self._at_bottom():
            self.phase = "turn"
            self.bottom_s = now_s - self._t0
            self.bottom_count = self._window[-1][1]  # the window's last accepted count, never a spike (r6 P2-1)
        if self.phase == "turn":
            d = self.ctl.step(now_s, 0.0, feedback_ok=feedback_ok)  # the end ramp: down to the smallest step
            self._out_dir = self.ctl.dir
            if self.ctl._u <= 0.0:
                if remaining_s <= bsp.END_MARGIN_S + 0.5:
                    self.phase = "stop"
                elif feedback_ok and self._board_at_smallest():  # never onto the new side on a stale count (r2 P2-2)
                    # the board took the old side's smallest step: now the other side, with a fresh PI, speed window
                    # and wrong-way watch (no speed from before the turn: Codex home r1 P2-2); its first step is the
                    # new side's smallest, held until its own speed is known
                    self.phase = "backoff"
                    self.ctl = self._speed(-self.s.down_sign)
                    self._side_pending = True
            return d
        if self._side_pending:
            # decided on a usable count with the board at the old side's smallest step (r2 P2-2): from here the
            # new side's smallest step only (1e-4, as near no output as the old side's), never back to the old side
            # and never larger, until the board shows it and the count is usable -- then the new side's PI (Codex
            # home r3-r5 P2: no send gate on the count, a step this small needs none)
            self._out_dir = self.ctl.dir
            if not (self.board_duty_e4 == self.ctl.dir and feedback_ok):
                return 0.0
            self._side_pending = False
        if self.phase == "backoff" and self._screened_out:
            # the back-off no longer knows its count: down to the end at once, no origin (Codex soft r9 P2-2 -- held
            # for the console's 0.3 s it went on to twice its target)
            self.continuity_lost = True
            self.phase = "stop"
        if self.phase == "backoff" and self.count is not None and self.bottom_count is not None:
            up = -self.s.down_sign * self.s.count_sign  # the count's sign going up
            c = self.screened_count  # never a spike (Codex soft r7 P2-3)
            if c is not None and up * bsp.counts_diff(c, self.bottom_count) >= self.s.backoff_counts:
                self.phase = "stop"
                self.backoff_end_count = c
        if self.phase == "stop":
            remaining_s = 0.0
        self._out_dir = self.ctl.dir
        return self.ctl.step(now_s, remaining_s, feedback_ok=feedback_ok)

    def summary(self, rest_count: int | None = None, clean_end: bool = True) -> dict:
        """The run's homing figures; ``rest_count`` the count the lift settled at after the run (None unconfirmed),
        ``clean_end`` whether the run ended by its own end zero with nothing aborting it (Codex home r1 P1-2: a STOP
        or an expiry after the back-off gives no origin). A rest less than half the back-off above the bottom (the
        lift sank back) gives none either."""
        found = self.bottom_count is not None
        backed = self.backoff_end_count is not None
        up = -self.s.down_sign * self.s.count_sign  # the count's sign going up
        sank = (found and rest_count is not None
                and 2 * up * bsp.counts_diff(rest_count, self.bottom_count) < self.s.backoff_counts)  # r2 P2-3
        origin = (rest_count if found and backed and clean_end and not self.continuity_lost and not sank
                  and not self.wrong_direction else None)
        if self.wrong_direction:
            outcome = "wrong_direction"
        elif not found:
            outcome = "bottom_not_found"
        elif not backed:
            outcome = "backoff_incomplete"
        elif self.continuity_lost:
            outcome = "count_lost"
        elif not clean_end:
            outcome = "ended_early"
        elif sank:
            outcome = "sank_back"
        elif origin is None:
            outcome = "origin_unconfirmed"
        else:
            outcome = "homed"
        down = self.s.down_sign * self.s.count_sign  # the count's sign going down
        travel = (None if not found or self.start_count is None
                  else down * bsp.counts_diff(self.bottom_count, self.start_count))
        return {"outcome": outcome, "bottom_found": found, "travel_counts": travel,
                # the free descent before the bottom (motor rev/s; None until two blocks), which rule judged the
                # bottom, and the window's motion over the free speed then (lead 2026-12-03)
                "free_rps": None if self.free_cps is None else round(self.free_cps / CPR, 3),
                "free_seen": self.free_seen,
                "bottom_rule": self.bottom_rule,
                "bottom_window_counts": self.bottom_window_counts,
                "bottom_speed_ratio": None if self.bottom_ratio is None else round(self.bottom_ratio, 3),
                "bottom_window_a": None if self.bottom_window_a is None else round(self.bottom_window_a, 3),
                "bottom_s": None if self.bottom_s is None else round(self.bottom_s, 3),
                "bottom_count": self.bottom_count,
                "peak_current_a": None if self.peak_current_a is None else round(self.peak_current_a, 3),
                "backoff_end_count": self.backoff_end_count, "origin_count": origin,
                "backoff_counts": None if origin is None else abs(bsp.counts_diff(origin, self.bottom_count)),
                "phase": self.phase, "continuity_lost": self.continuity_lost,
                "wrong_direction": self.wrong_direction}
