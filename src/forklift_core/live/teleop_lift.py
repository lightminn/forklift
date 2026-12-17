"""The real truck's teleop lift (hardware-day review item 6, user decision 2026-12-08: R1 raises, L1 lowers).

Pure state, no I/O: the DEGRADE bridge (``real_teleop.RealTeleopCore``) asks it once per cycle for the DRIVE's lift
command and whether the wheels must stay at 0, and feeds it every accepted STATE.

- **Jog**: while the press is permitted, the target is the travel end in the pressed direction; the board ramps its
  reference at ``lift_rate_max`` (0.02 m/s, board_config.c) and its PI follows -- the autonomy lift's path. At the
  end the reference stops there and so does the fork (:data:`LIFT_JOG_LO_M` / :data:`LIFT_JOG_HI_M`).
- **Hold**: the first cycle without a permitted press after a jog latches the measured height and sends it as the
  target for the rest of the arming (a back-driven fork is brought back). The firmware takes its reference back to
  the measurement on such a target (drive.c, the steering's rule), so the old ramp does not keep pushing.
- **Settle**: from the first hold frame the board acknowledged, the wheels stay at 0 until the H duty and the height
  have held still for :data:`LIFT_SETTLE_S` of the board's time -- or, never still, :data:`LIFT_SETTLE_GIVE_UP_S`
  after the hold began (warned, the drive is let go: the real truck tries to the end, user 2026-12-05).
- **Fresh press**: a press counts only if it began while permitted and after the console reported both lift
  controls up -- after an ARM, a permit loss or the lift part switched back on.
- **Wheels first**: no jog until the board has applied no wheel duty for :data:`LIFT_AFTER_WHEELS_S` of its own time
  in this arming, after the last nonzero wheel DRIVE it acknowledged.

The thresholds are provisional engineering values (no lift axis measurement yet); the hardware day checks the
residual travel after a release with a tape.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

# the board's lift joint range (firmware/boards/weact_h743/src/board_config.c c.lift min_joint / max_joint; a test
# reads them there); the jog ends stay inside it so a quantized reading at the end is never an out-of-range fault
BOARD_LIFT_MIN_M = -0.01
BOARD_LIFT_MAX_M = 0.25
LIFT_END_MARGIN_M = 0.005
LIFT_JOG_LO_M = 0.0  # the forks down (the autonomy's lowered height); not into the bottom stop
LIFT_JOG_HI_M = BOARD_LIFT_MAX_M - LIFT_END_MARGIN_M
LIFT_AT_END_M = 0.003  # within this of an end the console says the fork is there
LIFT_AFTER_WHEELS_S = 1.0  # no wheel duty this long before a jog (the wheels coast; no MT on today's truck)
LIFT_SETTLE_S = 0.3
LIFT_SETTLE_DUTY = 0.02  # |H duty| at most this while settling
LIFT_SETTLE_SPAN_M = 0.002  # height span at most this while settling
LIFT_SETTLE_GIVE_UP_S = 2.0
H_CHANNEL = 3  # duty_e4: 0 L, 1 R, 2 M, 3 H

KEEP, JOG, HOLD = "keep", "jog", "hold"
OPEN_LOOP = ("lower", "raise")  # LiftStep modes whose lift_m is the press's duty, no height


def teleop_lift_ends(lift_cfg) -> tuple[float, float]:
    """The jog ends for the board this vehicle.yaml ``lift`` section builds (lift L2a-1, plan 2.8): a multi-turn
    board (``real_lift.lift_multiturn``) clips its lift target to the measured ``travel_m``, so the ends sit
    :data:`LIFT_END_MARGIN_M` inside it (the low end never below the lowered height 0); any other board keeps
    bc0f97f8's single-turn range and today's ends."""
    from forklift_core.plant.real_lift import lift_multiturn

    if not lift_multiturn(lift_cfg):
        return LIFT_JOG_LO_M, LIFT_JOG_HI_M
    lo_m, hi_m = (float(v) for v in lift_cfg.value("travel_m"))
    lo, hi = max(LIFT_JOG_LO_M, lo_m + LIFT_END_MARGIN_M), hi_m - LIFT_END_MARGIN_M
    if not (math.isfinite(lo) and math.isfinite(hi) and lo < hi):
        raise ValueError(f"lift.travel_m {lo_m, hi_m} leaves no teleop jog range")
    return lo, hi


def teleop_lift_lower_calibration(vehicle) -> int | None:
    """The ``STATE.vehicle_calibration`` the board is expected to report (lift L2a-2,
    docs/plans/2026-12-08-lift-l2a-multiturn-control.md 3): this vehicle.yaml's short calibration id when its lift is
    multi-turn, None when the session never lowers (a single-turn image refuses the DRIVE flag as a bad value). A board
    on another calibration still gets L1, with a warning (plan 2026-12-11-fw-minimal-stops row 24)."""
    from forklift_core.live.real_preconditions import _short_calibration
    from forklift_core.plant.real_lift import lift_multiturn

    return _short_calibration(vehicle.calibration_id) if lift_multiturn(vehicle.lift) is True else None


def multiturn_board(usb_product) -> bool:
    """Whether a USB product string names a multi-turn lift image (its ``lift=mt`` build tag, lift L2a-1)."""
    from forklift_core.live.real_preconditions import LIFT_MT_TAG

    return LIFT_MT_TAG in str(usb_product or "").split()


def lift_by_time(board: dict, table) -> bool:
    """The run's lift goes by drive time from its start (docs/plans/2026-12-17-lift-by-drive-time.md 4): the board's
    facts (``real_run.board_facts``) say its lift sensor does not read and it has the open-loop press, and the speeds
    are measured."""
    return table is not None and board.get("lift_reads") is False and open_press_board(board.get("usb_product"))


def open_press_board(usb_product) -> bool:
    """Whether a USB product string names an image that raises and lowers a lift without its sensor (``ol=1``, lift by
    drive time; the lift=mt images from before it lower only)."""
    return "ol=1" in str(usb_product or "").split()


def _seq_before(a: int, b: int) -> bool:
    """16-bit sequence ``a`` is before ``b``."""
    return ((int(a) - int(b)) & 0xFFFF) >= 0x8000


def _newest(a, b):
    """The later of two teleop message identities ``(arm_gen, seq)`` (None: none)."""
    if a is None or b is None:
        return b if a is None else a
    return max(a, b)


@dataclass(frozen=True)
class LiftStep:
    lift_m: float
    mode: str  # "keep", "target", "lower" or "raise" (make_command's lift_mode; the last two open loop)
    wheels_zero: bool  # the wheels stay at 0 this cycle (jogging or settling)
    jog: bool  # this cycle's frame is a jog frame
    ended: bool  # a jog ended this cycle: its frames still queued or being written must not reach the board


class TeleopLiftJog:
    def __init__(self, lo: float = LIFT_JOG_LO_M, hi: float = LIFT_JOG_HI_M):
        self.lo, self.hi = float(lo), float(hi)
        self.arm: tuple | None = None
        self.events: list[dict] = []
        self._reset()

    def _reset(self) -> None:
        self.state, self.dir, self.hold_m = KEEP, 0, None
        self.need_release = True
        # the teleop message ((arm_gen, seq)) last seen when a release became needed: only a later one's release
        # counts (Codex impl r2 P1-2: a neutral cached from before the lift came back on)
        self._fresh_after = getattr(self, "last_msg", None)
        self.jog_frames: list = []
        self.hold_seq: int | None = None
        self.settled = True
        self._settle_t0 = self._hold_t0 = None
        self._lo = self._hi = None
        self.zero_since: int | None = None
        self._wheels_after: int | None = None
        self.measured: float | None = None
        self.last_msg = getattr(self, "last_msg", None)

    # -------------------------------------------------------------- inputs
    def arming(self, key: tuple | None) -> None:
        """The arming in force, ``(boot_id, arm_gen)`` of an ARMED board, None otherwise: a new one starts over (the
        board sets its lift target to the position at ARM)."""
        if key != self.arm:
            self.arm = key
            self._reset()

    def wheels_made(self, seq: int) -> None:
        """A nonzero wheel DRIVE was queued: the zero time starts again after the board has received it."""
        self.zero_since, self._wheels_after = None, int(seq) & 0xFFFF

    def part_back_on(self, pending=None) -> None:
        """The lift switched back on: a release counts only from a teleop message after the newest one already seen
        or already waiting (``pending``, its identity) -- Codex impl r3: a neutral queued before the ON request is
        handled in the cycle after it."""
        self._need(_newest(self.last_msg, pending))

    def _need(self, msg) -> None:
        self.need_release, self._fresh_after = True, msg

    def _after_need(self, msg) -> bool:
        b = self._fresh_after
        if msg is None:
            return False
        if b is None:
            return True
        return msg[0] != b[0] or msg[1] > b[1]

    def observe(self, st) -> None:
        """An accepted STATE of this arming: the wheels' zero time and the hold's settling."""
        if self.arm is None or (st.boot_id, st.arm_gen) != self.arm:
            return
        self.measured = float(st.lift_m) if math.isfinite(st.lift_m) else None
        if self._wheels_after is not None:
            if _seq_before(st.last_rx_seq, self._wheels_after):
                return  # the board may still be driving the nonzero DRIVE
            self._wheels_after = None
        if st.duty_e4[0] == 0 and st.duty_e4[1] == 0:
            if self.zero_since is None:
                self.zero_since = int(st.mcu_time_us)
        else:
            self.zero_since = None
        if self.state != HOLD or self.settled or self.hold_seq is None or _seq_before(st.last_rx_seq, self.hold_seq):
            return
        t = int(st.mcu_time_us)
        if self._hold_t0 is None:
            self._hold_t0 = t
        h = self.measured
        if h is None or abs(st.duty_e4[H_CHANNEL]) / 1e4 > LIFT_SETTLE_DUTY:
            self._settle_t0 = None
        elif self._settle_t0 is None or max(self._hi, h) - min(self._lo, h) > LIFT_SETTLE_SPAN_M:
            self._settle_t0, self._lo, self._hi = t, h, h
        else:
            self._lo, self._hi = min(self._lo, h), max(self._hi, h)
            if t - self._settle_t0 >= LIFT_SETTLE_S * 1e6:
                self.settled = True
                return
        if t - self._hold_t0 >= LIFT_SETTLE_GIVE_UP_S * 1e6:
            self.settled = True
            self.events.append({"kind": "lift_settle_timeout", "mcu_time_us": t, "hold_m": self.hold_m,
                                "lift_m": h})

    def wheels_zero_s(self, st) -> float | None:
        if self.zero_since is None or st is None:
            return None
        return (int(st.mcu_time_us) - self.zero_since) / 1e6

    # -------------------------------------------------------------- the cycle
    def step(self, *, permit: bool, lift_dir: int, released: bool | None, measured: float | None,
             msg=None) -> LiftStep:
        """``permit``: every condition but the press itself holds this cycle; ``lift_dir``: the live press (0 when the
        teleop command is not live); ``released``: the console's report of both lift controls up; ``msg``: that
        teleop message's identity ``(arm_gen, seq)`` -- the arbiter accepts seqs only increasing within an arming --
        so a release counts only from a message after the need."""
        self.last_msg = msg
        if released is True and lift_dir == 0 and self.need_release and self._after_need(msg):
            self.need_release = False
        ended = False
        go = (permit and lift_dir in (1, -1) and not self.need_release and measured is not None
              and self.may_go(lift_dir, measured))
        if not go and (lift_dir != 0 or released is False):
            # a press held in a cycle it did not jog never starts or restarts a jog on its own later: a permit lost, an
            # end reached (and the fork sagging back), R1+L1 held together (they cancel to no direction) -- Codex impl
            # r1 P1-4, r2 P1-1
            self._need(msg)
        if go:
            if self.state == JOG and self.dir != lift_dir:
                ended = True  # a reversal: the old direction's frames go (the firmware starts from the measurement)
            self.state, self.dir = JOG, int(lift_dir)
            return LiftStep(self.hi if lift_dir > 0 else self.lo, "target", True, True, ended)
        if self.state == JOG:
            ended = True
            if measured is None:
                self.state, self.hold_m = KEEP, None  # no height: DEGRADE has the axis cut (KTH invalid)
            else:
                self.state, self.hold_m = HOLD, float(measured)
                self.settled, self.hold_seq = False, None
                self._settle_t0 = self._hold_t0 = None
        if self.state == HOLD:
            return LiftStep(self.hold_m, "target", not self.settled, False, ended)
        return LiftStep(0.0, "keep", False, False, ended)

    def may_go(self, d: int, measured: float | None) -> bool:
        """A press in direction ``d`` moves toward its end from here: never at or past it (a fork above the upper jog
        end with R1, or below the lower with L1, would otherwise be moved the other way -- Codex impl r1 P1-1)."""
        if measured is None:
            return False
        return measured < self.hi - LIFT_AT_END_M if d > 0 else measured > self.lo + LIFT_AT_END_M

    def frame_queued(self, out, seq: int, step: LiftStep) -> None:
        if step.jog:
            self.jog_frames.append(out)
            del self.jog_frames[:-32]  # a frame lives at most 100 ms: the last ones are all that can still go
        elif self.state == HOLD and self.hold_seq is None:
            self.hold_seq = int(seq) & 0xFFFF

    def is_jog_frame(self, out) -> bool:
        return any(out is f for f in self.jog_frames)

    def at_end(self) -> str | None:
        h = self.measured
        if h is None:
            return None
        return "low" if h <= self.lo + LIFT_AT_END_M else "high" if h >= self.hi - LIFT_AT_END_M else None

    def view(self, why: str | None) -> dict:
        """The console's lift row: the directions a press may take now (before pressing), why none, the jog and
        whether the fork stands at an end."""
        end = self.at_end()
        # the same gates as a jog (Codex impl r1 P2-2): no button before the release a press needs, none past an end
        dirs = [] if why is not None or self.need_release else [d for d in (-1, 1) if self.may_go(d, self.measured)]
        return {"state": self.state, "dir": self.dir if self.state == JOG else 0, "dirs": dirs, "why": why,
                "at_end": end, "settled": self.settled, "need_release": self.need_release,
                "range_m": [self.lo, self.hi]}
