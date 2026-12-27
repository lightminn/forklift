"""The teleop's per-wheel MT reading in a DEGRADE arming (docs/plans/2026-12-04-teleop-degraded-parts.md 2.2, 2.7,
2.8): which wheel encoder may stand behind a measured speed, for the display, the odometry and the overspeed check.

A DEGRADE arming drives the wheels open loop, so no MT is in the control path; the host still reads them. Per wheel:

- ``unobserved``: the counts have not changed since the boot (a standing truck, or no encoder at all);
- ``missing`` for the arming (disarmed: as long as the board shows it): a diagnosis bit (``ENCODER_GAP`` both wheels, a wheel's jump/stuck/polarity bit), the
  host's own polarity check (``k_pol`` counts back from the farthest point of the stretch, against the vehicle-forward
  duty: a slow wheel that sticks rocks back a little; judged only after the same-sign duty held ``t_pol_settle_s``),
  not installed (``teleop_parts.yaml``) or switched off by the operator;
- ``unconfirmed`` (recoverable): a driven wheel whose counts stand while (a) its |duty| >= ``duty_min`` for
  ``still_s``, (b) the other wheel moved ``other_counts`` within ``other_window_s`` under same-sign duty, or (c) both
  driven wheels stood ``still_s``; released by its counts moving again or by both duties zero for ``t_coast_s``.

The speed is *measured* only when both wheels are ``ok`` (the lead's condition: an overspeed is judged only on two
valid MT readings). Nothing here stops the truck: it only says what a speed may rest on.
"""

from __future__ import annotations

from dataclasses import dataclass

from forklift_core.mcu_link.messages import FaultFlag, McuState, Mode, wheel_count_delta

OK, UNOBSERVED, MISSING, UNCONFIRMED = "ok", "unobserved", "missing", "unconfirmed"
_WHEEL_BITS = (
    FaultFlag.ENCODER_JUMP_L | FaultFlag.ENCODER_STUCK_L | FaultFlag.ENCODER_POLARITY_L,
    FaultFlag.ENCODER_JUMP_R | FaultFlag.ENCODER_STUCK_R | FaultFlag.ENCODER_POLARITY_R,
)


@dataclass(frozen=True)
class PartsConfig:
    """Plan 2.2's thresholds (model-based, adjusted from bench and field records) and 2.8's per-wheel premises."""

    duty_sign: tuple[int, int] = (1, 1)  # the wheels' duty_sign, read from the same source as the firmware's
    mt_installed: tuple[bool, bool] = (True, True)
    duty_min: float = 0.05  # (a): a duty at least this strong turns a free wheel
    still_s: float = 0.5  # (a), (c)
    # the same while a goto drives: friction at a small duty holds a good truck past 0.5 s (goto_run5, 2026-12-22). By
    # hand it stays 0.5 s: the wait before the other direction rests on it (Codex truck r2 P1-1)
    goto_still_s: float = 1.5
    # ... and with a stood motor's current: it is being started (``live.wheel_assist``), as long as the operating run tries
    # (``wheel_start.StartConfig.start_max_s``). An encoder that does not read is no such wheel: it turns, and draws less.
    # The bridge shuts the way then; ``still_s`` later the count is said to be missing
    goto_held_s: float = 5.0
    # (b) the other wheel rolled this far, by one sign of the duties, while this one counted nothing. 15000 is about
    # 29 mm at the wheel (0.127 m, gear ratio 100). On the truck a good wheel stood while the other rolled 2.5 mm at most
    # over the 83 m of loops and the gotos of 2026-12-21/22 (backlash, friction at small duties); the former 200 counts in 0.3 s (0.4 mm)
    # stopped the first long goto just before a gear change.
    other_counts: int = 15000
    t_coast_s: float = 1.0  # both duties zero this long: the wheels have stopped (model tau 0.05 s x 20)
    t_pol_settle_s: float = 0.5  # the same-sign duty held this long before a count increment is judged
    # counts rolled back, net, in one settled stretch: the wheel's polarity is reversed. 2000 is 4-5 mm at the wheel
    # (0.125 m, gear ratio 100-80). On the truck a good wheel rocked back 207 at most over the eight runs of the
    # 17:09 record of 2026-12-21, mostly while stopping; the former 20 counts were passed in every one of them.
    k_pol: int = 2000
    gap_s: float = 0.1  # two STATEs further apart than this break every wheel's history

    def __post_init__(self) -> None:
        if len(self.duty_sign) != 2 or any(s not in (1, -1) for s in self.duty_sign):
            raise ValueError("duty_sign must be two values of +1 or -1")
        if len(self.mt_installed) != 2:
            raise ValueError("mt_installed must be two booleans")


@dataclass(frozen=True)
class WheelStatus:
    state: str
    reason: str | None = None


def _sign(x: float) -> int:
    return (x > 0) - (x < 0)


class _Wheel:
    def __init__(self) -> None:
        self.observed = False
        self.diag = False  # a diagnosis bit or the host polarity: missing for the arming
        self.polarity = False
        self.unconfirmed: str | None = None
        self.still_since = 0.0  # MCU time (s) the counts last changed (or the history restarted)
        self.big_since: float | None = None  # |duty| >= duty_min continuously since
        self.sign = 0  # the current nonzero duty sign (vehicle forward) and since when
        self.sign_since = 0.0
        self.opposite = 0  # counts back from the farthest point of this settled stretch
        self.opposite_total = 0  # opposite counts under a nonzero duty this arming (the odometry error's record)
        self.count = 0

    def restart(self, t: float) -> None:
        self.still_since, self.big_since = t, None
        self.sign, self.sign_since, self.opposite = 0, t, 0


class MtTracker:
    """Feed every new STATE (``on_state``) before its counts reach the odometry; read ``status``/``measured``."""

    def __init__(self, cfg: PartsConfig) -> None:
        self.cfg = cfg
        self.off = (False, False)
        self.goto = False  # the goto client drives (``goto_still_s``)
        self.held: tuple = ()  # the wheels that stood with a held-up motor's current at the last STATE (``goto_held_s``)
        self._eased_s = 0.0  # of the time both have stood, what that was so for
        self.eased = False  # the permit gives less than was asked for: a duty that turns no wheel may be its doing
        self._boot: int | None = None
        self._arming: tuple[int, int] | None = None
        self._last_t: float | None = None
        self._zero_since: float | None = None  # both duties zero continuously since
        self._both_since: float | None = None  # both duties nonzero continuously since
        self._other_from: list = [None, None]  # per wheel (b): the other's count where this one last counted
        self._signs: tuple | None = None  # the duties' signs at the last STATE
        self.w = [_Wheel(), _Wheel()]

    def set_off(self, off: tuple[bool, bool]) -> None:
        """The operator's host-side off per MT (no firmware bit: a DEGRADE arming does not control with them)."""
        self.off = (bool(off[0]), bool(off[1]))

    # ------------------------------------------------------------------ the feed
    def on_state(self, s: McuState) -> None:
        c = self.cfg
        t = s.mcu_time_us / 1e6
        counts = (int(s.wheel_count_left), int(s.wheel_count_right))
        duty = tuple(s.duty_e4[w] / 1e4 * c.duty_sign[w] for w in (0, 1))
        if s.boot_id != self._boot:
            self._boot, self._arming = s.boot_id, None
            self.w = [_Wheel(), _Wheel()]
            for w in (0, 1):
                self.w[w].count = counts[w]
                self.w[w].restart(t)
            self._last_t, self._zero_since, self._both_since = None, None, None
            self._other_from, self._signs = [None, None], None
        elif self._last_t is not None and t <= self._last_t:
            return  # a STATE already taken (the CLI feeds it twice) or an older one
        # an MT's missing (diagnosis bit, polarity) holds for the arming it was seen in; leaving it (DISARMED, FAULT)
        # starts over, and a bit the board still shows sets it again (Codex impl review P1-3)
        arming = (s.boot_id, s.arm_gen, s.mode in (Mode.ARMED, Mode.STOPPING))
        if arming != self._arming:
            self._arming = arming
            for wh in self.w:
                wh.diag = wh.polarity = False
                wh.opposite_total = 0
        broken = self._last_t is not None and t - self._last_t > c.gap_s
        first = self._last_t is None
        if broken:
            for wh in self.w:
                wh.restart(t)
            self._zero_since = self._both_since = None
            self._other_from, self._signs = [None, None], None
        flags = s.fault_flags
        for w in (0, 1):
            bad = bool(flags & (FaultFlag.ENCODER_GAP | _WHEEL_BITS[w]))
            # disarmed there is no arming to hold it for: a gap of a moment, kept until the next ARM, kept every client that
            # asks for its wheels before it arms from ever arming (a round stood 5 min before the pallet, 2026-12-24)
            self.w[w].diag = bad or (self.w[w].diag and arming[2])
        deltas = [0, 0]
        for w in (0, 1):
            wh = self.w[w]
            deltas[w] = 0 if first else wheel_count_delta(counts[w], wh.count)
            wh.count = counts[w]
            self._polarity(wh, t, duty[w], deltas[w], broken or first)
            if deltas[w] != 0:
                wh.observed = True
                wh.still_since = t
                wh.unconfirmed = None
            if abs(duty[w]) >= c.duty_min:
                if wh.big_since is None:
                    wh.big_since = t
            else:
                wh.big_since = None
        zero = duty[0] == 0.0 and duty[1] == 0.0
        both = duty[0] != 0.0 and duty[1] != 0.0
        self._zero_since = (self._zero_since if self._zero_since is not None else t) if zero else None
        self._both_since = (self._both_since if self._both_since is not None else t) if both else None
        if self._both_since in (None, t) or any(deltas):
            self._eased_s = 0.0
        elif self.goto and self.eased and max(abs(d) for d in duty) < c.duty_min:
            # beside something in the way the permit left 1.9 cm/s, a duty of 0.013 and 0.018: both wheels stood, and that
            # said "encoders that do not read" and was a STOP for a person to clear (2026-12-25, mock). Such a time says
            # nothing of the wheels and does not count (what stood before it does: a permit that comes and goes hides no
            # dead pair). The leg's own stand ends it
            self._eased_s += t - self._last_t
        signs = (_sign(duty[0]), _sign(duty[1]))
        driven_alike = signs[0] != 0 and signs[0] == signs[1]
        for w in (0, 1):
            if not driven_alike or signs != self._signs or deltas[w] != 0 or self._other_from[w] is None:
                self._other_from[w] = counts[1 - w] if driven_alike else None
        self._signs = signs
        self._last_t = t
        self._judge_moving(t, duty)

    def _polarity(self, wh: _Wheel, t: float, duty: float, delta: int, restart: bool) -> None:
        c = self.cfg
        sign = _sign(duty)
        if restart or sign == 0 or sign != wh.sign:
            eligible = False
            wh.sign, wh.sign_since, wh.opposite = sign, t, 0
        else:
            # the increment from the previous STATE: both ends past the settle time
            eligible = self._last_t is not None and self._last_t - wh.sign_since >= c.t_pol_settle_s - 1e-9
        if sign != 0 and delta * sign < 0:
            wh.opposite_total += abs(delta)
        if eligible:
            wh.opposite = max(0, wh.opposite - delta * sign)
            if wh.opposite >= c.k_pol:
                wh.polarity = wh.diag = True

    def _judge_moving(self, t: float, duty: tuple[float, float]) -> None:
        c = self.cfg
        still_s = c.goto_still_s if self.goto else c.still_s
        held_s = max(still_s, c.goto_held_s + c.still_s) if self.goto else still_s
        if self._zero_since is not None and t - self._zero_since >= c.t_coast_s - 1e-9:
            for wh in self.w:
                wh.unconfirmed = None
            return
        for w in (0, 1):
            wh, other = self.w[w], self.w[1 - w]
            if duty[w] == 0.0 or wh.unconfirmed is not None:
                continue
            if wh.big_since is not None and t - max(wh.still_since, wh.big_since) >= (held_s if w in self.held else still_s) - 1e-9:
                wh.unconfirmed = "still_under_duty"
            elif self._other_moved(w):
                wh.unconfirmed = "other_moved"
            elif (self._both_since is not None and other.unconfirmed in (None, "both_still")
                  and t - max(wh.still_since, other.still_since, self._both_since) - self._eased_s >= (held_s if len(self.held) == 2 else still_s) - 1e-9):
                wh.unconfirmed = other.unconfirmed = "both_still"

    def _other_moved(self, w: int) -> bool:
        at = self._other_from[w]
        return at is not None and abs(wheel_count_delta(self.w[1 - w].count, at)) >= self.cfg.other_counts

    # ------------------------------------------------------------------ the reading
    def status(self, w: int) -> WheelStatus:
        wh = self.w[w]
        if not self.cfg.mt_installed[w]:
            return WheelStatus(MISSING, "not_installed")
        if self.off[w]:
            return WheelStatus(MISSING, "off")
        if wh.diag:
            return WheelStatus(MISSING, "polarity" if wh.polarity else "diag")
        if wh.unconfirmed is not None:
            return WheelStatus(UNCONFIRMED, wh.unconfirmed)
        if not wh.observed:
            return WheelStatus(UNOBSERVED)
        return WheelStatus(OK)

    def measured(self) -> bool:
        """Both MT readings are ok: a speed (and an overspeed) may rest on them."""
        return all(self.status(w).state == OK for w in (0, 1))

    def single(self) -> int | None:
        """The one wheel that is ok when the other is not (a display-only estimate), else None."""
        ok = [w for w in (0, 1) if self.status(w).state == OK]
        return ok[0] if len(ok) == 1 else None

    def view(self) -> dict:
        wheels = []
        for w in (0, 1):
            st = self.status(w)
            wheels.append({"state": st.state, "reason": st.reason, "count": self.w[w].count,
                           "opposite_counts": self.w[w].opposite, "opposite_total": self.w[w].opposite_total})
        return {"measured": self.measured(), "wheels": wheels, "duty_sign": list(self.cfg.duty_sign)}


# ------------------------------------------------------------------ the parts file (plan 2.8)
PARTS_SCHEMA = "teleop_parts/1"


@dataclass(frozen=True)
class TeleopParts:
    config: PartsConfig
    direction_evidence: tuple  # per wheel {"record", "date", "observed", "duty_sign"} or None (not recorded)
    sha256: str  # of the file's bytes (the teleop record carries it)
    path: str


def load_parts(path, *, duty_sign: tuple[int, int]) -> TeleopParts:
    """``config/real/teleop_parts.yaml`` with the wheels' ``duty_sign`` from vehicle.yaml (one source, plan 2.2)."""
    import hashlib
    from pathlib import Path

    import yaml

    raw = Path(path).read_bytes()
    data = yaml.safe_load(raw)
    if not isinstance(data, dict) or set(data) != {"schema", "mt_installed", "wheel_direction_evidence"}:
        raise ValueError("teleop parts file must hold exactly schema, mt_installed and wheel_direction_evidence")
    if data["schema"] != PARTS_SCHEMA:
        raise ValueError(f"teleop parts schema must be {PARTS_SCHEMA!r}")
    mt = data["mt_installed"]
    if not isinstance(mt, dict) or set(mt) != {"left", "right"} or not all(isinstance(mt[s], bool) for s in mt):
        raise ValueError("mt_installed must hold left and right as true/false")
    ev = data["wheel_direction_evidence"]
    if not isinstance(ev, dict) or set(ev) != {"left", "right"}:
        raise ValueError("wheel_direction_evidence must hold left and right")
    evidence = []
    for side in ("left", "right"):
        e = ev[side]
        if e is None:
            evidence.append(None)
            continue
        if not isinstance(e, dict) or set(e) - {"observed"} != {"record", "date", "duty_sign"} \
                or not isinstance(e["record"], str):
            raise ValueError(f"wheel_direction_evidence.{side} must be null or hold record, date and duty_sign")
        # plan 2.8: a record that shows the wheel turning the other way ("reversed") stands until the user decides
        # the sign (Codex impl review round 24 P2-2); the same way is the default
        observed = e.get("observed", "same")
        if observed not in ("same", "reversed"):
            raise ValueError(f"wheel_direction_evidence.{side}.observed must be same or reversed")
        # the duty_sign the wheel was seen under: the console tells a reversal not yet applied from one applied and
        # a sign changed after a same-way record (Codex impl review rounds 25 P2-2, 26 P2-3); every record names it
        seen = e.get("duty_sign")
        if isinstance(seen, bool) or seen not in (1, -1):
            raise ValueError(f"wheel_direction_evidence.{side}.duty_sign must be +1 or -1")
        evidence.append({"record": e["record"], "date": str(e["date"]), "observed": observed, "duty_sign": seen})
    cfg = PartsConfig(duty_sign=tuple(duty_sign), mt_installed=(mt["left"], mt["right"]))
    return TeleopParts(cfg, tuple(evidence), hashlib.sha256(raw).hexdigest(), str(path))
