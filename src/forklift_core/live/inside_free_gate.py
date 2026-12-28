"""Inside-body FREE per scan (transport plan PR-c1 C5, docs/plans/2026-12-03-real-full-pipeline.md PR-c rows).

A cell wholly inside the truck's outline becomes FREE on the beams alone only for a scan whose whole beam span lies in
one segment of an approved travel phase (``observe``, ``approach``, ``transport``, ``return_home``; no phase or cargo
change, no pending job) and whose lift's possible physical height over that span lies inside the range row 4b checked
for that cargo state. The height is the trusted multi-turn count's ``(count - origin) / counts_per_m`` (modular and
signed by ``count_sign``: ``count_height_m``; never the single-turn ``lift_m``, which a CRC-passing 0x0000 can move
while the count keeps its trusted sample), only with ``COUNT_VALID`` set, ``TENTATIVE`` clear and the sample age not
saturated. Each sample's acquisition interval is ``[rx - delay bound - age, rx]`` (the age counts from the read start,
so the right end is ``rx`` itself); between two samples the height may move by the measured two-way axis speed bound,
and every reading carries the reading error. The approval is bound to the calibration id, boot, count origin, epoch and
LiDAR settings it was checked under. Anything missing or different -> ``off:<reason>``: the scan's inside cells stay as
before (the existing obstacle handling).
"""

from __future__ import annotations

import itertools
from collections import deque
from dataclasses import dataclass

from forklift_core.hostclock import ELAPSED_SCALE, mono_per_mcu
from forklift_core.mcu_link.messages import LiftStatus

COUNT_VALID = int(LiftStatus.COUNT_VALID)  # the protocol's own bits (link.h LINK_LIFT_COUNT_*), never copied
COUNT_TENTATIVE = int(LiftStatus.COUNT_TENTATIVE)
AGE_SATURATED = 0xFFFF
APPROVED_PHASES = ("observe", "approach", "transport", "return_home")
BINDING_KEYS = ("vehicle_calibration", "boot_id", "lift_origin_count", "lift_epoch", "lidar_sha256")
SAMPLES_KEPT = 4096
SEGMENTS_KEPT = 256


@dataclass(frozen=True)
class Approval:
    """Row 4b's checked physical range for one cargo state and the identifiers it was checked under."""

    lift_m: tuple[float, float]
    binding: dict


@dataclass(frozen=True)
class LiftSample:
    """One received STATE's lift evidence: its receipt time and delay bound (seconds on the loop's clock), the
    trusted count with its origin, epoch, status and age, and the identifiers the approval is bound to."""

    rx_s: float
    delay_s: float | None
    boot_id: int
    vehicle_calibration: int
    count: int
    origin: int
    epoch: int
    status: int
    age_us: int
    mcu_time_us: int | None = None  # the de-duplication key with the boot (None: the receipt time)
    slot: int | None = None  # the firmware's report slot (16-bit, one a STATE period; None: not known)
    # taken on the link's PairClock (hostclock, v3): the host clock may be slewed, so the MCU-measured count age is
    # widened to a MONOTONIC length (``mono_per_mcu``) and a MONOTONIC span to real time for the lift's travel
    # (``ELAPSED_SCALE``, ``height_bands``); False for records taken before (as they were)
    raw_link: bool = False
    lift_duty_e4: int = 0  # what the board drove the lift with at this STATE (STATE.duty_e4, axis H)

    def interval(self) -> tuple[float, float]:
        age_s = self.age_us * 1e-6 * (mono_per_mcu() if self.raw_link else 1.0)
        return self.rx_s - float(self.delay_s) - age_s, self.rx_s

    def usable(self) -> bool:
        return (self.delay_s is not None and self.age_us != AGE_SATURATED and bool(self.status & COUNT_VALID)
                and not self.status & COUNT_TENTATIVE)


def span_margin(scan) -> float:
    """The widening of a scan's beam span the gate judges: the last beam's range (``deadline_last_s .. last_s``) on
    both ends -- one rule for the run-time layer and row 4b's shot records (Codex PR-c2 impl round 1 P2-4)."""
    d = getattr(scan, "deadline_last_s", None)
    return 0.0 if d is None else max(0.0, float(scan.last_s) - float(d))

def sample_window(samples, start: float, end: float, max_gap_s: float):
    """``(window, None)`` -- every STATE whose acquisition interval may meet ``[start, end]``, whatever its receipt
    order, with the last one wholly before, the first wholly after and every STATE received between them, none
    missing -- or ``(None, "samples" | "sample_gap")``. Shared by the run-time gate and row 4b's shot records."""
    ordered = sorted(samples, key=lambda x: x.rx_s)

    def span(s):
        return (s.rx_s, s.rx_s) if s.delay_s is None else s.interval()  # no bound: unusable below if in the window
    # every STATE whose acquisition may meet the span, whatever its receipt order (each its own delay bound and
    # count age -- Codex PR-c1 impl round 2 new P1), with the last one wholly before and the first wholly after,
    # and every STATE received between them
    left = right = None
    last = -1
    for i, s in enumerate(ordered):
        lo_, hi_ = span(s)
        if hi_ < start:
            left = i
        elif lo_ > end:
            if right is None:
                right = i
        else:
            last = i
    if left is None or right is None:
        return None, "samples"
    window = ordered[left:max(right, last) + 1]
    for a, b in itertools.pairwise(window):
        # a missing STATE is a gap whatever the heights (Codex PR-c1 impl round 1 P2-1): the firmware's report slot
        # steps by one a period (a skipped period shows as a jump, round 2 P2-1), else the time between them
        if a.boot_id == b.boot_id and a.slot is not None and b.slot is not None:
            if (int(b.slot) - int(a.slot)) & 0xFFFF != 1:
                return None, "sample_gap"
        same_clock = a.mcu_time_us is not None and b.mcu_time_us is not None and a.boot_id == b.boot_id
        gap = (b.mcu_time_us - a.mcu_time_us) * 1e-6 if same_clock else b.rx_s - a.rx_s
        if gap > max_gap_s:
            return None, "sample_gap"
    return window, None


def count_height_m(count: int, origin: int, counts_per_m: float) -> float:
    """The fork height of a STATE lift count: the 32-bit modular difference from the origin (the board's
    ``kth_turns_diff``; the count wraps) over ``counts_per_m``, which carries ``count_sign`` (``LiftConfig
    .height_counts_per_m``, lift L2a-1 plan 2.8)."""
    d = (int(count) - int(origin)) & 0xFFFFFFFF
    if d >= 0x80000000:
        d -= 0x100000000
    return d / float(counts_per_m)


def height_bands(window, counts_per_m: float, reading_error_m: float, speed_bound_mps: float) -> list:
    """``[(height, band)]`` per STATE of a ``sample_window``: the count-based height and how far the physical height
    may lie from it -- the reading error plus the speed bound over the reading's acquisition to the next STATE's
    receipt; the last one the reading error alone. One rule for the run-time gate and row 4b's approval (Codex PR-c2
    impl round 2 P1-4)."""
    e, v = float(reading_error_m), float(speed_bound_mps)
    out = []
    for i, s in enumerate(window):
        span = 0.0 if i == len(window) - 1 else window[i + 1].interval()[1] - s.interval()[0]
        band = e + v * span * (ELAPSED_SCALE if s.raw_link else 1.0)  # the travel over real time
        out.append((count_height_m(s.count, s.origin, counts_per_m), band))
    return out


class InsideFreeGate:
    def __init__(self, *, approvals: dict, counts_per_m: float | None, reading_error_m: float | None,
                 speed_bound_mps: float | None, lidar_sha256: str | None, transition_margin_s: float = 0.0,
                 max_gap_s: float = 0.03) -> None:
        """``transition_margin_s``: a segment noted at its tick's start counts from one tick later (its commands go
        out during the tick); ``max_gap_s``: the longest STATE spacing (MCU time, else receipt) still continuous."""
        self.transition_margin_s, self.max_gap_s = float(transition_margin_s), float(max_gap_s)
        self.approvals = dict(approvals)
        self.counts_per_m, self.reading_error_m, self.speed_bound_mps = counts_per_m, reading_error_m, speed_bound_mps
        self.lidar_sha256 = lidar_sha256
        self.samples: deque = deque(maxlen=SAMPLES_KEPT)
        self._seen: set = set()
        self.segments: deque = deque(maxlen=SEGMENTS_KEPT)  # (t, phase, loaded, job) at each change
        self.confirmed_s: float | None = None  # the segments are decided up to here (the current tick's start)
        self.broken = False  # a tick's segment could not be noted: nothing is confirmed again (off for the run)

    def confirm(self, t: float) -> None:
        """The loop at a tick's head, before its control: every command out so far was decided by a noted segment, so
        beams up to ``t`` are judged on the segments as they stand (Codex PR-c1 impl round 2 P1-2)."""
        self.confirmed_s = None if self.broken else float(t)

    def decided(self, end: float) -> bool:
        """Beams up to ``end`` can be judged now, or never will be: a scan asked about before is refused for its last few
        milliseconds (37 % of the truck's, 2026-12-28), and the ground under the truck stays unseen for it."""
        return self.broken or self.confirmed_s is None or float(end) <= self.confirmed_s

    def note_sample(self, s: LiftSample) -> None:
        key = (int(s.boot_id), s.rx_s if s.mcu_time_us is None else int(s.mcu_time_us))
        if key in self._seen:
            return  # the same STATE read again keeps its first interval
        self._seen.add(key)
        if len(self._seen) > 2 * SAMPLES_KEPT:
            self._seen = {(int(x.boot_id), x.rx_s if x.mcu_time_us is None else int(x.mcu_time_us))
                          for x in self.samples}
        self.samples.append(s)

    def note_segment(self, t: float, phase: str, loaded: bool, job: bool) -> None:
        seg = (str(phase), bool(loaded), bool(job))
        if not self.segments or self.segments[-1][1:] != seg:
            self.segments.append((float(t), *seg))

    def _segment(self, start: float, end: float):
        """The one segment confirmed over ``[start, end]``: noted at least a margin before the start, no change before
        the end (a change at ``t`` leaves beams before ``t`` under the old commands)."""
        at = None
        for seg in self.segments:
            if seg[0] <= start:
                at = seg
            elif seg[0] < end:
                return None  # a change inside the span
        if at is None or at[0] + self.transition_margin_s > start:
            return None
        return at

    def start_issues(self, state) -> dict:
        """``{cargo state: reason}`` for every cargo state whose scans the gate cannot free on the board of now --
        ``no_approval``, ``unmeasured`` (scale, reading error or speed bound), ``binding:<key>`` (the LiDAR hash, or
        the calibration id, boot, count origin or epoch of ``state``, the run's current STATE), ``no_state`` -- what
        the start can already tell; the per-scan verdict still decides every scan (Codex PR-c2 impl round 2 P2)."""
        out = {}
        for cargo in ("loaded", "unloaded"):
            a = self.approvals.get(cargo)
            if a is None:
                out[cargo] = "no_approval"
            elif None in (self.counts_per_m, self.reading_error_m, self.speed_bound_mps):
                out[cargo] = "unmeasured"
            elif a.binding.get("lidar_sha256") != self.lidar_sha256:
                out[cargo] = "binding:lidar_sha256"
            elif state is None:
                out[cargo] = "no_state"
            else:
                for k, attr in (("vehicle_calibration", "vehicle_calibration"), ("boot_id", "boot_id"),
                                ("lift_origin_count", "lift_origin_count"), ("lift_epoch", "lift_epoch")):
                    if a.binding.get(k) != int(getattr(state, attr)):
                        out[cargo] = f"binding:{k}"
                        break
        return out

    def verdict(self, first_s: float, last_s: float, margin_s: float = 0.0) -> str:
        if None in (self.counts_per_m, self.reading_error_m, self.speed_bound_mps):
            return "off:unmeasured"
        start, end = float(first_s) - float(margin_s), float(last_s) + float(margin_s)
        if self.confirmed_s is None or end > self.confirmed_s:
            return "off:segment"  # a beam the current, undecided tick may have commanded
        seg = self._segment(start, end)
        if seg is None or seg[1] not in APPROVED_PHASES or seg[3]:
            return "off:segment"
        approval = self.approvals.get("loaded" if seg[2] else "unloaded")
        if approval is None:
            return "off:no_approval"
        if approval.binding.get("lidar_sha256") != self.lidar_sha256:
            return "off:binding:lidar_sha256"
        window, why = sample_window(self.samples, start, end, self.max_gap_s)
        if why is not None:
            return f"off:{why}"
        for s in window:
            if not s.usable():
                return "off:sample"
            for k, v in (("vehicle_calibration", s.vehicle_calibration), ("boot_id", s.boot_id),
                         ("lift_origin_count", s.origin), ("lift_epoch", s.epoch)):
                if approval.binding.get(k) != v:
                    return f"off:binding:{k}"
        lo, hi = (float(x) for x in approval.lift_m)
        for h, band in height_bands(window, self.counts_per_m, self.reading_error_m, self.speed_bound_mps):
            if h - band < lo or h + band > hi:
                return "off:height"
        return "on"


class CleanScanGate(InsideFreeGate):
    """``inside_free_observed: clean_scan`` (lead 2026-12-24; docs/plans/2026-12-24-clean-scan-free.md): the truck's lift
    has no height reading, so row 4b's range can never be shown. The scan itself is asked instead: taken on a travel
    segment, loaded or not, with the lift undriven since ``LIFT_STILL_S`` before it, it frees the cells under the body
    on its beams -- unless one of them came back from inside the outline (the layer's own check, ``RETURNS_OFF``): a load
    or a fork raised into the beams does.
    Anything else is the obstacle handling as it was. It is no row-4b approval: ``start_issues`` names both cargo states."""

    LIFT_STILL_S = 0.5
    RETURNS_OFF = "off:returns"

    def __init__(self, **kw) -> None:
        super().__init__(approvals={}, counts_per_m=None, reading_error_m=None, speed_bound_mps=None, lidar_sha256=None,
                         **kw)
        self.heard_s = self.driven_s = -float("inf")  # the newest STATE, and the newest that drove the lift

    def note_sample(self, s: LiftSample) -> None:
        self.heard_s = max(self.heard_s, float(s.rx_s))
        if s.lift_duty_e4:
            self.driven_s = max(self.driven_s, float(s.rx_s))

    def verdict(self, first_s: float, last_s: float, margin_s: float = 0.0) -> str:
        start, end = float(first_s) - float(margin_s), float(last_s) + float(margin_s)
        if self.confirmed_s is None or end > self.confirmed_s:
            return "off:segment"
        seg = self._segment(start, end)
        if seg is None or seg[1] not in APPROVED_PHASES or seg[3]:
            return "off:segment"
        if self.heard_s < end:
            return "off:samples"
        return "off:lift" if self.driven_s > start - self.LIFT_STILL_S else "on"
