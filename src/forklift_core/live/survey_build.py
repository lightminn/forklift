"""The survey build's reading and choosing (docs/plans/2026-12-03-real-survey-map.md 2.2 steps 1-4, PR-C2a): what goes
to the mapping bridge, in what order, from one survey record and its supplement -- pure Python, no ROS.

Each record is read twice, one line at a time (a ten-minute survey is about 150 MB): first its STATEs and buttons
(``read_track``), then its scans (``SurveyInputs.sends``), so the scans are never all in memory.

- **Odometry**: every STATE through ``RealOdometry`` (``real_run``'s gap) and the loop's own ``odometry_step`` /
  ``odom_entry`` (``RUN_STATE_DELAY_S``, the same bound as the real run), on the steering table the record's header names
  (``steer_link``; the motor's angle without one) -- a history the whole record long, so a scan's
  ``pick_odom`` never waits. The STATEs after ``survey_end`` (``after_end``) are kept apart: they judge the end still
  only (2.1), never place a scan.
- **Breaks**: a step that lost continuity (a new boot, an encoder cut, an MCU-clock gap, a steering reading off the
  map), one that only re-references after such a step, or a STATE on another connection or boot, inside the survey
  window, is ``odometry_break`` (2.2-3: the map is
  not stitched across it).
- **Frame**: the main record's odometry is placed so that its pose at ``survey_start`` is ``origin`` (the site start,
  rear axle); a supplement's on the main record's end still: ``O_main_end o O_sup_start^-1 o O_sup(t)`` (2.3-6). A
  supplement is not joined when the main record has no end still (``supplement_unjoinable``).
- **Still windows** (the odometry within ``STILL_POS_M`` and ``STILL_YAW_RAD`` of the window's reference pose, every
  step continuous): the start -- the first ``START_STILL_S`` after ``survey_start`` (else ``start_moved``, the window
  cut where it moved); each mark -- a window of at least ``STILL_MIN_S`` within ``MARK_SEARCH_S`` of its button (the
  nearest; ``mark_<k>_not_still`` when none, ``marks_share_a_still`` when two find one window); the end -- a window
  of at least ``STILL_MIN_S`` that runs to the button and through the first STATE measured after it, its reference
  that STATE (``end_unmeasured`` / ``end_break`` / ``end_not_still`` otherwise: they block a supplement only, 2.2-4).
- **Scans**: each frame the feed accepts (``survey_scans.walk``: one feed over both records, the summary's), through
  ``from_feed`` (nothing without the SDK's first sample), ``pick_odom`` over its first-beam interval,
  ``base_from_rear`` and ``to_bridge_scan``; an unmeasured (diagnostic) scan is used and counted. Dropped and counted:
  ``scan_<why>``, ``odom_<why>``, a stamp not after the last one sent, a beam format or range limits other than the
  first sent's (slam_toolbox keeps its first laser's).
- **Choice**: the session's first ``STARTUP_SCANS`` (slam_toolbox processes the 1st and the 5th), which must lie in the
  start still; the first scan in each record's start still, in each mark's and in the end's -- forced; between them
  the ``KeyframeGate``, each sent scan taken as processed (the bridge runs ``keyframe_gate: every``); in a supplement,
  also each scan ``send_all`` takes (C2c: near a suspected person). Nothing of a record after its end node is sent: the
  end node is the record's last.
"""

from __future__ import annotations

import bisect
import dataclasses
import itertools
import math
from collections import Counter
from dataclasses import dataclass, replace

from forklift_core.mcu_link.messages import wheel_count_delta
from forklift_core.live.odom_history import odom_entry, odometry_step
from forklift_core.hostclock import NAME as LINK_CLOCK, mono_budget_s
from forklift_core.live.real_run import RUN_STATE_DELAY_S
from forklift_core.localization.slam_link import KeyframeGate
from forklift_core.localization.slam_pose import compose, invert
from forklift_core.localization.slam_real_scan import (
    from_feed,
    pick_odom,
    to_bridge_scan,
)
from forklift_core.localization.start_reloc import base_from_rear
from forklift_core.plant.real_vehicle import RealOdometry
from forklift_core.plant.record_rows import sample_from_row
from forklift_core.plant.steer_link import LinkOdometry, TurnMix, from_spec

STILL_POS_M = 0.01  # plan 2.2-4
STILL_YAW_RAD = math.radians(0.5)
STILL_MIN_S = 1.0
MARK_SEARCH_S = 5.0  # a mark's still is looked for this far either side of its button
START_STILL_S = 2.0  # plan 2.1: the odometry does not move for 2 s after [survey start]
STARTUP_LATE_NS = 10**9  # past the start still before scans outside it open the map: one received late may be the fifth
STARTUP_SCANS = 5  # slam_toolbox processes the 1st and the 5th of its first five
ODOM_MAX_GAP_S = 0.2  # real_run's RealOdometry
PICK_SPAN = 200  # history entries handed to pick_odom from the scan's start on (4 s of 50 Hz STATEs)


@dataclass(frozen=True)
class Track:
    """One record's odometry, in its raw frame (from the first STATE), times in seconds from ``ref_ns``."""

    ref_ns: int
    start_ns: int
    end_ns: int | None
    marks: tuple  # ((index, button ns), ...)
    entries: tuple  # odom_entry tuples
    after_end: tuple  # ((t_s, raw pose, continuous, measured after the button), ...) up to the first measured one
    breaks: tuple  # ((ns, why), ...) inside the survey window
    cut: bool = False  # the record did not end cleanly and was ended where it stopped (survey_record.finish_cut)

    def sec(self, ns: int) -> float:
        return (int(ns) - self.ref_ns) / 1e9

    def ns(self, t_s: float) -> int:
        return self.ref_ns + int(round(t_s * 1e9))


def odom_params(vehicle):
    """The odometry's ``EncoderSpeedParams`` from the vehicle settings (``RealVehicleConfig``) -- the survey build's
    and the teleop console's live SLAM path's one rule (the build ignores the speed bounds)."""
    from forklift_core.live.real_teleop import EncoderSpeedParams

    return EncoderSpeedParams(radius_m=tuple(vehicle.wheel_radius_m), counts_per_rev=tuple(vehicle.counts_per_wheel_rev),
                              track_m=vehicle.track_m,
                              kappa_max=max(abs(k) for k in vehicle.steering.curvature_range),
                              steering=vehicle.steering,
                              steering_rate_rad_s=float(vehicle.steering_control["steering_rate_rad_s"]),
                              axle_accel_mps2=0.5, max_age_s=0.1, dt_min_s=0.02, dt_max_s=0.2)


class OdomSteps:
    """The survey's odometry one STATE at a time -- ``read_track``'s per-STATE step, shared with the teleop console's
    live SLAM path (f-2, plan 2026-12-07-teleop-console-site-map) so the two never differ.

    ``advance(sample, conn)`` -> ``(step, continuous, event)``: the odometry step; ``continuous`` False after a cut, a
    re-reference, a new connection or a new boot (``event`` names it, else None). ``entry(state, step, hi_s, delay_b,
    continuous)`` -> the loop-format history entry (``odom_history.odom_entry``) with the continuity applied."""

    def __init__(self, vehicle, params, state_delay_s: float = RUN_STATE_DELAY_S) -> None:
        self.play = None  # the loose steering link's wheel (``use_link``), else the motor's angle
        self.odo = RealOdometry(vehicle, max_gap_s=ODOM_MAX_GAP_S)
        self.params, self.state_delay_s = params, float(state_delay_s)
        self._mix = self._counts = None  # by the rear wheels' difference too (``use_link``); the counts of the last STATE taken
        self._prev = self._key = None
        self._has = False

    def use_link(self, link, *, wheels: bool = False) -> None:
        """The steering table the bridge drove the survey with (its header's ``steer_link``): this odometry turns on the
        same wheel (plan 2026-12-22-explore-steer-link). ``wheels`` (its ``turn_wheels``, a survey driven by hand): and by
        the rear wheels' difference, as the console's own pose did (``bridge_scan.ScanPermit.set_turn``)."""
        self.play, self._mix = LinkOdometry(link, self.odo.cfg.steering), TurnMix() if wheels else None

    def _turned(self, was, state, step):
        """The step with half of its turn by the rear wheels."""
        if step.reason == "time_not_increasing":
            return step
        before, self._counts = self._counts, (int(state.wheel_count_left), int(state.wheel_count_right))
        if not step.integrated or before is None:
            self._mix.clear()
            return step
        c = self.odo.cfg
        left, right = (wheel_count_delta(self._counts[w], before[w]) * 2.0 * math.pi / c.counts_per_wheel_rev[w] * c.wheel_radius_m[w]
                       for w in (0, 1))
        x, y, yaw = step.pose
        pose = (x, y, yaw + self._mix.more(math.hypot(x - was[0], y - was[1]), (right - left) / c.track_m - (yaw - was[2])))
        self.odo.pose = pose
        return replace(step, pose=pose)

    def advance(self, sample, conn):
        k = (conn, int(sample.state.boot_id))
        was = self.odo.pose
        step = odometry_step(self.odo, sample.state, self.play)
        if self._mix is not None:
            step = self._turned(was, sample.state, step)
        # a step that only re-references (after a cut or a steering reading off the map) did not measure the
        # motion since the STATE before it: not continuous either (Codex C2a re-review 5 P2)
        continuous = not step.continuity_broken and step.reason != "rereference"
        event = None
        if self._key is not None and k != self._key:
            continuous = False
            event = "new_connection" if k[0] != self._key[0] else "boot_changed"
        elif not continuous:
            event = f"odometry_{step.reason}"
        self._key = k
        return step, continuous, event

    def entry(self, state, step, hi_s: float, delay_b, continuous: bool):
        entry, self._prev = odom_entry(state, step, hi_s=hi_s, delay_b=delay_b, state_delay_s=self.state_delay_s,
                                       prev=self._prev, has_history=self._has, params=self.params,
                                       v_scan_mps=math.inf, kappa_max=1.0,
                                       steering_rad=None if self.play is None
                                       else self.play.odometry_angle(float(state.steering_rad)))
        self._has = True
        return entry if continuous else (*entry[:3], False, *entry[4:])


def read_track(rows, *, vehicle, params, state_delay_s: float = RUN_STATE_DELAY_S) -> Track:
    """A record's rows (an iterable, read once) -> its ``Track``; ``ValueError`` without one ``survey_start``."""
    steps = OdomSteps(vehicle, params, state_delay_s)
    ref = start = end = None
    cut = False
    marks, entries, after, events = [], [], [], []
    for row in rows:
        t = row.get("t")
        if t == "header":
            if row.get("link_clock") == LINK_CLOCK:
                # delay_bound_s converted from the RAW clock (hostclock, v3): the budget is stated for the RAW bound
                steps.state_delay_s = mono_budget_s(state_delay_s)
            if row.get("steer_link") is not None:
                steps.use_link(from_spec(row["steer_link"]), wheels=row.get("turn_wheels") is True)
        elif t == "survey_start":
            if start is not None:
                raise ValueError("the record has two survey_start rows")
            start = int(row["host_ns"])
        elif t == "survey_mark":
            marks.append((int(row["index"]), int(row["host_ns"])))
        elif t == "survey_end":
            end = int(row["host_ns"])
        elif t == "footer":
            cut = bool(row.get("cut"))
        elif t == "state":
            sample = sample_from_row(row)
            host = int(sample.host_ns)
            if ref is None:
                ref = host
            step, continuous, event = steps.advance(sample, row.get("conn"))
            if event is not None:
                events.append((host, event))
            d = row.get("delay_bound_s")
            if row.get("after_end"):
                measured = end is not None and d is not None and host - float(d) * 1e9 > end
                after.append(((host - ref) / 1e9, tuple(float(v) for v in step.pose), continuous, measured))
                continue
            entries.append(steps.entry(sample.state, step, (host - ref) / 1e9, d, continuous))
    if start is None:
        raise ValueError("the record has no survey_start")
    if ref is None:
        raise ValueError("the record has no STATE")
    k = next((i for i, a in enumerate(after) if a[3]), None)
    after = after[:k + 1] if k is not None else after
    hi = end if end is not None else math.inf
    return Track(ref, start, end, tuple(marks), tuple(entries), tuple(after),
                 tuple(e for e in events if start <= e[0] <= hi), cut)


def _near(a, b) -> bool:
    dyaw = math.atan2(math.sin(a[2] - b[2]), math.cos(a[2] - b[2]))
    return math.hypot(a[0] - b[0], a[1] - b[1]) <= STILL_POS_M and abs(dyaw) <= STILL_YAW_RAD


def still_runs(points, *, max_gap_s: float = ODOM_MAX_GAP_S) -> list:
    """``points`` ``(t_s, pose, continuous)`` in time order -> ``(i0, i1)`` index runs, each point after the first
    continuous, within the tolerance of the first and at most ``max_gap_s`` after the one before (a point that breaks
    any starts the next run: a receipt gap is unmeasured time, Codex C2a re-review 2 P2)."""
    runs, i0 = [], 0
    for j in range(1, len(points)):
        if not (points[j][2] and _near(points[j][1], points[i0][1])
                and points[j][0] - points[j - 1][0] <= max_gap_s):
            runs.append((i0, j - 1))
            i0 = j
    if points:
        runs.append((i0, len(points) - 1))
    return runs


@dataclass(frozen=True)
class Still:
    lo_ns: int
    hi_ns: int
    pose: tuple  # the raw odometry pose of the window's reference point

    def holds(self, ns: int) -> bool:
        return self.lo_ns <= ns <= self.hi_ns

    def covers(self, lo_ns: int, hi_ns: int) -> bool:
        """The whole of ``[lo_ns, hi_ns]`` -- a scan's first-beam interval -- lies in the still."""
        return self.lo_ns <= lo_ns and hi_ns <= self.hi_ns


def _points(track: Track, lo_s: float, hi_s: float) -> list:
    """``(receipt s, pose, continuous, earliest measurement s)`` of the entries received in ``[lo_s, hi_s]`` -- the
    last ``-inf`` for a STATE without a delay bound (``odom_entry`` leaves it out of the history's evidence: it may
    have been measured any time before its receipt; Codex C2a re-review 4 P2)."""
    return [(e[1], e[2], e[3], e[0] if e[4] else -math.inf) for e in track.entries if lo_s <= e[1] <= hi_s]


def start_still(track: Track) -> tuple[Still | None, str | None]:
    """The start still and ``None``, or the part before it moved and ``start_moved``. The 2 s are measured from the
    button to their end: the points run from the last STATE at or before the button (at most ``ODOM_MAX_GAP_S``
    before it; received before the button, so measured before it) through the first measured at or after the 2 s
    (its earliest measurement time, not its receipt; Codex C2a re-review 3 P2), inside the survey window, with no
    receipt gap past ``ODOM_MAX_GAP_S`` between (``None, start_unmeasured`` without those ends -- a record that ended
    sooner, or whose STATEs began after the button, has no start still; Codex C2a review P2, re-review 2 P2).

    The window a forced node falls in (``Still.covers`` a scan's whole first-beam interval, re-review 5 P2) begins
    where the truck is known still before the button -- back over the STATEs at the reference pose, each step measured,
    at most ``STILL_MIN_S`` -- so a scan stamped at the button, whose first beam may be a little earlier, is in it."""
    t0, t1 = track.sec(track.start_ns), track.sec(track.start_ns) + START_STILL_S
    if track.end_ns is not None and track.sec(track.end_ns) < t1:
        return None, "start_unmeasured"
    before = [e[1] for e in track.entries if e[1] <= t0]
    last = next((e[1] for e in track.entries if e[4] and e[0] >= t1), None)
    if not before or t0 - before[-1] > ODOM_MAX_GAP_S or last is None:
        return None, "start_unmeasured"
    pts = _points(track, before[-1], last)
    i0, i1 = still_runs(pts)[0]
    ref = pts[0][1]
    es, j = track.entries, len(before) - 1  # entries[j] is the reference (received at or before the button)
    while (j > 0 and es[j][3] and _near(es[j - 1][2], ref) and es[j][1] - es[j - 1][1] <= ODOM_MAX_GAP_S
           and t0 - es[j - 1][1] <= STILL_MIN_S):
        j -= 1
    lo = track.ns(es[j][1])
    if i1 == len(pts) - 1:
        return Still(lo, track.ns(t1), ref), None
    hi = max(p[3] for p in pts[:i1 + 1])  # the latest earliest-measurement before it moved (re-review 4)
    return Still(lo, track.ns(hi) if math.isfinite(hi) else lo, ref), "start_moved"


def mark_still(track: Track, button_ns: int) -> Still | None:
    """The still of at least ``STILL_MIN_S`` within ``MARK_SEARCH_S`` of the button nearest to it (a late press still
    finds it), or None."""
    tb = track.sec(button_ns)
    pts = _points(track, tb - MARK_SEARCH_S, tb + MARK_SEARCH_S)
    best = None
    for i0, i1 in still_runs(pts):
        # from the first's receipt to the latest earliest-measurement in the run: the time the truck is known still
        # (a forced node falls inside it; Codex C2a re-review 4 P2)
        a, b = pts[i0][0], max(p[3] for p in pts[i0:i1 + 1])
        if b - a < STILL_MIN_S:
            continue
        d = 0.0 if a <= tb <= b else min(abs(a - tb), abs(b - tb))
        if best is None or d < best[0]:
            best = (d, Still(track.ns(a), track.ns(b), pts[i0][1]))
    return None if best is None else best[1]


def end_still(track: Track) -> tuple[Still | None, str | None]:
    """The end still -- running to the button and through the first STATE measured after it, every step continuous,
    the odometry within the tolerance of that STATE's pose, at least ``STILL_MIN_S`` up to the button -- or the reason
    there is none (plan 2.1, 2.2-4)."""
    if track.end_ns is None:
        return None, "end_unmeasured"
    if not track.after_end or not track.after_end[-1][3]:
        return None, "end_unmeasured"
    te = track.sec(track.end_ns)
    pts = [(e[1], e[2], e[3]) for e in track.entries if e[1] <= te] + [(a[0], a[1], a[2]) for a in track.after_end]
    ref = pts[-1][1]
    i = len(pts) - 1
    while i > 0 and pts[i][2] and _near(pts[i - 1][1], ref) and pts[i][0] - pts[i - 1][0] <= ODOM_MAX_GAP_S:
        i -= 1
    if not all(p[2] for p in pts[i + 1:]):
        return None, "end_break"
    if any(not p[2] for p in pts[len(pts) - len(track.after_end):]):
        return None, "end_break"
    if te - pts[i][0] < STILL_MIN_S:
        return None, "end_not_still"
    return Still(track.ns(pts[i][0]), track.end_ns, ref), None


@dataclass(frozen=True)
class RecordPlan:
    start: Still | None
    marks: dict  # index -> Still
    end: Still | None
    frame: tuple  # raw odometry -> build frame: compose(frame, raw pose)
    end_pose: tuple | None  # the end still's pose in the build frame (a supplement is placed on it)


@dataclass(frozen=True)
class Candidate:
    n: int  # the record (0 main, 1 supplement)
    stamp_ns: int
    measured: bool
    key: tuple  # (feed_gen, producer_gen, scan_id)
    rear: tuple  # the odometry pose (rear axle) at the first beam, in the build frame
    base: tuple  # odom <- base_link sent to the bridge
    scan: object  # slam_link.Scan (scan_id 0 until sent)
    flo_ns: int  # the first beam's interval (= stamp_ns when not measured)
    fhi_ns: int


@dataclass(frozen=True)
class Send:
    scan: object  # slam_link.Scan with its scan id
    candidate: Candidate
    roles: tuple  # "startup", "start", "mark_<k>", "end", "keyframe", "send_all"
    expect_pose: bool  # the bridge answers it with a /pose (not one of slam_toolbox's start-up drops 2-4)


def _raw_at_start(track: Track) -> tuple:
    t0 = track.sec(track.start_ns)
    e = next((e for e in track.entries if e[1] >= t0), None) or track.entries[-1]
    return e[2]


class SurveyInputs:
    """The build's inputs for ``records`` (paths: the main record, then its supplement if any): the tracks and plans
    at construction (the first read), the bridge's scans from ``sends()`` (the second). ``problems``: ``(record,
    why)`` -- the report's reasons; ``counts``: what was dropped and why."""

    def __init__(self, records, *, vehicle, params, lidar_cfg, origin_rear, rear_offset_m: float,
                 state_delay_s: float = RUN_STATE_DELAY_S, send_all=None) -> None:
        from forklift_core.live.survey_scans import iter_rows

        self.lidar_cfg, self.rear_offset_m, self.send_all = lidar_cfg, float(rear_offset_m), send_all
        self.origin_rear = tuple(float(v) for v in origin_rear)
        self.problems: list = []
        self.counts: Counter = Counter()
        self.start_base = None  # ``sends``: the base pose at the button, when the first scan is of later than its still
        self.records = list(records)
        self.tracks = [read_track(iter_rows(p), vehicle=vehicle, params=params, state_delay_s=state_delay_s)
                       for p in self.records]
        self.plans: list = []
        for n, tr in enumerate(self.tracks):
            if tr.cut:
                self.problems.append((n, "record_cut"))
            if tr.breaks:
                self.problems.append((n, "odometry_break"))
            if n == 0:
                origin = tuple(float(v) for v in origin_rear)
            else:
                main_end = self.plans[0].end_pose
                if main_end is None:
                    # nothing to place the supplement on (plan 2.3-6): it is left out, not stitched
                    self.problems.append((n, "supplement_unjoinable"))
                    self.records, self.tracks = self.records[:n], self.tracks[:n]
                    break
                origin = main_end
            raw0 = _raw_at_start(tr)
            frame = compose(origin, invert(raw0))
            start, why = start_still(tr)
            if why is not None:
                self.problems.append((n, why))
            marks: dict = {}
            if n == 0:
                for k, ns in tr.marks:
                    s = mark_still(tr, ns)
                    if s is None:
                        self.problems.append((n, f"mark_{k}_not_still"))
                    elif any(s.lo_ns <= o.hi_ns and o.lo_ns <= s.hi_ns for o in marks.values()):
                        self.problems.append((n, "marks_share_a_still"))
                    else:
                        marks[k] = s
            end, why = end_still(tr)
            if why is not None:
                self.problems.append((n, why))
            self.plans.append(RecordPlan(start, marks, end, frame,
                                         None if end is None else compose(frame, end.pose)))
        self._read_problems = list(self.problems)  # the first read's; each run of sends() starts from them

    # --- the second read: the scans ----------------------------------------------------------------------------------
    def candidates(self):
        from forklift_core.live.survey_scans import walk
        from forklift_core.sensors.scan_feed import ScanFeed

        feed = ScanFeed()
        for n, row, _recv, scan in walk(self.records, feed):
            if row.get("t") != "survey_scan":
                continue
            if scan is None:
                self.counts["scan_refused_by_feed"] += 1
                continue
            s, why = from_feed(scan, self.lidar_cfg)
            if s is None:
                self.counts[f"scan_{why}"] += 1
                continue
            tr, plan = self.tracks[n], self.plans[n]
            if s.stamp_ns < tr.start_ns:
                # the bridge records from its own start: a scan before [survey start] is no survey
                self.counts["scan_before_start"] += 1
                continue
            lo, hi = tr.sec(s.flo_ns), tr.sec(s.fhi_ns)
            k0 = max(self._index(n, lo) - 1, 0)  # the last entry ending at or before the interval, and on from it
            rear, why = pick_odom(tr.entries[k0:k0 + PICK_SPAN], lo, hi, tr.sec(s.stamp_ns))
            if rear is None:
                self.counts[f"odom_{why}"] += 1
                continue
            pose = compose(plan.frame, rear)
            base = base_from_rear(pose, self.rear_offset_m)
            b, why = to_bridge_scan(s, 0, base)
            if b is None:
                self.counts[f"scan_{why}"] += 1
                continue
            self.counts["measured" if s.measured else "diagnostic"] += 1
            yield Candidate(n, int(s.stamp_ns), bool(s.measured), tuple(s.key), tuple(pose), tuple(base), b,
                            int(s.flo_ns), int(s.fhi_ns))

    def _index(self, n: int, t_s: float) -> int:
        his = getattr(self, "_his", None)
        if his is None:
            his = self._his = [[e[1] for e in tr.entries] for tr in self.tracks]
        return bisect.bisect_right(his[n], t_s)

    def _from_start(self, cands):
        """``(cands, lost)``: ``lost`` when the main record's start still holds no five scans (or there is no still), so
        the start-up scans are the first after the button instead -- known before the first is passed over, since the
        first is the map's start node."""
        start = self.plans[0].start if self.plans else None
        if start is None:
            return cands, True
        held, inside = [], 0
        for c in cands:
            held.append(c)
            inside += c.n == 0 and start.covers(c.flo_ns, c.fhi_ns)
            if inside >= STARTUP_SCANS or c.n > 0 or c.flo_ns > start.hi_ns + STARTUP_LATE_NS:
                break
        return itertools.chain(held, cands), inside < STARTUP_SCANS

    def sends(self, gate: KeyframeGate | None = None):
        """The bridge's scans in order (the second read). After it is exhausted, ``problems`` holds what the choice
        found: the start-up scans outside the start still, a still without a scan. Each run starts afresh (its own
        forced nodes, problems and counts; Codex C2a review P2). A supplement's scans go only after the main record's
        end node was sent: they are placed on it (plan 2.3-6; ``supplement_unjoinable`` otherwise)."""
        gate = gate if gate is not None else KeyframeGate()
        self.problems, self.counts = list(self._read_problems), Counter()
        sent_roles = [set() for _ in self.tracks]
        last = fmt = None
        startup = 0
        done: set = set()
        unjoined: set = set()
        cands, startup_lost = self._from_start(self.candidates())
        self.start_base = tuple(base_from_rear(self.origin_rear, self.rear_offset_m)) if startup_lost else None
        sid = 0
        for c in cands:
            if c.n in done:
                self.counts["after_end_node"] += 1
                continue
            if c.n > 0 and 0 not in done:
                self.counts["supplement_without_main_end"] += 1
                if c.n not in unjoined:
                    unjoined.add(c.n)
                    self.problems.append((c.n, "supplement_unjoinable"))
                continue
            if last is not None and c.stamp_ns <= last:
                self.counts["stamp_not_increasing"] += 1
                continue
            # slam_toolbox's Karto laser is the first LaserScan's -- its beams, angles and range limits (Codex
            # C3c-2 round 1 P2-3): a scan with another of these is dropped, so the erase check's model is the map's
            f = (len(c.scan.ranges_m), c.scan.angle_min_rad, c.scan.angle_increment_rad, c.scan.range_min_m,
                 c.scan.range_max_m)
            if fmt is not None and f != fmt:
                self.counts["format_changed"] += 1
                continue
            plan, seen = self.plans[c.n], sent_roles[c.n]
            if startup < STARTUP_SCANS and (plan.start is None or not plan.start.covers(c.flo_ns, c.fhi_ns)):
                # the start-up five are the first five wholly inside the main record's start still (plan 2.2-4). Past
                # that still, or with none, the first scans there are open the map all the same (keep-going audit B1:
                # a STATE gap or a nudge in the first 2 s left the whole survey without a map); each carries its own
                # odometry pose, and the problem stays in the report
                self.counts["startup_outside_still"] += 1
                if not startup_lost and plan.start is not None and c.flo_ns <= plan.start.hi_ns + STARTUP_LATE_NS:
                    continue
                startup_lost = True
                self.start_base = tuple(base_from_rear(self.origin_rear, self.rear_offset_m))
            roles = []
            verdict = gate.classify(c.stamp_ns / 1e9, c.base)
            expect = verdict != "startup_drop"
            if startup < STARTUP_SCANS:
                roles.append("startup")
            # a forced node is a scan slam_toolbox processes, never one of its start-up drops (Codex C2a re-review 2
            # P2): the next scan in the still takes it; its whole first-beam interval lies in the still (re-review 5)
            if expect and "start" not in seen and ((startup_lost and c.n == 0) or (
                    plan.start is not None and plan.start.covers(c.flo_ns, c.fhi_ns))):
                roles.append("start")
            for k, w in plan.marks.items():
                if expect and f"mark_{k}" not in seen and w.covers(c.flo_ns, c.fhi_ns):
                    roles.append(f"mark_{k}")
            # the end node closes its record: never before the session's start-up five, which are all the main
            # record's (plan 2.2-4; Codex C2a re-review 3 P2)
            if (expect and plan.end is not None and plan.end.covers(c.flo_ns, c.fhi_ns)
                    and startup + 1 >= STARTUP_SCANS):
                roles.append("end")
            if verdict == "expect_pose" and startup >= STARTUP_SCANS:
                roles.append("keyframe")
            if not roles and c.n > 0 and self.send_all is not None and self.send_all(c):
                roles.append("send_all")
            if not roles:
                continue
            if startup < STARTUP_SCANS:
                startup += 1
            if expect:
                gate.processed(c.stamp_ns / 1e9, c.base)
            seen.update(roles)
            sid += 1
            last, fmt = c.stamp_ns, f
            if "end" in roles:
                done.add(c.n)
            yield Send(dataclasses.replace(c.scan, scan_id=sid), c, tuple(roles), expect)
        if startup_lost or startup < STARTUP_SCANS:
            self.problems.append((0, "startup_not_still" if startup_lost else "startup_short"))
        for n, plan in enumerate(self.plans):
            if n in unjoined:
                continue
            seen = sent_roles[n]
            if plan.start is not None and "start" not in seen:
                self.problems.append((n, "start_no_scan"))
            for k in plan.marks:
                if f"mark_{k}" not in seen:
                    self.problems.append((n, f"mark_{k}_no_scan"))
            if plan.end is not None and "end" not in seen:
                self.problems.append((n, "end_no_scan"))


END_PROBLEMS = ("end_unmeasured", "end_break", "end_not_still", "end_no_scan")  # block a supplement only (2.2-4)

__all__ = ["END_PROBLEMS", "OdomSteps", "MARK_SEARCH_S", "START_STILL_S", "STARTUP_SCANS", "STILL_MIN_S", "STILL_POS_M",
           "STILL_YAW_RAD", "Candidate", "RecordPlan", "Send", "Still", "SurveyInputs", "Track", "end_still",
           "mark_still", "odom_params", "read_track", "start_still", "still_runs"]
