"""The truck's place corrected while it drives (plan 2026-12-22-goto-live-fix.md).

Once a second the newest moving scan is matched to the survey map's walls, from where the last standing look and the rear
encoders say the truck was at the scan's middle beam. The answer is a transform map <- encoders, so one that comes late
corrects the same as one that comes at once: what was driven meanwhile is in the encoders. The match runs in a process
of its own (``MatchApart``): the client that drives sends a command every 50 ms.
"""

from __future__ import annotations

import collections
import math
import multiprocessing
import signal
import time

import numpy as np

from forklift_core.survey.standing_match import StandingMatchConfig, compose

EVERY_S = 1.0
SCAN_S = 0.1  # one turn of the LiDAR; its middle beam is half of it after the first
ANSWER_S = 3.0  # an answer later than this is not taken
DEAD_S = 15.0  # and none for this long ends the matching (the client stands and looks as before)
READY_S = 60.0  # nor is it waited for longer than this to be built
GAP_S = 0.3  # encoder states further apart than this do not say where the truck was between them
STEP_M, STEP_RAD = 0.10, math.radians(3.0)  # a correction up to this is driven on with; the survey drives' were <= 0.05
SAME_M, SAME_RAD = 0.05, math.radians(1.5)  # a larger one is believed when the next match says the same
GAIN = 0.5  # of a match's correction taken: one scan is off by some cm (1.7 median, 4.8 most)
_BOUND = StandingMatchConfig()  # what the encoders may drift from a standing look (measured: under half of it)
# ... and never more than this, inside the next standing look's own limit (0.6 m, 10 deg); measured: 0.33 m, 3.2 deg
FAR_M, FAR_RAD = _BOUND.bound_max_m - 0.10, _BOUND.bound_max_rad - math.radians(2.0)
FAR_AGAIN_M = 1.0  # driven before the same distance stands the truck again, its look refused


def _inv(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2])


def apart(a, b) -> tuple[float, float]:
    return math.hypot(a[0] - b[0], a[1] - b[1]), abs(math.remainder(a[2] - b[2], 2 * math.pi))


class WheelTrail:
    """The encoders' poses of the last ``keep_s``, read at a scan's time."""

    def __init__(self, keep_s: float = 3.0) -> None:
        self.keep_s, self._rows = keep_s, collections.deque()

    def add(self, stamp_s, wheel) -> None:
        """``wheel`` (x, y, yaw, restarts, driven_m) of the state stamped ``stamp_s``."""
        if stamp_s is None or wheel is None or (self._rows and stamp_s <= self._rows[-1][0]):
            return
        self._rows.append((float(stamp_s), *wheel))
        while self._rows[-1][0] - self._rows[0][0] > self.keep_s:
            self._rows.popleft()

    def last(self) -> tuple | None:
        return self._rows[-1][1:] if self._rows else None

    def at(self, t: float) -> tuple | None:
        """The pose at ``t``; None outside the trail, across a gap or an encoder restart."""
        rows = self._rows
        for a, b in zip(reversed(list(rows)[:-1]), reversed(rows)):
            if a[0] <= t <= b[0]:
                if b[0] - a[0] > GAP_S or a[4] != b[4]:
                    return None
                f = (t - a[0]) / (b[0] - a[0])
                return (a[1] + f * (b[1] - a[1]), a[2] + f * (b[2] - a[2]),
                        a[3] + f * math.remainder(b[3] - a[3], 2 * math.pi), a[4], a[5] + f * (b[5] - a[5]))
        return None


def _serve(conn, footprint, mount, config, points) -> None:
    signal.signal(signal.SIGINT, signal.SIG_IGN)  # the client's to answer
    import os

    from forklift_core.survey.standing_match import StandingMatcher

    os.nice(5)  # the bridge and the client come first
    m = StandingMatcher(footprint, mount, config)
    m.preset(points)
    m.fit()
    # the compiled search built before the first question: seconds on the Jetson
    m.look((0.0, 0.0, 0.0), [(np.full(360, 3.0), 0.0, 2 * math.pi / 360, None)], 0.0, commit=False)
    conn.send("ready")
    while True:
        try:
            tag, believed, scan, since_m = conn.recv()
        except EOFError:  # the client is gone
            return
        t0 = time.perf_counter()
        r = m.look(believed, [scan], since_m, commit=False)  # nothing committed: ``since_m`` is the path since the last
        try:
            conn.send((tag, r.status == "accepted", r.reason, r.rear, r.stats, 1e3 * (time.perf_counter() - t0)))
        except OSError:
            return


class MatchApart:
    """The matcher in a process of its own; ``ask`` and ``poll`` never wait."""

    def __init__(self, footprint, mount, config, points) -> None:
        spawn = multiprocessing.get_context("spawn")  # a fork of a process with threads may hold their locks for good
        self._conn, theirs = spawn.Pipe()
        self.process = spawn.Process(target=_serve, args=(theirs, footprint, mount, config, points), daemon=True)
        self.process.start()
        theirs.close()
        self.ready = False

    def ask(self, *question) -> None:
        self._conn.send(question)

    def poll(self):
        """The answer, or None. OSError or EOFError: the process ended."""
        if not self._conn.poll():
            return None
        got = self._conn.recv()
        if got == "ready":
            self.ready = True
            return None
        return got

    def close(self) -> None:
        self.process.kill()
        self.process.join(timeout=2.0)


class LiveFix:
    """When to ask, and what an answer is worth. ``step`` once per command, on a leg only."""

    def __init__(self, matcher) -> None:
        self.matcher, self.trail = matcher, WheelTrail()
        self.off: str | None = None  # why no more is asked
        self.rows: list = []  # each match, for the record
        self._look = None  # the last accepted standing look: (map <- encoders, restarts, driven_m)
        self._since = 0.0  # driven_m of the last match taken, standing or not
        self._gen = 0
        self._out = None  # the question out: (tag, asked at, the encoders at the scan, stamp, map <- encoders then)
        self._big = None  # a large correction the next match may repeat: map <- encoders
        self._far_at = None  # driven_m where the place too far from the standing look last stood the truck
        self._next = 0.0
        self._last_stamp = -math.inf
        self._born = None  # the first step or idle turn

    def stood(self, corr, restarts, driven_m) -> None:
        """An accepted standing look: what the matches on the way are held against."""
        self.drop()
        self._look, self._since = (tuple(corr), restarts, float(driven_m)), float(driven_m)
        self._far_at = None

    def drop(self) -> None:
        """The leg is over, or a standing look says where the truck is: no answer still out counts, and no scan of
        before (its place is in no trail any more)."""
        self._gen += 1
        self._big, self.trail = None, WheelTrail()

    def idle(self, now: float) -> None:
        """No leg is driven: the process is heard all the same (built, or ended)."""
        if self.off is None:
            try:
                if self.matcher.poll() is not None:
                    self._out = None
                self._watch(now)
            except (OSError, EOFError):
                self._end("process_ended")

    def _watch(self, now: float) -> None:
        self._born = now if self._born is None else self._born
        if not self.matcher.ready and now - self._born > READY_S:
            self._end("not_ready")
        elif self._out is not None and now - self._out[1] > DEAD_S:
            self._end("no_answer")

    def _end(self, why: str) -> None:
        self.off = why
        self.matcher.close()

    def step(self, now: float, corr, restarts, scans) -> dict | None:
        """``corr`` the client's map <- encoders, ``scans`` [(stamp_s of the first beam, () -> (ranges, angle_min,
        angle_increment) or None)], oldest first. None, {"look": why} (stand and look), or {"corr", "driven_m",
        "stamp_s", "rear", "stats"}: the corrected map <- encoders, and the scan it is of with the rear axle then."""
        said = None
        if self.off is None:
            try:
                got = self.matcher.poll()
                said = None if got is None else self._answer(now, got, corr, restarts)
                self._watch(now)
                if self.off is None and self._out is None and self.matcher.ready and now >= self._next:
                    self._ask(now, corr, restarts, scans)
            except (OSError, EOFError):
                self._end("process_ended")
        if said is None and self._strayed(corr, restarts):
            return {"look": "far_from_look"}
        return said

    def _strayed(self, corr, restarts) -> bool:
        """The place the truck drives by is too far from its last standing look's, carried by the encoders: a heading
        pulled aside takes it on out as it drives, matches or none, their process alive or not. It stands while a
        standing look can still say the truck is where the encoders had it (Codex r3-r5 P1)."""
        w = self.trail.last()
        if w is None or self._look is None or self._look[1] != restarts:
            return False
        if self._far_at is not None and w[4] - self._far_at < FAR_AGAIN_M:
            return False  # it stood for this, and the look was refused
        if not self._from_look(compose(corr, w[:3]), w)[2]:
            return False
        self._far_at = w[4]
        return True

    def _from_look(self, rear, w) -> tuple:
        """(m, rad, too far) of ``rear`` from where the encoders at ``w`` carried the last standing look."""
        d = max(0.0, w[4] - self._look[2])
        far, turn = apart(rear, compose(self._look[0], w[:3]))
        return far, turn, (far > min(FAR_M, _BOUND.bound_m + _BOUND.bound_per_m * d)
                           or turn > min(FAR_RAD, _BOUND.bound_rad + _BOUND.bound_rad_per_m * d))

    def _ask(self, now, corr, restarts, scans) -> None:
        if self._look is None or self._look[1] != restarts:
            return  # no standing look to hold a match against
        for stamp, read in reversed(list(scans)):
            mid = float(stamp) + SCAN_S / 2
            if mid <= self._last_stamp:
                return
            w = self.trail.at(mid)
            if w is None or w[3] != restarts:
                continue  # the encoders' state after it is not in yet: the one before
            scan = read()
            if scan is None:
                continue
            self._last_stamp, self._next = mid, now + EVERY_S
            self._out = (self._gen, now, w, mid)
            self.matcher.ask(self._gen, compose(corr, w[:3]), (*scan, None), max(0.0, w[4] - self._since))
            return

    def _answer(self, now, got, corr, restarts) -> dict | None:
        tag, accepted, reason, rear, stats, ms = got
        gen, asked, w, stamp = self._out
        self._out = None
        row = {"stamp_s": round(stamp, 3), "ms": round(ms, 1), "late_s": round(now - asked, 3),
               "wheel": [round(float(v), 4) for v in w], "rear": [round(float(v), 4) for v in rear],
               **{k: stats[k] for k in ("points", "inlier_fraction", "min_information", "spread_m") if k in stats}}
        self.rows.append(row)
        row["taken"] = "refused:" + reason if not accepted else None
        if tag != self._gen or gen != self._gen or restarts != w[3]:
            row["taken"] = "leg_over"
            return None
        if now - asked > ANSWER_S:
            row["taken"], self._big = "late", None
            return None
        if not accepted:
            self._big = None
            return None
        here = compose(corr, w[:3])
        off, turn = apart(rear, here)
        row.update(shift_m=round(off, 4), turn_deg=round(math.degrees(turn), 3))
        # the matches together are held to what the encoders may have drifted since the truck last stood and looked:
        # a wall pattern that pulls the same way each time is not followed for ever (review 2026-12-22). The next
        # standing look is held to the same distance, so it can say the truck is where the encoders had it
        far, far_turn, over = self._from_look(rear, w)
        row.update(from_look_m=round(far, 4), from_look_deg=round(math.degrees(far_turn), 3),
                   path_m=round(max(0.0, w[4] - self._look[2]), 3))
        if over:
            row["taken"], self._big = "far_from_look", None
            return None
        new = compose(rear, _inv(w[:3]))
        if off > STEP_M or turn > STEP_RAD:
            if self._big is not None:
                m, a = apart(rear, compose(self._big, w[:3]))
                if m <= SAME_M and a <= SAME_RAD:
                    row["taken"], self._big = "look", None
                    return {"look": "large_correction"}
            row["taken"], self._big = "waits", new
            return None
        half = (here[0] + GAIN * (rear[0] - here[0]), here[1] + GAIN * (rear[1] - here[1]),
                here[2] + GAIN * math.remainder(rear[2] - here[2], 2 * math.pi))
        new, last = compose(half, _inv(w[:3])), self.trail.last() or w
        self._big = None
        if self._from_look(compose(new, last[:3]), last)[2]:  # by where the truck is now: not to be driven by
            row["taken"] = "far_from_look"
            return None
        row["taken"], self._since = "yes", w[4]
        return {"corr": new, "rear": half, "driven_m": w[4], "stamp_s": stamp, "stats": stats}

    def close(self) -> None:
        self.matcher.close()


__all__ = ["LiveFix", "MatchApart", "WheelTrail"]
