"""The survey build's offline L4 start check (docs/plans/2026-12-03-real-survey-map.md 2.7-4): the operating start --
``RealScanSource``, the layer's intake (``real_layer.intake_refusal``) and ``RealSlamSource(mode="operating")`` -- run
on the recorded inputs against a real-mode bridge on the final bundle, so the check is the operating code's, not a
restatement of its rules.

This module holds the replay's pieces:

- ``RecordSocket``: the recorded raw datagrams handed out, each once its recorded receipt has come on the record clock
  (the source reads it as it reads the scan container's socket);
- ``RecordClock``: the record clock -- from one second before the scene's start ``lo`` in real time (the feed
  establishes its clock pair), held at ``lo`` until the bridge is ready for scans (the truck stands while the bridge
  comes up; the first start scan is the newest one then), then on in real time. ``RealSlamSource`` keeps the host
  clock: its 20 s deadline runs from the hello, the bring-up included."""

from __future__ import annotations

import collections
import time

PREROLL_NS = 1_000_000_000  # the record clock starts this long before lo


class RecordSocket:
    """``recv`` hands out ``(receipt ns, bytes)`` datagrams in order, each once ``clock()`` (the record clock) has
    reached its receipt; ``BlockingIOError`` when none is due (the operating socket is non-blocking). After the last,
    the socket stays quiet (``exhausted``)."""

    def __init__(self, datagrams, *, clock) -> None:
        self._q = collections.deque((int(ns), bytes(data)) for ns, data in datagrams)
        self.clock = clock
        self.handed = 0

    @property
    def exhausted(self) -> bool:
        return not self._q

    def recv(self, _n: int) -> bytes:
        if not self._q or self._q[0][0] > int(self.clock()):
            raise BlockingIOError
        self.handed += 1
        return self._q.popleft()[1]

    def close(self) -> None:
        self._q.clear()


class RecordClock:
    """The record clock (ns on the record's host clock). ``held``: at ``lo`` and waiting for ``release``;
    ``held_ns``: how long it held -- the hold only, not the record host's clock against this host's (another boot).
    ``end_ns`` (``survey_end``): the clock never reads past it, so the source's own receipt clock and the last call's
    time are both the end point (Codex C3 round 9 P2: a later read sees a gap that opened only after the record ended);
    ``ended``: it has reached it."""

    def __init__(self, *, lo_ns: int, end_ns: int | None = None, host=time.monotonic_ns) -> None:
        self.lo_ns, self.host = int(lo_ns), host
        self.end_ns = None if end_ns is None else int(end_ns)
        self._t0 = int(host())
        self._released_at: int | None = None  # the host time of the release
        self._base = self.lo_ns - PREROLL_NS  # record time at host _t0
        self.held_ns = 0

    def _free(self, h: int) -> int:
        return self._base + (h - self._t0)

    def __call__(self) -> int:
        h = int(self.host())
        t = min(self._free(h), self.lo_ns) if self._released_at is None else self._free(h) - self.held_ns
        return t if self.end_ns is None else min(t, self.end_ns)

    @property
    def ended(self) -> bool:
        return self.end_ns is not None and self() >= self.end_ns

    @property
    def held(self) -> bool:
        return self._released_at is None and self._free(int(self.host())) >= self.lo_ns

    def release(self) -> None:
        """The bridge is ready for scans: the clock runs on from where it stands (``lo`` when it held)."""
        if self._released_at is not None:
            return
        h = int(self.host())
        self._released_at = h
        self.held_ns = max(0, self._free(h) - self.lo_ns)


def window_datagrams(record, *, lo_ns: int, end_ns: int) -> list:
    """``(receipt ns, raw datagram)`` of the record's ``survey_scan`` rows received in ``[lo_ns - PREROLL_NS,
    end_ns]`` (``end_ns``: ``survey_end``'s ``host_ns``), in record order -- the input window the pre-check and the run
    both replay (plan 2.7-4). A row without a receipt is not replayed; a frame that is not base64 is skipped, as the
    build's scan walk skips it (``survey_scans.walk`` counts it ``bad_base64``)."""
    import base64
    import binascii

    from forklift_core.live.survey_scans import iter_rows

    lo, hi = int(lo_ns) - PREROLL_NS, int(end_ns)
    out = []
    for row in iter_rows(record):
        if row.get("t") != "survey_scan":
            continue
        ns = row.get("host_recv_ns")
        if not isinstance(ns, int) or isinstance(ns, bool) or not lo <= ns <= hi:
            continue
        try:
            out.append((ns, base64.b64decode(row["frame"], validate=True)))
        except (KeyError, TypeError, ValueError, binascii.Error):
            continue
    return out


def scene_still(track):
    """The L4 scene (plan 2.7-4), in record ns: ``Still(lo, hi)`` from ``survey_start`` (the mapping's start still,
    ``survey_build.start_still``, reaches back before the button and must hold its full 2 s) through the truck's first motion or ``survey_end`` -- ``hi`` the latest
    earliest-measurement of the STATEs still at the start pose, every step continuous, no receipt gap (the same rules
    as the start still, past its 2 s). None when there is no full start still."""
    import math

    from forklift_core.live import survey_build as sb

    start, why = sb.start_still(track)
    if start is None or why is not None:
        return None
    t0 = track.sec(track.start_ns)
    before = [e[1] for e in track.entries if e[1] <= t0]
    end_s = math.inf if track.end_ns is None else track.sec(track.end_ns)
    pts = sb._points(track, before[-1], end_s)  # noqa: SLF001 -- the start still's own points, carried on
    _i0, i1 = sb.still_runs(pts)[0]
    hi = max(p[3] for p in pts[:i1 + 1])
    hi_ns = max(track.ns(hi), start.hi_ns)
    if track.end_ns is not None:
        hi_ns = min(hi_ns, int(track.end_ns))
    return sb.Still(max(start.lo_ns, int(track.start_ns)), hi_ns, start.pose)


__all__ = ["PREROLL_NS", "RecordClock", "RecordSocket", "scene_still", "window_datagrams"]
