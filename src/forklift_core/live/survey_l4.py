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
  clock: its 20 s deadline runs from the hello, the bring-up included;
- ``l4_inputs`` (the record's track, scene and input window, the layer's checked sensors), ``precheck`` (before the
  bridge: the source and the layer's intake once over the window on a stepped clock -- a source ``fatal`` fails, input
  left unread or fewer than seven eligible scene scans is ``unjudged``) and ``run`` (the check itself against a bridge
  on a connected socket), each giving the report's ``l4`` block."""

from __future__ import annotations

import collections
import time

PREROLL_NS = 1_000_000_000  # the record clock starts this long before lo
TICK_NS = 20_000_000  # the operating loop's period (real_loop)
HISTORY = 256  # the loop's odometry history length (real_loop's deque)
START_SCANS = 7  # the bridge's STARTUP_SCANS (real_slam_source.START_SCANS)
END_GRACE_NS = 1_000_000_000  # past the start's own 20 s deadline: the source has raised by then (a guard only)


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
    """The record clock (ns on the record's host clock). ``held``: at ``lo`` and waiting for ``run_on``;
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

    def run_on(self) -> None:
        """The bridge is ready for scans: the clock runs on from where it stands (``lo`` when it held)."""
        if self._released_at is not None:
            return
        h = int(self.host())
        self._released_at = h
        self.held_ns = max(0, self._free(h) - self.lo_ns)

    @property
    def held_so_far_ns(self) -> int:
        """The hold up to now: ``held_ns`` once released, else how long it has stood at ``lo`` (a check that ends before
        the bridge was ready still reports its wait -- Codex C3a round 1 P3)."""
        if self._released_at is not None:
            return self.held_ns
        return max(0, self._free(int(self.host())) - self.lo_ns)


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


class _SceneGate:
    """The scan source's SLAM branch: a scan whose first-beam lower bound comes before the scene goes to the layer
    only (plan 2.7-4); every generation is told as the source tells it. ``last_ns``: the record ns of each offered
    scan's last beam (its layer scan's ``last_s``), by key, for the verdict."""

    def __init__(self, slam, lo_ns: int, track) -> None:
        self.slam, self.lo_ns, self.track = slam, int(lo_ns), track
        self.layer_last_s: float | None = None  # set before each offer_for
        self.last_ns: dict = {}
        self.before_scene = 0
        self.offered: list = []

    def generation(self, gen) -> None:
        if self.slam is not None:
            self.slam.generation(gen)

    def offer(self, s) -> None:
        self.last_ns[s.key] = self.track.ns(self.layer_last_s)
        self.offered.append(s)
        if s.flo_ns < self.lo_ns:
            self.before_scene += 1
            return
        if self.slam is not None:
            self.slam.offer(s)


class L4Inputs:
    """What the pre-check and the run share: the record's ``track``, its ``scene`` (``Still``) and ``end_ns``
    (``survey_end``), the input window's datagrams, the LiDAR config and the layer's checked sensors."""

    def __init__(self, track, scene, end_ns, data, lidar_cfg, sensors, evidence=None) -> None:
        self.track, self.scene, self.end_ns, self.data = track, scene, end_ns, data
        self.lidar_cfg, self.sensors = lidar_cfg, sensors
        self.evidence = evidence  # real_layer.evidence_config of the operating layer file: its empty-scan rule


def l4_inputs(record, *, vehicle, params, lidar_cfg, layer_cfg) -> L4Inputs:
    """``layer_cfg``: the operating layer file read through ``real_run.real_layer_cfg(…, lidar_cfg)``."""
    from forklift_core.live import survey_build as sb
    from forklift_core.live.real_layer import _checked_sensors
    from forklift_core.live.real_run import _layer_sensors
    from forklift_core.live.survey_scans import iter_rows

    track = sb.read_track(iter_rows(record), vehicle=vehicle, params=params)
    scene = scene_still(track)
    end = None if track.end_ns is None else int(track.end_ns)
    data = [] if scene is None or end is None else window_datagrams(record, lo_ns=scene.lo_ns, end_ns=end)
    from forklift_core.live.real_layer import evidence_config

    return L4Inputs(track, scene, end, data, lidar_cfg, _checked_sensors(_layer_sensors(layer_cfg)),
                    evidence_config(layer_cfg))


def _block(verdict: str, reason: str | None, inputs: L4Inputs | None = None, **kw) -> dict:
    out = {"verdict": verdict, "reason": reason}
    if inputs is not None and inputs.scene is not None:
        out["scene"] = {"lo_ns": int(inputs.scene.lo_ns), "hi_ns": int(inputs.scene.hi_ns)}
    out.update(kw)
    return out


def _deliver(source, gate, got, sensors, counts, evidence) -> None:
    """``real_run.deliver_scans``'s intake: each scan the source handed over through the layer's structural check, and
    only one SLAM would take on to SLAM (the same scan). Bundle 5a: a scan the grid takes no evidence from
    (``beam_evidence`` on the operating layer file's ``evidence`` config, the layer's own rule) is the layer's
    ``empty_scan``; a sparse one (``valid_fraction`` below the minimum) the operating layer takes as obstacle evidence
    but never offers SLAM, so here it is counted (``too_few_valid_beams``) and not offered -- the start check's input
    as before."""
    from forklift_core.live.real_layer import VALID_FRACTION_MIN, beam_evidence, intake_refusal, valid_fraction

    for scan in got:
        why = intake_refusal(scan, sensors)
        if why is None and not beam_evidence(scan, evidence, sensors[scan.sensor][1]).any():
            why = "empty_scan"
        if why is None and valid_fraction(scan) < VALID_FRACTION_MIN:
            why = "too_few_valid_beams"
        if why is not None:
            counts[why] += 1
            continue
        gate.layer_last_s = float(scan.last_s)
        source.offer_for(scan)


def _in_scene(inputs: L4Inputs, flo_ns: int, last_ns) -> bool:
    return last_ns is not None and int(flo_ns) >= inputs.scene.lo_ns and int(last_ns) <= inputs.scene.hi_ns


def precheck(inputs: L4Inputs, *, tick_ns: int = TICK_NS) -> dict | None:
    """Before the bridge (plan 2.7-4, 1): the source and the layer's intake over the input window on a stepped record
    clock. A source ``fatal`` -> ``fail``; input left unread at the end point -> ``unjudged``; fewer than seven
    eligible scene scans (accepted by the layer, ``from_feed(...).measured``, inside the scene) -> ``unjudged``.
    None: go on to the run."""
    from forklift_core.live.real_sources import RealScanSource

    if inputs.scene is None:
        return _block("unjudged", "no_scene", inputs, stage="precheck")
    if inputs.end_ns is None:
        return _block("unjudged", "no_survey_end", inputs, stage="precheck")
    now = [inputs.scene.lo_ns - PREROLL_NS]
    sock = RecordSocket(inputs.data, clock=lambda: now[0])
    gate = _SceneGate(None, inputs.scene.lo_ns, inputs.track)
    source = RealScanSource(sock, inputs.lidar_cfg, inputs.track.ref_ns, slam=gate, clock=lambda: now[0])
    layer: collections.Counter = collections.Counter()
    while True:
        source.scan_source_events(now[0])
        got = source.scans(now[0])
        if source.fatal is not None:
            return _block("fail", source.fatal, inputs, stage="precheck", counts={"source": dict(source.counts)})
        _deliver(source, gate, got, inputs.sensors, layer, inputs.evidence)
        if now[0] >= inputs.end_ns:
            break
        now[0] = min(now[0] + int(tick_ns), inputs.end_ns)
    eligible = sum(1 for s in gate.offered if s.measured and _in_scene(inputs, s.flo_ns, gate.last_ns[s.key]))
    counts = {"source": dict(source.counts), "layer": dict(layer)}
    if not sock.exhausted:
        return _block("unjudged", "input_left", inputs, stage="precheck", eligible=eligible, counts=counts)
    if eligible < START_SCANS:
        return _block("unjudged", "too_few_scene_scans", inputs, stage="precheck", eligible=eligible, counts=counts)
    return None


def _start_scans(slam) -> list:
    """The start check's scans as sent (``scan_sent`` of the start, phase ``scans``): its seven, never the eighth that
    may go in the call that took ``ready``."""
    return [e for e in slam.events if e.get("t") == "scan_sent" and e.get("target") == 1
            and e.get("phase") == "scans"][:START_SCANS]


def run(inputs: L4Inputs, sock, *, map_id: str, start_rear, rear_offset_m: float, base_from_laser,
        host=time.monotonic_ns, sleep=time.sleep, on_tick=None, tick_ns: int = TICK_NS) -> dict:
    """The check (plan 2.7-4, 2-4) against a real-mode bridge on ``sock`` (connected; the bridge serves the final
    bundle), in the operating tick's order: STATEs received by the record clock into the history, the source read,
    the layer's intake, SLAM offers, ``replies``. A source ``fatal`` -> ``fail`` (looked at first), ``SlamSourceFatal``
    -> ``fail``; at ``ready`` / ``not_localized`` the seven start scans sent must all be inside the scene (else
    ``unjudged``), then ``ready`` -> ``pass`` and ``not_localized`` -> ``fail``. At the record's end point with input
    left unread and no error -> ``unjudged``; after it only SLAM's end state is waited for."""
    from forklift_core.live.real_slam_source import (
        RealSlamLink,
        RealSlamSource,
        SlamSourceFatal,
    )
    from forklift_core.live.real_sources import RealScanSource
    from forklift_core.localization.slam_pose import compose
    from forklift_core.localization.start_reloc import base_from_rear

    track, scene, offset = inputs.track, inputs.scene, float(rear_offset_m)
    clk = RecordClock(lo_ns=scene.lo_ns, end_ns=inputs.end_ns, host=host)
    rsock = RecordSocket(inputs.data, clock=clk)
    history: collections.deque = collections.deque(maxlen=HISTORY)
    entries, nxt = list(track.entries), 0
    slam = RealSlamSource(
        RealSlamLink(sock, clock=host), mode="operating", map_id=map_id, start_ns=track.ref_ns,
        start_pose=base_from_rear(tuple(float(v) for v in start_rear), offset),
        odom_history=lambda: history,
        odom_base=lambda: base_from_rear(history[-1][2], offset) if history else (0.0, 0.0, 0.0),
        odom_gen=lambda: 0, boot=lambda: 0, rear_offset_m=offset, clock=host,  # seeds only: L4 has none
        base_from_laser=tuple(float(v) for v in base_from_laser))
    gate = _SceneGate(slam, scene.lo_ns, track)
    source = RealScanSource(rsock, inputs.lidar_cfg, track.ref_ns, slam=gate, clock=clk)
    layer: collections.Counter = collections.Counter()

    def report(verdict, reason, **kw):
        sent = _start_scans(slam)
        replies = [e for e in slam.events if e.get("t") == "reply" and e.get("target") == 1]
        map_from_base = None
        done = [r for r in replies if r.get("status") == "processed"]
        if done:
            ev = next((e for e in sent if e["scan_id"] == done[-1]["scan_id"]), None)
            if ev is not None:
                map_from_base = [float(v) for v in compose(tuple(done[-1]["map_from_odom"]),
                                                           tuple(ev["odom_from_base"]))]
        rows = [{"key": list(e["key"]), "scan_id": e["scan_id"], "stamp_ns": e["stamp_ns"], "flo_ns": e["flo_ns"],
                 "fhi_ns": e["fhi_ns"], "last_ns": gate.last_ns.get(e["key"])} for e in sent]
        t = slam.target
        # the bridge's reason for the start's end state (not_localized: its endpoint fractions), as it sent it
        states = [e for e in slam.events if e.get("t") == "state" and e.get("id") == 1]
        return _block(verdict, reason, inputs, stage="run", map_id=map_id,
                      start_state=None if t is None or t["id"] != 1 else t["state"],
                      start_reason=states[-1].get("reason") if states else None, sent=rows,
                      replies=[{"scan_id": r["scan_id"], "status": r["status"]} for r in replies],
                      map_from_base=map_from_base, held_ns=int(clk.held_so_far_ns),
                      counts={"source": dict(source.counts), "slam": dict(slam.counts), "layer": dict(layer),
                              "before_scene": gate.before_scene}, **kw)

    inputs_ended = False
    tick_at = int(host())  # the operating loop's absolute tick schedule (real_run: processing time is not added)
    while True:
        rec = clk()
        sec = track.sec(rec)
        while nxt < len(entries) and entries[nxt][1] <= sec:  # the STATEs received by now, first (real_loop)
            history.append(entries[nxt])
            slam.odom_step(entries[nxt])
            nxt += 1
        err = None
        try:
            if not inputs_ended:
                source.scan_source_events(rec)
                got = source.scans(rec)
                if source.fatal is None:
                    _deliver(source, gate, got, inputs.sensors, layer, inputs.evidence)
            if source.fatal is None:
                slam.replies(int(host()))
        except SlamSourceFatal as exc:
            err = exc
        if source.fatal is not None:  # the source's own end first, as the operating run looks at it
            return report("fail", source.fatal)
        if err is not None:
            return report("fail", str(err))
        if not inputs_ended and rec >= inputs.end_ns:
            # the call at the end point was made and its errors looked at above; input left unread there is input the
            # check never judged, whatever end state came in the same tick (Codex C3a round 1 P1)
            inputs_ended = True
            if not rsock.exhausted:
                return report("unjudged", "input_left")
        t = slam.target
        if t is not None and t["id"] == 1 and t["state"] in ("scans", "ready", "not_localized"):
            clk.run_on()  # the bridge is ready for scans: the record runs on from lo
        if t is not None and t["id"] == 1 and t["state"] in ("ready", "not_localized"):
            sent = _start_scans(slam)
            if len(sent) < START_SCANS or not all(_in_scene(inputs, e["flo_ns"], gate.last_ns.get(e["key"]))
                                                  for e in sent):
                return report("unjudged", "start_scans_outside_scene")
            if t["state"] == "ready":
                return report("pass", None)
            return report("fail", "not_localized")
        if t is not None and t.get("deadline_ns") is not None and int(host()) > t["deadline_ns"] + END_GRACE_NS:
            return report("fail", "no_end_state")  # a guard: the source raises at its own deadline first
        if on_tick is not None:
            on_tick()
        tick_at += int(tick_ns)
        after = int(host())
        if after >= tick_at:
            tick_at += ((after - tick_at) // int(tick_ns) + 1) * int(tick_ns)  # missed boundaries skipped (real_run)
        left = tick_at - int(host())
        if left > 0:  # resumed past the boundary after the read: no sleep (real_run)
            sleep(left / 1e9)


__all__ = ["PREROLL_NS", "L4Inputs", "RecordClock", "RecordSocket", "l4_inputs", "precheck", "run", "scene_still",
           "window_datagrams"]
