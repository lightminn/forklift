"""A survey record's scans, judged once the way the build reads them (docs/plans/2026-12-03-real-survey-map.md 2.1,
2.6).

The teleop bridge keeps the survey socket's datagrams raw (``survey_scan`` rows); nothing judged them while the truck
drove. ``scan_summary`` runs every frame of the main record and then its supplement through one fresh
``ScanFeed`` in record order and says what came out: how many frames, how many the feed accepted and why it refused
the rest, its generations, the adapter's id gaps, the frames that said they were synthetic, each accepted frame's
``lidar_cfg.frame_bound`` verdict and the distinct adapter ``source`` heads. The build writes it into its report as
``scan_source``; the registration computes it again from the files and requires the same (Codex plan round 2 P2: the
report's scan source must be the frames on disk, not the report's word).

The record is read one line at a time (a ten-minute survey is about 150 MB)."""

from __future__ import annotations

import base64
import json
from collections import Counter
from itertools import pairwise
from pathlib import Path

SUMMARY = "survey_scan_summary/1"
LOSSES = "survey_scan_losses/1"
# the survey records' own receipt gap: part of ``survey_scan_summary/1`` -- a report is checked against its records again
# at its registration, so this stays when the operating source's limit moves (2026-12-17)
SCAN_GAP_NS = 350_000_000


def iter_rows(path):
    """Each row of a JSONL record, one line at a time (``ValueError`` on a row that does not parse)."""
    with open(path, encoding="utf-8") as f:
        for n, line in enumerate(f, 1):
            if not line.strip():
                continue
            try:
                row = json.loads(line)
            except ValueError:
                raise ValueError(f"{Path(path).name}: row {n} does not parse (cut short?)") from None
            if not isinstance(row, dict):
                raise ValueError(f"{Path(path).name}: row {n} is not an object")
            yield row


def _canon(d) -> str:
    return json.dumps(d, sort_keys=True, separators=(",", ":"))


def window_gaps(start, end, recvs, gap_ns: int) -> int:
    """The stretches longer than ``gap_ns`` with no receipt inside ``[start, end]`` (an open end: to the last receipt),
    on the sorted times; none without a start."""
    if start is None:
        return 0
    hi = end if end is not None else max([start, *recvs])
    times = [start, *sorted(r for r in recvs if start <= r <= hi), hi]
    return sum(1 for a, b in pairwise(times) if b - a > gap_ns)


def _ns(v):
    return int(v) if isinstance(v, int) and not isinstance(v, bool) else None


def walk(records, feed):
    """Every row of ``records`` (the main record, then its supplement; paths or row iterables) in order, as
    ``(record number, row, receipt ns, scan)``: a ``survey_scan`` row's frame judged by ``feed`` (``scan`` None when
    refused), a receipt gap past ``SCAN_GAP_NS`` opening a new generation before the frame that ends it, as the
    operating source opens its own (``RealScanSource``, at 1.0 s); any other row with receipt and scan None. The summary and the build
    read the scans through this one walk."""
    last_rx = None
    for n, rec in enumerate(records):
        for row in (iter_rows(rec) if isinstance(rec, (str, Path)) else rec):
            if row.get("t") != "survey_scan":
                yield n, row, None, None
                continue
            recv = _ns(row.get("host_recv_ns"))
            if recv is not None:
                if last_rx is not None and recv - last_rx > SCAN_GAP_NS:
                    feed.new_generation("receive_gap")
                last_rx = recv
            try:
                data = base64.b64decode(row["frame"], validate=True)
            except (KeyError, TypeError, ValueError):
                feed.refused["bad_base64"] += 1
                yield n, row, recv, None
                continue
            scan, _why = feed.judge(data, recv or 0)
            yield n, row, recv, scan


def scan_summary(records, lidar_cfg) -> dict:
    """The judged scans of ``records`` (the main record first, then its supplement; paths or row iterables, each read
    through to its end) through one fresh feed, as the operating source feeds it: a receipt gap past ``SCAN_GAP_NS``
    opens a new generation before the frame that ends it (``RealScanSource``). Besides the feed's own counts: each
    accepted frame's ``frame_bound`` verdict and whether SLAM would take it (``from_feed``: an SDK-stamped frame with
    its acquisition times -- a raw-socket frame is accepted by the feed and taken by nothing), the receipt gaps, and
    the adapter ``source`` heads both as a set and as the number of changes along the stream (Codex code review P2).

    ``recv_gaps`` counts each stretch past ``SCAN_GAP_NS`` without a scan inside a record's survey window -- from its
    ``survey_start`` to the first scan, between scans, and from the last scan to its ``survey_end`` (a lidar that went
    quiet before the end opens no generation, no frame follows it; Codex code re-review P2) -- on the times sorted, not
    on the rows' order: the bridge reads the button's time and a scan's receipt each before the record's lock, so a
    scan received just after the button can be written before its row (Codex code re-review 3 P2). The generation opens
    on the receipt gap alone, as the operating source opens it, and so also between a main record and its supplement."""
    from forklift_core.localization.slam_real_scan import from_feed
    from forklift_core.sensors.lidar_cfg import frame_bound
    from forklift_core.sensors.scan_feed import ScanFeed

    records = list(records)
    feed = ScanFeed()
    frames = recv_gaps = source_changes = 0
    bound: Counter = Counter()
    slam: Counter = Counter()
    sources: dict = {}
    windows: dict = {}  # record number -> [survey_start, survey_end, receipts, receipts of the scans SLAM takes]
    last_src = None
    # a path, or rows already being read (the registration hashes them as it reads)
    for n, row, recv, scan in walk(records, feed):
        w = windows.setdefault(n, [None, None, [], []])
        t = row.get("t")
        if t == "survey_start":
            w[0] = _ns(row.get("host_ns"))
        elif t == "survey_end":
            w[1] = _ns(row.get("host_ns"))
        if t != "survey_scan":
            continue
        frames += 1
        if recv is not None:
            w[2].append(recv)
        if scan is None:
            continue
        _, fwhy = frame_bound(scan, lidar_cfg)
        bound["ok" if fwhy is None else fwhy] += 1
        s, swhy = from_feed(scan, lidar_cfg)
        slam["ok" if s is not None else swhy] += 1
        if s is not None and recv is not None:
            w[3].append(recv)
        src = scan.meta.get("source")
        key = _canon(src) if isinstance(src, dict) else None
        if last_src is not None and key != last_src:
            source_changes += 1
        last_src = key
        if key is not None:
            sources.setdefault(key, src)
    recv_gaps = sum(window_gaps(s, e, r, SCAN_GAP_NS) for s, e, r, _ in windows.values())
    # the scans SLAM takes inside their record's window (the bridge records from its start: frames before the button
    # are no survey -- Codex code re-review 4 P2)
    # per record (the main drive's start fit and marks never rest on the supplement's scans -- re-review 5 P2)
    # one entry per record given, an empty one too (Codex C2a review P3)
    in_window = [sum(1 for r in ok if s is not None and e is not None and s <= r <= e)
                 for s, e, _, ok in (windows.get(n, (None, None, (), ())) for n in range(len(records)))]
    return {"kind": SUMMARY, "frames": frames, "accepted": feed.accepted, "refused": dict(sorted(feed.refused.items())),
            "generations": feed.generation, "generation_why": list(feed.generation_why), "id_gaps": feed.id_gaps,
            "recv_gaps": recv_gaps, "synthetic_frames": feed.synthetic_frames,
            "frame_bound": dict(sorted(bound.items())), "slam_input": dict(sorted(slam.items())),
            "slam_input_in_window": in_window,
            "sources": [sources[k] for k in sorted(sources)], "source_changes": source_changes}


def scan_losses(records, lidar_cfg) -> dict:
    """How often the lidar's scans went missing inside the survey (``survey_start`` to ``survey_end``), where the truck
    was driven (lead 2026-12-17): ``lost`` the scan ids missing between received frames, ``too_long`` the frames over
    ``scan_period_s`` (the obstacle layer drops each), and ``age_max_s`` the oldest the newest usable scan's first beam
    got before the next one came, ``old`` the times it passed ``SCAN_MAX_AGE_S`` -- there an autonomous drive stands and
    waits (the map's own computing time, not in a survey, comes on top)."""
    from forklift_core.live.real_autonomy import SCAN_MAX_AGE_S
    from forklift_core.sensors.lidar_cfg import frame_bound
    from forklift_core.sensors.scan_feed import ScanFeed

    feed = ScanFeed()
    frames = lost = row_max = too_long = untimed = old = 0
    age_max, seconds = None, 0.0
    for rec in records:
        last_id = first = t0 = t1 = None
        rows = list(walk([rec], feed))
        starts = [_ns(r.get("host_ns")) for _, r, _, _ in rows if r.get("t") == "survey_start"]
        ends = [_ns(r.get("host_ns")) for _, r, _, _ in rows if r.get("t") == "survey_end"]
        lo, hi = (starts[0] if starts else None), (ends[0] if ends else None)
        for _, _, recv, scan in rows:
            if scan is None or recv is None or lo is None or recv < lo or (hi is not None and recv > hi):
                continue
            frames += 1
            t0, t1 = (recv if t0 is None else t0), recv
            gap = 0 if last_id is None else max(0, int(scan.scan_id) - last_id - 1)
            last_id = int(scan.scan_id)
            lost, row_max = lost + gap, max(row_max, gap)
            a, b = scan.meta.get("first_beam_mono_ns"), scan.meta.get("last_beam_mono_ns")
            if not isinstance(a, int) or not isinstance(b, int) or b <= a:
                untimed += 1
                continue
            bound, why = frame_bound(scan, lidar_cfg)
            err = 0.0 if why is not None else float(bound)  # no bound yet (before the lidar's own measurement): as 0
            if first is not None:
                age = (int(scan.recv_mono_ns) - first) / 1e9 + err
                age_max = age if age_max is None else max(age_max, age)
                old += age > SCAN_MAX_AGE_S
            if (b - a) / 1e9 + 2.0 * err > lidar_cfg.scan_period_s:
                too_long += 1
            else:
                first = a
        seconds += 0.0 if t0 is None else (t1 - t0) / 1e9
    return {"kind": LOSSES, "frames": frames, "seconds": round(seconds, 1), "lost": lost, "lost_in_a_row_max": row_max,
            "too_long": too_long, "untimed": untimed, "age_max_s": None if age_max is None else round(age_max, 3),
            "old": old, "age_limit_s": SCAN_MAX_AGE_S}


__all__ = ["LOSSES", "SUMMARY", "iter_rows", "scan_losses", "scan_summary", "walk", "window_gaps"]
