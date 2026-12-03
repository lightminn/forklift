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
from pathlib import Path

SUMMARY = "survey_scan_summary/1"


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


def scan_summary(records, lidar_cfg) -> dict:
    """The judged scans of ``records`` (the main record first, then its supplement; paths or row iterables, each read
    through to its end) through one fresh feed."""
    from forklift_core.sensors.lidar_cfg import frame_bound
    from forklift_core.sensors.scan_feed import ScanFeed

    feed = ScanFeed()
    frames = 0
    bound: Counter = Counter()
    sources: dict = {}
    for rec in records:  # a path, or rows already being read (the registration hashes them as it reads)
        for row in (iter_rows(rec) if isinstance(rec, (str, Path)) else rec):
            if row.get("t") != "survey_scan":
                continue
            frames += 1
            try:
                data = base64.b64decode(row["frame"], validate=True)
            except (KeyError, TypeError, ValueError):
                feed.refused["bad_base64"] += 1
                continue
            scan, why = feed.judge(data, int(row.get("host_recv_ns") or 0))
            if scan is None:
                continue
            _, fwhy = frame_bound(scan, lidar_cfg)
            bound["ok" if fwhy is None else fwhy] += 1
            src = scan.meta.get("source")
            if isinstance(src, dict):
                sources.setdefault(_canon(src), src)
    return {"kind": SUMMARY, "frames": frames, "accepted": feed.accepted, "refused": dict(sorted(feed.refused.items())),
            "generations": feed.generation, "generation_why": list(feed.generation_why), "id_gaps": feed.id_gaps,
            "synthetic_frames": feed.synthetic_frames, "frame_bound": dict(sorted(bound.items())),
            "sources": [sources[k] for k in sorted(sources)]}


__all__ = ["SUMMARY", "iter_rows", "scan_summary"]
