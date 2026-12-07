#!/usr/bin/env python3
"""The laptop A2M12 check (docs/design/2026-11-12-real-scan-obstacle-layer.md 1.4-1.5): binds the socket the ROS
adapter sends to, reads scans through ScanFeed for N seconds and reports what the scan path gives -- rate, beams,
angles, unknown (NaN) share, the stamp-to-receipt distribution, refusals and the adapter's drops -- and, with
``--probe``, which side the nearest return is on (the angle convention). Scan checks only: no obstacle layer and no
permission (that is 7b). ``--record`` keeps every received frame before its verdict, for replay.

usage: scan_check.py --socket /tmp/forklift-scan/scan.sock [--seconds 30] [--probe right|left|front|back]
                     [--record out.scan.jsonl] [--out summary.json] [--mode-check [lidar.yaml]]

``--mode-check`` (2026-12-07, docs/plans/2026-12-07-scan-standard-mode-c14-key.md 2-5) reads what the patched node's
scan_sdk_info said (the sdk source only) against lidar.yaml scan_mode and prints the hardware day's verdict: on an Ultra
answer with no-return clearing on, the one line that switches to Standard. A warning, never a failed exit.

Every run also reports ``near_returns`` (lead 2026-12-07): the sensor-frame degree intervals where a return within
``PROBE_NEAR_M`` comes back in at least ``NEAR_MIN_SHARE`` of the scans, in ``self_mask_deg``'s own form (split at
+-180). With nothing else within 1 m of the truck these are its own body -- the numbers ``self_mask_deg`` is decided
from by hand. Information only: nothing is written and the exit is unchanged.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import sys
import time
from pathlib import Path

import numpy as np

from forklift_core.live.synthetic import OUTPUT_MARKS  # noqa: E402
from forklift_core.sensors.scan_feed import ScanFeed, bind_socket

PROBE_NEAR_M = 1.0  # the probe's box is put this close or closer
PROBE_SUPPORT = 0.8  # this share of the scans with a near return must put it on the asked side
PROBE_MIN_SCANS = 5
NEAR_MIN_SHARE = 0.5  # a degree bin is the truck's own when this share of the scans has a near return in it
ULTRA_ANS = (0x84, 0x86)  # patch 0003: an Ultra capsule answer gives nan0 (no no-return mark, no clearing)
SWITCH_LINE = "python3 tools/scan_image.py set-scan-mode Standard"
SECTORS = {"front": (-math.pi / 4, math.pi / 4), "left": (math.pi / 4, 3 * math.pi / 4),
           "right": (-3 * math.pi / 4, -math.pi / 4)}  # back: the rest (ROS: zero ahead, positive to the left)


def _dist(values) -> dict:
    v = np.asarray(values, dtype=float)
    if v.size == 0:
        return {"p50": None, "p99": None, "max": None}
    return {"p50": float(np.percentile(v, 50)), "p99": float(np.percentile(v, 99)), "max": float(v.max())}


def summarize(scans, feed) -> dict:
    """What the accepted scans show (and what was refused)."""
    out = {"scans": len(scans), "refused": dict(feed.refused)}
    if not scans:
        return out
    beams = [len(s.ranges) for s in scans]
    unknown = sum(int(np.isnan(s.ranges).sum()) for s in scans) / max(1, sum(beams))
    stamps = np.array([s.stamp_mono_ns for s in scans], dtype=float) / 1e9
    recvs = np.array([s.recv_mono_ns for s in scans], dtype=float) / 1e9
    pairs = [s.meta["sys_minus_mono_ns"] for s in scans]
    out.update({
        "beams": {"min": int(min(beams)), "max": int(max(beams))},
        "angle_min_rad": float(np.median([s.angles[0] for s in scans])),
        "angle_max_rad": float(np.median([s.angles[-1] for s in scans])),
        "angle_increment_rad": float(np.median([s.angles[1] - s.angles[0] for s in scans if len(s.angles) > 1])),
        "scan_time_s": float(np.median([s.meta["scan_time"] for s in scans])),
        "range_min_m": float(np.median([s.meta["range_min"] for s in scans])),
        "range_max_m": float(np.median([s.meta["range_max"] for s in scans])),
        "unknown_fraction": float(unknown),
        "period_s": _dist(np.diff(stamps)),
        "receipt_gap_max_s": float(np.diff(recvs).max()) if len(recvs) > 1 else None,
        "stamp_to_receipt_ms": {**_dist([s.stamp_to_recv_ns / 1e6 for s in scans]),
                                "note": "driver stamp to adapter receipt -- not the acquisition age (design 1.1)"},
        "adapter_dropped": int(feed.id_gaps),  # gaps among every received frame, refused ones included
        "sys_minus_mono_span_ms": float((max(pairs) - min(pairs)) / 1e6),
    })
    return out


def valid_share(scans) -> dict:
    """Plan 2026-12-07 D2b: each accepted scan's finite share (its finite, positive slots -- the feed keeps a no-return
    as NaN), its min / p1 / p5 / p50, the share below the layer's minimum, the longest stretch below it (from the first
    such scan's stamp to the last one's; more than two periods without a scan ends it) and the adjacent finite slots'
    equal rate (the driver copies one sample into neighbouring slots; not converted to a count of samples). The
    population differs from the operating layer's (accepted, self mask applied): not compared row for row."""
    from forklift_core.live.real_layer import VALID_FRACTION_MIN

    if not scans:
        return {"population": "feed_accepted_finite_slots", "scans": 0}
    fr, stamps, recvs, equal, pairs = [], [], [], 0, 0
    for s in scans:
        r = np.asarray(s.ranges, dtype=float)
        fin = np.isfinite(r) & (r > 0)
        fr.append(float(fin.mean()) if fin.size else 0.0)
        stamps.append(int(s.stamp_mono_ns))
        recvs.append(int(s.recv_mono_ns))
        both = fin[1:] & fin[:-1]
        pairs += int(both.sum())
        equal += int((both & (r[1:] == r[:-1])).sum())
    # doubled before the integer (impl r2 P3: a median of 100000000.5 ns keeps a 200000001 ns gap inside)
    gap_ns = int(2 * float(np.median(np.diff(stamps)))) if len(stamps) > 1 else 0
    # the stretch is measured on the stamps and ended by a receipt gap over two periods, in integer nanoseconds (Codex
    # impl r1 P2-1, P3: scans bunched after a stall keep even stamps; exactly two periods does not end it)
    longest, run, last_recv = (0.0, 0), None, None
    for f, t, rv in zip(fr, stamps, recvs):
        if run is not None and last_recv is not None and rv - last_recv > gap_ns:
            run = None
        last_recv = rv
        if f < VALID_FRACTION_MIN:
            run = (t, t, 1) if run is None else (run[0], t, run[2] + 1)
            longest = max(longest, ((run[1] - run[0]) / 1e9, run[2]))
        else:
            run = None
    v = np.asarray(fr)
    return {"population": "feed_accepted_finite_slots", "scans": len(fr), "valid_fraction_min": VALID_FRACTION_MIN,
            "fraction": {"min": float(v.min()), "p1": float(np.percentile(v, 1)), "p5": float(np.percentile(v, 5)),
                         "p50": float(np.percentile(v, 50))},
            "below_min_share": float((v < VALID_FRACTION_MIN).mean()),
            "longest_below_s": longest[0], "longest_below_scans": longest[1],
            "adjacent_equal_rate": (equal / pairs) if pairs else None}


def capture_format(scans, launch_record) -> dict:
    """Plan 2026-12-07 D2b: the mode the same run's launcher asked for (``_scan_launch.json``, tools/ros2_dev.sh), the
    frames' source (``sdk`` when their stamp kind is an SDK one -- v1 frames carry no source facts -- else ``raw``)
    and their range format -- a raw capture cannot say it (``unconfirmed``), formats that differ in one capture are
    ``mixed:...``; the separate mode check's driver start is not this capture's. A launch record of another run than
    the frames name is not attached (``requested_mode`` None, ``launch_run_mismatch``; Codex impl r1 P2-2)."""
    from forklift_core.sensors.scan_feed import SDK_STAMPS

    requested = run_id = None
    try:
        rec = json.loads(Path(launch_record).read_text(encoding="utf-8"))
        requested, run_id = rec.get("scan_mode"), rec.get("run_id")
    except (OSError, ValueError, TypeError, AttributeError):
        pass
    metas = [s.meta for s in scans if isinstance(s.meta, dict)]
    sdk = any(m.get("stamp_kind") in SDK_STAMPS for m in metas)
    runs = {(m.get("source") or {}).get("run") for m in metas} - {None}
    seen, known, lost = set(), set(), 0
    for m in metas:
        src = m.get("source") or {}
        key = (src.get("run"), src.get("start"))
        r = (src.get("sdk_info") or {}).get("ranges")
        if r:
            seen.add(str(r))
            known.add(key)
        elif m.get("stamp_kind") in SDK_STAMPS and key in known:
            lost += 1  # the adapter dropped the start's format after a conflict (impl r2 P2-2): no longer confirmed
    seen = sorted(seen)
    # an SDK start that never said its format in the capture (impl r3 P3): the others' format is not its own
    silent = {((m.get("source") or {}).get("run"), (m.get("source") or {}).get("start")) for m in metas
              if m.get("stamp_kind") in SDK_STAMPS and m.get("source")} - known
    ranges = "unconfirmed" if not seen else seen[0] if len(seen) == 1 else "mixed:" + ",".join(seen)
    if seen and silent:
        ranges += "+unconfirmed"
    out = {"requested_mode": requested, "source": "sdk" if sdk else "raw",
           "ranges": f"{ranges}+lost" if lost else ranges, "launch_run_id": run_id}
    if lost:
        out["ranges_lost_frames"] = lost
    if silent:
        out["starts_without_format"] = len(silent)
    if runs and run_id is not None and runs != {run_id}:
        out.update(requested_mode=None, launch_run_mismatch=sorted(str(r) for r in runs))
    return out


def _side(angle: float) -> str:
    for name, (lo, hi) in SECTORS.items():
        if lo <= angle <= hi:
            return name
    return "back"


def probe(scans, side: str) -> dict:
    """Each scan's nearest valid return; the box (PROBE_NEAR_M or closer) must be on ``side`` in at least
    PROBE_SUPPORT of the scans that saw it -- per scan, never a mean angle (two sides can average to a third,
    Codex 7a P2-4)."""
    near = []
    for s in scans:
        if np.all(np.isnan(s.ranges)):
            continue
        i = int(np.nanargmin(s.ranges))
        near.append((float(s.ranges[i]), float(s.angles[i])))
    if not near:
        return {"side": side, "ok": False, "why": "no return in any scan"}
    close = [(d, a) for d, a in near if d <= PROBE_NEAR_M]
    if len(close) < PROBE_MIN_SCANS:
        return {"side": side, "ok": False, "nearest_m": float(np.median([d for d, _a in near])),
                "why": f"no return within {PROBE_NEAR_M} m in {PROBE_MIN_SCANS}+ scans: put the box closer"}
    sides = [_side(a) for _d, a in close]
    support = sides.count(side) / len(sides)
    seen = max(set(sides), key=sides.count)
    on_side = [a for (_d, a), s_ in zip(close, sides) if s_ == seen]
    return {"side": side, "ok": support >= PROBE_SUPPORT, "support": support, "seen_side": seen,
            "scans": len(close), "nearest_m": float(np.median([d for d, _a in close])),
            "nearest_angle_rad": float(np.angle(np.mean(np.exp(1j * np.array(on_side))))),
            "nearest_angle_deg": float(np.degrees(np.angle(np.mean(np.exp(1j * np.array(on_side))))))}


def near_returns(scans, max_m: float = PROBE_NEAR_M, min_share: float = NEAR_MIN_SHARE) -> dict:
    """Where the near returns are, per whole sensor-frame degree bin ``[d, d + 1)``, d in -180..179 (the last one
    closed at +180): a bin counts a
    scan once when any of its valid returns within ``max_m`` falls in it. Bins with at least ``min_share`` of the
    scans, joined where adjacent, are the intervals ``[a, b]`` (degrees, ``self_mask_deg``'s form: -180 <= a <= b <=
    180, so one across +-180 is two), each with its smallest and largest bin share and the median near range.
    ``weak_bins``: bins with a near return in fewer scans (a person, a cable, noise) -- left out of the intervals."""
    hits = np.zeros(360, dtype=int)
    near = [[] for _ in range(360)]
    for s in scans:
        r = np.asarray(s.ranges, dtype=float)
        a = np.asarray(s.angles, dtype=float)
        ok = np.isfinite(r) & (r > 0) & (r <= max_m)
        if not ok.any():
            continue
        deg = np.degrees(np.arctan2(np.sin(a[ok]), np.cos(a[ok])))  # wrapped to [-180, 180]
        # bin k holds [k - 180, k - 179); +180 itself goes in the top bin [179, 180], so the interval printed covers it
        # as lidar_cfg.self_hit_mask reads it (Codex r1 P3). Rounded first: a beam on a whole degree that the float
        # arithmetic puts a hair below it stays in its own bin
        bins = np.minimum(np.floor(np.round(deg, 6)).astype(int), 179) + 180
        for k in np.unique(bins):
            hits[k] += 1
        for k, d in zip(bins, r[ok], strict=True):
            near[k].append(float(d))
    n = len(scans)
    share = hits / n if n else np.zeros(360)
    runs = []
    for k in range(360):
        if not (n and share[k] >= min_share):
            continue
        if runs and k == runs[-1][-1] + 1:
            runs[-1].append(k)
        else:
            runs.append([k])
    intervals = [{"deg": [run[0] - 180, run[-1] + 1 - 180],
                  "share_min": float(min(share[k] for k in run)),
                  "share_max": float(max(share[k] for k in run)),
                  "range_m_p50": float(np.median([d for k in run for d in near[k]]))} for run in runs]
    weak = int(sum(1 for k in range(360) if hits[k] and share[k] < min_share))
    return {"max_m": float(max_m), "min_share": float(min_share), "scans": n, "intervals": intervals,
            "self_mask_deg_form": [iv["deg"] for iv in intervals], "weak_bins": weak}


def near_line(near: dict) -> str:
    """The one stderr line the hand decision reads."""
    head = f"near returns within {near['max_m']:g} m in {near['min_share']:.0%}+ of {near['scans']} scans"
    if not near["intervals"]:
        return f"{head}: none ({near['weak_bins']} weak bins)"
    parts = ", ".join(f"[{iv['deg'][0]}, {iv['deg'][1]}] ({iv['range_m_p50']:.2f} m, {iv['share_min']:.0%}-"
                      f"{iv['share_max']:.0%})" for iv in near["intervals"])
    return f"{head}, sensor deg: {parts}; {near['weak_bins']} weak bins -- self_mask_deg is decided by hand from these"


def sdk_info_seen(scans) -> dict:
    """What the scans' sdk_info said (the sdk source's frames carry it; the raw source's do not): the first one's
    ans_type, sample_period_us, baudrate and ranges, how many scans said something else, and per driver start
    (``source`` run, start -- Codex implementation r1 P2-3) how many starts the window held and how many of them
    never carried an sdk_info or stopped carrying it (the adapter retires a start whose format changed: its later
    frames carry none). Frames of a start before its first sdk_info are its warm-up, not a loss."""
    keys = ("ans_type", "sample_period_us", "baudrate", "ranges")
    infos, starts = [], {}
    for s in scans:
        src = (s.meta.get("source") or {}) if isinstance(s.meta, dict) else {}
        info = src.get("sdk_info") or {}
        if src:
            st = starts.setdefault((src.get("run"), src.get("start")), {"info": False, "lost": False})
            if info:
                st["info"] = True
            elif st["info"]:
                st["lost"] = True
        if info:
            infos.append(info)
    if not infos:
        return {"scans": 0, "starts": len(starts)}
    first = {k: infos[0].get(k) for k in keys}
    first_run = next((((s.meta.get("source") or {}).get("run")) for s in scans if isinstance(s.meta, dict)
                      and ((s.meta.get("source") or {}).get("sdk_info"))), None)
    return {"scans": len(infos), **first, "run": first_run, "differing": sum(1 for i in infos if {k: i.get(k) for k in keys} != first),
            "starts": len(starts), "starts_without_info": sum(1 for v in starts.values() if not v["info"]),
            "starts_lost_info": sum(1 for v in starts.values() if v["lost"])}


INFO_STALE_S = 1.0  # ten rotations at 10 Hz: an sdk stream quiet this long before the window ends has stopped


def last_info_age_s(scans, end_ns: int) -> float | None:
    """How long before ``end_ns`` (the window's end, this host's monotonic clock) the adapter received the last scan
    carrying sdk_info of the first such scan's run (None: none did) -- an sdk stream that stopped mid-window while raw
    went on is no proof of the mode (Codex impl r4 P2-2). The adapter's own receipt (``recv_mono_ns``, the same
    CLOCK_MONOTONIC in the container), not when this process read its queue: a backlog read late is not fresh (r5)."""
    run, last = None, None
    for s in scans:
        t = getattr(s, "recv_mono_ns", None)
        src = (s.meta.get("source") or {}) if isinstance(s.meta, dict) else {}
        if not src.get("sdk_info"):
            continue
        if run is None:
            run = src.get("run")
        if src.get("run") == run and isinstance(t, int):
            last = t if last is None else max(last, t)
    return None if last is None else max(0.0, (end_ns - last) / 1e9)


def mode_check(seen: dict, lidar: dict) -> dict:
    """The hardware day's mode verdict (lead decision 2026-12-07): ``ok``; ``ultra_no_clearing`` (an Ultra answer
    while clearing is on: switch to Standard with SWITCH_LINE, then run this again); ``mode_facts_mismatch`` (the
    answer is not the one lidar.yaml's scan_mode row names); ``no_nr1`` (a plain answer with clearing on whose ranges
    are not nr1 -- an image before patch 0003: no clearing either); ``start_changed`` (the window held more than one
    driver start, a start without sdk_info or one that stopped carrying it, or differing sdk_info -- checked before
    the rest: which start's answer counts is unknown, run the check again); ``no_sdk_info`` (no scan said -- the raw
    source, or a driver before patch 0002)."""
    mode = lidar.get("scan_mode")
    row = (lidar.get("scan_modes") or {}).get(mode) or {}
    clearing = float((lidar.get("no_return") or {}).get("clear_m") or 0.0) > 0
    out = {"scan_mode": mode, "expected": row, "seen": seen, "clearing_on": clearing}
    ans = seen.get("ans_type")
    if not seen.get("scans") or ans is None:
        return {**out, "verdict": "no_sdk_info"}
    if seen.get("last_info_age_s") is not None and seen["last_info_age_s"] > INFO_STALE_S:
        return {**out, "verdict": "sdk_stalled"}
    if (seen.get("differing") or seen.get("starts", 1) > 1 or seen.get("starts_without_info")
            or seen.get("starts_lost_info")):
        return {**out, "verdict": "start_changed"}
    if row and ans != row.get("ans_type"):  # under a Standard file an Ultra answer is no switch to make
        return {**out, "verdict": "mode_facts_mismatch"}
    if ans in ULTRA_ANS and clearing:
        return {**out, "verdict": "ultra_no_clearing", "switch": SWITCH_LINE}
    if clearing and seen.get("ranges") != "nr1":
        return {**out, "verdict": "no_nr1"}
    return {**out, "verdict": "ok"}


def mode_lines(check: dict) -> list:
    """The screen lines of ``mode_check``."""
    seen, v = check["seen"], check["verdict"]
    if v == "no_sdk_info":
        return ["scan mode: no scan_sdk_info seen (FORKLIFT_SCAN_SOURCE=sdk and the patched image are needed)"]
    ans = seen.get("ans_type")
    head = (f"scan mode: lidar.yaml {check['scan_mode']}, node ans_type {ans:#x}, sample period "
            f"{seen.get('sample_period_us')} us, ranges {seen.get('ranges')}")
    if v == "ultra_no_clearing":
        return [head, "WARNING: an Ultra answer -- no-return clearing stays off (lead decision 2026-12-07: run Standard)",
                f"switch with: {check['switch']}   (then run this check again)"]
    if v == "mode_facts_mismatch":
        return [head, f"WARNING: lidar.yaml {check['scan_mode']} expects ans_type "
                      f"{check['expected'].get('ans_type', 0):#x}: the scan_modes row or the device differs"]
    if v == "sdk_stalled":
        return [head, f"WARNING: the sdk stream stopped {seen.get('last_info_age_s'):.1f} s before the window ended: "
                      "run this check again"]
    if v == "start_changed":
        return [head, f"WARNING: the driver restarted or changed format in the window ({seen.get('starts')} starts, "
                      f"{seen.get('differing')} scans with another scan_sdk_info, "
                      f"{seen.get('starts_without_info', 0) + seen.get('starts_lost_info', 0)} starts without one): "
                      "run this check again"]
    if v == "no_nr1":
        return [head, "WARNING: ranges not nr1 -- no no-return clearing (the scan image without patch 0003?)"]
    # what this check sees is the node's range format, not clearing itself (the layer's gates decide that)
    return [head, "scan mode ok" + (" (ranges nr1: no-return beams are marked for clearing)" if check["clearing_on"]
                                    else "")]


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--socket", required=True)
    ap.add_argument("--seconds", type=float, default=30.0)
    ap.add_argument("--probe", choices=("right", "left", "front", "back"))
    ap.add_argument("--record")
    ap.add_argument("--out")
    ap.add_argument("--launch-record", help="the same run's _scan_launch.json (the requested scan mode)")
    ap.add_argument("--mode-check", nargs="?", const=str(Path(__file__).resolve().parents[1] / "config" / "real"
                                                         / "lidar.yaml"), default=None, metavar="LIDAR_YAML")
    args = ap.parse_args(argv)
    Path(args.socket).parent.mkdir(parents=True, exist_ok=True)
    sock = bind_socket(args.socket)
    record = None
    scans = []
    try:  # from the bind on: an early failure gives the receiver back (its close() is not called by GC)
        record = open(args.record, "w", encoding="utf-8") if args.record else None  # noqa: SIM115
        feed = ScanFeed(sock=sock, record=record)
        end = time.monotonic() + args.seconds
        while time.monotonic() < end:
            scans += feed.poll()
            time.sleep(0.005)
        window_end_ns = time.monotonic_ns()  # fixed before the last poll, the summary and the YAML read (r5 P2)
        scans += feed.poll()
    finally:
        sock.close()  # its own name only, then the lock (④a Task 1)
        if record is not None:
            record.close()
    summary = summarize(scans, feed)
    if feed.synthetic_frames:
        # the sender marked its frames synthetic (tools/rehearsal_scan.py): the summary carries the marks first, as
        # every other rehearsal output does (arrival-day D6)
        summary = {**OUTPUT_MARKS, "synthetic_frames": feed.synthetic_frames, **summary}
    if args.probe:
        summary["probe"] = probe(scans, args.probe)
    lines = []
    if scans:  # plan 2026-12-07 D2b: info for the hardware day, no verdict of its own
        summary["valid_share"] = valid_share(scans)
        if args.launch_record:
            summary["capture_format"] = capture_format(scans, args.launch_record)
        summary["near_returns"] = near_returns(scans)  # the self mask's evidence (lead 2026-12-07)
        lines.append(near_line(summary["near_returns"]))
    if args.mode_check:
        import yaml

        data = Path(args.mode_check).read_bytes()  # one read: judged on and hashed (Codex impl r3 P2-1)
        seen = {**sdk_info_seen(scans), "last_info_age_s": last_info_age_s(scans, window_end_ns)}
        summary["mode_check"] = {**mode_check(seen, yaml.safe_load(data.decode("utf-8"))),
                                 "lidar_sha256": hashlib.sha256(data).hexdigest()}
        lines += mode_lines(summary["mode_check"])
    text = json.dumps(summary, indent=2)
    if args.out:  # first: a failed write ends here, before any verdict line is printed (Codex impl r1 P2-4)
        Path(args.out).write_text(text + "\n", encoding="utf-8")
    print(text)
    for line in lines:
        print(line, file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main())
