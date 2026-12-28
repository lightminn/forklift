#!/usr/bin/env python3
"""The LiDAR's direction on the truck (config/real/lidar.yaml mount.yaw_deg), from one short straight drive beside a line.

    python tools/hwday/lidar_yaw.py survey.jsonl --base 0.50 --line right --ruler 0.612,0.598 0.640,0.631 0.615,0.600

``--ruler``: front,rear for every stand in order -- the distance (m) from two points on the truck's side, the rear one
beside the rear axle, square to the line on the floor. ``--base``: how far apart the two points are. The record is a
survey's (its raw scans). Nothing is written: the number goes into the config by hand, once the user has agreed.

The ruler gives the truck's own direction and the way it moved, the scans the way the LiDAR says it moved; the
difference is the mount. The sheet: docs/plans/2026-12-28-lidar-yaw-check.md."""
from __future__ import annotations

import argparse
import base64
import gzip
import json
import math
import struct
import sys
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src"))
from forklift_core.localization.scan_match import _normals, match_scans  # noqa: E402

STILL_S, STILL_M, STILL_RAD = 2.0, 0.006, 0.004  # a stand: this long, the scans within this of its first
KEEP_M = 0.15
LEG_M = 0.5  # shorter: too little way to tell a direction by


def scans(path):
    """``(seconds, points)`` of every raw scan in the LiDAR's own frame, turned by half a circle (the nominal mount)."""
    with (gzip.open if str(path).endswith(".gz") else open)(path, "rt", encoding="utf-8", errors="replace") as f:
        for line in f:
            if '"survey_scan"' not in line[:40]:
                continue
            data = base64.b64decode(json.loads(line)["frame"])
            n = struct.unpack_from("<I", data, 4)[0]
            h = json.loads(data[8:8 + n])
            r = np.frombuffer(data, "<f4", h["n"], 8 + n).astype(float)
            a = h["angle_min"] + h["angle_increment"] * np.arange(r.size)
            ok = np.isfinite(r) & (r > 0.7) & (r < 12.0)
            yield h["first_beam_mono_ns"] / 1e9, np.column_stack((-r[ok] * np.cos(a[ok]), -r[ok] * np.sin(a[ok])))


def _mul(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], math.remainder(a[2] + b[2], math.tau)


def stands(path, every=2):
    """Where the LiDAR stood, each pose in the frame of the first scan. A scan is matched to the one kept KEEP_M of way
    before, not to the last one: a stand would else drift by every match's noise."""
    track, base, rel, ref, near = [], (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), None, None
    for k, (t, p) in enumerate(scans(path)):
        if k % every or len(p) < 80:
            continue
        if ref is not None:
            m = match_scans(ref, p, rel, normals=near[1], nearest=near[0].query)
            if not m.accepted:
                continue
            rel = tuple(m.pose)
        if ref is None or math.hypot(rel[0], rel[1]) > KEEP_M or abs(rel[2]) > 0.1:
            base, rel, ref = _mul(base, rel), (0.0, 0.0, 0.0), p
            near = cKDTree(p), _normals(p)
        track.append((t, _mul(base, rel), p))
    out, i = [], 0
    while i < len(track):
        j = i
        while j + 1 < len(track) and math.dist(track[j + 1][1][:2], track[i][1][:2]) < STILL_M \
                and abs(math.remainder(track[j + 1][1][2] - track[i][1][2], math.tau)) < STILL_RAD:
            j += 1
        if track[j][0] - track[i][0] >= STILL_S:
            here = [q[1] for q in track[i:j + 1]]
            if not out or math.dist(out[-1]["pose"][:2], here[0][:2]) > LEG_M:
                out.append({"pose": tuple(np.median(np.array(here), axis=0)), "scans": [q[2] for q in track[i:j + 1]]})
            i = j + 1
        else:
            i += 1
    return out


def _between(a, b):
    """The second stand's pose in the first one's frame: the median over pairs of their scans."""
    c, s = math.cos(a["pose"][2]), math.sin(a["pose"][2])
    dx, dy = b["pose"][0] - a["pose"][0], b["pose"][1] - a["pose"][1]
    guess = (c * dx + s * dy, -s * dx + c * dy, math.remainder(b["pose"][2] - a["pose"][2], math.tau))
    got = [m.pose for p, q in zip(a["scans"][:15], b["scans"][:15], strict=False)
           if (m := match_scans(p, q, guess)).accepted]
    if len(got) < 3:
        raise ValueError("the scans of two stands do not match each other")
    return np.median(np.array(got), axis=0)


def measure(path, ruler, *, base_m, line="right", lidar_x_m=0.21):
    found = stands(path)
    if len(found) != len(ruler):
        raise ValueError(f"{len(found)} stands of {STILL_S:g} s in the record, {len(ruler)} measured")
    side = 1.0 if line == "right" else -1.0  # y grows to the truck's left; a line on the left is seen mirrored
    body = [(side * rear, side * math.asin((front - rear) / base_m)) for front, rear in ruler]
    legs = []
    for a, b, (ya, ha), (yb, hb) in zip(found, found[1:], body, body[1:], strict=False):
        dx, dy, turn = _between(a, b)
        d = math.hypot(dx, dy)
        across = (yb + lidar_x_m * math.sin(hb)) - (ya + lidar_x_m * math.sin(ha))
        way = math.asin(across / d)  # against the line, as if driven forward
        said = math.atan2(math.copysign(1.0, dx) * dy, abs(dx))
        way = way if dx > 0 else -way
        legs.append({"m": math.copysign(d, dx), "mount_yaw_deg": 180.0 + math.degrees(way - ha - said),
                     "turned_deg_scan": math.degrees(turn), "turned_deg_ruler": math.degrees(hb - ha),
                     "way_less_body_deg": math.degrees(way - (ha + hb) / 2)})
    return {"mount_yaw_deg": sum(g["mount_yaw_deg"] for g in legs) / len(legs), "legs": legs}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("record", type=Path)
    ap.add_argument("--base", type=float, required=True, help="between the two points on the truck's side, m")
    ap.add_argument("--line", choices=("left", "right"), required=True, help="which side of the truck the line is on")
    ap.add_argument("--ruler", nargs="+", required=True, metavar="FRONT,REAR", help="m, one pair for every stand")
    a = ap.parse_args(argv)
    try:
        got = measure(a.record, [tuple(float(v) for v in r.split(",")) for r in a.ruler], base_m=a.base, line=a.line)
    except ValueError as e:
        print(f"못 냈습니다: {e}")
        return 1
    for i, g in enumerate(got["legs"], 1):
        print(f"구간 {i}: {g['m']:+.2f} m, 라이다 {g['mount_yaw_deg']:.2f}도, 돈 각도 스캔 {g['turned_deg_scan']:+.2f} / "
              f"자 {g['turned_deg_ruler']:+.2f}도, 차가 몸통보다 비껴 간 각도 {g['way_less_body_deg']:+.2f}도")
    print(f"라이다 장착각: {got['mount_yaw_deg']:.2f}도 (지금 설정 180)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
