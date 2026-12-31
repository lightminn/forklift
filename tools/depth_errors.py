#!/usr/bin/env python3
"""How far the camera's depth of the pallet and of the floor before it is off, by how far the pallet stands.

``depth_errors.py measure OUT.jsonl OBS.pkl [...] [--jobs N]``: each recorded look beside its own drawing (tools/made_looks.py
finds the pallet in it): the error of each surface in mm, and the floor's in pixels of disparity, the part that stays while the
truck stands and the part that is another in every frame.
``depth_errors.py twins OUT.jsonl MEASURED.jsonl OBS.pkl [--jobs N]``: the test's drawn camera (tests/integration/made_camera.py) at
the same places, measured the same way. ``OBS.pkl``: any look, for how the camera is mounted and the pallet's size.
``depth_errors.py table FILE.jsonl [...]``: medians by distance, a line a file."""
from __future__ import annotations

import argparse
import json
import math
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(HERE), str(HERE / "src"), str(HERE / "tests/integration")]
PX_M = 388.812 * 0.05  # disparity in px times distance in m
BINS = ((0.45, 0.6), (0.6, 0.8), (0.8, 1.0), (1.0, 1.25), (1.25, 1.5), (1.5, 1.85), (1.85, 2.6))


def recorded(path):
    """(frames, mount, spec, about where the face is) of a recorded look."""
    from forklift_core.live import recognition_record as rec
    from forklift_core.live import recognition_worker as rw
    from tools.gate_replay import mount_of

    q = rec.load(path)
    asked = q["frozen"]
    base = rw.base_pose(asked.odom_rear, asked.rear_offset_m)
    return asked.frames, mount_of(q["mount"]), asked.spec, (*rw.compose(rw.inverse(base), tuple(asked.handoff.b_face_odom)), 0.3, 25.0)


def beside(frames, mount, spec, near) -> dict | None:
    from tools import made_looks as ml

    got = ml.pallet_in(frames, mount, spec, near)
    if got is None:
        return None
    cam, mid = got
    x, y, yaw = ml.face_of(mid, spec)
    rays, boxes, z = cam.rays(), ml.boxes_of(spec), ml.metres(frames)
    t, kind = ml.drawn(cam, rays, boxes, mid)
    points = cam.at + rays * t[:, None]
    off = PX_M / z.reshape(len(z), -1) - PX_M / t
    # the floor before the pallet, clear of what the pallet hides and of what it is seen fatter over
    floor = (kind < 0) & (np.abs(points[:, 2]) < 0.002) & (points[:, 0] < x - 0.1) & (np.abs(points[:, 1] - y) < 0.4)
    floor &= np.isfinite(off).mean(axis=0) > 0.8
    row = {"n": len(z), "lens": round(x - float(cam.at[0]), 3), "y": round(y, 3), "deg": round(math.degrees(yaw), 1), "surf": ml.surfaces(z, cam, spec, mid)}
    if floor.sum() > 300:
        e = off[:, floor]
        stays = np.nanmean(e, axis=0)
        row["floor_px"] = {"stays": round(float(1.4826 * np.median(np.abs(stays - np.median(stays)))), 3),
                           "in_time": round(float(np.median(np.nanstd(e, axis=0, ddof=1))), 3)}
    return row


def one(job) -> dict:
    how, name, *rest = job
    try:
        if how == "look":
            row = beside(*recorded(name))
        else:
            import made_camera as mc

            r, k, like = rest
            _, mount, spec, _ = recorded(like)
            cam, w, half = mc.camera(mount.transform[:2, 3]), math.radians(r["deg"]), spec.deck_depth_m / 2
            x = float(cam.at[0]) + r["lens"]
            things = [mc.standing(spec, (x + half * math.cos(w), r["y"] + half * math.sin(w), w)), mc.block(x + 3.0, 0.0, 0.05, 4.0, 0.0)]
            row = beside(mc.frames(cam, things, r["n"], stand=(k,), seed=(k, 1)), mount, spec, (x, r["y"], w, 0.3, 25.0))
        return {"look": name, **(row or {"why": "no pallet found"})}
    except Exception as exc:  # noqa: BLE001 -- the other looks go on
        return {"look": name, "why": f"{type(exc).__name__}: {exc}"[:200]}


def table(paths) -> None:
    def middle(rows, *keys):
        got = []
        for r in rows:
            for k in keys:
                r = (r or {}).get(k)
            got += [r] if r is not None else []
        return f"{np.median(got):6.2f}" if got else "     -"

    print("lens m      looks | mm: median, spread, in time of top | edge | legs | floor px: stays, in time")
    for a, b in BINS:
        for path in paths:
            rows = [r for r in map(json.loads, Path(path).read_text().splitlines()) if a <= r.get("lens", 0.0) < b]
            if rows:
                print(f"{a:.2f}-{b:.2f} {len(rows):6d} | " + " | ".join(" ".join(middle(rows, "surf", s, k) for k in ("median", "over", "in_time")) for s in ("top", "edge", "legs"))
                      + f" | {middle(rows, 'floor_px', 'stays')} {middle(rows, 'floor_px', 'in_time')}  {Path(path).name}")


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest="do", required=True)
    for name in ("measure", "twins", "table"):
        s = sub.add_parser(name)
        s.add_argument("files", nargs="+")
        s.add_argument("--jobs", type=int, default=1)
    a = p.parse_args(argv)
    if a.do == "table":
        table(a.files)
        return 0
    out, *files = a.files
    if a.do == "measure":
        jobs = [("look", f) for f in files]
    else:
        rows = [r for r in map(json.loads, Path(files[0]).read_text().splitlines()) if "lens" in r]
        jobs = [("twin", r["look"], r, k, files[1]) for k, r in enumerate(rows)]
    with ProcessPoolExecutor(a.jobs) as pool, open(out, "w", encoding="utf-8") as f:
        for row in pool.map(one, jobs):
            f.write(json.dumps(row) + "\n")
            f.flush()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
