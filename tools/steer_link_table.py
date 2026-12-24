#!/usr/bin/env python3
"""The steering table (config/real/steer_link.yaml) out of the re-measured rolls: steer_yaw_fit.py's reports
(--out fit.json, the gyro's curvature per roll) into the table's two branches, printed for reading and written only
with --write. The rolls: -15, -9, 0, +9, +15 deg, each come to once from either side by 5 deg and more, 2 m on.

    steer_link_table.py fit.json [fit2.json ...] --label "수리 후 12-23" [--write config/real/steer_link.yaml]

or out of the sweep: steer_loop.py's loop.json (one file), the branches of its play model over the angles rolled.

It says when the play is so small that ``use: rigid`` fits as well. Exit 1: a branch with fewer than three angles."""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from forklift_core.plant import steer_link as sl  # noqa: E402
from forklift_core.plant.real_vehicle import load_real_vehicle  # noqa: E402

WHEELBASE_M = 0.66   # steer_loop.py's wheel angle is atan(this x curvature)
LEAST_M = 0.8        # a shorter roll says little of the angle it held
SAME_DEG = 2.0       # rolls whose motor angles lie this near are one point of a branch
RIGID_DEG = 1.0      # the wheel within this of the motor angle everywhere: rigid fits as well (OFFSET_UNCERTAINTY)


def branches(segments, wheel_of) -> dict:
    """{'up': [[q, wheel] deg ...], 'down': ...}: the approached forward rolls, near ones averaged; where the two
    cross by the measurement's scatter, both take their mean (the play operator needs up below down)."""
    out = {}
    for name, side in (("up", "below"), ("down", "above")):
        got = sorted((math.degrees(s["q_rad"]), math.degrees(wheel_of(s["kappa_inv_m"]))) for s in segments
                     if s["approach"] == side and s["ds_centre_m"] >= LEAST_M and math.isfinite(s["kappa_inv_m"]) and wheel_of(s["kappa_inv_m"]) is not None)
        groups = []
        for p in got:
            if groups and p[0] - groups[-1][0][0] <= SAME_DEG:
                groups[-1].append(p)
            else:
                groups.append([p])
        out[name] = [[sum(v) / len(g) for v in zip(*g, strict=True)] for g in groups]
    for u in out["up"]:
        for d in out["down"]:
            if abs(u[0] - d[0]) <= SAME_DEG and u[1] > d[1]:
                u[:] = d[:] = [(u[0] + d[0]) / 2, (u[1] + d[1]) / 2]
    return out


def closed(b: dict) -> dict:
    """The branches with the mechanism's ends added where their end slopes, carried on that far, would cross."""
    out, end = {n: list(p) for n, p in b.items()}, math.degrees(sl.RANGE_RAD)
    for q in (-end, end):
        w = [sl._interp(*np.asarray(b[n], float).T.tolist(), q) for n in ("up", "down")]
        if w[0] > w[1]:
            for n in out:
                out[n] = sorted([*out[n], [q, sum(w) / 2]])
    return out


def render(b: dict, label: str, sources) -> str:
    pts = lambda n: "[" + ", ".join(f"[{q:.2f}, {w:.2f}]" for q, w in closed(b)[n]) + "]"  # noqa: E731
    reach = ", ".join(f"{n}: [{b[n][0][0]:.2f}, {b[n][-1][0]:.2f}]" for n in ("up", "down"))
    return "\n".join([
        "# The steering link's play operator over the motor-side KTH angle q (src/forklift_core/plant/steer_link.py): the",
        "# wheel stays within [up(q), down(q)] -- up once the motor has turned up (toward +, left) to q, down once it has",
        "# turned down to q. Written by tools/steer_link_table.py. use: rigid = the wheel turns with the motor, no play.",
        "use: loose  # loose (the table below) | rigid", f"label: {json.dumps(label, ensure_ascii=False)}", "unit: deg",
        f"up:    {pts('up')}", f"down:  {pts('down')}", "# each branch's measured reach; beyond it the end slope is an estimate",
        f"measured_q_deg: {{{reach}}}", "provenance:", "  measured: true",
        f"  condition: {json.dumps(label, ensure_ascii=False)}", f"  source: {json.dumps(', '.join(Path(p).name for p in sources))}", ""])


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("fits", nargs="+", type=Path)
    ap.add_argument("--label", required=True)
    ap.add_argument("--vehicle", type=Path, default=ROOT / "config/real/vehicle.yaml")
    ap.add_argument("--write", type=Path)
    a = ap.parse_args(argv)
    steering = load_real_vehicle(a.vehicle).steering
    docs = [json.loads(f.read_text()) for f in a.fits]
    if any("branches_deg" in d for d in docs):
        if len(docs) > 1:
            print("one loop.json at a time: its model already took every pass of the record", file=sys.stderr)
            return 1
        b = {n: [[q, math.degrees(steering.angle(math.tan(math.radians(w)) / WHEELBASE_M))] for q, w in docs[0]["branches_deg"][n]]
             for n in ("up", "down")}
    else:
        b = branches([s for d in docs for s in d["segments"]], steering.angle)
    for n in ("up", "down"):
        print(f"{n:4s} " + "  ".join(f"{q:+.2f} -> {w:+.2f}" for q, w in b[n]))
    if min(len(b[n]) for n in b) < 3:
        print("a branch has fewer than three angles: roll the missing ones again", file=sys.stderr)
        return 1
    text = render(b, a.label, a.fits)
    trial = Path(a.write or a.fits[0].parent / "steer_link.yaml").with_suffix(".new")
    trial.write_text(text)
    try:
        try:
            link = sl.load(trial, use="loose")  # the loader's own checks before anything is replaced
        except ValueError as e:
            print(f"REFUSED: {e}", file=sys.stderr)
            return 1
        off = max(abs(math.degrees(link.branch(k, math.radians(q))) - q) for k in (0, 1) for q in range(-15, 16))
        zero = [math.degrees(sl.inverse(p, 0.0)) for p in (link.up, link.down)]
        print(f"straight on at {zero[0]:+.2f} deg come from the right, {zero[1]:+.2f} from the left; the wheel is at most "
              f"{off:.1f} deg off the motor angle within 15 deg" + (": `use: rigid` fits as well" if off <= RIGID_DEG else ""))
        if a.write:
            trial.replace(a.write)
            print(f"written: {a.write}")
        else:
            print(text)
    finally:
        trial.unlink(missing_ok=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
