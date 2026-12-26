"""Ways for the company's narrow aisle and trailer, scaled to the truck (docs/plans/2026-12-27-scaled-aisle-trailer.md): the
measured steering table's turning, the bundled pallet, each leg by itself, so that one with no way hides no other.

    python tools/scaled_scenario_paths.py --out DIR [--only TEXT] [--jobs N] [--wall-s 120]

A leg is asked with one setting after another (``SETS``) that differ in one thing: the truck as the planner's one box or
as its body and forks, the room kept, what the LiDAR's walls are grown by, how tight it turns. A leg found only with a
smaller room is stopped by the margins, one found only with a tighter turn by the truck. No search proves there is no way.

Frames: the aisle runs along +x, the rack's front line is y = 0 and the bays lie above it; in the trailer the forks go in along
+y and its mouth is y = 0. Metres and radians, the rear axle's poses."""

from __future__ import annotations

import argparse
import json
import math
import multiprocessing as mp
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from forklift_core import kernels  # noqa: E402
from forklift_core.planning import hybrid_astar as ha  # noqa: E402
from forklift_core.planning.geometry import Bounds, Footprint, Pose2D, Rectangle  # noqa: E402
from forklift_core.planning.grid_collision import OccupancyGrid, make_checker  # noqa: E402

UP = math.pi / 2
SCALES = {"length": 0.521, "width": 0.557}  # 1.46 / 2.8 and 0.63 / 1.13
AISLE_M, GAP_M, TRAILER_M = 3.8, 3.4, 2.6  # the company's three figures
BLOCK_M, BLOCK_DEEP_M, PITCH_M, TRAILER_LONG_M = 3.4, 4.9, 1.45, 5.5  # read off its drawings, no figure given
DEPTH, WIDTH = 0.295, 0.455  # the bundled pallet
# the truck behind and ahead of its rear axle: the body to the carriage, the blades' tips, the load on them
REAR, BODY, TIP, LOAD, HALF = 0.17, 0.944, 1.29, 1.408, 0.36
SLIM = 0.32  # half the body by the tape (0.63 m), 5 mm more; HALF is the planner's, a tyre turned to its end inside it
BLADES_HALF, IN = 0.1225, 0.177  # both blades' outer edges; the tips' way past the pallet's face (0.6 of its depth)
LENS_STAND = 1.639  # the rear axle before the face with the lens 0.68 m off it, where the camera reads
PALLET_AXLE = TIP - IN  # the rear axle before the face with the forks in
PAST = 0.08  # a pallet, or the tips, this far out of its place before the truck turns
MARKS = 0.17  # what the obstacle map draws beyond a wall's face (docs/plans/2026-12-25-return-in-narrow.md 4)
REACH, AUTO, FULL = 0.30, 0.3616, 0.3877  # 1/m: what the wheels surely reach, AUTO's cap, all the table gives

SETS = {  # name: (the body's half width with its parts apart or None: the planner's one box, clearance, marks, curvature)
    "now": (None, 0.10, MARKS, REACH),
    "now6": (None, 0.06, MARKS, REACH),
    "parts6": (HALF, 0.06, MARKS, REACH),
    "parts3": (HALF, 0.03, MARKS, REACH),
    "parts6_wall0": (HALF, 0.06, 0.0, REACH),
    "parts3_wall0": (HALF, 0.03, 0.0, REACH),
    "slim3_wall0": (SLIM, 0.03, 0.0, REACH),
    "parts6_auto": (HALF, 0.06, MARKS, AUTO),
    "parts6_full": (HALF, 0.06, MARKS, FULL),
    "parts6_k05": (HALF, 0.06, MARKS, 0.5),
    "parts6_k10": (HALF, 0.06, MARKS, 1.0),
}


class PartsChecker:
    """The body and what is ahead of it, each a box of its own: all must be free."""

    def __init__(self, checkers):
        self.checkers = checkers
        self.radius_m = max(c.radius_m for c in checkers)

    def free(self, pose, margin_m: float = 0.0) -> bool:
        return all(c.free(pose, margin_m) for c in self.checkers)

    def arc_free(self, *a) -> bool:
        return all(c.arc_free(*a) for c in self.checkers)


def outline(loaded: bool, parts: float | None) -> tuple:
    if parts is None:
        return (Footprint(LOAD if loaded else TIP, REAR, HALF),)
    ahead = Footprint(LOAD, 0.0, WIDTH / 2) if loaded else Footprint(TIP, 0.0, BLADES_HALF)
    return Footprint(BODY, REAR, parts), ahead


def box(x0, x1, y0, y1, grow: float = 0.0) -> Rectangle:
    return Rectangle((x0 + x1) / 2, (y0 + y1) / 2, x1 - x0 + 2 * grow, y1 - y0 + 2 * grow, 0.0)


def pallet(x: float, face: float) -> Rectangle:
    return box(x - WIDTH / 2, x + WIDTH / 2, face, face + DEPTH)


# ------------------------------------------------------------------------------------------------ the two places
def aisle(scale: float, pick: str, drop: str, *, wide: float | None = None, into_gaps: bool = True) -> dict:
    """Bay 0 is over a block's or a gap's middle, the drop's the next block's or gap's. The blocks and the pallets are under
    the LiDAR, the wall behind the rack is not. ``wide``: another aisle, m."""
    w = AISLE_M * scale if wide is None else wide
    block, gap, deep, pitch = BLOCK_M * scale, GAP_M * scale, BLOCK_DEEP_M * scale, PITCH_M * scale
    period = block + gap
    first = 0.0 if pick == "block" else period / 2
    to = {("block", "block"): period, ("block", "gap"): period / 2, ("gap", "block"): period / 2, ("gap", "gap"): period}[pick, drop]
    x0, x1 = -4.0, period + 3.0
    low = [box(max(x0, c - block / 2), min(x1, c + block / 2), -w - deep, -w)
           for c in (first + k * period for k in range(-3, 4)) if c + block / 2 > x0 and c - block / 2 < x1]
    if not into_gaps:
        low = [box(x0, x1, -w - deep, -w)]
    walls = [box(x0, x1, DEPTH + 0.20, DEPTH + 0.40)]
    # every bay but the drop's holds a pallet; the one picked is asked for by its leg
    bays = {k * pitch: pallet(k * pitch, 0.0) for k in range(-3, 6) if k and abs(k * pitch - to) > 0.8 * pitch}
    beside = [pallet(to - pitch, 0.0), pallet(to + pitch, 0.0)]
    beside = [r for r in beside if all(abs(r.x_m - x) > WIDTH for x in bays) and abs(r.x_m) > WIDTH]
    return {"bounds": Bounds(x0, x1, -w - deep, DEPTH + 0.40), "low": [*low, *bays.values(), *beside], "walls": walls,
            "pick": (0.0, 0.0), "drop": (to, 0.0), "out": (-3.0, -w / 2, 0.0), "far": None, "size": {"aisle_m": round(w, 3),
            "gap_m": round(gap, 3), "block_m": round(block, 3), "pitch_m": round(pitch, 3)}}


ROWS = ("front", "middle", "inner")


def trailer(scale: float, row: str, *, other: str = "row", side: float | None = None, wide: float | None = None, long: float | None = None,
            row_pitch: float = DEPTH + 0.10) -> dict:
    """Two columns of three; the target is the left column's ``row`` with everything nearer the mouth in its column out.
    ``other``: the other column has as many left as when they are taken out row by row ("row"), or is "full". ``side``: a column's middle from the trailer's (None: the three gaps across are alike).
    ``long``: the trailer's length (None: its front pallets stand just inside the mouth)."""
    inner = TRAILER_M * scale if wide is None else wide
    side = (inner - 2 * WIDTH) / 6 + WIDTH / 2 if side is None else side
    need = 0.10 + 3 * DEPTH + 2 * (row_pitch - DEPTH)
    long = need + 0.05 if long is None else long
    faces = [long - 0.10 - DEPTH - k * row_pitch for k in range(3)]  # inner, middle, front
    k = {"inner": 0, "middle": 1, "front": 2}[row]
    low = [pallet(side, f) for f in (faces if other == "full" else faces[:k + 1])] + [pallet(-side, f) for f in faces[:k]]
    walls = [box(-inner / 2 - 0.1, -inner / 2, 0.0, long), box(inner / 2, inner / 2 + 0.1, 0.0, long),
             box(-inner / 2 - 0.1, inner / 2 + 0.1, long, long + 0.1)]
    return {"bounds": Bounds(-4.0, 4.0, -5.0, long + 0.1), "low": low, "walls": walls, "pick": (-side, faces[k]),
            "drop": (-side, faces[k]), "out": (0.0, -3.2, UP), "far": (2.2, -2.8, 0.0),  # the yard's pallet, its face
            "size": {"inner_m": round(inner, 3), "long_m": round(long, 3), "column_m": round(side, 3), "face_m": round(faces[k], 3)}}


# ------------------------------------------------------------------------------------------------ one leg
def before(at, m: float) -> tuple:
    """The rear axle ``m`` before a face at ``at`` (x, y[, yaw]), facing it."""
    yaw = at[2] if len(at) > 2 else UP
    return at[0] - m * math.cos(yaw), at[1] - m * math.sin(yaw), yaw


def legs(scene: dict, straights: str) -> dict:
    """name: (start, goal, the last straight's end or None, loaded, forward). ``straights``: "now" the run's fixed ones, "short" what
    clears the pallet's place and no more."""
    out, put, back = ((0.65, 0.70, 0.55) if straights == "now" else (DEPTH + PAST, DEPTH + PAST, IN + PAST))
    pick, drop, home = scene["pick"], scene["drop"], scene["out"]
    inside = before(pick, PALLET_AXLE)
    got = {"to_pick": (home, before(pick, LENS_STAND), inside, False)}
    out_of = before(pick, PALLET_AXLE + out)
    if scene["far"] is None:
        got["extract"] = (inside, out_of, None, True)
        got["carry"] = (out_of, before(drop, PALLET_AXLE + put), before(drop, PALLET_AXLE), True)
        got["home"] = (before(drop, PALLET_AXLE + back), home, None, False)
        return got
    yard = scene["far"]
    got["extract"] = (inside, out_of, None, True)
    got["carry_out"] = (out_of, before(yard, PALLET_AXLE + 0.70), before(yard, PALLET_AXLE), True)
    got["carry_in"] = (before(yard, PALLET_AXLE + 0.65), before(drop, PALLET_AXLE + put), before(drop, PALLET_AXLE), True)
    got["home"] = (before(drop, PALLET_AXLE + back), home, None, False)
    return got


def standing(scene: dict, leg: str) -> list:
    """The pallets the mission itself moves, where they stand during ``leg``."""
    if leg == "to_pick":
        return [pallet(*scene["pick"])]
    if leg == "home":
        return [pallet(*scene["drop"])]
    return []


def checker_for(scene: dict, setting: tuple, loaded: bool, own=()):
    parts, _, marks, _ = setting
    walls = [Rectangle(r.x_m, r.y_m, r.length_m + 2 * marks, r.width_m + 2 * marks, 0.0) for r in scene["walls"]]
    b = scene["bounds"]
    grid = OccupancyGrid(b.x_min_m, b.y_min_m, 1.0, np.zeros((math.ceil(b.x_max_m - b.x_min_m) + 1,
                                                              math.ceil(b.y_max_m - b.y_min_m) + 1), bool))
    things = [*walls, *scene["low"], *own]
    return PartsChecker([make_checker(things, f, b, grid) for f in outline(loaded, parts)]), grid, things


def straight_free(checker, a, b, clear: float) -> bool:
    n = max(1, math.ceil(math.dist(a[:2], b[:2]) / 0.02))
    return all(checker.free((a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n, a[2]), clear) for k in range(n + 1))


STEPS = ((0.10, 5.0, 0.25, 40000), (0.05, 3.0, 0.15, 400000))  # cell m, heading deg, a motion's length m, places looked at
STROKE_M, LEAST_M, STROKES = 0.60, 0.06, 60  # turning on the spot: a stroke at most and at least, and so many


def on_the_spot(pose, turn: int, gear: int, checker, k: float, clear: float) -> list:
    """The strokes that turn the truck where it stands: forward one way, back the other, each as far as there is room, until it
    lies along the aisle: [(poses, gear), ...]."""
    got, p, stop = [], tuple(pose), pose[2] + turn * UP
    ds = 0.01
    while len(got) < STROKES and abs(p[2] - stop) > 1e-6:
        way, m = [p], 0.0
        while m < STROKE_M and abs(p[2] - stop) > 1e-6:
            d = min(ds, abs(p[2] - stop) / k)
            yaw = p[2] + turn * d * k
            q = (p[0] + gear * d * math.cos((yaw + p[2]) / 2), p[1] + gear * d * math.sin((yaw + p[2]) / 2), yaw)
            if not checker.free(q, clear):
                break
            way.append(q)
            p, m = q, m + d
        if m < LEAST_M:
            if got:
                break
            got.append(([p], gear))  # no room that way from where it stands: the other gear first
        else:
            got.append((way, gear))
        gear = -gear
    return [g for g in got if len(g[0]) > 1]


def planned(scene, setting, start, goal, loaded, step, wall_s: float, made) -> dict | None:
    parts, clear, _, k = setting
    checker, grid, things = made
    cell, deg, length, most = step
    cfg = ha.PlannerConfig(curvature_limit_inv_m=k, clearance_m=clear, max_expansions=most, primitive_length_m=length,
                           xy_resolution_m=cell, yaw_resolution_rad=math.radians(deg), collision_step_m=0.04,
                           goal_connection="reeds_shepp", rs_min_segment_m=0.15, obstacle_heuristic_resolution_m=0.1)
    held = ha.make_checker
    ha.make_checker = lambda *a: checker
    try:
        return ha.plan_hybrid_astar(Pose2D(*start), Pose2D(*goal), things, outline(loaded, parts)[0], scene["bounds"], cfg,
                                    occupancy=grid, deadline=time.monotonic() + wall_s)
    finally:
        ha.make_checker = held


def joined(before_, got, after) -> dict:
    """The strokes out of the start, the way between, and the strokes into the goal (driven out of it, so turned round)."""
    poses = [p for way, _ in before_ for p in way] + [tuple(p) for p in got.poses] + [p for way, _ in after[::-1] for p in way[::-1]]
    gears = [g for _, g in before_] + [int(d) for d in got.directions[1:]] + [-g for _, g in after[::-1]]
    m = sum(math.dist(a[:2], b[:2]) for a, b in zip(poses[:-1], poses[1:], strict=True))
    return {"found": True, "m": round(m, 2), "turns": int(np.count_nonzero(np.diff(gears))), "strokes": len(before_) + len(after),
            "poses": np.round(poses[::3] + poses[-1:], 3).tolist()}


def search(scene, setting, start, goal, loaded, wall_s: float, own=()) -> dict:
    """The planner alone; with no way, from where strokes on the spot out of the start and out of the goal bring it, the fewest
    gear changes of what is found in the time."""
    begun, made, best = time.monotonic(), checker_for(scene, setting, loaded, own), None
    checker, clear, k = made[0], setting[1], setting[3]
    for name, at in (("start", start), ("goal", goal)):
        if not checker.free(at, clear):
            return {"found": False, "why": f"invalid_{name}", "s": 0.0}

    def left():
        return begun + wall_s - time.monotonic()

    for step, share in zip(STEPS, (0.15, 0.25), strict=True):
        got = planned(scene, setting, start, goal, loaded, step, share * wall_s, made)
        why = got.status
        if got.success:
            best = joined([], got, [])
            break
    if best is None or best["turns"] > 6:
        outs = {(end, turn, gear): on_the_spot(at, turn, gear, checker, k, clear) for end, at in (("start", start), ("goal", goal))
                for turn in (1, -1) for gear in (1, -1)}
        reach = {name: round(math.degrees(sum(abs(w[-1][2] - w[0][2]) for w, _ in v))) for name, v in outs.items()}
        pairs = []
        for share in (1.0, 0.75, 0.5, 0.25, 0.0):
            for share_b in (1.0, 0.75, 0.5, 0.25, 0.0):
                for (_, ta, ga), a in ((n, v) for n, v in outs.items() if n[0] == "start"):
                    for (_, tb, gb), b in ((n, v) for n, v in outs.items() if n[0] == "goal"):
                        pairs.append((abs(share - share_b), -share - share_b, a[:round(share * len(a))], b[:round(share_b * len(b))]))
        pairs.sort(key=lambda q: q[:2])
        seen = set()
        for _, _, a, b in pairs:
            if left() < 1.0:
                break
            pa, pb = (a[-1][0][-1] if a else start), (b[-1][0][-1] if b else goal)
            tag = tuple(round(v, 2) for v in (*pa, *pb))
            if tag in seen or best is not None and len(a) + len(b) >= best["turns"]:
                continue
            seen.add(tag)
            got = planned(scene, setting, pa, pb, loaded, STEPS[0], min(4.0, left()), made)
            if got.success:
                one_ = joined(a, got, b)
                best = one_ if best is None or one_["turns"] < best["turns"] else best
        if best is None:
            return {"found": False, "why": why, "spot_deg": {"/".join(map(str, n)): v for n, v in reach.items()},
                    "s": round(time.monotonic() - begun, 1)}
    return {**best, "s": round(time.monotonic() - begun, 1)}


def ask(scene, setting, leg, wall_s: float, own=()) -> dict:
    """A leg with one setting: its straight end (or its own straight way back) and the way before it."""
    start, goal, then, loaded = leg
    checker, _, _ = checker_for(scene, setting, loaded)
    clear = setting[1]
    end = then
    if end is not None and not straight_free(checker, goal, end, 0.0):
        return {"found": False, "why": "last_straight"}
    if then is None and start[2] == goal[2] and abs(math.remainder(math.atan2(goal[1] - start[1], goal[0] - start[0]) - start[2] - math.pi,
                                                                    math.tau)) < 1e-6 and math.dist(start[:2], goal[:2]) < 1.0:
        return {"found": straight_free(checker, start, goal, 0.0) and checker.free(goal, clear), "m": round(math.dist(start[:2], goal[:2]), 2),
                "turns": 0, "why": "straight"}
    return search(scene, setting, start, goal, loaded, wall_s, own)


# ------------------------------------------------------------------------------------------------ the table
def cases() -> list:
    """(name, scene's maker and its arguments, the straights, the leg, the settings asked)."""
    out, few = [], ("now6", "parts6", "parts3", "parts6_wall0", "slim3_wall0")
    for by, s in SCALES.items():
        for pick, gaps in (("block", True), ("block", False), ("gap", True)):
            for how in ("now", "short"):
                for leg in ("to_pick", "extract", "carry", "home"):
                    out.append((f"aisle/{by}/{pick}{'' if gaps else '/no_gaps'}/{how}/{leg}", "aisle", (s, pick, pick),
                                {"into_gaps": gaps}, how, leg, tuple(SETS) if how == "short" else ("now", "now6", "parts6")))
        for row in ROWS:
            for long, name in ((None, "short"), (TRAILER_LONG_M * s, "long")):
                for column in (None, 0.245):
                    for other in ("row", "full"):
                        for leg in ("to_pick", "extract", "carry_out", "carry_in", "home"):
                            out.append((f"trailer/{by}/{name}/{'even' if column is None else 'together'}/{other}/{row}/{leg}", "trailer",
                                        (s, row), {"long": long, "side": column, "other": other}, "short", leg, few))
    # from what aisle on, over a block
    for gaps in (True, False):
        for w in (1.6, 1.7, 1.8, 1.9, 2.1, 2.2, 2.4, 2.6, 2.8, 3.0, 3.5, 4.0):
            for leg in ("to_pick", "carry", "home"):
                out.append((f"wider/{'gaps' if gaps else 'no_gaps'}/{w:.2f}/{leg}", "aisle", (SCALES["length"], "block", "block"),
                            {"into_gaps": gaps, "wide": w}, "short", leg, ("now6", "parts6")))
    return out


def one(job) -> dict:
    (name, kind, args, kw, how, leg, asked), setting, wall_s = job
    scene = {"aisle": aisle, "trailer": trailer}[kind](*args, **kw)
    got = ask(scene, SETS[setting], legs(scene, how)[leg], wall_s, standing(scene, leg))
    return {"case": name, "set": setting, "size": scene["size"], **got}


def ready():
    kernels.prefer_fast()
    kernels.warm_up()


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--only", default="")
    ap.add_argument("--sets", default="")
    ap.add_argument("--jobs", type=int, default=4)
    ap.add_argument("--wall-s", type=float, default=120.0)
    a = ap.parse_args(argv)
    a.out.mkdir(parents=True, exist_ok=True)
    asked = [(c, s, a.wall_s) for c in cases() if a.only in c[0] for s in c[6] if not a.sets or s in a.sets.split(",")]
    with mp.get_context("spawn").Pool(a.jobs, initializer=ready) as pool, open(a.out / "legs.jsonl", "w") as f:
        for n, row in enumerate(pool.imap_unordered(one, asked), 1):
            f.write(json.dumps(row) + "\n")
            f.flush()
            if n % 50 == 0:
                print(f"{n}/{len(asked)}", flush=True)
    print(f"DONE {len(asked)}", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
