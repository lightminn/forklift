"""The company's five scenarios (the sheet of 2026-10-19, at the truck's length over theirs: 0.521) with the round tool, one round after the
other as the console's hub begins them, every pallet of the sheet standing there: drawn in the camera's pictures, and touched if the truck,
a blade or the load comes to it. The LiDAR sees none of them:
the round is told of them as they are marked on the map (``--other``).

``aisle``: out of a rack's bay with a pallet on either side, 1.98 m before the block opposite, into another bay, and back.
``stations``: from one platform to another, both as high, and to one of 22 cm, higher than the forks pick one up from. ``row``: three one behind the other, all to the other lane. ``scattered``: three up
to 10 deg askew, all side by side into the other zone. ``trailer``: two columns in 1.35 m, the outer two taken out past the others, and two put in.

The room is no longer as when its map was made, and the map is bent (test_round_on_surveyed_map_hil.py's numbers from the truck's own looks):
what a person marks on it is bent with it, and up to 3 cm and 3 deg off. Driven round by hand for it: the places the scans were taken at are
given. A scenario is done where every round of it ended at the start and nothing was touched."""
import json
import math
import random
import time

import numpy as np
import pytest
import test_goto_drive_hil as hil
import test_pallet_round_mixed_hil as mixed
import test_round_on_surveyed_map_hil as surveyed
from test_goto_drive_hil import mcu_model, run  # noqa: F401
from test_narrow_aisle_hil import place as aisle_place
from test_pallet_go_map_hil import BACK_M, _met, on, seen_from, struck
from test_pallet_put_hil import DOWN, TOUCH, TOUCH_A, UP
from test_pallet_round_hil import BEND, DROPS, Forks, past_edge_m, round_

from forklift_core.plant.put_down import UNDER_BLADES_M

R = math.radians
DEPTH, WIDTH = 0.295, 0.455  # the bundled pallet's
LONG, DOOR, TRAILER, COLUMN = 5.5 * 0.521, 4.0, 2.6 * 0.521, 0.26  # the trailer: inside, its door's x, its width, its columns off the middle
BOARD = (0.5, 1.0)  # a station: deep as the truck comes to it, and wide
LIP = 0.05  # the pallet's front behind the station's edge


def hall(x0, x1, y0, y1):
    t = 0.4
    return [(x0, x1, y1, y1 + t), (x0, x1, y0 - t, y0), (x1, x1 + t, y0, y1), (x0 - t, x0, y0, y1)]


def line(*points, step=0.3):
    """The rear axle's places, a scan each, along the way driven by hand for the map."""
    out = []
    for a, b in zip(points, points[1:], strict=False):
        n, w = max(1, int(math.dist(a, b) / step)), math.atan2(b[1] - a[1], b[0] - a[0])
        out += [(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n, w) for k in range(n)]
    return out


def aisle(rng, _):
    walls, blocks, zone, a, b, w = aisle_place(0.521, "block")
    beside = [on(a, (rng.uniform(-0.02, 0.02), side * (WIDTH + rng.uniform(0.05, 0.10)), R(rng.uniform(-2, 2)))) for side in (-1, 1)]
    more = ("--aisle=1.98",)
    return {"walls": walls, "blocks": blocks, "bounds": (walls[3][1], walls[2][0], walls[1][3], walls[0][2]), "zone": zone, "pallets": [a, *beside],
            "legs": [(0, a, b, more), (0, b, a, more)], "way": line((-1.0, 0.0), (8.0, 0.0)), "keep": [(-1.9, 8.5, -w / 2, walls[0][2])]}


def stations(rng, high):
    a, b = (3.0, 0.9, 0.0), (4.6, -1.7, R(-90.0))
    boards = [[*on(f, (BOARD[0] / 2 - LIP, 0.0, 0.0)), *BOARD, h] for f, h in zip((a, b), high)]
    # the forks lowered onto the second station; its ends are free
    return {"walls": hall(-3.0, 8.5, -4.5, 3.5), "blocks": [], "bounds": (-3.0, 8.5, -4.5, 3.5), "pallets": [a], "legs": [(0, a, b, ())], "boards": boards,
            "way": line((-1.5, 0.0), (1.6, 0.9), (4.6, 0.6), (6.5, 0.0)), "keep": [(-1.7, 6.6, -2.6, 2.3)]}


def row(rng, _):
    gap = rng.uniform(0.08, 0.14)
    pallets = [on((3.0, 1.0, 0.0), (k * (DEPTH + gap), rng.uniform(-0.02, 0.02), R(rng.uniform(-2, 2)))) for k in range(3)]
    goes = [(4.4 - k * (DEPTH + 0.15), -1.4, 0.0) for k in range(3)]
    return {"walls": hall(-3.0, 8.0, -3.4, 3.2), "blocks": [], "bounds": (-3.0, 8.0, -3.4, 3.2), "pallets": pallets,
            "legs": [(k, pallets[k], goes[k], ()) for k in range(3)], "way": line((-1.5, 0.0), (1.5, 0.0), (6.5, -0.2)), "keep": [(-2.2, 5.4, -2.3, 2.0)]}


def scattered(rng, _):
    while True:  # the nearest first: none is come to past one that still stands before it
        pallets = sorted((rng.uniform(2.6, 4.4), rng.uniform(0.0, 2.3), R(rng.uniform(-10, 10))) for _ in range(3))
        apart = [(abs(p[0] - q[0]), abs(p[1] - q[1])) for i, p in enumerate(pallets) for q in pallets[:i]]
        if all(x > DEPTH + 0.15 or y > WIDTH + 0.15 for x, y in apart):
            break
    goes = [(4.6, -1.0 - 0.65 * k, 0.0) for k in (2, 1, 0)]
    return {"walls": hall(-3.0, 8.0, -3.6, 3.6), "blocks": [], "bounds": (-3.0, 8.0, -3.6, 3.6), "pallets": pallets,
            "legs": [(k, pallets[k], goes[k], ()) for k in range(3)], "way": line((-1.5, 0.0), (1.5, 0.0), (6.5, -0.2)), "keep": [(-2.2, 5.6, -3.1, 3.1)]}


def trailer(rng, way):
    half, t, end = TRAILER / 2, 0.1, DOOR + LONG
    blocks = [(DOOR, end + t, half, half + t), (DOOR, end + t, -half - t, -half), (end, end + t, -half, half)]
    inside = [[(end - 0.30 - DEPTH - k * (DEPTH + 0.10), side * COLUMN, 0.0) for side in (1, -1)] for k in range(3)]  # the innermost first
    floor = [(2.0, -1.4, R(-90.0)), (1.3, -1.4, R(-90.0))]
    beside = lambda q: (f"{half - q[1]:.3f}", f"{half + q[1]:.3f}")  # noqa: E731
    wobbly = lambda q: on(q, (rng.uniform(-0.01, 0.01), rng.uniform(-0.01, 0.01), R(rng.uniform(-1, 1))))  # noqa: E731
    still = [wobbly(q) for k in (0, 1) for q in inside[k]]
    if way == "out":
        mine = [wobbly(q) for q in inside[2]]
        legs = [(k, mine[k], floor[k], ("--beside", *beside(inside[2][k]))) for k in (0, 1)]
    else:
        mine = floor
        legs = [(k, mine[k], inside[2][k], ("--drop-beside", *beside(inside[2][k]))) for k in (0, 1)]
    return {"walls": hall(-3.0, 8.0, -2.8, 2.8), "blocks": blocks, "bounds": (-3.0, 8.0, -2.8, 2.8), "pallets": [*mine, *still], "legs": legs,
            "way": line((-1.5, 0.0), (1.5, 0.0), (5.2, 0.0)), "keep": [(-2.2, 7.1, -2.5, 1.3)]}


CASES = {"aisle": (aisle, None), "row": (row, None), "scattered": (scattered, None), "trailer-out": (trailer, "out"), "trailer-in": (trailer, "in"),
         **{f"stations-{cm}": (stations, (cm / 100.0,) * 2) for cm in (10, 18, 19.5)}, "stations-10-22": (stations, (0.10, 0.22))}


def moved_since(rng, s):
    """(what stands there now besides, what the map has that went), as large and as near the walls as the truck's own looks met."""
    left, right, low, top = s["bounds"]

    def thing(w, d, off):
        side, along = rng.randrange(4), rng.random()
        a, b = left + along * (right - left - w), low + along * (top - low - w)
        return [(a, a + w, low + off, low + off + d), (a, a + w, top - off - d, top - off), (left + off, left + off + d, b, b + w), (right - off - d, right - off, b, b + w)][side]

    def one(size):
        for _ in range(200):
            q = thing(*size())
            if all(q[1] < k[0] or q[0] > k[1] or q[3] < k[2] or q[2] > k[3] for k in [*s["keep"], *s["blocks"]]):
                return [q]
        return []
    came = lambda: (min(1.2, max(0.12, rng.lognormvariate(math.log(0.3), 0.9))), rng.uniform(0.1, 0.45), min(1.6, rng.lognormvariate(math.log(0.12), 1.2)))  # noqa: E731
    return [q for _ in range(rng.randrange(4, 10)) for q in one(came)], [q for _ in range(rng.randrange(3)) for q in one(lambda: (0.6, 0.5, 0.1))]


def load_struck(path, faces, other, shape):
    """The first s the carried pallet meets ``other`` (face); ``faces``: the camera's, None while it is carried."""
    for (_, was), (up, none), (down, _) in zip(faces, faces[1:], faces[2:], strict=False):
        part = [(t, q) for t, q in path if up <= t < down]
        if none is not None or was is None or not part:
            continue
        rel = seen_from(part[0][1], was)
        own = np.array([seen_from(other, on(q, rel)) for _, q in part], float)
        half = shape.width / 2
        hit = _met(own, (0.0, shape.depth, -half, half), (0.0, shape.depth, -half, half))
        if hit.any():
            return round(part[int(np.argmax(hit))][0], 2)
    return None


@pytest.mark.slow
@pytest.mark.parametrize("seed", range(401, 425))
@pytest.mark.parametrize("name", CASES)
def test_a_scenario(run, tmp_path, monkeypatch, name, seed):  # noqa: F811
    rng = random.Random(f"{name} {seed}")
    make, of = CASES[name]
    s = make(rng, of)
    left, right, low, top = s["bounds"]
    bent = surveyed.BENT * (-1) ** seed
    for k, v in {"LEFT_RIGHT": (left, right), "LOW": low, "TOP": top}.items():
        monkeypatch.setattr(mixed, k, v)
    came, gone = moved_since(rng, s)
    room = surveyed.Room(left - 0.04, right + 0.04, low - 0.04, top + 0.04, boxes=[surveyed._cut(b) for b in [*s["blocks"], *gone]])
    grid, x0, y0 = surveyed.counted(room, s["way"], seed, bent)
    (tmp_path / "logs").mkdir(exist_ok=True)
    np.savez_compressed(tmp_path / "logs" / "map.npz", grid=grid, x0=x0, y0=y0)
    monkeypatch.setattr(hil, "write_bundle", surveyed.bundle_of(grid, x0, y0))
    monkeypatch.setattr(hil.bscan_t, "WALLS", s["walls"])

    def on_map(q):
        return (*surveyed._bent(q[0], q[1], bent), q[2] + bent * q[0])

    def asked(q):  # as a person marks it on the map
        x, y, w = on(on_map(q), (rng.uniform(-0.03, 0.03), rng.uniform(-0.03, 0.03), R(rng.uniform(-3, 3))))
        return [str(round(v, 4)) for v in (x, y, math.degrees(w))]

    legs, calls, lie = s["legs"], [], dict(enumerate(s["pallets"]))
    for who, face, goes, more in legs:
        others = [f"--other={','.join(asked(f))}" for k, f in lie.items() if k != who]
        lie[who] = goes
        calls.append(("start", *others, "--ready", "--pallet", *asked(face), "--drop", *(str(round(v, 4)) for v in (*on_map(goes)[:2], math.degrees(on_map(goes)[2]))), *more))
    boards = s.get("boards", [])
    platforms = [{"id": f"p{k}", "pose": list(on_map(b[:3])), "depth_m": b[3], "width_m": b[4], "surface_m": b[5], "measured": True} for k, b in enumerate(boards)]
    stands, others, rounds, there = dict(enumerate(s["pallets"])), [], {}, tmp_path / "under_the_forks"

    def watch(kit):
        now, cam = None, kit.cam
        while True:
            over = kit.p.poll() is not None
            try:
                state = json.loads((kit.looks / "round.json").read_text())
                key = json.dumps([state["pallet"], state["drop"]])
                if key not in rounds and len(rounds) < len(legs):  # the next round began: what it goes to, and what stands about
                    who = legs[len(rounds)][0]
                    if now is not None and cam.faces[-1][1] is not None:
                        stands[now] = cam.faces[-1][1]
                    if now != who:
                        cam.place(stands[who])
                    now, cam.others = who, [f for k, f in stands.items() if k != who]
                    others.append((time.monotonic(), cam.others))
                rounds[key] = state
            except (OSError, ValueError, KeyError):
                pass
            tip = on(kit.truth.now(), (cam.shape.axle_tip, 0.0, 0.0))
            if boards:
                cam.platform = min(boards, key=lambda b: math.dist(b[:2], tip[:2]))
                u, v, _ = seen_from(cam.platform[:3], tip)
                here = abs(u) <= BOARD[0] / 2 and abs(v) <= BOARD[1] / 2
                if here != there.exists():
                    there.touch() if here else there.unlink()
            if over:
                return
            time.sleep(0.02)

    def forks(record):
        f = Forks(record)
        f.platform_m = boards[0][5]
        return f

    lift = {} if not boards else {"forks": forks, "lift": ("--lift-wired-reverse", "1", "--lift-open", f"{UP:.6f}:{DOWN:.6f}:0:{TOUCH_A}:320", *TOUCH,
                                                          "--lift-platform", f"{boards[0][5] - UNDER_BLADES_M:.4f}:{there}")}
    first = legs[0]
    gx, gy, gw = on(first[1], (-BACK_M, 0.0, 0.0))
    monkeypatch.setitem(DROPS, name, (*first[2][:2], math.degrees(first[2][2])))
    things = [*s["blocks"], *came]
    print("COMPANY_ROOM", name, seed, "came", len(came), "gone", len(gone), "unknown", round(float((grid[12:-12, 12:-12] < 0).mean()), 3), flush=True)
    a, cam, ev = round_(run, tmp_path, ((gx, gy, math.degrees(gw)), (0.0, 0.0, 0.0), rng.uniform(-0.5, 0.5) * BEND, None, name), calls=tuple(calls), then=watch, seed=seed,
                        zone=s.get("zone", [left - 0.6, right + 0.6, low - 0.6, top + 0.6]), room=things, kept_blocks=things, platforms=platforms, time_s=5000.0, through=False, **lift)
    time.sleep(0.2)
    lain = [face for (_, was), (_, face) in zip(cam.faces, cam.faces[1:], strict=False) if was is None and face is not None]
    hit = []
    for (t0, faces), (t1, _) in zip(others, [*others[1:], (math.inf, None)], strict=True):
        part = [(t, q) for t, q in a["truth_path"] if t0 <= t < t1]
        for face in faces:
            got = struck(part, [(t0, face)], cam.shape)
            load = load_struck(part, [(max(t, t0), f) if t < t0 else (t, f) for t, f in cam.faces if t < t1], face, cam.shape)
            hit += [[round(got[0] - t0, 1), got[2], [round(v, 2) for v in face]]] if got else []
            hit += [[round(load - t0, 1), "load", [round(v, 2) for v in face]]] if load else []
    told = []
    for k, state in enumerate(rounds.values()):
        put = seen_from(legs[k][2], lain[k]) if k < len(lain) else None
        told.append({"done": state["done"][-1:], "s": round(sum(t["s"] for t in state["tries"])), "tries": [(t["stage"], round(t["s"]), t["code"]) for t in state["tries"]],
                     "put_cm": None if put is None else [round(100 * put[0], 1), round(100 * put[1], 1), round(math.degrees(put[2]), 1)],
                     "past_edge_cm": None if put is None or not boards else round(100 * past_edge_m(boards[1], lain[k], cam.shape), 1)})
    print("COMPANY", json.dumps({"case": name, "seed": seed, "asked": len(legs), "rounds": told, "touched": ev["touched"], "others_touched": hit, "why": ev["why"]}, ensure_ascii=False, default=str), flush=True)
    assert ev["touched"] is None and not hit, (ev["touched"], hit)
    assert a["page"]["code"] == 0 and len(told) == len(legs) == len(lain) and all(t["done"] == ["home"] for t in told), told
    for t in told:
        assert max(abs(v) for v in t["put_cm"][:2]) < 15.0 and (t["past_edge_cm"] is None or t["past_edge_cm"] <= 5.0), t


@pytest.mark.parametrize("name", CASES)
def test_a_scenarios_pallets_stand_free_and_nothing_came_into_the_way(name):
    for seed in range(401, 425):
        rng = random.Random(f"{name} {seed}")
        make, of = CASES[name]
        s = make(rng, of)
        came, _ = moved_since(rng, s)
        assert came
        for i, p in enumerate(s["pallets"]):
            for q in [*s["pallets"][:i]]:
                assert not _met(np.array([seen_from(q, p)]), (0.0, DEPTH, -WIDTH / 2, WIDTH / 2), (0.0, DEPTH, -WIDTH / 2, WIDTH / 2)).any(), (seed, p, q)
