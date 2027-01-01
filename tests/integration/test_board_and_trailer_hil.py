"""The evening of 2026-12-30 again, one round after the other in one go: the pallet taken from the 3 cm board, put into the narrow trailer
beside it, taken out and put back on the board, twice over. The places are that evening's, turned so that the trailer stands along the map;
each is marked as far off as a person marks it (the evening's own: up to 3 cm and 3 deg). The walls round it are not that room's.

Round after round the truck goes on from where the last one left it: its place on the map, its steering, its lift and the pallet as it really lies."""

import json
import math
import random
import time

import pytest
import test_goto_drive_hil as hil
from test_goto_drive_hil import mcu_model, run  # noqa: F401
from test_pallet_go_map_hil import BACK_M, on, seen_from
from test_pallet_put_hil import DOWN, TOUCH, TOUCH_A, UP
from test_pallet_round_hil import BEND, DROPS, Forks, past_edge_m, round_

from forklift_core.plant.put_down import UNDER_BLADES_M

BOARD_FACE, TRAILER_FACE = (-3.91, 2.11, math.radians(2.5)), (-0.61, -1.585, math.radians(-90.0))  # the pallet's, from where the truck began
HIGH, DEEP, WIDE, LIP = 0.03, 0.94, 0.80, 0.05  # the board; the pallet's front so far behind its edge
DOOR, LONG, T = 0.5, 1.1, 0.1  # the trailer's, before the pallet's face; inside; its walls
ROOM = (-8.5, 4.0, -4.5, 5.0)
WALLS = [(*ROOM[:2], ROOM[3], ROOM[3] + 0.4), (*ROOM[:2], ROOM[2] - 0.4, ROOM[2]), (ROOM[1], ROOM[1] + 0.4, *ROOM[2:]), (ROOM[0] - 0.4, ROOM[0], *ROOM[2:])]
ZONE = [ROOM[0] + 0.05, ROOM[1] - 0.05, ROOM[2] + 0.05, ROOM[3] - 0.05]
LAPS = 2


@pytest.mark.slow
@pytest.mark.parametrize("seed", range(301, 313))
@pytest.mark.parametrize("wide", ["1.15", "1.35"])
def test_from_the_board_into_the_trailer_and_back(run, tmp_path, monkeypatch, wide, seed):  # noqa: F811
    rng, half, there = random.Random(f"{wide} {seed}"), float(wide) / 2, tmp_path / "under_the_forks"
    x, y, _ = TRAILER_FACE
    top, end = y + DOOR, y + DOOR - LONG
    trailer = [(x - half - T, x - half, end - T, top), (x + half, x + half + T, end - T, top), (x - half, x + half, end - T, end)]
    real = [*on(BOARD_FACE, (DEEP / 2 - LIP, 0.0, 0.0)), DEEP, WIDE, HIGH]
    drawn = on(real[:3], (rng.uniform(-0.03, 0.03), rng.uniform(-0.03, 0.03), math.radians(rng.uniform(-2.0, 2.0))))
    platform = {"id": "p1", "pose": list(drawn), "depth_m": DEEP, "width_m": WIDE, "surface_m": HIGH, "measured": True}

    def marked(face):
        return tuple(rng.uniform(-v, v) for v in (0.03, 0.03, 3.0)), face

    def place(off, face):
        px, py, pw = on(face, (*off[:2], math.radians(off[2])))
        return [str(round(v, 4)) for v in (px, py, math.degrees(pw))]

    legs = [(marked(a), marked(b)) for _ in range(LAPS) for a, b in ((BOARD_FACE, TRAILER_FACE), (TRAILER_FACE, BOARD_FACE))]
    calls = []
    for pallet, drop in legs:
        walls = []
        for name, (off, face) in (("--beside", pallet), ("--drop-beside", drop)):
            if face is TRAILER_FACE:  # its left is the map's +x
                walls = [name, f"{half - off[1]:.3f}", f"{half + off[1]:.3f}"]
        calls.append(("start", "--ready", "--pallet", *place(*pallet), "--drop", *place(*drop), *walls))
    rounds = {}

    def watch(kit):
        kit.cam.platform = real
        while kit.p.poll() is None:
            u, v, _ = seen_from(real[:3], on(kit.truth.now(), (kit.cam.shape.axle_tip, 0.0, 0.0)))
            here = abs(u) <= DEEP / 2 and abs(v) <= WIDE / 2
            if here != there.exists():
                there.touch() if here else there.unlink()
            try:
                state = json.loads((kit.looks / "round.json").read_text())
                rounds[json.dumps([state["pallet"], state["drop"]])] = state
            except (OSError, ValueError, KeyError):
                pass
            time.sleep(0.02)
        state = json.loads((kit.looks / "round.json").read_text())
        rounds[json.dumps([state["pallet"], state["drop"]])] = state

    def forks(record):
        f = Forks(record)
        f.platform_m = HIGH
        return f

    (off, _), _ = legs[0]
    gx, gy, gw = on(BOARD_FACE, (-BACK_M, 0.0, 0.0))
    name = f"chain-{wide}-{seed}"
    monkeypatch.setattr(hil.bscan_t, "WALLS", WALLS)
    monkeypatch.setitem(DROPS, name, tuple(float(v) for v in place(*legs[0][1])))
    a, cam, ev = round_(run, tmp_path, ((gx, gy, math.degrees(gw)), off, rng.uniform(-0.5, 0.5) * BEND, None, name), calls=tuple(calls), then=watch, seed=seed,
                        zone=ZONE, room=trailer, kept_blocks=trailer, platforms=[platform], forks=forks, time_s=4000.0,
                        lift=("--lift-wired-reverse", "1", "--lift-open", f"{UP:.6f}:{DOWN:.6f}:0:{TOUCH_A}:320", *TOUCH, "--lift-platform", f"{HIGH - UNDER_BLADES_M:.4f}:{there}"))
    time.sleep(0.2)
    lain = [f for _, f in cam.faces if f is not None][1:]  # where each round put it
    told = []
    for k, state in enumerate(rounds.values()):
        ask = legs[k][1][1] if k < len(legs) else None
        put = seen_from(ask, lain[k]) if k < len(lain) and ask else None
        told.append({"way": "in" if ask is TRAILER_FACE else "back", "done": state["done"], "s": round(sum(t["s"] for t in state["tries"])),
                     "tries": [(t["stage"], round(t["s"]), t["code"]) for t in state["tries"]],
                     "put_cm": None if put is None else [round(100 * put[0], 1), round(100 * put[1], 1), round(math.degrees(put[2]), 1)],
                     "past_edge_cm": None if put is None or ask is TRAILER_FACE else round(100 * past_edge_m(real, lain[k], cam.shape), 1)})
    print("CHAIN", json.dumps({"wide": wide, "seed": seed, "marked": [[[round(v, 3) for v in m[0]] for m in leg] for leg in legs], "rounds": told, "touched": ev["touched"]}, ensure_ascii=False), flush=True)
    assert ev["touched"] is None and a["page"]["code"] == 0, ev
    assert len(told) == len(legs) == len(lain) and all(t["done"][-1] == "home" for t in told), told
    for t in told:
        if t["way"] == "back":
            assert t["past_edge_cm"] <= 5.0, t
        assert max(abs(v) for v in t["put_cm"][:2]) < 12.0, t
