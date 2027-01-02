"""docs/plans/2026-12-29-truck-errors-hil.md: the assignment's cases and what a room does to them, on the operating HIL run with the
truck's own errors (truck_errors.py) and its LiDAR in a room (truck_scene.py). Where a scene's distances come from no record they are
chosen: the four cases, a wall 30 cm off, a pallet 10-20 cm and 10 degrees off its place on the map, one pushed 3 cm after the look, a
person before the truck, the operator's page gone for 40 s, one pallet there and back and there again. Each run prints SCENARIO.

FK_SEEDS (how many), FK_SEED0 (the first), FK_OFF and FK_GYRO as test_truck_night_hil.py's."""

import json
import math
import os
import random
import threading
import time
from pathlib import Path

import pytest

pytest.importorskip("websockets")

import truck_errors as te  # noqa: E402
import truck_scene as ts  # noqa: E402
from forklift_core.live.real_loop import GO_STOPS  # noqa: E402
from relook_hil import DEPTH, looks_of, relooking  # noqa: E402
from test_narrow_aisle_hil import CASES  # noqa: E402
from test_operating_aisle_hil import scene as laid  # noqa: E402
from test_real_run_hil import mcu_model  # noqa: E402,F401
from test_truck_night_hil import DECK, GYRO, LIDAR_DEG, SEEDS, WHEELS  # noqa: E402

R, WIDE = math.radians, 0.455
ROOM = (-3.0, 12.5, -5.0, 5.0)
FAR = 3.2  # the rear axle to the entry face at the start, but for the cases too near


def stood(face_m=FAR, left=0.0, deg=0.0):
    return face_m + DEPTH / 2 * math.cos(R(deg)), left + DEPTH / 2 * math.sin(R(deg)), R(deg)


def scene(face_m=FAR, left=0.0, deg=0.0, *, drop=(6.6, 0.5, 0.0), off=(0.0, 0.0, 0.0), **more) -> dict:
    """``off``: its place on the map (m along the map's x, y, degrees) less where it stands."""
    return {"pallet": stood(face_m, left, deg), "drop": (drop[0], drop[1], R(drop[2])), "off": (off[0], off[1], R(off[2])), **more}


def aisle(width_m: float) -> dict:
    """The company's aisle at the truck's scale but ``width_m`` wide, out of one bay and into the next. The operating mode backs to where
    its camera reads the pallet and needs 2.2 m; the page sends a narrower one to the round tool (2026-12-27-scaled-aisle-trailer.md)."""
    d = laid(CASES.setdefault(f"block-{width_m:.2f}", (0.521, "block", 0.0, 86, width_m)) and f"block-{width_m:.2f}")
    return {"pallet": tuple(d["check_pallet_pose"]), "drop": tuple(d["destination"]["pose"]), "off": (0.0, 0.0, 0.0), "narrow": True,
            "room": tuple(q + e for q, e in zip(d["bounds"], (-0.05, 0.05, -0.05, 0.05))),  # its bounds are 5 cm within its walls
             "boxes": d["hil"]["obstacles"]}


def several(kind, seed) -> dict:
    """The company's pallets by more than one job, one after the other (test_company_scenarios_hil.py's): ``row`` of three, one behind the other, each to
    the other lane; three ``scattered`` up to 10 deg askew, side by side into the other zone; out of the ``aisle``'s bay from between two others and
    back. The camera's picture has none of the others, the LiDAR neither; the run has them as put down there before."""
    from test_pallet_go_map_hil import on  # noqa: PLC0415

    rng, middle = random.Random(f"{kind} {seed}"), lambda f: on(f, (DEPTH / 2, 0.0, 0.0))
    if kind == "aisle":
        s = aisle(2.6)  # 1.98 m of theirs is the round tool's; one of 2.35 m this way in does not always end in 25 min
        a, b = s["pallet"], s["drop"]
        beside = [on(a, (rng.uniform(-0.02, 0.02), side * (WIDE + rng.uniform(0.05, 0.10)), R(rng.uniform(-2, 2)))) for side in (-1, 1)]
        return {**s, "pallets": [a, *beside], "legs": [(0, b), (0, a)]}
    if kind == "row":
        faces = [on((3.2, 1.0, 0.0), (k * (DEPTH + rng.uniform(0.08, 0.14)), rng.uniform(-0.02, 0.02), R(rng.uniform(-2, 2)))) for k in range(3)]
        goes = [(5.0 - k * (DEPTH + 0.15), -1.4, 0.0) for k in range(3)]
    else:
        while True:
            faces = sorted((rng.uniform(3.0, 4.8), rng.uniform(0.0, 2.3), R(rng.uniform(-10, 10))) for _ in range(3))
            if all(abs(p[0] - q[0]) > DEPTH + 0.15 or abs(p[1] - q[1]) > WIDE + 0.15 for i, p in enumerate(faces) for q in faces[:i]):
                break
        goes = [(5.0, -1.0 - 0.65 * k, 0.0) for k in (2, 1, 0)]
    faces = [middle(f) for f in faces]
    return {"pallet": faces[0], "drop": middle(goes[0]), "off": (0.0, 0.0, 0.0), "pallets": faces, "legs": [(k, middle(goes[k])) for k in range(3)]}


def others_met(truth, since, load, others, tmp) -> list:
    """Where the truck, a blade or what it carries came to another pallet ([x, y, rad] of its middle): [s after ``since`` (ns), what, which]."""
    import test_pallet_go_map_hil as gm  # noqa: PLC0415
    from test_company_scenarios_hil import load_struck  # noqa: PLC0415

    shape = gm.Eye(Path(tmp), None, (0.0, 0.0, 0.0), drawn=False).shape
    path, got = [(ns / 1e9, p) for ns, p in zip(truth.ns, truth.poses) if ns > since], []
    face = lambda m: gm.on(m, (-shape.depth / 2, 0.0, 0.0))  # noqa: E731
    for m in others:
        hit = gm.struck(path, [(since / 1e9, face(m))], shape)
        if hit:
            got.append([round(hit[0] - since / 1e9, 1), hit[2], [round(v, 2) for v in m]])
        if load is not None:
            up, down, rel = load[0] / 1e9, load[1] / 1e9, load[2]
            part = [(t, p) for t, p in path if up <= t < down]
            took = face(te.comp(part[0][1], rel)) if part else None
            hit = part and load_struck(path, [(path[0][0], took), (up, None), (down, took)], face(m), shape)
            if hit:
                got.append([round(hit - since / 1e9, 1), "load", [round(v, 2) for v in m]])
    return got


SEVERAL = ("op-aisle", "op-row", "op-scattered")
NEAR = ts.TIPS + 0.20  # the fork tips 20 cm before the face
SCENES = {
    "a_straight": scene(),
    "b_left": scene(left=0.8), "b_right": scene(left=-0.8),
    "b_left_turned_15": scene(left=0.8, deg=15.0), "b_right_turned_30": scene(left=-0.8, deg=-30.0), "b_left_turned_30": scene(left=0.8, deg=30.0),
    # as far as C takes one since #1326; in the last its front is covered in the first two near looks and read 38 deg wrong
    "b_left_turned_40": scene(left=0.8, deg=40.0), "b_right_turned_40": scene(left=-0.8, deg=-40.0),
    "turned_40_front_covered": scene(left=0.8, deg=40.0, foot=2, foot_deg=-38.0),
    "b_left_turned_back_20": scene(left=0.6, deg=-20.0),
    "c_near": scene(NEAR),
    "d_near_box_behind": scene(NEAR, boxes=[[ts.TAIL - 0.75 - 0.25, 0.0, 0.25, 0.4, 0.0]]),
    "drop_by_walls": scene(boxes=[[6.6, 0.5 + WIDE / 2 + 0.30 + 0.05, 0.8, 0.05, 0.0], [6.6 + DEPTH / 2 + 0.30 + 0.05, 0.5, 0.05, 0.6, 0.0]]),
    "start_by_a_wall": scene(boxes=[[0.4, ts.HALF + 0.30 + 0.05, 1.2, 0.05, 0.0]]),
    "off_10_turned": scene(off=(0.07, -0.07, 10.0)), "off_15_turned_back": scene(off=(-0.1, 0.11, -10.0)), "off_20": scene(off=(0.0, 0.2, 0.0)),
    # moved by hand after it was picked on the map, the pick left as it was
    "turned_15_not_told": scene(deg=15.0, off=(0.0, 0.0, -15.0)), "aside_20_not_told": scene(left=0.2, off=(0.0, -0.2, 0.0)),
    "pushed_after_the_look": scene(pushed=(1, 0.02, 0.02, 3.0)),
    "foot_before_the_pocket": scene(foot=3),  # its openings blocked in the first three near looks
    "person_on_the_way": scene(people=[(0.5, 0.8, 12.0)]), "person_as_it_carries": scene(people=[(4.0, 0.8, 12.0)]),
    # two minutes: the truck goes round them, or waits and goes on by itself (2026-12-29)
    "person_who_stays": scene(people=[(0.5, 0.8, 120.0)]), "person_who_stays_as_it_carries": scene(people=[(4.0, 0.8, 120.0)]),
    # stood there after the map was made, and stays
    "chair_on_the_way": scene(6.0, drop=(9.0, 0.5, 0.0), put=[[2.0, 0.3, 0.2, 0.2, 0.0]]), "chair_as_it_carries": scene(put=[[5.4, 0.3, 0.2, 0.2, 0.0]]),
    # taken away so long after the page said so, by someone who then stands before the truck for 12 s (lead 2026-12-29)
    "chair_taken_away": scene(6.0, drop=(9.0, 0.5, 0.0), put=[[4.2, 0.1, 0.2, 0.2, 0.0]], cleared=(20.0, 0.8, 12.0)),
    "chair_taken_away_late": scene(6.0, drop=(9.0, 0.5, 0.0), put=[[4.2, 0.1, 0.2, 0.2, 0.0]], cleared=(200.0, 0.8, 12.0)),
    # the only pallet, moved by hand since an earlier run put it down: 25 cm from there (the truck, 2026-12-29); and one on the way
    "remembered_25_beside": scene(remembered=[(0.1, -0.23, 0.0)]), "remembered_on_the_way": scene(remembered=[(-1.2, 0.1, 0.0)]),
    "page_away_as_it_carries": scene(page_away_s=40.0), "there_and_back_and_there": scene(jobs=3),
    # the LiDAR says nothing for so long and starts anew: (the stage, s into it, s away)
    "lidar_away_2_as_it_carries": scene(lidar_away=("transport", 2.0, 2.0)), "lidar_away_20_as_it_carries": scene(lidar_away=("transport", 2.0, 20.0)),
    "lidar_away_20_on_the_way": scene(lidar_away=("approach", 3.0, 20.0)), "lidar_away_20_as_it_goes_in": scene(lidar_away=("insert", 1.0, 20.0)),
    "lidar_away_20_as_it_backs_out": scene(lidar_away=("withdraw", 0.5, 20.0)),
    "aisle_3.50": aisle(3.5), "aisle_2.60": aisle(2.6), "aisle_2.50": aisle(2.5), "aisle_2.45": aisle(2.45),
    "aisle_2.40": aisle(2.4), "aisle_2.35": aisle(2.35), "aisle_2.30": aisle(2.3),
}


def page_away(r, seconds: float) -> None:
    """The operator's page says nothing from the carry on for so long, then takes the lease again, as the page does by itself."""
    c, end = r.c, time.monotonic() + 1200
    while time.monotonic() < end and ((c.status or {}).get("mission") or {}).get("phase") != "transport":
        time.sleep(0.1)
    time.sleep(2.0)
    c.lease = None
    time.sleep(seconds)
    while time.monotonic() < end:
        got = c.ask("lease_request")
        if got["t"] == "ack":
            c.lease = got["lease_id"]
            return
        time.sleep(1.0)


def lidar_away(r, phase: str, after_s: float, seconds: float) -> None:
    c, end = r.c, time.monotonic() + 1200
    while time.monotonic() < end and (((c.status or {}).get("mission") or {}).get("phase") != phase or c.status["permit"]["state"] != "DRIVING"):
        time.sleep(0.05)
    time.sleep(after_s)
    r.run.scan.cut()
    r.cut = {"asked": phase, "in": c.status["mission"]["phase"], "s": seconds}
    time.sleep(seconds)
    r.run.scan.back()


def drop_pressed(r, told: list, stop) -> None:
    """The page's card with the nearest place that works, pressed once five seconds after it came up (docs/plans/2026-12-29-drop-place-moves.md)."""
    c = r.c
    while not stop.wait(0.2):
        offer = ((c.status or {}).get("live_search") or {}).get("drop")
        if not (offer and offer.get("pose")):
            continue
        told.append({"wall_m": offer.get("wall_m"), "move": offer["move"], "after_s": c.status["live_search"].get("since_s")})
        time.sleep(5.0)
        p = c.status["placement"]["drop"]
        got = c.ask("place", item="drop", id=p["id"], support=p.get("support"), pose=offer["pose"])
        told[-1]["answer"] = got.get("reason") or got["t"]
        time.sleep(5.0)


HALF_IN_MM = 147.5  # the tips past the load's middle: less would not lift it


def mm(q) -> float | None:
    return None if q is None else round(1000 * q, 1)


def judged(r, s, since_ns=0) -> dict:
    """How the forks really went in and where the pallet really came to stand, from the model's own way after ``since_ns``.
    ``fork_room_mm``: the least room a blade had to the pallet's legs on the way in, every time it went in, and out again after it was put
    down; under 0 it went into one. ``in_mm``: how far the tips were in at the lift."""
    truth, ticks = r.run.scan.world.truth, [t for t in r.rows("tick") if t["ns"] > since_ns]
    first = {k: next((t["ns"] for t in ticks if t.get("phase") == k), None) for k in ("lift", "lower")}
    held = [q for q in r.rows("held_heading") if q["ns"] > since_ns]  # whose heading the last of the way there went by
    by = {"gyro_s": round(sum(q["gyro_s"] for q in held), 1), "wheels_s": round(sum(q["wheels_s"] for q in held), 1)}
    if first["lift"] is None:
        return by
    pallet = s["pallet"] if not s.get("pushed") else te.comp(s["pallet"], (*s["pushed"][1:3], R(s["pushed"][3])))
    rel = te.comp(te.inv(truth.at(first["lift"])), pallet)
    way = [(ns, p) for ns, p in zip(truth.ns, truth.poses) if ns > since_ns]
    room, deep = ts.in_pockets(pallet, [p for ns, p in way if ns <= first["lift"]])
    out = {**by, "aside_mm": round(1000 * rel[1], 1), "turned_deg": round(math.degrees(rel[2]), 2), "fork_room_mm": mm(room), "in_mm": mm(deep),
           "load": (first["lift"], first["lower"] or time.monotonic_ns(), rel, DEPTH / 2, WIDE / 2)}
    if first["lower"] is not None:
        out["at"] = te.comp(truth.at(first["lower"]), rel)
        off = te.comp(te.inv(s["drop"]), out["at"])
        out_room = ts.in_pockets(out["at"], [p for ns, p in way if ns >= first["lower"]])[0]
        out["fork_room_mm"], out["out_room_mm"] = min((mm(q) for q in (room, out_room) if q is not None), default=None), mm(out_room)
        out["put_off"] = [round(1000 * off[0]), round(1000 * off[1]), round(math.degrees(off[2]), 1)]
    return out


def taken_away(r, after_s, ahead, stays, got):
    """What stands in the way is taken away ``after_s`` after the page says it does; ``got``: what the page said, and when."""
    s = r.c.wait(lambda q: (q.get("prepare_wait") or {}).get("no_way"), 600)
    w = s["prepare_wait"]
    got.append({"said_after_s": round(w["since_s"], 1), "status": w["no_way"]["status"], "at": w["no_way"]["at"]})
    time.sleep(after_s)
    r.run.scan.world.taken_away(ahead, stays)
    since, truth = time.monotonic(), r.run.scan.world.truth
    from_ = truth.poses[-1][:2]
    while math.dist(truth.poses[-1][:2], from_) < 0.05:  # really on its way, however long it draws one
        time.sleep(0.1)
    got[0]["runs_after_s"] = round(time.monotonic() - since, 1)


@pytest.mark.slow
@pytest.mark.parametrize("seed", SEEDS)
@pytest.mark.parametrize("name", [*SCENES, *SEVERAL])
def test_a_scene(mcu_model, tmp_path, monkeypatch, name, seed):  # noqa: F811
    s, off = several(name.removeprefix("op-"), seed) if name in SEVERAL else SCENES[name], set(os.environ.get("FK_OFF", "whole").split(","))
    if "pallets" in s:  # the kinds' file has the team's one: with one on the site, those put down before are taken to be gone
        monkeypatch.setenv("FK_ON_SITE", str(len(s["pallets"])))  # the run is a process of its own
    room_ = s.get("room", ROOM)
    slam = None if off & {"slam", "all"} else {"lidar_yaw_deg": 0.0 if "lidar" in off else LIDAR_DEG, "noise": "noise" not in off,
                                              "late": "late" not in off, "wheels": "wheels" not in off}
    truck = {"seed": seed, "slam": slam, "looks": looks_of(off),
             "pushed": s.get("pushed"), "pallet_file": str(tmp_path / "pallet_now.json"), "scene": {"room": room_, "boxes": s.get("boxes", ()), "people": s.get("people", ()), "put": s.get("put", ())}}
    with relooking(mcu_model, tmp_path, linked=True, whole=True, duration_s=1800, pallet=s["pallet"], bounds=room_, narrow=s.get("narrow", False), foot_looks=s.get("foot", 0), foot_turned_deg=s.get("foot_deg", 0.0), scan_ranges="nr1",
                   remembered=s["pallets"][1:] if "legs" in s else [te.comp(s["pallet"], q) for q in s.get("remembered", ())], placed=(0.0, 0.0, 0.0), truck=truck, wheels=WHEELS, gyro=GYRO, deck=DECK) as r:
        r.truck, r.picked = truck, [a + b for a, b in zip(s["pallet"], s["off"])]
        if s.get("page_away_s"):
            threading.Thread(target=page_away, args=(r, s["page_away_s"]), daemon=True).start()
        cleared = []
        if s.get("cleared"):
            threading.Thread(target=taken_away, args=(r, *s["cleared"], cleared), daemon=True).start()
        if s.get("lidar_away"):
            threading.Thread(target=lidar_away, args=(r, *s["lidar_away"]), daemon=True).start()
        ends, home, told, stop, lie, met = [], list(r.picked), [], threading.Event(), dict(enumerate(s.get("pallets", ()))), []
        threading.Thread(target=drop_pressed, args=(r, told, stop), daemon=True).start()
        jobs = len(s.get("legs", ())) or s.get("jobs", 1)
        for k in range(jobs):
            end, took, since, seen, before = {"reason": "not_ended"}, None, time.monotonic_ns(), len(r.reads()), len(told)
            try:
                end, took = r.one_press(1500, drop=list(s["drop"]), person_s=5.0, went_on=(*GO_STOPS, "blade_way_blocked", "insert_aside"), again=k > 0)
            finally:
                moved = [t["move"] for t in told[before:] if t.get("answer") == "ack"]
                put = (s["drop"][0] + sum(m[0] for m in moved), s["drop"][1] + sum(m[1] for m in moved), s["drop"][2])
                how = judged(r, {**s, "drop": put}, since)
                load = how.pop("load", None)
                room = r.run.scan.world.room_left(since, load)
                at = how.pop("at", None)
                if "legs" in s:
                    met += others_met(r.run.scan.world.truth, since, load, [p for j, p in lie.items() if j != s["legs"][k][0]], tmp_path)
                    lie[s["legs"][k][0]] = at
                row = json.dumps({"scene": name, "seed": seed, "job": k, "reason": end["reason"], "took_s": None if took is None else round(took, 1),
                                              "called_for": getattr(r, "called_for", []), "looks": len(r.reads()) - seen, **({"drop_told": told[before:]} if told[before:] else {}), **({"cleared": cleared} if cleared else {}),
                                              **({"cut": {**r.cut, "waits": sum(q["kind"] == "waits_for_scans" for q in r.rows("warning"))}} if hasattr(r, "cut") else {}),
                                              **room, **how, **({"met": met} if "legs" in s else {}),
                                              "new_things": [[q["what"], q["after_s"], *q["at"]] for q in r.rows("new_thing")],
                                              "asides": [q["goes_back"] for q in r.rows("insert_aside") if q["ns"] > since]})
                print("SCENARIO", row)
                with open(tmp_path / "scenario.jsonl", "a") as f:  # a passed test's print is not kept
                    f.write(row + "\n")
            ends.append((end["reason"], room, how.get("fork_room_mm"), how.get("in_mm"), getattr(r, "called_for", [])))
            if "legs" in s and (at is None or end["reason"] != "complete"):
                break
            if "legs" in s and k + 1 < jobs:
                who, to = s["legs"][k + 1]
                (tmp_path / "pallet_now.json").write_text(json.dumps(lie[who]))
                r.picked = list(lie[who]) if who != s["legs"][k][0] else list(r.c.status["placement"]["put_down"][-1]["pose"])
                s = {**s, "pallet": lie[who], "drop": to}
                r.c.wait(lambda q: q["permit"]["start_rearms"], 30)
            elif k + 1 < jobs:  # picked where it was told to have been put down, and brought back where it was
                (tmp_path / "pallet_now.json").write_text(json.dumps(at))
                r.picked, back = list(r.c.status["placement"]["put_down"][-1]["pose"]), r.picked if k else home
                s = {**s, "pallet": at, "drop": back, "pushed": None}
                r.c.wait(lambda q: q["permit"]["start_rearms"], 30)
        stop.set()
    if s.get("lidar_away"):
        assert r.cut["in"] == r.cut["asked"], r.cut  # it was away in the stage this scene is for
    assert all(q[0] == "complete" for q in ends), ends
    assert not met and len(ends) == jobs, (met, len(ends), jobs)
    assert not s.get("cleared") or cleared and "runs_after_s" in cleared[0], ("nothing stood in the way", cleared)
    room = {"things_m": min(q[1]["things_m"] for q in ends), "people_m": min((q[1]["people_m"] for q in ends if q[1]["people_m"] is not None), default=None)}
    assert room["things_m"] > 0.0 and (room["people_m"] is None or room["people_m"] > 0.0), room
    assert all(q[2] is not None and q[2] > 0.0 and q[3] > HALF_IN_MM for q in ends), [q[2:4] for q in ends]
    assert not any(q[4] for q in ends), ("a person was called", [q[4] for q in ends])  # it went on after, and the row says how that ended
