"""TEST ONLY: a run of several jobs in one table (person_two.py): did each go up, down and the truck home, and how far the
world's pallets were from where the person placed them and from where the
console has them. ``complete`` is what it asks; the errors are recorded.

    python judge_two.py WORLD      WORLD/judge_two.json and the same on the screen (WORLD/../steps.tsv: the job's steps)"""

from __future__ import annotations

import json
import math
import sys
from collections import Counter
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

import judge  # noqa: E402
import world  # noqa: E402

PALLET_HALF = (judge.HALF_D, judge.HALF_W)  # the world's pallet along and across its entry
TRUCK = tuple(((front + back) / 2, 0.0, 0.0, (front - back) / 2, half) for back, front, half in (judge.BODY, judge.FORKS))
HOME_M, HOME_DEG = 0.10, 5.0  # a truck this near where it started is home
# the two blades apart: what stands between them is not met
BLADES = tuple(((world.FORK_TIP_M + judge.FORKS[0]) / 2, side * world.FORK_Y[0], 0.0, (world.FORK_TIP_M - judge.FORKS[0]) / 2,
                world.FORK_Y[1]) for side in (1, -1))
OUT_S = 2.0  # past the tips' leaving the face: from here the forks count against the pallet too


def edge(half_x: float, half_y: float) -> np.ndarray:
    xs, ys = (np.linspace(-h, h, max(3, math.ceil(h / 0.01) + 1)) for h in (half_x, half_y))
    return np.array([(x, y) for x in xs for y in (-half_y, half_y)] + [(x, y) for x in (-half_x, half_x) for y in ys])


def _outside(p, pose, half) -> np.ndarray:
    """How far the points (..., 2) are outside the box at ``pose`` (arrays go with the points' first axis)."""
    x, y, yaw = (np.asarray(v, float)[..., None] for v in pose)
    dx, dy = p[..., 0] - x, p[..., 1] - y
    u, v = np.cos(yaw) * dx + np.sin(yaw) * dy, -np.sin(yaw) * dx + np.cos(yaw) * dy
    return np.hypot(np.maximum(np.abs(u) - half[0], 0), np.maximum(np.abs(v) - half[1], 0))


def _at(points, pose) -> np.ndarray:
    x, y, yaw = (np.asarray(v, float)[..., None] for v in pose)
    c, s = np.cos(yaw), np.sin(yaw)
    return np.stack([x + c * points[:, 0] - s * points[:, 1], y + s * points[:, 0] + c * points[:, 1]], axis=-1)


def gap(truth, parts, rects) -> float | None:
    """The smallest distance between the truck's boxes (x, y, yaw, half x, half y from the rear axle) and the standing
    ones (the same on the map), every 2 cm of both outlines over every row; 0: they met."""
    if not len(truth) or not len(rects):
        return None
    moved = np.r_[True, np.any(np.diff(truth[:, 1:4], axis=0) != 0.0, axis=1)]
    rows = truth[moved]
    return round(min(_gap(rows[k:k + 2000], parts, rects) for k in range(0, len(rows), 2000)), 4)


def _gap(rows, parts, rects) -> float:
    best, (tx, ty, tyaw) = math.inf, rows[:, 1:4].T
    for px, py, pyaw, phx, phy in parts:
        c, s = np.cos(tyaw), np.sin(tyaw)
        pose = (tx + c * px - s * py, ty + s * px + c * py, tyaw + pyaw)
        mine = _at(edge(phx, phy), pose)
        for x, y, yaw, hx, hy in rects:
            best = min(best, float(_outside(mine, (np.full(len(rows), x), np.full(len(rows), y), np.full(len(rows), yaw)),
                                            (hx, hy)).min()))
            theirs = np.broadcast_to(_at(edge(hx, hy), (x, y, yaw)), (len(rows), len(edge(hx, hy)), 2))
            best = min(best, float(_outside(theirs, pose, (phx, phy)).min()))
    return best


def stands(truth, events) -> list:
    """What each raised drop's stand came to: the body over the whole run, the forks while they are low enough to meet it,
    the carried pallet while it rides lower than it; and the forks' height over it while they came out of the pallet."""
    out, low = [], truth[:, 7] + world.BLADE_BOTTOM_M if truth.shape[1] > 7 else None
    for x, y, yaw, h, half_d, half_w in world.STANDS:
        rect = [(x, y, yaw, half_d, half_w)]
        row = {"surface_m": h, "body_m": gap(truth, TRUCK[:1], rect), "forks_m": gap(truth[low < h], BLADES, rect)}
        up = None
        for e in events:
            if e["event"] == "lifted" and e["taken"]:
                up = e
            elif e["event"] == "lowered" and up is not None:
                rows = truth[(truth[:, 0] >= up["mono_ns"]) & (truth[:, 0] <= e["mono_ns"])]
                g = gap(rows[rows[:, 7] - world.PLACED_LIFT_M < h - 0.005], [(*up["pallet_in_rear"], *PALLET_HALF)], rect)
                row["load_m"] = min((v for v in (row.get("load_m"), g) if v is not None), default=None)
                up = None
                if e.get("surface_m") == h and _outside(np.array([e["pallet"][:2]]), (x, y, yaw), (half_d, half_w))[0] == 0.0:
                    ends = [o["mono_ns"] for o in events if o["event"] == "forks_out" and o["mono_ns"] > e["mono_ns"]]
                    lifts = truth[(truth[:, 0] > e["mono_ns"] + 5e9) & (truth[:, 0] <= min(ends, default=0)), 7]
                    if len(lifts):
                        row["forks_over_it_m"] = [round(float(v) - h, 4) for v in (lifts.min(), lifts.max())]
        out.append(row)
    return out


STOP_WARNINGS = ("cusp_off_tolerance", "cross_track_off", "mid_leg_stall")


def cusps(job: Path) -> dict:
    """The stops on the way the run recorded, by mission: how far off each stood and what came of it (``replanned``,
    ``went_on``, ``ended``), the replans by stage, and the scans the SLAM bridge sent again (None: it does not say). A
    cusp taken without a stop leaves no row."""
    stops, replans, resent = [], {}, None
    for path in sorted(job.glob("home/hwday/operating/run_*/run.jsonl")):
        with path.open() as f:
            for line in f:
                if not any(f'"{k}"' in line for k in ("cusp_stall", "mission_result", *STOP_WARNINGS)):
                    continue
                try:
                    r = json.loads(line)
                except ValueError:
                    continue
                if r.get("t") == "cusp_stall":
                    stops.append({"mission": None, "phase": r["phase"], "leg": r["leg"], "time_s": round(r["time_s"], 1),
                                  "why": r["reason"], "off_cm": _times(r["position_error_m"], 100.0),
                                  "off_deg": _times(r["yaw_error_rad"], math.degrees(1.0)), "then": None})
                elif r.get("t") == "warning" and r.get("kind") in STOP_WARNINGS:
                    row = next((x for x in reversed(stops) if x["then"] is None
                                and (x["phase"], x["leg"]) == (r["phase"], r["leg"])), None)
                    if row is not None:
                        row.update(mission=r["mission_id"], then="replanned" if r.get("replan_asked") else
                                   "went_on" if r.get("continued") else "ended")
                elif r.get("t") == "mission_result":
                    replans[r["mission_id"]] = dict(Counter(x["phase"] for x in r.get("stop_replans") or []))
    for path in job.glob("home/hwday/operating/run_*/slam/bridge/events.json"):
        n = (json.loads(path.read_text()).get("counts") or {}).get("resent")
        resent = resent if n is None else (resent or 0) + n
    return {"stops": stops, "replans": replans, "resent": resent}


def standing(ev, until_ns) -> dict:
    """The world's pallets by their number, each where it stands (the one on the forks: where it was lifted)."""
    out: dict = {}
    for e in ev:
        if e["mono_ns"] >= until_ns:
            break
        if e["event"] == "world_up":
            out = dict(enumerate(e["pallets"]))
        elif e["event"] in ("put", "turned") or e["event"] == "lowered" and e["carried"]:
            out[e["id"]] = e["pallet"]
    return out


def _off(a, b) -> dict:
    """How far ``a`` is from ``b`` (x, y, rad): cm and deg."""
    return {"cm": round(100 * math.hypot(a[0] - b[0], a[1] - b[1]), 1), "deg": round(math.degrees(math.remainder(a[2] - b[2], math.tau)), 1)}


def _times(v, k: float) -> float | None:
    return None if v is None else round(v * k, 1)


def main() -> int:
    w = Path(sys.argv[1])
    if not (w / "person_two.json").exists():
        print("no judgement: the person never had the console")
        return 1
    ev = [json.loads(x) for x in (w / "events.jsonl").read_text().splitlines()]
    truth = np.genfromtxt(w / "truth.csv", delimiter=",", skip_header=1, invalid_raise=False)
    person = json.loads((w / "person_two.json").read_text())
    of = lambda kind, rows=ev, key="event": [e for e in rows if e[key] == kind]  # noqa: E731
    walls = [((x0 + x1) / 2, (y0 + y1) / 2, 0.0, (x1 - x0) / 2, (y1 - y0) / 2) for x0, x1, y0, y1 in world.boxes()]
    out: dict = {"stopped": person.get("stopped"), "map_said": [{k: v for k, v in e.items() if k != "mono"}
                                                                 for e in of("the map says", person["events"], "what")],
                 "missions": [], "pallets": []}
    for e in of("the mission ended", person["events"], "what"):
        x, y, yaw = e["truth"][:3]
        x0, y0, yaw0 = truth[0, 1:4]
        out["missions"].append({**{k: e.get(k) for k in ("n", "end_reason", "took_s")},
                                "home_error_m": round(home_m := math.hypot(x - x0, y - y0), 4),
                                "home_error_deg": round(home_deg := math.degrees(math.remainder(yaw - yaw0, math.tau)), 3),
                                "home": home_m <= HOME_M and abs(home_deg) <= HOME_DEG,
                                "returned": any(p["n"] == e["n"] and p["phase"] == "return_home"
                                                for p in of("phase", person["events"], "what"))})
    jobs = [world.job(e) for e in person["spots"]]
    begins = {e["n"]: e for e in of("the job begins", person["events"], "what")}
    cuts = [begins[n]["mono"] * 1e9 if n in begins else math.inf for n in range(1, len(jobs) + 1)]
    spans = [*zip([-math.inf, *cuts[1:]], [*cuts[1:], math.inf])]
    ends = {e["n"]: e for e in of("the mission ended", person["events"], "what")}
    for n, (job, (a, b)) in enumerate(zip(jobs, spans), 1):
        drop = job["drop"]
        up = [e for e in of("lifted") if a <= e["mono_ns"] < b]
        down = [e for e in of("lowered") if a <= e["mono_ns"] < b and e["carried"]]
        before = standing(ev, cuts[n - 1])  # as they stood when it began
        gaps = [e["least_gap_m"] for e in (*up, *of("forks_out")) if a <= e["mono_ns"] < b and e["least_gap_m"] is not None]
        row: dict = {"taken": [e["taken"] for e in up], "least_gap_m": min(gaps, default=None)}
        if n in begins:  # the mark against the pallet, as the truck was sent
            row["mark_off"] = _off(begins[n]["mark"], begins[n]["pallet"])
        if up:
            row["pallet"] = up[-1]["id"]
            others = [(*p, *PALLET_HALF) for k, p in before.items() if k != up[-1]["id"]]
            row["others_m"] = gap(truth[(truth[:, 0] >= a) & (truth[:, 0] < b)], TRUCK, others)
            dx, dy, yaw = up[-1]["pallet_in_rear"]
            row.update(fork_in_m=round(world.FORK_TIP_M - (dx - PALLET_HALF[0]), 3), side_m=round(dy, 4),
                       yaw_deg=round(math.degrees(yaw), 2))
        if up and down:
            x, y, yaw_down = down[-1]["pallet"]
            row["drop_error_m"] = round(math.hypot(x - drop[0], y - drop[1]), 4)
            row["drop_yaw_error_deg"] = round(math.degrees(math.remainder(yaw_down - math.radians(drop[2]), math.tau)), 2)
            kept = (ends.get(n, {}).get("put_down") or [None])[-1]
            if kept is not None:  # where the map keeps it, for the next job to plan around
                row["kept_off_m"] = round(math.hypot(kept["pose"][0] - x, kept["pose"][1] - y), 4)
                row["kept_off_deg"] = round(math.degrees(math.remainder(kept["pose"][2] - yaw_down, math.tau)), 2)
            carry = truth[(truth[:, 0] >= up[-1]["mono_ns"]) & (truth[:, 0] <= down[-1]["mono_ns"])]
            load = (dx, dy, yaw, *PALLET_HALF)
            row["clearance_loaded_m"] = gap(carry, [load], walls)
            row["loaded_to_others_m"] = gap(carry, [*TRUCK, load], others)
            # its own pallet once it is down: the body from then on, the forks once they are well out
            left = [e["mono_ns"] for e in of("forks_out") if e["mono_ns"] > down[-1]["mono_ns"]]
            here = [(x, y, yaw_down, *PALLET_HALF)]
            rest = truth[truth[:, 0] < b]  # in the later jobs it is one of the others, or theirs
            after = [gap(rest[rest[:, 0] > down[-1]["mono_ns"]], TRUCK[:1], here),
                     gap(rest[rest[:, 0] > left[0] + OUT_S * 1e9], TRUCK, here) if left else None]
            row["truck_to_it_after_m"] = None if None in after else min(after)
        out["pallets"].append(row)
    out["clearance_m"] = gap(truth, TRUCK, walls)
    down = of("world_down")
    out["world_whole"] = len(down) == 1 and down[0]["whole"] is True and not of("truth_late") and not of("put_refused")
    steps = [x.split("\t") for x in (w.parent / "steps.tsv").read_text().splitlines()]
    out["steps"] = {n: int(c) for n, c, *_ in steps}
    modes = [json.loads(p.read_text()) for p in sorted(w.glob("person_mode_*.json"))]
    out["stops_not_confirmed"] = [m["stop_not_confirmed"] for m in modes if m.get("stop_not_confirmed")]
    asked = [out["clearance_m"], *(r.get(k) for r in out["pallets"]
             for k in ("least_gap_m", "clearance_loaded_m", "truck_to_it_after_m"))]
    met = [r[k] for r in out["pallets"] for k in ("others_m", "loaded_to_others_m") if r.get(k) is not None]
    out["collision"] = min((v for v in (*asked, *met) if v is not None), default=0.0) <= 0
    out["stands"] = stands(truth, ev)
    out["collision"] |= any(v == 0 for r in out["stands"] for k, v in r.items() if k in ("body_m", "forks_m", "load_m"))
    out["complete"] = bool(
        out["stopped"] is None and out["world_whole"] and None not in asked
        and {"hub_operating", "operate", "hub_off2"} <= set(out["steps"]) and not any(out["steps"].values()) and not out["stops_not_confirmed"]
        and [m["end_reason"] for m in out["missions"]] == ["complete"] * len(person["spots"])
        and all(m["returned"] and m["home"] for m in out["missions"])
        and all("forks_over_it_m" in r for r in out["stands"])
        and all(r["taken"] == [True] and "drop_error_m" in r for r in out["pallets"]))
    out["cusps"] = cusps(w.parent)
    out["what_this_is"] = "the MCU model and a made-up world: no measurement, no camera, no contact"
    (w / "judge_two.json").write_text(json.dumps(out, ensure_ascii=False, indent=1))
    print(json.dumps(out, ensure_ascii=False, indent=1))
    print("job  pallet  mark off      put off        kept off      home off      took s")
    cell = lambda v: "-" if v is None else f"{v[0]:5.1f} cm {v[1]:5.1f}"  # noqa: E731
    for n, r in enumerate(out["pallets"], 1):
        m = next((m for m in out["missions"] if m["n"] == n), {})
        pair = lambda d, a, b: None if d.get(a) is None else (100 * d[a], d[b])  # noqa: E731
        mark = r.get("mark_off")
        print(f"{n:3}  {r.get('pallet', '-')!s:6}  {cell(mark and (mark['cm'], mark['deg']))}  {cell(pair(r, 'drop_error_m', 'drop_yaw_error_deg'))}  "
              f"{cell(pair(r, 'kept_off_m', 'kept_off_deg'))}  {cell(pair(m, 'home_error_m', 'home_error_deg'))}  {m.get('took_s', '-')}")
    print("mission  phase         leg  off cm  off deg  why            then")
    for r in out["cusps"]["stops"]:
        print(f"{r['mission'] or '-':7}  {r['phase']:12}  {r['leg']:3}  {r['off_cm']!s:>6}  {r['off_deg']!s:>7}  {r['why']:13}  {r['then'] or '-'}")
    print("replans:", out["cusps"]["replans"], " scans sent again:", out["cusps"]["resent"])
    return 0 if out["complete"] and not out["collision"] else 1


if __name__ == "__main__":
    sys.exit(main())
