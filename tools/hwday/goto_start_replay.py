#!/usr/bin/env python3
"""Could a goto have started along a survey drive? A practice-map survey's own raw scans, STATEs and map go through the
bridge's scan permit with the survey-map fallback (docs/plans/2026-12-22-goto-permit-survey-fallback.md 2.6): every
half second, may the truck start forward or backward, straight or turned?

    python tools/hwday/goto_start_replay.py <survey folder | practice_map/raw> [--out rows.json]

A standing truck may start one way only when the other way allows the encoders' speed error too (the bridge's direction
rule), so both are asked; the error is that moment's own STATEs', as old as the bridge's budget lets one be. The
odometry and the arcs go through the loose steering link, and the area is the one a goto on this map drives on (the
whole map but what the build erased, ``drive_map_file.report_area``; the survey zone, said on stderr, without the
build's mask).
Limits: the look is taken as exact and new at every moment (path 0); the steering is asked at three places, not swept;
the survey kept the scans' first-beam times, and they are given as the driver's call times, the oldest they can be;
the duties are 0, as a goto stands -- the survey's driver held a duty on a standing truck, and the bridge drops the
scans under one -- so the wheels' count checks are not what this shows. ``--save-stands`` keeps the last seconds of every stand (the fixture of
tests/unit/tools/test_goto_start_replay.py). Nothing is sent to a truck."""

from __future__ import annotations

import argparse
import base64
import csv
import dataclasses
import json
import math
import sys
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[2]
for _p in (REPO / "src", REPO / "tools"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

import bridge_scan as bs  # noqa: E402
from hwday.scan_permit_check import standing  # noqa: E402
from teleop_site_map import rear_offset_from  # noqa: E402

from forklift_core.hostclock import ELAPSED_SCALE  # noqa: E402
from forklift_core.live import real_teleop as rt  # noqa: E402
from forklift_core.mcu_link.messages import FaultFlag  # noqa: E402
from forklift_core.planning.geometry import Bounds, Footprint  # noqa: E402
from forklift_core.planning.grid_collision import make_checker  # noqa: E402
from forklift_core.plant import steer_link  # noqa: E402
from forklift_core.plant.bringup import Sample  # noqa: E402
from forklift_core.plant.real_vehicle import load_real_vehicle  # noqa: E402
from forklift_core.safety.teleop_drive import TeleopLimits, bundle  # noqa: E402
from forklift_core.sensors import scan_feed  # noqa: E402
from forklift_core.survey import permit_fallback as pf  # noqa: E402
from forklift_core.survey.drive_map_file import report_area  # noqa: E402
from forklift_core.survey.goto import DriveMap  # noqa: E402

START_MPS = 0.02  # a limit under this starts nothing
EVERY_S, WARM_S = 0.5, 3.0  # one question this often, the first after the grid has filled
STAND_M = 0.01  # moved less than this in the last second: standing
STAND_APART_M = 0.02  # driven this far between two standing moments: another stand
BASE_TO_REAR_M = -rear_offset_from(REPO / "config" / "real" / "vehicle.yaml")  # a survey node's base to the rear axle
GOTO_FOOTPRINT = (1.29, 0.17, 0.36)  # goto_drive.py --footprint: front, rear, half width of the rear axle, m
STEERS = {"straight": None, "right": -0.25, "left": 0.25}  # the curvature asked for, 1/m (None: the steering as it is)
STATE_FIELDS = ("mcu_time_us", "boot_id", "fault_flags", "wheel_count_left", "wheel_count_right",
                "wheel_rate_left_rad_s", "wheel_rate_right_rad_s", "steering_rad")


class _Feed:
    def __init__(self):
        self.q, self.closed = [], False

    def poll(self):
        q, self.q = self.q, []
        return q


def load_survey(raw: Path):
    """(events, map, nodes): events (host ns, STATE fields or a raw scan frame) in time order, nodes (s, x, y, yaw).
    The map and the nodes beside the record (a practice map's raw folder), else where the newest report's build left
    them."""
    ev = []
    with open(raw / "survey.jsonl", encoding="utf-8") as f:
        for line in f:
            if '"survey_scan"' in line:
                d = json.loads(line)
                ev.append((int(d["host_recv_ns"]), base64.b64decode(d["frame"])))
            elif '"t": "state"' in line:
                d = json.loads(line)
                d["fault_flags"] = sum(int(FaultFlag[name]) for name in d["fault_flags"])
                ev.append((int(d["host_ns"]), {k: d[k] for k in STATE_FIELDS}))
    ev.sort(key=lambda e: e[0])
    reports = sorted(raw.glob("site_survey_*.json"), key=lambda p: (len(p.name), p.name))  # b10 after b9
    if not reports:
        raise SystemExit(f"goto_start_replay: no site_survey_*.json in {raw}: the map's zone is not known")
    left = raw / reports[-1].stem.removeprefix("site_survey_") / "final" / "readback"
    flat = (raw / "map.npz").exists()
    with np.load((raw if flat else left) / "map.npz") as z:
        data, o, res = z["data"], z["origin"], float(z["resolution_m"])
    report = json.loads(reports[-1].read_text(encoding="utf-8"))
    zone, erased = report_area(reports[-1], report, report["zone"], data, o, res)
    if erased is None:
        print(f"goto_start_replay: what the build erased is not known here: judged on the survey zone {list(zone)}",
              file=sys.stderr)
    dmap = DriveMap(data, tuple(float(v) for v in o), res, zone, erased=erased)
    with open((raw if flat else left / "dump") / "nodes.csv", encoding="utf-8") as f:
        nodes = [tuple(float(r[k]) for k in ("stamp_s", "x", "y", "yaw")) for r in csv.DictReader(f)]
    return ev, dmap, nodes


def _state(d):
    return dataclasses.replace(standing(int(d["mcu_time_us"])), **d)


def motor_at(q: float, kappa: float | None, link, base: float) -> float:
    """The measured motor angle ``q``, or the one the client turns to for the curvature ``kappa``."""
    return q if kappa is None else steer_link.inverse(link.up if kappa > 0 else link.down, math.atan(kappa * base))


def arcs_at(q: float, link, vehicle) -> list[float]:
    """The curvatures the bridge asks with the steering standing at the motor angle ``q``: the arc bundle, widened by the
    link's band there (real_teleop ``_link_arcs``)."""
    base = vehicle.steering.wheelbase_m
    k = vehicle.steering.curvature(q)  # what the bridge's kinematics reads at the measured and the commanded angle
    ks = [*bundle(k, k, TeleopLimits().curvature_margin_inv_m), *steer_link.wheel_curvature_band(link, q, base)]
    return bundle(min(ks), max(ks))


def replay(events, dmap, nodes, *, band_m: float | None = None, fallback: bool = True, warm_s: float = WARM_S,
           layer_config: Path | None = None) -> list[dict]:
    """A row per moment asked: ``pose`` on the map, ``driven_m``, ``standing`` and ``limits`` {steer: (forward,
    reverse)} m/s, ``blocked`` the first cell in the way of each."""
    vehicle = load_real_vehicle(REPO / "config" / "real" / "vehicle.yaml")
    feed, judge = _Feed(), scan_feed.ScanFeed()
    link, speed = steer_link.load(), rt.load_bridge_params(REPO / "config" / "real" / "teleop_bridge.yaml", vehicle)
    p = bs.ScanPermit(feed, mount=(0.21, 0.0, 1.05, math.pi), config_path=layer_config or REPO / "config/real/obstacle_layer_real.yaml",
                      vehicle=vehicle, v_max_mps=rt.vehicle_max_axle_mps(vehicle), worker=bs.InlineLayer(),
                      raw_link=True, degrade=True, advisory_only=True)  # the console's session; the goto's strict switch below
    p.set_link(link, vehicle.steering.wheelbase_m)
    # the oldest STATE the bridge still reads a speed from: it waited this long, on the slewed clock's worst reading
    wait_ns = int((speed.max_age_s - p.state_delay_s) / ELAPSED_SCALE * 1e9) - 1000
    zone_free = make_checker((), Footprint(*GOTO_FOOTPRINT), Bounds(*dmap.zone), None)
    cfg = pf.load_config(REPO / "config" / "real" / "goto_permit_fallback.yaml", real=True)
    if band_m is not None:
        cfg = dataclasses.replace(cfg, band_m=float(band_m))
    if fallback:
        p.set_fallback(cfg, dmap)
    rows, wheels, samples, next_ns, strict = [], [], [], None, False
    for ns, item in events:
        if isinstance(item, bytes):
            scan, _ = judge.judge(item, ns)
            if scan is not None:
                meta = {k: v for k, v in scan.meta.items()
                        if k not in ("stamp_kind", "first_beam_mono_ns", "last_beam_mono_ns")}
                feed.q.append(dataclasses.replace(scan, meta=meta))
            continue
        samples = [*samples[-8:], Sample(ns, _state(item))]
        p.on_state(samples[-1], delay_s=p.state_delay_s)
        w = p.wheel_pose.view()
        if w:
            wheels.append((ns / 1e9, w["x_m"], w["y_m"], w["yaw_rad"]))
        if feed.q or not strict:
            p.poll(ns)
        if not strict:
            p.set_strict(True)
            strict = True
        next_ns = ns + int(warm_s * 1e9) if next_ns is None else next_ns
        if ns < next_ns or p.snapshot is None or not w:
            continue
        next_ns = ns + int(EVERY_S * 1e9)
        p.poll(ns + wait_ns)
        a = np.array(wheels)
        node = max((n for n in nodes if n[0] <= ns / 1e9), default=nodes[0], key=lambda n: n[0])
        at = a[min(len(a) - 1, int(np.searchsorted(a[:, 0], node[0])))]
        corr = pf.compose(pf.compose(node[1:], (BASE_TO_REAR_M, 0.0, 0.0)), pf.invert(tuple(at[1:])))
        p.put_fix({"look_id": f"r{len(rows)}", "status": "accepted", "corr": list(corr), "restarts": w["restarts"],
                   "driven_m": w["driven_m"], "stamp_s": w["stamp_s"], "ambiguous": False})
        back = a[int(np.searchsorted(a[:, 0], a[-1, 0] - 1.0))]
        row = {"t_s": ns / 1e9, "pose": [float(v) for v in pf.compose(corr, tuple(a[-1, 1:]))], "driven_m": w["driven_m"],
               "standing": bool(np.hypot(*(a[-1, 1:3] - back[1:3])) < STAND_M), "limits": {}, "why": {}, "blocked": {},
               "off": (p.fallback_view() or {}).get("off"), "error_mps": {}}
        row["in_zone"] = bool(zone_free.free(tuple(row["pose"]), 0.0))  # the whole outline, as the client asks
        for name, kappa in STEERS.items():
            q = motor_at(float(item["steering_rad"]), kappa, link, vehicle.steering.wheelbase_m)
            turned = [Sample(x.host_ns, dataclasses.replace(x.state, steering_rad=q)) for x in samples]
            read = rt.encoder_speed(turned, ns + wait_ns, speed, lambda _q: True, p.state_delay_s,
                                    elapsed_scale=ELAPSED_SCALE)
            row["error_mps"][name] = round(read.speed.bound_mps, 4) if read.speed.valid else None
            arcs = arcs_at(q, link, vehicle)
            got = {}
            for d in (1, -1):
                got[d], why = p(arcs, d, 0.13)
                row["why"][f"{name}{d:+d}"] = why
                cells = (p.answers[d][2] or {}).get("cells_xy_m")
                if cells:
                    row["blocked"][f"{name}{d:+d}"] = [round(v, 3) for v in pf.compose(
                        pf.invert(tuple(p.pose)), (*cells[0], 0.0))[:2]]
            row["limits"][name] = (round(float(got[1]), 3), round(float(got[-1]), 3))
        rows.append(row)
    return rows


def may_start(limits, direction: int, error_mps: float | None) -> bool:
    if error_mps is None:
        return False
    ahead, other = (limits[0], limits[1]) if direction > 0 else (limits[1], limits[0])
    return ahead >= START_MPS and other >= error_mps


def stands_of(rows) -> list[list[dict]]:
    out = []
    for r in rows:
        if not r["standing"]:
            continue
        if out and abs(out[-1][-1]["driven_m"] - r["driven_m"]) < STAND_APART_M:
            out[-1].append(r)
        else:
            out.append([r])
    return [s for s in out if len(s) > 1]


def summary(rows) -> dict:
    """``error_mps`` of a moving moment holds its own speed: a start asks a standing truck, so the standing moments'
    median is used there. ``stands_with_a_start``: inside the zone, some steering and direction starts at every moment."""
    stands, moving = stands_of(rows), [r for r in rows if not r["standing"]]
    rest = {}
    for s in STEERS:
        read = [r["error_mps"][s] for r in rows if r["standing"] and r["error_mps"][s] is not None]
        rest[s] = float(np.median(read)) if read else None

    def starts(r, steer, d):
        return may_start(r["limits"][steer], d, (r["error_mps"] if r["standing"] else rest)[steer])

    def ratio(part, steer, d):
        return round(float(np.mean([starts(r, steer, d) for r in part])), 3) if part else None

    cases = [(s, d) for s in STEERS for d in (1, -1)]
    return {"asked": len(rows), "stands": len(stands), "moving_asked": len(moving), "speed_error_mps": rest,
            "stands_in_zone": [all(r["in_zone"] for r in p) for p in stands],
            "stand_starts": {f"{s}{d:+d}": [ratio(p, s, d) for p in stands] for s, d in cases},
            "moving_starts": {f"{s}{d:+d}": ratio(moving, s, d) for s, d in cases},
            "stands_with_a_start": sum(all(r["in_zone"] and any(starts(r, s, d) for s, d in cases) for r in p)
                                       for p in stands)}


def save_stands(path: Path, events, dmap, rows, seconds: float) -> int:
    """The last ``seconds`` of every stand, with the truck's place on the map and the map round them."""
    out = {"map_data": dmap.data, "map_origin": np.array(dmap.origin), "map_res": dmap.resolution_m,
           "map_zone": np.array(dmap.zone), **({} if dmap.erased is None else {"map_erased": dmap.erased})}
    stands = stands_of(rows)
    for i, stand in enumerate(stands):
        end = int(stand[-1]["t_s"] * 1e9)
        part = [e for e in events if end - int(seconds * 1e9) <= e[0] <= end]
        scans = [(ns, d) for ns, d in part if isinstance(d, bytes)]
        states = [(ns, d) for ns, d in part if not isinstance(d, bytes)]
        blob = np.frombuffer(b"".join(d for _, d in scans), np.uint8)
        x, y, yaw = pf.compose(tuple(stand[-1]["pose"]), (-BASE_TO_REAR_M, 0.0, 0.0))
        out |= {f"s{i}_scan_ns": np.array([n for n, _ in scans]), f"s{i}_scan_len": np.array([len(d) for _, d in scans]),
                f"s{i}_scan": blob, f"s{i}_state_ns": np.array([n for n, _ in states]),
                f"s{i}_state": np.array([[float(d[k]) for k in STATE_FIELDS] for _, d in states]),
                f"s{i}_node": np.array([x, y, yaw])}
    np.savez_compressed(path, **out)
    return len(stands)


def load_stands(path: Path):
    """(events, map, nodes) of each stand ``save_stands`` kept."""
    with np.load(path) as z:
        dmap = DriveMap(z["map_data"], tuple(float(v) for v in z["map_origin"]), float(z["map_res"]),
                        tuple(float(v) for v in z["map_zone"]),
                        erased=z["map_erased"] if "map_erased" in z.files else None)
        n = sum(k.endswith("_node") for k in z.files)
        for i in range(n):
            blob, ev, at = z[f"s{i}_scan"].tobytes(), [], 0
            for ns, size in zip(z[f"s{i}_scan_ns"], z[f"s{i}_scan_len"]):
                ev.append((int(ns), blob[at:at + int(size)]))
                at += int(size)
            for ns, v in zip(z[f"s{i}_state_ns"], z[f"s{i}_state"]):
                ev.append((int(ns), {k: (float(x) if "rad" in k else int(x)) for k, x in zip(STATE_FIELDS, v)}))
            ev.sort(key=lambda e: e[0])
            yield ev, dmap, [(ev[0][0] / 1e9, *(float(v) for v in z[f"s{i}_node"]))]


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("raw", type=Path, help="a survey folder with its build, or a practice_map's raw folder "
                                           "(survey.jsonl, map.npz, nodes.csv, site_survey_b<k>.json)")
    ap.add_argument("--band-m", type=float, help="instead of the settings file's")
    ap.add_argument("--layer-config", type=Path, help="instead of config/real/obstacle_layer_real.yaml")
    ap.add_argument("--no-fallback", action="store_true")
    ap.add_argument("--out", type=Path)
    ap.add_argument("--save-stands", type=Path)
    ap.add_argument("--stand-s", type=float, default=2.5)
    args = ap.parse_args(argv)
    events, dmap, nodes = load_survey(args.raw)
    rows = replay(events, dmap, nodes, band_m=args.band_m, fallback=not args.no_fallback,
                  layer_config=args.layer_config)
    if not rows:
        print("goto_start_replay: no moment to ask (no scans or STATEs?)", file=sys.stderr)
        return 1
    print(json.dumps(summary(rows), indent=1))
    if args.out:
        args.out.write_text(json.dumps(rows))
    if args.save_stands:
        print("stands kept:", save_stands(args.save_stands, events, dmap, rows, args.stand_s))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
