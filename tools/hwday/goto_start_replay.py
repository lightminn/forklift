#!/usr/bin/env python3
"""Could a goto have started along a survey drive? A practice-map survey's own raw scans, STATEs and map go through the
bridge's scan permit with the survey-map fallback (docs/plans/2026-12-22-goto-permit-survey-fallback.md 2.6): every
half second, may the truck start forward or backward, straight or turned?

    python tools/hwday/goto_start_replay.py <practice_map/raw> [--out rows.json]

A standing truck may start one way only when the other way allows the encoders' speed error too (the bridge's direction
rule), so both are asked. Limits: the look is taken as exact and new at every moment (path 0); the steering is asked at
three places, not swept. ``--save-stands`` keeps the last seconds of every stand (the fixture of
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

from forklift_core.live import real_teleop as rt  # noqa: E402
from forklift_core.plant.bringup import Sample  # noqa: E402
from forklift_core.plant.real_vehicle import load_real_vehicle  # noqa: E402
from forklift_core.safety.teleop_drive import TeleopLimits, bundle  # noqa: E402
from forklift_core.sensors import scan_feed  # noqa: E402
from forklift_core.survey import permit_fallback as pf  # noqa: E402
from forklift_core.survey.goto import DriveMap  # noqa: E402

START_MPS = 0.02  # a limit under this starts nothing
EVERY_S, WARM_S = 0.5, 3.0  # one question this often, the first after the grid has filled
STAND_M = 0.01  # moved less than this in the last second: standing
STAND_APART_M = 0.02  # driven this far between two standing moments: another stand
BASE_TO_REAR_M = -rear_offset_from(REPO / "config" / "real" / "vehicle.yaml")  # a survey node's base to the rear axle
STEERS = {"straight": (0.0, 0.0), "right": (-0.45, -0.20), "left": (0.20, 0.45)}  # curvature ends, 1/m
STATE_FIELDS = ("mcu_time_us", "boot_id", "wheel_count_left", "wheel_count_right", "wheel_rate_left_rad_s",
                "wheel_rate_right_rad_s", "steering_rad")


class _Feed:
    def __init__(self):
        self.q, self.closed = [], False

    def poll(self):
        q, self.q = self.q, []
        return q


def load_survey(raw: Path):
    """(events, map, nodes): events (host ns, STATE fields or a raw scan frame) in time order, nodes (s, x, y, yaw)."""
    ev = []
    with open(raw / "survey.jsonl", encoding="utf-8") as f:
        for line in f:
            if '"survey_scan"' in line:
                d = json.loads(line)
                ev.append((int(d["host_recv_ns"]), base64.b64decode(d["frame"])))
            elif '"t": "state"' in line:
                d = json.loads(line)
                ev.append((int(d["host_ns"]), {k: d[k] for k in STATE_FIELDS}))
    ev.sort(key=lambda e: e[0])
    with np.load(raw / "map.npz") as z:
        data, o, res = z["data"], z["origin"], float(z["resolution_m"])
    h, w = data.shape
    dmap = DriveMap(data, tuple(float(v) for v in o), res, (o[0], o[0] + w * res, o[1], o[1] + h * res))
    with open(raw / "nodes.csv", encoding="utf-8") as f:
        nodes = [tuple(float(r[k]) for k in ("stamp_s", "x", "y", "yaw")) for r in csv.DictReader(f)]
    return ev, dmap, nodes


def speed_error_mps(vehicle) -> float:
    """What a standing truck's encoders cannot tell from motion: two equal STATEs 20 ms apart, 20 ms old."""
    p = rt.load_bridge_params(REPO / "config" / "real" / "teleop_bridge.yaml", vehicle)
    st = _state(dict(mcu_time_us=1_000_000, boot_id=1, wheel_count_left=0, wheel_count_right=0,
                     wheel_rate_left_rad_s=0.0, wheel_rate_right_rad_s=0.0, steering_rad=0.0))
    two = [Sample(0, st), Sample(20_000_000, dataclasses.replace(st, mcu_time_us=1_020_000))]
    return rt.encoder_speed(two, 40_000_000, p, lambda q: True, 0.0).speed.bound_mps


def _state(d):
    return dataclasses.replace(standing(int(d["mcu_time_us"])), **d)


def replay(events, dmap, nodes, *, band_m: float | None = None, fallback: bool = True, warm_s: float = WARM_S,
           layer_config: Path | None = None) -> list[dict]:
    """A row per moment asked: ``pose`` on the map, ``driven_m``, ``standing`` and ``limits`` {steer: (forward,
    reverse)} m/s, ``blocked`` the first cell in the way of each."""
    vehicle = load_real_vehicle(REPO / "config" / "real" / "vehicle.yaml")
    feed, judge = _Feed(), scan_feed.ScanFeed()
    p = bs.ScanPermit(feed, mount=(0.21, 0.0, 1.05, math.pi), config_path=layer_config or REPO / "config/real/obstacle_layer_real.yaml",
                      vehicle=vehicle, v_max_mps=rt.vehicle_max_axle_mps(vehicle), worker=bs.InlineLayer())
    cfg = pf.load_config(REPO / "config" / "real" / "goto_permit_fallback.yaml", real=True)
    if band_m is not None:
        cfg = dataclasses.replace(cfg, band_m=float(band_m))
    if fallback:
        p.set_fallback(cfg, dmap)
    rows, wheels, next_ns, strict = [], [], None, False
    for ns, item in events:
        if isinstance(item, bytes):
            scan, _ = judge.judge(item, ns)
            if scan is not None:  # as the driver's raw topic: stamped when the driver took it, 85 ms after the sweep began
                meta = {k: v for k, v in scan.meta.items()
                        if k not in ("stamp_kind", "first_beam_mono_ns", "last_beam_mono_ns")}
                feed.q.append(dataclasses.replace(scan, meta=meta, stamp_mono_ns=int(scan.stamp_mono_ns + 85_000_000),
                                                  stamp_to_recv_ns=max(0, int(scan.stamp_to_recv_ns) - 85_000_000)))
            continue
        p.on_state(Sample(ns, _state(item)), delay_s=0.0)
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
        p.poll(ns)
        a = np.array(wheels)
        node = max((n for n in nodes if n[0] <= ns / 1e9), default=nodes[0], key=lambda n: n[0])
        at = a[min(len(a) - 1, int(np.searchsorted(a[:, 0], node[0])))]
        corr = pf.compose(pf.compose(node[1:], (BASE_TO_REAR_M, 0.0, 0.0)), pf.invert(tuple(at[1:])))
        p.put_fix({"look_id": f"r{len(rows)}", "status": "accepted", "corr": list(corr), "restarts": w["restarts"],
                   "driven_m": w["driven_m"], "stamp_s": w["stamp_s"], "ambiguous": False})
        back = a[int(np.searchsorted(a[:, 0], a[-1, 0] - 1.0))]
        row = {"t_s": ns / 1e9, "pose": [float(v) for v in pf.compose(corr, tuple(a[-1, 1:]))], "driven_m": w["driven_m"],
               "standing": bool(np.hypot(*(a[-1, 1:3] - back[1:3])) < STAND_M), "limits": {}, "blocked": {},
               "off": (p.fallback_view() or {}).get("off")}
        for name, ends in STEERS.items():
            arcs = bundle(*ends, TeleopLimits().curvature_margin_inv_m)
            got = {}
            for d in (1, -1):
                got[d] = float(p(arcs, d, 0.13)[0])
                cells = (p.answers[d][2] or {}).get("cells_xy_m")
                if cells:
                    row["blocked"][f"{name}{d:+d}"] = [round(v, 3) for v in pf.compose(
                        pf.invert(tuple(p.pose)), (*cells[0], 0.0))[:2]]
            row["limits"][name] = (round(got[1], 3), round(got[-1], 3))
        rows.append(row)
    return rows


def may_start(limits, direction: int, error_mps: float) -> bool:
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


def summary(rows, error_mps: float) -> dict:
    stands, moving = stands_of(rows), [r for r in rows if not r["standing"]]

    def ratio(part, steer, d):
        return round(float(np.mean([may_start(r["limits"][steer], d, error_mps) for r in part])), 3) if part else None

    cases = [(s, d) for s in STEERS for d in (1, -1)]
    return {"asked": len(rows), "stands": len(stands), "moving_asked": len(moving), "speed_error_mps": round(error_mps, 4),
            "stand_starts": {f"{s}{d:+d}": [ratio(p, s, d) for p in stands] for s, d in cases},
            "moving_starts": {f"{s}{d:+d}": ratio(moving, s, d) for s, d in cases},
            "stands_with_a_start": sum(all(any(may_start(r["limits"][s], d, error_mps) for s, d in cases) for r in p)
                                       for p in stands)}


def save_stands(path: Path, events, dmap, rows, seconds: float) -> int:
    """The last ``seconds`` of every stand, with the truck's place on the map and the map round them."""
    out = {"map_data": dmap.data, "map_origin": np.array(dmap.origin), "map_res": dmap.resolution_m,
           "map_zone": np.array(dmap.zone)}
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
                        tuple(float(v) for v in z["map_zone"]))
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
    ap.add_argument("raw", type=Path, help="a practice_map survey's raw folder (survey.jsonl, map.npz, nodes.csv)")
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
    print(json.dumps(summary(rows, speed_error_mps(load_real_vehicle(REPO / "config" / "real" / "vehicle.yaml"))), indent=1))
    if args.out:
        args.out.write_text(json.dumps(rows))
    if args.save_stands:
        print("stands kept:", save_stands(args.save_stands, events, dmap, rows, args.stand_s))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
