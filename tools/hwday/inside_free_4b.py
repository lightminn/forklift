#!/usr/bin/env python3
"""Row 4b: the inside-body FREE approval from four still shots (transport plan PR-c C-hw; docs/plans/2026-12-03-real-
full-pipeline.md 5.1 row 4b). Before the precondition records, with the truck still:

  1. start the A2M12 adapter on the SDK source (``FORKLIFT_SCAN_SOURCE=sdk tools/ros2_dev.sh scan-a2m12 <device>``) and, per
     shot, record about 10 s on the observation link (DISARM only):
       python tools/real_observe.py --device /dev/forklift-mcu --scan-socket /tmp/forklift-scan/scan.sock \\
         --seconds 10 --out <dir>/unloaded_low.jsonl
  2. turn it into an endpoint record (and a picture of the scan to look at):
       python tools/hwday/inside_free_4b.py shot --record <dir>/unloaded_low.jsonl --state unloaded --end low \\
         --out <dir>/unloaded_low.json
  3. after both ends of a state, look at both pictures: every beam that only seems to pass a mast, fork or load part
     must be gone (self mask, height limit). Then:
       python tools/hwday/inside_free_4b.py approve --state unloaded --low <dir>/unloaded_low.json \\
         --high <dir>/unloaded_high.json --seen-clean --lift-speed-bound-mps <3b> --reading-error-m <3b>

``approve`` writes the state into ``config/real/obstacle_layer_real.yaml`` (the other state kept) only when both shots
are usable, seen clean, show no return inside the body outline and carry the same identifiers and LiDAR hash; the
layer file's hash changes, so the precondition records come after. Exit 0 written, 2 refused (printed with why).
"""

from __future__ import annotations

import argparse
import base64
import hashlib
import json
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "tools"))

from forklift_core.live.inside_free_gate import LiftSample  # noqa: E402
from forklift_core.live.inside_free_shot import (  # noqa: E402
    ENDS,
    STATES,
    ShotScan,
    approve,
    layer_mapping,
    shot_record,
    write_layer_text,
)
from forklift_core.sensors.lidar_cfg import to_layer_scan  # noqa: E402
from forklift_core.sensors.scan_feed import ScanFeed  # noqa: E402

LIDAR = REPO / "config" / "real" / "lidar.yaml"
VEHICLE = REPO / "config" / "real" / "vehicle.yaml"
LAYER = REPO / "config" / "real" / "obstacle_layer_real.yaml"


def lidar_config(lidar_path, vehicle_path, layer_path):
    """The config the observation run judged with (``real_observe.observe_lidar_config_and_sha``) and its hash."""
    import real_observe

    ns = argparse.Namespace(lidar_config=str(lidar_path), vehicle=str(vehicle_path), layer_config=str(layer_path))
    return real_observe.observe_lidar_config_and_sha(ns)[0]


def shot_scans(rows, cfg) -> list:
    """Every recorded scan frame through one ScanFeed in record order (its verdicts as the run made them) and the
    operating ``to_layer_scan`` on the host's monotonic clock (seconds)."""
    feed, out = ScanFeed(), []
    for row in rows:
        if row.get("t") != "scan":
            continue
        data = base64.b64decode(row["frame"])
        recv = int(row["host_recv_ns"])
        scan, why = feed.judge(data, recv)
        layer = None
        if scan is not None:
            layer, why = to_layer_scan(scan, cfg, 0)
        out.append(ShotScan(recv_ns=recv, scan_id=None if scan is None else scan.scan_id,
                            frame_sha256=hashlib.sha256(data).hexdigest(), scan=layer, why=why))
    return out


def lift_samples(rows) -> list:
    """The recorded STATEs as the run-time gate's samples (receipt time and delay bound on the host's clock)."""
    return [LiftSample(rx_s=int(r["host_ns"]) / 1e9, delay_s=r.get("delay_bound_s"), boot_id=int(r["boot_id"]),
                       vehicle_calibration=int(r["vehicle_calibration"]), count=int(r["lift_count"]),
                       origin=int(r["lift_origin_count"]), epoch=int(r["lift_epoch"]), status=int(r["lift_status"]),
                       age_us=int(r["lift_count_age_us"]), mcu_time_us=int(r["mcu_time_us"]),
                       slot=int(r.get("state_slot", 0)))
            for r in rows if r.get("t") == "state"]


def _counts_per_m(vehicle_path):
    from forklift_core.plant.real_vehicle import load_real_vehicle

    lift = load_real_vehicle(vehicle_path).lift
    return float(lift.counts_per_m) if lift.measured("turns_per_m") else None


def _body(layer_path):
    import yaml

    b = (yaml.safe_load(Path(layer_path).read_text(encoding="utf-8")) or {}).get("bridge") or {}
    fp = b["footprint"]
    return (float(b["body_front_m"]), float(fp["rear_m"]), float(fp["half_width_m"]))


def _refuse(why: str, **extra) -> int:
    print(json.dumps({"result": "refused", "refused": why, **extra}))
    return 2


def _picture(rec: dict, scan, path: Path) -> None:
    """The scan in the rear-axle frame with the body outline: masked beams grey, returns red."""
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import numpy as np

    x0, y0, _z, yaw = rec["mount"]
    front, rear, half = rec["body"]
    a = np.asarray(scan.angles_rad, float) + yaw
    r = np.asarray(scan.ranges_m, float)
    fin = np.isfinite(r)
    masked = np.asarray(scan.self_hit, bool)
    fig, ax = plt.subplots(figsize=(7, 7))
    for sel, colour, label in ((fin & masked, "0.6", "masked"), (fin & ~masked, "red", "return")):
        ax.scatter(x0 + r[sel] * np.cos(a[sel]), y0 + r[sel] * np.sin(a[sel]), s=4, c=colour, label=label)
    ax.plot([-rear, front, front, -rear, -rear], [-half, -half, half, half, -half], "b-", label="body outline")
    ax.plot([x0], [y0], "k+", ms=12)
    ax.set_aspect("equal")
    ax.set_xlim(-2.5, 3.5)
    ax.set_ylim(-3, 3)
    ax.legend(loc="upper right")
    ax.set_title(f"{rec['state']} {rec['end']}: height {rec['height_m'][0]:.4f}-{rec['height_m'][1]:.4f} m, "
                 f"{rec['scan']['returns_inside_body']} returns inside the body")
    fig.savefig(path, dpi=100)
    plt.close(fig)


def cmd_shot(args) -> int:
    raw = Path(args.record).read_bytes()
    rows = [json.loads(line) for line in raw.decode("utf-8").splitlines() if line.strip()]
    head = rows[0] if rows and rows[0].get("t") == "header" else {}
    if head.get("synthetic"):
        return _refuse("synthetic_record")
    want = (head.get("lidar") or {}).get("sha256")
    if not want:
        return _refuse("record_without_lidar_sha256")
    lidar_sha = hashlib.sha256(Path(args.lidar_config).read_bytes()).hexdigest()
    if lidar_sha != want:
        return _refuse("lidar_file_differs_from_record", record=want, file=lidar_sha)
    cfg = lidar_config(args.lidar_config, args.vehicle, args.layer_config)
    scans = shot_scans(rows, cfg)
    rec = shot_record(scans, lift_samples(rows), state=args.state, end=args.end,
                      counts_per_m=_counts_per_m(args.vehicle), lidar_sha256=lidar_sha,
                      mount=list(cfg.mount), body=_body(args.layer_config))
    rec.update(observe_record={"path": str(args.record), "sha256": hashlib.sha256(raw).hexdigest()},
               lidar_sha256=lidar_sha, lidar_path=str(args.lidar_config))
    out = Path(args.out)
    out.write_text(json.dumps(rec, indent=1) + "\n", encoding="utf-8")
    if rec["usable"]:
        chosen = next(s for s in scans if s.recv_ns == rec["scan"]["recv_ns"])
        _picture(rec, chosen.scan, out.with_suffix(".png"))
    print(json.dumps({"result": "usable" if rec["usable"] else "not_usable", "reason": rec["reason"],
                      "height_m": rec.get("height_m"), "out": str(out)}))
    return 0 if rec["usable"] else 2


def _num_or_null(text: str):
    return None if text == "null" else float(text)


def cmd_approve(args) -> int:
    low = json.loads(Path(args.low).read_text(encoding="utf-8"))
    high = json.loads(Path(args.high).read_text(encoding="utf-8"))
    approval, why = approve(args.state, low, high, seen_clean=args.seen_clean)
    if why is not None:
        return _refuse(why)
    import yaml

    path = Path(args.layer_config)
    text = path.read_text(encoding="utf-8")
    current = ((yaml.safe_load(text) or {}).get("grid") or {}).get("inside_free_observed")
    mapping = layer_mapping(current, args.state, approval, lift_speed_bound_mps=args.lift_speed_bound_mps,
                            reading_error_m=args.reading_error_m)
    path.write_text(write_layer_text(text, mapping), encoding="utf-8")
    print(json.dumps({"result": "written", "state": args.state, "approval": approval, "layer": str(path)}))
    return 0


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest="cmd", required=True)
    s = sub.add_parser("shot", help="one observation record -> one endpoint record")
    s.add_argument("--record", required=True)
    s.add_argument("--state", required=True, choices=STATES)
    s.add_argument("--end", required=True, choices=ENDS)
    s.add_argument("--out", required=True)
    s.add_argument("--lidar-config", default=str(LIDAR))
    s.add_argument("--vehicle", default=str(VEHICLE))
    s.add_argument("--layer-config", default=str(LAYER))
    a = sub.add_parser("approve", help="a state's two endpoint records -> the layer file's mapping")
    a.add_argument("--state", required=True, choices=STATES)
    a.add_argument("--low", required=True)
    a.add_argument("--high", required=True)
    a.add_argument("--seen-clean", action="store_true",
                   help="both pictures looked at: no beam left that only seems to pass a mast, fork or load part")
    a.add_argument("--lift-speed-bound-mps", required=True, type=_num_or_null, help="row 3b's bound, or null")
    a.add_argument("--reading-error-m", required=True, type=_num_or_null, help="row 3b's reading error, or null")
    a.add_argument("--layer-config", default=str(LAYER))
    return p


def main(argv=None) -> int:
    args = build_parser().parse_args(argv)
    return cmd_shot(args) if args.cmd == "shot" else cmd_approve(args)


if __name__ == "__main__":
    sys.exit(main())
