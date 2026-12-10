#!/usr/bin/env python3
"""Row 4b: the inside-body FREE approval from four still shots (transport plan PR-c C-hw; docs/plans/2026-12-03-real-
full-pipeline.md 5.1 row 4b). Before the precondition records, with the truck still:

  1. start the A2M12 adapter once on the SDK source: ``FORKLIFT_SCAN_SOURCE=sdk tools/ros2_dev.sh scan-a2m12 <device>``
  2. per shot, one command -- a 10 s observation run on the DISARM-only link, then its endpoint record and a picture:
       python tools/hwday/inside_free_4b.py capture --device /dev/forklift-mcu \\
         --scan-socket /tmp/forklift-scan/scan.sock --state unloaded --end low --dir <dir>
     (``shot --record <dir>/unloaded_low.jsonl ...`` redoes the second half from a kept record)
  3. after both ends of a state, look at both pictures: every beam that only seems to pass a mast, fork or load part
     must be gone (self mask, height limit). Then, with h the work sheet's travel height for that state:
       python tools/hwday/inside_free_4b.py approve --state unloaded --travel-height-m <h> \\
         --low <dir>/unloaded_low.json --high <dir>/unloaded_high.json --seen-clean <low png> <high png> \\
         --lift-speed-bound-mps <3b> --reading-error-m <3b>

``approve`` judges each endpoint record again from its observation record (same bytes, the checks of now, the given
lidar.yaml / vehicle / layer files; a stored record that differs is refused, so an older tool's file never approves)
and writes the state into ``config/real/obstacle_layer_real.yaml`` (the other state kept, one approval at a time)
only when both shots are usable, within 3 mm of h - 10 mm / h + 10 mm, seen clean (``--seen-clean`` names the two
picture files looked at; each must be the picture its record names, so a shot taken again after the look approves
nothing), show no return inside the body
outline and carry the same identifiers and LiDAR hash; the range is what the readings prove with row 3b's terms. The
layer file's hash changes, so the precondition records come after. Exit 0 written, 2 refused (printed with why).
"""

from __future__ import annotations

import argparse
import base64
import contextlib
import fcntl
import hashlib
import json
import math
import os
import subprocess
import sys
import tempfile
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "tools"))

from forklift_core.hostclock import NAME as LINK_CLOCK  # noqa: E402
from forklift_core.live.inside_free_gate import LiftSample  # noqa: E402
from forklift_core.live.inside_free_shot import (  # noqa: E402
    ENDS,
    STATES,
    ShotScan,
    approve,
    layer_evidence,
    layer_mapping,
    shot_record,
    write_layer_text,
)
from forklift_core.sensors.lidar_cfg import to_layer_scan  # noqa: E402
from forklift_core.sensors.scan_feed import ScanFeed  # noqa: E402

LIDAR = REPO / "config" / "real" / "lidar.yaml"
VEHICLE = REPO / "config" / "real" / "vehicle.yaml"
LAYER = REPO / "config" / "real" / "obstacle_layer_real.yaml"
# the picture's drawing rule, named in each endpoint record: a record drawn by another rule approves nothing -- shot it
# again from its kept observation record (Codex PR-c2 impl round 9 P2). 3: the layer's marks, near stretches and clear
# lengths over its whole range beside a body view
PICTURE_RULE = 3


def lidar_config(lidar_path, vehicle_path, layer_path):
    """``(config, sha256)``: the config the observation run judged with (``real_observe.observe_lidar_config_and_sha``)
    and the hash of the very bytes it parsed."""
    import real_observe

    ns = argparse.Namespace(lidar_config=str(lidar_path), vehicle=str(vehicle_path), layer_config=str(layer_path))
    return real_observe.observe_lidar_config_and_sha(ns)


class SyntheticFrame(Exception):
    """A simulator-marked scan frame: an operating run ends on one (``scan_synthetic``), so no shot takes it."""


def shot_scans(rows, cfg) -> list:
    """Every recorded scan frame through one ScanFeed in record order (its verdicts as the run made them) and the
    operating ``to_layer_scan`` on the host's monotonic clock (seconds). A synthetic frame raises SyntheticFrame."""
    feed, out = ScanFeed(), []
    for row in rows:
        if row.get("t") != "scan":
            continue
        data = base64.b64decode(row["frame"])
        recv = int(row["host_recv_ns"])
        before = feed.synthetic_frames
        scan, why = feed.judge(data, recv)
        if feed.synthetic_frames != before or (scan is not None and scan.meta.get("synthetic")):
            raise SyntheticFrame(row.get("host_recv_ns"))
        layer = None
        if scan is not None:
            layer, why = to_layer_scan(scan, cfg, 0)
        out.append(ShotScan(recv_ns=recv, scan_id=None if scan is None else scan.scan_id,
                            frame_sha256=hashlib.sha256(data).hexdigest(), scan=layer, why=why))
    return out


def lift_samples(rows) -> list:
    """The recorded STATEs as the run-time gate's samples (receipt time and delay bound on the host's clock)."""
    def delay(v):  # as the run: no bound, or not a finite one, is none (real_loop._inside_free_sample)
        return None if v is None or not math.isfinite(float(v)) else float(v)

    rows = list(rows)
    # an observe record from the RAW link (hostclock, v3): the same widening as the run-time gate
    raw = any(r.get("t") == "header" and r.get("link_clock") == LINK_CLOCK for r in rows)
    return [LiftSample(rx_s=int(r["host_ns"]) / 1e9, delay_s=delay(r.get("delay_bound_s")), boot_id=int(r["boot_id"]),
                       vehicle_calibration=int(r["vehicle_calibration"]), count=int(r["lift_count"]),
                       origin=int(r["lift_origin_count"]), epoch=int(r["lift_epoch"]), status=int(r["lift_status"]),
                       age_us=int(r["lift_count_age_us"]), mcu_time_us=int(r["mcu_time_us"]),
                       slot=int(r.get("state_slot", 0)), raw_link=raw)
            for r in rows if r.get("t") == "state"]


def record_trust(rows, raw: bytes, record_path, shot: dict | None = None) -> str | None:
    """Why these record bytes may not size a height error, or None (plan 2026-12-10-rate-guard-autonomy-observe D5b).
    The pairing and the height's error come from observe's ``delay_bound_s``, which holds only when the MCU clock
    rate is within the guard's bound. So the record must be the observe run's whole record (its ``.ok`` names these
    bytes and its last row is a complete end; Codex plan r2 P1 -- a cut record could hide a later ``out_of_range``),
    its rate must never have been ``out_of_range``, and the verdict standing at every STATE of the chosen shot must be
    ``verified`` on that STATE's boot (Codex impl r1 P1: a later boot's verdict says nothing of an earlier boot's
    shot; a reset on a new connection or boot writes an ``unverified`` row, so the latest row before a STATE is the
    verdict it was received under)."""
    ok = Path(str(record_path) + ".ok")
    try:
        sealed = ok.read_text(encoding="ascii").strip() == hashlib.sha256(raw).hexdigest()
    except OSError:
        sealed = False
    end = rows[-1] if rows else {}
    if not sealed or end.get("t") != "end" or end.get("complete") is not True:
        return "observe_record_incomplete"
    verdicts = [r.get("verdict") for r in rows if r.get("t") == "rate"]
    if "out_of_range" in verdicts or (end.get("rate") or {}).get("verdict") == "out_of_range":
        return "rate_out_of_range"
    if "verified" not in verdicts:
        return "rate_unverified"
    if shot is not None and shot.get("usable"):
        rate_rows = [r for r in rows if r.get("t") == "rate"]
        for s in shot.get("states") or ():
            before = [r for r in rate_rows if int(r["host_ns"]) / 1e9 <= float(s["rx_s"])]
            if not before or before[-1].get("verdict") != "verified" or int(before[-1]["boot_id"]) != int(s["boot_id"]):
                return "rate_unverified"
    return None


def _vehicle(vehicle_path):
    """``(counts_per_m or None, the short calibration id STATE carries for this file)``."""
    from forklift_core.plant.real_vehicle import load_real_vehicle

    v = load_real_vehicle(vehicle_path)
    cpm = v.lift.height_counts_per_m()  # signed by count_sign (lift L2a-1 plan 2.8)
    return cpm, int(v.calibration_id[:8], 16)  # FW_VEHICLE_CALIBRATION_ID_U32 (tools/real_vehicle_header.py)


def _body(layer: dict):
    b = layer.get("bridge") or {}
    fp = b["footprint"]
    return (float(b["body_front_m"]), float(fp["rear_m"]), float(fp["half_width_m"]))


class Refused(Exception):
    def __init__(self, why: str, **extra) -> None:
        super().__init__(why)
        self.why, self.extra = why, extra


def _refuse(why: str, **extra) -> int:
    print(json.dumps({"result": "refused", "refused": why, **extra}))
    return 2


def endpoint(record_path, state: str, end: str, lidar_path, vehicle_path, layer_path, *, raw: bytes | None = None
             ) -> tuple:
    """``(endpoint record, scans, layer evidence)`` of one observation record, judged with the given files; Refused when the record
    approves nothing whatever its scans (synthetic, no or another LiDAR hash, a synthetic frame). ``raw``: the record's
    bytes already read (and hash-checked) by the caller -- judged as they are, never read again (Codex PR-c2 impl
    round 3 P2-2)."""
    import yaml

    from forklift_core.live.real_run import real_layer_cfg

    raw = Path(record_path).read_bytes() if raw is None else raw
    rows = [json.loads(line) for line in raw.decode("utf-8").splitlines() if line.strip()]
    head = rows[0] if rows and rows[0].get("t") == "header" else {}
    if head.get("synthetic"):
        raise Refused("synthetic_record")
    want = (head.get("lidar") or {}).get("sha256")
    if not want:
        raise Refused("record_without_lidar_sha256")
    cfg, lidar_sha = lidar_config(lidar_path, vehicle_path, layer_path)
    if lidar_sha != want:
        raise Refused("lidar_file_differs_from_record", record=want, file=lidar_sha)
    try:
        scans = shot_scans(rows, cfg)
    except SyntheticFrame as err:
        raise Refused("scan_synthetic") from err
    cpm, board = _vehicle(vehicle_path)
    layer = real_layer_cfg(yaml.safe_load(Path(layer_path).read_text(encoding="utf-8")), cfg)  # the run's reading
    evidence = layer_evidence(layer)
    rec = shot_record(scans, lift_samples(rows), state=state, end=end, counts_per_m=cpm, lidar_sha256=lidar_sha,
                      mount=list(cfg.mount), body=_body(layer), board_calibration=board, evidence=evidence)
    trust = record_trust(rows, raw, record_path, rec)
    if trust is not None and rec.get("usable"):
        rec.update(usable=False, reason=trust)  # approve nothing on bounds nobody checked (plan 2026-12-10 D5b)
    g = layer.get("grid") or {}
    rec.update(observe_record={"path": str(Path(record_path).resolve()), "sha256": hashlib.sha256(raw).hexdigest()},
               lidar_sha256=lidar_sha, lidar_path=str(lidar_path),
               view_m=max(float(g["max_mark_m"]), float(g["max_clear_m"])),  # the layer's beam range (round 7 P1)
               picture_rule=PICTURE_RULE)
    if rec.get("usable"):  # what the picture shows, by the layer of now (round 10 P1): a layer change that changes the
        chosen = next(s for s in scans if s.recv_ns == rec["scan"]["recv_ns"])  # drawing refuses the older picture
        rec["drawing_sha256"] = drawing_sha256(rec, chosen.scan, evidence)
    return rec, scans, evidence


@contextlib.contextmanager
def layer_lock(layer_path):
    """One approval of a layer file at a time: read, check and replace under an exclusive lock on its folder (the
    file itself is replaced, so a lock on it would not hold across the replacement)."""
    fd = os.open(Path(layer_path).resolve().parent, os.O_RDONLY)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX)
        yield
    finally:
        os.close(fd)  # closing releases the lock


def full_view_limits(rec: dict) -> tuple:
    """The full view's axes: the layer's beam range (``view_m``) around the sensor, with a margin, and the body."""
    x0, y0 = float(rec["mount"][0]), float(rec["mount"][1])
    front, rear, half = (float(v) for v in rec["body"])
    reach = float(rec["view_m"]) + 0.3
    return ((min(x0 - reach, -rear - 0.3), max(x0 + reach, front + 0.3)),
            (min(y0 - reach, -half - 0.3), max(y0 + reach, half + 0.3)))


def picture_layers(rec: dict, scan, evidence) -> dict:
    """What the picture draws, by the operating layer's own rule (``real_layer.beam_use``, Codex round 8 P2): the
    returns the grid marks, the truck's own (masked) returns, and each clear line to the length the grid clears along
    it (a beam the layer drops draws nothing; a no-return only to its limit). Rear-axle frame."""
    import numpy as np

    from forklift_core.live.real_layer import beam_use

    sensors, grid_config = evidence
    x0, y0, _z, yaw = (float(v) for v in rec["mount"])
    ok, near, mark, clear_to = beam_use(scan, grid_config, sensors[scan.sensor][1])
    a = np.asarray(scan.angles_rad, float) + yaw
    r = np.asarray(scan.ranges_m, float)
    fin = np.isfinite(r)

    def pts(sel):
        return np.column_stack([x0 + r[sel] * np.cos(a[sel]), y0 + r[sel] * np.sin(a[sel])])

    clears = [(x0, y0, x0 + c * np.cos(t), y0 + c * np.sin(t)) for c, t in zip(clear_to[ok], a[ok], strict=True)
              if c > 0.0]
    # a return nearer than range_min (or -inf): the grid marks the beam from the sensor to range_min (round 9 P2)
    rmin = float(grid_config.range_min_m)
    nears = [(x0, y0, x0 + rmin * np.cos(t), y0 + rmin * np.sin(t)) for t in a[ok & near]]
    return {"returns": pts(ok & mark), "masked": pts(fin & np.asarray(scan.self_hit, bool)), "clears": clears,
            "near": nears}


def drawing_sha256(rec: dict, scan, evidence) -> str:
    """The hash of what the picture draws (``picture_layers`` to 1e-6 m, the view, body and mount): the same scan
    drawn under a layer that marks, clears or ranges otherwise hashes otherwise (Codex PR-c2 impl round 10 P1)."""
    lay = picture_layers(rec, scan, evidence)

    def q(v):
        return [round(float(x), 6) for x in v]

    body = {"returns": [q(p) for p in lay["returns"]], "masked": [q(p) for p in lay["masked"]],
            "clears": [q(c) for c in lay["clears"]], "near": [q(c) for c in lay["near"]],
            "view_m": round(float(rec["view_m"]), 6), "body": q(rec["body"]), "mount": q(rec["mount"])}
    return hashlib.sha256(json.dumps(body, sort_keys=True).encode()).hexdigest()


def _picture(rec: dict, scan, path: Path, evidence) -> dict:
    """The scan in the rear-axle frame with the body outline, as the operating layer uses it (``picture_layers``):
    marked returns red, near stretches thick red, the truck's own grey, clear lines faint. Two views: the whole range the operating layer uses (a
    return 4 m ahead past the mast is in it, Codex round 7 P1) and the body. Returns what it drew."""
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    x0, y0, _z, _yaw = rec["mount"]
    front, rear, half = rec["body"]
    view = float(rec["view_m"])
    lay = picture_layers(rec, scan, evidence)
    full = full_view_limits(rec)
    fig, axes = plt.subplots(1, 2, figsize=(14, 7))
    full_returns, near_lines = None, []
    for k, ax in enumerate(axes):
        for cx0, cy0, cx1, cy1 in lay["clears"]:
            ax.plot([cx0, cx1], [cy0, cy1], "-", c="0.85", lw=0.4, zorder=0)
        for nx0, ny0, nx1, ny1 in lay["near"]:
            (ln,) = ax.plot([nx0, nx1], [ny0, ny1], "-", c="red", lw=2.0, zorder=2)
            near_lines.append(ln)
        for key, colour, label in (("masked", "0.6", "masked"), ("returns", "red", "return")):
            if len(lay[key]):
                sc = ax.scatter(lay[key][:, 0], lay[key][:, 1], s=4, c=colour, label=label)
                if k == 0 and key == "returns":
                    full_returns = sc
        ax.plot([-rear, front, front, -rear, -rear], [-half, -half, half, half, -half], "b-", label="body outline")
        ax.plot([x0], [y0], "k+", ms=12)
        ax.set_aspect("equal")
        if k == 0:
            (xl, xh), (yl, yh) = full
            ax.set_title(f"the layer's whole range ({view:.1f} m)")
        else:
            xl, xh, yl, yh = -rear - 0.5, front + 0.5, -half - 0.5, half + 0.5
            ax.set_title("the body")
        ax.set_xlim(xl, xh)
        ax.set_ylim(yl, yh)
        ax.legend(loc="upper right")
    fig.suptitle(f"{rec['state']} {rec['end']}: height {rec['height_m'][0]:.4f}-{rec['height_m'][1]:.4f} m, "
                 f"{rec['scan']['returns_inside_body']} returns inside the body")
    fig.savefig(path, dpi=100)
    # what the full panel shows, read back from it (round 9 P3): its applied x range and the red points it plotted
    drawn = {"full_xlim": tuple(axes[0].get_xlim()), "returns": len(lay["returns"]), "clears": len(lay["clears"]),
             "near": len(lay["near"]),
             "near_lines": [tuple(tuple(map(float, pt)) for pt in ln.get_xydata()) for ln in near_lines
                            if ln.axes is not None],
             "full_return_points": ([] if full_returns is None
                                    else [tuple(map(float, pt)) for pt in full_returns.get_offsets()])}
    plt.close(fig)
    return drawn


def cmd_shot(args) -> int:
    try:
        rec, scans, evidence = endpoint(args.record, args.state, args.end, args.lidar_config, args.vehicle,
                                        args.layer_config)
    except Refused as err:
        return _refuse(err.why, **err.extra)
    out = Path(args.out)
    if rec["usable"]:
        # the picture first, whole, then the record naming it (Codex PR-c2 impl round 3 P1-2): the picture an operator
        # looks at is the one drawn for the scan this record pairs, or approve refuses. Drawn to this shot's own
        # temporary file, hashed from those bytes and published at a path named by that hash (round 5 P1): another
        # shot on the same --out publishes under its own name and never lends its picture to this record
        chosen = next(s for s in scans if s.recv_ns == rec["scan"]["recv_ns"])
        fd, tmp_png = tempfile.mkstemp(dir=out.parent, prefix=out.stem + ".", suffix=".drawing.png")
        os.close(fd)
        try:
            _picture(rec, chosen.scan, tmp_png, evidence)
            sha = hashlib.sha256(Path(tmp_png).read_bytes()).hexdigest()
            png = out.with_name(f"{out.stem}.{sha[:16]}.png")
            os.replace(tmp_png, png)
        except BaseException:
            with contextlib.suppress(FileNotFoundError):
                os.unlink(tmp_png)
            raise
        rec["picture"] = {"path": str(png.resolve()), "sha256": sha, "frame_sha256": rec["scan"]["frame_sha256"]}
    # pictures are never deleted here (Codex round 6 P2): named by their content, a late cleanup could remove the newest
    # record's; a record that pairs nothing names none, so a picture left beside it approves nothing
    _atomic_write(out, json.dumps(rec, indent=1) + "\n")
    print(json.dumps({"result": "usable" if rec["usable"] else "not_usable", "reason": rec["reason"],
                      "height_m": rec.get("height_m"), "out": str(out),
                      "picture": (rec.get("picture") or {}).get("path")}))  # the one to look at (round 7 P3)
    return 0 if rec["usable"] else 2


def _atomic_write(path: Path, text: str) -> None:
    fd, tmp = tempfile.mkstemp(dir=path.parent, prefix=path.name + ".", suffix=".tmp")
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as f:
            f.write(text)
        os.replace(tmp, path)
    except BaseException:
        with contextlib.suppress(FileNotFoundError):
            os.unlink(tmp)
        raise


def _num_or_null(text: str):
    return None if text == "null" else float(text)


def judged_again(stored_path, state: str, end: str, args) -> dict:
    """The endpoint record ``stored_path`` names, judged again from its observation record with the checks of now
    (Codex PR-c2 impl round 2 P1-3): Refused when that record is missing or changed, or when the stored file differs
    from what it gives -- an older tool's file, or one edited by hand, never approves."""
    stored = json.loads(Path(stored_path).read_text(encoding="utf-8"))
    obs = stored.get("observe_record") if isinstance(stored, dict) else None
    if not isinstance(obs, dict) or not obs.get("path") or not obs.get("sha256"):
        raise Refused("observe_record_missing", shot=str(stored_path))
    path = Path(obs["path"])
    if not path.is_file():
        path = Path(stored_path).resolve().parent / path.name  # the 4b folder moved as a whole
    if not path.is_file():
        raise Refused("observe_record_missing", shot=str(stored_path), record=obs["path"])
    raw = path.read_bytes()  # one read: hash-checked and judged as these bytes (round 3 P2-2)
    if hashlib.sha256(raw).hexdigest() != obs["sha256"]:
        raise Refused("observe_record_changed", shot=str(stored_path), record=str(path))
    rec, _, _ = endpoint(path, state, end, args.lidar_config, args.vehicle, args.layer_config, raw=raw)
    rec = json.loads(json.dumps(rec))  # as written
    keys = sorted(k for k in set(rec) | set(stored)
                  if k not in ("observe_record", "picture") and rec.get(k) != stored.get(k))
    if keys:
        raise Refused("shot_record_differs", shot=str(stored_path), keys=keys)
    if rec.get("usable"):  # the picture the operator saw is the one drawn for this very scan (round 3 P1-2)
        pic = stored.get("picture") if isinstance(stored.get("picture"), dict) else {}
        png = Path(pic.get("path") or "")
        if not png.is_file() and png.name:
            png = Path(stored_path).resolve().parent / png.name  # the 4b folder moved as a whole
        if (pic.get("frame_sha256") != rec["scan"]["frame_sha256"] or not png.is_file()
                or hashlib.sha256(png.read_bytes()).hexdigest() != pic.get("sha256")):
            raise Refused("picture_differs", shot=str(stored_path), picture=str(png))
        rec["picture"] = pic
    return rec


def cmd_approve(args) -> int:
    import yaml

    from forklift_core.live.real_layer import inside_free_gate_from

    path = Path(args.layer_config)
    with layer_lock(path):
        if not args.seen_clean:  # the operator's look comes first: nothing judged again without it
            return _refuse("not_seen_clean")
        try:
            low = judged_again(args.low, args.state, "low", args)
            high = judged_again(args.high, args.state, "high", args)
        except Refused as err:
            return _refuse(err.why, **err.extra)
        # the pictures looked at are the ones these records name (Codex round 6 P1): a shot taken again after the look
        # has a picture nobody has seen
        for end, rec_, looked in (("low", low, args.seen_clean[0]), ("high", high, args.seen_clean[1])):
            try:
                sha = hashlib.sha256(Path(looked).read_bytes()).hexdigest()
            except OSError:
                sha = None
            if sha is None or sha != (rec_.get("picture") or {}).get("sha256"):
                return _refuse("seen_picture_differs", end=end, seen=str(looked))
        approval, why = approve(args.state, low, high, seen_clean=True,
                                travel_height_m=args.travel_height_m, reading_error_m=args.reading_error_m,
                                speed_bound_mps=args.lift_speed_bound_mps)
        if why is not None:
            return _refuse(why)
        return _write_layer(path, args, approval, yaml, inside_free_gate_from)


def _write_layer(path: Path, args, approval: dict, yaml, inside_free_gate_from) -> int:
    text = path.read_text(encoding="utf-8")
    current = ((yaml.safe_load(text) or {}).get("grid") or {}).get("inside_free_observed")
    others = [s for s in STATES if s != args.state and isinstance(current, dict) and s in current]
    terms = {"lift_speed_bound_mps": args.lift_speed_bound_mps, "reading_error_m": args.reading_error_m}
    if others and any(current.get(k) != v for k, v in terms.items()):
        # the terms are the file's, common to both states: another state's range was proven with the ones written
        # (Codex PR-c2 impl round 3 P1-1) -- approve again with those, or both states anew
        return _refuse("error_terms_differ_from_approved_state", approved=others,
                       written={k: current.get(k) for k in terms}, asked=terms)
    mapping = layer_mapping(current, args.state, approval, lift_speed_bound_mps=args.lift_speed_bound_mps,
                            reading_error_m=args.reading_error_m)
    try:
        new_text = write_layer_text(text, mapping)
        parsed = yaml.safe_load(new_text)
        if parsed["grid"]["inside_free_observed"] != mapping:
            raise ValueError("the written mapping does not read back")
        inside_free_gate_from(parsed, counts_per_m=1.0, lidar_sha256=approval["binding"]["lidar_sha256"])
    except (ValueError, KeyError, TypeError, yaml.YAMLError) as err:  # never a file the operating reader refuses
        return _refuse("layer_file_not_written", error=str(err))
    _atomic_write(path, new_text)
    print(json.dumps({"result": "written", "state": args.state, "approval": approval, "layer": str(path)}))
    return 0


def cmd_capture(args) -> int:
    """One shot, one command: the observation run (DISARM only, the scan socket the SDK-source adapter sends to), then
    ``shot`` on its record. The record is kept beside the endpoint record."""
    folder = Path(args.dir)
    folder.mkdir(parents=True, exist_ok=True)
    stem = folder / f"{args.state}_{args.end}"
    record = stem.with_suffix(".jsonl")
    obs = [sys.executable, str(REPO / "tools" / "real_observe.py"), "--device", args.device, "--out", str(record),
           "--seconds", str(args.seconds), "--scan-socket", args.scan_socket, "--lidar-config", str(args.lidar_config),
           "--vehicle", str(args.vehicle), "--layer-config", str(args.layer_config)]
    done = subprocess.run(obs, check=False)
    if done.returncode != 0:
        return _refuse("observe_failed", exit=done.returncode, record=str(record))
    args.record, args.out = str(record), str(stem.with_suffix(".json"))
    return cmd_shot(args)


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
    c = sub.add_parser("capture", help="one observation run + its endpoint record (one command per shot)")
    c.add_argument("--device", required=True)
    c.add_argument("--scan-socket", required=True)
    c.add_argument("--state", required=True, choices=STATES)
    c.add_argument("--end", required=True, choices=ENDS)
    c.add_argument("--dir", required=True, help="the 4b folder: <state>_<end>.jsonl / .json and the picture <state>_<end>.<hash>.png (printed)")
    # 40 s: the observe run's rate guard verifies in about b / rho (10-20 s on the real link) and the shot needs it
    c.add_argument("--seconds", type=float, default=40.0)
    c.add_argument("--lidar-config", default=str(LIDAR))
    c.add_argument("--vehicle", default=str(VEHICLE))
    c.add_argument("--layer-config", default=str(LAYER))
    a = sub.add_parser("approve", help="a state's two endpoint records -> the layer file's mapping")
    a.add_argument("--state", required=True, choices=STATES)
    a.add_argument("--travel-height-m", required=True, type=float, help="the work sheet's travel height h for it")
    a.add_argument("--low", required=True)
    a.add_argument("--high", required=True)
    a.add_argument("--seen-clean", nargs=2, metavar=("LOW_PNG", "HIGH_PNG"),
                   help="the two picture files looked at: no beam left that only seems to pass a mast, fork or load "
                        "part (each must be the picture its record names)")
    a.add_argument("--lift-speed-bound-mps", required=True, type=_num_or_null, help="row 3b's bound, or null")
    a.add_argument("--reading-error-m", required=True, type=_num_or_null, help="row 3b's reading error, or null")
    a.add_argument("--layer-config", default=str(LAYER))
    a.add_argument("--lidar-config", default=str(LIDAR), help="as the shots (each is judged again)")
    a.add_argument("--vehicle", default=str(VEHICLE), help="as the shots (each is judged again)")
    return p


def main(argv=None) -> int:
    args = build_parser().parse_args(argv)
    return {"shot": cmd_shot, "capture": cmd_capture, "approve": cmd_approve}[args.cmd](args)


if __name__ == "__main__":
    sys.exit(main())
