"""Row 4b's endpoint records and approval (transport plan PR-c C-hw, Cx12-P2, Cx13-P2; docs/plans/2026-12-03-real-full-
pipeline.md 5.1 row 4b).

A shot is one observation record (``tools/real_observe.py --scan-socket``, DISARM-only, the A2M12 adapter on the SDK
source) taken with the truck still at one end of a cargo state's travel height (``h - 10`` or ``h + 10`` mm).
``shot_record`` takes the newest scan the operating ``to_layer_scan`` accepted (the SDK's first and last beam times;
the launcher's ``raw`` source has none) whose beam span the trusted STATEs bracket without a gap
(``inside_free_gate.sample_window``, the run-time gate's own rule), and writes the scan's hash and span, those STATEs
with their receipt times and delay bounds, the count-based heights they read and the identifiers the approval binds
to. A scan the operating layer would not place (``intake_refusal``, or no beam ``beam_evidence`` takes anything from,
with the layer file's own grid settings) pairs with nothing. ``approve`` writes a state's ``{lift_m, binding}`` only
from its two endpoint records: both usable, both seen clean by the operator and with no return inside the body
outline, the same identifiers and LiDAR hash, each near its end of the travel height. The range is what the readings
prove: the low shot's highest reading plus its band, the high shot's lowest minus its band (``height_bands``, the
run-time gate's own), and nothing when that leaves no range.
"""

from __future__ import annotations

import json
import math
import re
from collections import Counter
from dataclasses import dataclass

import numpy as np

from forklift_core.live.inside_free_gate import (
    BINDING_KEYS,
    LiftSample,
    count_height_m,
    height_bands,
    sample_window,
    span_margin,
)

STATES = ("unloaded", "loaded")
ENDS = ("low", "high")
MAX_GAP_S = 0.03  # the run-time gate's default STATE spacing (InsideFreeGate.max_gap_s)
END_TOL_M = 0.003  # a shot's heights within this of its end (h - 10 mm / h + 10 mm; Codex PR-c2 impl round 1 P1-3)
END_OFFSET_M = 0.010
_ID_KEYS = (("vehicle_calibration", "vehicle_calibration"), ("boot_id", "boot_id"),
            ("lift_origin_count", "origin"), ("lift_epoch", "epoch"))


@dataclass(frozen=True)
class ShotScan:
    """One recorded scan frame: its receipt time, id and frame hash, and the layer scan ``to_layer_scan`` made of it
    (seconds on the host's monotonic clock) or why it made none."""

    recv_ns: int
    scan_id: int | None
    frame_sha256: str
    scan: object | None
    why: str | None


def returns_inside_body(scan, mount, body) -> int:
    """Valid, unmasked returns within the height band whose point lies inside the body outline ``(front, rear,
    half_width)`` around the rear axle -- a part the self mask and height limit did not remove. ``mount``: lidar.yaml's
    ``(x, y, z, yaw)``."""
    front, rear, half = (float(v) for v in body)
    x0, y0, yaw = float(mount[0]), float(mount[1]), float(mount[3])
    r = np.asarray(scan.ranges_m, dtype=float)
    a = np.asarray(scan.angles_rad, dtype=float) + yaw
    lim = np.broadcast_to(np.asarray(scan.limit_m, dtype=float), r.shape) if scan.limit_m is not None else np.inf
    use = np.asarray(scan.valid, bool) & ~np.asarray(scan.self_hit, bool) & np.isfinite(r) & (r > 0) & (r <= lim)
    x, y = x0 + r * np.cos(a), y0 + r * np.sin(a)
    inside = use & (x >= -rear) & (x <= front) & (np.abs(y) <= half)
    return int(np.count_nonzero(inside))


def _sample_row(s) -> dict:
    return {"rx_s": s.rx_s, "delay_s": s.delay_s, "boot_id": s.boot_id, "vehicle_calibration": s.vehicle_calibration,
            "count": s.count, "origin": s.origin, "epoch": s.epoch, "status": s.status, "age_us": s.age_us,
            "mcu_time_us": s.mcu_time_us, "slot": s.slot,
            **({"age_scale": s.age_scale} if s.age_scale != 1.0 else {})}


def layer_evidence(layer_cfg: dict) -> tuple:
    """``(sensors, grid_config)``: the operating layer's checked sensors and the grid settings ``beam_evidence`` reads,
    from the layer file as the run reads it (``real_run.real_layer_cfg``: the LiDAR mount from lidar.yaml)."""
    from forklift_core.live.real_layer import _checked_sensors, evidence_config
    from forklift_core.live.real_run import _layer_sensors

    return _checked_sensors(_layer_sensors(layer_cfg)), evidence_config(layer_cfg)


def layer_refusal(scan, evidence) -> str | None:
    """Why the operating layer would not place the scan, or None: its structural refusal, or ``empty_scan`` when no
    beam marks or clears anything (``scans_empty``) -- the layer's own functions on its own settings (Codex PR-c2 impl
    round 2 P1-2)."""
    from forklift_core.live.real_layer import beam_evidence, intake_refusal

    sensors, grid_config = evidence
    why = intake_refusal(scan, sensors)
    if why is not None:
        return why
    return None if beam_evidence(scan, grid_config, sensors[scan.sensor][1]).any() else "empty_scan"


def _judge(sc: ShotScan, samples, board_calibration, evidence):
    if sc.scan is None:
        return None, sc.why or "no_layer_scan"
    why = layer_refusal(sc.scan, evidence)
    if why is not None:
        return None, why
    m = span_margin(sc.scan)
    window, why = sample_window(samples, float(sc.scan.first_s) - m, float(sc.scan.last_s) + m, MAX_GAP_S)
    if why is not None:
        return None, why
    if not all(s.usable() for s in window):
        return None, "sample"
    if len({tuple(getattr(s, attr) for _k, attr in _ID_KEYS) for s in window}) != 1:
        return None, "identifiers_changed"
    if int(window[0].vehicle_calibration) != int(board_calibration):
        return None, "vehicle_file_differs_from_board"
    return window, None


def shot_record(scans, samples, *, state: str, end: str, counts_per_m: float | None, lidar_sha256: str, mount,
                body, board_calibration: int, evidence) -> dict:
    """The endpoint record of one shot (see the module text); ``usable`` False with the newest scan's ``reason`` when
    no scan pairs. ``refused`` counts the reasons of the newer scans passed over. ``board_calibration``: the short
    calibration id (``calibration_id[:8]``) of the vehicle file whose ``counts_per_m`` converts the heights -- the
    STATEs must carry the same, else the heights are another calibration's. ``evidence``: ``layer_evidence`` of the
    operating layer file."""
    if state not in STATES or end not in ENDS:
        raise ValueError(f"state must be one of {STATES} and end one of {ENDS}")
    rec = {"t": "inside_free_4b_shot", "state": state, "end": end, "usable": False, "reason": None,
           "counts_per_m": counts_per_m, "board_calibration": int(board_calibration), "body": list(body), "mount": list(mount), "refused": {}}
    if counts_per_m is None:
        rec["reason"] = "counts_per_m_unmeasured"
        return rec
    refused: Counter = Counter()
    first_reason = None
    for sc in sorted(scans, key=lambda x: x.recv_ns, reverse=True):
        window, why = _judge(sc, samples, board_calibration, evidence)
        if why is not None:
            refused[why] += 1
            first_reason = first_reason or why
            continue
        heights = [count_height_m(s.count, s.origin, counts_per_m) for s in window]
        w0 = window[0]
        rec.update(usable=True, scan={"recv_ns": sc.recv_ns, "scan_id": sc.scan_id, "frame_sha256": sc.frame_sha256,
                                      "first_s": float(sc.scan.first_s), "last_s": float(sc.scan.last_s),
                                      "beams": len(sc.scan.ranges_m),
                                      "returns_inside_body": returns_inside_body(sc.scan, mount, body)},
                   states=[_sample_row(s) for s in window], height_m=[min(heights), max(heights)],
                   binding={**{k: int(getattr(w0, attr)) for k, attr in _ID_KEYS}, "lidar_sha256": lidar_sha256})
        break
    else:
        rec["reason"] = first_reason or "no_scan"
    rec["refused"] = dict(refused)
    return rec


def _window(rec: dict) -> list:
    """A shot record's STATEs back as the gate's samples."""
    return [LiftSample(rx_s=float(s["rx_s"]), delay_s=None if s["delay_s"] is None else float(s["delay_s"]),
                       boot_id=int(s["boot_id"]), vehicle_calibration=int(s["vehicle_calibration"]),
                       count=int(s["count"]), origin=int(s["origin"]), epoch=int(s["epoch"]), status=int(s["status"]),
                       age_us=int(s["age_us"]), mcu_time_us=s["mcu_time_us"], slot=s["slot"],
                       age_scale=float(s.get("age_scale", 1.0))) for s in rec["states"]]


def approve(state: str, low: dict, high: dict, *, seen_clean: bool, travel_height_m: float,
            reading_error_m: float | None, speed_bound_mps: float | None):
    """``({"lift_m": [lo, hi], "binding": {...}}, None)`` or ``(None, why)``. Each shot's heights must lie within
    ``END_TOL_M`` of its end around ``travel_height_m`` (the work sheet's h): two ordered shots far from h prove
    nothing about the heights the run travels at. ``reading_error_m`` / ``speed_bound_mps``: row 3b's terms, the same
    the layer file's mapping gives the run-time gate; without both nothing is proven."""
    if not seen_clean:
        return None, "not_seen_clean"
    for rec, end in ((low, "low"), (high, "high")):
        if rec.get("state") != state or rec.get("end") != end:
            return None, "shot_state_or_end"
    if not (low.get("usable") is True and high.get("usable") is True):
        return None, "shot_not_usable"
    if low["scan"]["returns_inside_body"] or high["scan"]["returns_inside_body"]:
        return None, "returns_inside_body"
    if low["binding"] != high["binding"] or set(low["binding"]) != set(BINDING_KEYS):
        return None, "binding_differs"
    h = float(travel_height_m)
    for rec, end, why in ((low, -1, "low_end_off_target"), (high, 1, "high_end_off_target")):
        target = h + end * END_OFFSET_M
        if not all(abs(float(v) - target) <= END_TOL_M for v in rec["height_m"]):
            return None, why
    if reading_error_m is None or speed_bound_mps is None:
        return None, "error_terms_unmeasured"
    lo = max(h + b for h, b in height_bands(_window(low), low["counts_per_m"], reading_error_m, speed_bound_mps))
    hi = min(h - b for h, b in height_bands(_window(high), high["counts_per_m"], reading_error_m, speed_bound_mps))
    if not lo < hi:
        return None, "no_proven_range"
    return {"lift_m": [lo, hi], "binding": dict(low["binding"])}, None


def layer_mapping(current, state: str, approval: dict, *, lift_speed_bound_mps, reading_error_m) -> dict:
    """``grid.inside_free_observed`` with ``state``'s approval set (the other state's kept from ``current`` when it is
    already the 4b mapping; a plain boolean starts a new one)."""
    for name, v in (("lift_speed_bound_mps", lift_speed_bound_mps), ("reading_error_m", reading_error_m)):
        if v is not None and not (isinstance(v, (int, float)) and math.isfinite(v) and v >= 0):
            raise ValueError(f"{name} must be a non-negative number or null")
    out = {k: v for k, v in current.items() if k in STATES} if isinstance(current, dict) else {}
    out[state] = {"lift_m": [float(x) for x in approval["lift_m"]], "binding": dict(approval["binding"])}
    return {"lift_speed_bound_mps": lift_speed_bound_mps, "reading_error_m": reading_error_m, **out}


_LINE = re.compile(r"^(?P<indent>[ ]+)inside_free_observed:[^\n]*$", re.MULTILINE)


def write_layer_text(text: str, mapping: dict) -> str:
    """The layer file's text with its one ``inside_free_observed:`` line replaced by the mapping (JSON flow form, a
    YAML subset); every other line and comment kept. Not exactly one such line -> ValueError."""
    found = list(_LINE.finditer(text))
    if len(found) != 1:
        raise ValueError(f"expected one inside_free_observed line, found {len(found)}")
    m = found[0]
    rest = text[m.end():].lstrip("\n").split("\n", 1)[0]
    value = m.group(0).split(":", 1)[1].split("#", 1)[0].strip()
    if not value or (rest.strip() and len(rest) - len(rest.lstrip(" ")) > len(m.group("indent"))):
        raise ValueError("inside_free_observed spans several lines: edit it to one line first")
    line = f"{m.group('indent')}inside_free_observed: {json.dumps(mapping, sort_keys=True)}"
    return text[:m.start()] + line + text[m.end():]
