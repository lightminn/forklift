"""Physical Hybrid A* pallet transport using official warehouse props.

Run with Isaac Sim's Python after installing forklift-core in that environment.
All pose feedback is simulator ground truth; configuration is synthetic. Camera
output is 60fps by default, and the floor destination is marked by a green ring.
"""

import argparse
import hashlib
import importlib.util
import itertools
import json
import collections
import contextlib
import copy
import math
import random
import os
import subprocess
import sys
import time
import traceback
from dataclasses import asdict, replace
from pathlib import Path

import numpy as np

if str(Path(__file__).resolve().parent) not in sys.path:  # run through runpy or imported: its sibling modules too
    sys.path.insert(0, str(Path(__file__).resolve().parent))
from frame_sync import FrameSync  # noqa: E402
from isaac_plant import IsaacPlant  # noqa: E402
from frame_sync import rgba_of as frame_sync_rgba  # noqa: E402
import path_overlay  # noqa: E402

from forklift_core import determinism
from forklift_core.safety.truth_access import SafetySpeed  # sim-to-real 4d-1

EXIT_CLEARANCE_M = 0.08
RUNNER_STARTED_MONO = time.monotonic()  # B-P2c: the process's start, as near as the runner can tell
# Deterministic-run plan D1: every camera read brought to its step's time (a no-op unless --deterministic).
frame_sync = FrameSync()


# Braking into the mid-approach standing frame (a planned stop).
MID_STILL_DECEL_MPS2 = 0.8
# Pull-away limit for the wheel target with the obstacle layer acting.
COMMAND_ACCEL_MPS2 = 0.8
# Plan D4 delta (2026-10-06, user decision): a leg whose blocked-path replan
# fails backs off this far, this slowly, at most this many times, then replans.
BACKOFF_M = 0.30
BACKOFF_SPEED_MPS = 0.15
BACKOFF_PER_LEG = 2
# Obstacle recovery v4 (docs/plans/2026-10-04-lidar-obstacle-map.md, "장애물 복구–허가 정합 설계 4판"):
# straight escapes per leg, a budget apart from the backoffs.
ESCAPE_PER_LEG = 2
# Plan D8b dwells: the wheel drives are velocity drives (stiffness 0, damping 20), which
# let a standing truck roll on (confirmation matrix 1968 seed 5: 0.1-0.15 mm/s through a
# 2 s stand); during a dwell they get this stiffness (N m/rad) around the angle they
# stopped at, under the same torque limit, and their own gains back on release.
DWELL_WHEEL_KP = 2000.0
# The second docking round stops this far before the goal (dock_at_delivery_straight).
ROUND2_KEEP_M = 0.6
# An observation waypoint missed by at most this much, standing, is arrival.
OBSERVE_ARRIVAL_M = 0.10
OBSERVE_ARRIVAL_YAW_RAD = 0.10


def parse_bounds_pair(text: str, name: str, upper: tuple[float, float]) -> tuple[float, float]:
    """'M,RAD' as two finite numbers, each in (0, its upper bound]; ValueError otherwise."""
    parts = str(text).split(",")
    if len(parts) != 2:
        raise ValueError(f"{name} takes M,RAD (two numbers), got {text!r}")
    try:
        m, rad = float(parts[0]), float(parts[1])
    except ValueError:
        raise ValueError(f"{name} takes M,RAD (two numbers), got {text!r}") from None
    if not (math.isfinite(m) and math.isfinite(rad) and 0.0 < m <= upper[0] and 0.0 < rad <= upper[1]):
        raise ValueError(f"{name} must be finite, in (0, {upper[0]}] m and (0, {upper[1]}] rad, got {text!r}")
    return m, rad


def near_observe_arrival_of(args):
    """K1's narrow near-leg bounds, or None (absent, or a record from before the option)."""
    text = getattr(args, "near_observe_arrival", None)
    if text is None:
        return None
    return parse_bounds_pair(text, "--near-observe-arrival", (OBSERVE_ARRIVAL_M, OBSERVE_ARRIVAL_YAW_RAD))
# EPAL 6 fork spacing plan, fix A: an observe cusp reached inside its window but missed in heading by
# 0.05-0.08 rad holds; once standing it is released when the next leg's judgement (cusp_stall.judge
# with these limits for that cusp only) passes, else it fails as before.
CUSP_HEADING_HOLD_RAD = 0.08
CUSP_HEADING_HOLD_POSITION_M = 0.03
# Fix A holds observe cusps; (A') adds the return (unloaded, no other cusp heading recovery).
CUSP_HEADING_HOLD_PHASES = ("observe", "return_home")
# EPAL 6 fork spacing plan, fix (1) after the S4 result: the observe replans (a leg judged out of heading
# at a cusp or its end, or stalled at a cusp) are budgeted per observe leg, not per run -- the far
# observation leg has this many, and each near-leg installation (the first near leg, the one after a
# retry's or a realignment's re-observation) opens its own. Both S4 failures of this kind were on a
# near leg whose run had spent the budget before it.
OBSERVE_REPLANS_PER_LEG = 2
# Persistent console plan D15: a live stand while holding starts once the applied wheel speed has been zero this many
# physics steps (0.2 s at 120 Hz); from there the hold's dead reckoning counts the stand's net displacement.
LIVE_STAND_STEPS = 24


def same_path(new, current, remaining_m: float, tol_m: float = 0.01, yaw_tol_rad: float = 0.02) -> bool:
    """True when a replan returns the path the truck is already on: every new
    pose lies within tol_m of the current path's remaining part, measured to
    its segments, not its samples (Codex checkpoint 8: the same straight
    sampled from another start read as different), with the heading within
    yaw_tol_rad and the lengths within 2 tol_m (plan D4: that is a wait). Only
    a near-identical path: a 2.5 cm detour already misses the cells that block
    the old one (Codex checkpoint 7 P2), so it must not be thrown away."""
    a = np.asarray(new.poses, dtype=float)
    b = np.asarray(current.poses, dtype=float)
    if len(a) < 2 or len(b) < 2:
        return False
    seg = np.hypot(*np.diff(b[:, :2], axis=0).T)
    from_end = np.concatenate((np.cumsum(seg[::-1])[::-1], [0.0]))
    keep = from_end <= remaining_m + 2 * tol_m
    first = max(int(np.argmax(keep)) - 1, 0)  # the segment the truck is on
    b = b[first:]
    length = float(np.sum(np.hypot(*np.diff(a[:, :2], axis=0).T)))
    if len(b) < 2 or abs(length - remaining_m) > 2 * tol_m:
        return False
    p0, p1 = b[:-1, :2], b[1:, :2]
    v = p1 - p0
    vv = np.maximum(np.sum(v * v, axis=1), 1e-12)
    rel = a[:, None, :2] - p0[None]
    u = np.clip(np.sum(rel * v[None], axis=2) / vv[None], 0.0, 1.0)
    near = p0[None] + u[..., None] * v[None]
    d = np.hypot(*(a[:, None, :2] - near).transpose(2, 0, 1))
    k = np.argmin(d, axis=1)
    yaw_b = b[:-1, 2][k]
    dyaw = np.abs(np.arctan2(np.sin(a[:, 2] - yaw_b), np.cos(a[:, 2] - yaw_b)))
    return bool(np.all(d[np.arange(len(a)), k] <= tol_m) and np.all(dyaw <= yaw_tol_rad))


def box_meets_obb(box_centre, box_half, obb_centre, obb_axes, obb_half) -> bool:
    """Closed overlap of an axis-aligned box and an oriented box (15-axis SAT):
    touching counts. obb_axes holds the oriented box's unit axes as columns."""
    a_half = np.asarray(box_half, dtype=float)
    b_half = np.asarray(obb_half, dtype=float)
    rot = np.asarray(obb_axes, dtype=float)  # A <- B
    t = np.asarray(obb_centre, dtype=float) - np.asarray(box_centre, dtype=float)
    abs_rot = np.abs(rot) + 1e-12
    for i in range(3):  # the box's axes
        if abs(t[i]) > a_half[i] + abs_rot[i] @ b_half:
            return False
    for j in range(3):  # the oriented box's axes
        if abs(t @ rot[:, j]) > a_half @ abs_rot[:, j] + b_half[j]:
            return False
    for i in range(3):  # cross products of the two
        for j in range(3):
            i1, i2 = (i + 1) % 3, (i + 2) % 3
            j1, j2 = (j + 1) % 3, (j + 2) % 3
            ra = a_half[i1] * abs_rot[i2, j] + a_half[i2] * abs_rot[i1, j]
            rb = b_half[j1] * abs_rot[i, j2] + b_half[j2] * abs_rot[i, j1]
            if abs(t[i2] * rot[i1, j] - t[i1] * rot[i2, j]) > ra + rb:
                return False
    return True


def load_perception_module(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


DOCKING_RETRY = load_perception_module(
    "run_transport_docking_retry", Path(__file__).with_name("docking_retry.py")
)
pocket_recorder = load_perception_module(
    "run_transport_pocket_frame_recorder", Path(__file__).with_name("pocket_frame_recorder.py")
)
near_tracking = load_perception_module(
    "run_transport_near_tracking", Path(__file__).with_name("near_tracking.py")
)
CUSP_HOLD = load_perception_module(
    "run_transport_cusp_heading_hold", Path(__file__).with_name("cusp_heading_hold.py")
)
CAMERA_CALIBRATION = load_perception_module(
    "run_transport_camera_calibration",
    Path(__file__).with_name("camera_calibration.py"),
)
MISSION_VIEWS = load_perception_module(
    "run_transport_mission_views", Path(__file__).with_name("mission_views.py")
)
G2 = load_perception_module(
    "run_transport_g2_records", Path(__file__).with_name("g2_records.py")
)
ESTOP = load_perception_module(
    "run_transport_estop_probe", Path(__file__).with_name("estop_probe.py")
)


def _finite_record(value: object, path: str, found: list[str], open_: set[int]) -> object:
    """A copy of a record with each non-finite float value as None (its path in ``found``); anything else as it was.
    Values only: a non-finite dict key stays and fails the encoding as before. A container met again inside itself
    raises json's own circular-reference ValueError, as the strict encoding does (Codex P3)."""
    if isinstance(value, np.ndarray):
        value = value.tolist()
    elif isinstance(value, np.generic):
        value = value.item()
    if isinstance(value, float):
        if math.isfinite(value):
            return value
        found.append(path or "$")
        return None
    if isinstance(value, (dict, list, tuple)):
        if id(value) in open_:
            raise ValueError("Circular reference detected")
        open_.add(id(value))
        try:
            if isinstance(value, dict):
                return {k: _finite_record(v, f"{path}.{k}", found, open_) for k, v in value.items()}
            return [_finite_record(v, f"{path}[{i}]", found, open_) for i, v in enumerate(value)]
        finally:
            open_.discard(id(value))
    return value


def record_json(value: object, *, indent: int | None = None, strict: bool = False,
                non_finite: list[str] | None = None) -> str:
    """Encode simulator numerical records without coercing numbers to strings.

    A record with a non-finite float (a timed-out rollout's NaN error, for one) is written with that value as null
    instead of failing the write -- V3 ddc_on_v3a_line_2_s8 lost its result.json that way (#309; lead 2026-11-05).
    The strict encoding is tried first, so a finite record's text is byte for byte what it always was; the paths
    made null go to stderr as one RECORD_NON_FINITE line and, when given, into ``non_finite`` (a caller whose
    verdict read the failed write keeps it that way). strict=True refuses NaN/inf as before, for a caller that reads
    the refusal (verify_perception_camera's setting probe)."""

    def native(value: object) -> object:
        if isinstance(value, np.ndarray):
            return value.tolist()
        if isinstance(value, np.generic):
            return value.item()
        raise TypeError(f"Unsupported record type: {type(value).__name__}")

    try:
        return json.dumps(value, default=native, indent=indent, allow_nan=False)
    except ValueError as exc:
        if strict or "Out of range float values" not in str(exc):
            raise
    found: list[str] = []
    text = json.dumps(_finite_record(value, "", found, set()), default=native, indent=indent, allow_nan=False)
    if non_finite is not None:
        non_finite.extend(found)
    print(f"RECORD_NON_FINITE {len(found)} {' '.join(found[:8])}{' ...' if len(found) > 8 else ''}",
          file=sys.stderr, flush=True)
    return text


def camera_hz(value: str) -> int:
    """Camera sample period must divide the 120Hz physics time step."""
    rate = int(value)
    if rate <= 0 or 120 % rate:
        raise argparse.ArgumentTypeError(
            "camera frequency must be positive and divide 120"
        )
    return rate


def quarter_vector(value: str) -> tuple[float, float, float]:
    """Parse one finite world-space camera point."""
    try:
        parts = tuple(float(part) for part in value.split(","))
    except ValueError as exc:
        raise argparse.ArgumentTypeError("quarter point needs X,Y,Z floats") from exc
    if len(parts) != 3 or not all(math.isfinite(part) for part in parts):
        raise argparse.ArgumentTypeError(
            "quarter point needs three finite X,Y,Z floats"
        )
    return parts


def _finite_triple(value: str) -> tuple[float, float, float]:
    """Parse one finite x,y,yaw pose (B-P2 --start-pose)."""
    try:
        parts = tuple(float(part) for part in value.split(","))
    except ValueError as exc:
        raise argparse.ArgumentTypeError("a pose needs x,y,yaw floats") from exc
    if len(parts) != 3 or not all(math.isfinite(part) for part in parts):
        raise argparse.ArgumentTypeError("a pose needs three finite x,y,yaw floats")
    return parts


def _pose_bounds(value: str):
    """Parse the unconfirmed position check's development values (docs/plans/2026-11-02-unconfirmed-runner.md 0):
    JSON {"odom": [a, b, c, e], "e_still": [m, rad], "e_slam": [m, rad], "e_window": [m, rad],
    "e_release": [m, rad]} inline or in a file."""
    from forklift_core.localization.pose_check import Bounds

    try:
        text = Path(value).read_text() if not value.lstrip().startswith("{") and Path(value).is_file() else value
        data = json.loads(text)
        return Bounds(odom=tuple(float(v) for v in data["odom"]), e_still=tuple(float(v) for v in data["e_still"]),
                      e_slam=tuple(float(v) for v in data["e_slam"]), e_window=tuple(float(v) for v in data["e_window"]),
                      e_release=tuple(float(v) for v in data["e_release"]))
    except (OSError, ValueError, KeyError, TypeError) as exc:
        raise argparse.ArgumentTypeError(f"--pose-check-bounds: {exc}") from exc


def _correction_inject(value: str) -> tuple:
    """A correction offset and when (plan 2026-11-07-unconfirmed-monitor-revision 2 D): "x,y,yaw,sim_s", and with
    ",hold" not before the tracker is holding."""
    fields = value.split(",")
    wait = ("hold",) if fields[-1] == "hold" else ()
    try:
        parts = tuple(float(v) for v in fields[: len(fields) - len(wait)])
    except ValueError as exc:
        raise argparse.ArgumentTypeError("--correction-inject takes x,y,yaw,sim_s[,hold]") from exc
    if len(parts) != 4 or not all(math.isfinite(v) for v in parts):
        raise argparse.ArgumentTypeError("--correction-inject takes four finite numbers: x,y,yaw,sim_s[,hold]")
    return parts + wait


# F2 compliant tyre contact (docs/validation/2026-11-18-f2-i-reregistration.md, user decision 2026-11-18: on by default in
# the launchers, the runner's default stays off): the tyre colliders' compliant contact, scene.py's tyre material. The
# values are estimates, validated at 120 Hz only (the runner requires 120 Hz outside a --steering-probe check).
TYRE_CONTACT = {"f2": {"tyre_contact_stiffness_n_per_m": 140000.0, "tyre_contact_damping_n_s_per_m": 108.5}}
TYRE_CONTACT_KEYS = ("tyre_contact_stiffness_n_per_m", "tyre_contact_damping_n_s_per_m", "contact_stiffness_n_per_m")


def apply_tyre_contact(settings: dict, tyre: str) -> dict:
    """The settings with the named tyre contact on (user decision 2026-11-18); ``off``: unchanged (the same object).
    Refused over a contact the settings set themselves, and outside 120 Hz (the only rate F2 was validated at)."""
    if tyre == "off":
        return settings
    if tyre not in TYRE_CONTACT:
        raise ValueError(f"--tyre-contact {tyre}: one of off, {', '.join(TYRE_CONTACT)}")
    clash = [k for k in TYRE_CONTACT_KEYS if k in settings]
    if clash:
        raise ValueError(f"--tyre-contact {tyre}: the settings already set {', '.join(clash)}")
    if settings.get("physics_hz") != 120:
        raise ValueError(f"--tyre-contact {tyre} is validated at 120 Hz only")
    return {**settings, **TYRE_CONTACT[tyre]}


def _short_cusp_arc(value: str) -> tuple:
    """--short-cusp-arc L,P (plan 2026-11-16-aisle-short-cusp-arc): two positive finite metres."""
    try:
        parts = tuple(float(v) for v in value.split(","))
    except ValueError as exc:
        raise argparse.ArgumentTypeError("--short-cusp-arc takes L,P in metres") from exc
    if len(parts) != 2 or not all(math.isfinite(v) and v > 0 for v in parts):
        raise argparse.ArgumentTypeError("--short-cusp-arc takes two positive finite numbers L,P")
    return parts


def _reloc_inject(value: str) -> str:
    """A wrong-estimate injection's kind (plan 2026-11-06-unconfirmed-validation 1.2)."""
    import reloc_phase

    if value not in reloc_phase.INJECT_KINDS:
        raise argparse.ArgumentTypeError(f"--reloc-inject takes one of {', '.join(reloc_phase.INJECT_KINDS)}")
    return value


@contextlib.contextmanager
def permission_kept(permission):
    """A check that leaves the permit as it found it: the start-band release's anchor and counts a walk may change are
    put back (plan 2026-11-06-unconfirmed-validation 1.1: the check writes nothing the control path reads)."""
    kept = copy.deepcopy((permission.release_anchor, permission.release_stats))
    try:
        yield permission
    finally:
        permission.release_anchor, permission.release_stats = kept


def quarter_focal(value: str) -> float:
    """Parse a positive finite focal length for Camera.set_focal_length."""
    try:
        focal = float(value)
    except ValueError as exc:
        raise argparse.ArgumentTypeError("quarter focal must be positive") from exc
    if not math.isfinite(focal) or focal <= 0:
        raise argparse.ArgumentTypeError("quarter focal must be positive and finite")
    return focal


def load_mission_schedule(path: Path) -> tuple[list[tuple[float, str]], list[tuple[float, float, str]]]:
    """M-a3: the command schedule file -- (loop time, command) sorted by time, only pause, resume and cancel (the
    run submits its own mission); and the stop kinds by loop-time interval [from, to), controlled or preempt, as the
    arbiter will give them (plan E7)."""
    data = json.loads(Path(path).read_text())
    if not isinstance(data, dict) or set(data) - {"commands", "stop_kinds"}:
        raise ValueError("expected {\"commands\": [...], \"stop_kinds\": [...]}")
    kinds = []
    for row in data.get("stop_kinds", []):
        from_, to_, kind_ = row.get("from"), row.get("to"), row.get("kind")
        if not all(isinstance(v, (int, float)) and math.isfinite(v) for v in (from_, to_)) or not 0 <= from_ < to_:
            raise ValueError(f"a stop kind needs finite loop times 0 <= from < to: {row}")
        if kind_ not in ("controlled", "preempt"):
            raise ValueError(f"stop kind must be controlled or preempt: {row}")
        kinds.append((float(from_), float(to_), kind_))
    kinds.sort()
    for (_, end_a, _), (start_b, _, _) in zip(kinds, kinds[1:]):
        if start_b < end_a:
            raise ValueError("stop kind intervals must not overlap")
    out = []
    for row in data.get("commands", []):
        t_, command_ = row.get("t"), row.get("command")
        if not isinstance(t_, (int, float)) or not math.isfinite(t_) or t_ < 0:
            raise ValueError(f"command time must be a finite loop time >= 0: {row}")
        if command_ not in ("pause", "resume", "cancel"):
            raise ValueError(f"command must be pause, resume or cancel: {row}")
        out.append((float(t_), command_))
    return sorted(out, key=lambda r: r[0]), sorted(kinds)


def arguments() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--base-scene", required=True)
    parser.add_argument("--pallet-urdf", type=Path, required=True)
    parser.add_argument("--pallet-geometry", type=Path, required=True)
    # Required: the base scene's truck and this URDF are checked against each
    # other, so neither may be picked silently.
    parser.add_argument("--forklift-urdf", type=Path, required=True)
    parser.add_argument("--settings", type=Path, required=True)
    parser.add_argument(
        "--delivery-straight-m",
        type=float,
        default=0.70,
        help="Length of the final delivery straight (plan v3.8: 1.5 for the "
        "docking runs and their ground-truth controls; 0.70 is the recorded default).",
    )
    parser.add_argument(
        "--alignment-straight-m",
        type=float,
        default=0.80,
        help="Length of the final approach straight; the near capture happens at "
        "its start (priority-5 D5: 2.1 puts the carriage camera 2.59 m from the "
        "face, enough for the depth pocket check).",
    )
    parser.add_argument(
        "--withdrawal-m",
        type=float,
        default=0.55,
        help="Reverse distance after the drop. Priority-5 L3c uses 0.75: at 0.55 the "
        "blade tips end 0.19 m from the pallet face, inside its grid swelling, and "
        "the stop envelope beside them holds every return start.",
    )
    parser.add_argument(
        "--pocket-check",
        action="store_true",
        help="Priority-5 D5 depth pocket check: the drive permission also acts on "
        "the approach straight and the insertion, waiving the grid inside the "
        "estimated pallet's region only where depth certified the truck's stop.",
    )
    parser.add_argument(
        "--record-pocket-frames",
        action="store_true",
        help="Plan D8b: create the near-field depth camera (also without --pocket-check), "
        "read it on the D5 cadence after the near capture and keep every read (float32 "
        "depth, stamp, fabric frame, read time, label) with the truth of every physics "
        "tick, in <output>/pocket_frames. Needs --slam-feedback.",
    )
    parser.add_argument(
        "--record-dwell-gaps",
        type=pocket_recorder.parse_gaps,
        default=None,
        metavar="D1,D2,...",
        help="Plan D8b calibration dwells: stand 2 s at the start of the approach "
        "straight, at each of these control-estimated camera-face distances (m, "
        "decreasing) and after the approach arrives. Needs --record-pocket-frames.",
    )
    parser.add_argument(
        "--measure-safety-stops-m",
        type=pocket_recorder.parse_gaps,
        default=None,
        metavar="D1,D2,...",
        help="Plan D8 S4a-1 ⓪: scheduled safety stops on the approach straight -- command "
        "zero at once, steering held, no wheel lock, released 0.5 s after the stop detector "
        "first sees the truck stand, then a slewed restart -- at each of these "
        "control-estimated camera-face distances (m, decreasing). Needs "
        "--record-pocket-frames; not with --record-dwell-gaps.",
    )
    parser.add_argument(
        "--near-tracking",
        action="store_true",
        help="Plan D8 S4a: track the pockets from the near capture with the D8c 3판 tracker "
        "and stop on its events and the travel budget (stops before phase transitions, "
        "terminal stops end the run once standing). Needs --slam-feedback, the measured "
        "bounds' conditions (refused as near_field_contract otherwise) and "
        "--near-drive-terms. Off: the run is unchanged.",
    )
    parser.add_argument(
        "--near-tracking-stop-at",
        choices=("insert",),
        default=None,
        help="Plan D8 S4a-1: end the run where the approach arrives (before the insertion); "
        "without it the mission runs on with S4a-2's protection.",
    )
    parser.add_argument(
        "--insert-depth-check",
        choices=("off", "observe", "redrive"),
        default="off",
        help="Stage B2a (docs/plans/2026-12-10-insert-depth-lidar-check.md): at each insertion's end, measure the "
        "depth reached from two LiDAR scans and record / warn the verdict; the motion is unchanged. Needs "
        "--slam-feedback; batch runs only. redrive (stage B2b): a shortfall is driven again, at most twice, from the "
        "same P0 -- not with --near-tracking, --pocket-check or a raised job.",
    )
    parser.add_argument(
        "--near-inject",
        choices=("correction", "mismatch"),
        default=None,
        help="Plan D8 S4c-1: bias the far and near captures before the tracker is built -- "
        "correction: their planning targets only (the tracker starts from the raw "
        "observation); mismatch: the observations too. Needs --near-tracking and exactly one "
        "of --near-inject-lateral-m / --near-inject-yaw-rad.",
    )
    parser.add_argument(
        "--near-inject-lateral-m",
        type=float,
        default=0.0,
        help="Plan D8 S4c-1: the bias across the pallet's insertion axis (left +), m.",
    )
    parser.add_argument(
        "--near-inject-yaw-rad",
        type=float,
        default=0.0,
        help="Plan D8 S4c-1: the bias turning the pallet about its centre, rad.",
    )
    parser.add_argument(
        "--near-capture-redraw",
        choices=("on", "off", "always"),
        default="on",
        help="Plan D8 S4c-3 (test only): off skips stage 1 so a refused near capture goes to "
        "the stage-2 realignment (needs --near-tracking). always (plan 2026-10-21 task B): as on with the "
        "near-field tracking, and without it a refused near capture is re-drawn too (no correction points "
        "to check there) instead of ending the run.",
    )
    parser.add_argument(
        "--near-capture-box-yaw-rad",
        type=float,
        default=0.05,
        help="Plan D8 S4c-3 (test only): the near capture's own heading box, narrower than the "
        "0.05 rad default to send near captures to the stage-1 re-draw in a smoke. (0, 0.05]. "
        "Needs --near-tracking or --near-capture-redraw always.",
    )
    parser.add_argument(
        "--near-capture-redraw-lateral-m",
        type=float,
        default=0.05,
        help="Plan 2026-10-22 task D: the untracked near re-draw's lateral box (redraw_docking max_lateral_m), "
        "[0.05, 0.10] m; the heading box, the dry runs and the collision checks are unchanged. Needs "
        "--near-capture-redraw always without --near-tracking (no correction point follows there).",
    )
    parser.add_argument(
        "--near-capture-expected",
        choices=("off", "on"),
        default="off",
        help="Plan 2026-10-22 task A: on -- the near capture's detector keeps only candidates within 0.20 m and 15 deg "
        "of the planned pickup (in the capture's control base) and selects among them as before; none inside is "
        "no_pallet:no_expected_candidate. Continuity of the far choice, not identity. Needs --use-perception and "
        "--planning-target perception.",
    )
    parser.add_argument(
        "--near-capture-lower",
        choices=("gate", "waive_far_confirmed", "waive"),
        default="gate",
        help="Plan 2026-10-22 task C (user decision 2026-10-22, conditional): waive_far_confirmed -- a near capture "
        "with no valid pocket in its expected site is detected once more with the lower band waived, only after a far "
        "capture that passed the full detector at its own thresholds (its detector's pallet within 0.15 m and 15 deg "
        "of the adopted far estimate) and only among candidates within 0.15 m and 15 deg of the expected site; each "
        "case is recorded (lower_waiver). waive (plan 2026-10-27-bottomless-and-bundled-pallets section 2.1 c): the "
        "near capture's expected-site detection runs with the lower band waived from the first call, in a site "
        "narrowed to 0.15 m and 15 deg, with no far condition -- a pallet without a bottom deck is a pick target; "
        "lower_evidence false is recorded on success and failure. The bottom-deck check's own waiver is unchanged. "
        "Needs --near-capture-expected on.",
    )
    parser.add_argument(
        "--near-capture-refit",
        type=int,
        default=0,
        help="docs/plans/2026-11-06-near-capture-plane-refit.md arm (a): the near expected-site detections (the first "
        "call and the lower waiver's second) refit each RANSAC plane on its own band up to this many more times, until "
        "the band stops changing. 0: the frozen extraction. A comparison arm, not a default; needs "
        "--near-capture-expected on.",
    )
    parser.add_argument(
        "--near-capture-ransac-iterations",
        type=int,
        default=200,
        help="docs/plans/2026-11-06-near-capture-plane-refit.md arm (b): the RANSAC iterations of the near expected-site "
        "detections only (the seed is unchanged; other detections keep the derived value). 200: the derived value, "
        "the frozen call. A comparison arm, not a default; needs --near-capture-expected on.",
    )
    parser.add_argument(
        "--near-recapture-gap-m",
        type=float,
        default=None,
        help="C3 (docs/plans/2026-10-27-insertion-lateral-drift.md, T2): after the near capture's straight is adopted the "
        "approach stops where the estimated fork tip is this far before the entry face, captures the pallet again as "
        "the near capture does (expected site, --near-capture-lower, the SLAM hold kept) and re-draws with its "
        "acceptance (5 cm projection box, 6 mm / 0.015 rad dry run); accepted, the approach, insertion, extraction and "
        "pickup move together, else the first line is resumed (near_capture.second). A batch run without near "
        "tracking, the pocket check or the bottom-deck check; needs --near-capture-expected on. Unset: as before.",
    )
    parser.add_argument(
        "--far-capture-expected",
        choices=("off", "on"),
        default="off",
        help="docs/plans/2026-10-28-far-target-binding.md F1: on -- with --recognition off the far capture looks only "
        "in the mission's adoption rectangle (the circle around rectangle + --adoption-zone-margin-m, the zone's "
        "heading range + 5 deg; a re-pick about its put-down pose +-15 deg); a pattern outside fails that observation "
        "and the ladder goes on, so a neighbouring pallet is not adopted. Not the near capture, a second near "
        "capture, a re-observation stand or the bottom-deck return.",
    )
    parser.add_argument(
        "--adoption-zone-check",
        choices=("off", "on"),
        default="off",
        help="docs/plans/2026-10-28-adoption-zone-check.md: on -- wherever a pallet estimate becomes the planned pickup "
        "(far, near and re-observation captures, an adopted second near capture, a tracked correction, approach -> "
        "insert) its centre must lie in the mission's placement rectangle grown by --adoption-zone-margin-m (the "
        "scene's or session zone's centre range at the pallet's first place, 0.10 m about its verified destination "
        "for a re-pick), else the mission ends as adoption_outside_zone (a mission failure).",
    )
    parser.add_argument(
        "--adoption-zone-margin-m",
        type=float,
        default=None,
        help="The adoption rectangle's margin on every side. Unset: by path (docs/plans/2026-10-28-adoption-zone-check.md "
        "8a, provisional) -- 0.10 m when localizing on a survey bundle (--slam-map-bundle, whatever the encoders), "
        "else 0.30 m (test 0's live mapping runs); to be measured again on the real truck.",
    )
    parser.add_argument(
        "--near-inject-roof-off",
        action="store_true",
        help="docs/plans/2026-10-28-near-front-range.md 3.4 (test injection): every roof the tracker asks for is "
        "invalid (injected_roof_off), so the handoff never comes and the front's range runs out -- the missed-"
        "handoff stop on a real truck. Needs --near-tracking.",
    )
    parser.add_argument(
        "--near-drop-frames-from-m",
        type=float,
        default=None,
        help="Plan D8 S4c-1: from the first tick the estimated fork tip to face is within this "
        "(m, -0.3 < D <= 0.5; negative = inside the pocket), no frame reaches the tracker "
        "(recorded as dropped). Needs --near-tracking.",
    )
    parser.add_argument(
        "--near-bounds",
        type=Path,
        default=Path(__file__).resolve().parents[2] / "config/near_field_bounds_measured.json",
        help="Plan D8c 3판 measured bounds (tools/export_near_field_bounds.py).",
    )
    parser.add_argument(
        "--near-drive-terms",
        type=Path,
        default=None,
        help="Plan D8 S4a-1 ⓪: the confirmed drive terms (tools/s4_drive_terms.py).",
    )
    parser.add_argument(
        "--approach-straight-speed-mps",
        type=float,
        default=None,
        help="Plan D8b: cruise speed of the approach straight after the near capture; "
        "the near capture's acceptance dry run keeps the baseline cruise (that one at "
        "this speed is recorded only) and the insertion keeps insert_speed_mps.",
    )
    parser.add_argument(
        "--insertion-reserve-m",
        type=float,
        default=0.016,
        help="Insertion reserve behind the carriage limit (ADR 0004 D3 policy "
        "0.016 since 2026-10-08, ADR 0004 D3 amendment). Other values are for diagnostic sweeps and are recorded.",
    )
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--seed", type=int, required=True)
    parser.add_argument("--obstacles", type=int, default=4)
    parser.add_argument(
        "--min-obstacle-height-m",
        type=float,
        default=None,
        help="Single-LiDAR operating assumption (user, 2026-10-07): remove every "
        "floor prop (bay props, storage pallets with their loads, clutter) whose "
        "top is below this height. The kept props keep their places.",
    )
    parser.add_argument(
        "--prism-colliders",
        action="store_true",
        help="Plan v10 D0: each kept floor prop collides as one invisible box of its "
        "floor rectangle up to its top (meshes stay visible, their collision off), "
        "so the single 1.05 m LiDAR meets the whole footprint at every height.",
    )
    parser.add_argument(
        "--layout",
        choices=("bay", "factory", "scene"),
        default="bay",
        help="bay: the original 7.7 x 4.8 m transport bay (every recorded run). "
        "factory: the same bay inside the full south hall, filled with stored "
        "pallets and clutter, delivering to the shipping yard. "
        "scene: one mission from --scene-file (e.g. the Riibotics demo scenarios, "
        "tools/riibotics_isaac_scenes.py) in the south hall; its layout is the planner's prior map.",
    )
    parser.add_argument(
        "--factory-layout",
        type=Path,
        default=Path(__file__).resolve().parent.parent.parent
        / "config/factory_south_hall.yaml",
    )
    parser.add_argument("--scene-file", type=Path, default=None,
                        help="--layout scene: the scene record (sim/isaac/scene_file.py)")
    parser.add_argument(
        "--docking-acceptance",
        choices=("information", "precision"),
        default="information",
        help="Delivery docking match acceptance (docs/plans/2026-10-22-open-zone-docking.md). information: every start "
        "must pass the information gate, as always. precision -- SIM ONLY: starts refused only as degenerate (a single "
        "far wall) are taken when the conditional precision, face-deletion, range and bound checks pass; it takes faces "
        "moved together after teaching and a repeated pattern beyond its range wrongly, so never on the real vehicle.",
    )
    parser.add_argument(
        "--docking-degenerate-continue",
        choices=("off", "on"),
        default="off",
        help="docs/plans/2026-11-04-line2-delivery-robustness.md D1-D4 (with --d7-docking): a first, non-retry round-1 "
        "delivery match refused as degenerate at every start drives the SLAM-goal straight only to the round-2 stop "
        "(0.6 m) and matches there, when the whole straight and its cut at the stop pass their checks. off: the "
        "whole straight is driven uncorrected, as every earlier run.",
    )
    parser.add_argument(
        "--inject-round1-degenerate",
        action="store_true",
        help="SIM ONLY, a stress tool (line2 robustness V3b): the mission's first non-retry round-1 delivery match is "
        "taken as refused by degenerate at every start; what the matcher said is recorded. Batch runs only.",
    )
    parser.add_argument(
        "--exit-clearance-m",
        type=float,
        default=None,
        help="--layout scene, docs/plans/2026-10-22-riibotics-trailer-exit.md D1: every transport plan starts with "
        "the shortest straight reverse (0.05 m steps, at most 1.0 m) after which the loaded footprint is this far "
        "(m, > 0) from the scene's walls tall enough for the obstacle layer's band; none within the cap (or a "
        "blocked straight) plans as before and is recorded. Off: plans as every earlier run.",
    )
    parser.add_argument(
        "--inject-cusp-offset-m",
        type=float,
        default=None,
        help="Diagnostic only, never a result (docs/plans/2026-10-23-scene-replan.md 4): with --slam, once per run, "
        "when a transport leg ending at a gear cusp comes within 0.05 m of its end, the control pose is translated "
        "this far to the truck's left at that moment (m, signed; a fixed map-frame step) until the session moves on "
        "to its next pallet -- a SLAM correction step standing in for the recorded line_m seed 1 mission 3 one, so "
        "the cusp latch refuses the stall and the scene replan device takes it. The obstacle grid is not shifted "
        "with it. Off: every earlier run.",
    )
    parser.add_argument(
        "--inject-observe-end-offset-m",
        type=float,
        default=None,
        help="Diagnostic only, never a result (docs/plans/2026-10-24-leg-end-budget-stands.md 3): with --slam, once "
        "per run, when the first far observation leg comes within its brake window of its final goal (not a cusp, "
        "before the arrival), the control pose is translated this far to the truck's left (m, signed; a fixed "
        "map-frame step, as --inject-cusp-offset-m) until the session moves on to its next pallet, so the leg stands "
        "at its end outside the loose arrival bounds and O1 takes it. The obstacle grid is not shifted with it. Off: "
        "every earlier run.",
    )
    parser.add_argument(
        "--inject-near-end-detour",
        action="store_true",
        help="Diagnostic only, never a result (docs/plans/2026-11-03-near-end-stand-c2-injection.md 1.2): with "
        "--near-end-stand shadow or on, once per run, on the near re-observation leg's final reverse leg (at least "
        "0.80 m), the observe tracker reads its input pose through a rigid offset about the original final goal from "
        "0.80 m before it (0.06 m and 0.15 rad, signed by the leg's end curvature) and clears it before an update "
        "that would leave 0.10 m, so the leg stands at its end outside the loose bounds and C2 takes it to the "
        "original target. The goal, the paths, the path arrays, SLAM and the grid are untouched. Off: every earlier run.",
    )
    parser.add_argument(
        "--inject-near-end-detour-size",
        default=None,
        metavar="M,RAD",
        help="Diagnostic only (docs/plans/2026-11-13-k1-near-loose-arrival.md 3): the detour's offset and turn instead "
        "of 0.06 m and 0.15 rad (each in (0, 0.2] m / (0, 0.3] rad), for K1's smoke -- a stand inside the common loose "
        "bounds and outside the narrow ones. Needs --inject-near-end-detour.",
    )
    parser.add_argument(
        "--diag-return-stall-budget",
        type=int,
        default=None,
        help="Diagnostic only, never a result (docs/plans/2026-10-24-leg-end-budget-stands.md 3): the return's stall "
        "replans (default 2, shared with the transport's count) set to this many, so a stand at the return's end "
        "reaches R1 without its replans. The pose is not changed. Off: every earlier run.",
    )
    parser.add_argument(
        "--d7-reapproach-curvature-inv-m",
        type=float,
        default=None,
        help="docs/plans/2026-10-25-leg-failures.md B1: the D7 re-approach (and an obstacle replan of it) plans with "
        "its curvature limit capped at this value (1/m) -- a gentler S whose curvature reversal the steering rate "
        "follows. Set by the scene batch launchers; unset (None): the planner's own limit, every earlier run.",
    )
    parser.add_argument(
        "--d7-reapproach-cruise-mps",
        type=float,
        default=None,
        help="docs/plans/2026-10-25-leg-failures.md B2: the D7 re-approach's dry run and tracker cruise capped at this "
        "speed (m/s); the round-two stop and every other leg keep theirs. Set by the scene batch launchers; unset "
        "(None): the transport's cruise, every earlier run.",
    )
    parser.add_argument(
        "--d7-reapproach-hold",
        choices=("on", "off"),
        default="off",
        help="docs/plans/2026-10-25-reapproach-slam-hold.md H1/E1: hold the SLAM correction through a D7 re-approach, "
        "from its install to the retry match at the line start, with the exits (correction gap 0.12 m / 0.08 rad, hold "
        "travel max(2L, L + 2 m), 40 s) releasing, re-planning and holding again once. Off: every earlier run.",
    )
    parser.add_argument(
        "--stand-wheel-hold",
        choices=("off", "rear", "all"),
        default="off",
        help="docs/plans/2026-11-01-standstill-wheel-hold.md S1: a zero command held 0.5 s in a driving phase with the "
        "rear wheels below 0.05 rad/s locks the rear (driven) wheels where they stand (the dwell lock's stiffness), "
        "released on the first non-zero command before it is applied; 'all' locks all four (the S0 cause probe). Off: "
        "every earlier run (the dwell lock alone). Batch runs only.",
    )
    parser.add_argument(
        "--stand-probe-log",
        type=Path,
        default=None,
        help="docs/plans/2026-11-01-standstill-wheel-hold.md S0: one JSON line per control tick with a zero wheel "
        "command -- the wheels' angles, rates and measured efforts, the steering angles, the truck's and pallet's true "
        "poses, the lock -- and the restart after one (the ticks from the first non-zero command until the truck has "
        "moved 5 mm or 5 s have passed, in either lock setting: the S1 batch's restart comparison).",
    )
    parser.add_argument(
        "--return-cusp-replans",
        type=int,
        default=0,
        help="docs/plans/2026-10-31-return-cusp-replan.md D1: a heading failure at a return_home cusp is braked to a "
        "stand and the return planned again from there (as the goal-stall recovery: a held SLAM released first, no "
        "turnaround, no start backoff), at most this many times per return. 0: off, every earlier run.",
    )
    parser.add_argument(
        "--transport-cusp-replans",
        type=int,
        default=2,
        help="docs/plans/2026-10-31-return-cusp-replan.md D2: the transport's cusp replans per run (2: every earlier "
        "run).",
    )
    parser.add_argument(
        "--lidar-keepout-m",
        type=float,
        default=0.0,
        help="docs/plans/2026-10-23-planner-permission-clearance.md P1c: the planner's searches keep every prop taller "
        "than the LiDAR plane (1.05 m) this much (m, >= 0) wider on each side -- the obstacle layer paints its hits wider "
        "than the prop; the fixed straights keep the props at their size, and a loaded transport starting inside the "
        "grown band backs out straight first unless --exit-clearance-m sets that prefix. 0 (default): as every earlier "
        "run. Not with --grid-planning, whose world has no props to grow.",
    )
    parser.add_argument(
        "--start-band-release",
        choices=("on", "off"),
        default="off",
        help="docs/plans/2026-10-24-start-band-release.md: an occupied cell the stopped truck's outline is already within "
        "the permission's own start inflation of (envelope + half a sample step) does not block a motion whose swept "
        "outline stays as far from it -- in the drive permission (path and stop arc) and in the scene replan's escape "
        "sweep for the trigger's rectangles. Off: as every earlier run (a record without this option replays off).",
    )
    parser.add_argument(
        "--goal-creep-band",
        choices=("on", "off"),
        default="off",
        help="docs/plans/2026-11-17-goal-band-and-cusp-retry.md A: the goal creep watch's R2 also takes a stand in the "
        "leg end filter's bend allowance band (across the 8 mm tolerance by less than the curvature could bend back), "
        "latching only on a truck that hardly moved (1/20 of the commanded travel); R1 keeps the filter. Off: as every "
        "earlier run.",
    )
    parser.add_argument(
        "--cusp-replan-retry",
        choices=("on", "off"),
        default="off",
        help="docs/plans/2026-11-17-goal-band-and-cusp-retry.md B: a cusp_pose scene replan whose candidate the layer "
        "refuses as blocked:occupied is planned again once, in the same request and budget, with that check's "
        "occupied cells as obstacles; still refused, or the plan failing, it is refused as before. Off: as every "
        "earlier run.",
    )
    parser.add_argument(
        "--observe-start-backoff",
        choices=("on", "off"),
        default="off",
        help="docs/plans/2026-10-26-observe-start-backoff.md: the first far observation's replan that comes back "
        "invalid_start (the stop within the planner clearance of the pickup prior) backs off straight by the start "
        "check's own advice (at most 0.30 m, once per observe leg) and plans the same target again. Off: as every "
        "earlier run.",
    )
    parser.add_argument(
        "--near-end-stand",
        choices=("off", "shadow", "on"),
        default="off",
        help="docs/plans/2026-11-02-near-leg-end-stand-c2.md: the near re-observation leg's final-goal stand outside the "
        "loose arrival bounds for 3 s is planned again to the same target under the final-goal SLAM hold (once per "
        "leg, within its replan budget; a failure waits). shadow records the judgement only. Off: as every earlier run.",
    )
    parser.add_argument(
        "--near-observe-arrival",
        default=None,
        metavar="M,RAD",
        help="docs/plans/2026-11-13-k1-near-loose-arrival.md (K1): on the near re-observation leg the loose arrival and "
        "C2's outside judgement use these bounds (position m, |yaw| rad; each in (0, the common 0.10]) until C2 was "
        "tried on the leg, its replan budget is spent or under 5 s of its time limit remain. Needs --near-end-stand on. "
        "Records the interventions and a record-only safety watch. Absent: as every earlier run.",
    )
    parser.add_argument(
        "--loaded-curvature-rule",
        default=None,
        metavar="FILE",
        help="docs/plans/2026-11-14-loaded-curvature-rule.md: paths driven loaded in transport (the transport leg, its "
        "replans, the D7 re-approach, the mission plan's transport stage) are planned with curvature k x kappa_sat from "
        "this rule file (k, saturated_curvature_inv_m, source); the other stages keep planner_curvature_inv_m. The "
        "tracker is unchanged. Absent: as every earlier run.",
    )
    parser.add_argument(
        "--return-start-backoff",
        choices=("on", "boxed", "off"),
        default="off",
        help="docs/plans/2026-10-27-return-start-withdraw-extension.md: a return planned from the withdrawal end whose "
        "start is invalid (the mission plan's return_home, the docking release's replan, the first live return) backs "
        "straight off first -- the first distance the return's start check accepts while the straight keeps the "
        "planner clearance from the slot-stage props, + 0.03, at most 0.30 m -- and returns from there. boxed "
        "(docs/plans/2026-11-02-return-start-backoff-boxed.md, F2''): also a start every search attempt leaves after its "
        "root, the distances checked for a first step of the search itself, and a failed return from the end keeps the "
        "original result. Off: as every earlier run.",
    )
    parser.add_argument(
        "--start-band-m",
        type=float,
        default=None,
        help="docs/plans/2026-10-27-escape-presteer.md D1: the start band's width (m) with --start-band-release on; "
        "unset: the permission's own start inflation (envelope + half a sample step), as every earlier run.",
    )
    parser.add_argument(
        "--escape-presteer",
        choices=("on", "off"),
        default="off",
        help="docs/plans/2026-10-27-escape-presteer.md D2, D3: when the scene replan's escape qualifies at none of its "
        "candidates at the held steering, the steering is set standing to the side (+-0.05 1/m) whose escape (its "
        "install permit included) qualifies, the escape is evaluated again at the measured steering and installed "
        "only then, and its curvature stays between that steering and 0. Off: as every earlier run.",
    )
    parser.add_argument(
        "--exit-prefix-exempt",
        choices=("on", "off"),
        default="off",
        help="docs/plans/2026-10-28-exit-prefix-extract-rules.md: once per extract, the loaded transport's first "
        "min(exit prefix, 0.6 m) reads only the OCCUPIED cells of the corridor the raw scan watch verified as free "
        "(stamped with that scan; unknown cells, silence and stale evidence still stop), at the extract's 0.18 m/s; "
        "a non-own hit in the watch region, any zero on the exempt snapshot, a new tracker, a pause, 8 s or the "
        "length close it for good. Scene layout only, not with --near-tracking. Off: as every earlier run.",
    )
    parser.add_argument(
        "--escape-start-release",
        choices=("on", "off"),
        default="off",
        help="docs/plans/2026-10-25-escape-start-release.md: the scene replan's escape sweep alone passes the P6 "
        "trigger's rectangles the stop already stands within the sweep pad of (not overlapping) while it moves away "
        "from them; the end region still counts them and the permission keeps its own start rule (unlike "
        "--start-band-release). Off: as every earlier run.",
    )
    parser.add_argument(
        "--restart-confirm-scans", type=int, default=0,
        help="docs/plans/2026-10-25-restart-confirmation.md: after the permission stops the truck for an occupied cell, "
        "its output stays at zero until every clearing sensor has given this many new scans in a row on which the "
        "raw limit is positive (a painted halo cleared for one scan no longer lets it creep); 0 (default): as every "
        "earlier run.",
    )
    parser.add_argument(
        "--occupied-dumps",
        action="store_true",
        help="docs/validation/2026-11-09-live-riib-v2-lifecycle4-confirmation.md 2 (diagnostic): besides the run's first "
        "obstacle dumps, <kind>_dump_N.npz files (grid, free stamps, origin, resolution, pose, truth, correction, "
        "blocked cells) at: a mission's start; the transport's entry (rear axle within 3 m of the destination); a "
        "permission hold on an occupied or unknown cell at 0, 1, 5, 20 and 60 s and on its release after 1 s; a "
        "scene-replan or escape candidate refused for a blocked reason (the permit's own cells), at once and then at "
        "most once a second; 24 a mission, 96 a run, listed with the dropped ones in state['occupied_dumps']. Off "
        "(default): nothing is read or written, as before.",
    )
    parser.add_argument(
        "--low-clearance-guard",
        choices=("on", "off"),
        default="off",
        help="docs/plans/2026-10-25-low-clearance-guard.md: the props no taller than the LiDAR plane, which the drive "
        "permission never sees, are watched along the stop arc of the estimated pose; each check is held to the leg's "
        "planned clearance the same distance ahead (min(margin, planned - deviation)), contact always a violation, and "
        "the wheel speed is capped after the slew so the truck stops before it. Off: as every earlier run.",
    )
    parser.add_argument("--low-clearance-margin-m", type=float, default=0.05,
                        help="the low-clearance guard's margin where the plan leaves room (m, >= 0)")
    parser.add_argument("--low-clearance-deviation-m", type=float, default=0.02,
                        help="how much nearer than planned the low-clearance guard lets a tight plan be followed (m, >= 0)")
    parser.add_argument(
        "--permit-stop-replan",
        choices=("on", "off"),
        default="on",
        help="docs/plans/2026-10-23-planner-permission-clearance.md P6: in --layout scene, a transport or return leg "
        "the permission holds at zero for an occupied cell for 3 s is replanned from where it stands by the scene "
        "replan device, with the blocked cells as obstacles and the clearance 0.10 m wider. Off: the stop stands until "
        "the tracking timeout, as every earlier run (a record without this option replays off). No effect elsewhere.",
    )
    parser.add_argument("--fps", type=camera_hz, default=60)
    parser.add_argument("--video", action="store_true")
    parser.add_argument(
        "--frame-log",
        action="store_true",
        help="Write frames.jsonl (a pose line per video frame) without --extra-views too: a riib run without the extra "
        "videos (VIEWS=none) keeps the file its bundle watches for progress. Without --video (riib VIDEO=off) the line "
        "is written at each frame's tick, nothing rendered. Recorded only when given.",
    )
    parser.add_argument(
        "--video-preset",
        choices=VIDEO_PRESETS,
        default=VIDEO_PRESET_DEFAULT,
        help="The videos' x264 preset (crf 20 either way: the same quality, another file size and encoder CPU). "
        "Runs before the option encoded with medium; recorded in the result's camera block.",
    )
    parser.add_argument(
        "--path-display",
        choices=path_overlay.MODES,
        default="overlay",
        help="The planned paths and the destination rings (docs/plans/2026-11-14-path-display-perception-leak.md): "
        "overlay (default) draws them into the video frames only, off draws nothing, stage puts the display prims "
        "into the scene as every run before 2026-11-14 did -- the perception cameras see them (#509), so stage is "
        f"diagnostic only and needs {path_overlay.DIAGNOSTIC_ENV}=stage (=both: prims and overlay, to measure "
        "their alignment). A record carries the mode except stage, which records nothing, as the older records.",
    )
    parser.add_argument(
        "--path-display-pixel-lag-s",
        type=float,
        default=0.0,
        help="Sim seconds a non-deterministic video frame's pixels trail its rendering_time: a moving camera's "
        "planned paths are drawn from the pose that much earlier (path display follow-up 1). 0 (default) draws "
        "from the render time; the live console's measured lag (--live-camera-pixel-lag-s, 11 physics steps) is "
        "the candidate value, to be chosen from the console's S4 measurement. Display only: recorded when not 0.",
    )
    parser.add_argument("--overview-clip", choices=("off", "auto"), default="auto",
                        help="the top-down overview camera clips everything above the ceiling lamps' bottom less 0.3 m "
                             "(read from the stage; that camera only -- lights, perception cameras, LiDAR and physics "
                             "are untouched): auto (default since 2026-11-10, user decision), or not (off)")
    parser.add_argument("--extra-views", default="", metavar="VIEWS")
    parser.add_argument("--quarter-eye", type=quarter_vector, metavar="X,Y,Z")
    parser.add_argument("--quarter-target", type=quarter_vector, metavar="X,Y,Z")
    parser.add_argument("--quarter-focal", type=quarter_focal, default=2.5, metavar="F")
    parser.add_argument("--max-sim-seconds", type=float, default=300)
    parser.add_argument(
        "--asset-root",
        default=(
            "https://omniverse-content-production.s3-us-west-2.amazonaws.com/"
            "Assets/Isaac/5.1/Isaac/Environments/Simple_Warehouse/Props"
        ),
    )
    parser.add_argument("--use-perception", action="store_true")
    parser.add_argument(
        "--recognition",
        choices=("off", "far"),
        default="off",
        help="far: the far observation's pallet comes from the new recognition (oracle instance masks from "
        "Isaac's semantic segmentation, instance fit, target selection and the far-range tracker fed every "
        "--recognition-frame-every physics steps while the observe leg drives); the detector still runs first "
        "and is kept as the reference. The near capture and the re-observation stands keep the detector "
        "(docs/plans/2026-10-18-isaac-recognition-far-capture.md).",
    )
    parser.add_argument(
        "--pallet-article",
        choices=("nominal", "grounded", "shelf_closed"),
        default="nominal",
        help="Evaluation only: grounded declares --pallet-urdf the grounded variant of --pallet-geometry (no bottom "
        "boards, blocks to the floor; tools/build_grounded_pallet.py) and checks it against those boxes. The mission "
        "still reads --pallet-geometry. Since the user decision of 2026-10-27 a pallet without a bottom deck is a pick "
        "target, so the article is a bottomless positive test article (it was declared a negative in plan 2026-10-19 "
        "task 5; docs/plans/2026-10-27-bottomless-and-bundled-pallets.md). shelf_closed declares it the closed-shelf negative "
        "(tools/build_shelf_article.py: full-depth columns under a solid deck), the bottom-deck check's S- article "
        "(docs/plans/2026-11-18-bottom-deck-structure-default.md 3-3).",
    )
    parser.add_argument(
        "--bottom-deck-check",
        choices=("off", "on", "structure"),
        default="off",
        help="on: before a known-shape pallet is picked, see both evidence faces from side legs (x hypothesis: "
        "the two sides at 35 deg; T11 y: the back face then the entry face head on) and insert only when both "
        "read a bottom deck and the near target is the pallet judged (docs/plans/2026-10-19-bottom-deck-side-"
        "evidence.md tasks 3-4) -- the site policy for bottom-deck pallets only. structure: the same legs, both "
        "faces always seen, and insert when each reads present or absent (the block rows with or without bottom "
        "boards); a face closed along its depth or not seen refuses (a shelf; plan 2026-10-27-bottomless-and-"
        "bundled-pallets section 2.1 g). A batch run on the perception target.",
    )
    parser.add_argument("--recognition-frame-every", type=int, default=24,
                        help="Physics steps between driving frames for the far tracker (24 = 0.2 s).")
    parser.add_argument("--deterministic", action="store_true",
                        help="Isaac test-only deterministic run (docs/plans/2026-10-25-deterministic-sim-mode.md): camera reads synced to the step, the SLAM static layer kept out of planning, wall budgets at the cap; the same code, seed and inputs give the same records. Off by default.")
    parser.add_argument("--recognition-pixel-lag-steps", type=int, default=0,
                        help="Physics steps the driving frames' pixels trail their render metadata (measured "
                        "per render cadence; the smoke run records what fits it).")
    parser.add_argument("--recognition-no-drive-frames", action="store_true",
                        help="Far recognition from the stop frame only (no driving frames).")
    parser.add_argument("--recognition-proposals", choices=("oracle", "learned"), default="oracle",
                        help="learned: the far recognition's proposals come from the learned proposer (YOLO-seg "
                        "ONNX in a worker process on --recognition-learned-python, the geometric fallback on a model "
                        "failure) instead of the oracle instance masks; identity is confirmed at score >= "
                        "--recognition-tau (docs/plans/2026-10-19-recognition-stage3-learned-proposals.md, task 6).")
    parser.add_argument("--recognition-occupancy-margin-m", type=lambda v: None if v.lower() == "none" else float(v),
                        default=0.05,
                        help="The far target's occupancy exclusion under the floor contract (every pallet of the "
                        "run on the floor, none overlapping -- the layout's placement check): with one confirmed "
                        "known-shape fit on the floor in the zone and its centre within this margin of its fit, "
                        "what else could be in the zone is not another pallet centred there "
                        "(docs/plans/2026-10-24-far-target-occupancy.md O1). 0.05 is an empirical Isaac value, not "
                        "a measured bound; 'none' turns it off (every run before it, and the real D435i until its far "
                        "error is measured).")
    parser.add_argument("--recognition-onnx", type=Path, default=None, help="The learned proposer's ONNX model.")
    parser.add_argument("--recognition-tau", type=float, default=None, help="The learned identity threshold.")
    parser.add_argument("--recognition-conf", type=float, default=0.05,
                        help="The learned proposer's minimum detection score.")
    parser.add_argument("--recognition-learned-python", type=Path, default=None,
                        help="The interpreter with onnxruntime (the learned venv) that runs the model worker.")
    parser.add_argument("--recognition-providers", default="CPUExecutionProvider",
                        help="onnxruntime providers for the worker, comma-separated (CPU keeps Isaac's VRAM; "
                        "CUDAExecutionProvider must come up or the run stops).")
    parser.add_argument("--recognition-device-id", type=int, default=0,
                        help="CUDA device ordinal for the worker (of the GPUs the Slurm job was given).")
    parser.add_argument("--recognition-threads", type=int, default=4,
                        help="onnxruntime threads for the worker (pinned: unpinned it sizes itself to the machine).")
    parser.add_argument("--recognition-timeout-s", type=float, default=10.0,
                        help="Deadline per learned request (wall clock); past it the worker is killed and the "
                        "frames fall back to the geometric proposals.")
    parser.add_argument(
        "--camera-inset",
        action="store_true",
        help="Draw the perception camera's live picture at the top left of the "
        "video, with the detected pockets and the turn needed to align. "
        "Requires --video and --use-perception.",
    )
    parser.add_argument(
        "--robot-camera",
        action="store_true",
        help="Also record the perception camera as camera_rgb.mp4 and "
        "camera_depth.mp4 (detected pockets drawn in), frame for frame with the "
        "overview, and write video_frames.json. Requires --video and "
        "--use-perception.",
    )
    parser.add_argument(
        "--record-slam",
        action="store_true",
        help="Record 2D LiDAR scans, wheel joints and ground truth as "
        "slam_log.npz/meta.json in the run_slam_drive.py format, for a "
        "slam_toolbox replay of the mission.",
    )
    parser.add_argument(
        "--lidar",
        type=Path,
        default=Path(__file__).resolve().parent.parent.parent
        / "config/isaac_slam_lidar.yaml",
    )
    parser.add_argument(
        "--d7-planner",
        action="store_true",
        help="Plan with the D7 CPU judgement's adopted options (Reeds-Shepp goal "
        "connection, 4 m connection cap; pallet_mission.D7_PLANNER_OPTIONS) -- the "
        "'D7 on' arm of the Isaac D7 off/on comparison.",
    )
    parser.add_argument(
        "--tyre-contact",
        choices=("off", *TYRE_CONTACT),
        default="off",
        help="The tyre colliders' compliant contact (docs/validation/2026-11-18-f2-i-reregistration.md): f2 = stiffness "
        "140000 N/m, damping 108.5 N s/m (estimates, 120 Hz only). off (default): the rigid contact, as every earlier "
        "run. The launchers turn f2 on (user decision 2026-11-18); a settings file that sets a tyre or common compliant "
        "contact itself is refused with f2.",
    )
    parser.add_argument(
        "--short-cusp-arc",
        type=_short_cusp_arc,
        default=None,
        metavar="L,P",
        help="Planner cost (docs/plans/2026-11-16-aisle-short-cusp-arc.md): a curved leg shorter than L m that ends "
        "at a gear change costs P m more, in every mission search (as --d7-planner). A cost, not a ban. Absent: off, "
        "as every earlier run.",
    )
    parser.add_argument(
        "--d7-docking",
        action="store_true",
        help="Plan D7c (delivery only): at a stalled docking stop dock in place; when "
        "the docking straight cannot be accepted, or a docked straight needs a "
        "recovery, re-approach the docking line's start (at most 2 retries) and match "
        "again. Needs --slam-feedback.",
    )
    parser.add_argument(
        "--return-turnaround",
        action="store_true",
        default=None,
        help="Return-leg forward preference (docs/plans/2026-10-12-return-forward-turnaround.md): "
        "the first live return plan on the grid (after the SLAM release, which it waits for, and "
        "the grid's re-projection) also weighs full-lock reverse arcs, each followed by a search "
        "home, against the direct plan, reverse length weighted 3.0; each arc's start must be "
        "verified on the drive permission's snapshot and no known occupied cell may lie on it. "
        "Later return replans are unchanged.",
    )
    parser.add_argument(
        "--no-return-turnaround", dest="return_turnaround", action="store_false",
        help="Persistent console plan D11: a live run weighs the return turnaround by default (planned by the "
        "worker); this turns it off. A batch run's default stays off.",
    )
    parser.add_argument(
        "--destination-prior-error-m",
        type=float,
        default=0.0,
        help="Plan D7c δ runs: plan to (and seed docking from) a destination moved this "
        "far along its own lateral axis; the scene, the docking reference scan and the "
        "evaluation keep the true destination.",
    )
    parser.add_argument(
        "--destination-prior-error-along-m",
        type=float,
        default=0.0,
        help="SIM ONLY, a stress tool (line2 robustness V3a): as --destination-prior-error-m along the destination's "
        "own heading (positive: deeper into the slot). Only the planning prior moves; the scene, the reference scan, "
        "the evaluation, SLAM, its map and the obstacle layer keep the truth. Batch runs only.",
    )
    parser.add_argument(
        "--return-home",
        action="store_true",
        help="After unloading, drive back to the rear-axle pose the mission "
        "started from. The delivered pallet becomes an obstacle for that leg.",
    )
    parser.add_argument(
        "--estop-probe",
        type=ESTOP.parse_spec,
        default=None,
        help="Priority-5 P0a: comma-separated phase@seconds. At each, once the "
        "truck is moving in that phase, every wheel target goes to zero with "
        "the steering held; the stop is recorded from ground truth and the "
        "run carries on. Measurement runs only.",
    )
    parser.add_argument(
        "--obstacle-layer",
        type=Path,
        default=None,
        help="Priority-5 obstacle layer config (config/obstacle_layer.yaml): cast "
        "the obstacle LiDARs every scan tick, keep the rolling grid and the drive "
        "permission. Alone it only records what the permission would do.",
    )
    parser.add_argument(
        "--obstacle-act",
        action="store_true",
        help="With --obstacle-layer: limit the commanded speed by the drive "
        "permission in the travel phases (not the docking straights).",
    )
    parser.add_argument(
        "--grid-planning",
        action="store_true",
        help="With --obstacle-act: plan on the LiDAR grid instead of the ground-truth "
        "props, the unrecognised pallet as the pickup-zone prior and the recognised "
        "one as its estimate; stop, replan and resume when the path is blocked.",
    )
    parser.add_argument(
        "--slam-map-dir",
        type=Path,
        default=None,
        help="Priority-5 D3 delta: the SLAM bridge's output directory; its latest_map.npz "
        "joins the planning grid as a static layer (planning only, never the permission).",
    )
    parser.add_argument(
        "--slam-map-bundle",
        type=Path,
        default=None,
        help="SLAM localization plan L7: a survey map bundle (tools/slam_survey_bundle.py); the bridge localizes on it "
        "from the start (its container must be given the same bundle), its grid is the planner's static SLAM layer "
        "and latest_map.npz is not read. Unset: online mapping, as before.",
    )
    parser.add_argument(
        "--expected-map-id",
        default=None,
        help="With --slam-map-bundle: the session's map id (the supervisor hashes the bundle once per session); the "
        "bundle's files and the bridge's reply must both be this map.",
    )
    parser.add_argument(
        "--slam-map-scene-change",
        default=None,
        metavar="REASON",
        help="Experiment (docs/plans/2026-11-30-slam-localization-accuracy.md 6.2): with --slam-map-bundle, a scene "
        "file that differs from the survey's (boxes added after it, made at run time from the scene JSON) is "
        "localized on all the same; the accepted mismatch and this reason go into the result's slam_map. Every other "
        "mismatch (the scene's USD files, seed, shared inputs, LiDAR arguments) still refuses. Unset: any mismatch "
        "refuses, as before.",
    )
    parser.add_argument(
        "--slam-choice",
        default=None,
        help="Live-default plan 5d: the launcher's SLAM choice and why (deploy/console/slam_choice.sh), shown on the "
        "console in the state's slam field -- for an online-mapping session too, e.g. 'mapping (fallback: ...)' when no "
        "accepted survey map was there -- and kept in the result. A label: the mode itself comes from the bundle.",
    )
    parser.add_argument(
        "--scan-capture-poses",
        type=Path,
        default=None,
        help="Survey plan B4a: after the start settle, move the truck to each base pose of this list (scan_capture_poses/1), "
        "take five stationary scans of the shared SLAM LiDAR there as the live runner sends them, write them to "
        "--scan-capture-out and end the run (no mission). Needs --record-slam, the shared obstacle layer and "
        "--scan-capture-bundle (the survey bundle the inputs are checked against).",
    )
    parser.add_argument("--scan-capture-out", type=Path, default=None, help="Survey plan B4a: the capture's .npz.")
    parser.add_argument("--scan-capture-bundle", type=Path, default=None,
                        help="Survey plan B4a: the survey bundle whose manifest this capture's inputs must match.")
    parser.add_argument(
        "--start-pose",
        type=_finite_triple,
        default=None,
        help="B-P2 start relocalization (docs/plans/2026-10-29-start-relocalization.md 1.1): place the truck's "
        "base_link at x,y,yaw (world) instead of the scene's start. Only with --start-relocalize: the placement and "
        "its physical validity read it, the localization never does.",
    )
    parser.add_argument(
        "--start-known",
        action="store_true",
        help="docs/plans/2026-11-09-l4c-repro-cancel-other-target.md 1.3 (diagnostic): the truck placed at --start-pose "
        "and the start known there -- the odometry, the obstacle layer's first scan and the bridge's start check begin "
        "at its rear axle, as they do at the scene's start; no relocalization. A live session on a survey map whose "
        "bridge is told the same pose (the launcher's START_POSE_KNOWN). Off (default): as every earlier run.",
    )
    parser.add_argument(
        "--start-relocalize",
        action="store_true",
        help="B-P2b (plan 1.2): the start is unknown to the localization -- before the SLAM link the stationary scans "
        "go to the global matcher (B-P1b's frozen settings); a confirmed estimate is written to --reloc-dir for the "
        "supervisor (tools/live_supervisor.py --relocalize), which starts the bridge there; the odometry, the obstacle "
        "layer and the bridge's start check then begin at the estimate. Unattended: a start the matcher cannot "
        "confirm ends the session (the operator's pick is B-P2c). Needs --live on a survey map, the obstacle layer "
        "and --start-pose.",
    )
    parser.add_argument("--reloc-dir", type=Path, default=None,
                        help="B-P2b: the epoch folder of reloc_pose.json and bridge_go (the supervisor's {epoch_dir}).")
    parser.add_argument("--reloc-unattended", action="store_true",
                        help="B-P2c: with --start-relocalize, a start that needs the operator's pick (or that no "
                        "candidate can settle) ends the session as in B-P2b instead of waiting on the console -- for "
                        "unattended validation batches (B-P2d). The console still opens (STOP, session end).")
    parser.add_argument("--reloc-operator-timeout-s", type=float, default=None,
                        help="B-P2c: with --start-relocalize, the operator's whole time from the runner's start "
                        f"(unset: {RELOC_OPERATOR_TIMEOUT_S:.0f} s, inside the supervisor's 600 s --reloc-wait-s); a "
                        "retry does not extend it. Past it the session ends reloc_operator_timeout.")
    parser.add_argument("--operator-placed-auto", choices=("block", "allow"), default="block",
                        help="The vehicle-side F1 block (docs/plans/2026-11-08-f1-vehicle-block.md 2.5): with "
                        "--start-relocalize, a start from the operator's placement (source operator_placed), or one "
                        "whose source is unknown, refuses AUTO and missions for the whole epoch (teleop stays open). "
                        "allow only for approved development runs; a real-truck launcher never takes it.")
    parser.add_argument("--pose-check", choices=("off", "shadow", "on"), default="off",
                        help="The unconfirmed position check (docs/plans/2026-11-02-unconfirmed-runner.md): after the "
                        "start relocalization, a start with residual ambiguity opens only a straight reverse until a "
                        "re-match confirms it; then a monitor. Needs --start-relocalize and --pose-check-bounds. "
                        "shadow (docs/plans/2026-11-06-unconfirmed-validation.md 1.1): the same computation on the "
                        "operating path, recorded, gating and ending nothing (no development values).")
    parser.add_argument("--reloc-inject", type=_reloc_inject, default=None,
                        help="Test only (docs/plans/2026-11-06-unconfirmed-validation.md 1.2): once the start "
                        "relocalization chose, its estimate is replaced by the named map-frame hypothesis (a "
                        "synthetic twin such as 'shift x+1' or 'turn', or 'slide': 0.35 m along the hall's axis). "
                        "Unattended relocalization batches only (--reloc-unattended).")
    parser.add_argument("--reloc-observe-move", type=float, default=0.0, metavar="M",
                        help="Experiment (docs/plans/2026-11-16-reloc-observe-move.md): when the unattended start "
                        "relocalization ends without a confirmation, drive straight +M, re-match (two scan sets), "
                        "then to -M from the start and re-match again, each only if that corridor reads free in the "
                        "last scan. 0 (default): off. Unattended relocalization batches only (--reloc-unattended).")
    parser.add_argument("--correction-inject", type=_correction_inject, default=None,
                        help="Test only (docs/plans/2026-11-07-unconfirmed-monitor-revision.md 2 D): at that simulated "
                        "second every SLAM correction from then on is offset by x,y,yaw (the yaw about the truck), as "
                        "a wrong jump would be; with ,hold not before the tracker is holding, so the jump comes out "
                        "at the release. Unattended relocalization batches with the check on or shadow.")
    parser.add_argument("--raised-inject", choices=("pick_obstacle", "drop_obstacle", "far_tilt", "near_tilt",
                                                    "loaded_core", "loaded_runner", "contacts_unreadable"),
                        default=None,
                        help="Test only (A2b-2, docs/plans/2026-12-04-lift-height-a2b-perception.md): one raised-job "
                        "failure forced outside the recorded ports, so its boundary record replays the branch -- an "
                        "obstacle in the pick or drop overlap, the first far or near capture's tilt window over the "
                        "limit, the pallet read at the pick surface during the lift (the core's hold), the run "
                        "ended at the first transport tick (the runner's end boundary), or the first transport physics "
                        "step's contact report unreadable (the delivery verdict). A raised job with "
                        "--record-boundary --record-boundary-format 2; the tilt kinds need --use-perception. The "
                        "operating launchers refuse it; the result records its name. Off by default.")
    parser.add_argument("--pose-diag-capture", action="store_true",
                        help="Record only (the lead's decision after the second B, 2026-11-07, item 3b-c): before the "
                        "truck moves on an unconfirmed start, the state and the observe plan's grid by layers "
                        "(pose_diag_premove.npz), built on a copy of the obstacle layer; at each live unloaded mission "
                        "submit (its observe_ladder preparation; not a loaded submit), the preparation's input as "
                        "submitted with the grid's layers from the same build, written for preparations that failed "
                        "(prepare_input_<k>). Grid plans only (--layout scene records that it has none); nothing "
                        "decided changes.")
    parser.add_argument("--pose-check-contacts", action="store_true",
                        help="With --pose-check on or shadow (docs/plans/2026-11-06-unconfirmed-validation.md 1.4): "
                        "every forklift rigid body reports its contacts, and each contact with anything but the floor "
                        "is recorded by pair with the check's status, the mission phase and the cargo relation.")
    parser.add_argument("--pose-shadow-audit", action="store_true",
                        help="With --pose-check shadow (test only, docs/plans/2026-11-06-unconfirmed-validation.md "
                        "1.1): the arbiter, the permit, the mission commands and the cargo fingerprinted before and "
                        "after each place the shadow computes, every change recorded (sim/isaac/shadow_audit.py).")
    parser.add_argument("--pose-check-bounds", type=_pose_bounds, default=None,
                        help="The check's development values (plan 0), JSON inline or a file: {\"odom\": [a, b, c, e] "
                        "(dp = a + b d, dth = c + e d), \"e_still\": [m, rad], \"e_slam\": [m, rad]}.")
    parser.add_argument(
        "--new-obstacles",
        type=Path,
        default=None,
        help="Priority-5 L4 scenario rules (sim/isaac/new_obstacles.py): boxes that "
        "appear or disappear along the active path, and obstacle sensors that go silent.",
    )
    parser.add_argument("--pallet-prior", type=Path, default=None)
    parser.add_argument(
        "--observation-waypoints",
        action="append",
        nargs=3,
        type=float,
        metavar=("X", "Y", "YAW"),
        help=(
            "Ordered observation candidates in metres/radians; repeat this option "
            "for each candidate. Overrides defaults: (-0.10, 0.90, 0), "
            "(-1.20, 0.30, 0), (-0.10, -0.60, 0), (-1.50, -0.60, 0), (-2.00, -0.30, 0), "
            "(0.00, 2.10, -0.25), (0.40, 1.20, 0), (-0.60, 1.80, -0.25)."
        ),
    )
    parser.add_argument(
        "--perception-camera-axes",
        choices=("world", "usd", "ros"),
        default="ros",
    )
    parser.add_argument("--perception-max-attempts", type=int, default=200)
    # Online SLAM closed loop (docs/plans/2026-10-04-online-slam-closed-loop.md).
    parser.add_argument(
        "--slam-feedback",
        type=Path,
        default=None,
        metavar="SOCKET",
        help="Unix socket of forklift_ros isaac_slam_bridge: control, planning "
        "starts and the perception world transform use the SLAM estimate and "
        "wheel odometry; ground truth only checks, evaluates and renders. "
        "Requires --record-slam (the LiDAR) and --use-perception.",
    )
    parser.add_argument("--slam-noise-seed", type=int, default=None)
    parser.add_argument(
        "--odometry-heading",
        choices=("steering", "gyro"),
        default="steering",
        help="Gyro-heading plan G2 (A) (docs/plans/2026-10-21-gyro-g2-runtime-safety.md): the SLAM odometry's heading "
        "from the steering angles (steering, as before) or from a simulated D435i gyro with a standstill bias "
        "(gyro: needs --gyro-model, --encoder-model team_spec_quantized, --use-perception; a verification build, "
        "not for the console's live job).",
    )
    parser.add_argument("--gyro-model", type=Path, default=None, help="With --odometry-heading gyro: a gyro_model/1 file.")
    parser.add_argument("--gyro-fault-at", type=float, default=None,
                        help="With --odometry-heading gyro: every gyro sample from this sim second on is NaN (a test).")
    parser.add_argument(
        "--encoder-model",
        choices=("reported", "team_spec_quantized", "team_spec_typical_inl"),
        default="reported",
        help="What the SLAM odometry reads as its encoders: the engine-reported joint velocities "
        "(reported, the runner's behaviour before 2026-10-15) or the team's selected parts -- MT6701 x4 "
        "(4,096 counts/rev, ABZ hysteresis 0.088 deg) on the rear wheels and a KTH7801-C 12-bit steering "
        "angle, counted from the joint angles each physics tick and integrated as increments; "
        "team_spec_typical_inl adds a first-harmonic INL at the datasheet typical amplitude (MT6701 1.0 deg, "
        "KTH7801 0.35 deg; shape assumed, phase per --slam-noise-seed). With a team-spec model the "
        "Gaussian wheel and steering noise is not added (the LiDAR range noise is). The operating launchers "
        "(console live and survey, Riibotics scenes) run team_spec_quantized by default since 2026-10-25 "
        "(docs/plans/2026-10-25-team-spec-default.md); the runner's own default stays reported, the reading of "
        "a record without this argument.",
    )
    parser.add_argument(
        "--odometry-wheel-radius-m",
        type=float,
        default=None,
        help="The rear wheel radius the SLAM odometry integrates with -- an effective rolling radius from a "
        "calibration (fork spacing plan V3: r_cal = truth travel / wheel angle advance on a straight); unset = "
        "the chassis model's geometric radius. Only the odometry reads it: drive commands, speed limits and "
        "the plant keep the geometric radius. Recorded in meta.json odometry_geometry, so every replay "
        "integrates with the same value.",
    )
    parser.add_argument(
        "--slam-noise-spec",
        nargs="?",
        const="max",
        default=None,
        choices=("max", "3sigma"),
        help="SLAM feedback noise from the sensor datasheets' maximum error -- RPLIDAR A2M12 range "
        "row (1 / 2 / 2.5 %% of range) and MT6701 1.5 deg for steering -- read as one sigma "
        "('max') or as three sigma ('3sigma'); wheel rates keep 0.2 rad/s (no datasheet value).",
    )
    # docs/plans/2026-12-10-sim-real-defects.md: real-truck defects, off by default (estimates, not truck values)
    parser.add_argument(
        "--steer-backlash-rad",
        type=float,
        default=None,
        help="Plant-side steering play: each front steering joint (the wheel side) follows the command (the motor "
        "side, where the KTH sits) only past half this play either way; the plant's steering measurement and the "
        "encoder model read the motor side. Unset: no play, as every earlier run. 0.117 is the truck's provisional "
        "play (real_vehicle.STEERING_BACKLASH_RAD).",
    )
    parser.add_argument(
        "--wheel-slip-seed",
        type=int,
        default=None,
        help="Counted rear wheel spin: PR-1's slip events (odom_faults: start spin, sustained, one wheel, lock) "
        "started as the drive allows them, at most one per 20 s, drawn from this seed; only the encoders count "
        "them (the truck moves as before). Needs a team-spec --encoder-model.",
    )
    parser.add_argument(
        "--wheel-radius-error",
        type=float,
        default=None,
        help="The rear wheel encoders count this fraction more rotation than the truck rolls (0.01: the odometry "
        "reads 1 %% too far -- a rolling radius 1 %% under the model's). Needs a team-spec --encoder-model.",
    )
    parser.add_argument(
        "--wheel-spin-seed",
        type=int,
        default=None,
        help="Wheel spin with no travel (plan 2026-12-10-sim-real-defects 3.3): events of 1.5 s, at most one per 40 s, "
        "at a start or while moving, drawn from this seed; during one every wheel target is zero (the truck does not "
        "go) and the encoders count the commanded rear rotation. Needs a team-spec --encoder-model.",
    )
    parser.add_argument(
        "--steer-half-play-rad",
        type=float,
        default=0.0,
        help="The vehicle's known half steering play (plan 2026-12-10-sim-real-defects 3.4; apart from the injected "
        "--steer-backlash-rad): the planner's and tracker's curvature keep their shares of what the wheels reach at the "
        "chassis model's steering limit minus it. 0 (default) leaves the settings as they are.",
    )
    parser.add_argument(
        "--steer-play-learn",
        choices=("off", "on"),
        default="off",
        help="The steering play inverse (plan 2026-12-10-sim-real-defects 3.1): on path-following and TELEOP ticks the "
        "motor target leads by the play learned per side from the gyro-heading odometry's turn (near straight, "
        "capped at the provisional half-play). Needs --odometry-heading gyro.",
    )
    parser.add_argument("--slam-reply-timeout", type=float, default=90.0)
    parser.add_argument(
        "--perception-mount",
        choices=("legacy", "carriage_low", "carriage_low_measured"),
        default="legacy",
        help="legacy: base (0.75, 0, 0.50), tilt 0 (every recorded run). "
        "carriage_low: on fork_carriage at base (0.559, 0, 0.27), tilt 0.10 rad, "
        "provisional chassis only, captures only at lift 0; carriage_low_measured: the same "
        "mount at base x 0.619 for dls08_measured "
        "(docs/plans/2026-10-03-carriage-mount-adoption.md).",
    )
    parser.add_argument(
        "--depth-quantize-mm",
        type=int,
        choices=(0, 1),
        default=0,
        help="1: round the detector's depth to whole millimetres, as a z16 "
        "depth stream reports it; saved depth stays raw (adoption plan, B1c).",
    )
    parser.add_argument(
        "--planning-target",
        choices=G2.PLANNING_TARGETS,
        default="perception",
        help="oracle_nominal: after a valid detection, plan to the scenario's "
        "nominal pickup instead of the estimate (G2a control, "
        "docs/plans/2026-10-01-g2-rerun.md). Detection and re-observation are "
        "unchanged.",
    )
    parser.add_argument(
        "--repeat-captures",
        type=int,
        default=0,
        help="Diagnostic run (G2r): at observation attempt --repeat-at-attempt, "
        "hold the wheels and capture this many more times, then stop.",
    )
    parser.add_argument("--repeat-at-attempt", type=int, default=None)
    parser.add_argument(
        "--steering-probe-set",
        choices=("standard", "long", "long_reverse_first"),
        default="standard",
        help="The --steering-probe segment set: standard, or long steady-state runs (new plant diagnostic D-a).",
    )
    parser.add_argument(
        "--steering-probe-dump",
        action="store_true",
        help="docs/plans/2026-11-17-model-symmetry-check.md 1: with --steering-probe, after the arms' setup and a 1 s "
        "stand, write steering_probe_model.json -- the engine's body masses, centres of mass and inertias beside the "
        "authored ones, every joint's frames, limits and drive, every collider's shape, bounds and offsets, and the "
        "stand's floor force per tyre, wheel-centre heights and base tilt. Off: as every earlier run.",
    )
    parser.add_argument(
        "--live",
        action="store_true",
        help="M-c: run live -- paced to wall time, a console/1 server inside the run (docs/plans/"
        "2026-10-17-m-c-isaac-live-runner.md), the arbiter deciding the drive; the mission is submitted by the operator. "
        "Not with --mission-commands or a boundary record.",
    )
    parser.add_argument("--live-port-file", type=Path, default=None, help="M-c: where to write host, port and epoch")
    parser.add_argument("--live-host", default="127.0.0.1", help="M-c: the console server's address")
    parser.add_argument("--live-port", type=int, default=0,
                        help="persistent console plan D7: the console server's port, the same across epochs (0: any)")
    parser.add_argument("--live-supervised", action="store_true",
                        help="persistent console plan D9: a supervisor restarts the runner (exit 3: a new scene)")
    parser.add_argument("--live-factor", type=float, default=1.0, help="M-c: the declared real-time factor")
    parser.add_argument("--live-lease-timeout-s", type=float, default=5.0,
                        help="M-c: the control lease's timeout -- a tick cannot go out while a synchronous call holds "
                        "the control loop (the first live run lost a 1 s lease to a 1.2 s start-up tick)")
    parser.add_argument("--live-camera-latency-bound-s", type=float, default=None,
                        help="M-c: camera_latency_bound_s, wall seconds (default 0.21/f: the assumed pixel lag below "
                        "plus a physics step, at the declared factor)")
    parser.add_argument("--live-camera-pixel-lag-s", type=float, default=0.2,
                        help="M-c: sim seconds a frame's pixels are assumed to trail its render metadata time; the "
                        "arbiter also ages the frame from that step's start (2026-10-17 marker runs: 11 physics "
                        "steps, about one render of the 10 Hz camera; the default adds a render of margin)")
    parser.add_argument("--live-web-root", type=Path, default=None, help="M-c: console/web to serve")
    parser.add_argument("--live-test-prep-renders", type=int, default=0, choices=(0, 1, 2, 3),
                        help="real-time plan 5.24 (G5-0 arm, test only): world.render() this many times just before "
                             "the live start, timed and recorded with the physics time before and after")
    parser.add_argument("--live-test-prep-wait-s", type=float, default=0.0,
                        help="real-time plan 5.24 (G5-0 wait control, test only): sleep this long at the same place")
    parser.add_argument("--live-capture-dump", choices=("sync", "async"), default="sync",
                        help="real-time plan G2-1a: the capture's diagnostic image and depth files written on the "
                             "control thread (sync) or handed to the live session's writer thread (async; live "
                             "only, never while a boundary record is open)")
    parser.add_argument("--lidar-cast", choices=("loop", "fast", "oracle"), default="loop",
                        help="real-time plan G3-1d: the 2D LiDAR's PhysX casting -- loop (the original, default), fast "
                             "(cast_scan_flags_fast: same results, about 1.2 ms less a scan at rest; bench #388) or "
                             "oracle (both on the same physics state, compared ray by ray, the loop's result used)")
    parser.add_argument("--layer-worker", choices=("off", "delay", "thread"), default="off",
                        help="real-time plan 5.28 G3-1e (live only): the scan's obstacle-layer refresh computed in place "
                             "(off, default), on the control thread but installed k ticks later (delay: the behaviour "
                             "change alone) or on a worker thread installed k ticks later (thread); both install early "
                             "at a barrier and add (k-1)/120 s to the stopping model's latency")
    parser.add_argument("--layer-worker-k", type=int, default=3,
                        help="real-time plan 5.28: the install tick after the scan's (2-4 registered)")
    parser.add_argument("--layer-worker-cpus", choices=("off", "auto"), default="off",
                        help="1e stage 1 (docs/plans/2026-11-10-g3-1e-process-worker.md): pin the thread worker to the "
                             "last whole core of the process's CPUs when it holds two or more (auto), or not (off)")
    parser.add_argument("--layer-worker-timeout-s", type=float, default=0.5,
                        help="real-time plan 5.28 D6: a worker job not done this long after its install began ends the "
                             "session")
    # The latency-tolerance test (docs/plans/2026-11-11-latency-tolerance.md): test-only injections, off by default.
    parser.add_argument("--latency-slam", default="off",
                        help="latency test A (batch only): each lockstep SLAM reply delivered N physics ticks after its "
                             "scan (ticks:N, N >= 0) or 0..M ticks drawn per reply (jitter:M), never before the one "
                             "ahead; off (default) delivers at once")
    parser.add_argument("--latency-layer", default="off",
                        help="latency test A (batch only): each obstacle-layer refresh computed at its scan and installed "
                             "k ticks later or at an earlier barrier -- undeclared:k (the stopping model and the FREE "
                             "use age as without it), declared:k (both take k/120 s) or jitter:M (k drawn 0..M per "
                             "job, undeclared); k 0..12; off (default) refreshes in place")
    parser.add_argument("--latency-seed", type=int, default=None,
                        help="latency test A: the jitter streams' seed (default: --seed); SLAM and the layer draw from "
                             "separate streams of it")
    parser.add_argument("--layer-latency-budget", type=Path, default=None,
                        help="the layer latency budget file (latency_budget_s, overdue_end_s; "
                             "config/layer_latency_budget.yaml, docs/plans/2026-11-11-layer-latency-budget.md). Kept "
                             "apart from the obstacle-layer file, a survey bundle's shared input; default: none (off)")
    parser.add_argument("--layer-latency-budget-s", type=float, default=None,
                        help="the layer latency budget B in seconds, overriding the budget file's latency_budget_s (a "
                             "test arm; 0 turns it off)")
    parser.add_argument("--latency-plan-ms", type=float, default=0.0,
                        help="latency test B (live only): each planning worker answer held this long after it arrived "
                             "(0, default: no hold)")
    parser.add_argument("--live-test-step-delay-ms", type=float, default=0.0,
                        help="M-c tests only: extra wall time per physics step (the slow-pacing test)")
    parser.add_argument("--live-test-far-zone-offset-m", type=float, default=None,
                        help="tests only (plan 2026-10-22-live-far-recognition section 4): the session's first mission "
                        "looks for its pallet this far (+x) from where it is -- a recognition that finds no pallet in its "
                        "zone, so the mission fails and the session takes the next submit")
    parser.add_argument("--live-test-stop-in-capture", action="store_true",
                        help="M-c tests only: a STOP arrives at a physics step inside the first capture (the path a "
                        "console STOP takes, at a moment a client cannot aim for)")
    parser.add_argument("--live-test-marker", action="store_true",
                        help="M-c tests only (plan C5): the lift follows a non-periodic wave so the carriage camera's "
                        "horizon tells the sim time a frame's pixels were drawn at; the lift height is logged every "
                        "physics step -- for a run without a mission")
    parser.add_argument("--live-test-return-correction-drops", type=int, default=0,
                        help="Persistent console plan D11 tests only: the first N worker answers of a return "
                        "turnaround are dropped as if the correction had changed (the synchronous fallback after 3)")
    parser.add_argument("--live-test-recovery-blocked", nargs="?", const="withdraw", choices=("withdraw", "lower"),
                        default=None,
                        help="Persistent console plan D14 tests only (U20 c): the automatic recovery is refused with its "
                        "evidence valid -- at its retrace (withdraw, the default) or before its lowering (lower, the "
                        "pallet left on the forks) -- so the mission ends recovery_required for a manual recovery")
    parser.add_argument("--live-epoch", type=int, default=None,
                        help="the supervisor's session number (its {epoch}); recorded, and the --live-test injections act "
                        "in the first session only (a scene reset restarts the runner with the same arguments)")
    # Persistent console plan section 4 (U10b, U12, U23): controlled injections for the use cases
    parser.add_argument("--live-test-push-pallet", default=None, metavar="PHASE",
                        help="U12 tests only: when a mission first enters PHASE, the pallet is moved 0.05 m to the truck's left -- the "
                        "truth checks see a displaced pallet (scene damage, latched)")
    parser.add_argument("--live-test-fail-at", default=None, metavar="PHASE",
                        help="U10b tests only: when a mission first enters PHASE it fails as a tracking failure (the "
                        "mission's own failure; the session goes on)")
    parser.add_argument("--live-test-kill-worker", action="store_true",
                        help="U23 tests only: the planning worker is killed right after the first preparation is asked "
                        "(its job fails, the worker is replaced)")
    parser.add_argument("--live-test-no-pallet-permit", action="store_true",
                        help="Persistent console plan D10 tests only (U11's control): the teleop permit does not see "
                        "the target pallets, as before D10")
    parser.add_argument("--live-test-permit-compare", action="store_true",
                        help="M-c tests only (completion 5): every 12th teleoperation permission is also asked of a "
                        "fresh full check on the same grid, pose and arcs, and both are logged with the true rear-axle "
                        "pose; the truth check's hall bounds (0.76 m inside the wall) are widened so the approach "
                        "can reach the wall")
    parser.add_argument("--live-test-scan-silence", default=None,
                        help="M-c tests only (completion 5): FROM:TO sim seconds in which the obstacle layer gets no "
                        "scans (the teleoperation permission must stop the truck on the silence and the aging evidence)")
    parser.add_argument("--live-test-camera-freeze", default=None,
                        help="M-c tests only: FROM:TO sim seconds with no new camera frames (the video-stall test)")
    parser.add_argument(
        "--mission-commands",
        type=Path,
        default=None,
        help="M-a3: a JSON schedule of mission commands by loop time -- {\"commands\": [{\"t\": 30.0, \"command\": "
        "\"pause\"}, ...]}, commands pause, resume and cancel -- applied at the first control tick at or after their "
        "time (docs/plans/2026-10-16-m-a3-mission-commands.md). Needs --obstacle-act (a command stop decelerates on "
        "the stopping model); not with the near-field tracker, the measurement runs' stops and dwells, the e-stop "
        "probe or a boundary record. Off by default: the run submits its scenario's mission and nothing else.",
    )
    parser.add_argument(
        "--record-boundary",
        action="store_true",
        help="M-a0: record every control tick's boundary -- the calls the mission logic makes to the vehicle, "
        "clock, SLAM and obstacle services, capture and planners, with their requests and responses, and the "
        "tick's commands -- under OUTPUT/boundary for replaying a moved mission core "
        "(docs/plans/2026-10-15-m-a05-boundary.md section 5). Recording only; off by default.",
    )
    parser.add_argument(
        "--record-boundary-format",
        type=int,
        choices=(1, 2),
        default=1,
        help="M-a1 replay plan R3: 1 keeps the M-a0 record (comparison form, the frozen records' call sequence); "
        "2 records values a replay can hand back, the setup snapshot and the files the setup read "
        "(docs/plans/2026-10-16-m-a1-replay.md). Recording only.",
    )
    parser.add_argument(
        "--tyre-contact-log",
        action="store_true",
        help="Diagnostic: log each tyre's floor contact (PhysX contact report) every 0.1 s of the mission to "
        "tyre_contacts.npy (fork spacing plan, new plant candidate V1/V5).",
    )
    parser.add_argument(
        "--probe-geometry-urdf",
        type=Path,
        default=None,
        help="Steering left-asymmetry plan A10 (--steering-probe only): read the drive geometry (wheelbase, track, wheel "
        "radius, steering limit) from this URDF instead of --forklift-urdf -- a name-swapped model's own reads by name "
        "give a negative track.",
    )
    parser.add_argument(
        "--steering-probe",
        action="store_true",
        help="Diagnostic: after the spawn checks, drive scripted steering segments (standstill, "
        "forward, reverse at +-0.29 / +-0.36 1/m) and stop, recording the joints, efforts and truth "
        "pose (fork spacing plan, cause survey after the S4 rerun).",
    )
    parser.add_argument(
        "--repeat-at-near-capture",
        action="store_true",
        help="Diagnostic: take the --repeat-captures batch at the first near capture "
        "instead of at an observation attempt number (fork spacing plan, (B)).",
    )
    parser.add_argument(
        "--tracker-profile",
        choices=("current", "20260921"),
        default="current",
        help="20260921: the G2 baseline's tracking rules -- gear-change cusps and "
        "the observation stop at the goal tolerances (8 mm), no overshoot "
        "allowance. For the G2b diagnosis; current keeps today's rules.",
    )
    parser.add_argument(
        "--scene-requirements",
        type=Path,
        default=None,
        help="docs/plans/2026-10-27-scene-requirements.md: the requirements file (default: this checkout's "
        "config/scene_requirements.yaml). A --scene-file whose entry applies must meet one of its argument sets, "
        "or the run is refused before Isaac.",
    )
    parser.add_argument(
        "--requirements-profile",
        default=None,
        help="Scene requirements plan: compare this run with a declared purpose's argument set (e.g. ct_baseline, "
        "the live FAR+NEAR set of the CT batches); its recommends only warn. Unset: no profile is compared.",
    )
    parser.add_argument(
        "--scene-requirements-override",
        default=None,
        metavar="REASON",
        help="Scene requirements plan: run although the scene's or the profile's requirements are not met (a "
        "deliberate comparison, a run that does not transport); the reason and what differed are recorded.",
    )
    parser.add_argument(
        "--check-args",
        action="store_true",
        help="Preflight (docs/plans/2026-10-27-ws1-preflight.md): every check a run makes before Isaac -- these "
        "arguments and their contracts, the settings and the chassis files, the output not there yet, no misspelt "
        "--flag among the Kit arguments -- then ARGS_OK and exit 0, without importing Isaac or writing anything.",
    )
    args, unknown = parser.parse_known_args()
    args.session = False  # a session scene file sets it below (plan 2026-10-22-rigid-session-pallets)
    if args.bottom_deck_check != "off":
        # Plan 2026-10-19 task 4: the side legs and the insert permission are defined for a batch run on the
        # perception target only (an oracle target would be permitted 0.3 m off the pallet judged -- Codex task 3).
        # structure (plan 2026-10-27 section 2.1 g) runs the same legs under the same conditions.
        mode_ = args.bottom_deck_check
        if not args.use_perception or args.planning_target != "perception":
            parser.error(f"--bottom-deck-check {mode_} needs --use-perception and --planning-target perception")
        if args.near_tracking or args.pocket_check:
            parser.error(f"--bottom-deck-check {mode_} is not defined with --near-tracking or --pocket-check")
        if getattr(args, "live", False):
            parser.error(f"--bottom-deck-check {mode_} is a batch run (the live capture and plan worker paths are out "
                         "of its scope)")
        if args.repeat_captures:
            parser.error(f"--bottom-deck-check {mode_} is not defined with --repeat-captures")
    # Plan D1b: RTX RGB differs between processes even on the same timeline (probes v7-v9), and the learned proposer
    # reads RGB; a deterministic run takes the oracle instance masks (segmentation, identical once the frame is synced)
    # -- replaced before the learned inputs are checked, which it then does not need.
    # a local, not an args attribute: every args field is a near-field contract condition (Codex)
    learned_replaced = bool(args.deterministic and args.recognition_proposals == "learned")
    if learned_replaced:
        args.recognition_proposals = "oracle"
    if args.start_band_m is not None and (args.start_band_release != "on" or not args.start_band_m > 0.0):
        parser.error("--start-band-m needs --start-band-release on and a positive width (escape presteer plan D1)")
    if args.deterministic and args.record_boundary:
        parser.error("--deterministic is not combined with --record-boundary: a boundary record keeps RGB by content "
                     "hash, which the strict comparison cannot leave out (plan D1b)")
    # Stage 3's learned far proposals stand on their own inputs (checked before anything else reads them).
    if args.recognition_proposals == "learned":
        if args.recognition != "far":
            parser.error("--recognition-proposals learned needs --recognition far")
        if args.recognition_onnx is None or args.recognition_tau is None or args.recognition_learned_python is None:
            parser.error("--recognition-proposals learned needs --recognition-onnx, --recognition-tau and "
                         "--recognition-learned-python")
        if not args.recognition_onnx.is_file():
            parser.error(f"--recognition-onnx {args.recognition_onnx} is not a file")
    try:  # the display mode the run uses (the diagnostic variable may name stage or both; stage alone is refused)
        args.path_display = path_overlay.effective_mode(args.path_display)
    except ValueError as exc:
        parser.error(str(exc))
    if not (math.isfinite(args.path_display_pixel_lag_s) and args.path_display_pixel_lag_s >= 0.0):
        parser.error(f"--path-display-pixel-lag-s must be finite and >= 0, not {args.path_display_pixel_lag_s}")
    try:
        args.extra_views = MISSION_VIEWS.parse_extra_views(
            args.extra_views, args.video, args.use_perception
        )
    except ValueError as exc:
        parser.error(str(exc))
    if args.quarter_eye is not None and args.quarter_target is not None:
        if args.quarter_eye == args.quarter_target:
            parser.error("quarter eye and target must differ")
    # Explicit waypoints reproduce earlier diagnostic runs exactly; only the
    # default list gets run-time viewpoints appended after it.
    # The placement zone is the synthetic bay's; the factory layout has its own,
    # and a scene file its own zone and observation candidates.
    args.runtime_viewpoints = (
        args.observation_waypoints is None and args.layout == "bay"
    )
    if (args.layout == "scene") != (args.scene_file is not None):
        parser.error("--layout scene and --scene-file go together")
    if args.exit_clearance_m is not None:
        if args.layout != "scene":
            # Its obstacles are the scene file's walls.
            parser.error("--exit-clearance-m needs --layout scene")
        if not (math.isfinite(args.exit_clearance_m) and args.exit_clearance_m > 0):
            parser.error("--exit-clearance-m must be a positive number of metres")
    if not (math.isfinite(args.lidar_keepout_m) and args.lidar_keepout_m >= 0):
        parser.error("--lidar-keepout-m must be a finite non-negative number of metres")
    if getattr(args, "restart_confirm_scans", 0) < 0:
        parser.error("--restart-confirm-scans must be 0 (off) or a positive number of scans")
    for name_ in ("low_clearance_margin_m", "low_clearance_deviation_m"):
        if not (math.isfinite(getattr(args, name_)) and getattr(args, name_) >= 0):
            parser.error(f"--{name_.replace('_', '-')} must be a finite non-negative number of metres")
    if args.lidar_keepout_m > 0 and getattr(args, "grid_planning", False):
        parser.error("--lidar-keepout-m grows the scene's props, which --grid-planning plans without")
    if getattr(args, "exit_prefix_exempt", "off") == "on" and (
            args.layout != "scene" or args.obstacle_layer is None or args.near_tracking):
        # docs/plans/2026-10-28-exit-prefix-extract-rules.md D1: checked for the Riibotics scene runs (scene replan,
        # no grid planning); the near-tracking combination waits for its own check
        parser.error("--exit-prefix-exempt on needs --layout scene and --obstacle-layer, and not --near-tracking")
    if getattr(args, "live", False) and args.stand_wheel_hold != "off":
        # the live mission end zeroes the wheels and then releases the shared lock (live_runtime unlock_wheels);
        # the stand lock's ownership there is not settled (plan S1)
        parser.error("--stand-wheel-hold is for batch runs; not with --live")
    if args.return_cusp_replans < 0 or args.transport_cusp_replans < 0:
        parser.error("--return-cusp-replans and --transport-cusp-replans are counts (0 or more)")
    if args.layout == "scene":
        if args.min_obstacle_height_m is not None or args.prism_colliders:
            # The scene's low pallets are part of the scenario and its boxes are their own colliders.
            parser.error("--layout scene keeps its props as built: not with --min-obstacle-height-m or --prism-colliders")
        if args.grid_planning:
            # The LiDAR grid alone cannot see the scene's floor pallets (0.144 m under the 1.05 m plane).
            parser.error("--layout scene plans on its layout (the prior map): not with --grid-planning")
        if args.obstacle_layer is None:
            # The pickup estimate that replaces the true pallet in its plans is kept with the obstacle layer.
            parser.error("--layout scene needs --obstacle-layer")
        from scene_file import SESSION_FORMAT, load_scene, load_session, scene_format, session_as_scene

        # Plan 2026-10-22-rigid-session-pallets: a session scene (several rigid pallets, a mission each) is a live
        # console's own; its first mission sets the scene up.
        args.session = scene_format(args.scene_file) == SESSION_FORMAT
        first_ = session_as_scene(load_session(args.scene_file)) if args.session else load_scene(args.scene_file)
        if args.observation_waypoints is None:
            args.observation_waypoints = [list(w) for w in first_.observation_waypoints]
    # docs/plans/2026-11-04-line2-delivery-robustness.md V3: the along prior error and the round-1 injection are
    # batch-run stress tools -- a session's anchored neighbours and a live console would follow the moved prior
    if ((args.destination_prior_error_along_m or args.inject_round1_degenerate)
            and (getattr(args, "session", False) or args.live)):
        parser.error("--destination-prior-error-along-m and --inject-round1-degenerate are batch-run tools "
                     "(no session scene, no --live)")
    if args.docking_degenerate_continue == "on" and not args.d7_docking:
        parser.error("--docking-degenerate-continue on needs --d7-docking (the round-2 stop and its retry are D7's)")
    if args.observation_waypoints is None:
        # (-1.20, 0.30) moved ahead of (-0.10, -0.60): both plan equally well
        # for every seed that can reach either, but seed 3 only detects the
        # pallet from (-1.20, 0.30) -- (-0.10, -0.60) occludes the right
        # pocket there. No seed's chosen candidate changes except seed 3's
        # (confirmed 2026-09-19: re-running the full reachability sweep with
        # this order picks the same candidate as before for every other seed).
        # The last three (G4, 2026-10-02) are tried only after all five above
        # fail to plan or detect, so seeds served earlier never reach them.
        # Chosen by tools/observation_candidate_design.py on design seeds
        # 200-399 for pallets high in the bay, hidden from the far candidates
        # (docs/plans/2026-10-02-g4-observation-candidates.md).
        from forklift_core.planning.observation_viewpoints import DEFAULT_OBSERVATION_WAYPOINTS

        args.observation_waypoints = [list(w) for w in DEFAULT_OBSERVATION_WAYPOINTS]
    if not args.observation_waypoints:
        parser.error("--observation-waypoints requires at least one candidate")
    if args.slam_feedback is not None:
        if not (args.record_slam and args.use_perception):
            parser.error("--slam-feedback needs --record-slam and --use-perception")
        if args.planning_target == "oracle_nominal":
            parser.error("--slam-feedback forbids --planning-target oracle_nominal")
    if args.slam_noise_seed is not None and args.slam_feedback is None:
        parser.error("--slam-noise-seed requires --slam-feedback")
    if getattr(args, "insert_depth_check", "off") != "off" and (args.slam_feedback is None or args.live):
        # stage B2a: the noisy scans the SLAM link is sent; the match runs at the arrival tick, so not in a live loop
        parser.error("--insert-depth-check observe needs --slam-feedback and a batch run (not --live)")
    if getattr(args, "insert_depth_check", "off") != "off" and args.record_boundary:
        # Codex B2a review P2: the replay restores only the watched state, not the scan store the physics step fills
        parser.error("--insert-depth-check observe does not go with --record-boundary")
    if getattr(args, "insert_depth_check", "off") == "redrive" and (args.near_tracking or args.pocket_check):
        # stage B2b (Codex plan review 1 P2): near tracking's S4 verdict keys on each tick's path revision; D5's
        # certified volume is the first goal's depth -- a re-drive would sit in pocket_unverified until pocket_stop
        parser.error("--insert-depth-check redrive does not go with --near-tracking or --pocket-check")
    if getattr(args, "insert_depth_check", "off") == "redrive" and (
            args.grid_planning or args.layout == "factory" or args.new_obstacles is not None):
        # Codex B2b impl review 1 P2: the extract connection is checked as the planner's extract on props in a scene
        # run; the grid's band-cleared occupancy, the factory's pickup bounds and runtime-added boxes are not that
        parser.error("--insert-depth-check redrive does not go with --grid-planning, --layout factory or "
                     "--new-obstacles")
    if args.slam_map_bundle is not None and (args.slam_feedback is None or not args.expected_map_id):
        parser.error("--slam-map-bundle requires --slam-feedback and --expected-map-id")
    if args.expected_map_id is not None and args.slam_map_bundle is None:
        parser.error("--expected-map-id requires --slam-map-bundle")
    if args.slam_map_scene_change is not None and (args.slam_map_bundle is None or not args.slam_map_scene_change.strip()):
        parser.error("--slam-map-scene-change requires --slam-map-bundle and a reason")
    if args.scan_capture_poses is not None:
        if args.scan_capture_out is None or args.scan_capture_bundle is None:
            parser.error("--scan-capture-poses needs --scan-capture-out and --scan-capture-bundle")
        if not args.record_slam or args.obstacle_layer is None:
            parser.error("--scan-capture-poses needs --record-slam and the shared --obstacle-layer (the live send path)")
        if args.live or args.slam_feedback is not None:
            parser.error("--scan-capture-poses is a batch capture: not with --live or --slam-feedback")
    elif args.scan_capture_out is not None or args.scan_capture_bundle is not None:
        parser.error("--scan-capture-out and --scan-capture-bundle go with --scan-capture-poses")
    if args.start_known:  # the repro batch's H0 (diagnostic): a known start at a placed pose
        if args.start_pose is None or args.start_relocalize:
            parser.error("--start-known needs --start-pose and no --start-relocalize")
        if not args.live or args.slam_map_bundle is None:
            parser.error("--start-known is a live session on a survey map (--live, --slam-map-bundle)")
        if args.reloc_dir is not None or args.reloc_unattended or args.reloc_operator_timeout_s is not None:
            parser.error("--reloc-dir, --reloc-unattended and --reloc-operator-timeout-s go with --start-relocalize")
    elif args.start_relocalize:  # B-P2b (plan 1.1, 1.2)
        if args.start_pose is None or args.reloc_dir is None:
            parser.error("--start-relocalize needs --start-pose (where the truck is placed) and --reloc-dir")
        if not args.live or args.slam_map_bundle is None or args.obstacle_layer is None:
            parser.error("--start-relocalize is a live session on a survey map (--live, --slam-map-bundle) with the "
                         "shared --obstacle-layer (the live send path's LiDAR and noise)")
        timeout_ = args.reloc_operator_timeout_s
        if timeout_ is not None and not (math.isfinite(timeout_) and timeout_ > 0):
            parser.error("--reloc-operator-timeout-s must be a positive number of seconds")
    elif (args.start_pose is not None or args.reloc_dir is not None or args.reloc_unattended
          or args.reloc_operator_timeout_s is not None):
        parser.error("--start-pose, --reloc-dir, --reloc-unattended and --reloc-operator-timeout-s go with "
                     "--start-relocalize")
    if args.pose_diag_capture and args.record_boundary:
        # its plan_layers beside the Planner port's cache is not replayed (Codex capture re-review P2)
        parser.error("--pose-diag-capture does not go with --record-boundary")
    if args.pose_check == "on" and (not args.start_relocalize or args.pose_check_bounds is None):
        parser.error("--pose-check on needs --start-relocalize and --pose-check-bounds (every development value)")
    if getattr(args, "steering_probe_dump", False) and not args.steering_probe:
        parser.error("--steering-probe-dump goes with --steering-probe")
    if args.reloc_inject is not None and not (args.start_relocalize and args.reloc_unattended):
        parser.error("--reloc-inject is for unattended relocalization batches (--start-relocalize --reloc-unattended)")
    if not (math.isfinite(args.reloc_observe_move) and 0.0 <= args.reloc_observe_move <= 1.0):
        parser.error("--reloc-observe-move takes a distance in [0, 1] m")
    if args.reloc_observe_move > 0.0 and not (args.start_relocalize and args.reloc_unattended):
        parser.error("--reloc-observe-move is for unattended relocalization batches "
                     "(--start-relocalize --reloc-unattended)")
    if args.correction_inject is not None and (not args.reloc_unattended or args.pose_check == "off"):
        parser.error("--correction-inject is for unattended relocalization batches with --pose-check on or shadow")
    if args.raised_inject is not None and not (args.record_boundary and args.record_boundary_format == 2):
        # A2b-2: an injection exists to be replayed (the raised job itself is checked once its plan is frozen)
        parser.error("--raised-inject needs --record-boundary --record-boundary-format 2")
    if args.pose_check_contacts and args.pose_check == "off":
        parser.error("--pose-check-contacts goes with --pose-check on or shadow")
    if args.pose_shadow_audit and args.pose_check != "shadow":
        parser.error("--pose-shadow-audit goes with --pose-check shadow")
    if args.pose_check == "shadow" and not args.start_relocalize:
        parser.error("--pose-check shadow needs --start-relocalize")
    if args.pose_check != "on" and args.pose_check_bounds is not None:
        parser.error("--pose-check-bounds goes with --pose-check on")
    if args.slam_choice is not None and args.slam_feedback is None:
        parser.error("--slam-choice requires --slam-feedback")
    if args.odometry_heading == "gyro" and (args.gyro_model is None or args.encoder_model != "team_spec_quantized"
                                            or args.slam_feedback is None or not args.use_perception):
        parser.error("--odometry-heading gyro requires --gyro-model, --encoder-model team_spec_quantized, "
                     "--slam-feedback and --use-perception")
    if args.odometry_heading != "gyro" and (args.gyro_model is not None or args.gyro_fault_at is not None):
        parser.error("--gyro-model and --gyro-fault-at require --odometry-heading gyro")
    if args.perception_mount in ("carriage_low", "carriage_low_measured"):
        if not args.use_perception:
            parser.error("--perception-mount carriage_low needs --use-perception")
        if args.perception_camera_axes != "ros":
            parser.error("--perception-mount carriage_low needs ros camera axes")
        if args.perception_mount == "carriage_low" and "dls08_provisional" not in str(args.forklift_urdf):
            parser.error(
                "--perception-mount carriage_low is defined for dls08_provisional only"
            )
        if args.perception_mount == "carriage_low_measured" and "dls08_measured" not in str(args.forklift_urdf):
            parser.error("--perception-mount carriage_low_measured is defined for dls08_measured only")
    if args.near_capture_expected == "on" and not (args.use_perception and args.planning_target == "perception"):
        parser.error("--near-capture-expected on needs --use-perception and --planning-target perception")
    if args.adoption_zone_check == "on" and not args.use_perception:
        # plan 2026-10-28-adoption-zone-check: without perception nothing is adopted from an estimate (the scenario's
        # pickup is planned directly), so there is nothing to check -- refused rather than silently passed
        parser.error("--adoption-zone-check on needs --use-perception")
    if args.adoption_zone_margin_m is None:
        # plan 2026-10-28-adoption-zone-check 8a: by path, fixed now so the record carries the value used
        from forklift_core.mission.adoption_zone import default_margin

        args.adoption_zone_margin_m = default_margin(localized=bool(getattr(args, "slam_map_bundle", None)))
    if not (math.isfinite(args.adoption_zone_margin_m) and args.adoption_zone_margin_m >= 0):
        parser.error("--adoption-zone-margin-m must be a finite value >= 0")
    if args.near_capture_lower != "gate" and args.near_capture_expected != "on":
        parser.error(f"--near-capture-lower {args.near_capture_lower} needs --near-capture-expected on")
    if args.near_capture_refit < 0 or args.near_capture_ransac_iterations < 1:
        parser.error("--near-capture-refit must be >= 0 and --near-capture-ransac-iterations >= 1")
    if (args.near_capture_refit != 0 or args.near_capture_ransac_iterations != 200) and args.near_capture_expected != "on":
        parser.error("--near-capture-refit / --near-capture-ransac-iterations need --near-capture-expected on")
    if args.near_recapture_gap_m is not None:
        # C3 (plan 2026-10-27 T2): the second near capture is defined for a batch run of the near capture alone.
        if not (math.isfinite(args.near_recapture_gap_m) and args.near_recapture_gap_m > 0.0):
            parser.error("--near-recapture-gap-m must be a positive distance")
        if args.near_capture_expected != "on":
            parser.error("--near-recapture-gap-m needs --near-capture-expected on")
        if args.live:
            parser.error("--near-recapture-gap-m is a batch run (the live capture boundary is out of its scope)")
        if args.near_tracking or args.pocket_check:
            parser.error("--near-recapture-gap-m is not defined with --near-tracking or --pocket-check")
        if args.bottom_deck_check != "off":
            parser.error("--near-recapture-gap-m is not defined with --bottom-deck-check")
        if args.repeat_captures:
            parser.error("--near-recapture-gap-m is not defined with --repeat-captures")
    # Read by the mission options whether or not the detector runs (a run without --use-perception has none).
    args.pallet_prior_loaded = None
    if args.use_perception:
        if args.pallet_prior is None:
            parser.error("--pallet-prior is required with --use-perception")
        from forklift_core.perception.pallet_prior import load_pallet_prior

        try:
            args.pallet_prior_loaded = load_pallet_prior(args.pallet_prior)
        except (ValueError, OSError) as exc:
            parser.error(str(exc))
    if args.camera_inset and not (args.video and args.use_perception):
        parser.error("--camera-inset requires --video and --use-perception")
    if args.robot_camera and not (args.video and args.use_perception):
        parser.error("--robot-camera requires --video and --use-perception")
    if args.planning_target != "perception" and not args.use_perception:
        parser.error("--planning-target requires --use-perception")
    if args.repeat_captures < 0:
        parser.error("--repeat-captures must not be negative")
    if args.repeat_captures:
        if not args.use_perception or (
            (args.repeat_at_attempt is None) == (not args.repeat_at_near_capture)
        ):
            parser.error(
                "--repeat-captures requires --use-perception and one of "
                "--repeat-at-attempt or --repeat-at-near-capture"
            )
        if args.repeat_at_attempt is not None and args.repeat_at_attempt < 1:
            parser.error("--repeat-at-attempt counts from 1")
        if args.planning_target != "perception":
            parser.error("a repeat-capture run stops before planning")
    elif args.repeat_at_attempt is not None or args.repeat_at_near_capture:
        parser.error("--repeat-at-attempt or --repeat-at-near-capture requires --repeat-captures")
    if args.obstacles < 1 or args.max_sim_seconds <= 0:
        parser.error("obstacles and max-sim-seconds must be positive")
    if args.encoder_model != "reported" and args.pocket_check:
        # Codex (encoder implementation round 2): the pocket check takes a one-tick odometry speed as
        # its still-frame test and its frame-lag bound and records it for d5_replay; with quantised
        # counts (and the MT6701 hysteresis) neither holds, and no bound is defined yet.
        parser.error("--pocket-check is not defined for a team-spec --encoder-model yet (no speed bound / replay rule)")
    if args.encoder_model != "reported" and not args.record_slam:
        parser.error("--encoder-model reads the encoders into the SLAM record and odometry; it needs --record-slam")
    if args.steer_backlash_rad is not None and not (math.isfinite(args.steer_backlash_rad)
                                                     and 0.0 <= args.steer_backlash_rad <= 0.5):
        parser.error("--steer-backlash-rad must be in [0, 0.5] rad")
    for name_, value_ in (("--wheel-slip-seed", args.wheel_slip_seed), ("--wheel-radius-error", args.wheel_radius_error),
                          ("--wheel-spin-seed", args.wheel_spin_seed)):
        if value_ is not None and args.encoder_model == "reported":
            parser.error(f"{name_} changes what the encoders count; it needs a team-spec --encoder-model")
    defects_ = [n_ for n_, v_ in (("--steer-backlash-rad", args.steer_backlash_rad),
                                  ("--wheel-slip-seed", args.wheel_slip_seed),
                                  ("--wheel-radius-error", args.wheel_radius_error),
                                  ("--wheel-spin-seed", args.wheel_spin_seed)) if v_ is not None]
    if defects_ and args.record_boundary:
        parser.error(f"{', '.join(defects_)} not replayable with --record-boundary: the defects' state moves in the "
                     "physics step the replay does not run (Codex fix round 6 P2)")
    if args.steer_play_learn == "on" and args.record_boundary:
        parser.error("--steer-play-learn on is not replayable: the replay does not run the physics step the learner "
                     "is fed in (Codex fix round 5 P2)")
    if args.steer_play_learn == "on" and args.odometry_heading != "gyro":
        parser.error("--steer-play-learn on needs --odometry-heading gyro (a turn read from the steering would teach "
                     "the play from the sensor it compensates)")
    if args.wheel_radius_error is not None and not (math.isfinite(args.wheel_radius_error)
                                                     and abs(args.wheel_radius_error) <= 0.1):
        parser.error("--wheel-radius-error must be a fraction within +-0.1")
    if args.odometry_wheel_radius_m is not None:
        if not args.record_slam:
            parser.error("--odometry-wheel-radius-m is the SLAM odometry's radius; it needs --record-slam")
        if args.pocket_check:
            # The pocket check records a one-tick odometry speed for d5_replay, whose rule assumes the
            # geometric radius; not defined for a calibrated one yet.
            parser.error("--pocket-check is not defined for --odometry-wheel-radius-m yet")
        if not args.odometry_wheel_radius_m > 0:
            parser.error("--odometry-wheel-radius-m must be positive")
    if args.obstacle_layer is not None and not args.record_slam:
        parser.error("--obstacle-layer needs --record-slam (the scan tick lives there)")
    if args.obstacle_act and args.obstacle_layer is None:
        parser.error("--obstacle-act needs --obstacle-layer")
    if args.grid_planning and not args.obstacle_act:
        parser.error("--grid-planning needs --obstacle-act")
    if args.grid_planning and not (args.use_perception and args.planning_target == "perception"):
        # Without recognition, or with an oracle target, the planner reads the
        # pickup pallet's true pose (Codex checkpoint 14): grid planning plans
        # on perception only (plan audit table).
        parser.error("--grid-planning needs --use-perception and --planning-target perception")
    if args.grid_planning and args.runtime_viewpoints:
        # The runtime viewpoints count the pickup pallet's true rectangle as
        # occupied: a ground-truth planning input the grid plan must not have
        # (plan audit table, 2026-10-06 audit).
        parser.error("--runtime-viewpoints uses the true pallet rectangle; not with --grid-planning")
    if args.pocket_check and not args.obstacle_act:
        # Without the layer the check is never asked, without acting a zero
        # limit never reaches the wheels (Codex L3c P1).
        parser.error("--pocket-check needs --obstacle-layer and --obstacle-act")
    if args.new_obstacles is not None and args.obstacle_layer is None:
        parser.error("--new-obstacles needs --obstacle-layer")
    if args.d7_docking and args.slam_feedback is None:
        parser.error("--d7-docking retries the SLAM docking match; it needs --slam-feedback")
    if args.recognition == "far":
        # The near-field bounds were measured with the detector's far estimate: a run that changes it is
        # outside that contract (plan v2, Codex P1). Near tracking is left to the drive terms' measured
        # condition (recognition among its arguments, checked once the run is set up): the committed terms
        # (recognition off) refuse a far run, terms measured under it take it (near tracking re-measure,
        # docs/plans/2026-10-27-insertion-lateral-drift.md 5.3). The pocket check (D5) stays refused.
        if not args.use_perception or args.slam_feedback is None:
            parser.error("--recognition far needs --use-perception and --slam-feedback")
        if args.pocket_check:
            parser.error("--recognition far is not defined with --pocket-check")
        # A live run takes it too: its work on a thread of its own (docs/plans/2026-10-22-live-far-recognition.md).
        if args.recognition_frame_every <= 0 or args.recognition_pixel_lag_steps < 0:
            parser.error("--recognition-frame-every must be positive, --recognition-pixel-lag-steps nonnegative")
    if args.record_pocket_frames and args.slam_feedback is None:
        # The frames start after the near capture, which only SLAM runs make.
        parser.error("--record-pocket-frames needs --slam-feedback")
    if args.record_dwell_gaps is not None and not args.record_pocket_frames:
        parser.error("--record-dwell-gaps needs --record-pocket-frames")
    if args.measure_safety_stops_m is not None and (not args.record_pocket_frames or args.record_dwell_gaps is not None):
        parser.error("--measure-safety-stops-m needs --record-pocket-frames and excludes --record-dwell-gaps")
    if args.approach_straight_speed_mps is not None and not (
        math.isfinite(args.approach_straight_speed_mps) and 0.0 < args.approach_straight_speed_mps <= 1.0
    ):
        parser.error("--approach-straight-speed-mps must be in (0, 1] m/s")
    if args.near_tracking and (args.slam_feedback is None or not args.use_perception
                               or args.near_drive_terms is None or args.approach_straight_speed_mps is None):
        parser.error("--near-tracking needs --slam-feedback, --use-perception, --near-drive-terms and "
                     "--approach-straight-speed-mps (the near-field cruise)")
    if args.near_tracking and (args.measure_safety_stops_m is not None or args.record_dwell_gaps is not None):
        parser.error("--near-tracking excludes the scheduled stops and dwells of the measurement runs")
    if args.near_tracking_stop_at is not None and not args.near_tracking:
        parser.error("--near-tracking-stop-at needs --near-tracking")
    if args.live and args.mission_commands is not None:
        parser.error("--live takes the operator's commands; not with --mission-commands")
    if args.live and args.repeat_captures:
        parser.error("--live does not take --repeat-captures (its captures bypass the stop boundary, plan C2)")
    if args.live and args.record_boundary:
        parser.error("--live is not replayed: not with --record-boundary (plan C4)")
    if getattr(args, "session", False):
        # Plan 2026-10-22-rigid-session-pallets section 2: a session is run from the console, its near capture's
        # refusals redrawn (the neighbour sweep, 2.6); the bottom-deck legs and near tracking are not defined for it.
        if not args.live and args.scan_capture_poses is None:  # a scan capture ends before any mission (plan B4a)
            parser.error("a session scene file needs --live")
        if args.near_capture_redraw != "always":
            parser.error("a session scene file needs --near-capture-redraw always")
        if args.near_tracking or getattr(args, "bottom_deck_check", "off") != "off" or args.record_pocket_frames:
            # (the pocket recorder's truth has no pallet id: one pallet's record -- Codex PR 3 impl round 1 P3)
            parser.error("a session scene file is not defined with --near-tracking, --bottom-deck-check on or "
                         "--record-pocket-frames")
    if args.return_turnaround is None:
        args.return_turnaround = bool(args.live)  # plan D11: on for a live run, off for a batch one (as before)
    if args.live_test_far_zone_offset_m is not None and (not args.live or args.recognition != "far"):
        parser.error("--live-test-far-zone-offset-m needs --live and --recognition far")
    if (args.live_test_prep_renders or args.live_test_prep_wait_s) and not args.live:
        parser.error("--live-test-prep-renders / --live-test-prep-wait-s need --live (plan 5.24 G5-0 arms)")
    if args.live_test_prep_renders and args.live_test_prep_wait_s:
        parser.error("--live-test-prep-renders and --live-test-prep-wait-s are separate arms (plan 5.24)")
    if not 0.0 <= args.live_test_prep_wait_s <= 30.0:
        parser.error("--live-test-prep-wait-s must be in [0, 30]")
    if args.layer_worker != "off":
        if not args.live:
            parser.error("--layer-worker needs --live (a batch run and the replay gate refresh in place)")
        if args.near_tracking or args.record_boundary or args.deterministic:
            parser.error("--layer-worker is not combined with --near-tracking, --record-boundary or --deterministic")
        if not 2 <= args.layer_worker_k <= 4:
            parser.error("--layer-worker-k must be 2..4 (real-time plan 5.28 registration)")
        if not args.layer_worker_timeout_s > 0:
            parser.error("--layer-worker-timeout-s must be positive")
        if os.environ.get("FORKLIFT_LIVE_ASYNC_PLAN", "1") == "0":
            parser.error("--layer-worker needs the asynchronous planning (a synchronous capture steps inside a tick)")
        if args.layer_worker == "thread" and (os.environ.get("FORKLIFT_KERNELS_DUAL") or os.environ.get("FORKLIFT_PERF_DUMP")):
            parser.error("--layer-worker thread is not combined with FORKLIFT_KERNELS_DUAL or FORKLIFT_PERF_DUMP (their "
                         "decorators change process-wide state off the main thread)")
    import latency_injection as latency_module  # the latency test (plan 2026-11-11): parsed here, refused early

    try:  # not kept on args: the arguments record and the near contract see the options as given
        latency_slam_ = latency_module.parse_slam(args.latency_slam)
        latency_layer_ = latency_module.parse_layer(args.latency_layer)
    except ValueError as exc:
        parser.error(str(exc))
    if (latency_slam_ or latency_layer_) and args.live:
        parser.error("--latency-slam / --latency-layer are batch only (latency test A; a live run has its own async paths)")
    if latency_slam_ and not (args.record_slam and args.slam_feedback is not None):
        parser.error("--latency-slam needs the SLAM feedback (--record-slam --slam-feedback)")
    if (latency_slam_ or latency_layer_ or args.latency_plan_ms) and args.record_boundary:
        parser.error("the latency test's options are not combined with --record-boundary")
    if latency_layer_:
        if args.obstacle_layer is None:
            parser.error("--latency-layer needs --obstacle-layer")
        if args.layer_worker != "off":
            parser.error("--latency-layer is not combined with --layer-worker")
        if args.near_tracking or args.record_boundary:
            parser.error("--latency-layer is not combined with --near-tracking or --record-boundary")
    if args.layer_latency_budget_s is not None and not (math.isfinite(args.layer_latency_budget_s)
                                                        and args.layer_latency_budget_s >= 0):
        parser.error("--layer-latency-budget-s must be a finite number >= 0")
    if args.layer_latency_budget is not None or args.layer_latency_budget_s is not None:
        if args.obstacle_layer is None or not args.obstacle_act:
            parser.error("--layer-latency-budget(-s) needs --obstacle-layer and --obstacle-act (its stop acts)")
        if args.layer_latency_budget is not None:
            if not args.layer_latency_budget.is_file():
                parser.error(f"--layer-latency-budget {args.layer_latency_budget}: no such file")
            if str(Path(__file__).resolve().parent) not in sys.path:
                sys.path.insert(0, str(Path(__file__).resolve().parent))
            import obstacle_layer as budget_module_

            try:
                budget_module_.load_budget_file(args.layer_latency_budget)
            except ValueError as exc:
                parser.error(f"--layer-latency-budget: {exc}")
    if args.latency_plan_ms:
        if not args.live:
            parser.error("--latency-plan-ms is live only (latency test B; a batch run has no planning worker)")
        if not (math.isfinite(args.latency_plan_ms) and args.latency_plan_ms >= 0):
            parser.error("--latency-plan-ms must be a finite number >= 0")
    if args.live_capture_dump == "async" and not args.live:
        parser.error("--live-capture-dump async needs --live (a batch run writes its capture files in place)")
    if not args.live and (args.live_test_permit_compare or args.live_test_scan_silence or args.live_test_no_pallet_permit
                          or args.live_test_recovery_blocked or args.live_test_return_correction_drops
                          or args.live_test_push_pallet or args.live_test_fail_at or args.live_test_kill_worker):
        parser.error("--live-test-permit-compare and --live-test-scan-silence are for --live runs only")
    if args.live and not 0 < args.live_factor <= 1:
        # The limits are divided by it (plan C4a); above 1 the 0.05 s tick would exceed a quarter of the command age.
        parser.error("--live-factor must be in (0, 1]")
    if args.live_camera_latency_bound_s is not None and not (math.isfinite(args.live_camera_latency_bound_s)
                                                           and args.live_camera_latency_bound_s > 0):
        parser.error("--live-camera-latency-bound-s must be a positive finite number")
    if not (math.isfinite(args.live_camera_pixel_lag_s) and args.live_camera_pixel_lag_s >= 0):
        parser.error("--live-camera-pixel-lag-s must be a non-negative finite number")
    if args.mission_commands is not None:
        # M-a3 (plan E4, E7, E9): command stops decelerate on the obstacle layer's stopping model; the near-field
        # bounds were measured without pauses; scheduled stops, dwells and the e-stop probe keep their own clocks;
        # a boundary record of a command run lands with the stop kinds (M-a3d).
        if not args.obstacle_act:
            parser.error("--mission-commands needs --obstacle-act")
        if args.near_tracking or args.record_pocket_frames or args.measure_safety_stops_m is not None \
                or args.estop_probe is not None or (args.record_boundary and args.record_boundary_format != 2):
            parser.error("--mission-commands excludes --near-tracking, --record-pocket-frames, "
                         "--measure-safety-stops-m, --estop-probe and a format-1 --record-boundary")
        try:
            args.mission_schedule, args.mission_stop_kinds = load_mission_schedule(args.mission_commands)
        except (OSError, ValueError) as exc:
            parser.error(f"--mission-commands: {exc}")
    inject_sizes = (args.near_inject_lateral_m, args.near_inject_yaw_rad)
    if not all(math.isfinite(v) for v in inject_sizes):
        parser.error("--near-inject-lateral-m and --near-inject-yaw-rad must be finite")
    if args.near_inject is not None:
        if not args.near_tracking:
            parser.error("--near-inject needs --near-tracking")
        if sum(1 for v in inject_sizes if v != 0.0) != 1:
            # Plan D8 S4c-1: a lateral and a yaw bias together leave the 1.0 m correction box.
            parser.error("--near-inject needs exactly one of --near-inject-lateral-m and --near-inject-yaw-rad")
    elif any(v != 0.0 for v in inject_sizes):
        parser.error("--near-inject-lateral-m / --near-inject-yaw-rad need --near-inject")
    if args.near_capture_redraw == "off" and not args.near_tracking:
        parser.error("--near-capture-redraw off needs --near-tracking")
    if args.near_capture_box_yaw_rad != 0.05:
        if not args.near_tracking and args.near_capture_redraw != "always":
            parser.error("--near-capture-box-yaw-rad needs --near-tracking or --near-capture-redraw always")
        if not (math.isfinite(args.near_capture_box_yaw_rad) and 0.0 < args.near_capture_box_yaw_rad <= 0.05):
            # Narrower only: the default box is the one the v3.7 collision finding fixed.
            parser.error("--near-capture-box-yaw-rad must be in (0, 0.05] rad")
    if args.near_capture_redraw_lateral_m != 0.05:
        if args.near_tracking or args.near_capture_redraw != "always":
            parser.error("--near-capture-redraw-lateral-m needs --near-capture-redraw always without --near-tracking")
        if not (math.isfinite(args.near_capture_redraw_lateral_m) and 0.05 <= args.near_capture_redraw_lateral_m <= 0.10):
            parser.error("--near-capture-redraw-lateral-m must be in [0.05, 0.10] m")
    if args.near_inject_roof_off and not args.near_tracking:
        parser.error("--near-inject-roof-off needs --near-tracking")
    if args.inject_near_end_detour and args.near_end_stand == "off":
        parser.error("--inject-near-end-detour needs --near-end-stand shadow or on")
    if getattr(args, "near_observe_arrival", None) is not None:
        if args.near_end_stand != "on":
            parser.error("--near-observe-arrival needs --near-end-stand on (off has no taker for a narrowed stand, "
                         "shadow only delays the arrival)")
        try:
            near_observe_arrival_of(args)
        except ValueError as exc:
            parser.error(str(exc))
    if getattr(args, "loaded_curvature_rule", None) is not None:
        from loaded_curvature_rule import load_rule

        try:
            load_rule(args.loaded_curvature_rule)
        except (OSError, ValueError) as exc:
            parser.error(str(exc))
    detour_size_ = getattr(args, "inject_near_end_detour_size", None)
    if detour_size_ is not None:
        if not getattr(args, "inject_near_end_detour", False):
            parser.error("--inject-near-end-detour-size needs --inject-near-end-detour")
        try:
            parse_bounds_pair(detour_size_, "--inject-near-end-detour-size", (0.2, 0.3))
        except ValueError as exc:
            parser.error(str(exc))
    if args.near_drop_frames_from_m is not None:
        if not args.near_tracking:
            parser.error("--near-drop-frames-from-m needs --near-tracking")
        if not (math.isfinite(args.near_drop_frames_from_m) and -0.3 < args.near_drop_frames_from_m <= 0.5):
            # At most 0.5 m: the 0.6 m correction point has closed, so no correction is open.
            parser.error("--near-drop-frames-from-m must be in (-0.3, 0.5] m")
    from insertion_geometry import (
        assert_pallet_urdf_matches_geometry,
        assert_pallet_urdf_matches_named_boxes,
        read_chassis_reference_m,
    )

    from forklift_core.perception.pallet_geometry import load_pallet_geometry

    try:
        pallet_geometry = load_pallet_geometry(args.pallet_geometry)
        assert_pallet_urdf_matches_geometry(
            args.pallet_urdf,
            pallet_geometry.overall_depth_m,
            pallet_geometry.overall_width_m,
        )
        assert_pallet_urdf_matches_named_boxes(args.pallet_urdf, pallet_geometry, article=args.pallet_article)
        axle_to_fork_tip_m, rear_axle_offset_m = read_chassis_reference_m(
            args.forklift_urdf
        )
    except ValueError as exc:
        parser.error(str(exc))
    args.axle_to_fork_tip_m = axle_to_fork_tip_m
    args.rear_axle_offset_m = rear_axle_offset_m
    args.pallet_geometry_loaded = pallet_geometry
    # Kit's --portable-root and related application arguments are consumed by Kit.
    args.kit_arguments = unknown
    # Deterministic-run plan D1: a synced frame does not trail its step, so the far driving frames' pixel lag is 0;
    # what was asked is kept in the run's record.
    args.deterministic_overrides = {}
    if args.deterministic and args.recognition_pixel_lag_steps:
        args.deterministic_overrides["recognition_pixel_lag_steps"] = args.recognition_pixel_lag_steps
        args.recognition_pixel_lag_steps = 0
    if learned_replaced:  # replaced above (plan D1b)
        args.deterministic_overrides["recognition_proposals"] = "learned"
    return args


def yaw_and_tilt(quaternion: np.ndarray) -> tuple[float, float]:
    """Return world yaw and z-axis tilt from scalar-first quaternion."""
    w, x, y, z = quaternion
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    tilt = math.acos(float(np.clip(1 - 2 * (x * x + y * y), -1, 1)))
    return yaw, tilt


def require(condition: bool, reason: str) -> None:
    """A failed experimental invariant always aborts, even under Python -O."""
    if not condition:
        raise RuntimeError(reason)


class SessionFailure(RuntimeError):
    """A real-time run's failure that ends the session, not only its mission: the SLAM link (a missed reply, a
    queue that does not drain, a failed or closed bridge) or its warm-up (real-time plan D9a). The reason reads as
    a ``require`` failure would; a live console that keeps the runner up across missions tells it apart by type."""


# EPAL 6 fork spacing plan, cause survey after the S4 rerun: the steering response probe. The recorded
# runs show the front-left wheel short of its command while the body follows that wheel's curvature;
# this drives scripted segments (standstill, forward, reverse at each curvature) through the runner's
# own command path (Ackermann targets, the steering rate limit, the wheel-rate slew) and records the
# joints, their efforts and the truth pose every physics tick.
# Fork spacing plan, cause separation E: scene and drive settings a settings file may set for a
# --steering-probe only (numbers, as every settings value must be: 1 switches a flag on).
DIAGNOSTIC_PROBE_SETTINGS = ("physx_friction_correlation_distance_m", "physx_solver_pgs", "physx_enable_stabilization",
                             "tyre_damping_combine_max", "wheel_drive_damping", "physx_external_forces_every_iteration")
# The steering left-asymmetry plan's probe arms (steering_probe_arms.PROBE_ARM_SETTINGS, the same names -- a unit test
# holds the two equal; listed here so a run without them does not import that module).
PROBE_ARM_SETTINGS = ("probe_fix_base_z_m", "probe_load_kg", "probe_load_dx_m", "probe_load_dz_m", "probe_lift_m",
                      "probe_front_tyre_frictionless", "probe_shim_wheel", "probe_shim_height_m",
                      "probe_spawn_yaw_offset_rad", "probe_assign_by_y", "probe_front_spin_free", "probe_clear_area")
TYRE_LINKS = tuple(f"/World/Forklift/{n}" for n in ("front_left_wheel", "front_right_wheel", "rear_left_wheel", "rear_right_wheel"))
PROBE_CURVATURES = (0.29, -0.29, 0.36, -0.36)
PROBE_SPEED_MPS = 0.25
PROBE_FAST_MPS = 0.6  # shorter arcs: the run starts facing the pallet about 5 m ahead


def odometry_wheel_radius(args) -> float:
    """The rear wheel radius the SLAM odometry integrates with: --odometry-wheel-radius-m when given,
    else the chassis model's geometric radius (fork spacing plan, 16th draft: odometry-only radius)."""
    if args.odometry_wheel_radius_m is not None:
        return float(args.odometry_wheel_radius_m)
    return float(args.drive_geometry.wheel_radius_m)


def age_table_problem(table: dict, args) -> str | None:
    """Why an odometry age-error table does not cover this run's odometry (same encoder model, same
    odometry wheel radius; forklift_core.localization.encoders.odometry_table_problem), or None."""
    from forklift_core.localization.encoders import odometry_table_problem

    heading = getattr(args, "odometry_heading", "steering")
    gyro = {}
    if getattr(args, "scan_capture_poses", None) is not None:
        # B-P1 (plan B4a): a scan capture teleports and integrates no odometry; its obstacle layer is the survey's
        # (matched to the bundle by content), so the heading is the table's own. Model and radius are still checked.
        noise = table.get("noise") or {}
        heading = noise.get("odometry_heading", "steering")
        gyro = {k: noise.get(k) for k in ("gyro_model_sha256", "gyro_mount")} if heading == "gyro" else {}
    elif heading == "gyro":  # the table must have drawn this run's gyro model, in this run's camera mount
        from forklift_core.localization.gyro import GyroModel

        gyro = {"gyro_model_sha256": GyroModel.load(args.gyro_model)[1], "gyro_mount": args.perception_mount}
    return odometry_table_problem(table, encoder_model=args.encoder_model, wheel_radius_m=odometry_wheel_radius(args),
                                  geometric_radius=args.odometry_wheel_radius_m is None, odometry_heading=heading,
                                  **gyro)


def probe_segments() -> list[tuple[str, float, float, float]]:
    """(label, speed m/s, curvature 1/m, seconds): standstill steering steps, then the same
    curvatures rolling forward and in reverse at 0.25 m/s, then at 0.6 m/s, each between straight
    stretches (a forward run is followed by its reverse, so the truck comes back)."""
    out = [("settle", 0.0, 0.0, 1.0)]
    out += [("still", 0.0, k, 2.5) for k in PROBE_CURVATURES]
    out.append(("still", 0.0, 0.0, 1.5))
    for label, speed, arc in (("fwd", PROBE_SPEED_MPS, 2.5), ("rev", -PROBE_SPEED_MPS, 2.5),
                              ("fwd_fast", PROBE_FAST_MPS, 1.0), ("rev_fast", -PROBE_FAST_MPS, 1.0)):
        out.append((label, speed, 0.0, 1.5 if arc > 2 else 1.0))
        out += [(label, speed, k, arc) for k in PROBE_CURVATURES]
        out += [(label, speed, 0.0, 1.0 if arc > 2 else 0.5), ("stop", 0.0, 0.0, 1.5)]
    return out


TYRE_FIELDS = ("Jx", "Jy", "Jz", "Mx", "My", "Mz", "floor_contacts", "min_separation_m", "other_contacts", "other_impulse")


def probe_window_metrics(rows, c: dict, dt: float, wheel_kappa, target_speed: float, radius: float) -> dict:
    """Curvature from both front wheels' actual angles and from the truth rear pose, their residual,
    and the rolling ratio (rear-axle longitudinal speed over the two rear wheels' actual rate x radius)
    over a steady window."""
    q_fl, q_fr = float(np.mean(rows[:, c["q_FL"]])), float(np.mean(rows[:, c["q_FR"]]))
    k_fl, k_fr = wheel_kappa(q_fl, q_fr)
    dx, dy = np.diff(rows[:, c["rear_x"]]), np.diff(rows[:, c["rear_y"]])
    yaw = np.unwrap(rows[:, c["rear_yaw"]])
    ds = float(np.sum(np.hypot(dx, dy)))
    sign = 1.0 if target_speed >= 0 else -1.0
    k_true = sign * float(yaw[-1] - yaw[0]) / ds if ds > 0.02 else None
    v_long = (dx * np.cos(yaw[1:]) + dy * np.sin(yaw[1:])) / dt
    w = (rows[1:, c["w_RL"]] + rows[1:, c["w_RR"]]) / 2
    ratio = float(np.mean(v_long) / np.mean(w * radius)) if abs(float(np.mean(w))) > 1e-3 else None
    return {"kappa_FL": k_fl, "kappa_FR": k_fr, "kappa_avg": (k_fl + k_fr) / 2, "kappa_true": k_true,
            "residual": None if k_true is None else k_true - (k_fl + k_fr) / 2, "rolling_ratio": ratio,
            "err_FL_mrad": float(np.mean(rows[:, c["q_FL"]] - rows[:, c["target_FL"]])) * 1e3,
            "err_FR_mrad": float(np.mean(rows[:, c["q_FR"]] - rows[:, c["target_FR"]])) * 1e3}


def probe_segments_long_reverse_first() -> list[tuple[str, float, float, float]]:
    """probe_segments_long() with each forward/reverse pair swapped (cause separation E: order and
    contact history apart from the direction)."""
    out, segs, i = [], probe_segments_long(), 0
    while i < len(segs):
        if segs[i][0].startswith("fwd") and i + 2 < len(segs) and segs[i + 2][0].startswith("rev"):
            out += [segs[i + 2], segs[i + 1], segs[i], segs[i + 3]]
            i += 4
        else:
            out.append(segs[i])
            i += 1
    return out


def probe_segments_long() -> list[tuple[str, float, float, float]]:
    """The long steady-state set (new plant candidate, diagnostic D-a): straight runs long enough to
    settle after the 0.8 m/s^2 slew, and the 0.6 m/s full-command arcs held longer; each forward run
    is followed by the same reverse run so the truck comes back."""
    out = [("settle", 0.0, 0.0, 1.0)]
    for label, speed, seconds in (("fwd", PROBE_SPEED_MPS, 4.0), ("rev", -PROBE_SPEED_MPS, 4.0),
                                  ("fwd_fast", PROBE_FAST_MPS, 3.5), ("rev_fast", -PROBE_FAST_MPS, 3.5)):
        out += [(label, speed, 0.0, seconds), ("stop", 0.0, 0.0, 1.5)]
    for kappa in (0.36, -0.36):
        out += [("fwd_fast", PROBE_FAST_MPS, kappa, 2.5), ("stop", 0.0, 0.0, 1.5),
                ("rev_fast", -PROBE_FAST_MPS, kappa, 2.5), ("stop", 0.0, 0.0, 1.5)]
    return out


def tyre_floor_forces(stage_wheels: tuple[str, ...]) -> list[list[float]]:
    """Per tyre (in stage_wheels order), from this step's PhysX contact report against everything
    outside the robot (TYRE_FIELDS): the floor contacts' (normal within 0.9 of vertical -- classified by
    the normal, not by the other actor) summed impulse (x, y, z) as the report gives it and its moment
    about the world origin summed per contact point (p x J -- not the mean point times the sum), their
    count and smallest separation; the other contacts' count and summed impulse magnitude. NaN when the
    report is unavailable. Divide impulses by the step for force. Sign: standing, the floor impulses sum
    to about -weight x dt, so the floor's push on the truck is the negative of J and of p x J (fork
    spacing plan, D-c). Friction anchor impulses, which PhysX reports apart from contact points, are
    not summed here."""
    out = [[0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, math.inf, 0.0, 0.0] for _ in stage_wheels]
    try:
        from omni.physx import get_physx_simulation_interface
        from pxr import PhysicsSchemaTools

        headers, data = get_physx_simulation_interface().get_contact_report()
    except Exception:  # noqa: BLE001 -- recorded as missing
        return [[math.nan] * len(TYRE_FIELDS) for _ in stage_wheels]
    for header in headers:
        paths = (str(PhysicsSchemaTools.intToSdfPath(header.actor0)), str(PhysicsSchemaTools.intToSdfPath(header.actor1)))
        for w, wheel in enumerate(stage_wheels):
            if wheel not in paths:
                continue
            other = paths[1] if paths[0] == wheel else paths[0]
            if other.startswith("/World/Forklift"):
                continue
            sign = 1.0 if paths[1] == wheel else -1.0  # the impulse acts on actor1 (+) or actor0 (-)
            row = out[w]
            for k in range(header.contact_data_offset, header.contact_data_offset + header.num_contact_data):
                c = data[k]
                j = np.array([float(c.impulse[0]), float(c.impulse[1]), float(c.impulse[2])]) * sign
                if abs(float(c.normal[2])) >= 0.9:
                    p_ = np.array([float(c.position[0]), float(c.position[1]), float(c.position[2])])
                    m = np.cross(p_, j)
                    for i in range(3):
                        row[i] += float(j[i])
                        row[3 + i] += float(m[i])
                    row[6] += 1.0
                    row[7] = min(row[7], float(c.separation))
                else:
                    row[8] += 1.0
                    row[9] += float(np.linalg.norm(j))
    for row in out:
        if row[7] == math.inf:
            row[7] = math.nan
    return out


def run_steering_probe(world, robot, wheels, steers, settings, args, action_type, ackermann, out_dir,
                       arms=None, lift_index=None, scene_pallet=None) -> dict:
    """Drive probe_segments() (or probe_segments_long()) and return a per-segment summary; the per-tick
    record goes to steering_probe.npz. Segment summaries use the last second of each segment, plus the
    steady window when one exists. ``arms``: the steering left-asymmetry plan's run-time arms and extra
    records (steering_probe_arms.ProbeRuntime -- its per-tick record goes to steering_probe_arms.npz)."""
    segments = {"long": probe_segments_long, "long_reverse_first": probe_segments_long_reverse_first,
                "standard": probe_segments}[args.steering_probe_set]()
    dt = 1.0 / float(settings["physics_hz"])
    geometry = args.drive_geometry
    offset = abs(float(args.rear_axle_offset_m))
    stage_wheels = TYRE_LINKS
    names = list(robot.dof_names)
    if arms is not None:
        steers, wheels, stage_wheels = arms.assign(names, steers, wheels, stage_wheels)
        arms.setup(world, names, action_type, lift_index, dt, scene_pallet=scene_pallet)
    steering = np.asarray(robot.get_joint_positions()[steers], dtype=float).copy()
    if getattr(args, "steering_probe_dump", False):
        # plan 2026-11-17-model-symmetry-check 1: after the arms' setup (D1's merged load), a 1 s stand, then the dump
        probe_model_dump(world, robot, wheels, steers, steering, action_type, dt, stage_wheels, out_dir)
    speed = 0.0
    rows, efforts_applied, efforts_measured, joint_forces, tyre_contacts = [], [], [], [], []
    # The 6-D incoming joint force of each wheel's support joint (front: the steering joint, rear: the
    # spin joint) -- its vertical part is the wheel's share of the truck's weight.
    try:
        body_names = list(robot._articulation_view.body_names)
    except Exception:  # noqa: BLE001 -- recorded for the analysis only
        body_names = []
    t0 = float(world.current_time)
    for index, (label, target_speed, kappa, seconds) in enumerate(segments):
        for _ in range(int(round(seconds / dt))):
            if speed * target_speed < 0:
                target = 0.0
            else:
                target = target_speed
            speed += float(np.clip(target - speed, -COMMAND_ACCEL_MPS2 * dt, COMMAND_ACCEL_MPS2 * dt))
            drive = ackermann(speed, kappa, geometry)
            rate = settings["steering_command_rate_rad_s"] * dt
            steering += np.clip(np.asarray(drive.steering_rad) - steering, -rate, rate)
            rates = np.asarray(drive.wheel_rates_rad_s, dtype=float)
            robot.apply_action(action_type(joint_velocities=rates, joint_indices=wheels))
            robot.apply_action(action_type(joint_positions=steering.copy(), joint_indices=steers))
            world.step(render=False)
            q = np.asarray(robot.get_joint_positions(), dtype=float)
            qd = np.asarray(robot.get_joint_velocities(), dtype=float)
            position, orientation = robot.get_world_pose()
            quat = np.asarray(orientation, dtype=float)
            yaw, _ = yaw_and_tilt(quat)
            w_, x_, y_, z_ = quat
            roll = math.atan2(2 * (w_ * x_ + y_ * z_), 1 - 2 * (x_ * x_ + y_ * y_))
            pitch = math.asin(max(-1.0, min(1.0, 2 * (w_ * y_ - z_ * x_))))
            rear = (float(position[0]) - offset * math.cos(yaw), float(position[1]) - offset * math.sin(yaw), yaw)
            rows.append([float(world.current_time) - t0, index, speed, kappa, *drive.steering_rad, *steering,
                         *q[steers], *qd[steers], *drive.wheel_rates_rad_s, *qd[wheels], *rear,
                         float(position[2]), roll, pitch, *q[wheels]])
            tyre_contacts.append(tyre_floor_forces(stage_wheels))
            if arms is not None:
                arms.tick()
            try:
                joint_forces.append(np.asarray(robot.get_measured_joint_forces(), dtype=float).reshape(-1, 6))
            except Exception:  # noqa: BLE001
                joint_forces.append(np.full((1, 6), math.nan))
            for store, name in ((efforts_applied, "get_applied_joint_efforts"), (efforts_measured, "get_measured_joint_efforts")):
                try:
                    e = np.asarray(getattr(robot, name)(), dtype=float)
                    store.append([*e[steers], *e[wheels[:2]]])
                except Exception:  # noqa: BLE001 -- the API differs between Isaac releases; record what exists
                    store.append([math.nan] * 4)
    x = np.asarray(rows, dtype=float)
    columns = ("t", "segment", "speed_cmd", "kappa_cmd", "target_FL", "target_FR", "cmd_FL", "cmd_FR",
               "q_FL", "q_FR", "qd_FL", "qd_FR", "w_cmd_FL", "w_cmd_FR", "w_cmd_RL", "w_cmd_RR",
               "w_FL", "w_FR", "w_RL", "w_RR", "rear_x", "rear_y", "rear_yaw", "base_z", "roll", "pitch",
               # Wheel joint angles (cause separation E): a creep in the rates is a real rotation only if
               # these advance by the integrated rate.
               "p_FL", "p_FR", "p_RL", "p_RR")
    np.savez(out_dir / "steering_probe.npz", record=x, columns=np.array(columns),
             efforts_applied=np.asarray(efforts_applied), efforts_measured=np.asarray(efforts_measured),
             effort_columns=np.array(("steer_FL", "steer_FR", "spin_FL", "spin_FR")),
             joint_forces=np.asarray(joint_forces, dtype=float), body_names=np.array(body_names),
             tyre_contacts=np.asarray(tyre_contacts, dtype=float), tyre_names=np.array(stage_wheels),
             tyre_fields=np.array(TYRE_FIELDS),
             dof_names=np.array(names))
    half, wheelbase = geometry.track_m / 2, geometry.wheelbase_m

    def wheel_kappa(left, right):
        tl, tr = math.tan(left), math.tan(right)
        return tl / (wheelbase + tl * half), tr / (wheelbase - tr * half)

    summary = []
    for index, (label, target_speed, kappa, seconds) in enumerate(segments):
        tick = int(round(min(1.0, seconds / 2) / dt))  # the segment's last half, at most 1 s
        seg = x[x[:, 1] == index][-tick:]
        whole = x[x[:, 1] == index]
        c = {k: i for i, k in enumerate(columns)}
        # The 13th draft's steady window: both wheels |qdot| < 0.02 rad/s and |d error/dt| < 5 mrad/s,
        # the longest such run in the segment's second half, used when >= 0.3 s.
        late = whole[len(whole) // 2:]  # not `half`: wheel_kappa reads the half track by that name
        steady_mask = np.zeros(len(late), dtype=bool)
        if len(late) > 2:
            err_l = late[:, c["q_FL"]] - late[:, c["target_FL"]]
            err_r = late[:, c["q_FR"]] - late[:, c["target_FR"]]
            slope = np.maximum(np.abs(np.gradient(err_l, dt)), np.abs(np.gradient(err_r, dt)))
            steady_mask = (np.abs(late[:, c["qd_FL"]]) < 0.02) & (np.abs(late[:, c["qd_FR"]]) < 0.02) & (slope < 0.005)
        best, run_start, best_span = 0, None, None
        for i_, ok_ in enumerate(np.r_[steady_mask, False]):
            if ok_ and run_start is None:
                run_start = i_
            elif not ok_ and run_start is not None:
                if i_ - run_start > best:
                    best, best_span = i_ - run_start, (run_start, i_)
                run_start = None
        steady = late[best_span[0]:best_span[1]] if best_span and best * dt >= 0.3 else None
        ea = np.asarray(efforts_applied)[x[:, 1] == index][-tick:]
        em = np.asarray(efforts_measured)[x[:, 1] == index][-tick:]
        tc = np.asarray(tyre_contacts)[x[:, 1] == index][-tick:]
        c = {k: i for i, k in enumerate(columns)}
        q_fl, q_fr = float(np.mean(seg[:, c["q_FL"]])), float(np.mean(seg[:, c["q_FR"]]))
        k_fl, k_fr = wheel_kappa(q_fl, q_fr)
        ds = float(np.sum(np.hypot(np.diff(seg[:, c["rear_x"]]), np.diff(seg[:, c["rear_y"]]))))
        dyaw = float(np.unwrap(seg[:, c["rear_yaw"]])[-1] - np.unwrap(seg[:, c["rear_yaw"]])[0])
        sign = 1.0 if target_speed >= 0 else -1.0
        summary.append({
            "segment": index, "label": label, "speed_mps": target_speed, "kappa_cmd": kappa,
            "target_FL": float(np.mean(seg[:, c["target_FL"]])), "target_FR": float(np.mean(seg[:, c["target_FR"]])),
            "q_FL": q_fl, "q_FR": q_fr,
            "err_FL_mrad": (q_fl - float(np.mean(seg[:, c["target_FL"]]))) * 1e3,
            "err_FR_mrad": (q_fr - float(np.mean(seg[:, c["target_FR"]]))) * 1e3,
            "kappa_FL": k_fl, "kappa_FR": k_fr, "kappa_avg": (k_fl + k_fr) / 2,
            "kappa_true": sign * dyaw / ds if ds > 0.02 else None, "distance_m": ds,
            "joint_force_mean": np.nanmean(np.asarray(joint_forces)[x[:, 1] == index][-tick:], axis=0).tolist(),
            # Tyre-floor force (N): the mean impulse per step / dt, per tyre FL FR RL RR, and the contact count.
            "tyre_force_n": (np.nanmean(tc[:, :, :3], axis=0) / dt).tolist() if len(tc) else None,
            "tyre_moment_nm": (np.nanmean(tc[:, :, 3:6], axis=0) / dt).tolist() if len(tc) else None,
            "tyre_floor_contacts_mean": np.nanmean(tc[:, :, 6], axis=0).tolist() if len(tc) else None,
            "tyre_min_separation_m": np.nanmin(tc[:, :, 7], axis=0).tolist() if len(tc) else None,
            "tyre_other_contacts_max": np.nanmax(tc[:, :, 8], axis=0).tolist() if len(tc) else None,
            "q_rate_FL_mean": float(np.mean(seg[:, c["qd_FL"]])), "q_rate_FR_mean": float(np.mean(seg[:, c["qd_FR"]])),
            "steady_s": None if steady is None else len(steady) * dt,
            "steady": None if steady is None else probe_window_metrics(steady, c, dt, wheel_kappa, target_speed,
                                                                    geometry.wheel_radius_m),
            "effort_applied": np.nanmean(ea, axis=0).tolist() if len(ea) else None,
            "effort_measured": np.nanmean(em, axis=0).tolist() if len(em) else None,
            "wheel_rate_FL": [float(np.mean(seg[:, c["w_cmd_FL"]])), float(np.mean(seg[:, c["w_FL"]]))],
            "wheel_rate_FR": [float(np.mean(seg[:, c["w_cmd_FR"]])), float(np.mean(seg[:, c["w_FR"]]))],
        })
    out = {"segments": summary, "dt_s": dt, "speeds_mps": [PROBE_SPEED_MPS, PROBE_FAST_MPS],
           "curvatures": list(PROBE_CURVATURES)}
    if arms is not None:
        out["arms"] = arms.save(out_dir)
        # a window without contact (A3b, the base lifted) averages to NaN; the record keeps it as null (JSON)
        out = finite_or_none(out)
    return out


def probe_model_dump(world, robot, wheels, steers, steering, action_type, dt, stage_wheels, out_dir) -> None:
    """The model dump of plan 2026-11-17-model-symmetry-check: stand 1 s holding the wheels at zero and the steering
    where it is, recording each tyre's floor contact, the wheel centres' z and the base tilt, then write
    steering_probe_model.json with the engine's and the stage's values (sim/isaac/model_dump.py)."""
    import model_dump
    import omni.usd
    import steering_probe_arms

    tyre_rows, wheel_z, tilt = [], {}, []
    for _ in range(int(round(1.0 / dt))):
        robot.apply_action(action_type(joint_velocities=np.zeros(len(wheels)), joint_indices=wheels))
        robot.apply_action(action_type(joint_positions=np.asarray(steering, float).copy(), joint_indices=steers))
        world.step(render=False)
        tyre_rows.append(tyre_floor_forces(stage_wheels))
        poses = steering_probe_arms._link_poses(robot)
        for path in stage_wheels:
            name = str(path).rstrip("/").rsplit("/", 1)[-1]  # the probe's tyre links are prim paths; poses by body name
            if name in poses:
                wheel_z.setdefault(name, []).append(float(poses[name][0][2]))
        w, x, y, z = poses["base_link"][1]
        tilt.append([math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)),
                     math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))])
    stage = omni.usd.get_context().get_stage()
    out = {"plan": "docs/plans/2026-11-17-model-symmetry-check.md",
           "engine": model_dump.engine_bodies(robot._articulation_view),
           "authored_masses": model_dump.authored_masses(stage), "joints": model_dump.joints(stage),
           "colliders": model_dump.colliders(stage), "floor": model_dump.floor_colliders(stage),
           "articulation": model_dump.articulation(stage),
           "steering_at_stand_rad": np.asarray(steering, float).tolist(),
           "body_poses": {n: {"position_m": p.tolist(), "quat_wxyz": q.tolist()}
                          for n, (p, q) in steering_probe_arms._link_poses(robot).items()},
           "settled": model_dump.settled_summary(tyre_rows, tuple(stage_wheels), dt, wheel_z, tilt)}
    (Path(out_dir) / "steering_probe_model.json").write_text(json.dumps(out, indent=1, default=float))


def finite_or_none(value):
    """``value`` with every non-finite float replaced by None (lists, tuples and dicts walked)."""
    if isinstance(value, float):
        return value if math.isfinite(value) else None
    if isinstance(value, dict):
        return {k: finite_or_none(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [finite_or_none(v) for v in value]
    return value


# Colour range of the robot-camera depth video; display only, not a sensor limit.
DEPTH_VIDEO_RANGE_M = (0.3, 10.0)
FONT_PATH = next(
    (
        str(path)
        for path in (
            Path("/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc"),
            Path("/usr/share/fonts/truetype/nanum/NanumSquareB.ttf"),
        )
        if path.exists()
    ),
    None,
)


# x264's presets trade encoder CPU for file size at the same quality (crf 20 kept for the deck's Isaac videos); the
# encoders shared the job's cores with Isaac -- three per riib session, about 3.5 cores a job (lead, 2026-10-27). medium
# is x264's own default, what every run before the option encoded with.
VIDEO_PRESETS = ("ultrafast", "superfast", "veryfast", "faster", "fast", "medium", "slow", "slower", "veryslow")
VIDEO_PRESET_DEFAULT = "veryfast"


def video_preset_of(args) -> str:
    """The preset a run encodes with: medium for a Namespace from before the option (a boundary replay restores the
    recorded one as it was -- Codex)."""
    return getattr(args, "video_preset", None) or "medium"


def open_encoder(path: Path, width: int, height: int, fps: int,
                 preset: str = VIDEO_PRESET_DEFAULT) -> subprocess.Popen:
    """H.264 encoder fed raw RGB24 frames on stdin, timed by simulation frames."""
    return subprocess.Popen(
        [
            "ffmpeg",
            "-nostdin",
            "-n",
            "-loglevel",
            "error",
            "-f",
            "rawvideo",
            "-pix_fmt",
            "rgb24",
            "-s",
            f"{width}x{height}",
            "-r",
            str(fps),
            "-i",
            "-",
            "-an",
            "-c:v",
            "libx264",
            "-preset",
            preset,
            "-threads",
            "2",
            "-crf",
            "20",
            "-pix_fmt",
            "yuv420p",
            "-movflags",
            "+faststart",
            str(path),
        ],
        stdin=subprocess.PIPE,
    )


def overlay_frame_time(camera, deterministic: bool):
    """The render time of ``camera``'s current frame, for drawing a moving camera's planned paths from the pose it
    was rendered at (plan 2026-11-14-path-display-perception-leak 2); None in a deterministic run, whose frame is
    its own step's (frame_sync)."""
    if deterministic:
        return None
    frame = camera.get_current_frame()
    return frame.get("rendering_time") if isinstance(frame, dict) else None


def record_robot_camera_frame(
    camera,
    calibration,
    encoders: dict,
    frames: list,
    video_frames_module,
    inset,
    *,
    state: dict,
    stamp: float,
    phase: str,
    pose,
    estimate,
    fork_tip_x_m: float,
    overview,
    bounds,
    deterministic: bool = False,
) -> None:
    """Write one robot-camera RGB and depth frame, pockets drawn while on the floor (the planned paths under them,
    on a copy: this camera may be the perception camera itself)."""
    width, height = calibration.width, calibration.height
    if not frames:
        # Floor points to overview pixels, for placing the overview offline.
        floor = np.array(
            [
                [bounds.x_min_m, bounds.y_min_m, 0.0],
                [bounds.x_max_m, bounds.y_min_m, 0.0],
                [bounds.x_max_m, bounds.y_max_m, 0.0],
                [bounds.x_min_m, bounds.y_max_m, 0.0],
                [
                    (bounds.x_min_m + bounds.x_max_m) / 2,
                    (bounds.y_min_m + bounds.y_max_m) / 2,
                    0.0,
                ],
            ]
        )
        state["overview_floor_points"] = {
            "world_m": floor.tolist(),
            "pixels_uv": np.asarray(
                overview.get_image_coords_from_world_points(floor)
            ).tolist(),
        }
    rgb, depth = camera.get_rgba(), camera.get_depth()
    ready = (
        rgb is not None
        and np.shape(rgb)[:2] == (height, width)
        and depth is not None
        and np.shape(depth)[:2] == (height, width)
    )
    if ready:
        colour = path_overlay.compose(np.asarray(rgb)[:, :, :3], camera,
                                      frame_time_s=overlay_frame_time(camera, deterministic))
        if estimate is not None and phase in inset.PALLET_ON_FLOOR_PHASES:
            base, q = pose
            current = (float(base[0]), float(base[1]), yaw_and_tilt(q)[0])
            gap = inset.pallet_front_distance_m(estimate, current) - fork_tip_x_m
            colour = video_frames_module.annotate_detection(
                colour,
                inset.projected_openings(estimate, current),
                f"팔레트 {max(gap, 0.0):.2f} m",
                font_path=FONT_PATH,
            )
        shaded = video_frames_module.colorize_depth(
            np.asarray(depth).reshape(height, width), *DEPTH_VIDEO_RANGE_M
        )
    else:
        colour = shaded = np.zeros((height, width, 3), np.uint8)
    encoders["rgb"].stdin.write(np.ascontiguousarray(colour, np.uint8).tobytes())
    encoders["depth"].stdin.write(np.ascontiguousarray(shaded, np.uint8).tobytes())
    frames.append({"time_s": stamp, "phase": phase, "camera_ready": bool(ready)})


def write_slam_record(args, state, scenario, factory, log, lidar_config, spool: dict | None = None) -> None:
    """slam_log.npz + meta.json in the run_slam_drive.py format, plus the mission. A live run's log is in its record
    spool (persistent console plan D8): ``spool`` names the groups and meta.json points at them, no npz."""
    from forklift_core.sensors.lidar import PlanarScanPattern

    pattern = PlanarScanPattern(
        lidar_config["beam_count"],
        float(lidar_config["range_min_m"]),
        float(lidar_config["range_max_m"]),
    )
    if spool is None:
        np.savez_compressed(
            args.output / "slam_log.npz", **{k: np.asarray(v) for k, v in log.items()}
        )
    obstacles = [
        {**asdict(prop.rectangle), "height_m": prop.asset.height_m, "base_m": 0.0}
        for prop in scenario.props
    ]
    if "scene_layout" in state:  # a scene file's colliders, not its keep-out areas (Codex 2026-10-20 P3)
        obstacles = list(state["scene_layout"]["obstacles"])
    if factory is not None:
        obstacles += [
            {
                **asdict(load.rectangle),
                "height_m": load.asset.height_m,
                "base_m": load.base_height_m,
            }
            for load in factory.loads
        ]
    meta = {
        "format": "forklift_slam_log_v1",
        "clock": "Isaac simulation time since the first recorded step, seconds",
        "source": "synthetic Isaac Sim 5.1 transport mission, not a physical sensor",
        "frames": {"odom": "odom", "base": "base_link", "laser": "laser"},
        "base_pose_world": "x, y, z, qw, qx, qy, qz of base_link in the stage",
        "laser_pose_world": "x, y, yaw of the laser in the stage (ground truth)",
        "laser": {
            "beam_count": pattern.beam_count,
            "angle_min_rad": pattern.angle_min_rad,
            "angle_increment_rad": pattern.angle_increment_rad,
            "range_min_m": pattern.range_min_m,
            "range_max_m": pattern.range_max_m,
            "rate_hz": int(lidar_config["rate_hz"]),
            "ranges": "REP-117: +inf nothing in range, -inf too close",
            "instantaneous": True,
            "mount_xyz_m": list(map(float, lidar_config["mount_xyz_m"])),
            "mount_yaw_rad": float(lidar_config["mount_yaw_rad"]),
        },
        "wheel_order": ["front_left", "front_right", "rear_left", "rear_right"],
        "wheel_rate_sign": "positive rolls the truck forward (drive command sign)",
        "steering_order": ["front_left", "front_right"],
        "encoder_model": state.get("encoder_model") or {"name": "reported"},
        **({"plant_defects": state["plant_defects"]} if state.get("plant_defects") else {}),
        **({"steer_play": state["steer_play"]} if state.get("steer_play") else {}),
        **({"curvature_play": args.curvature_play} if getattr(args, "curvature_play", None) else {}),  # plan 3.4
        # M-a0: a boundary-recorded run's slam log is never measurement evidence (P0a reads this file).
        "record_boundary": bool(args.record_boundary),
        "odometry_geometry": {
            "wheelbase_m": args.drive_geometry.wheelbase_m,
            "track_m": args.drive_geometry.track_m,
            # What the odometry integrated with (replays read this); the geometric one beside it.
            "wheel_radius_m": odometry_wheel_radius(args),
            "geometric_wheel_radius_m": args.drive_geometry.wheel_radius_m,
            "wheel_radius_source": "geometric" if args.odometry_wheel_radius_m is None else "--odometry-wheel-radius-m",
            "rear_axle_x_in_base_m": args.rear_axle_offset_m,
            "source": f"{args.forklift_urdf} joint origins",
        },
        "seed": args.seed,
        "layout_version": (state["scene_layout"]["name"] if "scene_layout" in state
                           else "bay" if factory is None else factory.layout_version),
        "obstacles": obstacles,
        "hall": asdict(scenario.bounds),
        "mission": {
            "start_rear": asdict(scenario.start_rear),
            "pickup_truth": asdict(scenario.pickup),
            "destination": asdict(scenario.destination),
            "pickup_estimate": state.get("perception", {}).get(
                "perception_pickup_estimate_m"
            ),
        },
        **({"spool": spool} if spool is not None else {}),
    }
    (args.output / "meta.json").write_text(record_json(meta, indent=2) + "\n")


def verify_camera_intrinsics(camera, raw_sdk_calibration, state: dict) -> None:
    """G1a: record getter provenance and refuse inconsistent camera settings.

    Isaac 5.1 computes K from prim focal length/aperture and cached resolution.
    Because we set those properties from the nominal K, this checks setting
    propagation/render-product resolution only, NOT independent calibration.
    The independent render experiment is verify_perception_camera.py (G1b).
    raw_sdk_calibration is nominal K in the SDK's half-integer-centre convention.
    Compare raw getter K to raw nominal K and normalized K to integer-index K;
    both comparisons retain the original G1 tolerances.
    """
    adapter = load_perception_module(
        "g1a_perception_adapter", Path(__file__).with_name("perception_adapter.py")
    )
    nominal = adapter.normalize_isaac_intrinsics(raw_sdk_calibration)
    limits = CAMERA_CALIBRATION.G1_LIMITS
    record = {
        "status": "FAIL",
        "intrinsics_source": "Camera.get_intrinsics_matrix() (prim focal/aperture + SDK cached resolution)",
        "resolution_source": 'omni.usd.get_context().get_stage().GetPrimAtPath(Camera.get_render_product_path()).GetAttribute("resolution").Get()',
        "cached_resolution_source": "Camera.get_resolution() (SDK cache)",
        "limits": {
            key: limits[key] for key in ("focal_relative", "principal_point_px")
        },
    }
    # Record the nominal coordinate system even when getter/readback fails.
    for name, calibration in (
        ("raw_sdk", nominal.raw_sdk),
        ("integer_index", nominal.integer_index),
    ):
        record[name] = {
            "status": "FAIL",
            "coordinate_convention": nominal.to_record()[name]["coordinate_convention"],
            "nominal": {
                key: getattr(calibration, key)
                for key in ("fx", "fy", "cx", "cy", "width", "height")
            },
        }
    state["perception_camera_intrinsics"] = record
    try:
        import omni.usd

        record["render_product_path"] = str(camera.get_render_product_path())
        measured = adapter.read_isaac_intrinsics(camera)
        measured_record = measured.to_record()
        record["normalization"] = measured_record["normalization"]
        for name in ("raw_sdk", "integer_index"):
            record[name].update(measured_record[name])
        cached_resolution = (measured.raw_sdk.width, measured.raw_sdk.height)
        record["cached_resolution"] = list(cached_resolution)
        product = (
            omni.usd.get_context()
            .get_stage()
            .GetPrimAtPath(record["render_product_path"])
        )
        require(product.IsValid(), "Camera render product prim is missing")
        # Isaac 5.1 Camera.get_resolution() returns self._resolution. Read the
        # composed USD product independently before any capture or motion.
        resolution = tuple(product.GetAttribute("resolution").Get())
        record["resolution"] = list(resolution)
        require(
            resolution == (nominal.raw_sdk.width, nominal.raw_sdk.height)
            and cached_resolution == resolution,
            "Perception camera intrinsics mismatch (G1a)",
        )
        matches = []
        for name in ("raw_sdk", "integer_index"):
            actual, calibration = getattr(measured, name), getattr(nominal, name)
            record[name]["errors"] = {
                "fx_relative": abs(actual.fx / calibration.fx - 1),
                "fy_relative": abs(actual.fy / calibration.fy - 1),
                "cx_px": abs(actual.cx - calibration.cx),
                "cy_px": abs(actual.cy - calibration.cy),
            }
            # Direct authored bounds preserve the inclusive 0.1 px limit;
            # subtracting 320 from 320.1 gives 0.10000000000002274.
            matches.append(
                calibration.fx * (1 - limits["focal_relative"])
                <= actual.fx
                <= calibration.fx * (1 + limits["focal_relative"])
                and calibration.fy * (1 - limits["focal_relative"])
                <= actual.fy
                <= calibration.fy * (1 + limits["focal_relative"])
                and calibration.cx - limits["principal_point_px"]
                <= actual.cx
                <= calibration.cx + limits["principal_point_px"]
                and calibration.cy - limits["principal_point_px"]
                <= actual.cy
                <= calibration.cy + limits["principal_point_px"]
            )
            record[name]["status"] = "PASS" if matches[-1] else "FAIL"
        require(all(matches), "Perception camera intrinsics mismatch (G1a)")
    except Exception as exc:
        record["reason"] = str(exc)
        require(False, f"Perception camera intrinsics check failed: {exc}")
    record["status"] = "PASS"


def source_sha256(repo_root: Path, core_root: Path) -> dict[str, str]:
    """Hash the full installed core and Isaac source trees plus the shared rig.

    Package keys remain forklift_core/... even for a wheel outside this checkout;
    repository tools use their actual repository-relative paths, never basenames.
    Full trees deliberately include future transitive Python dependencies.
    """
    repo_root, core_root = repo_root.resolve(), core_root.resolve()
    files = sorted(core_root.rglob("*.py"))
    files += sorted((repo_root / "sim/isaac").rglob("*.py"))
    files.append(repo_root / "tools/scene_rig.py")
    return {
        (
            (Path("forklift_core") / path.relative_to(core_root)).as_posix()
            if path.is_relative_to(core_root)
            else path.relative_to(repo_root).as_posix()
        ): hashlib.sha256(path.read_bytes()).hexdigest()
        for path in files
    }


def path_record(path) -> dict:
    from forklift_core.planning.pallet_mission import margin_record

    return {
        "success": path.success,
        "status": path.status,
        "poses": path.poses.tolist(),
        "directions": path.directions.tolist(),
        "curvatures_inv_m": path.curvatures_inv_m.tolist(),
        "length_m": path.length_m,
        "expanded_nodes": path.expanded_nodes,
        "analytic_expansion_interval": getattr(
            path, "analytic_expansion_interval", None
        ),
        "search_attempts": [
            list(entry) for entry in getattr(path, "search_attempts", ())
        ],
        "turnaround": getattr(path, "turnaround", None),
        # the transport exit prefix's record (docs/plans/2026-10-22-riibotics-trailer-exit.md), only when asked for
        **({"exit_prefix": path.exit_prefix} if getattr(path, "exit_prefix", None) is not None else {}),
        # the return-start backoff's record (docs/plans/2026-10-27-return-start-withdraw-extension.md), only when tried:
        # the riib batch 2 tells a return driven from its backoff straight by the final return path's own record
        **({"start_backoff": path.start_backoff} if getattr(path, "start_backoff", None) is not None else {}),
        # the curvature ladder's margin rung and the final path's source, only when a rung ran
        **margin_record(path),
    }


def path_stats(path) -> dict:
    """Diagnostics of a (re)plan for the priority-5 D7d record: its length, the gear
    changes on it, and every search the ladder ran (status, expansions, pruned and
    superseded nodes)."""
    from forklift_core.planning.pallet_mission import margin_record

    directions = np.asarray(getattr(path, "directions", ()), dtype=int)
    return {
        "length_m": float(getattr(path, "length_m", 0.0)) if getattr(path, "success", False) else None,
        "gear_changes": int(np.count_nonzero(np.diff(directions))) if len(directions) > 1 else 0,
        "search_attempts": [list(entry) for entry in getattr(path, "search_attempts", ())],
        **margin_record(path),
    }


def urdf_lift_limit(urdf_path) -> tuple[float, str]:
    """Persistent console plan D14 (main condition 2): the manual lift's travel, the model's fork_lift joint upper
    limit; without one, the autonomous lift target 0.20 m (and that it was the default)."""
    import xml.etree.ElementTree as ET

    try:
        for joint in ET.parse(str(urdf_path)).getroot().iter("joint"):
            if joint.get("name") == "fork_lift" and joint.find("limit") is not None:
                upper = float(joint.find("limit").get("upper"))
                if math.isfinite(upper) and upper > 0:
                    return upper, "urdf"
    except (OSError, ET.ParseError, TypeError, ValueError):
        pass
    return 0.20, "default"


def model_lift_sag_m(urdf_path, extra_mass_kg: float = 0.0) -> float | None:
    """Plan D14 (main 2026-10-19): the lift position drive's gravity sag the model implies -- its carriage weight (plus
    ``extra_mass_kg``, a load) over the lift position gain (parameters.yaml beside the URDF) -- without the blades, so
    a lower bound. None unknown."""
    import yaml

    try:
        params = yaml.safe_load((Path(urdf_path).parent / "parameters.yaml").read_text())
    except (OSError, ValueError, TypeError, AttributeError):
        return None

    def find(d, key):
        if isinstance(d, dict):
            if key in d:
                return d[key]
            for v in d.values():
                got = find(v, key)
                if got is not None:
                    return got
        return None

    mass, gain = find(params, "carriage_mass_kg"), find(params, "lift_position_gain")
    try:
        mass, gain = float(mass), float(gain)
    except (TypeError, ValueError):
        return None
    return (mass + float(extra_mass_kg)) * 9.81 / gain if math.isfinite(mass) and math.isfinite(gain) and gain > 0 \
        else None


LOADED_HOLD_MARGIN_M = 0.01  # plan D14 (main 2026-10-19): the loaded hold tolerance's margin over the loaded sag


def loaded_lift_mass_kg(site_path, shape: str, *, setting_kg: float, engine_kg: float | None) -> tuple[float, dict]:
    """Plan D14 (main 2026-10-19): the mass a loaded lift carries beyond its own -- the heaviest of the pallet masses
    known (the run's setting, the site table's for the shape, the engine's pallet body) plus the load on it (the site
    table's load_mass_kg; 0 without a table). Returns the mass and where each part came from."""
    import yaml

    site_pallet, load = None, 0.0
    try:
        entry = (yaml.safe_load(Path(site_path).read_text()) or {}).get("shapes", {}).get(shape) or {}
        site_pallet = None if entry.get("pallet_mass_kg") is None else float(entry["pallet_mass_kg"])
        load = float(entry.get("load_mass_kg") or 0.0)
    except (OSError, ValueError, TypeError, AttributeError):
        pass
    known = [float(v) for v in (setting_kg, site_pallet, engine_kg) if v is not None and math.isfinite(float(v))]
    pallet_kg = max(known) if known else 0.0
    return pallet_kg + load, {"pallet_kg": pallet_kg, "load_kg": load, "setting_kg": setting_kg,
                              "site_pallet_kg": site_pallet, "engine_pallet_kg": engine_kg}


def pallet_body_masses_kg(stage, roots) -> dict:
    """Each liftable pallet's rigid-body mass as the stage holds it (the importer writes the run's mass)."""
    from pxr import Usd, UsdPhysics

    out = {}
    for root in roots:
        bodies = [p for p in Usd.PrimRange(stage.GetPrimAtPath(root)) if p.HasAPI(UsdPhysics.RigidBodyAPI)]
        for body in bodies:
            out[str(body.GetPath())] = float(UsdPhysics.MassAPI(body).GetMassAttr().Get() or 0.0)
    return out


def plant_lift_sag_m(plant_backend: dict, extra_mass_kg: float = 0.0) -> float | None:
    """Plan D14 (Codex impl round 4 P2-3): the lift drive's gravity sag in the engine as built -- the bodies the lift
    carries (the carriage and the blades: their names hold "fork") plus ``extra_mass_kg`` over the fork_lift drive's
    stiffness, from the run's plant_backend record (the scene sets 4000 N/m, not the model YAML's 1800). None when the
    record has no such body or drive."""
    try:
        mass = sum(float(m) for n, m in zip(plant_backend["body_names"], plant_backend["masses_kg"]) if "fork" in n)
        stiffness = float(dict(zip(plant_backend["dof_names"], plant_backend["drive_stiffness"]))["fork_lift"])
    except (KeyError, TypeError, ValueError):
        return None
    if not (mass > 0 and math.isfinite(stiffness) and stiffness > 0):
        return None
    return (mass + float(extra_mass_kg)) * 9.81 / stiffness


class TrackerBook(dict):
    """The runner's path trackers by owner phase (fork spacing plan, V5 cusp arrivals; Codex leg-switch
    review). Installing a tracker stamps it with a serial (its path version), its owner phase, the time
    and its cusp endpoints; its leg switches go into the record each tick (collect), when it is replaced
    and at the end (close), so a switch is not lost to a replacement or an exception."""

    def __init__(self, record: list, versions: list, clock: dict, initial=()) -> None:
        super().__init__()
        self._record, self._versions, self._clock, self._serial = record, versions, clock, 0
        for phase, tracker in dict(initial).items():
            self[phase] = tracker

    def __setitem__(self, phase, tracker) -> None:
        old = self.get(phase)
        if old is not None and old is not tracker:
            self._drain(old, "replaced")
            if getattr(old, "_book", None) is not None:
                old._book["replaced_s"] = self._clock.get("t")
        if getattr(tracker, "_book", None) is None:
            self._serial += 1
            ends = list(getattr(tracker, "_leg_ends", []))[:-1]
            poses = getattr(tracker, "_poses", None)
            tracker._book = {
                "serial": self._serial, "phase": phase, "installed_s": self._clock.get("t"), "replaced_s": None,
                "cusps": [{"index": int(i), "pose": [float(v) for v in poses[i]]} for i in ends] if poses is not None else [],
            }
            tracker._switches_kept = 0
            self._versions.append(tracker._book)
        super().__setitem__(phase, tracker)

    def update(self, other=(), **more) -> None:  # dict.update would bypass __setitem__
        for phase, tracker in dict(other, **more).items():
            self[phase] = tracker

    def _drain(self, tracker, how: str) -> None:
        switches = getattr(tracker, "leg_switches", None) or []
        book = getattr(tracker, "_book", None) or {}
        for event in switches[getattr(tracker, "_switches_kept", 0):]:
            self._record.append({**event, "serial": book.get("serial"), "phase": book.get("phase"),
                                 "time_s": self._clock.get("t"), "stamped": how})
        tracker._switches_kept = len(switches)

    def collect(self) -> None:
        for tracker in list(self.values()):
            self._drain(tracker, "tick")

    def close(self) -> None:
        for tracker in list(self.values()):
            self._drain(tracker, "end")


# The M-a0 boundary record of the running mission, closed by whichever exit comes first (the run's own
# finally, or main()'s for failures before the mission loop's try).
_BOUNDARY_RECORD: dict = {"gate": None, "time": None, "probe": None, "print": None, "np": None}


def sink_effect(gate, method: str, path, payload, write=None):
    """Format 2's output-effect entry (forklift_core.mission.boundary_record.sink_effect); without a record only
    ``write``."""
    if gate is None:
        return None if write is None else write()
    from forklift_core.mission.boundary_record import sink_effect as effect_

    return effect_(gate, method, path, payload, write)


def _recording_print(*values, sep=" ", end="\n", file=None, flush=False):
    """Format 2's stdout observer (installed with the Clock proxy at the hand-over): each line printed to stdout
    while a tick is open and no recorded call runs is a ``Sink.echo`` entry -- the prints of the moved core and of
    the runner alike, wherever they stand."""
    gate = _BOUNDARY_RECORD.get("gate")
    builtin = _BOUNDARY_RECORD["print"]
    if gate is not None and (file is None or file is sys.stdout):
        # The text exactly as written, its end included (Codex P2), and the print inside the recorded call.
        text = (" " if sep is None else sep).join(str(v) for v in values) + ("\n" if end is None else end)
        return sink_effect(gate, "echo", "stdout", text,
                           lambda: builtin(*values, sep=sep, end=end, file=file, flush=flush))
    return builtin(*values, sep=sep, end=end, file=file, flush=flush)


def save_image(image, path) -> None:
    """A diagnostic image written to the run's output -- a Sink entry by its pixels while a format-2 record is open
    (PIL writes through its own file handle, past the output-path observer; Codex P2)."""
    gate = _BOUNDARY_RECORD.get("gate")
    if gate is None:
        return image.save(path)
    from replay_observers import _logical

    return sink_effect(gate, "image_save", _logical(path, _BOUNDARY_RECORD.get("output_root") or Path(str(path)).parent),
                       {"mode": image.mode, "pixels": np.asarray(image)}, lambda: image.save(path))


def install_output_observers(args) -> None:
    """Format 2 (sim/isaac/replay_observers.py): the output directory and this module's ``np`` record their file
    writes as Sink entries from here on (np undone at close; the observed directory only records while a record is
    open)."""
    from replay_observers import NumpyObserver, observed_output

    gate_fn = lambda: _BOUNDARY_RECORD.get("gate")  # noqa: E731
    args.output = observed_output(args.output, gate_fn)
    _BOUNDARY_RECORD["output_root"] = args.output
    _BOUNDARY_RECORD["np"] = globals()["np"]
    globals()["np"] = NumpyObserver(_BOUNDARY_RECORD["np"], gate_fn, args.output)


# The core containers the end-state projection covers (drive's names; a name the run never bound is left out).
# The far recognition summary's lists (FarRuntime.summary hands back its own): append-only in state["recognition"].
FAR_SUMMARY_LISTS = ("frames", "attempts", "leg_endings")
PROJECTION_CONTAINERS = ("state", "near", "pocket", "obstacle", "slam", "paths", "new_obstacles")
# Result keys only the recorded run has (written by run() after the setup snapshot was taken): never compared.
PROJECTION_RECORDED_ONLY = ("setup_snapshot",)
# Container keys the runner derives from what each tick's recorded outputs already carry, added after format 2 records
# were made: never compared, so a record without them still matches (plan 2026-10-24-goal-creep-stall: the wheel speed
# the last physics step ran on; Codex implementation round 2 P2).
PROJECTION_NOT_COMPARED = {"slam": ("applied_speed",),
                           # plan 2026-10-25-slip-check-relative: the slip watch's record, from each tick's truth
                           "state": ("slip_watch",),
                           # docs/interfaces/2026-10-28-obstacle-truth-evaluation.md (PR #218): the truth evaluation's
                           # direction-shaped counts and the exempt share, from each tick's truth like slip_watch
                           "obstacle": ("events_dir", "event_objects_dir", "unpermitted_dir", "exempt_eval")}
# Keys inside a compared container key that are left out of its digest, for the same reason (added after the format 2
# records, evaluation only): the rest of the value is compared as ever.
PROJECTION_INNER_NOT_COMPARED = {
    ("state", "obstacle_layer"): ("unpermitted_truncated", "truth_events_dir", "unpermitted_dir_entries",
                                  "unpermitted_dir", "unpermitted_dir_truncated", "event_objects_dir",
                                  "exempt_events", "exempt_events_dir", "exempt_unpermitted_entries",
                                  "exempt_unpermitted_dir_entries"),
}
# Objects a container holds for a service, which the service changes inside its recorded calls (the physics step
# runs the SLAM bridge's odometry, stop detector and noise): a replay never runs them, so they are compared by
# their logical id only -- their effects on the mission reach it through the watched keys (Codex P2).
PROJECTION_SERVICE_OWNED = {"slam": {"link": "SlamLink", "module": "SlamModule", "stop": "SlamStop",
                                     "odometry": "SlamOdometry", "noise": "SlamNoise", "range_model": "SlamRangeModel"},
                            # The grid preparation's own cache: written and read only inside the Planner port's
                            # grid_kwargs (the first whole replays: the only container key left different).
                            "obstacle": {"plan_cache": "PlannerGridCache"}}


_PROJECT_CLASSES: dict = {}


def _project_class(klass) -> bool:
    """A class defined in this project's code: the forklift_core package, or a module file under the checkout
    (the runner and its sibling modules, the tests)."""
    known = _PROJECT_CLASSES.get(klass)
    if known is None:
        name = getattr(klass, "__module__", "") or ""
        file_ = getattr(sys.modules.get(name), "__file__", None)
        root = Path(__file__).resolve().parents[2]
        known = name == "forklift_core" or name.startswith("forklift_core.") or bool(
            file_ and Path(file_).resolve().is_relative_to(root))
        _PROJECT_CLASSES[klass] = known
    return known


def projection_node(value, services: dict, roots=(), _stack=()):
    """One value of the end-state projection as plain JSON: services (recording/replay proxies, the SLAM link) by
    logical id, modules by name, random generators by their bit-generator state, arrays by dtype/shape/content hash,
    dataclasses and plain objects by all their attributes (CPU state is compared by value), containers by their
    items; an object with none of these (a socket, a file) raises TypeError -- the projection fails and the replay
    refuses the record (Codex P2)."""
    import dataclasses
    import hashlib
    import types as types_

    from forklift_core.mission.boundary_record import RecordingProxy
    from forklift_core.mission.replay import ReplayProxy

    if id(value) in services:
        return {"$service": services[id(value)]}
    if isinstance(value, (RecordingProxy, ReplayProxy)):
        return {"$service": object.__getattribute__(value, "_port")}
    if value is None or type(value) in (bool, int):
        return value
    if type(value) is float:
        return value if math.isfinite(value) else {"$float": repr(value)}
    if type(value) is str:
        for root in roots:
            value = value.replace(root, "<output>")
        return value
    if isinstance(value, (Path,)):
        return {"$path": projection_node(str(value), services, roots)}
    if isinstance(value, np.generic):
        return {"$np": value.dtype.str, "v": projection_node(value.item(), services, roots)}
    if isinstance(value, np.ndarray):
        digest = hashlib.sha256(value.dtype.str.encode() + repr(value.shape).encode()
                                + np.ascontiguousarray(value).tobytes()).hexdigest()
        return {"$array": digest}
    if isinstance(value, bytes):
        return {"$bytes": value.hex()}
    if isinstance(value, types_.ModuleType):
        return {"$module": value.__name__}
    if isinstance(value, np.random.Generator):
        return {"$rng": projection_node(value.bit_generator.state, services, roots, _stack)}
    if id(value) in _stack:
        return {"$cycle": type(value).__qualname__}
    stack = _stack + (id(value),)
    if isinstance(value, (list, tuple, collections.deque)):
        return {"$" + type(value).__name__: [projection_node(v, services, roots, stack) for v in value]}
    if isinstance(value, (set, frozenset)):
        items = [projection_node(v, services, roots, stack) for v in value]
        return {"$set": sorted(items, key=lambda n: json.dumps(n, sort_keys=True))}
    if isinstance(value, dict):
        items = [[projection_node(k, services, roots, stack), projection_node(v, services, roots, stack)]
                 for k, v in value.items()]
        return {"$dict": sorted(items, key=lambda kv: json.dumps(kv[0], sort_keys=True))}
    if dataclasses.is_dataclass(value) and not isinstance(value, type):
        # the fields a record keeps (replay_codec.recorded_fields: a later field at its default is left out, so a
        # record from before it projects the same)
        from forklift_core.mission.replay_codec import recorded_fields

        return {"$object": f"{type(value).__module__}:{type(value).__qualname__}",
                "attrs": {f.name: projection_node(getattr(value, f.name), services, roots, stack)
                          for f in recorded_fields(value)}}
    if type(value) in (types_.SimpleNamespace, argparse.Namespace):  # plain attribute bags
        return {"$object": type(value).__qualname__,
                "attrs": {k: projection_node(v, services, roots, stack) for k, v in sorted(vars(value).items())}}
    if isinstance(value, random.Random):  # a native generator: its state is getstate(), not its attributes
        return {"$random": projection_node(value.getstate(), services, roots, _stack)}
    if hasattr(value, "__dict__") and not callable(value) and not isinstance(value, type) and all(
            klass is object or _project_class(klass) for klass in type(value).__mro__):
        # An object of this project's own classes (every class in its MRO defined in the project's code): its
        # attributes are its state. Any other object (a file, a socket, a C-backed generator) may keep state its
        # attributes do not show: refused below (Codex P2).
        return {"$object": f"{type(value).__module__}:{type(value).__qualname__}",
                "attrs": {k: projection_node(v, services, roots, stack) for k, v in sorted(vars(value).items())}}
    if isinstance(value, type) or callable(value):  # code: compared by name (its behaviour is the replay's)
        return {"$callable": f"{getattr(value, '__module__', None)}:{getattr(value, '__qualname__', type(value).__qualname__)}"}
    raise TypeError(f"no projection for a {type(value).__module__}:{type(value).__qualname__}")


def _identity_free(containers: dict) -> dict:
    """The containers with the values that are object identities (``id()``, a process's memory addresses) made
    independent of the process: the cusp heading-hold records key their tracker by ``id(tracker)`` -- replaced by
    its first-seen ordinal, so "the same tracker" still compares, as are the scene replans' tracker serials -- and the
    new-obstacle heights are keyed by
    ``id(rect)`` -- listed in the order of the pallet-frame rectangles they belong to (R5: two runs of the same
    code differed only there). Shallow copies; the run's own containers are not changed."""
    import copy

    out = dict(containers)
    state_ = containers.get("state")
    if isinstance(state_, dict) and any(k in state_ for k in ("cusp_heading_holds", "cusp_heading_hold",
                                                              "cusp_heading_watch")):
        ordinals: dict = {}

        def ordinal(tid):
            return f"<tracker {ordinals.setdefault(tid, len(ordinals))}>"

        state_ = dict(state_)
        holds = copy.deepcopy(state_.get("cusp_heading_holds"))
        for hold in holds or []:
            for field in ("key", "cancelled_by"):  # [phase, id(tracker), leg] (Codex P2: the cancelled ones too)
                if isinstance(hold, dict) and isinstance(hold.get(field), (list, tuple)) and len(hold[field]) == 3:
                    hold[field] = [hold[field][0], ordinal(hold[field][1]), hold[field][2]]
        if "cusp_heading_holds" in state_:
            state_["cusp_heading_holds"] = holds
        if state_.get("cusp_heading_hold"):
            open_ = copy.deepcopy(state_["cusp_heading_hold"])
            for field in ("key", "cancelled_by"):
                if isinstance(open_.get(field), (list, tuple)) and len(open_[field]) == 3:
                    open_[field] = [open_[field][0], ordinal(open_[field][1]), open_[field][2]]
            state_["cusp_heading_hold"] = open_
        if state_.get("cusp_heading_watch"):
            watch = dict(state_["cusp_heading_watch"])
            if "tracker" in watch:
                watch["tracker"] = ordinal(watch["tracker"])
            state_["cusp_heading_watch"] = watch
        out["state"] = state_
    state_ = out.get("state")
    if isinstance(state_, dict) and any(isinstance(r_, dict) and r_.get("tracker_serial") is not None
                                        for r_ in state_.get("scene_replans") or []):
        # A scene replan's tracker_serial is id(tracker) % 10**6 (MissionCore's scene replan request): numbered by
        # first sight, as the cusp trackers above.
        serials: dict = {}
        state_ = dict(state_)
        state_["scene_replans"] = [
            dict(r_, tracker_serial=f"<tracker {serials.setdefault(r_['tracker_serial'], len(serials))}>")
            if isinstance(r_, dict) and r_.get("tracker_serial") is not None else r_
            for r_ in state_["scene_replans"]]
        out["state"] = state_
    new_ = containers.get("new_obstacles")
    if isinstance(new_, dict) and isinstance(new_.get("heights"), dict):
        new_ = dict(new_)
        heights = dict(new_["heights"])
        ordered = [heights.pop(id(r), None) for r in new_.get("pallet_frame") or []]
        new_["heights"] = {"by_pallet_frame_rect": ordered, "others": sorted(heights.values())}
        out["new_obstacles"] = new_
    return out


def final_projection(containers: dict, ms, output: Path) -> dict:
    """Format 2's end state (M-a1 replay plan R3 (5), Codex P2): the mission state's fields by value and, for each
    core container, every key by the digest of its projection (:func:`projection_node`) -- the run's output
    directory, as the run sees it and as its arguments record it, written as ``<output>`` (a replay writes
    elsewhere). Keys only the recorded run can have are not in it."""
    import hashlib

    services: dict = {}
    for name_, owned in PROJECTION_SERVICE_OWNED.items():
        container_ = containers.get(name_)
        if isinstance(container_, dict):
            for key_, logical in owned.items():
                if container_.get(key_) is not None:
                    services[id(container_[key_])] = logical
    containers = _identity_free(containers)
    state_ = containers.get("state") if isinstance(containers.get("state"), dict) else {}
    roots = sorted({str(output)} | {str(v) for v in [(state_.get("arguments") or {}).get("output")] if v},
                   key=len, reverse=True)
    out = {}
    for name, container in containers.items():
        if not isinstance(container, dict):
            out[name] = None if container is None else f"not_a_dict:{type(container).__name__}"
            continue
        digests = {}
        for key, value in container.items():
            if name == "state" and key in PROJECTION_RECORDED_ONLY:
                continue
            if key in PROJECTION_NOT_COMPARED.get(name, ()):
                continue
            if key in PROJECTION_SERVICE_OWNED.get(name, {}):
                continue  # a port's own object: never compared (a replay may not even hold it)
            inner_ = PROJECTION_INNER_NOT_COMPARED.get((name, key))
            if inner_ and isinstance(value, dict):
                value = {k_: v_ for k_, v_ in value.items() if k_ not in inner_}
            try:
                node = projection_node(value, services, roots)
            except TypeError as exc:
                raise TypeError(f"{name}[{key!r}]: {exc}") from None
            text = json.dumps(node, sort_keys=True, allow_nan=True)
            digests[str(key)] = hashlib.sha256(text.encode("utf-8")).hexdigest()
        out[name] = digests
    return {"mission": ms, "containers": out}


def close_boundary_record(state: dict, exc: BaseException | None = None, final_state=None) -> None:
    """``exc``: the exception propagating through the caller's finally (main() records it as the failure
    reason only after the run's own finally has closed the record). ``final_state`` (format 2): drive's
    end-state projection (:func:`final_projection`)."""
    gate = _BOUNDARY_RECORD.get("gate")
    if gate is None:
        return
    try:
        if gate.recorder.in_tick:  # a break, an early return or a failure inside a tick
            probe = _BOUNDARY_RECORD.get("probe")
            reason = state.get("failure_reason") or (str(exc) if exc is not None else None)
            gate.recorder.tick_end(outputs={"exit": state.get("phase"), "failure_reason": reason},
                                   branches=probe() if probe is not None else [])
        if gate.recorder.value_format == 2:  # how drive ended: a replay has to end the same way
            from forklift_core.mission.boundary_record import boundary_ending

            gate.recorder.close(final_state=final_state, ending=boundary_ending(exc))
        else:
            gate.recorder.close()
    except Exception as exc:  # noqa: BLE001 -- a recording failure never replaces the run's own result
        state["boundary_record_error"] = repr(exc)
    finally:
        _BOUNDARY_RECORD["gate"] = None
        _BOUNDARY_RECORD["probe"] = None
        if _BOUNDARY_RECORD.get("time") is not None:
            globals()["time"] = _BOUNDARY_RECORD["time"]  # the wall clock proxy (Clock) undone
            _BOUNDARY_RECORD["time"] = None
        if _BOUNDARY_RECORD.get("print") is not None:
            globals().pop("print", None)  # the stdout observer undone (the builtin again)
            _BOUNDARY_RECORD["print"] = None
        if _BOUNDARY_RECORD.get("np") is not None:
            globals()["np"] = _BOUNDARY_RECORD["np"]  # the file-writer observer undone
            _BOUNDARY_RECORD["np"] = None


SLAM_LIVE_REPLY_DEADLINE_S = 1.0  # real-time plan D9a: wall seconds a sent scan may wait for its reply
SLAM_LIVE_QUEUE_MAX = 20  # and how many scans may wait behind it (2 s of 10 Hz scans)


def spawn_base_pose(args, scenario) -> tuple:
    """Where the truck's base_link is placed (world): B-P2's --start-pose, else the scene's start (its rear axle and
    the base offset, as every earlier run)."""
    if getattr(args, "start_pose", None) is not None:
        return tuple(float(v) for v in args.start_pose)
    rear, off = scenario.start_rear, abs(args.rear_axle_offset_m)
    return (rear.x_m + off * math.cos(rear.yaw_rad), rear.y_m + off * math.sin(rear.yaw_rad), rear.yaw_rad)


def known_start_rear(args):
    """--start-known: the rear axle of the placed base_link (world = map, as at the scene's start); None otherwise."""
    if not getattr(args, "start_known", False):
        return None
    x, y, yaw = (float(v) for v in args.start_pose)
    off = abs(float(args.rear_axle_offset_m))
    return (x - off * math.cos(yaw), y - off * math.sin(yaw), yaw)


def map_start_rear(scenario, start_reloc, known=None) -> tuple:
    """Where the odometry, the obstacle layer's first scan and the bridge's start check begin (map rear axle): a start
    relocalization's estimate (B-P2 plan 1.1, 1.2 step 10), else a known start at a placed pose (``known``,
    --start-known), else the scene's start (odom = map = world, as before)."""
    if start_reloc is not None:
        return tuple(float(v) for v in start_reloc["estimate_rear"])
    if known is not None:
        return tuple(float(v) for v in known)
    return (scenario.start_rear.x_m, scenario.start_rear.y_m, scenario.start_rear.yaw_rad)


def truck_spawn_problem(args, initial_base, base_start) -> str | None:
    """The setup's truck spawn check (5 mm). A start relocalization leaves its placed start to the phase's own validity
    (plan 1.2 step 3: 2 cm, height, tilt, still -> reloc_invalid_input, plan 4.0's invalid class): this check came
    first and ended such a start under a generic reason (B-P2d development, val3_003)."""
    if getattr(args, "start_relocalize", False):
        return None
    if np.linalg.norm(np.asarray(initial_base)[:2] - np.asarray(base_start)[:2]) < 0.005:
        return None
    return "Truck spawn displaced"


RELOC_SETTLE_STEPS = 120  # plan 1.2 step 3: the start settle, 1 s at 120 Hz (the setup's own)


def reloc_reference_settle(engine, scene_start_base, target, *, spawn_z_m: float, steps: int = RELOC_SETTLE_STEPS):
    """Plan 1.2 step 3's height reference, as B4a's (Codex B-P2d round 5 P2): the truck settled at the scene's start
    (clear floor by construction), never at the placed start it judges -- a truck settled on something there would
    be its own reference. The truck then goes to the placed start at that height, as B4a's capture teleports to each
    pose, and settles there; the phase judges it (scan_capture.scan_set). Returns the engine with the reference."""
    import scan_capture

    x, y, yaw = (float(v) for v in scene_start_base)
    engine.teleport(np.array([x, y, float(spawn_z_m)]), scan_capture.quat_from_yaw(yaw))
    for _ in range(steps):
        engine.step()
    z = float(engine.pose()[0][2])
    tx, ty, tyaw = (float(v) for v in target)
    engine.teleport(np.array([tx, ty, z]), scan_capture.quat_from_yaw(tyaw))
    for _ in range(steps):
        engine.step()
    return replace(engine, settle_z_m=z)


def start_frames(target, base, rear_wheels_xy: dict, laser_xy, *, rear_axle_offset_m: float) -> dict:
    """Plan 3's frame check (plan 1.1): the simulator's base (``base``, world x, y, yaw), rear axle (the rear wheel
    links' midpoint) and LiDAR origin (the shared cast's) against start_reloc's formulas from that base, and the base
    against the placed ``target``. Recorded only (state ``reloc_reference.frames``); nothing reads it back."""
    from forklift_core.localization import start_reloc as R

    rear_sim = tuple(float(np.mean([xy[k] for xy in rear_wheels_xy.values()])) for k in (0, 1))
    rear_f = R.rear_from_base(base, abs(rear_axle_offset_m))
    laser_f = R.laser_from_base(base)
    return {"target": [float(v) for v in target], "base": [float(v) for v in base],
            "base_from_target_m": math.hypot(base[0] - target[0], base[1] - target[1]),
            "rear_sim": list(rear_sim), "rear_formula": [rear_f[0], rear_f[1]],
            "rear_error_m": math.hypot(rear_sim[0] - rear_f[0], rear_sim[1] - rear_f[1]),
            "laser_sim": [float(laser_xy[0]), float(laser_xy[1])], "laser_formula": [laser_f[0], laser_f[1]],
            "laser_error_m": math.hypot(laser_xy[0] - laser_f[0], laser_xy[1] - laser_f[1])}


def sim_start_frames(args, robot, engine, target) -> dict:
    """``start_frames`` from the simulator now: the articulation's base, its rear wheel links' poses from the physics
    view, and the shared LiDAR cast's origin (planar_lidar, not start_reloc's formula)."""
    import planar_lidar
    import scan_capture

    pos, q = robot.get_world_pose()
    base = (float(pos[0]), float(pos[1]), scan_capture.yaw_roll_pitch(q)[0])
    view = robot._articulation_view
    links = np.asarray(view._physics_view.get_link_transforms()).reshape(-1, len(view.body_names), 7)[0]
    wheels = {n: tuple(float(v) for v in links[view.get_body_index(n)][:2])
              for n in ("rear_left_wheel", "rear_right_wheel")}
    lx, ly, _ = planar_lidar.laser_pose_2d(np.asarray(pos, float), np.asarray(q, float),
                                           planar_lidar.LaserMount(tuple(engine.laser_xyz_m), 0.0))
    return start_frames(target, base, wheels, (lx, ly), rear_axle_offset_m=args.rear_axle_offset_m)


RELOC_NOISE_ROOT = 20261029


def reloc_noise(seed: int):
    """B-P2b: each attempt's scans draw the shared LiDAR's noise from their own generator of the run's seed, so a
    session is reproducible and the obstacle layer's own stream is left as a run from the scene's start has it."""
    return lambda attempt, scan: np.random.default_rng([RELOC_NOISE_ROOT, int(seed), int(attempt), int(scan)])


# B-P2c: the operator's whole time from the runner's start (the supervisor's whole relocalization wait, 600 s, starts
# with the runner too; this leaves it a minute for the bridge)
RELOC_OPERATOR_TIMEOUT_S = 540.0
_EARLY = {"console": None, "adopted": False}  # B-P2c: the early console until the live runtime adopts it


def operator_deadline(args, started: float | None = None) -> float:
    """The operator's whole time ends here (clock time): from the runner's start (RUNNER_STARTED_MONO)."""
    timeout = getattr(args, "reloc_operator_timeout_s", None)
    start = RUNNER_STARTED_MONO if started is None else started
    return start + (RELOC_OPERATOR_TIMEOUT_S if timeout is None else float(timeout))


def live_arbiter_config(args, *, lift_limit_m: float, catchup_steps: int):
    """The live arbiter's configuration (the live runtime's and the early console's: B-P2c adopts one arbiter)."""
    from forklift_core.safety.arbiter import ArbiterConfig
    from forklift_core.safety.teleop_drive import TeleopLimits

    play_ = getattr(args, "curvature_play", None)
    # sim real defects 3.4 (Codex curvature review 1 P2): a tour is driven through TELEOP, whose curvature cap the
    # probe's TourDriver scales its commands by -- with a half play the cap keeps its share of the wheels' reach too
    teleop_ = {} if not play_ else {"teleop_limits": TeleopLimits(
        curvature_inv_m=TeleopLimits().curvature_inv_m * float(play_["scale"]))}
    return ArbiterConfig(tick_s=1 / 120, lift_limit_m=lift_limit_m, **teleop_,
                         command_max_age_s=(0.30 - catchup_steps / 120) / args.live_factor,
                         video_max_age_s=(0.50 - catchup_steps / 120) / args.live_factor,
                         frame_window_s=max(5.0, 2 * 0.50 / args.live_factor),
                         lease_timeout_s=max(args.live_lease_timeout_s, 0.30 / args.live_factor,
                                             0.50 / args.live_factor),
                         # The truck stops in sim time: the 10 s stop deadline is 10/f wall s here
                         # (at f 0.08 the unscaled one took the settling start for a failed stop and
                         # latched STOPPED before TELEOP could be entered, 2026-10-17 job 3886).
                         not_stopped_s=ArbiterConfig.not_stopped_s / args.live_factor,
                         # The pixels trail the render metadata in sim steps, so the wall bound
                         # goes as 1/f (M-c evidence); the per-frame pixel age is checked as well.
                         camera_latency_bound_s=(args.live_camera_latency_bound_s
                                                 or (args.live_camera_pixel_lag_s + 1 / 120)
                                                 / args.live_factor))


class ServicedExchange:
    """B-P2c (Codex B-P2c design P2): the lockstep SLAM exchange of a relocalizing run's warm-up, its socket on a
    helper thread while the main thread services the early console every ``tick_s`` (no physics step: the lockstep
    order stays one scan, its reply, then the next step). The exchange returns or raises only once the helper ended,
    so the socket is the async link's alone afterwards; anything else is the client's (``sock`` included)."""

    def __init__(self, inner, service, tick_s: float = 1 / 120):
        self.inner, self.service, self.tick_s = inner, service, tick_s

    def exchange(self, scan):
        import threading

        box = {}

        def work():
            try:
                box["reply"] = self.inner.exchange(scan)
            except BaseException as exc:  # noqa: BLE001 -- re-raised on the main thread
                box["error"] = exc

        helper = threading.Thread(target=work, name="slam-bootstrap-exchange", daemon=True)
        helper.start()
        try:
            while helper.is_alive():
                self.service("prewarm_exchange")
                helper.join(self.tick_s)
        except BaseException:
            # leaving with the reply outstanding (the operator's end): shut the socket down so the helper's blocking
            # read returns (a close alone does not wake it), close the link and take the helper back (Codex B-P2c
            # impl review rounds 1-2 P2)
            import socket

            self.cleanup = {"shutdown_error": None, "helper_alive": None}
            try:
                shutdown = getattr(getattr(self.inner, "sock", None), "shutdown", None)
                if shutdown is not None:
                    try:
                        shutdown(socket.SHUT_RDWR)
                    except OSError as exc:  # already closed or not connected; recorded (Codex P3)
                        self.cleanup["shutdown_error"] = f"{type(exc).__name__}: {exc}"
                self.inner.close()
            finally:
                helper.join(2.0)
                self.cleanup["helper_alive"] = helper.is_alive()
                if self.cleanup["helper_alive"]:
                    print(f"B-P2c: the bootstrap exchange's helper outlived its cancel: {self.cleanup}",
                          file=sys.stderr, flush=True)
            raise
        if "error" in box:
            raise box["error"]
        return box["reply"]

    def __getattr__(self, name):
        return getattr(self.inner, name)


def operator_ended(state: dict, exc) -> bool:
    """B-P2c (Codex B-P2c design P2): the operator ended the session before the start was known -- that is the
    session's end (exit 0, no restart), whatever ended the runner after it (a late SLAM reply timeout included)."""
    console = _EARLY["console"]
    if console is None:  # no early console: nothing to import (a batch run may not have its dependencies)
        return bool(state.get("operator_ended"))
    import reloc_console

    # the arbiter's own record of an accepted end counts even when what followed it failed before the console's
    # flag was set (Codex B-P2c impl review P2)
    accepted = getattr(getattr(getattr(console, "parts", None), "arbiter", None), "session_request", None) == "end"
    return (isinstance(exc, reloc_console.RelocSessionEnd) or bool(state.get("operator_ended"))
            or bool(getattr(console, "ended_by_operator", False)) or accepted)


def open_reloc_console(args, settings: dict, robot, bundle, *, lift_index, steers, state: dict):
    """B-P2c (plan 1.2 step 4): the early console of a relocalizing live run, opened on the live port before the
    phase; the live runtime adopts it (one arbiter for the session). Its feedback is measured from the articulation
    now (the standing truck)."""
    import reloc_console
    from live_runtime import make_console

    lift_limit_m, _ = urdf_lift_limit(args.forklift_urdf)
    config = live_arbiter_config(args, lift_limit_m=lift_limit_m,
                                 catchup_steps=int(os.environ.get("FORKLIFT_LIVE_CATCHUP_STEPS", "0")))
    parts = make_console(config=config, supervised=args.live_supervised, host=args.live_host, port=args.live_port,
                         web_root=args.live_web_root)

    def measure():
        _, q_ = robot.get_world_pose()
        yaw_ = yaw_and_tilt(q_)[0]
        v_ = robot.get_linear_velocity()
        speed_ = float(v_[0] * math.cos(yaw_) + v_[1] * math.sin(yaw_))
        joints_ = robot.get_joint_positions()
        steering_ = float(max(abs(float(joints_[i])) for i in steers))
        return speed_, float(robot.get_angular_velocity()[2]), float(joints_[lift_index[0]]), steering_

    console = reloc_console.RelocConsole(
        parts, measure=measure, port_file=args.live_port_file, tick_s=1 / 120,
        slam_info={"mode": "localization", "map_id": bundle.map_id, "map_loaded": True,
                   **({"choice": args.slam_choice} if args.slam_choice else {})},
        grid=bundle.grid)
    console.open()
    _EARLY["console"] = console
    # the gaps from the opening on, the same list, so a phase that fails still leaves them (Codex P3)
    state["reloc_console"] = {"port": parts.server.port, "session_epoch": parts.session_epoch, "gaps": console.gaps}
    return console


def shared_lidar_engine(args, settings: dict, world, robot, layer, settle_base) -> tuple:
    """The stationary-scan engine of the shared SLAM LiDAR (sim/isaac/scan_capture.py): the live send path's cast,
    REP-117 ranges and the obstacle layer's noise model with a given generator. B4a's capture and B-P2's start
    relocalization take the same. Returns (engine, pattern, mount)."""
    import planar_lidar
    import scan_capture
    import yaml

    from forklift_core.sensors.lidar import PlanarScanPattern

    lidar_config = yaml.safe_load(args.lidar.read_text())
    pattern = PlanarScanPattern(lidar_config["beam_count"], float(lidar_config["range_min_m"]),
                                float(lidar_config["range_max_m"]))
    mount = planar_lidar.LaserMount(tuple(map(float, lidar_config["mount_xyz_m"])), float(lidar_config["mount_yaw_rad"]))
    beam_angles = pattern.beam_angles_rad()

    def teleport(position, q):
        robot.set_world_pose(position=np.asarray(position, float), orientation=np.asarray(q, float))
        robot.set_linear_velocity(np.zeros(3))
        robot.set_angular_velocity(np.zeros(3))
        robot.set_joint_velocities(np.zeros(robot.num_dof))

    def cast(position, q):
        origin, directions = planar_lidar.laser_rays_world(np.asarray(position, float), np.asarray(q, float), mount,
                                                           beam_angles)
        distances, hits, _ = planar_lidar.cast_scan_flags(origin, directions, pattern.range_max_m)
        return distances, hits

    def draw_noise(rng, distances):
        kept = layer.rng
        layer.rng = rng
        try:
            return layer.beam_noise(len(distances), distances)
        finally:
            layer.rng = kept

    engine = scan_capture.Engine(
        teleport=teleport, step=lambda: world.step(render=False), pose=robot.get_world_pose, cast=cast,
        draw_noise=draw_noise, ranges_from_hits=pattern.ranges_from_hits, range_min_m=pattern.range_min_m,
        range_max_m=pattern.range_max_m, settle_z_m=float(settle_base[2]), laser_xyz_m=tuple(mount.xyz_m),
        steps_per_scan=int(round(float(settings["physics_hz"]) / int(lidar_config["rate_hz"]))))
    return engine, pattern, mount


def run_scan_capture(args, state: dict, settings: dict, world, robot, layer, settle_base) -> None:
    """Survey plan B4a: the stationary scans at the listed poses (sim/isaac/scan_capture.py), after the inputs were
    checked against the survey bundle's manifest; the run then ends without a mission."""
    import scan_capture

    from forklift_core.localization import slam_map as slam_map_module

    bundle = slam_map_module.load_bundle(args.scan_capture_bundle)
    mismatches = scan_capture.capture_mismatches(
        bundle.manifest, seed=args.seed, arguments=state.get("arguments"), scene_sha256=state.get("scene_sha256"),
        input_sha256={name_: (slam_map_module.file_sha256(Path(getattr(args, name_)))
                              if getattr(args, name_, None) is not None and Path(getattr(args, name_)).is_file()
                              else None)
                      for name_ in slam_map_module.SHARED_INPUTS + (slam_map_module.SCENE_INPUT,)},
        run_sources=state.get("source_sha256"))
    if mismatches:
        raise SystemExit("scan capture: " + "; ".join(mismatches))
    if not layer.shared_with_slam:
        raise SystemExit("scan capture needs the obstacle layer that shares the SLAM LiDAR (the live send path)")
    engine, pattern, mount = shared_lidar_engine(args, settings, world, robot, layer, settle_base)
    poses = scan_capture.load_poses(args.scan_capture_poses)
    arrays = scan_capture.capture(engine, poses)
    meta = {"format": scan_capture.FORMAT, "map_id": bundle.map_id, "split": poses["split"],
            "map_index": poses["map_index"], "poses_sha256": slam_map_module.file_sha256(args.scan_capture_poses),
            "noise_model": layer.range_noise_model, "angle_min_rad": pattern.angle_min_rad,
            "angle_increment_rad": pattern.angle_increment_rad, "range_min_m": pattern.range_min_m,
            "range_max_m": pattern.range_max_m, "mount_xyz_m": list(mount.xyz_m)}
    np.savez_compressed(args.scan_capture_out, meta=json.dumps(meta), **arrays)
    state["scan_capture"] = {**meta, "poses": int(len(arrays["id"])), "valid": int(arrays["valid"].sum()),
                             "out": str(args.scan_capture_out)}
    state["success"] = True


def reloc_mount_problem(xyz_m, yaw_rad: float) -> str | None:
    """Why the LiDAR mount does not fit start_reloc's frames (laser = base + LASER_X_M ahead, the same heading), or
    None: a turned or side-shifted LiDAR would turn the matcher's laser pose into a wrong base pose (Codex B-P2b P2)."""
    from forklift_core.localization import start_reloc as R

    if abs(float(xyz_m[0]) - R.LASER_X_M) > 1e-9 or abs(float(xyz_m[1])) > 1e-9 or abs(float(yaw_rad)) > 1e-9:
        return f"the LiDAR mount {tuple(xyz_m)} yaw {yaw_rad} is not start_reloc's ({R.LASER_X_M}, 0, yaw 0)"
    return None


def reloc_lidar(args, settings: dict, world, robot, layer, settle_base) -> tuple:
    """B-P2b: the shared SLAM LiDAR's stationary-scan engine and its (angle_min, angle_increment)."""
    if not layer.shared_with_slam:
        raise SessionFailure("reloc_config_error: the obstacle layer does not share the SLAM LiDAR (the live send path)")
    engine, pattern, mount = shared_lidar_engine(args, settings, world, robot, layer, settle_base)
    problem = reloc_mount_problem(mount.xyz_m, mount.yaw_rad)
    if problem is not None:
        raise SessionFailure(f"reloc_config_error: {problem}")
    return engine, (pattern.angle_min_rad, pattern.angle_increment_rad)


def reloc_move_drive(robot, wheels, steers, drive_geometry, action_type):
    """The observation move's straight wheel command (plan 2026-11-16-reloc-observe-move): drive(v_mps) sets the
    wheel rates and the straight steering through the simulation's kinematics (the core's command path)."""
    from forklift_core.plant.kinematics import AckermannKinematics

    kin_ = AckermannKinematics(drive_geometry, 0.0)  # no slew: the steering is put straight at once

    def drive(v_mps):
        cmd_ = kin_.command(float(v_mps), 0.0)
        robot.apply_action(action_type(joint_velocities=np.asarray(cmd_.wheel_rates_rad_s, float), joint_indices=wheels))
        robot.apply_action(action_type(joint_positions=np.asarray(cmd_.steering_rad, float), joint_indices=steers))

    return drive


def reloc_move_body(footprint, rear_axle_offset_m: float) -> tuple:
    """(front, rear, half width) from base_link: the footprint is from the rear axle, the base the offset ahead."""
    off_ = abs(rear_axle_offset_m)
    return (footprint.front_m - off_, footprint.rear_m + off_, footprint.half_width_m)


def start_relocalization(args, state: dict, engine, angles: tuple, bundle, *, frozen=None, pace_s: float = 1 / 120,
                         clock=None, console=None, sink=None, drive=None, body=None, steps_per_s: float = 120.0) -> dict:
    """B-P2b (docs/plans/2026-10-29-start-relocalization.md 1.2 steps 3-10, unattended): the stopped truck's start
    relocalization on the survey bundle's grid with B-P1b's frozen settings (sim/isaac/reloc_phase.py). Returns the
    record (``state["start_reloc"]``) with the estimate (map base) and its rear axle, once the supervisor answered
    ``bridge_go``; any other ending is a session failure (its plan 1.2 reason). The placed pose is read here once,
    for the physical validity only."""
    import reloc_phase

    from forklift_core.localization import global_match as G
    from forklift_core.localization import start_reloc as R

    mfw = [float(v) for v in bundle.manifest.get("map_from_world", (0.0, 0.0, 0.0))]
    if any(abs(v) > 1e-12 for v in mfw):  # the runner's map is the world (odom = map = world at the start)
        raise SessionFailure(f"reloc_config_error: the bundle's map_from_world {mfw} is not the identity")
    lx, ly, _ = engine.laser_xyz_m
    if abs(lx - R.LASER_X_M) > 1e-9 or abs(ly) > 1e-9:  # the matcher's laser poses become base poses by R's frames
        raise SessionFailure(f"reloc_config_error: the LiDAR mount {engine.laser_xyz_m} is not start_reloc's")
    cfg, reloc_cfg, settings_record = frozen or reloc_phase.frozen_settings(Path(__file__).resolve().parents[2])
    # F1: the operator's placements (frozen file, or the plan's provisional values) -- recorded with the settings
    place_cfg, place_record = reloc_phase.place_settings(Path(__file__).resolve().parents[2])
    t0 = time.monotonic()
    index = G.MapIndex(bundle.grid, cfg)
    index_s = time.monotonic() - t0
    out = reloc_phase.run(reloc_phase.RelocInputs(
        engine=engine, target=args.start_pose, grid=bundle.grid, index=index, match_cfg=cfg, reloc_cfg=reloc_cfg,
        angle_min_rad=float(angles[0]), angle_increment_rad=float(angles[1]), epoch_dir=Path(args.reloc_dir),
        settle_steps=0,  # the start settle (reloc_reference_settle, 1 s) ran before: plan 1.2 step 3
        pace_s=pace_s, clock=clock or time.monotonic, noise_for=reloc_noise(args.seed),
        # B-P2c: the early console, and the operator's whole time from the runner's start
        console=console, unattended=console is None or bool(getattr(args, "reloc_unattended", False)),
        operator_deadline_at=None if console is None else operator_deadline(args), place_cfg=place_cfg, sink=sink,
        inject=getattr(args, "reloc_inject", None),
        # the observation move (plan 2026-11-16-reloc-observe-move): off unless given
        move_m=float(getattr(args, "reloc_observe_move", 0.0) or 0.0), drive=drive, body=body, steps_per_s=steps_per_s))
    record = {**out, "map_id": bundle.map_id, "settings": settings_record, "place_settings": place_record,
              "index_build_s": round(index_s, 3),
              "estimate_rear": (list(R.rear_from_base(out["estimate"], abs(args.rear_axle_offset_m)))
                                if out["estimate"] is not None else None)}
    state["start_reloc"] = record
    reason = reloc_phase.failure_reason(out)
    if reason is not None:
        raise SessionFailure(reason)
    return record


def base_from_rear_axle(rear, offset_m: float) -> tuple:
    """The base link from a rear-axle pose (the base is ``offset_m`` ahead of the rear axle)."""
    x, y, yaw = (float(v) for v in rear)
    return (x + offset_m * math.cos(yaw), y + offset_m * math.sin(yaw), yaw)


def make_pose_runtime(args, start_reloc: dict, bundle, obstacle: dict, sink: dict, scan_pattern):
    """The unconfirmed position check's runtime (docs/plans/2026-11-02-unconfirmed-runner.md 3.3): its worker process on
    the survey grid with B-P1b's frozen settings, the start relocalization's estimate and chosen search group, the
    shared LiDAR's pattern, the stopping distance and one tick's travel at the straight reverse's speed."""
    import pose_contacts
    import pose_runtime
    import reloc_phase

    from forklift_core.localization import pose_check as P
    from forklift_core.localization.encoders import MT6701_COUNTS_PER_REV, encoder_model_spec

    cfg, reloc_cfg, _ = reloc_phase.frozen_settings(Path(__file__).resolve().parents[2])
    bounds = pose_runtime.SHADOW_BOUNDS if args.pose_check == "shadow" else args.pose_check_bounds
    grid_path = Path(bundle.folder) / "grid.npz"
    speed = 0.10  # V_REV_U: the straight reverse's limit (TeleopLimits.recovery_reverse_mps, design 3)
    counts = MT6701_COUNTS_PER_REV if encoder_model_spec(args.encoder_model) is not None else None
    stopping = obstacle["layer"].permission.config.stopping

    def worker():
        return pose_runtime.ProcessWorker(grid_path, cfg, reloc_cfg, bounds)

    estimate = tuple(float(v) for v in start_reloc["estimate"])
    return pose_runtime.PoseRuntime(
        bounds=bounds, worker=worker(), worker_factory=worker, estimate=estimate, o0=estimate,
        pool=start_reloc.get("pose_pool") or [], gen_points=(sink or {}).get("gen_points"), reloc_cfg=reloc_cfg,
        angles=(scan_pattern.angle_min_rad, scan_pattern.angle_increment_rad), range_min_m=scan_pattern.range_min_m,
        range_max_m=scan_pattern.range_max_m, match_range_m=cfg.match_range_m,
        rear_offset_m=abs(args.rear_axle_offset_m), stop_m=stopping.distance_m(speed),
        tick_m=P.tick_bound(speed, 1 / 120, odometry_wheel_radius(args), counts), shadow=args.pose_check == "shadow",
        contacts=pose_contacts.ContactLog() if getattr(args, "pose_check_contacts", False) else None)


def pose_open(out) -> bool:
    """Plan 2026-11-06 1.3: the tick's final output opened driving -- AUTO by its source (a zero candidate too), TELEOP
    armed with the policy's drive allowed in normal mode (forward possible, moved or not)."""
    return out.source == "auto" or (out.source == "teleop" and bool(out.armed) and bool(out.policy.drive_allowed)
                                    and out.policy.drive_mode == "normal")


def run(app, args: argparse.Namespace, settings: dict, state: dict) -> None:
    """Construct and execute one immutable seeded scenario; state keeps evidence."""
    from forklift_core.mission.state import MissionState

    # M-a1 replay plan R3 (format 2): the files the setup reads, from here to the hand-over to drive().
    setup_files = None
    if args.record_boundary and args.record_boundary_format == 2:
        from replay_setup import FileAudit

        setup_files = FileAudit()

    ms = MissionState()  # M-a1 step 0: the phase and its start, shared with the mission core
    tracker_book = {"book": None}  # set once the trackers exist; drained in the finally block
    # the unconfirmed position check (docs/plans/2026-11-02-unconfirmed-runner.md): its runtime, the relocalization's
    # hand-on and the end it reached -- all None unless --pose-check on
    pose_box = {"rt": None, "sink": None, "end": None}
    if getattr(args, "pose_check", "off") != "off":
        pose_box["sink"] = {}
    import omni.usd
    from insertion_geometry import InsertionGeometry, read_fork_blades_m
    from isaacsim.core.api import World
    from isaacsim.core.api.robots import Robot
    from isaacsim.core.utils.extensions import enable_extension
    from isaacsim.core.utils.types import ArticulationAction
    from isaacsim.sensors.camera import Camera
    from PIL import Image
    from pxr import Gf
    from scene import (
        add_destination,
        add_factory_items,
        add_path_display,
        add_prism_colliders,
        add_props,
        add_scene_boxes,
        add_scene_pallets,
        configure_drives,
        create_pallet,
        hide_overhead,
        read_catalogue,
    )

    import forklift_core
    from forklift_core.control import (
        RearAxlePathTracker,
        TrackerConfig,
        ackermann_command,
    )
    from forklift_core.planning import (
        Footprint,
        FootprintCollisionChecker,
        PlanResult,
        Rectangle,
        collision_free_pose,
    )
    from forklift_core.control.drive_permission import arc_poses as ARC_POSES
    from forklift_core.control.drive_permission import parts_of as PARTS_OF
    from forklift_core.planning.geometry import Bounds

    # The pallet's solids (the canonical assembly: boards, blocks, stringers) a
    # bar in a pocket is judged against (Codex checkpoint 10 P2: a column model
    # missed the stringers and asymmetric blocks).
    from forklift_core.perception.pallet_geometry import pallet_boxes as PALLET_BOXES_OF

    PALLET_BOXES = PALLET_BOXES_OF(args.pallet_geometry_loaded)
    from forklift_core.control.drive_permission import shape_meets as SHAPE_MEETS
    from forklift_core.control.rollout import bicycle_rollout
    from forklift_core.control import cusp_stall as CUSP_STALL
    from forklift_core.planning import Pose2D as PlanningPose
    from forklift_core.control.steering_play import PLAY_REACH_RATIO
    from forklift_core.planning.hybrid_astar import planner_config_record
    from forklift_core.planning.pallet_mission import (
        SyntheticMissionGeometry,
        make_scenario,
        D7_PLANNER_OPTIONS,
        SearchBudget,
        make_transport_planner_config,
        plan_docking_reapproach,
        plan_transport,
        final_straight_prefix,
        redraw_docking,
        straight_from_pose,
        plan_return_leg,
        plan_transport_leg,
        site_poses,
    )

    # M-a0 boundary record (docs/plans/2026-10-15-m-a05-boundary.md section 5): the planners are a port
    # (they check wall-clock deadlines and read the asynchronously replaced SLAM map), so each call's
    # request and response is recorded; the services are wrapped before the mission loop.
    boundary = None
    if args.record_boundary:
        from forklift_core.mission.boundary_record import (
            BoundaryRecorder,
            RecordingGate,
            RecordingProxy,
            recorded_function,
        )

        boundary = RecordingGate(BoundaryRecorder(args.output / "boundary", value_format=args.record_boundary_format))
        boundary.recorder.value_types.add("ArticulationAction")  # the joint commands, by value
        _BOUNDARY_RECORD["gate"] = boundary
        plan_docking_reapproach = recorded_function(plan_docking_reapproach, "Planner", "plan_docking_reapproach", boundary)
        plan_transport = recorded_function(plan_transport, "Planner", "plan_transport", boundary)
        final_straight_prefix = recorded_function(final_straight_prefix, "Planner", "final_straight_prefix", boundary)
        redraw_docking = recorded_function(redraw_docking, "Planner", "redraw_docking", boundary)
        straight_from_pose = recorded_function(straight_from_pose, "Planner", "straight_from_pose", boundary)
        plan_return_leg = recorded_function(plan_return_leg, "Planner", "plan_return_leg", boundary)
        plan_transport_leg = recorded_function(plan_transport_leg, "Planner", "plan_transport_leg", boundary)
        bicycle_rollout = recorded_function(bicycle_rollout, "Planner", "bicycle_rollout", boundary)

    if args.use_perception:
        from forklift_core.perception.pocket_detector import (
            DetectorParams,
            detect_pockets,
            detect_pockets_expected,
        )
        from forklift_core.planning import Pose2D
        from forklift_core.planning.observation_viewpoints import runtime_viewpoints
        from forklift_core.planning.pallet_mission import plan_observation_leg

        if boundary is not None:
            detect_pockets = recorded_function(detect_pockets, "Perception", "detect_pockets", boundary)
            detect_pockets_expected = recorded_function(detect_pockets_expected, "Perception",
                                                        "detect_pockets_expected", boundary)
            runtime_viewpoints = recorded_function(runtime_viewpoints, "Planner", "runtime_viewpoints", boundary)
            plan_observation_leg = recorded_function(plan_observation_leg, "Planner", "plan_observation_leg", boundary)

        root = Path(__file__).resolve().parents[2]
        adapter = load_perception_module(
            "run_transport_perception_adapter", root / "sim/isaac/perception_adapter.py"
        )
        rig = load_perception_module(
            "run_transport_scene_rig", root / "tools/scene_rig.py"
        )
        if args.camera_inset or args.robot_camera:
            inset = load_perception_module(
                "run_transport_camera_inset", root / "sim/isaac/camera_inset.py"
            )
            inset_font = next(
                (
                    str(path)
                    for path in (
                        Path("/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc"),
                        Path("/usr/share/fonts/truetype/nanum/NanumSquareB.ttf"),
                    )
                    if path.exists()
                ),
                None,
            )
            state["camera_inset"] = {
                "source": "perception camera live RGB",
                "outline": "one detection carried forward by simulator pose, "
                "not continuous tracking",
                "font": inset_font,
            }

    state["source_sha256"] = source_sha256(
        Path(__file__).resolve().parents[2], Path(forklift_core.__file__).parent
    )
    state["phase"] = "scene"
    enable_extension("isaacsim.asset.importer.urdf")
    require(
        omni.usd.get_context().open_stage(args.base_scene), "Cannot open base scene"
    )
    for _ in range(20):
        app.update()
    stage = omni.usd.get_context().get_stage()
    from chassis_contract import (
        chassis_record,
        require_scene_matches_model,
        stage_chassis,
    )

    # The truck's physics comes from the scene, its commands from the URDF.
    scene_chassis = stage_chassis(stage, "/World/Forklift")
    state["scene_chassis"] = chassis_record(scene_chassis)
    require_scene_matches_model(scene_chassis, args.forklift_urdf)
    state["scene_chassis_matches_urdf"] = True
    # The chassis comparison sees axles, joints, wheels and collision boxes, not masses: a scene built
    # from another URDF (e.g. before the fork-tip frames got their explicit mass) must be refused by
    # the URDF it was built from, as its manifest records it (EPAL 6 fork spacing plan, new plant).
    scene_manifest = Path(args.base_scene).resolve().parent / "base_scene_manifest.json"
    if scene_manifest.exists():
        built_from = json.loads(scene_manifest.read_text()).get("forklift_urdf_sha256")
        running = hashlib.sha256(Path(args.forklift_urdf).read_bytes()).hexdigest()
        require(built_from in (None, running), "base scene built from another forklift URDF")
        state["scene_built_from_urdf_sha256"] = built_from
    hz = float(settings["physics_hz"])  # 120 except in a --steering-probe convergence check
    world = World(stage_units_in_meters=1.0, physics_dt=1 / hz, rendering_dt=1 / hz)
    physics_context = world.get_physics_context()
    # Cause separation E (diagnostic, --steering-probe only): one scene solver setting at a time.
    if settings.get("physx_friction_correlation_distance_m") is not None:
        physics_context.set_friction_correlation_distance(float(settings["physx_friction_correlation_distance_m"]))
    if settings.get("physx_solver_pgs"):
        physics_context.set_solver_type("PGS")
    if settings.get("physx_enable_stabilization"):
        physics_context.enable_stablization(True)
    if settings.get("physx_external_forces_every_iteration"):
        physics_context._physx_scene_api.CreateEnableExternalForcesEveryIterationAttr(True)
    state["physics_scene"] = {
        "solver_type": physics_context.get_solver_type(),
        "friction_correlation_distance_m": physics_context.get_friction_correlation_distance(),
        "friction_offset_threshold_m": physics_context.get_friction_offset_threshold(),
        "stabilization": physics_context.is_stablization_enabled(),
        "external_forces_every_iteration": physics_context._physx_scene_api.GetEnableExternalForcesEveryIterationAttr().Get(),
        "dt_s": physics_context.get_physics_dt(),
    }
    catalogue, offsets = read_catalogue(stage, app, args.asset_root)
    geometry = SyntheticMissionGeometry(
        unloaded_footprint=Footprint(args.axle_to_fork_tip_m, 0.17, 0.36),
        pallet_depth_m=args.pallet_geometry_loaded.overall_depth_m,
        pallet_width_m=args.pallet_geometry_loaded.overall_width_m,
        axle_to_fork_tip_m=args.axle_to_fork_tip_m,
        carriage_limit_m=args.carriage_limit_m,
        insertion_reserve_m=args.insertion_reserve_m,
        delivery_straight_m=args.delivery_straight_m,
        alignment_straight_m=args.alignment_straight_m,
        withdrawal_m=args.withdrawal_m,
        lidar_keepout_m=args.lidar_keepout_m,
    )
    state["insertion_reserve_m"] = args.insertion_reserve_m
    # The truck unloaded is its body and two fork blades, not their hull (D4).
    unloaded_shape = [
        (Footprint(geometry.axle_to_fork_tip_m - geometry.carriage_limit_m, geometry.unloaded_footprint.rear_m,
                   geometry.unloaded_footprint.half_width_m), 0.0, 0.0)
    ] + [
        (Footprint((x1 - x0) / 2, (x1 - x0) / 2, (y1 - y0) / 2), (y0 + y1) / 2, (x0 + x1) / 2 + abs(args.rear_axle_offset_m))
        for x0, x1, y0, y1 in read_fork_blades_m(args.forklift_urdf)
    ]
    planner_config = make_transport_planner_config(
        curvature_limit_inv_m=settings["planner_curvature_inv_m"],
        clearance_m=settings["planning_clearance_m"],
        max_expansions=30000,
        **(D7_PLANNER_OPTIONS if args.d7_planner else {}),
        # plan 2026-11-16-aisle-short-cusp-arc: off unless given (the fields then stay at their defaults)
        **({} if getattr(args, "short_cusp_arc", None) is None else
           {"short_cusp_arc_m": args.short_cusp_arc[0], "short_cusp_arc_penalty_m": args.short_cusp_arc[1]}),
        # the mission curvature ladder (docs/plans/2026-12-11-mission-curvature-ladder.md D1): with a known half play
        # every leg search tries the measured reach first, then the full limit; unset otherwise (the earlier config).
        # The factory travel config is derived from this one, so it carries the margin too.
        **({"margin_ratio": PLAY_REACH_RATIO} if getattr(args, "curvature_play", None) else {}),
    )
    mission_stages = ["approach", "insert", "extract", "transport", "withdraw"]
    if args.return_home:
        mission_stages.append("return_home")
    state["mission_stages"] = list(mission_stages)
    state["planner_config"] = planner_config_record(planner_config)  # off fields left out, as every earlier run
    state["approach_clearance_m"] = min(
        planner_config.clearance_m, geometry.approach_gap_m / 2
    )
    insertion_geometry = InsertionGeometry.from_urdfs(
        args.forklift_urdf, args.pallet_urdf
    )
    state["pocket_clearance_margin_m"] = 0.002
    state["pocket_geometry_checks"] = 0
    state["forbidden_pocket_contacts"] = []
    # A loaded gear cusp reached on the path but out of heading: stop and plan
    # the rest of the transport again from the measured pose, at the same
    # clearance, at most this many times (third- and fourth-evaluation seeds
    # 3003 and 4007; docs/plans/2026-10-03-transport-stage-fixes.md).
    state["cusp_replans"] = []
    state["stall_replans"] = []
    estop = ESTOP.EstopProbe(list(args.estop_probe)) if args.estop_probe else None
    state["estop_probes"] = estop.records if estop is not None else None
    state["observe_replans"] = []
    # The observe leg the replan budget belongs to: serial 0 is the far observation leg, each near-leg
    # installation the next; "start" is its first entry in observe_replans (fix (1)).
    state["observe_replan_leg"] = {"serial": 0, "start": 0}
    state["cusp_stalls"] = []  # plan cusp position stall v7 K4, one record per stall
    ms.observe_stall_ticks = 0
    ms.slam_stall_ticks = 0
    ms.dock_stop_ticks = 0
    # docs/plans/2026-10-31-return-cusp-replan.md D2: 2 in a record from before the option
    max_cusp_replans = int(getattr(args, "transport_cusp_replans", 2))
    # Stopped = zero command, planar speed and yaw rate under these for this
    # many consecutive ticks (0.1 s), not the forward speed alone (Codex review).
    ms.cusp_stop_ticks, cusp_stop_needed = 0, 12
    cusp_stop_yaw_rate_radps = 0.02
    # None keeps every planner call exactly as in the original bay runs.
    pickup_bounds = travel_config = factory = scene_layout = None
    session = session_handles = session_rest = None  # a session scene file's (plan 2026-10-22-rigid-session-pallets)
    if args.layout == "factory":
        import factory_assets

        from forklift_core.planning.factory_layout import (
            load_factory_layout,
            make_factory_scenario,
        )

        factory_catalogue, factory_offsets = read_catalogue(
            stage,
            app,
            args.asset_root,
            filenames=factory_assets.ALL,
            prim_prefix="/World/FactoryCatalogue_",
        )
        offsets.update(factory_offsets)
        factory = make_factory_scenario(
            args.seed,
            load_factory_layout(args.factory_layout),
            catalogue,
            factory_assets.factory_assets(
                dict(zip(factory_assets.ALL, factory_catalogue, strict=True))
            ),
            args.obstacles,
            geometry=geometry,
        )
        scenario = factory.transport
        pickup_bounds = factory.pickup_bounds
        # The long legs cross the hall; only they get the obstacle heuristic.
        travel_config = replace(planner_config, obstacle_heuristic_resolution_m=0.25)
        state["travel_planner_config"] = planner_config_record(travel_config)
        state["factory"] = {
            "layout": str(args.factory_layout),
            "layout_version": factory.layout_version,
            "layout_sha256": hashlib.sha256(
                args.factory_layout.read_bytes()
            ).hexdigest(),
            "work_items": len(factory.work_items),
            "loads": len(factory.loads),
            "pickup_bounds": asdict(pickup_bounds),
            "asset_dimensions_m": {
                name: [spec.length_m, spec.width_m, spec.height_m]
                for name, spec in zip(
                    factory_assets.ALL, factory_catalogue, strict=True
                )
            },
        }
    elif args.layout == "scene":
        from scene_file import load_scene

        if args.session:  # plan 2026-10-22-rigid-session-pallets: several rigid pallets, the first mission sets up
            from scene_file import load_session, session_as_scene

            session = load_session(args.scene_file)
            scene_layout = session_as_scene(session)
            state["session"] = {"pallets": [p_.pallet_id for p_ in session.pallets],
                                "destinations": [d_ for d_, _ in session.destinations],
                                "sequence": [list(m_) for m_ in session.sequence]}
        else:
            scene_layout = load_scene(args.scene_file)
        scenario = scene_layout.scenario
        state["scene_layout"] = {
            "file": str(args.scene_file),
            "name": scene_layout.name,
            "sha256": scene_layout.sha256,
            "pallet": scene_layout.pallet,
            "pickup_zone": asdict(scene_layout.pickup_zone),
            "visuals": {kind: sum(v.kind == kind for v in scene_layout.visuals) for kind in ("wall", "floor", "pallet")},
            # What collides in Isaac (the SLAM record's obstacles); the props are the planner's keep-out areas.
            "obstacles": [
                {**asdict(v.rectangle), "base_m": 0.0,
                 "height_m": v.height_m if v.kind == "wall" else args.pallet_geometry_loaded.overall_height_m}
                for v in scene_layout.visuals if v.kind != "floor"
            ],
        }
    else:
        scenario = make_scenario(
            args.seed, catalogue, args.obstacles, geometry=geometry
        )
    if args.min_obstacle_height_m is not None:
        from forklift_core.planning.factory_layout import drop_low_obstacles

        kept_before = len(scenario.props)
        scenario, factory, removed = drop_low_obstacles(
            scenario, factory, args.min_obstacle_height_m
        )
        state["low_obstacles_removed"] = {
            "min_top_m": args.min_obstacle_height_m,
            "props_before": kept_before,
            "props_removed": removed,
            "props_kept": len(scenario.props),
            "loads_kept": None if factory is None else len(factory.loads),
        }
    # The pose the mission began at, or None when no return leg was requested.
    return_to_pose = scenario.start_rear if args.return_home else None
    state["scenario"] = asdict(scenario)
    # docs/plans/2026-11-14-loaded-curvature-rule.md: the configs for paths driven loaded in transport (None: off, every
    # call as before)
    loaded_planner_config = loaded_travel_config = None
    if getattr(args, "loaded_curvature_rule", None) is not None:
        from chassis_contract import kinematic_curvature_limit_inv_m
        from loaded_curvature_rule import load_rule, loaded_configs, planned_curvature

        rule_ = load_rule(args.loaded_curvature_rule)
        kappa_plan_ = planned_curvature(rule_, float(settings["tracker_curvature_inv_m"]),
                                        kinematic_curvature_limit_inv_m(args.drive_geometry))
        loaded_planner_config, loaded_travel_config = loaded_configs(planner_config, travel_config, kappa_plan_)
        state["loaded_curvature_rule"] = {"file": str(args.loaded_curvature_rule), **rule_,
                                          "planned_curvature_inv_m": kappa_plan_,
                                          "base_curvature_inv_m": float(planner_config.curvature_limit_inv_m)}
    # the fields a record keeps (P1c's keepout fields only when set), so a run with it off records as before
    from forklift_core.mission.replay_codec import recorded_fields

    kept_ = {f.name for f in recorded_fields(geometry)}
    state["geometry"] = {k: v for k, v in asdict(geometry).items() if k in kept_}
    state["pallet_geometry_source"] = str(args.pallet_geometry)
    state["pallet_geometry_sha256"] = hashlib.sha256(
        args.pallet_geometry.read_bytes()
    ).hexdigest()
    state["asset_origin_offsets_m"] = offsets
    (args.output / "scenario.json").write_text(
        record_json(state["scenario"], indent=2) + "\n"
    )
    mesh_collision = not args.prism_colliders
    if scene_layout is not None:
        # The scene's props are its layout for the planner; Isaac builds its visuals (pallets after the mission pallet).
        state["props"] = add_scene_boxes(stage, scene_layout.visuals)
        if getattr(args, "lift_plan", None) is not None:
            # lift-height plan 3.1, 4: the supports Isaac collides with (the planner does not see them) -- the ones the
            # plan was frozen from, or none (Codex A2a r1 P2-6: the file replaced after the preflight)
            import raised_job
            from scene import add_scene_supports

            require(raised_job.scene_matches(args.lift_plan_record, scene_layout), "surface:scene_changed")
            state["scene_supports"] = add_scene_supports(stage, scene_layout.supports)
        elif session is None:
            # the preflight read a floor scene: Isaac's read is one too (Codex A2a r2 P2-4)
            require(not scene_layout.supports and scene_layout.surface_heights() == (0.0, 0.0),
                    "surface:scene_changed")
        # The overview looks down from above the roof line, as the factory one does.
        state["hidden_overhead_prims"] = len(hide_overhead(stage))
    elif factory is None:
        state["props"] = add_props(stage, app, scenario.props, offsets, mesh_collision=mesh_collision)
    else:
        bay_props = scenario.props[: len(scenario.props) - len(factory.work_items)]
        state["props"] = add_props(stage, app, bay_props, offsets, mesh_collision=mesh_collision)
        state["factory_items"] = add_factory_items(
            stage, app, factory.work_items, factory.loads, offsets, mesh_collision=mesh_collision
        )
    if args.prism_colliders:
        # Plan v10 D0: every kept prop collides as its floor rectangle raised to its top.
        from forklift_core.planning.factory_layout import prism_columns

        state["prism_colliders"] = add_prism_colliders(stage, prism_columns(scenario, factory))
        # The overview has to see the whole hall from above the roof line.
        state["hidden_overhead_prims"] = len(hide_overhead(stage))
    path_overlay.reset()
    path_overlay.set_contrast(args.path_display == "both")  # the S3 alignment smoke (plan 2026-11-14 4)
    path_overlay.set_pixel_lag(args.path_display_pixel_lag_s)  # follow-up ①: 0 until the console's S4 measurement
    # follow-up (console S4): which path was on screen when, on the live frames' time axis -- its own file, never the
    # run's state (a boundary replay compares that); the clock is the one a frame's rendering_time is on
    path_overlay.set_clock(path_overlay.isaac_sim_clock())
    path_overlay.start_event_log(args.output / "path_display.jsonl", args.path_display, args.path_display_pixel_lag_s)

    def destination_ring(x_, y_, path_="/World/Destination") -> str:
        """The green destination ring, by the display mode as the planned paths (plan 2026-11-14 2): a display
        prim the perception cameras would see, so in the scene only under the diagnostic stage. The prim path is
        returned either way (the state keeps it as before). A raised job's ring sits 6 mm over its drop surface
        (lift-height plan 4.1)."""
        raise_ = {} if getattr(args, "lift_plan", None) is None else {"lift_m": args.lift_plan.drop_m}
        if path_overlay.draws_stage(args.path_display):
            add_destination(stage, x_, y_, path=path_, **raise_)
        if path_overlay.draws_overlay(args.path_display):
            path_overlay.add_ring(path_, x_, y_, (0.01, 0.9, 0.04), **raise_)
        return path_

    if session is not None:  # a ring at every unloading slot (plan 2026-10-22-rigid-session-pallets 2.3)
        from session_pallets import prim_name as session_prim_name

        state["destination_markers"] = {d_: destination_ring(site_.x_m, site_.y_m,
                                                             path_=f"/World/Destinations/{session_prim_name(d_)}")
                                        for d_, site_ in session.destinations}
    else:
        state["destination_marker"] = destination_ring(scenario.destination.x_m, scenario.destination.y_m)
    # The scene above and scenario.json keep the true destination; with a prior
    # error (plan D7c δ runs) everything that plans from here on, and the docking
    # match's prior, sees the moved one. The reference scan and the evaluation use
    # truth_destination.
    truth_destination = scenario.destination
    along_prior_ = getattr(args, "destination_prior_error_along_m", 0.0)
    if args.destination_prior_error_m or along_prior_:
        scenario = replace(
            scenario,
            destination=DOCKING_RETRY.destination_with_prior_error(
                scenario.destination, args.destination_prior_error_m, along_m=along_prior_
            ),
        )
        state["destination_prior"] = {
            "error_m": args.destination_prior_error_m,
            **({"along_m": along_prior_} if along_prior_ else {}),  # line2 robustness V3a; absent before
            "planning_destination": asdict(scenario.destination),
            "truth_destination": asdict(truth_destination),
        }
    if session is None:
        pallet = create_pallet(
            world,
            stage,
            app,
            args.pallet_urdf,
            args.output,
            scenario.pickup,
            settings["pallet_mass_kg"],
            # lift-height plan 4: on its pick support (a floor job: as before)
            **({} if getattr(args, "lift_plan", None) is None else {"base_z_m": args.lift_plan.pick_m}),
        )
    else:
        # Plan 2026-10-22-rigid-session-pallets 2.1-2.2: every session pallet a rigid body at its truth, one import;
        # the runner's pallet is the mission's (PalletSwitch), the scene's first mission's to begin with.
        from scene import import_pallet_usd, place_pallet
        from session_pallets import PalletSwitch, check_prim_names, pallet_prim, prim_name as session_prim_name

        check_prim_names([p_.pallet_id for p_ in session.pallets])
        session_usd_ = import_pallet_usd(args.pallet_urdf, args.output, settings["pallet_mass_kg"])
        session_handles = {p_.pallet_id: place_pallet(world, stage, app, session_usd_, p_.truth,
                                                      prim_path=pallet_prim(p_.pallet_id),
                                                      name=f"pallet_{session_prim_name(p_.pallet_id)}")
                           for p_ in session.pallets}
        pallet = PalletSwitch(session_handles, session.sequence[0][0])
    # model audit (lead 2026-11-01): the pallet body the engine got carries the run's mass (pallet-mass plan)
    state["pallet_mass"]["engine_usd_kg"] = pallet_body_masses_kg(
        stage, ("/World/Pallet",) if session is None else tuple(pallet_prim(p_.pallet_id) for p_ in session.pallets))
    require(all(abs(m - settings["pallet_mass_kg"]) <= 1e-4 * settings["pallet_mass_kg"]
                for m in state["pallet_mass"]["engine_usd_kg"].values()),
            f"Pallet body mass {state['pallet_mass']['engine_usd_kg']} is not the settings' {settings['pallet_mass_kg']} kg")
    if scene_layout is not None:
        state["scene_pallets"] = add_scene_pallets(stage, app, args.output / "pallet.usd", scene_layout.visuals)
    # The scene's start, or B-P2's --start-pose (plan 1.1: the placement and its validity only)
    base_start = np.array([*spawn_base_pose(args, scenario)[:2], 0.015])
    start_yaw = spawn_base_pose(args, scenario)[2]
    if args.steering_probe and "probe_spawn_yaw_offset_rad" in settings:
        start_yaw += float(settings["probe_spawn_yaw_offset_rad"])  # steering asymmetry plan A9: same place, turned
    robot = world.scene.add(
        Robot(
            prim_path="/World/Forklift",
            name="forklift",
            position=base_start,
            orientation=np.array(
                [math.cos(start_yaw / 2), 0, 0, math.sin(start_yaw / 2)]
            ),
        )
    )
    state["collision_counts"] = configure_drives(
        stage,
        settings,
        expected_pallet_box_count=len(insertion_geometry.pallet_boxes),
        **({} if session is None else {"pallet_roots": tuple(pallet_prim(p_.pallet_id) for p_ in session.pallets)}),
    )
    import contact_materials

    if contact_materials.split_enabled(settings):
        # Contact materials plan step A: one material per part with the same values; off (absent) as before
        # step B: the fork copy's own friction when the settings give it (validate_before_isaac checked the set)
        state["contact_materials"] = contact_materials.split_contact_materials(
            stage, ("/World/Pallet",) if session is None else tuple(pallet_prim(p_.pallet_id) for p_ in session.pallets),
            fork=contact_materials.fork_override(settings))
        # the whole stage by bound material (T0's inventory of this scene, plan section 5)
        state["contact_materials"]["inventory"] = contact_materials.material_inventory(stage)
    # The plant record (EPAL 6 fork spacing plan, new plant candidate): each tyre's material as bound.
    from scene import plant_readback, tyre_contact_readback

    state["plant_tyre_contact"] = tyre_contact_readback(stage)
    state["plant"] = plant_readback(stage)
    if args.steering_probe or args.tyre_contact_log:
        # The probe and the mission log read each tyre's floor contact directly (not the joint
        # reaction forces).
        from pxr import PhysxSchema as PS

        for wheel_ in ("front_left_wheel", "front_right_wheel", "rear_left_wheel", "rear_right_wheel"):
            report_ = PS.PhysxContactReportAPI.Apply(stage.GetPrimAtPath(f"/World/Forklift/{wheel_}"))
            report_.CreateThresholdAttr(0.0)
    if getattr(args, "lift_plan", None) is not None:
        # lift-height plan 2.5, 4.1: what bears the pallet and what meets a support, from the contact report -- every
        # forklift body and the pallet report (the floor is left out when read)
        from pxr import PhysxSchema as PS, Usd as U_, UsdPhysics as UP_

        for root_ in ("/World/Forklift", "/World/Pallet"):
            for body_ in U_.PrimRange(stage.GetPrimAtPath(root_)):
                if body_.HasAPI(UP_.RigidBodyAPI) and not body_.HasAPI(PS.PhysxContactReportAPI):
                    PS.PhysxContactReportAPI.Apply(body_).CreateThresholdAttr(0.0)
    if getattr(args, "pose_check_contacts", False):
        # plan 2026-11-06-unconfirmed-validation 1.4: every forklift body reports, the floor left out when read
        from pxr import PhysxSchema as PS, Usd as U_, UsdPhysics as UP_

        for body_ in U_.PrimRange(stage.GetPrimAtPath("/World/Forklift")):
            if body_.HasAPI(UP_.RigidBodyAPI) and not body_.HasAPI(PS.PhysxContactReportAPI):
                PS.PhysxContactReportAPI.Apply(body_).CreateThresholdAttr(0.0)
    if args.steering_probe and any(k in settings for k in PROBE_ARM_SETTINGS):
        # The steering left-asymmetry plan's stage-side arms (A3 base fixed, A6 front tyres frictionless, A7 shim),
        # after configure_drives bound the materials and before the world reset.
        import steering_probe_arms

        state["steering_probe_arms_stage"] = steering_probe_arms.author_stage(
            stage, settings, base_xyz=base_start, base_yaw=start_yaw,
            steer_positions={n: v["position_m"] for n, v in state["scene_chassis"]["joints"].items()})
        # read again after the arms (A6's material on the front tyres -- the records above predate it)
        state["steering_probe_arms_stage"]["tyre_contact_after"] = tyre_contact_readback(stage)
    if args.steering_probe:
        import steering_probe_arms
        from pxr import PhysxSchema as PS, Usd as U_, UsdPhysics as UP_

        state["steering_probe_joint_readback"] = steering_probe_arms.joint_readback(stage)
        # every robot body reports its contacts, so a window where anything but a tyre touches the scene (or a tyre
        # anything but the floor) is known (steering left-asymmetry plan: the clean-window check)
        for body_ in U_.PrimRange(stage.GetPrimAtPath("/World/Forklift")):
            if body_.HasAPI(UP_.RigidBodyAPI) and not body_.HasAPI(PS.PhysxContactReportAPI):
                PS.PhysxContactReportAPI.Apply(body_).CreateThresholdAttr(0.0)
    # Physics-step scheduling sets the recording rate. Acquire every rendered
    # frame so the SDK elapsed-time threshold cannot skip frame metadata.
    camera = Camera(
        prim_path="/World/GlobalCamera", frequency=-1, resolution=(1280, 720)
    )
    b = scenario.bounds
    center = np.array([(b.x_min_m + b.x_max_m) / 2, (b.y_min_m + b.y_max_m) / 2, 0.0])
    eye = center + np.array([0.0, 0.0, 6.0 if factory is None else 26.0])
    overview_up = (0, 1, 0)
    if scene_layout is not None:
        # +x (the forks' heading into the pickup) up the frame, as the scenario drawings show it; high
        # enough that the bounds fit at focal 1.1 (half field tan 0.9525 across, 0.5358 up) with 10 % spare.
        overview_up = (1, 0, 0)
        eye = center + np.array([0.0, 0.0, 1.1 * max((b.y_max_m - b.y_min_m) / 2 / 0.9525,
                                                      (b.x_max_m - b.x_min_m) / 2 / 0.5358)])
    look = Gf.Matrix4d().SetLookAt(Gf.Vec3d(*eye), Gf.Vec3d(*center), Gf.Vec3d(*overview_up))
    q = look.GetInverse().ExtractRotationQuat()
    camera.set_world_pose(
        position=eye,
        orientation=np.array([q.GetReal(), *q.GetImaginary()]),
        camera_axes="usd",
    )
    camera.set_focal_length(1.1 if factory is None else 0.85)
    state["camera"] = {
        "type": "fixed_global_overview",
        "eye_m": eye.tolist(),
        "target_m": center.tolist(),
        "fps": args.fps,
        "resolution": [1280, 720],
        # the encoder, recorded with the camera (lead 2026-10-27): crf 20 throughout, the preset from the option
        "encoder": {"codec": "libx264", "crf": 20, "preset": video_preset_of(args)},
    }
    extra_cameras = {}
    if args.extra_views:
        state["extra_views"] = {}
    if "quarter" in args.extra_views:
        default_quarter_eye = center + np.array(
            [
                -0.55 * (b.x_max_m - b.x_min_m),
                -0.55 * (b.y_max_m - b.y_min_m),
                3.2,
            ]
        )
        quarter_eye = np.asarray(
            args.quarter_eye if args.quarter_eye is not None else default_quarter_eye
        )
        quarter_target = np.asarray(
            args.quarter_target if args.quarter_target is not None else center
        )
        if np.array_equal(quarter_eye, quarter_target):
            raise ValueError("quarter eye and target must differ")
        quarter = Camera(
            prim_path="/World/QuarterCamera", frequency=-1, resolution=(1280, 720)
        )
        look = Gf.Matrix4d().SetLookAt(
            Gf.Vec3d(*quarter_eye), Gf.Vec3d(*quarter_target), Gf.Vec3d(0, 0, 1)
        )
        quat = look.GetInverse().ExtractRotationQuat()
        quarter.set_world_pose(
            position=quarter_eye,
            orientation=np.array([quat.GetReal(), *quat.GetImaginary()]),
            camera_axes="usd",
        )
        quarter.set_focal_length(args.quarter_focal)
        extra_cameras["quarter"] = quarter
        state["extra_views"]["quarter"] = {
            "eye_m": quarter_eye.tolist(),
            "target_m": quarter_target.tolist(),
            "focal_length_mm": args.quarter_focal,
        }
    if "chase" in args.extra_views:
        chase = Camera(
            prim_path="/World/ChaseCamera", frequency=-1, resolution=(1280, 720)
        )
        chase.set_focal_length(3.0)
        extra_cameras["chase"] = chase
        if not args.deterministic:  # a frame read some steps after it rendered (plan 2026-11-14-path-display 2)
            path_overlay.set_clock(path_overlay.isaac_sim_clock())
            path_overlay.register_moving(chase)
        state["extra_views"]["chase"] = {"focal_length_mm": 3.0}
    if args.use_perception:
        if args.perception_mount == "legacy":
            perception_mount = adapter.default_base_from_optical()
            mount_parent = "/World/Forklift/base_link"
            mount_xyzw = rig.OPTICAL_QUATERNION_XYZW
        else:
            # On the carriage, so it rises with the lift like the real camera;
            # the base<-optical transform below holds only at lift 0.
            perception_mount = adapter.mount_base_from_optical(args.perception_mount)
            mount_parent = "/World/Forklift/fork_carriage"
            mount_xyzw = adapter.quaternion_xyzw(perception_mount.rotation)
        state["perception_mount"] = {
            "name": args.perception_mount,
            "parent": mount_parent,
            "translation_m": np.asarray(perception_mount.translation_m).tolist(),
            "rotation": np.asarray(perception_mount.rotation).tolist(),
            "depth_quantize_mm": args.depth_quantize_mm,
        }
        perception_calibration = rig.intrinsics()
        perception_camera = Camera(
            prim_path=mount_parent + "/PerceptionCamera",
            frequency=-1,
            resolution=(perception_calibration.width, perception_calibration.height),
        )
        perception_camera.set_local_pose(
            translation=np.asarray(perception_mount.translation_m),
            orientation=np.asarray(adapter.xyzw_to_wxyz(mount_xyzw)),
            camera_axes=args.perception_camera_axes,
        )
        perception_camera.set_projection_mode("perspective")
        perception_camera.set_lens_distortion_model("pinhole")
        perception_camera.set_focal_length(1.0)
        perception_camera.set_horizontal_aperture(
            perception_calibration.width / perception_calibration.fx,
            maintain_square_pixels=True,
        )
        if args.pocket_check or args.record_pocket_frames or args.near_tracking:
            # The D5 depth check's own camera: same mount and intrinsics, but the
            # near clipping plane at the D435i's minimum depth (0.28 m, datasheet,
            # its highest resolution -- the conservative figure) instead of the
            # 1.0 m default the recogniser was validated with. At 1.0 m the floor
            # before the face came back empty and never certified (L3c v31 seed 2:
            # raw depth min 1.000001 m, the lower third of the image inf).
            pocket_camera = Camera(
                prim_path=mount_parent + "/PocketDepthCamera",
                frequency=-1,
                resolution=(perception_calibration.width, perception_calibration.height),
            )
            pocket_camera.set_local_pose(
                translation=np.asarray(perception_mount.translation_m),
                orientation=np.asarray(adapter.xyzw_to_wxyz(mount_xyzw)),
                camera_axes=args.perception_camera_axes,
            )
            pocket_camera.set_projection_mode("perspective")
            pocket_camera.set_lens_distortion_model("pinhole")
            pocket_camera.set_focal_length(1.0)
            pocket_camera.set_horizontal_aperture(
                perception_calibration.width / perception_calibration.fx,
                maintain_square_pixels=True,
            )
    world.reset()
    from types import SimpleNamespace as _Cells

    cells = _Cells(world=world, robot=robot, stepper=None)

    def body_velocities() -> dict:
        # Saved scene state could survive the reset; compare runs on values.
        return {
            "linear_mps": robot.get_linear_velocity(),
            "angular_radps": robot.get_angular_velocity(),
            "joint_names": list(robot.dof_names),
            "joint_radps_or_mps": robot.get_joint_velocities(),
            "joint_max_abs": float(np.max(np.abs(robot.get_joint_velocities()))),
        }

    state["velocities_after_reset"] = body_velocities()
    camera.initialize()
    if getattr(args, "overview_clip", "off") == "auto":
        import overhead_clip  # the overview looks straight down: its near plane is a height (overhead_clip.py)

        state["camera"]["overhead_clip"] = overhead_clip.apply(camera, stage, float(eye[2]))
    if getattr(args, "live", False) and not args.video:
        # Real-time plan S4 (a): the overview camera (1280x720) feeds only the video, its inset and the robot-camera
        # composite, all of which need --video; without it a live run neither renders it nor evaluates its frame
        # pipeline at every render step. FORKLIFT_LIVE_OVERVIEW=on keeps it (an A/B of the render cost).
        if os.environ.get("FORKLIFT_LIVE_OVERVIEW", "off") == "on":
            state["overview_render"] = "on (FORKLIFT_LIVE_OVERVIEW)"
        else:
            try:
                camera.pause()
                camera._render_product.hydra_texture.set_updates_enabled(False)
                state["overview_render"] = "off"
            except Exception as exc:  # noqa: BLE001 -- an SDK without the switch keeps rendering it
                state["overview_render"] = f"on ({type(exc).__name__}: {exc})"
    import carb

    # Every run records the render mode it used (G2 rerun plan, 2026-10-01).
    state["render_mode"] = {
        "before_first_capture": carb.settings.get_settings().get("/rtx/rendermode")
    }
    for extra_camera in extra_cameras.values():
        extra_camera.initialize()
    far_runtime = far_intrinsics = frr = None  # the far recognition (--recognition far)
    far_live = None  # a live run's far worker (plan 2026-10-22-live-far-recognition), made with the live session
    if args.recognition == "far":
        import far_recognition_runtime as frr

        def far_semantic(payload):
            """The stop capture's semantic decode. A live run's failure here is the mission's (task 9 of
            docs/plans/2026-10-22-live-far-recognition.md), not the session's; a batch run raises as it did."""
            if not getattr(args, "live", False):
                return frr.decode_mission_semantic(payload)
            try:
                return frr.decode_mission_semantic(payload)
            except Exception as exc:  # noqa: BLE001 -- the mission's failure, by its type
                raise RuntimeError(f"recognition_error:{type(exc).__name__}") from exc
    if args.use_perception:
        lifecycle_mark("perception_camera_initialize_start")
        perception_camera.initialize()
        lifecycle_mark("perception_camera_initialize_end")
        verify_camera_intrinsics(perception_camera, perception_calibration, state)
        # Capture needs axial depth as well as RGBA (see determinism_probe.py).
        perception_camera.add_distance_to_image_plane_to_frame()
        if getattr(args, "bottom_deck_check", "off") != "off":
            # Plan 2026-10-19 task 5: Isaac's default near plane is 1.0 m, which cut the pallet's near half and the
            # floor before it out of every side frame at the 1.35 m stand (Isaac runs 85cc2fe). The D435i's min-Z,
            # as the pocket camera already uses; only with the side check on, so off runs see what they always saw.
            _, perception_far_m = perception_camera.get_clipping_range()
            perception_camera.set_clipping_range(near_distance=0.28, far_distance=perception_far_m)
            state["perception_clipping_range_m"] = list(map(float, perception_camera.get_clipping_range()))
        if args.recognition == "far":
            # Far recognition: oracle instance masks from the semantic segmentation. The run's pallet is
            # instance 0, the factory's storage pallets the next ids (proposed too, so they can compete), and
            # the warehouse environment is "floor" -- the background label decode_semantic's readiness needs
            # (plan v2, Codex P1).
            from isaacsim.core.utils.semantics import add_labels

            if session is None:
                label_targets = [("/World/Pallet", "inst_0"), ("/World/Environment", "floor")]
            else:  # plan 2.8: each session pallet its own instance, P-k -> inst_{k-1} in the session's order
                label_targets = [(pallet_prim(p_.pallet_id), f"inst_{k_}") for k_, p_ in enumerate(session.pallets)]
                label_targets.append(("/World/Environment", "floor"))
            if factory is not None:
                import factory_assets as _fa

                storage = [i_ for i_, item_ in enumerate(factory.work_items) if item_.asset.uri.endswith(_fa.PALLET)]
                label_targets += [(f"/World/Factory/Item_{i_}", f"inst_{k_}") for k_, i_ in enumerate(storage, start=1)]
            if scene_layout is not None:
                # A scene's walls and floor patches are background; its static pallets compete as the factory's do.
                if stage.GetPrimAtPath("/World/Scene").IsValid():
                    label_targets.append(("/World/Scene", "floor"))
                label_targets += [(p_, f"inst_{k_}") for k_, p_ in enumerate(state["scene_pallets"], start=1)]
            lifecycle_mark("semantic_labels_start")
            for path_, label_ in label_targets:
                prim_ = stage.GetPrimAtPath(path_)
                require(prim_.IsValid(), f"recognition label target {path_} is missing")
                add_labels(prim_, labels=[label_], instance_name="class")
            lifecycle_mark("semantic_labels_end", n=len(label_targets))
            perception_camera.add_semantic_segmentation_to_frame({"colorize": False})
            lifecycle_mark("semantic_annotator_attached")
            state["recognition"] = {"labels": [list(t_) for t_ in label_targets]}
        if args.pocket_check or args.record_pocket_frames or args.near_tracking:
            pocket_camera.initialize()
            pocket_camera.add_distance_to_image_plane_to_frame()
            _, pocket_far_m = pocket_camera.get_clipping_range()
            pocket_camera.set_clipping_range(near_distance=0.28, far_distance=pocket_far_m)
            k_pocket = adapter.read_isaac_intrinsics(pocket_camera).integer_index
            k_percep = adapter.read_isaac_intrinsics(perception_camera).integer_index
            require(
                all(abs(getattr(k_pocket, n) - getattr(k_percep, n)) <= 1e-6 for n in ("fx", "fy", "cx", "cy", "width", "height")),
                "pocket camera intrinsics differ from the perception camera's",
            )
            state["pocket_camera"] = {
                "clipping_range_m": list(map(float, pocket_camera.get_clipping_range())),
                "intrinsics": asdict(k_pocket),
            }
        if getattr(args, "live", False):
            # The live video's own camera (console/1 video; display only, never a sensor): the perception mount and
            # field of view, rendered at the size the page is sent, with a 0.05 m near plane so the forks and the
            # floor before them show -- the perception camera's 1.0 m left the lower third of the picture black
            # (2026-10-18 demo). RGB only.
            repo_root_ = str(Path(__file__).resolve().parents[2])  # live_runtime imports console/ (the repository's root)
            if repo_root_ not in sys.path:
                sys.path.insert(0, repo_root_)
            from live_runtime import live_video_size  # a sibling, as the live block's import

            video_w_, video_h_ = live_video_size(perception_calibration, 640)
            live_video_camera = Camera(
                prim_path=mount_parent + "/LiveVideoCamera",
                frequency=-1,
                resolution=(video_w_, video_h_),
            )
            live_video_camera.set_local_pose(
                translation=np.asarray(perception_mount.translation_m),
                orientation=np.asarray(adapter.xyzw_to_wxyz(mount_xyzw)),
                camera_axes=args.perception_camera_axes,
            )
            live_video_camera.set_projection_mode("perspective")
            live_video_camera.set_lens_distortion_model("pinhole")
            live_video_camera.set_focal_length(1.0)
            live_video_camera.set_horizontal_aperture(
                perception_calibration.width / perception_calibration.fx,
                maintain_square_pixels=True,
            )
            live_video_camera.initialize()
            _, video_far_m = live_video_camera.get_clipping_range()
            live_video_camera.set_clipping_range(near_distance=0.05, far_distance=video_far_m)
            k_video = adapter.read_isaac_intrinsics(live_video_camera).raw_sdk
            scale_ = perception_calibration.width / video_w_
            require(
                (k_video.width, k_video.height) == (video_w_, video_h_)
                and all(abs(getattr(k_video, n) - getattr(perception_calibration, n) / scale_) <= 1e-3
                        for n in ("fx", "fy", "cx", "cy")),
                "live video camera intrinsics differ from the scaled perception camera's (the page's camera_model)",
            )
            state["live_video_camera"] = {
                "clipping_range_m": list(map(float, live_video_camera.get_clipping_range())),
                "intrinsics": asdict(k_video),
            }
        perception_display = None
        if "perception" in args.extra_views or args.robot_camera:
            # The display camera: the same mount and intrinsics with a 0.05 m
            # near plane, so the picture is not cut open when the pallet comes
            # closer than the recogniser's 1.0 m (the robot-camera video showed
            # the pallet's inside, 2026-10-06 user report). Never a sensor.
            perception_display = Camera(
                prim_path=mount_parent + "/PerceptionDisplayCamera",
                frequency=-1,
                resolution=(
                    perception_calibration.width,
                    perception_calibration.height,
                ),
            )
            perception_display.set_local_pose(
                translation=np.asarray(perception_mount.translation_m),
                orientation=np.asarray(adapter.xyzw_to_wxyz(mount_xyzw)),
                camera_axes=args.perception_camera_axes,
            )
            perception_display.set_projection_mode("perspective")
            perception_display.set_lens_distortion_model("pinhole")
            perception_display.set_focal_length(1.0)
            perception_display.set_horizontal_aperture(
                perception_calibration.width / perception_calibration.fx,
                maintain_square_pixels=True,
            )
            perception_display.initialize()
            perception_display.add_distance_to_image_plane_to_frame()
            _, display_far_m = perception_display.get_clipping_range()
            perception_display.set_clipping_range(near_distance=0.05)
            display_clip = list(map(float, perception_display.get_clipping_range()))
            require(
                np.isclose(display_clip[0], 0.05) and display_clip[1] == display_far_m,
                "Perception display clipping range did not preserve the far plane",
            )
            if "perception" in args.extra_views:
                extra_cameras["perception"] = perception_display
            state.setdefault("extra_views", {})
            state["extra_views"]["perception_display"] = {
                "clipping_range_m": display_clip,
                "min_depth_m": MISSION_VIEWS.DISPLAY_MIN_DEPTH_M,
            }
            state["extra_views"]["perception_mount"] = {
                "translation_m": perception_mount.translation_m.tolist(),
                "rotation": perception_mount.rotation.tolist(),
                "intrinsics": asdict(
                    adapter.read_isaac_intrinsics(perception_camera).integer_index
                ),
            }
        if not args.deterministic:  # the mounted video cameras move: only those a video sink reads (follow-up ②)
            path_overlay.set_clock(path_overlay.isaac_sim_clock())
            live_on_ = getattr(args, "live", False)
            live_cam_setup_ = live_video_camera if live_on_ else None
            # the perception camera is a video sink only as a fallback: the robot camera with no display camera, or the
            # live stream with no live camera (each is made whenever its sink is on, so normally neither)
            percep_sink_ = ((args.robot_camera and perception_display is None)
                            or (live_on_ and live_cam_setup_ is None))
            for cam_ in (perception_camera if percep_sink_ else None, perception_display, live_cam_setup_):
                if cam_ is not None:
                    path_overlay.register_moving(cam_)
        # M-a1 replay plan R2: the capture's callbacks read the run's current stepper, world and robot through
        # this holder (the drive part rebinds them -- the stepper is made there, the proxies replace world and
        # robot), as they read run()'s own names before the split.
        cells.world, cells.robot = world, robot
        lift_guard = None
        if args.perception_mount != "legacy":
            lift_joint = list(robot.dof_names).index("fork_lift")

            def lift_guard():
                # Every render step of a capture, not only before and after:
                # a carriage camera's base<-optical holds at lift 0 only.
                if abs(float(cells.robot.get_joint_positions()[lift_joint])) > 0.001:
                    raise adapter.CaptureFailure("lift_not_zero")

            # The mount as Isaac holds it must be the planned one.
            read_xyz, read_wxyz = perception_camera.get_local_pose(
                camera_axes=args.perception_camera_axes
            )
            require(
                np.allclose(read_xyz, perception_mount.translation_m, atol=1e-6)
                and min(
                    np.abs(np.asarray(read_wxyz) - adapter.xyzw_to_wxyz(mount_xyzw)).max(),
                    np.abs(np.asarray(read_wxyz) + adapter.xyzw_to_wxyz(mount_xyzw)).max(),
                )
                <= 1e-6,
                "Perception camera local pose differs from the planned mount",
            )
        perception_capture = adapter.SensorCapture(
            perception_camera,
            perception_mount,
            # Every physics step, capture included, goes through step_world
            # (SLAM plan: odometry, scans and the lockstep must see them all).
            # then, in a deterministic run, the frame at that step holding its RGB (D1; a cold camera's first renders
            # hold none -- frame_sync.sync)
            step_fn=lambda: (cells.stepper["fn"](True),
                             frame_sync.sync(perception_camera, cells.world.render, cells.world.current_time, rgb=True)),
            physics_time_fn=lambda: cells.world.current_time,
            pose_fn=robot.get_world_pose,
            guard_fn=lift_guard,
            semantic_fn=(lambda: far_semantic(
                perception_camera.get_current_frame().get("semantic_segmentation"))) if args.recognition == "far" else None,
        )
        if args.recognition == "far":
            from forklift_core.planning.observation_viewpoints import BAY_PICKUP_ZONE as _Z

            if scene_layout is not None:
                _Z = scene_layout.pickup_zone

            far_learned = {}
            if args.recognition_proposals == "learned":
                from forklift_learned.worker import WorkerProposer

                import atexit

                far_learned["worker"] = WorkerProposer(args.recognition_learned_python, args.recognition_onnx,
                                                       conf=args.recognition_conf,
                                                       providers=args.recognition_providers,
                                                       timeout_s=args.recognition_timeout_s,
                                                       threads=args.recognition_threads,
                                                       device_id=args.recognition_device_id)
                # Its stdin closing also ends it when the runner dies; a deadline miss kills it (fallback after).
                atexit.register(far_learned["worker"].close)
                # What really runs: a CUDA request that does not come up stops the run here, before any driving
                # (it once fell back to the CPU silently).
                lifecycle_mark("learned_providers_wait")
                far_learned["active_providers"] = far_learned["worker"].providers()
                lifecycle_mark("learned_providers_ready")
                far_learned["source"] = frr.LearnedSource(far_learned["worker"])
                far_learned["record"] = {
                    "kind": "learned", "onnx": str(args.recognition_onnx),
                    "onnx_sha256": hashlib.sha256(args.recognition_onnx.read_bytes()).hexdigest(),
                    "tau": args.recognition_tau, "conf": args.recognition_conf,
                    "providers": args.recognition_providers, "timeout_s": args.recognition_timeout_s,
                    "threads": args.recognition_threads, "device_id": args.recognition_device_id,
                    "active_providers": far_learned["active_providers"]}
            far_runtime = frr.FarRuntime(
                fork_spacing=frr.fork_spacing_m(read_fork_blades_m(args.forklift_urdf)),
                pallet_depth_m=geometry.pallet_depth_m, pallet_shape=args.pallet_geometry_loaded.geometry_version,
                # The operator's "the pallet around here": the layout's placement zone (never scenario.pickup)
                zone_centre_xy=((_Z.x_min_m + _Z.x_max_m) / 2, (_Z.y_min_m + _Z.y_max_m) / 2),
                zone_radius_m=math.hypot((_Z.x_max_m - _Z.x_min_m) / 2, (_Z.y_max_m - _Z.y_min_m) / 2),
                camera_x_m=float(perception_mount.translation_m[0]), dt=1 / 120,
                frame_every=args.recognition_frame_every, lag_steps=args.recognition_pixel_lag_steps,
                drive_frames=not args.recognition_no_drive_frames, out_dir=args.output / "recognition",
                proposer=far_learned.get("source"),
                identity_threshold=args.recognition_tau if far_learned else None,
                proposer_record=far_learned.get("record"),
                occupancy_margin_m=args.recognition_occupancy_margin_m,
                # A2b plan 2.1-2.2: a raised job (either surface above the floor) fits at its planned insertion lift
                # and records the raw reference; a floor job passes neither, so its recognition is built as before
                **({"lift_m": float(args.lift_plan.pick_m), "raised": True}
                   if getattr(args, "lift_plan", None) is not None and not args.lift_plan.floor else {}),
            )
            if session is not None:  # the first mission's pallet (later ones set at their switch)
                far_runtime.truth_instance = [p_.pallet_id for p_ in session.pallets].index(session.sequence[0][0])
            far_intrinsics = adapter.read_isaac_intrinsics(perception_camera).integer_index
            _plain_capture = perception_capture.capture

            def _paused_capture(**kw):
                # No driving frame inside a stationary capture's own steps (its frames are the stop's).
                far_runtime.paused = True
                try:
                    return _plain_capture(**kw)
                finally:
                    far_runtime.paused = False

            perception_capture.capture = _paused_capture
    names = list(robot.dof_names)
    wheels = np.array(
        [
            names.index(n)
            for n in [
                "front_left_spin",
                "front_right_spin",
                "rear_left_spin",
                "rear_right_spin",
            ]
        ]
    )
    steers = np.array([names.index("left_steer"), names.index("right_steer")])
    lift_index = np.array([names.index("fork_lift")])
    raised_settle_ = getattr(args, "lift_plan", None) is not None
    if raised_settle_:
        # lift-height plan 7 (Codex A2a r2 P2-3): the contact record covers the settle steps (the report holds one
        # step); the load states seen there say whether the pallet on its support reads "empty" (the sign check)
        import raised_job

        state["support_contacts"] = {"pairs": [], "unreadable_steps": 0}
        settle_t0_, settle_dt_ = world.current_time, world.get_physics_dt()
        settle_bearing_ = raised_job.min_bearing_impulse_ns(args.lift_plan_record["load_kg"], settle_dt_)
        state["raised_settle_load_states"] = {}
        if args.use_perception:
            # A2b plan 2.3: the tilt window starts at the first physics step, settle included (negative ticks)
            state["raised_tilt_settle"] = []
    for settle_step_ in range(120):
        world.step(render=args.video)
        if raised_settle_ and args.use_perception:
            roll_s_, pitch_s_ = raised_job.roll_pitch(robot.get_world_pose()[1])
            state["raised_tilt_settle"].append([settle_step_ - 120, roll_s_, pitch_s_])
        if raised_settle_:
            contacts_ = raised_job.read_contacts()
            raised_job.note_support_contacts(state["support_contacts"], contacts_, tick=settle_step_ - 120,
                                             t=float(world.current_time - settle_t0_ - 120 * settle_dt_),
                                             phase="startup")
            seen_ = raised_job.fork_load_state(contacts_, min_bearing_ns=settle_bearing_)
            state["raised_settle_load_states"][seen_] = state["raised_settle_load_states"].get(seen_, 0) + 1
    initial_pallet, initial_pallet_q = pallet.get_world_pose()
    initial_base, _ = robot.get_world_pose()
    require(
        np.linalg.norm(initial_pallet[:2] - [scenario.pickup.x_m, scenario.pickup.y_m])
        < 0.005
        and abs(initial_pallet[2] - (0.0 if getattr(args, "lift_plan", None) is None else args.lift_plan.pick_m))
        < 0.005,  # lift-height plan 2.4: on its pick support
        "Invalid pallet spawn after settling",
    )
    if session is not None:
        # Every session pallet settled where it was placed (the same 5 mm rule), each one's rest pose from here.
        from session_pallets import RestWatch

        session_rest = RestWatch()
        for p_ in session.pallets:
            pos_, q_ = session_handles[p_.pallet_id].get_world_pose()
            require(np.linalg.norm(pos_[:2] - [p_.truth.x_m, p_.truth.y_m]) < 0.005 and abs(pos_[2]) < 0.005,
                    f"Invalid pallet spawn after settling: {p_.pallet_id}")
            session_rest.rest(p_.pallet_id, pos_, q_)
    # the reason stays a literal at the call: every require reason is classified (mission/failures.py)
    require(truck_spawn_problem(args, initial_base, base_start) is None, "Truck spawn displaced")
    state["initial_pallet_m"] = initial_pallet.tolist()
    state["velocities_before_planning"] = body_velocities()
    try:
        # New plant candidate V0: what the engine holds per body, not what the stage authored.
        view_ = robot._articulation_view
        state["plant_backend"] = {
            "body_names": list(view_.body_names),
            # isaacsim.core.prims Articulation (Isaac Sim 5.1): get_body_* (get_masses does not exist).
            "masses_kg": np.asarray(view_.get_body_masses(), dtype=float).reshape(-1).tolist(),
            "coms": np.asarray(view_.get_body_coms()[0], dtype=float).reshape(-1, 3).tolist(),
            "inertias": np.asarray(view_.get_body_inertias(), dtype=float).reshape(-1, 9).tolist(),
        }
        # Cause separation E: the drives as the engine holds them (gains, effort limits) per DOF.
        kps_, kds_ = view_.get_gains()
        state["plant_backend"].update(
            dof_names=list(view_.dof_names),
            drive_stiffness=np.asarray(kps_, dtype=float).reshape(-1).tolist(),
            drive_damping=np.asarray(kds_, dtype=float).reshape(-1).tolist(),
            max_efforts=np.asarray(view_.get_max_efforts(), dtype=float).reshape(-1).tolist(),
        )
    except Exception as exc_:  # noqa: BLE001 -- the API differs between releases; record why
        state["plant_backend"] = {"error": repr(exc_)}
    if getattr(args, "lift_plan", None) is not None:
        # a raised job's sag holds for the build it was calibrated on (lift-height plan 2.2, Codex A2a sag P2-2)
        state["sag_calibration"] = raised_job.sag_calibration_record(
            state["plant_backend"], args.lift_plan_record["lift_bodies"],
            raised_job.stage_lift_bodies(stage, "/World/Forklift"))
        state["sag_calibration_mismatch"] = state["sag_calibration"]["mismatch"]
        print("SAG_CALIBRATION " + record_json(state["sag_calibration"]), flush=True)  # NaN as null (r9 P3)
        require(state["sag_calibration_mismatch"] is None, "surface:sag_calibration")
        # A2b plan 2.8: no collider outside the truck and the pallet bears above its own geometry, none moves by
        # time samples -- else the overlap queries below could miss what bears the pallet
        import support_overlap

        refusal_ = raised_job.stage_refusal(support_overlap.stage_colliders(stage))
        state["stage_prerequisites"] = None if refusal_ is None else {"why": refusal_[0], **refusal_[1]}
        require(refusal_ is None, "" if refusal_ is None else refusal_[0])
    if args.steering_probe:
        import steering_probe_arms

        # the steering left-asymmetry plan's run-time arms and extra records (every probe, arms or not)
        probe_arms_ = steering_probe_arms.ProbeRuntime(
            robot, settings, state["scene_chassis"]["joints"], stage,
            lambda extra_kg: plant_lift_sag_m(state["plant_backend"], extra_kg))
        state["steering_probe"] = run_steering_probe(
            world, robot, wheels, steers, settings, args, ArticulationAction, ackermann_command, args.output,
            arms=probe_arms_, lift_index=lift_index, scene_pallet=pallet,
        )
        state["phase"] = "steering_probe_done"
        state["success"] = True
        return
    # SLAM localization plan L4: the survey bundle this run localizes on -- its files hashed again against the
    # session's map id, the run's seed, scene, input files and scene arguments against the survey's
    # (slam_map_mismatch otherwise). Before the obstacle layer: its grid is the planner's static SLAM layer from the
    # first plan on (Codex S3 review P2).
    slam_bundle_ = None
    if getattr(args, "slam_map_bundle", None) is not None:
        from forklift_core.localization import slam_map as slam_map_module

        try:
            slam_bundle_ = slam_map_module.load_bundle(args.slam_map_bundle, args.expected_map_id)
        except slam_map_module.MapBundleError as exc:
            raise SessionFailure(str(exc)) from exc
        mismatches_ = slam_map_module.run_mismatches(
            slam_bundle_.manifest, seed=args.seed, scene_sha256=state.get("scene_sha256"),
            arguments=state.get("arguments"),
            input_sha256={name_: (slam_map_module.file_sha256(Path(getattr(args, name_)))
                                  if getattr(args, name_, None) is not None and Path(getattr(args, name_)).is_file()
                                  else None)
                          for name_ in slam_map_module.SHARED_INPUTS + (slam_map_module.SCENE_INPUT,)})
        accepted_ = []
        if getattr(args, "slam_map_scene_change", None) is not None:
            # plan 2026-11-30-slam-localization-accuracy 6.2: a scene changed after the survey (boxes the map never saw)
            accepted_ = [m_ for m_ in mismatches_ if m_ in slam_map_module.SCENE_CHANGE_MISMATCHES]
            mismatches_ = [m_ for m_ in mismatches_ if m_ not in slam_map_module.SCENE_CHANGE_MISMATCHES]
        if mismatches_:
            raise SessionFailure(f"{slam_map_module.MISMATCH}: " + "; ".join(mismatches_))
        state["slam_map"] = {"mode": "localization", "map_id": slam_bundle_.map_id,
                             "bundle": str(args.slam_map_bundle), "confirmed_by_bridge": False}
        if getattr(args, "slam_map_scene_change", None) is not None:
            state["slam_map"]["scene_change"] = {"reason": args.slam_map_scene_change, "accepted_mismatches": accepted_}
    import latency_injection as latency_module

    # The latency test (docs/plans/2026-11-11-latency-tolerance.md): None unless its options are given.
    latency_slam_spec_ = latency_module.parse_slam(getattr(args, "latency_slam", "off"))
    latency_layer_ = latency_module.parse_layer(getattr(args, "latency_layer", "off"))
    latency_marks_ = latency_module.UseMarks() if (latency_slam_spec_ or latency_layer_) else None
    latency_slam_queue_ = (latency_module.SlamReplyQueue(
        latency_slam_spec_, args.seed if getattr(args, "latency_seed", None) is None else args.latency_seed)
        if latency_slam_spec_ else None)
    # the truth speed over 0.05 m/s at the last physics step, and the stand that runs up to it (the latency test's
    # stop-vs-end record, plan 4.2: the requested and applied speeds zero and the truth speed under 0.05 m/s)
    latency_box_ = {"moving": False, "stand_since": None, "last_stamp": None,
                    # the control ticks inside that stand (plan 4.2: the control record unbroken through it)
                    "stand_ctrl_n": 0, "stand_ctrl_last": None, "stand_ctrl_gap_max": 0.0}
    obstacle = None  # the priority-5 obstacle layer
    if args.obstacle_layer is not None:
        import obstacle_layer as obstacle_module

        from forklift_core.perception.obstacle_grid import AgeErrorTable

        layer_config = obstacle_module.load_layer_config(args.obstacle_layer)
        layer_worker_latency_s_ = 0.0
        # The layer latency budget (docs/plans/2026-11-11-layer-latency-budget.md, the lead's decisions): the file's
        # latency_budget_s (or the test override) bounds the delay from a scan to its first control use; it is closed
        # like a declared worker (stopping latency + B, use age 0.2 + B) and the layer's watchdog stops the truck when a
        # result is later than B. A live worker's own delay must fit in it.
        budget_file_ = getattr(args, "layer_latency_budget", None)
        if budget_file_ is not None:
            layer_config = {**layer_config, **obstacle_module.load_budget_file(budget_file_)}
        layer_budget_s_ = float(obstacle_module.budget_config(
            layer_config, getattr(args, "layer_latency_budget_s", None))["latency_budget_applied_s"])
        if layer_budget_s_ > 0.0:
            require(not (latency_layer_ is not None and latency_layer_[0] == "declared"),
                    "--latency-layer declared is not combined with a layer latency budget (the budget declares)")
            if getattr(args, "layer_worker", "off") != "off":
                require((int(args.layer_worker_k) - 1) / 120.0 <= layer_budget_s_ + obstacle_module.LATENCY_EPS_S,
                        f"--layer-worker-k {args.layer_worker_k}: its delay passes the layer latency budget {layer_budget_s_}")
            import yaml

            rate_ = int(yaml.safe_load(args.lidar.read_text())["rate_hz"])
            timeout_ = float(layer_config["permission"]["sensor_timeout_s"])
            require(timeout_ + 1e-9 >= 1.0 / rate_ + layer_budget_s_,
                    f"sensor_timeout_s {timeout_} is below the scan period 1/{rate_} + the layer budget {layer_budget_s_}")
            layer_config = obstacle_module.budget_config(layer_config, layer_budget_s_)
            layer_worker_latency_s_ = layer_budget_s_
            state["layer_budget"] = {"budget_s": layer_budget_s_, "invariant_violations": 0,
                                     "overdue_end_s": float(layer_config.get("overdue_end_s", 1.0)),
                                     "source": "override" if getattr(args, "layer_latency_budget_s", None) is not None
                                     else str(budget_file_ if budget_file_ is not None else args.obstacle_layer)}
        elif getattr(args, "layer_worker", "off") != "off":
            # Real-time plan 5.28 D5 and the 1e-0 fix: the scan's check takes effect k-1 ticks later than in place; the
            # stopping model's latency and the FREE evidence's use age take that delay (worker_config). The truth
            # evaluation keeps the file's stopping model.
            layer_worker_latency_s_ = (int(args.layer_worker_k) - 1) / 120.0
            layer_config = obstacle_module.worker_config(layer_config, int(args.layer_worker_k))
        if latency_layer_ is not None and latency_layer_[0] == "declared" and layer_budget_s_ == 0.0:
            # Latency test A, declared (plan 2026-11-11 2.2): the stopping model and the FREE use age take k/120 (the
            # delay to the first control read); undeclared and jitter keep the file's
            layer_worker_latency_s_ = latency_layer_[1] / 120.0
            layer_config = obstacle_module.worker_config(layer_config, latency_layer_[1], added_s=layer_worker_latency_s_)
        age_table = json.loads(Path(layer_config["odometry_age"]).read_text())
        table_problem_ = age_table_problem(age_table, args)
        require(table_problem_ is None, str(table_problem_))
        layer_clock_box_ = {"fn": None}  # the layer latency budget's sim clock, filled when the world starts
        obstacle = (latency_module.AppliedWatch if latency_layer_ is not None else dict)({
            "layer": obstacle_module.ObstacleLayer(
                layer_config,
                hall=scenario.bounds,
                error_table=AgeErrorTable(
                    tuple(age_table["ages_s"]),
                    tuple(age_table["cumulative_position_m"]),
                    tuple(age_table["cumulative_yaw_rad"]),
                ),
                unloaded=geometry.unloaded_footprint,
                loaded=geometry.loaded_footprint,
                body_front_m=geometry.axle_to_fork_tip_m - geometry.carriage_limit_m,
                rear_axle_x_in_base_m=-abs(args.rear_axle_offset_m),
                noise_seed=args.seed,
                blades_rear_m=tuple(
                    (x0 + abs(args.rear_axle_offset_m), x1 + abs(args.rear_axle_offset_m), y0, y1)
                    for x0, x1, y0, y1 in read_fork_blades_m(args.forklift_urdf)
                ),
            ),
            "version": 0,
            "applied": None,
            "scans": [],
            "ticks": {},
            "slowed": {},
            "run_wall_start": time.time(),
            "reasons": {},
            "events": 0,
            "unpermitted": [],
            "events_dir": 0,  # the same truth check with the moving direction's shape (stop_arc_hits)
            "unpermitted_dir": [],
            "min_allowed": {},
        })
        if state.get("layer_budget"):
            # the watchdog reads the sim clock itself (set once the world starts): a control tick's t is its start, and
            # a capture inside the tick steps the world past it (Codex impl review round 2 P1)
            obstacle["layer"].clock_box = layer_clock_box_
        if getattr(args, "layer_worker", "off") != "off" or latency_layer_ is not None:
            # Real-time plan 5.28: the scan refresh's worker (live only). The obstacle dict says it is on (the core
            # reads the checked scan times then -- never from the layer, a recording proxy in recorded runs).
            from layer_worker import LayerWorker

            def layer_worker_installed_(job_, check_, info_) -> None:
                rec_ = info_.pop("record", None)
                if rec_ is not None:  # the scan's record, completed with its check (obstacle_scan's, made at install)
                    rec_.update(verified_m=check_.verified_m, blocked=check_.blocked)
                    obstacle["scans"].append(rec_)
                if "stamp_s" in info_:
                    obstacle["checked_stamp"] = info_["stamp_s"]  # the cusp watch's scan id (plan 5.28 D3)
                if latency_layer_ is not None:
                    # Latency test A (plan 2026-11-11 2.2): applied/version describe the installed snapshot -- unless a
                    # reprojection or another site wrote applied after this job was prepared (that state is newer)
                    info_["applied_written"] = latency_module.install_applied(obstacle, info_)
                    if latency_marks_ is not None:
                        latency_marks_.delivered("layer", info_["scan_tick"], tick=info_["install_tick"])
                        if info_.get("reason") == "refresh" or not info_["applied_written"]:
                            # a synchronous refresh replaces it at once (its barrier, a reprojection's): never read
                            latency_marks_.superseded("layer", info_["scan_tick"])

            from layer_worker import affinity_cores, worker_cpus

            cpus_ = (worker_cpus(getattr(args, "layer_worker_cpus", "off"), os.sched_getaffinity(0))
                     if args.layer_worker == "thread" else None)
            if latency_layer_ is not None:
                # Latency test A: computed in place at the scan (delay), installed k ticks later at a physics step's
                # start (step_world) or at an earlier barrier; k 0..12, drawn per job for jitter
                latency_seed_ = args.seed if args.latency_seed is None else args.latency_seed
                obstacle["layer"].worker = LayerWorker(
                    obstacle["layer"], "delay", latency_layer_[1] if latency_layer_[0] != "jitter" else 0,
                    timeout_s=args.layer_worker_timeout_s, on_install=layer_worker_installed_,
                    k_range=(0, latency_module.LAYER_MAX_K),
                    k_fn=latency_module.layer_k_fn(latency_layer_, latency_seed_) if latency_layer_[0] == "jitter" else None)
                obstacle["latency_layer"] = True
            else:
                obstacle["layer"].worker = LayerWorker(obstacle["layer"], args.layer_worker, args.layer_worker_k,
                                                       timeout_s=args.layer_worker_timeout_s,
                                                       on_install=layer_worker_installed_, cpus=cpus_)
            obstacle["layer_worker"] = True
            obstacle["checked_stamp"] = None
            state["layer_worker"] = {"mode": args.layer_worker if latency_layer_ is None else "delay",
                                     **({"latency_layer": args.latency_layer} if latency_layer_ is not None else {}),
                                     "k": int(args.layer_worker_k) if latency_layer_ is None else latency_layer_[1],
                                     "latency_added_s": layer_worker_latency_s_,
                                     # (an undeclared latency-test layer keeps the file's: no free_use_age_s key)
                                     "use_age_s": float(layer_config["grid"].get("free_use_age_s",
                                                                                 layer_config["grid"]["free_max_age_s"])),
                                     "timeout_s": float(args.layer_worker_timeout_s),
                                     "cpus_mode": getattr(args, "layer_worker_cpus", "off"),
                                     "process_affinity": sorted(os.sched_getaffinity(0)),
                                     "process_cores": [[list(g), list(s)]
                                                       for g, s in affinity_cores(os.sched_getaffinity(0))]}
        if getattr(args, "start_band_release", "off") == "on":
            # docs/plans/2026-10-24-start-band-release.md: the band is the walk's own inflation at the start (the
            # envelope plus half a sample step); the candidate and teleop permissions copy this config
            pconf_ = obstacle["layer"].permission.config
            band_ = getattr(args, "start_band_m", None)  # D1 of the escape presteer plan: unset as before
            obstacle["layer"].permission.config = replace(
                pconf_, start_band_m=float(band_) if band_ is not None
                else float(pconf_.envelope_offset_m) + float(pconf_.step_m) / 2.0)
        if slam_bundle_ is not None and obstacle["layer"].memory is not None:
            # SLAM localization plan L3: occupancy dated 1 s before the run's first stamp (0), so every live clear
            # may remove it; set into the layer's own memory before any plan (a scratch copy inherits it)
            grid_ = slam_bundle_.grid
            obstacle["layer"].memory.set_slam(grid_.data, tuple(grid_.origin[:2]), grid_.resolution_m, grid_.origin[2],
                                              stamp_s=-1.0, index=-1, after_scan_id=-1, stamp_ns=-1_000_000_000,
                                              map_id=slam_bundle_.map_id)
            obstacle["survey_map_id"] = slam_bundle_.map_id
        state["obstacle_layer"] = {
            "config": str(args.obstacle_layer),
            "act": bool(args.obstacle_act),
            "sensors": [
                {"name": sn.name, "xyz_m": sn.xyz_m, "yaw_rad": sn.yaw_rad, "may_clear": sn.may_clear}
                for sn in obstacle["layer"].sensors
            ],
        }

    # The transport exit prefix (docs/plans/2026-10-22-riibotics-trailer-exit.md D1): its obstacles are the
    # scene's walls the 1.05 m LiDAR plane meets (tall enough to reach the obstacle layer's band), as Isaac
    # draws and collides them; the scene's props stay the planner's keep-out areas.
    transport_exit = None
    if getattr(args, "exit_clearance_m", None) is not None:
        from forklift_core.planning.pallet_mission import ExitPrefix
        from scene_file import exit_walls

        band_bottom_ = float(obstacle["layer"].band_bottom_m)
        exit_walls_ = exit_walls(scene_layout, band_bottom_)
        transport_exit = ExitPrefix(exit_walls_, float(args.exit_clearance_m))
        state["exit_prefix"] = {"clearance_m": transport_exit.clearance_m, "step_m": transport_exit.step_m,
                                "cap_m": transport_exit.cap_m, "band_bottom_m": band_bottom_,
                                "walls": [asdict(r) for r in exit_walls_]}
    if geometry.lidar_keepout_m > 0:
        # P1c (docs/plans/2026-10-23-planner-permission-clearance.md): every transport plan backs a loaded transport that
        # starts inside the grown band out first, building its prefix at that call's clearance (a clearance-0 replan
        # needs a shorter one -- Codex P1c review round 2 P2); the core reads the adopted prefix from the installed
        # path's exit_prefix record (MissionCore.exit_prefix_m), so the permission acts on it.
        from forklift_core.planning.pallet_mission import keepout_exit_prefix

        search_clearance_ = (travel_config if travel_config is not None else planner_config).clearance_m
        auto_ = keepout_exit_prefix(scenario, geometry, search_clearance_)
        if transport_exit is not None and auto_ is not None and transport_exit.clearance_m < auto_.clearance_m:
            # the search would start inside its own band again (trailer, G 0.15 with 0.30: invalid_start)
            raise SystemExit(f"--exit-clearance-m {transport_exit.clearance_m} is below the {auto_.clearance_m:.3f} m "
                             "the --lidar-keepout-m search needs; leave it out (the keepout builds its own prefix)")
        if transport_exit is None and auto_ is not None:
            state["exit_prefix"] = {"source": "lidar_keepout", "lidar_keepout_m": geometry.lidar_keepout_m,
                                    "clearance_m_at_search_clearance": auto_.clearance_m, "step_m": auto_.step_m,
                                    "cap_m": auto_.cap_m, "walls": [asdict(r) for r in auto_.obstacles]}

    grid_planning = bool(args.grid_planning)
    if obstacle is not None and obstacle["layer"].known_enabled and not grid_planning:
        # The recognised pallet reaches the layer through the grid plan's pickup
        # (Codex stage-1 P1-5); without it the permission would lose the pallet.
        raise SystemExit("known_pallets needs --grid-planning")

    # Video overlay record (display only): every path the truck was given, with
    # why, and the obstacle grid's OCCUPIED cells every 0.5 s -- so the video
    # can show the first plan and each replan on the live grid.
    overlay = {"plan_id": None, "plan_history": [], "grid_t": -1e9, "grids": []}

    new_obstacles = None
    # Priority-5 D5 depth pocket check: built at the near capture, fed 10 Hz
    # carriage frames on the approach straight and the insertion.
    pocket = {"check": None, "history": [], "capture": None, "frames_read": 0}
    # Plan D8b: every near-field read and the truth of every tick, for the offline
    # delay and error calibration (tools/d8b_calibration.py).
    recorder = pocket_recorder.PocketFrameRecorder(args.output) if args.record_pocket_frames else None
    dwells = pocket_recorder.DwellSchedule(args.record_dwell_gaps) if args.record_dwell_gaps is not None else None
    safety_stops = (pocket_recorder.SafetyStopSchedule(args.measure_safety_stops_m)
                    if args.measure_safety_stops_m is not None else None)
    # Plan D8 S4a: near-field pocket tracking. The contract with the measured bounds and
    # drive terms is checked before the first tick (check_near_contract); the tracker is
    # built after the near capture's hold.
    near = None
    if args.near_tracking:
        from forklift_core.perception.near_field_bounds import NearFieldBounds

        near_bounds_data = json.loads(args.near_bounds.read_text())
        near_bounds_sha = hashlib.sha256(args.near_bounds.read_bytes()).hexdigest()
        state["near_tracking"] = {
            "bounds": str(args.near_bounds),
            "bounds_sha256": near_bounds_sha,
            "drive_terms": str(args.near_drive_terms),
            "drive_terms_sha256": hashlib.sha256(args.near_drive_terms.read_bytes()).hexdigest(),
            "stop_at": args.near_tracking_stop_at,
            # Plan D8 S4 near field, protection prediction 4판: the rule the 0.6 m correction screens with --
            # always recorded, so the judgement (xii) applies whether or not a prediction record exists.
            "protection_prediction_rules": near_tracking.PREDICT_RULES,
        }
        if args.near_inject is not None or args.near_drop_frames_from_m is not None:
            # Plan D8 S4c-1: what was injected, capture by capture (the judgement's (ix) reads it).
            state["near_tracking"]["injection"] = {
                "kind": args.near_inject,
                "lateral_m": args.near_inject_lateral_m,
                "yaw_rad": args.near_inject_yaw_rad,
                "drop_from_m": args.near_drop_frames_from_m,
                "captures": [],
            }
        near = {
            "bounds": NearFieldBounds.from_dict(near_bounds_data),
            "bounds_data": near_bounds_data,
            "terms": None,
            "tracker": None,
            "start": None,  # the near capture's observation, pose and times, until the hold
            "episode": 0,  # SLAM hold count: the tracker's frame_version
            "history": near_tracking.RearHistory(args.rear_axle_offset_m),
            "commands": near_tracking.CommandWindow(),
            "last_stamp": None,  # the last frame stamp received (tau)
            "stop_state": None,  # near_tracking.StopState once the tracker is built
            "frames": [],
            "ticks": [],
            "events": [],
            # Plan D8 S4b: the correction points and the path revisions they installed.
            "correction": None,
            "corrections": [],
            "path_revision": 0,
            "path_revisions": [],
            "first_target": None,  # the near capture's mission target (its band, B0)
            "retries": 0,  # Plan D8 S4c-2: pickup retries so far (at most one)
            "retry_stand": False,
        }
    wheel_lock = {"q": None, "gains": None, "events": []}
    # Camera-face distance at the approach goal: the stand-off gap ahead of the fork
    # tips, less the camera's distance behind them (0.431 m on the measured chassis).
    dwell_d_end_m = (
        geometry.approach_gap_m + geometry.axle_to_fork_tip_m
        - (float(perception_mount.translation_m[0]) + abs(args.rear_axle_offset_m))
    ) if args.record_pocket_frames else None








    if args.new_obstacles is not None:
        new_module = load_perception_module(
            "run_transport_new_obstacles", Path(__file__).with_name("new_obstacles.py")
        )
        new_obstacles = {"schedule": new_module.Schedule(new_module.load_events(args.new_obstacles)), "rects": {}}
        new_obstacles["band_overlaps"] = []
        state["new_obstacles"] = {
            "rules": str(args.new_obstacles),
            "log": new_obstacles["schedule"].log,
            # The shadow-band memory's scope excludes objects appearing inside
            # the band (D4 delta 2026-10-05): a spawn whose collider meets the
            # band's cells at spawn time is outside the scenario's validity.
            "band_overlaps": new_obstacles["band_overlaps"],
        }
    start_reloc = None  # B-P2b: the start relocalization's record; None: the scene's start, known, as before
    reloc_console = None  # B-P2c: the early console the live runtime adopts; None: the runtime opens its own
    if args.start_relocalize:
        reloc_engine_, reloc_angles_ = reloc_lidar(args, settings, world, robot, obstacle["layer"], initial_base)
        # plan 1.2 step 3 before the console opens (step 4): the height reference at the scene's start, then the
        # placed start's settle (Codex B-P2d round 5 P2)
        scene_start_ = spawn_base_pose(argparse.Namespace(start_pose=None, rear_axle_offset_m=args.rear_axle_offset_m),
                                       scenario)
        reloc_engine_ = reloc_reference_settle(reloc_engine_, scene_start_, spawn_base_pose(args, scenario),
                                               spawn_z_m=float(base_start[2]))
        state["reloc_reference"] = {"scene_start_base": list(scene_start_), "settle_z_m": reloc_engine_.settle_z_m}
        try:  # plan 3's frame check, a record only: a failed read is kept as such and the session goes on
            state["reloc_reference"]["frames"] = sim_start_frames(args, robot, reloc_engine_,
                                                                  spawn_base_pose(args, scenario))
        except Exception as exc:  # noqa: BLE001
            state["reloc_reference"]["frames"] = {"error": f"{type(exc).__name__}: {exc}"}
        reloc_console = open_reloc_console(args, settings, robot, slam_bundle_, lift_index=lift_index, steers=steers,
                                           state=state)
        reloc_drive_ = reloc_body_ = None
        if args.reloc_observe_move > 0.0:  # plan 2026-11-16-reloc-observe-move: a straight wheel command, the body
            reloc_drive_ = reloc_move_drive(robot, wheels, steers, args.drive_geometry, ArticulationAction)
            reloc_body_ = reloc_move_body(geometry.unloaded_footprint, args.rear_axle_offset_m)
        start_reloc = start_relocalization(args, state, reloc_engine_, reloc_angles_, slam_bundle_,
                                           console=reloc_console, sink=pose_box["sink"], drive=reloc_drive_,
                                           body=reloc_body_, steps_per_s=float(settings["physics_hz"]))
        reloc_console.service("setup")
    if known_start_rear(args) is not None:  # the repro batch's H0: a known start at the placed pose (no matching)
        state["start_known"] = {"base": list(spawn_base_pose(args, scenario)), "rear": list(known_start_rear(args))}
    if obstacle is not None:
        import planar_lidar as obstacle_lidar

        # The first obstacle scan, from the start pose, before any plan: the
        # grid the first plan sees (priority-5 L3b). Start = map = odom (B-P2b: the estimate's map).
        prime_base, prime_q = robot.get_world_pose()
        prime_raw = {}
        for sensor in obstacle["layer"].sensors:
            origin, directions = obstacle_lidar.laser_rays_world(
                prime_base, prime_q, obstacle_lidar.LaserMount(sensor.xyz_m, sensor.yaw_rad),
                obstacle["layer"].beam_angles,
            )
            prime_raw[sensor.name] = (
                *obstacle_lidar.cast_scan_flags(
                    origin, directions, obstacle["layer"].range_max_m, own_prefixes=(obstacle_lidar.SELF_PREFIX,)
                ),
                obstacle_module.beam_limits(origin, directions, band_top_m=obstacle["layer"].band_top_m,
                                             band_bottom_m=obstacle["layer"].band_bottom_m),
            )
        # the map start (rear axle): never the placed pose of a relocalization; a known placed start's own rear axle
        start_pose = map_start_rear(scenario, start_reloc, known_start_rear(args))
        obstacle["layer"].add_scans(0.0, prime_raw, odom_rear=start_pose, loaded=False)
        if args.scan_capture_poses is not None:
            run_scan_capture(args, state, settings, world, robot, obstacle["layer"], prime_base)
            return
        obstacle["last_stamp"] = 0.0
        obstacle["applied"] = (0.0, 0.0, 0.0)
        obstacle["replans"] = []
        obstacle["plans"] = []
    # Pickup-zone prior (plan D0): where the unrecognised pallet may stand --
    # the layout's placement distribution (BAY_PICKUP_ZONE) grown by the pallet's
    # half diagonal; never built from scenario.pickup (Codex v4 P3).
    from forklift_core.planning.observation_viewpoints import BAY_PICKUP_ZONE as _ZONE

    if scene_layout is not None:  # a scene file's own zone
        _ZONE = scene_layout.pickup_zone

    from forklift_core.mission.adoption_zone import AdoptionZone

    # Plan 2026-10-28-adoption-zone-check: the same placement range, as a pallet-centre range (never grown)
    adoption_zone_first = AdoptionZone(_ZONE.x_min_m, _ZONE.x_max_m, _ZONE.y_min_m, _ZONE.y_max_m,
                                       "bay" if scene_layout is None else "scene_layout",
                                       # a PickupZone's heading range is centred at 0 (far-target-binding F1)
                                       yaw_half_rad=getattr(_ZONE, "yaw_max_rad", None))
    zone_grow = math.hypot(geometry.pallet_depth_m, geometry.pallet_width_m) / 2
    pickup_zone = Rectangle(
        (_ZONE.x_min_m + _ZONE.x_max_m) / 2,
        (_ZONE.y_min_m + _ZONE.y_max_m) / 2,
        _ZONE.x_max_m - _ZONE.x_min_m + 2 * zone_grow,
        _ZONE.y_max_m - _ZONE.y_min_m + 2 * zone_grow,
        0.0,
    )

    if obstacle is not None and obstacle["layer"].known_enabled:
        # Plan v10 D5: the 1.05 m plane cannot see the pallet; before recognition
        # its possible area is unknown to the permission too (prior, not truth).
        from forklift_core.perception.known_obstacles import KnownRect

        obstacle["layer"].known = [KnownRect(
            (pickup_zone.x_m, pickup_zone.y_m, pickup_zone.length_m, pickup_zone.width_m, pickup_zone.yaw_rad),
            fix_stamp_s=0.0, r_fix_m=0.0, rho_m=0.0, frame_correction=(0.0, 0.0, 0.0), kind="zone")]
        state["known_pallets"] = [{"event": "pickup_zone", "time_s": 0.0}]









    def spawn_box(path_, ox, oy, oyaw, osize) -> None:
        """A new obstacle's collider prim (scenario injection): USD work the drive part asks for."""
        from pxr import Gf as NGf, UsdGeom as NUsdGeom, UsdPhysics as NUsdPhysics

        cube = NUsdGeom.Cube.Define(stage, path_)
        cube.CreateSizeAttr(1.0)
        xf = NUsdGeom.XformCommonAPI(cube)
        xf.SetTranslate(NGf.Vec3d(float(ox), float(oy), float(osize[2]) / 2))
        xf.SetRotate(NGf.Vec3f(0.0, 0.0, float(math.degrees(oyaw))))
        xf.SetScale(NGf.Vec3f(*(float(v) for v in osize)))
        NUsdPhysics.CollisionAPI.Apply(cube.GetPrim())

    def place_chase_camera(chase_camera, chase_eye, chase_target) -> None:
        """The chase view's camera looking from its eye at its target (USD math; a video Sink)."""
        chase_look = Gf.Matrix4d().SetLookAt(
            Gf.Vec3d(*chase_eye),
            Gf.Vec3d(*chase_target),
            Gf.Vec3d(0, 0, 1),
        )
        chase_quat = chase_look.GetInverse().ExtractRotationQuat()
        chase_camera.set_world_pose(
            position=chase_eye,
            orientation=np.array(
                [chase_quat.GetReal(), *chase_quat.GetImaginary()]
            ),
            camera_axes="usd",
        )

    def cast_reference_scan(*a, **k):
        """The delivery reference scan's ray cast (a USD scene query)."""
        import planar_lidar as _planar_lidar

        return _planar_lidar.cast_scan(*a, **k)

    def display_path(stage_, path_, name_, colour_) -> None:
        """A planned path for the eye (plan 2026-11-14-path-display-perception-leak 2): into the video frames
        (overlay), the scene (the diagnostic stage) or both; never seen by a perception camera unless stage."""
        if path_overlay.draws_stage(args.path_display):
            add_path_display(stage_, path_, name_, colour_)
        if path_overlay.draws_overlay(args.path_display):
            path_overlay.add_path(name_, path_.poses, colour_)

    # M-a1 replay plan R2: the Isaac work after this point goes through these adapters (a replay supplies its own).
    isaac = _Cells(
        action=lambda **kw: ArticulationAction(**kw),
        add_path_display=display_path,
        export_scene=lambda: stage.GetRootLayer().Export(str(args.output / "scene.usda")),
        spawn_box=spawn_box,
        remove_prim=lambda path_: stage.RemovePrim(path_),
        slam_link_client=lambda *a, **k: __import__("forklift_core.localization.slam_link",
                                                    fromlist=["SlamLinkClient"]).SlamLinkClient(*a, **k),
        cast_reference_scan=cast_reference_scan,
        place_chase_camera=place_chase_camera,
    )
    from types import SimpleNamespace as _Setup

    if setup_files is not None:  # M-a1 replay plan R3: the setup snapshot a replay builds drive's S from
        from replay_setup import write_setup_snapshot

        state["setup_snapshot"] = write_setup_snapshot(
            dict(locals()), args.output / "boundary",
            # what the setup opened, and the files the arguments name (main() read some before run())
            setup_files.stop() + [str(v_) for v_ in vars(args).values()
                                  if isinstance(v_, (str, Path)) and len(str(v_)) < 4096 and Path(v_).is_file()],
            services=({"Obstacles": obstacle["layer"], "Permission": obstacle["layer"].permission,
                       "Memory": obstacle["layer"].memory} if obstacle is not None else None),
            repo_root=Path(__file__).resolve().parents[2],
            wanted=set(__import__("replay_setup").drive_inputs(drive)))
    return drive(_Setup(**locals()), isaac)


class TickVars:
    """Sim-to-real 4e-1a (docs/design/2026-11-11-p04e1-control-tick.md): the control tick's names the closures defined
    outside the loop read -- ``rear``, ``forward``, ``truth_speed``, ``steering_command``, ``requested_speed``. The loop
    keeps its own names and syncs them here after every assignment (``set_rear`` too); the closures read them here. A
    name not set yet raises NameError, as the bare name did (``grid_kwargs``'s first plans)."""

    def __getattr__(self, name):
        raise NameError(f"name {name!r} is not defined")

    def sync(self, **values) -> None:
        self.__dict__.update(values)


def drive(S, isaac) -> None:
    """The run from its initial plans on (M-a1 replay plan R2): every Isaac object it touches is in ``S``
    (a service, recorded when recording) or behind ``isaac`` (adapters), so a replay can run it on CPU with
    its own. ``S`` holds run()'s names as they were bound when the setup ended; a name the setup left
    unbound stays unbound here, as it was."""
    _bound = S.__dict__
    if "far_runtime" in _bound:
        far_runtime = _bound["far_runtime"]
    if "far_intrinsics" in _bound:
        far_intrinsics = _bound["far_intrinsics"]
    if "frr" in _bound:
        frr = _bound["frr"]
    if "far_live" not in _bound:  # a setup recorded before the live far recognition (2026-10-22)
        _bound["far_live"] = None
    if "far_live" in _bound:
        far_live = _bound["far_live"]
    if "latency_marks_" not in _bound:  # a setup recorded before the latency test (2026-11-11): all of it off
        import latency_injection as latency_module_

        _bound.update(latency_module=latency_module_, latency_slam_spec_=None, latency_layer_=None,
                      latency_marks_=None, latency_slam_queue_=None,
                      latency_box_={"moving": False, "stand_since": None, "last_stamp": None, "stand_ctrl_n": 0,
                                    "stand_ctrl_last": None, "stand_ctrl_gap_max": 0.0})
    if "latency_module" in _bound:
        latency_module = _bound["latency_module"]
    if "latency_slam_spec_" in _bound:
        latency_slam_spec_ = _bound["latency_slam_spec_"]
    if "latency_layer_" in _bound:
        latency_layer_ = _bound["latency_layer_"]
    if "latency_marks_" in _bound:
        latency_marks_ = _bound["latency_marks_"]
    if "latency_slam_queue_" in _bound:
        latency_slam_queue_ = _bound["latency_slam_queue_"]
    if "latency_box_" in _bound:
        latency_box_ = _bound["latency_box_"]
    if "session" not in _bound:  # a setup recorded before sessions (2026-10-22)
        _bound["session"] = _bound["session_handles"] = _bound["session_rest"] = None
    if "session" in _bound:
        session = _bound["session"]
    if "session_handles" in _bound:
        session_handles = _bound["session_handles"]
    if "session_rest" in _bound:
        session_rest = _bound["session_rest"]
    if "ARC_POSES" in _bound:
        ARC_POSES = _bound["ARC_POSES"]
    if "CUSP_STALL" in _bound:
        CUSP_STALL = _bound["CUSP_STALL"]
    if "DetectorParams" in _bound:
        DetectorParams = _bound["DetectorParams"]
    if "Footprint" in _bound:
        Footprint = _bound["Footprint"]
    if "FootprintCollisionChecker" in _bound:
        FootprintCollisionChecker = _bound["FootprintCollisionChecker"]
    if "Image" in _bound:
        Image = _bound["Image"]
    if "PALLET_BOXES" in _bound:
        PALLET_BOXES = _bound["PALLET_BOXES"]
    if "PARTS_OF" in _bound:
        PARTS_OF = _bound["PARTS_OF"]
    if "Pose2D" in _bound:
        Pose2D = _bound["Pose2D"]
    if "RearAxlePathTracker" in _bound:
        RearAxlePathTracker = _bound["RearAxlePathTracker"]
    if "RecordingProxy" in _bound:
        RecordingProxy = _bound["RecordingProxy"]
    if "Rectangle" in _bound:
        Rectangle = _bound["Rectangle"]
    if "SHAPE_MEETS" in _bound:
        SHAPE_MEETS = _bound["SHAPE_MEETS"]
    if "TrackerConfig" in _bound:
        TrackerConfig = _bound["TrackerConfig"]
    if "adapter" in _bound:
        adapter = _bound["adapter"]
    if "args" in _bound:
        args = _bound["args"]
    if "bicycle_rollout" in _bound:
        bicycle_rollout = _bound["bicycle_rollout"]
    if "boundary" in _bound:
        boundary = _bound["boundary"]
    if "camera" in _bound:
        camera = _bound["camera"]
    if "cells" in _bound:
        cells = _bound["cells"]
    if "collision_free_pose" in _bound:
        collision_free_pose = _bound["collision_free_pose"]
    if "cusp_stop_needed" in _bound:
        cusp_stop_needed = _bound["cusp_stop_needed"]
    if "cusp_stop_yaw_rate_radps" in _bound:
        cusp_stop_yaw_rate_radps = _bound["cusp_stop_yaw_rate_radps"]
    if "detect_pockets" in _bound:
        detect_pockets = _bound["detect_pockets"]
    if "detect_pockets_expected" in _bound:
        detect_pockets_expected = _bound["detect_pockets_expected"]
    if "directions" in _bound:
        directions = _bound["directions"]
    if "dwell_d_end_m" in _bound:
        dwell_d_end_m = _bound["dwell_d_end_m"]
    if "dwells" in _bound:
        dwells = _bound["dwells"]
    if "estop" in _bound:
        estop = _bound["estop"]
    if "extra_cameras" in _bound:
        extra_cameras = _bound["extra_cameras"]
    if "factory" in _bound:
        factory = _bound["factory"]
    if "final_straight_prefix" in _bound:
        final_straight_prefix = _bound["final_straight_prefix"]
    if "geometry" in _bound:
        geometry = _bound["geometry"]
    if "grid_planning" in _bound:
        grid_planning = _bound["grid_planning"]
    if "initial_pallet" in _bound:
        initial_pallet = _bound["initial_pallet"]
    if "insertion_geometry" in _bound:
        insertion_geometry = _bound["insertion_geometry"]
    if "inset" in _bound:
        inset = _bound["inset"]
    if "inset_font" in _bound:
        inset_font = _bound["inset_font"]
    if "kds_" in _bound:
        kds_ = _bound["kds_"]
    if "kps_" in _bound:
        kps_ = _bound["kps_"]
    if "lift_index" in _bound:
        lift_index = _bound["lift_index"]
    if "max_cusp_replans" in _bound:
        max_cusp_replans = _bound["max_cusp_replans"]
    if "mission_stages" in _bound:
        mission_stages = _bound["mission_stages"]
    if "ms" in _bound:
        ms = _bound["ms"]
    if "n" in _bound:
        n = _bound["n"]
    if "name" in _bound:
        name = _bound["name"]
    if "near" in _bound:
        near = _bound["near"]
    if "new_obstacles" in _bound:
        new_obstacles = _bound["new_obstacles"]
    if "obstacle" in _bound:
        obstacle = _bound["obstacle"]
    if "layer_clock_box_" in _bound:  # the layer latency budget's clock (2026-11-11); a setup before it has none
        layer_clock_box_ = _bound["layer_clock_box_"]
    if "obstacle_module" in _bound:
        obstacle_module = _bound["obstacle_module"]
    if "origin" in _bound:
        origin = _bound["origin"]
    if "overlay" in _bound:
        overlay = _bound["overlay"]
    if "pallet" in _bound:
        pallet = _bound["pallet"]
    if "path" in _bound:
        path = _bound["path"]
    if "perception_calibration" in _bound:
        perception_calibration = _bound["perception_calibration"]
    if "perception_camera" in _bound:
        perception_camera = _bound["perception_camera"]
    if "perception_capture" in _bound:
        perception_capture = _bound["perception_capture"]
    if "perception_display" in _bound:
        perception_display = _bound["perception_display"]
    if "perception_mount" in _bound:
        perception_mount = _bound["perception_mount"]
    if "pickup_bounds" in _bound:
        pickup_bounds = _bound["pickup_bounds"]
    if "pickup_zone" in _bound:
        pickup_zone = _bound["pickup_zone"]
    if "adoption_zone_first" not in _bound:  # a setup recorded before the adoption zone check (2026-10-28)
        _bound["adoption_zone_first"] = None
    if "adoption_zone_first" in _bound:
        adoption_zone_first = _bound["adoption_zone_first"]
    if "plan_docking_reapproach" in _bound:
        plan_docking_reapproach = _bound["plan_docking_reapproach"]
    if "plan_observation_leg" in _bound:
        plan_observation_leg = _bound["plan_observation_leg"]
    if "plan_return_leg" in _bound:
        plan_return_leg = _bound["plan_return_leg"]
    if "plan_transport" in _bound:
        plan_transport = _bound["plan_transport"]
    if "plan_transport_leg" in _bound:
        plan_transport_leg = _bound["plan_transport_leg"]
    if "planner_config" in _bound:
        planner_config = _bound["planner_config"]
    if "pocket" in _bound:
        pocket = _bound["pocket"]
    if "pocket_camera" in _bound:
        pocket_camera = _bound["pocket_camera"]
    if "q" in _bound:
        q = _bound["q"]
    if "read_fork_blades_m" in _bound:
        read_fork_blades_m = _bound["read_fork_blades_m"]
    if "recorded_function" in _bound:
        recorded_function = _bound["recorded_function"]
    if "recorder" in _bound:
        recorder = _bound["recorder"]
    if "redraw_docking" in _bound:
        redraw_docking = _bound["redraw_docking"]
    if "return_to_pose" in _bound:
        return_to_pose = _bound["return_to_pose"]
    if "robot" in _bound:
        robot = _bound["robot"]
    if "runtime_viewpoints" in _bound:
        runtime_viewpoints = _bound["runtime_viewpoints"]
    if "safety_stops" in _bound:
        safety_stops = _bound["safety_stops"]
    if "scenario" in _bound:
        scenario = _bound["scenario"]
    if "sensor" in _bound:
        sensor = _bound["sensor"]
    if "settings" in _bound:
        settings = _bound["settings"]
    if "site_poses" in _bound:
        site_poses = _bound["site_poses"]
    if "slam_bundle_" in _bound:
        slam_bundle_ = _bound["slam_bundle_"]
    if "stage" in _bound:
        stage = _bound["stage"]
    if "state" in _bound:
        state = _bound["state"]
    if "steers" in _bound:
        steers = _bound["steers"]
    if "straight_from_pose" in _bound:
        straight_from_pose = _bound["straight_from_pose"]
    if "tracker_book" in _bound:
        tracker_book = _bound["tracker_book"]
    if "transport_exit" in _bound:
        transport_exit = _bound["transport_exit"]
    if "start_reloc" not in _bound:  # a setup recorded before the start relocalization (B-P2b, 2026-10-29)
        _bound["start_reloc"] = None
    if "start_reloc" in _bound:
        start_reloc = _bound["start_reloc"]
    if "reloc_console" not in _bound:  # a setup recorded before the early console (B-P2c, 2026-10-29)
        _bound["reloc_console"] = None
    if "reloc_console" in _bound:
        reloc_console = _bound["reloc_console"]
    if "pose_box" not in _bound:  # a setup recorded before the unconfirmed position check (2026-11-04): off
        _bound["pose_box"] = {"rt": None, "sink": None, "end": None}
    if "pose_box" in _bound:
        pose_box = _bound["pose_box"]
    if "travel_config" in _bound:
        travel_config = _bound["travel_config"]
    # the loaded curvature rule's configs: None when off and in a setup recorded before the rule (every call as before)
    if "loaded_planner_config" not in _bound:
        _bound["loaded_planner_config"] = None
    if "loaded_travel_config" not in _bound:
        _bound["loaded_travel_config"] = None
    if "loaded_planner_config" in _bound:
        loaded_planner_config = _bound["loaded_planner_config"]
    if "loaded_travel_config" in _bound:
        loaded_travel_config = _bound["loaded_travel_config"]
    if "truth_destination" in _bound:
        truth_destination = _bound["truth_destination"]
    if "unloaded_shape" in _bound:
        unloaded_shape = _bound["unloaded_shape"]
    if "v" in _bound:
        v = _bound["v"]
    if "wheel_lock" in _bound:
        wheel_lock = _bound["wheel_lock"]
    if "wheels" in _bound:
        wheels = _bound["wheels"]
    if "world" in _bound:
        world = _bound["world"]
    if "x0" in _bound:
        x0 = _bound["x0"]
    if "x1" in _bound:
        x1 = _bound["x1"]
    if "y0" in _bound:
        y0 = _bound["y0"]
    if "y1" in _bound:
        y1 = _bound["y1"]

    def record_video_overlay(t_now: float) -> None:
        from forklift_core.perception.obstacle_grid import OCCUPIED as GRID_OCCUPIED

        current = paths.get(ms.phase)
        if current is not None and id(current) != overlay["plan_id"]:
            overlay["plan_id"] = id(current)
            why = "plan"
            if obstacle.get("backoff", {}).get("phase") == ms.phase:
                why = "backoff"
            elif obstacle.get("replans") and abs(obstacle["replans"][-1]["time_s"] - t_now) < 0.6:
                why = "replan"
            elif obstacle.get("live_plans") and abs(obstacle["live_plans"][-1]["time_s"] - t_now) < 0.6:
                why = "live"
            poses = np.asarray(current.poses, dtype=float)
            step_ = max(1, len(poses) // 400)
            overlay["plan_history"].append(
                {"time_s": float(t_now), "phase": ms.phase, "why": why,
                 "poses": np.round(poses[::step_, :2], 3).tolist() + [np.round(poses[-1, :2], 3).tolist()]}
            )
        snap_ = obstacle["layer"].snapshot
        if snap_ is not None and t_now - overlay["grid_t"] >= 0.5:
            overlay["grid_t"] = t_now
            cells_ = np.argwhere(snap_.state == GRID_OCCUPIED).astype(np.int32)
            overlay["grids"].append((float(t_now), float(snap_.origin_x_m), float(snap_.origin_y_m),
                                     float(snap_.resolution_m), cells_))

    def build_pocket_check(axis_yaw: float, rear_now, base_now, stamp_s=None, rear_at_stamp=None) -> None:
        """The D5 pocket check, at the near (stand-off) capture: the final estimate,
        the approach straight's heading, and that capture as its first frame -- at this
        tick's time and pose, or (real-time plan D8b: the check built after the plan was
        waited for) at the capture's own time and pose."""
        import pocket_check as pocket_module
        from forklift_core.perception.pocket_clearance import DepthCamera

        scene = pocket["capture"]
        require(scene is not None, "pocket_check_without_capture")
        est = state["perception"]["perception_pickup_estimate_m"]
        k = scene.intrinsics
        offset = abs(args.rear_axle_offset_m)
        check = pocket_module.PocketCheck(
            estimate=(float(est["x_m"]), float(est["y_m"]), float(est["yaw_rad"])),
            axis_yaw=axis_yaw,
            pallet_geometry=args.pallet_geometry_loaded,
            blades_rear=tuple(
                (x0 + offset, x1 + offset, y0, y1) for x0, x1, y0, y1 in read_fork_blades_m(args.forklift_urdf)
            ),
            body_front_m=geometry.axle_to_fork_tip_m - geometry.carriage_limit_m,
            body_rear_m=geometry.unloaded_footprint.rear_m,
            body_half_width_m=geometry.unloaded_footprint.half_width_m,
            insertion_depth_m=geometry.axle_to_fork_tip_m + geometry.pallet_depth_m / 2 - geometry.inserted_offset_m,
            # base_link height: a fixed chassis dimension, not a pose estimate.
            base_z_m=float(base_now[2]),
            base_from_optical=(np.asarray(scene.base_from_optical.rotation, dtype=float),
                               np.asarray(scene.base_from_optical.translation_m, dtype=float)),
            rear_axle_offset_m=offset,
            camera=DepthCamera(k.fx, k.fy, k.cx, k.cy, k.width, k.height),
            stopping=obstacle["layer"].permission.config.stopping,
            noise_seed=args.seed,
        )
        now_s = world.current_time - initial_time
        first = check.add_frame(now_s if stamp_s is None else float(stamp_s), scene.depth_m,
                                tuple(float(v) for v in (rear_now if rear_at_stamp is None else rear_at_stamp)))
        # M-a0.5 PocketCheck service: depth frames recorded by hash only.
        pocket["check"] = check if boundary is None else RecordingProxy(
            check, "PocketCheck", boundary, hash_only_requests={"add_frame"})
        state["pocket_check"] = {"built_s": now_s, "axis_yaw_rad": axis_yaw, "first_frame": first}
        require(check.valid, f"pocket_check_refused:{check.invalid_reason}")
        obstacle["layer"].exempt = check.region_control()
        obstacle["layer"].depth_support = check.depth_free_cells

    def record_pocket_read(raw) -> None:
        """Plan D8b: one near-field read for the recorder -- its time, fabric frame and the
        control pose of the loop tick it was read after, kept whether or not depth came
        back (no_depth) or normalises (bad_depth)."""
        frame = pocket_camera.get_current_frame()
        rendered = frame.get("rendering_time") if isinstance(frame, dict) else None
        try:
            stamp_r = float(rendered) - initial_time if rendered is not None else None
        except (TypeError, ValueError):
            stamp_r = None
        depth_r, error_r = None, None
        if raw is not None:
            try:
                k_r = pocket["capture"].intrinsics
                depth_r, _ = adapter.normalize_depth(np.asarray(raw).reshape(k_r.height, k_r.width))
            except (ValueError, TypeError) as exc:
                error_r = repr(exc)
        control_ = pocket.get("control_stamped")
        row = recorder.record_read(
            read_s=world.current_time - initial_time,
            stamp_s=stamp_r if stamp_r is not None and math.isfinite(stamp_r) else None,
            rendering_frame=frame.get("rendering_frame") if isinstance(frame, dict) else None,
            depth_m=depth_r, lift_m=float(robot.get_joint_positions()[lift_index[0]]),
            control_rear=None if control_ is None else control_[1],
            control_stamp_s=None if control_ is None else control_[0],
            odom_speed_mps=slam["odom_speed"] if slam is not None else None,
            odom_yaw_rate_rps=slam.get("odom_yaw_rate") if slam is not None else None,
            no_depth=raw is None, error=error_r,
        )
        if row["result"] == "bad_depth":
            state.setdefault("pocket_recording_errors", []).append(error_r)

    def check_near_contract() -> None:
        """Plan D8 S4a 적용 계약, before the first tick: the bounds file's condition (camera,
        mount with 1 mm, cadence, assets, SLAM noise seed), the drive terms tied to that
        bounds file, the approach cruise within the measured one, and the measurement
        runs' arguments, settings (drive, followers via their settings and profile,
        planners, LiDAR, chassis), detector and input files by content (Codex S4a-1
        review P1). Any difference refuses the start: near_field_contract."""
        from forklift_core.perception.pocket_detector import DetectorParams

        observed_ = {
            "video": args.video,
            "fps": args.fps,
            "mount": state.get("perception_mount"),
            "camera": state.get("pocket_camera"),
            "pallet_geometry": str(args.pallet_geometry),
            "forklift_urdf": str(args.forklift_urdf),
            "rear_axle_offset_m": args.rear_axle_offset_m,
            "slam_feedback": args.slam_feedback is not None,
            "seed": args.seed,
            "slam_noise_seed": args.slam_noise_seed,
            **{
                key_: hashlib.sha256(path_.read_bytes()).hexdigest()
                for key_, path_ in (
                    ("pallet_geometry_sha256", args.pallet_geometry),
                    ("forklift_urdf_sha256", args.forklift_urdf),
                    ("pallet_urdf_sha256", args.pallet_urdf),
                )
            },
        }
        problems_ = near_tracking.contract_problems(near["bounds_data"]["condition"], observed_)
        if args.pocket_check:
            # Plan D8 S4b: the pocket check copies the estimate, axis and certified volume when
            # it is built and would not follow a correction's paths -- until D5 v11.
            problems_.append("pocket_check: D5 with near tracking waits for D5 v11")
        if args.near_inject is not None and obstacle is not None and obstacle["layer"].known_enabled:
            # Plan D8 S4c-1: the known pallet's r_fix (10 mm) does not cover a 20-60 mm bias.
            problems_.append("near_inject: the known pallet would carry the injected bias")
        try:
            near["terms"] = near_tracking.DriveTerms.from_dict(
                json.loads(args.near_drive_terms.read_text()),
                state["near_tracking"]["bounds_sha256"],
                near["bounds_data"]["latency"],
            )
        except (ValueError, KeyError, TypeError) as exc:
            problems_.append(f"drive terms: {exc}")
        if near["terms"] is not None:
            if args.approach_straight_speed_mps > near["terms"].cruise_mps + 1e-12:
                problems_.append(
                    f"the approach straight speed {args.approach_straight_speed_mps} is above the "
                    f"measured cruise {near['terms'].cruise_mps}"
                )
            run_ = json.loads(record_json({
                "arguments": state["arguments"],
                **{name_: state.get(name_) for name_ in near_tracking.CONDITION_FIELDS},
                "slam_map": state.get("slam_map"),  # slam_mode / map_id, not the bundle's path (plan L7)
            }))
            run_["detector_params"] = json.loads(record_json(asdict(DetectorParams.derived_for(args.pallet_prior_loaded))))
            # the far recognition's fixed files from this checkout, where far_recognition_runtime reads them
            observed_condition = near_tracking.run_condition(run_, Path.cwd(),
                                                             far_root=Path(__file__).resolve().parents[2])
            problems_ += near_tracking.condition_problems(
                near["terms"].condition, observed_condition, skip=("tracker_configs",)
            )
        state["near_tracking"]["contract_problems"] = problems_
        require(not problems_, "near_field_contract:" + "; ".join(problems_))

    def near_tracker_config():
        """Plan D8 S4a ① service side (M-a1 slice 6e): the D8c 3판 tracker's NearFieldConfig from the
        chassis and pallet geometry (the URDF read here) and the ⑥ detectors (front: near-field
        derived_for, roof: track_roof). The core's build_near_tracker checks and installs it."""
        from insertion_geometry import tracking_frame

        from forklift_core.perception.near_field_tracking import NearFieldConfig
        from forklift_core.perception.pocket_detector import (
            DetectorParams,
            detect_pockets,
        )
        from forklift_core.perception.roof_tracking import track_roof

        pallet_geo = args.pallet_geometry_loaded
        frame_geo = tracking_frame(args.forklift_urdf, pallet_geo)  # as ⑥ (tools/d8c_replay.py)
        prior_ = args.pallet_prior_loaded
        front_params = DetectorParams.derived_for(prior_, range_min_m=0.1)
        config = NearFieldConfig(
            handoff_start_front_x_m=frame_geo.fork_tip_x_m + 0.6 - 0.03,
            camera_xy_m=tuple(float(v) for v in np.asarray(perception_mount.translation_m)[:2]),
            rear_axle_x_m=-abs(args.rear_axle_offset_m),
            opening_width_m=pallet_geo.opening_width_m,
            pocket_spacing_m=2 * pallet_geo.opening_centre_offset_m,
        )

        def front_fn(scene_):
            return detect_pockets(scene_, prior_, front_params).observation

        def roof_fn(scene_, xy_, yaw_):
            observation_ = track_roof(scene_, pallet_geo, (xy_[0], xy_[1], pallet_geo.opening_centre_height_m),
                                      yaw_).observation
            if args.near_inject_roof_off:
                # plan 2026-10-28-near-front-range 3.4: the handoff never comes (a test injection)
                return replace(observation_, status="no_pallet", left=None, right=None, insertion_yaw_rad=None,
                               position_sigma_m=None, yaw_sigma_rad=None, reason='injected_roof_off')
            return observation_

        return SimpleNamespace(config=config, frame_geo=frame_geo, front_fn=front_fn, roof_fn=roof_fn)

    def near_tracker_create(service_, start_, episode_):
        """The NearFieldTracker service from the near capture (M-a1 slice 6e); under M-a0.5 recording, the
        NearTracking proxy (frames recorded by hash only)."""
        from forklift_core.perception.near_field_tracking import NearFieldTracker

        tracker_ = NearFieldTracker(
            service_.config, near["bounds"], start_["observation"], start_["pose"], start_["aligned_s"],
            front_fn=service_.front_fn, roof_fn=service_.roof_fn, frame_version=episode_,
        )
        if boundary is not None:
            tracker_ = RecordingProxy(tracker_, "NearTracking", boundary, hash_only_requests={"on_frame"})
        return tracker_

    def near_fork_geometry():
        """The fork blades and the carriage front corners, read from the URDF (M-a1 slice 6e)."""
        from insertion_geometry import read_carriage_front_corners_m

        return read_fork_blades_m(args.forklift_urdf), read_carriage_front_corners_m(args.forklift_urdf)

    def feed_near_frame(raw) -> str | None:
        """Plan D8 S4a ③: one carriage frame to the tracker -- the raw frame D5 reads,
        1 mm, placed at the control base of stamp - L in this hold, delivered at the read
        time. A frame whose depth does not normalise ("bad_depth", also withheld from
        D5), without a time, from the future, not newer than the last one, or not
        covered by the history is recorded and left out."""
        from forklift_core.perception.scene_dataset import SceneInput
        from live_records import NEAR_FRAMES_KEPT, keep_near_frame  # a sibling; plan D8: a live mission's bound

        tracker_ = near["tracker"]
        now_s = world.current_time - initial_time
        row = {"read_s": now_s, "episode": near["episode"]}  # Plan D8 S4c-2: the hold it was read in
        if near.get("drop_latch") is not None:
            # Plan D8 S4c-1: an injected loss -- the frame is recorded (the recorder kept the raw
            # read) but never reaches the tracker, and tau's reference stays the last received.
            row.update(skipped="dropped", latch_s=near["drop_latch"]["time_s"])
            keep_near_frame(near, row, NEAR_FRAMES_KEPT if getattr(args, "live", False) else None)
            return "dropped"
        k_ = pocket["capture"].intrinsics
        try:
            depth_, _ = adapter.normalize_depth(np.asarray(raw).reshape(k_.height, k_.width))
        except (ValueError, TypeError) as exc:
            # Left out as a frame without a result: tau moves on and the budget or the
            # loss stops the truck; checked first, whatever its time, so the caller
            # never hands it to D5 (Codex S4a-1 reviews P2).
            row.update(skipped="bad_depth", error=repr(exc))
            keep_near_frame(near, row, NEAR_FRAMES_KEPT if getattr(args, "live", False) else None)
            return "bad_depth"
        frame = pocket_camera.get_current_frame()
        rendered = frame.get("rendering_time") if isinstance(frame, dict) else None
        try:
            stamp = float(rendered) - initial_time if rendered is not None else None
        except (TypeError, ValueError):
            stamp = None
        if stamp is None or not math.isfinite(stamp):
            row["skipped"] = "no_time"
        elif stamp > now_s + 1e-6:
            row["skipped"] = "future"
        elif near["last_fed_stamp"] is not None and stamp <= near["last_fed_stamp"]:
            row["skipped"] = "not_new"
        if "skipped" in row:
            keep_near_frame(near, row, NEAR_FRAMES_KEPT if getattr(args, "live", False) else None)
            return
        aligned = stamp - near["bounds"].align_latency_s
        pose = near["history"].base_at(aligned, near["episode"])
        row.update(stamp_s=stamp, aligned_s=aligned)
        if pose is None:
            row["skipped"] = "uncovered"
            keep_near_frame(near, row, NEAR_FRAMES_KEPT if getattr(args, "live", False) else None)
            return None
        lift_ = float(plant.sample().lift_m)  # P0-4 4b: the plant's measurement (one joint read, as before)
        scene_ = SceneInput(
            rgb=np.zeros((k_.height, k_.width, 3), dtype=np.uint8),
            depth_m=near_tracking.quantize_depth_mm(depth_),
            intrinsics=k_,
            base_from_optical=replace(
                perception_mount,
                translation_m=np.asarray(perception_mount.translation_m, dtype=float) + np.array([0.0, 0.0, lift_]),
            ),
            stamp_ns=int(round(stamp * 1e9)),
            clock_domain="ros_sim",
            source_provenance="synthetic",
        )
        result_ = tracker_.on_frame(scene_, stamp, pose, now_s, near["episode"])
        near["last_fed_stamp"] = near["last_stamp"] = stamp
        latest_ = tracker_.latest
        row.update(
            pose=list(pose), pose_rows=near["history"].bracket_times(aligned, near["episode"]), lift_m=lift_,
            **asdict(result_), latest_source=latest_.source, latest_stamp_s=latest_.stamp_s,
            latest_aligned_s=latest_.aligned_s, latest_pose=list(latest_.pose),
            latest_held={k: list(v) if isinstance(v, tuple) else v for k, v in latest_.held.items()},
            latest_widths_m=[latest_.observation.left.width_m, latest_.observation.right.width_m],
            latest_bound=dict(latest_.bound), latest_frame_version=latest_.frame_version,
        )
        keep_near_frame(near, row, NEAR_FRAMES_KEPT if getattr(args, "live", False) else None)
        if result_.mismatch and not near.get("mismatch"):
            near["mismatch"] = True  # terminal in S4a (no retry before S4c)
            near["events"].append({"time_s": now_s, "event": "mismatch", "stamp_s": stamp})
        if result_.unbounded and not near.get("unbounded"):
            near["unbounded"] = True
            near["events"].append({"time_s": now_s, "event": "unbounded", "stamp_s": stamp})
        if getattr(result_, "handoff_missed", False) and not near.get("handoff_missed"):
            # plan 2026-10-28-near-front-range R2: terminal, no retry
            near["handoff_missed"] = True
            near["events"].append({"time_s": now_s, "event": "handoff_missed", "stamp_s": stamp})

    def read_pocket_frame() -> None:
        """One 10 Hz carriage depth frame for the pocket check, placed at the
        control pose of its rendering time (frames lag the step)."""
        check = pocket["check"]
        if new_obstacles is not None and "pocket_camera" in new_obstacles["schedule"].silenced:
            # N13: the depth camera falls silent; the check's 0.2 s freshness
            # runs out on its own (plan D6).
            pocket["silenced_frames"] = pocket.get("silenced_frames", 0) + 1
            return
        frame_sync.sync(pocket_camera, world.render, world.current_time)  # deterministic run only (D1)
        raw = pocket_camera.get_depth()
        if recorder is not None:
            # Plan D8b: every read, labelled, before anything below can drop it; its
            # own processing, so the D5 path below keeps its order (Codex D8b impl P2).
            record_pocket_read(raw)
        if raw is None:
            return
        if near is not None and near["tracker"] is not None:
            # Plan D8 S4a: the same raw frame, before D5 reads it; a frame that does not
            # normalise is not given to D5 either -- its freshness runs out and it stops
            # the truck (Codex S4a-1 2nd review P2).
            if feed_near_frame(raw) == "bad_depth":
                return
        if check is None:
            pocket["frames_read"] += 1
            return
        frame = pocket_camera.get_current_frame()
        rendered = frame.get("rendering_time") if isinstance(frame, dict) else None
        if not rendered or not math.isfinite(float(rendered)):
            pocket["frames_without_time"] = pocket.get("frames_without_time", 0) + 1
            return  # no acquisition time: never a certification (Codex L3c P1)
        stamp = float(rendered) - initial_time
        if stamp > world.current_time - initial_time + 1e-6 or stamp <= check.last_new_s:
            pocket["frames_bad_time"] = pocket.get("frames_bad_time", 0) + 1
            return
        history = pocket["history"]
        times = np.array([h[0] for h in history])
        k = int(np.clip(np.searchsorted(times, stamp), 1, len(history) - 1)) if len(history) > 1 else 0
        if len(history) > 1:
            (t0, p0), (t1, p1) = history[k - 1], history[k]
            a = float(np.clip((stamp - t0) / (t1 - t0), 0.0, 1.0)) if t1 > t0 else 1.0
            rear_at = tuple(p0[i] + a * (p1[i] - p0[i]) for i in range(3))
        else:
            rear_at = history[-1][1]
        k_ = pocket["capture"].intrinsics
        depth, _ = adapter.normalize_depth(np.asarray(raw).reshape(k_.height, k_.width))
        # The frame's pose uncertainty grows with the speed the truck moves at
        # (pixel lag, L3c v7): the odometry speed, never the truth -- not the
        # command, which stays up while the permission holds the truck (L3c v11:
        # a standing truck kept eroding the strip against the face).
        speed_now = abs(slam["odom_speed"]) if slam is not None else abs(tick_vars.requested_speed)
        yaw_rate_now = abs(slam.get("odom_yaw_rate", 0.0)) if slam is not None else 0.0
        record = check.add_frame(stamp, depth, rear_at, speed_mps=speed_now, yaw_rate_rps=yaw_rate_now,
                                 lift_m=float(plant.sample().lift_m))  # 4b
        if pocket.get("await_still_frame") and record.get("new") and speed_now < 0.01 and yaw_rate_now < 0.01:
            pocket["await_still_frame"] = False
            pocket["still_frame_s"] = stamp
            # Diagnostics: the standing frames as the check saw them.
            k_still = pocket.setdefault("still_frames", 0) + 1
            pocket["still_frames"] = k_still
            np.savez_compressed(
                args.output / f"pocket_still_{k_still}.npz",
                depth=np.asarray(depth, dtype=np.float32), raw=np.asarray(raw, dtype=np.float32), stamp=stamp,
                rear=np.asarray(rear_at, dtype=float), estimate=np.asarray(check.estimate, dtype=float),
                axis_yaw=check.axis_yaw,
            )
        pocket["frames_read"] += 1

    def grid_world(sc):
        """The scenario a grid plan sees: no ground-truth props (plan audit table)."""
        return replace(sc, props=()) if grid_planning else sc

    def docking_band(occupancy, target):
        """The perceived pallet's band a docking plan clears from the grid (plan D5): the
        estimate grown by 0.425 m along the insertion axis and 0.20 m across."""
        band_along = 0.025 + 0.40
        band_across = 0.20
        res_g = occupancy.resolution_m
        nx_g, ny_g = occupancy.occupied.shape
        gi, gj = np.meshgrid(np.arange(nx_g), np.arange(ny_g), indexing="ij")
        dx = occupancy.origin_x_m + (gi + 0.5) * res_g - target.x_m
        dy = occupancy.origin_y_m + (gj + 0.5) * res_g - target.y_m
        ct, st_ = math.cos(target.yaw_rad), math.sin(target.yaw_rad)
        return (np.abs(dx * ct + dy * st_) <= geometry.pallet_depth_m / 2 + band_along) & (
            np.abs(-dx * st_ + dy * ct) <= geometry.pallet_width_m / 2 + band_across
        )

    def grid_kwargs(kind=None, target=None, own=None, applied=None, band_pose=None, label=None, scratch=None,
                    loaded_as=None) -> dict:
        """occupancy (and the pallet obstacle the plan may know) for a grid plan. band_pose (default
        the truck's rear) is where the return's delivered-pallet band is cleared around; label
        names the call in the plans record (obstacle recovery v4: the escape's grids).
        scratch (persistent console plan D4b): {"use_slam": bool, "release_at": (t, pose) or None} -- the
        grid a plan would get, built the same way on a copy of the obstacle layer (its memory's scans,
        clears and SLAM map taken there), neither cached nor recorded; with release_at, after the end
        release's own re-projection on that copy first (the core's _reproject: refresh at t with this
        correction and the next version -- Codex D4b impl round 2 P2-1). The shared layer is left as it was."""
        if not grid_planning:
            if getattr(args, "layout", "bay") != "scene":
                return {}
            # --layout scene plans on its layout (the prior map) but, as a grid plan does, never on the pickup
            # pallet's true pose: the pickup zone before recognition, the perceived pallet after (Codex 2026-10-20 P2).
            if kind == "observe":
                known = obstacle.get("pickup_estimate")
                return {"pickup_obstacle": pickup_zone if known is None else Rectangle(
                    known.x_m, known.y_m, geometry.pallet_depth_m, geometry.pallet_width_m, known.yaw_rad)}
            if kind == "mission" and target is not None:
                obstacle["pickup_estimate"] = target
                return {"pickup_obstacle": Rectangle(
                    target.x_m, target.y_m, geometry.pallet_depth_m, geometry.pallet_width_m, target.yaw_rad)}
            return {}
        if scratch is not None and not scratch.get("_inner"):
            import copy as _copy

            layer_shared_, version_ = obstacle["layer"], obstacle["version"]
            obstacle["layer"] = _copy.deepcopy(layer_shared_)
            try:
                if scratch.get("release_at") is not None:
                    at_t_, at_pose_ = scratch["release_at"]
                    obstacle["version"] = version_ + 1
                    at_pose_ = tuple(float(v) for v in at_pose_)
                    obstacle["layer"].refresh(float(at_t_), tuple(float(v) for v in applied), obstacle["version"],
                                              current_pose=at_pose_, path_ahead=np.array([at_pose_]), loaded=False,
                                              direction=0)
                return grid_kwargs(kind, target, own, applied, band_pose, label, scratch={**scratch, "_inner": True},
                                   loaded_as=loaded_as)
            finally:
                obstacle["layer"], obstacle["version"] = layer_shared_, version_
        try:  # the first plans run before the SLAM link exists
            slam_ref = slam
        except NameError:
            slam_ref = None
        stamp = obstacle.get("last_stamp", 0.0)
        layer_ = obstacle["layer"]
        # The correction the obstacle grid is projected with -- the one the
        # permission's grid shares -- unless the caller passes another: a
        # release plans with the released correction before the obstacle block
        # re-projects (Codex review P1). The tracker's own value moves between
        # scans; planning on it shifted the grid from the permission's and
        # flipped seed 1's insertion (l5_exp_A/B, 2026-10-06).
        applied_ = tuple(float(v) for v in applied) if applied is not None else (
            obstacle["applied"] or (0.0, 0.0, 0.0))
        try:
            own_ = own if own is not None else tick_vars.rear
            # Several poses (obstacle recovery v4: an escape's end region) keep only the cells under all.
            own_now_ = (tuple(tuple(float(v) for v in p_) for p_ in own_) if np.ndim(own_) == 2
                        else tuple(float(v) for v in own_))
            # loaded_as (plan D5 6c): a loaded submit's preparation runs between missions; the carried pallet is the
            # truck's own whatever phase the last mission left
            loaded_now_ = bool(loaded) if loaded_as is None else bool(loaded_as)
        except NameError:  # the first plans, before the drive loop: nothing remembered under the truck
            own_now_, loaded_now_ = None, False
        mode_ = slam_ref["tracker"].mode if slam_ref is not None else None
        key_ = (stamp, obstacle["version"], applied_, mode_, loaded_now_,
                None if own_now_ is None else tuple(round(v, 4) for v in np.ravel(own_now_)))
        cache_ = obstacle.get("plan_cache") if scratch is None else None
        if cache_ is not None and cache_[0] == key_:
            # One bundle per planning instant and state: retries and fallbacks
            # see the same map and memory (Codex design review P1).
            occupancy, bundle = cache_[1], cache_[2]
        else:
            use_slam = False
            map_note = None
            if layer_.memory is not None and obstacle.get("survey_map_id") is not None:
                # SLAM localization plan L3: the survey grid, set into the layer's memory when it was made, is the
                # only static SLAM layer; the bridge's latest_map.npz is not read.
                use_slam = mode_ != "holding" if scratch is None else bool(scratch["use_slam"])
            elif layer_.memory is not None and args.slam_map_dir is not None and getattr(args, "deterministic", False):
                # Deterministic-run plan D4: slam_toolbox has no barrier between a scan and its map, so a
                # deterministic run plans without the SLAM static layer (the pose corrections stay).
                map_note = {"slam_static_layer": "off_deterministic"}
            elif layer_.memory is not None and args.slam_map_dir is not None and not getattr(args, "deterministic", False):
                latest = args.slam_map_dir / "latest_map.npz"
                if latest.exists():
                    # One open file: its fstat and its contents go together (the
                    # bridge may swap the path between -- Codex review P2).
                    with open(latest, "rb") as fh_, np.load(fh_) as m_:
                        index_ = int(m_["index"])
                        after_ = int(m_["after_scan_id"])
                        map_stamp_ = int(m_["stamp_ns"]) / 1e9
                        # the last scan the bridge answered (an asynchronous link counts its own, real-time plan D9a)
                        replied_ = ((slam_ref["async_link"].last_reply_id if slam_ref.get("async_link") is not None
                                     else slam_ref["scan_id"] - 1) if slam_ref is not None else None)
                        loaded_index_ = (layer_.memory.slam_info or {}).get("index", -1)
                        why_not_ = None
                        if os.fstat(fh_.fileno()).st_mtime < obstacle["run_wall_start"]:
                            why_not_ = "file_before_run"  # another run's file (Codex review P2)
                        elif replied_ is not None and after_ > replied_:
                            why_not_ = "unsent_scans"
                        elif map_stamp_ > stamp + 1e-6:
                            why_not_ = "stamp_ahead"
                        elif index_ < loaded_index_:
                            why_not_ = "older_than_loaded"
                        if why_not_ is not None:
                            # Never used; recorded.
                            map_note = {"rejected_index": index_, "why": why_not_, "after_scan_id": after_,
                                        "map_stamp_s": map_stamp_, "replied": replied_}
                        elif index_ != loaded_index_:
                            # Dated by the map's own stamp, never by when this
                            # plan read it (Codex review P1).
                            layer_.memory.set_slam(
                                m_["data"], tuple(m_["origin"][:2]), float(m_["resolution_m"]),
                                float(m_["origin"][2]), stamp_s=map_stamp_, index=index_,
                                after_scan_id=after_, stamp_ns=int(m_["stamp_ns"]),
                            )
                # The map is in SLAM's frame: only while control applies SLAM's
                # correction (not holding) do the two frames agree.
                use_slam = mode_ != "holding" if scratch is None else bool(scratch["use_slam"])
            diag_layers_ = (scratch.get("layers") if scratch is not None
                            else {} if getattr(args, "pose_diag_capture", False) else None)
            if diag_layers_ is not None:
                # --pose-diag-capture (item 3b-c): the same grid by planner_grid's steps with its layers apart -- on
                # the scratch copy, or for a real plan in the very build its occupancy comes from (kept beside the
                # cache: a submit's grid and its layers are one build, Codex review P2)
                layers_ = layer_.planner_layers(stamp, applied_, obstacle["version"], use_slam=use_slam,
                                                own_pose=own_now_, loaded=loaded_now_)
                occupancy = layers_["occupancy"]
                diag_layers_.update(layers_, grid_applied=list(applied_), grid_stamp_s=float(stamp),
                                    tracker_mode=mode_, loaded=loaded_now_,
                                    own_pose=None if own_now_ is None else np.asarray(own_now_).tolist())
                if scratch is None:
                    obstacle["plan_layers"] = (occupancy, diag_layers_)
            else:
                occupancy = layer_.planner_grid(stamp, applied_, obstacle["version"], use_slam=use_slam,
                                                own_pose=own_now_, loaded=loaded_now_)
            bundle = {
                "memory": layer_.memory is not None,
                "memory_revision": layer_.memory.revision if layer_.memory is not None else None,
                "slam_used": use_slam and layer_.memory is not None and layer_.memory.slam is not None,
                "slam_map": (layer_.memory.slam_info if layer_.memory is not None else None),
                "slam_map_note": map_note,
                "last_replied_scan_id": ((slam_ref["async_link"].last_reply_id if slam_ref.get("async_link") is not None
                                          else slam_ref["scan_id"] - 1) if slam_ref is not None else None),
                "applied": list(applied_),
                "mode": mode_,
            }
            if scratch is None:
                obstacle["plan_cache"] = (key_, occupancy, bundle)
        if scratch is None:
            obstacle["plans"].append({"kind": label or kind, "stamp_s": stamp,
                                      "occupied_cells": int(occupancy.occupied.sum()), **bundle})
        out = {"occupancy": occupancy}
        if obstacle.get("deadline") is not None and kind in ("observe", None, "mission", "return"):
            out["deadline"] = obstacle["deadline"]
        if kind == "return" and target is not None:
            # After the drop (plan D5): the delivered pallet is an outside
            # obstacle by its docked rectangle, which the return plan carries;
            # its grid swelling around the forks just withdrawn from it is
            # cleared for the plan (L3c v15: invalid_start 0.19 m from its face).
            # The permission still checks the full grid every tick.
            res_r = occupancy.resolution_m
            nx_r, ny_r = occupancy.occupied.shape
            gi_r, gj_r = np.meshgrid(np.arange(nx_r), np.arange(ny_r), indexing="ij")
            dx_r = occupancy.origin_x_m + (gi_r + 0.5) * res_r - target.x_m
            dy_r = occupancy.origin_y_m + (gj_r + 0.5) * res_r - target.y_m
            c_r, s_r = math.cos(target.yaw_rad), math.sin(target.yaw_rad)
            band_r = (np.abs(dx_r * c_r + dy_r * s_r) <= geometry.pallet_depth_m / 2 + 0.425) & (
                np.abs(-dx_r * s_r + dy_r * c_r) <= geometry.pallet_width_m / 2 + 0.20
            )
            from forklift_core.planning.grid_collision import OccupancyGrid as _OccR

            # Only where the truck stands now (its hull grown by the planning
            # clearance): clearing the whole band let the plan run through the
            # swelling the permission still sees, and every replan was blocked
            # again (L3c v18 seed 1: 3 replans in 30 s on the return).
            fp_r = geometry.unloaded_footprint
            grow_r = planner_config.clearance_m + res_r
            band_poses_ = tick_vars.rear if band_pose is None else band_pose
            band_poses_ = [band_poses_] if np.ndim(band_poses_) == 1 else list(band_poses_)
            under_r = np.ones_like(band_r)
            for bp_ in band_poses_:  # several poses (an escape's end region): cleared only under all
                sx, sy, syaw = (float(v) for v in bp_)
                dxs = occupancy.origin_x_m + (gi_r + 0.5) * res_r - sx
                dys = occupancy.origin_y_m + (gj_r + 0.5) * res_r - sy
                cs, ss = math.cos(syaw), math.sin(syaw)
                us, vs = dxs * cs + dys * ss, -dxs * ss + dys * cs
                under_r &= ((us <= fp_r.front_m + grow_r) & (us >= -fp_r.rear_m - grow_r)
                            & (np.abs(vs) <= fp_r.half_width_m + grow_r))
            out["occupancy"] = _OccR(occupancy.origin_x_m, occupancy.origin_y_m, res_r,
                                     occupancy.occupied & ~(band_r & under_r), version=occupancy.version)
            return out
        if kind == "observe":
            # Before recognition the pallet is somewhere in the pickup zone; once
            # it has been recognised (the near-capture leg is still 'observe'),
            # it is where perception put it.
            known = obstacle.get("pickup_estimate")
            out["pickup_obstacle"] = pickup_zone if known is None else Rectangle(
                known.x_m, known.y_m, geometry.pallet_depth_m, geometry.pallet_width_m, known.yaw_rad
            )
        elif kind == "mission" and target is not None:
            obstacle["pickup_estimate"] = target
            out["pickup_obstacle"] = Rectangle(
                target.x_m, target.y_m, geometry.pallet_depth_m, geometry.pallet_width_m, target.yaw_rad
            )
            # The docking straights see the grid with the perceived pallet's band
            # cleared (plan D5): the estimate grown by the bias bound and the
            # grid's error radius along the insertion axis, by the radius across.
            # Along the insertion axis: the bias bound plus the largest swelling
            # a pallet face can get in the grid (about 0.33 m for a 1 s mark at
            # ~3.5 m; 0.19 m at the 0.3 s memory). Across: the pallet sides plus
            # their swelling -- the truck's body (half width 0.36 m) stays inside
            # the pallet width (0.40 m), so what the band hides there is only the
            # planning clearance, not room an outside object could occupy. The
            # body stays outside the band at the approach end (0.5 m from the
            # face); what lies in front of the face is for the pocket depth check
            # (plan D5, L3c). Until then the band is wider than the plan's
            # fork-only band.
            res_g = occupancy.resolution_m
            band = docking_band(occupancy, target)
            from forklift_core.planning.grid_collision import OccupancyGrid as _Occ, SplitOccupancy

            # Plan D5 with the body delta (user approval 2026-10-05): the whole
            # truck sees the perceived pallet's band cleared on the docking
            # straights. The carriage must come within 46 mm of the face, inside
            # the face's grid swelling, and the insert straight is checked with
            # the planning clearance; at run time the depth pocket check stands in
            # for the grid there (its volume stops the body at the face). Transport
            # and return are replanned on the live grid when they start, so no
            # band-cleared map reaches an executed travel leg.
            cleared = _Occ(occupancy.origin_x_m, occupancy.origin_y_m, res_g, occupancy.occupied & ~band,
                           version=occupancy.version)
            out["docking_occupancy"] = SplitOccupancy(
                cleared,
                cleared,
                geometry.axle_to_fork_tip_m - geometry.carriage_limit_m,
            )
            obstacle["plans"][-1]["docking_band_cells"] = int((occupancy.occupied & band).sum())
            np.savez_compressed(
                args.output / f"grid_mission_plan_{len(obstacle['plans'])}.npz",
                occupied=occupancy.occupied, docking=out["docking_occupancy"].forks.occupied,
                origin=[occupancy.origin_x_m, occupancy.origin_y_m], res=res_g,
                target=[target.x_m, target.y_m, target.yaw_rad],
            )
        return out

    if boundary is not None:
        from forklift_core.mission.boundary_record import DictWatch as _GridWatch

        # The planning grid preparation (it reads the asynchronously replaced SLAM map file) is part of the
        # Planner port; what it installs in the core (pickup_estimate, the plan record) is recorded beside it.
        grid_kwargs = recorded_function(
            grid_kwargs, "Planner", "grid_kwargs", boundary,
            watch=_GridWatch(boundary.recorder, {"obstacle": obstacle}, keys={"obstacle": ["pickup_estimate", "plans"]},
                             append_only={"plans"}),
        )

    def correction_grid(first_target, target, rear_now) -> dict:
        """Plan D8 S4b ③: the grid a correction point's docking straights are checked on --
        the live grid, and for the docking straights that grid with only the band of the
        near capture's mission target B0 AND the new target's band cleared, so a correction
        never clears a cell the mission plan's check kept (Codex S4b design reviews)."""
        out_ = {"pickup_obstacle": Rectangle(target.x_m, target.y_m, geometry.pallet_depth_m,
                                             geometry.pallet_width_m, target.yaw_rad)}
        if not grid_planning:
            return out_
        from forklift_core.planning.grid_collision import OccupancyGrid as _OccC
        from forklift_core.planning.grid_collision import SplitOccupancy as _SplitC

        occupancy_ = grid_kwargs("correction", own=tuple(float(v) for v in rear_now))["occupancy"]
        both_ = docking_band(occupancy_, first_target) & docking_band(occupancy_, target)
        cleared_ = _OccC(occupancy_.origin_x_m, occupancy_.origin_y_m, occupancy_.resolution_m,
                         occupancy_.occupied & ~both_, version=occupancy_.version)
        obstacle["plans"][-1]["docking_band_cells"] = int((occupancy_.occupied & both_).sum())
        out_.update(occupancy=occupancy_, docking_occupancy=_SplitC(
            cleared_, cleared_, geometry.axle_to_fork_tip_m - geometry.carriage_limit_m))
        return out_

    def redraw_docking_traced(scenario_, rear_pose, target_, config_, *, start_rear, dry_configs, **kwargs):
        """redraw_docking with its dry runs built here, from start_rear at each of dry_configs; returns
        (plans or None, record, the dry runs' trajectories in call order). The callbacks run inside the
        Planner port, so what they produced is part of its response (M-a1 slice 6d: the near capture's
        stage 1 checks its correction points on them, and a replay does not run the callbacks)."""
        start_ = np.asarray(start_rear, dtype=float)
        trajectories_ = []

        def dry(config_d):
            def run_(st_):
                result_ = bicycle_rollout(st_.poses, st_.directions, st_.curvatures_inv_m, config_d, start_)
                trajectories_.append(result_.trajectory)
                return result_
            return run_

        plans_, record_ = redraw_docking(scenario_, rear_pose, target_, config_,
                                         dry_runs=tuple(dry(c_) for c_ in dry_configs), **kwargs)
        return plans_, record_, trajectories_

    if boundary is not None:
        from forklift_core.mission.core import rollout_callback_spec

        # Format 2: the dry runs this port makes are described as redraw_docking's closures describe themselves.
        redraw_docking_traced = recorded_function(
            redraw_docking_traced, "Planner", "redraw_docking_traced", boundary,
            callback_spec=lambda a_, k_: {"dry_runs": [rollout_callback_spec(c_, k_["start_rear"])
                                                       for c_ in k_["dry_configs"]]})

    def near_tracking_frame():
        """The near field's chassis/pallet frame (fork tip x, carriage limit), read from the URDF."""
        from insertion_geometry import tracking_frame

        return tracking_frame(args.forklift_urdf, args.pallet_geometry_loaded)

    # M-a1 replay plan R3 (format 2 only; format 1 keeps the M-a0 call sequence): the services are ports from the
    # hand-over on, so the initial plans, the bootstrap (SLAM link, followers, clock origin, reference scan) and
    # every tick head read them through the record.
    early_ports = boundary is not None and boundary.recorder.value_format == 2
    if early_ports:
        far_recognition_ = far_watch_ = None  # the far summary's lists in the state, when recorded (below)
        # The wheel lock reads and sets the drive gains on the articulation controller the robot hands back.
        robot = RecordingProxy(robot, "Vehicle", boundary, returns={"get_articulation_controller": "Controller"})
        pallet = RecordingProxy(pallet, "SimTruth", boundary)
        world = RecordingProxy(world, "Clock", boundary)
        cells.world, cells.robot = world, robot
        _BOUNDARY_RECORD["time"] = time
        globals()["time"] = RecordingProxy(time, "Clock", boundary)
        _BOUNDARY_RECORD["print"] = print
        globals()["print"] = _recording_print  # stdout lines as Sink.echo (plan 3.5)
        install_output_observers(args)  # the output files as Sink entries (plan 3.5)
        if obstacle is not None:  # the planning memory's SLAM map and revision are read by the plan bundles
            obstacle["layer"] = RecordingProxy(obstacle["layer"], "Obstacles", boundary,
                                               child_ports={"permission": "Permission", "memory": "Memory"})
        if recorder is not None:  # the pocket frames recorder: its phase, its closing statistics
            recorder = RecordingProxy(recorder, "PocketRecorder", boundary)
        if far_runtime is not None:
            # the far recognition (--recognition far): its decisions come from the learned proposer on rendered frames,
            # which a replay has neither of -- recorded as a port, the frames by hash (a record only; the run is the
            # same). Its summary hands back its own frame, attempt and leg-ending lists, which state["recognition"]
            # (made with the perception labels) then holds and later frames and stops append to: watched as
            # append-only lists here, on the physics step (the driving frames are taken inside it) and on the stop.
            from forklift_core.mission.boundary_record import DictWatch as _FarWatch

            if isinstance(state.get("recognition"), dict):
                far_recognition_ = state["recognition"]
                far_watch_ = _FarWatch(boundary.recorder, {"recognition": far_recognition_},
                                       keys={"recognition": list(FAR_SUMMARY_LISTS)}, append_only=FAR_SUMMARY_LISTS)
            far_runtime = RecordingProxy(far_runtime, "FarRecognition", boundary,
                                         hash_only_requests={"drive_frame", "stop"},
                                         watches={"drive_frame": far_watch_, "stop": far_watch_} if far_watch_ else None)
    state["phase"] = "planning"
    tick_vars = TickVars()  # sim-to-real 4e-1a: the tick's names the closures read (set as the loop sets them)
    # Sim-to-real P0-4 4a: the actuation calls go through one object made from the robot as wrapped above (the
    # record sees the same Vehicle/Controller calls). Its signature is temporary; the contract shared with the
    # real-vehicle port is fixed in step 4a'. Made after the phase line, where drive()'s own body begins.
    # docs/plans/2026-12-10-sim-real-defects.md: the plant-side steering play and the counted wheel defects (getattr:
    # a replayed setup's args predate them); both None unless asked for
    from forklift_core.plant.sim_defects import CountedWheels, SteeringPlay, WheelSpin

    steer_play = (SteeringPlay(args.steer_backlash_rad) if getattr(args, "steer_backlash_rad", None) is not None
                  else None)
    counted_wheels = None
    wheel_spin = WheelSpin(args.wheel_spin_seed) if getattr(args, "wheel_spin_seed", None) is not None else None
    spin_box = {"on": False, "rear_cmd": None}  # the spin now, the rear rates last commanded (what a spin counts)
    if (getattr(args, "wheel_slip_seed", None) is not None or getattr(args, "wheel_radius_error", None) is not None
            or wheel_spin is not None):
        counted_wheels = CountedWheels(getattr(args, "wheel_slip_seed", None),
                                       getattr(args, "wheel_radius_error", None) or 0.0)
    plant = IsaacPlant(robot, isaac.action, wheels, steers, lift_index, play=steer_play)
    # docs/plans/2026-11-01-standstill-wheel-hold.md S1/S0: made here, after the binding prologue, from the arguments (not setup values), so a
    # setup recorded before them and an off run bind nothing new; off keeps the dwell lock path below as is
    stand_hold = None
    if getattr(args, "stand_wheel_hold", "off") != "off":
        from forklift_core.control.stand_hold import WheelHold

        stand_hold = WheelHold(args.stand_wheel_hold, wheel_indices=wheels)
        state["stand_wheel_locks"] = stand_hold.events  # the result's record, filled as it goes
    stand_probe = None if getattr(args, "stand_probe_log", None) is None else open(args.stand_probe_log, "w", buffering=1)
    # the lock in progress (its first event, which carries the locked move / effort as they grow) and the release
    # whose restart is being timed
    stand_watch = {"event": None, "release": None}
    if stand_probe is not None:
        from forklift_core.control.stand_hold import RestartTail

        probe_tail = RestartTail()  # the zero-command ticks and the restart after each (the S1 batch's off arm too)
        import atexit

        atexit.register(stand_probe.close)  # every end, a failure or a cancel too
    # the truth evaluator's moving shape (obstacle_module.moving_shape): the layer config's permission.shape, read here
    # once -- never from the layer, whose every call and attribute is a recorded boundary
    eval_shape_mode_ = (str((obstacle_module.load_layer_config(args.obstacle_layer).get("permission") or {})
                            .get("shape", "hull_forward")) if getattr(args, "obstacle_layer", None) is not None else None)
    if boundary is not None:
        boundary.recorder.tick_begin(-1, tick_t=0.0, work_t=0.0, commands=[], stop_kind="none")  # the initial plans
    raised_overlap_ = None
    if getattr(args, "lift_plan", None) is not None:
        # A2b plan 2.8: the support overlap query, a recorded port (its hits by path, so a replay judges the floor the
        # same way); the pick check runs here, on drive()'s first recorded tick, before any drive command
        import raised_job as raised_overlap_job_
        import support_overlap as support_overlap_

        def support_overlap_hits(box_):
            return support_overlap_.overlap_hits(stage, box_)

        if boundary is not None:
            from forklift_core.mission.boundary_record import recorded_function as overlap_recorded_

            support_overlap_hits = overlap_recorded_(support_overlap_hits, "SimTruth", "support_overlap", boundary)

        def raised_overlap_(which_):
            p_, q_ = pallet.get_world_pose()
            plan_ = args.lift_plan
            surface_ = float(plan_.pick_m if which_ == "pick" else plan_.drop_m)
            name_ = args.lift_plan_record[f"{which_}_support"]
            box_ = raised_overlap_job_.overlap_box(
                (float(p_[0]), float(p_[1])), yaw_and_tilt(q_)[0], length_m=geometry.pallet_depth_m,
                width_m=geometry.pallet_width_m, surface_m=surface_, pallet_bottom_m=float(p_[2]))
            hits_ = support_overlap_hits(box_)
            if getattr(args, "raised_inject", None) == f"{which_}_obstacle":
                # A2b-2 test only: an obstacle added outside the recorded port, so a replay blocks the same way
                hits_ = raised_overlap_job_.inject_hits(hits_, args.raised_inject, which_, surface_)
                state["raised_inject"]["fired"].append(args.raised_inject)
            blockers_ = raised_overlap_job_.overlap_blockers(
                hits_, surface_is_floor=surface_ == 0.0,
                support=None if name_ is None else f"{raised_overlap_job_.SUPPORT_ROOT}/{name_}")
            state.setdefault("support_overlap", {})[which_] = {"box": box_, "hits": hits_, "blockers": blockers_}
            return blockers_

        require(not raised_overlap_("pick"), "surface_unsupported:footprint_obstructed")
    if args.use_perception:
        planning_start = time.monotonic()
        state["fixed_observation_waypoints"] = len(args.observation_waypoints)
        state["runtime_viewpoints"] = []
        if args.runtime_viewpoints:
            # After the fixed list, from the map alone: every occupied rectangle,
            # unlabelled, and the bay's placement zone -- never the pallet pose
            # (docs/plans/2026-10-03-runtime-observation-viewpoints.md).
            occupied = [prop.rectangle for prop in scenario.props] + [
                Rectangle(
                    scenario.pickup.x_m,
                    scenario.pickup.y_m,
                    geometry.pallet_depth_m,
                    geometry.pallet_width_m,
                    scenario.pickup.yaw_rad,
                )
            ]
            viewpoints = runtime_viewpoints(
                occupied,
                geometry.unloaded_footprint,
                scenario.bounds,
                margin_m=planner_config.clearance_m,
                pallet_depth_m=geometry.pallet_depth_m,
                pallet_width_m=geometry.pallet_width_m,
                rear_to_camera_m=abs(args.rear_axle_offset_m)
                + float(perception_mount.translation_m[0]),
                half_fov_rad=math.atan(
                    (perception_calibration.width / 2) / perception_calibration.fx
                ),
            )
            state["runtime_viewpoints"] = [
                {
                    "pose": [v.pose.x_m, v.pose.y_m, v.pose.yaw_rad],
                    "score": v.score,
                }
                for v in viewpoints
            ]
            args.observation_waypoints = list(args.observation_waypoints) + [
                [v.pose.x_m, v.pose.y_m, v.pose.yaw_rad] for v in viewpoints
            ]
        state["observation_candidates"] = []
        state["observation_attempts"] = []
        ms.next_candidate_index = 0
        state["observation_waypoint_selected"] = None
        observe_plan = None
        # Every candidate on the earlier ladder first, then -- only if none
        # plans -- every candidate again on the extended one, so a candidate the
        # earlier ladder planned is never displaced by an earlier-numbered one
        # only the extended ladder reaches (fourth-evaluation seed 4020;
        # docs/plans/2026-10-03-transport-stage-fixes.md, T2).
        initial_candidates = [
            (index, coordinates, extended)
            for extended in (False, True)
            for index, coordinates in enumerate(args.observation_waypoints)
        ]
        if getattr(args, "live", False):
            # Persistent console plan D2 (Codex P2-7): a live session starts without a mission -- each submit
            # prepares its own first leg from where the truck stands (and a ladder that failed here ended the
            # session before the console was up).
            initial_candidates = []
        for candidate_index, coordinates, extended in initial_candidates:
            ms.next_candidate_index = candidate_index + 1
            waypoint = Pose2D(*coordinates)
            candidate_plan = plan_observation_leg(
                grid_world(scenario),
                waypoint,
                planner_config,
                geometry=geometry,
                pickup_bounds=pickup_bounds,
                extended=extended,
                **grid_kwargs("observe"),
            )
            state["observation_candidates"].append(
                {
                    "candidate_index": candidate_index,
                    "pose": [waypoint.x_m, waypoint.y_m, waypoint.yaw_rad],
                    "success": candidate_plan.success,
                    "status": candidate_plan.status,
                    "analytic_expansion_interval": (
                        candidate_plan.analytic_expansion_interval
                    ),
                    # Every search behind this candidate, failed or not: the
                    # interval alone cannot tell the base lattice from the fine one.
                    "search_attempts": [
                        list(entry) for entry in candidate_plan.search_attempts
                    ],
                    "start_rear": [
                        scenario.start_rear.x_m,
                        scenario.start_rear.y_m,
                        scenario.start_rear.yaw_rad,
                    ],
                    "extended_ladder": extended,
                }
            )
            if candidate_plan.success:
                observe_plan = candidate_plan
                state["observation_waypoint_selected"] = [
                    waypoint.x_m,
                    waypoint.y_m,
                    waypoint.yaw_rad,
                ]
                break
        state["planning_wall_s"] = time.monotonic() - planning_start
        if observe_plan is None and args.repeat_captures:
            # No observation is reached at all, so attempt K never is.
            state["planning_status"] = "all_candidates_failed"
            state["repeat_capture"] = {
                "status": "repeat_target_not_reached",
                "attempts_made": 0,
                "reason": "no_reachable_candidate",
            }
            state["phase"] = "repeat_target_not_reached"
            return
        if observe_plan is None and not getattr(args, "live", False):
            state["planning_status"] = "all_candidates_failed"
            reasons = ";".join(
                candidate["status"] for candidate in state["observation_candidates"]
            )
            require(False, f"observe:all_candidates_failed:{reasons}")
        state["planning_status"] = "live_idle" if observe_plan is None else observe_plan.status
        paths = {} if observe_plan is None else {"observe": observe_plan}
    else:
        planning_start = time.monotonic()
        # The per-stage trace survives a later stage's failure; the result does not.
        planning_trace = []
        plans = plan_transport(
            grid_world(scenario),
            planner_config,
            geometry=geometry,
            return_to=return_to_pose,
            pickup_bounds=pickup_bounds,
            travel_config=travel_config,
            trace=planning_trace,
            **grid_kwargs("mission"),
            **({} if transport_exit is None else {"exit_prefix": transport_exit}),
            **return_start_backoff_kw(args),
            # the loaded curvature rule: the transport stage alone (nothing when off)
            **({} if loaded_planner_config is None else {"transport_travel_config": (
                loaded_travel_config if loaded_travel_config is not None else loaded_planner_config)}),
        )
        state.setdefault("planning_traces", []).append(planning_trace)
        # docs/plans/2026-10-27-return-start-withdraw-extension.md R6: the first mission plan's backoff attempts, as the
        # core records its own mission plans'
        from forklift_core.mission.core import note_trace_backoffs

        note_trace_backoffs(state, "mission_plan", planning_trace, plans.success)
        state["planning_wall_s"] = time.monotonic() - planning_start
        state["planning_status"] = plans.status
        require(plans.success, f"Mission planning failed: {plans.status}")
        paths = {name: getattr(plans, name) for name in mission_stages}
        state["paths"] = {name: path_record(path) for name, path in paths.items()}
        (args.output / "paths.json").write_text(
            record_json(state["paths"], indent=2) + "\n"
        )
        isaac.add_path_display(stage, paths["approach"], "Approach", (0.05, 0.45, 1.0))
        isaac.add_path_display(stage, paths["transport"], "Transport", (1.0, 0.65, 0.04))
        if "return_home" in paths:
            isaac.add_path_display(stage, paths["return_home"], "Return", (0.55, 0.2, 0.85))
        isaac.export_scene()
        print(
            "PLANNED",
            record_json(
                {
                    k: {"length_m": v.length_m, "expansions": v.expanded_nodes}
                    for k, v in paths.items()
                }
            ),
            flush=True,
        )

    if boundary is not None:
        boundary.recorder.tick_end(outputs={"setup": True, "paths": sorted(paths)}, branches=[])
    if early_ports:  # format 2: the bootstrap, from the initial plans to the first control tick
        boundary.recorder.tick_begin(-2, tick_t=0.0, work_t=0.0, commands=[], stop_kind="none")
    drive_geometry = args.drive_geometry
    obstacles = [item.rectangle for item in scenario.props]
    pickup_obstacle = Rectangle(
        scenario.pickup.x_m,
        scenario.pickup.y_m,
        geometry.pallet_depth_m,
        geometry.pallet_width_m,
        scenario.pickup.yaw_rad,
    )
    fps_divisor = 120 // args.fps
    dt = 1 / 120
    encoder = None
    live_spool = None  # persistent console plan D8: a live run's record spool (made before the first control tick)
    trace_evidence = None  # plan D4: the simulation's truth check on a recovery's retrace premise (live only)
    extra_encoders = {}
    frame_log = None
    chase_yaw = None
    frame_audit = []
    video_frames = []
    slam_log = None
    # the odometry rear axle at the last scan's acquisition (plan 2026-10-27 A-v6 PR-2a: the live scan media's
    # odom_pose; read by the live display path only, never saved)
    scan_odom_at = [None]
    # the scans cast this run, counted: the live scan media's scan_id. Not the log's length -- the live record spool
    # drains slam_log every 10 s, so that length came back within a run and a consumer telling scans apart by their
    # number took new scans for used ones (autonomous survey PR-4c, Isaac crate match runs 2026-12-13)
    scan_count = [0]
    # stage B2a: the last scan sent to the SLAM link with its odometry, truth pose and tilt (None: the check is off)
    insert_depth_box = {"scan": None} if getattr(args, "insert_depth_check", "off") != "off" else None
    slam = None
    shared_scan = False  # plan v10: set with --record-slam when the layer shares the SLAM LiDAR
    # step_world replaces this before the main loop; captures call through it.
    stepper = {"fn": lambda render: world.step(render=render), "tick": 0}
    cells.stepper = stepper
    if obstacle is not None and obstacle.get("layer_worker"):
        obstacle["layer"].worker.tick_fn = lambda: stepper["tick"]  # plan 5.28 D4: a barrier install's actual tick
    if args.record_slam:
        import planar_lidar
        import yaml

        from forklift_core.sensors.lidar import PlanarScanPattern

        lidar_config = yaml.safe_load(args.lidar.read_text())
        scan_pattern = PlanarScanPattern(
            lidar_config["beam_count"],
            float(lidar_config["range_min_m"]),
            float(lidar_config["range_max_m"]),
        )
        laser_mount = planar_lidar.LaserMount(
            tuple(map(float, lidar_config["mount_xyz_m"])),
            float(lidar_config["mount_yaw_rad"]),
        )
        beam_angles = scan_pattern.beam_angles_rad()
        scan_every = 120 // int(lidar_config["rate_hz"])
        # Plan v10: with a single obstacle LiDAR that is the SLAM LiDAR, one raw
        # scan feeds both (same mount, beams, stamp and noise draw).
        shared_scan = obstacle is not None and obstacle["layer"].shared_with_slam
        if shared_scan:
            layer_ = obstacle["layer"]
            if len(layer_.sensors) != 1:
                raise SystemExit("shared_with_slam needs exactly one obstacle sensor")
            sensor_ = layer_.sensors[0]
            if not (
                np.allclose(sensor_.xyz_m, laser_mount.xyz_m, atol=1e-9)
                and math.isclose(sensor_.yaw_rad, laser_mount.yaw_rad, abs_tol=1e-9)
                and len(layer_.beam_angles) == len(beam_angles)
                and np.allclose(layer_.beam_angles, beam_angles, atol=1e-9)
                and math.isclose(layer_.range_min_m, scan_pattern.range_min_m, abs_tol=1e-9)
                and math.isclose(layer_.range_max_m, scan_pattern.range_max_m, abs_tol=1e-9)
            ):
                raise SystemExit("shared_with_slam: the obstacle sensor is not the SLAM LiDAR (mount, beams or range differ)")
            if args.slam_noise_spec:
                raise SystemExit("shared_with_slam draws one truncated noise for both; --slam-noise-spec would differ")
        state["shared_lidar_scan"] = bool(shared_scan)
        slam_log = {
            "silenced_scan_stamps_s": [],
            "joint_stamps_s": [],
            "wheel_rates_rad_s": [],
            "steering_rad": [],
            "base_pose_world": [],
            "scan_stamps_s": [],
            "scan_ranges_m": [],
            "laser_pose_world": [],
            # The four wheels' continuous joint angles (front left, front right, rear left, rear
            # right): the engine-reported rate is not their derivative under TGS (cause separation E).
            "wheel_angles_rad": [],
        }
        from forklift_core.localization.encoders import (
            AngleUnwrapper,
            TeamEncoderModel,
            encoder_model_spec,
            sensor_phases,
        )

        wheel_unwrap = [AngleUnwrapper() for _ in range(4)]
        encoder_spec = encoder_model_spec(args.encoder_model)
        encoder_model = None
        if encoder_spec is not None:
            encoder_model = TeamEncoderModel(encoder_spec, sensor_phases(args.slam_noise_seed))
            slam_log.update(wheel_counts=[], wheel_increments_rad=[], steering_measured_rad=[])
            if getattr(args, "odometry_heading", None) is not None:
                # drive_command_zero: the gyro bias block's command condition per tick (gyro-heading plan G2 (A) D2),
                # kept on every team-spec log from this build on so a gyro age table can be built from steering runs
                # (Codex G2 (A) P2). Keyed on the build's own argument: drive() replays an earlier record's setup
                # snapshot, whose args have no odometry_heading, and its log must stay as recorded (Codex round 2 P2).
                slam_log["drive_command_zero"] = []
        state["encoder_model"] = {"name": "reported"} if encoder_model is None else encoder_model.record()
        state["lidar_synthetic"] = lidar_config
    if args.slam_feedback is not None:
        from forklift_core.localization import slam_link
        from forklift_core.localization.slam_pose import (
            IncrementalWheelOdometry,
            LocalizationStale,
            OdometryNoise,
            SlamPoseTracker,
            StopDetector,
            compose,
            invert,
        )
        from forklift_core.localization.scan_docking import dock, laser_points

        if boundary is not None:
            dock = recorded_function(dock, "Planner", "dock", boundary)
        from forklift_core.localization.wheel_odometry import AckermannOdometryGeometry

        # The known start (odom = map = world); the plan's v3 state machine. B-P2b: a start relocalization's
        # estimate instead -- the odometry and the bridge's start check begin there (plan 1.2 step 10).
        slam_start = map_start_rear(scenario, start_reloc, known_start_rear(args))
        slam = {
            "link": isaac.slam_link_client(
                str(args.slam_feedback), timeout_s=args.slam_reply_timeout
            ),
            "module": slam_link,
            "noise": OdometryNoise(
                seed=args.slam_noise_seed or 0,
                enabled=args.slam_noise_seed is not None,
                **({"steering_std_rad": math.radians(1.5) / (3.0 if args.slam_noise_spec == "3sigma" else 1.0),
                    "range_model": "a2m12",
                    "range_spec_scale": 1.0 / 3.0 if args.slam_noise_spec == "3sigma" else 1.0}
                   if args.slam_noise_spec else {}),
            ),
            "odometry": IncrementalWheelOdometry(
                AckermannOdometryGeometry(
                    args.drive_geometry.wheelbase_m,
                    args.drive_geometry.track_m,
                    odometry_wheel_radius(args),
                ),
                initial_pose=slam_start,
            ),
            # Holding now spans approach + insert + extract (up to ~11 m in
            # the recorded runs): the bound is on odometry since the capture.
            "tracker": (SlamPoseTracker(max_age_s=0.25, hold_limit_m=15.0) if slam_bundle_ is None
                        # localization: tracking once the bridge's map checks answered the 7th start-up scan (L4)
                        else SlamPoseTracker(max_age_s=0.25, hold_limit_m=15.0, bootstrap_scan_id=6)),
            "stale": LocalizationStale,
            "stop": StopDetector(tick_s=1 / 120),
            "odom_rear": slam_start,
            "odom_speed": 0.0,
            "odom_yaw_rate": 0.0,
            "scan_id": 0,
            "tick": 0,
            "records": [],
            "control": [],
            "holds": [],
            "pending_release": None,
            # Plan v3.8: online SLAM + pre-scanned destination docking.
            "docking": {"status": "pending"},
            "stop_now": False,
            "tracker_speed": 0.0,
            "last_command": 0.0,
        }
        if slam_bundle_ is not None:
            slam["bundle"] = slam_bundle_  # localization only: a mapping run's slam dict is as before
        if getattr(args, "odometry_heading", "steering") == "gyro":
            # Gyro-heading plan G2 (A) D1/D2: the simulated gyro (the run's camera mount, the noise seed) and the
            # heading's plain state; a steering run's slam dict is as before
            from forklift_core.localization import gyro as gyro_module

            gyro_model_, gyro_sha_ = gyro_module.GyroModel.load(args.gyro_model)
            slam["gyro_sampler"] = gyro_module.GyroSampler(gyro_model_, perception_mount.rotation,
                                                           args.slam_noise_seed or 0, fault_at_s=args.gyro_fault_at)
            slam["gyro_model"] = gyro_model_
            slam["gyro"] = gyro_module.new_heading_state()
            slam["gyro_module"] = gyro_module
            state["gyro_model"] = {"file": str(args.gyro_model), "sha256": gyro_sha_, **gyro_model_.record(),
                                   **slam["gyro_sampler"].record()}
            if slam_log is not None:
                slam_log["gyro_samples"] = []
        state["slam_feedback"] = {
            "socket": str(args.slam_feedback),
            "noise_seed": args.slam_noise_seed,
            "noise_spec": args.slam_noise_spec,
            "start_rear": list(slam_start),
            "max_age_s": 0.25,
            "hold_limit_m": 15.0,
            "hold_phases": [
                "approach (from the accepted capture)",
                "insert",
                "lift",
                "extract",
                "lower",
                "withdraw",
            ],
            "release_limits": {"position_m": 0.02, "yaw_rad": 0.02},
            # With a team-spec encoder model the odometry reads quantised counts and steering
            # instead of the reported rates plus Gaussian noise; the LiDAR range noise stays.
            "encoder_model": args.encoder_model,
            "wheel_steering_gaussian_noise": args.encoder_model == "reported" and args.slam_noise_seed is not None,
            "odometry_wheel_radius_m": odometry_wheel_radius(args),
        }

    def slam_odom_base():
        x, y, yaw_o = slam["odom_rear"]
        offset = abs(args.rear_axle_offset_m)
        return (x + offset * math.cos(yaw_o), y + offset * math.sin(yaw_o), yaw_o)

    def slam_error():
        """Estimate minus truth in the true rear-axle frame (along, lateral, yaw)."""
        truth_base, truth_q = robot.get_world_pose()
        truth_yaw = yaw_and_tilt(truth_q)[0]
        offset = abs(args.rear_axle_offset_m)
        truth = np.array(
            [
                truth_base[0] - offset * math.cos(truth_yaw),
                truth_base[1] - offset * math.sin(truth_yaw),
            ]
        )
        if slam["tracker"].applied is None:
            x, y, yaw_e = slam["odom_rear"]
        else:
            bx, by, yaw_e = compose(slam["tracker"].applied[0], slam_odom_base())
            x, y = bx - offset * math.cos(yaw_e), by - offset * math.sin(yaw_e)
        dx, dy = x - truth[0], y - truth[1]
        c, s_ = math.cos(truth_yaw), math.sin(truth_yaw)
        return {
            "along_m": float(c * dx + s_ * dy),
            "lateral_m": float(-s_ * dx + c * dy),
            "yaw_rad": float(math.atan2(math.sin(yaw_e - truth_yaw), math.cos(yaw_e - truth_yaw))),
        }

    def annotation_pose():
        """World (position, wxyz) for video annotations: the truth, or under
        SLAM feedback the applied estimate (no freshness check -- drawing only)."""
        position, orientation = robot.get_world_pose()
        if slam is None or slam["tracker"].applied is None:
            return position, orientation
        x, y, yaw_e = compose(slam["tracker"].applied[0], slam_odom_base())
        return (
            np.array([x, y, float(position[2])]),
            np.array([math.cos(yaw_e / 2), 0.0, 0.0, math.sin(yaw_e / 2)]),
        )

    def slam_rear(now_s):
        if slam["tracker"].applied is None:
            # Before the first scan: odom = map at the known start (plan v3.1);
            # warming up holds the drive anyway.
            x, y, yaw_o = slam["odom_rear"]
            return np.array([x, y, yaw_o])
        try:
            # Persistent console plan D15 (live only: a batch run's tracker calls are recorded and replayed as they
            # were): a stand counts its net displacement, not the odometry noise.
            stand_ = {"standing": slam.get("stand_steps", 0) >= LIVE_STAND_STEPS} if getattr(args, "live", False) else {}
            est = slam["tracker"].map_from_base(now_s, slam_odom_base(), **stand_)
        except slam["stale"] as exc:
            # N9 with the shared LiDAR (Codex stage-1 P1-1): the silence that stops
            # the permission also starves SLAM. Keep driving the stop on odometry
            # under the last applied correction until the truck stands; the
            # silence trace ends the run. Any other staleness still fails.
            silent_ = (
                shared_scan and new_obstacles is not None
                and obstacle["layer"].sensors[0].name in new_obstacles["schedule"].silenced
            )
            if not silent_:
                require(False, f"localization_stale: {exc}")
            slam.setdefault("silence_dead_reckoning_s", float(now_s))
            est = compose(slam["tracker"].applied[0], slam_odom_base())
        offset = abs(args.rear_axle_offset_m)
        out_ = np.array(
            [est[0] - offset * math.cos(est[2]), est[1] - offset * math.sin(est[2]), est[2]]
        )
        shift_ = slam.get("cusp_injection_m")
        if shift_ is not None:  # --inject-cusp-offset-m (diagnostic): a fixed map-frame translation step
            out_[0] += shift_[0]
            out_[1] += shift_[1]
        return out_
    if args.robot_camera:
        import video_frames as video_frames_module
    speeds = {
        "approach": settings["approach_speed_mps"],
        "insert": settings["insert_speed_mps"],
        "extract": settings["extract_speed_mps"],
        "transport": settings["transport_speed_mps"],
        "withdraw": settings["withdraw_speed_mps"],
    }
    if args.use_perception:
        # Observation travel reuses approach speed; no new settings YAML key.
        speeds["observe"] = settings["approach_speed_mps"]
    if args.return_home:
        # The return runs unloaded, so it reuses the unloaded approach speed
        # rather than introducing a settings key the recorded runs never had.
        speeds["return_home"] = settings["approach_speed_mps"]
    book_clock = {"t": None}  # the control loop's time; None before it starts
    trackers = TrackerBook(state.setdefault("leg_switches", []), state.setdefault("tracker_versions", []), book_clock, {
        name: RearAxlePathTracker(
            path.poses,
            path.directions,
            path.curvatures_inv_m,
            TrackerConfig(
                cruise_speed_mps=speeds[name],
                max_curvature_inv_m=settings["tracker_curvature_inv_m"],
                max_acceleration_mps2=settings["drive_acceleration_mps2"],
                lookahead_m=0.28,
                position_tolerance_m=0.03 if name == "observe" else 0.008,
                # Observation and return are repositioning moves, not docking,
                # in heading: measured seeds 18 and 20 ended the return at
                # 0.024 and 0.021 rad, inside the repositioning tolerance and
                # outside the docking one. Only observation also stops within
                # 3 cm: a 3 cm return stopped 3 cm short before the heading
                # settled (seed 23 at 0.041 rad, 2026-09-27), and the
                # overshoot tolerance already covers a stop just past the goal.
                # Insertion tolerances are unchanged. An observation stop is
                # judged like a cusp in heading (0.05 rad): the next leg and the
                # capture start from the measured pose (second-evaluation seed
                # 2018 entered the 3 cm window at 0.036 rad on a curved end;
                # docs/plans/2026-10-02-second-eval-failure-fixes.md, P3).
                yaw_tolerance_rad=(
                    0.05
                    if name == "observe"
                    else 0.03
                    if name == "return_home"
                    else 0.02
                ),
                # Gear-change cusps are not goals (2026-09-26): the next leg
                # starts from the measured pose. Final goals keep the rules above.
                cusp_position_tolerance_m=0.03,
                cusp_yaw_tolerance_rad=0.05,
                # Brake and judge the cusp at 8 mm, still accepting 30 mm / 50 mrad
                # (docs/plans/2026-10-02-planner-tracker-robustness.md, P2).
                cusp_brake_window_m=0.008,
                # An observe or return cusp missed by 0.05-0.08 rad holds for the next-leg
                # judgement (cusp_heading_hold below; EPAL 6 fork spacing plan, fix A and A').
                cusp_heading_pending_rad=CUSP_HEADING_HOLD_RAD if name in CUSP_HEADING_HOLD_PHASES else None,
                # Optional path speed caps; absent from the settings = off.
                max_lateral_acceleration_mps2=settings.get(
                    "max_lateral_acceleration_mps2"
                ),
                max_reverse_speed_mps=settings.get("max_reverse_speed_mps"),
                # A stop just past the goal is fine except deeper into
                # the pallet: insertion keeps the round 8 mm.
                overshoot_tolerance_m=None if name == "insert" else 0.03,
                stop_speed_mps=0.012,
                max_cross_track_error_m=0.35,
            ),
        )
        for name, path in paths.items()
    })
    tracker_book["book"] = trackers

    from forklift_core.mission.core import apply_tracker_profile_to, record_tracker_configs_in

    apply_tracker_profile_to(trackers, args.tracker_profile)
    record_tracker_configs_in(state, trackers)
    ms.phase = "approach"
    if args.use_perception:
        ms.phase = "observe"
    ms.phase_started = 0.0
    initial_time = world.current_time
    path_overlay.set_time_origin(float(initial_time))  # the display rows' time axis (no port: the value read above)
    if state.get("layer_budget") and obstacle is not None and "layer_clock_box_" in _bound:
        # the layer latency budget's watchdog clock (the sim time every scan stamp and control tick is on)
        layer_clock_box_["fn"] = lambda: float(world.current_time - initial_time)
    simulation_started_wall = time.monotonic()
    ms.lift_command = 0.0
    steering_command = np.zeros(2)
    tick_vars.sync(steering_command=steering_command)  # 4e-1a
    state["transitions"] = []
    state["samples"] = []
    inset_estimate = None
    inset_status = "팔레트 탐색 중"
    inset_detail = ""
    state["frames"] = 0
    state["phase"] = ms.phase

    def snapshot(label: str) -> None:
        if args.video:
            rgba = camera.get_rgba()
            if rgba is not None and rgba.shape == (720, 1280, 4):
                Image.fromarray(rgba.astype(np.uint8)).convert("RGB").save(
                    args.output / f"{label}.png"
                )

    from types import SimpleNamespace

    from forklift_core.mission.commands import Cancel as MissionCancel
    from forklift_core.mission.delivery import delivery_verdict

    def base_pose():  # base_link (x, y) and yaw, read by the delivery check after its first two checks pass
        final_base_, final_q_ = robot.get_world_pose()
        return final_base_, yaw_and_tilt(final_q_)[0]
    from forklift_core.mission.commands import Context as MissionContext
    from forklift_core.mission.commands import Pause as MissionPause
    from forklift_core.mission.commands import Resume as MissionResume
    from forklift_core.mission.commands import Submit as MissionSubmit
    from forklift_core.mission.targets import Pose as MissionTargetPose

    MISSION_COMMANDS = {"pause": MissionPause, "resume": MissionResume, "cancel": MissionCancel}
    from forklift_core.mission.core import MissionCore

    # M-a1 slice 1: the phase transition and the known-pallet bookkeeping it carries moved to the
    # mission core; what has not moved yet is reached through hooks.
    capture_dumper = [None]  # G2-1a: a CaptureDumper when --live-capture-dump async (set with the live runtime)

    def save_capture(attempt_number, scene_input) -> None:
        """M-a1 slice 4b-i: the capture's diagnostic image and depth dumps, the runner's statements unchanged
        (a Sink the mission core calls where they stood). Real-time plan G2-1a: with --live-capture-dump async in a
        live session the same writes go to a writer thread of their own on copies of the arrays (capture_dump.py:
        one FIFO, a refusal waits for it and writes here, a boundary record open writes here) -- the control tick no
        longer waits on PNG encoding and the disk (about 0.044 s of the pocket detection tick)."""
        if capture_dumper[0] is None:  # a batch run (and replay), or sync: as before, nothing new imported
            write_capture_dump(attempt_number, scene_input.rgb, scene_input.depth_m)
            return
        capture_dumper[0].dump(attempt_number, scene_input.rgb, scene_input.depth_m,
                               record_open=_BOUNDARY_RECORD.get("gate") is not None)

    def write_capture_dump(attempt_number, rgb, depth_m) -> None:
        # Diagnostic dump for offline root-cause analysis; not part
        # of the perception contract itself.
        save_image(Image.fromarray(rgb),
            args.output / f"perception_capture_{attempt_number}_rgb.png")
        np.save(
            args.output
            / f"perception_capture_{attempt_number}_depth_m.npy",
            depth_m,
        )
        finite_depth = depth_m[
            np.isfinite(depth_m)
        ]
        if finite_depth.size:
            depth_range = (
                float(finite_depth.min()),
                float(finite_depth.max()),
            )
            normalized = np.clip(
                (depth_m - depth_range[0])
                / max(depth_range[1] - depth_range[0], 1e-6),
                0,
                1,
            )
            normalized = np.nan_to_num(normalized, nan=0.0)
            save_image(Image.fromarray((normalized * 255).astype(np.uint8)),
                args.output
                / f"perception_capture_{attempt_number}_depth_vis.png")

    def record_capture_evaluation(target_pickup, attempt, attempt_number, capture_diagnostics, step, t) -> None:
        """M-a1 slice 4b-iv: the accepted capture's evaluation records (truth), the runner's statements unchanged,
        called by the mission core where they stood -- a plain call, so each robot/pallet read is recorded as
        before (Codex 4b design)."""
        # Ground-truth pickup is for error evaluation here, never
        # the planning target; the collision map still uses it.
        state["perception"]["perception_error"] = {
            "position_m": float(
                np.hypot(
                    target_pickup.x_m - scenario.pickup.x_m,
                    target_pickup.y_m - scenario.pickup.y_m,
                )
            ),
            "yaw_rad": float(
                math.atan2(
                    math.sin(
                        target_pickup.yaw_rad
                        - scenario.pickup.yaw_rad
                    ),
                    math.cos(
                        target_pickup.yaw_rad
                        - scenario.pickup.yaw_rad
                    ),
                )
            ),
        }
        # Against the pallet as it stands, read the way the
        # runner reads it; spawn checks XY and z, not yaw.
        pallet_position, pallet_orientation = (
            pallet.get_world_pose()
        )
        pallet_position = np.asarray(pallet_position, dtype=float)
        pallet_orientation = np.asarray(
            pallet_orientation, dtype=float
        )
        state["perception"]["perception_error_actual"] = (
            G2.site_error(
                (
                    target_pickup.x_m,
                    target_pickup.y_m,
                    target_pickup.yaw_rad,
                ),
                (
                    pallet_position[0],
                    pallet_position[1],
                    yaw_and_tilt(pallet_orientation)[0],
                ),
            )
        )
        state["handoff"] = {
            "attempt_number": attempt_number,
            "candidate_index": attempt["candidate_index"],
            "depth_sha256": attempt["depth_sha256"],
            "loop_step": step,
            "accepted_pose": [
                np.asarray(v, dtype=float).tolist()
                for v in capture_diagnostics.accepted_pose
            ],
            "linear_velocity_mps": np.asarray(
                robot.get_linear_velocity(), dtype=float
            ).tolist(),
            "angular_velocity_radps": np.asarray(
                robot.get_angular_velocity(), dtype=float
            ).tolist(),
            "steering_rad": np.asarray(
                robot.get_joint_positions()[steers], dtype=float
            ).tolist(),
            "pallet_position_m": pallet_position.tolist(),
            "pallet_orientation_wxyz": pallet_orientation.tolist(),
            "simulation_time_s": world.current_time - initial_time,
            "t_before_capture_s": t,
        }

    def set_inset_estimate(observation_, capture_pose_, site_, scene_input_, attempt_number_) -> None:
        # The video inset's estimate (a Sink the core reaches through a hook); write_video_frame reads it.
        nonlocal inset_estimate
        if args.camera_inset or args.robot_camera:
            inset_estimate = inset.InsetEstimate(
                observation=observation_,
                capture_pose=capture_pose_,
                pallet_site=site_,
                intrinsics=scene_input_.intrinsics,
                base_from_optical=scene_input_.base_from_optical,
                attempt_number=attempt_number_,
            )

    def set_inset_status(status: str) -> None:
        nonlocal inset_status  # the video overlay's first line (a Sink)
        inset_status = status

    def set_inset(status: str, detail: str) -> None:
        # The video overlay's two lines, read by write_video_frame (a Sink the core reaches through a hook).
        nonlocal inset_status, inset_detail
        inset_status, inset_detail = status, detail

    def set_rear(value) -> None:
        # The mission core rebinds the control pose inside a call (a release); the closures it calls next
        # (grid_kwargs's own pose, dump_tracking, the docking) read run()'s rear, so it is set here at once.
        nonlocal rear
        rear = value
        tick_vars.sync(rear=rear)  # 4e-1a: the closures the core calls next read it there

    def far_recognition_hook(scene_input_, base_, yaw_, reference_):
        """The far observation's decision (plan v2, 3): the stop frame with its instance ids, the control pose for
        the instruction, odom<-base for the tracker, truth only for the record's error."""
        truth_b_, truth_q_ = robot.get_world_pose()
        pallet_p_, pallet_q_ = pallet.get_world_pose()
        raised_kw_ = {}
        if raised_tilt_ is not None:
            # A2b plan 2.3: the accepted capture's roll and pitch (Isaac truth = the simulated IMU), the tilt window
            # (a recorded port), the origin reference and the poses the evidence maps with; the 6-DOF truth for the
            # diagnostic error only
            roll_, pitch_ = raised_job_.roll_pitch(truth_q_)
            window_ = raised_tilt_read("far")
            v_ = robot.get_linear_velocity()
            raised_kw_ = {
                "raised_capture": {
                    "stamp_ns": int(scene_input_.stamp_ns), "roll_rad": roll_, "pitch_rad": pitch_,
                    "speed_mps": float(math.hypot(float(v_[0]), float(v_[1]))), "origin": raised_origin_,
                    "control_base": [float(base_[0]), float(base_[1]), float(yaw_)],
                    "odom_base": [float(v) for v in slam_odom_base()], "tilt_window": window_,
                    "tilt_exceeded": bool(window_["exceeded"])},
                "raised_truth": {
                    "base_pq": ([float(v) for v in truth_b_], [float(v) for v in truth_q_]),
                    "pallet_pq": ([float(v) for v in pallet_p_], [float(v) for v in pallet_q_]),
                    "camera_xyz": [float(v) for v in scene_input_.base_from_optical.translation_m]}}
        observation_, record_ = far_runtime.stop(
            scene_input_, perception_capture.state.instance_ids, initial_time_s=initial_time,
            control_base=(float(base_[0]), float(base_[1]), float(yaw_)), odom_base=slam_odom_base(),
            truth_base=(float(truth_b_[0]), float(truth_b_[1]), yaw_and_tilt(truth_q_)[0]),
            truth_pallet=(float(pallet_p_[0]), float(pallet_p_[1]), yaw_and_tilt(pallet_q_)[0]),
            detector_observation=reference_, **raised_kw_)
        state.setdefault("recognition", {}).update(far_runtime.summary())
        return observation_, record_

    def far_recognition_submit_hook(scene_input_, base_, yaw_, reference_):
        """A live run's far stop (plan 2026-10-22-live-far-recognition T1 (A)): everything it rests on fixed now,
        its work handed to the far worker; the mission core waits for the decision (far_recognition_poll_hook)."""
        truth_b_, truth_q_ = robot.get_world_pose()
        pallet_p_, pallet_q_ = pallet.get_world_pose()
        return far_live.stop(
            core.commands.mission_gen, scene_input=scene_input_, instance_ids=perception_capture.state.instance_ids,
            initial_time_s=initial_time, control_base=(float(base_[0]), float(base_[1]), float(yaw_)),
            odom_base=slam_odom_base(),
            truth_base=(float(truth_b_[0]), float(truth_b_[1]), yaw_and_tilt(truth_q_)[0]),
            truth_pallet=(float(pallet_p_[0]), float(pallet_p_[1]), yaw_and_tilt(pallet_q_)[0]),
            detector_observation=reference_)

    def far_recognition_poll_hook(handle_):
        """The live far stop's state for the mission core: waiting, done (its observation and record) or invalid
        (why, with a no_pallet observation for an observe failure)."""
        from types import SimpleNamespace as _NS

        state_ = far_live.stop_state(handle_)  # recognition_timeout past 30 s
        if state_ == "waiting":
            return _NS(state="waiting")
        if state_ == "done":
            observation_, record_ = far_live.take(handle_)
            return _NS(state="done", observation=observation_, record=record_)
        return _NS(state="invalid", why=handle_.why,
                   observation=frr.B.no_pallet(handle_.stamp_ns, handle_.clock_domain, f"far_{handle_.why}"))

    def far_recognition_mission_end_hook(t_):
        """A live mission's end, whatever ended it: the far work dropped, the mission's recognition summary its
        own record (``recognition_mission``) and its directory's result.json, by the session's writer."""
        summary_ = far_live.end_mission(core.commands.mission_id)
        if summary_ is None:
            return  # the mission ended before its adoption: no far recognition of its own
        state["recognition_mission"] = summary_
        if far_live.mission_dir is not None:
            far_live.write_json(far_live.mission_dir / "result.json", {"recognition": summary_})

    def far_recognition_zone_hook(centre_, radius_):
        """The bottom-deck re-observation's zone (the pallet judged). The run state is refreshed here too, so a run
        that ends before the next stop still records the change (Codex ecf4be5 P2)."""
        far_runtime.set_zone(centre_, radius_)
        state.setdefault("recognition", {}).update(far_runtime.summary())

    def save_npz_at_output(name, **arrays):
        """A diagnostic dump under the run's output (a subfolder such as bottom_deck/ is made on first use)."""
        (args.output / name).parent.mkdir(parents=True, exist_ok=True)
        np.savez_compressed(args.output / name, **arrays)

    def bottom_deck_options() -> dict:
        """Plan 2026-10-19 task 4: what the side legs read (the judge's parameters and the run shape's spec; the
        camera mount the stands are worked back from)."""
        mode_ = getattr(args, "bottom_deck_check", "off")  # a replayed record from before the flag: off
        if mode_ == "off":
            return {"bottom_deck_check": "off"}
        from forklift_core.perception.bottom_deck_evidence import BottomDeckParams
        from forklift_core.perception.pallet_model import KNOWN_ENTRY_AXES, spec_from_geometry

        shape_ = args.pallet_geometry_loaded.geometry_version
        return {"bottom_deck_check": mode_, "bottom_deck_params": BottomDeckParams(),
                "bottom_deck_spec": spec_from_geometry(args.pallet_geometry_loaded, entry_axes=KNOWN_ENTRY_AXES[shape_]),
                "camera_mount_x_m": float(perception_mount.translation_m[0])}

    # Plan 2026-10-22-session-scene-pallet-props 2.6: a live session's other pallets join the obstacles the docking
    # correction's dry run checks (the list itself keeps what the run spawns and removes); None: no others.
    session_extra_ = {"fn": None}
    # The carried load's slip watch (plan 2026-10-25-slip-check-relative): the forks in the pockets, the outline's
    # motion since the insert-to-lift instant and the absolute along check; the old absolute lateral is recorded only.
    # Made here, not in the setup: a recorded setup from before it replays as it was.
    import xml.etree.ElementTree as ET_

    from slip_watch import SlipWatch, merge_gaps

    # The fork lift's velocity limit: how far the lift can move in the physics step between the joints the watch reads
    # and the truth it judges (round 2 P2-1).
    fork_lift_velocity_mps_ = float(
        ET_.parse(args.forklift_urdf).getroot().find("joint[@name='fork_lift']/limit").get("velocity"))

    slip_watch = SlipWatch(inserted_along_m=geometry.inserted_offset_m - abs(args.rear_axle_offset_m),
                           outline_half_m=(geometry.pallet_depth_m / 2, geometry.pallet_width_m / 2))

    # Slip check plan: the joints the command's steering read takes each tick, kept for the slip watch's lift (one
    # recorded call, as before).
    joints_tick_ = {"q": None, "t": None}

    # docs/plans/2026-12-03-lift-height-surfaces.md (A2): a raised job's hooks, as functions of the truth the loop
    # reads (sim/isaac/raised_job.py); a floor job never calls them and has none of this state
    raised_plan_ = getattr(args, "lift_plan", None)
    raised_io_ = {"wheels_zero": False, "pairs": None}
    if raised_plan_ is not None:
        import raised_job as raised_job_
        from forklift_core.mission.stand_window import StandSample as RaisedStandSample_
        from forklift_core.planning.geometry import Rectangle as RaisedRectangle_

        raised_blades_ = read_fork_blades_m(args.forklift_urdf)
        raised_rects_ = {s_["name"]: RaisedRectangle_(s_["x_m"], s_["y_m"], s_["length_m"], s_["width_m"],
                                                      s_["yaw_rad"])
                         for s_ in args.lift_plan_record["supports"]}
        raised_pick_rect_ = raised_rects_.get(args.lift_plan_record["pick_support"])
        raised_tops_ = {s_["name"]: float(s_["top_m"]) for s_ in args.lift_plan_record["supports"]}
        # the blades' height over the lift's whole travel (base frame; the frozen geometry)
        raised_blade_z_ = (float(args.lift_plan_record["geometry"]["blade_bottom_m"]),
                           float(args.lift_plan_record["geometry"]["blade_top_m"])
                           + float(args.lift_plan_record["geometry"]["stroke_m"]))
        raised_reach_m_ = raised_job_.blade_reach_m(raised_blades_, raised_blade_z_[1])
        state["raised_carry"] = {"truck_tilt_max_rad": 0.0, "pallet_tilt_max_rad": 0.0}
        state.setdefault("support_contacts", {"pairs": [], "unreadable_steps": 0})  # from run()'s settle steps
        raised_bearing_ns_ = raised_job_.min_bearing_impulse_ns(args.lift_plan_record["load_kg"],
                                                                world.get_physics_dt())

    def raised_fork_load_state():
        return raised_job_.fork_load_state(raised_io_["pairs"], min_bearing_ns=raised_bearing_ns_)

    raised_tilt_ = raised_origin_ = None
    if raised_plan_ is not None and args.use_perception:
        # A2b plan 2.3: every physics step's chassis roll and pitch from the first one (the settle's rows first);
        # the counts of what the 0.05 deg limit (an Isaac-scene value, not a real-truck threshold) dropped or ended
        raised_tilt_ = raised_job_.TiltWindow()
        for tick_s_, roll_s_, pitch_s_ in state.get("raised_tilt_settle", []):
            raised_tilt_.push(tick_s_, roll_s_, pitch_s_)
        raised_tilt_tick_ = {"tick": -1}
        raised_origin_ = raised_job_.origin_reference(args.forklift_urdf)
        state["raised_tilt"] = {"limit_rad": raised_job_.TILT_LIMIT_RAD, "window_ticks": raised_job_.TILT_WINDOW_TICKS,
                                "drive_frames": 0, "drive_frames_skipped": 0,
                                # the run's largest tilt, the settle's rows included (Codex A2b-2 r1 P3)
                                "run_max_rad": max((float(math.acos(max(-1.0, min(1.0, math.cos(r_) * math.cos(p_)))))
                                                    for _, r_, p_ in state.get("raised_tilt_settle", [])), default=0.0)}
        # the captures' windows apart from the counts the physics steps write (the step watch's key)
        state["raised_tilt_captures"] = []

    def raised_tilt_port():
        """The window at the last physics step's tick, with that tick and its verdict (a recorded port in a boundary
        run: the physics steps that fill the window do not run in a replay)."""
        window_ = raised_tilt_.window(raised_tilt_tick_["tick"])
        window_["tick"] = raised_tilt_tick_["tick"]
        window_["exceeded"] = raised_job_.tilt_exceeds(window_)
        return window_

    if boundary is not None and raised_plan_ is not None:
        from forklift_core.mission.boundary_record import recorded_function as raised_recorded_

        # A2b plan 2.8 / 2.3: the load state and the tilt window as recorded ports, so a replay without physics
        # reads what the run read (A2a's lambda read a contact variable no record held)
        raised_fork_load_state = raised_recorded_(raised_fork_load_state, "SimTruth", "fork_load_state", boundary)
        if raised_tilt_ is not None:
            raised_tilt_port = raised_recorded_(raised_tilt_port, "SimTruth", "tilt_window", boundary)

    def raised_tilt_read(kind_):
        """A capture's window (``kind_`` far / near), counted in state["raised_tilt"] outside the port (a replay counts
        the same); a test-only tilt injection forces the first window of its kind over the limit, outside the port."""
        window_ = raised_tilt_port()
        if getattr(args, "raised_inject", None) in ("far_tilt", "near_tilt"):
            window_ = raised_job_.inject_tilt(window_, args.raised_inject, kind_, state["raised_inject"]["fired"])
        state["raised_tilt_captures"].append({"tick": window_["tick"], "max_tilt_rad": window_["max_tilt_rad"],
                                              "exceeded": window_["exceeded"],
                                              **({"injected": window_["injected"]} if "injected" in window_ else {})})
        return window_

    def pallet_held_(z_) -> bool:
        """The drop check's condition: over 4 cm on a floor job; on a raised job where the blade tops hold it -- a
        pallet left on a 0.14 m support is over 4 cm (lift-height plan 2.4)."""
        if raised_plan_ is None:
            return bool(z_ > 0.04)
        return bool(raised_job_.loaded_on_forks(z_, float(robot.get_joint_positions()[lift_index[0]]),
                                                raised_plan_.contact_offset_m))

    def raised_stand_sample(t_):
        """The stand window's sample (plan 2.3, a truth run): this physics state's speed and yaw rate as one pair,
        and whether the wheel output the last physics step ran on was zero."""
        b_, q_ = robot.get_world_pose()
        yaw_ = yaw_and_tilt(q_)[0]
        v_ = robot.get_linear_velocity()
        return RaisedStandSample_(stamp_s=float(t_), speed_mps=float(v_[0] * math.cos(yaw_) + v_[1] * math.sin(yaw_)),
                                  yaw_rate_radps=float(robot.get_angular_velocity()[2]),
                                  wheels_zero=bool(raised_io_["wheels_zero"]),
                                  pose=(float(b_[0]), float(b_[1]), float(yaw_)))

    def raised_support_gaps_m(b_=None, q_=None, *, margin_m):
        """Each support's gap from the blades' sweep over the lift's travel, at the body's present pose (Codex A2a r4
        P2, r5 P2-1), the support's top raised by the margin asked for -- a blade just above the top that may come
        down that far before the next check counts (r7 P2); the last ones seen kept in the record."""
        if b_ is None:
            b_, q_ = robot.get_world_pose()
        gaps_ = {n_: raised_job_.blade_sweep_gap_m(b_, q_, raised_blades_, r_, raised_tops_[n_] + float(margin_m),
                                                   z_lo_m=raised_blade_z_[0], z_hi_m=raised_blade_z_[1])
                 for n_, r_ in raised_rects_.items()}
        state["raised_support_gaps_m"] = {"phase": ms.phase, "gaps_m": gaps_}
        return gaps_

    def raised_tips_outside_face_m():
        """Plan 2.3, 2.4: both tips outside the pallet's entry face and, where the scene names supports, both blades'
        whole footprints off each support's rectangle (Codex A2a r1 P2-3, r2 P2-2), each against its own clearance
        (``raised_job.stand_tips_m``, r3); the gaps last seen are kept in the record."""
        b_, q_ = robot.get_world_pose()
        p_, pq_ = pallet.get_world_pose()
        yaw_ = yaw_and_tilt(q_)[0]
        gaps_ = raised_support_gaps_m(b_, q_, margin_m=raised_job_.SUPPORT_SWEEP_CLEAR_M)
        return raised_job_.stand_tips_m(
            raised_job_.tips_outside_face_m(b_[:2], yaw_, raised_blades_, p_[:2], yaw_and_tilt(pq_)[0],
                                            geometry.pallet_depth_m), gaps_.values())

    def raised_surface_evidence():
        if raised_tilt_ is None:
            return raised_job_.support_evidence(pallet.get_world_pose()[0], raised_plan_.pick_m, raised_pick_rect_)
        # A2b plan 2.4: the adopted far attempt's raw reference, its capture and the near inheritance, with the
        # target the truck now drives to (planning_pickup, after fusion and the near correction)
        pickup_ = pocket["planning_pickup"]
        verdict_, _ = raised_job_.perception_evidence(state, state["observation_attempts"],
                                                      (float(pickup_.x_m), float(pickup_.y_m)), raised_pick_rect_,
                                                      raised_plan_.pick_m)
        return verdict_

    def raised_insert_sweep_clearance_m():
        """Plan 2.1: the blades' sweep along the planned insertion at the measured lift, against the pallet's 3D
        pose -- the box check at every 5 mm of the insert path, the largest clearance it passes everywhere. Each pose
        carries the truck's present roll and pitch (Codex A2a r1 P2-3)."""
        b_, bq_ = robot.get_world_pose()
        p_, pq_ = pallet.get_world_pose()
        lift_ = float(plant.sample().lift_m)
        poses_ = raised_job_.sweep_poses(paths["insert"].poses, -abs(args.rear_axle_offset_m))
        return raised_job_.clearance_m(lambda c_: any(
            insertion_geometry.forbidden_contacts((x_, y_, float(b_[2])), raised_job_.with_yaw(bq_, yaw_), lift_,
                                                  p_, pq_, clearance_m=c_) for x_, y_, yaw_ in poses_))

    def raised_fork_pocket_clearance_m():
        b_, q_ = robot.get_world_pose()
        p_, pq_ = pallet.get_world_pose()
        lift_ = float(plant.sample().lift_m)
        return raised_job_.clearance_m(lambda c_: bool(insertion_geometry.forbidden_contacts(
            b_, q_, lift_, p_, pq_, clearance_m=c_)))

    def steering_position_():
        sample_ = plant.sample(t)  # P0-4 4b: one joint read, its array kept for the slip watch
        joints_tick_["q"] = sample_.raw_joints
        joints_tick_["t"] = t  # the tick it was read in: the lift's reach covers the physics since (round 3 P2)
        return sample_.steering

    def raised_inject_pallet_z():
        """A2b-2 test only (``loaded_core``): the pallet read at the pick surface during the lift, so the core's lift
        verdict ends the run as not lifted with the load on the forks; outside the lift, the truth as always."""
        z_ = raised_job_.inject_pallet_z(ppos[2], args.raised_inject, ms.phase, raised_plan_.pick_m)
        if z_ != ppos[2] and args.raised_inject not in state["raised_inject"]["fired"]:
            state["raised_inject"]["fired"].append(args.raised_inject)
        return z_

    core = MissionCore(
        ms, state=state, obstacle=obstacle, slam=slam, pocket=pocket, paths=paths, trackers=trackers,
        geometry=geometry, settings=settings, pallet_geometry=args.pallet_geometry_loaded,
        hooks=SimpleNamespace(
            echo=lambda text: print(text, flush=True), record_json=record_json, snapshot=snapshot, require=require,
            slam_odom_base=slam_odom_base,
            slam_error=slam_error, fork_blades=lambda: read_fork_blades_m(args.forklift_urdf),
            # M-a1 slice 2. Truth (the plan's SimTruth list): the loop's own samples, read when called.
            insertion_measured=lambda: insertion_geometry.insertion_measures(
                base, q, float(robot.get_joint_positions()[lift_index[0]]), ppos, pq, geometry.pallet_depth_m),
            truth_relative_yaw=lambda: yaw_and_tilt(q)[0] - yaw_and_tilt(pq)[0],
            pallet_z=((lambda: ppos[2]) if getattr(args, "raised_inject", None) != "loaded_core"
                      else raised_inject_pallet_z),
            # lift-height plan (A2): a raised job's -- a floor job never calls them
            stand_sample=lambda t_: raised_stand_sample(t_), tips_outside_face_m=lambda: raised_tips_outside_face_m(),
            surface_evidence=lambda: raised_surface_evidence(),
            insert_sweep_clearance_m=lambda: raised_insert_sweep_clearance_m(),
            fork_pocket_clearance_m=lambda: raised_fork_pocket_clearance_m(),
            fork_load_state=lambda: raised_fork_load_state(),
            raised_tilt_window=lambda: raised_tilt_read("near"),
            pallet_tilt_rad=lambda: raised_job_.tilt_rad(pallet.get_world_pose()[1]),
            lift_position=lambda: plant.sample().lift_m,  # P0-4 4b
            truth_rear=lambda: truth_rear,
            # defined further down run()
            slam_rear=lambda t_: slam_rear(t_),
            # M-a1 slice 3a: ports read when called (the recorded planners and wall clock when recording).
            wall=lambda: time.monotonic(), grid_world=lambda sc: grid_world(sc),
            grid_kwargs=lambda *a, **k: grid_kwargs(*a, **k),
            # the transport planners plan with the run's exit prefix (docs/plans/2026-10-22-riibotics-trailer-exit.md),
            # and the core reads it for the permission over the prefix
            plan_transport_leg=lambda *a, **k: plan_transport_leg(
                *a, **k, **({} if transport_exit is None else {"exit_prefix": transport_exit})),
            exit_prefix=transport_exit,
            plan_return_leg=lambda *a, **k: plan_return_leg(*a, **k),
            path_record=path_record,
            write_paths=lambda: (args.output / "paths.json").write_text(record_json(state["paths"], indent=2) + "\n"),
            # M-a1 slice 3b: truth (SimTruth list) and the permission's diagnostics dump.
            truth_speed=lambda: tick_vars.truth_speed, truth_velocity=lambda: velocity,
            # sim-to-real 4d-1: the safety speed -- the simulation's is the true speed exactly (the real truck's: encoders)
            safety_speed=lambda: SafetySpeed.exact(tick_vars.truth_speed),
            save_npz=save_npz_at_output,
            # M-a1 slice 3c: the blocked replan's releases, planners and recovery helpers (read when called).
            plan_observation_leg=lambda *a, **k: plan_observation_leg(*a, **k),
            plan_transport=lambda *a, **k: plan_transport(
                *a, **k, **({} if transport_exit is None else {"exit_prefix": transport_exit})),
            final_straight_prefix=lambda *a: final_straight_prefix(*a),
            same_path=same_path, path_stats=path_stats,
            # M-a1 slice 4a: the follower rules' helpers and the cusp heading holds (built further down run()).
            dump_tracking=lambda reason, tracking_: dump_tracking(reason, tracking_),
            cusp_holds=lambda: cusp_holds,
            now_s=lambda: world.current_time - initial_time,
            show_path=lambda path, label, color: isaac.add_path_display(stage, path, label, color),
            set_rear=set_rear,
            # M-a1 slice 4a-iii: the cusp helpers (built further down run()) and truth.
            cusp_monitor=lambda: cusp_monitor, cusp_heading_motion=lambda v: cusp_heading_motion(v),
            truth_yaw_rate=lambda: robot.get_angular_velocity()[2],
            # M-a1 slice 6a: the cusp rules' ports -- the loop's load state and control speed (read when
            # called), the held steering and the standing test (Vehicle reads; truth without SLAM).
            loaded=lambda: loaded, signed_speed=lambda: signed_speed, held_kappa=lambda: held_kappa(),
            # the scene-mode replan's presteer: each front wheel's measured steering (FL, FR)
            steering_actual=lambda: np.asarray(plant.sample().steering, dtype=float),  # 4b
            cusp_standing=lambda: cusp_standing(),
            # M-a1 slice 6b: the docking's ports -- the loop's control and true pose, the world clock and stage,
            # the truth obstacles its dry run checks (SimTruth), the recorded planners and the LiDAR geometry.
            rear=lambda: tick_vars.rear, world=lambda: world, stage=lambda: stage,
            truth_obstacles=lambda: obstacles if session_extra_["fn"] is None else obstacles + session_extra_["fn"](),
            dock=lambda *a, **k: dock(*a, **k),
            plan_docking_reapproach=lambda *a, **k: plan_docking_reapproach(*a, **k),
            add_path_display=lambda *a: isaac.add_path_display(*a),
            laser_mount=lambda: laser_mount, beam_angles=lambda: beam_angles,
            time_module=lambda: time,
            # M-a1 slice 4b: the video overlay's text (a Sink), the tracker config record.
            set_inset=set_inset,
            # M-a1 slice 4b-iv: the evaluation records, the planning target (truth under oracle), Sinks.
            record_capture_evaluation=record_capture_evaluation, set_inset_estimate=set_inset_estimate,
            # docs/plans/2026-10-28-adoption-zone-check.md section 8: the mission's pallet truth kept with each adoption
            # check for the evaluation (read only while the check is on; the decision never uses it)
            adoption_truth=lambda: tuple(float(v) for v in np.asarray(pallet.get_world_pose()[0], dtype=float)[:2]),
            planning_target=lambda target_: G2.planning_target(args.planning_target, target_, scenario.pickup),
            export_scene=lambda: isaac.export_scene(),
            # M-a1 slice 4b-v: the near capture's straight, its acceptance and what it installs.
            set_inset_status=set_inset_status,
            straight_from_pose=lambda *a, **k: straight_from_pose(*a, **k),
            bicycle_rollout=lambda *a, **k: bicycle_rollout(*a, **k),
            build_pocket_check=lambda *a: build_pocket_check(*a), near_tracker_config=near_tracker_config,
            near_tracker_create=near_tracker_create, near_fork_geometry=near_fork_geometry,
            # M-a1 slice 4b-i: the capture port (recorded when recording; built further down run()), the detector
            # port and the capture's dumps.
            perception_capture=lambda: perception_capture, detect_pockets=lambda *a, **k: detect_pockets(*a, **k),
            detect_pockets_expected=lambda *a, **k: detect_pockets_expected(*a, **k),
            save_capture=save_capture,
            # The far recognition's decision (--recognition far), None otherwise.
            far_recognition=far_recognition_hook if far_runtime is not None else None,
            far_recognition_zone=far_recognition_zone_hook if far_runtime is not None else None,
            # M-a1 slice 5: the release at a stop, the measured steering.
            steering_position=steering_position_,
            # M-a1 slice 6d: the near field's mission side (near_tick, the correction redraws, installs, retry).
            steering_command=lambda: tick_vars.steering_command, correction_grid=lambda *a: correction_grid(*a),
            redraw_docking=lambda *a, **k: redraw_docking(*a, **k),
            redraw_docking_traced=lambda *a, **k: redraw_docking_traced(*a, **k), tracking_frame=near_tracking_frame,
        ),
        near=near,
        options=SimpleNamespace(near_tracking_stop_at=args.near_tracking_stop_at, d7_docking=args.d7_docking,
                                # lift-height plan 3.2: a raised job's frozen plan only (the core reads it by getattr)
                                **({} if raised_plan_ is None else {"lift_plan": raised_plan_}),
                                dwells=dwells, safety_stops=safety_stops, home_rear=scenario.start_rear,
                                grid_planning=grid_planning, return_turnaround=args.return_turnaround,
                                pickup_prior=getattr(args, "layout", "bay") == "scene",
                                planner_config=planner_config, travel_config=travel_config, scenario=scenario,
                                # the loaded curvature rule's configs (None: off, the core uses the run's own)
                                loaded_planner_config=loaded_planner_config, loaded_travel_config=loaded_travel_config,
                                return_to_pose=return_to_pose, obstacle_act=args.obstacle_act,
                                pocket_check=args.pocket_check, mid_still_decel_mps2=MID_STILL_DECEL_MPS2,
                                pickup_bounds=pickup_bounds, mission_stages=mission_stages,
                                observation_waypoints=args.observation_waypoints, backoff_m=BACKOFF_M,
                                backoff_speed_mps=BACKOFF_SPEED_MPS, backoff_per_leg=BACKOFF_PER_LEG,
                                escape_per_leg=ESCAPE_PER_LEG, cusp_heading_hold_phases=CUSP_HEADING_HOLD_PHASES,
                                max_cusp_replans=max_cusp_replans, cusp_stop_needed=cusp_stop_needed,
                                # docs/plans/2026-10-31-return-cusp-replan.md D1: 0 (off) in a record from before it
                                return_cusp_replans=int(getattr(args, "return_cusp_replans", 0)),
                                cusp_stop_yaw_rate_radps=cusp_stop_yaw_rate_radps,
                                cusp_heading_hold_position_m=CUSP_HEADING_HOLD_POSITION_M,
                                cusp_heading_hold_rad=CUSP_HEADING_HOLD_RAD,
                                observe_replans_per_leg=OBSERVE_REPLANS_PER_LEG, dwell_d_end_m=dwell_d_end_m,
                                # docs/plans/2026-10-26-observe-start-backoff.md: off in a record from before the option
                                observe_start_backoff=getattr(args, "observe_start_backoff", "off"),
                                # docs/plans/2026-11-17-goal-band-and-cusp-retry.md A and B: off in a record from before them
                                goal_creep_band=getattr(args, "goal_creep_band", "off"),
                                # plan 2026-12-10-sim-real-defects 3.1: off in a record from before it
                                steer_play_learn=getattr(args, "steer_play_learn", "off"),
                                cusp_replan_retry=getattr(args, "cusp_replan_retry", "off"),
                                # docs/plans/2026-11-02-near-leg-end-stand-c2.md: off in a record from before the option
                                near_end_stand=getattr(args, "near_end_stand", "off"),
                                # docs/plans/2026-11-13-k1-near-loose-arrival.md: None in a record from before it
                                near_observe_arrival=near_observe_arrival_of(args),
                                # docs/plans/2026-10-27-return-start-withdraw-extension.md R1: 0 (off) in a record from
                                # before the option
                                return_start_backoff_m=return_start_backoff_m_of(args),
                                # docs/plans/2026-11-02-return-start-backoff-boxed.md D1: off before the option
                                return_start_backoff_boxed=getattr(args, "return_start_backoff", "off") == "boxed",
                                observe_arrival_m=OBSERVE_ARRIVAL_M, observe_arrival_yaw_rad=OBSERVE_ARRIVAL_YAW_RAD,
                                # a recorded run's arguments may predate the diagnostic (the replay gate)
                                **({} if getattr(args, "diag_return_stall_budget", None) is None
                                   else {"return_stall_budget": int(args.diag_return_stall_budget)}),
                                speeds=speeds, repeat_captures=args.repeat_captures,
                                repeat_at_attempt=args.repeat_at_attempt, extra_views=args.extra_views,
                                near_inject=args.near_inject, near_inject_lateral_m=args.near_inject_lateral_m,
                                near_inject_yaw_rad=args.near_inject_yaw_rad, initial_time=initial_time,
                                adapter=adapter if args.use_perception else None, near_tracking=near_tracking,
                                near_capture_box_yaw_rad=args.near_capture_box_yaw_rad,
                                approach_straight_speed_mps=args.approach_straight_speed_mps,
                                near_capture_redraw=args.near_capture_redraw, G2=G2, yaw_and_tilt=yaw_and_tilt,
                                # Plan 2026-10-22 (Codex implementation round 1 P2): a boundary record's restored
                                # Namespace from before these options has neither; it ran at the defaults.
                                near_capture_redraw_lateral_m=getattr(args, "near_capture_redraw_lateral_m", 0.05),
                                near_capture_expected=getattr(args, "near_capture_expected", "off"),
                                near_capture_lower=getattr(args, "near_capture_lower", "gate"),
                                # docs/plans/2026-11-06-near-capture-plane-refit.md: the frozen call in a record from
                                # before the options
                                near_capture_refit=int(getattr(args, "near_capture_refit", 0)),
                                near_capture_ransac_iterations=int(getattr(args, "near_capture_ransac_iterations", 200)),
                                near_recapture_gap_m=getattr(args, "near_recapture_gap_m", None),  # C3 (2026-10-27 T2)
                                # docs/plans/2026-10-28-adoption-zone-check.md: off in a record from before the option;
                                # a live mission replaces the rectangle with its own at each adoption
                                adoption_zone_check=getattr(args, "adoption_zone_check", "off"),
                                adoption_zone_margin_m=getattr(args, "adoption_zone_margin_m", 0.30),
                                adoption_zone=adoption_zone_first,
                                # docs/plans/2026-10-28-far-target-binding.md F1: off in a record from before the option
                                far_capture_expected=getattr(args, "far_capture_expected", "off"),
                                docking_acceptance=getattr(args, "docking_acceptance", "information"),
                                # docs/plans/2026-11-04-line2-delivery-robustness.md: off in a record from before them
                                docking_degenerate_continue=getattr(args, "docking_degenerate_continue", "off"),
                                inject_round1_degenerate=getattr(args, "inject_round1_degenerate", False),
                                # P6 (2026-10-23 plan): a record from before the option ran without the trigger.
                                permit_stop_replan=getattr(args, "permit_stop_replan", "off"),
                                start_band_release=getattr(args, "start_band_release", "off"),
                                # docs/plans/2026-10-25-escape-start-release.md: off in a record from before the option
                                escape_start_release=getattr(args, "escape_start_release", "off"),
                                # docs/plans/2026-10-27-escape-presteer.md D2: off in a record from before the option
                                escape_presteer=getattr(args, "escape_presteer", "off"),
                                # docs/plans/2026-10-28-exit-prefix-extract-rules.md: off in a record from before it
                                exit_prefix_exempt=getattr(args, "exit_prefix_exempt", "off"),
                                # leg-failures B1/B2: a record from before the options ran without the caps
                                d7_reapproach_curvature_inv_m=getattr(args, "d7_reapproach_curvature_inv_m", None),
                                d7_reapproach_cruise_mps=getattr(args, "d7_reapproach_cruise_mps", None),
                                # re-approach hold plan H1: a record from before the option ran without the hold
                                d7_reapproach_hold=getattr(args, "d7_reapproach_hold", "off"),
                                # docs/plans/2026-10-25-low-clearance-guard.md: off in a record from before the option.
                                low_clearance_guard=getattr(args, "low_clearance_guard", "off"),
                                # diagnostic dumps (docs/validation/2026-11-09-live-riib-v2-lifecycle4-confirmation.md)
                                occupied_dumps=bool(getattr(args, "occupied_dumps", False)),
                                restart_confirm_scans=int(getattr(args, "restart_confirm_scans", 0) or 0),
                                low_clearance_margin_m=getattr(args, "low_clearance_margin_m", 0.05),
                                low_clearance_deviation_m=getattr(args, "low_clearance_deviation_m", 0.02),
                                low_clearance_unloaded_shape=unloaded_shape,
                                near_drop_frames_from_m=args.near_drop_frames_from_m,
                                planning_target=args.planning_target,
                                perception_max_attempts=args.perception_max_attempts,
                                rear_axle_offset_m=args.rear_axle_offset_m,
                                pallet_prior_loaded=args.pallet_prior_loaded,
                                depth_quantize_mm=args.depth_quantize_mm, drive_geometry=drive_geometry,
                                command_accel_mps2=COMMAND_ACCEL_MPS2, dt=dt, pickup_zone=pickup_zone,
                                tracker_profile=args.tracker_profile, DOCKING_RETRY=DOCKING_RETRY,
                                ROUND2_KEEP_M=ROUND2_KEEP_M, **bottom_deck_options(),
                                **({} if insert_depth_box is None else {"insert_depth_check": args.insert_depth_check})),
    )
    if insert_depth_box is not None:
        # stage B2a: the core's view of the last scan (read at the insert's start and end only)
        core.hooks.insert_depth_last_scan = lambda: {
            "scan": insert_depth_box["scan"], "odom_now": tuple(float(v) for v in slam["odom_rear"]),
            "period_s": 1.0 / int(lidar_config["rate_hz"]),
            "mount": (abs(args.rear_axle_offset_m) + float(laser_mount.xyz_m[0]), float(laser_mount.xyz_m[1]),
                      float(laser_mount.yaw_rad))}
    # M-a3 (docs/plans/2026-10-16-m-a3-mission-commands.md E1): the batch run submits its scenario's mission itself,
    # outside the loop -- the default path is a run with this one submit and no command in any tick.
    # The schedule of a --mission-commands run (plan E2); None without one, and then nothing below applies a command.
    mission_schedule = list(args.mission_schedule) if getattr(args, "mission_schedule", None) is not None else None
    mission_stop_kinds = list(getattr(args, "mission_stop_kinds", None) or [])
    # M-a3 (plan E8): the safety state for the arbiter, one JSON line per control tick, written through an open file
    # (not the observed Path writers -- no new recorded effect) and only by a run with a schedule.
    safety_file = (Path(args.output) / "mission_safety.jsonl").open("w") if mission_schedule is not None else None

    def stop_kind_at(time_s: float) -> str:
        """M-a3 (plan E7): the stop kind the schedule gives at loop time ``time_s`` (the arbiter's, later)."""
        for start_, end_, kind_ in mission_stop_kinds:
            if start_ <= time_s < end_:
                return kind_
        return "none"

    # M-a4 (plan D7): the scenario's pallet and destination are the targets list; the submit names them.
    # Persistent console plan D3: the allowed pallet shapes (an unknown size is bounded by the largest) -- the two the
    # assignment requires and the run's own.
    from forklift_core.perception.pallet_geometry import load_pallet_geometry as load_shape_

    repo_ = Path(__file__).resolve().parents[2]
    for shape_path_ in {repo_ / "config/pallet_geometry_epal6.yaml", repo_ / "config/pallet_geometry_t11_06.yaml",
                        Path(args.pallet_geometry).resolve()}:
        if shape_path_.exists():
            shape_ = load_shape_(shape_path_)
            core.targets.add_shape(shape_path_.stem, float(shape_.overall_depth_m), float(shape_.overall_width_m))
    if session is not None:  # plan 2026-10-22-rigid-session-pallets 2.5: every pallet and slot of the session
        from scene_file import register_session

        register_session(core.targets, session, kind=Path(args.pallet_geometry).stem,
                         depth_m=float(args.pallet_geometry_loaded.overall_depth_m),
                         width_m=float(args.pallet_geometry_loaded.overall_width_m), live=True)
    else:
        core.targets.add_pallet("P-1", Path(args.pallet_geometry).stem, MissionTargetPose(
            float(scenario.pickup.x_m), float(scenario.pickup.y_m), float(scenario.pickup.yaw_rad)),
            depth_m=float(args.pallet_geometry_loaded.overall_depth_m),  # the console draws it (C3)
            width_m=float(args.pallet_geometry_loaded.overall_width_m),
            # plan D3: live, D-0 is this place by definition (registered from the same pickup, the spawn checked 5 mm)
            at="D-0" if getattr(args, "live", False) else None)
        core.targets.add_destination("D-1", MissionTargetPose(
            float(scenario.destination.x_m), float(scenario.destination.y_m), float(scenario.destination.yaw_rad)))
    if getattr(args, "live", False) and session is None:
        # Persistent console plan D2/D3: the first pallet's own place is a destination too (live only: a batch run's
        # targets revision stays as it was).
        core.targets.add_destination("D-0", MissionTargetPose(
            float(scenario.pickup.x_m), float(scenario.pickup.y_m), float(scenario.pickup.yaw_rad)))
    if not getattr(args, "live", False):  # M-c: live, the operator submits (a record from before M-c has no flag)
        core.commands.queue(MissionSubmit("P-1", "D-1", core.targets.revision))
        core.commands.apply(0.0)
        core.commands.start()
    transition = core.transition

    def held_kappa() -> float:
        """The curvature the wheels actually hold, from the steering joints."""
        # P0-4 4b: the plant's measured steering through the core's kinematics (the simulation's: the same mean of
        # the two wheels' curvatures, bit for bit)
        return core.kinematics.held_curvature(plant.sample().steering)

    # Plan cusp position stall v7 (docs/plans/2026-10-04-lidar-obstacle-map.md): the stall machine
    # (forklift_core.control.cusp_stall) and the checks it needs from this world.
    cusp_monitor = CUSP_STALL.CuspStallMonitor(state["cusp_stalls"])

    def cusp_standing() -> bool:
        """The stop decision the cusp rules use: SLAM's stop detector, or the planar speed and yaw rate."""
        if slam is not None:
            return bool(slam["stop_now"])
        return (
            float(np.linalg.norm(robot.get_linear_velocity()[:2])) <= trackers[ms.phase].config.stop_speed_mps
            and abs(float(robot.get_angular_velocity()[2])) <= cusp_stop_yaw_rate_radps
        )

    def cusp_heading_motion(signed_speed_now) -> dict:
        """Speed, steering and pose at this tick, for the cusp heading hold records (fix A): the
        speed and rear pose control used (under SLAM the tracker speed and the estimate) beside the
        measured speed and the true rear pose (Codex fix A implementation review 2 P3)."""
        return {"control_speed_mps": float(signed_speed_now),
                "measured_speed_mps": float(np.dot(robot.get_linear_velocity()[:2], tick_vars.forward)),
                "truth_rear": np.asarray(truth_rear, dtype=float).tolist(),
                "steering_command_rad": np.asarray(tick_vars.steering_command, dtype=float).tolist(),
                "steering_actual_rad": np.asarray(plant.sample().steering, dtype=float).tolist()}  # 4b

    cusp_holds = CUSP_HOLD.CuspHeadingHolds(state)  # fix A's hold records

    try:
        if args.video:
            encoder = subprocess.Popen(
                [
                    "ffmpeg",
                    "-nostdin",
                    "-n",
                    "-loglevel",
                    "error",
                    "-f",
                    "rawvideo",
                    "-pix_fmt",
                    "rgb24",
                    "-s",
                    "1280x720",
                    "-r",
                    str(args.fps),
                    "-i",
                    "-",
                    "-an",
                    "-c:v",
                    "libx264",
                    "-preset",
                    video_preset_of(args),
                    "-threads",
                    "2",
                    "-crf",
                    "20",
                    "-pix_fmt",
                    "yuv420p",
                    "-movflags",
                    "+faststart",
                    str(args.output / "transport.mp4"),
                ],
                stdin=subprocess.PIPE,
            )
        if args.robot_camera:
            size = (perception_calibration.width, perception_calibration.height)
            for name in ("rgb", "depth"):
                extra_encoders[name] = open_encoder(
                    args.output / f"camera_{name}.mp4", *size, args.fps, video_preset_of(args)
                )
        if args.extra_views or getattr(args, "frame_log", False):
            frame_log = (args.output / "frames.jsonl").open("w", encoding="utf-8")
        if args.extra_views:
            for name in args.extra_views:
                height = 480 if name == "perception" else 720
                extra_encoders[name] = subprocess.Popen(
                    [
                        "ffmpeg",
                        "-nostdin",
                        "-n",
                        "-loglevel",
                        "error",
                        "-f",
                        "rawvideo",
                        "-pix_fmt",
                        "rgb24",
                        "-s",
                        f"1280x{height}",
                        "-r",
                        str(args.fps),
                        "-i",
                        "-",
                        "-an",
                        "-c:v",
                        "libx264",
                        "-preset",
                        video_preset_of(args),
                        "-threads",
                        "2",
                        "-crf",
                        "20",
                        "-pix_fmt",
                        "yuv420p",
                        "-movflags",
                        "+faststart",
                        str(args.output / f"view_{name}.mp4"),
                    ],
                    stdin=subprocess.PIPE,
                )
        ms.last_tracking = None

        def dump_tracking(reason: str, tracking) -> None:
            # The run aborts right after this, before the next sample; keep what
            # the G2b diagnosis needs (closeout plan, G2b ㉮).
            tracker = trackers[ms.phase]
            path = paths[ms.phase]
            directions = np.asarray(path.directions)
            cusps = [
                int(i)
                for i in range(1, len(directions) - 1)
                if directions[i + 1] != directions[i]
            ]
            final = int(len(path.poses) - 1)
            record = {
                "reason": reason,
                "phase": ms.phase,
                "time_s": t,
                "phase_started_s": ms.phase_started,
                "loop_step": step,
                "config": asdict(tracker.config),
                "rear_pose": tick_vars.rear.tolist(),
                "signed_speed_mps": signed_speed,
                "steering_command_rad": tick_vars.steering_command.tolist(),
                "steering_actual_rad": np.asarray(
                    robot.get_joint_positions()[steers], dtype=float
                ).tolist(),
                "cusp_indices": cusps,
                "final_index": final,
                "path_length_m": float(path.length_m),
                "path": path_record(path),
                "tracking": None if tracking is None else asdict(tracking),
            }
            # The leg being driven, as the tracker itself holds it (its errors
            # refer to this endpoint): private state, read only for the record.
            leg = int(tracker._leg)
            endpoint = int(tracker._leg_ends[leg])
            record.update(
                leg=leg,
                leg_end_index=endpoint,
                leg_end_is_cusp=endpoint != final,
                remaining_to_leg_end_m=float(
                    tracker._distance[endpoint] - tracker._progress
                ),
                remaining_to_path_end_m=float(
                    tracker._distance[-1] - tracker._progress
                ),
            )
            state["tracking_failure"] = record

        def write_video_frame(stamp: float) -> None:
            """One video frame per fps tick of physics, capture steps included
            (SLAM plan v3.1: frames match the run length)."""
            frame_sync.sync(camera, world.render, world.current_time)  # deterministic run only (D1)
            frame = camera.get_current_frame()
            rgba = frame_sync_rgba(camera)  # the frame's own rgba when deterministic
            # get_rgba reads the RGB annotator directly. The SDK's cached
            # frame metadata can lag; retain it for audit without treating
            # its timestamp as a control or image-acquisition failure.
            require(
                rgba is not None and rgba.shape == (720, 1280, 4),
                "Camera did not produce RGB",
            )
            # the planned paths drawn before the inset, so the panel stays clear; the inset is the perception camera's
            # own picture and shows no line (plan 2026-11-14-path-display-perception-leak 2)
            video_rgb = path_overlay.compose(rgba[:, :, :3], camera)
            if args.camera_inset:
                # Pose after this render step, so outline and picture agree;
                # under SLAM feedback the pose the robot believes.
                now_base, now_q = annotation_pose()
                now_yaw, _ = yaw_and_tilt(now_q)
                live = frame_sync_rgba(perception_camera)
                if live is None or live.ndim != 3 or live.size == 0:
                    live = None
                video_rgb = inset.compose_frame(
                    video_rgb,
                    inset.render_inset(
                        live,
                        phase=ms.phase,
                        current_pose=(
                            float(now_base[0]),
                            float(now_base[1]),
                            now_yaw,
                        ),
                        estimate=inset_estimate,
                        status=inset_status,
                        detail=inset_detail,
                        fork_tip_x_m=args.axle_to_fork_tip_m
                        - abs(args.rear_axle_offset_m),
                        font_path=inset_font,
                    ),
                )
            encoder.stdin.write(
                np.ascontiguousarray(video_rgb, dtype=np.uint8).tobytes()
            )
            if args.robot_camera:
                record_robot_camera_frame(
                    perception_display if perception_display is not None else perception_camera,
                    perception_calibration,
                    extra_encoders,
                    video_frames,
                    video_frames_module,
                    inset,
                    stamp=stamp,
                    phase=ms.phase,
                    state=state,
                    pose=annotation_pose(),
                    estimate=inset_estimate,
                    fork_tip_x_m=args.axle_to_fork_tip_m
                    - abs(args.rear_axle_offset_m),
                    overview=camera,
                    bounds=scenario.bounds,
                    deterministic=bool(args.deterministic),
                )
                if slam is not None:
                    # The map panel may show only maps the bridge recorded
                    # after a scan id below this one (received before it).
                    video_frames[-1]["slam_last_scan_id"] = slam["scan_id"] - 1
                    video_frames[-1]["slam_mode"] = slam["tracker"].mode
            if obstacle is not None:
                # The frame's own sim time: a live session draws frames before the main loop binds its tick time
                record_video_overlay(stamp)
            state["frames"] += 1
            if args.extra_views:
                for name in args.extra_views:
                    view_camera = extra_cameras[name]
                    view_rgba = frame_sync_rgba(view_camera)
                    expected = (
                        (480, 640, 4) if name == "perception" else (720, 1280, 4)
                    )
                    require(
                        view_rgba is not None and view_rgba.shape == expected,
                        f"{name} camera did not produce RGB",
                    )
                    view_rgb = np.ascontiguousarray(
                        path_overlay.compose(view_rgba[:, :, :3], view_camera,
                                             frame_time_s=overlay_frame_time(view_camera, bool(args.deterministic))),
                        dtype=np.uint8,
                    )
                    if name == "perception":  # the planned paths on the picture half only
                        depth = view_camera.get_depth()
                        require(
                            depth is not None and depth.shape[:2] == (480, 640),
                            "Perception camera did not produce depth",
                        )
                        if depth.ndim == 3:
                            depth = depth[:, :, 0]
                        view_rgb = np.concatenate(
                            (view_rgb, MISSION_VIEWS.depth_colormap(depth)),
                            axis=1,
                        )
                    extra_encoders[name].stdin.write(view_rgb.tobytes())
            if frame_log is not None:
                write_frame_log(state["frames"] - 1)
            frame_audit.append(
                {
                    "simulation_time_s": world.current_time - initial_time,
                    "rendering_time": frame.get("rendering_time"),
                }
            )
            if state["frames"] == 1:
                snapshot("start")

        def write_frame_log(frame: int) -> None:
            """frames.jsonl: the truck's and the pallet's pose at a video frame -- or, in a run without video
            (--frame-log, riib VIDEO=off), at the tick a frame would have been, so the bundle still sees progress.
            Poses are read only; nothing is rendered."""
            frame_base, frame_q = robot.get_world_pose()
            frame_pallet, frame_pq = pallet.get_world_pose()
            frame_log.write(
                record_json(
                    {
                        "frame": frame,
                        "simulation_time_s": world.current_time - initial_time,
                        "phase": ms.phase,
                        "base_position_m": frame_base,
                        "base_orientation_wxyz": frame_q,
                        "pallet_position_m": frame_pallet,
                        "pallet_orientation_wxyz": frame_pq,
                        **({} if session is None else {"pallet_id": pallet.current}),
                        "lift_m": float(
                            robot.get_joint_positions()[lift_index[0]]
                        ),
                    }
                )
                + "\n"
            )

        silence_ = getattr(args, "live_test_scan_silence", None)  # a recorded run's args predate it
        silence_ = tuple(float(v) for v in silence_.split(":")) if silence_ else None

        def scan_silenced(stamp: float) -> bool:
            return silence_ is not None and silence_[0] <= stamp < silence_[1]

        def obstacle_scan(stamp: float, base, q, shared_raw: dict | None = None) -> None:
            """Cast the obstacle LiDARs, feed the grid, refresh the path check.

            shared_raw: the shared scan's rays and noisy ranges (plan v10, one
            LiDAR feeding SLAM and the layer) -- no second cast, no second draw.
            """
            layer = obstacle["layer"]
            loaded_now = ms.phase in ("lift", "extract", "transport", "lower")
            prefixes = (planar_lidar.SELF_PREFIX,) + (("/World/Pallet",) if loaded_now else ())
            if session is not None:
                prefixes = session_self_prefixes(loaded_now)
            started = time.monotonic()
            raw = {} if shared_raw is None else dict(shared_raw)
            for sensor in (layer.sensors if shared_raw is None else ()):
                if new_obstacles is not None and sensor.name in new_obstacles["schedule"].silenced:
                    continue
                origin, directions = planar_lidar.laser_rays_world(
                    base, q, planar_lidar.LaserMount(sensor.xyz_m, sensor.yaw_rad), layer.beam_angles
                )
                raw[sensor.name] = (
                    *planar_lidar.cast_scan_flags(origin, directions, layer.range_max_m, own_prefixes=prefixes),
                    obstacle_module.beam_limits(origin, directions, band_top_m=layer.band_top_m,
                                                band_bottom_m=layer.band_bottom_m),
                )
            cast_s = time.monotonic() - started
            yaw_now, _ = yaw_and_tilt(q)
            off = abs(args.rear_axle_offset_m)
            truth_now = (float(base[0]) - off * math.cos(yaw_now), float(base[1]) - off * math.sin(yaw_now), yaw_now)
            if slam is not None:
                odom_rear = tuple(float(v) for v in slam["odom_rear"])
                applied = slam["tracker"].applied
                correction = tuple(float(v) for v in applied[0]) if applied is not None else (0.0, 0.0, 0.0)
                current = tuple(float(v) for v in slam_rear(stamp))
            else:
                odom_rear, correction, current = truth_now, (0.0, 0.0, 0.0), truth_now
            if obstacle.get("latency_layer"):
                # Latency test A (plan 2026-11-11 2.2): applied/version stay the installed snapshot's until this scan's
                # job is installed; the scan carries its own (a pending job is installed first, as add_scans would)
                layer.barrier("add_scans")
                scan_version_ = obstacle["version"] + (1 if correction != obstacle["applied"] else 0)
                scan_correction_ = correction
            else:
                if correction != obstacle["applied"]:
                    obstacle["version"] += 1
                    obstacle["applied"] = correction
                scan_version_, scan_correction_ = obstacle["version"], obstacle["applied"]
            # the correction and version this scan goes into the grid with: the exit-prefix watch places it there
            # (on only -- the call's request stays as every recorded run made it otherwise)
            layer.add_scans(stamp, raw, odom_rear=odom_rear, loaded=loaded_now,
                            **({"correction": scan_correction_, "version": scan_version_}
                               if getattr(args, "exit_prefix_exempt", "off") == "on" else {}))
            obstacle["last_stamp"] = float(stamp)
            obstacle["last_raw"] = (raw, np.asarray(base, dtype=float), np.asarray(q, dtype=float))
            leg_direction = 0
            if ms.phase in trackers:
                ahead, leg_direction = trackers[ms.phase].leg_ahead()
            else:
                ahead = np.array([current])
            worker_ = layer.worker if obstacle.get("layer_worker") else None
            if worker_ is not None:
                # Real-time plan 5.28: prepared here (inputs fixed now), computed in place (delay) or on the worker
                # (thread), installed at the scan tick + k or an earlier barrier; the scan's record waits for its check.
                job_ = layer.refresh_prepare(stamp, correction, scan_version_, current_pose=current,
                                             path_ahead=ahead, loaded=loaded_now, direction=leg_direction, detach=True)
                record_ = {"stamp_s": float(stamp), "phase": ms.phase,
                           "own_beams": {n: int(np.count_nonzero(r[2])) for n, r in raw.items()},
                           "cast_wall_s": cast_s, "version": scan_version_}
                extra_ = {"stamp_s": float(stamp), "record": record_}
                if obstacle.get("latency_layer"):
                    extra_.update(correction=scan_correction_, version=scan_version_, writes=obstacle.writes,
                                  moving=bool(latency_box_["moving"]),
                                  holding=bool(slam is not None and slam["tracker"].mode == "holding"))
                worker_.submit(job_, stepper["tick"] - 1,  # the counter moved past this scan's tick already (D4)
                               extra=extra_)
                record_["total_wall_s"] = time.monotonic() - started  # the main thread's part
                return
            check = layer.refresh(
                stamp, correction, obstacle["version"], current_pose=current, path_ahead=ahead, loaded=loaded_now,
                direction=leg_direction,
            )
            obstacle["scans"].append(
                {
                    "stamp_s": float(stamp),
                    "phase": ms.phase,
                    "verified_m": check.verified_m,
                    "blocked": check.blocked,
                    "own_beams": {n: int(np.count_nonzero(r[2])) for n, r in raw.items()},
                    "cast_wall_s": cast_s,
                    "total_wall_s": time.monotonic() - started,
                    "version": obstacle["version"],
                }
            )

        def record_truth_tick(stamp_now: float, rendered: bool, now_base, now_q) -> None:
            """Plan D8b: the physics truth of one tick. A pallet read that fails is
            recorded as the reason and raised; the camera prim pose is diagnosis only."""
            try:
                pallet_pos_, pallet_q_ = pallet.get_world_pose()
            except Exception as exc:
                recorder.tick_error = f"pallet pose at {stamp_now:.4f} s: {exc!r}"
                raise
            try:  # what the renderer may read; never the truth
                camera_pos_, camera_q_ = pocket_camera.get_world_pose(camera_axes="world")
                camera_pose_ = pocket_recorder.pose7(camera_pos_, camera_q_)
            except Exception as exc:  # noqa: BLE001
                recorder.camera_pose_failed(exc)
                camera_pose_ = None
            recorder.record_tick(
                stamp_s=stamp_now, rendered=rendered, base_pose=pocket_recorder.pose7(now_base, now_q),
                lift_m=float(robot.get_joint_positions()[lift_index[0]]),
                pallet_pose=pocket_recorder.pose7(pallet_pos_, pallet_q_), camera_prim_pose=camera_pose_,
                stop_now=slam["stop_now"] if slam is not None else None,
                odom_speed_mps=slam["odom_speed"] if slam is not None else None,
                odom_yaw_rate_rps=slam.get("odom_yaw_rate") if slam is not None else None,
                applied_speed_mps=state.get("applied_command", (None, None))[0],
                applied_steering_rad=state.get("applied_command", (None, None))[1],
            )

        def far_drive_frame(tick_: int) -> None:
            """One driving frame for the far recognition: render-metadata time, pixels and instance ids. A live run
            hands its work to the far worker; a failure of its read is raised by the tick, after this step's other
            sensors (plan 2026-10-22-live-far-recognition task 9)."""
            # deterministic run only (D1); the frame holding its RGB, which a cold camera's first renders lack (video
            # off: first rendered at the first far frame -- frame_sync.sync)
            frame_sync.sync(perception_camera, world.render, world.current_time, rgb=True)
            frame_ = perception_camera.get_current_frame()
            # the sensor's own contract (its metadata): a session failure, as before (task 9; Codex impl round 1 P2)
            rendering_s_ = float(frame_["rendering_time"]) - initial_time

            def read_() -> None:
                semantic_ = frr.decode_mission_semantic(frame_.get("semantic_segmentation"))
                rgba_ = np.array(frame_sync_rgba(perception_camera), copy=True)  # the frame's own rgba when deterministic
                raw_ = np.array(perception_camera.get_depth(), copy=True)
                if raw_.ndim == 3 and raw_.shape[-1] == 1:
                    raw_ = np.squeeze(raw_, axis=-1)
                ready_ = raw_.shape == (far_intrinsics.height, far_intrinsics.width) and rgba_.ndim == 3
                depth_ = adapter.normalize_depth(raw_)[0] if ready_ else None  # the camera's first renders are empty
                applied_ = slam["tracker"].applied if slam is not None else None
                frame_args_ = (
                    tick_, rendering_s_, rgba_[:, :, :3] if ready_ else None, depth_,
                    semantic_.instance_ids if semantic_.ready else None, far_intrinsics, perception_mount,
                    tuple(float(v) for v in applied_[0]) if applied_ is not None else (0.0, 0.0, 0.0))
                if far_live is not None:
                    far_live.drive(core.commands.mission_gen, *frame_args_)
                elif raised_tilt_ is not None:
                    # A2b plan 2.3 (a): over the limit, the frame is skipped before the fit and the tracker
                    window_ = raised_tilt_.window(tick_)
                    tilt_ = {"max_tilt_rad": window_["max_tilt_rad"], "exceeded": raised_job_.tilt_exceeds(window_)}
                    state["raised_tilt"]["drive_frames"] += 1
                    state["raised_tilt"]["drive_frames_skipped"] += int(tilt_["exceeded"])
                    far_runtime.drive_frame(*frame_args_, tilt=tilt_)
                else:
                    far_runtime.drive_frame(*frame_args_)

            if far_live is not None:
                far_live.read_frame(read_)
            else:
                read_()

        session_truth_rects_ = []  # the other session pallets' outlines where they stand now (plan 2.4)
        session_truth_ids_ = []  # their ids, in the same order
        cusp_injection_ = {"done": False}  # --inject-cusp-offset-m: once per run
        observe_end_injection_ = {"done": False}  # --inject-observe-end-offset-m: once per run
        near_end_detour_ = None  # --inject-near-end-detour: once per run (plan 2026-11-03-near-end-stand-c2-injection)
        if getattr(args, "inject_near_end_detour", False):
            from near_end_detour import NearEndDetour

            size_ = getattr(args, "inject_near_end_detour_size", None)  # K1's smoke (plan 3); None: the C2 values
            near_end_detour_ = (NearEndDetour() if size_ is None else
                                NearEndDetour(*parse_bounds_pair(size_, "--inject-near-end-detour-size", (0.2, 0.3))))
        near_loose_watch_ = None  # K1 2.2: the record-only safety watch, built only with --near-observe-arrival
        if near_observe_arrival_of(args) is not None:
            from near_loose_watch import NearLooseWatch

            near_loose_watch_ = NearLooseWatch()
        if session is not None:
            from session_pallets import NeighbourGap

            session_gap = NeighbourGap()

        def session_tick_head(step_: int, t_: float) -> None:
            """Plan 2026-10-22-rigid-session-pallets 2.3-2.4, at a tick's head before its truth sample: the switch an
            adoption asked for (the leaving pallet's pose its rest pose, the far recognition's truth instance, a new
            trace evidence for a new pallet), then the other pallets: each against its rest pose (a move past 1 cm or
            0.01 rad is scene damage) and its outline where it stands, for this tick's truth checks."""
            nonlocal trace_evidence, session_truth_rects_, session_truth_ids_
            carried_ = core.cargo.pallet_id if core.cargo.relation == "carrying" else None
            switched_ = pallet.apply_pending(step_, carried_id=carried_)
            if switched_ is not None:
                old_, new_ = switched_
                pos_, q_ = pallet.handle(old_).get_world_pose()
                session_rest.rest(old_, pos_, q_)
                state.setdefault("session_switches", []).append(
                    {"step": int(step_), "t": float(t_), "from": old_, "to": new_})
                if far_runtime is not None:
                    far_runtime.truth_instance = [p_.pallet_id for p_ in session.pallets].index(new_)
                if trace_evidence is not None:
                    npos_, nq_ = pallet.get_world_pose()
                    trace_evidence = live_records.TraceEvidence()
                    trace_evidence.ground((float(npos_[0]), float(npos_[1]), yaw_and_tilt(nq_)[0]))
            rects_, ids_ = [], []
            for p_ in session.pallets:
                id_ = p_.pallet_id
                if id_ == pallet.current or id_ == carried_:
                    continue
                pos_, q_ = session_handles[id_].get_world_pose()
                (moved_m_, moved_rad_), ok_ = session_rest.check(id_, pos_, q_)
                if not ok_:
                    scene_require(t_, False,
                                  f"Session pallet displaced: {id_} ({moved_m_:.3f} m, {moved_rad_:.3f} rad)")
                rects_.append(Rectangle(float(pos_[0]), float(pos_[1]), geometry.pallet_depth_m,
                                        geometry.pallet_width_m, yaw_and_tilt(q_)[0]))
                ids_.append(id_)
            session_truth_rects_, session_truth_ids_ = rects_, ids_
            state["session_rest_largest"] = {k_: list(v_) for k_, v_ in session_rest.largest.items()}

        def session_self_prefixes(loaded_by_phase: bool) -> tuple:
            """Plan 2026-10-22-rigid-session-pallets 2.7: the LiDAR leaves out only the pallet the forks carry --
            the cargo's (teleop and idle carrying too), else the mission's own in a loaded phase."""
            from session_pallets import self_filter_prefix

            carried_ = core.cargo.pallet_id if core.cargo.relation == "carrying" else None
            if carried_ is None and loaded_by_phase:
                carried_ = pallet.current
            return (planar_lidar.SELF_PREFIX,) + ((self_filter_prefix(carried_),) if carried_ is not None else ())

        def far_observing(observing_: bool) -> bool:
            """A live run takes far frames and logs steps only for a running mission without a STOP at this physics
            step (task 6); a batch run as it did. A session waiting for its pallet switch takes none (the new
            mission's records would read the old pallet; plan 2026-10-22-rigid-session-pallets 2.3)."""
            if far_live is None:
                return observing_
            if session is not None and pallet.pending is not None:
                return False
            return frr.live_observing(core.commands.status, observing_, live.stopped_in_tick)

        def slam_deliver(reply, m_) -> None:
            """A lockstep SLAM reply applied: the tracker, the start's map check (L4) and the record -- with the scan's
            own values (``m_``: scan_id, stamp_s, phase, now_base, now_q, odom_base). At once after the exchange, or,
            with the latency test's --latency-slam, when its queue delivers it (plan 2026-11-11 2.1)."""
            warming_ = slam["tracker"].mode == "warming_up"
            slam["tracker"].receive(
                reply.scan_id, reply.stamp_s, reply.status, reply.map_from_odom
            )
            if slam.get("bundle") is not None and warming_ and slam["tracker"].mode != "warming_up":
                # L4: the bridge checked the map it runs on and says which; it must be the one this run hashed
                if getattr(reply, "map_id", None) != slam["bundle"].map_id:
                    raise SessionFailure(f"slam_map_mismatch: the bridge runs on map {getattr(reply, 'map_id', None)}, "
                                         f"not {slam['bundle'].map_id}")
                # The odometry starts at the world start and map = world: the first correction is the identity
                # within the start tolerance -- a bridge told another start pose would pass its own check there.
                # B-P2b: the start is the relocalization's estimate (slam_start), never the placed pose (plan 1.2
                # step 10: the same tolerance and reason, no truth read).
                offset_ = abs(args.rear_axle_offset_m)
                start_base_ = (slam_start[0] + offset_ * math.cos(slam_start[2]),
                               slam_start[1] + offset_ * math.sin(slam_start[2]), slam_start[2])
                at_ = compose(tuple(reply.map_from_odom), m_["odom_base"])  # the map pose this reply gives now
                start_dyaw_ = math.atan2(math.sin(at_[2] - start_base_[2]), math.cos(at_[2] - start_base_[2]))
                start_off_ = math.hypot(at_[0] - start_base_[0], at_[1] - start_base_[1])
                if start_off_ > 0.10 or abs(start_dyaw_) > 0.05:  # Codex S3 review P2: the pose, not map<-odom
                    raise SessionFailure(f"slam_not_localized: the map pose at the start is {start_off_:.3f} m / "
                                         f"{start_dyaw_:.3f} rad from the start, not within 0.10 m / 0.05 rad")
                state["slam_map"]["confirmed_by_bridge"] = True
                state["slam_map"]["start_error"] = [start_off_, start_dyaw_]
                if start_reloc is not None:
                    # The start check's tick, kept beside the verdict (which is taken when the warm-up ends: a gyro
                    # bias can hold it after this reply -- Codex B-P2b review P2); nothing reads it back
                    truth_yaw_v_, _ = yaw_and_tilt(m_["now_q"])
                    start_reloc["bootstrap_check"] = {
                        "scan_id": m_["scan_id"], "stamp_s": m_["stamp_s"], "slam_base": [float(v) for v in at_],
                        "truth_base": [float(m_["now_base"][0]), float(m_["now_base"][1]), float(truth_yaw_v_)],
                        "estimate_base": list(start_reloc["estimate"])}
            truth_yaw, _ = yaw_and_tilt(m_["now_q"])
            slam["records"].append(
                {
                    "scan_id": m_["scan_id"],
                    "stamp_s": m_["stamp_s"],
                    "phase": m_["phase"],
                    "status": reply.status,
                    "mode": slam["tracker"].mode,
                    "map_from_odom": list(reply.map_from_odom),
                    # What control uses (holding keeps an older one).
                    "applied_map_from_odom": list(slam["tracker"].applied[0])
                    if slam["tracker"].applied is not None
                    else None,
                    "odom_base": list(m_["odom_base"]),
                    "truth_base": [float(m_["now_base"][0]), float(m_["now_base"][1]), truth_yaw],
                    "slam_wall_s": reply.slam_wall_s,
                }
            )

        def latency_slam_drain(tick_: int) -> None:
            """Latency test A: the queued replies due by this physics tick, delivered in order."""
            holding_ = slam["tracker"].mode == "holding"
            for reply_, mm_ in latency_slam_queue_.drain(tick_, moving=latency_box_["moving"], holding=holding_):
                slam_deliver(reply_, mm_)
                latency_marks_.delivered("slam", mm_["scan_id"], tick=tick_)

        def step_world(render: bool) -> None:
            """One physics step and everything that must see every step
            (SLAM plan v3.1): encoders, odometry, the 10 Hz scan by physics
            tick (not loop step) and the SLAM lockstep. Capture steps too."""
            tick = stepper["tick"]
            stepper["tick"] = tick + 1
            if latency_marks_ is not None:
                # Latency test A (plan 2026-11-11 2): at this physics step's start, before it steps -- what is due by
                # now (a capture's steps included, so a capture never stretches the delay)
                if latency_slam_queue_ is not None and latency_slam_queue_.pending:
                    latency_slam_drain(tick)
                if obstacle is not None and obstacle.get("latency_layer"):
                    obstacle["layer"].worker.install_due(tick)
            frame_due = args.video and tick % fps_divisor == 0
            # without video (--frame-log alone): the pose line at the frame's tick, nothing rendered
            pose_due = frame_log is not None and not args.video and tick % fps_divisor == 0
            if mission_stop_kinds and stop_kind_at(world.current_time - initial_time) == "preempt":
                # M-a3 (plan E7): a preempt stops the wheels at this physics step, a capture's steps included; the
                # steering stays where it is. The applied command, its slew and the stop detector's command say so.
                plant.zero_wheels()
                state["applied_command"] = (0.0, list((state.get("applied_command") or (0.0, []))[1]))
                state["command_speed"] = 0.0
                # Seen by the next control tick even if it ended inside a capture's steps (watched: recorded and
                # restored by a replay, which does not step).
                state["preempt_seen_s"] = float(world.current_time - initial_time)
                if slam is not None:
                    slam["last_command"] = 0.0
                    slam["applied_speed"] = 0.0
            # The far recognition's driving frames: every frame_every steps of a far observe leg (not the near
            # capture's leg, not inside a stationary capture), rendered here and read after the odometry below.
            far_due = far_runtime is not None and far_runtime.due(
                tick, observing=far_observing(ms.phase == "observe" and state.get("near_capture", {}).get("status") != "pending"
                and not core.bottom_deck_side_leg()))  # plan 2026-10-19 task 4: no far frames on a side leg
            world.step(render=render or frame_due or far_due)
            path_overlay.note_moving()  # the moving video cameras' poses, non-deterministic runs only (plan 2026-11-14)
            if near_end_detour_ is not None:
                # C2 injection plan 4 0 and 4: every physics step's pallet shift, a capture's steps included (Codex
                # implementation review 1 P2-1), kept as the largest since the last control tick; the tick gives it
                # to the windows open after its own update (review 2 P2-1, P2-3), by the phase the step ran in (a
                # capture's steps before the same call's approach transition are observe's, review 3). A step's state
                # key, so watched.
                steps_shift_ = state.setdefault("near_end_step_shift_max_m", {})
                phase_key_ = "observe" if ms.phase == "observe" else "other"
                steps_shift_[phase_key_] = max(steps_shift_.get(phase_key_, 0.0), float(np.linalg.norm(
                    np.asarray(pallet.get_world_pose()[0])[:2] - initial_pallet[:2])))
            if raised_tilt_ is not None:
                roll_t_, pitch_t_ = raised_job_.roll_pitch(robot.get_world_pose()[1])
                raised_tilt_.push(tick, roll_t_, pitch_t_)
                raised_tilt_tick_["tick"] = tick
                state["raised_tilt"]["run_max_rad"] = max(state["raised_tilt"]["run_max_rad"], float(math.acos(
                    max(-1.0, min(1.0, math.cos(roll_t_) * math.cos(pitch_t_))))))
            if raised_plan_ is not None:
                # lift-height plan 2.5, 4.1: this step's contact report -- the forks' load (bearing contacts, the
                # event and impulse kept), and any support the truck meets, a row per contiguous run of steps
                raised_io_["pairs"] = raised_job_.read_contacts()
                if getattr(args, "raised_inject", None) == "contacts_unreadable":
                    # A2b-2 test only: one unreadable report inside the step (its record reaches a replay through the
                    # step watch: support_contacts, raised_inject)
                    raised_io_["pairs"] = raised_job_.inject_contacts(raised_io_["pairs"], args.raised_inject,
                                                                      ms.phase, state["raised_inject"]["fired"])
                raised_job_.note_support_contacts(state["support_contacts"], raised_io_["pairs"], tick=tick,
                                                  t=float(world.current_time - initial_time), phase=ms.phase)
            if near_loose_watch_ is not None and near_loose_watch_.active:
                # K1 2.2 (docs/plans/2026-11-13-k1-near-loose-arrival.md): every physics step of an open window, a
                # capture's steps included -- the pallet's move since the intervention and the fork/body-to-pallet
                # geometric contacts. Record only; without the option there is no watch and only the test above runs.
                base_w_, q_w_ = robot.get_world_pose()
                joints_w_ = robot.get_joint_positions()
                ppos_w_, pq_w_ = pallet.get_world_pose()
                lift_w_ = float(joints_w_[lift_index[0]])
                margin_w_ = state["pocket_clearance_margin_m"]
                contacts_w_ = insertion_geometry.forbidden_contacts(
                    base_w_, q_w_, lift_w_, ppos_w_, pq_w_, clearance_m=margin_w_) + insertion_geometry.body_contacts(
                    base_w_, q_w_, lift_w_, ppos_w_, pq_w_,
                    steering={"left_steer": float(joints_w_[steers[0]]), "right_steer": float(joints_w_[steers[1]])},
                    clearance_m=margin_w_)
                near_loose_watch_.step(state, np.asarray(ppos_w_)[:2], contacts_w_, float(world.current_time - initial_time))
            if pose_box["rt"] is not None and pose_box["rt"].contacts is not None:
                import pose_contacts  # plan 2026-11-06 1.4: this step's contacts, the check's status then

                pose_box["rt"].contacts.update(float(world.current_time - initial_time), pose_contacts.read_pairs(),
                                               status=pose_box["rt"].pc.status, phase=ms.phase,
                                               relation=core.cargo.relation)
            stamp_now = world.current_time - initial_time
            if args.tyre_contact_log and tick % 12 == 0:
                # New plant candidate V1 (loaded) / V5: each tyre's floor contact every 0.1 s.
                forces_ = tyre_floor_forces(TYRE_LINKS)
                state.setdefault("tyre_contact_rows", []).append(
                    [stamp_now, *[v for row_ in forces_ for v in row_]])
            if slam_log is None:
                if frame_due:
                    write_video_frame(stamp_now)
                elif pose_due:
                    write_frame_log(tick // fps_divisor)
                return
            now_base, now_q = robot.get_world_pose()
            rates_true = robot.get_joint_velocities()[wheels]
            joint_q = np.asarray(robot.get_joint_positions(), dtype=float)
            steer_true = joint_q[steers]
            wheel_angles = [unwrap_.update(joint_q[i_]) for unwrap_, i_ in zip(wheel_unwrap, wheels, strict=True)]
            slam_log["joint_stamps_s"].append(stamp_now)
            slam_log["wheel_rates_rad_s"].append(rates_true)
            slam_log["steering_rad"].append(steer_true)
            slam_log["base_pose_world"].append(np.concatenate((now_base, now_q)))
            if latency_marks_ is not None and len(slam_log["base_pose_world"]) >= 2:
                p1_, p0_ = slam_log["base_pose_world"][-1], slam_log["base_pose_world"][-2]
                dt_ = slam_log["joint_stamps_s"][-1] - slam_log["joint_stamps_s"][-2]
                latency_box_["moving"] = bool(dt_ > 0 and math.hypot(p1_[0] - p0_[0], p1_[1] - p0_[1]) / dt_ > 0.05)
                zero_ = ((state.get("applied_command") or (0.0, []))[0] == 0.0
                         and (slam is None or slam.get("last_command", 0.0) == 0.0))
                if zero_ and not latency_box_["moving"]:
                    if latency_box_["stand_since"] is None:
                        latency_box_.update(stand_since=float(stamp_now), stand_ctrl_n=0, stand_ctrl_last=None,
                                            stand_ctrl_gap_max=0.0)
                else:
                    latency_box_["stand_since"] = None
                latency_box_["last_stamp"] = float(stamp_now)
            slam_log["wheel_angles_rad"].append(wheel_angles)
            if encoder_model is not None:
                # The team's encoders, read from the joint angles this tick (row = the interval ending now).
                rear_counted_ = wheel_angles[2:4]
                if counted_wheels is not None:
                    # plan 2026-12-10-sim-real-defects: what the wheels count (slip events, radius error), the true
                    # rear speed and the applied command deciding when an event may start
                    speed_now_mps_ = float(np.mean(rates_true[2:4])) * float(args.drive_geometry.wheel_radius_m)
                    command_now_mps_ = float((state.get("applied_command") or (0.0, []))[0])
                    spin_box["on"] = wheel_spin is not None and wheel_spin.step(
                        stamp_now, speed_mps=speed_now_mps_, command_mps=command_now_mps_)
                    spin_rates_ = None
                    if spin_box["on"] and spin_box["rear_cmd"] is not None:
                        # the rotation last commanded -- none once the applied command is zero (a preempt, a stop
                        # since: Codex fix round 4 P2)
                        spin_rates_ = spin_box["rear_cmd"] if command_now_mps_ != 0.0 else np.zeros(2)
                    rear_counted_ = list(counted_wheels.counted(
                        stamp_now, wheel_angles[2:4], speed_mps=speed_now_mps_, command_mps=command_now_mps_,
                        spin_rates=spin_rates_))
                increments_, steering_measured_, counts_ = encoder_model.read(
                    rear_counted_, steer_true + plant.steering_offset())  # the KTH reads the motor side of a play
                slam_log["wheel_counts"].append(counts_)
                slam_log["wheel_increments_rad"].append(increments_)
                slam_log["steering_measured_rad"].append(steering_measured_)
                # The applied wheel speed and the last requested speed both zero (the bias block's condition)
                command_zero_ = ((state.get("applied_command") or (0.0, []))[0] == 0.0
                                 and (slam is None or slam.get("last_command", 0.0) == 0.0))
                if "drive_command_zero" in slam_log:
                    slam_log["drive_command_zero"].append(command_zero_)
            if slam is not None and encoder_model is not None:
                previous_yaw = slam["odom_rear"][2]
                previous_odom_ = tuple(float(v) for v in slam["odom_rear"])
                dyaw_ = None
                if slam.get("gyro") is not None:
                    # Gyro-heading plan G2 (A) D2: the sample, the standstill bias, the heading increment (None
                    # until the first bias: the truck is held then, so the steering increments add nothing)
                    gm_ = slam["gyro_module"]
                    g_stamp_, w_imu_, g_seq_ = slam["gyro_sampler"].sample(stamp_now, robot.get_angular_velocity(),
                                                                          now_q)
                    if slam_log is not None:
                        slam_log["gyro_samples"].append([g_stamp_, *w_imu_])
                    g_ = slam["gyro"]
                    updates_before_ = (g_["updates"], g_["blocks_tried"], g_["first_command_s"], g_["prewarm"] is None)
                    try:
                        dyaw_ = gm_.heading_step(
                            slam["gyro"], slam["gyro_model"], stamp_s=g_stamp_, seq=g_seq_,
                            raw_rate=gm_.vertical_rate(slam["gyro_sampler"].known, w_imu_),
                            wheels_still=increments_[0] == 0 and increments_[1] == 0,
                            command_zero=command_zero_, dt=1 / 120, w_imu=w_imu_, steering=steering_measured_)
                        reason_ = None
                        if gm_.first_bias_late(slam["gyro"], stamp_now):
                            # design D2, on every path, batch included; its own reason since gyro plan v5 A3 (the
                            # tracker's warm-up keeps slam_prewarm_timeout)
                            reason_ = "gyro_first_bias_timeout"
                    except gm_.GyroFault as exc_:
                        reason_ = str(exc_)
                    if reason_ is not None:
                        # Design D5: the wheels stop at this physics step (as a preempt stops them), then the session
                        # ends; the steering stays where it is.
                        plant.zero_wheels()
                        state["applied_command"] = (0.0, list((state.get("applied_command") or (0.0, []))[1]))
                        state["command_speed"] = 0.0
                        slam["last_command"] = 0.0
                        slam["applied_speed"] = 0.0
                        state["gyro_heading"] = gm_.heading_summary(slam["gyro"])
                        raise SessionFailure(reason_)
                    # gyro plan v5 A3: the warm-up's record on the tick the tracker and the first bias are both ready
                    gm_.mark_prewarm(g_, stamp_now, tracker_ready=slam["tracker"].mode != "warming_up")
                    if (g_["updates"], g_["blocks_tried"], g_["first_command_s"], g_["prewarm"] is None) != updates_before_:
                        state["gyro_heading"] = gm_.heading_summary(g_)
                if dyaw_ is not None:
                    slam["odom_rear"] = slam["odometry"].update_increments_heading(stamp_now, increments_, dyaw_)
                else:
                    slam["odom_rear"] = slam["odometry"].update_increments(stamp_now, increments_, steering_measured_)
                slam["odom_speed"] = slam["odometry"].interval_speed
            elif slam is not None:
                rates = slam["noise"].wheel_rates(rates_true[2:4])
                angles = slam["noise"].steering(steer_true + plant.steering_offset())
                previous_yaw = slam["odom_rear"][2]
                previous_odom_ = tuple(float(v) for v in slam["odom_rear"])
                slam["odom_rear"] = slam["odometry"].update(stamp_now, rates, angles)
                slam["odom_speed"] = float(np.mean(rates)) * odometry_wheel_radius(args)
            if slam is not None:
                slam["odom_yaw_rate"] = (slam["odom_rear"][2] - previous_yaw) * 120.0
                if getattr(args, "steer_play_learn", "off") == "on":
                    # plan 2026-12-10-sim-real-defects 3.1: the step's signed travel and turn from the gyro-heading
                    # odometry (never the steering), before this tick's command
                    pdx_ = float(slam["odom_rear"][0]) - previous_odom_[0]
                    pdy_ = float(slam["odom_rear"][1]) - previous_odom_[1]
                    core.steer_play_observe(
                        pdx_ * math.cos(previous_odom_[2]) + pdy_ * math.sin(previous_odom_[2]),
                        math.remainder(float(slam["odom_rear"][2]) - previous_odom_[2], math.tau))
                if getattr(args, "live", False):
                    # M-c (plan C2): the vehicle time the odometry sample was made, before the SLAM exchange below
                    # waits (live only: a batch run's clock reads are recorded and replayed).
                    slam["odom_mono"] = time.monotonic()
                if getattr(args, "live", False):
                    # Plan D15: the physics steps the applied wheel speed has been zero for (the assembled, teleop or
                    # preempt command, whichever drove this step), not the requested speed a braking slew still runs.
                    applied_speed_ = (state.get("applied_command") or (0.0, []))[0]
                    slam["stand_steps"] = slam.get("stand_steps", 0) + 1 if applied_speed_ == 0.0 else 0
                slam["stop_now"] = slam["stop"].update(
                    commanded_speed=slam.get("last_command", 0.0),
                    speed=slam["odom_speed"],
                    yaw_rate=slam["odom_yaw_rate"],
                )
                # Every tracker in this runner stops at 0.012 m/s; its arrival
                # and gear-change checks wait for the noise-aware detector.
                slam["tracker_speed"] = slam["stop"].tracker_speed(0.012)
            if far_runtime is not None and far_observing(ms.phase == "observe" and not core.bottom_deck_side_leg()):
                # Each step's odom and truth (the driving frames' poses and the pixel-lag fit's input).
                pallet_now_, pallet_q_now_ = pallet.get_world_pose()
                far_runtime.record_step(tick, stamp_now, slam_odom_base(),
                                        (now_base[0], now_base[1], yaw_and_tilt(now_q)[0]),
                                        (pallet_now_[0], pallet_now_[1], yaw_and_tilt(pallet_q_now_)[0]))
                if far_due:
                    far_drive_frame(tick)
            if recorder is not None:
                # Plan D8b truth, after this tick's encoders and odometry so a failure
                # here cannot drop them (Codex D8b impl P2).
                record_truth_tick(stamp_now, bool(render or frame_due), now_base, now_q)
            if frame_due:
                # After this tick's odometry, so the annotation matches the image.
                write_video_frame(stamp_now)
            elif pose_due:
                write_frame_log(tick // fps_divisor)
            if tick % scan_every:
                return
            origin, directions = planar_lidar.laser_rays_world(
                now_base, now_q, laser_mount, beam_angles
            )
            shared_raw = None
            if shared_scan:
                # Plan v10 (Codex v10 P2-8): one LiDAR, one raw scan. Cast once with
                # the self flags the layer needs, draw one truncated noise vector,
                # and give SLAM and the layer the same stamp, rays and noise. A
                # silenced "high" (N9) stops both inputs.
                layer_ = obstacle["layer"]
                sensor_ = layer_.sensors[0]
                if new_obstacles is not None and sensor_.name in new_obstacles["schedule"].silenced:
                    slam_log["silenced_scan_stamps_s"].append(stamp_now)
                    return
                loaded_scan = ms.phase in ("lift", "extract", "transport", "lower")
                prefixes_ = (planar_lidar.SELF_PREFIX,) + (("/World/Pallet",) if loaded_scan else ())
                if session is not None:
                    prefixes_ = session_self_prefixes(loaded_scan)
                distances, hits, own_ = planar_lidar.cast_scan_flags(
                    origin, directions, scan_pattern.range_max_m, own_prefixes=prefixes_
                )
                noise_ = layer_.beam_noise(len(distances), distances)  # P3a: the A2 model needs the true ranges
                shared_raw = {
                    sensor_.name: (
                        distances, hits, own_,
                        obstacle_module.beam_limits(origin, directions, band_top_m=layer_.band_top_m,
                                                    band_bottom_m=layer_.band_bottom_m),
                        layer_.ranges_from(distances, hits, noise_),
                    )
                }
            else:
                distances, hits, _ = planar_lidar.cast_scan(
                    origin, directions, scan_pattern.range_max_m
                )
            ranges = scan_pattern.ranges_from_hits(distances, hits)
            slam_log["scan_stamps_s"].append(stamp_now)
            scan_count[0] += 1
            slam_log["scan_ranges_m"].append(ranges.astype(np.float32))
            slam_log["laser_pose_world"].append(
                planar_lidar.laser_pose_2d(now_base, now_q, laser_mount)
            )
            scan_odom_at[0] = None if slam is None else tuple(float(v) for v in slam["odom_rear"])
            if obstacle is not None and slam is None and not scan_silenced(stamp_now):
                obstacle_scan(stamp_now, now_base, now_q, shared_raw)
            if slam is None:
                return
            link = slam["module"]
            if shared_scan:
                from scan_capture import shared_sent_ranges  # the capture tool sends the same (plan B4a)

                sent = shared_sent_ranges(ranges, noise_, scan_pattern.range_min_m, scan_pattern.range_max_m)
            else:
                sent = slam["noise"].ranges(
                    ranges,
                    range_min_m=scan_pattern.range_min_m,
                    range_max_m=scan_pattern.range_max_m,
                )
            slam["last_sent_ranges"] = sent  # the noisy scan, as docking sees it
            if insert_depth_box is not None:
                try:  # the check's own failure leaves no scan (unmeasured), never the run's (Codex B2a review P2)
                    from scan_capture import yaw_roll_pitch

                    yaw_t_, roll_t_, pitch_t_ = yaw_roll_pitch(now_q)
                    off_t_ = abs(args.rear_axle_offset_m)
                    sent_ = np.asarray(sent, dtype=float)
                    angles_ = scan_pattern.angle_min_rad + scan_pattern.angle_increment_rad * np.arange(len(sent_))
                    keep_ = (np.isfinite(sent_) & (sent_ >= scan_pattern.range_min_m)
                             & (sent_ < scan_pattern.range_max_m - 1e-6))
                    insert_depth_box["scan"] = {
                        "stamp_s": float(stamp_now), "scan_id": int(slam["scan_id"]),
                        "points": np.column_stack((sent_[keep_] * np.cos(angles_[keep_]),
                                                   sent_[keep_] * np.sin(angles_[keep_]))),
                        "odom_rear": tuple(float(v) for v in slam["odom_rear"]),
                        "tilt": (float(roll_t_), float(pitch_t_)),
                        "truth_rear": (float(now_base[0]) - off_t_ * math.cos(yaw_t_),
                                       float(now_base[1]) - off_t_ * math.sin(yaw_t_), float(yaw_t_))}
                except Exception:  # noqa: BLE001 -- any failure of the observation's scan
                    insert_depth_box["scan"] = None
            if pose_box["rt"] is not None:  # plan 3.3: the scans the SLAM link was sent, for the check's scan sets
                pose_box["rt"].on_scan(float(stamp_now), sent, slam_odom_base(), bool(slam.get("stop_now")))
            if slam["tracker"].applied is not None:
                bx, by, byaw = compose(slam["tracker"].applied[0], slam_odom_base())
                off = abs(args.rear_axle_offset_m)
                slam["last_scan_estimate_rear"] = (
                    bx - off * math.cos(byaw), by - off * math.sin(byaw), byaw
                )
                slam["last_scan_odom_base"] = tuple(slam_odom_base())
            if slam.get("async_link") is not None:
                # Real-time plan D9a: the scan and what it was taken with, queued; its reply is applied at a
                # later tick's start (MissionCore.slam_replies). The obstacle scan runs now, on the correction
                # applied now.
                truth_yaw_, _ = yaw_and_tilt(now_q)
                try:
                    slam["async_link"].enqueue(
                        link.Scan(slam["scan_id"], float(stamp_now), slam_odom_base(), sent.astype(np.float32),
                                  scan_pattern.angle_min_rad, scan_pattern.angle_increment_rad,
                                  scan_pattern.range_min_m, scan_pattern.range_max_m),
                        {"scan_id": slam["scan_id"], "stamp_s": float(stamp_now), "phase": ms.phase,
                         "odom_base": list(slam_odom_base()),
                         "truth_base": [float(now_base[0]), float(now_base[1]), truth_yaw_],
                         "scan_correction": list(slam["tracker"].applied[0])
                         if slam["tracker"].applied is not None else None,
                         "queued_mono": time.monotonic()})
                except link.SlamLinkFailure as exc:
                    raise SessionFailure(f"slam_link_failed: {exc}") from exc
                slam["scan_id"] += 1
                if obstacle is not None and not scan_silenced(stamp_now):
                    obstacle_scan(stamp_now, now_base, now_q, shared_raw)
                return
            try:
                reply = slam["link"].exchange(
                    link.Scan(
                        slam["scan_id"],
                        float(stamp_now),
                        slam_odom_base(),
                        sent.astype(np.float32),
                        scan_pattern.angle_min_rad,
                        scan_pattern.angle_increment_rad,
                        scan_pattern.range_min_m,
                        scan_pattern.range_max_m,
                    )
                )
            except link.SlamLinkFailure as exc:
                slam["records"].append(
                    {
                        "scan_id": slam["scan_id"],
                        "stamp_s": float(stamp_now),
                        "phase": ms.phase,
                        "status": "link_failure",
                        "error": str(exc),
                    }
                )
                slam_reason_ = getattr(exc, "reason", None)
                if not (slam_reason_ and slam_reason_.split(":", 1)[0] in ("slam_map_mismatch", "slam_map_not_loaded",
                                                                           "slam_not_localized")):
                    slam_reason_ = f"slam_link_failed: {exc}"  # anything else the bridge did is a link failure
                if getattr(args, "live", False):
                    raise SessionFailure(slam_reason_) from exc  # the live warm-up's lockstep exchange
                require(False, slam_reason_)
            m_ = {"scan_id": slam["scan_id"], "stamp_s": float(stamp_now), "phase": ms.phase,
                  "now_base": np.array(now_base, dtype=float), "now_q": np.array(now_q, dtype=float),
                  "odom_base": tuple(float(v) for v in slam_odom_base())}
            if latency_slam_queue_ is not None and slam["tracker"].mode != "warming_up":
                # Latency test A (plan 2026-11-11 2.1): queued to the scan tick + n; n = 0 is delivered right here
                latency_slam_queue_.push((reply, m_), scan_tick=tick, moving=latency_box_["moving"],
                                         holding=slam["tracker"].mode == "holding", ident=m_["scan_id"])
                latency_slam_drain(tick)
            else:
                slam_deliver(reply, m_)
            slam["scan_id"] += 1
            if slam.get("gyro") is not None and slam["gyro_module"].mark_prewarm(
                    slam["gyro"], stamp_now, tracker_ready=slam["tracker"].mode != "warming_up"):
                # gyro plan v5 A3: the reply that ends the tracker's warm-up, on the tick it is applied (Codex round 4)
                state["gyro_heading"] = slam["gyro_module"].heading_summary(slam["gyro"])
            if obstacle is not None and not scan_silenced(stamp_now):
                # After this scan's reply: the correction control applies now.
                obstacle_scan(stamp_now, now_base, now_q, shared_raw)

        gc_seen_: list = []  # real-time plan D9d: garbage collections timed in a live run, folded in at a tick's start
        live = None
        if getattr(args, "live", False):
            # M-c (docs/plans/2026-10-17-m-c-isaac-live-runner.md): the arbiter, its console server and the pacing.
            from forklift_core.safety.teleop_drive import TeleopLimits as LiveTeleopLimits
            from forklift_core.safety.teleop_drive import BundlePermit as LiveBundlePermit
            from forklift_core.safety.teleop_drive import arc_permit as live_arc_permit
            from forklift_core.control.drive_permission import DrivePermission as LiveDrivePermission
            repo_root_ = str(Path(__file__).resolve().parents[2])  # console/ lives at the repository's root
            if repo_root_ not in sys.path:
                sys.path.insert(0, repo_root_)
            from live_runtime import EndHooks as LiveEndHooks, Hooks as LiveHooks, LiveRuntime, live_camera_model  # siblings, as the rest

            def live_zero_wheels() -> None:
                # As a scheduled preempt (M-a3 E7): the wheels stop at this step, the steering stays; the applied
                # command, its slew and the stop detector's command say so.
                plant.zero_wheels()
                state["applied_command"] = (0.0, list((state.get("applied_command") or (0.0, []))[1]))
                state["command_speed"] = 0.0
                if slam is not None:
                    slam["last_command"] = 0.0
                    slam["applied_speed"] = 0.0

            def live_hold_lift(position: float) -> None:
                plant.hold_lift(position)

            # The live video camera (unbound without --use-perception: no video); the perception camera only if a run
            # bound none.
            live_cam_ = _bound.get("live_video_camera") or _bound.get("perception_camera")

            def live_camera():
                if live_cam_ is None:
                    return None, None
                rgba_ = live_cam_.get_rgba()
                frame_ = live_cam_.get_current_frame()
                rendered_ = frame_.get("rendering_time") if isinstance(frame_, dict) else None
                if rgba_ is None or rgba_.ndim != 3 or rgba_.size == 0 or rendered_ is None:
                    return None, None
                # the planned paths at full size, before the halving (plan 2026-11-14-path-display-perception-leak 2)
                rgb_ = np.asarray(path_overlay.compose(rgba_[:, :, :3], live_cam_,
                                                       frame_time_s=None if args.deterministic else float(rendered_)),
                                  dtype=np.uint8)
                while rgb_.shape[1] > 640:
                    rgb_ = rgb_[::2, ::2]
                return rgb_, float(rendered_)

            def live_grid():
                if obstacle is None or obstacle["layer"].snapshot is None:
                    return None
                snap_ = obstacle["layer"].snapshot  # the local window the permission reads
                cells_ = np.ascontiguousarray(snap_.state.T).astype(np.uint8)  # rows of y, as the console reads
                return {"cells": cells_.tobytes(), "width": int(snap_.state.shape[0]),
                        "height": int(snap_.state.shape[1]), "resolution_m": float(snap_.resolution_m),
                        "origin_m": (float(snap_.origin_x_m), float(snap_.origin_y_m)), "frame": "map",
                        "correction_version": int(obstacle["version"])}

            def live_odom_pose(rear_now):
                # stamp_s: the tick's sim time, the clock of the scan media's stamp_s (the explorer takes only scans
                # acquired once the truck stood, Codex PR-2a round 2 P2-1)
                odom_ = slam["odom_rear"] if slam is not None else rear_now
                return {"x_m": float(odom_[0]), "y_m": float(odom_[1]), "yaw_rad": float(odom_[2]),
                        "stamp_s": float(world.current_time - initial_time)}

            def live_scan():
                if slam_log is None or not slam_log["scan_ranges_m"]:
                    return None
                rear_ = live_state.get("rear")
                if rear_ is None:
                    return None
                ahead_ = abs(args.rear_axle_offset_m) + float(laser_mount.xyz_m[0])
                c_, s_ = math.cos(float(rear_[2])), math.sin(float(rear_[2]))
                pose_ = {"x_m": float(rear_[0]) + c_ * ahead_ - s_ * float(laser_mount.xyz_m[1]),
                         "y_m": float(rear_[1]) + s_ * ahead_ + c_ * float(laser_mount.xyz_m[1]),
                         "yaw_rad": float(rear_[2]) + float(laser_mount.yaw_rad)}
                # the autonomous survey's explorer (plan 2026-10-27 A-v6 6.2) tells scans apart by their number and
                # maps in odometry: the odometry rear axle at the scan's acquisition moved to the scan origin
                odom_ = scan_odom_at[0] if scan_odom_at[0] is not None else rear_
                oc_, os_ = math.cos(float(odom_[2])), math.sin(float(odom_[2]))
                odom_pose_ = {"x_m": float(odom_[0]) + oc_ * ahead_ - os_ * float(laser_mount.xyz_m[1]),
                              "y_m": float(odom_[1]) + os_ * ahead_ + oc_ * float(laser_mount.xyz_m[1]),
                              "yaw_rad": float(odom_[2]) + float(laser_mount.yaw_rad)}
                return {"ranges": slam_log["scan_ranges_m"][-1].tolist(), "angle_min_rad": scan_pattern.angle_min_rad,
                        "angle_increment_rad": scan_pattern.angle_increment_rad,
                        "range_max_m": scan_pattern.range_max_m, "pose": pose_, "frame": "map",
                        "age_s": float(world.current_time - initial_time) - float(slam_log["scan_stamps_s"][-1]),
                        "scan_id": scan_count[0], "stamp_s": float(slam_log["scan_stamps_s"][-1]),
                        "odom_pose": odom_pose_}

            freeze_ = None
            if args.live_test_camera_freeze:
                a_, b_ = (float(v) for v in args.live_test_camera_freeze.split(":"))
                freeze_ = (a_, b_)
            live_state = {"rear": None, "snapshot": None, "snapshot_key": None}
            # Real-time plan D7: at most this many steps in a row made up after a late one (0: never, the M-c rule).
            live_catchup_ = int(os.environ.get("FORKLIFT_LIVE_CATCHUP_STEPS", "0"))
            if not 0 <= live_catchup_ <= 12:
                raise ValueError("FORKLIFT_LIVE_CATCHUP_STEPS must be 0..12")
            # Real-time plan 5.12 D12b: the live camera's render tick on the physics counter (k ticks after a scan
            # tick); unset keeps the runtime's own step count, whose offset to the scans the warm-up path sets.
            live_camera_phase_ = os.environ.get("FORKLIFT_LIVE_CAMERA_PHASE")
            if live_camera_phase_ is not None:
                live_camera_phase_ = int(live_camera_phase_)
                if not 0 <= live_camera_phase_ <= 11:
                    raise ValueError("FORKLIFT_LIVE_CAMERA_PHASE must be 0..11")
            state["live_camera_phase"] = live_camera_phase_
            live_perm = LiveBundlePermit(obstacle["layer"].permission.config) if obstacle is not None else None
            # Persistent console plan D10: the pallets the LiDAR plane does not see are keep-out zones for teleop.
            from forklift_core.safety.pallet_permit import PalletPermit as LivePalletPermit, zones_from as live_zones_from

            # Plan D14: the manual lift's travel and rate (within the autonomous ramp's, main condition 2).
            live_lift_limit_, live_lift_source_ = urdf_lift_limit(args.forklift_urdf)
            state["teleop_lift"] = {"limit_m": live_lift_limit_, "limit_source": live_lift_source_,
                                    "rate_mps": LiveTeleopLimits().lift_rate_mps}
            if LiveTeleopLimits().lift_rate_mps > float(settings["lift_rate_mps"]) + 1e-12:
                raise ValueError("teleop lift rate above the autonomous lift_rate_mps (plan D14, main condition 2)")
            live_sag_ = plant_lift_sag_m(state.get("plant_backend") or {})
            if live_sag_ is None:
                live_sag_ = model_lift_sag_m(args.forklift_urdf)  # no engine record: the model's (a lower bound)
            state["teleop_lift"].update(hold_tolerance_m=LiveTeleopLimits().lift_hold_tolerance_m, model_sag_m=live_sag_)
            if live_sag_ is not None and LiveTeleopLimits().lift_hold_tolerance_m < live_sag_:
                # Main 2026-10-19: a tolerance below the sag lowers a moving empty lift's target at every event.
                raise ValueError(f"lift_hold_tolerance_m below the model's lift sag {live_sag_:.4f} m (plan D14)")
            live_loaded_tolerance_ = None
            if live_sag_ is not None:
                # Main 2026-10-19: loaded, the tolerance is the loaded sag (the configured pallet on the carriage) plus
                # a margin -- a STOP while a loaded ramp moves keeps the target, the pallet is not set down again.
                try:  # the engine's pallet body, where the API gives it
                    engine_pallet_kg_ = float(pallet.get_mass())
                except Exception:  # noqa: BLE001 -- not every prim wrapper has it
                    engine_pallet_kg_ = None
                loaded_kg_, loaded_why_ = loaded_lift_mass_kg(
                    Path(__file__).resolve().parents[2] / "config" / "site_load_defaults.yaml",
                    Path(args.pallet_geometry).stem.replace("pallet_geometry_", ""),
                    setting_kg=float(settings["pallet_mass_kg"]), engine_kg=engine_pallet_kg_)
                state["teleop_lift"]["loaded_mass"] = loaded_why_
                loaded_sag_m = (plant_lift_sag_m(state.get("plant_backend") or {}, loaded_kg_)
                                or model_lift_sag_m(args.forklift_urdf, loaded_kg_))
                live_loaded_tolerance_ = max(LiveTeleopLimits().lift_hold_tolerance_m, loaded_sag_m + LOADED_HOLD_MARGIN_M)
                state["teleop_lift"].update(loaded_sag_m=loaded_sag_m, loaded_hold_tolerance_m=live_loaded_tolerance_)
            live_pallet_perm = (LivePalletPermit(obstacle["layer"].permission.config.stopping,
                                                 step_m=obstacle["layer"].permission.config.step_m)
                                if obstacle is not None and not args.live_test_no_pallet_permit else None)
            # Plan D14: the same permit without the recovered pallet's exemption, asked in the manual clear only --
            # the clear ends when it allows the drive's own reverse bundle (Codex D14 design rounds 2-3 P2-1).
            live_pallet_full = (LivePalletPermit(obstacle["layer"].permission.config.stopping,
                                                 step_m=obstacle["layer"].permission.config.step_m)
                                if live_pallet_perm is not None else None)
            core.hooks.test_recovery_blocked = args.live_test_recovery_blocked or False
            core.hooks.test_return_correction_drops = int(args.live_test_return_correction_drops)  # plan D11 tests

            live_withdraw = {"open": None, "watch": False}  # plan D14: the uncertified teleop withdraw's episode
            live_injected_ = {}  # plan section 4: the --live-test injections done this session (each once)

            def live_teleop_withdraw(t_, out_, rear_):
                """Plan D14 (main condition 4): every stretch the recovery's straight reverse moves is recorded as an
                uncertified teleop withdraw; the contact watch runs through it and until the truck stands."""
                moving_ = (out_.source == "teleop" and out_.policy.drive_mode == "reverse_straight"
                           and abs(float(out_.speed_mps)) > 1e-9)
                depth_ = core.cargo.depth(rear_) if core.cargo.anchor is not None else None
                odom_ = [float(v) for v in (slam["odom_rear"] if slam is not None else rear_)][:3]
                ep_ = live_withdraw["open"]
                if moving_ and ep_ is not None and ep_.get("stop_reason") is not None:
                    ep_.pop("stop_reason")  # moving again before it stood: the same stretch
                if moving_ and ep_ is None:
                    ep_ = live_withdraw["open"] = {"start_s": float(t_), "start_depth_m": depth_,
                                                   "start_rear": [float(v) for v in rear_], "start_odom": odom_,
                                                   "pallet_id": (core.cargo.recovery_context or {}).get("pallet_id")}
                if ep_ is not None:
                    # Kept up to date until the truck stands, the braking included (Codex D14 impl round 1 P3).
                    ep_.update(end_s=float(t_), end_depth_m=depth_, end_rear=[float(v) for v in rear_], end_odom=odom_)
                    if not moving_ and ep_.get("stop_reason") is None:
                        ep_["stop_reason"] = ("stop" if out_.mode == "STOPPED" or out_.stop_kind == "preempt"
                                              else "mode_change" if out_.mode != "TELEOP"
                                              else "misaligned" if out_.policy.reason == "recovery:misaligned"
                                              else "evidence" if out_.policy.reason == "recovery:evidence"
                                              else "unknown" if out_.policy.reason == "recovery:unknown"
                                              else "stopped")
                live_withdraw["watch"] = moving_ or (live_withdraw["watch"] and not live.arbiter.stop_confirmed)
                if ep_ is not None and not live_withdraw["watch"]:
                    live_teleop_withdraw_close(t_, ep_.pop("stop_reason", None) or "stopped")

            def live_teleop_withdraw_close(t_, why_):
                ep_ = live_withdraw["open"]
                if ep_ is None:
                    return
                ep_.update(end_s=float(t_), end_reason=why_)
                if ep_.get("end_odom") is not None:
                    # In odometry: a SLAM release inside the stretch (the free verdict's) moves the map poses
                    # without the truck moving (Codex D14 impl round 2 P3).
                    ep_["distance_m"] = float(math.hypot(ep_["end_odom"][0] - ep_["start_odom"][0],
                                                         ep_["end_odom"][1] - ep_["start_odom"][1]))
                state.setdefault("uncertified_teleop_withdraw", []).append(ep_)
                live_withdraw["open"] = None

            def live_unlock_wheels():  # persistent console plan D1 step 5: the dwell's lock, released as the loop does
                if wheel_lock["q"] is not None:
                    plant.controller().set_gains(kps=wheel_lock["gains"][0], kds=wheel_lock["gains"][1])
                    wheel_lock["events"][-1]["release_s"] = float(book_clock["t"])
                    wheel_lock["q"] = None

            def live_judge_delivery():  # D1 step 6: the batch run's delivery check, on this mission's truth
                final_pallet_, _ = pallet.get_world_pose()
                return delivery_verdict(final_pallet_, base_pose,
                                        (truth_destination.x_m, truth_destination.y_m, truth_destination.yaw_rad),
                                        pallet_depth_m=geometry.pallet_depth_m,
                                        axle_to_fork_tip_m=args.axle_to_fork_tip_m,
                                        rear_axle_offset_m=args.rear_axle_offset_m, exit_clearance_m=EXIT_CLEARANCE_M)

            # the vehicle-side F1 block (docs/plans/2026-11-08-f1-vehicle-block.md 2.2): from this runner's own record,
            # cross-checked with the relocalizer's estimate where the early console holds one; latched by the runtime
            from forklift_core.localization.start_reloc import autonomy_block

            estimate_ = getattr(getattr(reloc_console, "reloc", None), "estimate", None)
            start_block_ = autonomy_block(start_reloc, args.operator_placed_auto,
                                          estimate_source=None if estimate_ is None else estimate_.source)
            if start_reloc is not None:
                start_reloc["autonomy"] = "blocked" if start_block_ is not None else "allowed"
            start_block_ = None if start_block_ is None else (start_block_, (start_reloc or {}).get("source"))
            live = LiveRuntime(
                core, LiveHooks(zero_wheels=live_zero_wheels, hold_lift=live_hold_lift,
                                lift_position=lambda: float(plant.sample().lift_m),  # 4b
                                camera=live_camera, grid=live_grid, scan=live_scan),
                output=Path(args.output), port_file=args.live_port_file, dt=1 / 120, factor=args.live_factor,
                # The human and network time limits scaled by the declared factor f (plan C4a): the truck in the sim
                # moves f metres of sim for a wall metre's worth, so a wall limit of L/f bounds the same sim
                # distance as L does on a real truck. The lease is administrative and only kept above the command age.
                # Real-time plan D7: a catch-up burst runs at most catchup_steps / 120 sim s ahead of f x wall, so
                # the wall limits give that much up to bound the same sim distance as before.
                # (one function: B-P2c's early console builds its arbiter with it, and the runtime adopts that one)
                config=live_arbiter_config(args, lift_limit_m=live_lift_limit_, catchup_steps=live_catchup_),
                # B-P2c: a relocalizing run's early console -- its arbiter, link, channels and server -- adopted
                **({} if reloc_console is None else {"parts": reloc_console.parts}),
                start_block=start_block_,
                camera_pixel_lag_s=args.live_camera_pixel_lag_s,
                host=args.live_host, web_root=args.live_web_root,
                test_step_delay_s=args.live_test_step_delay_ms / 1000.0, camera_freeze=freeze_,
                test_stop_in_capture=args.live_test_stop_in_capture,
                catchup_steps=live_catchup_,
                port=args.live_port, supervised=args.live_supervised,
                end=LiveEndHooks(stop=live_zero_wheels, unlock_wheels=live_unlock_wheels,
                                 drain_trackers=trackers.close, judge_delivery=live_judge_delivery),
                # The page's teleop overlay (display only, contract 3); none without the perception camera.
                camera_model=None if live_cam_ is None else live_camera_model(
                    _bound["perception_calibration"], _bound["perception_mount"],
                    rear_axle_offset_m=args.rear_axle_offset_m, sent_width=640,
                    rides_lift=args.perception_mount != "legacy"))  # legacy hangs off base_link
            # the runner's planning curvature (a half steering play already taken out) in the state's limits: the
            # autonomous survey's explorer plans with it (plan A-v6 6.2, lead 2026-12-11)
            live.planner_curvature_inv_m = float(settings["planner_curvature_inv_m"])
            if reloc_console is not None:
                _EARLY["adopted"] = True  # the runtime closes its server from here on
            from forklift_core import kernels as live_kernels

            # Real-time plan D3: a live run takes the fastest kernels (a batch run stays on the reference unless told),
            # compiled (or loaded) before the first step, not in it.
            live_kernels.prefer_fast()
            lifecycle_mark("kernels_warm_up_start")
            state["kernels"] = {"mode": live_kernels.mode(), "warm_up_s": live_kernels.warm_up()}
            lifecycle_mark("kernels_warm_up_end")
            if os.environ.get("FORKLIFT_LIVE_ASYNC_PLAN", "1") != "0":
                # Real-time plan D8: the long plans go to a worker process; the control loop stands and goes on.
                from forklift_core.planning.plan_worker import PlanWorker, worker_env

                # plan D11: the worker runs the live kernels, warmed up before it says ready (restarts too)
                env_ = worker_env(live_kernels.mode())
                if args.live_test_kill_worker and args.live_epoch in (None, 1):
                    # Plan section 4 (U23): the worker exits as it starts the first preparation, inside the job -- no
                    # answer to race (Codex injection review round 2); the marker keeps the restarted one up
                    env_["FORKLIFT_TEST_WORKER_DIE_ONCE"] = f"observe_ladder:{Path(args.output) / 'worker_died'}"
                    state.setdefault("live_test_injections", []).append({"worker_dies_at": "observe_ladder"})
                core.jobs = PlanWorker(env=env_)
                state["async_plan_worker"] = {"pid": core.jobs.proc.pid, "kernels": core.jobs.kernels}
                if args.latency_plan_ms:
                    # Latency test B (plan 2026-11-11 2.4): each answer held until its arrival + d
                    core.jobs = latency_module.DelayedJobs(core.jobs, args.latency_plan_ms / 1000.0)
            else:  # persistent console plan D2: each mission is prepared by the worker
                raise ValueError("a live session needs the planning worker (FORKLIFT_LIVE_ASYNC_PLAN=0 is batch-only)")
            core.hooks.live_abort = lambda: live.stopped_in_tick  # the core stops right after a raw capture
            if args.live_capture_dump == "async":
                from capture_dump import CaptureDumper

                capture_dumper[0] = CaptureDumper(write_capture_dump)  # real-time plan G2-1a: a writer of its own
            if far_runtime is not None:
                # Plan 2026-10-22-live-far-recognition T1 (A): the far work on a thread of its own, applied on the
                # tick by tag; its files on the session's writer; no driving frame inside a capture session.
                far_live = frr.LiveFar(far_runtime, io=live.io)
                far_live.setup_zone = (tuple(far_runtime.zone_centre_xy), float(far_runtime.zone_radius_m))
                far_live.test_offset_used = False
                _plain_session = perception_capture.session
                perception_capture.session = lambda **kw_: frr.GuardedSession(_plain_session(**kw_), far_runtime)
                core.hooks.far_recognition_submit = far_recognition_submit_hook
                core.hooks.far_recognition_poll = far_recognition_poll_hook
                core.hooks.far_recognition_cancel = far_live.clear
                core.hooks.far_recognition_mission_end = far_recognition_mission_end_hook
            # plan D14 (main 2026-10-19): the loaded hold tolerance for the gate, a mission end and the manual lift
            live.loaded_hold_tolerance_m = live.arbiter.lift.loaded_tolerance_m = live_loaded_tolerance_
            core.lift_hold_tolerance = live.hold_tolerance  # the core's first pause holds the same way (Codex r5 P1)
            if live_loaded_tolerance_ is not None:  # plan D5 6c item 5: the loaded start waits for this lift
                core.loaded_lift_band = (float(loaded_sag_m), float(live_loaded_tolerance_))

            live_marker_ = None
            if args.live_test_marker and live_cam_ is not None:
                # The camera rides the fork carriage: a lift moving on a known wave moves the picture's horizon, so a
                # frame's pixels tell the lift height -- and so the sim time -- they were drawn at (plan C5). A plate
                # added mid-run did not show in the frames (2026-10-17). For a run that stays
                # PAUSED: the wave overrides the mission's lift target and the gate's latch at every physics step.
                def live_marker_(sim_s: float) -> None:
                    # Two sines of 2.0 and 3.1 s: no shift under 62 s maps the wave onto itself, so a lag cannot be
                    # read as a period off (Codex M-c round 16 P2). Within the joint's 0-0.28 m and 1 m/s.
                    target_ = 0.14 + 0.06 * (math.sin(2 * math.pi * sim_s / 2.0) + math.sin(2 * math.pi * sim_s / 3.1))
                    plant.hold_lift(target_)

            def live_step_world(render: bool) -> None:
                sim_ = float(world.current_time - initial_time)
                live.before_step(sim_)
                if live_marker_ is not None:
                    live_marker_(sim_ + 1 / 120)  # after the gate: the wave also runs past a stopped step's lift latch
                camera_ = live.camera_due(stepper["tick"], live_camera_phase_) and live_cam_ is not None  # D12b
                # Real-time plan S0: the step's own wall time by kind (render, scan, plain), the pacing sleep apart.
                # (step_world renders a video frame on its own when one is due: that step is a render step too.)
                scan_ = args.record_slam and stepper["tick"] % scan_every == 0
                frame_ = args.video and stepper["tick"] % fps_divisor == 0
                kind_ = "render" if (render or camera_ or frame_) else ("scan" if scan_ else "plain")
                if live.trace is not None:
                    live.trace.set("tick", stepper["tick"])
                    # The far frame's request is made inside step_world; the same expression here, for the record
                    # only (far_runtime.due is pure; Codex 5.12 implementation round 2 P2).
                    far_ = far_runtime is not None and far_runtime.due(stepper["tick"], observing=far_observing(
                        ms.phase == "observe" and state.get("near_capture", {}).get("status") != "pending"))
                    for flag_, on_ in (("live_camera", camera_), ("video", frame_), ("render_arg", render),
                                       ("scan", scan_), ("far", far_)):
                        if on_:
                            live.trace.flag(flag_)
                started_, cpu_ = time.perf_counter(), time.thread_time()
                step_world(render or camera_)
                live_timers.add(f"step.{kind_}", time.perf_counter() - started_, time.thread_time() - cpu_)
                if live.trace is not None:
                    live.trace.set("step_end", live.trace.now())
                odom_xy_ = None  # without SLAM no odometry position: the waiver integrates the speeds
                if slam is not None:
                    speed_, yaw_rate_ = slam.get("odom_speed"), float(slam.get("odom_yaw_rate", 0.0))
                    made_ = slam.get("odom_mono")
                    odom_xy_ = tuple(float(v) for v in slam["odom_rear"][:2])  # with the speed, same update
                else:
                    made_ = live.clock()
                    rates_ = plant.joint_velocities()[wheels]  # 4b
                    speed_, yaw_rate_ = float(np.mean(rates_[2:4])) * args.drive_geometry.wheel_radius_m, 0.0
                sample_ = plant.sample()  # 4b: the live loop's measured lift and steering (one read)
                live.after_step(float(world.current_time - initial_time), odom_speed=speed_, yaw_rate=yaw_rate_,
                                odom_mono=made_, rendered=camera_, render_sim_time_of=lambda rt: rt - initial_time,
                                lift_m=float(sample_.lift_m),  # plan D14: measured, for the manual lift
                                steering_rad=float(np.max(np.abs(sample_.steering))), odom_xy=odom_xy_)
                if live_marker_ is not None:
                    live.log({"lift_sim_t": float(world.current_time - initial_time),
                              "lift_m": float(plant.sample().lift_m),
                              "step_start_mono": live.step_start[-1][1]})  # sim -> wall for the lag (round 16 P1)

            def live_pallet_zones():
                """Plan D10: the target pallets' keep-out zones (map), as the permit and the pose check read them."""
                return live_zones_from(core.targets, pickup_zone if session is None
                                       else {id_: e_["zone"] for id_, e_ in live_session_["pallets"].items()})

            def live_permit(curvatures, direction, check):
                # The arbiter's own permission on the layer's latest grid, in the sim's time (plan C2: the world and
                # its sensors move in sim time); the snapshot is taken again only when a new scan came in.
                if live_perm is None:
                    return 0.0, "no_permission"
                layer_ = obstacle["layer"]
                now_ = float(world.current_time - initial_time)
                # a plain value first: a replayed record's layer answers only the calls it recorded (Codex impl P2)
                watch_ = layer_.watchdog(now_) if state.get("layer_budget") else None
                if watch_ is not None:
                    return 0.0, watch_  # the layer latency budget's watchdog holds teleop too (plan 2026-11-11)
                # The layer's own latest snapshot -- the one the mission's permission reads, with its shadow band and
                # known obstacles applied, made once per scan (a separate whole-map snapshot here cost more than a
                # live step and missed that processing).
                snap_ = layer_.snapshot
                if snap_ is None:
                    return 0.0, "no_snapshot"
                key_ = (id(snap_), float(snap_.stamp_s), obstacle["version"])
                loaded_ = core.cargo.loaded_outline()  # what the forks are in (plan D5a), not the phase name
                key_ = key_ + (loaded_,)  # a changed outline is not the cached check
                fp_, own_ = layer_.footprints(loaded_, direction)
                pose_ = tuple(float(v) for v in live_state["rear"])
                with live_timers.region("teleop.permit.lidar"):
                    result_ = live_perm.limit(snap_, key_, now_, layer_.last_scan_s, pose=pose_, curvatures=curvatures,
                                              direction=direction, check_speed_mps=check, footprint=fp_,
                                              own_footprint=own_)
                block_ = live_perm.last_block
                if block_ is not None and "first_cell_ij" in block_:
                    # the stage that made the nearest cell (a class lookup: a replayed layer answers only its calls)
                    source_ = getattr(type(layer_), "cell_source", None)
                    block_ = dict(block_, layer=None if source_ is None else source_(layer_, block_["first_cell_ij"]))
                live.note_permit(now_, direction, result_[0], block_)
                if args.live_test_permit_compare:
                    live_state["permit_calls"] = live_state.get("permit_calls", 0) + 1
                    if live_state["permit_calls"] % 12 == 0:
                        full_ = live_arc_permit(LiveDrivePermission(obstacle["layer"].permission.config), snap_,
                                                now_, layer_.last_scan_s, pose=pose_, curvatures=list(curvatures),
                                                direction=direction, check_speed_mps=check, footprint=fp_,
                                                own_footprint=own_)
                        # The true rear-axle pose, for the test's own reading of the path the truck drove against
                        # the bundle's arcs (offline, between comparisons); nothing decides on it (Codex M-c round
                        # 24: the odometry's yaw is integrated from the steering model and cannot check it).
                        tb_, tq_ = robot.get_world_pose()
                        tyaw_, _ = yaw_and_tilt(tq_)
                        truth_ = (float(tb_[0]) - abs(args.rear_axle_offset_m) * math.cos(tyaw_),
                                  float(tb_[1]) - abs(args.rear_axle_offset_m) * math.sin(tyaw_), float(tyaw_))
                        live.log({"permit_cmp": now_, "pose": pose_, "curvatures": list(curvatures),
                                  "direction": direction, "check_mps": check, "bundle": list(result_),
                                  "full": list(full_), "truth_rear": truth_, "silenced": scan_silenced(now_)})
                if live_pallet_perm is not None:
                    # Plan D10: the target pallets (grown by their margins) on the same arcs and outline; installed
                    # again on a new grid snapshot, a targets change or a correction (the pose moves without driving).
                    applied_ = obstacle.get("applied")
                    zones_ = live_pallet_zones()
                    ctx_ = core.cargo.recovery_context
                    pkey_ = (key_, None if applied_ is None else tuple(float(v) for v in applied_))
                    pose_zones_, pose_key_ = ((None, None) if pose_box["rt"] is None
                                              else pose_box["rt"].zones(zones_))
                    if pose_zones_ is not None:
                        # plan 3.3: the start not confirmed -- the union over every hypothesis, in odometry
                        # coordinates against the odometry's rear axle (a SLAM correction cannot move them)
                        odom_pose_ = tuple(float(v) for v in slam["odom_rear"])
                        with live_timers.region("teleop.permit.pose_union"):
                            pallet_ = live_pallet_perm.limit(pose_zones_, pose_key_, odom_pose_, curvatures, direction,
                                                             check, fp_, key=(key_, "pose_union"))
                    elif ctx_ is not None:
                        # Plan D14: the recovered pallet's own zone is exempted (inside it every arc is 0); the
                        # others stay, and so does the LiDAR permission above.
                        kept_ = [z for z in zones_ if z.zone_id != ctx_["pallet_id"]]
                        pallet_ = live_pallet_perm.limit(kept_, (core.targets.revision, "exempt", ctx_["pallet_id"]),
                                                         pose_, curvatures, direction, check, fp_, key=pkey_)
                        if ctx_["stage"] == "manual_clear" and direction < 0 and live_pallet_full is not None:
                            full_ = live_pallet_full.limit(zones_, core.targets.revision, pose_, curvatures,
                                                           direction, check, fp_, key=pkey_)
                            if min(full_[0], result_[0]) > 0.0:
                                core.manual_clear_done(now_)  # the drive's own reverse bundle is allowed without it
                    else:
                        pallet_ = live_pallet_perm.limit(zones_, core.targets.revision, pose_, curvatures, direction,
                                                         check, fp_, key=pkey_)
                    if pallet_[0] < result_[0]:
                        result_ = pallet_
                        live.note_permit(now_, direction, result_[0], None if result_[1] in ("ok", "limit") else {
                            "blocked": str(result_[1]), "layer": "pallet", "direction": int(direction),
                            "pose": [round(v, 4) for v in pose_]})
                return result_

            # Real-time plan S0 (docs/plans/2026-10-17-realtime-sim.md): each region's wall and CPU time, in the
            # status log once a wall second (forklift_core.perf); live only, so a batch run's calls are untouched.
            # The permission, grid, shadow and layer classes are timed (every instance -- the bundle's own
            # permissions too -- and nothing put on an instance, so a dump still pickles it), by caller where one
            # method serves several.
            import forklift_core.control.drive_permission as timed_permission
            from forklift_core.control.shadow_memory import ShadowMemory as TimedShadow
            from forklift_core.perception.obstacle_grid import ObstacleGrid as TimedGrid
            from forklift_core.perf import TIMERS as live_timers

            live_timers.enabled = True
            live_timers.wrap(world, "step", "isaac.step")
            if os.environ.get("FORKLIFT_LIVE_TICK_TRACE", "0") == "1":
                # Real-time plan 5.12 D12a: every live physics step's times, in memory, written at the live close.
                if os.environ.get("FORKLIFT_LIVE_ASYNC_PLAN", "1") == "0":
                    # A synchronous capture steps inside a control tick: its start and end would land in different
                    # rows (Codex 5.12 implementation P2-5).
                    raise ValueError("FORKLIFT_LIVE_TICK_TRACE needs the asynchronous planning (FORKLIFT_LIVE_ASYNC_PLAN)")
                from tick_trace import TickTrace

                live.trace = TickTrace(int(120 * args.max_sim_seconds) + 16, live.clock)
                world_step_untraced_ = world.step

                def world_step_traced_(*a_, **k_):
                    if live_timers.long_s is not None:
                        live_timers.sched_mark()  # 5.18 G2-0: the run-queue wait of a long call counts from here
                    live.trace.set("world_start", live.trace.now())
                    try:
                        return world_step_untraced_(*a_, **k_)
                    finally:
                        live.trace.set("world_end", live.trace.now())
                        if k_.get("render", a_[0] if a_ else False):
                            live.trace.flag("rendered")

                world.step = world_step_traced_
            if args.record_slam:  # the module and the scan cadence exist only with the recorded scans
                live_timers.wrap(planar_lidar, "cast_scan_flags", "lidar.cast", by_parent=True)
            if slam is not None:
                live_timers.wrap(slam["link"], "exchange", "slam.exchange")
            if obstacle is not None:
                layer_class_ = type(obstacle["layer"])
                for name_ in ("add_scans", "refresh", "limit", "check_candidate", "planner_grid"):
                    live_timers.wrap(layer_class_, name_, f"layer.{name_}", by_caller=True, by_parent=True)
                live_timers.wrap(TimedGrid, "snapshot", "grid.snapshot", by_caller=True, by_parent=True)
                live_timers.wrap(TimedShadow, "apply", "shadow.apply", by_parent=True)
                live_timers.wrap(TimedShadow, "_move", "shadow.move", by_parent=True)  # real-time plan D9d: is the 0.27 s spike the move?
                # D9d: the move was not it (d9a_1: 114 calls, at most 14 ms); time Python's garbage collections.
                # A collection can start at any allocation -- inside the status line's walk over the timers too --
                # so the callback only appends to its own list, folded into the timers at a tick's start (Codex D9
                # impl round 2: a callback adding a timer mid-walk raised "dictionary changed size").
                import gc as live_gc_

                gc_started_ = {}

                def live_gc_timer(phase, info):
                    if phase == "start":
                        gc_started_["t"] = time.perf_counter()
                    elif "t" in gc_started_:
                        gc_seen_.append((f"gc.gen{info.get('generation')}", time.perf_counter() - gc_started_.pop("t")))

                live_gc_.callbacks.append(live_gc_timer)
                for name_ in ("update", "allowed_speed", "check_path", "check_arc"):
                    live_timers.wrap(timed_permission.DrivePermission, name_, f"permission.{name_}", by_caller=True,
                                     by_parent=True)  # by_parent: the measurement mode only (5.22 M3)
            for name_, value_ in list(vars(type(core)).items()):  # every public step of the mission core
                if callable(value_) and not name_.startswith("_"):
                    live_timers.wrap(type(core), name_, f"core.{name_}")
            for name_ in ("plan_transport", "plan_transport_leg", "plan_return_leg", "plan_observation_leg",
                          "grid_world", "grid_kwargs", "final_straight_prefix"):  # the planner ports
                if callable(getattr(core.hooks, name_, None)):
                    live_timers.wrap(core.hooks, name_, f"plan.{name_}", by_caller=True)
            def live_prestart_(live_):
                if live_timers.long_s is not None:
                    for name_ in sorted(vars(core.hooks)):  # every port the core calls (capture, detection, dumps)
                        if callable(getattr(core.hooks, name_, None)) and not name_.startswith("__") and name_ not in (
                                "plan_transport", "plan_transport_leg", "plan_return_leg", "plan_observation_leg",
                                "grid_world", "grid_kwargs", "final_straight_prefix"):
                            live_timers.wrap(core.hooks, name_, f"hook.{name_}", long_only=True)
                lifecycle_mark("live_start_call")

            long_ms_ = os.environ.get("FORKLIFT_LIVE_LONG_CALLS_MS")
            if long_ms_:
                # Real-time plans 5.18 G2-0 / 5.20 G3-1a / 5.21 G5-0: every region call of at least this many
                # milliseconds, with its caller path, self time, thread CPU time, run-queue wait and trace row,
                # written at the live close (long_calls.json). The finer regions below are long-only: they enter
                # this record but not the status line's timers, which stay as they were. Off by default.
                if live.trace is None:
                    raise ValueError("FORKLIFT_LIVE_LONG_CALLS_MS needs FORKLIFT_LIVE_TICK_TRACE=1 (the rows it keys on)")
                live_timers.long_s = float(long_ms_) / 1000.0
                live_timers.where = lambda: {"row": live.trace.row_now(),
                                             "phase": "control" if live.trace.in_control else "step"}
                wrapped_ = {(type(core), n_) for n_, v_ in vars(type(core)).items()
                            if callable(v_) and not n_.startswith("_")}
                for name_, value_ in list(vars(type(core)).items()):  # the mission core's own private steps
                    if callable(value_) and name_.startswith("_") and not name_.startswith("__") \
                            and (type(core), name_) not in wrapped_:
                        live_timers.wrap(type(core), name_, f"core.{name_}", long_only=True)
                # The core's ports are wrapped just before the live start (live_prestart_), once every one is wired
                # (Codex review P2-4: prepare_start_ok, live_mission_ready/start and trace_ground are set after here).
                if obstacle is not None:
                    # 5.20 G3-1a: the scan processing's inner steps (1-3 ms each, under the long-call threshold) go to
                    # the status line's timers, each split by the region it ran inside (name<parent: _geometry runs
                    # under grid.snapshot<refresh and under the layer's own memory hits) -- in this measurement mode
                    # only, so a run without it logs as before.
                    import forklift_core.perception.obstacle_grid as timed_grid_module
                    import forklift_core.control.shadow_memory as timed_shadow_module

                    for name_ in ("_geometry", "_marks", "_clear_group", "_mark_disks", "_rect_mask", "prune"):
                        live_timers.wrap(TimedGrid, name_, f"grid.{name_}", by_parent=True)
                    for name_ in ("_line_close", "_dilate", "_erode"):
                        live_timers.wrap(timed_grid_module, name_, f"grid.{name_}", by_parent=True)
                    for name_ in ("_retained_stamps_batched", "band_cells", "whole_cells"):
                        if hasattr(timed_shadow_module, name_):
                            live_timers.wrap(timed_shadow_module, name_, f"shadow.{name_}", by_parent=True)
                    if callable(getattr(TimedShadow, "_retained_stamps", None)):
                        live_timers.wrap(TimedShadow, "_retained_stamps", "shadow._retained_stamps", by_parent=True)
                    for name_, value_ in list(vars(layer_class_).items()):
                        if callable(value_) and name_.startswith("_") and not name_.startswith("__"):
                            live_timers.wrap(layer_class_, name_, f"layer.{name_}", by_parent=True)
            live_permit_untimed_ = live_permit

            def live_permit(curvatures, direction, check):
                with live_timers.region("teleop.permit"):
                    return live_permit_untimed_(curvatures, direction, check)

        stepper["fn"] = step_world if live is None else live_step_world
        def teach_docking_reference(prior_site, taught_site, *, base_z=None, always_reference=False, install=True):
            """The docking reference scan at a destination (setup; each live mission at its own, plan D2). Returns
            what it would install; ``install=False`` (a live preparation) casts without changing the state."""
            # The taught station, fixed before the mission moves (Codex v3.8
            # impl P2): the planned delivery rear pose, the start's base height,
            # one ray cast with the truck left out. Truth enters here only.
            prior = site_poses(prior_site, geometry)["delivery"]
            prior_d = (prior.x_m, prior.y_m, prior.yaw_rad)
            # The station is taught at the true destination; the prior differs only
            # with --destination-prior-error-m (plan D7c δ runs).
            taught = site_poses(taught_site, geometry)["delivery"]
            delivery_d = (taught.x_m, taught.y_m, taught.yaw_rad)
            offset_d = abs(args.rear_axle_offset_m)
            if base_z is None:
                start_base, _ = robot.get_world_pose()
                base_z = float(start_base[2])
            base_d = np.array(
                [
                    delivery_d[0] + offset_d * math.cos(delivery_d[2]),
                    delivery_d[1] + offset_d * math.sin(delivery_d[2]),
                    base_z,
                ]
            )
            quat_d = np.array([math.cos(delivery_d[2] / 2), 0.0, 0.0, math.sin(delivery_d[2] / 2)])
            ray_origin, ray_directions = planar_lidar.laser_rays_world(
                base_d, quat_d, laser_mount, beam_angles
            )
            cast_reference_ = (recorded_function(isaac.cast_reference_scan, "SimTruth", "cast_reference_scan", boundary)
                               if early_ports else isaac.cast_reference_scan)
            ray_distances, ray_hits, ray_own = cast_reference_(
                ray_origin, ray_directions, scan_pattern.range_max_m, ignore_self=True
            )
            reference_ranges = scan_pattern.ranges_from_hits(ray_distances, ray_hits)
            taught_ = {"reference_points": laser_points(reference_ranges, beam_angles),
                       # Live (persistent console plan D2, Codex P2-8): the cast pose always goes with its scan -- a
                       # later mission's prior drifts from the truth the scan was cast at.
                       "reference": list(delivery_d) if (args.d7_docking or args.destination_prior_error_m
                                                         or getattr(args, "destination_prior_error_along_m", 0.0)
                                                         or always_reference) else None,
                       "fields": dict(delivery_rear_prior=list(prior_d),
                                      reference_beams=int(np.isfinite(reference_ranges).sum()),
                                      reference_self_hits_dropped=int(ray_own), reference_base_z_m=base_z)}
            if install:
                install_docking_reference(taught_)
            return taught_

        def install_docking_reference(taught_):
            slam["reference_points"] = taught_["reference_points"]
            if taught_["reference"] is not None:
                slam["docking"]["delivery_rear_reference"] = taught_["reference"]
            slam["docking"].update(taught_["fields"])

        if slam is not None:
            teach_docking_reference(scenario.destination, truth_destination)
        if near is not None:
            check_near_contract()
        if boundary is not None:
            # The services the mission logic calls (M-a0.5 ports); the physics step is one recorded call so
            # what the services do inside it (SLAM receive, scans, odometry) is not recorded as the core's.
            from forklift_core.mission.boundary_record import DictWatch

            # What the physics step writes into the core's dictionaries (services updated per tick), and the
            # scans the core reads back (docking reads last_sent_ranges, the permission diagnostics last_raw).
            # Format 2 also watches the SLAM log the step fills (its lists only grow; the run writes it at the end
            # -- a replay that does not step must still hold it, M-a1 replay R5).
            watched_log_ = early_ports and slam_log is not None
            far_lists_ = far_recognition_ if early_ports else None  # format 2 with the far recognition
            step_watch = DictWatch(
                boundary.recorder,
                {"slam": slam, "obstacle": obstacle, **({"slam_log": slam_log} if watched_log_ else {}),
                 # format 2: the tyre contact log the step appends to the state (an evaluation record)
                 **({"state": state} if early_ports else {}),
                 # the far runtime's driving frames, taken inside the step (FAR_SUMMARY_LISTS)
                 **({"recognition": far_lists_} if far_lists_ is not None else {})},
                keys={"slam": ["stop_now", "tracker_speed", "odom_speed", "odom_rear", "odom_yaw_rate", "scan_id",
                               "last_scan_odom_base", "last_scan_estimate_rear", "last_sent_ranges", "records",
                               "last_command",  # M-a3 (plan E9): a preempt sets it inside the step
                               "applied_speed"],  # plan 2026-10-24-goal-creep-stall: and the applied wheel speed
                      "obstacle": ["version", "last_stamp", "applied", "last_raw", "scans"],
                      **({"slam_log": list(slam_log)} if watched_log_ else {}),
                      # M-a3 (plan E9): a preempt sets the applied command and its slew inside the step
                      **({"state": ["tyre_contact_rows", "applied_command", "command_speed", "preempt_seen_s",
                                    # the C2 injection's step pallet shift (review 2 P2-2: a replay runs no step)
                                    *(("near_end_step_shift_max_m",) if near_end_detour_ is not None else ()),
                                    # K1's watch (plan 2.2), written by the physics steps; only with the option
                                    *(("near_loose_watch",) if near_loose_watch_ is not None else ()),
                                    # A2b plan 4: a raised job's contacts and tilt counts, written by the steps
                                    *(("support_contacts",) if raised_plan_ is not None else ()),
                                    *(("raised_tilt",) if raised_tilt_ is not None else ()),
                                    # A2b-2: an injection's record, changed inside a step (contacts_unreadable)
                                    *(("raised_inject",) if getattr(args, "raised_inject", None) else ())]}
                         if early_ports else {}),
                      **({"recognition": list(FAR_SUMMARY_LISTS)} if far_lists_ is not None else {})},
                append_only={"records", "scans", *(slam_log if watched_log_ else ()),
                             *(("tyre_contact_rows",) if early_ports else ()),
                             *(FAR_SUMMARY_LISTS if far_lists_ is not None else ())},
            )
            if not early_ports:  # format 2 made these ports at the hand-over
                robot = RecordingProxy(robot, "Vehicle", boundary)
                plant.robot = robot  # the actuation follows the rebinding (P0-4 4a)
                pallet = RecordingProxy(pallet, "SimTruth", boundary)
                world = RecordingProxy(world, "Clock", boundary)
                cells.world, cells.robot = world, robot  # the capture's callbacks read the proxies from here on
            if slam is not None:
                slam["tracker"] = RecordingProxy(slam["tracker"], "Slam", boundary)
            if obstacle is not None and not early_ports:
                obstacle["layer"] = RecordingProxy(obstacle["layer"], "Obstacles", boundary,
                                                   child_ports={"permission": "Permission"})
            if args.use_perception:
                # A capture steps physics inside itself: the same watch covers what those steps change.
                perception_capture = RecordingProxy(perception_capture, "Capture", boundary,
                                                    watches={"capture": step_watch})
            stepper["fn"] = recorded_function(stepper["fn"], "Vehicle", "step", boundary, watch=step_watch)
            # The pocket camera's frame read and selection with what it feeds the near tracker and the
            # pocket check (services), and what that changes in the core's dictionaries.
            read_pocket_frame = recorded_function(
                read_pocket_frame, "Frames", "read_pocket_frame", boundary,
                watch=DictWatch(
                    boundary.recorder, {"pocket": pocket, "near": near},
                    keys={"pocket": ["await_still_frame", "still_frame_s", "still_frames", "frames_read",
                                     "frames_without_time", "frames_bad_time", "silenced_frames"],
                          "near": ["last_stamp", "last_fed_stamp", "mismatch", "unbounded", "frames", "events"]},
                    append_only={"frames", "events"},
                ),
            )
            # Branch coverage (plan D2): the record lists of the core's dictionaries that grew in a tick name the
            # branches it took (a transition, a replan, a retry, a stop event...); the per-tick logs are left out.
            per_tick_lists = {"state.samples", "state.tyre_contact_rows", "slam.control", "slam.records",
                              "obstacle.scans", "near.frames", "near.ticks", "pocket.history"}
            branch_counts: dict = {}

            def branch_probe() -> list:
                grown = []
                for name_, d_ in (("state", state), ("obstacle", obstacle), ("near", near), ("slam", slam),
                                  ("pocket", pocket)):
                    if not isinstance(d_, dict):
                        continue
                    for k_, v_ in list(d_.items()):
                        key_ = f"{name_}.{k_}"
                        if not isinstance(v_, list) or key_ in per_tick_lists:
                            continue
                        start_ = branch_counts.get(key_, 0)
                        for item_ in v_[start_:]:
                            # A branch id from the new record's identifying fields (a transition's from/to, a
                            # hold event, a replan kind or reason), not only the list that grew (Codex M-a1).
                            tag_ = ",".join(
                                f"{k}={item_[k]}" for k in ("from", "to", "event", "kind", "reason", "phase", "status")
                                if isinstance(item_, dict) and isinstance(item_.get(k), (str, int, float, bool))
                            ) if isinstance(item_, dict) else ""
                            grown.append(f"{key_}[{tag_}]" if tag_ else key_)
                        branch_counts[key_] = len(v_)
                return grown

            branch_probe()  # the counts the loop starts from
            _BOUNDARY_RECORD["probe"] = branch_probe  # an exit tick closes with its branches too
            # Core-side wall-clock reads (planning deadlines) through a Clock proxy of this module's `time`.
            if not early_ports:
                _BOUNDARY_RECORD["time"] = time
                globals()["time"] = RecordingProxy(time, "Clock", boundary)
        if early_ports:
            boundary.recorder.tick_end(outputs={"bootstrap": True}, branches=[])
        from forklift_core.perf import CONTEXT as perf_context

        if live is not None and slam is not None and (os.environ.get("FORKLIFT_LIVE_ASYNC_SLAM", "1") != "0"
                                                      or slam.get("bundle") is not None or slam.get("gyro") is not None):
            # (a gyro run warms up here on every live path, so no control tick -- teleop included -- comes before its
            # first bias: gyro plan v5 A3, Codex round 3)
            # Real-time plan D9a: SLAM warms up before the first control tick, in lockstep (the bridge waits a second
            # for each start-up scan slam_toolbox drops), the truck standing; then the link stops waiting and the
            # tracker's age limit only backs up the reply deadline (Codex D9 1st P2-2, P2-3).
            prewarm_wall_ = time.monotonic()
            prewarm_steps_ = 0
            if reloc_console is not None:
                # B-P2c: the lockstep replies wait with the early console serviced (Codex B-P2c design P2); the raw
                # client is back before the async link takes its socket
                reloc_console.service("prewarm")
                slam_lockstep_ = slam["link"]
                slam["link"] = ServicedExchange(slam_lockstep_, reloc_console.service)
            try:
                while slam["tracker"].mode == "warming_up" or (slam.get("gyro") is not None
                                                               and slam["gyro"]["bias"] is None):
                    if reloc_console is not None:
                        reloc_console.gate("prewarm")  # a STOP queued meanwhile, before the step (Codex P2)
                    step_world(False)
                    prewarm_steps_ += 1
                    if reloc_console is not None:
                        reloc_console.service("prewarm")
                    # the tracker's own limit; a gyro still without its first bias ends on the tick's
                    # FIRST_BIAS_LIMIT_S check (gyro_first_bias_timeout), the rule the batch path and the age tool use
                    if prewarm_steps_ > 120 * 60 and (slam.get("gyro") is None
                                                       or slam["tracker"].mode == "warming_up"):
                        raise SessionFailure("slam_prewarm_timeout")
            finally:
                if reloc_console is not None:
                    slam["link"] = slam_lockstep_
            if os.environ.get("FORKLIFT_LIVE_ASYNC_SLAM", "1") != "0":
                # (a localization run warms up -- its map checks -- before the server opens either way, plan L4)
                slam["async_link"] = slam["module"].AsyncSlamLink(
                    slam["link"], deadline_s=SLAM_LIVE_REPLY_DEADLINE_S, queue_max=SLAM_LIVE_QUEUE_MAX)
                slam["tracker"].max_age_s = 0.25 + SLAM_LIVE_REPLY_DEADLINE_S * args.live_factor
            if slam.get("bundle") is not None:
                # L4 passed (the tracker leaves warming up only on the bridge's checked 7th reply, its map confirmed)
                live.slam_info = {"mode": "localization", "map_id": slam["bundle"].map_id, "map_loaded": True,
                                  **({"choice": args.slam_choice} if args.slam_choice else {})}
            elif args.slam_choice:
                # live-default plan 5d: an online-mapping session the launcher named says so on the console (and why:
                # "mapping (fallback: ...)" when no accepted survey map was there), never by the field's absence alone
                live.slam_info = {"mode": "mapping", "choice": args.slam_choice}
            # a gyro run on the sync link warms up here too, but carries no async record -- its warm-up is in
            # gyro_heading's prewarm (gyro plan v5 A3, Codex round 4)
            if os.environ.get("FORKLIFT_LIVE_ASYNC_SLAM", "1") != "0" or slam.get("bundle") is not None:
                state["slam_async"] = {"prewarm_steps": prewarm_steps_,
                                       "prewarm_sim_s": float(world.current_time - initial_time),
                                       "prewarm_wall_s": time.monotonic() - prewarm_wall_,
                                       "reply_deadline_s": SLAM_LIVE_REPLY_DEADLINE_S,
                                       "queue_max": SLAM_LIVE_QUEUE_MAX,
                                       "tracker_max_age_s": slam["tracker"].max_age_s, "max_depth": 0}
            if start_reloc is not None:
                # B-P2 plan 1.2 step 11: the verdict's record at the tick the session is ready (every warm-up done,
                # no step before the server opens) -- the SLAM pose against the same tick's truth and the estimate;
                # nothing reads it back
                verdict_base_, verdict_q_ = robot.get_world_pose()
                start_reloc["verdict"] = {
                    "sim_s": float(world.current_time - initial_time),
                    "slam_base": [float(v) for v in compose(slam["tracker"].applied[0], slam_odom_base())],
                    "truth_base": [float(verdict_base_[0]), float(verdict_base_[1]),
                                   float(yaw_and_tilt(verdict_q_)[0])],
                    "estimate_base": list(start_reloc["estimate"])}
                if reloc_console is not None:
                    # B-P2c: localization ready -- kept in every later port-file write (Codex B-P2c design P2), so
                    # the supervisor tells it from a relocalization that failed even past a quick end
                    live.port_extra["localized_wall"] = time.time()
                    reloc_console.service("ready")
        if live is not None:
            # Real-time plan D9d: what was built so far (the stage, the scene, the planners' tables) is frozen out of
            # the garbage collector's walks; a full collection then walks only what the run makes (d9d_2/3/sc: a 0.30-
            # 0.35 s generation-2 collection near sim 174 s was the remaining long tick).
            import gc as live_gc_freeze_

            live_gc_freeze_.collect()
            live_gc_freeze_.freeze()
            state["gc_frozen_objects"] = live_gc_freeze_.get_freeze_count()
            # Persistent console plan D2: what every mission of this session starts from. The candidates and the
            # pickup's prior are copied now (options.observation_waypoints is changed in place at each adoption).
            from forklift_core.mission.baseline import MissionBaseline
            from forklift_core.mission import adoption_zone as ADOPTION_ZONE
            from forklift_core.mission.adoption_zone import AdoptionZone
            from forklift_core.planning import Pose2D as LivePose
            from forklift_core.planning.observation_viewpoints import relocate_waypoints
            from forklift_core.planning.pallet_mission import PalletSite as LiveSite

            live_session_ = {
                "scenario": scenario,
                # Plan 2026-10-22-session-scene-pallet-props 2.4: what each pallet's preparation starts from -- its
                # candidates, the pose they move with (registered; the truth pickup for a v1 or bay run, as before),
                # its zone and bounds. One pallet here (P-1); a session scene (PR 3) gives each its own.
                "pallets": {"P-1": {
                    "template": [tuple(float(v) for v in w) for w in args.observation_waypoints],
                    "reference": (float(scenario.pickup.x_m), float(scenario.pickup.y_m), float(scenario.pickup.yaw_rad)),
                    "zone": pickup_zone, "bounds": pickup_bounds, "adoption_zone": adoption_zone_first}},
                "nominal": {},  # a session's drawn slots, id -> (x, y, yaw); none for P-1 alone
                "shape": (float(geometry.pallet_depth_m), float(geometry.pallet_width_m),
                          float(args.pallet_geometry_loaded.overall_height_m)),
                "wait": scenario.start_rear,
                # the destinations' truth (simulation only): D-1 the scenario's, D-0 the first pallet's own place
                "truth": {"D-1": truth_destination, "D-0": scenario.pickup},
                "far_zones": {},  # a session's search zone per pallet (plan 2026-10-22-rigid-session-pallets 2.5)
                "base_z": float(slam["docking"].get("reference_base_z_m")) if slam is not None
                and slam["docking"].get("reference_base_z_m") is not None else None,
            }

            if session is not None:
                # Plan 2026-10-22-rigid-session-pallets 2.5: each pallet's own candidates, reference (its registered
                # pose), zone (the pickup prior from its centre range) and far search zone; the drawn slots; the
                # slots' truth (a session's destination is its slot).
                from scene_file import zone_rect as session_zone_rect

                live_session_["pallets"] = {
                    p_.pallet_id: {"template": [tuple(float(v) for v in w) for w in p_.observation_waypoints],
                                   "reference": (float(p_.registered.x_m), float(p_.registered.y_m),
                                                 float(p_.registered.yaw_rad)),
                                   "zone": session_zone_rect(p_.zone, geometry.pallet_depth_m, geometry.pallet_width_m),
                                   "bounds": None,
                                   # plan 2026-10-28-adoption-zone-check: the zone's own centre range, not grown
                                   "adoption_zone": AdoptionZone(p_.zone.x_min_m, p_.zone.x_max_m, p_.zone.y_min_m,
                                                                 p_.zone.y_max_m, "session_zone",
                                                                 yaw_centre_rad=p_.zone.yaw_centre_rad,
                                                                 yaw_half_rad=p_.zone.yaw_half_rad)}
                    for p_ in session.pallets}
                live_session_["nominal"] = {p_.pallet_id: (p_.nominal.x_m, p_.nominal.y_m, p_.nominal.yaw_rad)
                                            for p_ in session.pallets}
                live_session_["far_zones"] = {
                    p_.pallet_id: (((p_.zone.x_min_m + p_.zone.x_max_m) / 2, (p_.zone.y_min_m + p_.zone.y_max_m) / 2),
                                   math.hypot((p_.zone.x_max_m - p_.zone.x_min_m) / 2,
                                              (p_.zone.y_max_m - p_.zone.y_min_m) / 2))
                    for p_ in session.pallets}
                live_session_["truth"] = {d_: site_ for d_, site_ in session.destinations}

            from forklift_core.safety.pallet_permit import preparation_obstacle as live_preparation_obstacle
            from forklift_core.safety.pallet_permit import SESSION_PRIOR_GROW_M
            from forklift_core.safety.pallet_permit import session_pallet_props as live_session_pallet_props

            def prep_obstacle_of(entry_, at_first_, pose_=None):
                """The pallet obstacle the next preparation's observation plan holds (plan D4b item 1)."""
                zone_ = live_session_["pallets"][entry_.pallet_id]["zone"] if at_first_ else None
                return live_preparation_obstacle(entry_, zone_, pose=pose_,
                                                 size=(geometry.pallet_depth_m, geometry.pallet_width_m))

            def session_scenario_(exclude_id_, moved_=None, moved_ids_=(), slot_anchors_=None):
                """The session scene a preparation plans in (plan 2026-10-22-session-scene-pallet-props 2.6): the
                static props and the other pallets by their basis (decision D1: a prior one at its drawn slot +
                SESSION_PRIOR_GROW_M). With P-1 alone there are no others: the scene's own props, as before. ``slot_anchors_``: the
                delivered pallets anchored to their slots, in the goal's frame (plan 2026-10-22-slot-anchored-
                neighbours 2.4)."""
                others_ = live_session_pallet_props(core.targets, exclude_id=exclude_id_, nominal=live_session_["nominal"],
                                                    shape=live_session_["shape"], prior_grow_m=SESSION_PRIOR_GROW_M, moved=moved_,
                                                    moved_ids=moved_ids_, slot_anchors=slot_anchors_)
                base_ = live_session_["scenario"]
                return base_ if not others_ else replace(base_, props=tuple(base_.props) + others_)

            def session_extra_rects_():
                """The mission's other pallets' planning outlines in the planning frame, for the near straight's sweep
                (the docking dry run checks their true outlines, ``session_truth_rects_``)."""
                mission_ = core.commands.mission
                return [p_.rectangle for p_ in live_session_pallet_props(
                    core.targets, exclude_id=None if mission_ is None else mission_.pallet_id,
                    nominal=live_session_["nominal"], shape=live_session_["shape"], prior_grow_m=SESSION_PRIOR_GROW_M)]

            if len(live_session_["pallets"]) > 1:  # P-1 alone: no others, the list as it was
                # The docking dry run's obstacles are the world's truth (its poses are moved into the truth frame):
                # the other pallets where they stand now, not their planning outlines (Codex PR 3 impl round 1 P2).
                session_extra_["fn"] = lambda: list(session_truth_rects_)
            if session is not None:  # plan 2026-10-22-rigid-session-pallets 2.6: the near straight swept past them
                core.options.near_capture_neighbour_sweep = True
                core.hooks.session_neighbour_rects = session_extra_rects_

            # Plan 2026-10-22-slot-anchored-neighbours 2.2-2.4: a delivered pallet anchored to its slot for the later
            # missions' delivery straight and withdraw -- its mission's evidence kept at the end, decided before the
            # next payload (and again at the adoption), the anchors this mission planned with kept for the hook.
            session_anchor_ = {}  # pallet id -> destination id, decided
            session_anchor_evidence_ = []  # the ended missions' evidence, waiting for their result
            session_anchors_planned_ = {}  # pallet id -> pose: what this mission's plan anchored
            session_mission_from_ = [0]  # the transitions index this mission started at
            session_slots_ = ({} if session is None else
                              {did_: (float(s_.x_m), float(s_.y_m), float(s_.yaw_rad)) for did_, s_ in session.destinations})
            if session is not None:
                from session_pallets import anchor_poses as session_anchor_poses, decide_anchor as session_decide_anchor

                state["session_slot_anchor_log"] = []
                far_end_ = getattr(core.hooks, "far_recognition_mission_end", None)

                def session_mission_end_(t_):
                    """The mission's evidence for its pallet's anchor (plan 2.2), at its end, before its result."""
                    mission_ = core.commands.mission
                    if mission_ is not None and core.commands.adopted_id == core.commands.mission_id:
                        entry_ = core.targets.pallets.get(mission_.pallet_id)
                        docking_ = ((slam or {}).get("docking") or {}) if slam is not None else {}
                        session_anchor_evidence_.append({
                            "mission_id": core.commands.mission_id, "pallet_id": mission_.pallet_id,
                            "destination_id": mission_.destination_id, "t": float(t_),
                            "docking_accepted": bool(docking_.get("accepted_any")),
                            "lowered": any(tr_["from"] == "lower" and tr_["to"] == "withdraw"
                                           for tr_ in state["transitions"][session_mission_from_[0]:]),
                            "delivered": (entry_ is not None and entry_.state == "delivered"
                                          and entry_.basis == "delivered" and entry_.pose is not None),
                            "trace_valid": bool(pallet.current == mission_.pallet_id and trace_evidence.valid),
                            "end_phase": core.ms.phase})
                    if far_end_ is not None:
                        far_end_(t_)

                core.hooks.far_recognition_mission_end = session_mission_end_

            def session_anchor_decide_(t_):
                """Plan 2.2: the ended missions' evidence decided once their results are in; the last mission's pallet
                (the mission's until the switch) refused when its trace evidence went invalid since."""
                if session is None:
                    return
                results_ = {r_.get("mission_id"): r_ for r_ in live.results.message()["results"]}
                for ev_ in list(session_anchor_evidence_):
                    result_ = results_.get(ev_["mission_id"])
                    if result_ is None:
                        continue  # its result is not in yet: not anchored meanwhile
                    session_anchor_evidence_.remove(ev_)
                    now_ = bool(pallet.current != ev_["pallet_id"] or trace_evidence.valid)
                    ok_, why_ = session_decide_anchor(ev_, reason=result_.get("reason"), trace_valid_now=now_)
                    if ok_:
                        session_anchor_[ev_["pallet_id"]] = ev_["destination_id"]
                    else:
                        session_anchor_.pop(ev_["pallet_id"], None)
                    state["session_slot_anchor_log"].append({**ev_, "decided_t": float(t_), "anchored": ok_,
                                                            "why": why_, "result_reason": result_.get("reason")})
                if pallet.current in session_anchor_ and not trace_evidence.valid:
                    session_anchor_.pop(pallet.current)
                    state["session_slot_anchor_log"].append({"pallet_id": pallet.current, "decided_t": float(t_),
                                                            "anchored": False, "why": "trace_invalid_now"})
                # a pallet carried again is no anchor (its next mission's end decides it anew)
                for pid_ in [p_ for p_ in session_anchor_ if core.targets.pallets[p_].state != "delivered"]:
                    session_anchor_.pop(pid_)

            def session_anchor_poses_(did_, goal_, own_id_):
                """The anchors in the goal's frame for a mission to ``did_`` with goal ``goal_`` (plan 2.1) -- its
                neighbours only: its own pallet is no obstacle of its plan (Codex impl round 1 P3)."""
                kept_ = {p_: d_ for p_, d_ in session_anchor_.items() if p_ != own_id_}
                if session is None or not kept_:
                    return {}
                return session_anchor_poses(kept_, session_slots_, did_,
                                            (float(goal_.x_m), float(goal_.y_m), float(goal_.yaw_rad)))

            # CT-2 D5 (docs/plans/2026-10-24-ct2-next-pick.md): pick_request answered from a snapshot of the asking
            # tick (the targets, the truck, home = the wait pose, the scene, the planner's neighbour arguments and each
            # destination's slot anchors), computed on the planning worker
            from forklift_core.live.pick import PICK_DEADLINE_MS, PickService
            from forklift_core.mission.next_pick import PickSnapshot

            def next_pick_snapshot_():
                import copy as pick_copy

                rear_ = live_state.get("rear")
                wait_ = live_session_["wait"]
                # the ended missions' anchor evidence decided first, as a preparation does before its payload (plan
                # 2026-10-22-slot-anchored-neighbours 2.2; Codex CT-2 impl r1 P2): else the last delivered pallet's
                # slot anchor is missing from the pick
                session_anchor_decide_(live_state.get("t", 0.0))
                anchors_ = {did_: session_anchor_poses_(did_, pose_, None) or {}
                            for did_, pose_ in core.targets.destinations.items()}
                return PickSnapshot(pick_copy.deepcopy(core.targets), None if rear_ is None else tuple(rear_),
                                    (float(wait_.x_m), float(wait_.y_m), float(wait_.yaw_rad)),
                                    live_session_["scenario"], geometry, float(planner_config.clearance_m),
                                    dict(live_session_["nominal"]), tuple(live_session_["shape"]),
                                    float(SESSION_PRIOR_GROW_M), slot_anchors=anchors_)

            def next_pick_pose_():
                rear_ = live_state.get("rear")
                return None if rear_ is None else {
                    "x_m": float(rear_[0]), "y_m": float(rear_[1]), "yaw_rad": float(rear_[2]),
                    "correction_version": None if obstacle is None else int(obstacle["version"])}

            live.enable_next_pick(PickService(next_pick_snapshot_, worker=core.jobs, pose=next_pick_pose_),
                                  PICK_DEADLINE_MS)

            def live_repick_blockers_(pallet_id_, destination_id_):
                """A manual re-pick of a put-down pallet, judged as the pick judges a pair, on this tick's snapshot
                (2026-10-28: the az8 line_m queue sent P-1 back for from behind P-2). In the tick: a submit is taken
                only from PAUSED with the truck standing, so the search's few hundred milliseconds stall nothing."""
                from forklift_core.mission.next_pick import pair_blockers

                return pair_blockers(next_pick_snapshot_(), pallet_id_, destination_id_)

            def unaligned_delivery_refusal_():
                """Plan 2.3: the delivery straight about to be driven with no accepted docking -- checked as before
                the anchors (the search stage's props, the delivery straight and the withdraw); the anchored pallets
                when it is blocked, None otherwise or when this mission planned with no anchor."""
                if not session_anchors_planned_:
                    return None
                from forklift_core.planning.pallet_mission import _straight_plan as ua_straight
                from forklift_core.planning.pallet_mission import scenario_props as ua_props
                from forklift_core.planning.pallet_mission import site_poses as ua_sites

                d_ = ua_sites(scenario.destination, geometry)
                props_ = ua_props(scenario)
                ok_ = (ua_straight(d_["predelivery"], d_["delivery"], 1, props_, geometry.loaded_footprint,
                                   scenario.bounds, planner_config.clearance_m).success
                       and ua_straight(d_["delivery"], d_["withdrawn"], -1, props_, geometry.unloaded_footprint,
                                       scenario.bounds, planner_config.clearance_m).success)
                state.setdefault("session_anchor_unaligned", []).append(
                    {"mission_id": core.commands.mission_id, "anchors": sorted(session_anchors_planned_),
                     "docking": ((slam or {}).get("docking") or {}).get("status") if slam is not None else None,
                     "old_check_clear": bool(ok_)})
                return None if ok_ else ",".join(sorted(session_anchors_planned_))

            if session is not None:
                core.hooks.unaligned_delivery_refusal = unaligned_delivery_refusal_

            prep_check_cache_ = {}

            def prepare_start_ok(rear_, *, extra_m=0.0, preview=True, t=None, target_id=None):
                """Plan D4b: whether the next preparation's observation plan would accept this start -- the planner's
                own check (hybrid_astar: the unloaded outline against the leg's obstacles and grid at the planning
                clearance, here plus ``extra_m``) with the inputs it would have after the end release (``preview``):
                the received correction applied to the pose and the grid, the SLAM map in the grid, the mission's
                pallet carried with the frame change iff the hold found it (the release's own decision).
                ``target_id`` (plan 2026-10-24-leg-end-budget-stands R1): the next preparation's pallet when it is not
                this mission's -- its pickup zone as live_prepare draws it, the others (this mission's moved by the
                release's own judgement as above) its neighbours."""
                from forklift_core.planning.grid_collision import make_checker as prep_make_checker
                from forklift_core.planning.pallet_mission import leg_obstacles as prep_leg_obstacles

                tracker_ = slam["tracker"] if slam is not None else None
                frame_ = None
                if (preview and tracker_ is not None and tracker_.mode == "holding" and tracker_.received is not None
                        and tracker_.applied is not None):
                    frame_ = compose(tuple(float(v) for v in tracker_.received[0]),
                                     invert(tuple(float(v) for v in tracker_.applied[0])))
                moved = (lambda p_: tuple(float(v) for v in p_)) if frame_ is None else (
                    lambda p_: tuple(float(v) for v in compose(frame_, tuple(float(v) for v in p_))))
                pose_ = moved(rear_)
                mission_ = core.commands.mission
                entry_ = None if mission_ is None else core.targets.pallets.get(mission_.pallet_id)
                pallet_obs_ = None
                moved_ids_ = ()
                if entry_ is not None and entry_.pose is not None:
                    at_first_ = (float(entry_.pose.x_m), float(entry_.pose.y_m),
                                 float(entry_.pose.yaw_rad)) == live_session_["pallets"][entry_.pallet_id]["reference"]
                    carried_pose_ = None
                    if frame_ is not None:
                        pallet_held_, destination_held_ = core._held_estimates()
                        if destination_held_ if entry_.state == "delivered" else pallet_held_:
                            x_, y_, yaw_ = moved((entry_.pose.x_m, entry_.pose.y_m, entry_.pose.yaw_rad))
                            carried_pose_ = replace(entry_.pose, x_m=x_, y_m=y_, yaw_rad=yaw_)
                            moved_ids_ = (entry_.pallet_id,)  # the release's own judgement, by id (2.6)
                    pallet_obs_ = prep_obstacle_of(entry_, at_first_ and carried_pose_ is None, carried_pose_)
                scene_id_ = None if mission_ is None else mission_.pallet_id
                if target_id is not None and target_id != scene_id_:
                    scene_id_ = target_id
                    next_ = core.targets.pallets[target_id]
                    next_pose_ = (float(next_.pose.x_m), float(next_.pose.y_m), float(next_.pose.yaw_rad))
                    pallet_obs_ = prep_obstacle_of(next_, next_pose_ == live_session_["pallets"][target_id]["reference"])
                    if pallet_obs_ is None:  # as live_prepare's zone_
                        pallet_obs_ = Rectangle(next_pose_[0], next_pose_[1], geometry.pallet_depth_m + 0.6,
                                                geometry.pallet_width_m + 0.6, next_pose_[2])
                occupancy_ = None
                if grid_planning:
                    try:
                        own_ = moved(tick_vars.rear)  # where the truck stands now, in the frame checked
                    except NameError:
                        own_ = pose_
                    correction_ = (tuple(float(v) for v in tracker_.received[0]) if frame_ is not None
                                   else tuple(float(v) for v in (obstacle["applied"] or (0.0, 0.0, 0.0))))
                    use_slam_ = tracker_ is None or tracker_.mode != "holding" or frame_ is not None
                    # Every input the grid is built from (Codex D4b impl round 1 P2-3: the own pose too).
                    release_at_ = (t, own_) if frame_ is not None and t is not None else None
                    key_ = (obstacle.get("last_stamp"), obstacle["version"], correction_, use_slam_,
                            tuple(round(float(v), 4) for v in own_), None if release_at_ is None else float(t))
                    if prep_check_cache_.get("key") != key_:
                        # The preparation's own grid call, as it would run after the release (its re-projection
                        # at t, the received correction, the SLAM map in), on a copy of the layer (Codex D4b impl
                        # round 1 P2-4, round 2 P2-1).
                        prep_check_cache_.update(key=key_, occupancy=grid_kwargs(
                            "observe", own=own_, applied=correction_,
                            scratch={"use_slam": use_slam_, "release_at": release_at_})["occupancy"])
                    occupancy_ = prep_check_cache_["occupancy"]
                obstacles_, footprint_, bounds_ = prep_leg_obstacles(
                    "observe", grid_world(session_scenario_(scene_id_, None if frame_ is None else moved, moved_ids_)),
                    geometry, pickup_obstacle=pallet_obs_, pickup_bounds=None)
                return bool(prep_make_checker(obstacles_, footprint_, bounds_, occupancy_).free(
                    pose_, planner_config.clearance_m + float(extra_m)))

            core.hooks.prepare_start_ok = prepare_start_ok

            def pose_diag_prepare(t_, rear_, payload_, inputs_):
                """Item 3c (record only): the preparation's input as submitted -- the payload and inputs pickled now,
                as the worker gets them -- with the grid's layers from the build the submitted occupancy came from
                (rebuilt on a copy only when there is none), C and O; written at once (prepare_input_<k>)."""
                import pickle as pickle_

                try:
                    sent_ = payload_["grid_kwargs"].get("occupancy")
                    built_ = obstacle.get("plan_layers")
                    if sent_ is not None and built_ is not None and built_[0] is sent_:
                        layers_ = dict(built_[1])
                        info_ = {k: layers_.pop(k, None) for k in ("grid_applied", "grid_stamp_s", "tracker_mode",
                                                                   "loaded", "own_pose")}
                        info_["layers_source"] = "submitted_build"
                    else:  # no grid plan, or a build without layers: rebuilt on a copy, said so
                        layers_, info_ = pose_diag_layers()
                        info_["layers_source"] = "rebuilt_copy"
                    applied_ = slam["tracker"].applied
                    try:
                        inputs_pickle_ = pickle_.dumps(inputs_)
                    except Exception as exc_:  # noqa: BLE001
                        inputs_pickle_ = None
                        info_["inputs_unpickled"] = repr(exc_)
                    cap_ = {"t": float(t_), "mission_id": core.commands.mission_id, "rear": list(map(float, rear_)),
                            "C": None if applied_ is None else list(applied_[0]), "O": list(slam_odom_base()),
                            **info_, "payload": pickle_.dumps(payload_), "inputs": inputs_pickle_, "layers": layers_,
                            "layers_match": None if sent_ is None or layers_.get("occupancy") is None else bool(
                                np.array_equal(sent_.occupied, layers_["occupancy"].occupied))}
                    import pose_diag as pose_diag_

                    # written now, so no later submit or result-book rotation can lose it; a mission seen ended
                    # other than by a preparation failure has its files removed (Codex capture re-review P2)
                    caps_ = pose_box.setdefault("prepare_captures", [])
                    caps_.append(pose_diag_.save_capture(args.output, len(caps_) + 1, cap_))
                    try:
                        results_ = live.results.message()["results"]
                    except Exception:  # noqa: BLE001 -- unread: nothing removed
                        results_ = None
                    pose_diag_.prune_captures(args.output, caps_, results_)
                except Exception as exc_:  # noqa: BLE001 -- a record only, never the run's failure
                    state.setdefault("record_errors", []).append(f"pose diag prepare: {exc_!r}")

            def live_prepare(t_, rear_):
                """The submitted mission's inputs, fixed now, and its first leg asked of the worker (D2)."""
                mission_ = core.commands.mission
                pallet_ = core.targets.pallets[mission_.pallet_id].pose
                dest_ = core.targets.destinations[mission_.destination_id]
                target_ = (float(pallet_.x_m), float(pallet_.y_m), float(pallet_.yaw_rad))
                own_ = live_session_["pallets"][mission_.pallet_id]  # plan 2026-10-22-session-scene 2.4
                at_first_ = target_ == own_["reference"]
                waypoints_ = relocate_waypoints(own_["template"], own_["reference"], target_)
                # Plan D4b item 1: by the pallet's basis -- prior: the bay's zone (at its first place); recognised or
                # delivered: the outline grown by its uncertainty (the start check below uses the same function).
                zone_ = prep_obstacle_of(core.targets.pallets[mission_.pallet_id], at_first_)
                if zone_ is None:
                    zone_ = Rectangle(target_[0], target_[1], geometry.pallet_depth_m + 0.6,
                                      geometry.pallet_width_m + 0.6, target_[2])
                session_anchor_decide_(t_)  # plan 2.2: before the payload (a later change does not reach it)
                anchors_ = session_anchor_poses_(mission_.destination_id, dest_, mission_.pallet_id)
                scenario_ = replace(session_scenario_(mission_.pallet_id, slot_anchors_=anchors_ or None),
                                    start_rear=LivePose(float(rear_[0]), float(rear_[1]), float(rear_[2])),
                                    pickup=LiveSite(*target_),
                                    destination=LiveSite(float(dest_.x_m), float(dest_.y_m), float(dest_.yaw_rad)))
                grid_ = grid_kwargs("observe")  # this tick's grid (D9: its scan id), fixed by the submit's pickle
                grid_["pickup_obstacle"] = zone_  # the new pallet's prior, not the last mission's (Codex P2-4)
                grid_.pop("deadline", None)
                payload_ = {"world": grid_world(scenario_), "waypoints": waypoints_, "config": planner_config,
                            "geometry": geometry, "pickup_bounds": None, "grid_kwargs": grid_,
                            "deadline": determinism.deadline(2 * len(waypoints_) * 20.0)}
                # Plan 2026-10-28-adoption-zone-check section 2: fixed now -- the first place's zone while the pallet
                # was never put down (not at_first_: an observation moves the pose), else about where it was put down
                # (the TargetsBook snapshot); none when unknown (the first adoption check refuses the mission).
                adoption_zone_ = ADOPTION_ZONE.mission_zone(core.targets.pallets[mission_.pallet_id],
                                                            own_.get("adoption_zone"))
                inputs_ = {"scenario": scenario_, "wait_pose": live_session_["wait"], "waypoints": waypoints_,
                           "pickup_bounds": own_["bounds"] if at_first_ else None, "pickup_zone": zone_,
                           "truth_destination": live_session_["truth"].get(mission_.destination_id, dest_),
                           "pallet_id": mission_.pallet_id, "destination_id": mission_.destination_id,
                           "slot_anchors": anchors_, "adoption_zone": adoption_zone_}
                if far_live is not None:
                    # Plan 2026-10-22-live-far-recognition task 7: a prior pallet is looked for in the scene's zone, a
                    # recognised or delivered one around its estimate, the same radius (not at its first place).
                    first_zone_ = live_session_["far_zones"].get(mission_.pallet_id, far_live.setup_zone)
                    inputs_["far_zone"] = (first_zone_[0] if at_first_ else target_[:2], first_zone_[1])
                    if args.live_test_far_zone_offset_m is not None and not far_live.test_offset_used:
                        far_live.test_offset_used = True  # the session's first mission only (section 4's rejection)
                        (cx_, cy_), r_ = inputs_["far_zone"]
                        inputs_["far_zone"] = ((cx_ + args.live_test_far_zone_offset_m, cy_), r_)
                        state.setdefault("live_test_injections", []).append(
                            {"far_zone_offset_m": args.live_test_far_zone_offset_m, "mission_id": core.commands.mission_id})
                if getattr(args, "pose_diag_capture", False):
                    pose_diag_prepare(t_, rear_, payload_, inputs_)  # the input as submitted (item 3c)
                core.prepare_request(t_, rear_, inputs_, payload_)

            def live_prepare_loaded(t_, rear_):
                """A loaded submit's inputs (plan D5 6c item 2): no pickup prior, zone or bounds -- the scene's pickup is
                the carried pallet's nominal seat ahead of the control pose (not the truth) -- the destination from the
                targets list, the return to the session's waiting pose; its whole delivery asked of the worker."""
                mission_ = core.commands.mission
                dest_ = core.targets.destinations[mission_.destination_id]
                x_, y_, yaw_ = (float(v) for v in rear_)
                seat_ = LiveSite(x_ + geometry.inserted_offset_m * math.cos(yaw_),
                                 y_ + geometry.inserted_offset_m * math.sin(yaw_), yaw_)
                start_ = LivePose(x_, y_, yaw_)
                session_anchor_decide_(t_)  # plan 2.2: before the payload
                anchors_ = session_anchor_poses_(mission_.destination_id, dest_, mission_.pallet_id)
                scenario_ = replace(session_scenario_(mission_.pallet_id, slot_anchors_=anchors_ or None),
                                    start_rear=start_, pickup=seat_,
                                    destination=LiveSite(float(dest_.x_m), float(dest_.y_m), float(dest_.yaw_rad)))
                grid_ = grid_kwargs(None, loaded_as=True)  # the transport leg's grid, the carried pallet the truck's
                payload_ = {"args": (grid_world(scenario_), start_),
                            "kwargs": {"config": planner_config, "geometry": geometry,
                                       "return_to": live_session_["wait"], "travel_config": travel_config,
                                       "occupancy": grid_["occupancy"], "deadline": determinism.deadline(3 * 20.0),
                                       **({} if transport_exit is None else {"exit_prefix": transport_exit}),
                                       **return_start_backoff_kw(args), **core.loaded_mission_kwargs()},
                            "keep_m": geometry.delivery_straight_m}
                inputs_ = {"scenario": scenario_, "wait_pose": live_session_["wait"], "waypoints": [],
                           "pickup_bounds": None, "pickup_zone": None,
                           "truth_destination": live_session_["truth"].get(mission_.destination_id, dest_),
                           "pallet_id": mission_.pallet_id, "destination_id": mission_.destination_id, "loaded": True,
                           "slot_anchors": anchors_}
                core.prepare_request(t_, rear_, inputs_, payload_, job="loaded_delivery")

            def live_loaded_pallet():
                """Plan D5 6c items 1, 2a: the carried pallet a submit may deliver as it is carried, from the cargo, the
                trace evidence and the pallet's seat on the forks at the last tick's end (the truth, as the evidence)."""
                from forklift_core.mission.cargo import deliverable_as_carried

                supported_ = (grid_planning and slam is not None and obstacle is not None
                              and not obstacle["layer"].known_enabled)
                return deliverable_as_carried(core.cargo, live_state.get("cargo_rel"), geometry.inserted_offset_m,
                                              supported=supported_)

            core.hooks.loaded_cargo_ok = lambda: (core.commands.mission is not None
                                                  and live_loaded_pallet() == core.commands.mission.pallet_id)

            def live_mission_ready(t_, inputs_):
                """What can fail in the adoption, made before anything changes (Codex stage 2 impl P2-6): the
                docking reference scan cast at the new destination's truth; a session's slot anchors decided again
                (plan 2026-10-22-slot-anchored-neighbours 2.2: evidence gone invalid since the payload fails it)."""
                if session is not None:
                    session_anchor_decide_(t_)
                    planned_ = inputs_.get("slot_anchors") or {}
                    now_ = session_anchor_poses_(inputs_["destination_id"], inputs_["scenario"].destination,
                                                 inputs_["pallet_id"])
                    changed_ = sorted(p_ for p_ in set(planned_) | set(now_)
                                      if p_ not in planned_ or p_ not in now_
                                      or any(abs(a_ - b_) > 1e-9 for a_, b_ in zip(planned_[p_], now_[p_])))
                    if changed_:
                        raise RuntimeError("session_anchor_changed:" + ",".join(changed_))
                if slam is None:
                    return None
                return teach_docking_reference(inputs_["scenario"].destination, inputs_["truth_destination"],
                                               base_z=live_session_["base_z"], always_reference=True, install=False)

            def live_mission_start(t_, inputs_, plan_, ready_):
                """The runner's part of the adoption (D2): its locals, the cusp watches, the prior zone, the
                permission's path caches, the docking reference made by live_mission_ready."""
                nonlocal scenario, truth_destination, initial_pallet, pickup_obstacle, pickup_zone, pickup_bounds
                nonlocal return_to_pose, cusp_monitor, cusp_holds
                # Fresh watches on the mission's own records (the baseline refilled those lists in place).
                cusp_monitor = CUSP_STALL.CuspStallMonitor(state["cusp_stalls"])
                cusp_holds = CUSP_HOLD.CuspHeadingHolds(state)
                scenario, truth_destination = inputs_["scenario"], inputs_["truth_destination"]
                if session is not None:  # CT-1 PR 4: the scene this mission plans in (its neighbours as the targets
                    state["mission_scenario"] = asdict(scenario)  # had them), so a failed plan can be replayed
                pickup_zone, pickup_bounds, return_to_pose = (inputs_["pickup_zone"], inputs_["pickup_bounds"],
                                                              inputs_["wait_pose"])
                if session is not None:
                    # Plan 2026-10-22-slot-anchored-neighbours 2.3: what this mission's plan anchored, for the hook
                    session_anchors_planned_.clear()
                    session_anchors_planned_.update(inputs_.get("slot_anchors") or {})
                    session_mission_from_[0] = len(state["transitions"])
                    # Plan 2026-10-22-rigid-session-pallets 2.3: the switch is made at the next tick's head; what the
                    # adoption fixes reads the new pallet itself.
                    pallet.request(core.commands.mission.pallet_id)
                    state.setdefault("session_switch_requests", []).append(
                        {"t": float(t_), "pallet_id": core.commands.mission.pallet_id,
                         "mission_id": core.commands.mission_id})
                    initial_pallet, pallet_q_ = pallet.handle(core.commands.mission.pallet_id).get_world_pose()
                else:
                    initial_pallet, pallet_q_ = pallet.get_world_pose()  # the truth checks: displaced from here
                pickup_obstacle = Rectangle(float(initial_pallet[0]), float(initial_pallet[1]), geometry.pallet_depth_m,
                                            geometry.pallet_width_m, yaw_and_tilt(pallet_q_)[0])
                if obstacle is not None:
                    if obstacle["layer"].known_enabled and pickup_zone is not None:  # 6c: a loaded start has no zone
                        from forklift_core.perception.known_obstacles import KnownRect

                        # The zone is in map coordinates now: the correction it is expressed under goes with it
                        # (Codex stage 2 impl P2-3: (0, 0, 0) applied the current correction once more).
                        applied_ = (slam["tracker"].applied[0] if slam is not None
                                    and slam["tracker"].applied is not None else (0.0, 0.0, 0.0))
                        obstacle["layer"].known = [KnownRect(
                            (pickup_zone.x_m, pickup_zone.y_m, pickup_zone.length_m, pickup_zone.width_m,
                             pickup_zone.yaw_rad), fix_stamp_s=float(t_), r_fix_m=0.0, rho_m=0.0,
                            frame_correction=tuple(float(v) for v in applied_), kind="zone")]
                    if obstacle.get("layer_worker"):
                        obstacle["layer"].barrier("permission_reset")  # plan 5.28 D4: no older result revives it
                    permission_ = obstacle["layer"].permission
                    permission_.path_check, permission_._driven_since_m = None, 0.0
                if live_perm is not None:
                    live_perm._cache.clear()
                if ready_ is not None:
                    install_docking_reference(ready_)
                if far_live is not None:  # plan 2026-10-22-live-far-recognition task 7: the mission's own far state
                    zone_c_, zone_r_ = inputs_.get("far_zone") or far_live.setup_zone
                    mission_dir_ = args.output / "recognition_missions" / str(core.commands.mission_id)
                    far_live.start_mission(core.commands.mission_id, zone_centre_xy=zone_c_, zone_radius_m=zone_r_,
                                           out_dir=mission_dir_ / "recognition")
                    far_live.mission_dir = mission_dir_

            core.options.observe_bounds = None  # the whole observation travel in the hall (D2, Codex P2-6)
            core.hooks.live_mission_ready, core.hooks.live_mission_start = live_mission_ready, live_mission_start
            core.baseline = MissionBaseline.capture(core)
            # Use case U21 on Isaac: each mission's start digest goes with its records (compared offline).
            core.record_start_digest = os.environ.get("FORKLIFT_LIVE_START_DIGEST", "0") == "1"
            # Persistent console plan D8: what grows every step or scan goes to disk in chunks, the last item kept
            # (the only one the running code reads); cut at each tick's start, before anything is appended.
            from forklift_core.live.spool import RecordSpool
            import live_records  # a sibling, as live_runtime

            if args.tyre_contact_log:
                state.setdefault("tyre_contact_rows", [])
            live_spool = RecordSpool(args.output / "spool", interval_s=10.0)
            trace_evidence = live_records.TraceEvidence()
            # plan D14: the manual ground verdict moves the evidence's reference to the floor pose the tick read
            core.hooks.trace_ground = lambda: trace_evidence.ground(live_state["pallet_now"])
            state["spool_registered"] = live_records.register(
                live_spool, slam_log=slam_log, slam=slam, obstacle=obstacle, state=state,
                video={"frame_audit": frame_audit, "video_frames": video_frames if args.robot_camera else None,
                       "overlay": overlay}
                if encoder is not None else None)
            live_prestart_(live)  # 5.18/5.21 measurement (off by default): the core's ports, the start marks
            if args.live_test_prep_renders or args.live_test_prep_wait_s:
                # Real-time plan 5.24 (G5-0 arms, test only): the first renders (or a plain wait) before the first
                # control tick -- does the start stall move here, go, or stay? The physics must not move: its time
                # before and after is kept, and an arm that moved it is invalid.
                # (the process's CPU time over each part too: a wait that some background thread works through shows
                # here; independent review of 5.24, item 3)
                # What the prep did to the render products and the step counters (Codex 5.24 review P2-5): each
                # camera's rendering frame and time, the physics step index and the runner's tick, before and after.
                def prep_view_():
                    cams_ = {}
                    for name_, cam_ in (("live_video", _bound.get("live_video_camera")),
                                        ("perception", _bound.get("perception_camera"))):
                        if cam_ is None:
                            continue
                        try:
                            f_ = cam_.get_current_frame() or {}
                            rf_ = f_.get("rendering_frame")
                            if isinstance(rf_, dict):
                                rf_ = [int(rf_.get("referenceTimeNumerator", -1)),
                                       int(rf_.get("referenceTimeDenominator", -1))]
                            cams_[name_] = {"rendering_frame": rf_, "rendering_time": f_.get("rendering_time")}
                        except Exception as exc_:  # noqa: BLE001 -- a camera that cannot be read is noted
                            cams_[name_] = {"error": f"{type(exc_).__name__}: {exc_}"}
                    return {"physics_time": float(world.current_time),
                            "step_index": int(getattr(world, "current_time_step_index", -1)),
                            "runner_tick": int(stepper["tick"]), "cameras": cams_}

                prep_ = {"renders": [], "renders_cpu_s": [], "wait_s": float(args.live_test_prep_wait_s),
                         "renders_asked": int(args.live_test_prep_renders), "before": prep_view_()}
                prep_["physics_time_before"] = prep_["before"]["physics_time"]
                for _ in range(args.live_test_prep_renders):
                    a_, c_ = time.monotonic(), time.process_time()
                    world.render()
                    prep_["renders"].append([a_, time.monotonic()])
                    prep_["renders_cpu_s"].append(time.process_time() - c_)
                if args.live_test_prep_wait_s:
                    a_, c_ = time.monotonic(), time.process_time()
                    time.sleep(args.live_test_prep_wait_s)
                    prep_["wait"] = [a_, time.monotonic()]
                    prep_["wait_cpu_s"] = time.process_time() - c_
                prep_["after"] = prep_view_()
                prep_["physics_time_after"] = prep_["after"]["physics_time"]
                prep_["physics_unchanged"] = all(prep_["after"][k_] == prep_["before"][k_]
                                                 for k_ in ("physics_time", "step_index", "runner_tick"))
                state.setdefault("live_test_injections", []).append({"prep": prep_})
                live.log({"event": "live_test_prep", **prep_})
            live.start()  # after the SLAM warm-up: the console sees the first control tick next (Codex D9 impl P3)
            if lifecycle_on():
                live.log({"event": "lifecycle", "marks": list(LIFECYCLE)})  # 5.21 G5-0, on the live log's clock
            if pose_box["sink"] is not None:
                # plan 3.3: checking from the first live tick -- nothing opens until the start check's result
                pose_box["rt"] = make_pose_runtime(args, start_reloc, slam_bundle_, obstacle, pose_box["sink"],
                                                   scan_pattern)
                if not pose_box["rt"].shadow:  # the shadow gates nothing (plan 2026-11-06 1.1)
                    live.arbiter.pose = pose_box["rt"].view_dict()
                if getattr(args, "pose_shadow_audit", False):
                    import shadow_audit

                    pose_box["rt"].audit = shadow_audit.ShadowAudit({
                        "arbiter": lambda: live.arbiter, "layer": lambda: obstacle["layer"],
                        "commands": lambda: core.commands, "cargo": lambda: core.cargo,
                        "tracker": lambda: slam["tracker"]})

        def scene_require(t_, ok_, reason_, cargo=False):
            """A truth check on the scene (simulation only). A batch run aborts as require does; a live one latches
            the first damage and raises once -- that ends the mission running -- then only counts (persistent
            console plan D6): the same condition stays false every tick, and the session stays usable. ``cargo``: the
            failure involves the pallet -- in a live run what the forks are in is no longer known, wherever and
            whenever it is seen (plan D5a, Codex round 3: with or without a mission, before or after the latch)."""
            if ok_:
                return
            if live is None:
                require(False, reason_)
            if cargo:
                core.cargo.invalidate(reason_)
            if live.scene["damaged"] is None:
                # plan D13 item 1: the wall time too, stamped once (agy: the sim time does not say when it was)
                live.scene["damaged"] = {"reason": reason_, "t": float(t_), "unix": time.time()}
                state["scene_damaged"] = dict(live.scene["damaged"])
                require(False, reason_)
            state["scene_after_damage"] = state.get("scene_after_damage", 0) + 1

        from forklift_core.mission.failures import classify as classify_failure

        def pose_checkpoint(t_):
            """The unconfirmed position check at one of its points in the tick (plan 3.3): this tick's odometry and
            correction in, the view to the arbiter; the start's rear check once; an end raises pose_ending (a
            mission-class failure: live_failed ends the mission, zeroes the output, publishes) and is kept for the
            session's end at the next tick's top."""
            from forklift_core.mission.commands import ACTIVE

            rt_, a_ = pose_box["rt"], live.arbiter
            quiet_ = bool(a_.stop_confirmed) and a_.mode != "TELEOP"
            audit_on_ = rt_.audit is not None and rt_.audit.due(quiet=quiet_)
            if audit_on_:
                rt_.audit.before()
            tel_ = a_.teleop or {}
            applied_ = slam["tracker"].applied
            view_ = rt_.tick(t_, slam_odom_base(), None if applied_ is None else applied_[0],
                             standing=bool(a_.stop_confirmed), deadman=bool(a_.armed and tel_.get("deadman")),
                             epoch=live.session_epoch, control_gen=a_.control_gen,
                             mission_active=core.commands.status in ACTIVE, near=bool(core.near_active()),
                             holding=slam["tracker"].mode == "holding",
                             release_log=getattr(slam["tracker"], "release_log", ()))
            if rt_.rear_pending():
                if rt_.audit is not None and not audit_on_:
                    audit_on_ = rt_.audit.due(force=True)  # every rear check (Codex 2d re-review P3)
                    rt_.audit.before()
                rear_detail_ = {}
                blocked_ = pose_rear_blocked(rt_, rear_detail_)
                rt_.rear_checked(t_, blocked_, rear_detail_)
                if getattr(args, "pose_diag_capture", False):
                    pose_diag_premove(t_, applied_)  # the lead's item 3b: before the truck moves, a copy only
                view_ = rt_.tick(t_, slam_odom_base(), None if applied_ is None else applied_[0],
                                 standing=bool(a_.stop_confirmed), deadman=bool(a_.armed and tel_.get("deadman")),
                                 epoch=live.session_epoch, control_gen=a_.control_gen,
                                 mission_active=core.commands.status in ACTIVE, near=bool(core.near_active()),
                                 holding=slam["tracker"].mode == "holding",
                                 release_log=getattr(slam["tracker"], "release_log", ()))
            if not rt_.shadow:
                a_.pose = rt_.view_dict(view_)
            live.pose_info = rt_.display(view_, None if applied_ is None else applied_[0], live_pallet_zones(), t=t_)
            if audit_on_:
                rt_.audit.after("checkpoint", t_)
            if rt_.ends() and pose_box["end"] is None:
                reason_ = view_.status.split(":", 1)[1]
                pose_box["end"] = {"reason": reason_, "t": float(t_)}
                state["pose_check_end"] = dict(pose_box["end"])
                a_.end_pose(live.clock(), reason_)
                raise RuntimeError(f"pose_ending:{reason_}")

        def correction_injection(t_):
            """Test only (the revision plan 2 D): once, the offset every later SLAM correction carries; a yaw about the
            truck's applied pose, so the jump starts at the truck."""
            x_, y_, yaw_, at_, *wait_ = args.correction_inject
            if t_ < at_ or "correction_inject" in state or (wait_ and slam["tracker"].mode != "holding"):
                return
            from forklift_core.localization.slam_pose import compose, invert

            pivot_ = compose(slam["tracker"].applied[0], slam_odom_base())
            turned_ = compose((pivot_[0], pivot_[1], yaw_), (-pivot_[0], -pivot_[1], 0.0))
            turned_ = (turned_[0] + x_, turned_[1] + y_, turned_[2])
            slam["tracker"].inject_offset(turned_)
            state["correction_inject"] = {"t": float(t_), "offset": list(turned_), "pivot": list(pivot_),
                                          "holding": slam["tracker"].mode == "holding", "phase": ms.phase}

        def pose_rear_blocked(rt_, detail_=None) -> bool:
            """Design 3: the straight reverse to D_MIN and its stop is clear of the union zones (grown for that move)
            and of the obstacle layer, on the permits' own outline and walk. ``detail_`` (a dict, the lead's decision
            after the second B item 3a: a record only) gets which branch stopped it, at which curvature, the required
            and verified distances, the zone, the obstacle's blocked kind and cells, the snapshot's stamp and the
            correction version, every later branch unchecked (pose_diag.walk_rear, the same order)."""
            import pose_diag as pose_diag_
            from forklift_core.control.drive_permission import arc_poses
            from forklift_core.localization import pose_check as P
            from forklift_core.localization.slam_pose import compose
            from forklift_core.localization.start_reloc import rear_from_base
            from forklift_core.safety.pallet_permit import first_contact

            from forklift_core.safety.teleop_drive import bundle

            layer_ = obstacle["layer"]
            length_ = P.D_MIN + rt_.pc.stop_m
            step_ = layer_.permission.config.step_m
            fp_, own_ = layer_.footprints(None, -1)
            odom_rear_ = tuple(float(v) for v in slam["odom_rear"])
            zones_ = rt_.rear_zones(live_pallet_zones())
            applied_ = slam["tracker"].applied
            snap_ = layer_.snapshot
            if detail_ is not None:
                detail_.update(length_m=float(length_), step_m=float(step_), odom_rear=list(odom_rear_),
                               zones=len(zones_), snapshot_stamp_s=None if snap_ is None else float(snap_.stamp_s),
                               correction_version=obstacle["version"],
                               grid_applied=list(obstacle["applied"] or (0.0, 0.0, 0.0)))
            if snap_ is None or applied_ is None:
                if detail_ is not None:
                    detail_.update(branch="no_snapshot" if snap_ is None else "no_applied", arcs=pose_diag_.UNCHECKED)
                return True
            # C o O read here: the control pose's own call writes the tracker's hold record (Codex 2d re-review)
            map_rear_ = rear_from_base(compose(applied_[0], slam_odom_base()), abs(args.rear_axle_offset_m))
            perm_ = layer_.permission
            with permission_kept(perm_):
                # the straight reverse's own bundle: steering 0 with the teleop's curvature margin (Codex 2b P2-3)
                kappas_ = bundle(0.0, 0.0, live.arbiter.config.teleop_limits.curvature_margin_inv_m)

                def zone_contact_(kappa_):
                    return first_contact(odom_rear_, kappa_, -1, length_ + step_, step_, fp_, zones_)

                def obstacle_check_(kappa_):
                    path_ = arc_poses(map_rear_, kappa_, -1, length_ + step_, step_)[0]
                    return perm_.check_path(snap_, path_, fp_, own_, current_pose=map_rear_, direction=-1,
                                            lookahead_m=length_ + step_)

                blocked_, arcs_ = pose_diag_.walk_rear(kappas_, length_, zones_, zone_contact_, obstacle_check_)
            if detail_ is not None:
                branch_, kappa_at_ = pose_diag_.blocking_branch(arcs_, length_)
                at_ = next((a for a in arcs_ if a["kappa"] == kappa_at_), None) if branch_ else None
                detail_.update(branch=branch_, kappa=kappa_at_, map_rear=list(map_rear_), applied=list(applied_[0]),
                               arcs=arcs_, zone_id=at_["zone"]["zone_id"] if branch_ == "zone" else None)
                if branch_ == "zone":
                    detail_["zone_rect"] = next(([z.x_m, z.y_m, z.length_m, z.width_m, z.yaw_rad] for z in zones_
                                                 if z.zone_id == detail_["zone_id"]), None)
            return blocked_

        def pose_diag_layers():
            """--pose-diag-capture: the observe plan's grid as a plan made now would get it, by layers, on a copy of
            the obstacle layer (grid_kwargs scratch: neither cached nor recorded); the grid's own state apart."""
            layers_ = {}
            mode_ = slam["tracker"].mode
            # never the Planner port's recorded call: --pose-diag-capture refuses --record-boundary
            grid_kwargs("observe", scratch={"use_slam": mode_ != "holding", "layers": layers_})
            info_ = {k: layers_.pop(k, None) for k in ("grid_applied", "grid_stamp_s", "tracker_mode", "loaded",
                                                       "own_pose")}
            return layers_, info_

        def pose_diag_premove(t_, applied_):
            """Item 3b (record only): after the start check's result and before the reverse, C, O and the observe
            grid by layers, once."""
            if pose_box.get("premove") is not None:
                return
            try:
                layers_, info_ = pose_diag_layers()
                pose_box["premove"] = {"t": float(t_), "C": None if applied_ is None else list(applied_[0]),
                                       "O": list(slam_odom_base()), **info_, "layers": layers_}
            except Exception as exc_:  # noqa: BLE001 -- a record only, never the run's failure
                state.setdefault("record_errors", []).append(f"pose diag premove: {exc_!r}")
                pose_box["premove"] = False

        def live_failed(t_, reason_, ticked_, stepped__, applied_):
            """A live mission's failure caught in its tick (persistent console plan D6): recorded, the mission ended
            (the wheels zeroed, the lift held), then what the tick had not done yet -- its output and publish with a
            zero candidate, its physics step -- exactly once."""
            if reason_.startswith("pose_ending:"):
                # plan 3.3 (Codex 2b P2-2): a submit or resume this tick applied is answered refused -- on copies, the
                # mission log keeps what happened
                applied_ = [dict(r_, accepted=False, reason="pose_ended")
                            if r_.get("accepted") and r_.get("command") in ("submit", "resume") else r_
                            for r_ in applied_]
            failure_ = {"time_s": float(t_), "phase": ms.phase, "reason": reason_, "class": classify_failure(reason_),
                        "where": traceback.format_exc().strip().splitlines()[-3:]}
            state.setdefault("live_failures", []).append(failure_)
            print("LIVE_FAILURE", record_json(failure_), flush=True)
            # Plan D4: a recovery that fails needs one by hand (the forks may still be in the pocket).
            live.end_mission(t_, "recovery_required" if core.commands.recovery else "failed", reason_)
            if not ticked_:
                safety_ = core.safety_state(t_)
                out_failed_ = live.tick_end(t_, applied_, safety_, (0.0, 0.0), None)
                live_zero_wheels()
                live.publish(t_, out_failed_, safety_, pose=None, freshness=None, applied=None, speed_mps=None)
            if not stepped__:
                stepper["fn"](False)

        # Persistent console plan D7: a live session runs until it is ended (or its job's limit), not to a sim time.
        for step in (itertools.count() if live is not None else range(int(120 * args.max_sim_seconds))):
            # Persistent console plan D6: a live mission's own failure (or the scene's damage) anywhere in the
            # tick ends that mission and the session goes on; the tick's output, publish and physics step run
            # once (the flags say which already did). Any other failure goes on up, as in a batch run.
            live_tick_out_ = live_stepped_ = False
            if pose_box["end"] is not None:
                # plan 3.3: the check ended -- the controls locked, the wheels zeroed; once standing (or after 2 s)
                # the session ends with its reason, before a session end request could make it a normal end
                end_ = pose_box["end"]
                if live.arbiter.stop_confirmed or world.current_time - initial_time - end_["t"] >= 2.0:
                    raise SessionFailure(end_["reason"])
            if live is not None and live.arbiter.session_request is not None:
                # The lease holder ended the session or asked for a new scene; the tick that took it is complete.
                state["live_session_request"] = live.arbiter.session_request
                break
            try:
                if early_ports:
                    # Format 2: the tick opens first, the clock is read inside it (recorded), then the head's times
                    # are set from that read (a replay checks them against the recorded head).
                    # (M-a3: the commands applied and the stop kind follow the clock read, so they are set with the times.)
                    boundary.recorder.tick_begin(step, tick_t=None, work_t=None, commands=None, stop_kind=None)
                    t = world.current_time - initial_time
                else:
                    t = world.current_time - initial_time
                    if boundary is not None:
                        boundary.recorder.tick_begin(step, tick_t=t, work_t=t, commands=[], stop_kind="none")
                book_clock["t"] = t
                perf_context["phase"] = ms.phase  # real-time plan S0: the dumps' strata (read only by the dumps)
                applied_commands_, stop_kind_ = [], "none"
                live_abort_ = False  # M-c: the stop gate stopped the wheels inside this tick (plan C2)
                while gc_seen_:  # D9d: the collections timed since the last tick, folded in outside any walk
                    live_timers.add(*gc_seen_.pop())
                if latency_marks_ is not None:
                    latency_marks_.control_tick(stepper["tick"], t)  # latency test: what this control tick reads first
                    if latency_box_["stand_since"] is not None:  # the control ticks inside the current stand
                        last_c_ = latency_box_["stand_ctrl_last"]
                        # the first gap counts from the stand's start (a capture's steps before it are a gap too)
                        ref_ = last_c_ if last_c_ is not None else latency_box_["stand_since"]
                        latency_box_["stand_ctrl_gap_max"] = max(latency_box_["stand_ctrl_gap_max"], float(t) - ref_)
                        latency_box_["stand_ctrl_last"] = float(t)
                        latency_box_["stand_ctrl_n"] += 1
                if live is not None:
                    if live.trace is not None:  # the spool's cut is control-tick work (main review of #61, P3)
                        live.trace.control("ctrl_start", live.trace.now())
                        if live_timers.long_s is not None:
                            live_timers.sched_mark()  # 5.18 G2-0: a control call's run-queue wait counts from here
                    live_spool.tick(time.monotonic())  # plan D8: before any of this tick's appends
                    if obstacle is not None and obstacle.get("layer_worker"):
                        # Real-time plan 5.28 D4: the pending scan refresh installed at its tick, before this tick's
                        # replies, mission work and permission reads (the physics counter: the tick about to step)
                        obstacle["layer"].worker.tick_start(stepper["tick"])
                    # Persistent console plan D2: a submit is prepared from where the truck stands (below, once the
                    # control pose is this tick's). Until D4/D5 a mission that ended with the forks possibly in a pocket
                    # refuses the next submit (recovery_required).
                    stop_kind_, applied_commands_ = live.tick_start(
                        t, core.near_active(), clear_for_submit=slam is None or slam["tracker"].mode != "holding",
                        submit_refusal=core.cargo.submit_refusal(),  # the forks' state at the last tick's end (D5a)
                        # plan D3: a submit before the tracker tracks is localization_lost
                        localization_ok=slam is None or slam["tracker"].mode in ("tracking", "holding"),
                        loaded_pallet=live_loaded_pallet(),  # plan D5 6c: the carried pallet a submit may deliver
                        repick_blockers=live_repick_blockers_,  # a re-pick's blockers (2026-10-28)
                        **({} if pose_box["rt"] is None or pose_box["rt"].shadow
                           else {"pose_ok": live.arbiter.pose is not None
                                 and live.arbiter.pose.get("status") == "confirmed"}))
                elif mission_schedule is not None:
                    # M-a3 (plan E2, E7): the schedule's due commands and the stop kind in force, applied at this
                    # control tick's start.
                    while mission_schedule and mission_schedule[0][0] <= t:
                        core.commands.queue(MISSION_COMMANDS[mission_schedule.pop(0)[1]]())
                    stop_kind_ = stop_kind_at(t)
                    if (state.pop("preempt_seen_s", None) is not None and stop_kind_ == "none"
                            and core.commands.status in ("running", "resuming")):
                        stop_kind_ = "preempt"  # a preempt that began and ended inside a capture still stops the mission
                    applied_commands_ = core.commands.apply(t, MissionContext(
                        stop_kind=stop_kind_, near_tracker=core.near_active()))  # M-b B7: the contract applies now
                if early_ports:
                    boundary.recorder.tick_time(tick_t=t, work_t=core.commands.work_elapsed(0.0, t),
                                                commands=applied_commands_, stop_kind=stop_kind_)
                rear_stamp = t  # the time of the control pose `rear` (a capture moves it on)
                dwell_hold = dwell_standing = False
                cusp_hold = False  # plan cusp position stall v7 K3: zero command, steering held
                safety_hold = False  # plan D8 S4: a safety stop -- the final wheel command steps to zero
                base, q = robot.get_world_pose()
                if session is not None:
                    session_tick_head(step, t)
                ppos, pq = pallet.get_world_pose()
                # Before anything reads them (Codex D6 review P2: a NaN reached the withdraw check first, a mission
                # failure; and a NaN quaternion read as tilt, scene damage): the session's own failure.
                require(np.isfinite([base, ppos]).all() and np.isfinite(q).all() and np.isfinite(pq).all(),
                        "Nonfinite body state")
                if (live is not None and core.commands.adopted_id is not None and args.live_epoch in (None, 1)
                        and ms.phase in (args.live_test_push_pallet, args.live_test_fail_at)):
                    # Plan section 4 (U12, U10b): the use cases' controlled injections, once a session
                    if ms.phase == args.live_test_push_pallet and not live_injected_.get("push"):
                        live_injected_["push"] = True
                        # Slip check plan: to the truck's left (truth heading), so a push while carrying is a
                        # sideways slide on the forks whatever way the truck faces; U12 judges its size only.
                        yaw_push_ = yaw_and_tilt(q)[0]
                        pallet.set_world_pose(np.asarray(ppos, dtype=float)
                                              + 0.05 * np.array([-math.sin(yaw_push_), math.cos(yaw_push_), 0.0]), pq)
                        state.setdefault("live_test_injections", []).append(
                            {"push_pallet_m": 0.05, "phase": ms.phase, "t": float(t)})
                        ppos, pq = pallet.get_world_pose()
                    if ms.phase == args.live_test_fail_at and not live_injected_.get("fail"):
                        live_injected_["fail"] = True
                        state.setdefault("live_test_injections", []).append({"fail": ms.phase, "t": float(t)})
                        require(False, f"Tracking failed in {ms.phase} (test injection)")
                yaw, tilt = yaw_and_tilt(q)
                pallet_yaw, pallet_tilt = yaw_and_tilt(pq)
                if trace_evidence is not None and not trace_evidence.update(
                        ms.phase if core.commands.adopted_id is not None else "idle",  # plan D14 (Codex impl r1 P2-5)
                        (float(base[0]), float(base[1]), float(yaw)),
                        (float(ppos[0]), float(ppos[1]), float(pallet_yaw))):
                    core.cargo.trace_valid = False  # plan D4: the retrace is no evidence (a recovery refuses)
                forward = np.array([math.cos(yaw), math.sin(yaw)])
                tick_vars.sync(forward=forward)  # 4e-1a
                rear = np.array(
                    [
                        base[0] - abs(args.rear_axle_offset_m) * forward[0],
                        base[1] - abs(args.rear_axle_offset_m) * forward[1],
                        yaw,
                    ]
                )
                tick_vars.sync(rear=rear)  # 4e-1a
                velocity = robot.get_linear_velocity()
                signed_speed = float(np.dot(velocity[:2], forward))
                # Ground truth checks, evaluates and renders; control below uses
                # `rear`/`signed_speed`, which --slam-feedback replaces.
                truth_rear = rear
                if slam is not None and slam.get("async_link") is not None:
                    # Real-time plan D9a: the SLAM replies in since the last tick, applied before this tick's control
                    # pose is read and before any mission work (the grid re-projected with them there).
                    try:
                        replies_ = slam["async_link"].poll()
                    except slam["module"].SlamLinkFailure as exc:
                        if slam["async_link"].long_poll_gaps:  # the gap that ended it stays in the record
                            state["slam_async"]["long_poll_gaps"] = [list(g) for g in slam["async_link"].long_poll_gaps]
                        raise SessionFailure(f"slam_link_failed: {exc}") from exc
                    if replies_:
                        traced_ = live is not None and live.trace is not None
                        replies_started_ = time.perf_counter() if traced_ else 0.0
                        core.slam_replies(t, replies_, ms.phase in ["lift", "extract", "transport", "lower"])
                        if traced_:
                            live.trace.control("replies_s", time.perf_counter() - replies_started_)
                        state["slam_async"]["max_depth"] = slam["async_link"].max_depth
                    if slam["async_link"].long_poll_gaps:  # polls further apart than the deadline (a stop, a stall)
                        state["slam_async"]["long_poll_gaps"] = [list(g) for g in slam["async_link"].long_poll_gaps]
                if slam is not None:
                    rear = slam_rear(t)
                    tick_vars.sync(rear=rear)  # 4e-1a
                    if live is not None and pose_box["rt"] is not None:
                        if args.correction_inject is not None:
                            correction_injection(t)
                        pose_checkpoint(t)  # plan 3.3 (2): the new correction, before any mission work this tick
                    signed_speed = slam["tracker_speed"]
                    slam["control"].append([t, *rear.tolist(), *truth_rear.tolist()])
                if obstacle is not None:
                    obstacle["control_rear"] = tuple(float(v) for v in rear)  # known pallets fix against it
                    if ms.phase == "withdraw" and obstacle["layer"].corridor is not None and obstacle.get("withdraw_line"):
                        # Plan v10 D5 (4) (Codex stage-1 P1-2, 2nd P2-3): every tick, standing or
                        # arriving included, the certificate holds only while the truck stays on its
                        # straight -- lateral offset plus the yaw swing at the fork tips within the
                        # tracking bound; past it the truck stops.
                        (wx_, wy_, wyaw_), _ = obstacle["withdraw_line"]
                        lat_ = -(rear[0] - wx_) * math.sin(wyaw_) + (rear[1] - wy_) * math.cos(wyaw_)
                        dyaw_ = math.atan2(math.sin(rear[2] - wyaw_), math.cos(rear[2] - wyaw_))
                        dev_ = abs(lat_) + geometry.axle_to_fork_tip_m * abs(math.sin(dyaw_))
                        wt_ = state.setdefault("withdraw_tracking", {"max_deviation_m": 0.0})
                        wt_["max_deviation_m"] = max(wt_["max_deviation_m"], float(dev_))
                        require(dev_ <= float(obstacle["layer"].known_config.get("tracking_m", 0.006)),
                                f"withdraw_tracking_exceeded:{dev_:.4f}")
                if live is not None and core.commands.status in ("accepted", "preparing") and not core.job_pending():
                    # persistent console plan D2: the submitted mission's first leg, from here (D5 6c: a loaded one's
                    # whole delivery)
                    (live_prepare_loaded if core.commands.mission_loaded else live_prepare)(t, rear)
                # Persistent console plan D6: no live mission running (none yet, or it ended); a free one ended outside
                # the pocket and loaded phases, so the truck may be driven by hand.
                live_idle_ = live is not None and core.commands.adopted_id is None
                live_free_ = live_idle_ and core.cargo.relation == "free"  # plan D5a: the forks, not the phase
                if ms.phase == "lift":
                    # Every physics step, so the peak and the aborting state are
                    # kept; the 0.1 s samples miss both.
                    peak = state.setdefault("lift_tilt_peak", {"pallet_tilt_rad": -1.0})
                    if pallet_tilt > peak["pallet_tilt_rad"]:
                        peak.update(
                            time_s=t,
                            pallet_tilt_rad=pallet_tilt,
                            pallet_position_m=ppos,
                            pallet_quaternion_wxyz=pq,
                            lift_m=float(robot.get_joint_positions()[lift_index[0]]),
                            lift_command_m=ms.lift_command,
                        )
                if not (tilt < 0.1 and pallet_tilt < 0.15):
                    state["tilt_abort_state"] = {
                        "phase": ms.phase,
                        "time_s": t,
                        "base_tilt_rad": tilt,
                        "pallet_tilt_rad": pallet_tilt,
                        "base_position_m": base,
                        "base_quaternion_wxyz": q,
                        "pallet_position_m": ppos,
                        "pallet_quaternion_wxyz": pq,
                        "lift_m": float(robot.get_joint_positions()[lift_index[0]]),
                        "lift_command_m": ms.lift_command,
                    }
                scene_require(
                    t, tilt < 0.1 and pallet_tilt < 0.15, f"Excessive body tilt in {ms.phase}",
                    cargo=not pallet_tilt < 0.15,  # the pallet's tilt, not only the body's (plan D5a)
                )
                loaded = ms.phase in ["lift", "extract", "transport", "lower"]
                footprint = (
                    geometry.loaded_footprint if loaded else geometry.unloaded_footprint
                )
                truth_world_ = obstacles if session is None else obstacles + session_truth_rects_
                checked_obstacles = truth_world_ + (
                    # Without a live mission the forks may be put into the pockets by hand: the outline is no contact
                    # there; the fork/pallet contact check below judges it (Codex D6 design P2-7).
                    [pickup_obstacle] if ms.phase in ("approach", "observe") and not live_idle_ else []
                )
                measured_pallet_ = None
                if ms.phase in ("return_home", "home_settle") and not live_idle_:  # (D6: as above, Codex P2)
                    # The pallet is on the floor behind the forks now, so drive
                    # around its measured pose rather than its planned one.
                    measured_pallet_ = Rectangle(
                        float(ppos[0]),
                        float(ppos[1]),
                        geometry.pallet_depth_m,
                        geometry.pallet_width_m,
                        pallet_yaw,
                    )
                    checked_obstacles = checked_obstacles + [measured_pallet_]
                # Runtime pose checks below use zero margin intentionally --
                # clearance_m is a planning-time buffer against the intended path,
                # not a re-check of the executed pose; spawn_clearance_m already
                # keeps obstacles far enough that a nominal run clears this at
                # margin 0 (docs/plans/2026-09-17-hybrid-astar-transport.md,
                # "계획 여유가 시험으로 고정돼 있지 않다").
                # The real shape: unloaded, the body and the blades -- an object
                # between the blades is not a contact (plan D4, Codex L3c P2).
                truth_shape = footprint if loaded else unloaded_shape
                truth_bounds = scenario.bounds
                if getattr(args, "live", False) and getattr(args, "live_test_permit_compare", False):
                    # M-c completion 5 only (a recorded run's args predate these): the hall bounds lie 0.76 m inside the
                    # wall the scan sees (x 4.7 against 5.46, 2026-10-17), so the planning-area check is widened; the
                    # stop before the wall is judged from the end pose and the scanned wall, not by this check.
                    b_ = scenario.bounds
                    truth_bounds = type(b_)(b_.x_min_m - 3.0, b_.x_max_m + 3.0, b_.y_min_m - 3.0, b_.y_max_m + 3.0)
                if session is not None:
                    from session_pallets import footprint_corners as session_fp_corners, rect_corners as session_rc

                    session_gap.update(t, ms.phase, pallet.current,
                                       session_fp_corners(truth_rear, footprint.front_m, footprint.rear_m,
                                                          footprint.half_width_m),
                                       {r_id_: session_rc(r_) for r_id_, r_ in zip(session_truth_ids_, session_truth_rects_)})
                    state["session_neighbour_gap"] = session_gap.smallest
                truth_hits_ = [o for o in checked_obstacles
                               if SHAPE_MEETS(o, truth_shape, tuple(float(v) for v in truth_rear))]
                scene_require(
                    t, collision_free_pose(truth_rear, [], footprint, truth_bounds) and not truth_hits_,
                    f"Actual truck/load footprint overlap in {ms.phase}",
                    # the target pallet among them (plan D5a): the forks met it, not only the body an obstacle
                    cargo=any(o is pickup_obstacle or o is measured_pallet_ for o in truth_hits_),
                )
                if raised_plan_ is not None:
                    # lift-height plan 4.1: the planner does not see the supports; the truck's body (not its forks)
                    # never stands over one (their 3D contacts are support_contacts)
                    over_ = sorted(n_ for n_, r_ in raised_rects_.items()
                                   if SHAPE_MEETS(r_, unloaded_shape[:1], tuple(float(v) for v in truth_rear)))
                    scene_require(t, not over_, f"Truck body over support {over_} in {ms.phase}")
                # A bar placed in the pallet frame inside the pallet's outline (N11,
                # N14) sits in a pocket by design: it is judged against the block
                # columns, not the outline that holds the pockets (Codex checkpoint
                # 9 P1: the outline check aborted those runs before the depth check
                # could answer).
                in_outline = []
                if new_obstacles is not None and new_obstacles.get("pallet_frame"):
                    cp, sp = math.cos(pallet_yaw), math.sin(pallet_yaw)
                    for r_ in new_obstacles["pallet_frame"]:
                        if r_ not in obstacles:
                            continue
                        u_ = (r_.x_m - ppos[0]) * cp + (r_.y_m - ppos[1]) * sp
                        v_ = -(r_.x_m - ppos[0]) * sp + (r_.y_m - ppos[1]) * cp
                        if abs(u_) < geometry.pallet_depth_m / 2 and abs(v_) < geometry.pallet_width_m / 2:
                            in_outline.append(r_)
                scene_require(
                    t, collision_free_pose(
                        [ppos[0], ppos[1], pallet_yaw],
                        [o for o in truth_world_ if not any(o is r_ for r_ in in_outline)],
                        Footprint(
                            geometry.pallet_depth_m / 2,
                            geometry.pallet_depth_m / 2,
                            geometry.pallet_width_m / 2,
                        ),
                        scenario.bounds,
                    ),
                    f"Measured pallet footprint overlap in {ms.phase}",
                    cargo=True,
                )
                if in_outline:
                    # Each bar's eight corners in the pallet's frame from its full
                    # pose (tilt included), boxed there and met against the canonical
                    # solids as closed intervals -- touching counts (Codex checkpoint 11).
                    qw_, qx_, qy_, qz_ = (float(v) for v in pq)
                    rot_ = np.array([
                        [1 - 2 * (qy_ * qy_ + qz_ * qz_), 2 * (qx_ * qy_ - qz_ * qw_), 2 * (qx_ * qz_ + qy_ * qw_)],
                        [2 * (qx_ * qy_ + qz_ * qw_), 1 - 2 * (qx_ * qx_ + qz_ * qz_), 2 * (qy_ * qz_ - qx_ * qw_)],
                        [2 * (qx_ * qz_ - qy_ * qw_), 2 * (qy_ * qz_ + qx_ * qw_), 1 - 2 * (qx_ * qx_ + qy_ * qy_)],
                    ])
                    for r_ in in_outline:
                        h_ = new_obstacles["heights"].get(id(r_), 0.0)
                        # The bar as an oriented box in the pallet's frame; an AABB of
                        # its corners there reported a 2.9 mm gap as contact (Codex
                        # checkpoint 12), so the exact SAT decides.
                        centre_w = np.array([r_.x_m, r_.y_m, h_ / 2])
                        axes_w = np.array([[math.cos(r_.yaw_rad), -math.sin(r_.yaw_rad), 0.0],
                                           [math.sin(r_.yaw_rad), math.cos(r_.yaw_rad), 0.0],
                                           [0.0, 0.0, 1.0]])
                        centre_p = (centre_w - np.asarray(ppos, dtype=float)) @ rot_
                        axes_p = rot_.T @ axes_w
                        for box_ in PALLET_BOXES:
                            scene_require(
                                t, not box_meets_obb(box_.centre_m, np.asarray(box_.size_m) / 2, centre_p, axes_p,
                                                  (r_.length_m / 2, r_.width_m / 2, h_ / 2)),
                                f"Measured pallet solid overlap in {ms.phase}: {box_.name}",
                                cargo=True,
                            )
                # Live (plan D5a): a mission ended while carrying leaves the load on the forks under teleop -- the
                # drop and slip are watched there too.
                # A phase is a running mission's only: one that ended leaves its phase behind, and idle the carrying
                # relation decides (slip check plan, Codex impl rounds 1-2).
                running_ = live is None or core.commands.adopted_id is not None
                if (running_ and ms.phase in ["extract", "transport"]) or (
                        live is not None and not running_ and core.cargo.relation == "carrying"):
                    scene_require(t, pallet_held_(ppos[2]), "Pallet dropped during transport", cargo=True)
                if raised_plan_ is not None and running_ and ms.phase in ("extract", "transport"):
                    # lift-height plan 2.2, 7: the high carry's truck and pallet tilt (simulation only, recorded)
                    carry_ = state["raised_carry"]
                    carry_["truck_tilt_max_rad"] = max(carry_["truck_tilt_max_rad"], float(tilt))
                    carry_["pallet_tilt_max_rad"] = max(carry_["pallet_tilt_max_rad"], float(pallet_tilt))
                # Slip check plan: the carried load's watch, the lift included (the drop check above stays out of it --
                # the pallet starts the lift on the floor). Here with the truth checks, before the tick's arrival moves
                # the phase on and before a cancel closes the mission's record (Codex impl round 1 P1-1, P2-3); a running
                # mission's phase or idle carrying, as the drop check (P1-2). The lift is read from the joints the
                # previous tick's steering read took (no new recorded call -- the replay compares their order), one
                # physics step before the truth: the pockets are judged at both ends of what the lift can move in that
                # step (the URDF's velocity limit), each blade's worse (round 2 P2-1) -- every step since the read: a
                # tick that failed before its command assembly stepped without one (round 3 P2).
                lift_reach_m_ = (None if joints_tick_["q"] is None
                                 else fork_lift_velocity_mps_ * max(t - joints_tick_["t"], dt))
                if (running_ and ms.phase in ["lift", "extract", "transport"]) or (
                        live is not None and not running_ and core.cargo.relation == "carrying"):
                    slip_ = slip_watch.check(
                        state.setdefault("slip_watch", {}), t=t, phase=ms.phase if running_ else "idle",
                        base=(float(base[0]), float(base[1]), float(yaw)),
                        pallet=(float(ppos[0]), float(ppos[1]), float(pallet_yaw)),
                        gaps=None if joints_tick_["q"] is None else merge_gaps(*(
                            insertion_geometry.pocket_side_gaps(base, q, float(joints_tick_["q"][lift_index[0]]) + d_,
                                                                ppos, pq)
                            for d_ in (-lift_reach_m_, lift_reach_m_))))
                    scene_require(t, slip_ is None, f"Pallet slipped off forks: {slip_}", cargo=True)
                if ms.phase in ["approach", "insert"] or (raised_plan_ is not None and ms.phase == "raise_pick"):
                    # lift-height plan 2.3: the stand-and-lift is before the pickup too (Codex A2a r1 P2-4)
                    scene_require(
                        t, np.linalg.norm(ppos[:2] - initial_pallet[:2]) < 0.018,
                        "Pallet displaced before pickup",
                        cargo=True,
                    )
                # Live and free (no mission, ended outside the pocket phases): the forks' contact is checked wherever the
                # truck is driven; ended inside them it is not -- supporting a pallet touches it, and teleop is refused
                # there (Codex D6 design round 2-3 P2).
                # plan D4: the retrace too; D4b: the back-out, with the whole truck as when free; D14: the uncertified
                # teleop withdraw, through it and until standing (counted apart, main condition 4)
                clear_out_ = ms.phase == "clear_out"
                withdraw_watch_ = live is not None and live_withdraw["watch"]
                # Live with no mission adopted, the phase is the ended mission's, not the truck's (plan D14): the
                # phase-named checks are a running mission's; idle, the free and withdraw watches decide.
                checks_phase_ = ms.phase if live is None or core.commands.adopted_id is not None else None
                if checks_phase_ in ["insert", "withdraw", "recover_withdraw"] or live_free_ or clear_out_ or withdraw_watch_:
                    contacts = insertion_geometry.forbidden_contacts(
                        base,
                        q,
                        float(robot.get_joint_positions()[lift_index[0]]),
                        ppos,
                        pq,
                        clearance_m=state["pocket_clearance_margin_m"],
                    )
                    if live_free_ or clear_out_ or withdraw_watch_ or (checks_phase_ == "insert" and core.insert_redriving()):
                        # stage B2b (Codex plan review 2 P1): a re-drive's carriage and body are checked too
                        # The rest of the truck too -- body and carriage -- since the outline left the 2D check
                        # (Codex D6 review P2: driven onto the pallet, the underbody met its top boards).
                        joints_ = robot.get_joint_positions()
                        contacts = contacts + insertion_geometry.body_contacts(
                            base, q, float(joints_[lift_index[0]]), ppos, pq,
                            # the steered tyres at their measured angles (Codex D6 review round 3 P2)
                            steering={"left_steer": float(joints_[steers[0]]), "right_steer": float(joints_[steers[1]])},
                            clearance_m=state["pocket_clearance_margin_m"])
                    state["pocket_geometry_checks"] += 1
                    if withdraw_watch_ and not (checks_phase_ in ["insert", "withdraw", "recover_withdraw"] or live_free_
                                                or clear_out_):
                        # Plan D14 (main condition 4): counted apart; the forks' relation is no longer known (lower
                        # only from here) -- a manual withdraw's contact is the operator's, not a scene failure.
                        if contacts:
                            state.setdefault("teleop_withdraw_contacts", []).append(
                                {"time_s": float(t), "contacts": contacts})
                            core.cargo.invalidate("teleop_withdraw_contact")
                    else:
                        if contacts:
                            state["forbidden_pocket_contacts"] = contacts
                        scene_require(
                            t, not contacts,
                            f"Forbidden fork/pallet contact in {ms.phase}: {contacts}",
                            cargo=True,
                        )
                if checks_phase_ in ["insert", "extract", "withdraw", "recover_withdraw"]:
                    # Smallest sideways gap per blade over every check (SLAM plan
                    # S2 insertion criterion), kept per phase.
                    lateral = insertion_geometry.lateral_clearances(
                        base,
                        q,
                        float(robot.get_joint_positions()[lift_index[0]]),
                        ppos,
                        pq,
                    )
                    minima = state.setdefault("lateral_clearance_min_m", {}).setdefault(
                        ms.phase, {"left": None, "right": None}
                    )
                    for side, gap in lateral.items():
                        if gap is not None and (minima[side] is None or gap < minima[side]):
                            minima[side] = gap
                if live is not None and live_withdraw["watch"] and live_withdraw["open"] is not None:
                    # Plan D14: the uncertified teleop withdraw's smallest sideways gap (the forks still in the pocket)
                    gaps_ = [g for g in insertion_geometry.lateral_clearances(
                        base, q, float(robot.get_joint_positions()[lift_index[0]]), ppos, pq).values() if g is not None]
                    if gaps_:
                        ep_ = live_withdraw["open"]
                        ep_["min_lateral_m"] = min(min(gaps_), ep_.get("min_lateral_m", math.inf))
                requested_speed, curvature = 0.0, 0.0
                tick_vars.sync(requested_speed=requested_speed)  # 4e-1a
                tracking = None
                # M-a1 slice 5: the release gate at the tick's start is the core's.
                gate_ = core.release_gate(t, rear)
                releasing, warming, rear = gate_.releasing, gate_.warming, gate_.rear
                tick_vars.sync(rear=rear)  # 4e-1a
                paused_ = core.commands.stopped  # M-a3 (plan E3): paused, resuming or cancelling -- no mission work
                if live is not None and core.commands.status in ("idle", "done", "failed", "cancelled", "recovery_required"):
                    paused_ = True  # M-c: no mission yet (or over): its work does not run
                cancel_stop_ = False
                # Real-time plan D8b: a tick waiting for a plan (asked, still computing, or just taken) stands: none of the
                # mission's own work below runs, the permission watches, the links, commands and sensors go on.
                plan_wait_ = core.jobs is not None and core.job_hold(
                    t, rear, SafetySpeed.exact(float(np.dot(velocity[:2], forward))), paused_).hold  # 4d-1
                if live is not None and core.commands.status in ("accepted", "preparing"):
                    plan_wait_ = True  # persistent console plan D2: a mission being prepared stands, whatever is pending
                # Real-time plan D9c: the observe capture runs over control ticks (one render step each, at this tick's
                # step) and its observation is handled on the tick after the one that detected it; those ticks stand
                # as a plan wait does.
                if live is not None and core.jobs is not None:
                    if paused_:
                        if core.capture_live is not None:
                            core.capture_abandon()
                            live.capturing = False
                        core.observation_drop(t, "paused")  # a pause or a cancel: the arrival captures again when running
                        if far_live is not None:
                            far_live.clear("paused")  # the far work waiting is dropped (plan 2026-10-22 T1 (A))
                    elif core.capture_live is not None:
                        plan_wait_ = True
                        if core.capture_live.raw is not None:
                            c_ = core.capture_live
                            core.capture_live = None
                            captured_ = core.capture_and_detect(t, rear, step, raw=(c_.attempt, c_.attempt_number, c_.raw))
                            if getattr(captured_, "aborted", False):
                                live_abort_ = True
                            else:
                                core.observation_freeze(t, captured_)
                                rear = captured_.rear  # the estimate now, after the capture's own release
                                tick_vars.sync(rear=rear)  # 4e-1a
                                if captured_.rear_stamp is not None:
                                    rear_stamp = captured_.rear_stamp
                                if slam is not None:
                                    slam["control"][-1][1:4] = rear.tolist()
                    elif core.observation_live is not None and not plan_wait_:
                        plan_wait_ = True
                        captured_ = core.observation_take(t)
                        if captured_ is not None:
                            attempt, attempt_number, scene_input = captured_.attempt, captured_.attempt_number, captured_.scene_input
                            frame_diagnostics, capture_attempts = captured_.frame_diagnostics, captured_.capture_attempts
                            # the capture's own pose (the SLAM estimate it was taken at), apart: this tick's base / q /
                            # yaw stay the tick's truth for everything after (slip baseline, trace evidence, stand lock,
                            # probe, samples), as each says (docs/validation/2026-11-02-observe-capture-base.md)
                            capture_diagnostics, cap_base, cap_yaw = captured_.capture_diagnostics, captured_.base, captured_.yaw
                            forward, rear = captured_.forward, captured_.rear
                            tick_vars.sync(rear=rear, forward=forward)  # 4e-1a
                            if captured_.rear_stamp is not None:
                                rear_stamp = captured_.rear_stamp
                            prior, params, detection, observation = captured_.prior, captured_.params, captured_.detection, captured_.observation
                            if observation.status != "valid":
                                if core.observe_failed(t, rear, attempt, attempt_number, observation):
                                    break
                            else:
                                succeeded_ = core.observe_succeeded(t, rear, cap_base, cap_yaw, attempt, attempt_number, observation,
                                                                    scene_input, capture_diagnostics, step)
                                if succeeded_.stop:
                                    break
                                observation, near_leg = succeeded_.observation, succeeded_.near_leg
                                if not getattr(succeeded_, "pending", False) and not getattr(succeeded_, "handled", False):
                                    core.near_leg_or_recapture(t, rear, cap_base, cap_yaw, observation, attempt_number, near_leg)
                            core.capture_acquired_s = None
                # Persistent console plan D5 6c item 5: a loaded mission stands in its start wait (the lift to the carry
                # height, the first live leg taken, the docking armed): no follower, arrival, cusp or stall counts, no
                # wheel command; the lift ramp, the live leg and the permission watch run.
                loaded_wait_ = live is not None and not paused_ and core.loaded_start_wait(t)
                if raised_plan_ is not None and (loaded_wait_ or paused_ or ms.phase not in ("raise_pick", "settle")):
                    raised_io_["sweep_t"] = None  # the next check's interval starts at its own first tick
                if raised_plan_ is not None and not loaded_wait_ and not paused_:
                    if ms.phase in ("raise_pick", "settle") and raised_rects_:
                        # lift-height plan 2.3-2.4 (Codex A2a r5 P2-2): the lift moves standing here -- the blades'
                        # sweep against the supports at this tick's pose, every tick, not only when the window opens;
                        # the gap covers what the body's present motion can take until the next check (r6 P2-2)
                        sweep_dt_ = max(dt, t - raised_io_["sweep_t"]) if raised_io_.get("sweep_t") is not None else dt
                        raised_io_["sweep_t"] = t
                        sweep_need_ = raised_job_.tick_sweep_margin_m(
                            robot.get_linear_velocity(), robot.get_angular_velocity(), raised_reach_m_, sweep_dt_)
                        # the same margin sideways and downwards: the top cut that much higher (r7 P2); NaN refuses
                        sweep_gaps_ = (list(raised_support_gaps_m(margin_m=sweep_need_).values())
                                       if sweep_need_ == sweep_need_ else [math.nan])
                        require(all(g_ >= sweep_need_ for g_ in sweep_gaps_), "support_sweep_close")
                    # lift-height plan 2.3: the stand-and-lift stands as the loaded start wait does
                    loaded_wait_ = core.raise_pick_wait(t)
                if (getattr(args, "raised_inject", None) == "loaded_runner" and ms.phase == "transport"
                        and "loaded_runner" not in state["raised_inject"]["fired"]):
                    # A2b-2 test only: the runner ends the run at the first transport tick, the load on the forks --
                    # the end boundary's hold (raised_job.end_boundary), not the core's
                    state["raised_inject"]["fired"].append("loaded_runner")
                    require(False, "raised_inject:loaded_runner")
                # The scene-mode replan device (docs/plans/2026-10-23-scene-replan.md 2.1): ahead of the follower. A
                # tick it owns stands (the steering held), steers the wheels standing or drives its escape prefix --
                # no follower, stall, recovery or arrival; the permission, the links and the commands go on.
                inject_ = getattr(args, "inject_cusp_offset_m", None)
                if (slam is not None and slam.get("cusp_injection_m") is not None
                        and getattr(pallet, "current", None) != cusp_injection_.get("pallet")):
                    # --inject-cusp-offset-m lasts until the session moves on to its next pallet
                    slam.pop("cusp_injection_m")
                    state.setdefault("cusp_injections", []).append(
                        {"time_s": float(t), "event": "released", "pallet": getattr(pallet, "current", None)})
                if (inject_ is not None and slam is not None and not cusp_injection_["done"] and ms.phase == "transport"
                        and ms.phase in trackers and ms.last_tracking is not None and ms.last_tracking.at_cusp
                        and trackers[ms.phase].leg_remaining_m() <= 0.05):
                    # Diagnostic (scene replan plan 4): the control pose shifted from the next tick on.
                    cusp_injection_["done"], cusp_injection_["pallet"] = True, getattr(pallet, "current", None)
                    slam["cusp_injection_m"] = (-float(inject_) * math.sin(float(rear[2])),
                                                float(inject_) * math.cos(float(rear[2])))
                    state.setdefault("cusp_injections", []).append(
                        {"time_s": float(t), "event": "injected", "offset_m": float(inject_),
                         "map_step_m": list(slam["cusp_injection_m"]), "rear": [float(v) for v in rear],
                         "pallet": getattr(pallet, "current", None),
                         "leg_index": int(trackers[ms.phase].leg_index),
                         "leg_remaining_m": float(trackers[ms.phase].leg_remaining_m())})
                inject_o_ = getattr(args, "inject_observe_end_offset_m", None)
                if (inject_o_ is not None and slam is not None and not observe_end_injection_["done"]
                        and ms.phase == "observe" and "observe" in trackers and ms.last_tracking is not None
                        # braking too: the follower brakes on the update that enters its window (Codex impl review P2-2)
                        and not ms.last_tracking.at_cusp and ms.last_tracking.status in ("tracking", "braking")
                        and core.scene_far_observe()
                        and trackers["observe"].remaining_to_goal_m() <= trackers["observe"].config.position_tolerance_m):
                    # Diagnostic (leg-end plan 3): the control pose shifted from the next tick on, before the arrival.
                    observe_end_injection_["done"], cusp_injection_["pallet"] = True, getattr(pallet, "current", None)
                    slam["cusp_injection_m"] = (-float(inject_o_) * math.sin(float(rear[2])),
                                                float(inject_o_) * math.cos(float(rear[2])))
                    state.setdefault("cusp_injections", []).append(
                        {"time_s": float(t), "event": "injected", "kind": "observe_end", "offset_m": float(inject_o_),
                         "map_step_m": list(slam["cusp_injection_m"]), "rear": [float(v) for v in rear],
                         "pallet": getattr(pallet, "current", None),
                         "remaining_m": float(trackers["observe"].remaining_to_goal_m())})
                if near_end_detour_ is not None:
                    # Diagnostic (C2 injection plan 1.2): decided once and watched here, ahead of the follower; the
                    # pallet's shift is the pick-up check's, read in observe too (plan 4 0 and 4)
                    near_end_detour_.tick(t, ms.phase, trackers.get("observe"), core.near_reobserve_leg(), state,
                                          float(np.linalg.norm(ppos[:2] - initial_pallet[:2])), rear,
                                          can_arm=not paused_ and not warming)
                scene_owned_, scene_presteer_ = False, None
                if not paused_ and not releasing and not warming and core.scene_replan.active():
                    scene_ = core.scene_replan_tick(t, rear, signed_speed, dt)
                    rear = scene_.rear
                    tick_vars.sync(rear=rear)  # 4e-1a
                    if scene_.owned:
                        scene_owned_ = True
                        if scene_.output == "presteer":
                            scene_presteer_ = scene_.curvature
                        elif scene_.output == "escape":
                            requested_speed, curvature = scene_.requested_speed, scene_.curvature
                            tick_vars.sync(requested_speed=requested_speed)  # 4e-1a
                        else:
                            plan_wait_ = True
                if (ms.phase in trackers and not releasing and not warming and not paused_ and not plan_wait_
                        and not loaded_wait_ and not scene_owned_):
                    # Three times the path time at the tracker's own speed caps
                    # (length / cruise when there are none), plus 10 s.
                    # M-a1 slice 4a-i: the follower's tick and the rules that rewrite its result are the core's.
                    follow_ = core.follow(t, rear, signed_speed, dt)
                    tracking, cusp_hold = follow_.tracking, follow_.cusp_hold
                    scene_raised_ = getattr(follow_, "scene_raised", False)
                    if scene_raised_:
                        plan_wait_ = True  # the device's request: this tick stands (scene replan plan 2.1)
                    if not scene_raised_ and ms.phase == "observe" and core.observe_backoff is not None:
                        # docs/plans/2026-10-26-observe-start-backoff.md B4: the start backoff's own tick, ahead of the
                        # stall and observe recoveries (they do not run while it lasts)
                        backoff_ = core.observe_backoff_tick(t, rear, tracking, signed_speed, dt)
                        tracking, rear = backoff_.tracking, backoff_.rear
                        tick_vars.sync(rear=rear)  # 4e-1a
                    elif not scene_raised_:
                        # M-a1 slice 4a-ii: the D7c docking stop, the SLAM goal heading miss and the stall replan.
                        stall_ = core.docking_and_stall(t, rear, tracking, signed_speed, dt, loaded)
                        tracking, rear, d7_docking_, d7_owned = stall_.tracking, stall_.rear, stall_.d7_docking_, stall_.d7_owned
                        tick_vars.sync(rear=rear)  # 4e-1a
                        # M-a1 slice 4a-iii: the cusp and observe-leg recoveries are the core's.
                        recover_ = core.cusp_and_observe_recovery(t, rear, tracking, signed_speed, dt, d7_docking_, d7_owned, step)
                        tracking, rear = recover_.tracking, recover_.rear
                        tick_vars.sync(rear=rear)  # 4e-1a
                        if ms.phase == "bottom_deck_refused":
                            break  # plan 2026-10-19 task 4: a side recovery ended the mission (no command after it)
                    if not scene_raised_:
                        # M-a1 slice 4a-iv: the command and the stops before the arrival are the core's.
                        command_ = core.command(t, rear, rear_stamp, tracking, signed_speed, dwell_hold, dwell_standing,
                                                safety_hold)
                        requested_speed, curvature, tracking, rear = (command_.requested_speed, command_.curvature,
                                                                      command_.tracking, command_.rear)
                        tick_vars.sync(rear=rear, requested_speed=requested_speed)  # 4e-1a
                        dwell_hold, dwell_standing, safety_hold = command_.dwell_hold, command_.dwell_standing, command_.safety_hold
                        if near_loose_watch_ is not None:
                            # K1 2.2: after the core opened this tick's intervention (the recovery's C2, command()'s
                            # blocked arrival) and before any physics step or capture; closed once the capture is done
                            near_loose_watch_.tick(t, state, ppos[:2], core.commands.mission_id)
                        if tracking.status == "arrived":
                            if args.use_perception and ms.phase == "observe":
                                if core.bottom_deck_side_leg():
                                    # Plan 2026-10-19 task 4: a side leg\'s arrival is the side capture (or a retake\'s
                                    # retreat end), not the far recognition or the detector.
                                    deck_tick_ = core.bottom_deck_capture(t, rear, step)
                                    rear = deck_tick_.rear
                                    tick_vars.sync(rear=rear)  # 4e-1a
                                    if deck_tick_.stop or ms.phase == "bottom_deck_refused":
                                        break
                                elif live is not None and core.jobs is not None:
                                    # Real-time plan D9c: the capture opens here and runs over the next ticks.
                                    begun_ = core.capture_begin(t, rear, step)
                                    live.capturing = core.capture_live is not None
                                    live_abort_ = bool(getattr(begun_, "aborted", False))
                                    plan_wait_ = True
                                else:
                                    # M-a1 slice 4b-i: the capture and the detection are the core's (the capture itself a port).
                                    if live is not None:
                                        live.capturing = True
                                    try:
                                        captured_ = core.capture_and_detect(t, rear, step)
                                    finally:
                                        if live is not None:
                                            live.capturing = False
                                    # M-c (plan C2): a STOP or an expiry at a physics step inside the capture ends this tick's
                                    # mission work right after the raw capture (the core returns ``aborted``) -- no SLAM release,
                                    # no observation handling, no transitions; the next tick pauses the mission.
                                    live_abort_ = bool(getattr(captured_, "aborted", False))
                                    if getattr(captured_, "refused", False):
                                        break  # plan 2026-10-19: the re-observation after the side legs could not be captured (refused by name)
                                    if not live_abort_:
                                        attempt, attempt_number, scene_input = captured_.attempt, captured_.attempt_number, captured_.scene_input
                                        frame_diagnostics, capture_attempts = captured_.frame_diagnostics, captured_.capture_attempts
                                        capture_diagnostics, cap_base, cap_yaw = (captured_.capture_diagnostics, captured_.base,
                                                                                  captured_.yaw)  # apart, as above
                                        forward, rear = captured_.forward, captured_.rear
                                        tick_vars.sync(rear=rear, forward=forward)  # 4e-1a
                                        if captured_.rear_stamp is not None:
                                            rear_stamp = captured_.rear_stamp
                                        prior, params, detection, observation = captured_.prior, captured_.params, captured_.detection, captured_.observation
                                    if live_abort_:
                                        pass
                                    elif (
                                        args.repeat_captures
                                        and (
                                            attempt_number == args.repeat_at_attempt
                                            if args.repeat_at_attempt is not None
                                            else state.get("near_capture", {}).get("status") == "pending"
                                        )
                                    ):
                                        # G2r: the original capture above is G2's; hold the
                                        # wheels, capture again, then stop whatever is seen.
                                        plant.zero_wheels()
                                        first_pose = [
                                            np.asarray(v, dtype=float).tolist()
                                            for v in capture_diagnostics.accepted_pose
                                        ]

                                        def observed(result) -> dict:
                                            obs, diag = result.observation, result.diagnostics
                                            valid = obs.status == "valid"
                                            return {
                                                "status": obs.status,
                                                "reason": obs.reason,
                                                "left_center_m": list(obs.left.center_m)
                                                if valid
                                                else None,
                                                "right_center_m": list(obs.right.center_m)
                                                if valid
                                                else None,
                                                "insertion_yaw_rad": obs.insertion_yaw_rad,
                                                # Fork spacing plan (B): the lower-deck evidence per
                                                # capture, to see how much it moves in place.
                                                "selected_lower": diag.selected_lower,
                                                "rejected_lower": [
                                                    p.lower for p in diag.rejected_patterns
                                                ],
                                            }

                                        def valid_fraction(depth) -> float:
                                            depth = np.asarray(depth, dtype=float)
                                            return float((np.isfinite(depth) & (depth > 0)).mean())

                                        captures = [
                                            {
                                                "index": 0,
                                                "accepted_pose": first_pose,
                                                "drift": G2.drift(first_pose, first_pose),
                                                "depth_sha256": attempt["depth_sha256"],
                                                "valid_fraction": valid_fraction(
                                                    scene_input.depth_m
                                                ),
                                                **observed(detection),
                                            }
                                        ]
                                        for index in range(1, args.repeat_captures + 1):
                                            record = {"index": index}
                                            try:
                                                repeat_input, _, repeat_attempts = (
                                                    perception_capture.capture(
                                                        max_attempts=args.perception_max_attempts,
                                                    )
                                                )
                                            except adapter.CaptureFailure as exc:
                                                record["capture_failure"] = exc.reason
                                                record["capture_diagnostics"] = asdict(
                                                    exc.diagnostics
                                                )
                                                captures.append(record)
                                                break
                                            repeat_diagnostics = asdict(
                                                perception_capture.state.diagnostics
                                            )
                                            pose = [
                                                np.asarray(v, dtype=float).tolist()
                                                for v in perception_capture.state.diagnostics.accepted_pose
                                            ]
                                            record.update(
                                                {
                                                    "capture_diagnostics": repeat_diagnostics,
                                                    "capture_attempts": repeat_attempts,
                                                    "accepted_pose": pose,
                                                    "drift": G2.drift(first_pose, pose),
                                                    "depth_sha256": G2.depth_sha256(
                                                        repeat_input.depth_m
                                                    ),
                                                    "depth_change": G2.depth_change(
                                                        scene_input.depth_m, repeat_input.depth_m
                                                    ),
                                                    "valid_fraction": valid_fraction(
                                                        repeat_input.depth_m
                                                    ),
                                                    **observed(
                                                        detect_pockets(
                                                            adapter.detector_input(
                                                                repeat_input, args.depth_quantize_mm
                                                            ),
                                                            prior,
                                                            params,
                                                        )
                                                    ),
                                                }
                                            )
                                            captures.append(record)
                                        state["repeat_capture"] = {
                                            "status": "repeat_capture_done",
                                            "attempt_number": attempt_number,
                                            "candidate_index": attempt["candidate_index"],
                                            "wheels_held": True,
                                            "captures": captures,
                                            "summary": G2.repeat_summary(captures),
                                        }
                                        transition("repeat_capture_done", t)
                                        break
                                    if live_abort_:
                                        pass
                                    elif observation.status != "valid":
                                        # M-a1 slice 4b-iii: an observation without a detection goes to the next candidate (the core's).
                                        if core.observe_failed(t, rear, attempt, attempt_number, observation):
                                            break
                                    else:
                                        # M-a1 slice 4b-iv: a valid observation's estimate, records, plan and followers are the core's.
                                        succeeded_ = core.observe_succeeded(t, rear, cap_base, cap_yaw, attempt, attempt_number, observation, scene_input,
                                                                            capture_diagnostics, step)
                                        if succeeded_.stop:
                                            break
                                        observation, near_leg = succeeded_.observation, succeeded_.near_leg
                                        if getattr(succeeded_, "pending", False):
                                            plan_wait_ = True  # real-time plan D8b: the mission plan is asked; this tick stands
                                        elif getattr(succeeded_, "handled", False):
                                            pass  # plan 2026-10-19 task 4: the first side leg is installed instead
                                        else:
                                            # M-a1 slice 4b-v: the near leg, or the near capture's re-drawn straight, is the core's.
                                            core.near_leg_or_recapture(t, rear, cap_base, cap_yaw, observation, attempt_number, near_leg)
                            elif core.second_near_due():
                                # C3 (docs/plans/2026-10-27-insertion-lateral-drift.md T2): the approach stood at the
                                # second near capture's gap -- captured and re-drawn there; the approach goes on.
                                second_ = core.second_near_capture(t, rear, step)
                                rear = second_.rear
                                tick_vars.sync(rear=rear)  # 4e-1a
                                if second_.rear_stamp is not None:
                                    rear_stamp = second_.rear_stamp
                            else:
                                # M-a1 slice 2: every other arrival is the core's.
                                arrival_ = core.arrive(t, tracking)
                                if arrival_.rear is not None:
                                    rear = arrival_.rear
                                    tick_vars.sync(rear=rear)  # 4e-1a
                                if arrival_.stop:
                                    break
                if core.jobs is not None and not plan_wait_ and core.job_pending():
                    plan_wait_ = True  # real-time plan D9b: the delivery docking match was just asked; this tick stands
                if live_abort_:
                    requested_speed, curvature = 0.0, 0.0
                    tick_vars.sync(requested_speed=requested_speed)  # 4e-1a
                # M-a1 slice 2: the lift ramp, timers (plan D5 6c: a loaded start wait ramps while a plan is waited for)
                if (not paused_ and not live_abort_ and (not plan_wait_ or core.lift_ramps_in_plan_wait())
                        and core.lift_and_timers(t, dt)):
                    if live is None:
                        break
                    # Persistent console plan D1: the mission ends, judged on the truth; the session goes on standing.
                    live.end_mission(t, "complete", None)
                    paused_, requested_speed, curvature = True, 0.0, 0.0
                    tick_vars.sync(requested_speed=requested_speed)  # 4e-1a
                # The curvature the wheels actually hold: an emergency stop keeps it, so
                # the permission, the stop itself and the probe all use this one.
                kappa = held_kappa()
                truth_speed = float(np.dot(velocity[:2], forward))
                tick_vars.sync(truth_speed=truth_speed)  # 4e-1a
                obstacle_hold = False
                pocket_phase = False
                # Plan cusp position stall v7: a stall handed to the obstacle side keeps this block running
                # while it stands on a zero command.
                cusp_handed_ = cusp_monitor.handed(ms.phase) if obstacle is not None else None
                permission_tick_ = not paused_ and not live_abort_ and obstacle is not None and ms.phase in trackers and (
                    requested_speed != 0.0 or abs(truth_speed) > 0.05 or obstacle.get("force_replan") == ms.phase
                    or cusp_handed_ is not None
                ) and not plan_wait_ and not loaded_wait_
                # Real-time plan D8b: a tick standing for a plan has the paused tick's watch instead (no work counters,
                # no replan), and the truth evaluation below with what it allows; so does a loaded start wait (6c).
                plan_watch_ = (plan_wait_ or loaded_wait_) and not paused_ and obstacle is not None
                exit_on_ = getattr(args, "exit_prefix_exempt", "off") == "on" and obstacle is not None
                if exit_on_ and not (permission_tick_ or plan_watch_):
                    core.exit_exempt_counts(truth_speed)  # the settling after a close sees the stands outside them
                if permission_tick_ or plan_watch_:
                    if plan_watch_:
                        watch_ = core.permission_watch(t, rear, kappa, loaded)
                        allowed, why, acting, pocket_phase = watch_.allowed, watch_.why, watch_.acting, False
                        obstacle_hold = watch_.obstacle_hold
                    else:
                        # M-a1 slice 3b: the permission tick (re-projection, limit, pocket check, path-blocked and
                        # silence stops, speed cap, stall watch) is the core's; the replan below reads its answer.
                        perm_tick_ = core.permission(t, rear, kappa, requested_speed, loaded, cusp_handed_)
                        allowed, why, acting, pocket_phase = perm_tick_.allowed, perm_tick_.why, perm_tick_.acting, perm_tick_.pocket_phase
                        requested_speed, obstacle_hold = perm_tick_.requested_speed, perm_tick_.obstacle_hold
                        tick_vars.sync(requested_speed=requested_speed)  # 4e-1a
                        # M-a1 slice 3c: stop, replan, resume (plan D4) is the core's.
                        if obstacle["blocked_ticks"] >= 120 or obstacle.pop("force_replan", None) == ms.phase:
                            replan_tick_ = core.blocked_replan(t, rear, kappa, requested_speed)
                            rear, requested_speed = replan_tick_.rear, replan_tick_.requested_speed
                            tick_vars.sync(rear=rear, requested_speed=requested_speed)  # 4e-1a
                            if ms.phase == "bottom_deck_refused":
                                break  # plan 2026-10-19 task 4: a blocked side leg ended the mission
                    # docs/plans/2026-10-28-exit-prefix-extract-rules.md D5: the ticks the truth evaluation books to the
                    # exemption (on the exempt snapshot, then after an active latch closed until the truck stands) --
                    # asked after this tick's permission decided them (Codex impl P2-4)
                    exempt_tick_ = exit_on_ and core.exit_exempt_counts(truth_speed)
                    # Evaluation only (truth): every moving tick, each ground-truth
                    # obstacle in the steering-held stopping volume (with the envelope)
                    # while the permission allowed this speed (Codex L0b P2).
                    if acting and abs(truth_speed) > 0.05:
                        pconf = obstacle["layer"].permission.config
                        # plan 5.28 D5 (and the layer latency budget): the truth keeps the file's latency
                        added_ = (state["layer_worker"]["latency_added_s"] if obstacle.get("layer_worker")
                                  else float((state.get("layer_budget") or {}).get("budget_s") or 0.0))
                        if added_:
                            pconf = replace(pconf, stopping=replace(
                                pconf.stopping, latency_s=pconf.stopping.latency_s - added_))
                        stop_len = pconf.stopping.distance_m(truth_speed)
                        moving_dir_ = 1 if truth_speed > 0 else -1
                        arc = ARC_POSES(tuple(float(v) for v in truth_rear), kappa, moving_dir_, stop_len, 0.025)[0]
                        # Blades in the pockets meet the pallet's 2D outline by design; fork/pallet contact is the 3D
                        # insertion guard's.
                        skip_ = {i_ for i_, r_ in enumerate(checked_obstacles) if pocket_phase and r_ is pickup_obstacle}
                        # Two counts (docs/interfaces/2026-10-28-obstacle-truth-evaluation.md): the hull, as every
                        # record since L0b ("events", "unpermitted"), and the shape the permission drives with in the
                        # moving direction ("events_dir", "unpermitted_dir": the body and the blades reversing unloaded)
                        # -- the hull fills the space beside the blades the permission never checks reversing (the
                        # return-home "object 9" ticks of 2026-10-28 were that band, with no contact)
                        # one boundary call, as every recorded run made it; the moving shape from the runner's own
                        # parts and the config's shape mode (a second layer call broke the replay gate, 2026-10-28)
                        shape_now, _ = obstacle["layer"].footprints(loaded)
                        hull_hits_, moving_hits_ = obstacle_module.stop_arc_hits(
                            arc, checked_obstacles, shape_now,
                            obstacle_module.moving_shape(shape_now, unloaded_shape, loaded=loaded,
                                                         direction=moving_dir_, mode=eval_shape_mode_),
                            margin_m=pconf.envelope_offset_m, skip=skip_)
                        for key_, hits_ in (("", hull_hits_), ("_dir", moving_hits_)):
                            for oid in hits_:
                                obstacle["events" + key_] = obstacle.get("events" + key_, 0) + 1
                                per = obstacle.setdefault("event_objects" + key_, {})
                                per[oid] = per.get(oid, 0) + 1
                                if exempt_tick_:  # the exemption's share, counted apart (plan D5)
                                    ex_ = obstacle.setdefault("exempt_eval", {})
                                    ex_["events" + key_] = ex_.get("events" + key_, 0) + 1
                                if allowed >= abs(truth_speed) - 1e-9:
                                    obstacle.setdefault("unpermitted" + key_, []).append(
                                        {"time_s": t, "phase": ms.phase, "speed_mps": truth_speed, "allowed_mps": allowed,
                                         "reason": why, "object": oid}
                                    )
                                    if exempt_tick_:
                                        ex_["unpermitted" + key_] = ex_.get("unpermitted" + key_, 0) + 1
                if paused_:
                    # M-a3 (plan E3, E5, E6): the paused tick -- the permission watches every tick, the lift target
                    # follows the lift, the stop is watched; a cancel ends standing, a resume steps through its checks.
                    paused_tick_ = core.paused_tick(t, rear, kappa, loaded)
                    rear, obstacle_hold = paused_tick_.rear, paused_tick_.obstacle_hold
                    tick_vars.sync(rear=rear)  # 4e-1a
                    requested_speed, curvature = 0.0, 0.0
                    tick_vars.sync(requested_speed=requested_speed)  # 4e-1a
                    dwell_hold = True  # the steering held where it is; the wheels brake on its curvature
                    cancel_stop_ = paused_tick_.stop  # the loop ends after this tick's stop output is applied
                    if cancel_stop_ and live is not None:
                        # persistent console plan D1: recorded, run goes on; D4: a recovery the cancel could not make
                        # (no evidence, the forks' state unknown) keeps its own reason (Codex 6b impl P3)
                        if core.commands.status == "recovery_required":
                            live.end_mission(t, "recovery_required", core.commands.end_reason)
                        else:
                            live.end_mission(t, "cancelled", "operator")
                elif scene_presteer_ is not None:  # scene replan 2.1 step 8: standing, the wheels to the new leg's
                    requested_speed, curvature = 0.0, scene_presteer_  # first command (the steering not held)
                    tick_vars.sync(requested_speed=requested_speed)  # 4e-1a
                    dwell_hold = False
                elif plan_wait_:  # real-time plan D8b: standing for a plan, the steering held
                    requested_speed, curvature = 0.0, 0.0
                    tick_vars.sync(requested_speed=requested_speed)  # 4e-1a
                    dwell_hold = True
                elif core.live_leg(t, rear, loaded):  # M-a1 slice 3a: the live travel leg and the replan wait
                    requested_speed = 0.0
                    tick_vars.sync(requested_speed=requested_speed)  # 4e-1a
                    if core.jobs is not None and core.job_pending():
                        plan_wait_ = True  # real-time plan D8b: the leg's plan was just asked
                        curvature = 0.0
                        dwell_hold = True
                if loaded_wait_ and not paused_:  # plan D5 6c: standing for the loaded start, the steering held
                    requested_speed, curvature = 0.0, 0.0
                    tick_vars.sync(requested_speed=requested_speed)  # 4e-1a
                    dwell_hold = True
                if state.get("layer_budget") and obstacle is not None and not live_abort_:
                    # the layer latency budget's watchdog on every control tick, whatever the phase and whether a
                    # permission ran (Codex impl review P2), judged after this tick's refreshes and barrier installs
                    # (round 2 P2) on the sim clock (a permission's own judgement this tick is the cached one): a
                    # stop past overdue_end_s ends the mission on the first tick past it
                    require(obstacle["layer"].watchdog(float(t)) != "layer_latency_exceeded", "layer_latency_exceeded")
                if new_obstacles is not None and ms.phase in trackers:
                    leg, leg_direction = trackers[ms.phase].leg_ahead()
                    driven = float(trackers[ms.phase]._distance[-1]) - trackers[ms.phase].remaining_to_goal_m()
                    def n_gap_test(box, loaded_=loaded):
                        # a face_gap_m spawn (docs/plans/2026-10-28-exit-prefix-extract-rules.md C4): the box's
                        # straight-line distance from the truck's true outline now
                        from forklift_core.control.start_release import footprint_rect_distance

                        bx_, by_, byaw_, bsize_ = box
                        fp_ = geometry.loaded_footprint if loaded_ else geometry.unloaded_footprint
                        return footprint_rect_distance(tuple(float(v) for v in truth_rear), fp_,
                                                       Rectangle(float(bx_), float(by_), float(bsize_[0]),
                                                                 float(bsize_[1]), float(byaw_)))

                    pallet_face = None
                    if "approach" in paths and ms.phase in ("approach", "insert"):
                        # N11/N12/N14 place bars in the pallet frame: the approach
                        # face centre of the real pallet, the insertion heading of
                        # the approach's end (a scenario placement, never a planner
                        # input -- plan D6).
                        hy = float(paths["approach"].poses[-1][2])
                        half = geometry.pallet_depth_m / 2
                        pallet_face = (float(ppos[0]) - half * math.cos(hy), float(ppos[1]) - half * math.sin(hy), hy)
                    if obstacle is not None and obstacle.get("backoff", {}).get("phase") == ms.phase:
                        leg_direction = 0  # a backoff is not a leg of the phase (Codex checkpoint 9 P1)
                    def n_sweep_test(box, path_, loaded_=loaded):
                        # N3: does the truck's own sweep along the path ahead (first
                        # 4 m) meet the box, and would a straight run of that length
                        # from here meet it? (Codex checkpoint 14)
                        from forklift_core.planning.geometry import Bounds as SBounds

                        bx_, by_, byaw_, bsize_ = box
                        rect_ = Rectangle(float(bx_), float(by_), float(bsize_[0]), float(bsize_[1]), float(byaw_))
                        fp_ = geometry.loaded_footprint if loaded_ else geometry.unloaded_footprint
                        chk_ = FootprintCollisionChecker([rect_], fp_, SBounds(-1e6, 1e6, -1e6, 1e6))
                        pts_ = np.asarray(path_, dtype=float)
                        seg_ = np.concatenate(([0.0], np.cumsum(np.hypot(*np.diff(pts_[:, :2], axis=0).T))))
                        pts_ = pts_[seg_ <= 4.0]
                        meets_path_ = any(not chk_.free(tuple(p_)) for p_ in pts_)
                        x0_, y0_, h0_ = (float(v) for v in pts_[0])
                        # The straight runs the way the leg drives: backwards on a
                        # reverse leg (Codex checkpoint 15).
                        sgn_ = -1.0 if leg_direction < 0 else 1.0
                        line_ = [(x0_ + sgn_ * d_ * math.cos(h0_), y0_ + sgn_ * d_ * math.sin(h0_), h0_)
                                 for d_ in np.arange(0.0, min(4.0, seg_[-1]) + 1e-9, 0.025)]
                        meets_line_ = any(not chk_.free(p_) for p_ in line_)
                        return meets_path_, meets_line_

                    due_ = new_obstacles["schedule"].update(
                        t, ms.phase, driven, leg, leg_direction=int(leg_direction), pallet_face=pallet_face,
                        sweep_test=n_sweep_test, gap_test=n_gap_test,
                    )
                    if boundary is not None and boundary.recorder.value_format == 2:
                        # The schedule has no port: its inputs (by digest -- the leg ahead is an array every tick) and
                        # what it did with them, so a replay rerunning it from the same rules is checked (plan 6).
                        from forklift_core.mission.boundary_record import payload_digest, trace_entry

                        trace_entry(boundary, "schedule", {
                            "inputs_sha256": payload_digest({
                                "t": float(t), "phase": ms.phase, "driven": float(driven),
                                "leg": None if leg is None else np.asarray(leg, dtype=float),
                                "leg_direction": int(leg_direction), "pallet_face": pallet_face}),
                            "actions": [list(a_) for a_ in due_]})
                    for action in due_:
                        if action[0] == "spawn":
                            _, oid, ox, oy, oyaw, osize = action
                            path_ = f"/World/NewObstacle_{oid}"
                            isaac.spawn_box(path_, ox, oy, oyaw, osize)
                            rect = Rectangle(float(ox), float(oy), float(osize[0]), float(osize[1]), float(oyaw))
                            new_obstacles["rects"][oid] = rect
                            obstacles.append(rect)  # ground truth for the evaluator only
                            if any(e_.id == oid and e_.frame == "pallet" for e_ in new_obstacles["schedule"].events):
                                # Judged against the pallet's solids, not its outline
                                # (Codex checkpoint 9 P1).
                                new_obstacles.setdefault("pallet_frame", []).append(rect)
                                new_obstacles.setdefault("heights", {})[id(rect)] = float(osize[2])
                            if obstacle is not None and obstacle["layer"].shadow is not None:
                                _, own_ = obstacle["layer"].footprints(loaded)
                                reach = obstacle["layer"].shadow.band_m + 0.05 * math.sqrt(2)
                                grown = Footprint(own_.front_m + reach, own_.rear_m + reach, own_.half_width_m + reach)
                                # Geometry only: unbounded hall, so a grown outline past
                                # the hall edge is not taken for an overlap (Codex P2).
                                from forklift_core.planning.geometry import Bounds as NBounds

                                open_hall = NBounds(-1e6, 1e6, -1e6, 1e6)
                                if not FootprintCollisionChecker([rect], grown, open_hall).free(tuple(float(v) for v in truth_rear)):
                                    new_obstacles["band_overlaps"].append({"time_s": t, "event": oid})
                        elif action[0] == "remove":
                            oid = action[1]
                            isaac.remove_prim(f"/World/NewObstacle_{oid}")
                            rect = new_obstacles["rects"].pop(oid, None)
                            if rect in obstacles:
                                obstacles.remove(rect)
                estop_holding = estop is not None and estop.update(
                    t=t,
                    phase=ms.phase,
                    phase_elapsed_s=t - ms.phase_started,
                    rear=truth_rear,
                    speed_mps=float(np.dot(velocity[:2], forward)),
                    loaded=loaded,
                    curvature_inv_m=kappa,
                    extra=[
                        *robot.get_joint_positions()[steers],
                        float(robot.get_joint_positions()[lift_index[0]]),
                        *ppos,
                        pallet_yaw,
                    ],
                )
                if getattr(args, "low_clearance_guard", "off") == "on" and not paused_:
                    # docs/plans/2026-10-25-low-clearance-guard.md: the cap the command assembly applies after the slew
                    core.low_clearance_tick(t, rear, kappa, requested_speed, loaded)
                # M-a1 slice 5: the command assembly is the core's (the e-stop probe above stays the runner's, truth).
                steer_before_ = steering_command.copy() if live is not None else None
                command_ = core.assemble_command(t, dt, requested_speed, curvature, kappa, steering_command, estop_holding,
                                                 obstacle_hold, dwell_hold, cusp_hold, safety_hold)
                drive, steering_command, actual_steering = command_.drive, command_.steering_command, command_.actual_steering
                tick_vars.sync(steering_command=steering_command)  # 4e-1a
                requested_speed = command_.requested_speed
                tick_vars.sync(requested_speed=requested_speed)  # 4e-1a
                if live is not None:
                    # M-c (plan C2): the arbiter decides what drives. AUTO and PAUSED: the core's command as assembled.
                    # TELEOP: the operator's speed and curvature through the same back end (Ackermann, steering rate);
                    # a preempt: zero wheels, steering held. The applied command is written back for the core.
                    live_state["rear"] = tuple(float(v) for v in rear)
                    live_state["t"] = float(t)  # the tick's sim time (CT-2: the anchors decided at a pick's snapshot)
                    speed_now_ = live.feedback.rear_axle_speed_mps if live.feedback is not None else 0.0
                    # The sim distance driven since the last tick, for the installed arcs: the odometry's own motion
                    # (Codex M-c round 10 P2: the end speed times dt missed a braking interval's travel).
                    odom_now_ = tuple(float(v) for v in slam["odom_rear"][:2]) if slam is not None else None
                    if live_perm is not None:
                        prev_ = live_state.get("odom_prev")
                        driven_ = (math.hypot(odom_now_[0] - prev_[0], odom_now_[1] - prev_[1])
                                   if odom_now_ is not None and prev_ is not None
                                   else abs(float(speed_now_)) * dt if odom_now_ is None else None)
                        if driven_ is not None:
                            live_perm.advance(driven_)
                            if live_pallet_perm is not None:
                                live_pallet_perm.advance(driven_)
                                live_pallet_full.advance(driven_)  # plan D14: the manual clear's end check too
                    live_state["odom_prev"] = odom_now_
                    target_steer_ = np.asarray(core.kinematics.command(1.0, live.arbiter.drive.kappa).steering_rad)  # 4a'
                    if live_state.get("teleop_play"):
                        # plan 2026-12-10-sim-real-defects 3.1: the creep sees the target the inverse will send
                        # (Codex fix round 5 P2), only after a TELEOP tick that applied it
                        target_steer_ = core.steer_play_preview(target_steer_, actual_steering)
                    core.cargo.observe(ms.phase, rear)  # plan D4: the insert's anchors and trace, at the tick's end
                    # plan D4b: the recent odometry trajectory a back-out retraces (odometry, never the control pose)
                    core.observe_motion(slam["odom_rear"] if slam is not None else rear)
                    if trace_evidence is not None:
                        # The truth read this tick, again with the phase this tick ended in: a reference is taken at
                        # its transition's instant, not a physics step later (Codex 6b impl round 1 P2-5).
                        trace_evidence.update(ms.phase if core.commands.adopted_id is not None else "idle",
                                              (float(base[0]), float(base[1]), float(yaw)),
                                              (float(ppos[0]), float(ppos[1]), float(pallet_yaw)))
                    # plan D5 6c item 2a: the pallet's seat on the forks (relative to the true rear axle), for a submit
                    rx_, ry_, ryaw_ = (float(v) for v in truth_rear)
                    cdx_, cdy_ = float(ppos[0]) - rx_, float(ppos[1]) - ry_
                    live_state["cargo_rel"] = (math.cos(ryaw_) * cdx_ + math.sin(ryaw_) * cdy_,
                                               -math.sin(ryaw_) * cdx_ + math.cos(ryaw_) * cdy_,
                                               math.atan2(math.sin(float(pallet_yaw) - ryaw_),
                                                          math.cos(float(pallet_yaw) - ryaw_)))
                    if core.commands.adopted_id is None:
                        # Plan D14: the manual recovery's verdicts (ground, free) with no mission adopted.
                        live_state["pallet_now"] = (float(ppos[0]), float(ppos[1]), float(pallet_yaw))
                        if core.manual_recovery_tick(t, rear, standing=bool(live.arbiter.stop_confirmed)):
                            # The deferred release moved the control pose: the permit reads the released one (Codex
                            # D14 impl round 1 P2-3).
                            rear = np.asarray(slam_rear(t), dtype=float)
                            tick_vars.sync(rear=rear)  # 4e-1a
                            live_state["rear"] = tuple(float(v) for v in rear)
                    if pose_box["rt"] is not None:
                        pose_checkpoint(t)  # plan 3.3 (3): the correction this tick ends with, before the output
                    live_safety_ = core.safety_state(t)
                    out_ = live.tick_end(
                        t, applied_commands_, live_safety_, (float(drive.speed_mps), float(drive.curvature_inv_m)),
                        {"measured_mps": float(speed_now_), "measured_kappa": float(kappa),
                         "steering_error_rad": float(np.max(np.abs(target_steer_ - actual_steering))),
                         "permit": live_permit, "lift_command_m": float(ms.lift_command)})
                    if out_.lift_target_m is not None:
                        ms.lift_command = float(out_.lift_target_m)  # plan D14: the manual lift owns the target
                    if live._lift_latch is not None:
                        # The gate latched the lift where it stood: both targets agree with it once the gate lifts
                        # (Codex D14 design round 1 P2-4, impl round 1 P1-1).
                        ms.lift_command = float(live._lift_latch)
                        live.arbiter.lift.sync(float(live._lift_latch))
                    live_teleop_withdraw(t, out_, rear)
                    live_tick_out_ = True  # persistent console plan D6: this tick's output is given
                    if pose_box["rt"] is not None:
                        off_ = abs(args.rear_axle_offset_m)
                        audit_on_ = pose_box["rt"].audit is not None and \
                            pose_box["rt"].audit.due(quiet=bool(live.arbiter.stop_confirmed) and live.arbiter.mode != "TELEOP")
                        if audit_on_:
                            pose_box["rt"].audit.before()
                        pose_box["rt"].note_tick(  # plan 3.4: the judgement's record (simulation truth, decides nothing)
                            t, applied=tuple(float(v) for v in base_from_rear_axle(rear, off_)),
                            truth=tuple(float(v) for v in base_from_rear_axle(truth_rear, off_)),
                            open_=pose_open(out_))  # plan 2026-11-06 1.3: the tick's final output
                        if audit_on_:
                            pose_box["rt"].audit.after("note_tick", t)
                    live_state["teleop_play"] = False  # set again below on a TELEOP tick that applies the inverse
                    if out_.source == "teleop":
                        if args.live_test_permit_compare:
                            # The bundle's inputs each teleop cycle, for the offline coverage check (teleop bundle margin
                            # plan V3): the grid bundle's last curvature is its margined edge, not the output.
                            live.log({"teleop_k": float(t), "measured_kappa": float(kappa),
                                      "output_kappa": float(live.arbiter.drive.kappa), "speed_mps": float(out_.speed_mps),
                                      "permit_asked": bool(out_.policy.drive_allowed)})  # forbidden: no arcs asked
                        # Sim-to-real 4a': the core's kinematics (the simulation's: the same Ackermann and slew)
                        drive = core.kinematics.command(out_.speed_mps, out_.curvature_inv_m)
                        slewed_ = steer_before_.copy()
                        teleop_target_ = np.asarray(drive.steering_rad)
                        if core.steer_play is not None:
                            if out_.policy.drive_mode != "reverse_straight":
                                teleop_target_ = core.steer_play_target(teleop_target_, actual_steering)
                            else:
                                # the straight reverse checks the measured steering against 0: no lead (Codex fix
                                # round 5 P1)
                                core.steer_play.follow(actual_steering)
                        live_state["teleop_play"] = (core.steer_play is not None
                                                     and out_.policy.drive_mode != "reverse_straight")
                        core.kinematics.slew_steering(slewed_, teleop_target_, dt)
                        steering_command[:] = slewed_
                        requested_speed = float(drive.speed_mps)
                        tick_vars.sync(requested_speed=requested_speed)  # 4e-1a
                        state["command_speed"] = float(out_.speed_mps)
                        state["applied_command"] = (float(drive.speed_mps), [float(v) for v in steering_command])
                    elif out_.stop_kind == "preempt":
                        drive = core.kinematics.command(0.0, kappa)
                        steering_command[:] = steer_before_
                        requested_speed = 0.0
                        tick_vars.sync(requested_speed=requested_speed)  # 4e-1a
                        state["command_speed"] = 0.0
                        state["applied_command"] = (0.0, [float(v) for v in steering_command])
                    # The state carries what is applied after the choice above (contract 6, Codex M-c round 5 P1).
                    live_tracker_ = trackers.get(ms.phase) if core.commands.status in (
                        "running", "paused", "held", "resuming", "recovering") else None  # (D4: the retrace drawn)
                    live_plan_key_ = None if live_tracker_ is None else (
                        ms.phase, (getattr(live_tracker_, "_book", None) or {}).get("serial", id(live_tracker_)))
                    live_plan_poses_ = None if live_tracker_ is None else (
                        lambda tr=live_tracker_: (tr._poses, tr._directions))
                    live.publish(
                        t, out_, live_safety_,
                        pose={"frame": "map", "x_m": float(rear[0]), "y_m": float(rear[1]), "yaw_rad": float(rear[2]),
                              "correction_version": None if obstacle is None else int(obstacle["version"]),
                              "source": "slam" if slam is not None else "odom",
                              # the same tick's odometry rear axle (the explorer's frame, plan A-v6 6.2)
                              "odom": live_odom_pose(rear)},
                        freshness=None,
                        applied={"speed_mps": float(drive.speed_mps), "curvature_inv_m": float(drive.curvature_inv_m),
                                 "steering_rad": [float(v) for v in steering_command]},
                        speed_mps=float(speed_now_),
                        # measured, not commanded: the joints as they stand (contract 6); with a steering play the
                        # motor side the KTH reads (plan 2026-12-10-sim-real-defects: the tour driver judges by it)
                        steering_rad=[float(v) for v in robot.get_joint_positions()[steers] + plant.steering_offset()],
                        lift_m=float(robot.get_joint_positions()[lift_index[0]]),
                        # the path being followed, for the page's map (display only): none without a running mission
                        plan_key=live_plan_key_, plan_poses=live_plan_poses_)
                # Slip check plan: the baseline at the tick's end with the phase this tick ended in and the truth read
                # at its start (as the trace evidence), live and batch alike.
                slip_watch.end_tick(ms.phase if live is None or core.commands.adopted_id is not None else "idle",
                                    (float(base[0]), float(base[1]), float(yaw)),
                                    (float(ppos[0]), float(ppos[1]), float(pallet_yaw)), t=t)
                if stand_hold is not None:
                    # Plan 2026-11-01-standstill-wheel-hold S1: one lock state (none / stand / dwell) for both locks
                    controller_ = plant.controller()
                    events_before_ = len(stand_hold.events)
                    hold_ = stand_hold.step(
                        float(t), dwell_standing=bool(dwell_standing),
                        wheel_cmd=np.asarray(drive.wheel_rates_rad_s, dtype=float), phase=ms.phase,
                        wheel_rates=np.asarray(robot.get_joint_velocities()[wheels], dtype=float),
                        q_now=np.asarray(robot.get_joint_positions()[wheels], dtype=float),
                        read_gains=controller_.get_gains)
                    if hold_.gains is not None:
                        controller_.set_gains(kps=hold_.gains[0], kds=hold_.gains[1])
                    base_now_ = [float(base[0]), float(base[1]), float(yaw)]
                    if stand_watch["event"] is not None:
                        # this tick's pose moved under the lock held through the last physics step: counted first,
                        # also on the tick that releases it (Codex impl review 2 P2-1); kept in the lock's own event
                        # every tick, so a run ending locked keeps them too (P2-2)
                        ev_lock_, lb_ = stand_watch["event"], stand_watch["event"]["base"]
                        ev_lock_["locked_max_move_m"] = max(ev_lock_.get("locked_max_move_m", 0.0),
                                                            math.hypot(base_now_[0] - lb_[0], base_now_[1] - lb_[1]))
                        efforts_ = getattr(robot, "get_measured_joint_efforts", None)
                        if efforts_ is not None:
                            e_ = float(np.max(np.abs(np.asarray(efforts_(), dtype=float)[wheels])))
                            ev_lock_["locked_max_effort"] = max(ev_lock_.get("locked_max_effort") or 0.0, e_)
                        ev_lock_["observed_to_s"] = float(t)
                    if len(stand_hold.events) > events_before_:
                        ev_ = stand_hold.events[-1]
                        ev_.update(base=base_now_, pallet=[float(ppos[0]), float(ppos[1]), float(pallet_yaw)])
                        if ev_["from"] == "none":
                            ev_.update(locked_max_move_m=0.0, locked_max_effort=None, observed_to_s=float(t))
                            stand_watch.update(event=ev_, release=None)
                        elif ev_["to"] == "none":
                            stand_watch.update(event=None, release={"event": ev_, "base": base_now_, "t": float(t)})
                    rel_ = stand_watch["release"]
                    if rel_ is not None and math.hypot(base_now_[0] - rel_["base"][0], base_now_[1] - rel_["base"][1]) > 0.005:
                        rel_["event"]["moved_after_s"] = float(t) - rel_["t"]  # the restart: 5 mm of true travel
                        stand_watch["release"] = None
                    wheel_lock["q"] = hold_.q
                elif dwell_standing and wheel_lock["q"] is None:
                    # Plan D8b: hold the wheels where they stand for the dwell (DWELL_WHEEL_KP).
                    controller_ = plant.controller()
                    kps_, kds_ = (np.asarray(g, dtype=float).copy() for g in controller_.get_gains())
                    wheel_lock.update(q=np.asarray(robot.get_joint_positions()[wheels], dtype=float).copy(), gains=(kps_, kds_))
                    locked_kps = kps_.copy()
                    locked_kps[wheels] = DWELL_WHEEL_KP
                    controller_.set_gains(kps=locked_kps, kds=kds_)
                    wheel_lock["events"].append({"lock_s": float(t), "q": wheel_lock["q"].tolist()})
                elif not dwell_standing and wheel_lock["q"] is not None:
                    plant.controller().set_gains(kps=wheel_lock["gains"][0], kds=wheel_lock["gains"][1])
                    wheel_lock["events"][-1]["release_s"] = float(t)
                    wheel_lock["q"] = None
                probe_zero_ = bool(np.all(np.asarray(drive.wheel_rates_rad_s, dtype=float) == 0.0))
                if stand_probe is not None and probe_tail.keep(float(t), probe_zero_, (float(base[0]), float(base[1]))):
                    # Plan S0: every zero-command tick, whatever the lock (off too, for the comparison), and the
                    # restart tail after one
                    efforts_ = getattr(robot, "get_measured_joint_efforts", None)
                    stand_probe.write(json.dumps({
                        "t": float(t), "phase": ms.phase, "cmd_zero": probe_zero_,
                        "wheel_cmd": [float(v) for v in np.asarray(drive.wheel_rates_rad_s, dtype=float)],
                        "lock": "dwell" if (stand_hold is None and wheel_lock["q"] is not None)
                        else (stand_hold.mode if stand_hold is not None else "none"),
                        "steer_cmd": [float(v) for v in steering_command],
                        "steer_q": [float(v) for v in robot.get_joint_positions()[steers]],
                        "q": [float(v) for v in robot.get_joint_positions()[wheels]],
                        "qd": [float(v) for v in robot.get_joint_velocities()[wheels]],
                        "effort": None if efforts_ is None else [float(v) for v in np.asarray(efforts_())[wheels]],
                        "base": [float(base[0]), float(base[1]), float(yaw)],
                        "pallet": [float(ppos[0]), float(ppos[1]), float(pallet_yaw)]}) + "\n")
                if wheel_spin is not None:
                    spin_box["rear_cmd"] = np.asarray(drive.wheel_rates_rad_s, dtype=float)[2:4].copy()
                if spin_box["on"]:
                    # plan 2026-12-10-sim-real-defects 3.3: the wheels spin, the truck does not go
                    plant.drive_wheels(np.zeros(len(wheels)), wheel_lock["q"])
                else:
                    plant.drive_wheels(np.asarray(drive.wheel_rates_rad_s), wheel_lock["q"])
                if raised_plan_ is not None:  # lift-height plan 2.3: the stand window's "wheel output sent zero"
                    raised_io_["wheels_zero"] = bool(np.all(np.asarray(drive.wheel_rates_rad_s, dtype=float) == 0.0))
                if slam is not None:
                    # Plan 2026-10-24-goal-creep-stall: the wheel speed the next physics step runs on (live: the
                    # arbiter's, as applied), read by the core's goal creep watch at the next tick.
                    slam["applied_speed"] = float(drive.speed_mps)
                plant.steer(steering_command)
                plant.hold_lift(ms.lift_command)
                core.refresh_targets()  # M-a4: the targets list follows the mission (no port call)
                if safety_file is not None:
                    safety_file.write(json.dumps(core.safety_state(t)) + "\n")  # M-a3 (plan E8): every control tick
                if cancel_stop_ and live is None:
                    break  # M-a3 (plan E6): cancelled standing, its last stop output applied
                # live: the cancel ends the mission, not the run -- the slot is free for the operator's next submit
                if "chase" in extra_cameras and step % fps_divisor == 0:
                    chase_eye, chase_target, chase_yaw = MISSION_VIEWS.chase_pose(
                        base, yaw, chase_yaw, fps_divisor / 120
                    )
                    isaac.place_chase_camera(extra_cameras["chase"], chase_eye, chase_target)
                if slam is not None:
                    slam["last_command"] = requested_speed
                near_done = state.get("near_capture", {}).get("status") == "done"
                if recorder is not None:
                    recorder.phase = ms.phase if ms.phase in pocket_recorder.PHASES else "other"
                pocket_frames = (
                    pocket["check"] is not None
                    or (recorder is not None and near_done)
                    or (near is not None and near["tracker"] is not None)
                ) and ms.phase in ("approach", "insert")
                if pocket_frames:
                    pocket["history"].append((t, tuple(float(v) for v in rear)))
                    del pocket["history"][:-120]
                    # Plan D8b: the pose with its own time (D5 keeps its history as it was).
                    pocket["control_stamped"] = (rear_stamp, tuple(float(v) for v in rear))
                # Leg switches the trackers made this tick, stamped with this tick's time (V5 cusp
                # arrivals: the error at the switch); a replaced tracker is drained on replacement and the
                # rest at the end (TrackerBook).
                trackers.collect()
                capturing_ = core.capture_live is not None and core.capture_live.raw is None
                if live is not None and live.trace is not None:
                    if capturing_:
                        live.trace.control_flag("capture")
                    if pocket_frames and step % 12 == 0:
                        live.trace.control_flag("pocket")
                    live.trace.control("ctrl_end", live.trace.now())
                stepper["fn"]((pocket_frames and step % 12 == 0) or capturing_)
                live_stepped_ = True  # persistent console plan D6: this tick's physics step is done
                if capturing_:
                    # Real-time plan D9c: right after its render step, before the next tick clears the step's STOP.
                    stepped_ = core.capture_stepped(bool(live.stopped_in_tick))
                    if getattr(stepped_, "aborted", False) or core.capture_live is None or core.capture_live.raw is not None:
                        live.capturing = False
                if far_live is not None:
                    # Plan 2026-10-22-live-far-recognition T1 (A): what the far worker finished, taken in by tag, after
                    # this tick's physics step (a failure is the mission's, the step not run again).
                    # A STOP at this step is a boundary too: the status and generation change only at the next
                    # tick's commands, so nothing is taken in on its tick (Codex impl round 1 P2).
                    far_live.pump(core.commands.mission_gen,
                                  active=core.commands.status == "running" and not live.stopped_in_tick)
                if pocket_frames and step % 12 == 0:
                    read_pocket_frame()
                if step % 12 == 0:
                    sample = {
                        "time_s": t,
                        "phase": ms.phase,
                        "base_position_m": base.tolist(),
                        "rear_pose": rear.tolist(),
                        "base_tilt_rad": tilt,
                        "signed_speed_mps": signed_speed,
                        "pallet_position_m": ppos.tolist(),
                        "pallet_yaw_rad": pallet_yaw,
                        "pallet_tilt_rad": pallet_tilt,
                        "speed_command_mps": drive.speed_mps,
                        "curvature_inv_m": drive.curvature_inv_m,
                        "steering_command_rad": steering_command.tolist(),
                        "steering_actual_rad": actual_steering.tolist(),
                        "lift_m": float(robot.get_joint_positions()[lift_index[0]]),
                    }
                    if tracking is not None:
                        sample["tracking"] = asdict(tracking)
                    if session is not None:
                        sample["pallet_id"] = pallet.current  # whose pose the pallet fields are (plan 2.8)
                    state["samples"].append(sample)
                    if step % 240 == 0:
                        print("SAMPLE", record_json(sample), flush=True)
                if boundary is not None:
                    boundary.recorder.tick_end(
                        outputs={
                            "candidate": {"speed_mps": requested_speed, "curvature_inv_m": curvature},
                            "holds": {"dwell": dwell_hold, "cusp": cusp_hold, "safety": safety_hold},
                            "phase": ms.phase,
                            "speed_mps": drive.speed_mps,
                            "curvature_inv_m": drive.curvature_inv_m,
                            "wheel_rates_rad_s": np.asarray(drive.wheel_rates_rad_s),
                            "steering_command": np.asarray(steering_command),
                            "lift_command": ms.lift_command,
                        },
                        branches=branch_probe(),
                    )
            except RuntimeError as exc_:
                if type(exc_).__name__ == "LayerWorkerFailure" and live is None:
                    # Latency test A's batch layer (plan 2026-11-11 2.2): the run fails (layer_worker_failed); no live stop
                    state["layer_worker_failure"] = str(exc_)
                    raise
                if type(exc_).__name__ == "LayerWorkerFailure":
                    # Real-time plan 5.28 D6: the wheels stop (steering and lift held), the layer is not touched again,
                    # and the session ends (not the mission alone)
                    live_zero_wheels()  # the live stop: the applied command and the stop detector's say so too
                    state["layer_worker_failure"] = str(exc_)
                    raise SessionFailure(str(exc_)) from exc_
                if live is None or isinstance(exc_, SessionFailure) or classify_failure(str(exc_)) == "session":
                    raise
                live_failed(t, str(exc_), live_tick_out_, live_stepped_, locals().get("applied_commands_", []))
        if early_ports and not boundary.recorder.in_tick:
            # Format 2: the loop ran out of time between ticks -- the end's own reads go in a closing tick.
            boundary.recorder.tick_begin(-3, tick_t=0.0, work_t=0.0, commands=[], stop_kind="none")
        if ms.phase in ("repeat_capture_done", "repeat_target_not_reached", "near_tracking_stopped", "bottom_deck_refused"):
            return  # bottom_deck_refused: plan 2026-10-19 task 3, a refusal the mission records (mission_result)
        if live is not None:
            if obstacle is not None and obstacle.get("layer_worker") and obstacle["layer"].worker.failed is None:
                # Real-time plan 5.28: the last pending refresh installed before the session's end path (its scan record
                # reaches the spool, which closes below); a failure here raises, and the run fails (Codex 1e-0 P2)
                obstacle["layer"].barrier("session_end")
            # Persistent console plan D1: each mission was judged at its own end (the results book); the session
            # ends here (at the loop's limit until D7), a mission still on as session_end.
            live.collect_end(book_clock["t"] if book_clock["t"] is not None else 0.0)  # its own reason (Codex P3)
            # The session's end decides the exit (plan D9): 0 ended, 3 a new scene; the supervisor reads it.
            state["live_exit_code"] = {"end": 0, "reset": 3}.get(state.get("live_session_request"), 0)
            live.end_mission(book_clock["t"] if book_clock["t"] is not None else 0.0, "failed", "session_end")
            if far_live is not None:
                # after the last mission's far record is closed (Codex impl round 2 P2); calls that finished after
                # their mission ended and reached no record go in the run's (learned VRAM plan 3.1)
                late_ = far_live.close()
                if late_:
                    state.setdefault("far_late_calls", []).extend(late_)
            live_teleop_withdraw_close(book_clock["t"] or 0.0, "session_end")  # plan D14: an open episode closes
            live.settle_records()  # a records write failure on its result before the results are taken (U29)
            state.update({"success": True, "mission_results": live.results.message()["results"],
                          "simulated_time_s": world.current_time - initial_time,
                          "simulation_wall_s": time.monotonic() - simulation_started_wall})
            return
        if core.commands.status == "cancelled":
            state["mission_result"] = "cancelled"  # M-a3 (plan E6): an outcome of its own, not a time-out
            require(False, "mission_cancelled")
        require(ms.phase == "complete", "Mission exceeded simulation time budget")
        # Persistent console plan D1 step 6: the delivery check is a function a live run calls at each mission's end.
        final_pallet, final_pallet_q_ = pallet.get_world_pose()
        verdict_ = delivery_verdict(final_pallet, base_pose,
                                    (truth_destination.x_m, truth_destination.y_m, truth_destination.yaw_rad),
                                    pallet_depth_m=geometry.pallet_depth_m, axle_to_fork_tip_m=args.axle_to_fork_tip_m,
                                    rear_axle_offset_m=args.rear_axle_offset_m, exit_clearance_m=EXIT_CLEARANCE_M,
                                    # lift-height plan 2.4: on the drop surface and level (a floor job: as before)
                                    **({} if raised_plan_ is None else {
                                        "support_z_m": raised_plan_.drop_m,
                                        "tilt_rad": raised_job_.tilt_rad(final_pallet_q_)}))
        require(verdict_.ok, verdict_.reason or "")
        if raised_plan_ is not None:
            # lift-height plan 7: no support met the truck, every step's report read (Codex A2a r1 P2-2)
            contacts_why_ = raised_job_.contact_verdict(state["support_contacts"])
            require(contacts_why_ is None, contacts_why_ or "")
            # A2b plan 2.8 (b): nothing but the named drop surface can bear the delivered pallet
            require(not raised_overlap_("drop"), "surface:drop_obstructed")
        delivery_error = verdict_.delivery_error_m
        snapshot("delivered")
        state.update(
            {
                "success": True,
                "delivery_error_m": delivery_error,
                "final_pallet_m": final_pallet.tolist(),
                "simulated_time_s": world.current_time - initial_time,
                "simulation_wall_s": time.monotonic() - simulation_started_wall,
                "pallet_max_height_m": max(
                    r["pallet_position_m"][2] for r in state["samples"]
                ),
            }
        )
    except BaseException as exc_:
        if raised_plan_ is not None:
            # lift-height plan 2.5 (Codex A2a r1 P1): a raised job's failure, whatever raised it, stops the wheels and
            # applies the hold before any further physics step; a floor job passes straight through
            raised_job_.end_boundary(core, plant, state, lambda: world.current_time - initial_time, str(exc_))
            if isinstance(state.get("raised_inject"), dict):
                # A2b-2: the injected end names its injection before the boundary's end state is taken (compared)
                state["raised_end"]["inject"] = state["raised_inject"]["name"]
        raise
    finally:
        try:
            if recorder is not None:
                # Plan D8b: first in the finally block, so neither an earlier record nor the
                # encoders can stop it, and guarded, so a failed write never replaces the
                # run's own failure (Codex D8b impl P1).
                try:
                    state["pocket_recording"] = recorder.close(
                        {
                            "plan": "D8b (docs/plans/2026-10-04-lidar-obstacle-map.md)",
                            "camera": state.get("pocket_camera"),
                            "mount": state.get("perception_mount"),
                            "lift_joint": "fork_lift",
                            "forklift_urdf": str(args.forklift_urdf),
                            "pallet_geometry": str(args.pallet_geometry),
                            "rear_axle_offset_m": args.rear_axle_offset_m,
                            "approach_straight_speed_mps": args.approach_straight_speed_mps,
                            "dwell_gaps_m": None if args.record_dwell_gaps is None else list(args.record_dwell_gaps),
                            "dwell_hold_s": None if dwells is None else dwells.hold_s,
                        "dwell_wheel_kp": DWELL_WHEEL_KP if dwells is not None else None,
                        "dwell_wheel_locks": wheel_lock["events"],
                        # plan 2026-11-01-standstill-wheel-hold S1: with the stand lock on, the dwell's locks are in
                        # state["stand_wheel_locks"] (the result) and here
                        **({} if stand_hold is None else {"stand_wheel_locks": stand_hold.events}),
                            "dwell_d_end_m": dwell_d_end_m,
                            "safety_stop_gaps_m": (None if args.measure_safety_stops_m is None
                                                   else list(args.measure_safety_stops_m)),
                            "safety_stops": [] if safety_stops is None else safety_stops.records,
                            "pocket_check": args.pocket_check,
                            "video": args.video,
                            "fps": args.fps,
                            "depth": "normalised optical-axis metres, float32, invalid NaN (adapter.normalize_depth)",
                            "truth": "base_pose/pallet_pose: physics position + quaternion wxyz per tick; "
                            "camera_prim_pose: Camera.get_world_pose(camera_axes='world'), diagnosis only",
                            "near_capture": state.get("near_capture"),
                            "approach_path": state.get("paths", {}).get("approach"),
                        },
                        [] if dwells is None else dwells.records,
                    )
                except Exception as exc:  # noqa: BLE001
                    state["pocket_recording_close_error"] = repr(exc)
                    traceback.print_exc()
                    # A recording run without its records measured nothing: fail it, never
                    # replacing a failure already raised (main() records that one).
                    state["success"] = False
                    state.setdefault("failure_reason", f"pocket_recording_close_failed: {exc!r}")
            if not early_ports:
                close_boundary_record(state, sys.exc_info()[1])
            if tracker_book["book"] is not None:
                try:
                    tracker_book["book"].close()  # the leg switches not yet drained (V5 cusp arrivals)
                except Exception as exc_:  # noqa: BLE001 -- never replaces the run's own failure
                    state.setdefault("record_errors", []).append(f"leg switches: {exc_!r}")
            if pose_box["rt"] is not None:
                # plan 3.4: the unconfirmed position check's record, then its worker process goes
                try:
                    state["pose_check"] = pose_box["rt"].record()
                    # plan 2026-11-06 1.5: the mission stands' scan sets; the revision plan 9.19: each generation's points
                    if pose_box["rt"].stand_sets or pose_box["rt"].rematch_points:
                        pose_box["rt"].save_stand_scans(args.output / "pose_check_stand_scans.npz")
                except Exception as exc_:  # noqa: BLE001 -- never replaces the run's own failure
                    state.setdefault("record_errors", []).append(f"pose check: {exc_!r}")
                try:
                    pose_box["rt"].close()
                except Exception as exc_:  # noqa: BLE001
                    state.setdefault("record_errors", []).append(f"pose check worker: {exc_!r}")
            if pose_box.get("premove") or pose_box.get("prepare_captures"):
                # --pose-diag-capture (the lead's item 3b-c): records only
                if pose_box.get("premove"):
                    try:
                        import pose_diag as pose_diag_

                        pose_diag_.save_premove(args.output / "pose_diag_premove.npz", pose_box["premove"])
                    except Exception as exc_:  # noqa: BLE001 -- never replaces the run's own failure
                        state.setdefault("record_errors", []).append(f"pose diag premove: {exc_!r}")
                if pose_box.get("prepare_captures"):
                    try:
                        import pose_diag as pose_diag_

                        try:
                            results_ = live.results.message()["results"]
                        except Exception:  # noqa: BLE001 -- unread: every written capture stays
                            results_ = None
                        state["pose_diag_prepare"] = pose_diag_.prune_captures(args.output,
                                                                               pose_box["prepare_captures"], results_)
                    except Exception as exc_:  # noqa: BLE001 -- never replaces the run's own failure
                        state.setdefault("record_errors", []).append(f"pose diag prepare: {exc_!r}")
            if near is not None:
                # Plan D8 S4a ⑥: every frame, tick and event of the near-field tracking; the
                # summary in result.json. Guarded: a failed write never replaces the run's own
                # failure.
                try:
                    near_non_finite_: list[str] = []
                    (args.output / "near_tracking.json").write_text(
                        record_json({"frames": near["frames"], "ticks": near["ticks"], "events": near["events"],
                                     "stop_events": near.get("stop_events") or [], "protect": near.get("protect"),
                                     "corrections": near["corrections"], "path_revisions": near["path_revisions"]},
                                    non_finite=near_non_finite_) + "\n"
                    )
                    if near_non_finite_:
                        # the record is kept (its NaN/inf as null), but a tracking record with non-finite values
                        # fails the run as its refused write did before record_json wrote them (Codex P2-a)
                        state["near_tracking_write_error"] = f"non-finite values at {near_non_finite_[:8]}"
                        state["success"] = False
                        state.setdefault("failure_reason",
                                         f"near_tracking_record_failed: non-finite values at {near_non_finite_[:8]}")
                    fed_ = [f for f in near["frames"] if "skipped" not in f]
                    state["near_tracking"].update(
                        frames_fed=len(fed_),
                        frames_skipped={
                            k_: sum(1 for f in near["frames"] if f.get("skipped") == k_)
                            for k_ in ("no_time", "future", "not_new", "uncovered", "bad_depth")
                            + (("dropped",) if args.near_drop_frames_from_m is not None else ())
                        },
                        accepted=sum(1 for f in fed_ if f.get("accepted")),
                        rejected=sum(1 for f in fed_ if f.get("rejected")),
                        handoff_s=next((f["read_s"] for f in fed_ if f.get("mode") == "roof"), None),
                        armed_s=next((e["time_s"] for e in near["events"] if e["event"] == "armed"), None),
                        **({"drop_latch": near.get("drop_latch")} if args.near_drop_frames_from_m is not None else {}),
                        stops=[e for e in near["events"]
                               if e["event"] in ("stop", "release", "terminal_standing", "insert_end_arrival")],
                        protect=near.get("protect"),
                        stop_events=near.get("stop_events") or [],
                        mismatch=bool(near.get("mismatch")),
                        unbounded=bool(near.get("unbounded")),
                    )
                except Exception as exc:  # noqa: BLE001
                    state["near_tracking_write_error"] = repr(exc)
                    traceback.print_exc()
                    # A tracking run without its record shows nothing: fail it, never replacing
                    # a failure already raised (Codex S4a-1 review P2).
                    state["success"] = False
                    state.setdefault("failure_reason", f"near_tracking_record_failed: {exc!r}")
            spooled_ = ()
            if live_spool is not None:
                # Persistent console plan D8: the tails cut too, so the spool holds the whole session; the spooled
                # lists are empty from here, and their end files and summaries come from the spool.
                from forklift_core.live.spool import iter_chunks as spool_chunks
                import live_records  # a sibling, as live_runtime

                spool_root_ = args.output / "spool"
                spooled_ = tuple(state.get("spool_registered") or ())
                try:
                    state["spool"] = {"root": "spool", **live_spool.close()}
                except Exception as exc_:  # noqa: BLE001 -- never replaces the run's own failure
                    state.setdefault("record_errors", []).append(f"spool: {exc_!r}")
                    state["spool"] = {"root": "spool", "complete": False, "close_error": repr(exc_)}
            if state.get("obstacle_layer") is not None and obstacle is not None:
                scans_rec = obstacle["scans"]
                if "obstacle.scans" in spooled_:
                    scan_stats_ = live_records.scan_wall_stats(spool_chunks(spool_root_, "obstacle.scans"))
                else:
                    walls = [x["total_wall_s"] for x in scans_rec] or [0.0]
                    scan_stats_ = {"scans": len(scans_rec),
                                   "wall_s_per_scan": {"mean": float(np.mean(walls)), "max": float(np.max(walls))}}
                layer_ok_ = True
                if obstacle.get("layer_worker"):
                    # Real-time plan 5.28: the installs kept apart (1e-0's paired waits); after a failure nothing the
                    # worker may still change is read (D6). The last pending one was installed at the session's end
                    # (above); a run that ended by an exception leaves it pending (recorded).
                    worker_ = obstacle["layer"].worker
                    layer_ok_ = worker_.failed is None and not worker_.pending  # a pending job may still run (D6)
                    if obstacle.get("latency_layer"):
                        # Latency test A: a delay job is computed already; one left pending at the end is cut, never
                        # installed (plan 2026-11-11 2.2), and the layer as installed is read as usual
                        layer_ok_ = worker_.failed is None
                    if worker_.failed is not None:
                        state["success"] = False
                        state.setdefault("failure_reason", f"layer_worker_failed: {worker_.failed}")
                    state["layer_worker"]["pending_at_end"] = bool(worker_.pending)
                    state["layer_worker"].update(worker_.summary())
                    (args.output / "layer_worker.json").write_text(record_json(worker_.records) + "\n")
                if state.get("layer_budget"):  # a plain value, not the (possibly replayed) layer (Codex impl P2)
                    # the layer latency budget's watchdog (plan 2026-11-11): its stops and the per-scan delays
                    lay_ = obstacle["layer"]
                    d_ = [d for _, _, d in lay_.latency_log["scans"]]
                    state["layer_budget"].update(watchdog=dict(lay_.overdue_stats), scans_used=len(d_),
                                                 d_max_s=max(d_) if d_ else None)
                    (args.output / "layer_latency.json").write_text(record_json(lay_.latency_log) + "\n")
                state["obstacle_layer"].update(
                    {
                        **scan_stats_,
                        **({"incomplete": True} if spooled_ and not state["spool"].get("complete") else {}),
                        "control_ticks": obstacle["ticks"],
                        "slowed_ticks": obstacle["slowed"],
                        "slowed_reasons": obstacle["reasons"],
                        "min_allowed_mps": obstacle["min_allowed"],
                        "truth_events": obstacle["events"],
                        "unpermitted_entries": len(obstacle["unpermitted"]),
                        "unpermitted": obstacle["unpermitted"][:50],
                        "event_objects": len(obstacle.get("event_objects", {})),
                        # docs/interfaces/2026-10-28-obstacle-truth-evaluation.md: the list keeps its first 50 entries
                        # (the count above is all of them); the same check with the shape the permission drives with
                        "unpermitted_truncated": len(obstacle["unpermitted"]) > 50,
                        "truth_events_dir": obstacle.get("events_dir", 0),
                        "unpermitted_dir_entries": len(obstacle.get("unpermitted_dir", [])),
                        "unpermitted_dir": obstacle.get("unpermitted_dir", [])[:50],
                        "unpermitted_dir_truncated": len(obstacle.get("unpermitted_dir", [])) > 50,
                        "event_objects_dir": len(obstacle.get("event_objects_dir", {})),
                        # docs/plans/2026-10-28-exit-prefix-extract-rules.md D5: the exempt ticks' share (on only)
                        **({"exempt_events": obstacle.get("exempt_eval", {}).get("events", 0),
                            "exempt_events_dir": obstacle.get("exempt_eval", {}).get("events_dir", 0),
                            "exempt_unpermitted_entries": obstacle.get("exempt_eval", {}).get("unpermitted", 0),
                            "exempt_unpermitted_dir_entries": obstacle.get("exempt_eval", {}).get("unpermitted_dir", 0)}
                           if getattr(args, "exit_prefix_exempt", "off") == "on" else {}),
                        "reprojections": obstacle.get("reprojections", 0),
                        "grid_planning": grid_planning,
                        "replans": obstacle.get("replans", []),
                        "grid_plans": obstacle.get("plans", []),
                        "live_plans": obstacle.get("live_plans", []),
                        "mission_replans": obstacle.get("mission_replans", []),
                        "silence_trace": obstacle.get("silence_trace"),
                        "backoff_records": obstacle.get("backoff_records", []),
                        **({"start_band_release": dict(obstacle["layer"].permission.release_stats)}
                           if getattr(args, "start_band_release", "off") == "on" else {}),
                        **({"escape_start_release": dict(obstacle.get("escape_start_release", {"escapes_released": 0}))}
                           if getattr(args, "escape_start_release", "off") == "on" else {}),
                        **({"restart_confirm": obstacle.get("restart_confirm") or {"scans": int(args.restart_confirm_scans)}}
                           if int(getattr(args, "restart_confirm_scans", 0) or 0) > 0 else {}),
                        "shadow_memory": None if obstacle["layer"].shadow is None or not layer_ok_ else {
                            **obstacle["layer"].shadow.stats,
                            "band_m": obstacle["layer"].shadow.band_m,
                            "premise": "nothing inside the start-up band cells (outline grown by startup_reach_m)",
                        },
                    }
                )
                if "obstacle.scans" not in spooled_:
                    (args.output / "obstacle_scans.json").write_text(record_json(scans_rec) + "\n")
                if overlay["plan_history"] or overlay["grids"]:
                    (args.output / "plan_history.json").write_text(
                        record_json({"plans": overlay["plan_history"], "replans": obstacle.get("replans", []),
                                     "new_obstacles": new_obstacles["schedule"].log if new_obstacles is not None else []})
                        + "\n"
                    )
                    g_ = overlay["grids"]
                    np.savez_compressed(
                        args.output / "obstacle_grid_frames.npz",
                        times=np.array([x[0] for x in g_]), origins=np.array([[x[1], x[2]] for x in g_]).reshape(-1, 2),
                        resolution=np.array([x[3] for x in g_]),
                        offsets=np.cumsum([0] + [len(x[4]) for x in g_]),
                        cells=np.concatenate([x[4] for x in g_]).reshape(-1, 2) if g_ else np.zeros((0, 2), np.int32),
                    )
            if slam is not None:
                # First, so a video shutdown failure cannot lose the SLAM record.
                slam["link"].close()
            if slam is not None and "slam.control" in spooled_:
                # Plan D8: the live run's SLAM summary from its spooled chunks, one at a time.
                state["slam_summary"] = {
                    **live_records.slam_summary(spool_chunks(spool_root_, "slam.control"),
                                                spool_chunks(spool_root_, "slam.records")),
                    "holds": slam["holds"],
                    "pending_release_at_end": slam["pending_release"],
                    "final_mode": slam["tracker"].mode,
                    **({"incomplete": True} if not state["spool"].get("complete") else {}),
                }
            elif slam is not None:
                (args.output / "slam_records.json").write_text(
                    record_json(slam["records"]) + "\n"
                )
                control = np.asarray(slam["control"], dtype=float).reshape(-1, 7)
                np.save(args.output / "slam_control.npy", control)
                error = np.hypot(control[:, 1] - control[:, 4], control[:, 2] - control[:, 5])
                yaw_error = np.abs(np.angle(np.exp(1j * (control[:, 3] - control[:, 6]))))
                statuses = [record["status"] for record in slam["records"]]
                state["slam_summary"] = {
                    "control_samples": int(len(control)),
                    "raw_position_rmse_m": float(np.sqrt(np.mean(error**2)))
                    if len(error)
                    else None,
                    "raw_position_max_m": float(error.max()) if len(error) else None,
                    "raw_yaw_rmse_rad": float(np.sqrt(np.mean(yaw_error**2)))
                    if len(error)
                    else None,
                    "raw_yaw_max_rad": float(yaw_error.max()) if len(error) else None,
                    "scans": len(statuses),
                    "processed": statuses.count("processed"),
                    "skipped": statuses.count("skipped"),
                    "holds": slam["holds"],
                    "link_failures": statuses.count("link_failure"),
                    "pending_release_at_end": slam["pending_release"],
                    "final_mode": slam["tracker"].mode,
                }
            if frame_log is not None:
                frame_log.close()
            if "video.frame_audit" not in spooled_:
                (args.output / "frame_audit.json").write_text(
                    record_json(frame_audit, indent=2) + "\n"
                )
            if video_frames or "video.frames" in spooled_:
                (args.output / "video_frames.json").write_text(
                    record_json(
                        {
                            "fps": args.fps,
                            "clock": "Isaac simulation time since the first recorded step",
                            "overview_video": "transport.mp4",
                            "overview_floor_points": state.get("overview_floor_points"),
                            "robot_camera": {
                                "mount": (
                                    "perception camera (synthetic baseline_0p50)"
                                    if args.perception_mount == "legacy"
                                    else f"perception camera ({args.perception_mount})"
                                ),
                                "resolution": [
                                    perception_calibration.width,
                                    perception_calibration.height,
                                ],
                                "depth_video_range_m": list(DEPTH_VIDEO_RANGE_M),
                                "timing": "video only, not a freshness-checked capture",
                            },
                            "frames": {"spool": "video.frames"} if "video.frames" in spooled_ else video_frames,
                        },
                        indent=1,
                    )
                    + "\n"
                )
            if getattr(args, "steer_play_learn", "off") == "on" and "core" in locals():
                state["steer_play"] = core.steer_play_record()  # the learned play at the end (plan 3.1)
            if steer_play is not None or counted_wheels is not None or wheel_spin is not None:
                # plan 2026-12-10-sim-real-defects: what was injected (meta.json plant_defects), the slip events included
                state["plant_defects"] = {
                    "plan": "docs/plans/2026-12-10-sim-real-defects.md", "estimates": True,
                    "steering_play": None if steer_play is None else steer_play.record(),
                    "counted_wheels": None if counted_wheels is None else counted_wheels.record(),
                    "wheel_spin": None if wheel_spin is None else wheel_spin.record()}
            if slam_log is not None and "slam_log.joint" in spooled_:
                write_slam_record(args, state, replace(scenario, destination=truth_destination), factory, slam_log,
                                  lidar_config, spool={"joint": "slam_log.joint", "scan": "slam_log.scan",
                                                       "silenced": "slam_log.silenced", "root": "spool"})
            elif slam_log is not None and slam_log["scan_stamps_s"]:
                write_slam_record(args, state, replace(scenario, destination=truth_destination), factory, slam_log, lidar_config)
            # Records first, encoders last: a slow ffmpeg shutdown must neither
            # lose the records above nor replace the run's own failure reason.
            failing = sys.exc_info()[0] is not None
            video_results = []
            encoders = ([("transport", encoder)] if encoder is not None else []) + list(
                extra_encoders.items()
            )
            for name, process in encoders:
                try:
                    process.stdin.close()
                    video_results.append((name, process.wait(timeout=60)))
                except (OSError, subprocess.TimeoutExpired) as exc:
                    process.kill()
                    state.setdefault("video_shutdown_errors", []).append(f"{name}: {exc!r}")
                    video_results.append((name, None))
            if not failing:
                for name, exit_code in video_results:
                    require(exit_code == 0, f"{name} video encoding failed")
        finally:
            live = locals().get("live")  # unbound when the setup failed before the live runtime was made
            core_ = locals().get("core")
            if latency_marks_ is not None or (core_ is not None
                                              and isinstance(core_.jobs, latency_module.DelayedJobs)):
                # The latency test's records (plan 2026-11-11 2, 4.5): what each channel delivered and when, what a
                # control tick used first, what was cut at the end -- never read back by the run
                try:
                    li_ = state.setdefault("latency_injection", {})
                    if latency_slam_queue_ is not None:
                        li_["slam"] = {"spec": args.latency_slam, "truncated": latency_slam_queue_.truncate(),
                                       "records": latency_slam_queue_.records}
                    if latency_layer_ is not None and obstacle is not None and obstacle["layer"].worker is not None:
                        li_["layer"] = {"spec": args.latency_layer,
                                        "pending_at_end": obstacle["layer"].worker.pending_info()}
                    if latency_marks_ is not None:
                        li_["use"] = {c: {str(k): v for k, v in d.items()} for c, d in latency_marks_.result().items()}
                        since_, last_ = latency_box_.get("stand_since"), latency_box_.get("last_stamp")
                        ctrl_last_ = latency_box_.get("stand_ctrl_last") if since_ is not None else None
                        li_["final_stand"] = {"last_step_s": last_, "since_s": since_,
                                              "length_s": (last_ - since_) if since_ is not None else 0.0,
                                              "control_ticks": latency_box_.get("stand_ctrl_n", 0) if since_ is not None else 0,
                                              "control_gap_max_s": latency_box_.get("stand_ctrl_gap_max", 0.0),
                                              "control_tail_s": (last_ - ctrl_last_) if ctrl_last_ is not None else None}
                    if core_ is not None and isinstance(core_.jobs, latency_module.DelayedJobs):
                        li_["plan"] = {"delay_ms": float(args.latency_plan_ms),
                                       "records": core_.jobs.records + core_.jobs.held_at_end()}
                except Exception as exc_:  # noqa: BLE001 -- never replaces the run's own end
                    state["latency_injection_error"] = repr(exc_)
            if locals().get("core") is not None and core.jobs is not None:
                try:
                    core.jobs.close()  # real-time plan D8: the planning worker ends with the run
                    state["async_plan_worker"]["restarts"] = core.jobs.restarts
                except Exception as exc_:  # noqa: BLE001 -- never replaces the run's own end
                    state["async_plan_worker_close_error"] = repr(exc_)
            if locals().get("far_live") is not None:
                # the far worker ends with the run, however it ends (idempotent; a second close returns nothing)
                late_ = far_live.close()
                if late_:
                    state.setdefault("far_late_calls", []).extend(late_)
            if live is not None:
                try:
                    live.close()  # M-c: close frames to every client, the port file says ended (or stop_failed)
                except Exception as exc_:  # noqa: BLE001 -- never replaces the run's own end
                    state["live_close_error"] = repr(exc_)
                if live.trace is not None:  # D12a: the rows kept, the steps dropped, or why the write failed
                    state["tick_trace"] = live.trace_saved
            if capture_dumper[0] is not None:
                # G2-1a: the capture writer ends with the run, after the live session's own close (which shares one
                # budget with its settles), within its own deadline; what it has not written is marked (its record
                # goes to result.json, written after this)
                try:
                    capture_dumper[0].close(30.0)
                except Exception as exc_:  # noqa: BLE001 -- never replaces the run's own end
                    state["capture_dump_close_error"] = repr(exc_)
                state["capture_dump"] = capture_dumper[0].record()
            # M-a3: the lifecycle ends with the run, once every clean-up has run -- done only when the run
            # succeeded and nothing is propagating, failed otherwise; the loop's own time (no new clock read: the
            # replay compares every port call).
            core.commands.finish("done" if state.get("success") is True and sys.exc_info()[1] is None else "failed",
                                 book_clock["t"])
            if mission_schedule is not None:
                state["mission_commands"] = {"log": core.commands.log, "pauses": core.commands.pauses,
                                             "status": core.commands.status, "generation": core.commands.mission_gen}
            if safety_file is not None:
                # The last line carries the lifecycle's end (done, failed, cancelled); never in place of the run's
                # own end, nor in the way of the record's close below.
                try:
                    safety_file.write(json.dumps(core.safety_state(book_clock["t"])) + "\n")
                except Exception as exc_:  # noqa: BLE001
                    state["mission_safety_error"] = repr(exc_)
                try:
                    safety_file.close()  # a failed flush is recorded, never raised over the run's own end
                except Exception as exc_:  # noqa: BLE001
                    state.setdefault("mission_safety_error", repr(exc_))
            if early_ports:  # format 2: closed last, so the summaries above read the services inside the exit tick
                try:
                    locals_ = locals()
                    projection_ = final_projection(
                        {n_: locals_[n_] for n_ in PROJECTION_CONTAINERS if n_ in locals_}, ms, args.output)
                except Exception as exc_:  # noqa: BLE001 -- never replaces the run's own end; the replay sees it
                    projection_ = {"projection_error": repr(exc_)}
                close_boundary_record(state, sys.exc_info()[1], final_state=projection_)


def recorded_arguments(args: argparse.Namespace) -> dict:
    """The run's arguments as result.json records them -- each one the near-field contract compares (an argument
    added later is left out at the value every earlier record ran with)."""
    return {
        k: (
            asdict(v)
            if k in {"pallet_geometry_loaded", "drive_geometry"}
            else {f: list(getattr(v, f)) for f in ("odom", "e_still", "e_slam", "e_window", "e_release")}
            if k == "pose_check_bounds" and v is not None
            else list(v)
            if k == "correction_inject" and v is not None
            else str(v)
            if isinstance(v, Path)
            else v
        )
        for k, v in vars(args).items()
        if (k != "extra_views" or v)
        # M-a3 (plan E9): not recorded at its default, so a run without commands records what it always did
        and (k != "mission_commands" or v is not None) and k not in ("mission_schedule", "mission_stop_kinds")
        # SLAM localization plan L7: not recorded unset, so a mapping run records what it always did
        and (k not in ("slam_map_bundle", "expected_map_id", "slam_map_scene_change") or v is not None)
        # P1c (plan 2026-10-23): not recorded off, so a run without the keepout records what it always did
        and (k != "lidar_keepout_m" or v != 0.0)
        # line2 robustness plan (2026-11-04): not recorded at their defaults, so a run without them records what it did
        and (k != "docking_degenerate_continue" or v != "off") and (k != "inject_round1_degenerate" or v)
        and (k != "destination_prior_error_along_m" or v != 0.0)
        # plan 2026-11-17-model-symmetry-check: not recorded off, so a run without it records what it always did
        and (k != "steering_probe_dump" or v)
        # plan 2026-11-16-aisle-short-cusp-arc: not recorded absent, so a run without it records what it always did
        and (k != "short_cusp_arc" or v is not None)
        # F2 tyre contact (user decision 2026-11-18): not recorded off, so a run without it records what it always did
        and (k != "tyre_contact" or v != "off")
        # plan 2026-11-17-goal-band-and-cusp-retry: not recorded off, so a run without them records what it always did
        and (k not in ("goal_creep_band", "cusp_replan_retry") or v != "off")
        # plan 2026-11-16-reloc-observe-move: not recorded off, so a run without it records what it always did
        and (k != "reloc_observe_move" or v != 0.0)
        # gyro-heading plan G2 (A): not recorded at their defaults, so a steering run records what it always did
        and (k != "odometry_heading" or v != "steering") and (k not in ("gyro_model", "gyro_fault_at") or v is not None)
        # deterministic-run plan D1/D1b: what a deterministic run replaced is kept in its deterministic block, not
        # among the arguments (an off run would otherwise record a field no earlier record has -- Codex PR 1 review)
        and k != "deterministic_overrides"
        # preflight plan (2026-10-27): a run never records it (it ends at its check), and the near-field contract
        # compares every recorded argument with the measurement runs'
        and k != "check_args"
        # scene requirements plan: the verdict goes into its own block; the three options only when given (an override
        # run's arguments rebuild it), the near-field contract treats them as run-specific
        and k != "scene_requirements_report"
        # pallet-mass plan (2026-11-01): the resolved mass goes into its own block (pallet_mass), not the arguments
        # (Codex pallet-mass review 2 P2-1: as an argument it broke the near-field contract of every earlier record)
        and k != "pallet_mass_record"
        # lift-height plan (2026-12-03) 3.2: a raised job's frozen lift plan goes into its own block (lift_surfaces)
        and k not in ("lift_plan", "lift_plan_record")
        # steering left-asymmetry plan A10: only when given, so every other run records what it always did
        and (k != "probe_geometry_urdf" or v is not None)
        and (k not in ("scene_requirements", "requirements_profile", "scene_requirements_override") or v is not None)
        # video plan (2026-10-28): the frame log only when asked, so a run without it records what it always did
        and (k != "frame_log" or v)
        # path display plan (2026-11-14): stage records nothing, as every record before the fix (the display prims);
        # overlay, off and both are recorded, so a near-field or D8b comparison with an older record refuses them
        and (k != "path_display" or path_overlay.recorded_value(v) is not None)
        # path display follow-up 1: the overlay's pixel lag only when set (display only, never a sensor input)
        and (k != "path_display_pixel_lag_s" or v != 0.0)
        # B-P2b: the start relocalization only when on, so a run from the scene's start records what it always did
        and (k not in ("start_pose", "start_relocalize", "reloc_dir", "reloc_unattended", "reloc_operator_timeout_s",
                       "start_known")
             or v not in (None, False))
        # the vehicle-side F1 block (plan 2026-11-08 2.5): with the relocalization, the value applied, always
        and (k != "operator_placed_auto" or args.start_relocalize)
        # the unconfirmed position check (plan 2026-11-02-unconfirmed-runner 3.1): only when on
        and (k not in ("pose_check", "pose_check_bounds") or args.pose_check != "off")
        # plan 2026-11-06 1.2: the injection only when given
        and (k != "reloc_inject" or v is not None) and (k != "pose_check_contacts" or v)
        and (k != "pose_shadow_audit" or v) and (k != "correction_inject" or v is not None)
        and (k != "pose_diag_capture" or v)
        # A2b-2: the test-only raised-job injection only when given, so every other run records what it always did
        and (k != "raised_inject" or v is not None)
        and (
            k not in {"quarter_eye", "quarter_target", "quarter_focal"}
            or (v is not None and (k != "quarter_focal" or v != 2.5))
        )
    }


def return_start_backoff_m_of(args) -> float:
    """docs/plans/2026-10-27-return-start-withdraw-extension.md R1: the backoff cap the planners get, 0 when off (and in a
    record from before the option)."""
    from forklift_core.planning.pallet_mission import RETURN_START_BACKOFF_CAP_M

    return RETURN_START_BACKOFF_CAP_M if getattr(args, "return_start_backoff", "off") in ("on", "boxed") else 0.0


def return_start_backoff_kw(args) -> dict:
    """The mission planners' keyword for the return-start backoff: none when off, so their calls are as before."""
    m = return_start_backoff_m_of(args)
    if m <= 0.0:
        return {}
    # F2'' (docs/plans/2026-11-02-return-start-backoff-boxed.md D1): the key only when boxed, so on is as before
    boxed = getattr(args, "return_start_backoff", "off") == "boxed"
    return {"return_start_backoff_m": m, **({"return_start_backoff_boxed": True} if boxed else {})}


def validate_before_isaac(args: argparse.Namespace) -> dict:
    """The checks a run makes before Isaac starts (the settings, the chassis files and the curvature they allow), shared
    by the run and its preflight (--check-args) so that the two never judge apart; the settings."""
    import yaml

    settings = yaml.safe_load(args.settings.read_text())
    try:
        settings = apply_tyre_contact(settings, getattr(args, "tyre_contact", "off"))
    except ValueError as exc:
        require(False, f"--settings: {exc}")
    from pallet_mass import resolve_pallet_mass

    # plan 2026-11-01-pallet-mass: a table by shape is read for this run's pallet (its geometry's version), and every
    # reader after this sees the number
    try:
        settings, args.pallet_mass_record = resolve_pallet_mass(settings, args.pallet_geometry_loaded.geometry_version)
    except ValueError as exc:
        require(False, f"--settings: {exc}")
    import contact_materials

    # contact materials step B: a partial or inconsistent fork friction set never reaches Isaac
    try:
        contact_materials.fork_override(settings)
    except ValueError as exc:
        require(False, f"--settings: {exc}")
    require(
        settings["physics_hz"] == 120 or (args.steering_probe and settings["physics_hz"] in (120, 240)),
        "This adapter requires 120Hz physics (240 Hz only for a --steering-probe convergence check)",
    )
    require(
        all(
            isinstance(v, (int, float)) and math.isfinite(v) and v > 0
            for v in settings.values()
        ),
        "Settings must be positive finite values",
    )
    require(
        args.steering_probe or not any(k in settings for k in DIAGNOSTIC_PROBE_SETTINGS),
        f"{', '.join(k for k in DIAGNOSTIC_PROBE_SETTINGS if k in settings)}: diagnostic settings, --steering-probe only",
    )
    if any(k in settings for k in PROBE_ARM_SETTINGS) or args.probe_geometry_urdf is not None:
        # The steering left-asymmetry plan's probe arms (section 4.2): --steering-probe only, each well formed.
        require(args.steering_probe, "probe arm settings and --probe-geometry-urdf: --steering-probe only")
        from steering_probe_arms import arm_problems

        problems_ = arm_problems(settings)
        require(not problems_, f"probe arm settings: {'; '.join(problems_)}")
    from chassis_contract import require_curvature_within_model
    from insertion_geometry import read_carriage_limit_m, read_drive_geometry_m

    args.drive_geometry = read_drive_geometry_m(
        args.forklift_urdf if args.probe_geometry_urdf is None else args.probe_geometry_urdf,
        settings["max_wheel_rate_rad_s"]
    )
    args.carriage_limit_m = read_carriage_limit_m(args.forklift_urdf)
    require_curvature_within_model(settings, args.drive_geometry)
    half_play_ = float(getattr(args, "steer_half_play_rad", 0.0) or 0.0)
    args.curvature_play = None
    if half_play_ != 0.0 or not math.isfinite(half_play_):
        # plan 2026-12-10-sim-real-defects 3.4 (lead 2026-12-10): saturated, a played wheel drives the limit minus half
        # the play (26811: 0.24-0.27 against the tracker's 0.36), so both curvatures keep their shares of that reach
        from forklift_core.control.steering_play import play_curvature_scale

        g_ = args.drive_geometry
        # the loaded rule's curvature was measured without the play's loss (Codex curvature review 1 P2)
        require(getattr(args, "loaded_curvature_rule", None) is None,
                "--steer-half-play-rad: not with --loaded-curvature-rule (its curvature was measured without the play)")
        try:
            scale_ = play_curvature_scale(g_.wheelbase_m, g_.track_m, g_.max_steering_rad, half_play_)
        except ValueError as exc:
            require(False, f"--steer-half-play-rad: {exc}")
        settings = {**settings, "planner_curvature_inv_m": settings["planner_curvature_inv_m"] * scale_,
                    "tracker_curvature_inv_m": settings["tracker_curvature_inv_m"] * scale_}
        args.curvature_play = {"half_play_rad": half_play_, "scale": scale_,
                               "planner_inv_m": settings["planner_curvature_inv_m"],
                               "tracker_inv_m": settings["tracker_curvature_inv_m"]}
    if getattr(args, "loaded_curvature_rule", None) is not None:
        # the loaded curvature rule: refused before Isaac when the tracker or the model cannot command it
        from chassis_contract import kinematic_curvature_limit_inv_m
        from loaded_curvature_rule import load_rule, planned_curvature

        try:
            planned_curvature(load_rule(args.loaded_curvature_rule), float(settings["tracker_curvature_inv_m"]),
                              kinematic_curvature_limit_inv_m(args.drive_geometry))
        except ValueError as exc:
            require(False, f"--settings: {exc}")
    if args.odometry_wheel_radius_m is not None:
        # A typo guard: a rolling-radius calibration moves the radius by well under 10 %.
        geometric_ = args.drive_geometry.wheel_radius_m
        require(0.9 * geometric_ <= args.odometry_wheel_radius_m <= 1.1 * geometric_,
                f"--odometry-wheel-radius-m {args.odometry_wheel_radius_m} is not within 10 % of the geometric "
                f"radius {geometric_}")
    if getattr(args, "scene_file", None) is not None and not getattr(args, "session", False):
        # docs/plans/2026-12-03-lift-height-surfaces.md 3.2, 7: a raised job's lift plan, frozen before Isaac from the
        # scene's supports, with stage 1's refusals; a floor job freezes nothing and keeps every path as it was
        import raised_job
        from scene_file import load_scene

        try:
            plan_, record_ = raised_job.freeze(
                args, settings, load_scene(args.scene_file),
                site_loads=Path(__file__).resolve().parents[2] / "config" / "site_load_defaults.yaml",
                load_mass=loaded_lift_mass_kg)
        except raised_job.RaisedJobRefused as refused_:
            require(False, str(refused_))
        if plan_ is not None:
            args.lift_plan, args.lift_plan_record = plan_, record_
            # stage B2b (Codex plan review 1 P2): a raised job's 2 mm sweep is of the first insert path only
            require(getattr(args, "insert_depth_check", "off") != "redrive",
                    "--insert-depth-check redrive does not go with a raised job")
    if getattr(args, "raised_inject", None) is not None:
        import raised_job

        why_ = raised_job.inject_refusal(args.raised_inject, raised=getattr(args, "lift_plan", None) is not None,
                                         perception=bool(args.use_perception))
        require(why_ is None, why_ or "")
    args.scene_requirements_report = scene_requirements_report(args)
    return settings


def scene_requirements_report(args: argparse.Namespace) -> dict:
    """docs/plans/2026-10-27-scene-requirements.md: this run against config/scene_requirements.yaml -- the scene's
    entry (by the scene file's name and match), the profile it names, the warnings of that profile's recommends. A
    mismatch refuses the run unless --scene-requirements-override gives a reason; the report goes into the result."""
    import scene_requirements as sr

    path = Path(args.scene_requirements) if args.scene_requirements is not None else sr.DEFAULT_PATH
    data = sr.load(path)
    record = json.loads(Path(args.scene_file).read_text()) if args.scene_file is not None else None
    final = {"live_factor": args.live_factor if args.live else None, "encoder_model": args.encoder_model,
             "slam": "localization" if getattr(args, "slam_map_bundle", None) is not None else "mapping"}
    report = sr.check(vars(args), data, record, args.requirements_profile, final)
    reason = (args.scene_requirements_override or "").strip() or None
    report.update(file=str(path), file_sha256=sr.file_sha256(path), override=reason,
                  scene_file_sha256=sr.file_sha256(args.scene_file) if args.scene_file is not None else None)
    for w in report["warnings"]:
        print(f"scene-requirements: warning: profile {w['profile']} recommends {w['recommends']} = {w['want']!r}; "
              f"this run has {w['have']!r}", file=sys.stderr)
    lines = [sr.describe(m) for m in report["mismatches"]]
    if lines and reason:
        print(f"scene-requirements: overridden ({reason}): " + "; ".join(lines), file=sys.stderr)
    require(not lines or reason is not None,
            f"scene requirements: {'; '.join(lines)} -- meet one, or give --scene-requirements-override REASON")
    return report


def check_args_only(args: argparse.Namespace) -> int:
    """--check-args: the run's own checks before Isaac, nothing written; 0 and ARGS_OK, else 2 and why on stderr."""
    problems = []
    output = Path(args.output).resolve()
    if output.exists():
        problems.append(f"the output {output} exists (a run refuses it)")
    # a misspelt option of ours passes parse_known_args() as a Kit argument; Kit's own are --/path=value settings
    stray = [a for a in args.kit_arguments if a.startswith("--") and not a.startswith("--/")]
    if stray:
        problems.append(f"not options of this runner (and not Kit --/settings): {' '.join(stray)}")
    try:
        validate_before_isaac(args)
    except Exception as exc:  # noqa: BLE001 -- reported, as the run would end on it
        problems.append(f"{type(exc).__name__}: {exc}")
    for problem in problems:
        print(f"check-args: {problem}", file=sys.stderr)
    if problems:
        return 2
    print("ARGS_OK")
    return 0


# Real-time plan 5.21 G5-0: start-up milestones on the monotonic clock (the tick trace's and the live log's), kept only
# with the long-call record on (FORKLIFT_LIVE_LONG_CALLS_MS, read when the run starts, as that record reads it). They
# go to the run's result (state["lifecycle"], so a start that fails before the live log keeps them) and to the live
# log at its start. Render products' first complete and first valid frames are not timed here: polling them adds the
# GPU syncs the start-up stalls may come from (plan 5.21: those belong to the separate discriminating runs).
LIFECYCLE: list = []


def lifecycle_on() -> bool:
    # the start marks alone (FORKLIFT_LIVE_LIFECYCLE=1, plan 5.24: a cheap list of a few monotonic reads) or with the
    # long-call record (5.22)
    return bool(os.environ.get("FORKLIFT_LIVE_LONG_CALLS_MS") or os.environ.get("FORKLIFT_LIVE_LIFECYCLE"))


def lifecycle_mark(name: str, **fields) -> None:
    if lifecycle_on():
        LIFECYCLE.append({"mark": name, "mono": time.monotonic(), **fields})


def scan_switches_record() -> dict:
    """The G3 scan-step switches as this process applied them (real-time plan 5.26-5.27; the console launcher turns
    them on by default since 2026-11-10): the two environment switches as the modules read them at import, whether the
    shadow memory's array path is enabled (away from ``reference``; a call can still take the original path at its own
    gates), the LiDAR cast mode, and the
    NumPy and numba versions. Requested values are the launcher's (env.sh, its SCAN_SWITCHES line)."""
    import importlib.metadata as md

    import planar_lidar as lidar_mode_

    from forklift_core import kernels
    from forklift_core.control import shadow_memory
    from forklift_core.perception import obstacle_grid

    def version(name):
        try:
            return md.version(name)
        except md.PackageNotFoundError:
            return None

    mode = kernels.mode()
    return {"grid_clear_kernel": bool(obstacle_grid.CLEAR_KERNEL), "shadow_kernel": bool(shadow_memory.SHADOW_KERNEL),
            "shadow_arrays_enabled": bool(shadow_memory.SHADOW_KERNEL) and mode != "reference", "kernels_mode": mode,
            "lidar_cast": lidar_mode_.CAST_MODE, "numpy": version("numpy"), "numba": version("numba")}


def main() -> None:
    LIFECYCLE.clear()
    lifecycle_mark("runner_main")
    args = arguments()
    if args.check_args:
        sys.exit(check_args_only(args))
    determinism.configure(getattr(args, "deterministic", False))
    if args.lidar_cast != "loop":  # G3-1d: set once, before any cast (the default leaves the module untouched)
        import planar_lidar as lidar_mode_

        lidar_mode_.CAST_MODE = args.lidar_cast
    args.output = args.output.resolve()
    args.output.mkdir(parents=True, exist_ok=False)
    # A hang leaves no trace of where it stopped (2026-10-26: dv3_trailer_det2 in world.render() for 45 min, lfsolo
    # 11119 silent for 34 min while carrying P-3). The stall watchdogs (tools/isaac_bundle.py, tools/stall_watch.py)
    # send SIGUSR1 before they end a run: every thread's Python stack goes to <output>.stall_stack.txt, beside the
    # output so that the replay gate's view of the output directory does not change.
    import faulthandler
    import signal as signal_

    faulthandler.register(signal_.SIGUSR1, file=args.output.with_name(args.output.name + ".stall_stack.txt").open("w"),
                          all_threads=True)
    # and py-spy --native from the watchdog, which Yama (ptrace_scope 1) refuses without this: the watchdog's py-spy is
    # not this process's ancestor. Any process of this user may attach from here on; other users still may not.
    import ctypes

    ctypes.CDLL(None).prctl(0x59616D61, ctypes.c_ulong(2 ** 64 - 1), 0, 0, 0)  # PR_SET_PTRACER, PR_SET_PTRACER_ANY
    settings = validate_before_isaac(args)
    state = {
        "success": False,
        # Overwritten once the scene build starts; a result still at "startup"
        # is an environment failure under the G2 rerun rule.
        "phase": "startup",
        "seed": args.seed,
        # The pose the controller drives on (plan v10 audit table): the SLAM
        # estimate when --slam-feedback is given, else the simulator's pose.
        # Ground truth is still used for the evaluator and safety stops only.
        "feedback": "slam_estimate" if args.slam_feedback is not None else "simulator_ground_truth",
        "physical_wheel_drive": True,
        "pallet_fixed_attachment": False,
        "pose_teleportation_after_reset": False,
        "settings_synthetic": settings,
        "pallet_mass": args.pallet_mass_record,
        # lift-height plan 3.2: a raised job's frozen plan and its sources (a floor job's result has no such key)
        **({"lift_surfaces": args.lift_plan_record} if getattr(args, "lift_plan", None) is not None else {}),
        # A2b-2: a test-only injection's name and what of it fired, so its result never reads as a normal one
        **({"raised_inject": {"name": args.raised_inject, "fired": []}}
           if getattr(args, "raised_inject", None) is not None else {}),
        "scene_requirements": args.scene_requirements_report,
        "script_sha256": hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        "pallet_urdf_sha256": hashlib.sha256(args.pallet_urdf.read_bytes()).hexdigest(),
        "forklift_urdf_sha256": hashlib.sha256(
            args.forklift_urdf.read_bytes()
        ).hexdigest(),
        "chassis_model": {
            "forklift_urdf": str(args.forklift_urdf),
            "drive_geometry": asdict(args.drive_geometry),
            "carriage_limit_m": args.carriage_limit_m,
            "axle_to_fork_tip_m": args.axle_to_fork_tip_m,
        },
        "python": sys.version,
        **({"deterministic": {"enabled": True, "broken": [], "overrides": dict(args.deterministic_overrides),
                              "diagnostics": {}}} if args.deterministic else {}),
        "arguments": recorded_arguments(args),
    }
    if lifecycle_on():
        state["lifecycle"] = LIFECYCLE  # 5.21 G5-0: the same list, so a start that fails early still keeps its marks
    scene_root = Path(args.base_scene).resolve().parent
    state["scene_sha256"] = {
        str(path.relative_to(scene_root)): hashlib.sha256(path.read_bytes()).hexdigest()
        for path in sorted(scene_root.rglob("*"))
        if path.is_file() and path.suffix in {".usd", ".usda", ".usdc"}
    }
    if args.use_perception:
        # PalletPrior is a dataclass, not a JSON-native argparse value.
        state["arguments"]["pallet_prior_loaded"] = asdict(args.pallet_prior_loaded)
    started = time.monotonic()
    app = None
    failure_exc = None  # what left run(), for the boundary record's ending
    try:
        from isaacsim import SimulationApp

        # Nothing here plays sound. With the default backend, a job whose user has no PulseAudio server keeps an
        # Omniverse audio thread busy retrying (seen on ws1 by another job); the null backend never connects.
        # FORKLIFT_ISAAC_AUDIO=on keeps Kit's default.
        audio_args = [] if os.environ.get("FORKLIFT_ISAAC_AUDIO") == "on" else [
            "--/audio/deviceBackend=null", "--/app/audio/enabled=false"]
        state["isaac_audio_args"] = audio_args
        app = SimulationApp(
            {
                "headless": True,
                "width": 1280,
                "height": 720,
                "renderer": "RaytracedLighting",
                "multi_gpu": False,
                "extra_args": audio_args,
            }
        )
        run(app, args, settings, state)
    except BaseException as exc:
        failure_exc = exc
        ended_ = operator_ended(state, exc)  # decided before any diagnostic I/O (Codex B-P2c impl round 2 P2)
        # Plain path: the traceback names this source's own lines, never a recorded output (M-a1 replay).
        try:
            (Path(str(args.output)) / "failure.txt").write_text(traceback.format_exc())
        except OSError as write_exc:  # a diagnostic only: it never decides how the run ends
            state["failure_txt_error"] = f"{type(write_exc).__name__}: {write_exc}"
        if ended_:
            # B-P2c: the operator ended the session before the start was known -- the session's end (exit 0, no
            # restart), whatever ended the runner after it (Codex B-P2c design P2)
            state["success"], state["live_exit_code"] = True, 0
            state["ended_before_localization"] = {"by": "operator", "then": f"{type(exc).__name__}: {exc}"}
        else:
            state["success"] = False
            reason_ = str(exc)
            if (getattr(args, "lift_plan", None) is not None and state.get("phase") != "startup"
                    and not reason_.startswith(("recovery_required:", "surface"))):
                # Lift-height plan 2.5: every failure of a raised job passes its end boundary -- the cause kept, no
                # recover_lower; a batch run steps no physics after it, so the forks stay where its tick left them.
                state.setdefault("raised_end", {"cause": reason_, "boundary": "runner"})
                reason_ = f"recovery_required:{reason_}"
            if isinstance(state.get("raised_inject"), dict) and isinstance(state.get("raised_end"), dict):
                # A2b-2: an injected end names its injection (drive() already did when it ended there)
                state["raised_end"].setdefault("inject", state["raised_inject"]["name"])
            state["failure_reason"] = reason_
            traceback.print_exc()
    finally:
        if _EARLY["console"] is not None and not _EARLY["adopted"]:
            # B-P2c: the early console's server and port file, when the live runtime never took them over; a close
            # that fails is recorded and never skips the record's end and the exit code below (Codex impl review P2)
            try:
                state["reloc_console"]["closed"] = _EARLY["console"].close("ended")
            except Exception as close_exc:  # noqa: BLE001
                state["reloc_console"]["closed"] = f"{type(close_exc).__name__}: {close_exc}"
        # Failures before the mission loop's own finally (initial planning, the bootstrap): the record's ending
        # is that exception (Codex R3/R4 review P2).
        close_boundary_record(state, failure_exc)
        state["wall_time_s"] = time.monotonic() - started
        if "state.tyre_contact_rows" in (state.get("spool_registered") or ()):
            state.pop("tyre_contact_rows", None)  # plan D8: a live run's rows are in spool/state.tyre_contact_rows
        elif state.get("tyre_contact_rows") is not None:
            # (t, then per tyre FL FR RL RR: impulse x y z, contact count, mean contact x y)
            np.save(args.output / "tyre_contacts.npy", np.asarray(state.pop("tyre_contact_rows"), dtype=float))
        if app is not None and "render_mode" in state:
            import carb

            state["render_mode"]["at_end"] = carb.settings.get_settings().get(
                "/rtx/rendermode"
            )
        if "deterministic" in state:  # plan D0: why it stopped being deterministic, and the diagnostics
            state["deterministic"]["broken"] = determinism.broken()
            state["deterministic"]["diagnostics"]["frame_sync"] = frame_sync.summary()
        if args.lidar_cast != "loop":  # G3-1d: the mode, and the oracle's counts when compared
            import planar_lidar as lidar_mode_

            state["lidar_cast"] = lidar_mode_.oracle_record()
        state["scan_switches"] = scan_switches_record()  # G3 promotion: what this run applied (plan 5.26-5.27)
        # path display follow-up: the overlay's failures and clock mismatches, beside the result (never in the state,
        # which a boundary replay compares)
        path_overlay.close_event_log()
        try:  # guarded: a failed write never costs the result
            (args.output / "path_display.json").write_text(json.dumps(path_overlay.stats(), indent=2) + "\n")
        except Exception as exc_:
            print(f"PATH_OVERLAY_WARN path_display.json not written: {exc_}", file=sys.stderr)
        (args.output / "result.json").write_text(record_json(state, indent=2) + "\n")
        from forklift_core import perf as perf_

        perf_._dual_report()  # real-time plan V2: the dual run's final counts (a no-op otherwise)
        perf_.stream_report()  # real-time plan 5.27: the streamed receivers' call counts (a no-op otherwise)
        print(
            "MISSION_RESULT",
            record_json(
                {k: v for k, v in state.items() if k not in ["samples", "paths"]}
            ),
            flush=True,
        )
        # The exit code as a file too, before app.close(): Isaac ends the process with 0 there whatever the run did
        # (ws1 2026-10-18), so a supervisor reads this (persistent console plan D9).
        (args.output / "exit_code").write_text(json.dumps({
            "code": state.get("live_exit_code", 0) if state["success"] else 1,
            "reason": None if state["success"] else state.get("failure_reason")}))
        if app is not None:
            app.close()
    # A live session's own end code (0 ended, 3 a new scene) only when the run ended cleanly: a failure in its closing
    # is a failure for the supervisor too (Codex stage 4a P2).
    raise SystemExit(state.get("live_exit_code", 0) if state["success"] else 1)


if __name__ == "__main__":
    main()
