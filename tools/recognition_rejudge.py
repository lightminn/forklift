#!/usr/bin/env python3
"""Re-judge the recognition on D435i captures of the bundled toy pallet, with the frozen code (P8a,
docs/plans/2026-12-03-real-full-pipeline.md 3.12). Nothing in the recognition is changed here.

Two frozen validation scripts do the per-frame work and stay where they are:

- far: ``docs/validation/2026-11-18-real-d435i-offline-recognition/real_offline.py`` (proposer -> ``instance_fit`` ->
  target selection), one row per frame and arm;
- near: ``docs/validation/2026-11-07-e4-toy-pallet-diagnosis/e4_diagnose.py`` (the near pocket detector), run here
  on E4's nominal cell only (level stand mount, full frame, provisional prior, derived inliers).

This tool runs them on a capture folder (``run`` / ``run-near``) and reads their results into the headline tables
(``score``), keeping each count's original definition so the 2026-11-18 numbers reproduce:

- far ``matching``: frames whose pallet proposal became a candidate consistent with the reference -- the pocket
  midpoint within 6 cm of the front along x and across, yaw within 15 deg. The reference is the same capture's median
  front (no pose truth: the 2026-10-16 captures) unless the capture gives a tape truth (``setup.truth``: the pallet
  front centre in base_link, ``x_m``, ``y_m``, ``yaw_deg``) and a mount: then the truth replaces the median front
  everywhere the script uses it -- carried into the arm's own (levelled) frame, it is the reference of ``err``, of the
  pallet's ROI pixels and of the target-selection instruction -- and the yaw is judged against the taped yaw.
  ``reference`` names which one a row used;
- near ``valid``: frames the detector called valid (``valid_right`` is the consistent part: with a truth, against
  the taped front and yaw);
- walls: raw candidates and ``fitted`` false pallets (a wall raises candidates -- 1 m: 60/60, all ``unfit``).

Both scripts read ``setup.roi`` (the pallet's pixels, left out of the floor fit). A capture without one gets it
from the taped face projected into the image (+-3 cm; ``roi_source: truth_projection``); a negative gets a 1-pixel
stand-in (``negative_none``: the floor fit then takes every floor-band point); a pallet capture with neither ROI nor
truth is skipped. The scripts run on a staged copy (links to the frames, the completed ``capture.json``); the raw
folder is never written.

A body-mounted capture states its mount in ``capture.json`` ``setup.mount`` (``xyz_m``, ``rpy_rad``: base_link from the
camera body, x forward / y left / z up, roll-pitch-yaw about fixed x, y, z; the ``camera-mount`` calibration); without
it the level stand of the note (``lens height <h> m``, ``level``) is used as before.

Limits of the truth reference on a tilted mount (left as they are; the frozen scripts are not patched): the far
score compares the candidate's yaw, read in the arm's levelled frame, with the yaw as taped in base_link, which
differ by a term second-order in the tilt; and the frozen target-selection instruction centres its zone ``depth/2``
along +x whatever the yaw (about 26 mm across at 10 deg) -- small against the 0.5 m zone radius, but it can move a
candidate right at the zone's edge in or out. The per-frame ``consistent`` and
``err.yaw_deg`` fields left in the raw JSON are the frozen script's own (0 deg based); the score's columns are the
truth-based ones.

  python tools/recognition_rejudge.py run DATA --out far.json.xz [--arm geometric/level ...] [--only NAMES] [--jobs N]
  python tools/recognition_rejudge.py run-near DATA --out near.json [--only NAMES] [--jobs N]
  python tools/recognition_rejudge.py score far.json[.xz] [--near near.json] [--arm geometric/level]
      [--split-resolution] [--json OUT]
  python tools/recognition_rejudge.py dropout DATA [--measurements YAML] [--json OUT]

``dropout`` is the black pallet's depth loss (lead, 2026-12-03): on each pallet capture with a stated mount and tape
truth, the share of zero-depth pixels (Z16 0 = no depth) on the pallet's front face, projected from the truth, the
mount and the intrinsics and inset 1 cm on every side for the tape error, per frame (median and max) --
the deck band and the legs (the pallet's own surfaces: the black plastic) and, for reference only, the whole face
rectangle (it also holds the pockets' openings and whatever is behind them). The face size is the measured deck
outline, height and legs when the measurement file has them, else the labelled estimates. A face partly off the
image is not judged (``off_screen``). Nothing is judged; the table is read against distance, angle and resolution.
"""

from __future__ import annotations

import argparse
import collections
import importlib.util
import json
import lzma
import math
import multiprocessing
import sys
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[1]
FAR_SCRIPT = REPO / "docs/validation/2026-11-18-real-d435i-offline-recognition/real_offline.py"
NEAR_SCRIPT = REPO / "docs/validation/2026-11-07-e4-toy-pallet-diagnosis/e4_diagnose.py"
FACE = {"toy": "42", "toy30": "30"}  # capture name prefix -> the face looked at (cm)
DEFAULT_ARM = "geometric/level"  # the runtime-like arm: depth-only proposer, floor aligned
NEAR_CELL = {"set": "e4", "mount": "nominal", "crop": "full", "prior": "provisional", "inlier": "derived"}
FACE_M, YAW_DEG = 0.06, 15.0  # real_offline / E4's "consistent" box
OPTICAL_TO_BODY = np.array(((0.0, 0.0, 1.0), (-1.0, 0.0, 0.0), (0.0, -1.0, 0.0)))  # optical x right, y down, z fwd


def load(path: Path) -> dict:
    path = Path(path)
    raw = lzma.open(path).read() if path.suffix == ".xz" else path.read_bytes()
    return json.loads(raw)


def _group(name: str) -> str:
    return name.rsplit("_", 1)[0]  # drop the resolution suffix (_640 / _848)


def _yaw_err_deg(yaw_deg: float, truth_deg: float) -> float:
    d = abs((yaw_deg - truth_deg + 180.0) % 360.0 - 180.0)
    return min(d, 180.0 - d)  # a pallet face reads the same either way along its axis


def _consistent(cand: dict, truth: dict | None) -> bool:
    """With a truth run, ``err`` is already against the truth in the arm's frame; the yaw goes against the taped
    yaw. Without one, the script's own verdict (against the median front)."""
    if truth is None:
        return bool(cand.get("consistent"))
    e = cand["err"]
    return (abs(e["x_m"]) <= FACE_M and abs(e["y_m"]) <= FACE_M
            and _yaw_err_deg(cand["yaw_deg"], truth["yaw_deg"]) <= YAW_DEG)


def far_table(data: dict, arm: str = DEFAULT_ARM, split_resolution: bool = False) -> list[dict]:
    """One row per pallet capture group for ``arm``: both resolutions together (the 2026-11-18 definition) unless
    ``split_resolution`` (tuning and held-out sets apart)."""
    rows: dict = {}
    for cap in data["captures"]:
        face = FACE.get(cap["kind"])
        if face is None or arm not in cap["arms"]:
            continue
        g = cap["capture"] if split_resolution else _group(cap["capture"])
        row = rows.setdefault(g, {"group": g, "face": face, "distance_m": float(cap["distance_m"]), "frames": 0,
                                  "matching": 0, "candidates": 0, "selected": 0, "outcome": collections.Counter(),
                                  "geometry": collections.Counter(), "_refs": set()})
        truth = cap.get("truth")
        if truth is not None and cap["arms"][arm].get("reference_source") != "truth":
            row["_refs"].add("truth_not_applied")  # a result from before the truth run: scored on the median front
            truth = None
        else:
            row["_refs"].add("truth" if truth is not None else "median_front")
        for fr in cap["arms"][arm]["frames"]:
            row["frames"] += 1
            row["outcome"][fr["toy"]] += 1
            row["selected"] += int(bool(fr.get("decision", {}).get("toy")))
            cand = fr.get("toy_candidate")
            if cand is None:
                continue
            row["candidates"] += 1
            row["geometry"][cand.get("geometry", "-")] += 1
            row["matching"] += int(_consistent(cand, truth))
    out = []
    for row in sorted(rows.values(), key=lambda r: (r["face"], r["distance_m"], r["group"])):
        refs = row.pop("_refs")
        row["reference"] = refs.pop() if len(refs) == 1 else "mixed"
        row["outcome"], row["geometry"] = dict(row["outcome"]), dict(row["geometry"])
        out.append(row)
    return out


def wall_table(data: dict, split_resolution: bool = False) -> list[dict]:
    """Negatives: per wall group (or capture, with ``split_resolution``) and arm, frames, raw candidates and
    ``fitted`` (false pallets)."""
    rows: dict = {}
    for cap in data["captures"]:
        if cap["kind"] != "wall":
            continue
        for arm, body in cap["arms"].items():
            key = (cap["capture"] if split_resolution else _group(cap["capture"]), arm)
            row = rows.setdefault(key, {"group": key[0], "arm": arm, "distance_m": float(cap["distance_m"]),
                                        "frames": 0, "candidates": 0, "fitted": 0})
            for fr in body["frames"]:
                cands = fr.get("wall_candidates", [])
                row["frames"] += 1
                row["candidates"] += len(cands)
                row["fitted"] += sum(1 for c in cands if c.get("geometry") == "fitted")
    return [rows[k] for k in sorted(rows)]


def near_table(data: dict, cell: dict = NEAR_CELL) -> dict:
    """The near detector's valid count per capture on one E4 cell (with the reference it was judged against), the
    total and the totals per resolution."""
    rows = []
    for cap in data["captures"]:
        if cap["kind"] == "wall":
            continue
        ref = cap.get("reference_source") or ("truth_not_applied" if cap.get("truth") else "median_front")
        for r in cap["rows"]:
            if all(r.get(k) == v for k, v in cell.items()):
                steps = r["steps"]
                rows.append({"capture": cap["capture"], "width": cap.get("width"), "reference": ref,
                             "distance_m": float(cap["distance_m"]), "frames": r["frames"],
                             "valid": steps.get("valid_right", 0) + steps.get("valid_wrong", 0),
                             "valid_right": steps.get("valid_right", 0)})
    keys = ("valid", "valid_right", "frames")
    total = {k: sum(r[k] for r in rows) for k in keys}
    by_width = {str(w): {k: sum(r[k] for r in rows if r["width"] == w) for k in keys}
                for w in sorted({r["width"] for r in rows}, key=lambda w: (w is None, w or 0))}
    return {"cell": dict(cell), "rows": rows, "total": total, "by_width": by_width}


def _rotation_rpy(roll: float, pitch: float, yaw: float) -> np.ndarray:
    cr, sr, cp, sp, cy, sy = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(
        yaw)
    rz = np.array(((cy, -sy, 0.0), (sy, cy, 0.0), (0.0, 0.0, 1.0)))
    ry = np.array(((cp, 0.0, sp), (0.0, 1.0, 0.0), (-sp, 0.0, cp)))
    rx = np.array(((1.0, 0.0, 0.0), (0.0, cr, -sr), (0.0, sr, cr)))
    return rz @ ry @ rx


def _three(name: str, value) -> list[float]:
    if not isinstance(value, (list, tuple)) or len(value) != 3:
        raise ValueError(f"mount.{name}: expected three numbers, got {value!r}")
    out = [float(v) for v in value]
    if not all(math.isfinite(v) for v in out):
        raise ValueError(f"mount.{name}: not finite")
    return out


def scene_input(meta: dict, z16: np.ndarray):
    """(SceneInput, None) or (None, why) for one Z16 frame: the stated body mount when the capture has one, else the
    level stand of the 2026-10-16 captures (``tools/near_refit_compare.toy_input``)."""
    from tools import near_refit_compare as level_stand  # the unpatched original

    mount = meta["setup"].get("mount")
    if mount is None:
        return level_stand.toy_input(meta, z16)
    from forklift_core.geometry import RigidTransform  # noqa: PLC0415
    from forklift_core.perception.scene_dataset import SceneInput  # noqa: PLC0415
    from forklift_core.sensors.rgbd import PinholeIntrinsics  # noqa: PLC0415

    if not isinstance(mount, dict) or set(mount) != {"xyz_m", "rpy_rad"}:
        raise ValueError(f"mount: expected {{xyz_m, rpy_rad}}, got {mount!r}")
    xyz, rpy = _three("xyz_m", mount["xyz_m"]), _three("rpy_rad", mount["rpy_rad"])
    device = meta["device"]
    i = device["intrinsics"]
    if any(float(c) != 0.0 for c in i["coeffs"]) or device.get("post_processing"):
        return None, "not_rectified"
    depth = z16.astype(float) * float(device["depth_scale_m"])
    depth[z16 == 0] = np.nan
    h, w = z16.shape
    rotation = _rotation_rpy(*rpy) @ OPTICAL_TO_BODY
    base_from_optical = RigidTransform("camera_optical_frame", "base_link", rotation, np.array(xyz))
    k = PinholeIntrinsics(w, h, float(i["fx"]), float(i["fy"]), float(i["ppx"]), float(i["ppy"]),
                          "camera_optical_frame")
    return SceneInput(np.zeros((h, w, 3), np.uint8), depth, k, base_from_optical, 0, "device", "replay"), None


INSET_M = 0.01  # the tape pose's error: the face is shrunk this much on every side before counting


class OffScreen(ValueError):
    pass


def face_mask(meta: dict, *, width_m: float, z_lo_m: float, z_hi_m: float, inset_m: float = INSET_M,
              offset_m: float = 0.0, setback_m: float = 0.0, clip: bool = False) -> np.ndarray:
    """The pixels of a vertical face ``width_m`` wide from height ``z_lo_m`` to ``z_hi_m`` above the floor, centred
    ``offset_m`` along the face (+ left) and ``setback_m`` behind it from the capture's tape truth (front-face centre
    in base_link, yaw of the face), inset ``inset_m`` on every side (a negative inset grows it). A corner outside
    the image raises ``OffScreen`` unless ``clip``."""
    setup, device = meta["setup"], meta["device"]
    i, stream = device["intrinsics"], device["stream"]
    mount, truth = setup["mount"], setup["truth"]
    rotation = _rotation_rpy(*_three("rpy_rad", mount["rpy_rad"])) @ OPTICAL_TO_BODY  # base <- optical
    origin = np.array(_three("xyz_m", mount["xyz_m"]))
    yaw = math.radians(float(truth["yaw_deg"]))
    along = np.array((-math.sin(yaw), math.cos(yaw), 0.0))
    behind = np.array((math.cos(yaw), math.sin(yaw), 0.0))
    centre = np.array((float(truth["x_m"]), float(truth["y_m"]), 0.0)) + offset_m * along + setback_m * behind
    half = width_m / 2 - inset_m
    lo, hi = z_lo_m + inset_m, z_hi_m - inset_m
    if half <= 0 or hi <= lo:
        raise ValueError("the face is smaller than the inset")
    corners = [centre + s * half * along + np.array((0.0, 0.0, z)) for s, z in ((-1, lo), (1, lo), (1, hi), (-1, hi))]
    optical = [rotation.T @ (c - origin) for c in corners]
    if any(c[2] <= 0 for c in optical):
        raise ValueError("the face is not in front of the camera")
    uv = np.array([(i["fx"] * c[0] / c[2] + i["ppx"], i["fy"] * c[1] / c[2] + i["ppy"]) for c in optical])
    w, h = int(stream["width"]), int(stream["height"])
    if not clip and ((uv[:, 0] < 0).any() or (uv[:, 0] > w - 1).any() or (uv[:, 1] < 0).any()
                     or (uv[:, 1] > h - 1).any()):
        raise OffScreen("the face is not wholly inside the image")
    vv, uu = np.mgrid[0:h, 0:w]
    inside = np.ones((h, w), bool)
    sign = None
    for k in range(4):  # a convex quad: every edge's cross product has the same sign
        (u0, v0), (u1, v1) = uv[k], uv[(k + 1) % 4]
        cross = (u1 - u0) * (vv - v0) - (v1 - v0) * (uu - u0)
        if sign is None:
            sign = 1.0 if ((u1 - u0) * (uv[(k + 2) % 4][1] - v0) - (v1 - v0) * (uv[(k + 2) % 4][0] - u0)) > 0 else -1.0
        inside &= sign * cross >= 0
    return inside


def _zero_share(frames, mask) -> dict | None:
    n = int(np.count_nonzero(mask))
    if n == 0:
        return None  # nothing to judge
    shares = [float(np.count_nonzero(f[mask] == 0)) / n for f in frames]
    return {"median": round(float(np.median(shares)), 4), "max": round(max(shares), 4)}


def _legs_mask(meta: dict, spec: dict, face: str, height: float,
               deck: float) -> tuple[np.ndarray, str] | tuple[None, None]:
    """The three legs of the face (centre and +-spacing) below the deck, at the narrowest measured leg width, each
    pushed back by its measured setback (``leg_setback_m``: [centre, left end, right end], or [centre] alone; six
    on the 42 face are faces A then B, and face A's three are used -- as with three alone, the captures do not say
    which 42 face they saw).
    Returns the mask and how the setbacks were set: ``measured`` (every leg), ``derived`` (every leg given, but
    computed from fewer readings, e.g. one leg taken for all by symmetry: held like a partial one), ``partial`` (the
    centre's used for the ends) or ``approximate`` (none measured: the legs drawn on the deck's face plane, so near or
    turned captures can mix pocket or background pixels in)."""
    body = spec.get(f"face_{face}")
    if not body:
        return None, None
    spacing = body["leg_spacing_m"]["value"]
    widths = [body[k]["value"] for k in ("leg_width_top_m", "leg_width_bottom_m", "leg_width_mid_m")
              if body.get(k, {}).get("value") is not None]
    if spacing is None or not widths or min(widths) <= 2 * INSET_M or height - deck <= 2 * INSET_M:
        return None, None
    item = body.get("leg_setback_m") or {}
    back = item.get("value")
    if back is None:
        setbacks, how = (0.0, 0.0, 0.0), "approximate"
    elif len(back) in (3, 6):
        # offsets -spacing (right), 0, +spacing (left); a derived set is not every leg read (Codex derived r1 P2)
        setbacks = (back[2], back[0], back[1])
        how = "derived" if item.get("provenance") == "derived" else "measured"
    else:
        setbacks, how = (back[0], back[0], back[0]), "partial"
    masks = [face_mask(meta, width_m=min(widths), z_lo_m=0.0, z_hi_m=height - deck, offset_m=o, setback_m=b)
             for o, b in zip((-spacing, 0.0, spacing), setbacks, strict=True)]
    return masks[0] | masks[1] | masks[2], how


def dropout_table(data: Path, spec: dict) -> list[dict]:
    """One row per pallet capture (kind toy / toy30): the zero-depth share on the face and on its deck band."""
    from PIL import Image

    data = Path(data)
    outline = spec["deck_outline_m"]["value"]
    height, deck = spec["overall_height_m"]["value"], spec["deck_thickness_m"]["value"]
    rows = []
    for name in _captures(data, None):
        kind = name.split("_")[0]
        if kind not in FACE:
            continue
        meta = json.loads((data / name / "capture.json").read_text())
        row = {"capture": name, "face": FACE[kind], "distance_m": meta["setup"]["distance_m"],
               "width": meta["device"]["stream"]["width"]}
        if meta["setup"].get("mount") is None:
            rows.append({**row, "skipped": "no_mount"})
            continue
        if meta["setup"].get("truth") is None:
            rows.append({**row, "skipped": "no_truth"})
            continue
        width = outline[0] if FACE[kind] == "42" else outline[1]
        try:
            face = face_mask(meta, width_m=width, z_lo_m=0.0, z_hi_m=height)
            band = face_mask(meta, width_m=width, z_lo_m=height - deck - INSET_M, z_hi_m=height)
            legs, legs_setback = _legs_mask(meta, spec, FACE[kind], height, deck)
        except OffScreen:
            rows.append({**row, "skipped": "off_screen"})
            continue
        frames = [np.asarray(Image.open(p)) for p in sorted((data / name).glob("z16_*.png"))]
        out = {**row, "yaw_deg": meta["setup"]["truth"]["yaw_deg"], "frames": len(frames),
               "deck_px": int(np.count_nonzero(band)), "deck_zero": _zero_share(frames, band),
               "face_px": int(np.count_nonzero(face)), "face_zero": _zero_share(frames, face)}
        if legs is not None:
            out.update(legs_px=int(np.count_nonzero(legs)), legs_zero=_zero_share(frames, legs),
                       legs_setback=legs_setback,
                       legs_held=legs_setback != "measured")  # read only with every leg's setback measured
        rows.append(out)
    return rows


def _load_script(path: Path, name: str):
    """A frozen validation script as a module (it puts the repository and its own folder on sys.path itself)."""
    if name in sys.modules:
        return sys.modules[name]
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


def _patch_mount(module) -> None:
    """Let the script read a stated body mount: its ``near_refit_compare`` is the top-level module, not
    ``tools.near_refit_compare``, so only the script's copy is replaced (in this process and its forked workers)."""
    module.N.toy_input = scene_input


def _captures(data: Path, only) -> list[str]:
    names = sorted(p.name for p in data.iterdir() if p.is_dir() and (p / "capture.json").exists())
    return [n for n in names if n in only] if only else names


def _map(fn, tasks, jobs: int) -> list:
    if jobs > 1:
        with multiprocessing.get_context("fork").Pool(jobs) as pool:
            return pool.map(fn, tasks, chunksize=1)
    return [fn(t) for t in tasks]


ROI_MARGIN_M = 0.03  # the projected face grown this much for a ROI made from the truth


def _has_truth(meta: dict) -> bool:
    return meta["setup"].get("truth") is not None and meta["setup"].get("mount") is not None


def stage_captures(data: Path, staged: Path, spec: dict, only=None) -> tuple[list[str], dict]:
    """Links to every capture's frames under ``staged`` with its ``capture.json`` completed by a ROI (module
    docstring). Returns the staged names and the skipped ones with why; ``data`` is not written."""
    data, staged = Path(data), Path(staged)
    outline = spec["deck_outline_m"]["value"]
    height = spec["overall_height_m"]["value"]
    names, skipped = [], {}
    for name in _captures(data, only):
        meta = json.loads((data / name / "capture.json").read_text())
        kind = name.split("_")[0]
        setup = dict(meta["setup"])
        if setup.get("roi") is not None:
            setup["roi_source"] = "recorded"
        elif kind not in FACE:
            setup.update(roi=[0, 0, 1, 1], roi_source="negative_none")
        elif not _has_truth(meta):
            skipped[name] = "no_roi_no_truth"
            continue
        else:
            width = outline[0] if FACE[kind] == "42" else outline[1]
            mask = face_mask(meta, width_m=width, z_lo_m=0.0, z_hi_m=height, inset_m=-ROI_MARGIN_M, clip=True)
            if not mask.any():
                skipped[name] = "roi_off_screen"
                continue
            rows, cols = np.flatnonzero(mask.any(axis=1)), np.flatnonzero(mask.any(axis=0))
            setup.update(roi=[int(cols[0]), int(rows[0]), int(cols[-1]) + 1, int(rows[-1]) + 1],
                         roi_source="truth_projection")
        target = staged / name
        target.mkdir(parents=True)
        for frame in sorted((data / name).glob("z16_*.png")):
            (target / frame.name).symlink_to(frame.resolve())
        (target / "capture.json").write_text(json.dumps({**meta, "setup": setup}))
        names.append(name)
    return names, skipped


_CTX: dict = {}  # the capture a worker is on (its meta when it has a truth), and the detector's last observation


FACE_MID_Z_M = 0.04  # the taped face point is taken at half the pallet's height (the face plane is vertical)
FLOOR_MIN_POINTS = 50  # fewer floor-band points than this and the capture's floor fit is not made


class FloorFitError(ValueError):
    """A capture whose floor cannot be fitted (no floor in view): left out with its reason, the batch goes on."""


def truth_face_in_frame(meta: dict, scene) -> tuple[np.ndarray, float]:
    """The taped front centre (at FACE_MID_Z_M) and the face normal's yaw (deg, base_link x = 0) carried into
    ``scene``'s base frame (the levelled one for a level arm): back to the optical frame through the stated mount,
    out through the scene's own transform."""
    mount, truth = meta["setup"]["mount"], meta["setup"]["truth"]
    rotation = _rotation_rpy(*_three("rpy_rad", mount["rpy_rad"])) @ OPTICAL_TO_BODY
    t = scene.base_from_optical
    into = np.asarray(t.rotation) @ rotation.T
    point = np.array((float(truth["x_m"]), float(truth["y_m"]), FACE_MID_Z_M))
    q = into @ (point - np.array(_three("xyz_m", mount["xyz_m"]))) + np.asarray(t.translation_m)
    yaw = math.radians(float(truth["yaw_deg"]))
    n = into @ np.array((math.cos(yaw), math.sin(yaw), 0.0))
    return q, math.degrees(math.atan2(n[1], n[0]))


def truth_in_frame(meta: dict, scene) -> tuple[float, float]:
    """The taped front centre's x, y in ``scene``'s base frame (see ``truth_face_in_frame``)."""
    q, _ = truth_face_in_frame(meta, scene)
    return float(q[0]), float(q[1])


def truth_at_face(plane, point: np.ndarray, yaw_deg: float, limits: dict) -> bool:
    """E4's face test against the taped face in the same frame: the taped point within ``face_m`` of the plane, and
    the plane's normal within ``yaw_deg`` of the taped face's (either way along it). E4's own test compares the
    camera-to-plane distance with the front's base x, which only agrees with a camera at x = 0."""
    distance = abs(float((point - plane.point) @ plane.normal))
    yaw = math.degrees(math.atan2(plane.normal[1], plane.normal[0]))
    return distance <= limits["face_m"] and _yaw_err_deg(yaw, yaw_deg) <= limits["yaw_deg"]


def rejudge_near(rec: dict, *, yaw_deg: float, truth_yaw_deg: float, spacing: float, front: tuple,
                 limits: dict) -> dict:
    """E4's valid_right test with the yaw measured from the taped yaw instead of 0 (front is already the truth)."""
    x, y = rec["centre_m"]
    ok = (abs(rec["spacing_m"] - spacing) <= limits["spacing_tol_m"] and abs(x - front[0]) <= limits["face_m"]
          and abs(y - front[1]) <= limits["face_m"] and _yaw_err_deg(yaw_deg, truth_yaw_deg) <= limits["yaw_deg"])
    return {**rec, "step": "valid_right" if ok else "valid_wrong", "yaw_deg": yaw_deg, "reference": "truth"}


def _install_truth(e4) -> None:
    """Route E4's median front through the truth while a worker is on a truth capture (both scripts call
    ``e4_diagnose.front_of``); on the near pass judge the face planes and the valid frames against the taped face
    carried into each scene's own frame (nominal or levelled) and the taped yaw. A floor with too few points to fit
    raises ``FloorFitError`` (the capture is left out), and an exactly level fit no longer divides by zero. In this
    process and its forked workers only; the frozen files are not touched."""
    if getattr(e4, "_rejudge_truth", False):
        return
    front_of, classify, detect = e4.front_of, e4.classify, e4.det.detect_pockets_expected
    floor_fit, levelled, at_face = e4.floor_fit, e4.levelled, e4.at_face

    def checked_floor_fit(points):
        q = points[(points[:, 2] > -0.08) & (points[:, 2] < 0.03) & (points[:, 0] > 0.45) & (points[:, 0] < 3.0)]
        if len(q) < FLOOR_MIN_POINTS:
            raise FloorFitError(f"floor_fit: {len(q)} floor-band points (< {FLOOR_MIN_POINTS})")
        fit = floor_fit(points)
        if fit[4] < FLOOR_MIN_POINTS:  # the support left after E4's outlier rounds
            raise FloorFitError(f"floor_fit: {fit[4]} support points after outlier removal (< {FLOOR_MIN_POINTS})")
        return fit

    def safe_levelled(scene, fit):
        a, b, c = fit[:3]
        if a == 0.0 and b == 0.0:  # already level: E4's rotation formula is 0/0 here, the rotation is the identity
            import dataclasses  # noqa: PLC0415

            old = scene.base_from_optical
            mount = type(old)(old.source_frame, old.target_frame, np.asarray(old.rotation),
                              np.asarray(old.translation_m) - np.array((0.0, 0.0, c)))
            return dataclasses.replace(scene, base_from_optical=mount)
        return levelled(scene, fit)

    def truth_front(scene, roi, distance):
        meta = _CTX.get("meta")
        return truth_in_frame(meta, scene) if meta is not None else front_of(scene, roi, distance)

    def stash(*args, **kwargs):
        result = detect(*args, **kwargs)
        _CTX["obs"] = result[0].observation
        return result

    def truth_classify(scene, prior, params, front, spacing):
        meta = _CTX.get("meta")
        if meta is None:
            return classify(scene, prior, params, front, spacing)
        limits = {"spacing_tol_m": e4.SPACING_TOL_M, "face_m": e4.FACE_DISTANCE_M, "yaw_deg": e4.FACE_YAW_DEG}
        point, yaw = truth_face_in_frame(meta, scene)  # this scene's own frame, not the levelled median's
        e4.at_face = lambda plane, camera, _front: truth_at_face(plane, point, yaw, limits)
        try:
            rec = classify(scene, prior, params, (float(point[0]), float(point[1])), spacing)
        finally:
            e4.at_face = at_face
        if rec.get("step") not in ("valid_right", "valid_wrong"):
            return {**rec, "reference": "truth"}
        return rejudge_near(rec, yaw_deg=math.degrees(_CTX["obs"].insertion_yaw_rad), truth_yaw_deg=yaw,
                            spacing=spacing, front=(float(point[0]), float(point[1])), limits=limits)

    e4.front_of, e4.classify, e4.det.detect_pockets_expected = truth_front, truth_classify, stash
    e4.floor_fit, e4.levelled = checked_floor_fit, safe_levelled
    e4._rejudge_truth = True


def _task(task: tuple) -> dict:
    script, root, name = task
    meta = json.loads((Path(root) / name / "capture.json").read_text())
    _CTX.clear()
    if _has_truth(meta):
        _CTX["meta"] = meta
    try:
        return sys.modules[script].run_capture((root, name))
    except FloorFitError as e:
        return {"capture": name, "skipped": str(e)}
    finally:
        _CTX.clear()


def _spec(measurements: Path | None) -> dict:
    import yaml

    from tools import bundled_pallet_model as model

    return model.make_spec(yaml.safe_load((measurements or model.DEFAULT_MEASUREMENTS).read_text()))


def _run(script: str, data: Path, out_dir: Path, only, jobs: int, measurements):
    import tempfile

    data = Path(data)
    tmp = tempfile.TemporaryDirectory(prefix=".rejudge-", dir=out_dir)
    names, skipped = stage_captures(data, Path(tmp.name), _spec(measurements), only)
    done = _map(_task, [(script, tmp.name, n) for n in names], jobs)
    skipped.update({c["capture"]: c["skipped"] for c in done if "skipped" in c})
    captures = [c for c in done if "skipped" not in c]
    for cap in captures:
        meta = json.loads((data / cap["capture"] / "capture.json").read_text())
        cap["truth"] = meta["setup"].get("truth")
        cap["roi_source"] = json.loads((Path(tmp.name) / cap["capture"] / "capture.json").read_text())["setup"][
            "roi_source"]
        if _has_truth(meta):
            cap["reference_source"] = "truth"
            for arm in cap.get("arms", {}).values():
                arm["reference_source"] = "truth"
    tmp.cleanup()
    return captures, skipped


def run_far(data: Path, out: Path, arms: list[str], only=None, jobs: int = 1, measurements=None) -> dict:
    mod = _load_script(FAR_SCRIPT, "real_offline")
    _patch_mount(mod)
    _install_truth(mod.E)
    known = {f"{p}/{m}" for p, m in mod.ARMS}
    unknown = sorted(set(arms) - known)
    if unknown:
        raise ValueError(f"unknown arms {unknown} (known: {sorted(known)})")
    mod.ARMS = [tuple(a.split("/")) for a in arms]
    captures, skipped = _run("real_offline", data, Path(out).resolve().parent, only, jobs, measurements)
    result = {"meta": {"data": str(data), "arms": arms, "script": str(FAR_SCRIPT.relative_to(REPO)),
                       "skipped": skipped}, "captures": captures}
    text = json.dumps(result, indent=1).encode()
    out.write_bytes(lzma.compress(text) if out.suffix == ".xz" else text)
    return result


def run_near(data: Path, out: Path, only=None, jobs: int = 1, measurements=None) -> dict:
    mod = _load_script(NEAR_SCRIPT, "e4_diagnose")
    _patch_mount(mod)
    _install_truth(mod)
    mod.CELLS = [(NEAR_CELL["mount"], NEAR_CELL["crop"], NEAR_CELL["prior"], NEAR_CELL["inlier"])]
    captures, skipped = _run("e4_diagnose", data, Path(out).resolve().parent, only, jobs, measurements)
    result = {"skipped": skipped, "captures": captures}
    out.write_text(json.dumps(result, indent=1) + "\n")
    return result


def _pct(share: dict | None) -> str:
    return "n/a" if share is None else f"{share['median']:.1%} (max {share['max']:.1%})"


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("run")
    r.add_argument("data", type=Path)
    r.add_argument("--out", type=Path, required=True)
    r.add_argument("--arm", action="append", dest="arms")
    r.add_argument("--only", nargs="*")
    r.add_argument("--jobs", type=int, default=1)
    r.add_argument("--measurements", type=Path, default=None, help="pallet size for a ROI made from the truth")
    n = sub.add_parser("run-near")
    n.add_argument("data", type=Path)
    n.add_argument("--out", type=Path, required=True)
    n.add_argument("--only", nargs="*")
    n.add_argument("--jobs", type=int, default=1)
    n.add_argument("--measurements", type=Path, default=None, help="pallet size for a ROI made from the truth")
    s = sub.add_parser("score")
    s.add_argument("result", type=Path)
    s.add_argument("--near", type=Path)
    s.add_argument("--arm", default=DEFAULT_ARM)
    s.add_argument("--json", type=Path)
    s.add_argument("--split-resolution", action="store_true", help="tuning and held-out resolutions apart")
    d = sub.add_parser("dropout")
    d.add_argument("data", type=Path)
    d.add_argument("--measurements", type=Path, default=None, help="default config/real/bundled_pallet_measurements.yaml")
    d.add_argument("--json", type=Path)
    a = ap.parse_args(argv)
    if str(REPO) not in sys.path:  # run as a script: ``tools`` is the repository's folder, not an installed package
        sys.path.insert(0, str(REPO))
        # and this checkout's own core ahead of whatever forklift_core the interpreter has installed (another tree:
        # the bundled model's fork-trial import is not in it)
        sys.path.insert(0, str(REPO / "src"))
    if a.cmd == "run":
        run_far(a.data, a.out, a.arms or [DEFAULT_ARM], a.only, a.jobs, a.measurements)
        return 0
    if a.cmd == "run-near":
        run_near(a.data, a.out, a.only, a.jobs, a.measurements)
        return 0
    if a.cmd == "dropout":
        spec = _spec(a.measurements)
        rows = dropout_table(a.data, spec)
        for row in rows:
            if "skipped" in row:
                print(f"{row['capture']:<28} skipped ({row['skipped']})")
            else:
                legs = row.get("legs_zero")
                print(f"{row['capture']:<28} face {row['face']} {row['distance_m']:.2f} m yaw {row['yaw_deg']:+.0f}  "
                      f"zero depth: deck {_pct(row['deck_zero'])}, legs {_pct(legs)}"
                      f"{' [' + row['legs_setback'] + (', held' if row['legs_held'] else '') + ']' if legs else ''}, "
                      f"face rectangle {_pct(row['face_zero'])} (reference)")
        if a.json:
            prov = {k: spec[k]["provenance"] for k in ("deck_outline_m", "overall_height_m", "deck_thickness_m")}
            a.json.write_text(json.dumps({"face_size_provenance": prov, "inset_m": INSET_M, "rows": rows},
                                         indent=1) + "\n")
        return 0
    data = load(a.result)
    near = load(a.near) if a.near else None
    # captures left out (no ROI and no truth, too few floor points) stay in the report: the denominators shrank
    report = {"arm": a.arm, "far": far_table(data, a.arm, a.split_resolution),
              "walls": wall_table(data, a.split_resolution),
              "near": near_table(near) if near else None,
              "skipped": {"far": data.get("meta", {}).get("skipped", {}),
                          "near": near.get("skipped", {}) if near else None}}
    for row in report["far"]:
        print(f"{row['group']:<16} face {row['face']} {row['distance_m']:.1f} m  matching {row['matching']}/"
              f"{row['frames']}  candidates {row['candidates']}  selected {row['selected']}  ({row['reference']})")
    if report["near"]:
        t = report["near"]["total"]
        print(f"near detector (E4 nominal cell): valid {t['valid']}/{t['frames']} (consistent {t['valid_right']})")
        if a.split_resolution:
            for w, tw in report["near"]["by_width"].items():
                print(f"  width {w}: valid {tw['valid']}/{tw['frames']} (consistent {tw['valid_right']})")
    for row in report["walls"]:
        print(f"{row['group']:<16} {row['arm']:<20} frames {row['frames']}  candidates {row['candidates']}  "
              f"fitted {row['fitted']}")
    for which, left_out in report["skipped"].items():
        for cap, why in sorted((left_out or {}).items()):
            print(f"skipped ({which}) {cap}: {why}")
    if a.json:
        a.json.write_text(json.dumps(report, indent=1, ensure_ascii=False) + "\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
