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
  midpoint within 6 cm of the front along x and across, yaw within 15 deg. The reference is the capture's tape truth
  when ``capture.json`` gives one (``setup.truth``: the pallet front centre in base_link, ``x_m``, ``y_m``,
  ``yaw_deg``) and otherwise the same capture's median front (no pose truth: the 2026-10-16 captures);
- near ``valid``: frames the detector called valid (``valid_right`` is the consistent part);
- walls: raw candidates and ``fitted`` false pallets (a wall raises candidates -- 1 m: 60/60, all ``unfit``).

A body-mounted capture states its mount in ``capture.json`` ``setup.mount`` (``xyz_m``, ``rpy_rad``: base_link from the
camera body, x forward / y left / z up, roll-pitch-yaw about fixed x, y, z; the ``camera-mount`` calibration); without
it the level stand of the note (``lens height <h> m``, ``level``) is used as before.

  python tools/recognition_rejudge.py run DATA --out far.json.xz [--arm geometric/level ...] [--only NAMES] [--jobs N]
  python tools/recognition_rejudge.py run-near DATA --out near.json [--only NAMES] [--jobs N]
  python tools/recognition_rejudge.py score far.json[.xz] [--near near.json] [--arm geometric/level] [--json OUT]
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
    if truth is None:
        return bool(cand.get("consistent"))
    x, y = cand["mid_m"][0], cand["mid_m"][1]
    return (abs(x - truth["x_m"]) <= FACE_M and abs(y - truth["y_m"]) <= FACE_M
            and _yaw_err_deg(cand["yaw_deg"], truth["yaw_deg"]) <= YAW_DEG)


def far_table(data: dict, arm: str = DEFAULT_ARM) -> list[dict]:
    """One row per pallet capture group (both resolutions together) for ``arm``."""
    rows: dict = {}
    for cap in data["captures"]:
        face = FACE.get(cap["kind"])
        if face is None or arm not in cap["arms"]:
            continue
        g = _group(cap["capture"])
        row = rows.setdefault(g, {"group": g, "face": face, "distance_m": float(cap["distance_m"]), "frames": 0,
                                  "matching": 0, "candidates": 0, "selected": 0, "outcome": collections.Counter(),
                                  "geometry": collections.Counter(), "_refs": set()})
        truth = cap.get("truth")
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


def wall_table(data: dict) -> list[dict]:
    """Negatives: per wall group and arm, frames, raw candidates and ``fitted`` (false pallets)."""
    rows: dict = {}
    for cap in data["captures"]:
        if cap["kind"] != "wall":
            continue
        for arm, body in cap["arms"].items():
            key = (_group(cap["capture"]), arm)
            row = rows.setdefault(key, {"group": key[0], "arm": arm, "distance_m": float(cap["distance_m"]),
                                        "frames": 0, "candidates": 0, "fitted": 0})
            for fr in body["frames"]:
                cands = fr.get("wall_candidates", [])
                row["frames"] += 1
                row["candidates"] += len(cands)
                row["fitted"] += sum(1 for c in cands if c.get("geometry") == "fitted")
    return [rows[k] for k in sorted(rows)]


def near_table(data: dict, cell: dict = NEAR_CELL) -> dict:
    """The near detector's valid count per capture on one E4 cell, and the total."""
    rows = []
    for cap in data["captures"]:
        if cap["kind"] == "wall":
            continue
        for r in cap["rows"]:
            if all(r.get(k) == v for k, v in cell.items()):
                steps = r["steps"]
                rows.append({"capture": cap["capture"], "distance_m": float(cap["distance_m"]), "frames": r["frames"],
                             "valid": steps.get("valid_right", 0) + steps.get("valid_wrong", 0),
                             "valid_right": steps.get("valid_right", 0)})
    total = {k: sum(r[k] for r in rows) for k in ("valid", "valid_right", "frames")}
    return {"cell": dict(cell), "rows": rows, "total": total}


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


def run_far(data: Path, out: Path, arms: list[str], only=None, jobs: int = 1) -> dict:
    mod = _load_script(FAR_SCRIPT, "real_offline")
    _patch_mount(mod)
    known = {f"{p}/{m}" for p, m in mod.ARMS}
    unknown = sorted(set(arms) - known)
    if unknown:
        raise ValueError(f"unknown arms {unknown} (known: {sorted(known)})")
    mod.ARMS = [tuple(a.split("/")) for a in arms]
    names = _captures(data, only)
    captures = _map(mod.run_capture, [(str(data), n) for n in names], jobs)
    for cap in captures:
        cap["truth"] = json.loads((data / cap["capture"] / "capture.json").read_text())["setup"].get("truth")
    result = {"meta": {"data": str(data), "arms": arms, "script": str(FAR_SCRIPT.relative_to(REPO))},
              "captures": captures}
    text = json.dumps(result, indent=1).encode()
    out.write_bytes(lzma.compress(text) if out.suffix == ".xz" else text)
    return result


def run_near(data: Path, out: Path, only=None, jobs: int = 1) -> dict:
    mod = _load_script(NEAR_SCRIPT, "e4_diagnose")
    _patch_mount(mod)
    mod.CELLS = [(NEAR_CELL["mount"], NEAR_CELL["crop"], NEAR_CELL["prior"], NEAR_CELL["inlier"])]
    names = _captures(data, only)
    result = {"captures": _map(mod.run_capture, [(str(data), n) for n in names], jobs)}
    out.write_text(json.dumps(result, indent=1) + "\n")
    return result


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("run")
    r.add_argument("data", type=Path)
    r.add_argument("--out", type=Path, required=True)
    r.add_argument("--arm", action="append", dest="arms")
    r.add_argument("--only", nargs="*")
    r.add_argument("--jobs", type=int, default=1)
    n = sub.add_parser("run-near")
    n.add_argument("data", type=Path)
    n.add_argument("--out", type=Path, required=True)
    n.add_argument("--only", nargs="*")
    n.add_argument("--jobs", type=int, default=1)
    s = sub.add_parser("score")
    s.add_argument("result", type=Path)
    s.add_argument("--near", type=Path)
    s.add_argument("--arm", default=DEFAULT_ARM)
    s.add_argument("--json", type=Path)
    a = ap.parse_args(argv)
    if a.cmd == "run":
        run_far(a.data, a.out, a.arms or [DEFAULT_ARM], a.only, a.jobs)
        return 0
    if a.cmd == "run-near":
        run_near(a.data, a.out, a.only, a.jobs)
        return 0
    data = load(a.result)
    report = {"arm": a.arm, "far": far_table(data, a.arm), "walls": wall_table(data),
              "near": near_table(load(a.near)) if a.near else None}
    for row in report["far"]:
        print(f"{row['group']:<16} face {row['face']} {row['distance_m']:.1f} m  matching {row['matching']}/"
              f"{row['frames']}  candidates {row['candidates']}  selected {row['selected']}  ({row['reference']})")
    if report["near"]:
        t = report["near"]["total"]
        print(f"near detector (E4 nominal cell): valid {t['valid']}/{t['frames']} (consistent {t['valid_right']})")
    for row in report["walls"]:
        print(f"{row['group']:<16} {row['arm']:<20} candidates {row['candidates']}  fitted {row['fitted']}")
    if a.json:
        a.json.write_text(json.dumps(report, indent=1, ensure_ascii=False) + "\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
