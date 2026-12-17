#!/usr/bin/env python3
"""Capture static D435i depth frames for the depth-noise measurement (stage 1B amendment 1).

Saves the raw Z16 values (no rounding to millimetres), the device's depth scale and
every setting that changes the noise: stream mode, intrinsics, firmware and SDK,
exposure, gain, emitter, preset, warm-up time, frame numbers and timestamps, plus
what was in front of the camera and how its distance was measured. RealSense
post-processing filters are host-side and opt-in; none are applied here.

Repeated frames of one static view estimate the temporal noise only: their mean
still holds the real surface shape and any fixed sensor bias, which need a flat
reference and an independent distance (docs/validation/2026-10-16-d435i-noise-capture-procedure.md).

  python tools/capture_d435i_noise.py --out <dir> --label wall_2m --distance-m 2.003 \
      --distance-method "laser rangefinder" --surface wall [--roi x0,y0,x1,y1] [--frames 30]

Body-mounted recognition captures of the bundled pallet (docs/plans/2026-12-03-real-full-pipeline.md 3.12, P8a 2b)
add ``--color`` (colour aligned to the depth grid, saved beside each Z16 frame; the depth grid is untouched),
``--mount-xyz X Y Z --mount-rpy R P Y`` (base_link from the camera body: the camera-mount calibration) and
``--truth X Y YAW_DEG`` (the pallet front centre in base_link, by tape). ``tools/recognition_rejudge.py`` reads the
result. This tool opens the camera alone; no MCU link is needed. It takes the camera's per-serial lock before the
start (P3 design 2.1); with more than one RealSense connected, ``--serial`` names the camera.

Batch mode for the hardware day's capture list (plan 3.12, row 0): ``--cells cells.yaml`` lists the cells (label,
distance_m, surface, optional truth / roi / notes) and ``--profile WxH`` (repeatable) the resolutions. The camera
opens and warms up once per profile; each cell is taken after Enter and saved as ``<label>_<width>``. A cell with
``taped: fork_gaps`` asks for four numbers measured off the truck's own forks instead of a pose (``gaps_truth``):

  python tools/capture_d435i_noise.py --out <dir> --cells cells.yaml --distance-method tape --color \
      --mount-xyz X Y Z --mount-rpy R P Y --profile 848x480 --profile 1280x720 --warmup-s 60

The cell file is a plain list, or ``{recognition_range, cells}`` for B-C pairs (P8b design 5-7): a pair is two cells
with one ``pair_id``, ``role: B`` then right after it ``role: C`` nearer, the pallet left where it is while the truck
moves; pairs need the mount (``--mount-xyz/--mount-rpy``). The B cell's capture records the recognition range fixed
before the pallet was placed (the file's head, at that cell's nominal distance); the C cell's records ``T_B<-C``, the
truck's C pose in its B pose frame -- both poses the floor projection of the base_link origin, by floor tape -- typed
at a second prompt and never computed from the typed truths, which the operate path does not read.

Range contract for the operate path (Codex cells round 1 P2-1): ``lens_forward`` is the floor point ``distance_m``
ahead of the lens through the measured mount, i.e. the nominal pallet FRONT; ``judge_b`` compares the pallet CENTRE,
so the operate path adds half the spec's deck depth along that lens-forward direction before judging.
"""

import argparse
import contextlib
import hashlib
import json
import math
import sys
import time
from dataclasses import dataclass
from pathlib import Path

import numpy as np

OPTIONS = ("visual_preset", "enable_auto_exposure", "exposure", "gain", "emitter_enabled", "laser_power")


@dataclass(frozen=True)
class Frame:
    z16: np.ndarray
    number: int
    timestamp_ms: float
    domain: str
    rgb: np.ndarray | None = None  # uint8 [H, W, 3] aligned to the depth grid, or None
    rgb_timestamp_ms: float | None = None  # the colour frame's own timestamp, in ``rgb_domain``
    rgb_domain: str | None = None  # the colour frame's own time domain (the SDK may pair frames of two domains)
    rgb_raw: np.ndarray | None = None  # uint8 [h, w, 3] colour as the sensor gave it (not aligned: no depth holes)


def _finite_list(name: str, value, keys=None, count=None) -> None:
    if keys is not None:
        if not isinstance(value, dict) or set(value) != set(keys):
            raise ValueError(f"{name} needs exactly {sorted(keys)}")
        values = list(value.values())
    else:
        if not isinstance(value, (list, tuple)) or len(value) != count:
            raise ValueError(f"{name} needs {count} numbers")
        values = list(value)
    for v in values:
        if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v):
            raise ValueError(f"{name} values must be finite numbers")


def check_setup(setup: dict, *, width: int, height: int) -> None:
    for name in ("label", "distance_method", "surface"):
        if not isinstance(setup.get(name), str) or not setup[name]:
            raise ValueError(f"setup needs a non-empty {name}")
    d = setup.get("distance_m")
    if isinstance(d, bool) or not isinstance(d, (int, float)) or not math.isfinite(d) or d <= 0:
        raise ValueError("setup needs the measured distance_m")
    roi = setup.get("roi")
    if roi is not None:
        if len(roi) != 4 or not (0 <= roi[0] < roi[2] <= width and 0 <= roi[1] < roi[3] <= height):
            raise ValueError("roi must be x0,y0,x1,y1 inside the image")
    mount = setup.get("mount")
    if mount is not None:
        if not isinstance(mount, dict) or set(mount) != {"xyz_m", "rpy_rad"}:
            raise ValueError("mount needs exactly xyz_m and rpy_rad")
        _finite_list("mount.xyz_m", mount["xyz_m"], count=3)
        _finite_list("mount.rpy_rad", mount["rpy_rad"], count=3)
    truth = setup.get("truth")
    if truth is not None:
        _finite_list("truth", truth, keys=("x_m", "y_m", "yaw_deg"))


def frame_report(frames) -> dict:
    numbers = [f.number for f in frames]
    repeated = sum(b == a for a, b in zip(numbers, numbers[1:], strict=False))
    gaps = [{"after": a, "missing": b - a - 1} for a, b in zip(numbers, numbers[1:], strict=False) if b - a > 1]
    return {"frames": len(frames), "repeated": repeated, "gaps": gaps}


def _save_png(img: np.ndarray, path: Path) -> None:
    from PIL import Image

    Image.fromarray(img).save(path)


def write_capture(out, frames, device: dict, setup: dict, *, warmup_s: float) -> None:
    """Write into ``.<name>.partial`` beside ``out`` and rename it at the end: a folder named ``out`` is always
    complete, and a stale partial folder of an interrupted write is replaced."""
    import shutil

    if device.get("post_processing"):
        raise ValueError(f"post-processing must be off, found {device['post_processing']}")
    stream = device["stream"]
    check_setup(setup, width=stream["width"], height=stream["height"])
    shape = (stream["height"], stream["width"])
    with_rgb = {f.rgb is not None for f in frames}
    if len(with_rgb) > 1:
        raise ValueError("rgb must be on every frame or on none")
    for f in frames:
        if f.z16.dtype != np.uint16 or f.z16.shape != shape:
            raise ValueError("frames must be uint16 at the stream resolution")
        if f.rgb is not None and (f.rgb.dtype != np.uint8 or f.rgb.shape != (*shape, 3)):
            raise ValueError("rgb must be uint8 on the depth grid (aligned to depth)")
    final = Path(out)
    if final.exists():
        raise FileExistsError(f"{final} exists")
    out = final.parent / f".{final.name}.partial"
    if out.exists():
        shutil.rmtree(out)  # this tool's own interrupted write
    out.mkdir(parents=True)
    rows = []
    for i, f in enumerate(frames):
        _save_png(f.z16, out / f"z16_{i:06d}.png")
        row = {"file": f"z16_{i:06d}.png", "number": f.number, "timestamp_ms": f.timestamp_ms, "domain": f.domain}
        if f.rgb is not None:
            _save_png(f.rgb, out / f"rgb_{i:06d}.png")
            row["rgb_file"] = f"rgb_{i:06d}.png"
            if f.rgb_timestamp_ms is not None:
                row["rgb_timestamp_ms"] = f.rgb_timestamp_ms
            if f.rgb_domain is not None:
                row["rgb_domain"] = f.rgb_domain
        if f.rgb_raw is not None:
            _save_png(f.rgb_raw, out / f"rgb_raw_{i:06d}.png")
            row["rgb_raw_file"] = f"rgb_raw_{i:06d}.png"
        rows.append(row)
    record = {"device": device, "setup": setup, "warmup_s": warmup_s, "report": frame_report(frames),
              "frames": rows,
              "captured": time.strftime("%Y-%m-%dT%H:%M:%S%z")}
    (out / "capture.json").write_text(json.dumps(record, indent=1))
    out.rename(final)


CELL_KEYS = {"label", "distance_m", "surface", "truth", "roi", "notes", "pair_id", "role", "taped"}
RANGE_KEYS = {"centre", "half_width_m", "half_yaw_deg", "b_distances_m"}
RANGE_CENTRES = ("lens_forward",)  # the floor point distance_m ahead of the lens, through the measured mount


def load_cell_list(raw) -> tuple[list, dict | None]:
    """(cells, recognition range head or None): a plain list, or ``{recognition_range, cells}``."""
    if isinstance(raw, list):
        return raw, None
    if not isinstance(raw, dict) or set(raw) != {"recognition_range", "cells"}:
        raise ValueError("the cell file is a list of cells or {recognition_range, cells}")
    return raw["cells"], raw["recognition_range"]


def _check_range(head) -> None:
    if not isinstance(head, dict) or set(head) != RANGE_KEYS or head["centre"] not in RANGE_CENTRES:
        raise ValueError(f"recognition_range needs exactly {sorted(RANGE_KEYS)}, centre one of {RANGE_CENTRES}")
    for k in ("half_width_m", "half_yaw_deg"):
        v = head[k]
        if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or v <= 0:
            raise ValueError(f"recognition_range.{k} must be a positive number")
    ds = head["b_distances_m"]
    if not isinstance(ds, list) or not ds:
        raise ValueError("recognition_range.b_distances_m must be a non-empty list")
    _finite_list("recognition_range.b_distances_m", ds, count=len(ds))


def _check_pairs(cells, head) -> None:
    """Each pair_id: one B cell, then one C cell nearer than it, both pallet captures; the head holds a range for
    every B distance."""
    open_b: dict = {}
    done = set()
    prev = None
    for cell in cells:
        last, prev = prev, cell
        pid, role = cell.get("pair_id"), cell.get("role")
        if pid is None and role is None:
            continue
        name = cell.get("label")
        if pid is None or role not in ("B", "C"):
            raise ValueError(f"pair: {name!r} needs both pair_id and role B|C")
        if cell.get("surface") != "pallet_front":
            raise ValueError(f"pair: {name!r} is not a pallet capture")
        if pid in done:
            raise ValueError(f"pair: {pid!r} has more than two cells")
        if role == "B":
            if pid in open_b:
                raise ValueError(f"pair: {pid!r} has two B cells")
            open_b[pid] = cell
            continue
        b = open_b.pop(pid, None)
        if b is None or last is not b:
            raise ValueError(f"pair: the C cell {name!r} must come right after its B cell (the pallet stays put)")
        if not cell["distance_m"] < b["distance_m"]:
            raise ValueError(f"pair: the C cell {name!r} must be nearer than its B cell")
        done.add(pid)
        if head is None:
            raise ValueError("recognition_range: a pair needs the range at the head of the cell file")
        _check_range(head)
        if not any(abs(d - b["distance_m"]) < 1e-9 for d in head["b_distances_m"]):
            raise ValueError(f"recognition_range: no range for the B distance {b['distance_m']} of {pid!r}")
    if open_b:
        raise ValueError(f"pair: B cells without their C cell: {sorted(open_b)}")


def check_cells(cells, *, width: int, height: int, distance_method: str, mount, head=None) -> None:
    """Every cell is checked before the first frame, so a typo does not stop the session halfway."""
    if not isinstance(cells, list) or not cells:
        raise ValueError("the cell list must be a non-empty list")
    if mount is None and any(isinstance(c, dict) and c.get("role") is not None for c in cells):
        raise ValueError("pair: B-C pairs need the mount (--mount-xyz / --mount-rpy) -- the range and T_B<-C are "
                         "in base_link")
    if head is not None:
        _check_range(head)
    seen = set()
    for cell in cells:
        if not isinstance(cell, dict):
            raise ValueError("each cell must be a mapping")
        extra = set(cell) - CELL_KEYS
        if extra:
            raise ValueError(f"unknown cell keys {sorted(extra)} in {cell.get('label')!r}")
        if "taped" in cell and (cell["taped"] != "fork_gaps" or cell.get("truth") is None or "role" in cell):
            raise ValueError(f"taped: fork_gaps, on a cell with a truth and no pair, in {cell.get('label')!r}")
        if ("pair_id" in cell) != ("role" in cell) or cell.get("role", "B") not in ("B", "C"):
            raise ValueError(f"pair: {cell.get('label')!r} needs both pair_id and role B|C")
        if cell.get("label") in seen:
            raise ValueError(f"duplicate cell label {cell['label']!r}")
        seen.add(cell.get("label"))
        check_setup(_cell_setup(cell, distance_method, mount), width=width, height=height)
    _check_pairs(cells, head)


def _cell_setup(cell: dict, distance_method: str, mount, head=None, b_label: str | None = None) -> dict:
    setup = {"label": cell.get("label"), "distance_m": cell.get("distance_m"), "distance_method": distance_method,
             "surface": cell.get("surface"), "reference_flat": False, "roi": cell.get("roi"),
             "notes": cell.get("notes", "")}
    if mount is not None:
        setup["mount"] = mount
    if cell.get("truth") is not None:
        setup["truth"] = cell["truth"]
    if cell.get("role") == "B":
        setup["pair"] = {"id": cell["pair_id"], "role": "B"}
        if head is not None:
            setup["recognition_range"] = {"centre": head["centre"], "distance_m": cell["distance_m"],
                                          "half_width_m": head["half_width_m"], "half_yaw_deg": head["half_yaw_deg"]}
    elif cell.get("role") == "C":
        setup["pair"] = {"id": cell["pair_id"], "role": "C", "b_label": b_label, "t_b_from_c": None}
    return setup


_UNSET = object()


def _expected_pair(cell: dict, head, b_label: str | None) -> tuple:
    """(pair id, role, B label, recognition range) a capture of this cell records."""
    setup = _cell_setup(cell, "", None, head, b_label)
    pair = setup.get("pair") or {}
    return pair.get("id"), pair.get("role"), pair.get("b_label"), setup.get("recognition_range")


def pending_cells(cells, out_root, width: int, *, height: int | None = None, frames: int | None = None,
                  mount=_UNSET, distance_method: str | None = None, head=_UNSET) -> list[dict]:
    """The cells not yet saved at this width (a finished cell is a folder with its capture.json). A finished cell
    saved with other settings (height, frame count, mount, distance method -- whichever are given) is an error, not
    a skip: a rerun with new settings goes to another ``--out``."""
    asked = {"height": height, "frames": frames, "distance_method": distance_method}
    b_labels = {c["pair_id"]: c["label"] for c in cells if c.get("role") == "B"}
    todo, clash = [], []
    for c in cells:
        path = Path(out_root) / f"{c['label']}_{width}" / "capture.json"
        if not path.exists():
            todo.append(c)
            continue
        meta = json.loads(path.read_text())
        saved = {"height": meta["device"]["stream"]["height"], "frames": len(meta["frames"]),
                 "distance_method": meta["setup"].get("distance_method")}
        differ = [k for k, v in asked.items() if v is not None and saved[k] != v]
        if mount is not _UNSET and meta["setup"].get("mount") != mount:
            differ.append("mount")
        if meta["setup"].get("distance_m") != c["distance_m"]:
            differ.append("distance")
        if head is not _UNSET:  # a pair's saved half must be this list's (Codex cells rounds 1-2 P2)
            pair = meta["setup"].get("pair") or {}
            got = (pair.get("id"), pair.get("role"), pair.get("b_label"), meta["setup"].get("recognition_range"))
            if got != _expected_pair(c, head, b_labels.get(c.get("pair_id"))):
                differ.append("pair")
        if differ:
            clash.append(f"{path.parent.name} ({', '.join(differ)})")
    # a saved C whose B is still to take: its T_B<-C was taped from another B capture -- retake the whole pair
    retake = sorted({c["pair_id"] for c in cells if c.get("role") == "C" and c not in todo}
                    & {c["pair_id"] for c in todo if c.get("role") == "B"})
    clash += [f"pair {p!r} (C saved without its B: retake the pair)" for p in retake]
    if clash:
        raise ValueError("already saved with other settings -- use another --out: " + "; ".join(clash))
    return todo


def _typed_truth(answer) -> dict | None:
    """'' -> None (keep the cell's own truth); 'x y yaw' -> the truth; anything else raises ValueError."""
    text = (answer or "").strip()
    if not text:
        return None
    parts = text.replace(",", " ").split()
    if len(parts) != 3:
        raise ValueError("three numbers: x y yaw")
    truth = dict(zip(("x_m", "y_m", "yaw_deg"), (float(v) for v in parts), strict=True))
    _finite_list("truth", truth, keys=("x_m", "y_m", "yaw_deg"))
    return truth


def _prompt(msg: str) -> str:
    """``input`` that ends its line when the answer is piped (a terminal echoes the typed Enter itself)."""
    text = input(msg)
    if not sys.stdin.isatty():
        print(flush=True)
    return text


def _ask_pose(prompt, msg: str) -> dict | None:
    while True:
        try:
            return _typed_truth(prompt(msg))
        except ValueError as e:
            msg = f"  {e}; again: 'x y yaw' or Enter"


TIP_X_M = 0.95        # base_link to the fork tips in the measured chassis
WALLS_M = 0.337       # the bundled pallet's 45.5 cm face: between its two pockets' outer walls (2 x 147.5 + 42 mm)
BLADE_M = 0.055
GAPS_FAR = (0.05, 0.02, 4.0)  # off the pose asked for by more (along m, across m, deg): said, never refused


def gaps_truth(text: str, spacing_m: float) -> tuple[dict, dict]:
    """(the face's pose in base_link, the numbers in m) of 'left gap, right gap, left tip to face, right tip to face' in
    mm: the gap correction's own geometry (plan 2026-12-17-gap-correction), the truck standing at base_link."""
    from forklift_core.live.real_placement import gap_pose

    parts = (text or "").replace(",", " ").split()
    if len(parts) != 4:
        raise ValueError("네 값을 mm 로: 왼쪽틈 오른쪽틈 왼쪽앞 오른쪽앞")
    values = [float(v) / 1000 for v in parts]
    _finite_list("gaps", dict(enumerate(values)), keys=range(4))
    gaps = dict(zip(("left_m", "right_m", "face_left_m", "face_right_m"), values, strict=True))
    x, y, yaw = gap_pose((0.0, 0.0, 0.0), (0.0, 0.0, 0.0), gaps, tip_m=TIP_X_M, depth_m=0.0, spacing_m=spacing_m)[0]
    return {"x_m": round(x, 5), "y_m": round(y, 5), "yaw_deg": round(math.degrees(yaw), 3)}, gaps


def gaps_doubts(truth: dict, gaps: dict, asked: dict, spacing_m: float) -> list[str]:
    """What in the four numbers does not fit: the two gaps' sum is the pocket walls less the forks whatever the pallet's
    place, and the pose they make should be near the one asked for (two numbers swapped turn or shift it the other way)."""
    out = []
    want = WALLS_M - (spacing_m + BLADE_M) / math.cos(math.radians(truth["yaw_deg"]))
    total = gaps["left_m"] + gaps["right_m"]
    if abs(total - want) > 0.008:
        out.append(f"좌우 틈의 합이 {1e3 * total:.0f} mm 입니다. 포크 중심 간격이 {100 * spacing_m:.1f} cm 면 {1e3 * want:.0f} mm 쯤이어야 합니다")
    dx, dy, dw = (truth[k] - asked[k] for k in ("x_m", "y_m", "yaw_deg"))
    if abs(dw) > GAPS_FAR[2]:
        out.append(f"앞 거리 둘로는 팔레트가 {truth['yaw_deg']:+.1f}° 돌아 있습니다(놓을 자세는 {asked['yaw_deg']:+.0f}°, +는 왼쪽 끝이 가까움)")
    if abs(dy) > GAPS_FAR[1]:
        out.append(f"틈 둘로는 팔레트가 왼쪽으로 {1e3 * truth['y_m']:+.0f} mm 있습니다(놓을 자세는 {1e3 * asked['y_m']:+.0f} mm)")
    if abs(dx) > GAPS_FAR[0]:
        out.append(f"앞 거리가 {100 * (truth['x_m'] - TIP_X_M):.0f} cm 입니다(놓을 자세는 {100 * (asked['x_m'] - TIP_X_M):.0f} cm)")
    return out


def _fork_spacing_m() -> float:
    import yaml

    path = Path(__file__).resolve().parents[1] / "config/real/vehicle.yaml"
    return float(yaml.safe_load(path.read_text())["fork_spacing"]["m"])


def _ask_gaps(prompt, msg: str, cell: dict, spacing_m: float) -> tuple[dict, dict]:
    """The four numbers of a ``taped: fork_gaps`` cell. Doubtful ones are said at once and kept on Enter."""
    got = None
    while True:
        text = prompt(msg)
        if got is not None and not (text or "").strip():
            return got
        try:
            got = gaps_truth(text, spacing_m)
        except ValueError as e:
            msg = f"  {e}" + ("" if got is None else " (Enter 면 앞의 값 그대로)")
            continue
        doubts = gaps_doubts(*got, cell["truth"], spacing_m)
        if not doubts:
            return got
        msg = "  다시 재 보세요: " + "; ".join(doubts) + ". 새 네 값, 또는 Enter 면 이대로 찍습니다"


def run_cells(cells, grab, out_root, device: dict, *, frames: int, distance_method: str, mount, warmup_s: float,
              prompt, head=None) -> list[Path]:
    """Take each cell not yet saved on one open, warmed-up camera: ``prompt`` waits and returns what was typed --
    Enter alone keeps the cell's truth, ``x y yaw`` (m, m, deg; the pallet front centre in base_link) is the pose
    measured for this capture. ``grab(n)`` returns n Frames."""
    stream = device["stream"]
    check_cells(cells, width=stream["width"], height=stream["height"], distance_method=distance_method, mount=mount,
                head=head)
    b_labels = {c["pair_id"]: c["label"] for c in cells if c.get("role") == "B"}
    out_root = Path(out_root)
    todo = pending_cells(cells, out_root, stream["width"], height=stream["height"], frames=frames, mount=mount,
                         distance_method=distance_method, head=head)
    saved = []
    for i, cell in enumerate(todo, 1):
        if cell.get("role") == "C" and not any(t.get("pair_id") == cell["pair_id"] for t in todo[:i - 1]):
            print(f"resuming pair {cell['pair_id']!r} at its C cell: only if the pallet and the B pose mark are as "
                  "they were at its B capture", flush=True)
        if cell.get("truth") is not None:
            keep = "Enter for the listed one"
        elif cell["surface"] == "pallet_front":
            keep = "Enter = no truth (a pallet capture without truth or ROI is left out of the rejudge)"
        else:
            keep = "Enter for none (no pallet)"
        where = {"B": " [pair B: mark the base_link origin on the floor]",
                 "C": " [pair C: pallet NOT moved, truck only]"}.get(cell.get("role"), "")
        notes = f" ({cell['notes']})" if cell.get("notes") else ""
        msg = (f"[{i}/{len(todo)}] {cell['label']}{notes}{where}: {cell['surface']} at {cell['distance_m']} m -- "
               f"type the measured pose 'x y yaw' (m m deg) or {keep}, then capture")
        taped = None
        if cell.get("taped") == "fork_gaps":
            spacing = _fork_spacing_m()
            truth, taped = _ask_gaps(prompt, f"[{i}/{len(todo)}] {cell['label']}{notes}: 네 값을 재고 자를 치운 뒤 mm 로 "
                                     "'왼쪽틈 오른쪽틈 왼쪽앞 오른쪽앞'", cell, spacing)
            taped = {**taped, "fork_spacing_m": spacing}
        else:
            truth = _ask_pose(prompt, msg)
        setup = _cell_setup(cell, distance_method, mount, head, b_labels.get(cell.get("pair_id")))
        if taped is not None:
            setup["taped_gaps"] = taped
        if truth is not None:
            setup["truth"] = truth
        if cell.get("role") == "C":
            rel = _ask_pose(prompt, f"  {cell['label']}: the truck's C pose in its B pose ({setup['pair']['b_label']}),"
                                    " base_link origin's floor point, by floor tape, 'x y yaw' (m m deg, x forward,"
                                    " y left), or Enter if not taped")
            setup["pair"]["t_b_from_c"] = rel
            if rel is None:
                print(f"warning: {cell['label']}: no B-C relative pose recorded; the operate path cannot judge "
                      f"pair {cell['pair_id']!r}", flush=True)
        out = out_root / f"{cell['label']}_{stream['width']}"
        write_capture(out, grab(frames), device, setup, warmup_s=warmup_s)
        saved.append(out)
    return saved


def _intrinsics(profile) -> dict:
    intr = profile.as_video_stream_profile().get_intrinsics()
    return {"fx": intr.fx, "fy": intr.fy, "ppx": intr.ppx, "ppy": intr.ppy, "model": str(intr.model),
            "coeffs": list(intr.coeffs)}


@contextlib.contextmanager
def open_camera(args, width: int, height: int, rs=None):
    """Open, configure and warm up the D435i once; yield (grab, device).

    The device is chosen and its per-serial lock taken before anything is written or started, and the pipeline is
    started on that serial (P3 design 2.1: pipeline.start() alone would pick a device after the fact). The lock is
    released exactly when nothing streams: a stop that raised keeps it until the process ends."""
    if rs is None:
        import pyrealsense2 as rs

    from forklift_core.sensors.device_lock import DeviceLock

    serial = _choose_serial(rs, args.serial)
    lock = DeviceLock(serial).acquire()
    quiet = True
    try:
        pipeline, config = rs.pipeline(), rs.config()
        config.enable_device(serial)
        config.enable_stream(rs.stream.depth, width, height, rs.format.z16, args.fps)
        if args.color:
            config.enable_stream(rs.stream.color, width, height, rs.format.rgb8, args.fps)
        align = rs.align(rs.stream.depth) if args.color else None  # colour onto the depth grid; depth unchanged
        quiet = False
        try:
            yield from _streaming(rs, pipeline, config, args, width, height, align)
        finally:
            pipeline.stop()  # also after a start that raised: it may have begun streaming
            quiet = True
    finally:
        if quiet:
            lock.release()


def _choose_serial(rs, wanted: str | None) -> str:
    """The camera to open: ``--serial`` if given (it must be connected); otherwise the only one connected. With more
    than one and no ``--serial`` the capture refuses rather than taking the first (it may not be the mounted camera,
    or not support the asked streams)."""
    serials = [str(d.get_info(rs.camera_info.serial_number)) for d in rs.context().query_devices()]
    if not serials:
        raise RuntimeError("no RealSense device found")
    if wanted is not None:
        if wanted not in serials:
            raise RuntimeError(f"RealSense {wanted} is not connected (found {', '.join(serials)})")
        return wanted
    if len(serials) > 1:
        raise RuntimeError(f"several RealSense devices ({', '.join(serials)}): pass --serial")
    return serials[0]


def _streaming(rs, pipeline, config, args, width: int, height: int, align):
    """Start the pipeline, set the options and warm up; yield (grab, device) once (the caller stops it)."""
    profile = pipeline.start(config)
    dev = profile.get_device()
    sensor = dev.first_depth_sensor()
    for name, value in (("visual_preset", args.preset), ("enable_auto_exposure", args.auto_exposure),
                        ("exposure", args.exposure), ("emitter_enabled", args.emitter),
                        ("laser_power", args.laser_power)):
        if value is not None:
            sensor.set_option(getattr(rs.option, name), value)
    end = time.monotonic() + args.warmup_s
    while time.monotonic() < end:
        pipeline.wait_for_frames()

    def grab(n: int) -> list[Frame]:
        for _ in range(5):  # drop what queued while the operator placed the pallet
            pipeline.poll_for_frames()
        out = []
        for _ in range(n):
            got = pipeline.wait_for_frames()
            raw = rgb = rgb_ts = rgb_domain = None
            if align is not None:
                color = got.get_color_frame()
                raw = np.asanyarray(color.get_data()).copy()  # before alignment: no holes where depth is 0
                rgb_ts, rgb_domain = float(color.get_timestamp()), str(color.get_frame_timestamp_domain())
                got = align.process(got)
                rgb = np.asanyarray(got.get_color_frame().get_data()).copy()
            depth = got.get_depth_frame()
            out.append(Frame(np.asanyarray(depth.get_data()).copy(), int(depth.get_frame_number()),
                             float(depth.get_timestamp()), str(depth.get_frame_timestamp_domain()), rgb, rgb_ts,
                             rgb_domain, raw))
        return out

    depth_profile = profile.get_stream(rs.stream.depth)
    options = {name: float(sensor.get_option(getattr(rs.option, name))) for name in OPTIONS
               if sensor.supports(getattr(rs.option, name))}
    device = {
        "name": dev.get_info(rs.camera_info.name),
        "serial_sha256": hashlib.sha256(dev.get_info(rs.camera_info.serial_number).encode()).hexdigest(),
        "firmware": dev.get_info(rs.camera_info.firmware_version), "sdk": rs.__version__,
        "depth_scale_m": float(sensor.get_depth_scale()),
        "stream": {"width": width, "height": height, "fps": args.fps, "format": "z16"},
        "intrinsics": _intrinsics(depth_profile),
        "options": options, "aligned_to_color": False, "color_aligned_to_depth": bool(args.color),
        "post_processing": [],
    }
    if args.color:
        color_profile = profile.get_stream(rs.stream.color)
        ext = depth_profile.get_extrinsics_to(color_profile)
        device["color_intrinsics"] = _intrinsics(color_profile)  # before alignment
        device["depth_to_color"] = {"rotation": list(ext.rotation), "translation_m": list(ext.translation)}
    yield grab, device


def _mount(args):
    return None if args.mount_xyz is None else {"xyz_m": args.mount_xyz, "rpy_rad": args.mount_rpy}


OPTICAL_TO_BODY = np.array(((0.0, 0.0, 1.0), (-1.0, 0.0, 0.0), (0.0, -1.0, 0.0)))  # recognition_rejudge's: x right, y down


def mount_from_depth(path: Path) -> tuple[list, list, bool, str]:
    """``--mount-from``: (xyz m, roll-pitch-yaw rad, rides_lift, serial) of base_link from the camera body out of the
    measured ``mount.base_from_optical`` in a depth.yaml (``real_calibrate.py camera-mount``), so the field types no
    numbers. The inverse of recognition_rejudge's ``R(rpy) @ OPTICAL_TO_BODY`` (rpy about fixed x, y, z). Refused unless
    measured with the serial of the camera it was measured on (``mount.record.serial``): the capture opens that one."""
    import yaml

    mount = (yaml.safe_load(Path(path).read_text()) or {}).get("mount") or {}
    if mount.get("measured") is not True or mount.get("base_from_optical") is None:
        raise ValueError(f"{path}: the mount is not measured -- run tools/real_calibrate.py camera-mount first")
    serial = (mount.get("record") or {}).get("serial")
    if not serial:
        raise ValueError(f"{path}: the measured mount names no camera (mount.record.serial) -- run camera-mount again")
    t = np.asarray(mount["base_from_optical"], float).reshape(4, 4)
    r = t[:3, :3] @ OPTICAL_TO_BODY.T
    rpy = [math.atan2(r[2, 1], r[2, 2]), -math.asin(max(-1.0, min(1.0, r[2, 0]))), math.atan2(r[1, 0], r[0, 0])]
    return ([round(float(v), 6) for v in t[:3, 3]], [round(v, 6) for v in rpy], bool(mount.get("rides_lift")),
            str(serial))


def capture(args, rs=None) -> None:
    with open_camera(args, args.width, args.height, rs=rs) as (grab, device):
        frames = grab(args.frames)
    roi = None if args.roi is None else [int(v) for v in args.roi.split(",")]
    setup = {"label": args.label, "distance_m": args.distance_m, "distance_method": args.distance_method,
             "surface": args.surface, "reference_flat": args.reference_flat, "roi": roi, "notes": args.notes}
    if args.mount_xyz is not None:
        setup["mount"] = _mount(args)
    if args.truth is not None:
        setup["truth"] = dict(zip(("x_m", "y_m", "yaw_deg"), args.truth, strict=True))
    write_capture(args.out / args.label, frames, device, setup, warmup_s=args.warmup_s)
    print(json.dumps({"saved": str(args.out / args.label), **frame_report(frames)}))


def _profile(text: str) -> tuple[int, int]:
    w, _, h = text.partition("x")
    return int(w), int(h)


def capture_cells(args) -> None:
    import yaml

    cells, head = load_cell_list(yaml.safe_load(args.cells.read_text()))
    profiles = args.profile or [(args.width, args.height)]
    for w, h in profiles:  # every cell list is checked before the camera opens
        check_cells(cells, width=w, height=h, distance_method=args.distance_method, mount=_mount(args), head=head)
    for w, h in profiles:
        if not pending_cells(cells, args.out, w, height=h, frames=args.frames, mount=_mount(args),
                             distance_method=args.distance_method, head=head):
            print(f"profile {w}x{h}: every cell already saved", flush=True)
            continue
        print(f"profile {w}x{h}: warming up {args.warmup_s:.0f} s", flush=True)
        with open_camera(args, w, h) as (grab, device):
            saved = run_cells(cells, grab, args.out, device, frames=args.frames,
                              distance_method=args.distance_method, mount=_mount(args), warmup_s=args.warmup_s,
                              prompt=_prompt, head=head)
        print(json.dumps({"profile": f"{w}x{h}", "saved": [str(p) for p in saved]}))


def main(argv=None):
    p = argparse.ArgumentParser()
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--label")
    p.add_argument("--distance-m", type=float, help="measured camera-to-surface distance")
    p.add_argument("--distance-method", required=True, help="e.g. 'laser rangefinder' or 'tape'")
    p.add_argument("--surface", help="wall, reference_flat, pallet_front, ...")
    p.add_argument("--cells", type=Path, help="batch mode: YAML list of cells (label, distance_m, surface, truth)")
    p.add_argument("--profile", type=_profile, action="append", metavar="WxH",
                   help="batch mode resolution, repeatable (default --width x --height)")
    p.add_argument("--reference-flat", action="store_true", help="the surface is a known-flat reference board")
    p.add_argument("--roi", default=None, help="x0,y0,x1,y1 of the measured surface in the depth image")
    p.add_argument("--frames", type=int, default=30)
    p.add_argument("--warmup-s", type=float, default=300.0)
    p.add_argument("--width", type=int, default=640)
    p.add_argument("--height", type=int, default=480)
    p.add_argument("--fps", type=int, default=30)
    p.add_argument("--serial", default=None,
                   help="the camera's serial number (needed when more than one RealSense is connected)")
    p.add_argument("--preset", type=float, default=None)
    p.add_argument("--auto-exposure", type=float, default=None)
    p.add_argument("--exposure", type=float, default=None)
    p.add_argument("--emitter", type=float, default=None)
    p.add_argument("--laser-power", type=float, default=None)
    p.add_argument("--notes", default="")
    p.add_argument("--color", action="store_true", help="save colour aligned to the depth grid with each frame")
    p.add_argument("--mount-xyz", type=float, nargs=3, metavar=("X", "Y", "Z"),
                   help="base_link from the camera body, metres (camera-mount)")
    p.add_argument("--mount-rpy", type=float, nargs=3, metavar=("R", "P", "Y"),
                   help="base_link from the camera body, radians (camera-mount)")
    p.add_argument("--truth", type=float, nargs=3, metavar=("X", "Y", "YAW_DEG"),
                   help="the pallet front centre in base_link by tape")
    p.add_argument("--mount-from", type=Path, default=None, metavar="DEPTH_YAML",
                   help="the mount out of a depth.yaml's measured camera-mount (instead of --mount-xyz/--mount-rpy)")
    args = p.parse_args(argv)
    if args.frames < 1:
        p.error("--frames must be at least 1")
    if (args.mount_xyz is None) != (args.mount_rpy is None):
        p.error("--mount-xyz and --mount-rpy go together")
    if args.mount_from is not None:
        if args.mount_xyz is not None:
            p.error("--mount-from or --mount-xyz/--mount-rpy, not both")
        try:
            args.mount_xyz, args.mount_rpy, rides, serial = mount_from_depth(args.mount_from)
        except (OSError, ValueError, KeyError) as exc:
            p.error(str(exc))
        if args.serial is not None and args.serial != serial:
            p.error(f"--serial {args.serial} is not the camera the mount was measured on ({serial})")
        args.serial = serial  # opening any other camera is refused before it warms up
        print(f"mount from {args.mount_from} (camera {serial}): xyz {args.mount_xyz} rpy {args.mount_rpy}"
              + (" -- the camera rides the lift: keep the lift where camera-mount measured it" if rides else ""),
              flush=True)
    if args.cells is not None:
        if any(v is not None for v in (args.label, args.distance_m, args.surface, args.truth, args.roi)):
            p.error("--cells takes label, distance, surface, truth and roi from the cell list")
        return capture_cells(args)
    if args.label is None or args.distance_m is None or args.surface is None:
        p.error("--label, --distance-m and --surface are needed without --cells")
    check_setup({"label": args.label, "distance_m": args.distance_m, "distance_method": args.distance_method,
                 "surface": args.surface,
                 "mount": _mount(args),
                 "truth": None if args.truth is None else dict(zip(("x_m", "y_m", "yaw_deg"), args.truth, strict=True))},
                width=args.width, height=args.height)  # before the camera warms up
    capture(args)


if __name__ == "__main__":
    sys.exit(main())
