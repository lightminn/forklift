"""The planned paths and the destination rings, drawn into the video frames and never into the scene
(docs/plans/2026-11-14-path-display-perception-leak.md 2).

A display prim in the stage is seen by every camera, the perception cameras included (#509 3: the planned-path line
changed the near capture's depth), and Isaac 5.1 offers no per-render-product exclusion. So by default (``overlay``)
the runner keeps the display here and every video sink projects it onto its own copy of the frame. The state is module
level on purpose: ``run()`` binds no new name that ``drive()`` would read, so a boundary replay of an older record finds
nothing missing; a replay's Isaac adapters never call ``add_path``, so the list stays empty and nothing here reads a
camera. Camera poses and intrinsics come from the Isaac camera objects, which are not recording proxies.

Modes (``--path-display``): ``overlay`` (default), ``off`` (no display at all), and two diagnostic modes reachable only
with the environment variable ``FORKLIFT_PATH_DISPLAY_DIAGNOSTIC``: ``stage`` (the display prims as before the fix, to
reproduce older records) and ``both`` (prims and overlay, to measure how the two line up). A record carries the mode as
``arguments.path_display``, except ``stage``, which records nothing, as every record before the fix.
"""

from __future__ import annotations

import os
from dataclasses import dataclass

import numpy as np

MODES = ("overlay", "stage", "off")
DIAGNOSTIC_ENV = "FORKLIFT_PATH_DISPLAY_DIAGNOSTIC"
DIAGNOSTIC_VALUES = ("stage", "both")
LINE_Z_M = 0.012  # as the BasisCurves were (scene.add_path_display)
RING_Z_M = 0.006  # as the destination ring was (scene.add_destination)
RING_RADIUS_M = 0.63  # the middle of the ring's 0.59-0.67 m band
RING_SEGMENTS = 96
NEAR_M = 0.05
MAX_POINTS = 200  # live_runtime.PlanFeed._thin's cap
HISTORY = 256  # physics steps of pose history per moving camera (about 2 s at 120 Hz)

_items: dict[str, dict] = {}
_intrinsics: dict[str, tuple] = {}
_moving: dict[str, object] = {}
_history: dict[str, list] = {}
_clock = {"fn": None}
_contrast = {"on": False}
_pixel_lag = {"s": 0.0}
_stats = {"compose_failures": 0, "note_failures": 0, "clock_mismatches": 0, "last_error": None}
_events = {"path": None, "origin": None, "pending": []}
EVENT_SCHEMA = "path_display/1"
TIME_AXIS = "world.current_time - initial_time"  # the live camera frames' stamp_sim_s axis (rendering_time - initial)
WARN_EVERY = 100  # a repeated warning is printed the first time and every WARN_EVERY-th time after
CONTRAST_COLOUR = (255, 0, 255)  # the overlay under the diagnostic "both": 1 px magenta over the rendered prims


@dataclass(frozen=True)
class Intrinsics:
    fx: float
    fy: float
    cx: float
    cy: float


def reset() -> None:
    """Forget every line, camera and pose (a new run, a test)."""
    _items.clear()
    _intrinsics.clear()
    _moving.clear()
    _history.clear()
    _clock["fn"] = None
    _contrast["on"] = False
    _pixel_lag["s"] = 0.0
    _stats.update(compose_failures=0, note_failures=0, clock_mismatches=0, last_error=None, event_failures=0)
    _events.update(path=None, origin=None, pending=[])


def start_event_log(path, mode: str, pixel_lag_s: float) -> None:
    """``path`` (JSON lines) receives a header now and one ``display`` row each time a line is drawn or replaced
    (path display follow-up, the console's S4: which path was on screen at which time). The rows' ``time_s`` is on the
    live frames' axis (TIME_AXIS); rows made before drive() sets the origin wait for it. Only overlay and both draw, so
    off and stage leave the header alone."""
    _events.update(path=None, origin=None, pending=[])
    _write_event({"t": "header", "schema": EVENT_SCHEMA, "mode": mode, "pixel_lag_s": float(pixel_lag_s),
                  "time_axis": TIME_AXIS, "line_width_px_at_1280": line_width(1280)}, path)
    _events["path"] = path


def set_time_origin(initial_time_s: float) -> None:
    """drive()'s ``initial_time`` (the run's sim time at the hand-over): rows waiting for it are written now."""
    _events["origin"] = float(initial_time_s)
    pending, _events["pending"] = _events["pending"], []
    for row in pending:
        _emit(row)


def close_event_log() -> None:
    """Rows still waiting for an origin (a run that never reached drive's start) are written with time_s null."""
    pending, _events["pending"] = _events["pending"], []
    for row in pending:
        _write_event({**{k: v for k, v in row.items() if k != "clock_s"}, "time_s": None}, _events["path"])


def _write_event(row: dict, path) -> None:
    if path is None:
        return
    try:
        import json

        with open(path, "a") as f:
            f.write(json.dumps(row) + "\n")
    except Exception as exc:  # a display record never stops the run
        _stats["event_failures"] = _stats.get("event_failures", 0) + 1
        _stats["last_error"] = f"event log: {type(exc).__name__}: {exc}"
        _warn("event_failures", _stats["last_error"])


def _emit(row: dict) -> None:
    clock_s = row.pop("clock_s")
    row["time_s"] = None if clock_s is None else clock_s - _events["origin"]
    _write_event(row, _events["path"])


def _log_display(name: str, item: dict, kind: str) -> None:
    if _events["path"] is None:
        return
    try:
        clock_s = None if _clock["fn"] is None else float(_clock["fn"]())
    except Exception:
        clock_s = None
    row = {"t": "display", "clock_s": clock_s, "name": name, "kind": kind,
           "colour": [round(c / 255, 6) for c in item["colour"]], "width_scale": item["width"],
           "closed": item["closed"], "points": np.round(item["points"], 4).tolist()}
    if _events["origin"] is None:
        _events["pending"].append(row)
    else:
        _emit(row)


def set_pixel_lag(seconds: float) -> None:
    """How far a frame's pixels trail its ``rendering_time`` (sim s): a moving camera's line is drawn from the pose at
    ``rendering_time - seconds``. 0 (default) draws from the render time itself; the live console's measured pixel lag
    (11 physics steps, ``--live-camera-pixel-lag-s``) is the candidate, to be set from the console's S4 measurement."""
    seconds = float(seconds)
    if not (np.isfinite(seconds) and seconds >= 0.0):
        raise ValueError(f"pixel lag must be finite and >= 0, not {seconds}")
    _pixel_lag["s"] = seconds


def stats() -> dict:
    """The run's overlay failures and clock mismatches (written beside the result, never into the run's state)."""
    return {**_stats, "pixel_lag_s": _pixel_lag["s"], "event_rows_pending": len(_events["pending"])}


def _warn(kind: str, message: str) -> None:
    """A warning on stderr, the first time and every WARN_EVERY-th time of its kind (a display fault never stops a
    run: plan 2026-11-14-path-display-perception-leak follow-up)."""
    import sys

    n = _stats[kind]
    if n == 1 or n % WARN_EVERY == 0:
        print(f"PATH_OVERLAY_WARN {kind} #{n}: {message}", file=sys.stderr, flush=True)


def _timer(name: str):
    """The live console's step timers (forklift_core.perf.TIMERS) when importable, else a no-op."""
    try:
        from forklift_core.perf import TIMERS
    except ImportError:
        from contextlib import nullcontext

        return nullcontext()
    return TIMERS.region(name)


def set_contrast(on: bool) -> None:
    """Draw every line 1 px wide in CONTRAST_COLOUR (the diagnostic "both", whose rendered prims keep their colours),
    so the alignment of overlay and render can be measured in the frames."""
    _contrast["on"] = bool(on)


def set_clock(fn) -> None:
    """The simulation clock note_moving stamps poses with: the one a camera frame's ``rendering_time`` is on
    (isaacsim.core.nodes' sim time), so a frame can be matched to the pose it was rendered at."""
    _clock["fn"] = fn


def isaac_sim_clock():
    """isaacsim.core.nodes' sim time, the clock of Camera.get_current_frame()["rendering_time"] (None outside Isaac)."""
    try:
        from isaacsim.core.nodes.bindings import _isaacsim_core_nodes
    except ImportError:
        return None
    interface = _isaacsim_core_nodes.acquire_interface()
    return interface.get_sim_time


def effective_mode(cli_mode: str, environ=None) -> str:
    """The mode a run uses: the command line's, unless the diagnostic variable names ``stage`` or ``both``.
    ``stage`` on the command line without the variable is refused (diagnostic only, never in an operating or
    evaluation run)."""
    environ = os.environ if environ is None else environ
    diagnostic = environ.get(DIAGNOSTIC_ENV)
    if diagnostic is not None and diagnostic not in DIAGNOSTIC_VALUES:
        raise ValueError(f"{DIAGNOSTIC_ENV} is one of {', '.join(DIAGNOSTIC_VALUES)}, not {diagnostic!r}")
    if cli_mode not in MODES:
        raise ValueError(f"--path-display is one of {', '.join(MODES)}, not {cli_mode!r}")
    if cli_mode == "stage" and diagnostic != "stage":
        raise ValueError(f"--path-display stage is diagnostic only (it puts the display line into the perception "
                         f"cameras' renders, #509): it needs {DIAGNOSTIC_ENV}=stage")
    return diagnostic or cli_mode


def draws_stage(mode: str) -> bool:
    return mode in ("stage", "both")


def draws_overlay(mode: str) -> bool:
    return mode in ("overlay", "both")


def recorded_value(mode: str):
    """``arguments.path_display`` in a record: nothing for ``stage`` (as every record before the fix), else the mode."""
    return None if mode == "stage" else mode


def empty() -> bool:
    return not _items


def items() -> dict:
    return _items


def thin(points: np.ndarray, max_points: int = MAX_POINTS) -> np.ndarray:
    """At most ``max_points`` of ``points``, evenly by index, both ends kept."""
    points = np.asarray(points, dtype=float)
    if len(points) <= max_points:
        return points
    keep = np.unique(np.round(np.linspace(0, len(points) - 1, max_points)).astype(int))
    return points[keep]


def _colour255(colour) -> tuple:
    return tuple(int(round(255 * min(max(float(c), 0.0), 1.0))) for c in colour)


def add_path(name: str, poses, colour) -> None:
    """A planned path (poses of x, y[, ...]) under ``name``, replacing that name's earlier line."""
    xy = np.array([(float(p[0]), float(p[1])) for p in poses], dtype=float).reshape(-1, 2)
    points = np.column_stack([xy, np.full(len(xy), LINE_Z_M)])
    _items[name] = {"points": thin(points), "colour": _colour255(colour), "closed": False, "width": 1.0}
    _log_display(name, _items[name], "path")


def add_ring(name: str, x_m: float, y_m: float, colour, lift_m: float = 0.0) -> None:
    """A destination ring at (x, y), drawn as its middle circle, twice as wide as a path (``lift_m`` above the
    floor: a raised drop's surface)."""
    a = np.linspace(0.0, 2 * np.pi, RING_SEGMENTS, endpoint=False)
    points = np.column_stack([x_m + RING_RADIUS_M * np.cos(a), y_m + RING_RADIUS_M * np.sin(a),
                              np.full(len(a), RING_Z_M + float(lift_m))])
    _items[name] = {"points": points, "colour": _colour255(colour), "closed": True, "width": 2.0}
    _log_display(name, _items[name], "ring")


def quaternion_wxyz_from_matrix(r: np.ndarray) -> np.ndarray:
    r = np.asarray(r, dtype=float)
    w = np.sqrt(max(0.0, 1.0 + r[0, 0] + r[1, 1] + r[2, 2])) / 2
    x = np.sqrt(max(0.0, 1.0 + r[0, 0] - r[1, 1] - r[2, 2])) / 2
    y = np.sqrt(max(0.0, 1.0 - r[0, 0] + r[1, 1] - r[2, 2])) / 2
    z = np.sqrt(max(0.0, 1.0 - r[0, 0] - r[1, 1] + r[2, 2])) / 2
    x = np.copysign(x, r[2, 1] - r[1, 2])
    y = np.copysign(y, r[0, 2] - r[2, 0])
    z = np.copysign(z, r[1, 0] - r[0, 1])
    q = np.array([w, x, y, z])
    return q / np.linalg.norm(q)


def matrix_from_quaternion_wxyz(q) -> np.ndarray:
    w, x, y, z = np.asarray(q, dtype=float) / np.linalg.norm(q)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])


def project_polyline(points_world, position, quaternion_wxyz, k: Intrinsics, closed: bool = False) -> list:
    """Pixel runs of a world polyline seen by a camera at ``position`` with ROS optical axes ``quaternion_wxyz``
    (camera to world; z forward, x right, y down). Every segment is cut at the plane z = NEAR_M; a polyline that
    passes behind it splits into several runs."""
    pts = np.asarray(points_world, dtype=float)
    if closed and len(pts) > 1:
        pts = np.vstack([pts, pts[:1]])
    if len(pts) < 2:
        return []
    r = matrix_from_quaternion_wxyz(quaternion_wxyz)
    cam = (pts - np.asarray(position, dtype=float)) @ r  # world -> camera: R^T (p - t), row form
    runs, run = [], []

    def pix(p):
        return (k.fx * p[0] / p[2] + k.cx, k.fy * p[1] / p[2] + k.cy)

    for a, b in zip(cam[:-1], cam[1:]):
        za, zb = a[2], b[2]
        if za < NEAR_M and zb < NEAR_M:
            if len(run) > 1:
                runs.append(run)
            run = []
            continue
        if za < NEAR_M:  # enters: start at the plane
            a = a + (b - a) * (NEAR_M - za) / (zb - za)
        elif zb < NEAR_M:  # leaves: end at the plane
            b = a + (b - a) * (NEAR_M - za) / (zb - za)
        if not run:
            run = [pix(a)]
        run.append(pix(b))
        if zb < NEAR_M:
            if len(run) > 1:
                runs.append(run)
            run = []
    if len(run) > 1:
        runs.append(run)
    return runs


def line_width(image_width: int) -> int:
    """3 px at 1280 px across, in proportion, at least 1 px."""
    return max(1, int(round(3 * image_width / 1280)))


def _camera_key(camera) -> str:
    return str(getattr(camera, "prim_path", id(camera)))


def _intrinsics_for(camera, width: int, height: int) -> Intrinsics:
    key = _camera_key(camera)
    if key not in _intrinsics:
        k = np.asarray(camera.get_intrinsics_matrix(), dtype=float)
        _intrinsics[key] = (float(k[0, 0]), float(k[1, 1]), float(k[0, 2]), float(k[1, 2]),
                            tuple(int(v) for v in camera.get_resolution()))
    fx, fy, cx, cy, (res_w, res_h) = _intrinsics[key]
    sx, sy = width / res_w, height / res_h  # an image sent smaller than the camera renders (the live stream)
    return Intrinsics(fx * sx, fy * sy, cx * sx, cy * sy)


def register_moving(camera) -> None:
    """A camera that moves during the run (chase, robot, live): its pose is kept per physics step (note_moving), so
    a frame rendered some steps before it is written is drawn from the pose it was rendered at."""
    key = _camera_key(camera)
    _moving[key] = camera
    _history.pop(key, None)  # a (re-)registered camera starts a fresh history


def note_moving(time_s: float | None = None) -> None:
    """Keep every moving camera's pose at this physics step (nothing while there is no line to draw, or without a
    clock when no time is given)."""
    if not _items or not _moving:
        return
    if time_s is None and _clock["fn"] is None:
        return
    try:  # the timer inside: a display fault never stops the run, the timer's own included
        with _timer("overlay.note_moving"):
            if time_s is None:
                time_s = _clock["fn"]()
            for key, camera in _moving.items():
                position, q = camera.get_world_pose(camera_axes="ros")
                h = _history.setdefault(key, [])
                if h and float(time_s) < h[-1][0]:  # the clock went back (a reset, a new epoch): old poses mean nothing
                    h.clear()
                h.append((float(time_s), np.asarray(position, dtype=float), np.asarray(q, dtype=float)))
                if len(h) > HISTORY:
                    del h[: len(h) - HISTORY]
    except Exception as exc:
        _stats["note_failures"] += 1
        _stats["last_error"] = f"note_moving: {type(exc).__name__}: {exc}"
        _warn("note_failures", _stats["last_error"])


def pose_history_span_s(camera) -> float:
    h = _history.get(_camera_key(camera)) or []
    return h[-1][0] - h[0][0] if h else 0.0


CLOCK_SLACK_S = 0.05  # how far outside the kept poses a frame time may fall before it counts as another clock


def _pose_at(camera, frame_time_s):
    """The camera's pose for a frame: from the kept history at ``frame_time_s - pixel lag`` when the camera is a
    moving one with history, else its current pose. A frame time outside the history (by more than CLOCK_SLACK_S)
    means the frame and the history are not on one clock: that is counted and warned, and the current pose drawn,
    rather than silently taking the history's nearest end."""
    key = _camera_key(camera)
    h = _history.get(key) if frame_time_s is not None and key in _moving else None  # fixed cameras: no history
    if h:
        t = float(frame_time_s) - _pixel_lag["s"]
        if h[0][0] - CLOCK_SLACK_S <= t <= h[-1][0] + CLOCK_SLACK_S:
            times = np.array([e[0] for e in h])
            i = int(np.argmin(np.abs(times - t)))
            return h[i][1], h[i][2]
        _stats["clock_mismatches"] += 1
        _warn("clock_mismatches", f"{_camera_key(camera)}: frame time {t:.3f} s outside the kept poses "
                                  f"{h[0][0]:.3f}-{h[-1][0]:.3f} s (not one clock?)")
    return camera.get_world_pose(camera_axes="ros")


def compose(rgb, camera, *, frame_time_s: float | None = None):
    """``rgb`` with every line drawn, on a copy; ``rgb`` itself when there is nothing to draw or no frame (nothing is
    read then). ``frame_time_s``: the frame's render time, for a moving camera's kept pose."""
    if rgb is None or not _items or camera is None:
        return rgb
    try:  # the timer inside: a display fault skips this frame's lines, never the run (live after_step)
        with _timer("overlay.compose"):
            return _compose(rgb, camera, frame_time_s)
    except Exception as exc:
        _stats["compose_failures"] += 1
        _stats["last_error"] = f"compose {_camera_key(camera)}: {type(exc).__name__}: {exc}"
        _warn("compose_failures", _stats["last_error"])
        return rgb


def _compose(rgb, camera, frame_time_s):
    import cv2

    out = np.array(rgb[:, :, :3], dtype=np.uint8, copy=True)
    height, width = out.shape[:2]
    k = _intrinsics_for(camera, width, height)
    position, q = _pose_at(camera, frame_time_s)
    base = line_width(width)
    for item in _items.values():
        colour = CONTRAST_COLOUR if _contrast["on"] else item["colour"]
        thickness = 1 if _contrast["on"] else max(1, int(round(base * item["width"])))
        line_type = cv2.LINE_8 if _contrast["on"] else cv2.LINE_AA  # exact colour pixels to measure by
        for run in project_polyline(item["points"], position, q, k, closed=item["closed"]):
            pts = np.round(np.asarray(run)).clip(-1e5, 1e5).astype(np.int32).reshape(-1, 1, 2)
            cv2.polylines(out, [pts], False, colour, thickness, line_type)
    return out


__all__ = [
    "MODES", "DIAGNOSTIC_ENV", "LINE_Z_M", "RING_Z_M", "RING_RADIUS_M", "NEAR_M", "MAX_POINTS", "Intrinsics",
    "reset", "effective_mode", "draws_stage", "draws_overlay", "recorded_value", "empty", "items", "thin",
    "add_path", "add_ring", "project_polyline", "line_width", "register_moving", "note_moving",
    "pose_history_span_s", "compose", "set_clock", "set_contrast", "CONTRAST_COLOUR", "isaac_sim_clock",
    "quaternion_wxyz_from_matrix", "set_pixel_lag", "stats", "CLOCK_SLACK_S", "start_event_log",
    "set_time_origin", "close_event_log", "EVENT_SCHEMA", "TIME_AXIS",
    "matrix_from_quaternion_wxyz",
]
