"""A raised-surface job in the batch runner (docs/plans/2026-12-03-lift-height-surfaces.md 2, 3, 4, 7), Isaac-free.

The runner freezes the job's ``LiftPlan`` here before Isaac starts: the pick and drop heights come only from the scene's
named supports (``scene_file.SceneFile.surface_heights``), the fork blades, stroke and carriage mass from the chassis
URDF, the pocket band from the pallet geometry, the load from the run's resolved pallet mass and the site table.
A floor job (no surfaces, or both on the floor) freezes nothing: the runner and the core keep today's path, byte for
byte. The combinations stage 1 does not support are refused here too (plan 7).

The rest are the core's runner hooks for a raised job, as pure functions of truth the runner reads: the blade tips'
distance outside the pallet's entry face, the 3D fork-pallet clearance (the existing 15-axis box check, searched for
the largest clearance it still passes), the truth support evidence, the forks' load from the physics contact pairs,
the pallet's tilt and the loaded pallet's height on the forks.
"""
from __future__ import annotations

import math
from dataclasses import asdict
from pathlib import Path
from typing import Callable, Iterable

import numpy as np

from forklift_core.mission import lift_plan as LP

# scene.configure_drives: the Isaac lift drive's stiffness (N/m) -- the sag model's spring. One constant, read there.
LIFT_DRIVE_STIFFNESS_N_PER_M = 4000.0
LIFT_END_MARGIN_M = 0.01  # plan 2.1 e: an automatic target keeps this far off the stroke's end
SUPPORT_ROOT = "/World/Supports"  # the Isaac prims of the scene's supports
PALLET_ROOT = "/World/Pallet"
CARRIAGE_BODY = "/World/Forklift/fork_carriage"  # the blades' rigid body
ROBOT_ROOT = "/World/Forklift"
SUPPORT_EVIDENCE_TOL_M = 0.02  # plan 3.3: which surface (0 or 0.14) the pallet stands on
LOADED_REL_Z_TOL_M = 0.02  # plan 2.4: the loaded pallet's bottom against lift - (c - t0)
RING_LIFT_M = 0.006  # plan 4.1: the destination ring drawn this far above the drop surface


class RaisedJobRefused(ValueError):
    """A raised job refused before Isaac: ``reason`` is the result's word (plan 2.2, 7)."""

    def __init__(self, reason: str, detail: dict | None = None):
        super().__init__(reason if not detail else f"{reason}: {detail}")
        self.reason = reason
        self.detail = dict(detail or {})


def read_lift_geometry(forklift_urdf: Path) -> tuple[LP.LiftGeometry, float]:
    """(the blades at lift 0 and the stroke, the carriage link's mass) from the chassis URDF: the two
    ``*_fork_collision`` boxes' bottom and top (base_link sits on the floor), the ``fork_lift`` limit, the
    ``fork_carriage`` inertial mass (blades included)."""
    import xml.etree.ElementTree as ET

    from insertion_geometry import _base_position_m, _boxes

    truck = ET.parse(forklift_urdf).getroot()
    carriage = _base_position_m(truck, "fork_lift")
    link = truck.find("link[@name='fork_carriage']")
    joint = truck.find("joint[@name='fork_lift']")
    if link is None or joint is None or joint.find("limit") is None:
        raise ValueError("the chassis URDF has no fork_carriage link or fork_lift limit")
    blades = [(float(carriage[2] + c[2] - h[2]), float(carriage[2] + c[2] + h[2]))
              for name, c, h in _boxes(link) if name.endswith("_fork_collision")]
    if len(blades) != 2 or len({(round(b[0], 9), round(b[1], 9)) for b in blades}) != 1:
        raise ValueError(f"expected two level fork blades, got {blades}")
    lower, upper = float(joint.find("limit").get("lower", "nan")), float(joint.find("limit").get("upper", "nan"))
    mass = link.find("inertial/mass")
    carriage_kg = float("nan") if mass is None else float(mass.get("value", "nan"))
    if not (lower == 0.0 and math.isfinite(upper) and upper > 0.0 and math.isfinite(carriage_kg) and carriage_kg > 0):
        raise ValueError(f"fork_lift limit {lower}..{upper} or carriage mass {carriage_kg} unusable")
    return LP.LiftGeometry(blade_bottom_m=blades[0][0], blade_top_m=blades[0][1], stroke_m=upper,
                           end_margin_m=LIFT_END_MARGIN_M), carriage_kg


def combination_refusal(args) -> str | None:
    """Plan 7: the first stage-1 combination a raised job refuses before Isaac, else None. A perception pose waits for
    A2b's support evidence (``surface_unsupported:perception``) -- stage 1 runs it only after that lands."""
    if getattr(args, "live", False):
        return "surface_unsupported:live"
    if getattr(args, "session", False):
        return "surface_unsupported:session"
    if getattr(args, "near_tracking", False):
        return "surface_unsupported:near_tracking"
    if getattr(args, "pocket_check", False):
        return "surface_unsupported:pocket_check"
    if getattr(args, "bottom_deck_check", "off") in ("on", "structure"):
        return "surface_unsupported:bottom_deck"
    if getattr(args, "mission_commands", None) is not None or getattr(args, "estop_probe", None) is not None:
        return "surface_unsupported:scheduled_commands"
    if getattr(args, "use_perception", False):
        if getattr(args, "recognition", "off") != "far":
            return "surface_unsupported:no_far_recognition"
        if getattr(args, "slam_feedback", None) is not None and getattr(args, "near_capture_expected", "off") != "on":
            return "surface_unsupported:near_unexpected"
        return "surface_unsupported:perception"
    return None


def freeze(args, settings: dict, scene, *, site_loads: Path, load_mass: Callable) -> tuple:
    """(LiftPlan, record) of a raised job, or (None, None) for a floor job; RaisedJobRefused before Isaac.

    ``scene`` is the loaded scene file (None: not a scene run); ``load_mass(site_path, shape, setting_kg=,
    engine_kg=)`` is the runner's ``loaded_lift_mass_kg`` (the same mass a loaded hold uses; no engine body yet)."""
    if scene is None:
        return None, None
    pick_m, drop_m = scene.surface_heights()
    if pick_m == 0.0 and drop_m == 0.0:
        return None, None
    why = combination_refusal(args)
    if why is not None:
        raise RaisedJobRefused(why)
    geometry, carriage_kg = read_lift_geometry(args.forklift_urdf)
    pallet = args.pallet_geometry_loaded
    band = LP.PocketBand(floor_m=float(pallet.deck_bottom_m),
                         ceiling_m=float(pallet.deck_bottom_m + pallet.block_height_m))
    sag = LP.SagModel(carriage_kg=carriage_kg, stiffness_n_per_m=LIFT_DRIVE_STIFFNESS_N_PER_M)
    shape = Path(args.pallet_geometry).stem.replace("pallet_geometry_", "")
    load_kg, load_why = load_mass(site_loads, shape, setting_kg=float(settings["pallet_mass_kg"]), engine_kg=None)
    try:
        plan = LP.plan_lift(pick_m, drop_m, geometry=geometry, band=band, load_kg=load_kg, sag=sag,
                            base_carry_m=float(settings["lift_target_m"]))
    except LP.LiftPlanRefused as exc:
        raise RaisedJobRefused(exc.reason, exc.detail) from exc

    def source(which):
        support = scene.support_for(which)
        return "floor" if support is None else f"scene_support:{support.name}"

    record = {"pick_surface_m": pick_m, "pick_source": source("pick"), "drop_surface_m": drop_m,
              "drop_source": source("drop"), "shape": shape, "load_kg": float(load_kg), "load": load_why,
              "geometry": asdict(geometry), "band": asdict(band), "sag": asdict(sag), "plan": asdict(plan),
              # the supports Isaac builds and the runner checks the body against (plan 4.1)
              "supports": [{"name": s_.name, "x_m": s_.rectangle.x_m, "y_m": s_.rectangle.y_m,
                            "length_m": s_.rectangle.length_m, "width_m": s_.rectangle.width_m,
                            "yaw_rad": s_.rectangle.yaw_rad, "top_m": s_.top_m} for s_ in scene.supports],
              "pick_support": None if scene.support_for("pick") is None else scene.support_for("pick").name,
              "drop_support": None if scene.support_for("drop") is None else scene.support_for("drop").name}
    return plan, record


# ---- the core's hooks, as functions of the truth the runner reads ----

def _rotation_wxyz(q) -> np.ndarray:
    w, x, y, z = (float(v) for v in q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def tilt_rad(q_wxyz) -> float:
    """The angle between a body's z axis and the world's: its roll/pitch magnitude."""
    return float(math.acos(max(-1.0, min(1.0, _rotation_wxyz(q_wxyz)[2, 2]))))


def yaw_quaternion(yaw: float) -> tuple:
    return (math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2))


def tips_outside_face_m(base_xy, base_yaw: float, blades: Iterable, pallet_xy, pallet_yaw: float,
                        pallet_depth_m: float) -> float:
    """How far both blade tips are outside the pallet's entry face (the face on the truck's side), the nearer tip's
    distance: positive outside, negative inside. ``blades``: base-frame (x0, x1, y0, y1) of each blade
    (insertion_geometry.read_fork_blades_m); the tip is each blade's x1 edge, both corners."""
    c, s = math.cos(base_yaw), math.sin(base_yaw)
    pc, ps = math.cos(pallet_yaw), math.sin(pallet_yaw)

    def along(p):  # the pallet frame's x of a world point
        return (p[0] - pallet_xy[0]) * pc + (p[1] - pallet_xy[1]) * ps

    side = 1.0 if along(base_xy) >= 0.0 else -1.0  # the entry face is on the truck's side
    out = []
    for x0, x1, y0, y1 in blades:
        for y in (y0, y1):
            p = (base_xy[0] + c * x1 - s * y, base_xy[1] + s * x1 + c * y)
            out.append(side * along(p) - pallet_depth_m / 2)
    return float(min(out))


def clearance_m(touches: Callable[[float], bool], *, high_m: float = 0.05, tol_m: float = 0.00025) -> float:
    """The largest clearance at which ``touches(clearance)`` (the box check inflated by it) still finds nothing, to
    ``tol_m``; ``high_m`` when even that is clear; 0.0 when the boxes already touch. Monotone in the clearance."""
    if touches(0.0):
        return 0.0
    if not touches(high_m):
        return float(high_m)
    lo, hi = 0.0, float(high_m)
    while hi - lo > tol_m:
        mid = (lo + hi) / 2
        lo, hi = (lo, mid) if touches(mid) else (mid, hi)
    return float(lo)


def sweep_poses(rear_poses, rear_axle_x_m: float, step_m: float = 0.005) -> list:
    """base_link (x, y, yaw) along a rear-axle path, every ``step_m`` (both ends kept): the insertion's sweep."""
    poses = np.asarray(rear_poses, dtype=float)
    out = []
    for a, b in zip(poses[:-1], poses[1:]):
        n = max(1, int(math.ceil(float(np.hypot(*(b[:2] - a[:2]))) / step_m)))
        for k in range(n):
            f = k / n
            yaw = a[2] + f * math.atan2(math.sin(b[2] - a[2]), math.cos(b[2] - a[2]))
            out.append((a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]), yaw))
    out.append(tuple(poses[-1]))
    # base_link = rear axle - rotation(yaw) (rear_axle_x, 0): the axle sits behind base_link (x < 0)
    return [(x - rear_axle_x_m * math.cos(yaw), y - rear_axle_x_m * math.sin(yaw), yaw) for x, y, yaw in out]


def support_evidence(pallet_xyz, surface_m: float, support_rect=None) -> str | None:
    """Truth support evidence at the insertion entry (plan 3.3, truth mode): the pallet's bottom within 0.02 of the
    pick surface and, on a support, its centre over that support's rectangle; else ``support_mismatch``."""
    x, y, z = (float(v) for v in pallet_xyz)
    if not abs(z - float(surface_m)) < SUPPORT_EVIDENCE_TOL_M:
        return "support_mismatch"
    if support_rect is not None:
        c, s = math.cos(support_rect.yaw_rad), math.sin(support_rect.yaw_rad)
        u = (x - support_rect.x_m) * c + (y - support_rect.y_m) * s
        v = -(x - support_rect.x_m) * s + (y - support_rect.y_m) * c
        if not (abs(u) <= support_rect.length_m / 2 and abs(v) <= support_rect.width_m / 2):
            return "support_mismatch"
    return None


def _under(path: str, root: str) -> bool:
    return path == root or path.startswith(root + "/")


def fork_load_state(pairs, *, pallet_root: str = PALLET_ROOT) -> str:
    """Plan 2.5: what bears the pallet by this physics step's contact pairs -- ``loaded`` (it touches the carriage and
    nothing outside the truck), ``empty`` (something outside the truck -- a support, the floor whatever its prim is
    called, a wall -- and not the carriage), else ``unknown`` (both: a load transfer; neither; or an unreadable
    report, ``pairs`` None). Another truck body touching the pallet decides neither way."""
    if pairs is None:
        return "unknown"
    carriage = held = False
    for a, b in pairs:
        a, b = str(a), str(b)
        if _under(b, pallet_root):
            a, b = b, a
        if not _under(a, pallet_root) or _under(b, pallet_root):
            continue
        if _under(b, CARRIAGE_BODY):
            carriage = True
        elif not _under(b, ROBOT_ROOT):
            held = True
    if carriage and not held:
        return "loaded"
    if held and not carriage:
        return "empty"
    return "unknown"


def support_truck_pairs(pairs, *, supports_root: str = SUPPORT_ROOT) -> set:
    """Plan 4.1: (truck body, support) of each contact between a support and the truck (pass condition: none)."""
    out = set()
    for a, b in pairs or ():
        a, b = str(a), str(b)
        if _under(b, supports_root):
            a, b = b, a
        if _under(a, supports_root) and _under(b, ROBOT_ROOT):
            out.add((b, a))
    return out


def loaded_on_forks(pallet_z: float, lift_m: float, contact_offset_m: float) -> bool:
    """Plan 2.4 (transport, raised): the pallet's bottom where the blade tops hold it -- ``lift - (c - t0)`` -- within
    0.02 (the floor's check, ``pallet_z > 0.04``, cannot see a pallet left on a 0.14 support)."""
    return abs(float(pallet_z) - (float(lift_m) - float(contact_offset_m))) < LOADED_REL_Z_TOL_M
