"""A raised-surface job in the batch runner (docs/plans/2026-12-03-lift-height-surfaces.md 2, 3, 4, 7), Isaac-free.

The runner freezes the job's ``LiftPlan`` here before Isaac starts: the pick and drop heights come only from the scene's
named supports (``scene_file.SceneFile.surface_heights``), the fork blades, stroke and carriage mass from the chassis
URDF, the pocket band from the pallet geometry, the load from the run's resolved pallet mass and the site table.
A floor job (no surfaces, or both on the floor) freezes nothing: the runner and the core keep today's path, byte for
byte. The combinations stage 1 does not support are refused here too (plan 7).

The rest are the core's runner hooks for a raised job, as pure functions of truth the runner reads: the blade tips'
distance outside the pallet's entry face, the 3D fork-pallet clearance (the existing 15-axis box check, searched for
the largest clearance it still passes), the truth support evidence, the forks' load from the physics contact report
(each contact's event and impulse),
the pallet's tilt and the loaded pallet's height on the forks.
"""
from __future__ import annotations

import math
from dataclasses import asdict
from typing import NamedTuple
from pathlib import Path
from typing import Callable, Iterable

import numpy as np

from forklift_core.mission import lift_plan as LP

# scene.configure_drives: the Isaac lift drive's stiffness (N/m) -- the sag model's spring. One constant, read there.
LIFT_DRIVE_STIFFNESS_N_PER_M = 4000.0
# The sag the lift settles at in Isaac, calibrated on one build (A2a smoke, 2026-12-04): two equilibria under the drive
# above -- empty forks 9.45 mm (job 24087, command 0.143924 -> 0.13448) and EPAL 6 4.93 kg 22.05 mm (job 24088,
# 0.268515 -> 0.24647; the floor run gyro_v5_c_prelim cb_aisle_s40_steer, 0.20 -> 0.17795, within 0.01 mm) -- give an
# effective mass and stiffness. The URDF carriage alone (1.6 kg over 4000 N/m: 3.9 / 16.0 mm) misses the arrival's
# 2 mm. The engine carries 3.6 kg there (the importer gives each massless fork tip 1.0 kg), and mass alone
# still leaves 0.6-1.1 mm, so the fit is empirical: it holds for that build only (Codex A2a sag P2-2), checked before
# Isaac (the URDF's bodies below fork_lift) and after the load (the engine's masses of those bodies and its drive,
# sag_calibration_mismatch) -- the bodies the joint carries, not names that hold "fork" (Codex A2a sag r2 P2).
SAG_EFFECTIVE_KG = 3.70
SAG_EFFECTIVE_N_PER_M = 3838.0
# The URDF the calibrated base scene was built from (its manifest: sha256 517e8260..., the fork tips without an
# inertial -- the importer's 1.0 kg each; the repository URDF's 0.0001 kg tips would be another build). None = no mass.
SAG_CALIBRATED_URDF_LIFT_BODIES_KG = {"fork_carriage": 1.6, "left_fork_tip": None, "right_fork_tip": None}
SAG_CALIBRATED_ENGINE = {"lift_bodies_kg": 3.6, "stiffness_n_per_m": LIFT_DRIVE_STIFFNESS_N_PER_M,
                         "damping": 400.0, "max_effort_n": 180.0}
LIFT_END_MARGIN_M = 0.01  # plan 2.1 e: an automatic target keeps this far off the stroke's end
SUPPORT_ROOT = "/World/Supports"  # the Isaac prims of the scene's supports
PALLET_ROOT = "/World/Pallet"
CARRIAGE_BODY = "/World/Forklift/fork_carriage"  # the blades' rigid body
ROBOT_ROOT = "/World/Forklift"
SUPPORT_EVIDENCE_TOL_M = 0.02  # plan 3.3: which surface (0 or 0.14) the pallet stands on
LOADED_REL_Z_TOL_M = 0.02  # plan 2.4: the loaded pallet's bottom against lift - (c - t0)
RING_LIFT_M = 0.006  # plan 4.1: the destination ring drawn this far above the drop surface
# plan 2.5: a contact bears the pallet when its vertical impulse is at least this share of the pallet's weight over
# the physics step and no smaller than its horizontal impulse (a blade top, not a carriage side grazing it)
BEARING_WEIGHT_SHARE = 0.05
GRAVITY_MPS2 = 9.81
# plan 2.3-2.4: the blades' footprints kept this far off every known support while the lift moves standing -- the stand
# window lets the blade corners move about 10 mm (Codex A2a r3); the face's own 0.05 m is the core's, not this
SUPPORT_SWEEP_CLEAR_M = 0.015
# plan 2.3-2.4 (Codex A2a r5 P2-2): while the lift moves standing (raise_pick, settle) the runner checks the blades'
# sweep against the supports every tick; under this gap the job ends before a blade can reach one
SUPPORT_TICK_MARGIN_M = 0.003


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


def lift_body_masses_kg(forklift_urdf: Path) -> dict[str, float | None]:
    """The URDF's links below the fork_lift joint (its child and everything attached to it, any joint) and their
    inertial masses -- what the lift drive carries. None only for a declared link without an ``<inertial>``; a link
    the joints name but the file does not declare, or an inertial without a mass, is NaN, which matches nothing
    (Codex A2a sag r7 P2)."""
    import xml.etree.ElementTree as ET

    truck = ET.parse(forklift_urdf).getroot()
    lift = truck.find("joint[@name='fork_lift']")
    if lift is None:
        raise ValueError("the chassis URDF has no fork_lift joint")
    children: dict[str, list[str]] = {}
    for joint in truck.findall("joint"):
        children.setdefault(joint.find("parent").get("link"), []).append(joint.find("child").get("link"))
    masses: dict[str, float | None] = {}
    todo = [lift.find("child").get("link")]
    while todo:
        name = todo.pop()
        if name in masses:
            continue
        link = truck.find(f"link[@name='{name}']")
        inertial = None if link is None else link.find("inertial")
        if link is None or (inertial is not None and inertial.find("mass") is None):
            masses[name] = math.nan
        else:
            masses[name] = None if inertial is None else float(inertial.find("mass").get("value", "nan"))
        todo.extend(children.get(name, []))
    return masses


def combination_refusal(args) -> str | None:
    """Plan 7: the first stage-1 combination a raised job refuses before Isaac, else None. A perception pose runs with
    A2b's support evidence (docs/plans/2026-12-04-lift-height-a2b-perception.md 2.7): far recognition with the near
    capture expected, without repeated captures (2.6) or the near recapture (2.5)."""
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
        if getattr(args, "repeat_captures", 0):
            return "surface_unsupported:repeat_captures"
        if getattr(args, "near_recapture_gap_m", None) is not None:
            return "surface_unsupported:near_recapture"
    return None


def freeze(args, settings: dict, scene, *, site_loads: Path, load_mass: Callable) -> tuple:
    """(LiftPlan, record) of a raised job, or (None, None) for a floor job; RaisedJobRefused before Isaac.

    ``scene`` is the loaded scene file (None: not a scene run); ``load_mass(site_path, shape, setting_kg=,
    engine_kg=)`` is the runner's ``loaded_lift_mass_kg`` (the same mass a loaded hold uses; no engine body yet)."""
    if scene is None:
        return None, None
    pick_m, drop_m = scene.surface_heights()
    if pick_m == 0.0 and drop_m == 0.0:
        if scene.supports:
            # stage 1 builds and checks supports only for a raised job: a floor job beside them would drive through
            # boxes Isaac never built (Codex A2a r1 P2-7)
            raise RaisedJobRefused("surface_unsupported:floor_job_supports",
                                   {"supports": [s_.name for s_ in scene.supports]})
        return None, None
    why = combination_refusal(args)
    if why is not None:
        raise RaisedJobRefused(why)
    geometry, _carriage_kg = read_lift_geometry(args.forklift_urdf)
    lift_bodies = lift_body_masses_kg(args.forklift_urdf)
    calibrated = SAG_CALIBRATED_URDF_LIFT_BODIES_KG
    if set(lift_bodies) != set(calibrated) or not all(
            lift_bodies[n] is None if m is None else (lift_bodies[n] is not None and abs(lift_bodies[n] - m) <= 1e-6)
            for n, m in calibrated.items()):
        # the sag below was calibrated on these bodies only (Codex A2a sag P2-2, r2 P2)
        raise RaisedJobRefused("surface_unsupported:sag_calibration",
                               {"urdf_lift_bodies_kg": lift_bodies, "calibrated_kg": dict(calibrated)})
    pallet = args.pallet_geometry_loaded
    band = LP.PocketBand(floor_m=float(pallet.deck_bottom_m),
                         ceiling_m=float(pallet.deck_bottom_m + pallet.block_height_m))
    sag = LP.SagModel(carriage_kg=SAG_EFFECTIVE_KG, stiffness_n_per_m=SAG_EFFECTIVE_N_PER_M)
    shape = Path(args.pallet_geometry).stem.replace("pallet_geometry_", "")
    load_kg, load_why = load_mass(site_loads, shape, setting_kg=float(settings["pallet_mass_kg"]), engine_kg=None)
    if not abs(float(load_kg) - float(settings["pallet_mass_kg"])) <= 1e-9:
        # Isaac builds only the pallet, at the run's setting mass: a plan for another load would aim the carry at a
        # sag the physics never has (Codex A2a r1 P2-5)
        raise RaisedJobRefused("surface_unsupported:load_mass",
                               {"planned_kg": float(load_kg), "isaac_pallet_kg": float(settings["pallet_mass_kg"])})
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
              "lift_bodies": sorted(lift_bodies),
              **scene_supports(scene)}
    return plan, record


def lift_component(joints, lift_joint: str = "fork_lift") -> list[str] | None:
    """The bodies the lift joint carries, from the scene's joints as ``(name, body0, body1)`` prim paths: everything
    joined to its body1 through the other joints (either way round), as full prim paths (r5 P2-1: a body of the same
    name elsewhere is another body). None when the joint
    is missing or has no body1, or the lift's part is also joined to the joint's body0 or to the world (a joint with
    one body) -- then the drive does not carry it alone."""
    rows = [tuple(r) for r in joints]
    lift = [r for r in rows if r[0] == lift_joint]
    if len(lift) != 1 or not lift[0][2]:
        return None
    base, start = lift[0][1], lift[0][2]
    seen, todo = {start}, [start]
    while todo:
        body = todo.pop()
        for name, b0, b1 in rows:
            if name == lift_joint or body not in (b0, b1):
                continue
            other = b1 if body == b0 else b0
            if not other or other == base:
                return None
            if other not in seen:
                seen.add(other)
                todo.append(other)
    return sorted(seen)


class JointRecord(NamedTuple):
    """One physics joint as the stage holds it: its prim path, ``physics:jointEnabled``, and the body0 / body1
    relationship targets -- each a valid prim's path, or None where the target is no prim (a deleted frame, a
    property path), which UsdPhysics reads as the world (Codex A2a sag r9 P2)."""
    path: str
    enabled: bool
    body0: tuple[str | None, ...]
    body1: tuple[str | None, ...]


def _nearest_rigid(path: str | None, rigid_bodies) -> str | None:
    """The prim path's nearest rigid-body ancestor (itself included): a frame inside a link is that link; none, or a
    target that is no prim (None), = the world."""
    while path and path != "/":
        if path in rigid_bodies:
            return path
        path = path.rsplit("/", 1)[0]
    return None


def lift_bodies_from_joints(joints: Iterable[JointRecord], rigid_bodies, root: str) -> list[str] | None:
    """The bodies the lift drive carries, read as UsdPhysics does (Codex A2a sag r3-r5) from plain joint records and
    the stage's rigid-body prim paths -- no pxr, so it runs wherever the tests do (lead 2026-12-04): every enabled
    joint on the whole stage, not only under the truck; a disabled one joins nothing; a body target is its nearest
    rigid-body ancestor, none = the world; more than one target breaks the asset rules and voids the read (None).
    The lift joint is ``root``'s ``fork_lift``, exactly one; lift_component then walks the joints."""
    rigid = set(rigid_bodies)
    rows, lifts = [], 0
    for j in joints:
        if not j.enabled:
            continue
        if len(j.body0) > 1 or len(j.body1) > 1:
            return None
        b0 = _nearest_rigid(j.body0[0], rigid) if j.body0 else None
        b1 = _nearest_rigid(j.body1[0], rigid) if j.body1 else None
        is_lift = j.path.rsplit("/", 1)[-1] == "fork_lift" and j.path.startswith(f"{root}/")
        lifts += is_lift
        rows.append(("fork_lift" if is_lift else f"other:{j.path}", b0, b1))
    return lift_component(rows) if lifts == 1 else None


def stage_joint_records(stage) -> tuple[list[JointRecord], set[str]]:
    """The stage's physics joints (whole stage, instance proxies included) and its rigid-body prim paths -- the only
    part that needs pxr; the rules are lift_bodies_from_joints'."""
    from pxr import Usd, UsdPhysics

    def valid(path) -> str | None:
        # a target that is no prim (deleted, or a property path) is the world, as UsdPhysics reads it (r9 P2)
        return str(path) if path.IsPrimPath() and stage.GetPrimAtPath(path).IsValid() else None

    joints, rigid = [], set()
    for prim in Usd.PrimRange(stage.GetPseudoRoot(), Usd.TraverseInstanceProxies()):
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            rigid.add(str(prim.GetPath()))
        if prim.IsA(UsdPhysics.Joint):
            joint = UsdPhysics.Joint(prim)
            joints.append(JointRecord(
                str(prim.GetPath()), joint.GetJointEnabledAttr().Get() is not False,
                tuple(valid(p) for p in joint.GetBody0Rel().GetTargets()),
                tuple(valid(p) for p in joint.GetBody1Rel().GetTargets())))
    return joints, rigid


def stage_lift_bodies(stage, root: str) -> list[str] | None:
    """lift_bodies_from_joints over the USD stage (Codex A2a sag r3 P2: the scene's own joints, not the URDF's
    parents)."""
    joints, rigid = stage_joint_records(stage)
    return lift_bodies_from_joints(joints, rigid, root)


def engine_lift_reading(plant_backend: dict, lift_bodies) -> dict | None:
    """The engine's sum of the lift bodies' masses and its fork_lift drive (stiffness, damping, max effort), as
    SAG_CALIBRATED_ENGINE names them; None when the record cannot give them (a missing body included)."""
    try:
        engine = dict(zip(plant_backend["body_names"], plant_backend["masses_kg"], strict=True))
        mass = sum(float(engine[n]) for n in lift_bodies)
        i = list(plant_backend["dof_names"]).index("fork_lift")
        return {"lift_bodies_kg": mass, "stiffness_n_per_m": float(plant_backend["drive_stiffness"][i]),
                "damping": float(plant_backend["drive_damping"][i]),
                "max_effort_n": float(plant_backend["max_efforts"][i])}
    except (KeyError, TypeError, ValueError, IndexError):
        return None


def sag_calibration_record(plant_backend: dict, lift_bodies, stage_bodies, root: str = ROBOT_ROOT) -> dict:
    """What the start-up check compared and its verdict, for the run's record and log line (lead 2026-12-04: the
    smoke must show the check ran): the stage's lift bodies, the engine's reading, the calibrated values, mismatch."""
    return {"stage_lift_bodies": stage_bodies, "lift_bodies": sorted(f"{root}/{n}" for n in lift_bodies),
            "engine": engine_lift_reading(plant_backend, lift_bodies), "calibrated": dict(SAG_CALIBRATED_ENGINE),
            "mismatch": sag_calibration_mismatch(plant_backend, lift_bodies, stage_bodies, root)}


def sag_calibration_mismatch(plant_backend: dict, lift_bodies, stage_bodies, root: str = ROBOT_ROOT) -> dict | None:
    """The engine as loaded against the build the sag was calibrated on (Codex A2a sag P2-2): the bodies the scene's
    joints put on the lift (``stage_bodies``, stage_lift_bodies -- r3 P2) are the frozen record's ``lift_bodies``
    (the URDF's, r2 P2) under the truck's ``root``, by full path (r5 P2-1), the engine's masses of them and the
    fork_lift drive. None when it matches, else what differs (an unreadable record or a missing body differs)."""
    if stage_bodies is None or sorted(stage_bodies) != sorted(f"{root}/{n}" for n in lift_bodies):
        return {"stage_lift_bodies": stage_bodies, "lift_bodies": sorted(lift_bodies)}
    seen = engine_lift_reading(plant_backend, lift_bodies)
    if seen is None:
        return {"unreadable": True}
    want = SAG_CALIBRATED_ENGINE
    off = {k: v for k, v in seen.items() if not abs(v - want[k]) <= 1e-3 * max(1.0, want[k])}
    return off or None


def scene_supports(scene) -> dict:
    """The supports Isaac builds and the runner checks the body against (plan 4.1), and the job's two surfaces."""
    pick, drop = scene.support_for("pick"), scene.support_for("drop")
    return {"supports": [{"name": s_.name, "x_m": s_.rectangle.x_m, "y_m": s_.rectangle.y_m,
                          "length_m": s_.rectangle.length_m, "width_m": s_.rectangle.width_m,
                          "yaw_rad": s_.rectangle.yaw_rad, "top_m": s_.top_m} for s_ in scene.supports],
            "pick_support": None if pick is None else pick.name, "drop_support": None if drop is None else drop.name}


def scene_matches(record: dict, scene) -> bool:
    """Isaac's own read of the scene file holds the supports and surfaces the plan was frozen from (Codex A2a r1
    P2-6: a file replaced between the preflight and Isaac's start would build other boxes than the checks use)."""
    return all(record.get(k) == v for k, v in scene_supports(scene).items())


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


def _q_mul(a, b) -> tuple:
    aw, ax, ay, az = (float(v) for v in a)
    bw, bx, by, bz = (float(v) for v in b)
    return (aw * bw - ax * bx - ay * by - az * bz, aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx, aw * bz + ax * by - ay * bx + az * bw)


def with_yaw(q_wxyz, yaw: float) -> tuple:
    """``q_wxyz``'s roll and pitch about its own heading, turned to ``yaw``: the body's present tilt carried along a
    planned path (Codex A2a r1 P2-3 -- a yaw-only pose drops a 3 degree pitch that closes the pocket clearance)."""
    r = _rotation_wxyz(q_wxyz)
    heading = math.atan2(r[1, 0], r[0, 0])
    tilt = _q_mul(yaw_quaternion(-heading), q_wxyz)
    return _q_mul(yaw_quaternion(yaw), tilt)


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


def _corners(cx, cy, length, width, yaw) -> list:
    c, s = math.cos(yaw), math.sin(yaw)
    return [(cx + c * u - s * v, cy + s * u + c * v)
            for u, v in ((length / 2, width / 2), (-length / 2, width / 2), (-length / 2, -width / 2),
                         (length / 2, -width / 2))]


def _point_segment(p, a, b) -> float:
    ax, ay = b[0] - a[0], b[1] - a[1]
    t = max(0.0, min(1.0, ((p[0] - a[0]) * ax + (p[1] - a[1]) * ay) / (ax * ax + ay * ay)))
    return math.hypot(p[0] - a[0] - t * ax, p[1] - a[1] - t * ay)


def polygon_gap_m(p: list, q: list) -> float:
    """Two convex polygons' separation: the distance between them when apart, minus the smallest overlap along the
    edge normals (the separating axis test) when they overlap."""
    overlap = math.inf
    for poly in (p, q):
        for i in range(len(poly)):
            (x0, y0), (x1, y1) = poly[i], poly[(i + 1) % len(poly)]
            n = (y1 - y0, x0 - x1)
            ln = math.hypot(*n)
            n = (n[0] / ln, n[1] / ln)
            pa = [x * n[0] + y * n[1] for x, y in p]
            qa = [x * n[0] + y * n[1] for x, y in q]
            o = min(max(pa), max(qa)) - max(min(pa), min(qa))
            if o <= 0.0:
                return min(min(_point_segment(v, a, b) for a, b in zip(e, e[1:] + e[:1]) for v in w)
                           for w, e in ((p, q), (q, p)))
            overlap = min(overlap, o)
    return -overlap


def blades_outside_rect_m(base_xy, base_yaw: float, blades: Iterable, rect) -> float:
    """How far both blades' whole footprints keep off a support's rectangle (plan 2.4: the tips "and outside the
    support's rectangle when it is known"; Codex A2a r2 P2-2: a blade's middle over a support meets it when the lift
    comes down to 0, its tip outside or not): the nearer blade's gap, negative when one overlaps it."""
    c, s = math.cos(base_yaw), math.sin(base_yaw)
    support = _corners(rect.x_m, rect.y_m, rect.length_m, rect.width_m, rect.yaw_rad)
    out = []
    for x0, x1, y0, y1 in blades:
        mx, my = (x0 + x1) / 2, (y0 + y1) / 2
        blade = _corners(base_xy[0] + c * mx - s * my, base_xy[1] + s * mx + c * my, x1 - x0, y1 - y0, base_yaw)
        out.append(polygon_gap_m(blade, support))
    return float(min(out))


def _hull(points: list) -> list:
    """The convex hull (counter-clockwise) of 2D points (Andrew's monotone chain)."""
    pts = sorted(set((float(x), float(y)) for x, y in points))
    if len(pts) <= 2:
        return pts

    def half(seq):
        out = []
        for p in seq:
            while len(out) >= 2 and ((out[-1][0] - out[-2][0]) * (p[1] - out[-2][1])
                                     - (out[-1][1] - out[-2][1]) * (p[0] - out[-2][0])) <= 0.0:
                out.pop()
            out.append(p)
        return out

    lower, upper = half(pts), half(reversed(pts))
    return lower[:-1] + upper[:-1]


def _gap_to_polygon(points: list, poly: list) -> float:
    """``polygon_gap_m`` for a hull that may have collapsed to a point or a segment."""
    if len(points) >= 3:
        return polygon_gap_m(points, poly)
    inside = any(all((b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0]) >= 0.0
                     for a, b in zip(poly, poly[1:] + poly[:1])) for p in points)
    if inside:
        return -0.0
    edges = list(zip(poly, poly[1:] + poly[:1]))
    if len(points) == 2 and any(_segments_cross(points[0], points[1], a, b) for a, b in edges):
        return -0.0  # a segment through the polygon, both ends outside (Codex A2a r6 P2-1)
    out = [_point_segment(p, a, b) for p in points for a, b in edges]
    if len(points) == 2:
        out += [_point_segment(v, points[0], points[1]) for v in poly]
    return float(min(out))


def _segments_cross(p1, p2, q1, q2) -> bool:
    """Whether two closed segments meet (touching counts)."""
    def orient(a, b, c):
        return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])

    def on(a, b, c):  # c on segment ab, given collinear
        return min(a[0], b[0]) <= c[0] <= max(a[0], b[0]) and min(a[1], b[1]) <= c[1] <= max(a[1], b[1])

    d1, d2, d3, d4 = orient(q1, q2, p1), orient(q1, q2, p2), orient(p1, p2, q1), orient(p1, p2, q2)
    if ((d1 > 0) != (d2 > 0)) and ((d3 > 0) != (d4 > 0)) and d1 != 0 and d2 != 0 and d3 != 0 and d4 != 0:
        return True
    return ((d1 == 0 and on(q1, q2, p1)) or (d2 == 0 and on(q1, q2, p2)) or (d3 == 0 and on(p1, p2, q1))
            or (d4 == 0 and on(p1, p2, q2)))


def blade_reach_m(blades: Iterable, z_hi_m: float) -> float:
    """The farthest a blade point gets from the body's origin over the lift's travel (a rotation's lever arm)."""
    return float(max(math.sqrt(x * x + y * y + z * z) for x0, x1, y0, y1 in blades for x in (x0, x1)
                     for y in (y0, y1) for z in (0.0, float(z_hi_m))))


def tick_sweep_margin_m(linear_mps, angular_radps, reach_m: float, dt_s: float) -> float:
    """The gap the blades need now so that the next check still comes before a contact (Codex A2a r6 P2-2):
    ``SUPPORT_TICK_MARGIN_M`` plus how far a blade point can move in ``dt_s`` at the body's present velocity -- its
    speed plus the angular rate (all axes: roll included) times the blade's reach. NaN rates give NaN (refused)."""
    v = math.sqrt(sum(float(c) ** 2 for c in linear_mps))
    w = math.sqrt(sum(float(c) ** 2 for c in angular_radps))
    return SUPPORT_TICK_MARGIN_M + (v + w * float(reach_m)) * float(dt_s)


def blade_sweep_gap_m(base_xyz, q_wxyz, blades: Iterable, rect, top_m: float, *, z_lo_m: float,
                      z_hi_m: float) -> float:
    """Plan 2.3-2.4 with the body's pose (Codex A2a r4 P2, r5 P2-1): how far both blades keep off a support over the
    lift's whole travel -- each blade's box swept from base-frame height ``z_lo_m`` (its bottom at lift 0) to
    ``z_hi_m`` (its top at the stroke's end), put in the world by the body's full pose (position and tilt), cut at the
    support's top in world height (the part above cannot meet it), projected onto the floor; the nearer blade's gap
    to the support's rectangle, negative when one overlaps it, inf when no part comes down to the top. Counter-
    clockwise support corners, as ``_corners`` gives them."""
    r = _rotation_wxyz(q_wxyz)
    origin = np.asarray([float(v) for v in base_xyz[:3]])
    support = _corners(rect.x_m, rect.y_m, rect.length_m, rect.width_m, rect.yaw_rad)
    top = float(top_m)
    out = []
    for x0, x1, y0, y1 in blades:
        corner = {(i, j, k): origin + r @ np.array([(x0, x1)[i], (y0, y1)[j], (float(z_lo_m), float(z_hi_m))[k]])
                  for i in (0, 1) for j in (0, 1) for k in (0, 1)}
        pts = [(c[0], c[1]) for c in corner.values() if c[2] <= top]
        for a, ca in corner.items():  # the box's 12 edges crossing the top's plane
            for axis in range(3):
                if a[axis] == 0:
                    b = tuple(1 if n == axis else a[n] for n in range(3))
                    cb = corner[b]
                    if (ca[2] - top) * (cb[2] - top) < 0.0:
                        f = (top - ca[2]) / (cb[2] - ca[2])
                        pts.append((ca[0] + f * (cb[0] - ca[0]), ca[1] + f * (cb[1] - ca[1])))
        if pts:
            out.append(_gap_to_polygon(_hull(pts), support))
    return float(min(out)) if out else math.inf


def stand_tips_m(face_m: float, support_gaps_m: Iterable) -> float:
    """The core's ``tips_outside_face_m`` with the supports judged on their own (Codex A2a r3 P2): the pallet face's
    distance, unless a blade comes within ``SUPPORT_SWEEP_CLEAR_M`` of a support, then that gap -- below the core's
    0.05 m either way, so the stand ends there, with the support gap in the record. A support 0.03 m beside a blade
    no longer counts against the face's 0.05 m."""
    gaps = [float(g) for g in support_gaps_m]
    near = [g for g in gaps if not g >= SUPPORT_SWEEP_CLEAR_M]  # NaN counts as near
    if any(math.isnan(g) for g in near):
        return math.nan  # the core's comparison (not x >= limit) refuses it
    return float(min([float(face_m)] + near))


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


class Contact(NamedTuple):
    """One contact report header: the two actors' prim paths, its event (``found``, ``persist``, ``lost``, or
    ``other``) and the sum of its contact points' impulses (N s, world frame)."""
    a: str
    b: str
    event: str = "persist"
    impulse: tuple = (0.0, 0.0, 0.0)


def read_contacts():
    """This physics step's contact report as ``Contact`` rows; None when it cannot be read (counted, never taken as
    no contact). Unlike ``pose_contacts.read_pairs`` it keeps each header's event and its points' impulse."""
    try:
        from omni.physx import get_physx_simulation_interface
        from pxr import PhysicsSchemaTools

        headers, data = get_physx_simulation_interface().get_contact_report()
        out = []
        for h in headers:
            name = str(getattr(h.type, "name", h.type)).upper()
            event = next((e for e in ("found", "persist", "lost") if e.upper() in name), "other")
            imp = [0.0, 0.0, 0.0]
            for k in range(int(h.contact_data_offset), int(h.contact_data_offset) + int(h.num_contact_data)):
                i = data[k].impulse
                imp[0], imp[1], imp[2] = imp[0] + float(i[0]), imp[1] + float(i[1]), imp[2] + float(i[2])
            out.append(Contact(str(PhysicsSchemaTools.intToSdfPath(h.actor0)),
                               str(PhysicsSchemaTools.intToSdfPath(h.actor1)), event, tuple(imp)))
        return out
    except Exception:  # noqa: BLE001 -- counted as unreadable, never taken as no contact
        return None


def min_bearing_impulse_ns(load_kg: float, physics_dt_s: float) -> float:
    """The vertical impulse a contact must carry over one physics step to count as bearing the pallet."""
    return BEARING_WEIGHT_SHARE * float(load_kg) * GRAVITY_MPS2 * float(physics_dt_s)


def push_on(c: Contact, body_is_actor0: bool) -> tuple:
    """The impulse the contact gives the body that is ``actor0`` (True) or ``actor1`` (False) of its header. PhysX's
    sign, as ``run_transport.tyre_floor_forces`` measured it standing (fork spacing plan D-c): the impulse times +1
    when the body is actor1 (-1 when actor0) sums to about -weight x dt, so the push on a body is the impulse when it is
    actor0 and its negative when it is actor1."""
    sign = 1.0 if body_is_actor0 else -1.0
    return tuple(sign * float(v) for v in c.impulse)


def _bears(push, min_impulse_ns: float) -> bool:
    """An upward push on the pallet of at least the threshold, no smaller than its horizontal part (Codex A2a r2 P2-1:
    a blade pressing the pallet down bears nothing)."""
    px, py, pz = (float(v) for v in push)
    return pz >= float(min_impulse_ns) and pz >= math.hypot(px, py)


def fork_load_state(contacts, *, min_bearing_ns: float, pallet_root: str = PALLET_ROOT) -> str:
    """Plan 2.5: what bears the pallet by this physics step's contact report -- ``loaded`` (the carriage bears it and
    nothing outside the truck touches it), ``empty`` (something outside the truck -- a support, the floor whatever
    its prim is called -- bears it and the carriage does not touch it), else ``unknown`` (a load transfer; no bearing
    contact; or an unreadable report, ``contacts`` None). A ``lost`` event is no contact (Codex A2a r1 P2-1); bearing
    is an upward push on the pallet (``push_on``) -- a small, mostly horizontal (a carriage side grazing it) or
    downward one bears nothing. Another truck body touching the pallet decides neither way. A sleeping pair sends no
    ``persist``: no contact, so ``unknown`` (the end boundary then holds nothing, the safe side)."""
    if contacts is None:
        return "unknown"
    carriage_touch = carriage_bears = outside_touch = outside_bears = False
    for c in contacts:
        if c.event == "lost":
            continue
        a, b = str(c.a), str(c.b)
        pallet_is_actor0 = _under(a, pallet_root)
        if not pallet_is_actor0:
            a, b = b, a
        if not _under(a, pallet_root) or _under(b, pallet_root):
            continue
        bears = _bears(push_on(c, pallet_is_actor0), min_bearing_ns)
        if _under(b, CARRIAGE_BODY):
            carriage_touch = True
            carriage_bears = carriage_bears or bears
        elif not _under(b, ROBOT_ROOT):
            outside_touch = True
            outside_bears = outside_bears or bears
    if carriage_bears and not outside_touch:
        return "loaded"
    if outside_bears and not carriage_touch:
        return "empty"
    return "unknown"


def support_truck_pairs(contacts, *, supports_root: str = SUPPORT_ROOT) -> set:
    """Plan 4.1: (truck body, support) of each contact between a support and the truck (pass condition: none); a
    ``lost`` event closes a touch already counted."""
    out = set()
    for c in contacts or ():
        if c.event == "lost":
            continue
        a, b = str(c.a), str(c.b)
        if _under(b, supports_root):
            a, b = b, a
        if _under(a, supports_root) and _under(b, ROBOT_ROOT):
            out.add((b, a))
    return out


def note_support_contacts(record: dict, contacts, *, tick: int, t: float, phase: str) -> None:
    """Plan 4.1's record: one row per contiguous run of physics steps a (truck body, support) pair touches (Codex A2a
    r1 P3: a new row when a step was missed), and the steps whose report could not be read."""
    if contacts is None:
        record["unreadable_steps"] += 1
        return
    rows = record["pairs"]
    for body, support in sorted(support_truck_pairs(contacts)):
        row = next((r for r in reversed(rows) if r["body"] == body and r["support"] == support), None)
        if row is None or row["last_tick"] != tick - 1:
            row = {"body": body, "support": support, "t0": float(t), "steps": 0, "phases": []}
            rows.append(row)
        row["t1"], row["last_tick"], row["steps"] = float(t), int(tick), row["steps"] + 1
        if phase not in row["phases"]:
            row["phases"].append(phase)


def contact_verdict(record: dict) -> str | None:
    """Plan 7's pass condition on the contact record (Codex A2a r1 P2-2): no support met the truck, and every step's
    report was read (an unreadable step could have hidden one). None when it passes, else the cause -- a raised job's
    failure, so the runner ends it as ``recovery_required:<cause>`` (plan 2.5, Codex A2a r2 P2-5)."""
    if record["pairs"]:
        return "support_contact"
    if record["unreadable_steps"]:
        return "contacts_unreadable"
    return None


def end_boundary(core, plant, state: dict, t_s, cause: str) -> dict:
    """Plan 2.5's end boundary in the runner, before any further physics step (Codex A2a r1 P1): the core's record of
    the end (its own when it ended the job, else made now from the measured lift and the forks' load), then wheels
    zero and the hold command applied when it is known. Nothing here may replace the run's own failure: an error is
    recorded and the rest still runs."""
    try:
        end = core.raised_end_hold(float(t_s()), cause)
    except Exception as exc:  # noqa: BLE001 -- recorded; the boundary still stops the wheels
        end = state.setdefault("raised_end", {"cause": cause})
        end["hold_error"] = f"{type(exc).__name__}: {exc}"
    end.setdefault("boundary", "runner")
    applied = end["applied"] = {"wheels_zero": False, "lift_hold_m": None}
    try:
        plant.zero_wheels()
        applied["wheels_zero"] = True
    except Exception as exc:  # noqa: BLE001
        applied["wheels_error"] = f"{type(exc).__name__}: {exc}"
    hold = end.get("hold_command_m")
    if hold is not None:
        try:
            plant.hold_lift(float(hold))
            applied["lift_hold_m"] = float(hold)
        except Exception as exc:  # noqa: BLE001
            applied["lift_error"] = f"{type(exc).__name__}: {exc}"
    return end


def loaded_on_forks(pallet_z: float, lift_m: float, contact_offset_m: float) -> bool:
    """Plan 2.4 (transport, raised): the pallet's bottom where the blade tops hold it -- ``lift - (c - t0)`` -- within
    0.02 (the floor's check, ``pallet_z > 0.04``, cannot see a pallet left on a 0.14 support)."""
    return abs(float(pallet_z) - (float(lift_m) - float(contact_offset_m))) < LOADED_REL_Z_TOL_M


# ---- A2b: a raised slam job's perception evidence (docs/plans/2026-12-04-lift-height-a2b-perception.md) ----

PERCEPTION_SUPPORT_TOL_M = 0.02  # plan 2.4: its own constant -- retuning it leaves A2a's SUPPORT_EVIDENCE_TOL_M alone
# Plan 2.3: the chassis tilt above which a raised job's frame is not read as level. 0.05 deg is a value measured in the
# Isaac scenes (A2a runs: at most 0.035 deg), a simulation value, NOT a real-truck threshold (lead condition 1).
TILT_LIMIT_RAD = math.radians(0.05)
TILT_WINDOW_TICKS = 480  # 4 s at 120 Hz: covers a pixel age up to W (the stage-0 probe checks the age stays <= W/2)


def roll_pitch(q_wxyz) -> tuple[float, float]:
    """Roll and pitch of a body whose world rotation is R_z(yaw) R_y(pitch) R_x(roll) (right-handed)."""
    r = _rotation_wxyz(q_wxyz)
    return float(math.atan2(r[2, 1], r[2, 2])), float(math.asin(max(-1.0, min(1.0, -r[2, 0]))))


def level_point(p, roll: float, pitch: float, base_z_m: float) -> np.ndarray:
    """A base_link point in the level frame over the base origin: R_y(pitch) R_x(roll) p + (0, 0, base_z). Its z is
    ``base_z - x sin(pitch) + (y sin(roll) + z cos(roll)) cos(pitch)`` (plan 2.4)."""
    x, y, z = (float(v) for v in p)
    cr, sr, cp, sp = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch)
    y1, z1 = y * cr - z * sr, y * sr + z * cr
    return np.array((x * cp + z1 * sp, y1, -x * sp + z1 * cp + float(base_z_m)))


def _on_rect(xy, rect) -> bool:
    c, s_ = math.cos(rect.yaw_rad), math.sin(rect.yaw_rad)
    u = (xy[0] - rect.x_m) * c + (xy[1] - rect.y_m) * s_
    v = -(xy[0] - rect.x_m) * s_ + (xy[1] - rect.y_m) * c
    return bool(abs(u) <= rect.length_m / 2 and abs(v) <= rect.width_m / 2)


def _finite(*values) -> bool:
    return all(math.isfinite(float(v)) for v in values)


def perception_support_evidence(entry_xyz, centre_xyz, tilt_samples, end_tilt, origin, control_base, support_rect,
                                surface_m: float, state, *, final_centre_xy=None) -> tuple[str | None, dict]:
    """Plan 2.4: the perception support evidence of a raised slam job at the insertion entry.

    ``entry_xyz`` / ``centre_xyz`` are the far fit's raw first-pass entry-face point and body centre in the capture's
    base_link (``placement_raw_m``), ``tilt_samples`` the capture window's ``(roll, pitch)`` samples, ``end_tilt`` the
    accepted pose's, ``origin`` the base origin's height reference (``{"base_z_m", "source"}``) or None,
    ``control_base`` the stop's control pose ``(x, y, yaw)`` in the map, ``support_rect`` the pick support (None on
    the floor), ``final_centre_xy`` the adopted target's body centre in the map (``planning_pickup``).

    The entry point carries the vertical residual -- the worst over every window sample, so a pose change inside the
    window cannot read a real offset as level -- and the body centre and the final target the rectangle check (with
    the end pose). Returns ``(None, detail)``, ``("support_mismatch", detail)`` or ``("support_unverified", detail)``.
    """
    detail = {"state": state, "surface_m": float(surface_m), "origin": origin}

    def unverified(why):
        return "support_unverified", {**detail, "why": why}

    if state == "uncertain" or state is None:
        return unverified("support_uncertain")
    if entry_xyz is None or centre_xyz is None:
        return unverified("no_raw_reference")
    if origin is None:
        return unverified("no_origin_reference")
    samples = [tuple(s_) for s_ in tilt_samples]
    if not samples:
        return unverified("no_tilt_samples")
    numbers = [*entry_xyz, *centre_xyz, *end_tilt, *control_base, origin["base_z_m"], *(v for s_ in samples for v in s_)]
    if final_centre_xy is not None:
        numbers += list(final_centre_xy)
    if not _finite(*numbers):
        return unverified("nonfinite")
    base_z = float(origin["base_z_m"])
    residuals = [float(level_point(entry_xyz, r, p, base_z)[2]) - float(surface_m) for r, p in samples]
    worst = max(residuals, key=abs)
    cx, cy, cyaw = (float(v) for v in control_base)
    level_centre = level_point(centre_xyz, end_tilt[0], end_tilt[1], base_z)
    centre_map = (float(cx + level_centre[0] * math.cos(cyaw) - level_centre[1] * math.sin(cyaw)),
                  float(cy + level_centre[0] * math.sin(cyaw) + level_centre[1] * math.cos(cyaw)))
    detail.update(residual_m=worst, residuals_m=residuals, tilt_samples=[list(s_) for s_ in samples],
                  end_tilt=list(end_tilt), centre_map_xy=list(centre_map),
                  final_centre_xy=None if final_centre_xy is None else [float(v) for v in final_centre_xy])
    if support_rect is not None:
        detail["centre_on_support"] = _on_rect(centre_map, support_rect)
        if not detail["centre_on_support"]:
            return "support_mismatch", {**detail, "why": "centre_off_support"}
        if final_centre_xy is not None and not _on_rect(final_centre_xy, support_rect):
            return "support_mismatch", {**detail, "why": "final_target_off_support"}
    if not abs(worst) <= PERCEPTION_SUPPORT_TOL_M:
        return "support_mismatch", {**detail, "why": "vertical_residual"}
    return None, detail


class TiltWindow:
    """Plan 2.3: every physics step's chassis roll and pitch from the first one (settle ticks are negative), and the
    sliding window [t - W, t] a frame processed at tick t is judged on -- no phases, no resets."""

    def __init__(self, width_ticks: int = TILT_WINDOW_TICKS):
        self.width = int(width_ticks)
        self._ticks, self._samples = [], []

    def push(self, tick: int, roll: float, pitch: float) -> None:
        if self._ticks and tick <= self._ticks[-1]:
            raise ValueError("tilt samples must come in increasing ticks")
        self._ticks.append(int(tick))
        self._samples.append((float(roll), float(pitch)))
        # samples older than any later window can reach are dropped
        cut = 0
        while cut < len(self._ticks) and self._ticks[cut] < tick - self.width:
            cut += 1
        if cut:
            del self._ticks[:cut], self._samples[:cut]

    def window(self, tick: int) -> dict:
        """``{max_abs_roll, max_abs_pitch, max_tilt_rad, samples, ticks}`` over [tick - W, tick]."""
        rows = [(t, s_) for t, s_ in zip(self._ticks, self._samples) if tick - self.width <= t <= tick]
        samples = [s_ for _, s_ in rows]
        return {"max_abs_roll": max((abs(r) for r, _ in samples), default=0.0),
                "max_abs_pitch": max((abs(p) for _, p in samples), default=0.0),
                "max_tilt_rad": max((math.acos(max(-1.0, min(1.0, math.cos(r) * math.cos(p)))) for r, p in samples),
                                    default=0.0),
                "samples": [[r, p] for r, p in samples],
                "ticks": [rows[0][0], rows[-1][0]] if rows else None}


def tilt_exceeds(window: dict) -> bool:
    return float(window["max_tilt_rad"]) > TILT_LIMIT_RAD


OVERLAP_MARGIN_M = 0.02  # plan 2.8: the footprint grown by this on every side, and the box's top above the bottom
OVERLAP_BELOW_SURFACE_M = 0.05
FLOOR_TOP_MAX_M = 0.001
FLOOR_REST_OFFSET_MAX_M = 0.001


def overlap_box(pallet_xy, pallet_yaw: float, *, length_m: float, width_m: float, surface_m: float,
                pallet_bottom_m: float) -> dict:
    """Plan 2.8: the rotated query box under a pallet -- its footprint + 0.02 m a side, z from the surface - 0.05 m to
    the pallet's bottom + 0.02 m."""
    lo, hi = float(surface_m) - OVERLAP_BELOW_SURFACE_M, float(pallet_bottom_m) + OVERLAP_MARGIN_M
    return {"centre_m": [float(pallet_xy[0]), float(pallet_xy[1]), (lo + hi) / 2],
            "half_extent_m": [length_m / 2 + OVERLAP_MARGIN_M, width_m / 2 + OVERLAP_MARGIN_M, (hi - lo) / 2],
            "yaw_rad": float(pallet_yaw)}


def _is_floor(hit: dict) -> bool:
    """Plan 2.8 (i)-(iii): a static collider (no moving body) whose world top is within 1 mm of z 0 and whose
    effective rest offset is at most 1 mm. An empty bound (``top_z_m`` None) is not the floor."""
    top = hit.get("top_z_m")
    return (bool(hit.get("static")) and top is not None and math.isfinite(float(top))
            and float(top) <= FLOOR_TOP_MAX_M and float(hit.get("rest_offset_m") or 0.0) <= FLOOR_REST_OFFSET_MAX_M)


def overlap_blockers(hits, *, surface_is_floor: bool, robot_root: str = ROBOT_ROOT, pallet_root: str = PALLET_ROOT,
                     support: str | None = None) -> list[str]:
    """The sorted prim paths among the overlap hits that could bear the pallet other than its named support: the
    robot, the pallet and the named support are excluded, and the floor too when the surface is the floor."""
    out = set()
    for hit in hits:
        path = hit["path"]
        if _under(path, robot_root) or _under(path, pallet_root) or (support is not None and _under(path, support)):
            continue
        if surface_is_floor and _is_floor(hit):
            continue
        out.add(path)
    return sorted(out)


def stage_refusal(colliders) -> tuple[str, dict] | None:
    """Plan 2.8's stage prerequisites for a raised job, from every collider outside the robot and the pallet:
    a rest offset above 1 mm (``stage_offsets``) or a time-sampled transform on the prim or an ancestor
    (``stage_time_sampled``) refuses before start."""
    rows = [c for c in colliders if not (_under(c["path"], ROBOT_ROOT) or _under(c["path"], PALLET_ROOT))]
    offsets = sorted([c["path"], float(c["rest_offset_m"])] for c in rows
                     if float(c.get("rest_offset_m") or 0.0) > FLOOR_REST_OFFSET_MAX_M)
    if offsets:
        return "surface_unsupported:stage_offsets", {"prims": offsets}
    sampled = sorted(c["path"] for c in rows if c.get("time_sampled"))
    if sampled:
        return "surface_unsupported:stage_time_sampled", {"prims": sampled}
    return None


def _urdf_transform(origin) -> np.ndarray:
    xyz = [float(v) for v in (origin.get("xyz", "0 0 0") if origin is not None else "0 0 0").split()]
    rpy = [float(v) for v in (origin.get("rpy", "0 0 0") if origin is not None else "0 0 0").split()]
    cr, sr, cp, sp, cy, sy = (math.cos(rpy[0]), math.sin(rpy[0]), math.cos(rpy[1]), math.sin(rpy[1]),
                              math.cos(rpy[2]), math.sin(rpy[2]))
    t = np.eye(4)
    t[:3, :3] = (np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]]) @ np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
                 @ np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]]))
    t[:3, 3] = xyz
    return t


ORIGIN_MODEL = "dls08_measured"
ORIGIN_WHEEL_LINK = "front_left_wheel"


def origin_reference(forklift_urdf: Path) -> dict | None:
    """Plan 2.3: the base origin's height reference -- 0 on the floor plane when the chassis model is the measured one
    and its base_link sits a wheel radius below the front wheel's centre (the URDF's joint chain at rest, the wheel's
    collision cylinder), else None (the evidence is then ``support_unverified``). A flat scene's standing model: the
    A2a smoke read z -0.0002 m."""
    import xml.etree.ElementTree as ET

    path = Path(forklift_urdf)
    if path.parent.name != ORIGIN_MODEL:
        return None
    root = ET.parse(path).getroot()
    parent_of = {j.find("child").get("link"): j for j in root.findall("joint")}
    t, link = np.eye(4), ORIGIN_WHEEL_LINK
    while link in parent_of:
        joint = parent_of[link]
        t = _urdf_transform(joint.find("origin")) @ t
        link = joint.find("parent").get("link")
    wheel = root.find(f"link[@name='{ORIGIN_WHEEL_LINK}']")
    cylinder = None if wheel is None else wheel.find("collision/geometry/cylinder")
    if link != "base_link" or cylinder is None:
        return None
    if abs(float(t[2, 3]) - float(cylinder.get("radius"))) > 0.001:
        return None
    return {"base_z_m": 0.0, "source": f"chassis_model:{ORIGIN_MODEL} base_link on the floor plane"}


def perception_evidence(state: dict, attempts: list, final_centre_xy, support_rect, surface_m: float):
    """Plan 2.4 at the insertion entry, from the core's records: the adopted far attempt's raw reference, support
    reading and capture (``state["support_evidence"]["far_attempt"]``), the near inheritance entries, and the final
    target's centre. Returns ``(verdict, detail)`` and leaves the detail in ``state["support_evidence"]["entry"]``."""
    ev = state.get("support_evidence") or {}
    n = ev.get("far_attempt")
    rec = (attempts[n - 1].get("recognition") or {}) if n is not None and 0 < n <= len(attempts) else {}
    used, capture = rec.get("used") or {}, rec.get("raised_capture")
    if n is None or capture is None:
        verdict, detail = "support_unverified", {"why": "no_far_evidence"}
    elif any(not e.get("applied") for e in ev.get("near", [])):
        verdict, detail = "support_unverified", {"why": "near_not_inherited"}
    else:
        raw = used.get("placement_raw_m")
        window = capture.get("tilt_window") or {}
        verdict, detail = perception_support_evidence(
            None if raw is None else raw[0], None if raw is None else raw[1], window.get("samples") or [],
            (capture["roll_rad"], capture["pitch_rad"]), capture.get("origin"), capture["control_base"],
            support_rect, surface_m, used.get("support_state"), final_centre_xy=final_centre_xy)
    ev = state.setdefault("support_evidence", {"near": []})
    ev["entry"] = {"verdict": verdict, **detail}
    return verdict, detail


# Test-only failure injections (--raised-inject; A2b-2 Codex r2 P2-3, the lead's approval 2026-12-04). Each changes a
# value outside the recorded port it follows -- the overlap hits, a capture's tilt window, the pallet height the lift
# verdict reads -- or ends the run at the first transport tick, so a replay with the record's arguments takes the same
# branch. Off (None), every function returns its input unchanged.
RAISED_INJECTS = ("pick_obstacle", "drop_obstacle", "far_tilt", "near_tilt", "loaded_core", "loaded_runner",
                  "contacts_unreadable")
INJECT_OBSTACLE_PATH = "/World/RaisedInject/Obstacle"
INJECT_OBSTACLE_HEIGHT_M = 0.2


def inject_refusal(inject: str | None, *, raised: bool, perception: bool) -> str | None:
    """Why the run cannot take this injection (None: it can): every kind needs a raised job, the tilt kinds a
    perception run (their windows are the captures')."""
    if inject is None:
        return None
    if not raised:
        return f"--raised-inject {inject} needs a raised job (a scene support under the pick or the drop)"
    if inject in ("far_tilt", "near_tilt") and not perception:
        return f"--raised-inject {inject} needs --use-perception (the tilt window is a capture's)"
    return None


def inject_hits(hits: list, inject: str | None, which: str, surface_m: float) -> list:
    """The overlap hits with one static obstacle standing on the surface added when the injection is this check's
    (``pick_obstacle`` / ``drop_obstacle``); the port's own list is left as it was."""
    if inject != f"{which}_obstacle":
        return hits
    return [*hits, {"path": INJECT_OBSTACLE_PATH, "rigid_body": "", "static": True,
                    "top_z_m": float(surface_m) + INJECT_OBSTACLE_HEIGHT_M, "rest_offset_m": 0.0, "injected": inject}]


def inject_tilt(window: dict, inject: str | None, kind: str, fired: list) -> dict:
    """The first ``kind`` capture's window (far / near) marked exceeded when the injection is that kind's tilt; the
    measured values are kept. ``fired`` (the run's record) takes the injection's name once."""
    name = f"{kind}_tilt"
    if inject != name or name in fired:
        return window
    fired.append(name)
    return {**window, "exceeded": True, "injected": name}


def inject_contacts(contacts, inject: str | None, phase: str, fired: list):
    """``contacts_unreadable``: the first transport physics step's contact report read as unreadable (None), so the
    support-contact record counts one unreadable step and the delivery verdict ends the run as contacts_unreadable
    (plan 3 item 6: a format-2 record with a contact-read failure, replayed through the step watch)."""
    if inject != "contacts_unreadable" or phase != "transport" or inject in fired:
        return contacts
    fired.append(inject)
    return None


def inject_pallet_z(z: float, inject: str | None, phase: str, pick_m: float) -> float:
    """``loaded_core``: during the lift the pallet reads at the pick surface, so the lift verdict fails as not lifted
    with the load on the forks (the core's own end, recovery_required:pallet_not_lifted)."""
    if inject == "loaded_core" and phase == "lift":
        return float(pick_m)
    return z
