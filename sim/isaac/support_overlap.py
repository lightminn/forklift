"""The Isaac side of a raised job's support checks (docs/plans/2026-12-04-lift-height-a2b-perception.md 2.8).

Two reads of the live stage, kept thin: what PhysX's ``overlap_box`` finds under a pallet (every collision shape the
rotated box touches, with what decides whether it is the floor), and the stage prerequisites (every collider's rest
offset and whether its transform or an ancestor's is time-sampled). The decisions are ``raised_job.overlap_blockers``
and ``raised_job.stage_refusal`` (CPU-tested); the stage-0 Isaac probe checks these reads on the standard stage.
"""

from __future__ import annotations

import math


REST_OFFSET_ATTR = "physxCollision:restOffset"  # PhysxSchema.PhysxCollisionAPI's attribute, read by name
PLANE_UP_TOL = 1e-6  # a plane counts as level only when its world normal is +z to this (sin of the tilt)


def _rest_offset(prim) -> float:
    """The effective ``physxCollision:restOffset`` (unset, or PhysX's automatic -inf: 0). Read by attribute name, so
    the check needs only pxr's core modules."""
    attr = prim.GetAttribute(REST_OFFSET_ATTR)
    value = attr.Get() if attr and attr.HasAuthoredValue() else None
    return 0.0 if value is None or not math.isfinite(float(value)) else float(value)


def _top_z(stage, prim, cache) -> float | None:
    """A plane's world z at its origin when its world normal is +z (Codex A2b-2 r1 P2-1: a tilted plane through z 0
    is not the floor -- None, so it blocks); otherwise the world bound's top. An empty bound: None.

    The normal is carried by the inverse of the linear part (Codex A2b-2 r2 P2: a sheared plane's axis direction is
    not its normal). USD matrices act on row vectors, q = p L + t: the plane {p . n = 0} becomes {q . (L^-1 n) = 0}.
    A singular transform cannot be judged: None."""
    import numpy as np
    from pxr import UsdGeom

    if prim.IsA(UsdGeom.Plane):
        world = np.array(UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(0), dtype=float)
        axis = UsdGeom.Plane(prim).GetAxisAttr().Get() or "Z"
        local = np.array([1.0 if a == axis else 0.0 for a in "XYZ"])
        linear = world[:3, :3]
        if abs(np.linalg.det(linear)) < 1e-12:
            return None
        normal = np.linalg.solve(linear, local)  # L^-1 n
        normal = normal / np.linalg.norm(normal)
        if math.hypot(normal[0], normal[1]) > PLANE_UP_TOL or normal[2] <= 0.0:
            return None
        return float(world[3, 2])
    box = cache.ComputeWorldBound(prim).ComputeAlignedRange()
    return None if box.IsEmpty() else float(box.GetMax()[2])


def _static(stage, rigid_body: str) -> bool:
    from pxr import UsdPhysics

    if not rigid_body:
        return True
    body = stage.GetPrimAtPath(rigid_body)
    return not (body.IsValid() and body.HasAPI(UsdPhysics.RigidBodyAPI))


def overlap_hits(stage, box: dict) -> list[dict]:
    """Every collision shape the rotated box (``raised_job.overlap_box``) overlaps now, as the records
    ``raised_job.overlap_blockers`` reads: path, rigid body, static, world top (None: empty bound), rest offset."""
    import carb
    from omni.physx import get_physx_scene_query_interface
    from pxr import Usd, UsdGeom

    cx, cy, cz = box["centre_m"]
    hx, hy, hz = box["half_extent_m"]
    half = box["yaw_rad"] / 2
    found = []

    def report(hit) -> bool:
        found.append((str(hit.collision), str(hit.rigid_body)))
        return True  # every hit, not the first

    get_physx_scene_query_interface().overlap_box(carb.Float3(hx, hy, hz), carb.Float3(cx, cy, cz),
                                                  carb.Float4(0.0, 0.0, math.sin(half), math.cos(half)), report, False)
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_])
    out = []
    for path, body in sorted(set(found)):
        prim = stage.GetPrimAtPath(path)
        out.append({"path": path, "rigid_body": body, "static": _static(stage, body),
                    "top_z_m": _top_z(stage, prim, cache) if prim.IsValid() else None,
                    "rest_offset_m": _rest_offset(prim) if prim.IsValid() else 0.0})
    return out


def stage_colliders(stage) -> list[dict]:
    """Every prim with a collision API: its effective rest offset and whether its transform or an ancestor's has time
    samples (``raised_job.stage_refusal`` skips the robot and the pallet)."""
    from pxr import Usd, UsdGeom, UsdPhysics

    def sampled(prim) -> bool:
        p = prim
        while p.IsValid() and str(p.GetPath()) != "/":
            if p.IsA(UsdGeom.Xformable):
                for op in UsdGeom.Xformable(p).GetOrderedXformOps():
                    if op.GetAttr().GetNumTimeSamples() > 0:
                        return True
            p = p.GetParent()
        return False

    # instance proxies too (Codex A2b-2 r1 P2-1): a collider inside an instanced prototype is otherwise never visited
    return [{"path": str(prim.GetPath()), "rest_offset_m": _rest_offset(prim), "time_sampled": sampled(prim)}
            for prim in Usd.PrimRange(stage.GetPseudoRoot(), Usd.TraverseInstanceProxies())
            if prim.HasAPI(UsdPhysics.CollisionAPI)]
