"""Isaac-only scene construction; import after starting SimulationApp."""

import math
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import omni.kit.commands
from isaacsim.core.api import World
from isaacsim.core.prims import SingleRigidPrim
from pxr import Gf, PhysxSchema, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade

from forklift_core.planning.pallet_mission import AssetSpec

import raised_job  # the lift drive's stiffness is the raised job's sag spring (one constant)

FACTORY_PROPS = (
    "SM_BarelPlastic_A_01.usd",
    "SM_CratePlastic_D_01.usd",
    "SM_CardBoxA_02.usd",
)


def bounds_of(prim: Usd.Prim) -> tuple[np.ndarray, np.ndarray]:
    """World bounds include visual geometry, conservatively enclosing props."""
    cache = UsdGeom.BBoxCache(
        Usd.TimeCode.Default(),
        [UsdGeom.Tokens.default_, UsdGeom.Tokens.render, UsdGeom.Tokens.proxy],
    )
    box = cache.ComputeWorldBound(prim).ComputeAlignedRange()
    low, high = np.array(box.GetMin()), np.array(box.GetMax())
    if not np.isfinite([low, high]).all() or np.any(high <= low):
        raise RuntimeError(f"Asset bounds are missing or invalid: {prim.GetPath()}")
    return low, high


def read_catalogue(
    stage: Usd.Stage,
    app,
    asset_root: str,
    filenames: tuple[str, ...] = FACTORY_PROPS,
    prim_prefix: str = "/World/Catalogue_",
) -> tuple[list, dict]:
    """Read dimensions from official USD assets, retaining origin offsets."""
    catalogue, offsets = [], {}
    for index, filename in enumerate(filenames):
        uri = asset_root.rstrip("/") + "/" + filename
        prim = stage.DefinePrim(f"{prim_prefix}{index}", "Xform")
        prim.GetReferences().AddReference(uri)
        for _ in range(10):
            app.update()
        low, high = bounds_of(prim)
        dimensions = high - low
        if np.any(dimensions > 3.0) or np.any(dimensions < 0.05):
            raise RuntimeError(f"Unexpected metre scale for {uri}: {dimensions}")
        catalogue.append(AssetSpec(uri, *map(float, dimensions)))
        offsets[uri] = [
            float((low[0] + high[0]) / 2),
            float((low[1] + high[1]) / 2),
            float(low[2]),
        ]
        prim.SetActive(False)
    return catalogue, offsets


def expand_instances(prim: Usd.Prim) -> None:
    """Make only the execution-layer instance copies editable."""
    for _ in range(8):
        instances = [p for p in Usd.PrimRange(prim) if p.IsInstance()]
        if not instances:
            return
        for item in instances:
            item.SetInstanceable(False)
    raise RuntimeError("Unexpected nested instance depth")


def add_props(stage: Usd.Stage, app, props, offsets: dict, *, mesh_collision: bool = True) -> list[dict]:
    """Place actual factory assets as static collision objects, without rescaling.

    mesh_collision False (plan v10 prism colliders): the meshes stay visible
    but do not collide; add_prism_colliders gives each prop its column.
    """
    records = []
    for index, placed in enumerate(props):
        rect = placed.rectangle
        prim = stage.DefinePrim(f"/World/RandomProps/Prop_{index}", "Xform")
        prim.GetReferences().AddReference(placed.asset.uri)
        center_x, center_y, floor = offsets[placed.asset.uri]
        c, s = math.cos(rect.yaw_rad), math.sin(rect.yaw_rad)
        transform = UsdGeom.Xformable(prim)
        transform.ClearXformOpOrder()
        transform.AddTranslateOp().Set(
            Gf.Vec3d(
                rect.x_m - c * center_x + s * center_y,
                rect.y_m - s * center_x - c * center_y,
                -floor,
            )
        )
        transform.AddOrientOp().Set(
            Gf.Quatf(math.cos(rect.yaw_rad / 2), 0, 0, math.sin(rect.yaw_rad / 2))
        )
        for _ in range(6):
            app.update()
        expand_instances(prim)
        count = 0
        for child in Usd.PrimRange(prim):
            if child.HasAPI(UsdPhysics.RigidBodyAPI):
                child.RemoveAPI(UsdPhysics.RigidBodyAPI)
            if child.HasAPI(UsdPhysics.ArticulationRootAPI):
                child.RemoveAPI(UsdPhysics.ArticulationRootAPI)
            if child.IsA(UsdGeom.Mesh):
                UsdPhysics.CollisionAPI.Apply(child).CreateCollisionEnabledAttr(mesh_collision)
                if mesh_collision:
                    UsdPhysics.MeshCollisionAPI.Apply(child).CreateApproximationAttr("none")
                count += 1
            elif not mesh_collision and child.HasAPI(UsdPhysics.CollisionAPI):
                UsdPhysics.CollisionAPI(child).CreateCollisionEnabledAttr(False)
        if not count:
            raise RuntimeError(
                f"Factory prop has no collision mesh: {placed.asset.uri}"
            )
        low, high = bounds_of(prim)
        records.append(
            {
                "path": str(prim.GetPath()),
                "asset_uri": placed.asset.uri,
                "collision_meshes": count,
                "world_bounds_min_m": low.tolist(),
                "world_bounds_max_m": high.tolist(),
            }
        )
    return records


def add_factory_items(stage: Usd.Stage, app, work_items, loads, offsets: dict, *,
                      mesh_collision: bool = True) -> dict:
    """Place factory work items and their stacked loads as static colliders.

    The same per-prop handling as add_props -- measured origin offsets, no
    rescaling, rigid-body APIs removed, every mesh a triangle-mesh collider --
    but all references are defined first and the stage is updated once, since
    a few hundred props with per-prop updates would dominate start-up time.
    """
    placements = [(item, 0.0) for item in work_items] + [
        (load, load.base_height_m) for load in loads
    ]
    prims = []
    for index, (placed, base_height) in enumerate(placements):
        rect = placed.rectangle
        prim = stage.DefinePrim(f"/World/Factory/Item_{index}", "Xform")
        prim.GetReferences().AddReference(placed.asset.uri)
        center_x, center_y, floor = offsets[placed.asset.uri]
        c, s = math.cos(rect.yaw_rad), math.sin(rect.yaw_rad)
        transform = UsdGeom.Xformable(prim)
        transform.ClearXformOpOrder()
        transform.AddTranslateOp().Set(
            Gf.Vec3d(
                rect.x_m - c * center_x + s * center_y,
                rect.y_m - s * center_x - c * center_y,
                base_height - floor,
            )
        )
        transform.AddOrientOp().Set(
            Gf.Quatf(math.cos(rect.yaw_rad / 2), 0, 0, math.sin(rect.yaw_rad / 2))
        )
        prims.append(prim)
    for _ in range(10):
        app.update()
    meshes = 0
    for prim, (placed, _) in zip(prims, placements, strict=True):
        expand_instances(prim)
        count = 0
        for child in Usd.PrimRange(prim):
            if child.HasAPI(UsdPhysics.RigidBodyAPI):
                child.RemoveAPI(UsdPhysics.RigidBodyAPI)
            if child.HasAPI(UsdPhysics.ArticulationRootAPI):
                child.RemoveAPI(UsdPhysics.ArticulationRootAPI)
            if child.IsA(UsdGeom.Mesh):
                UsdPhysics.CollisionAPI.Apply(child).CreateCollisionEnabledAttr(mesh_collision)
                if mesh_collision:
                    UsdPhysics.MeshCollisionAPI.Apply(child).CreateApproximationAttr("none")
                count += 1
            elif not mesh_collision and child.HasAPI(UsdPhysics.CollisionAPI):
                UsdPhysics.CollisionAPI(child).CreateCollisionEnabledAttr(False)
        if not count:
            raise RuntimeError(
                f"Factory item has no collision mesh: {placed.asset.uri}"
            )
        meshes += count
    return {
        "root": "/World/Factory",
        "work_items": len(work_items),
        "loads": len(loads),
        "collision_meshes": meshes,
    }


def add_prism_colliders(stage: Usd.Stage, columns, root: str = "/World/PrismColliders") -> dict:
    """One invisible box collider per kept prop: its floor rectangle up to its top.

    Plan v10 D0 (Codex v10 3rd P1-1): with the meshes' collision off, the
    LiDAR raycast, the SLAM scans, the docking reference scan and PhysX
    contact all meet the column, so the operating assumption (no part of an
    obstacle below the 1.05 m plane reaches past its section there) holds by
    construction. The evaluator already judges the same floor rectangles.
    """
    count = 0
    for index, (rect, top_m) in enumerate(columns):
        cube = UsdGeom.Cube.Define(stage, f"{root}/Column_{index}")
        cube.CreateSizeAttr(1.0)
        xf = UsdGeom.XformCommonAPI(cube)
        xf.SetTranslate(Gf.Vec3d(float(rect.x_m), float(rect.y_m), float(top_m) / 2))
        xf.SetRotate(Gf.Vec3f(0.0, 0.0, float(math.degrees(rect.yaw_rad))))
        xf.SetScale(Gf.Vec3f(float(rect.length_m), float(rect.width_m), float(top_m)))
        UsdPhysics.CollisionAPI.Apply(cube.GetPrim()).CreateCollisionEnabledAttr(True)
        UsdGeom.Imageable(cube.GetPrim()).MakeInvisible()
        count += 1
    return {"root": root, "columns": count}


def _colour_material(stage: Usd.Stage, path: str, colour) -> UsdShade.Material:
    from pxr import Sdf

    material = UsdShade.Material.Define(stage, path)
    shader = UsdShade.Shader.Define(stage, path + "/Shader")
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(tuple(float(c) for c in colour))
    shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.8)
    material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
    return material


def add_scene_boxes(stage: Usd.Stage, visuals, root: str = "/World/Scene") -> dict:
    """A scene file's walls (solid boxes that collide) and floor patches (2 mm, drawn only).

    Each box is one cube scaled to its rectangle and height, standing on the floor; the
    pallets of the scene file go in after the mission pallet (add_scene_pallets).
    """
    walls = floors = 0
    for index, visual in enumerate(v for v in visuals if v.kind in ("wall", "floor")):
        r = visual.rectangle
        height = visual.height_m if visual.kind == "wall" else 0.002
        cube = UsdGeom.Cube.Define(stage, f"{root}/{visual.kind.capitalize()}_{index}")
        cube.CreateSizeAttr(1.0)
        xf = UsdGeom.XformCommonAPI(cube)
        xf.SetTranslate(Gf.Vec3d(float(r.x_m), float(r.y_m), height / 2))
        xf.SetRotate(Gf.Vec3f(0.0, 0.0, float(math.degrees(r.yaw_rad))))
        xf.SetScale(Gf.Vec3f(float(r.length_m), float(r.width_m), height))
        material = _colour_material(stage, f"{root}/Looks/Colour_{index}", visual.colour)
        UsdShade.MaterialBindingAPI.Apply(cube.GetPrim()).Bind(material)
        if visual.kind == "wall":
            UsdPhysics.CollisionAPI.Apply(cube.GetPrim()).CreateCollisionEnabledAttr(True)
            walls += 1
        else:
            floors += 1
    return {"root": root, "walls": walls, "floors": floors}


def add_scene_supports(stage: Usd.Stage, supports, root: str = raised_job.SUPPORT_ROOT) -> dict:
    """A scene's supports (lift-height plan 3.1): solid boxes from the floor to each one's top, named by the support
    (the contact report and the load evidence read them by path); the planner never sees them."""
    paths = {}
    for support in supports:
        if not support.name.replace("_", "").isalnum():
            raise ValueError(f"support name {support.name!r} is not a prim name")
        r = support.rectangle
        top = float(support.top_m)
        cube = UsdGeom.Cube.Define(stage, f"{root}/{support.name}")
        cube.CreateSizeAttr(1.0)
        xf = UsdGeom.XformCommonAPI(cube)
        xf.SetTranslate(Gf.Vec3d(float(r.x_m), float(r.y_m), top / 2))
        xf.SetRotate(Gf.Vec3f(0.0, 0.0, float(math.degrees(r.yaw_rad))))
        xf.SetScale(Gf.Vec3f(float(r.length_m), float(r.width_m), top))
        material = _colour_material(stage, f"{root}/Looks/{support.name}", support.colour)
        UsdShade.MaterialBindingAPI.Apply(cube.GetPrim()).Bind(material)
        UsdPhysics.CollisionAPI.Apply(cube.GetPrim()).CreateCollisionEnabledAttr(True)
        paths[support.name] = {"path": f"{root}/{support.name}", "top_m": top}
    return paths


def add_scene_pallets(stage: Usd.Stage, app, pallet_usd: Path, visuals, root: str = "/World/ScenePallets") -> list[str]:
    """Static copies of the mission pallet (the URDF import create_pallet wrote) at the scene's
    pallet rectangles: the same boxes and colliders, without a rigid body, on the floor."""
    paths = []
    for index, visual in enumerate(v for v in visuals if v.kind == "pallet"):
        r = visual.rectangle
        # The pose goes on a holder; the referenced pallet keeps the transform ops its import wrote.
        holder = UsdGeom.Xform.Define(stage, f"{root}/Pallet_{index}")
        xf = UsdGeom.XformCommonAPI(holder)
        xf.SetTranslate(Gf.Vec3d(float(r.x_m), float(r.y_m), 0.0))
        xf.SetRotate(Gf.Vec3f(0.0, 0.0, float(math.degrees(r.yaw_rad))))
        prim = stage.DefinePrim(f"{root}/Pallet_{index}/Asset", "Xform")
        prim.GetReferences().AddReference(str(pallet_usd))
        paths.append(str(holder.GetPrim().GetPath()))
    for _ in range(6):
        app.update()
    for path in paths:
        for child in Usd.PrimRange(stage.GetPrimAtPath(path)):
            if child.HasAPI(UsdPhysics.RigidBodyAPI):
                child.RemoveAPI(UsdPhysics.RigidBodyAPI)
            if child.HasAPI(UsdPhysics.ArticulationRootAPI):
                child.RemoveAPI(UsdPhysics.ArticulationRootAPI)
            if child.HasAPI(UsdPhysics.MassAPI):
                child.RemoveAPI(UsdPhysics.MassAPI)
    return paths


def hide_overhead(stage: Usd.Stage, root: str = "/World/Environment") -> list[str]:
    """Hide warehouse parts lying wholly above 3 m, for a top-down overview.

    Only visibility changes: the ceiling, roof trusses, lamp shades and upper
    wall courses keep their colliders, and every light stays on. The 2D LiDAR
    plane at about 1 m never reaches these parts either way.
    """
    cache = UsdGeom.BBoxCache(
        Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render]
    )
    hidden = []
    for prim in stage.GetPrimAtPath(root).GetChildren():
        # Rect lights have an extent, so the height test alone would put the
        # hall in the dark; anything holding a light stays visible.
        if any(item.HasAPI(UsdLux.LightAPI) for item in Usd.PrimRange(prim)):
            continue
        box = cache.ComputeWorldBound(prim).ComputeAlignedRange()
        if box.IsEmpty() or box.GetMin()[2] < 3.0:
            continue
        UsdGeom.Imageable(prim).MakeInvisible()
        hidden.append(str(prim.GetPath()))
    return hidden


def add_destination(stage: Usd.Stage, x_m: float, y_m: float, path: str = "/World/Destination",
                    lift_m: float = 0.0) -> str:
    """Visible green floor ring, with no collision or rigid-body API (``lift_m`` above the floor: a raised drop's
    surface, lift-height plan 4.1)."""
    mesh = UsdGeom.Mesh.Define(stage, path)
    points, faces, indices = [], [], []
    segments = 96
    for i in range(segments):
        angle = 2 * math.pi * i / segments
        for radius in [0.59, 0.67]:
            points.append(
                (x_m + radius * math.cos(angle), y_m + radius * math.sin(angle), lift_m + 0.006)
            )
        faces.append(4)
        j = (i + 1) % segments
        indices.extend([2 * i, 2 * i + 1, 2 * j + 1, 2 * j])
    mesh.CreatePointsAttr(points)
    mesh.CreateFaceVertexCountsAttr(faces)
    mesh.CreateFaceVertexIndicesAttr(indices)
    mesh.CreateDoubleSidedAttr(True)
    material = UsdShade.Material.Define(stage, path + "Material")
    shader = UsdShade.Shader.Define(stage, path + "Material/Shader")
    from pxr import Sdf

    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(
        (0.01, 0.9, 0.04)
    )
    shader.CreateInput("emissiveColor", Sdf.ValueTypeNames.Color3f).Set(
        (0.0, 0.35, 0.01)
    )
    shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(1.0)
    material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
    UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(material)
    return path


def add_path_display(stage: Usd.Stage, path, name: str, colour: tuple) -> None:
    """A raised visual line documents the planned axle path, not a collision object."""
    line = UsdGeom.BasisCurves.Define(stage, "/World/PlannedPaths/" + name)
    line.CreateTypeAttr("linear")
    line.CreateCurveVertexCountsAttr([len(path.poses)])
    line.CreatePointsAttr([(float(p[0]), float(p[1]), 0.012) for p in path.poses])
    line.CreateWidthsAttr([0.018])
    line.CreateDisplayColorAttr([Gf.Vec3f(*colour)])


def create_pallet(
    world: World,
    stage: Usd.Stage,
    app,
    urdf_path: Path,
    output: Path,
    site,
    mass_kg: float,
    *,
    prim_path: str = "/World/Pallet",
    name: str = "pallet",
    usd: Path | None = None,
    base_z_m: float = 0.0,
) -> SingleRigidPrim:
    """Import original pallet boxes with explicitly synthetic uniform-volume inertia, and place one at ``site``
    (``prim_path``, scene object ``name``). ``usd``: a pallet already imported (a session's next pallets reuse the
    first one's import, plan 2026-10-22-rigid-session-pallets 2.1)."""
    if usd is None:
        usd = import_pallet_usd(urdf_path, output, mass_kg)
    return place_pallet(world, stage, app, usd, site, prim_path=prim_path, name=name, base_z_m=base_z_m)


def import_pallet_usd(urdf_path: Path, output: Path, mass_kg: float) -> Path:
    """The pallet URDF with synthetic uniform-volume inertia, imported once to ``output/pallet.usd``."""
    # Assign synthetic mass using the exact 22 source boxes and parallel-axis theorem.
    tree = ET.parse(urdf_path)
    link = tree.getroot().find("link")
    assert link.find("inertial") is None, (
        "Revisit mass handling if the source gains inertial data"
    )
    parts = []
    for collision in link.findall("collision"):
        size = np.fromstring(collision.find("geometry/box").get("size"), sep=" ")
        center = np.fromstring(collision.find("origin").get("xyz"), sep=" ")
        parts.append((size, center, float(np.prod(size))))
    volume = sum(p[2] for p in parts)
    com = sum(p[1] * p[2] for p in parts) / volume
    inertia = np.zeros((3, 3))
    for size, center, part_volume in parts:
        mass = mass_kg * part_volume / volume
        sx, sy, sz = size
        inertia += (
            np.diag([sy * sy + sz * sz, sx * sx + sz * sz, sx * sx + sy * sy])
            * mass
            / 12
        )
        delta = center - com
        inertia += mass * (np.dot(delta, delta) * np.eye(3) - np.outer(delta, delta))
    inertial = ET.SubElement(link, "inertial")
    ET.SubElement(inertial, "origin", xyz=" ".join(map(str, com)), rpy="0 0 0")
    ET.SubElement(inertial, "mass", value=str(mass_kg))
    ET.SubElement(
        inertial,
        "inertia",
        **{
            name: str(inertia[i, j])
            for name, i, j in [
                ("ixx", 0, 0),
                ("iyy", 1, 1),
                ("izz", 2, 2),
                ("ixy", 0, 1),
                ("ixz", 0, 2),
                ("iyz", 1, 2),
            ]
        },
    )
    runtime_urdf = output / "pallet_with_synthetic_inertia.urdf"
    tree.write(runtime_urdf, encoding="utf-8", xml_declaration=True)
    ok, config = omni.kit.commands.execute("URDFCreateImportConfig")
    assert ok
    config.fix_base = False
    config.make_default_prim = True
    config.import_inertia_tensor = True
    config.create_physics_scene = False
    config.collision_from_visuals = False
    ok, imported = omni.kit.commands.execute(
        "URDFParseAndImportFile",
        urdf_path=str(runtime_urdf),
        import_config=config,
        dest_path=str(output / "pallet.usd"),
    )
    assert ok, "Pallet import failed"
    return output / "pallet.usd"


def place_pallet(world: World, stage: Usd.Stage, app, usd: Path, site, *, prim_path: str = "/World/Pallet",
                 name: str = "pallet", base_z_m: float = 0.0) -> SingleRigidPrim:
    """One free rigid pallet referencing ``usd`` at ``prim_path``, spawned 15 mm above ``site`` (above its support's
    top ``base_z_m``, lift-height plan 4)."""
    stage.DefinePrim(prim_path, "Xform").GetReferences().AddReference(str(usd))
    for _ in range(10):
        app.update()
    rigid = [
        p
        for p in Usd.PrimRange(stage.GetPrimAtPath(prim_path))
        if p.HasAPI(UsdPhysics.RigidBodyAPI)
    ]
    assert len(rigid) == 1, [str(p.GetPath()) for p in rigid]
    for p in Usd.PrimRange(stage.GetPrimAtPath(prim_path)):
        assert not p.IsA(UsdPhysics.Joint), (
            "Pallet must be free, without a fixed attachment"
        )
        if p.HasAPI(UsdPhysics.ArticulationRootAPI):
            p.RemoveAPI(UsdPhysics.ArticulationRootAPI)
    pallet = world.scene.add(
        SingleRigidPrim(
            prim_path=str(rigid[0].GetPath()),
            name=name,
            position=np.array([site.x_m, site.y_m, base_z_m + 0.015]),
            orientation=np.array(
                [math.cos(site.yaw_rad / 2), 0, 0, math.sin(site.yaw_rad / 2)]
            ),
        )
    )
    return pallet


def plant_readback(stage: Usd.Stage) -> dict:
    """The run's plant as the stage holds it after configure_drives (new plant candidate V0): every
    collider's bound physics material counted by (root, material, compliant stiffness, damping,
    acceleration-spring flag), the colliders with a compliant contact by path, the rigid bodies with
    neither an authored mass nor a collider (PhysX gives those a default mass), and the articulation's
    solver iterations."""
    counts, compliant, massless, solver = {}, [], [], {}
    for prim in Usd.PrimRange(stage.GetPseudoRoot(), Usd.TraverseInstanceProxies()):
        path = str(prim.GetPath())
        if prim.HasAPI(UsdPhysics.CollisionAPI):
            material, _ = UsdShade.MaterialBindingAPI(prim).ComputeBoundMaterial("physics")
            mprim = material.GetPrim() if material else None

            def value(name):
                attr = mprim.GetAttribute(name) if mprim else None
                return attr.Get() if attr and attr.IsValid() and attr.HasAuthoredValue() else None

            key = (path.split("/")[2] if path.count("/") >= 2 else path, str(mprim.GetPath()) if mprim else None,
                   value("physxMaterial:compliantContactStiffness"), value("physxMaterial:compliantContactDamping"),
                   value("physxMaterial:compliantContactAccelerationSpring"),
                   value("physics:staticFriction"), value("physics:dynamicFriction"))
            counts[key] = counts.get(key, 0) + 1
            if key[2]:
                compliant.append(path)
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            mass = UsdPhysics.MassAPI(prim).GetMassAttr().Get() if prim.HasAPI(UsdPhysics.MassAPI) else None
            has_collider = any(p.HasAPI(UsdPhysics.CollisionAPI) for p in Usd.PrimRange(prim, Usd.TraverseInstanceProxies()))
            if not mass and not has_collider:
                massless.append(path)
        if prim.HasAPI(UsdPhysics.ArticulationRootAPI):
            physx = PhysxSchema.PhysxArticulationAPI(prim)
            solver[path] = [physx.GetSolverPositionIterationCountAttr().Get(), physx.GetSolverVelocityIterationCountAttr().Get()]
    return {
        "materials": [{"root": k[0], "material": k[1], "compliant_stiffness": k[2], "compliant_damping": k[3],
                       "acceleration_spring": k[4], "static_friction": k[5], "dynamic_friction": k[6],
                       "colliders": n} for k, n in sorted(counts.items(), key=str)],
        "compliant_colliders": compliant,
        "massless_bodies": massless,
        "articulation_solver_iterations": solver,
    }


def tyre_contact_readback(stage: Usd.Stage) -> list[dict]:
    """Every robot collider's bound physics material and its friction / compliant-contact values, read
    back from the stage after configure_drives (the plant record: the same base USD hash is not the
    same plant once a run-time material changes)."""
    out = []
    for prim in Usd.PrimRange(stage.GetPrimAtPath("/World/Forklift")):
        if not prim.HasAPI(UsdPhysics.CollisionAPI) or "_tire_collision" not in str(prim.GetPath()):
            continue
        material, _ = UsdShade.MaterialBindingAPI(prim).ComputeBoundMaterial("physics")
        mprim = material.GetPrim() if material else None

        def value(name):
            attr = mprim.GetAttribute(name) if mprim else None
            return attr.Get() if attr and attr.IsValid() and attr.HasAuthoredValue() else None

        out.append({
            "collider": str(prim.GetPath()),
            "material": str(mprim.GetPath()) if mprim else None,
            "static_friction": value("physics:staticFriction"),
            "dynamic_friction": value("physics:dynamicFriction"),
            "compliant_stiffness": value("physxMaterial:compliantContactStiffness"),
            "compliant_damping": value("physxMaterial:compliantContactDamping"),
            # The combine modes apply only when both materials are compliant (Omni Physics 107.3); against the
            # rigid floor material the tyre's own stiffness and damping are used as authored.
            "damping_combine_mode": value("physxMaterial:dampingCombineMode"),
            "friction_combine_mode": value("physxMaterial:frictionCombineMode"),
        })
    return out


def configure_drives(
    stage: Usd.Stage,
    settings: dict,
    *,
    expected_pallet_box_count: int | None,
    pallet_roots: tuple = ("/World/Pallet",),
) -> dict:
    """Set documented synthetic dynamics on the execution scene only.

    expected_pallet_box_count=None means the scene holds no pallet to lift. ``pallet_roots``: every liftable
    pallet's root (a session's several, plan 2026-10-22-rigid-session-pallets 2.1), each set and box-counted alike.
    """
    physics_material = UsdShade.Material.Define(stage, "/World/ContactMaterial")
    material_api = UsdPhysics.MaterialAPI.Apply(physics_material.GetPrim())
    material_api.CreateStaticFrictionAttr(settings["static_friction"])
    material_api.CreateDynamicFrictionAttr(settings["dynamic_friction"])
    material_api.CreateRestitutionAttr(0.0)
    if settings.get("contact_stiffness_n_per_m") is not None:
        # Diagnostic (EPAL 6 fork spacing plan, cause survey after the S4 rerun): a compliant contact
        # spreads the weight over all four wheels instead of the rigid solver's diagonal pair. Off
        # (rigid contact) unless a settings file sets it.
        physx_material = PhysxSchema.PhysxMaterialAPI.Apply(physics_material.GetPrim())
        physx_material.CreateCompliantContactStiffnessAttr(float(settings["contact_stiffness_n_per_m"]))
        physx_material.CreateCompliantContactDampingAttr(float(settings.get("contact_damping_n_s_per_m", 0.0)))
    roots = ["/World/Forklift"]
    if expected_pallet_box_count is not None:
        roots.extend(pallet_roots)
    # Importer stores collision groups as instances; edit the stage copy only.
    for root_path in roots:
        instances = [
            p
            for p in Usd.PrimRange(stage.GetPrimAtPath(root_path))
            if p.IsInstance() and "collisions" in str(p.GetPath())
        ]
        for prim in instances:
            prim.SetInstanceable(False)
        print("COLLISION_INSTANCES_EXPANDED", root_path, len(instances), flush=True)
    # EPAL 6 fork spacing plan, new plant candidate: the four tyre colliders alone get a compliant
    # contact (a rigid four-wheel stance settled onto a diagonal pair); every other robot, pallet and
    # floor contact keeps the rigid material. Off unless a settings file sets the stiffness.
    if settings.get("tyre_contact_stiffness_n_per_m") is not None and settings.get("contact_stiffness_n_per_m") is not None:
        raise ValueError("the diagnostic common compliant contact and the tyre-only one exclude each other")
    tyre_material = None
    if settings.get("tyre_contact_stiffness_n_per_m") is not None:
        tyre_material = UsdShade.Material.Define(stage, "/World/TyreContactMaterial")
        tyre_api = UsdPhysics.MaterialAPI.Apply(tyre_material.GetPrim())
        tyre_api.CreateStaticFrictionAttr(settings["static_friction"])
        tyre_api.CreateDynamicFrictionAttr(settings["dynamic_friction"])
        tyre_api.CreateRestitutionAttr(0.0)
        tyre_physx = PhysxSchema.PhysxMaterialAPI.Apply(tyre_material.GetPrim())
        tyre_physx.CreateCompliantContactStiffnessAttr(float(settings["tyre_contact_stiffness_n_per_m"]))
        tyre_physx.CreateCompliantContactDampingAttr(float(settings["tyre_contact_damping_n_s_per_m"]))
        if settings.get("tyre_damping_combine_max"):
            # Cause separation E (diagnostic, --steering-probe only): a null control -- the combine mode
            # applies only between two compliant materials, so against the rigid floor nothing changes.
            tyre_physx.CreateDampingCombineModeAttr("max")
    # Slip check plan (diagnostic): a pallet-only material with its own friction, so a carried load can slide on the
    # forks (the real-slip counterexample). Combined by "min" against the forks' material -- PhysX averages two
    # materials by default, which would keep half the forks' friction. Off unless a settings file sets it.
    pallet_material = None
    if settings.get("pallet_contact_friction") is not None:
        pallet_material = UsdShade.Material.Define(stage, "/World/PalletContactMaterial")
        pallet_api = UsdPhysics.MaterialAPI.Apply(pallet_material.GetPrim())
        pallet_api.CreateStaticFrictionAttr(float(settings["pallet_contact_friction"]))
        pallet_api.CreateDynamicFrictionAttr(float(settings["pallet_contact_friction"]))
        pallet_api.CreateRestitutionAttr(0.0)
        PhysxSchema.PhysxMaterialAPI.Apply(pallet_material.GetPrim()).CreateFrictionCombineModeAttr("min")
    collision_counts = {}
    for root_path in roots:
        collision_counts[root_path] = 0
        for prim in Usd.PrimRange(stage.GetPrimAtPath(root_path)):
            if prim.HasAPI(UsdPhysics.CollisionAPI):
                collision_counts[root_path] += 1
                contact = PhysxSchema.PhysxCollisionAPI.Apply(prim)
                contact.CreateContactOffsetAttr(0.002)
                contact.CreateRestOffsetAttr(0.0)
                tyre = tyre_material is not None and root_path == "/World/Forklift" and "_tire_collision" in str(prim.GetPath())
                load = pallet_material is not None and root_path in pallet_roots
                UsdShade.MaterialBindingAPI.Apply(prim).Bind(
                    pallet_material if load else tyre_material if tyre else physics_material,
                    UsdShade.Tokens.strongerThanDescendants, "physics"
                )
            if prim.HasAPI(UsdPhysics.ArticulationRootAPI):
                physics = PhysxSchema.PhysxArticulationAPI.Apply(prim)
                # 32/8 unless a convergence check sets them (new plant candidate V4).
                physics.CreateSolverPositionIterationCountAttr(int(settings.get("solver_position_iterations", 32)))
                physics.CreateSolverVelocityIterationCountAttr(int(settings.get("solver_velocity_iterations", 8)))
            if prim.IsA(UsdPhysics.RevoluteJoint) or prim.IsA(
                UsdPhysics.PrismaticJoint
            ):
                is_lift = prim.IsA(UsdPhysics.PrismaticJoint)
                wheel = "spin" in prim.GetName()
                drive = UsdPhysics.DriveAPI.Apply(
                    prim, "linear" if is_lift else "angular"
                )
                drive.CreateTypeAttr("force")
                drive.CreateStiffnessAttr(
                    0.0
                    if wheel
                    else (raised_job.LIFT_DRIVE_STIFFNESS_N_PER_M if is_lift else settings["steering_stiffness"])
                )
                drive.CreateDampingAttr(
                    400.0
                    if is_lift
                    else (float(settings.get("wheel_drive_damping", 20.0)) if wheel else settings["steering_damping"])
                )
                drive.CreateMaxForceAttr(
                    settings["lift_force_n"]
                    if is_lift
                    else (
                        settings["wheel_torque_nm"]
                        if wheel
                        else settings["steering_torque_nm"]
                    )
                )
                drive.CreateTargetPositionAttr(0.0)
                drive.CreateTargetVelocityAttr(0.0)
                if wheel and settings.get("max_wheel_rate_rad_s") is not None:
                    # The imported model caps wheel joints at its assumed
                    # 8 rad/s; a settings file may set another synthetic cap
                    # on this execution stage (PhysX angular units: degrees).
                    PhysxSchema.PhysxJointAPI.Apply(prim).CreateMaxJointVelocityAttr(
                        math.degrees(settings["max_wheel_rate_rad_s"])
                    )
    # Box-count match only confirms collision prims imported correctly -- it
    # is not a dimension or layout check (that is
    # assert_pallet_urdf_matches_named_boxes, run before spawn).
    if expected_pallet_box_count is not None:
        for root_path in pallet_roots:
            assert collision_counts[root_path] == expected_pallet_box_count, (
                collision_counts
            )

    return collision_counts
