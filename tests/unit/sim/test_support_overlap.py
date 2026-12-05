"""The Isaac-side stage reads of a raised job's support checks (sim/isaac/support_overlap.py; A2b plan 2.8) on
in-memory USD stages: a plane is the floor only when level, the collider walk enters instances, the rest offset is
read by attribute. Needs pxr's core modules only (skipped without them, as on ws1's test venv)."""

import importlib.util
import math
from pathlib import Path

import pytest

pxr = pytest.importorskip("pxr")
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics  # noqa: E402

ROOT = Path(__file__).resolve().parents[3]
SPEC = importlib.util.spec_from_file_location("support_overlap_t", ROOT / "sim/isaac/support_overlap.py")
SO = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(SO)


def _stage():
    stage = Usd.Stage.CreateInMemory()
    UsdGeom.Xform.Define(stage, "/World")
    return stage


def _cache():
    return UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_])


@pytest.mark.parametrize("tilt_deg, top", [(0.0, 0.0), (15.0, None), (180.0, None)])
def test_a_plane_is_the_floor_only_when_its_world_normal_is_up(tilt_deg, top):
    stage = _stage()
    plane = UsdGeom.Plane.Define(stage, "/World/Ground")
    plane.AddRotateXOp().Set(tilt_deg)  # origin z stays 0
    got = SO._top_z(stage, plane.GetPrim(), _cache())
    assert got == top


@pytest.mark.parametrize("shear, top", [(0.2, None), (0.0, 0.0)])
def test_a_sheared_plane_is_judged_by_its_true_normal(shear, top):
    """Codex A2b-2 r2 P2: z' = z + 0.2 x moves the axis +z onto +z still, but the surface z' = 0.2 x is tilted
    (normal about (-0.196, 0, 0.981)); the inverse of the linear part carries the normal."""
    stage = _stage()
    plane = UsdGeom.Plane.Define(stage, "/World/Ground")
    m = Gf.Matrix4d(1.0)
    m.SetRow(0, Gf.Vec4d(1.0, 0.0, shear, 0.0))  # row vectors: x picks up shear in z
    plane.AddTransformOp().Set(m)
    assert SO._top_z(stage, plane.GetPrim(), _cache()) == top


def test_a_plane_with_another_axis_turned_up_is_level():
    stage = _stage()
    plane = UsdGeom.Plane.Define(stage, "/World/Ground")
    plane.GetAxisAttr().Set("X")
    plane.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, 0.0008))
    plane.AddRotateYOp().Set(-90.0)  # local +X -> world +Z
    assert SO._top_z(stage, plane.GetPrim(), _cache()) == pytest.approx(0.0008)


def test_a_box_reads_its_world_top_and_an_empty_bound_is_none():
    stage = _stage()
    cube = UsdGeom.Cube.Define(stage, "/World/Plate")
    cube.GetSizeAttr().Set(0.008)
    assert SO._top_z(stage, cube.GetPrim(), _cache()) == pytest.approx(0.004)
    empty = UsdGeom.Xform.Define(stage, "/World/Nothing")
    assert SO._top_z(stage, empty.GetPrim(), _cache()) is None


def test_the_rest_offset_is_read_by_name_and_unset_or_minus_infinity_is_zero():
    stage = _stage()
    prim = UsdGeom.Cube.Define(stage, "/World/A").GetPrim()
    assert SO._rest_offset(prim) == 0.0
    attr = prim.CreateAttribute(SO.REST_OFFSET_ATTR, Sdf.ValueTypeNames.Float)
    attr.Set(float("-inf"))
    assert SO._rest_offset(prim) == 0.0
    attr.Set(0.055)
    assert SO._rest_offset(prim) == pytest.approx(0.055)


def test_the_collider_walk_enters_instances_and_sees_an_ancestor_s_time_samples():
    """Codex A2b-2 r1 P2-1: a collider inside an instanced prototype under a time-sampled ancestor."""
    stage = _stage()
    proto = UsdGeom.Xform.Define(stage, "/Prototypes/Shelf")
    collider = UsdGeom.Cube.Define(stage, "/Prototypes/Shelf/Board")
    UsdPhysics.CollisionAPI.Apply(collider.GetPrim())
    mover = UsdGeom.Xform.Define(stage, "/World/Mover")
    mover.AddTranslateOp().Set(Gf.Vec3d(0, 0, 0), time=0.0)
    mover.GetOrderedXformOps()[0].Set(Gf.Vec3d(0, 0, 1), time=10.0)
    inst = stage.DefinePrim("/World/Mover/Shelf1")
    inst.GetReferences().AddInternalReference(proto.GetPath())
    inst.SetInstanceable(True)
    rows = {r["path"]: r for r in SO.stage_colliders(stage)}
    assert "/World/Mover/Shelf1/Board" in rows, rows
    assert rows["/World/Mover/Shelf1/Board"]["time_sampled"] is True
    assert math.isfinite(rows["/World/Mover/Shelf1/Board"]["rest_offset_m"])
