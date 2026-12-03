"""The lift-height test scenes (docs/plans/2026-12-03-lift-height-surfaces.md 3.1, 4): conveyor_raised (Riibotics
scenario 2 with both conveyors' cells at 0.14 m) and aisle_rack_level (floor pick, a 0.14 m rack deck for the drop).
A support is an Isaac box the planner does not see; the job's surfaces name supports, and the height comes from the
support's top only. Scenes without supports keep their records exactly."""

import json
import math
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "sim/isaac"))
sys.path.insert(0, str(ROOT))

from scene_file import load_scene  # noqa: E402

from forklift_core.perception.pallet_geometry import load_pallet_geometry  # noqa: E402
from forklift_core.planning import Footprint, Pose2D  # noqa: E402
from forklift_core.planning.geometry import Bounds, collision_free_pose  # noqa: E402
from tools import riibotics_isaac_scenes as tool  # noqa: E402

PALLET = load_pallet_geometry(tool.PALLETS[tool.PALLET])


@pytest.fixture(scope="module")
def written(tmp_path_factory):
    out = tmp_path_factory.mktemp("surface_scenes")
    built = tool.surface_scenes()
    assert tuple(built) == ("conveyor_raised", "aisle_rack_level")
    records, scenes = {}, {}
    for name, scene in built.items():
        records[name] = tool.scene_record(name, scene)
        path = out / f"{name}.json"
        path.write_text(json.dumps(records[name], indent=1) + "\n")
        scenes[name] = load_scene(path)
    return records, scenes


def _axis(site):
    return math.cos(site.yaw_rad), math.sin(site.yaw_rad)


def _entry_face(site, depth):
    """The entry face's centre: the forks travel along the site's heading, so the face is half a depth behind."""
    c, s = _axis(site)
    return site.x_m - depth / 2 * c, site.y_m - depth / 2 * s


def _along(rect, point, heading):
    c, s = math.cos(heading), math.sin(heading)
    return (point[0] - rect.x_m) * c + (point[1] - rect.y_m) * s


def _inside(rect, x, y) -> bool:
    c, s = math.cos(rect.yaw_rad), math.sin(rect.yaw_rad)
    u, v = (x - rect.x_m) * c + (y - rect.y_m) * s, -(x - rect.x_m) * s + (y - rect.y_m) * c
    return abs(u) <= rect.length_m / 2 + 1e-9 and abs(v) <= rect.width_m / 2 + 1e-9


def test_scenes_without_supports_keep_their_records():
    for name, built in tool.scenes().items():
        record = tool.scene_record(name, built)
        assert "supports" not in record and "surfaces" not in record, name
        assert all(v["kind"] != "support" for v in record["visuals"])


def test_the_surfaces_name_supports_and_take_their_heights_from_them(written):
    records, scenes = written
    assert scenes["conveyor_raised"].surface_heights() == (pytest.approx(0.14), pytest.approx(0.14))
    assert scenes["aisle_rack_level"].surface_heights() == (0.0, pytest.approx(0.14))
    assert records["conveyor_raised"]["surfaces"] == {"pick_support": "conveyor_a", "drop_support": "conveyor_b"}
    assert records["aisle_rack_level"]["surfaces"] == {"drop_support": "rack_deck"}
    for record in records.values():
        assert all(v["kind"] != "support" for v in record["visuals"])  # supports are their own list


@pytest.mark.parametrize("name, which", [("conveyor_raised", "pick"), ("conveyor_raised", "drop"),
                                         ("aisle_rack_level", "drop")])
def test_a_support_starts_0_10_m_inside_the_entry_face_and_carries_the_pallet(written, name, which):
    records, scenes = written
    scene = scenes[name]
    support = scene.support_for(which)
    nominal = scene.pickup_nominal if which == "pick" else scene.scenario.destination
    site = scene.scenario.pickup if which == "pick" else scene.scenario.destination
    r = support.rectangle
    assert math.cos(r.yaw_rad - nominal.yaw_rad) == pytest.approx(1.0)  # along the pallet's axis
    face = _entry_face(nominal, PALLET.overall_depth_m)
    # the support's near edge is SETBACK past the nominal entry face, along the forks' travel
    near_edge = -r.length_m / 2
    assert near_edge - _along(r, face, r.yaw_rad) == pytest.approx(tool.SUPPORT_SETBACK_M, abs=1e-9)
    assert _inside(r, site.x_m, site.y_m)  # the pallet's centre (its weight) is over the support
    assert support.top_m == pytest.approx(tool.SUPPORT_TOP_M)
    assert support.colour != (0.5, 0.5, 0.5)


def test_the_rack_deck_stays_between_the_uprights(written):
    records, scenes = written
    deck = scenes["aisle_rack_level"].support_for("drop").rectangle
    uprights = [v.rectangle for v in scenes["aisle_rack_level"].visuals
                if v.kind == "wall" and v.rectangle.length_m == pytest.approx(tool.UPRIGHT_M)
                and v.rectangle.width_m == pytest.approx(tool.UPRIGHT_M)]
    assert uprights
    for u in uprights:
        corners = [(u.x_m + sx * u.length_m / 2, u.y_m + sy * u.width_m / 2) for sx in (-1, 1) for sy in (-1, 1)]
        assert not any(_inside(deck, x, y) for x, y in corners)


@pytest.mark.parametrize("change, why", [
    (lambda r: r["surfaces"].update(drop_support="nowhere"), "names no support"),
    (lambda r: r["supports"].append(dict(r["supports"][0])), "unique"),
    (lambda r: r["supports"][0].update(top_m=-0.01), "top_m"),
    (lambda r: r["supports"][0].update(top_m=float("nan")), "top_m"),
    (lambda r: r["surfaces"].update(lift_support="conveyor_a"), "surfaces"),
])
def test_a_scene_with_a_bad_support_is_refused(tmp_path, written, change, why):
    records, _ = written
    record = json.loads(json.dumps(records["conveyor_raised"]))
    change(record)
    path = tmp_path / "bad.json"
    path.write_text(json.dumps(record))
    with pytest.raises(ValueError, match=why):
        load_scene(path)


def test_the_main_writes_the_surface_scenes_only_when_asked(tmp_path, monkeypatch):
    monkeypatch.setattr(sys, "argv", ["riibotics_isaac_scenes.py", "--output", str(tmp_path / "a"),
                                      "--only", "conveyor"])
    tool.main()
    assert [p.name for p in (tmp_path / "a").glob("*.json")] == ["conveyor.json"]
    monkeypatch.setattr(sys, "argv", ["riibotics_isaac_scenes.py", "--output", str(tmp_path / "b"), "--surfaces",
                                      "--only", "conveyor_raised,aisle_rack_level"])
    tool.main()
    assert sorted(p.name for p in (tmp_path / "b").glob("*.json")) == ["aisle_rack_level.json", "conveyor_raised.json"]


# the measured chassis (plan 4.1): carriage front 0.944 m and fork tip 1.29 m ahead of the rear axle, rear 0.17 m,
# body half-width 0.315 m
BODY = Footprint(0.944, 0.17, 0.315)
FORKS_DOWN = Footprint(tool.TRUCK_FRONT_M, 0.17, 0.315)
OPEN = Bounds(-1e3, 1e3, -1e3, 1e3)


@pytest.mark.parametrize("name", ["conveyor_raised", "aisle_rack_level"])
def test_the_planned_truck_never_meets_a_support(tmp_path, written, name):
    """The planner does not see the supports, and does not need to: every planned pose keeps the body off them, and
    where the forks are down (observation, approach, return, a floor insertion) the fork tips too."""
    records, scenes = written
    path = tmp_path / f"{name}.json"
    path.write_text(json.dumps(records[name]))
    observe, plan = tool.plan_scene(path, tmp_path)
    assert observe is not None and plan is not None and plan.success, plan and plan.status
    supports = [s_.rectangle for s_ in scenes[name].supports]
    pick_m, _ = scenes[name].surface_heights()
    legs = [("observe", observe)] + [(n, getattr(plan, n)) for n in tool.STAGES if getattr(plan, n, None) is not None]
    assert {n for n, _ in legs} >= {"observe", "approach", "insert", "withdraw", "return_home"}
    for leg_name, leg in legs:
        forks_down = leg_name in ("observe", "approach", "return_home") or (leg_name == "insert" and pick_m == 0.0)
        for pose in leg.poses:
            p = Pose2D(float(pose[0]), float(pose[1]), float(pose[2]))
            assert collision_free_pose(p, supports, BODY, OPEN), (leg_name, pose)
            if forks_down:
                assert collision_free_pose(p, supports, FORKS_DOWN, OPEN), (leg_name, pose)
