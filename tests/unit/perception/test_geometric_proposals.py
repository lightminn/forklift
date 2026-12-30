# tests/unit/perception/test_geometric_proposals.py
"""The geometric fallback proposer (stage 3 plan, task 2) on the CPU rig."""
import numpy as np
import pytest

from forklift_core.perception import geometric_proposals as G
from forklift_core.perception.fork_fit import ForkSetup, LoadDeclaration
from forklift_core.perception.instance_fit import fit_scene, proposal_points, pixel_rays
from forklift_core.perception.instance_proposals import InstanceProposal
from forklift_core.perception.target_selection import select_target
from tools import instance_rig, scene_rig
from tools import recognition_scenes as rs
from tools import recognition_truth as rt

EPAL, T11 = rs.known_spec("epal6"), rs.known_spec("t11_06")
SPECS = {"epal6": EPAL, "t11_06": T11}
SITE = {s.name: LoadDeclaration(10.0, 0.0, s.overall_depth_m / 2, 0.0, "site_default") for s in (EPAL, T11)}


def _load(spec):
    return None if spec is None else SITE.get(spec.name)


def _render(items, distractors=()):
    placed = [rt.placed_boxes(rt.instance_boxes(s, ()), p) for s, p in items]
    out = instance_rig.render_instances(placed, distractors=distractors, back_wall=False)
    return out.scene, out.instance_ids


def _iou(a, b):
    return (a & b).sum() / max(1, (a | b).sum())


def test_one_pallet_gives_one_proposal_on_its_pixels():
    scene, ids = _render([(EPAL, rt.Placement(2.8, 0.0, 0.0, 0.0))])
    out = G.propose(scene)
    assert len(out.proposals) == 1 and out.proposals[0].source == "geometric"
    assert _iou(out.proposals[0].mask, ids == 0) >= 0.9


def test_two_pallets_front_and_back_are_two_proposals():
    scene, ids = _render([(EPAL, rt.Placement(2.4, 0.3, 0.0, 0.0)), (EPAL, rt.Placement(3.4, -0.3, 0.0, 0.0))])
    out = G.propose(scene)
    assert len(out.proposals) == 2
    assert max(_iou(p.mask, ids == 0) for p in out.proposals) >= 0.85
    assert max(_iou(p.mask, ids == 1) for p in out.proposals) >= 0.85


@pytest.mark.parametrize("items", [
    [(EPAL, rt.Placement(2.8, -0.31, 0.0, 0.0)), (EPAL, rt.Placement(2.8, 0.31, 0.0, 0.0))],  # touching side by side
    [(EPAL, rt.Placement(2.8, 0.0, 0.0, 0.0)), (EPAL, rt.Placement(2.8, 0.0, 0.0, EPAL.overall_height_m))],  # stack
])
def test_merged_pallets_stay_unconfirmed_and_are_never_selected(items):
    # Codex v1/v2: depth alone cannot split these; the safety contract is the identity
    scene, ids = _render(items)
    out = G.propose(scene)
    fitted = fit_scene(scene, out.proposals, specs=SPECS, setup=ForkSetup(0.3725), load_for=_load)
    assert all(c.identity == "unconfirmed" for c in fitted.candidates)
    assert all("geometric_unsplit" in out.warnings[p.proposal_id] for p in out.proposals)
    sel = select_target(fitted.candidates, {"present": True, "x_m": 3.0, "y_m": 0.0, "radius_m": 1.0},
                        unresolved=tuple(fitted.failures) + tuple(out.failures))
    assert sel.status != "selected"


def test_the_floor_alone_gives_nothing():
    scene, _ = _render([])
    assert G.propose(scene).proposals == []


def test_an_oversize_component_is_a_failure_not_a_proposal():
    wall = scene_rig.Box((3.0, 0.0, 0.3), (0.2, 3.0, 0.6), 0.0)
    scene, _ = _render([], distractors=[wall])
    out = G.propose(scene)
    assert out.proposals == [] and [f.reason for f in out.failures] == ["oversize"]


def test_nothing_is_fitted_to_a_thing_too_wide_nobody_asks_for(monkeypatch):
    """2026-12-30, an aisle: four fits to a wall of half the picture, thrown away after them, and a look took 10 s for 2.5."""
    wall = scene_rig.Box((3.4, 0.0, 0.3), (0.2, 3.0, 0.6), 0.0)
    scene, _ = _render([(EPAL, rt.Placement(2.4, 0.3, 0.0, 0.0))], distractors=[wall])
    fits, fit = [], G.fit_faces
    monkeypatch.setattr(G, "fit_faces", lambda pts, *a, **k: fits.append(k["any_one"]) or fit(pts, *a, **k))
    a, b = G.propose(scene), G.propose(scene, oversize=False)
    assert sorted(fits) == [False, False, True]  # the pallet twice, the wall once, and only till its first face
    assert [f.reason for f in a.failures] == ["oversize"] and b.failures == []
    assert len(a.proposals) == len(b.proposals) == 1 and np.array_equal(a.proposals[0].mask, b.proposals[0].mask)


def test_a_things_first_face_is_the_first_of_all_its_faces():
    rng, cam = np.random.default_rng(4), np.array([0.0, 0.0, 0.3])
    y, z = rng.uniform(-0.5, 0.5, 4000), rng.uniform(0.03, 0.4, 4000)
    box = np.vstack((np.column_stack((1.2 + rng.normal(0.0, 0.001, 4000), y, z)),
                     np.column_stack((1.2 + rng.uniform(0.0, 0.6, 4000), -0.5 + rng.normal(0.0, 0.001, 4000), z)))) + [0.0, 0.8, 0.0]
    every, one = (G.fit_faces(box, cam, G.FitParams(), np.random.default_rng(0), any_one=k) for k in (False, True))
    assert len(every) == 2 and len(one) == 1 and np.array_equal(one[0].index, every[0].index) and np.array_equal(one[0].centre_xy, every[0].centre_xy)


def test_dropout_holes_inside_the_mask_do_not_eat_the_fit_points():
    # Codex v1: 5 % invalid depth inside the face shrank the eroded points from 2,015 to 519
    scene, ids = _render([(T11, rt.Placement(2.4, 0.0, 0.0, 0.0))])
    rng = np.random.default_rng(3)
    depth = scene.depth_m.copy()
    holes = (ids == 0) & (rng.random(ids.shape) < 0.05)
    depth[holes] = np.nan
    from dataclasses import replace
    holed = replace(scene, depth_m=depth)
    out = G.propose(holed)
    rays = pixel_rays(holed)
    got, _ = proposal_points(holed, rays, out.proposals[0].mask, 3)
    want, _ = proposal_points(holed, rays, ids == 0, 3)
    assert len(got) >= 0.9 * len(want)


def test_the_proposals_are_capped_with_the_dropped_count():
    items = [(EPAL, rt.Placement(2.4, -0.9, 0.0, 0.0)), (EPAL, rt.Placement(2.4, 0.0, 0.0, 0.0)),
             (EPAL, rt.Placement(2.4, 0.9, 0.0, 0.0))]
    scene, _ = _render(items)
    assert len(G.propose(scene).proposals) == 3
    out = G.propose(scene, G.GeometricParams(max_proposals=2))
    assert len(out.proposals) == 2 and out.dropped == 1


def test_the_proposals_are_deterministic():
    scene, _ = _render([(EPAL, rt.Placement(2.4, 0.3, 0.0, 0.0)), (EPAL, rt.Placement(3.4, -0.3, 0.0, 0.0))])
    a, b = G.propose(scene), G.propose(scene)
    assert [p.proposal_id for p in a.proposals] == [p.proposal_id for p in b.proposals]
    assert all((p.mask == q.mask).all() for p, q in zip(a.proposals, b.proposals))


def _attach_one_label_at_a_time(comp, faces, labels, small, points, max_depth_m=1.3, margin_m=0.05):
    """The attach as it was before the read-speed plan (a)-2: the whole label image compared once per small label."""
    v, u = np.nonzero(comp)
    v0, v1, u0, u1 = v.min(), v.max(), u.min(), u.max()
    comp_xy = points[comp][:, :2]
    out = comp.copy()
    for lab in small:
        part = labels == lab
        pv, pu = np.nonzero(part)
        if pv.min() < v0 or pv.max() > v1 or pu.min() < u0 or pu.max() > u1:
            continue
        xy = points[part][:, :2]
        for f in faces:
            rel = xy - f.centre_xy
            behind = -(rel @ f.normal_xy)
            span = (comp_xy - f.centre_xy) @ f.left_xy
            lateral = rel @ f.left_xy
            if (np.all(behind >= -margin_m) and np.all(behind <= max_depth_m)
                    and np.all(lateral >= span.min() - margin_m) and np.all(lateral <= span.max() + margin_m)):
                out |= part
                break
    return out


def test_the_small_components_attach_exactly_as_one_label_at_a_time():
    """Read-speed plan (a)-2: the label pixel lists built once give the same points in the same order as
    ``points[labels == lab]``, and the attach the same mask, without touching the component."""
    from forklift_core.perception.instance_fit import FacePlane

    g = np.random.default_rng(11)
    attached = 0
    for trial in range(60):
        h, w = 40, 60
        labels = np.full((h, w), -1)
        comp = np.zeros((h, w), bool)
        comp[5:35, 8:52] = True
        labels[comp] = 99
        # the component on the face plane x = 1.2 m, spread across y; small blobs behind it, beside it or too deep
        points = np.dstack([np.full((h, w), 1.2) + g.normal(0, 0.003, (h, w)),
                            np.tile(np.linspace(-0.6, 0.6, w), (h, 1)), g.uniform(0.0, 0.3, (h, w))])
        for lab in range(12):
            v0, u0 = int(g.integers(0, h - 4)), int(g.integers(0, w - 4))
            blob = (slice(v0, v0 + int(g.integers(1, 4))), slice(u0, u0 + int(g.integers(1, 4))))
            labels[blob] = lab
            comp[blob] = False
            points[blob + (0,)] = 1.2 + float(g.choice([0.3, 0.9, 2.0, -0.2]))  # behind / deep / too deep / in front
            if lab % 4 == 3:
                points[blob + (1,)] = 2.0  # beside the component's extent
        if trial % 2:
            points = np.asfortranarray(points)
        small = sorted(int(v) for v in np.unique(labels) if 0 <= v < 99)
        faces = [FacePlane(np.array([1.2, 0.0]), np.array([-1.0, 0.0]), 0.01, np.arange(3))]
        if trial % 3 == 0:
            faces.insert(0, FacePlane(np.array([1.0, 0.3]), np.array([0.0, -1.0]), 0.01, np.arange(3)))
        px = G._label_pixels(labels, small)  # noqa: SLF001
        for lab in small:
            idx = px[lab][0]
            assert np.array_equal(points.reshape(-1, 3)[idx][:, :2], points[labels == lab][:, :2])
        before = comp.copy()
        want = _attach_one_label_at_a_time(comp, faces, labels, small, points, max_depth_m=1.3, margin_m=0.05)
        got = G._attach_interior(comp, faces, labels, small, points, max_depth_m=1.3, margin_m=0.05,  # noqa: SLF001
                                 small_px=px)
        assert np.array_equal(comp, before) and got.tobytes() == want.tobytes()
        attached += int(want.sum() > comp.sum())
        assert G._attach_interior(comp, faces, labels, small, points, max_depth_m=1.3,  # noqa: SLF001
                                  margin_m=0.05).tobytes() == want.tobytes()
    assert 10 <= attached < 60  # the attach both happens and is refused across the trials
