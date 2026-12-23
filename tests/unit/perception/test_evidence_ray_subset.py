"""Plan docs/plans/2026-12-08-read-frame-exact-speedups.md 2: the evidence read on the rays that can count only
(``BundledParams.evidence_ray_subset``) gives the same dict as on every ray, and the oversize outlines shared per frame
give the same cells as one labelling per oversize. CPU rig scenes only (the synthetic eval band is not read here)."""
import dataclasses
import math
import pickle

import numpy as np
import pytest

from forklift_core.perception import bundled_decision as bd
from forklift_core.perception import bundled_recognition as br
from forklift_core.perception import geometric_proposals as G
from forklift_core.perception.instance_fit import camera_xyz, pixel_rays
from test_bundled_evidence import _stand, _stand_boxes
from test_bundled_layered_front import CAM, NOISE_K, _scene, _spec
from tools import scene_rig as R

ON = dataclasses.replace(br.BundledParams(), evidence_ray_subset=True)


def _same(a, b):
    if isinstance(a, dict):
        return a.keys() == b.keys() and all(_same(a[k], b[k]) for k in a)
    if isinstance(a, (list, tuple)):
        return len(a) == len(b) and all(_same(x, y) for x, y in zip(a, b))
    if isinstance(a, float) and math.isnan(a):
        return isinstance(b, float) and math.isnan(b)
    return type(a) is type(b) and a == b


def _check(scene, stage, params=br.BundledParams(), *, b_through=True, min_cands=1):
    """Every candidate with a pose: the dict on every ray == the dict on the subset, and the subset is smaller."""
    off = dataclasses.replace(params, evidence_ray_subset=False)
    on = dataclasses.replace(params, evidence_ray_subset=True)
    spec = _spec()
    cands = br.bundled_candidates(scene, spec, stage=stage, b_openings_through=b_through, params=off)
    rays, cam = pixel_rays(scene), camera_xyz(scene)
    n = 0
    for c in cands:
        if c.evidence is None:
            continue
        a = br.bundled_evidence(scene.depth_m, rays, cam, c.fit, spec, off)
        b = br.bundled_evidence(scene.depth_m, rays, cam, c.fit, spec, on)
        assert _same(a, b), (c.proposal_id, a, b)
        assert _same(a, c.evidence)
        m = br.evidence_ray_mask(np.asarray(scene.depth_m, float), rays, cam, c.fit, spec, on)
        assert 0 < m.sum() < m.size
        n += 1
    assert n >= min_cands
    return cands


@pytest.mark.parametrize("stage, face_x, yaw_deg, y, face", [
    ("C", 0.5, 0.0, 0.0, "a"), ("C", 0.8, -10.0, 0.05, "b"), ("C", 1.0, 10.0, -0.05, "a"),
    ("B", 1.5, 10.0, 0.0, "a"), ("B", 2.0, 0.0, 0.0, "b"),
])
def test_the_pallet_reads_the_same_on_the_subset(stage, face_x, yaw_deg, y, face):
    _check(_scene(_spec(), face_x=face_x, y=y, yaw_deg=yaw_deg, face=face, seed=1), stage)


@pytest.mark.parametrize("plate", [0.03, 0.06, 0.12, 0.17])
@pytest.mark.parametrize("x", [0.8, 1.5])
def test_a_closed_opening_reads_the_same_blocked_counts(plate, x):
    cands = _check(_stand(setback=0.0125, plate=plate, x=x), "C" if x < 1.1 else "B")
    if x < 1.1:  # C after a verified B handoff: the plate is refused as blocked (Codex unstated-premises P2-5),
        # the thinnest by the dense rule alone, which C leaves to the blades' way (plan 2026-12-21 2.2)
        cands = _check(_stand(setback=0.0125, plate=plate, x=x), "C", params=br.BundledParams(blade_way=False))
        assert any("opening_blocked" in c.reasons for c in cands), [c.reasons for c in cands]


@pytest.mark.parametrize("depth_in, size, z", [(0.17, (0.02, 0.015), 0.030), (0.10, (0.055, 0.010), 0.040)])
def test_a_dense_block_refused_by_the_cluster_alone_reads_the_same(depth_in, size, z):
    # Codex implementation round 2 P2-4: C after a verified B, a small bar in the right blade's lane whose opening
    # share and lane shares stay under their limits -- only the 2 x 2 cm cluster closes the gate
    from tools.bundled_scenes import INTRINSICS_848
    x = 1.0
    boxes = _stand_boxes(setback=0.0125, x=x) + [R.Box((x + depth_in, -0.095, z), (0.01, *size))]
    scene = R.render(boxes, camera=CAM, noise_k=NOISE_K, noise_seed=2, min_range_m=0.28, intrinsics=INTRINSICS_848)
    p = br.BundledParams(blade_way=False)  # C's dense rule, the gate without the blades' way
    (c,) = [c for c in _check(scene, "C", params=p) if c.evidence is not None and abs(c.face_centre_xy[0] - x) < 0.03]
    ops = c.evidence["openings"]
    assert all(o["blocked"] <= p.opening_blocked_max for o in ops)
    assert all(b <= p.lane_blocked_max * u for o in ops for _, u, b, *_ in o["lane"])
    assert max(o["blocked_cluster"] for o in ops) >= p.lane_blocked_cluster
    assert "opening_blocked" in c.reasons and br.registration_blocked(c.evidence, p, stage="C")


def test_the_on_path_computes_expected_returns_on_fewer_rays(monkeypatch):
    # the switch really takes the subset inside bundled_evidence, not only in evidence_ray_mask
    scene = _scene(_spec(), face_x=0.8, seed=1)
    spec = _spec()
    (c,) = [c for c in br.bundled_candidates(scene, spec, stage="C", b_openings_through=True)
            if c.evidence is not None and abs(c.face_centre_xy[0] - 0.8) < 0.02]
    rays, cam = pixel_rays(scene), camera_xyz(scene)
    sizes, real = [], br.expected_returns

    def spy(origin, dirs, *a, **k):
        sizes.append(len(dirs))
        return real(origin, dirs, *a, **k)

    monkeypatch.setattr(br, "expected_returns", spy)
    br.bundled_evidence(scene.depth_m, rays, cam, c.fit, spec)
    full = list(sizes)
    sizes.clear()
    br.bundled_evidence(scene.depth_m, rays, cam, c.fit, spec, ON)
    assert full == [rays.size // 3] * 3 and len(sizes) == 3 and max(sizes) < rays.size // 3 // 4


@pytest.mark.parametrize("field, value", [
    ("deck_band_hi_m", -0.20),   # Codex round 3 P2-1: a deck band reaching above the deck
    ("deck_band_lo_m", -0.05),
    ("leg_band_lo_m", -0.03),
    ("exterior_out_m", 0.30),
    ("lane_half_m", 0.12),       # the lane wider than the opening
    ("opening_margin_m", -0.04),
    ("opening_margin_m", -0.20),  # the openings wider than the exterior strips
])
def test_loader_accepted_band_values_keep_the_families_exact(field, value):
    params = dataclasses.replace(br.BundledParams(), **{field: value})
    _check(_scene(_spec(), face_x=0.8, yaw_deg=8.0, seed=3), "C", params)
    _check(_scene(_spec(), face_x=1.5, seed=3), "B", params)


@pytest.mark.parametrize("quantile", [0.0, 5.0, 10.0, 37.5, 50.0, 100.0])
def test_the_bins_quantiles_are_numpys(quantile):
    rng = np.random.default_rng(3)
    for n in (1, 2, 3, 40, 5000):
        s, bins = rng.normal(1.0, 0.01, n).round(3), rng.integers(-40, 40, n)
        want = np.zeros(n, bool)
        for b in np.unique(bins):
            at = np.nonzero(bins == b)[0]
            want[at] = s[at] <= np.percentile(s[at], quantile) + 0.004
        assert np.array_equal(br._binned_envelope(s, bins, 0.004, quantile), want)  # noqa: SLF001
        assert np.array_equal(br._envelope(s, 0.004, quantile), s <= np.percentile(s, quantile) + 0.004)  # noqa: SLF001


def test_odd_sized_frames_read_the_same():
    scene = _scene(_spec(), face_x=0.8, seed=4)
    k = scene.intrinsics
    odd = dataclasses.replace(scene, depth_m=scene.depth_m[:-1, :-1],
                              rgb=None if scene.rgb is None else scene.rgb[:-1, :-1],
                              intrinsics=dataclasses.replace(k, width=k.width - 1, height=k.height - 1))
    _check(odd, "C")


def test_a_camera_inside_the_model_reads_the_same():
    # a pose that puts the camera between the model's boxes: the box test keeps every ray leaving it
    scene = _scene(_spec(), face_x=0.8, seed=5)
    spec = _spec()
    (c,) = [c for c in br.bundled_candidates(scene, spec, stage="C", b_openings_through=True)
            if c.evidence is not None and abs(c.face_centre_xy[0] - 0.8) < 0.02]
    cam = camera_xyz(scene)
    fit = dataclasses.replace(c.fit, face_centre_xy=(float(cam[0]) - 0.1, float(cam[1])),
                              floor=(0.0, 0.0, float(cam[2]) - 0.05))
    rays = pixel_rays(scene)
    a = br.bundled_evidence(scene.depth_m, rays, cam, fit, spec)
    b = br.bundled_evidence(scene.depth_m, rays, cam, fit, spec, ON)
    assert _same(a, b)


def test_nan_and_no_return_rays_read_the_same():
    scene = _scene(_spec(), face_x=0.8, seed=6)
    depth = scene.depth_m.copy()
    depth[::13, ::9] = np.nan
    depth[5::17, ::7] = 0.0
    _check(dataclasses.replace(scene, depth_m=depth), "C")


@pytest.mark.parametrize("stage, face_x", [("C", 0.8), ("B", 1.5)])
def test_read_frame_is_byte_identical_on_and_off(stage, face_x):
    spec = _spec()
    pallet = _scene(spec, face_x=face_x, seed=7)
    wide = _walls_scene(7, 3.0, 2.6)  # a wide stand behind: an oversize outline too
    depth = np.fmin(pallet.depth_m, wide.depth_m)
    scene = dataclasses.replace(pallet, depth_m=depth)
    a = bd.read_frame(scene, spec, stage=stage, b_openings_through=True)
    b = bd.read_frame(scene, spec, stage=stage, b_openings_through=True, params=ON)
    assert pickle.dumps(a) == pickle.dumps(b)
    assert a.oversize and a.entries


# --- the shared outlines -------------------------------------------------------------------------------------------

def _outline_old(scene, centre_xy) -> tuple:
    """bundled_decision._outline as of main 242d1f229 (one labelling per oversize, a full mask per label)."""
    gp = G.GeometricParams()
    depth = np.asarray(scene.depth_m, dtype=float)
    valid = np.isfinite(depth) & (depth > 0)
    cam = camera_xyz(scene)
    points = cam + np.where(valid, depth, 0.0)[..., None] * pixel_rays(scene)
    r = np.hypot(points[..., 0] - cam[0], points[..., 1] - cam[1])
    keep = valid & (r <= gp.range_max_m) & (points[..., 2] > gp.floor_a_m + gp.floor_b_per_m * r * r)
    labels = G._components(keep, depth, gp)  # noqa: SLF001
    want = np.asarray(centre_xy, float)
    for lab in np.unique(labels[labels >= 0]):
        xy = points[labels == lab][:, :2]
        if len(xy) >= gp.min_pixels and np.allclose(np.median(xy, axis=0), want, atol=1e-9):
            return tuple((float((i + 0.5) * bd.CELL_M), float((j + 0.5) * bd.CELL_M)) for i, j in bd._cells(xy))
    return ()


def _walls_scene(seed=0, width=2.6, x=1.5):
    """A stand wider than the proposer's 2 m (an oversize with an outline) and a box beside it."""
    legs = tuple(np.linspace(-width / 2 + 0.03, width / 2 - 0.03, 11))
    boxes = _stand_boxes(width=width, legs=legs, x=x) + [R.Box((x + 1.2, 0.9, 0.2), (0.4, 0.4, 0.4))]
    return R.render(boxes, camera=CAM, noise_k=NOISE_K, noise_seed=seed, min_range_m=0.28)


def test_shared_outlines_equal_one_labelling_per_oversize():
    spec = _spec()
    for seed, width, x in ((0, 2.6, 1.5), (1, 3.0, 2.0)):
        scene = _walls_scene(seed, width, x)
        found = G.propose(scene, bundled=spec, bundled_params=br.BundledParams())
        centres = [o.centre_xy for o in found.failures if o.reason == "oversize" and o.centre_xy is not None]
        assert centres
        # plus a centre no component has (empty) and a repeated one
        centres = centres + [(9.0, 9.0), centres[0]]
        got = bd._outlines(scene, centres)  # noqa: SLF001
        assert got == tuple(_outline_old(scene, c) for c in centres)
        assert got[-2] == () and got[0]


def test_read_frame_keeps_the_old_outlines():
    spec = _spec()
    scene = _walls_scene(1)
    r = bd.read_frame(scene, spec, stage="B", params=br.BundledParams(floor_refit=False))
    found = G.propose(scene, bundled=spec, bundled_params=br.BundledParams())
    want = tuple(_outline_old(scene, o.centre_xy) for o in found.failures
                 if o.reason == "oversize" and o.centre_xy is not None)
    assert tuple(o.cells for o in r.oversize) == want and want


def test_outlines_on_the_proposers_labels_equal_a_labelling_of_their_own(monkeypatch):
    """The proposer's whole-frame labels and points serve ``_outlines`` (no second labelling), the same cells; with
    other params than the outlines' own, they are never read."""
    spec = _spec()
    for seed, width, x in ((0, 2.6, 1.5), (1, 3.0, 2.0)):
        scene = _walls_scene(seed, width, x)
        found = G.propose(scene, bundled=spec, bundled_params=br.BundledParams())
        centres = [o.centre_xy for o in found.failures if o.reason == "oversize" and o.centre_xy is not None]
        centres = centres + [(9.0, 9.0), centres[0]]
        own = bd._outlines(scene, centres)  # noqa: SLF001
        assert found.labels is not None and found.params == G.GeometricParams()
        with monkeypatch.context() as m:
            m.setattr(G, "_components", lambda *a, **k: pytest.fail("labelled again"))
            assert bd._outlines(scene, centres, found=found) == own  # noqa: SLF001
        other = dataclasses.replace(found, labels=np.full_like(found.labels, -1),
                                    params=dataclasses.replace(G.GeometricParams(), min_pixels=7))
        assert bd._outlines(scene, centres, found=other) == own  # noqa: SLF001


def test_the_proposers_labels_leave_its_result_equal():
    """The labels ride outside the result's equality and repr."""
    spec = _spec()
    scene = _walls_scene(0)
    found = G.propose(scene, bundled=spec, bundled_params=br.BundledParams())
    bare = dataclasses.replace(found, labels=None, points=None, params=None)
    assert found == bare and repr(found) == repr(bare)
