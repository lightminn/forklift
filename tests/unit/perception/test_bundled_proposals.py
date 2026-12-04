"""Design 3.1: the geometric proposer keeps the bundled pallet's component near only with ``bundled=``."""
import numpy as np
import pytest

from forklift_core.perception import geometric_proposals as G
from forklift_core.perception.pallet_geometry import load_pallet_geometry
from test_bundled_layered_front import CAM, NOISE_K, _scene, _spec
from tools import scene_rig as R


@pytest.mark.parametrize("face_x", [0.5, 0.8, 1.0])
def test_near_bundled_pallet_needs_the_bundled_argument(face_x):
    spec = _spec()
    found_plain, found_bundled = 0, 0
    for seed in range(3):
        scene = _scene(spec, face_x=face_x, seed=seed)
        found_plain += len(G.propose(scene).proposals)
        got = G.propose(scene, bundled=spec)
        assert len(got.proposals) == 1
        assert got.warnings[got.proposals[0].proposal_id] == [G.WARNING, G.BUNDLED_WARNING]
        found_bundled += 1
    assert found_plain <= 1  # the plain path loses it here (as the 2026-10-16 captures did within 1 m)
    assert found_bundled == 3


def _same(a, b):
    assert [p.proposal_id for p in a.proposals] == [p.proposal_id for p in b.proposals]
    for p, q in zip(a.proposals, b.proposals):
        assert np.array_equal(p.mask, q.mask) and p.score == q.score and p.source == q.source
    assert [(f.reason, f.centre_xy, f.extent_m) for f in a.failures] == [
        (f.reason, f.centre_xy, f.extent_m) for f in b.failures]
    assert a.warnings == b.warnings and a.dropped == b.dropped


@pytest.mark.parametrize("x", [1.0, 2.0])
def test_known_shapes_unchanged_with_the_bundled_argument(x):
    epal = R.place(R.pallet(load_pallet_geometry("config/pallet_geometry_epal6.yaml")), x_m=x + 0.6)
    scene = R.render(epal, camera=CAM, noise_k=NOISE_K, noise_seed=1, min_range_m=0.28)
    _same(G.propose(scene), G.propose(scene, bundled=_spec()))


def test_far_bundled_pallet_unchanged_with_the_bundled_argument():
    # at 1.5 m the plain path already finds a face: the bundled argument changes nothing there
    scene = _scene(_spec(), face_x=1.5, seed=2)
    _same(G.propose(scene), G.propose(scene, bundled=_spec()))
