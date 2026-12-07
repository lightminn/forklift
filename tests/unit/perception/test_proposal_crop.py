"""#46 4: the proposer's optional crop. None (the default) is the proposer as before, byte for byte. With a crop, a
component wholly outside the box (above the height cap or beyond the range) is skipped; one reaching into the box is
read whole, exactly as without the crop (Codex crop round 1 P1: cutting it lost C's blocked-pocket evidence)."""
import pickle

from forklift_core.perception import bundled_decision as bd
from forklift_core.perception import bundled_pallet as bp
from forklift_core.perception import geometric_proposals as G
from tools import scene_rig as R

from test_bundled_layered_front import CAM, NOISE_K, _scene, _spec

CROP = G.ProposalCrop(range_max_m=3.5, z_max_m=0.235, z_max_per_m=0.0524)


def _render(boxes, seed=0):
    return R.render(boxes, camera=CAM, noise_k=NOISE_K, noise_seed=seed, min_range_m=0.28)


def _pallet(spec, face_x, y=0.0):
    return R.place([R.Box(b.centre_m, b.size_m) for b in bp.bundled_boxes(spec)],
                   x_m=face_x + spec.deck_depth_m / 2, y_m=y, yaw_rad=0.0)


def _same(scene, spec, stage, crop=CROP):
    plain = bd.read_frame(scene, spec, stage=stage)
    return plain, pickle.dumps(plain) == pickle.dumps(bd.read_frame(scene, spec, stage=stage, crop=crop))


def test_an_empty_crop_is_the_proposer_as_before():
    spec = _spec()
    for scene in (_scene(spec, face_x=1.75, seed=1), _scene(spec, face_x=0.80, seed=2)):
        assert pickle.dumps(G.propose(scene, bundled=spec)) == pickle.dumps(
            G.propose(scene, bundled=spec, crop=G.ProposalCrop()))
        for stage in ("B", "C"):
            assert _same(scene, spec, stage, G.ProposalCrop())[1]


def test_the_pallet_inside_the_box_reads_the_same():
    spec = _spec()
    for x, stage in ((1.75, "B"), (0.80, "C")):
        for seed in range(2):
            plain, same = _same(_scene(spec, face_x=x, seed=seed), spec, stage)
            assert plain.entries and same


def test_an_object_reaching_above_the_cap_is_read_whole_as_before():
    # 45 cm wide and 1 m tall in front of the B range: its part under the cap is not read on its own
    spec = _spec()
    plain, same = _same(_render([R.Box((2.0, 0.0, 0.5), (0.2, 0.455, 1.0))]), spec, "B")
    assert (plain.entries or plain.oversize or plain.counts) and same


def test_a_blocked_pocket_keeps_its_evidence():
    # a pole standing in the left pocket and rising past the cap (the Codex round 1 P1 case)
    spec = _spec()
    pole = [R.Box((0.80 + 0.10, 0.10, 0.40), (0.04, 0.04, 0.80))]
    for seed in range(2):
        plain, same = _same(_render(_pallet(spec, 0.80) + pole, seed), spec, "C")
        assert plain.entries and same


def test_an_object_wholly_above_the_cap_is_skipped():
    spec = _spec()
    scene = _render([R.Box((2.0, 0.0, 0.80), (0.2, 0.455, 0.40))])  # 0.60-1.00 m, nothing under the cap
    assert G.propose(scene, bundled=spec).proposals
    out = G.propose(scene, bundled=spec, crop=CROP)
    assert out.proposals == [] and out.failures == []


def test_the_range_crop_skips_what_lies_wholly_beyond_it():
    spec = _spec()
    scene = _scene(spec, face_x=1.75, seed=0)
    assert G.propose(scene, bundled=spec).proposals
    assert G.propose(scene, bundled=spec, crop=G.ProposalCrop(range_max_m=1.5)).proposals == []
