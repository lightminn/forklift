"""#46 4: the proposer's optional crop. None (the default) is the proposer as before, byte for byte; with a crop the
proposals come only from points under the height cap and inside the range, a component cut by the cap is an
``oversize`` object (something taller than a pallet stands there), and the floor fit keeps every point."""
import pickle

from forklift_core.perception import bundled_decision as bd
from forklift_core.perception import geometric_proposals as G
from tools import scene_rig as R

from test_bundled_layered_front import CAM, NOISE_K, _scene, _spec

CROP = G.ProposalCrop(range_max_m=3.5, z_max_m=0.235, z_max_per_m=0.0524)


def _render(boxes, seed=0):
    return R.render(boxes, camera=CAM, noise_k=NOISE_K, noise_seed=seed, min_range_m=0.28)


def test_an_empty_crop_is_the_proposer_as_before():
    spec = _spec()
    for scene in (_scene(spec, face_x=1.75, seed=1), _scene(spec, face_x=0.80, seed=2)):
        assert pickle.dumps(G.propose(scene, bundled=spec)) == pickle.dumps(
            G.propose(scene, bundled=spec, crop=G.ProposalCrop()))
        for stage in ("B", "C"):
            assert pickle.dumps(bd.read_frame(scene, spec, stage=stage)) == pickle.dumps(
                bd.read_frame(scene, spec, stage=stage, crop=G.ProposalCrop()))


def test_the_pallet_under_the_cap_reads_the_same():
    spec = _spec()
    for x, stage in ((1.75, "B"), (0.80, "C")):
        for seed in range(2):
            scene = _scene(spec, face_x=x, seed=seed)
            plain, cropped = bd.read_frame(scene, spec, stage=stage), bd.read_frame(scene, spec, stage=stage, crop=CROP)
            assert plain.entries and plain.entries == cropped.entries


def test_a_tall_object_is_oversize_not_its_cut_lower_part():
    # 45 cm wide and 1 m tall: cut at the cap its lower part would be a pallet-sized front
    spec = _spec()
    scene = _render([R.Box((2.0, 0.0, 0.5), (0.2, 0.455, 1.0))])
    out = G.propose(scene, bundled=spec, crop=CROP)
    assert out.proposals == [] and [f.reason for f in out.failures] == ["oversize"]
    read = bd.read_frame(scene, spec, stage="B", crop=CROP)
    assert read.entries == () and len(read.oversize) == 1
    assert read.oversize[0].cells  # its outline labelled with the same crop


def test_the_range_crop_drops_what_lies_beyond_it():
    spec = _spec()
    scene = _scene(spec, face_x=1.75, seed=0)
    assert G.propose(scene, bundled=spec).proposals
    assert G.propose(scene, bundled=spec, crop=G.ProposalCrop(range_max_m=1.5)).proposals == []


def test_the_floor_fit_keeps_every_point(monkeypatch):
    spec = _spec()
    scene = _scene(spec, face_x=1.75, seed=0)
    seen = []
    real = G._bundled_face

    def spy(pts, scene_pts, *a, **k):
        seen.append(len(scene_pts))
        return real(pts, scene_pts, *a, **k)

    monkeypatch.setattr(G, "_bundled_face", spy)
    monkeypatch.setattr(G, "fit_faces", lambda *a, **k: [])  # every component goes to the layered fallback
    G.propose(scene, bundled=spec)
    plain = list(seen)
    seen.clear()
    G.propose(scene, bundled=spec, crop=CROP)
    assert plain and seen and set(seen) == set(plain)  # every valid point, cropped or not


def test_a_floor_lift_leaves_the_pallet_proposed():
    spec = _spec()
    scene = _scene(spec, face_x=1.75, seed=0)
    out = G.propose(scene, bundled=spec, crop=G.ProposalCrop(z_min_m=0.03))
    assert len(out.proposals) == 1
