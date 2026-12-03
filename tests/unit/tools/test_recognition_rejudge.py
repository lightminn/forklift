import json
import lzma
import os
from pathlib import Path

import numpy as np
import pytest

from tools import recognition_rejudge as R

ASSETS = R.REPO / "docs/validation/assets/2026-11-18-real-d435i-offline-recognition"
FAR = ASSETS / "real_offline.json.xz"
NEAR = R.REPO / "docs/validation/2026-11-07-e4-toy-pallet-diagnosis/e4_diagnose.json"


def test_far_headline_reproduces_the_2026_11_18_numbers():
    table = R.far_table(R.load(FAR))
    got = {(r["face"], r["distance_m"]): (r["matching"], r["frames"]) for r in table}
    # docs/validation/2026-11-18-real-d435i-offline-recognition.md conclusion 1 (geometric proposer, floor aligned)
    assert got[("42", 0.5)] == (0, 60)
    assert got[("42", 1.0)] == (0, 60)
    assert got[("42", 1.5)] == (39, 60)
    assert got[("42", 2.0)] == (17, 60)
    assert got[("30", 0.5)] == (0, 60)
    assert got[("30", 1.0)] == (9, 60)


def test_far_rows_keep_why_the_rest_failed():
    row = next(r for r in R.far_table(R.load(FAR)) if (r["face"], r["distance_m"]) == ("42", 1.0))
    assert row["outcome"] == {"no_proposal": 58, "fit_failure:no_face": 1, "candidate": 1}
    assert row["selected"] == 0


def test_another_arm_can_be_read_out():
    table = R.far_table(R.load(FAR), arm="geometric_wide/level")
    got = {(r["face"], r["distance_m"]): r["matching"] for r in table}
    assert got[("42", 1.5)] == 53


def test_near_headline_reproduces_valid_0_of_240():
    near = R.near_table(R.load(NEAR))
    assert near["total"] == {"valid": 0, "valid_right": 0, "frames": 240}
    assert sum(r["frames"] for r in near["rows"]) == 240


def test_walls_give_no_fitted_false_pallet():
    walls = R.wall_table(R.load(FAR))
    assert {(r["distance_m"], r["arm"]): r["fitted"] for r in walls} == {
        (1.0, "geometric/level"): 0, (1.0, "geometric/nominal"): 0, (2.0, "geometric/level"): 0,
        (2.0, "geometric/nominal"): 0, (3.0, "geometric/level"): 0, (3.0, "geometric/nominal"): 0}
    w1 = next(r for r in walls if (r["distance_m"], r["arm"]) == (1.0, "geometric/level"))
    assert w1["candidates"] == 60


def _capture(name, truth, cands):
    frames = [{"toy": "candidate", "toy_candidate": c, "decision": {"status": "reobserve", "reasons": [], "toy": False}}
              for c in cands]
    return {"capture": name, "kind": name.split("_")[0], "distance_m": 1.0, "width": 848, "truth": truth,
            "arms": {"geometric/level": {"reference": {"front_x": 1.0, "front_y": 0.0}, "frames": frames}}}


def test_a_capture_with_tape_truth_is_judged_against_the_truth_not_the_median_front():
    # the candidate agrees with the median front (consistent) but is 8 cm off the taped pose
    cand = {"mid_m": [1.02, 0.0, 0.03], "yaw_deg": 2.0, "consistent": True, "spacing_ok": True,
            "err": {"x_m": 0.02, "y_m": 0.0, "yaw_deg": 2.0, "spacing_m": 0.0}}
    data = {"meta": {}, "captures": [_capture("toy_1p00m_848", {"x_m": 1.10, "y_m": 0.0, "yaw_deg": 0.0}, [cand])]}
    row = R.far_table(data)[0]
    assert row["reference"] == "truth"
    assert row["matching"] == 0
    data["captures"][0]["truth"] = {"x_m": 1.03, "y_m": 0.01, "yaw_deg": 0.0}
    assert R.far_table(data)[0]["matching"] == 1


def test_median_front_reference_is_named_when_there_is_no_truth():
    cand = {"mid_m": [1.02, 0.0, 0.03], "yaw_deg": 2.0, "consistent": True, "spacing_ok": True,
            "err": {"x_m": 0.02, "y_m": 0.0, "yaw_deg": 2.0, "spacing_m": 0.0}}
    data = {"meta": {}, "captures": [_capture("toy_1p00m_848", None, [cand])]}
    assert R.far_table(data)[0]["reference"] == "median_front"


def _meta(notes, mount=None):
    setup = {"notes": notes, "distance_m": 1.0, "roi": [0, 0, 4, 4]}
    if mount is not None:
        setup["mount"] = mount
    return {"device": {"intrinsics": {"fx": 400.0, "fy": 400.0, "ppx": 3.5, "ppy": 2.5, "coeffs": [0, 0, 0, 0, 0]},
                       "depth_scale_m": 0.001}, "setup": setup}


def test_a_stated_mount_equals_the_level_stand_when_it_says_the_same():
    z16 = np.full((6, 8), 1500, np.uint16)
    level, why = R.scene_input(_meta("level camera, lens height 0.27 m"), z16)
    stated, why2 = R.scene_input(_meta("body mounted", {"xyz_m": [0.0, 0.0, 0.27], "rpy_rad": [0.0, 0.0, 0.0]}), z16)
    assert why is None and why2 is None
    assert np.allclose(level.base_from_optical.rotation, stated.base_from_optical.rotation)
    assert np.allclose(level.base_from_optical.translation_m, stated.base_from_optical.translation_m)
    assert np.array_equal(level.depth_m, stated.depth_m, equal_nan=True)


def test_a_pitched_down_mount_puts_the_optical_axis_into_the_floor():
    # optical axis (0, 0, 1) at 1.5 m with the camera pitched 0.10 rad down from x 0.619, z 0.27
    z16 = np.full((6, 8), 1500, np.uint16)
    scene, _ = R.scene_input(_meta("body mounted", {"xyz_m": [0.619, 0.0, 0.27], "rpy_rad": [0.0, 0.10, 0.0]}), z16)
    t = scene.base_from_optical
    p = np.asarray(t.rotation) @ np.array([0.0, 0.0, 1.5]) + np.asarray(t.translation_m)
    assert p[0] == pytest.approx(0.619 + 1.5 * np.cos(0.10))
    assert p[2] == pytest.approx(0.27 - 1.5 * np.sin(0.10))
    assert p[1] == pytest.approx(0.0)


def test_mount_with_bad_shape_is_refused():
    z16 = np.full((6, 8), 1500, np.uint16)
    with pytest.raises(ValueError, match="mount"):
        R.scene_input(_meta("body mounted", {"xyz_m": [0.0, 0.27], "rpy_rad": [0.0, 0.0, 0.0]}), z16)


# black-pallet depth dropout (plan 3.12, lead 2026-12-03): the zero-depth share on the pallet's front face
LEVEL = {"xyz_m": [0.0, 0.0, 0.2], "rpy_rad": [0.0, 0.0, 0.0]}  # lens 0.2 m up, looking along x


def _dropout_capture(root, name, truth, zero_cols=None, frames=2):
    from PIL import Image

    cap = root / name
    cap.mkdir(parents=True)
    rows = []
    for i in range(frames):
        z = np.full((480, 640), 1000, np.uint16)
        if zero_cols is not None:
            z[:, zero_cols[0]:zero_cols[1]] = 0
        Image.fromarray(z).save(cap / f"z16_{i:06d}.png")
        rows.append({"file": f"z16_{i:06d}.png"})
    setup = {"label": name, "distance_m": 1.0, "surface": "pallet_front", "mount": LEVEL}
    if truth is not None:
        setup["truth"] = truth
    meta = {"device": {"depth_scale_m": 0.001, "intrinsics": {"fx": 400.0, "fy": 400.0, "ppx": 320.0, "ppy": 240.0,
                                                               "coeffs": [0, 0, 0, 0, 0]},
                       "stream": {"width": 640, "height": 480}}, "setup": setup, "frames": rows}
    (cap / "capture.json").write_text(json.dumps(meta))


SPEC = {"deck_outline_m": {"value": [0.42, 0.30]}, "overall_height_m": {"value": 0.085},
        "deck_thickness_m": {"value": 0.02}}


def test_the_face_mask_is_the_taped_front_face_inset_by_a_centimetre():
    meta = {"device": {"intrinsics": {"fx": 400.0, "fy": 400.0, "ppx": 320.0, "ppy": 240.0},
                       "stream": {"width": 640, "height": 480}},
            "setup": {"mount": LEVEL, "truth": {"x_m": 1.0, "y_m": 0.0, "yaw_deg": 0.0}}}
    mask = R.face_mask(meta, width_m=0.42, z_lo_m=0.0, z_hi_m=0.085, inset_m=0.01)
    cols, rows = np.flatnonzero(mask.any(axis=0)), np.flatnonzero(mask.any(axis=1))
    # y in [-0.20, 0.20] -> u 240..400; z in [0.01, 0.075] -> v 290..316 (lens 0.2 m up, 1 m away)
    assert abs(cols[0] - 240) <= 1 and abs(cols[-1] - 400) <= 1
    assert abs(rows[0] - 290) <= 1 and abs(rows[-1] - 316) <= 1


def test_dropout_counts_the_zero_depth_share_on_the_face_per_capture(tmp_path):
    truth = {"x_m": 1.0, "y_m": 0.0, "yaw_deg": 0.0}
    _dropout_capture(tmp_path, "toy_1p00m_a_640", truth, zero_cols=(240, 320))  # the left half of the face lost
    _dropout_capture(tmp_path, "toy_1p00m_b_640", truth)
    _dropout_capture(tmp_path, "toy_1p50m_a_640", None)
    _dropout_capture(tmp_path, "wall_empty_1p00m_a_640", None)
    rows = {r["capture"]: r for r in R.dropout_table(tmp_path, SPEC)}
    lost = rows["toy_1p00m_a_640"]
    assert lost["face"] == "42" and lost["frames"] == 2 and lost["face_px"] > 3000
    assert abs(lost["face_zero"]["median"] - 0.5) < 0.03 and abs(lost["deck_zero"]["median"] - 0.5) < 0.05
    assert rows["toy_1p00m_b_640"]["face_zero"]["max"] == 0.0
    assert rows["toy_1p50m_a_640"]["skipped"] == "no_truth"  # the face cannot be placed without the tape pose
    assert "wall_empty_1p00m_a_640" not in rows  # negatives have no pallet face


def test_dropout_cli_prints_and_writes(tmp_path):
    _dropout_capture(tmp_path / "d", "toy30_1p00m_a_640", {"x_m": 1.0, "y_m": 0.0, "yaw_deg": 0.0})
    out = tmp_path / "dropout.json"
    assert R.main(["dropout", str(tmp_path / "d"), "--json", str(out)]) == 0
    row = json.loads(out.read_text())["rows"][0]
    assert row["face"] == "30" and row["face_zero"]["median"] == 0.0
    assert json.loads(out.read_text())["face_size_provenance"]["deck_outline_m"] == "estimate"  # nothing measured


def test_score_cli_writes_the_three_tables(tmp_path):
    out = tmp_path / "score.json"
    assert R.main(["score", str(FAR), "--near", str(NEAR), "--json", str(out)]) == 0
    got = json.loads(out.read_text())
    assert set(got) == {"far", "near", "walls", "arm"}
    assert got["arm"] == "geometric/level"


DATA = os.environ.get("FORKLIFT_D435I_NOISE_DIR")


@pytest.mark.skipif(not DATA, reason="FORKLIFT_D435I_NOISE_DIR (the 2026-10-16 D435i captures) not set")
def test_running_today_s_recognition_on_the_raw_captures_reproduces_1p5m_39_and_2m_17(tmp_path):
    out = tmp_path / "far.json.xz"
    names = ["toy_1p50m_640", "toy_1p50m_848", "toy_2p00m_640", "toy_2p00m_848"]
    assert R.main(["run", DATA, "--out", str(out), "--arm", "geometric/level", "--only", *names, "--jobs", "4"]) == 0
    got = {(r["face"], r["distance_m"]): r["matching"] for r in R.far_table(json.loads(lzma.open(out).read()))}
    assert got == {("42", 1.5): 39, ("42", 2.0): 17}


@pytest.mark.skipif(not DATA, reason="FORKLIFT_D435I_NOISE_DIR (the 2026-10-16 D435i captures) not set")
def test_running_today_s_near_detector_on_the_raw_captures_reproduces_valid_0(tmp_path):
    out = tmp_path / "near.json"
    names = ["toy_1p00m_640", "toy_1p00m_848", "toy_1p50m_640", "toy_1p50m_848", "toy_2p00m_640", "toy_2p00m_848",
             "toy30_1p00m_640", "toy30_1p00m_848"]
    assert R.main(["run-near", DATA, "--out", str(out), "--only", *names, "--jobs", "4"]) == 0
    assert R.near_table(json.loads(Path(out).read_text()))["total"] == {"valid": 0, "valid_right": 0, "frames": 240}
