import contextlib
import io
import json
import lzma
import math
import os
import shutil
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


def _capture(name, truth, cands, source=None):
    frames = [{"toy": "candidate", "toy_candidate": c, "decision": {"status": "reobserve", "reasons": [], "toy": False}}
              for c in cands]
    arm = {"reference": {"front_x": 1.0, "front_y": 0.0}, "frames": frames}
    if source:
        arm["reference_source"] = source
    return {"capture": name, "kind": name.split("_")[0], "distance_m": 1.0, "width": int(name.rsplit("_", 1)[1]),
            "truth": truth, "arms": {"geometric/level": arm}}


def _cand(err_x, yaw, err_yaw=None):
    return {"mid_m": [1.0 + err_x, 0.0, 0.03], "yaw_deg": yaw, "consistent": True, "spacing_ok": True,
            "err": {"x_m": err_x, "y_m": 0.0, "yaw_deg": abs(yaw) if err_yaw is None else err_yaw, "spacing_m": 0.0}}


def test_a_capture_with_tape_truth_is_judged_against_the_truth_in_the_arms_own_frame():
    # a truth run's reference is the taped pose carried into the arm's (levelled) frame, so ``err`` is against the
    # truth there; the yaw is judged against the taped yaw, not 0
    truth = {"x_m": 1.10, "y_m": 0.0, "yaw_deg": 10.0}
    off = _capture("toy_1p00m_848", truth, [_cand(0.08, 10.0)], source="truth")
    row = R.far_table({"captures": [off]})[0]
    assert row["reference"] == "truth" and row["matching"] == 0  # 8 cm off the truth
    turned = _capture("toy_1p00m_848", truth, [_cand(0.01, 0.0)], source="truth")
    assert R.far_table({"captures": [turned]})[0]["matching"] == 1  # yaw 0 vs taped 10: within 15
    truth20 = {**truth, "yaw_deg": 20.0}
    assert R.far_table({"captures": [_capture("toy_1p00m_848", truth20, [_cand(0.01, 0.0)], "truth")]})[0][
        "matching"] == 0


def test_a_truth_capture_without_a_truth_run_is_not_scored_as_truth():
    cap = _capture("toy_1p00m_848", {"x_m": 1.0, "y_m": 0.0, "yaw_deg": 0.0}, [_cand(0.01, 0.0)])  # run before
    assert R.far_table({"captures": [cap]})[0]["reference"] == "truth_not_applied"


def test_resolutions_stay_apart_when_asked():
    caps = [_capture("toy_1p00m_a_848", None, [_cand(0.01, 0.0)]), _capture("toy_1p00m_a_1280", None, [_cand(0.01, 0.0)])]
    assert len(R.far_table({"captures": caps})) == 1  # the 2026-11-18 definition: both together
    rows = R.far_table({"captures": caps}, split_resolution=True)
    assert sorted(r["group"] for r in rows) == ["toy_1p00m_a_1280", "toy_1p00m_a_848"]


def test_truth_is_carried_into_a_levelled_frame():
    from forklift_core.geometry import RigidTransform

    meta = {"setup": {"mount": LEVEL, "truth": {"x_m": 1.0, "y_m": 0.05, "yaw_deg": 0.0}}}
    rot = R._rotation_rpy(0.0, 0.0, 0.0) @ R.OPTICAL_TO_BODY

    class Scene:
        def __init__(self, r, t):
            self.base_from_optical = RigidTransform("camera_optical_frame", "base_link", r, np.array(t))

    same = Scene(rot, [0.0, 0.0, 0.2])
    assert R.truth_in_frame(meta, same) == pytest.approx((1.0, 0.05))
    tilt = R._rotation_rpy(0.0, 0.01, 0.0)  # a levelling rotation and a 4 mm drop
    lev = Scene(tilt @ rot, tilt @ np.array([0.0, 0.0, 0.2]) - np.array([0.0, 0.0, 0.004]))
    want = tilt @ np.array([1.0, 0.05, R.FACE_MID_Z_M])
    assert R.truth_in_frame(meta, lev) == pytest.approx((want[0], want[1]))


def test_near_valid_is_judged_against_the_taped_yaw():
    rec = {"step": "valid_right", "spacing_m": 0.19, "centre_m": [1.0, 0.0]}
    c = {"spacing_tol_m": 0.03, "face_m": 0.06, "yaw_deg": 15.0}
    assert R.rejudge_near(dict(rec), yaw_deg=0.0, truth_yaw_deg=20.0, spacing=0.19, front=(1.0, 0.0),
                          limits=c)["step"] == "valid_wrong"
    got = R.rejudge_near({**rec, "step": "valid_wrong"}, yaw_deg=10.0, truth_yaw_deg=12.0, spacing=0.19,
                         front=(1.0, 0.0), limits=c)
    assert got["step"] == "valid_right" and got["reference"] == "truth" and got["yaw_deg"] == 10.0


def test_a_capture_without_roi_gets_one_from_its_taped_face(tmp_path):
    _dropout_capture(tmp_path / "d", "toy_1p00m_a_640", {"x_m": 1.0, "y_m": 0.0, "yaw_deg": 0.0})
    _dropout_capture(tmp_path / "d", "toy_1p50m_a_640", None)
    _dropout_capture(tmp_path / "d", "wall_empty_1p00m_a_640", None)
    staged, skipped = R.stage_captures(tmp_path / "d", tmp_path / "s", SPEC)
    meta = json.loads((tmp_path / "s" / "toy_1p00m_a_640" / "capture.json").read_text())
    x0, y0, x1, y1 = meta["setup"]["roi"]
    # the face +- 3 cm: y in [-0.24, 0.24] -> u 224..416; z in [-0.03, 0.115] -> v 274..332
    assert abs(x0 - 224) <= 2 and abs(x1 - 417) <= 2 and abs(y0 - 274) <= 2 and abs(y1 - 333) <= 2
    assert meta["setup"]["roi_source"] == "truth_projection"
    assert (tmp_path / "s" / "toy_1p00m_a_640" / "z16_000000.png").exists()
    neg = json.loads((tmp_path / "s" / "wall_empty_1p00m_a_640" / "capture.json").read_text())
    assert neg["setup"]["roi"] == [0, 0, 1, 1] and neg["setup"]["roi_source"] == "negative_none"
    assert skipped == {"toy_1p50m_a_640": "no_roi_no_truth"}
    assert sorted(staged) == ["toy_1p00m_a_640", "wall_empty_1p00m_a_640"]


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
class _Plane:
    def __init__(self, point, normal):
        self.point, self.normal = np.array(point, float), np.array(normal, float) / np.linalg.norm(normal)


def _ahead_scene():
    from forklift_core.geometry import RigidTransform

    class Scene:
        base_from_optical = RigidTransform("camera_optical_frame", "base_link", R.OPTICAL_TO_BODY,
                                           np.array([0.619, 0.0, 0.2]))

    return Scene()


def test_the_taped_face_plane_is_found_with_the_camera_ahead_of_base_link():
    # camera 0.619 m ahead of base_link, face taped at x 1.619: E4's own test (camera-to-plane distance 1.0 against
    # the front's base x 1.619) misses it; the truth test measures the taped point against the plane (Codex r2 P2-2)
    meta = {"setup": {"mount": {"xyz_m": [0.619, 0.0, 0.2], "rpy_rad": [0.0, 0.0, 0.0]},
                      "truth": {"x_m": 1.619, "y_m": 0.0, "yaw_deg": 0.0}}}
    point, yaw = R.truth_face_in_frame(meta, _ahead_scene())
    assert point == pytest.approx([1.619, 0.0, R.FACE_MID_Z_M]) and yaw == pytest.approx(0.0)
    limits = {"face_m": 0.06, "yaw_deg": 15.0}
    assert R.truth_at_face(_Plane([1.62, 0.1, 0.03], [-1.0, 0.0, 0.0]), point, yaw, limits)
    assert not R.truth_at_face(_Plane([1.70, 0.0, 0.03], [-1.0, 0.0, 0.0]), point, yaw, limits)  # 8 cm behind
    turned = _Plane([1.62, 0.0, 0.03], [-np.cos(np.radians(20)), -np.sin(np.radians(20)), 0.0])
    assert not R.truth_at_face(turned, point, yaw, limits)
    meta["setup"]["truth"]["yaw_deg"] = 20.0
    point, yaw = R.truth_face_in_frame(meta, _ahead_scene())
    assert R.truth_at_face(turned, point, yaw, limits)


def _fake_e4():
    import types

    det = types.SimpleNamespace(detect_pockets_expected=lambda *a, **k: None)
    return types.SimpleNamespace(front_of=None, classify=None, det=det, at_face=None,
                                 floor_fit=lambda pts: (0.0, 0.0, 0.0, 0.0, len(pts)), levelled=lambda sc, fit: "orig")


def test_a_capture_without_floor_points_is_left_out_with_its_reason(monkeypatch, tmp_path):
    import sys
    import types

    e4 = _fake_e4()
    R._install_truth(e4)
    with pytest.raises(R.FloorFitError):
        e4.floor_fit(np.zeros((0, 3)))
    floor = np.c_[np.linspace(0.5, 2.5, 100), np.zeros(100), np.zeros(100)]
    assert e4.floor_fit(floor)[4] == 100
    # enough in the band but 49 support points left after E4's outlier rounds (Codex P8a r3 P3)
    thin = _fake_e4()
    thin.floor_fit = lambda pts: (0.0, 0.0, 0.0, 0.0, 49)
    R._install_truth(thin)
    with pytest.raises(R.FloorFitError, match="49 support points"):
        thin.floor_fit(floor)

    def boom(task):
        raise R.FloorFitError("floor_fit: 0 floor-band points (< 50)")

    monkeypatch.setitem(sys.modules, "fake_script", types.SimpleNamespace(run_capture=boom))
    (tmp_path / "toy_1p00m_a_848").mkdir()
    (tmp_path / "toy_1p00m_a_848" / "capture.json").write_text(json.dumps({"setup": {}}))
    got = R._task(("fake_script", str(tmp_path), "toy_1p00m_a_848"))
    assert got == {"capture": "toy_1p00m_a_848", "skipped": "floor_fit: 0 floor-band points (< 50)"}


def test_an_exactly_level_floor_is_not_a_division_by_zero():
    import dataclasses

    e4 = _fake_e4()
    R._install_truth(e4)
    scene = dataclasses.make_dataclass("S", [("base_from_optical", object)])(_ahead_scene().base_from_optical)
    out = e4.levelled(scene, (0.0, 0.0, 0.003))
    assert np.allclose(out.base_from_optical.rotation, R.OPTICAL_TO_BODY)
    assert out.base_from_optical.translation_m == pytest.approx([0.619, 0.0, 0.197])
    assert e4.levelled(scene, (0.01, 0.0, 0.0)) == "orig"  # anything else goes to E4's own


def test_near_rows_keep_their_reference_and_resolution():
    rows = [{"set": "e4", "mount": "nominal", "crop": "full", "prior": "provisional", "inlier": "derived", "frames": 30,
             "steps": {"valid_right": 2, "no_face_plane": 28}}]
    data = {"captures": [
        {"capture": "toy_1p00m_a_848", "kind": "toy", "distance_m": 1.0, "width": 848, "rows": rows,
         "truth": {"x_m": 1.0}, "reference_source": "truth"},
        {"capture": "toy_1p00m_a_1280", "kind": "toy", "distance_m": 1.0, "width": 1280, "rows": rows,
         "truth": {"x_m": 1.0}}]}
    near = R.near_table(data)
    assert [r["reference"] for r in near["rows"]] == ["truth", "truth_not_applied"]
    assert near["by_width"] == {"848": {"valid": 2, "valid_right": 2, "frames": 30},
                                "1280": {"valid": 2, "valid_right": 2, "frames": 30}}


def test_negatives_stay_apart_by_resolution_when_asked():
    walls = [{"capture": f"wall_empty_1p00m_a_{w}", "kind": "wall", "distance_m": 1.0,
              "arms": {"geometric/level": {"frames": [{"wall_candidates": [{"geometry": "unfit"}]}]}}}
             for w in (848, 1280)]
    assert len(R.wall_table({"captures": walls})) == 1
    assert len(R.wall_table({"captures": walls}, split_resolution=True)) == 2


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
SPEC_LEGS = {**SPEC, "face_42": {"leg_spacing_m": {"value": 0.19}, "leg_width_bottom_m": {"value": 0.04},
                                 "leg_width_top_m": {"value": 0.045}, "leg_width_mid_m": {"value": None}},
             "face_30": {"leg_spacing_m": {"value": 0.12}, "leg_width_bottom_m": {"value": 0.03},
                         "leg_width_top_m": {"value": 0.035}, "leg_width_mid_m": {"value": None}}}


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
    rows = {r["capture"]: r for r in R.dropout_table(tmp_path, SPEC_LEGS)}
    lost = rows["toy_1p00m_a_640"]
    assert lost["face"] == "42" and lost["frames"] == 2 and lost["face_px"] > 3000
    assert abs(lost["face_zero"]["median"] - 0.5) < 0.03 and abs(lost["deck_zero"]["median"] - 0.5) < 0.05
    # legs at y 0 and +-0.19 (4.0 cm, inset 1 cm -> 2 cm): the left half lost holds the +0.19 leg and half the centre
    assert lost["legs_px"] > 0 and 0.4 < lost["legs_zero"]["median"] < 0.6  # 13 of 27 leg columns
    assert lost["legs_setback"] == "approximate"  # no setback measured: the legs drawn on the deck's face plane
    assert lost["legs_held"] is True  # the legs' figure is not read until their setbacks are measured
    assert rows["toy_1p00m_b_640"]["face_zero"]["max"] == 0.0
    assert rows["toy_1p50m_a_640"]["skipped"] == "no_truth"  # the face cannot be placed without the tape pose
    assert "wall_empty_1p00m_a_640" not in rows  # negatives have no pallet face


def test_measured_leg_setbacks_push_each_leg_back():
    meta = {"device": {"intrinsics": {"fx": 400.0, "fy": 400.0, "ppx": 320.0, "ppy": 240.0},
                       "stream": {"width": 640, "height": 480}},
            "setup": {"mount": LEVEL, "truth": {"x_m": 0.6, "y_m": 0.0, "yaw_deg": 0.0}}}
    flat, how = R._legs_mask(meta, SPEC_LEGS, "42", 0.085, 0.02)
    back = {**SPEC_LEGS, "face_42": {**SPEC_LEGS["face_42"], "leg_setback_m": {"value": [0.015, 0.012, 0.010]}}}
    pushed, how2 = R._legs_mask(meta, back, "42", 0.085, 0.02)
    assert (how, how2) == ("approximate", "measured")
    assert np.count_nonzero(pushed) < np.count_nonzero(flat)  # farther away: smaller in the image
    both = {**SPEC_LEGS, "face_42": {**SPEC_LEGS["face_42"],
                                     "leg_setback_m": {"value": [0.015, 0.012, 0.010, 0.030, 0.030, 0.030]}}}
    six, how6 = R._legs_mask(meta, both, "42", 0.085, 0.02)  # six: face A's three (as with three alone)
    assert how6 == "measured" and np.array_equal(six, pushed)
    # one reading taken for all six by symmetry: drawn the same, but not read as every leg measured
    der = {**SPEC_LEGS, "face_42": {**SPEC_LEGS["face_42"], "leg_setback_m": {
        "value": [0.015, 0.012, 0.010, 0.030, 0.030, 0.030], "provenance": "derived"}}}
    dmask, dhow = R._legs_mask(meta, der, "42", 0.085, 0.02)  # noqa: SLF001
    assert dhow == "derived" and np.array_equal(dmask, pushed)
    one = {**SPEC_LEGS, "face_30": {**SPEC_LEGS["face_30"], "leg_setback_m": {"value": [0.01]}}}
    assert R._legs_mask(meta, one, "30", 0.085, 0.02)[1] == "partial"


def test_a_face_off_the_image_is_not_judged(tmp_path):
    _dropout_capture(tmp_path, "toy_1p00m_latp10_640", {"x_m": 1.0, "y_m": 0.9, "yaw_deg": 0.0})  # far left
    row = R.dropout_table(tmp_path, SPEC_LEGS)[0]
    assert row["skipped"] == "off_screen"


def test_the_dropout_command_runs_as_a_script(tmp_path):
    import subprocess
    import sys

    _dropout_capture(tmp_path / "d", "toy30_1p00m_a_640", {"x_m": 1.0, "y_m": 0.0, "yaw_deg": 0.0})
    env = {k: v for k, v in os.environ.items() if k != "PYTHONPATH"}
    done = subprocess.run([sys.executable, str(R.REPO / "tools/recognition_rejudge.py"), "dropout", str(tmp_path / "d")],
                          cwd=tmp_path, env=env, capture_output=True, text=True, timeout=60)
    assert done.returncode == 0, done.stderr
    assert "toy30_1p00m_a_640" in done.stdout


def test_dropout_cli_prints_and_writes(tmp_path):
    import yaml

    _dropout_capture(tmp_path / "d", "toy30_1p00m_a_640", {"x_m": 1.0, "y_m": 0.0, "yaw_deg": 0.0})
    out = tmp_path / "dropout.json"
    # the measurement file as of the 2026-10-16 tape (later readings blanked): the estimate path stays tested

    def blank(node):
        if isinstance(node, dict) and set(node) == {"value", "source"}:
            return node if node["source"] == "measured 2026-10-16 tape" else {"value": None, "source": None}
        return {k: blank(v) for k, v in node.items()} if isinstance(node, dict) else node

    base = tmp_path / "m.yaml"
    base.write_text(yaml.safe_dump(blank(yaml.safe_load((R.REPO / "config/real/bundled_pallet_measurements.yaml")
                                                        .read_text()))))
    assert R.main(["dropout", str(tmp_path / "d"), "--json", str(out), "--measurements", str(base)]) == 0
    row = json.loads(out.read_text())["rows"][0]
    assert row["face"] == "30" and row["face_zero"]["median"] == 0.0
    assert json.loads(out.read_text())["face_size_provenance"]["deck_outline_m"] == "estimate"  # nothing measured


def test_score_cli_writes_the_three_tables(tmp_path):
    out = tmp_path / "score.json"
    assert R.main(["score", str(FAR), "--near", str(NEAR), "--json", str(out)]) == 0
    got = json.loads(out.read_text())
    assert set(got) == {"far", "near", "walls", "arm", "skipped"}
    assert got["arm"] == "geometric/level"


def test_score_keeps_the_captures_left_out(tmp_path, capsys):
    # a left-out capture shrinks a denominator: the report and the console say so (Codex P8a r3 P2-2)
    data = R.load(FAR)
    data.setdefault("meta", {})["skipped"] = {"wall_empty_1p00m_a_640": "floor_fit: 12 floor-band points (< 50)"}
    far = tmp_path / "far.json"
    far.write_text(json.dumps(data))
    near = R.load(NEAR)
    near["skipped"] = {"toy_1p50m_a_848": "no_roi_no_truth"}
    near_path = tmp_path / "near.json"
    near_path.write_text(json.dumps(near))
    out = tmp_path / "score.json"
    assert R.main(["score", str(far), "--near", str(near_path), "--json", str(out)]) == 0
    got = json.loads(out.read_text())["skipped"]
    assert got == {"far": {"wall_empty_1p00m_a_640": "floor_fit: 12 floor-band points (< 50)"},
                   "near": {"toy_1p50m_a_848": "no_roi_no_truth"}}
    printed = capsys.readouterr().out
    assert "skipped (far) wall_empty_1p00m_a_640: floor_fit" in printed
    assert "skipped (near) toy_1p50m_a_848: no_roi_no_truth" in printed
    assert any("fitted" in ln and " frames " in ln for ln in printed.splitlines())  # the negatives' frame counts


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


# --- operate / score-operate (P8b design 5-6) -------------------------------------------------------------------------
def _pair_capture(root, name, *, n, pair, truth, rng=None):
    from PIL import Image

    cap = root / name
    cap.mkdir(parents=True)
    rows = []
    for i in range(n):
        Image.fromarray(np.full((48, 64), 1000, np.uint16)).save(cap / f"z16_{i:06d}.png")
        rows.append({"file": f"z16_{i:06d}.png", "number": 100 + i})
    setup = {"label": name.rsplit("_", 1)[0], "distance_m": 1.5, "surface": "pallet_front", "mount": LEVEL,
             "pair": pair}
    if rng is not None:
        setup["recognition_range"] = rng
    if truth is not None:
        setup["truth"] = truth
    meta = {"device": {"depth_scale_m": 0.001, "intrinsics": {"fx": 40.0, "fy": 40.0, "ppx": 32.0, "ppy": 24.0,
                                                               "coeffs": [0, 0, 0, 0, 0]},
                       "stream": {"width": int(name.rsplit("_", 1)[1]), "height": 48}}, "setup": setup,
            "frames": rows}
    (cap / "capture.json").write_text(json.dumps(meta))


RANGE15 = {"centre": "lens_forward", "distance_m": 1.5, "half_width_m": 0.15, "half_yaw_deg": 15.0}


def _fake_reads(monkeypatch, faces):
    """scene_input -> the capture label; read_frame -> one confirmed read at ``faces[label]`` (x, y, yaw) per frame."""
    from forklift_core.perception import bundled_decision as bd

    def scene(meta, z16):
        assert "truth" not in meta["setup"] and "roi" not in meta["setup"]  # without_truth ran first
        return meta["setup"]["label"], None

    monkeypatch.setattr(R, "scene_input", scene)

    def read(scene, spec, *, stage, params=None, b_openings_through=None):
        f = faces.get(scene)
        if f is None:
            return bd.FrameRead(())
        return bd.FrameRead((bd.Entry(f[0], f[1], f[2], "confirmed_shape", (), True, f[0]),))

    monkeypatch.setattr(bd, "read_frame", read)


def _pair_set(root, *, b_truth, c_truth, rel=(0.70, 0.0, 0.0)):
    _pair_capture(root, "toy_1p50m_front_B_640", n=10, pair={"id": "f", "role": "B"}, truth=b_truth, rng=RANGE15)
    _pair_capture(root, "toy_0p80m_front_C_640", n=15, truth=c_truth,
                  pair={"id": "f", "role": "C", "b_label": "toy_1p50m_front_B",
                        "t_b_from_c": dict(zip(("x_m", "y_m", "yaw_deg"), rel, strict=True))})


def test_operate_reads_no_truth_and_plays_b_then_c_through_the_taped_relative_pose(tmp_path, monkeypatch):
    # B sees the front at 1.50 m, C (truck 0.70 m nearer) at 0.80 m: the same face in the B frame
    _fake_reads(monkeypatch, {"toy_1p50m_front_B": (1.50, 0.0, 0.0), "toy_0p80m_front_C": (0.802, 0.004, 0.0)})
    _pair_set(tmp_path / "a", b_truth={"x_m": 1.50, "y_m": 0.0, "yaw_deg": 0.0},
              c_truth={"x_m": 0.80, "y_m": 0.0, "yaw_deg": 0.0})
    res = R.operate(tmp_path / "a", tmp_path / "out_a")
    p = res["pairs"][0]
    assert p["b"]["status"] == "candidate" and p["c"][0]["status"] == "c_result"
    assert p["c"][0]["face_c"] == pytest.approx([0.802, 0.004, 0.0], abs=1e-6)
    assert p["c"][0]["face_b"] == pytest.approx([1.502, 0.004, 0.0], abs=1e-6)
    # the range sits on the pallet centre: the lens-forward front plus half the deck depth
    import yaml

    from tools.bundled_spec import DEFAULT_MEASUREMENTS, build

    depth = build(yaml.safe_load(DEFAULT_MEASUREMENTS.read_text())).deck_depth_m
    assert p["range"][0] == pytest.approx(1.5 + depth / 2)
    # the same captures with absurd truths: byte-identical operate output (the score alone changes)
    _pair_set(tmp_path / "b", b_truth={"x_m": 9.0, "y_m": 9.0, "yaw_deg": 90.0},
              c_truth={"x_m": -3.0, "y_m": 2.0, "yaw_deg": 45.0})
    res_b = R.operate(tmp_path / "b", tmp_path / "out_b")
    strip = {"data", "captures_sha256"}
    assert {k: v for k, v in res.items() if k not in strip} == {k: v for k, v in res_b.items() if k not in strip}
    cells = tmp_path / "cells.yaml"
    cells.write_text(json.dumps({"recognition_range": {"centre": "lens_forward", "half_width_m": 0.15,
                                                       "half_yaw_deg": 15.0, "b_distances_m": [1.5]},
                                 "cells": [{"label": "toy_1p50m_front_B", "distance_m": 1.5, "surface": "pallet_front",
                                            "pair_id": "f", "role": "B"},
                                           {"label": "toy_0p80m_front_C", "distance_m": 0.8, "surface": "pallet_front",
                                            "pair_id": "f", "role": "C"}]}))
    good = R.score_operate(tmp_path / "a", res, cells_file=cells, width=640, height=48, frames=10)
    row = good["pairs"][0]
    assert row["b_covering"] == [0] and row["c"][0]["error"] == pytest.approx(
        {"lateral_m": 0.004, "along_m": 0.002, "yaw_deg": 0.0}, abs=1e-6)
    assert good["criteria"]["c_every_pair"] and good["criteria"]["c_within"] and good["criteria"]["complete"]
    assert good["recognition_c_candidate"]["lateral_m"] == pytest.approx(0.009)
    bad = R.score_operate(tmp_path / "b", res_b, cells_file=cells, width=640, height=48, frames=10)
    assert bad["pairs"][0]["b_covering"] == [] and not bad["criteria"]["b_every_pair"]
    assert bad["recognition_c_candidate"] is None
    # the shipped 13-cell list: one pair scored is not the row (Codex operate round 1 P2-2)
    part = R.score_operate(tmp_path / "a", res)
    assert not part["criteria"]["complete"] and not part["criteria"]["c_every_pair"] and part["missing"]
    assert good["recognition_c_candidate"]["n_cells"] == 1
    # the captures must be design 7 recordings: the profile height and the raw frame count (round 3 P2)
    for kw in ({"height": 480, "frames": 10}, {"height": 48, "frames": 30}):
        short = R.score_operate(tmp_path / "a", res, cells_file=cells, width=640, **kw)
        assert not short["criteria"]["complete"] and short["recognition_c_candidate"] is None
        assert any("toy_1p50m_front_B_640:" in m for m in short["missing"])
    # the effective config and shape are on the record (round 3 P3)
    assert all(len(res[k]) == 64 for k in ("config_file_sha256", "measurements_file_sha256", "spec_values_sha256"))
    # a listed depth file lost in the copy: incomplete (round 4 P3)
    (tmp_path / "a" / "toy_0p80m_front_C_640" / "z16_000014.png").unlink()
    gone = R.score_operate(tmp_path / "a", res, cells_file=cells, width=640, height=48, frames=10)
    assert not gone["criteria"]["complete"] and any("depth files missing" in m for m in gone["missing"])
    shutil.copy(tmp_path / "a" / "toy_0p80m_front_C_640" / "z16_000013.png",
                tmp_path / "a" / "toy_0p80m_front_C_640" / "z16_000014.png")  # the same constant frame back
    # the profile is part of the cell: the same pair at another width is not scored (Codex operate round 2 P2-1)
    other = R.score_operate(tmp_path / "a", res, cells_file=cells, width=848)
    assert other["pairs"] == [] and not other["criteria"]["complete"]
    # an error past the limits: no candidate block (round 2 P3-1)
    far_c = json.loads(json.dumps(res))
    far_c["pairs"][0]["c"][0]["face_c"][0] += 0.03
    got = R.score_operate(tmp_path / "a", far_c, cells_file=cells, width=640, height=48, frames=10)
    assert got["criteria"]["c_every_pair"] and not got["criteria"]["c_within"]
    assert got["recognition_c_candidate"] is None
    # a changed capture record after operate: the score refuses (round 2 P3-2)
    stale = json.loads(json.dumps(res))
    stale["captures_sha256"] = "0" * 64
    with pytest.raises(ValueError, match="not the ones"):
        R.score_operate(tmp_path / "a", stale, cells_file=cells, width=640, height=48, frames=10)
    # the members' blocked shares ride the operate branch and the score row, the record only (design 6.5)
    assert isinstance(res["pairs"][0]["c"][0]["blockage"], list)
    rich = json.loads(json.dumps(res))
    rich["pairs"][0]["c"][0]["blockage"] = [{"frame": 2, "blocked": False, "openings": []}]
    got = R.score_operate(tmp_path / "a", rich, cells_file=cells, width=640, height=48, frames=10)
    assert got["pairs"][0]["c"][0]["blockage"] == [{"frame": 2, "blocked": False, "openings": []}]
    # a C the live path refuses (blocked, outside the range, a vote warning) does not pass the score
    for patch in ({"blockage": [{"frame": k, "blocked": k < 8, "openings": []} for k in range(15)]}, {"range_check": "outside_recognition_range"}, {"flags": ["c_low_votes"]}):
        worse = json.loads(json.dumps(res))
        worse["pairs"][0]["c"][0].update(patch)
        got = R.score_operate(tmp_path / "a", worse, cells_file=cells, width=640, height=48, frames=10)
        assert not got["criteria"]["c_every_pair"] and got["recognition_c_candidate"] is None
    # a face read the wrong way round is 180 deg off, not 0
    assert R._err_in_truth_frame((0.8, 0.0, math.pi), {"x_m": 0.8, "y_m": 0.0, "yaw_deg": 0.0})["yaw_deg"] == 180.0  # noqa: SLF001


def test_operate_without_the_relative_pose_skips_c_and_a_single_counts_registrable_reads(tmp_path, monkeypatch):
    _fake_reads(monkeypatch, {"toy_1p50m_front_B": (1.50, 0.0, 0.0), "wall_shelf_1p00m": (1.0, 0.0, 0.0)})
    root = tmp_path / "d"
    _pair_capture(root, "toy_1p50m_front_B_640", n=10, pair={"id": "f", "role": "B"}, truth=None, rng=RANGE15)
    _pair_capture(root, "toy_0p80m_front_C_640", n=15, truth=None,
                  pair={"id": "f", "role": "C", "b_label": "toy_1p50m_front_B", "t_b_from_c": None})
    _pair_capture(root, "wall_shelf_1p00m_640", n=3, pair=None, truth=None)
    # a single keeps every recorded frame, gaps and all (round 2 P2-2)
    meta = json.loads((root / "wall_shelf_1p00m_640" / "capture.json").read_text())
    meta["frames"][2]["number"] += 5
    (root / "wall_shelf_1p00m_640" / "capture.json").write_text(json.dumps(meta))
    res = R.operate(root, tmp_path / "o")
    assert res["pairs"][0]["c_skipped"] == "no_relative_pose"
    assert res["singles"] == [{"capture": "wall_shelf_1p00m_640", "frames": 3, "registrable_per_frame": [1, 1, 1],
                               "frames_with_registrable": 3}]
    assert not R.score_operate(root, res)["criteria"]["negatives_zero"]


def test_the_c_capture_s_blocked_shares_are_kept_whatever_b_decided(tmp_path, monkeypatch):
    """Design 6.5 (the hardware day's 640/848 comparison sheet): every C frame's reads and their blocked shares on the
    C capture alone -- no B evidence, its own base_link -- even when B found nothing or no relative pose was taped.
    The record only: B's and C's decisions are what they were."""
    from forklift_core.perception import bundled_decision as bd

    def scene(meta, z16):
        return meta["setup"]["label"], None

    monkeypatch.setattr(R, "scene_input", scene)
    seen = []
    ops = (((120, 0.25, 9, ((4, 1),)),), ((80, None, 0, ()),))  # opening 1 blocked a quarter, opening 2 none seen

    def read(scene, spec, *, stage, params=None, b_openings_through=None):
        seen.append((scene, stage, b_openings_through))
        if scene != "toy_0p80m_cmp_C":
            return bd.FrameRead(())  # B sees nothing
        return bd.FrameRead((bd.Entry(0.80, 0.01, 0.02, "confirmed_shape", (), False, 0.80, blocked=True,
                                      blockage=ops[0] + ops[1]),
                             bd.Entry(0.9, 0.0, 0.0, "x", ("fit_failed",), False, 0.9, evidence_only=True)))

    monkeypatch.setattr(bd, "read_frame", read)
    root = tmp_path / "cmp"
    _pair_capture(root, "toy_1p75m_cmp_B_848", n=10, pair={"id": "cmp", "role": "B"}, truth=None,
                  rng={**RANGE15, "distance_m": 1.75})
    _pair_capture(root, "toy_0p80m_cmp_C_848", n=15, truth=None,
                  pair={"id": "cmp", "role": "C", "b_label": "toy_1p75m_cmp_B", "t_b_from_c": None})
    p = R.operate(root, tmp_path / "o")["pairs"][0]
    assert p["b"]["status"] == "none" and p["c"] == [] and "c_skipped" not in p
    alone = p["c_alone"]
    assert [f["frame"] for f in alone["frames"]] == list(range(15))
    assert alone["frames_with_read"] == 15 and alone["blocked_reads"] == 15
    read0 = alone["frames"][0]["reads"]
    assert read0 == [{"face": [0.8, 0.01, 0.02], "shape_ok": True, "blocked": True,
                      "openings": [{"observed": 120, "share": 0.25, "cluster": 9, "lanes": [[4, 1]]},
                                   {"observed": 80, "share": None, "cluster": 0, "lanes": []}]}]  # evidence-only out
    assert ("toy_0p80m_cmp_C", "C", None) in seen  # C read on its own: no B openings handed over
    # with B found and no relative pose the record is still there
    _pair_capture(root, "toy_1p75m_cmp_B_640", n=10, pair={"id": "cmp", "role": "B"}, truth=None,
                  rng={**RANGE15, "distance_m": 1.75})
    _pair_capture(root, "toy_0p80m_cmp_C_640", n=15, truth=None,
                  pair={"id": "cmp", "role": "C", "b_label": "toy_1p75m_cmp_B", "t_b_from_c": None})
    rows = {q["c_capture"]: q for q in R.operate(root, tmp_path / "o2")["pairs"]}
    assert rows["toy_0p80m_cmp_C_640"]["c_alone"]["frames_with_read"] == 15
    # the CLI line says it
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
        assert R.main(["operate", str(root), "--out", str(tmp_path / "o3")]) == 0
    assert "C alone 15/15 frames read, 15 blocked" in out.getvalue()
    # a C capture too short for the record leaves why; B's result stands and operate goes on
    _pair_capture(root, "toy_1p75m_cmp_B_424", n=10, pair={"id": "cmp", "role": "B"}, truth=None,
                  rng={**RANGE15, "distance_m": 1.75})
    _pair_capture(root, "toy_0p80m_cmp_C_424", n=9, truth=None,
                  pair={"id": "cmp", "role": "C", "b_label": "toy_1p75m_cmp_B", "t_b_from_c": None})
    rows = {q["c_capture"]: q for q in R.operate(root, tmp_path / "o4")["pairs"]}
    short = rows["toy_0p80m_cmp_C_424"]
    assert short["b"]["status"] == "none" and "15 consecutive" in short["c_alone"]["error"]


def test_the_eval_band_is_read_once(tmp_path, monkeypatch):
    _fake_reads(monkeypatch, {})
    _pair_set(tmp_path / "e", b_truth=None, c_truth=None)
    R.operate(tmp_path / "e", tmp_path / "o", eval_read=True)
    for again in (True, False):  # the marked folder is never written again, --eval or not
        with pytest.raises(SystemExit, match="once"):
            R.operate(tmp_path / "e", tmp_path / "o", eval_read=again)


def test_the_window_is_the_first_run_of_consecutive_frame_numbers():
    rows = [{"file": f"z{i}", "number": n} for i, n in enumerate([1, 2, 4, 5, 6, 6, 7, 8, 9])]
    assert [r["number"] for r in R.consecutive_window(rows, 3)] == [4, 5, 6]
    assert [r["number"] for r in R.consecutive_window(rows, 4)] == [6, 7, 8, 9]
    assert R.consecutive_window(rows, 5) == []
