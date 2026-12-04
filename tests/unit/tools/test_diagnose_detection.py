"""G3 detection-diagnosis tool (plan docs/plans/2026-10-01-g3-detection-diagnosis.md)."""

import dataclasses
import hashlib
import json
import subprocess
import types
from pathlib import Path

import numpy as np
import pytest

from forklift_core.perception.pallet_geometry import load_pallet_geometry
from forklift_core.perception.pallet_prior import load_pallet_prior
from forklift_core.perception.pocket_detector import DetectorParams, detect_pockets
from tools import diagnose_detection as diag
from tools import scene_rig

ROOT = Path(__file__).resolve().parents[3]


def _runner_in_git_history() -> bool:
    """The mount gate looks the run's runner hash up in git history; a tree shipped without it (ws1's test copy holds
    the tracked files only) cannot pass the gate, so the tests of a passing or a specifically failing gate need it."""
    try:
        log = subprocess.run(["git", "-C", str(ROOT), "log", "-1", "--format=%H", "--", "sim/isaac/run_transport.py"],
                             capture_output=True, text=True)
    except OSError:  # no git at all, as the tool itself allows
        return False
    return log.returncode == 0 and bool(log.stdout.strip())


needs_git_history = pytest.mark.skipif(not _runner_in_git_history(),
                                       reason="no git history here: the mount gate fails closed whatever the run")
GEOMETRY = load_pallet_geometry(ROOT / "config/pallet_geometry_epal6.yaml")
PRIOR = load_pallet_prior(ROOT / "config/pallet_prior_epal6.yaml")
PARAMS = DetectorParams.derived_for(PRIOR)
URDF = ROOT / "sim/models/epal6_pallet/pallet.urdf"
PARTS = diag.pallet_parts(URDF)
LEVEL = ([0.0, 0.0, 0.0], [1.0, 0.0, 0.0, 0.0])  # base_link at the world origin


def truth(x, y=0.0, yaw=0.0):
    return diag.PalletTruth(x, y, 0.0, yaw, GEOMETRY.overall_depth_m, PARTS)


def scene(x, y=0.0, yaw=0.0, extra=()):
    boxes = [
        *scene_rig.place(scene_rig.pallet(GEOMETRY), x_m=x, y_m=y, yaw_rad=yaw),
        *extra,
    ]
    rendered = scene_rig.render(boxes, quantize=False)
    k = dataclasses.replace(rendered.intrinsics, cx=319.5, cy=239.5)
    return scene_rig.render(boxes, quantize=False, intrinsics=k)


def front_cover(x, gap_m, thickness_m=0.002):
    """A thin box over the whole approach face; its front surface gap_m ahead of it."""
    face = x - GEOMETRY.overall_depth_m / 2
    centre = face - gap_m + thickness_m / 2
    return scene_rig.Box((centre, 0.0, 0.08), (thickness_m, 1.0, 0.16))


def test_detection_ignores_the_truth():
    s = scene(3.0)
    plain = diag.diagnose(s, PRIOR, PARAMS)["detection"]
    for t in (truth(3.0), truth(3.4, 0.3, 0.2)):
        assert diag.diagnose(s, PRIOR, PARAMS, t, LEVEL)["detection"] == plain


@pytest.mark.parametrize(
    "x, y, yaw", [(2.5, 0.0, 0.0), (3.2, 0.2, 0.1), (4.0, -0.3, -0.15)]
)
def test_replicas_match_the_detector(x, y, yaw):
    out = diag.diagnose(scene(x, y, yaw), PRIOR, PARAMS, truth(x, y, yaw), LEVEL)
    assert out["extraction"]["replica_matches"]
    assert out["selection"]["replica_matches"]
    assert out["unmodified"]


def test_a_visible_pallet_agrees_with_the_truth_chain():
    # 2.5 m is detected by the current detector in this rig; 3.0 m is not
    # (lower-deck evidence), which the next test classifies.
    out = diag.diagnose(scene(2.5), PRIOR, PARAMS, truth(2.5), LEVEL)
    assert out["visibility"]["agreement"] == pytest.approx(1.0)
    assert out["family"]["family"] == "OK"
    assert any(p.get("front") for p in out["planes"])


def test_a_visible_but_undetected_pallet_names_its_stage():
    out = diag.diagnose(scene(3.0), PRIOR, PARAMS, truth(3.0), LEVEL)
    assert out["detection"]["observation"]["status"] == "no_pallet"
    assert out["family"]["family"] in {"C", "D"}
    assert any(p.get("front") for p in out["planes"])


def test_a_cover_three_centimetres_ahead_is_occlusion():
    """Codex's counterexample: depth agreement alone counted this as visible."""
    out = diag.diagnose(
        scene(3.0, extra=[front_cover(3.0, 0.03)]), PRIOR, PARAMS, truth(3.0), LEVEL
    )
    assert out["visibility"]["front_face_visible"] < PARAMS.min_plane_points
    assert out["family"] == {"family": "A", "why": "occluded"}


def test_a_cover_within_a_centimetre_cannot_be_told_apart():
    """The method's stated limit: a surface within 1 cm reads as the pallet."""
    out = diag.diagnose(
        scene(3.0, extra=[front_cover(3.0, 0.005)]), PRIOR, PARAMS, truth(3.0), LEVEL
    )
    assert out["visibility"]["front_face_visible"] >= PARAMS.min_plane_points


def test_a_pallet_out_of_view_is_outside_view():
    out = diag.diagnose(scene(3.0, y=8.0), PRIOR, PARAMS, truth(3.0, y=8.0), LEVEL)
    assert out["family"]["family"] == "A"
    assert out["visibility"]["pallet_pixels_in_view"] == 0


def test_lower_points_are_traced_to_parts():
    out = diag.diagnose(scene(2.5), PRIOR, PARAMS, truth(2.5), LEVEL)
    front = next(p for p in out["planes"] if p.get("front"))
    stages = front["lower_provenance"][0]["stages"]
    assert set(stages) == {
        "dropped_by_height",
        "dropped_by_depth_cap",
        "height",
        "dropped_by_depth_ahead",
        "depth_ahead",
        "depth_cap",
        "dropped_by_window",
        "window",
    }
    assert set(stages["window"]) <= {
        "bottom_board",
        "block",
        "stringer",
        "top_board",
        "outside",
        "ambiguous",
        "other_pallet",
    }
    assert sum(stages["window"].values()) == front["lower_provenance"][0]["lower"]


def test_float_difference_ignores_only_last_bits():
    assert (
        diag.max_float_difference({"a": [1.0, "x"]}, {"a": [1.0 + 1e-16, "x"]}) < 1e-15
    )
    assert diag.max_float_difference({"a": "x"}, {"a": "y"}) is None
    assert diag.max_float_difference({"a": 1}, {"a": 1.0}) is None
    assert diag.max_float_difference({"a": [1.0]}, {"a": [1.0, 2.0]}) is None


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def write_run(tmp_path, s, x, *, tamper_depth=False, mount="legacy", recorded=None, quantize=0,
              core_sha256="record"):
    """A run directory shaped like run_transport's, around a rig scene."""
    # run_transport scenes are clock_domain/provenance "synthetic".
    s = dataclasses.replace(s, clock_domain="synthetic", source_provenance="synthetic")
    result = detect_pockets(s, PRIOR, PARAMS)
    depth = np.asarray(s.depth_m)
    np.save(
        tmp_path / "perception_capture_1_depth_m.npy",
        depth + (1e-3 if tamper_depth else 0),
    )
    sources = {}
    for name in diag.DETECTION_SOURCES:
        local = ROOT / ("src/" + name if name.startswith("forklift_core") else name)
        sources[name] = sha(local)
    # A run records every forklift_core source; the core writes the attempt's mount (85cc50f4).
    if core_sha256 == "record":
        sources["forklift_core/mission/core.py"] = sha(ROOT / "src/forklift_core/mission/core.py")
    elif core_sha256 is not None:
        sources["forklift_core/mission/core.py"] = core_sha256
    record = {
        "arguments": {
            "perception_camera_axes": "ros",
            "perception_mount": mount,
            "pallet_prior_loaded": dataclasses.asdict(PRIOR),
            "pallet_geometry_loaded": {"overall_depth_m": GEOMETRY.overall_depth_m},
        },
        "pallet_urdf_sha256": sha(URDF),
        "source_sha256": sources,
        # The committed runner, so the mount gate can find it in git history.
        "script_sha256": sha(ROOT / "sim/isaac/run_transport.py"),
        "detector_params": dataclasses.asdict(PARAMS),
        "scenario": {"pickup": {"x_m": 3.0, "y_m": 0.0, "yaw_rad": 0.0}},
        "samples": [
            {
                "phase": "observe",
                "pallet_position_m": [3.0, 0.0, 0.0],
                "pallet_yaw_rad": 0.0,
            }
        ],
        "observation_attempts": [
            {
                "candidate_index": 0,
                "depth_sha256": diag.depth_array_sha256(depth),
                # The committed runner records each capture's mount.
                "base_from_optical": recorded
                or {
                    "translation_m": np.asarray(
                        s.base_from_optical.translation_m
                    ).tolist(),
                    "rotation": np.asarray(s.base_from_optical.rotation).tolist(),
                },
                "depth_quantize_mm": quantize,
                "capture_diagnostics": {
                    "accepted_pose": LEVEL,
                    "intrinsics": {
                        "integer_index": {
                            "matrix": [
                                [s.intrinsics.fx, 0.0, s.intrinsics.cx],
                                [0.0, s.intrinsics.fy, s.intrinsics.cy],
                                [0.0, 0.0, 1.0],
                            ]
                        }
                    },
                },
                "pocket_observation": diag._jsonable(result.observation),
                "detection_diagnostics": diag._jsonable(result.diagnostics),
            }
        ],
    }
    (tmp_path / "result.json").write_text(json.dumps(record))
    return tmp_path


@needs_git_history
def test_a_run_record_passes_its_gates(tmp_path):
    # The adapter's nominal mount is the rig's default camera.
    out = diag.diagnose_attempt(write_run(tmp_path, scene(2.5), 2.5), 1, URDF)
    gates = {k: v for k, v in out["gates"].items() if k != "sources_mismatched"}
    assert all(gates.values()), out["gates"]
    assert out["family"]["family"] == "OK"


def test_a_tampered_depth_fails_the_hash_gate(tmp_path):
    out = diag.diagnose_attempt(
        write_run(tmp_path, scene(3.0), 3.0, tamper_depth=True), 1, URDF
    )
    assert out["gates"]["depth_hash"] is False
    assert out["family"] == {"family": "undecidable", "why": "gate_failed"}


@pytest.mark.parametrize("x", [1.4, 1.74])
def test_top_boards_seen_from_above_are_not_the_front_face(x):
    """Codex: a +-1 cm band around the front plane counted top-board edges."""
    out = diag.diagnose(scene(x), PRIOR, PARAMS, truth(x), LEVEL)
    assert out["visibility"]["front_face_pixels"] == 0
    assert out["family"] == {"family": "A", "why": "outside_view"}


def test_a_selection_that_differs_from_the_detector_stops(monkeypatch):
    real = diag.detect_pockets

    def shifted(*args, **kwargs):
        result = real(*args, **kwargs)
        diagnostics = dataclasses.replace(
            result.diagnostics, selected_lower=result.diagnostics.selected_lower + 1
        )
        return dataclasses.replace(result, diagnostics=diagnostics)

    monkeypatch.setattr(diag, "detect_pockets", shifted)
    out = diag.diagnose(scene(2.5), PRIOR, PARAMS, truth(2.5), LEVEL)
    assert out["selection"]["replica_matches"] is False
    assert out["family"] == {
        "family": "undecidable",
        "why": "selection_replica_mismatch",
    }


def test_a_nan_against_a_number_is_a_difference():
    """Codex: abs(nan - x) vanished inside max() and passed the gate."""
    assert diag.max_float_difference([float("nan")], [1e-4]) is None
    assert diag.max_float_difference([float("nan")], [float("nan")]) == 0.0
    assert diag.max_float_difference([float("inf")], [1.0]) is None


def observe(samples):
    return {"samples": [dict(phase="observe", **s) for s in samples]}


def test_pallet_pose_checks_height_and_wraps_yaw():
    import math

    near_pi = observe(
        [
            {"pallet_position_m": [3.0, 0.0, 0.0], "pallet_yaw_rad": math.pi - 1e-5},
            {"pallet_position_m": [3.0, 0.0, 0.0], "pallet_yaw_rad": -math.pi + 1e-5},
        ]
    )
    pose, why = diag.observe_pallet_pose(near_pi)
    assert why is None and abs(abs(pose[3]) - math.pi) < 1e-4
    lifted = observe(
        [
            {"pallet_position_m": [3.0, 0.0, 0.0], "pallet_yaw_rad": 0.0},
            {"pallet_position_m": [3.0, 0.0, 0.1], "pallet_yaw_rad": 0.0},
        ]
    )
    pose, why = diag.observe_pallet_pose(lifted)
    assert pose is None and why.startswith("pallet_moved_during_observe")


def test_lower_stages_account_for_every_point():
    out = diag.diagnose(scene(2.5), PRIOR, PARAMS, truth(2.5), LEVEL)
    front = next(p for p in out["planes"] if p.get("front"))
    for entry in front["lower_provenance"]:
        stages = {k: sum(v.values()) for k, v in entry["stages"].items()}
        assert (
            stages["height"] - stages["dropped_by_depth_ahead"] == stages["depth_ahead"]
        )
        assert (
            stages["depth_ahead"] - stages["dropped_by_depth_cap"]
            == stages["depth_cap"]
        )
        assert stages["depth_cap"] - stages["dropped_by_window"] == stages["window"]
        assert stages["window"] == entry["lower"]
    assert out["preprocessing"]["removed_by"]["nonfinite"]["points"] >= 0


@needs_git_history
@pytest.mark.parametrize("core_sha256", [None, "0" * 64])
def test_the_mount_gate_needs_the_core_the_run_recorded(tmp_path, core_sha256):
    # The attempt's mount record lives in the mission core: without its recorded hash, or with one no committed
    # core has, the named-mount gate cannot vouch for the mount.
    out = diag.diagnose_attempt(write_run(tmp_path, scene(2.5), 2.5, core_sha256=core_sha256), 1, URDF)
    assert out["gates"]["runner_mount"] is False
    assert out["runner_commit"] is None


def test_the_core_blob_search_walks_the_full_history(monkeypatch):
    # The default `git log -- <path>` simplifies merges and misses a core blob a run recorded (Codex P3).
    calls = []

    def fake_run(args, **kwargs):
        calls.append(list(args))
        return types.SimpleNamespace(stdout="" if kwargs.get("text") else b"", returncode=0)

    monkeypatch.setattr(subprocess, "run", fake_run)
    assert diag._blob_with_hash("src/forklift_core/mission/core.py", "0" * 64) is None
    assert "--full-history" in calls[0] and "--all" in calls[0]


@needs_git_history
def test_an_unverified_truth_chain_makes_the_configuration_undecidable(tmp_path):
    record = diag.diagnose_attempt(write_run(tmp_path, scene(2.5), 2.5), 1, URDF)
    record["visibility"]["agreement"] = 0.5
    chains = diag.chain_check([record])
    assert not next(iter(chains.values()))["ok"]
    assert record["family"] == {
        "family": "undecidable",
        "why": "truth_chain_unverified",
    }


def test_a_replayed_pattern_at_another_position_stops(monkeypatch):
    """Codex: shifting a pattern's bounds kept widths and counts and passed."""
    real = diag.det._opening_candidates

    def shifted(plane, prior, params, workspace, *, plane_index=0, lower_evidence=True):
        patterns, rejections = real(
            plane, prior, params, workspace, plane_index=plane_index, lower_evidence=lower_evidence
        )
        moved = [
            dataclasses.replace(
                p, gaps=tuple((a + 0.0625, b + 0.0625) for a, b in p.gaps)
            )
            for p in patterns
        ]
        return moved, rejections

    s = scene(2.5)
    reference = diag.detect_pockets(s, PRIOR, PARAMS)
    monkeypatch.setattr(diag, "detect_pockets", lambda *a, **k: reference)
    monkeypatch.setattr(diag.det, "_opening_candidates", shifted)
    out = diag.diagnose(s, PRIOR, PARAMS, truth(2.5), LEVEL)
    assert out["family"] == {
        "family": "undecidable",
        "why": "selection_replica_mismatch",
    }


def test_a_front_partly_out_of_view_is_not_occlusion():
    """Codex: all 34 front pixels in view were seen, yet the reason read occluded."""
    out = diag.diagnose(scene(3.0, y=1.735), PRIOR, PARAMS, truth(3.0, y=1.735), LEVEL)
    vis = out["visibility"]
    assert 0 < vis["front_face_pixels"] < PARAMS.min_plane_points
    assert vis["front_face_nearer"] == 0
    assert out["family"] == {"family": "A", "why": "partial_view"}


def test_without_git_history_the_mount_gate_fails_closed(tmp_path, monkeypatch):
    # what a tree without history does (ws1's test copy): the runner cannot be vouched for, so the run is undecidable
    def no_git(args, **kwargs):
        raise subprocess.CalledProcessError(128, args)

    monkeypatch.setattr(diag, "_RUNNER_CACHE", {})
    monkeypatch.setattr(subprocess, "run", no_git)
    out = diag.diagnose_attempt(write_run(tmp_path, scene(2.5), 2.5), 1, URDF)
    assert out["gates"]["runner_mount"] is False and out["runner_commit"] is None
    assert out["family"] == {"family": "undecidable", "why": "gate_failed"}


@needs_git_history
def test_a_recorded_mount_that_is_not_the_named_one_fails_the_mount_gate(tmp_path):
    """The run asked for carriage_low but recorded the legacy transform."""
    out = diag.diagnose_attempt(
        write_run(tmp_path, scene(2.5), 2.5, mount="carriage_low"), 1, URDF
    )
    assert out["gates"]["runner_mount"] is False
    assert out["family"] == {"family": "undecidable", "why": "gate_failed"}


def test_the_replayed_scene_uses_the_recorded_mount_and_rounding():
    import numpy as np

    adapter = diag._adapter()
    low = adapter.mount_base_from_optical("carriage_low")
    result = {"arguments": {"perception_mount": "carriage_low"}}
    attempt = {
        "base_from_optical": {"translation_m": list(low.translation_m), "rotation": np.asarray(low.rotation).tolist()},
        "depth_quantize_mm": 1,
        "capture_diagnostics": {"intrinsics": {"integer_index": {"matrix": [[465.7, 0, 319.5], [0, 465.7, 239.5], [0, 0, 1]]}}},
        "pocket_observation": {"stamp_ns": 1},
    }
    assert diag.recorded_mount_matches(result, attempt)
    depth = np.full((480, 640), 1.23449)
    scene = diag.attempt_scene(result, attempt, depth)
    np.testing.assert_allclose(scene.base_from_optical.translation_m, low.translation_m)
    assert float(scene.depth_m[0, 0]) == 1.234


def test_the_replay_uses_the_recorded_matrix_and_a_tiny_offset_fails_the_gate():
    import numpy as np

    adapter = diag._adapter()
    low = adapter.mount_base_from_optical("carriage_low")
    shifted = {"translation_m": [0.559005, 0.0, 0.27], "rotation": np.asarray(low.rotation).tolist()}
    result = {"arguments": {"perception_mount": "carriage_low"}}
    attempt = {
        "base_from_optical": shifted,
        "depth_quantize_mm": 0,
        "capture_diagnostics": {"intrinsics": {"integer_index": {"matrix": [[465.7, 0, 319.5], [0, 465.7, 239.5], [0, 0, 1]]}}},
        "pocket_observation": {"stamp_ns": 1},
    }
    assert not diag.recorded_mount_matches(result, attempt)  # rtol 0, atol 1e-9
    scene = diag.attempt_scene(result, attempt, np.full((480, 640), 2.0))
    assert scene.base_from_optical.translation_m[0] == 0.559005  # the record, not the table


def test_configurations_with_different_mounts_are_checked_separately(tmp_path):
    runs = []
    for name, mount in (("a", "legacy"), ("b", "carriage_low")):
        d = tmp_path / name
        d.mkdir()
        (d / "result.json").write_text(json.dumps({
            "script_sha256": "x", "pallet_urdf_sha256": "y",
            "arguments": {"perception_mount": mount, "depth_quantize_mm": 1 if mount != "legacy" else 0},
        }))
        runs.append(d)
    records = [
        {"run": str(runs[0]), "visibility": {"agreement": 1.0}, "family": {"family": "OK"}},
        {"run": str(runs[1]), "visibility": {"agreement": 0.1}, "family": {"family": "C"}},
    ]
    chains = diag.chain_check(records)
    assert len(chains) == 2
    assert records[1]["family"] == {"family": "undecidable", "why": "truth_chain_unverified"}
    assert records[0]["family"] == {"family": "OK"}


def test_a_far_recognition_attempt_is_replayed_against_the_detectors_reference():
    from tools import diagnose_detection as D

    plain = {"pocket_observation": {"status": "valid", "stamp_ns": 1}}
    far = {"pocket_observation": {"status": "valid", "stamp_ns": 1, "x": "fused"},
           "detector_reference": {"status": "valid", "stamp_ns": 1, "x": "detector"}}
    assert D.recorded_observation(plain) is plain["pocket_observation"]
    assert D.recorded_observation(far)["x"] == "detector"


def test_a_waived_attempt_is_replayed_with_the_waiver_in_detection_and_reconstruction():
    """Plan 2026-10-21 task C (Codex plan round 2 P2): the lower-band waiver reaches the detection and the
    candidate reconstruction alike; with the detection alone the replica no longer matched."""
    from tools.measure_pocket_evidence import structure

    sc = scene_rig.render(scene_rig.place(structure(GEOMETRY, "pallet"), x_m=2.0),
                          camera=scene_rig.Camera((0.619, 0.0, 0.27)), quantize=True)
    params = DetectorParams.derived_for(PRIOR, range_min_m=0.03, range_max_m=4.0, max_plane_candidates=12)
    plain = diag.diagnose(sc, PRIOR, params)
    assert plain["detection"]["observation"]["status"] == "no_pallet"
    waived = diag.diagnose(sc, PRIOR, params, lower_evidence=False)
    assert waived["detection"]["observation"]["status"] == "valid"
    assert waived["selection"]["replica_matches"] and waived["extraction"]["replica_matches"]


@pytest.mark.parametrize("attempt, expected", [({}, True), ({"lower_evidence": False}, False),
                                               ({"lower_evidence": True}, True)])
def test_an_attempt_names_its_lower_band_setting(attempt, expected):
    assert diag.attempt_lower_evidence(attempt) is expected


def test_an_attempt_with_a_non_boolean_lower_band_setting_is_refused():
    with pytest.raises(ValueError, match="lower_evidence"):
        diag.attempt_lower_evidence({"lower_evidence": 0})


def _two_pallets(x_m, neighbour_dy_m, target_y_m=0.0):
    boxes = (scene_rig.place(scene_rig.pallet(GEOMETRY), x_m=x_m, y_m=target_y_m)
             + scene_rig.place(scene_rig.pallet(GEOMETRY), x_m=x_m, y_m=target_y_m + neighbour_dy_m))
    return scene_rig.render(boxes, camera=scene_rig.Camera((0.619, 0.0, 0.27)), quantize=True)


@pytest.mark.parametrize("x, dy, ty, site, status", [
    (3.2, 1.0, -0.1, (3.2, -0.1), "valid"),       # another candidate than the plain detector's is selected
    (3.0, 0.95, 0.0, (3.0, -0.6), "no_pallet"),   # every candidate is outside
    (3.0, 0.95, 0.0, (3.0, 0.45), "invalid"),     # the one inside fails its final checks, as before
])
def test_an_expected_site_is_replayed_in_detection_and_reconstruction(x, dy, ty, site, status):
    """Plan 2026-10-22 task A (Codex plan round 1 P2): the expected site filters the replica's candidates as it
    filters the detector's; with the detection alone the replica selected the plain winner."""
    from forklift_core.perception.pocket_detector import ExpectedSite

    expected = ExpectedSite(site[0], site[1], 0.0, 0.15, 0.26)
    out = diag.diagnose(_two_pallets(x, dy, ty), PRIOR, PARAMS, expected=expected)
    assert out["detection"]["observation"]["status"] == status
    assert out["extraction"]["replica_matches"] and out["selection"]["replica_matches"]
    assert out["expected"]["candidates"]


def test_an_attempt_names_its_expected_site():
    assert diag.attempt_expected({}) is None
    site = diag.attempt_expected({"expected": {"site": [3.0, -0.1, 0.02], "radius_m": 0.25,
                                               "axis_tolerance_rad": 0.2617993877991494, "candidates": []}})
    assert (site.x_m, site.y_m, site.yaw_rad, site.radius_m) == (3.0, -0.1, 0.02, 0.25)


@pytest.mark.parametrize("pick_m", [0.13, 0.0])  # 0.0: aisle_rack_level picks from the floor, still a raised job
def test_a_raised_run_is_refused_before_any_depth_file_and_the_other_runs_go_on(tmp_path, monkeypatch, capsys, pick_m):
    """A2b plan 2.6 (Codex A2b-2 r1 P2-2): a run with a lift_surfaces block is refused by the run, before any depth
    file is opened -- a raised capture that failed has none -- and the CLI goes on with the next input."""
    (tmp_path / "raised_run").mkdir()
    (tmp_path / "floor_run").mkdir()
    raised = write_run(tmp_path / "raised_run", scene(2.5), 2.5)
    floor = write_run(tmp_path / "floor_run", scene(2.5), 2.5)
    result = json.loads((raised / "result.json").read_text())
    result["lift_surfaces"] = {"pick_m": pick_m, "drop_m": 0.13}
    result["observation_attempts"].append(dict(result["observation_attempts"][0]))  # a capture with no depth file
    (raised / "result.json").write_text(json.dumps(result))
    loads = []
    real = diag.np.load

    def spy(path, *a, **kw):
        loads.append(Path(path))
        return real(path, *a, **kw)

    monkeypatch.setattr(diag.np, "load", spy)
    with pytest.raises(diag.RaisedRecord, match="raised record not supported"):
        diag.diagnose_attempt(raised, 2, URDF)
    assert not loads
    assert diag.main([str(raised), str(floor)]) == 0
    out = capsys.readouterr().out
    assert f"# {raised}: raised record not supported (A2b), skipped" in out
    assert all(p.parent == floor for p in loads) and loads  # only the floor run's depth was read
    rows = [ln for ln in out.splitlines() if ln.strip().startswith("floor_run")]
    assert len(rows) == 1
