"""The live failure classes (persistent console plan D6): every require reason the runner and the core can raise is
classified; unknown reasons end the session."""

import ast
from pathlib import Path

import pytest

from forklift_core.mission.failures import DYNAMIC_SITES, SESSION, classify

ROOT = Path(__file__).resolve().parents[3]


@pytest.mark.parametrize("reason, cls", [
    ("Tracking failed in observe", "mission"),
    ("approach:no_path", "mission"),
    ("near_field_mismatch", "mission"),
    ("near_field_contract: x", "session"),
    ("near_field_frame_released", "session"),
    ("Excessive body tilt in lift: 0.2", "scene"),
    ("slam_link_failed: reply late", "session"),
    ("adoption_outside_zone:near", "mission"),  # plan 2026-10-28-adoption-zone-check: the session goes on
    ("adoption_zone_undefined", "mission"),
    ("something nobody wrote down", "session"),
    ("", "session"),
])
def test_reasons_are_classified_by_their_longest_prefix(reason, cls):
    assert classify(reason) == cls


def _require_reasons(path):
    tree = ast.parse(path.read_text())
    out = []
    for node in ast.walk(tree):
        if not isinstance(node, ast.Call):
            continue
        func = node.func
        name = func.attr if isinstance(func, ast.Attribute) else getattr(func, "id", None)
        index = {"require": 1, "scene_require": 2}.get(name)  # scene_require(t, ok, reason): the truth checks (D6)
        if index is None or len(node.args) <= index:
            continue
        arg = node.args[index]
        if isinstance(arg, ast.Constant):
            out.append((node.lineno, arg.value, None))
        elif isinstance(arg, ast.JoinedStr):
            first = arg.values[0]
            out.append((node.lineno, first.value if isinstance(first, ast.Constant) else "", "f"))
        else:
            out.append((node.lineno, None, ast.unparse(arg)))
    return out


@pytest.mark.parametrize("rel", ["sim/isaac/run_transport.py", "src/forklift_core/mission/core.py"])
def test_every_require_reason_has_a_class_of_its_own(rel):
    for line, text, kind in _require_reasons(ROOT / rel):
        if text is None:  # a reason made at run time: its site is listed with the class its values take
            assert (rel, kind) in DYNAMIC_SITES, f"{rel}:{line} dynamic reason {kind!r} not listed"
            continue
        if kind == "f" and text == "":
            continue  # an f-string with no fixed head: its sites are checked through DYNAMIC_SITES below
        assert classify(text, strict=True) is not None, f"{rel}:{line} {text!r} unclassified"


# Every reason the two files raise today, by its text (a constant, or an f-string's fixed head): a reason added later
# fails this test until it is read and classified here -- a broad prefix such as near_field_ must not take it
# silently (Codex D6 round 1).
KNOWN = {
    "sim/isaac/run_transport.py": {
        "Cannot open base scene", "Invalid pallet spawn after settling", "Truck spawn displaced",
        "recognition label target ",  # main's far recognition (merged 2026-10-19): a setup check
        "--steer-half-play-rad: ",  # sim real defects 3.4: the scale refused (an f-string head)
        "--steer-half-play-rad: not with --loaded-curvature-rule (its curvature was measured without the play)",
        "Tracking failed in ",  # persistent console plan section 4 (U10b): --live-test-fail-at, a mission failure
        "This adapter requires 120Hz physics (240 Hz only for a --steering-probe convergence check)",
        "Settings must be positive finite values", "Camera render product prim is missing",
        "Perception camera intrinsics mismatch (G1a)", "base scene built from another forklift URDF",
        "pocket_check_without_capture", "pocket_check_refused:", "Mission planning failed: ",
        "Mission exceeded simulation time budget", "--odometry-wheel-radius-m ", "scene requirements: ",
        "--settings: ",  # pallet-mass plan: the mass table refused before Isaac
        "Pallet body mass ",  # model audit: the engine's pallet body against the settings' mass
        "probe arm settings and --probe-geometry-urdf: --steering-probe only",  # steering asymmetry plan: probe only
        "probe arm settings: ",  # steering asymmetry plan: a malformed probe arm key
        "Perception camera intrinsics check failed: ", "pocket camera intrinsics differ from the perception camera's",
        "live video camera intrinsics differ from the scaled perception camera's (the page's camera_model)",
        "Perception display clipping range did not preserve the far plane",
        "Perception camera local pose differs from the planned mount", "observe:all_candidates_failed:",
        "Camera did not produce RGB", "Nonfinite body state", "Excessive body tilt in ",
        "Actual truck/load footprint overlap in ", "Measured pallet footprint overlap in ", "mission_cancelled",
        "Pallet dropped during transport", "Pallet slipped off forks: ", "Pallet displaced before pickup",
        # "slam_link_failed: " goes through slam_reason_ now (a DYNAMIC_SITE: an L4 reason or the link's own)
        "Forbidden fork/pallet contact in ", "localization_stale: ",
        "Invalid pallet spawn after settling: ",  # a session pallet's settle check (setup; plan 2026-10-22 rigid 2.1)
        "Session pallet displaced: ",  # a session pallet nobody handles moved (scene damage; rigid plan 2.4)
        "withdraw_tracking_exceeded:", "Perception camera did not produce depth", "Measured pallet solid overlap in ",
        # the layer latency budget (plan 2026-11-11): setup checks before Isaac, and the watchdog's end each tick
        "--latency-layer declared is not combined with a layer latency budget (the budget declares)",
        "--insert-depth-check redrive does not go with a raised job",  # insert depth B2b
        "--layer-worker-k ", "sensor_timeout_s ", "layer_latency_exceeded",
        # lift-height plan 4.1, 3.2: a raised job's body over a support; Isaac's read of the scene against the
        # frozen one
        "Truck body over support ", "surface:scene_changed", "surface:sag_calibration", "support_sweep_close",
        # A2b plan 2.8: the overlap checks under a raised job's pallet; A2b-2: the test-only runner end
        "surface_unsupported:footprint_obstructed", "surface:drop_obstructed", "raised_inject:loaded_runner",
        "",
    },
    "src/forklift_core/mission/core.py": {
        "extract_connection",  # insert depth B2b: the re-made extract blocked after a re-drive
        "not_pickable:fork_spacing_adjust",  # the forks do not fit the far reading at this spacing (2026-10-21)
        "obstacle_no_progress in ", "near_capture_realign_held_recovery", "Tracking timeout in ", "Tracking failed in ",
        "perception_capture_failed:", "observation_discarded:", "docking_retry_no_plan:", "docking_unaligned:",
        "slam_release_replan_failed: ", "async_plan_failed:", "near_field_frame_released",
        "return_cusp_replan_failed: ",  # docs/plans/2026-10-31-return-cusp-replan.md D1
        "near_capture_realign_too_long:", "near_field_without_capture", "near_field_without_hold",
        "Pallet was not lifted", "Pallet did not settle onto destination floor", "Fork did not lower",
        "sensor_silence_stopped", "near_capture_failed:", "observe:all_candidates_exhausted:",
        "near_capture_no_final_straight", "slam_release_no_stop after ", "docking_retry_match_refused:",
        "obstacle_live_plan_failed in ", "planning_wait_moving", "async_plan_discarded:", "near_field_",
        "withdraw_not_certified:no_pallet_estimate", "withdraw_not_certified:", "pocket_stop in ",
        "pocket_stop in approach: pocket_first_frame", "pocket_check_missing_at_insert",
        "surface:", "recovery_required:", "surface_unsupported:live", "surface_unsupported:real_recognised",  # lift height plan 3.3 / 2.5: the support evidence, a raised job's end
        "obstacle_replan_failed in ", "transport_recovery_after_docking", "stall_replan_failed:",
        "observe_replan_failed:", "obstacle_blocked in ", "obstacle_replan_limit in ", "async_near_no_fresh_depth",
        "plan_worker_dead: ",
        "session_anchor_unaligned:",  # an unaligned delivery straight the anchors allowed (plan 2026-10-22-slot 2.3)
        "observe:stall_exhausted",  # the first far observation's stall with no candidate or replan left (scene replan 2.3)
        # plan 2026-10-26-observe-start-backoff: the start backoff ends short of a valid start, or its guard stopped it
        "observe_start_backoff_short", "observe_start_backoff_stopped",
        # C3 (plan 2026-10-27 insertion lateral drift T2): a refused second near capture cannot rejoin the first line
        "near_capture_second_resume:",
        "layer_latency_exceeded",  # the layer latency budget's watchdog held over its limit (plan 2026-11-11)
        # sim-to-real 4d-2b-1: the real truck's lift/lower motion stage and its operator's rejects
        "Lift did not reach its position", "Pallet was not lifted (operator)",
        "SLAM position too old: the lift was held for it",  # lead 2026-12-23
        "Pallet did not settle onto destination floor (operator)",
        "The truck did not stand after the withdraw",  # the real raised drop
        "The pallet is not over its support (operator)",
        "Forks are not out (operator)",  # 4d-2b-2: the real truck's settle confirmation
        "grid_wait_timeout:",  # transport plan PR-b 3: the planning grid of the applied correction never came
        "grid_wait_timeout:withdraw",  # PR-b 1: the withdraw's plan wait on the real truck
        "grid_wait_timeout:stop_replan",  # PR-b 4+0: a stop replan's plan never came within the grid wait
    },
}


@pytest.mark.parametrize("rel", sorted(KNOWN))
def test_the_reasons_raised_are_the_ones_read_and_classified(rel):
    found = {text for _, text, _ in _require_reasons(ROOT / rel) if text is not None}
    assert found == KNOWN[rel], (sorted(found - KNOWN[rel]), sorted(KNOWN[rel] - found))


CAPTURE = {"sensor_metadata_unavailable": "session", "invalid_capture_pose": "session", "pose_changed": "mission",
           "sensor_frame_changed_during_read": "mission", "sensor_frame_not_ready": "mission",
           "acquisition_outside_capture": "mission", "lift_not_zero": "mission"}


def test_every_capture_failure_reason_is_classified_through_the_core_s_prefix():
    import re

    found = set()
    for rel in ("sim/isaac/perception_adapter.py", "sim/isaac/run_transport.py"):
        found |= set(re.findall(r'CaptureFailure\("([a-z_]+)"', (ROOT / rel).read_text()))
    assert found == set(CAPTURE)
    for reason, cls in CAPTURE.items():
        assert classify(f"perception_capture_failed:{reason}") == cls, reason


def test_the_scene_checks_are_scene_class_and_go_through_the_latch():
    tree = ast.parse((ROOT / "sim/isaac/run_transport.py").read_text())
    scene = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Call) and getattr(node.func, "id", None) == "scene_require":
            arg = node.args[2]
            scene.add(arg.value if isinstance(arg, ast.Constant) else arg.values[0].value)
    assert scene == {"Excessive body tilt in ", "Actual truck/load footprint overlap in ",
                     "Measured pallet footprint overlap in ", "Measured pallet solid overlap in ",
                     "Pallet dropped during transport", "Pallet slipped off forks: ", "Pallet displaced before pickup",
                     "Forbidden fork/pallet contact in ", "Session pallet displaced: ", "Truck body over support "}
    assert all(classify(r) == "scene" for r in scene)


def test_no_live_decision_rests_on_pocket_phase_names_any_more():
    """Plan D5a: what a live mission's end left the forks in is the session's cargo state (the runner and the core
    named the pocket phases twice to decide it, plan D2/D6)."""
    import forklift_core.mission.core as core_module

    assert not hasattr(core_module, "POCKET_PHASES")
    assert "LIVE_POCKET_PHASES" not in (ROOT / "sim/isaac/run_transport.py").read_text()


def test_an_unconfirmed_position_end_ends_the_session():
    # docs/plans/2026-11-02-unconfirmed-runner.md 2.4
    for reason in ("pose_rear_blocked", "pose_twin_preferred", "pose_out_of_set", "pose_slam_disagree",
                   "pose_revoked:int", "pose_revoked:still", "pose_revoked:rematch", "pose_worker_dead: exit 1",
                   "pose_start_failed"):
        assert classify(reason, strict=True) == SESSION, reason
    # the tick it ended in: a mission's failure there (live_failed stops and publishes), the session's at the next top
    assert classify("pose_ending:pose_revoked:int", strict=True) == "mission"
