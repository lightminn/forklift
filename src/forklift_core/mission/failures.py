"""What a live run does with a failure (persistent console plan D6): a mission's own failure ends that mission and
the session goes on; damage to the scene is latched and ends the mission; anything else ends the session.

``classify(reason)`` picks the class by the reason's longest known prefix; a reason no prefix covers is a session
failure, so a new, unclassified reason can never be swallowed as a mission's.
"""

from __future__ import annotations

MISSION, SCENE, SESSION = "mission", "scene", "session"

PREFIXES = {
    # the truth checks (simulation only): the scene is damaged, latched
    "Excessive body tilt": SCENE, "Actual truck/load footprint overlap": SCENE,
    "Measured pallet footprint overlap": SCENE, "Measured pallet solid overlap": SCENE,
    "Pallet dropped during transport": SCENE, "Pallet slipped off forks": SCENE,
    "Pallet displaced before pickup": SCENE, "Forbidden fork/pallet contact": SCENE,
    "Truck body over support": SCENE,  # lift-height plan 4.1: the truck's body over a raised job's support
    "support_sweep_close": MISSION,  # lift-height plan 2.3-2.4: a standing lift's blades near a support (ends raised)
    # contracts, configuration, localisation, sensors, the body: the session ends
    "near_field_contract": SESSION, "near_field_without_capture": SESSION, "near_field_without_hold": SESSION,
    "near_field_frame_released": SESSION, "pocket_check_without_capture": SESSION,
    # the capture's own contract (a broken sensor or pose, not a scene that could not be seen; Codex D6 P1-2)
    "perception_capture_failed:invalid_capture_pose": SESSION,
    "perception_capture_failed:sensor_metadata_unavailable": SESSION,
    "plan_worker_dead": SESSION,  # the planning worker could not be started again (Codex D6 P2-4)
    "localization_stale": SESSION, "slam_link_failed": SESSION, "slam_prewarm_timeout": SESSION,
    # SLAM localization plan L4: the survey map bundle at session start (slam_map_mismatch stops the supervisor at once)
    "slam_map_mismatch": SESSION, "slam_map_not_loaded": SESSION, "slam_not_localized": SESSION,
    "slam_gyro_fault": SESSION,  # gyro-heading plan G2 (A) D5: the gyro cannot be read; the session ends
    "gyro_first_bias_timeout": SESSION,  # gyro plan v5 A3: no standstill bias in the first 60 s (was slam_prewarm_timeout)
    # B-P2 start relocalization (plan 1.2): the start could not be found or confirmed; the session ends
    "reloc_invalid_input": SESSION, "reloc_needs_operator": SESSION, "reloc_failed": SESSION,
    "reloc_bridge_timeout": SESSION, "reloc_operator_timeout": SESSION, "reloc_cancelled": SESSION,
    "reloc_unsteady": SESSION,  # the truck moved after the start's input check (a valid session's failure)
    "reloc_config_error": SESSION,  # the relocalization cannot run as set up (map frame, LiDAR mount, shared layer)
    # the unconfirmed position check ended (docs/plans/2026-11-02-unconfirmed-runner.md 2.4): the session ends
    "pose_rear_blocked": SESSION, "pose_twin_preferred": SESSION, "pose_out_of_set": SESSION,
    "pose_slam_disagree": SESSION, "pose_revoked": SESSION, "pose_worker_dead": SESSION,
    "pose_start_failed": SESSION,  # the start check could not build every hypothesis in time: no reverse
    # the tick the check ended in: that tick's mission ends (live_failed), the session ends once the truck stands
    "pose_ending:": MISSION,
    "sensor_silence_stopped": SESSION, "Camera did not produce RGB": SESSION,
    "Perception camera did not produce depth": SESSION, "Nonfinite body state": SESSION,
    "Mission exceeded simulation time budget": SESSION, "mission_cancelled": SESSION,
    # the setup's own (never inside a live mission)
    "Cannot open base scene": SESSION, "Invalid pallet spawn after settling": SESSION, "Truck spawn displaced": SESSION,
    "This adapter requires 120Hz physics": SESSION, "Settings must be positive finite values": SESSION,
    "Camera render product prim is missing": SESSION, "Perception camera intrinsics": SESSION,
    "base scene built from another forklift URDF": SESSION, "pocket camera intrinsics differ": SESSION,
    "live video camera intrinsics differ": SESSION, "Perception display clipping range": SESSION,
    "Perception camera local pose differs": SESSION, "--odometry-wheel-radius-m": SESSION,
    "--steer-half-play-rad": SESSION,  # sim real defects 3.4: a half play outside the steering, or with the loaded rule
    "--settings:": SESSION,
    "Pallet body mass": SESSION,  # model audit (2026-11-01): the engine's pallet body is not the settings' mass  # pallet-mass plan (2026-11-01): a mass table without the run's shape, refused before Isaac
    "probe arm settings": SESSION,  # steering left-asymmetry plan: a probe arm key outside a probe, refused before Isaac
    "scene requirements:": SESSION,  # docs/plans/2026-10-27-scene-requirements.md: refused before Isaac
    # the anchored neighbours block the unaligned delivery straight (plan 2026-10-22-slot-anchored-neighbours 2.3)
    "session_anchor_unaligned:": MISSION,
    # the scene-mode replan device ends a mission it could not recover (docs/plans/2026-10-23-scene-replan.md 2.1)
    "scene_replan_exhausted:": MISSION, "scene_replan_failed:": MISSION, "scene_replan_refused:": MISSION,
    "Pallet missed the green destination center": SESSION, "Delivered pallet is not grounded": SESSION,
    "Fork still inside delivered pallet": SESSION,
    "Delivered pallet is tilted": SESSION,  # a raised drop's delivery check (lift height plan 2.4)
    # a session's pallet nobody handles moved past its rest bound (plan 2026-10-22-rigid-session-pallets 2.4)
    "Session pallet displaced": SCENE,
    "recognition label target": SESSION,  # main's far recognition (2026-10-18): the scene's label prim is missing
    # the mission's own work: that mission fails
    "Tracking timeout": MISSION, "Tracking failed": MISSION, "obstacle_": MISSION,
    "layer_latency_exceeded": MISSION,  # the layer latency budget's watchdog held over its limit (plan 2026-11-11)
    "layer_first_map_missing": MISSION,  # the real run's start: scans came, no obstacle map did (2026-12-17)
    # the layer latency budget's setup checks, refused before Isaac (plan 2026-11-11)
    "--latency-layer declared is not combined with a layer latency budget": SESSION, "--layer-worker-k ": SESSION,
    "sensor_timeout_s ": SESSION,
    "perception_capture_failed": MISSION, "observation_discarded": MISSION, "near_capture_": MISSION,
    "pocket_check_refused": MISSION,
    # insert depth B2b (docs/plans/2026-12-10-insert-depth-lidar-check.md): the re-made extract blocked after a re-drive,
    # and the redrive mode refused with a raised job before Isaac
    "extract_connection": MISSION, "--insert-depth-check redrive does not go with a raised job": SESSION,
    "pocket_check_missing_at_insert": MISSION,  # a known start's approach arrived with no check (design 2026-11-19)  # the insertion refused (it turns on the observed yaw too; Codex D6 P2-5)
    "near_field_": MISSION, "observe:": MISSION, "observe_replan_failed": MISSION, "docking_": MISSION,
    "observe_start_backoff_": MISSION,  # plan 2026-10-26-observe-start-backoff: short / stopped
    "slam_release_": MISSION, "async_plan_failed": MISSION, "async_plan_discarded": MISSION,
    "async_near_no_fresh_depth": MISSION, "planning_wait_moving": MISSION,
    "Pallet was not lifted": MISSION,
    "grid_wait_timeout": MISSION,  # transport plan PR-b 3: the planning grid never came within its limit
    "Pallet did not settle onto destination floor": MISSION, "Fork did not lower": MISSION,
    "SLAM position too old: the lift was held for it": MISSION,  # held over LIFT_STALE_LIMIT_S in one lift stage
    "Lift did not reach its position": MISSION,  # the real truck's lift/lower motion stage (sim-to-real 4d-2b-1)
    "Forks are not out (operator)": MISSION,  # the real truck's settle confirmation refused (sim-to-real 4d-2b-2)
    "The truck did not stand after the withdraw": MISSION, "The pallet is not over its support (operator)": MISSION,  # a drop on a support
    "withdraw_not_certified": MISSION, "withdraw_tracking_exceeded": MISSION, "pocket_stop": MISSION,
    "transport_recovery_after_docking": MISSION, "stall_replan_failed": MISSION, "Mission planning failed": MISSION,
    "approach:": MISSION, "insert:": MISSION, "extract:": MISSION, "transport:": MISSION, "withdraw:": MISSION,
    "return_home:": MISSION, "cusp_position_stall": MISSION,
    "return_cusp_replan_failed:": MISSION,  # docs/plans/2026-10-31-return-cusp-replan.md D1: the return's cusp replan
    "not_pickable:": MISSION,  # the far reading does not fit the forks at this spacing (2026-10-21)
    # the live far recognition (plan 2026-10-22-live-far-recognition): its work failed, or its stop decision did not
    # come within 30 s -- that mission ends, the session goes on
    "recognition_error:": MISSION, "recognition_timeout": MISSION,
    # an estimate outside the mission's adoption rectangle, or no rectangle (docs/plans/2026-10-28-adoption-zone-check.md)
    "adoption_outside_zone": MISSION, "adoption_zone_undefined": MISSION,
    # docs/plans/2026-12-03-lift-height-surfaces.md: a job's surfaces refused (2.2, 3.3) and a raised job's end, holding
    # its forks where they are (2.5: raise_timeout, lift_timeout, lower_timeout, settle_timeout, pallet_not_lifted,
    # pallet_not_seated, pallet_tilted, tips_inside_face, insert_not_clear, withdraw_not_clear, withdraw_contact,
    # recovery_from_<phase>)
    "surface_too_high": MISSION, "surface_invalid": MISSION, "lift_target_exceeds_stroke": MISSION,
    "surface_unsupported:": MISSION, "surface:": MISSION, "recovery_required:": MISSION,
    # A2b-2: the test-only --raised-inject loaded_runner end (a batch run's; the operating launchers refuse it)
    "raised_inject:": MISSION,
}

# The require sites whose reason is made at run time, by (file, expression), with what their values are.
DYNAMIC_SITES = {
    ("sim/isaac/run_transport.py", "str(table_problem_)"): SESSION,  # the setup's age table check
    ("sim/isaac/run_transport.py", "'near_field_contract:' + '; '.join(problems_)"): SESSION,
    ("sim/isaac/run_transport.py", "verdict_.reason or ''"): SESSION,  # the batch run's delivery check
    # lift-height plan 7: a raised job's contact record at its end ("support_contact", "contacts_unreadable" -- the result
    # prefixes recovery_required:)
    ("sim/isaac/run_transport.py", "contacts_why_ or ''"): MISSION,
    # lift-height plan 7: a raised job refused before Isaac ("surface_unsupported:*", "surface_too_high", ...)
    ("sim/isaac/run_transport.py", "str(refused_)"): MISSION,
    # A2b plan 2.8: the stage prerequisites ("surface_unsupported:stage_offsets", "...:stage_time_sampled")
    ("sim/isaac/run_transport.py", "'' if refusal_ is None else refusal_[0]"): MISSION,
    # A2b-2: a test-only injection refused before Isaac ("--raised-inject <kind> needs ...")
    ("sim/isaac/run_transport.py", "why_ or ''"): MISSION,
    ("sim/isaac/run_transport.py", "f"): SESSION,  # f-strings with no fixed head (setup messages)
    ("sim/isaac/run_transport.py", "slam_reason_"): SESSION,  # an L4 reason (slam_map_*, slam_not_localized) or the link's
    ("sim/isaac/run_transport.py", "reason_"): SCENE,  # scene_require's own raise: the truth checks' reasons
    ("src/forklift_core/mission/core.py", "plans.status"): MISSION,  # "<phase>:<status>"
    ("src/forklift_core/mission/core.py", "failure"): MISSION,  # a docking retry's "docking_*"
    ("src/forklift_core/mission/core.py", "result_.end"): MISSION,  # "cusp_position_stall*"
    ("src/forklift_core/mission/core.py", "reason_"): MISSION,  # "near_field_retry_no_detection", "near_capture_*"
    ("src/forklift_core/mission/core.py", "refusal"): MISSION,  # "near_capture_realign_short:*" and the like
    ("src/forklift_core/mission/core.py", "'near_field_contract:' + '; '.join(tracker_problems)"): SESSION,
    # the scene-mode replan device (docs/plans/2026-10-23-scene-replan.md 2.1): "scene_replan_{exhausted,failed,refused}:*"
    ("src/forklift_core/mission/core.py", "why_ or ''"): MISSION,
    ("src/forklift_core/mission/core.py", "out_.end or ''"): MISSION,
}


def classify(reason: str, *, strict: bool = False) -> str | None:
    """The class of ``reason`` by its longest known prefix; unknown: session (None with ``strict``)."""
    best = None
    for prefix, cls in PREFIXES.items():
        if reason.startswith(prefix) and (best is None or len(prefix) > len(best[0])):
            best = (prefix, cls)
    if best is None:
        return None if strict else SESSION
    return best[1]
