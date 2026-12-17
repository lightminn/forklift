"""The mission core's hook contract (sim-to-real 4d-2a, docs/design/2026-11-11-p05-truth-audit.md 4-2).

Every hook name the core reads is registered here with its class. The real entry point wraps its hook object with
``fail_closed_hooks``: an audited name passes, an evaluation name answers None without reading the real object, and
everything else -- truth, a human judgement still made from truth, a test tool, a simulation-only object, or any name
not registered at all -- raises ``TruthAccessViolation``. A test scans the core's source so a new hook cannot come in
without being classified.
"""

from __future__ import annotations

from enum import Enum

from forklift_core.safety.truth_access import TruthAccessViolation


class HookClass(str, Enum):
    CONTROL = "control"  # measurement, planning, command: the real truck's own implementation
    RECORD = "record"  # records and displays: the real truck's files and console
    CLOCK = "clock"  # time: the real truck's clocks (world.current_time is replaced in 4e-1)
    EVAL = "eval"  # evaluation against truth: None on the real truck ("unjudgeable")
    HUMAN = "human"  # a judgement made from truth today; an operator check in 4d-2b
    FALLBACK = "fallback"  # the SLAM-off truth path: never assembled on the real truck
    TEST = "test"  # test tools: absent on the real truck
    SIM_ONLY = "sim_only"  # simulation objects: not read on the real truck


_C, _R, _K, _E, _H, _F, _T, _S = (HookClass.CONTROL, HookClass.RECORD, HookClass.CLOCK, HookClass.EVAL,
                                  HookClass.HUMAN, HookClass.FALLBACK, HookClass.TEST, HookClass.SIM_ONLY)

# name -> (class, optional). Optional hooks are read with getattr(hooks, name, default): only those may be absent.
# Mixed hooks (a measurement record with truth fields) are CONTROL whose real implementation fills the truth fields
# with None in the same shape: cusp_heading_motion (the core spreads it into a record) and the far_recognition*
# adapters (4e-2 builds a truth-free one).
HOOKS: dict[str, tuple[HookClass, bool]] = {  # noqa: RUF012
    # control: pose, motion, actuators
    "require": (_C, False), "rear": (_C, False), "set_rear": (_C, False), "slam_rear": (_C, False),
    "slam_odom_base": (_C, False), "lift_position": (_C, False), "steering_position": (_C, False),
    "lift_sample": (_C, True),  # refusal bundle 4 item 3: the lift with its STATE's receipt and freshness (real only)
    "lift_drive": (_C, True),  # the lift without its encoder, by drive time (2026-12-17 lift plan 4; real only)
    "steering_command": (_C, False), "steering_actual": (_C, False), "safety_speed": (_C, True),
    "signed_speed": (_C, False), "held_kappa": (_C, False), "loaded": (_C, False), "loaded_cargo_ok": (_C, False),
    # control: planning
    "bicycle_rollout": (_C, False), "plan_observation_leg": (_C, False), "plan_transport_leg": (_C, False),
    "plan_return_leg": (_C, False), "plan_transport": (_C, False), "plan_docking_reapproach": (_C, False),
    "final_straight_prefix": (_C, False), "straight_from_pose": (_C, False), "same_path": (_C, False),
    "grid_kwargs": (_C, False), "grid_world": (_C, False), "grid_ready": (_C, True), "grid_newest_s": (_C, True), "correction_grid": (_C, False),
    "redraw_docking": (_C, False), "redraw_docking_traced": (_C, False), "dock": (_C, False),
    "exit_prefix": (_C, True), "session_neighbour_rects": (_C, False), "unaligned_delivery_refusal": (_C, True),
    "prepare_start_ok": (_C, True), "planning_target": (_C, False),
    # control: sensing and recognition
    "beam_angles": (_C, False), "laser_mount": (_C, False), "fork_blades": (_C, False),
    "near_fork_geometry": (_C, False), "near_tracker_config": (_C, False), "near_tracker_create": (_C, False),
    "tracking_frame": (_C, False), "detect_pockets": (_C, False), "detect_pockets_expected": (_C, False),
    "build_pocket_check": (_C, False), "known_pocket_frame": (_C, False),
    "perception_capture": (_C, False), "trace_ground": (_C, True),
    "build_bypass_pocket_check": (_C, True),  # 5d: the real truck's D5 bypass only (never in the simulation)
    "build_c_pocket_check": (_C, True),  # 10b-3b: a C mission's check on its frozen c_region (the real truck only)
    "c_grid_kwargs": (_C, True),  # 10b-3b: a C mission's stage grids from one layer result (the real truck only)
    "c_transition_check": (_C, True),  # 10b-3b-2: C's check before its insert transition (the real truck only)
    "c_insert_end_check": (_C, True),  # refusal bundle 4: C's settled insert end judged before the lift (real only)
    "far_recognition": (_C, True), "far_recognition_cancel": (_C, True), "far_recognition_mission_end": (_C, True),
    "far_recognition_poll": (_C, False), "far_recognition_submit": (_C, True), "far_recognition_zone": (_C, True),
    # control: cusp and live
    "cusp_holds": (_C, False), "cusp_monitor": (_C, False), "cusp_standing": (_C, False),
    "cusp_heading_motion": (_C, False), "live_mission_ready": (_C, False), "live_mission_start": (_C, False),
    "live_abort": (_C, True),
    "operator_check": (_C, False),  # the operator's answer to a confirmation request (4d-2b-1; the console in 4e-2)
    # the real play compensation's gate: the vehicle side's confirmed standstill (plan 2026-12-12-real-play-compensation
    # section 6, PR-1b); absent, the gate never moves
    "play_standing": (_C, True),
    # records and displays
    "path_record": (_R, False), "write_paths": (_R, False), "record_json": (_R, False), "save_npz": (_R, False),
    # stage B2a (docs/plans/2026-12-10-insert-depth-lidar-check.md): the last scan, its odometry and (simulation)
    # truth pose -- a mixed record, the real implementation fills truth with None (B3); read only with the check on
    "insert_depth_last_scan": (_C, True),
    "warn": (_R, True),  # transport plan PR-b: an accuracy shortfall shown and recorded (the real loop's warning)
    "save_capture": (_R, False), "dump_tracking": (_R, False), "path_stats": (_R, False), "echo": (_R, False),
    "show_path": (_R, False), "add_path_display": (_R, False), "set_inset": (_R, False),
    "set_inset_estimate": (_R, False), "set_inset_status": (_R, False), "snapshot": (_R, False),
    # clocks
    "now_s": (_K, False), "wall": (_K, False), "time_module": (_K, False), "world": (_K, False),
    # evaluation
    "truth_rear": (_E, True), "truth_relative_yaw": (_E, False), "slam_error": (_E, False),
    "insertion_measured": (_E, False), "record_capture_evaluation": (_E, False), "adoption_truth": (_E, True),
    "truth_obstacles": (_E, False),  # conditional control: the real truck plans on the grid (core refuses otherwise)
    # human (4d-2b), fallback, tests, simulation objects
    "pallet_z": (_H, False),
    # lift-height surfaces (docs/plans/2026-12-03-lift-height-surfaces.md): read only on a raised job, which phase 1
    # refuses on any live mission before any of these -- the real truck's always has a baseline, so it stops at
    # surface_unsupported:live first (surface_unsupported:real_recognised is the core's second guard); the stand sample and the
    # tips and surface evidence are the truck's own measurements, the clearances and the contacts are simulation
    # geometry, the delivered tilt a judgement from truth like pallet_z
    "stand_sample": (_C, False), "tips_outside_face_m": (_C, False), "surface_evidence": (_C, False),
    "insert_sweep_clearance_m": (_S, False), "fork_pocket_clearance_m": (_S, False), "fork_load_state": (_S, False),
    "pallet_tilt_rad": (_H, False),
    # A2b (docs/plans/2026-12-04-lift-height-a2b-perception.md 2.3): the chassis roll/pitch window of a raised slam
    # job's near capture -- the truck's own IMU reading (an Isaac pose in simulation); raised jobs never run live
    "raised_tilt_window": (_C, False),
    # 17-a (docs/plans/2026-12-08-real-raised-surface-17a.md 1.5): the real loop's wheel stand for the stand-and-lift and
    # its run-time check before the insert (absent: no check)
    "raise_stand": (_C, False), "raise_insert_wait": (_C, True),
    "drop_overhang_m": (_C, True),  # docs/plans/2026-12-17-raised-drop.md 4 (absent: not asked)
    "truth_speed": (_F, True), "truth_velocity": (_F, False), "truth_yaw_rate": (_F, False),
    "test_recovery_blocked": (_T, True), "test_return_correction_drops": (_T, True),
    "stage": (_S, False), "export_scene": (_S, False),
}

_PASS = (HookClass.CONTROL, HookClass.RECORD, HookClass.CLOCK)
_FORBIDDEN = (HookClass.HUMAN, HookClass.FALLBACK, HookClass.SIM_ONLY)


def _unjudgeable(*_args, **_kwargs):
    return None


class FailClosedHooks:
    """The real truck's hooks under the contract (4d-2a). Reads: an audited control, record or clock name from the
    wrapped object (an absent optional one is absent here too; an absent required one is a violation); an evaluation
    name answers None and never reads the wrapped object; a test tool is absent; anything else raises
    ``TruthAccessViolation``. Writes go to the wrapped object, registered names only."""

    __slots__ = ("_base",)

    def __init__(self, base):
        object.__setattr__(self, "_base", base)

    def __getattr__(self, name: str):
        spec = HOOKS.get(name)
        if spec is None:
            raise TruthAccessViolation(f"unregistered hook {name!r}")
        cls, optional = spec
        if cls is HookClass.EVAL:
            return _unjudgeable
        if cls is HookClass.TEST:
            raise AttributeError(name)  # absent: the core's getattr(..., None) takes its default
        if cls in _FORBIDDEN:
            raise TruthAccessViolation(f"{cls.value} hook {name!r}")
        base = object.__getattribute__(self, "_base")
        try:
            return getattr(base, name)
        except AttributeError:
            if optional:
                raise
            raise TruthAccessViolation(f"required hook {name!r} missing") from None

    def __setattr__(self, name: str, value) -> None:
        spec = HOOKS.get(name)
        if spec is None or spec[0] not in _PASS:
            raise TruthAccessViolation(f"hook {name!r} cannot be set on the real truck")
        setattr(object.__getattribute__(self, "_base"), name, value)


def fail_closed_hooks(base) -> FailClosedHooks:
    return FailClosedHooks(base)
