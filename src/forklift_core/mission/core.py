"""The mission core (M-a, docs/plans/2026-10-15-m-a-mission-core.md), moved out of the Isaac runner one
slice at a time.

Slice 1: the phase transition and the known-pallet bookkeeping it carries (``transition`` /
``known_transition``, until 2026-10-15 closures in ``sim/isaac/run_transport.py``). The core shares the
runner's dictionaries (``state``, ``obstacle``, ``slam``, ``pocket``) and its ``paths`` / ``trackers``, and
reaches what has not moved yet through ``hooks``:

- ``echo(text)``, ``record_json(value)``: the runner's console line;
- ``snapshot(label)``: the video still at a transition (recording only);
- ``require(condition, reason)``: the runner's refusal (a RuntimeError);
- ``control_correction()``, ``known_pallet(rect, r_fix_m, event)``: obstacle-layer helpers;
- ``slam_odom_base()``, ``slam_error()``: the odometry pose for a hold, and the hold's error record
  (estimate minus truth -- recorded, not decided on);
- ``fork_blades()``: the fork blades from the chassis model, read when a withdrawal is certified.

Slice 2: the follower's time limit, the arrival transitions other than a perception observe, the lift target's
ramp (``MissionState.lift_command``) and the timed transitions (``tracking_limit`` / ``arrive`` /
``lift_and_timers``, until 2026-10-15 inline in the runner's loop). ``near`` is the runner's near-tracking
record (None without it); ``options`` carries ``near_tracking_stop_at``, ``d7_docking``, the ``dwells`` and
``safety_stops`` schedules and ``home_rear`` (the scenario's start). More hooks:

- ``insertion_measured()``, ``truth_relative_yaw()``, ``pallet_z()``, ``lift_position()``, ``truth_rear()``:
  simulation truth (the plan's ``SimTruth`` list) -- the loop's samples of this tick, read when called;
- ``dock_at_delivery_straight(t)``, ``slam_rear(t)``: the D7 docking at the delivery straight and the control
  pose it may have moved.

Slice 3a: the executed travel leg planned on the live grid when transport or return starts, and the stand while
a blocked-path replan waits (``live_leg``). Its planners and grid are ports (``plan_transport_leg``,
``plan_return_leg``, ``grid_world``, ``grid_kwargs``, ``return_turnaround_kwargs`` -- the recorded ones when the
boundary is recorded), the planning deadline's wall clock is ``wall()`` (the core never reads it itself, plan
D1), the path record and ``paths.json`` are ``path_record(path)`` / ``write_paths()``, and ``arm_docking()`` arms
the delivery docking. ``options`` adds ``grid_planning``, ``return_turnaround``, ``planner_config``,
``travel_config``, ``scenario`` and ``return_to_pose``.

Slice 3b: one tick of the obstacle permission while a path is followed (``permission``): re-projection after a
correction change, the permission's limit and its diagnostics dump (``save_npz(name, **arrays)``), the docking
straight and the pocket check's answer, the path-blocked count, the N9 silence stop, the speed cap and the
blocked/no-progress watch. Truth: ``truth_speed()``, ``truth_rear()``, ``truth_velocity()`` (the standing test
without SLAM), ``lift_position()`` (the pocket check's lift). ``options`` adds ``obstacle_act``, ``pocket_check``
and ``mid_still_decel_mps2``.

Slice 3c: stop, replan, resume once the truck has stood blocked or a replan is forced (``blocked_replan``),
statement for statement with the runner's names bound to hooks: the releases (``release_and_carry``,
``release_after_backoff``, ``slam_rear``), the planners (``plan_observation_leg``, ``plan_transport``,
``plan_return_leg``, ``transport_replan``, ``final_straight_prefix``), the recovery helpers (``find_escape``,
``escape_leg``, ``realign_active``, ``realign_install``, ``apply_tracker_profile``) and the runner's pure
``same_path`` / ``path_stats``. ``MissionState.next_candidate_index`` is the observation candidate cursor the
replan advances. ``options`` adds ``pickup_bounds``, ``mission_stages``, ``observation_waypoints`` and the
backoff/escape constants. The truth evaluation of the stopping volume stays in the runner (plan D3).

The bodies are the runner's, statement for statement: moving them changes no decision.
"""

from __future__ import annotations

import hashlib
import json
import math
import time
import dataclasses
from collections import deque
from dataclasses import asdict, dataclass, replace
from types import SimpleNamespace

import numpy as np

from forklift_core import determinism
from forklift_core.control import RearAxlePathTracker, TrackerConfig
from forklift_core.plant.kinematics import AckermannKinematics
from forklift_core.plant.real_vehicle import STEERING_BACKLASH_RAD, DriveRefusal
from forklift_core.plant.real_play import condition_of
from forklift_core.plant.steer_push import slew_start
from forklift_core.control.steering_play import SteeringPlayLearner
from forklift_core.safety.truth_access import SafetySpeed, TruthAccessViolation
from forklift_core.control import cusp_stall as CUSP_STALL
from forklift_core.mission.baseline import start_digest

from forklift_core.mission.cargo import APPROACH_GAP_M, CargoState, on_the_seat
from forklift_core.safety.pallet_permit import RECOGNISED_MARGIN_M
from forklift_core.mission.commands import MissionCommands, Pause
from forklift_core.mission.insert_follow import INSERT_LOOKAHEAD_M, JUMP_LIMIT, JUMP_WAIT_S, SIDE_ANSWERS, fork_side_m
from forklift_core.control.speed_chain import creep, slew_cap_stop
from forklift_core.mission.targets import Pose as TargetPose
from forklift_core.mission.targets import TargetsBook
from forklift_core.mission.state import MissionState
from forklift_core.mission.scene_replan import SceneReplan, SceneReplanConfig
from forklift_core.mission import bottom_deck_legs
from forklift_core.mission import second_near as SECOND_NEAR
from forklift_core.mission import adoption_zone as ADOPTION
from forklift_core.mission import lift_plan as LIFT_PLAN
from forklift_core.mission.stand_window import StandWindow
from forklift_core.perception import bottom_deck_evidence, bottom_deck_permit
from forklift_core.perception import near_inheritance as NEAR_INHERIT
from forklift_core.perception import support_frame as SUPPORT_FRAME
from forklift_core.perception.bottom_deck_evidence import BottomDeckTarget
from forklift_core.perception.pocket_detector import DetectorParams, ExpectedSite
from forklift_core.localization.scan_docking import laser_points
from forklift_core.localization.slam_pose import compose, invert
from forklift_core.planning import other_pallets
from forklift_core.planning import PlanResult, Rectangle, collision_free_pose
from forklift_core.planning.pallet_mission import SearchBudget, failed_plan_reason
from forklift_core.planning import Pose2D as PlanningPose

ENTRY_RADIUS_M = 3.0  # --occupied-dumps: the transport's entry, the rear axle this near the destination

__all__ = ["MissionCore"]


def rollout_callback_spec(config, start) -> dict:
    """The request descriptor of a dry-run callback (``Trace.callback_spec``, M-a1 replay plan 3.4): the follower
    settings and the start pose it rolls a straight out with. redraw_docking's closures and
    redraw_docking_traced's dry configs describe themselves the same way."""
    return {"kind": "bicycle_rollout", "config": asdict(config), "start": [float(v) for v in np.ravel(start)]}


OBSERVE_END_STAND_S = 3.0  # plan 2026-10-24-leg-end-budget-stands O1: a final-goal stand outside the loose bounds
# docs/plans/2026-11-13-k1-near-loose-arrival.md 2.1: the narrow near-leg bounds give way to the common ones when less
# than C2's wait, the arrival's second and a second of margin are left before the leg's time limit
NEAR_LOOSE_DEADLINE_MARGIN_S = OBSERVE_END_STAND_S + 1.0 + 1.0
STALL_REPLANS = 2  # the stall replans per mission (transport and return; #117's R2 band reads the same count)
REAL_PROGRESS_WARN_PHASES = ("transport", "return_home")  # #23 C2 (lead 2026-12-07): progress judgements warn here on the real core
COVERED_GAP_S = 1.0  # a scan with a beam or two between two without any does not end the stand
PROGRESS_LIMIT_S = 60.0  # work time without a metre nearer (near the pallet on the real core: TRACKING_GOES_ON_M)
BLOCKED_SHOWN_S = 5.0  # a shorter stand before a blocked way is not told
TRACKING_GOES_ON_M = 0.05  # nearer by this in a stretch of the time limit: a slow approach or insert, not a standing one
CLEAR_OUT_BUDGET_M = 1.0  # plan D4b: the most a cancelled truck backs out to where the next preparation can start
CLEAR_OUT_MARGIN_M = 0.08  # its end: clear with the arrival and tracking tolerances (0.03 + 0.008 + 0.02 rad x 1.66 m)
OBSERVE_BACKOFF_LIMIT_M = 0.30  # plan 2026-10-26-observe-start-backoff B3: the most a start backoff goes


def moved_slot_props(prepared_destination, world) -> list:
    """docs/plans/2026-10-27-return-start-withdraw-extension.md R5: ``world``'s slot-stage props (its untagged props and
    its @slot props; the @search ones left out) with the @slot ones moved by T = ``world``'s destination o
    ``prepared_destination``^-1 -- the anchors were made once, from the destination at the preparation, and a release
    moves only the destination."""
    from forklift_core.planning.pallet_mission import SEARCH_TAG, SLOT_TAG

    then_, now_ = prepared_destination, world.destination
    move = compose((float(now_.x_m), float(now_.y_m), float(now_.yaw_rad)),
                   invert((float(then_.x_m), float(then_.y_m), float(then_.yaw_rad))))
    props = []
    for p_ in world.props:
        if p_.asset.uri.endswith(SEARCH_TAG):
            continue
        if p_.asset.uri.endswith(SLOT_TAG):
            r_ = p_.rectangle
            x_, y_, yaw_ = compose(move, (float(r_.x_m), float(r_.y_m), float(r_.yaw_rad)))
            p_ = replace(p_, rectangle=replace(r_, x_m=x_, y_m=y_, yaw_rad=yaw_))
        props.append(p_)
    return props


def blocked_by(plan) -> str:
    """What a failed leg's reason begins with: the pallets in its way, none: nothing (docs/plans/2026-12-17-other-
    pallets-as-obstacles.md)."""
    names = (getattr(plan, "other_pallets", None) or {}).get("blocking")
    return f"blocked_by_pallet:{','.join(names)}:" if names else ""


def named_failure(plan) -> str:
    return f"{blocked_by(plan)}{plan.status}"


def out_of_time(plan) -> bool:
    """A failed leg whose search ended with its time, not with no way (docs/plans/
    2026-12-17-standing-detour-second-try.md 2.1)."""
    return plan.status == "timeout" or bool((getattr(plan, "other_pallets", None) or {}).get("out_of_time"))


def boxed_backoff_kwargs(options) -> dict:
    """F2'' (docs/plans/2026-11-02-return-start-backoff-boxed.md D1): the boxed-start backoff for the same calls as the
    return-start backoff; none unless on, so the calls are as before (a record from before the option: off)."""
    return {"return_start_backoff_boxed": True} if getattr(options, "return_start_backoff_boxed", False) else {}


def note_return_backoff(state: dict, where: str, record: dict | None, adopted: bool) -> None:
    """docs/plans/2026-10-27-return-start-withdraw-extension.md R6: a return-start backoff attempt a plan came back
    with -- taken or refused (no advice, clipped, no return from its end), installed or not."""
    if record is None:
        return
    entry = {"where": where, "advice_m": record.get("advice_m"), "length_m": record.get("length_m"),
             "status": record.get("status"), "adopted": bool(adopted)}
    # F2'' (docs/plans/2026-11-02-return-start-backoff-boxed.md D5): its trigger and check, only when it made them
    entry.update({k: record[k] for k in ("trigger", "check", "end_search_attempts") if k in record})
    state.setdefault("return_start_backoffs", []).append(entry)


def failed_plan_record(result) -> dict:
    """A failed release replan's own record (docs/validation/2026-10-31-riib-default-batch2.md ③b): its status, the
    search ladder it tried (``search_attempts``) and the exit-prefix / start-backoff records it carries -- the run ends
    on it before any path record could keep them."""
    record = {"status": result.status,
              "search_attempts": [list(a) for a in (getattr(result, "search_attempts", None) or ())]}
    for field_ in ("exit_prefix", "start_backoff"):
        if getattr(result, field_, None) is not None:
            record[field_] = getattr(result, field_)
    return record


def note_trace_backoffs(state: dict, where: str, trace, success: bool) -> None:
    """R6: the mission plan's backoff attempts from its trace (its return_home entries; a tight replan adds a second);
    the last one is adopted when the plan was."""
    entries = [e for e in (trace or ()) if e.get("stage") == "return_home"]
    for i, e in enumerate(entries):
        if "start_backoff" in e:
            note_return_backoff(state, where, e["start_backoff"],
                                success and i == len(entries) - 1 and e.get("status") == "success")
OBSERVE_BACKOFF_STEP_M = 0.01  # its advice's step
OBSERVE_BACKOFF_PAD_M = 0.03  # past the advice: the backoff tracker's 0.01 m end tolerance and the advice's step
CLEAR_OUT_STEP_M = 0.05  # a final check that fails at the end backs out this much more (within the budget)
RECOVERY_PHASE_LIMIT_S = 20.0
MANUAL_GROUND_HOLD_S = 1.0  # plan D14: the manual ground verdict holds this long before the reverse opens
ALIGN_HEADING_RAD = 0.02  # plan D14: the straight reverse's heading tolerance to the pocket axis  # plan D4: each recovery phase's work-clock limit
RECOVERY_LOWER_MIN_S = 1.0  # the lowered verdict is read after this much of recover_lower (the lift ramps down first)
# docs/plans/2026-12-18-swing-creep.md: with ``real_swing_creep`` on, the real truck's transport / return_home creep while
# the steering swings is halved down to this floor (a creep already below it is kept; a picked smaller floor left a
# cusp stall the 2 s / 1 cm watch would end, Codex plan round 2)
SWING_CREEP_FLOOR_MPS = 0.015
SWING_CREEP_END_M = 0.05  # a leg's last 5 cm are not halved: the cusp watch's reach and the end window (real_cusp)


def steering_room(payload: dict, drop: bool = False) -> bool:
    """Whether a ``leg`` job's searches first try with steering room (PlannerConfig.margin_ratio), as asked; ``drop``
    takes the try out, so the job plans as without the option."""
    found = False

    def bare(c):
        nonlocal found
        if getattr(c, "margin_ratio", None) is None:
            return c
        found = True
        return replace(c, margin_ratio=None)
    for args_, kwargs_ in (("args", "kwargs"), ("tight_args", "tight_kwargs")):
        if args_ not in payload:
            continue
        asked = tuple(bare(v) for v in payload[args_]), {k: bare(v) for k, v in payload[kwargs_].items()}
        if drop:
            payload[args_], payload[kwargs_] = asked
    return found and not drop


def slam_may_drive(slam: dict) -> bool:
    """SLAM lets the truck move: the tracker past warming up and, with the gyro heading, a standstill bias found
    (gyro-heading plan G2 (A) D2: no drive before the first bias, on every path)."""
    gyro = slam.get("gyro")
    return slam["tracker"].may_drive() and (gyro is None or gyro.get("bias") is not None)


# the real insert end's re-check: how far the standing truck may have settled back (short of the goal along the
# insertion) beyond the arrival tolerance (6a-2b, provisional until the S10 field run); sideways and past the goal the
# tolerance holds as it is
REAL_INSERT_SETTLE_M = 0.002


@dataclass
class RecoveryPath:
    """A recovery's retrace (plan D4): rear-axle poses, all reversing."""

    poses: np.ndarray
    directions: np.ndarray
    curvatures_inv_m: np.ndarray
    length_m: float
    status: str = "recovery"
    success: bool = True
    expanded_nodes: int = 0  # the fields path_record reads (Codex 6b impl round 1 P2-7)


_HELD = object()  # a hold basis entry that no estimate is: every estimate counts as found under the hold


def apply_tracker_profile_to(trackers: dict, profile) -> None:
    """The ``--tracker-profile`` followers (M-a1 slice 6e: a module function, because the runner applies it
    to the first followers before the core exists and the core to the ones it installs later)."""
    # The 2026-09-21 G2 baseline had no cusp or overshoot tolerances and
    # stopped observation at 8 mm (git show 6f9fb82:sim/isaac/run_transport.py).
    if profile != "20260921":
        return
    for name, tracker in trackers.items():
        tracker.config = replace(
            tracker.config,
            cusp_position_tolerance_m=None,
            cusp_yaw_tolerance_rad=None,
            cusp_brake_window_m=None,
            overshoot_tolerance_m=None,
            position_tolerance_m=0.008,
            # Nor the cusp heading hold (fix A / A'): with no cusp tolerance it would hold
            # between 0.03 and 0.08 rad (Codex A' design review 1).
            cusp_heading_pending_rad=None,
        )
        if name == "observe":
            # It also judged observation stops at 0.03 rad (P3 is newer).
            tracker.config = replace(tracker.config, yaw_tolerance_rad=0.03)


def record_tracker_configs_in(state: dict, trackers: dict) -> None:
    """Every tracker's full settings as built (G2 rerun plan, 2026-10-01) -- state the near-field contract
    reads back (M-a1 slice 6e: a module function for the same reason)."""
    state.setdefault("tracker_configs", {}).update(
        {name: asdict(tracker.config) for name, tracker in trackers.items()}
    )


# Plan 2026-10-22 task A: the near capture's candidates must lie this close to the planned pickup. The far->near
# estimate shift over every ws1 record is at most 0.121 m (yaw 0.033 rad) and aisle_out's nearest straddling pattern
# sat 0.353 m from the pallet: 0.20 m keeps the pallet and leaves that pattern out at the largest shift seen.
NEAR_EXPECTED_RADIUS_M = 0.20
NEAR_EXPECTED_AXIS_RAD = math.radians(15.0)
# Plan 2026-10-22 task C (user decision 2026-10-22): the check-off near lower waiver needs the far detector's own pallet
# within this of the adopted far estimate, and the near candidate within this of the expected site.
NEAR_WAIVER_RADIUS_M = 0.15
NEAR_WAIVER_AXIS_RAD = math.radians(15.0)
# M-a3c (R11): a pause that moved the truck more than this from where it stopped (the docking straight was checked
# from there) -- a stop that holds stays well inside it (the stop detector's 12 mm/s mean over 0.2 s).
PAUSE_MOVED_M = 0.01
PAUSE_MOVED_RAD = 0.01
# M-a3 (E3): a stop not seen standing this long after it began is reported as not_stopped.
NOT_STOPPED_S = 10.0
# R7: a lift or lower resumes only with the lift near the target held since the stop. Provisional: a loaded lift
# sags about 2.8 mm below its target in Isaac (ma3_p_tr); real sensor noise is set at the vehicle readiness gate.
LIFT_RESUME_TOL_M = 0.01


def _finite_or_none(value):
    """A record value: None for a missing or infinite one (the run record is strict JSON)."""
    if value is None:
        return None
    value = float(value)
    return value if math.isfinite(value) else None


def _finite(value):
    """value with every non-finite float replaced by None (dicts, lists and tuples gone through), for a record that is
    written without NaN."""
    if isinstance(value, float):
        return value if math.isfinite(value) else None
    if isinstance(value, dict):
        return {k: _finite(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [_finite(v) for v in value]
    return value


def _refused_degenerate(result):
    """The docking result as refused by degenerate at every start (the sim-only round-1 injection, line2 robustness
    V3b): no goal, no correction; the starts' poses and details kept."""
    fields = dict(accepted=False, reason="start_rejected:degenerate", goal_estimate=None, relative_rear=None,
                  correction=None, starts=tuple((False, "degenerate", q) for _ok, _why, q in result.starts))
    if dataclasses.is_dataclass(result):
        return replace(result, **fields)
    return SimpleNamespace(**{**vars(result), **fields})


def ticks_for(seconds: float, dt: float) -> int:
    """A time window as a count of control ticks of length ``dt`` (sim-to-real plan 2026-11-18 PR 2): the core's
    windows were tick counts at 120 Hz; Isaac (dt = 1/120) keeps every count it had (1 s -> 120, 0.30 s -> 36), the
    real truck's 50 Hz loop gets the same times."""
    return int(round(float(seconds) / float(dt)))


def c_hold_travel_m(plan) -> float:
    """10b-3b: the travel a C mission makes under the SLAM hold before the lift -- its approach and insert."""
    return float(sum(float(getattr(getattr(plan, name, None), "length_m", 0.0) or 0.0)
                     for name in ("approach", "insert")))


class MissionCore:
    def __init__(self, ms: MissionState, *, state: dict, obstacle: dict | None, slam: dict | None, pocket: dict,
                 paths: dict, trackers: dict, geometry, settings: dict, pallet_geometry, hooks: SimpleNamespace,
                 near: dict | None = None, options: SimpleNamespace | None = None):
        self.ms = ms
        self.state = state
        self.obstacle = obstacle
        self.slam = slam
        self.pocket = pocket
        self.paths = paths
        self.trackers = trackers
        self.geometry = geometry
        self.settings = settings
        self.pallet_geometry = pallet_geometry
        self.hooks = hooks
        self.near = near
        self.options = options
        self._kinematics = None  # made on first use (property below): an old setup's options carry none
        self._refusal = None  # sim-to-real 4a' D3: a latched kinematic refusal (the real kinematics only)
        self.refusal_events: list = []
        # M-a3: the mission lifecycle and its commands (docs/plans/2026-10-16-m-a3-mission-commands.md E1) --
        # outside every container the replay compares; a run without commands only ever submits once.
        self.targets = TargetsBook()  # M-a4: the pallets and destinations a submit names (plan D7)
        self.slam_releases = 0  # every SLAM release the core made (the targets list's correction version)
        # Plan 2026-10-28-adoption-zone-check: the pallets put down while the current SLAM hold stands -- their put-down
        # snapshots are that hold's estimates and go with its end release; cleared at every release.
        self.put_downs_in_hold: set = set()
        self.in_hold = False  # set by hold_slam, cleared by release_slam (the only hold and release sites)
        self.commands = MissionCommands(self.targets)
        self.last_permission: tuple | None = None  # (allowed, why) of the latest permission or watch (E8)
        # Real-time plan D8 (docs/plans/2026-10-17-realtime-sim.md): a real-time run hands the long plans to a
        # worker (the runner sets ``jobs``); a batch run leaves it None and plans in the tick, as before.
        self.jobs = None
        self.pending: SimpleNamespace | None = None  # the plan being waited for
        self.release_replan_needed: dict | None = None  # a discarded release replan to ask again when running
        # transport plan PR-b 3 (real_transport_core): a plan waiting for the planning grid of the applied correction
        # (``site``, ``submit(t, rear)``, ``undo()``) and the first need's time of the wait it belongs to
        self.grid_need = None
        # transport plan PR-b 4+0: the stop replan asked from the measured pose (``stop_replan``) and the mission's count
        self.stop_need: dict | None = None
        self.stop_replans_used = 0
        self.stop_replans_at: list = []  # (phase, x, y) of each charged one
        # 8.1 follow-up (docs/plans/2026-12-07-real-blocked-replan.md): the blocked replans' count, the accumulated
        # occupied hold, the last blocked need's close (the next waits BLOCKED_RETRY_S) and the final goal hold's key
        self.blocked_replans_used = 0
        self._blocked_acc: dict | None = None
        self._blocked_retry_s = None
        self._goal_hold_key = None
        self.endpoint_stop_t = None  # transport plan PR-b 1: the tick a final goal miss stopped the wheels on
        self.withdraw_length_m = None  # PR-b 1: the planned withdraw's length (the checks keep it)
        self.settled_at = None  # PR-b 1: the operator's settled confirmation, its check (2) asked from it
        self.placed_pallet = None  # PR-b 1: where the pallet was put down (pose, correction, time)
        self.lift_plan_spent = None  # 17-a: the job's raised plan is over (``_spend_lift_plan``)
        self.lower_nudge = None  # {"goal_m", "way"}: the operator's last step while lowering onto a support
        # PR-b 1 (Codex PR-b round 7): a taken check held to the first DRIVE that moves its stage (``withdraw_guard``)
        self.withdraw_guard: dict | None = None
        self._moving_carry: float | None = None  # a re-ask inside a grid plan's wait keeps the motion watch's start
        self.grid_since: float | None = None
        self._asking = None  # the grid need being submitted now (its pending plan keeps it for a correction re-ask)
        self.observe_failed_needed: dict | None = None  # a discarded re-observation plan (live) to ask again
        self.capture_live = None  # D9c: the capture running over control ticks
        self.observation_live = None  # D9c: a finished capture's observation, handled on the next tick
        self.far_leg_recaptures = 0  # a live far stop captured again after its leg ended (plan 2026-10-22 T1 (A) 3)
        self.capture_acquired_s: float | None = None  # D9c: its acquisition time, for the plan it asks
        self.prepare_attempts = 0  # persistent console plan D2: the current submit's preparation requests
        # 10b-2 (docs/plans/2026-12-06-recognition-bc-open.md): the adopted mission's kind -- "A" the operator's map
        # pose, "B" a recognition registration's approach-only mission (ends at the C stop, approach_stopped)
        self.mission_kind = "A"
        self.b_plan: dict | None = None  # B's adopted straight, warnings and lens distance (the record's)
        # 3b-1 (docs/design/2026-12-22-b-stop-replan-late-hold.md): the B request's inputs a stop replan asks again, and
        # whether one was taken (the transmit sweep then keeps to the confirmed area alone)
        self.b_request: dict | None = None
        self.b_replanned = False
        self.c_plan: dict | None = None  # 10b-3b: C's frozen region (c_region), outline and plan inputs
        self._geometry_outside_c = None  # 10b-3b: the assembly's geometry while a C mission's runs
        self.b_preview: dict | None = None  # the last B plan refused outside the confirmed area (its hash, poses)
        self.baseline = None  # persistent console plan D2: the mission-owned state before a live session's first mission
        self.record_start_digest = False  # use case U21 on Isaac: digest the mission-owned state at each start
        self.start_digest = None  # this mission's start digest (taken by the live end into the mission's records)
        self.end_release_due: dict | None = None  # plan D1 step 4: an end release waiting for the truck to stand
        self.hold_basis: dict | None = None  # the estimates a SLAM hold began with (those stay map estimates)
        self.fresh_depth_wait: tuple | None = None  # (since, acquisition stamp): an async near build's first frame
        # Persistent console plan D5a: the fork relation and the load, the session's (a batch run updates it too,
        # but only a live run reads it -- core.baseline is set there alone).
        self.cargo = CargoState()
        self.cargo.assume_trace_valid = not bool(getattr(options, "real_vehicle", False))  # 4d-2b-1
        self.cargo.field_recovery = bool(getattr(options, "real_vehicle", False))  # 4d-2b-2 (lead decision 1, 2)
        self.field_recovery: dict | None = None  # 4d-2b-2: the open field recovery (real truck)
        self._field_recovery_serial = 0
        self._relocalize_serial = 0
        self.s10_stop = None  # design 2026-11-19-known-pallet-start 3: the S10 control stop asked, until it is read
        self._last_pose_hold = None  # 4d-2b-2: (pallet, hold by its release count) a carried pallet's last pose is in
        self._operator = {"serial": 0, "request": None, "answer": None, "motion_since": None,  # 4d-2b-1
                          "motion_key": None}
        self._recovery_install_gen = None  # plan D4: the commands generation the retrace was installed under
        self.recent_odom: list = []  # plan D4b: the last 3 m of odometry rear poses (live), every 0.02 m
        self.recent_steps: list = []  # whether the step arriving at each of them went forward
        self.recent_forward = True  # the direction of the last motion
        self.clear_out_used_m = 0.0  # the back-out budget spent
        # Plan D14: the event hold tolerance a live runner gives (a callable: loaded or not, as of now); None in a
        # batch run, whose first pause keeps the measured latch the replay gate records.
        self.lift_hold_tolerance = None
        # Plan D11: the return turnaround's correction drops, per phase -- a mission's (the baseline restores it at each
        # mission's start; a pause or a resume keeps it, Codex impl round 1 P2), outside the shared live_leg drop
        # limit; at RETURN_CORRECTION_FALLBACK that return is planned in the tick as before.
        self.return_correction_drops: dict = {}
        # Plan D5 6c: a loaded mission's start wait (the mission's: the baseline clears it), and the loaded lift's
        # (sag, tolerance) a live runner gives -- the measured lift must be at the carry target less the sag, within
        # the tolerance, before the truck drives.
        self.loaded_wait: dict | None = None
        self.loaded_lift_band: tuple | None = None
        # The scene-mode replan device (docs/plans/2026-10-23-scene-replan.md): one request at a time ahead of the
        # follower; its records are the mission's (state["scene_replans"], made at the first request -- a run without
        # one keeps its state as it was), its budget reset at each mission's end.
        given_kinematics_ = getattr(options, "kinematics", None)
        self.scene_replan = SceneReplan(None, SceneReplanConfig(
            # docs/plans/2026-10-27-escape-presteer.md D2; off (and an options object from before it): as before
            escape_presteer=getattr(options, "escape_presteer", "off") == "on",
            # docs/plans/2026-11-17-goal-band-and-cusp-retry.md B; off (and an options object from before it): as before
            retry_blocked_triggers=("cusp_pose",) if getattr(options, "cusp_replan_retry", "off") == "on" else (),
            # sim-to-real 4a' D1: a given (real) kinematics' presteer tolerance, in its own steering angle
            **({"presteer_tolerance_rad": given_kinematics_.presteer_threshold_rad}
               if given_kinematics_ is not None else {})))
        # Plan 2026-10-24-goal-creep-stall G2: the final goal's creep watch (a mission's own: CORE_FIELDS).
        self.goal_creep_watch = {"key": None, "last_t": None, "window": [], "latched": False}
        # docs/plans/2026-10-26-observe-start-backoff.md B4/B8: the first far observation's start backoff in progress and
        # the observe leg serials that backed off in this mission (a mission's own: CORE_FIELDS); the tick its guard
        # stopped it on (the command assembly's hold).
        self.observe_backoff: dict | None = None
        self.observe_backoff_used: list = []
        self._observe_backoff_stop_t = None
        self.scene_mail = None  # the device's plan answer: ("ok", result) | ("ok_fail", status) | ("dropped", why)
        self.scene_raised = False  # a request raised in this tick's follower: the rest of the tick stands
        self.permit_stop_since = None  # P6: the held zero limit's stretch {since_s, last_s, key} or None
        self.permit_stop_raised_key = None  # P6: the (phase, tracker) a request was raised on
        self.permit_stop_spent = False  # P6: the trigger's budget spent this mission
        self.scene_escape: dict | None = None  # the escape prefix driven for a request
        self.scene_correction: dict = {}  # the largest SLAM correction contribution on the current gear leg

    def known_transition(self, from_phase: str, next_phase: str, t: float) -> None:
        """Known pallets across the mission (plan v10 D5)."""
        from forklift_core.perception.known_obstacles import fork_pocket_gaps, invert_pose
        from forklift_core.perception.obstacle_grid import compose as grid_compose

        obstacle, state, hooks, geometry = self.obstacle, self.state, self.hooks, self.geometry
        layer_ = obstacle["layer"]
        rear_ = obstacle.get("control_rear")
        if next_phase == "lift":
            # The pallet is on the forks now (the loaded outline covers it). Keep
            # where perception put it relative to the truck: at the drop that is
            # the delivered pallet's pose (fork geometry, no new observation).
            est_ = obstacle.get("pickup_estimate")
            if est_ is not None and rear_ is not None:
                obstacle["pallet_rel"] = grid_compose(invert_pose(rear_), (est_.x_m, est_.y_m, est_.yaw_rad))
            layer_.known = []
            state.setdefault("known_pallets", []).append({"event": "lifted", "time_s": t})
        if next_phase == "withdraw" and layer_.known_config.get("withdraw_mode", "certified") != "certified":
            # Interim (user, 2026-10-08): the gate's b_w 12.9 mm + e_w 8.4 mm + the checker's
            # 18.5 mm side width exceed the 35.6 mm smallest blade-to-pocket gap measured (all at
            # 0.29 m fork spacing; re-measured before "certified" returns), so the certificate
            # cannot hold. The withdrawal runs as before v10 (no permission,
            # the planned straight); the delivered pallet joins the permission where the
            # withdrawal stops, re-fixed at b_w + e_w_full (the measured release error and
            # four-corner drift to the stop).
            if obstacle.get("pallet_rel") is not None and rear_ is not None:
                obstacle["delivered_pending"] = (grid_compose(rear_, obstacle["pallet_rel"]), self.control_correction(),
                                                 float(obstacle.get("last_stamp", t)))
            state.setdefault("known_pallets", []).append({"event": "withdraw_uncertified", "time_s": t})
        elif next_phase == "withdraw":
            # No recognised pallet or control pose: nothing to certify against -- refuse
            # rather than back out uncertified (Codex stage-1 P1-5).
            hooks.require(obstacle.get("pallet_rel") is not None and rear_ is not None,
                          "withdraw_not_certified:no_pallet_estimate")
            rel_ = obstacle["pallet_rel"]
            kp_ = layer_.known_config
            r_fix_ = kp_.get("b_w_m") if kp_.get("b_w_m") is not None else kp_.get("r_fix_pickup_m", 0.05)
            self.known_pallet(grid_compose(rear_, rel_), r_fix_, "delivered")
            blades_ = hooks.fork_blades()
            pg_ = self.pallet_geometry
            centre_ = sum(abs(y0 + y1) / 2 for _, _, y0, y1 in blades_) / len(blades_)
            half_ = sum((y1 - y0) / 2 for _, _, y0, y1 in blades_) / len(blades_)
            depth_ = geometry.axle_to_fork_tip_m + geometry.pallet_depth_m / 2 - geometry.inserted_offset_m
            gaps_ = fork_pocket_gaps(
                float(rel_[1]), float(rel_[2]), blade_centre_m=centre_, blade_half_width_m=half_,
                blade_length_m=depth_, pocket_inner_m=pg_.block_widths_m[1] / 2,
                pocket_outer_m=pg_.overall_width_m / 2 - pg_.block_widths_m[0],
            )
            until_ = depth_ + 0.10 + layer_.permission.config.stopping.distance_m(self.settings["withdraw_speed_mps"])
            # The certified straight starts where the truck stands, back along its own
            # heading: measured from the planned line, the insertion's few-mm end error
            # would already break the 6 mm tracking bound (plan v10 D5 (4)).
            paths, trackers = self.paths, self.trackers
            length_ = float(paths["withdraw"].length_m)
            count_ = max(2, int(math.ceil(length_ / 0.02)) + 1)
            s_ = np.linspace(0.0, length_, count_)
            straight_ = np.column_stack((rear_[0] - s_ * math.cos(rear_[2]), rear_[1] - s_ * math.sin(rear_[2]),
                                         np.full(count_, rear_[2])))
            paths["withdraw"] = replace(paths["withdraw"], poses=straight_,
                                        directions=np.full(count_, -1, dtype=np.int8),
                                        curvatures_inv_m=np.zeros(count_))
            trackers["withdraw"] = RearAxlePathTracker(
                straight_, paths["withdraw"].directions, paths["withdraw"].curvatures_inv_m, trackers["withdraw"].config
            )
            obstacle["withdraw_line"] = (tuple(rear_), length_)
            ok_ = layer_.certify_withdrawal(paths["withdraw"].poses, layer_.parts_shape, until_, gaps_)
            state["withdraw_certificate"] = {
                "time_s": t, "gaps_m": [float(g) for g in gaps_], "b_w_m": kp_.get("b_w_m"), "e_w_m": kp_.get("e_w_m"),
                "corridor_until_m": until_, "certified": ok_,
            }
            # Uncertified: the truck does not back out of the pallet (plan v10 D5 (3)).
            hooks.require(ok_, f"withdraw_not_certified:{state['withdraw_certificate']}")
        if from_phase == "withdraw":
            layer_.end_withdrawal(now_s=float(obstacle.get("last_stamp", t)))
            pending_ = obstacle.pop("delivered_pending", None)
            if pending_ is not None:
                from forklift_core.perception.known_obstacles import KnownRect

                kp_ = layer_.known_config
                (dx_, dy_, dyaw_), corr_, released_s_ = pending_
                if kp_.get("b_w_m") is not None and kp_.get("e_w_full_m") is not None:
                    # Re-fixed where the withdrawal stops: release error + measured four-corner drift.
                    full_ = float(kp_["b_w_m"]) + float(kp_["e_w_full_m"])
                    stamp_ = float(obstacle.get("last_stamp", t))
                else:
                    # Either bound missing (Codex stage-1 3rd P1): no re-fix -- the pallet keeps
                    # ageing from the release, with the release error alone.
                    full_ = float(kp_["b_w_m"]) if kp_.get("b_w_m") is not None else float(kp_.get("r_fix_pickup_m", 0.05))
                    stamp_ = released_s_
                layer_.known = [KnownRect((dx_, dy_, geometry.pallet_depth_m, geometry.pallet_width_m, dyaw_),
                                          fix_stamp_s=stamp_, r_fix_m=full_, rho_m=None, frame_correction=corr_)]
                state.setdefault("known_pallets", []).append(
                    {"event": "delivered_after_withdraw", "time_s": stamp_, "rect": [dx_, dy_, dyaw_], "r_fix_m": full_})

    def transition(self, next_phase: str, t: float) -> None:
        ms, state, obstacle, pocket, slam, hooks = self.ms, self.state, self.obstacle, self.pocket, self.slam, self.hooks
        if (next_phase in ("recover_lower", "recover_withdraw") and self._raised_plan() is not None
                and not (self._floor_pick_real() and ms.phase not in ("lower", "withdraw", "settle"))):
            # Lift height plan 2.5: a raised job never lowers into a raised pocket -- it holds and ends instead
            self._raised_fail(t, f"recovery_from_{ms.phase}", float(hooks.lift_position()))
        if (next_phase in ("observe", "approach") and ms.phase in ("raise_pick", "insert")
                and self._raised_plan() is not None and not self._floor_pick_real()):
            # Lift height plan 2.3: a re-observation after the stand-and-lift would first lower to 0 standing; stage 1
            # has no path there (near tracking and the second near capture are refused before Isaac), so it ends
            self._raised_fail(t, f"reobserve_from_{ms.phase}", float(hooks.lift_position()))
        if (next_phase == "insert" and ms.phase != "insert"
                and getattr(self.options, "insert_depth_check", "off") != "off"):
            self._insert_depth_p0(t)  # stage B2a: the scan before the insert's first forward command
        if next_phase == "extract" and getattr(self, "_insert_redrive_done", None) is not None:
            self._insert_redrive_extract(t)  # stage B2b: the extract from where the re-driven truck stands
        if next_phase == "return_home" and self.placed_pallet is not None:
            at_ = self.placed_pallet
            at_["left_under"] = list(self._applied_now() or (0.0, 0.0, 0.0))
            state["placed_pallet"] = dict(at_)
            now_, warn_ = self.placed_pose_now(), getattr(hooks, "warn", None)
            off_, turn_ = math.hypot(now_[0] - at_["pose"][0], now_[1] - at_["pose"][1]), math.degrees(
                abs(math.remainder(now_[2] - at_["pose"][2], math.tau)))
            if warn_ is not None and (off_ > 0.05 or turn_ > 2.0):  # the correction that is kept may be a passing one
                warn_(t, "put_down_moved", {"moved_m": off_, "moved_deg": turn_})
        state["transitions"].append({"from": ms.phase, "to": next_phase, "time_s": t})
        mission_ = self.commands.mission
        self.cargo.on_transition(ms.phase, next_phase, None if mission_ is None else mission_.pallet_id)
        if obstacle is not None and obstacle["layer"].known_enabled:
            self.known_transition(ms.phase, next_phase, t)
        hooks.echo("TRANSITION " + hooks.record_json(state["transitions"][-1]))
        hooks.snapshot(ms.phase)
        if (ms.phase == "extract" and next_phase == "transport" and obstacle is not None
                and getattr(self.options, "exit_prefix_exempt", "off") == "on"):
            # docs/plans/2026-10-28-exit-prefix-extract-rules.md D1: once per extract, armed at the first permission
            # tick of the transport (after the install's arm_docking split)
            self._exit_latch = {"state": "pending", "transition_s": float(t)}
        if next_phase == "insert" and pocket["check"] is not None and not (
                self._real_vehicle() and getattr(pocket["check"], "bypass", False)):  # 5d: no depth to wait for
            # D5: one frame taken standing at the approach end before the forks
            # go in. From there the strip before the face is in view; driving in,
            # the frames erode by the speed and, close up, the strip leaves the
            # camera's view (L3c v22 seed 2: four voxels 6.5 cm before the face).
            pocket["await_still_frame"] = True
        if ms.phase == "insert" and pocket["check"] is not None:
            # The insertion is over: the depth check stops answering and the
            # pallet region is no longer waived in the grid.
            obstacle["layer"].exempt = None
            obstacle["layer"].depth_support = None
            state.setdefault("pocket_check", {}).update(pocket["check"].summary(), frames_read=pocket["frames_read"])
            pocket["check"] = None
        if (
            next_phase == "extract" and obstacle is not None and obstacle["layer"].memory is not None
            and obstacle.get("pickup_estimate") is not None
        ):
            # The pallet is the truck's now: its remembered hits around the
            # recognised estimate go (D2/D3 delta; Codex review P1 -- they kept
            # the loaded start blocked). By the estimate, never the truth.
            est_ = obstacle["pickup_estimate"]
            mem_ = obstacle["layer"].memory
            # Endpoints only, within the estimate's error (0.05 m) and the range
            # noise bound (noise_cut_m): every endpoint the pallet can have goes
            # (Codex re-review 4 P2: a -0.059 m noisy one stayed and blocked the
            # loaded start); a box beyond the 0.12 m placement margin loses only
            # its endpoints with noise below -0.01 m and keeps the rest (Codex
            # review P1).
            grow_ = 0.05 + obstacle["layer"].noise_cut_m
            gone_ = mem_.retract_endpoints(est_.x_m, est_.y_m, self.geometry.pallet_depth_m,
                                           self.geometry.pallet_width_m, est_.yaw_rad, grow_)
            obstacle.setdefault("memory_events", []).append({"time_s": t, "event": "retract_pickup", "cells": gone_,
                                                              "grow_m": grow_})
        ms.phase, ms.phase_started = next_phase, t
        state["phase"] = ms.phase
        if slam is None:
            return
        # Docking phases freeze the applied correction (plan v3.1); the next
        # travel leg waits for a stop and the release below.
        # approach: the pallet estimate was made with the correction applied at
        # the accepted capture (this same instant -- the truck stands still for
        # the capture, so no keyframe lands in between). Keep that correction
        # until extract: the docking then runs on odometry relative to what was
        # seen, and a later SLAM correction cannot slide the truck against the
        # pallet estimate (plan v3.5; S2 seed 0 on v3.4 hit a block that way).
        # A registered pallet's approach on the real truck holds from the stand for the pocket instead (follow).
        # Where the docking follows the SLAM to the insert's end, the hold begins with the lift.
        follows_ = self.docking_follows_slam()
        if ms.phase in (("lift", "lower") if follows_ else ("approach", "insert", "lower")) \
                and slam["tracker"].mode == "tracking" \
                and not (ms.phase == "approach" and self.late_approach_hold()):
            # the capture's estimate was made with this correction; an operator's map pose was not (design
            # 2026-11-19-known-pallet-start 1: it stays a map estimate at the end release)
            self.hold_slam(t, held_frame_pallet=not self.operator_target())
            slam["holds"].append(
                {"phase": ms.phase, "time_s": t, "event": "hold", "error": hooks.slam_error()}
            )
        elif ms.phase == "transport" or (ms.phase == "settle" and not self._raised_settle_on()):
            slam["pending_release"] = ms.phase
            slam["release_wait_from"] = t

    def _remaining_m(self, phase):
        """The follower's distance left in ``phase`` for the published state; None without a follower there."""
        remaining = getattr(self.trackers.get(phase) if phase is not None else None, "remaining_to_goal_m", None)
        return None if remaining is None else float(remaining())

    def tracking_limit(self, t: float) -> float:
        """The follower's time limit in the current phase: three times the path time at the tracker's own speed
        caps (length / cruise when there are none), plus 10 s; standing by design is not slowness."""
        ms, options = self.ms, self.options
        limit = max(30.0, 3 * self.trackers[ms.phase].nominal_duration_s() + 10)
        if options.dwells is not None and ms.phase == "approach":
            limit += options.dwells.held_s(t)  # plan D8b: standing by design is not slowness
        if options.safety_stops is not None and ms.phase == "approach":
            limit += options.safety_stops.held_s(t)  # plan D8 S4a-1 ⓪: the scheduled stops
        return limit

    def arrive(self, t: float, tracking) -> SimpleNamespace:
        """The follower arrived in a phase other than a perception observe (whose capture is still the
        runner's). ``stop`` ends the mission loop; ``rear`` is the control pose re-read when a D7 docking
        retry released the correction this tick (the runner's ``rear`` takes it), else None."""
        ms, state, slam, hooks, geometry, near = self.ms, self.state, self.slam, self.hooks, self.geometry, self.near
        transition = self.transition
        rear = None
        if ms.phase == "recover_withdraw":
            # plan D4: backed out; the live mission ends cancelled through the next start's check (D4b)
            self.finish_cancel(t, self.cargo.last_rear)
            return SimpleNamespace(stop=False, rear=rear)
        if ms.phase == "clear_out":
            self.clear_out_arrived(t, self.cargo.last_rear)  # plan D4b: the final check, or 0.05 m more
            return SimpleNamespace(stop=False, rear=rear)
        if ms.phase == "approach" and self.mission_kind == "B":
            # 10b-2: B's approach ends at the C stop -- no insert; the runner ends the mission done/approach_only_done
            state["b_approach"] = {**state.get("b_approach", {}), "arrival": {
                "time_s": float(t), "position_error_m": float(tracking.position_error_m),
                "yaw_error_rad": float(tracking.yaw_error_rad)}}
            transition("approach_stopped", t)
            return SimpleNamespace(stop=True, rear=rear)
        if ms.phase == "approach":
            if near is not None and self.options.near_tracking_stop_at == "insert":
                # Plan D8 S4a-1: approach only -- end where the insertion would start.
                state["near_tracking"]["outcome"] = "stopped_at_insert"
                state["near_tracking"]["arrival"] = {
                    "time_s": t,
                    "position_error_m": tracking.position_error_m,
                    "yaw_error_rad": tracking.yaw_error_rad,
                }
                transition("near_tracking_stopped", t)
                return SimpleNamespace(stop=True, rear=rear)
            if self.adoption_check_on():
                # Plan 2026-10-28-adoption-zone-check: the planned pickup the forks go to, and under near tracking
                # the tracker's latest target too (the insertion follows the tracked pockets).
                self.adoption_check("insert", self.pocket["planning_pickup"])
                latest_ = getattr((near or {}).get("tracker"), "latest", None)
                if latest_ is not None:
                    site_, target_ = self.tracked_target(latest_)
                    self.adoption_check("insert_tracked", target_, raw=site_)
            if self.bottom_deck_on():
                # Plan 2026-10-19 task 3: the side evidence permits this insertion only when it read present and
                # was taken of the pallet the near capture now targets (the planned pickup: where the forks go).
                # structure (plan 2026-10-27 section 2.1 g): present or absent on both faces.
                pickup_ = self.pocket["planning_pickup"]
                deck_ = state.setdefault("bottom_deck", {})
                shape_ = self.pallet_geometry.geometry_version
                at_ = {"target": [pickup_.x_m, pickup_.y_m, pickup_.yaw_rad], "shape": shape_}
                record_ = deck_.get("record")  # kept as JSON (BottomDeckRecord.to_record)
                refusal_ = bottom_deck_permit.insert_refusal(
                    None if record_ is None else bottom_deck_permit.BottomDeckRecord.from_record(record_),
                    (pickup_.x_m, pickup_.y_m), pickup_.yaw_rad, shape_, mode=self.bottom_deck_mode())
                if refusal_ is not None:
                    deck_["refused"] = {"reason": refusal_, "time_s": t, **at_}
                    state["mission_result"] = "bottom_deck_refused"
                    transition("bottom_deck_refused", t)
                    return SimpleNamespace(stop=True, rear=rear)
                deck_["permitted"] = {"time_s": t, **at_}
            # a known start inserts only under a check built from its first frame (design 2026-11-19 2; Codex 4a P2)
            if (self.operator_target() and getattr(self.options, "pocket_check", False)
                    and self.pocket.get("check") is None):
                hooks.require(False, "pocket_check_missing_at_insert")  # no hook call on any other arrival
            raised_ = self._raised_plan()
            if self._floor_pick_real():
                pass  # raised drop 4: only the drop is raised -- this pick is a floor one
            elif raised_ is not None and self._real_vehicle():
                # 17-a (docs/plans/2026-12-08-real-raised-surface-17a.md 1.4): the real truck runs a raised pick of an
                # operator-registered pallet (A) put on the floor; the support evidence is recorded only (17-b)
                hooks.require(self.mission_kind not in ("B", "C"), "surface_unsupported:real_recognised")
                self._real_surface_evidence(t, raised_)
            elif raised_ is not None:
                # Lift height plan 2.5 / 0: stage 1 runs raised jobs in batch on the simulator only (the runner refuses
                # them before Isaac; this is the core's own stop should one reach a live mission)
                hooks.require(self.baseline is None, "surface_unsupported:live")
                # Lift height plan 3.3: any mission with a surface above the floor proves, at this common entry to
                # the insertion, that the adopted pallet sits on the expected support (no new call on a floor job).
                why_ = hooks.surface_evidence()
                hooks.require(why_ is None, f"surface:{why_}")
            if raised_ is not None and not self._floor_pick_real():
                if raised_.pick_m > 0.0:
                    transition("raise_pick", t)  # plan 2.3: stand at the approach end and lift to the pick surface
                    return SimpleNamespace(stop=False, rear=rear)
                self._insert_clearance_or_fail(t, float(hooks.lift_position()))
            if self.mission_kind == "C" and self._real_vehicle():
                # 10b-3b-2 (R2, plan 3b-2 items 1 and 5): the stand proved first (the tracker's arrival does not stop
                # an applied DRIVE before its MCU expiry), then the loop's check -- the hold, c_region, the measured
                # fit -- with cargo still free: a refusal here ends ``cancelled`` from that stand
                if self.slam is not None and not self.slam.get("stop_now"):
                    return SimpleNamespace(stop=False, rear=rear, wait="c_transition_stand")
                why_c = hooks.c_transition_check(t)
                if why_c is not None and str(why_c).startswith("wait:"):
                    return SimpleNamespace(stop=False, rear=rear, wait=str(why_c)[5:])
                if why_c is not None:
                    self.commands.terminate("cancelled", t, str(why_c))
                    return SimpleNamespace(stop=False, rear=rear)
                tip_ = (state.get("c_mission") or {}).get("transition", {}).get("tip_depth_m")
                self.cargo.insert_start_depth = None if tip_ is None else float(tip_)  # R6
            if self.mission_kind == "C" and self.obstacle is not None:
                # 10b-3b: the exemption opens with the insert; its new serial makes every installed layer result
                # stale, so the wheels stay at 0 until the snapshot with this region is installed
                self.obstacle["layer"].exempt = tuple(float(v) for v in self.c_plan["region"])
                state.setdefault("c_mission", {})["exempt_opened_s"] = float(t)
            transition("insert", t)
        elif ms.phase == "insert":
            if self._real_vehicle():
                held_ = self._real_insert_end(t)
                if held_ == "wait":
                    # the insert (and D5) go on; the loop's output waits with wheels 0 (Codex 4c impl P1-7)
                    return SimpleNamespace(stop=False, rear=rear, wait="insert_end_stand")
                if held_ is not None:
                    self.commands.terminate("recovery_required", t, f"insert_end:{held_}")
                    return SimpleNamespace(stop=False, rear=rear)
            state["insertion_error"] = {
                "position_m": tracking.position_error_m,
                "yaw_rad": tracking.yaw_error_rad,
            }
            # What the forks actually reach, not the planned target.
            state["insertion_measured"] = hooks.insertion_measured()
            if near is not None:
                # Plan D8 S4a-2 ⑤: why the insertion ended; insertion_error keeps its
                # meaning (the follower against the path end).
                arrival_ = near.get("arrival") or {"reason": "path", "time_s": t}
                state["near_tracking"]["insert_arrival"] = {
                    **arrival_,
                    "last_tick": near["ticks"][-1] if near["ticks"] else None,
                    "insertion_measured": state["insertion_measured"],
                }
            # Insertion-axis yaw against the true pallet (fork axis
            # along the pallet x axis either way round).
            relative_yaw = hooks.truth_relative_yaw()
            state["insertion_truth_yaw_rad"] = None if relative_yaw is None else float(  # 4d-2a: None = unjudgeable
                math.atan2(math.sin(2 * relative_yaw), math.cos(2 * relative_yaw)) / 2
            )
            if slam is not None:
                state["slam_error_insert_end"] = hooks.slam_error()
            if getattr(self.options, "insert_depth_check", "off") != "off":
                # stage B2a: observe only -- recorded and warned, the lift as today; B2b (redrive): a shortfall
                # installs a straight to the goal and the insert goes on (this tick's command is the arrival's 0)
                if self._insert_depth_end(t) == "redrive":
                    return SimpleNamespace(stop=False, rear=rear)
            transition("lift", t)
        elif ms.phase == "extract":
            transition("transport", t)
        elif ms.phase == "transport":
            if slam is not None and slam["docking"]["status"] == "armed":
                self.dock_at_delivery_straight(t)
                if self.options.d7_docking:
                    # A (b) retry may have released the correction: this
                    # tick's pose and control record follow (Codex D7c impl P2-3).
                    rear = hooks.slam_rear(t)
                    hooks.set_rear(rear)  # the runner's closures (grid_kwargs, ...) read its rear (Codex slice-3 P2)
                    slam["control"][-1][1:4] = rear.tolist()
            elif self.real_transport_core() and self.jobs is not None:
                # transport plan PR-b 1 (1): the withdraw from where the truck stopped, checked before the lower
                if self._drop_overhang_wait(t):  # raised drop 4: asked first, before that check's grid wait starts
                    return SimpleNamespace(stop=False, rear=rear, wait="drop_overhang")
                self._withdraw_ask(t, hooks.rear(), "before_lower")
            else:
                if self._drop_overhang_wait(t):
                    return SimpleNamespace(stop=False, rear=rear, wait="drop_overhang")
                transition("lower", t)
        elif ms.phase == "withdraw":
            raised_ = self._raised_plan()
            if raised_ is not None and raised_.drop_m > 0.0 and not self._real_vehicle():
                self._raised_withdraw_watch(raised_, t)  # plan 2.4: the last tick too, before the forks are free
            transition("settle", t)
        elif ms.phase == "return_home":
            transition("home_settle", t)
        return SimpleNamespace(stop=False, rear=rear)

    def _insert_depth_scan(self, t: float):
        """Stage B2a: the runner's last scan if it was acquired within one scan period at or before ``t``, else None;
        and the hook's snapshot (odometry now, the laser mount, the period)."""
        snap = self.hooks.insert_depth_last_scan()
        scan = snap.get("scan")
        if scan is None or not (0.0 <= float(t) - float(scan["stamp_s"]) <= float(snap["period_s"]) + 1e-6):
            return None, snap
        return scan, snap

    def _insert_depth_p0(self, t: float) -> None:
        """Stage B2a (docs/plans/2026-12-10-insert-depth-lidar-check.md): at the transition into the insert, ``P0`` --
        the last scan within one scan period -- and the rear axle at its acquisition in the map (the control rear now
        less the odometry's motion since that scan)."""
        # an error here is the check's, never the insertion's (Codex B2a review P2): unmeasured, the insert as today
        try:
            scan, snap = self._insert_depth_scan(t)
            if scan is None:
                self._insert_depth = {"p0": None, "reason": "no_p0"}
                return
            from forklift_core.localization.insert_depth import _compose, _inverse

            rear_now = tuple(float(v) for v in self.hooks.rear())
            back = _compose(_inverse(tuple(snap["odom_now"])), tuple(scan["odom_rear"]))
            self._insert_depth = {"p0": scan, "p0_map_rear": _compose(rear_now, back), "mount": tuple(snap["mount"]),
                                  "transition_s": float(t)}
        except Exception as exc:  # noqa: BLE001 -- any failure of the observation
            self._insert_depth = {"p0": None, "reason": f"error: {type(exc).__name__}"}

    def _insert_depth_end(self, t: float) -> None:
        """Stage B2a: at the insert arrival, the end scan (the last within one scan period, before the lift's ramp),
        the observe-only verdict, its record and warning. Nothing else changes: any error in it -- the import, the
        match, the record line -- is the check's, and the lift goes on (Codex B2a impl review 2 P2)."""
        rows = self.state.get("insert_depth") or []
        before = len(rows)
        try:
            return self._insert_depth_observe_end(t)
        except Exception as exc:  # noqa: BLE001 -- any failure of the observation
            held_, self._insert_depth = getattr(self, "_insert_depth", None), None
            if held_ and held_.get("redrives") and getattr(self, "_insert_redrive_done", None) is None:
                # a re-drive already driven: the extract is still re-made from where the truck stands
                self._insert_redrive_done = {"line": held_["line"], "remaining_m": held_.get("last_remaining")}
            if len(self.state.get("insert_depth") or []) == before:
                self.state.setdefault("insert_depth", []).append(
                    {"time_s": float(t), "verdict": "unmeasured", "reason": f"error: {type(exc).__name__}"})
        return None

    def _insert_depth_observe_end(self, t: float):
        from forklift_core.localization.insert_depth import is_candidate, observe_insertion

        held, self._insert_depth = getattr(self, "_insert_depth", None) or {"p0": None, "reason": "no_p0"}, None
        near_arrival = (self.near.get("arrival") or {}) if self.near is not None else {}
        reason = str(near_arrival.get("reason", "path"))
        row = {"time_s": float(t), "arrival_reason": reason,
               "insertion_measured": self.state.get("insertion_measured")}
        redrive_mode = getattr(self.options, "insert_depth_check", "off") == "redrive"
        try:  # as at P0: an error is the check's, the lift as today (Codex B2a review P2)
            scan, snap = self._insert_depth_scan(t)
            if held["p0"] is None or scan is None:
                row.update(verdict="unmeasured", reason=held.get("reason") if held["p0"] is None else "no_end_scan")
            else:
                p0 = held["p0"]
                # B2b: every check of one insertion against the goal and line as installed before any re-drive
                line = held.setdefault("line", [tuple(float(v) for v in self.paths["insert"].poses[i]) for i in (0, -1)])
                goal = line[1]
                redrives = int(held.get("redrives", 0)) if redrive_mode else None
                if redrive_mode:
                    row["redrive_index"] = redrives
                row.update(observe_insertion(
                    p0["points"], scan["points"], p0_odom=tuple(p0["odom_rear"]), end_odom=tuple(scan["odom_rear"]),
                    arrival_odom=tuple(snap["odom_now"]), p0_map_rear=held["p0_map_rear"], goal=goal,
                    mount=held["mount"], p0_tilt=tuple(p0["tilt"]), end_tilt=tuple(scan["tilt"]),
                    candidate=is_candidate("path_end" if reason == "path" else reason),
                    truth={"p0_rear": p0.get("truth_rear"), "end_rear": scan.get("truth_rear")},
                    redrives=redrives, prior=held.get("prior")))
                row.update(p0_stamp_s=float(p0["stamp_s"]), end_stamp_s=float(scan["stamp_s"]),
                           p0_scan_id=p0.get("scan_id"), end_scan_id=scan.get("scan_id"),
                           p0_map_rear=list(held["p0_map_rear"]), goal=list(goal))
                if row.get("remaining_m") is not None:
                    held["last_remaining"] = float(row["remaining_m"])
                if row.get("verdict") == "redrive":
                    installed = self._insert_redrive_install(t, float(row["segment_m"]), line)
                    row["redrive"] = installed
                    if installed.get("installed"):
                        held["redrives"] = redrives + 1
                        held["prior"] = {"end_odom": tuple(scan["odom_rear"]), "laser_rel": tuple(row["laser_rel"])}
                        self._insert_depth = held  # the same P0 for the next arrival's check
                    else:
                        row.update(verdict="short", reason="off_line")
        except Exception as exc:  # noqa: BLE001 -- any failure of the observation
            self._insert_depth = None
            row.update(verdict="unmeasured", reason=f"error: {type(exc).__name__}")
        if redrive_mode and held.get("redrives") and row.get("verdict") != "redrive":
            # the extract after the lift starts where the re-driven truck stands (Codex B2b plan review 2-3), whatever
            # this check read (Codex B2b impl review 1 P1): the pallet's protrusion from this check's remaining depth
            # if it measured one, else the last measured (before the re-drive, an upper bound: a re-drive only drives
            # forward)
            measured_ = row.get("remaining_m") if row.get("verdict") in ("ok", "short", "not_candidate") else None
            self._insert_redrive_done = {"line": held["line"],
                                         "remaining_m": held.get("last_remaining") if measured_ is None else measured_}
        self.state.setdefault("insert_depth", []).append(row)
        decision = "redrive" if row["verdict"] == "redrive" else None
        try:  # the line and the warning record the decision, never change it (Codex B2b impl review 2 P1)
            self.hooks.echo("INSERT_DEPTH " + self.hooks.record_json(row))
            warn_ = getattr(self.hooks, "warn", None)
            if warn_ is not None and row["verdict"] in ("would_redrive", "unmeasured", "short", "redrive"):
                warn_(t, f"insert_depth_{row['verdict']}", {k: row.get(k) for k in (
                    "reason", "remaining_m", "remaining_least_m", "segment_m", "arrival_reason")}, key="insert_depth")
        except Exception:  # noqa: BLE001
            if decision is None:
                raise  # B2a's guard: unmeasured row, the lift as with the check off
        return decision

    def insert_redriving(self) -> bool:
        """Stage B2b: a re-drive is installed in this insertion (the runner adds the body and carriage contacts)."""
        held = getattr(self, "_insert_depth", None)
        return self.ms.phase == "insert" and bool(held) and int(held.get("redrives", 0)) > 0

    INSERT_REDRIVE_LATERAL_M = 0.05  # the near re-draw's box (Codex v3.7 P1); its heading box is the option's
    INSERT_REDRIVE_MIN_M = 0.01  # a re-drive is at least 15 mm - 5 mm long

    def _insert_redrive_install(self, t: float, segment: float, line) -> dict:
        """Stage B2b: the straight from the truck's projection on the original insert line, ``segment`` along the
        goal heading, judged against that line (``straight_from_pose``'s lateral and heading box) -- prepared, then
        installed with a new follower of the insert follower's config, the paths record and display as an in-phase
        replan; ``installed`` False (nothing replaced) when the truck is outside the box."""
        from forklift_core.planning.pallet_mission import straight_from_pose

        start, goal = line
        rear = tuple(float(v) for v in self.hooks.rear())
        u = (math.cos(start[2]), math.sin(start[2]))
        along = (rear[0] - start[0]) * u[0] + (rear[1] - start[1]) * u[1]
        end = (start[0] + (along + segment) * u[0], start[1] + (along + segment) * u[1], start[2])
        straight, offsets = straight_from_pose(
            PlanningPose(*rear), PlanningPose(*start), PlanningPose(*end), max_lateral_m=self.INSERT_REDRIVE_LATERAL_M,
            max_yaw_rad=float(getattr(self.options, "near_capture_box_yaw_rad", 0.05)),
            min_length_m=self.INSERT_REDRIVE_MIN_M)
        record = {"installed": straight is not None, "offsets": offsets, "time_s": float(t)}
        if straight is None:
            return record
        tracker = RearAxlePathTracker(straight.poses, straight.directions, straight.curvatures_inv_m,
                                      self.trackers["insert"].config)
        hooks, state = self.hooks, self.state
        state.setdefault("insert_depth_paths", {}).setdefault("planned", hooks.path_record(self.paths["insert"]))
        self.paths["insert"], self.trackers["insert"] = straight, tracker
        record["path"] = hooks.path_record(straight)
        state.setdefault("paths", {})["insert"] = record["path"]
        hooks.write_paths()
        hooks.show_path(straight, "Insert", (0.2, 0.8, 0.3))
        self.ms.phase_started = t
        self.endpoint_stop_t = float(t)  # this tick's wheels a step 0, past the braking slew (Codex B2b impl review 1)
        return record

    def _insert_redrive_extract(self, t: float) -> None:
        """Stage B2b: after a re-drive the extract is the straight from the truck's projection on the original
        insert line back to the planned extracted point, checked from the truck's pose with the loaded footprint
        lengthened forward by the last measured remaining depth plus the match uncertainty (a shallow load's pallet
        stands out ahead -- Codex B2b plan review 3 P2), as the planner checks the extract on props: the obstacles
        with the planner's clearance. Not clear: the run ends ``extract_connection``
        before any reverse (Codex B2b plan review 2 P2)."""
        from forklift_core.localization.insert_depth import MATCH_UNCERTAINTY_M
        from forklift_core.planning.geometry import Footprint, collision_free_path

        done, self._insert_redrive_done = self._insert_redrive_done, None
        hooks, state, options = self.hooks, self.state, self.options
        start, goal = done["line"]
        rear = tuple(float(v) for v in hooks.rear())
        u = (math.cos(goal[2]), math.sin(goal[2]))
        along = (rear[0] - goal[0]) * u[0] + (rear[1] - goal[1]) * u[1]
        begin = np.array([goal[0] + along * u[0], goal[1] + along * u[1]])
        end = np.asarray(self.paths["extract"].poses[-1], dtype=float)
        count = max(1, math.ceil(float(np.hypot(*(end[:2] - begin))) / 0.04))
        xy = begin + np.linspace(0.0, 1.0, count + 1)[:, None] * (end[:2] - begin)
        poses = np.column_stack((xy, np.full(count + 1, goal[2])))
        extra = max(float(done["remaining_m"] or 0.0), 0.0) + MATCH_UNCERTAINTY_M
        nominal = self.geometry.loaded_footprint
        footprint = Footprint(float(nominal.front_m) + extra, float(nominal.rear_m), float(nominal.half_width_m))
        checked = np.vstack((np.asarray(rear, dtype=float)[None, :], poses))
        # the planner's extract check in a scene run on props (the runner refuses redrive with the grid, the factory's
        # pickup bounds and runtime-added boxes -- Codex B2b impl review 1 P2); swept from the truck's pose
        clear = collision_free_path(checked, hooks.truth_obstacles(), footprint, options.scenario.bounds,
                                    margin_m=float(options.planner_config.clearance_m), max_step_m=0.04)
        state["insert_depth_extract"] = {"time_s": float(t), "clear": bool(clear), "nose_extra_m": extra,
                                         "start": list(rear), "length_m": float(np.hypot(*(end[:2] - begin)))}
        hooks.require(clear, "extract_connection")
        directions = -np.ones(count + 1, dtype=np.int8)
        path = PlanResult(True, "success", poses, directions, np.zeros(count + 1), float(np.hypot(*(end[:2] - begin))), 0)
        self.trackers["extract"] = RearAxlePathTracker(path.poses, path.directions, path.curvatures_inv_m,
                                                       self.trackers["extract"].config)
        self.paths["extract"] = path
        state.setdefault("paths", {})["extract"] = hooks.path_record(path)
        hooks.write_paths()
        hooks.show_path(path, "Extract", (0.9, 0.5, 0.1))

    def _withdraw_ask(self, t: float, rear, stage: str, newer_than=None) -> None:
        """Transport plan PR-b 1: the withdraw straight from where the truck stands -- back along its own heading, the
        planned length -- asked of the planning worker on the planning grid (the grid wait's rules: one wait from the
        first need, ``GRID_WAIT_S``, a correction drop re-asked). ``stage``: ``before_lower`` (1, the forks still
        under the load) or ``after_settled`` (2, on a grid holding a scan taken after the confirmation,
        ``newer_than``)."""
        paths, hooks = self.paths, self.hooks
        length_ = float(self.withdraw_length_m if self.withdraw_length_m is not None else paths["withdraw"].length_m)
        self.withdraw_length_m = length_

        def submit_(t_, rear_):
            payload = self._withdraw_payload(rear_, stage, length_)
            newest_ = getattr(hooks, "grid_newest_s", None)
            # the floor this very ask waited for: a retry's own (newer than the scans a blocked check was judged on)
            asked_ = newer_than if self._asking is None else getattr(self._asking, "newer_than", newer_than)
            self._request("withdraw", "withdraw", payload, t_, rear_, self._applied_now(),
                          ctx={"stage": stage, "newer_than": asked_, "length_m": length_,
                               "grid_newest_s": None if newest_ is None else newest_()})
        self._ask("withdraw", submit_, lambda: None, t, rear, newer_than=newer_than)

    def _withdraw_payload(self, rear_, stage: str, length_m: float) -> dict:
        """The withdraw check's input from ``rear_`` on the planning grid as it is now: the straight back along the
        heading (the unloaded footprint, the slot props) and, before the lower (1), the outline the pallet will be put
        down in (Codex PR-b round 4 P1)."""
        slam, options, hooks = self.slam, self.options, self.hooks
        sc_ = options.scenario if slam is None else slam.get("transport_scenario", options.scenario)
        world_ = hooks.grid_world(sc_)
        payload = {"start": PlanningPose(float(rear_[0]), float(rear_[1]), float(rear_[2])),
                   "length_m": float(length_m),
                   "obstacles": [p_.rectangle for p_ in moved_slot_props(options.scenario.destination, world_)],
                   "footprint": self.geometry.unloaded_footprint, "bounds": world_.bounds,
                   "clearance_m": float(options.planner_config.clearance_m),
                   "occupancy": hooks.grid_kwargs(None).get("occupancy")}
        if getattr(world_, "others", None) is not None:  # the pallets that are not the target (plan 2026-12-17)
            payload["others"] = world_.others
        if stage == "before_lower":
            payload["pallet"] = {"pose": [float(v) for v in self._pallet_at(rear_)[0]],
                                 "length_m": float(self.geometry.pallet_depth_m),
                                 "width_m": float(self.geometry.pallet_width_m)}
        return payload

    WITHDRAW_POSE_LATERAL_M = 0.01  # check (2): sideways shift against the put-down pallet allowed (axle and fork tips)
    WITHDRAW_POSE_YAW_RAD = 0.02  # and its turn (Codex PR-b round 5 P1-2: the forks are in the pockets)

    def _withdraw_recheck(self, p, value: dict, rear, start=None) -> dict:
        """A passed check taken only if it still holds now (Codex PR-b rounds 5-6), judged at ``rear`` -- where the
        truck stands at the adoption, not where it was asked: the same check on the grid of the adoption (a scan
        installed since the submit may block the straight or the outline), and after the put-down the truck still
        where it put the pallet down -- turned or shifted against it (odometry, each pose with its own correction), a
        straight along its heading would drag the forks in the pockets: ``pose_changed``. A pass gives the straight
        made from ``rear`` (the one installed); either way the newest scan of the grid it was judged on is kept
        (``recheck_grid_newest_s``: a retry waits for a newer one). ``start``: the straight checked from there instead
        (the withdraw guard: the installed one, the path the tracker follows -- Codex PR-b round 9 P2-1); the pose
        change is judged at ``rear`` either way."""
        from forklift_core.planning.pallet_mission import PlanResult, withdraw_from_stop

        stage = p.ctx["stage"]
        rear_ = tuple(float(v) for v in rear)
        newest_ = getattr(self.hooks, "grid_newest_s", None)
        seen_ = {"rechecked": True, "recheck_grid_newest_s": None if newest_ is None else newest_()}
        placed_ = self.placed_pallet
        if stage == "after_settled" and placed_ is not None:
            then_ = compose(invert(tuple(placed_["applied"])), tuple(placed_["rear"]))
            now_ = compose(invert(tuple(self._applied_now() or (0.0, 0.0, 0.0))), rear_)
            dx_, dy_, dyaw_ = compose(invert(then_), now_)
            # sideways at the rear axle and at the fork tips (Codex PR-b round 6: the two together grow along the forks)
            tip_ = dy_ + float(self.geometry.axle_to_fork_tip_m) * math.sin(dyaw_)
            if (max(abs(dy_), abs(tip_)) > self.WITHDRAW_POSE_LATERAL_M
                    or abs(dyaw_) > self.WITHDRAW_POSE_YAW_RAD):
                blocked_ = PlanResult(False, "pose_changed", np.empty((0, 3)), np.empty(0, dtype=np.int8),
                                      np.empty(0), 0.0, 0)
                return {"result": blocked_, "start": list(rear_),
                        "evidence": {"cause": "pose_changed", **seen_, "shift_m": [float(dx_), float(dy_)],
                                     "turn_rad": float(dyaw_), "tip_shift_m": float(tip_)}}
        from_ = rear_ if start is None else tuple(float(v) for v in start)
        payload_ = self._withdraw_payload(from_, stage, float(p.ctx["length_m"]))
        plan_, evidence_ = withdraw_from_stop(payload_["start"], payload_["length_m"], payload_["obstacles"],
                                              payload_["footprint"], payload_["bounds"], payload_["clearance_m"],
                                              payload_["occupancy"], payload_.get("pallet"),
                                              **({"others": payload_["others"]} if "others" in payload_ else {}))
        if not plan_.success:
            return {"result": plan_, "start": list(rear_), "evidence": {**evidence_, **seen_}}
        return {**value, "result": plan_, "start": list(rear_),
                "evidence": {**dict(value.get("evidence") or {}), **evidence_, **seen_}}

    def _withdraw_finish(self, p, value, t: float, rear):
        """Transport plan PR-b 1: a checked withdraw is installed and the stage goes on (the lower after (1), the
        withdraw after (2)); a blocked one is a warning -- ``withdraw_plan_blocked`` before the lower,
        ``withdraw_blocked`` after it, the cause unattributed (the grid keeps no source of a return) -- and asked again
        on a newer grid inside the grid wait's limit (the wait kept open by ``job_hold``), then grid_wait_timeout."""
        plan, evidence = value["result"], dict(value.get("evidence") or {})
        stage = p.ctx["stage"]
        row = {"stage": stage, "time_s": float(t), "ok": bool(plan.success), "status": plan.status,
               "start": [float(v) for v in value.get("start", p.rear)], "length_m": float(p.ctx["length_m"]),
               "newer_than_s": p.ctx.get("newer_than"), "grid_newest_s": p.ctx.get("grid_newest_s"), **evidence}
        self.state.setdefault("withdraw_checks", []).append(row)
        if not plan.success:
            kind_ = "withdraw_plan_blocked" if stage == "before_lower" else "withdraw_blocked"
            warn_ = getattr(self.hooks, "warn", None)
            if warn_ is not None:
                warn_(t, kind_, {**row, "cause": evidence.get("cause", "unattributed")}, key=stage)
            # the retry waits for a scan newer than any this check was judged on (the submit's grid, the
            # adoption's recheck -- Codex PR-b round 6 P2-1) and than the stage's own floor
            seen_ = [v for v in (p.ctx.get("grid_newest_s"), evidence.get("recheck_grid_newest_s"),
                                 p.ctx.get("newer_than")) if v is not None]
            after_ = max(seen_) if seen_ else None
            need_ = p.grid
            self.grid_need = SimpleNamespace(site=need_.site, submit=need_.submit, undo=need_.undo, newer_than=after_)
            self._grid_try(t, rear)
            return
        self._install_withdraw(t, plan, stage)
        self.transition("lower" if stage == "before_lower" else "withdraw", t)
        # held until the first DRIVE that moves the stage is written (Codex PR-b round 7 P1-1/P1-2): the lift below
        # where it stands now (1), or the wheels (2) -- the loop ends it there (``withdraw_guard_written``)
        self.withdraw_guard = {"stage": stage, "phase": self.ms.phase, "checked_t": float(t),
                               "since": float(getattr(p, "first_need_s", None) or t),
                               "length_m": float(p.ctx["length_m"]), "lift_from": float(self.ms.lift_command),
                               "held": False}
        return "lowering" if stage == "before_lower" else None

    def withdraw_guard_moves(self, speed_mps: float, lift_m: float, measured_lift_m=None) -> bool:
        """Whether a written loop DRIVE moves the guarded stage (Codex PR-b round 8 P1-2): check (1)'s on the first
        that lowers the lift below where it stood at the adoption, check (2)'s on the first that moves the wheels -- a
        lift step still settling after the confirmation does not end it."""
        g_ = self.withdraw_guard
        if g_ is None:
            return False
        if g_["stage"] == "before_lower":
            # below where the forks stand, measured, as well as where they stood commanded (round 10 P1-2: a command
            # above the measured height does not lower them)
            floor_ = float(g_["lift_from"]) if measured_lift_m is None else min(float(g_["lift_from"]),
                                                                                  float(measured_lift_m))
            return float(lift_m) < floor_ - 1e-9
        return float(speed_mps) != 0.0

    def withdraw_guard_written(self, written_ns: int, seq: int) -> None:
        """The loop wrote the first DRIVE that moves the guarded stage: from here the stage runs on its own checks."""
        g_, self.withdraw_guard = self.withdraw_guard, None
        if g_ is not None:
            self.state.setdefault("withdraw_guard", []).append(
                {"stage": g_["stage"], "event": "written", "time_s": float(self.hooks.now_s()),
                 "written_ns": int(written_ns), "seq": int(seq)})

    def _withdraw_guard_tick(self, t: float, rear, paused: bool, truth_speed=0.0):
        """PR-b 1 (Codex PR-b round 7 P1-1/P1-2), each tick from the one after the adoption until the first DRIVE that
        moves the stage is written: the same check again, on this tick's grid and pose (a send deferred past the
        adoption tick, a scan installed since, a pose that drifted while a wait held). A failed one stands at a wait
        frame (the lift held where it is measured), warned once per hold, to the limit of the wait the check
        belonged to (from its first need); a pass lets the stage go on. Kept through a pause, judged when running."""
        from types import SimpleNamespace as NS

        g_ = self.withdraw_guard
        if paused:
            return NS(hold=False)
        if self.commands.status != "running" or self.ms.phase != g_["phase"]:
            self.withdraw_guard = None
            if g_["held"] and self._wait_open():
                self.commands.end_wait(t)
            return NS(hold=False)
        if g_["checked_t"] == float(t):
            return NS(hold=g_["held"])
        g_["checked_t"] = float(t)
        # the wait the check belonged to runs to the first moving DRIVE (Codex PR-b round 8 P2-1, round 9 P2-1): a
        # hold released, or an output that never went out (a grid still installing), past its limit ends
        self.hooks.require(t - float(g_["since"]) <= self.GRID_WAIT_S, "grid_wait_timeout:withdraw")
        # the stand the adoption judged holds to the first moving DRIVE (round 8 P1-1): the stop detector and the
        # measured speed, as the plan wait reads them
        speed_ = truth_speed.bound_mps if isinstance(truth_speed, SafetySpeed) else abs(float(truth_speed))
        slam_ = self.slam
        if speed_ > 0.05:  # the plan wait's 1 s motion watch runs here too (Codex PR-b round 12 P2)
            g_["moving_since"] = t if g_.get("moving_since") is None else g_["moving_since"]
            self.hooks.require(t - float(g_["moving_since"]) <= 1.0, "planning_wait_moving")
        else:
            g_["moving_since"] = None
        if (slam_ is not None and not slam_.get("stop_now")) or speed_ > 0.05:
            from forklift_core.planning.pallet_mission import PlanResult

            plan_ = PlanResult(False, "moving", np.empty((0, 3)), np.empty(0, dtype=np.int8), np.empty(0), 0.0, 0)
            evidence_ = {"cause": "moving", "speed_bound_mps": float(speed_)}
        else:
            # the installed straight is the one checked (round 9 P2-1: the path followed; replacing it each tick
            # would change the layer's path key and keep its grid installing), the pose change at this tick's pose
            p_ = NS(ctx={"stage": g_["stage"], "length_m": g_["length_m"]})
            # (1) is judged at this tick's pose (round 10 P1-1: the put-down outline goes with the truck; nothing is
            # followed before (2) installs its own straight)
            start_ = self.paths["withdraw"].poses[0] if g_["stage"] == "after_settled" else None
            value_ = self._withdraw_recheck(p_, {}, rear, start=start_)
            plan_, evidence_ = value_["result"], dict(value_.get("evidence") or {})
        if plan_.success:
            if g_["held"]:
                g_["held"] = False
                if self._wait_open():
                    self.commands.end_wait(t)
                self.state.setdefault("withdraw_guard", []).append(
                    {"stage": g_["stage"], "event": "cleared", "time_s": float(t),
                     "start": [float(v) for v in rear]})
            return NS(hold=False)
        if not g_["held"]:
            g_["held"] = True
            if not self._wait_open():
                self.commands.begin_wait(t)
            row_ = {"stage": g_["stage"], "event": "blocked", "time_s": float(t), "ok": False,
                    "status": plan_.status, "start": [float(v) for v in rear], "guard": True, **evidence_}
            self.state.setdefault("withdraw_guard", []).append(row_)
            kind_ = "withdraw_plan_blocked" if g_["stage"] == "before_lower" else "withdraw_blocked"
            warn_ = getattr(self.hooks, "warn", None)
            if warn_ is not None:
                warn_(t, kind_, {**row_, "cause": evidence_.get("cause", "unattributed")}, key=f"{g_['stage']}:guard")
        self.hooks.require(t - float(g_["since"]) <= self.GRID_WAIT_S, "grid_wait_timeout:withdraw")
        return NS(hold=True)

    def _pallet_at(self, rear) -> tuple:
        """Where the carried pallet sits with the truck at ``rear``: the pose composed with the carried pallet's pose
        relative to it (the known-pallet layer's estimate; else the nominal inserted offset straight ahead)."""
        obstacle = self.obstacle
        rel_ = None if obstacle is None else obstacle.get("pallet_rel")
        source_ = "known_pallet_estimate" if rel_ is not None else "nominal_inserted_offset"
        if rel_ is None:
            rel_ = (float(self.geometry.inserted_offset_m), 0.0, 0.0)
        return compose(tuple(float(v) for v in rear), tuple(float(v) for v in rel_)), source_

    def _spend_lift_plan(self, t: float) -> None:
        """17-a (Codex plan r2 P2-2): the job's plan is over -- the operator confirmed the pallet on the floor, or the
        forks are out from under one put on a support and down. The next job's heights are ``MapPlacement``'s, which
        gives its plan; without one the next pick is a floor one."""
        if self._raised_plan() is not None:
            spent_ = {"time_s": float(t), "mission_id": self.commands.mission_id}
            # the session keeps it (Codex 17-a impl r1 P2-3: the mission's state is cleared at its end); the mission's
            # record keeps its own copy
            self.lift_plan_spent, self.state["lift_plan_spent"] = spent_, dict(spent_)

    def _settled_down(self, t: float) -> None:
        """The operator confirmed the pallet where it is put down. On the floor the plan is over; on a support (raised
        drop 4) the forks stay at the drop height until they are out."""
        if self._raised_drop_real():
            self.lower_nudge = None  # the drive there is over: the drop height is the goal again
            warn_ = getattr(self.hooks, "warn", None)
            if warn_ is not None:
                warn_(t, "withdraw_clearance_unmeasured", {"measured_lift_m": float(self.hooks.lift_position())},
                      key=("raised", "withdraw"))
        else:
            self._spend_lift_plan(t)

    def _place_pallet(self, t: float) -> None:
        """Transport plan PR-b 1: where the pallet was put down (``_pallet_at`` the truck's pose), kept in odometry
        with the correction applied then (Codex PR-b round 4 P2-4: a pose found under a hold, re-expressed by each
        plan's own correction, whatever the release's size). Only the return's planning world reads it
        (``_placed_world``): the registered destination and the return scenario stay as they were (round 4 P2-5)."""
        rear_ = tuple(float(v) for v in self.hooks.rear())
        pose_, source_ = self._pallet_at(rear_)
        applied_ = self._applied_now() or (0.0, 0.0, 0.0)
        odom_ = compose(invert(tuple(applied_)), tuple(pose_))
        self.placed_pallet = {"pose": [float(v) for v in pose_], "pose_odom": [float(v) for v in odom_],
                              "applied": [float(v) for v in applied_], "time_s": float(t), "rear": list(rear_),
                              "source": source_}
        self.state["placed_pallet"] = dict(self.placed_pallet)

    def placed_pose_now(self):
        """Where the put-down pallet stands on the map; None: none put down on the transport core. Up to the return its
        odometry pose follows the correction applied (a pose found under a hold, the release's size whatever it is).
        From the return on it keeps the correction it left with: the later ones hold the odometry's drift since, the
        truck's and not the pallet's (mock drive 29994: 0.21 m and 7 deg off by the way home)."""
        at_ = self.placed_pallet
        if at_ is None:
            return None
        return compose(tuple(at_.get("left_under") or self._applied_now() or (0.0, 0.0, 0.0)), tuple(at_["pose_odom"]))

    def _placed_world(self, scenario_):
        """The return's planning scenario with the put-down pallet as its delivered pallet, where it stands on the map
        (transport plan PR-b 1); the scenario itself when nothing was put down on the transport core."""
        if not (self.real_transport_core() and self.placed_pallet is not None):
            return scenario_
        x_, y_, yaw_ = self.placed_pose_now()
        site_ = scenario_.destination
        return replace(scenario_, destination=replace(site_, x_m=float(x_), y_m=float(y_), yaw_rad=float(yaw_)))

    def _install_withdraw(self, t: float, plan, stage: str) -> None:
        """The checked withdraw straight as the withdraw's path and tracker (its tracker config kept)."""
        paths, trackers, state, hooks = self.paths, self.trackers, self.state, self.hooks
        paths["withdraw"] = plan
        state.setdefault("paths", {})["withdraw"] = hooks.path_record(plan)
        trackers["withdraw"] = RearAxlePathTracker(np.asarray(plan.poses, dtype=float), plan.directions,
                                                   plan.curvatures_inv_m, trackers["withdraw"].config)
        state.setdefault("withdraw_from_stop", []).append(
            {"time_s": float(t), "stage": stage, "start": [float(v) for v in plan.poses[0]],
             "length_m": float(plan.length_m)})

    def _s10_end(self, t: float) -> None:
        """S10 case A's end at the carry height (design 2026-11-19-known-pallet-start 3): the forks carry the pallet
        (the lift -> extract row of the cargo table, without the transition's obstacle memory change), the end
        recorded in the mission's ``s10_end``, a control stop signalled for this very tick (``take_s10_stop``: the
        real loop stops before its final submit -- the end alone does not zero this tick's wheels), and the mission
        ended once as recovery_required/s10_lifted; the field recovery and a relocalization follow."""
        self.cargo.confirm_lifted()
        self.state["s10_end"] = {"time_s": float(t), "lift_m": float(self.hooks.lift_position()),
                                 "pallet_source": self.state.get("planning_target_source")}
        self.s10_stop = float(t)
        self.commands.terminate("recovery_required", t, "s10_lifted")

    def take_s10_stop(self):
        """The S10 control stop asked this tick (its time), cleared as it is read; None: none asked."""
        stop, self.s10_stop = self.s10_stop, None
        return stop

    _end_miss = None  # refusal bundle 4: (mission, generation, phase, start) whose final heading miss was taken

    def _real_latched_endpoint(self) -> bool:
        """Refusal bundle 4 item 2 and docs/plans/2026-12-07-a-endpoint-warn.md 1: a real A or C mission's approach or
        insert -- their final ends take the transport core's endpoint branch after a latched heading miss (wheels 0, a
        1 s stand, ``endpoint_off_tolerance``, the arrival where it stands). B's approach-only end is its own."""
        return (self._real_vehicle() and self.mission_kind in ("A", "C") and self.ms.phase in ("approach", "insert")
                and self.slam is not None)

    def _real_insert_end(self, t: float) -> str | None:
        """The real truck's insert end (docs/design/2026-11-19-real-loop.md 2.4): "wait" until the loop's still span
        (the old wheel command settled and a fresh stop since); then the pose re-checked against the insert goal (the
        follower's arrival is latched) and D5 asked afresh at the standing pose -- a refusal reason, or None (lift)."""
        slam, pocket, hooks = self.slam, self.pocket, self.hooks
        if slam is None or not slam.get("stop_now"):
            return "wait"
        rear = np.asarray(hooks.rear(), dtype=float)
        tracker = self.trackers["insert"]
        goal = np.asarray(tracker.path_arrays()[0][-1], dtype=float)
        cfg = tracker.config
        yaw_err = math.atan2(math.sin(float(rear[2] - goal[2])), math.cos(float(rear[2] - goal[2])))
        # the arrival latches at the tracker's tolerance; the stand that follows may settle the truck back a little (the
        # HIL model drew back 0.3 mm from an arrival 8.0 mm short and failed this re-check at the same 8 mm, 6a-2b):
        # only the shortfall along the insertion gets REAL_INSERT_SETTLE_M more -- sideways or past the goal, and any
        # larger residual motion, still end the mission (Codex 6a-2b impl round 2 P2-1)
        dx, dy = float(goal[0] - rear[0]), float(goal[1] - rear[1])
        along = dx * math.cos(float(goal[2])) + dy * math.sin(float(goal[2]))  # > 0: short of the goal
        across = -dx * math.sin(float(goal[2])) + dy * math.cos(float(goal[2]))
        short_ = max(0.0, along - REAL_INSERT_SETTLE_M) if along > 0.0 else along
        if math.hypot(short_, across) > cfg.position_tolerance_m or abs(yaw_err) > cfg.yaw_tolerance_rad:
            if self.mission_kind not in ("A", "C"):
                return "pose_out_of_range"
            # 10b-3b: C keeps the settle and stand; a pose off the path end is a warning with its error recorded
            # (its physical gates are the loop's), and the lift goes on. A the same, with no fit judgement (user
            # decision 2026-12-07 (b), docs/plans/2026-12-07-a-endpoint-warn.md 3): one screen row and its record.
            row_ = {"time_s": float(t), "along_m": float(along), "across_m": float(across), "yaw_rad": float(yaw_err)}
            rec_ = self.state.setdefault("c_mission" if self.mission_kind == "C" else "a_mission", {})
            rec_["insert_end_off_target"] = row_
            if "insert_end_off_target" not in rec_.setdefault("warnings", []):
                rec_["warnings"].append("insert_end_off_target")
                if self.mission_kind == "A":
                    hooks.warn(t, "insert_end_off_target", {k: v for k, v in row_.items() if k != "time_s"})
        if self.mission_kind == "C" and self.c_plan is not None:
            # 10b-3b-2 item 4: the support at the settled stand against the lift's floor (the deck depth / 2) -- a
            # warning and the lift goes on, as A's (lead 2026-12-06; no tilt detection is a stated operating risk)
            support_ = float(self.cargo.depth(tuple(float(v) for v in rear)))
            floor_ = float(self.c_plan["deck_depth_m"]) / 2.0
            cm_ = self.state.setdefault("c_mission", {})
            cm_["support"] = {"time_s": float(t), "depth_m": support_, "floor_m": floor_}
            if support_ < floor_ and "short_of_lift_minimum" not in cm_.setdefault("warnings", []):
                cm_["warnings"].append("short_of_lift_minimum")
            # refusal bundle 4 (Codex r4 P1): the settled stand judged again before the lift -- the measured fit with
            # no envelope and, with a measured usable depth, the reach (the insert pieces' checks judged the moves)
            why_fit = hooks.c_insert_end_check(t)
            if why_fit is not None:
                return str(why_fit)
        check = pocket.get("check")
        if getattr(self.options, "pocket_check", False):
            if check is None:
                return "pocket_check_missing"
            _, why_ = check.limit(t, tuple(float(v) for v in rear), 0.0, 1, 0.0, float(hooks.lift_position()))
            if why_ != "ok":
                return f"pocket:{why_}"
        return None

    # --- raised surfaces (docs/plans/2026-12-03-lift-height-surfaces.md 2.2, 2.4, 2.5) -----------------------------
    LIFT_ARRIVAL_TOL_M = 0.002  # measured lift within this of its measured target ...
    LIFT_STILL_MPS = 0.002  # ... moving slower than this ...
    LIFT_STILL_S = 0.2  # ... for this long
    LIFTED_ABOVE_SURFACE_M = 0.06  # the lifted verdict, relative to the pick surface (the floor's is pallet_z > 0.06)
    SEATED_TOL_M = 0.008  # the seated verdict, relative to the drop surface (the floor's is |pallet_z| < 0.008)
    SEATED_TILT_RAD = math.radians(2.0)
    LOADED_SAG_PHASES = ("lift", "extract", "transport", "lower")

    def _raised_plan(self):
        """The job's lift plan when a surface is above the floor; None for a floor job or no plan (today's branch)."""
        plan_ = getattr(self.options, "lift_plan", None)
        if getattr(self, "lift_plan_spent", None) is not None:
            return None  # 17-a (Codex plan r2 P2-2): the pallet was put on the floor; a later job of this run is a floor one
        return None if plan_ is None or plan_.floor else plan_

    def _floor_pick_real(self) -> bool:
        """A real job raised only at its drop (docs/plans/2026-12-17-raised-drop.md 4): its pick is a floor one."""
        plan_ = self._raised_plan()
        return plan_ is not None and not plan_.pick_m > 0.0 and self._real_vehicle()

    def _raised_drop_real(self) -> bool:
        plan_ = self._raised_plan()
        return plan_ is not None and plan_.drop_m > 0.0 and self._real_vehicle()

    def _carry_target_m(self) -> float:
        """The carry height the lift goes to (17-a): the raised plan's, else autonomy.yaml's ``lift_target_m``."""
        plan_ = self._raised_plan()
        return float(self.settings["lift_target_m"]) if plan_ is None else float(plan_.carry_command_m)

    def _real_surface_evidence(self, t: float, plan_) -> None:
        """17-a: the real support evidence, recorded and never judged (17-b judges it)."""
        got_ = self.hooks.surface_evidence()
        self.state["surface_evidence"] = {"time_s": float(t), "state": "record_only_real", "pick_m": float(plan_.pick_m),
                                          "hook": got_}

    def _real_lift_at(self, target: float) -> bool:
        """17-a: the real arrival -- the command ramp at its final target and a fresh reading within LIFT_REACH_M (the
        floor's lifted rule; the simulator's 2 mm / 2 mm/s rule needs a finer reading than the STATE's)."""
        if abs(float(self.ms.lift_command) - float(target)) > 1e-9:
            return False
        v, _rx, _delay, usable, _lo, _hi = self._lift_read()
        return bool(usable) and abs(v - float(target)) <= self.LIFT_REACH_M

    # --- A2b: a raised slam job's perception evidence (docs/plans/2026-12-04-lift-height-a2b-perception.md) ---
    def _raised_perception(self):
        """The lift plan of a raised job that adopts the far recognition's estimate, else None (floor jobs and truth
        runs never reach anything below)."""
        plan_ = self._raised_plan()
        return (plan_ if plan_ is not None and not self._floor_pick_real()
                and getattr(self.hooks, "far_recognition", None) is not None else None)

    def _support_frame_m(self) -> float:
        """Plan 2.6: the height the near detector reads from -- the pick surface (0 on a floor pick)."""
        return float(self._raised_plan().pick_m)

    def _raised_stop(self, entry: dict, why: str = "support_unverified") -> None:
        """Plan 2.5: record the refused step and end the mission the insertion entry's way (``hooks.require``)."""
        ev_ = self.state.setdefault("support_evidence", {"near": []})
        ev_.setdefault("stops", []).append(entry)
        ev_["verdict"] = why
        self.hooks.require(False, f"surface:{why}")

    def _raised_far_adopted(self, attempt: dict, attempt_number: int, observation) -> None:
        """Plan 2.3, 2.5: a far stop's tilt over the limit ends the mission before the target is adopted; a valid one
        fixes the far reference (the used pallet centre and yaw, in odom at the stop) with the odometry generation."""
        rec_ = attempt.get("recognition") or {}
        capture_ = rec_.get("raised_capture")
        if capture_ is None:
            self._raised_stop({"far_attempt": attempt_number, "why": "no_raised_capture"})
            return
        if capture_.get("tilt_exceeded"):
            self._raised_stop({"far_attempt": attempt_number, "why": "tilt", "tilt_window": capture_.get("tilt_window")})
            return
        used_ = rec_.get("used")
        if observation.status != "valid" or not used_:
            return
        cx_, cy_ = (float(v) for v in used_["pallet_centre_m"][:2])
        ref_ = compose(capture_["odom_base"], (cx_, cy_, float(used_["insertion_yaw_rad"])))
        self.state["support_evidence"] = {
            "far_attempt": int(attempt_number), "far_ref_odom": [float(v) for v in ref_],
            "generation": int(self.slam.get("odom_generation", 0)) if self.slam is not None else 0,
            "near": [], "verdict": None}

    def _raised_near_site(self, attempt: dict, attempt_number: int) -> tuple:
        """Plan 2.3, 2.5: the near capture's tilt window (over the limit: the mission ends before detection), the
        odometry generation (changed: the far evidence is dropped) and the far reference moved into this capture's
        base_link as the expected site's centre. Returns (site, reference in base)."""
        ev_ = self.state.get("support_evidence") or {}
        window_ = self.hooks.raised_tilt_window()
        attempt["raised_tilt"] = window_
        if window_.get("exceeded"):
            self._raised_stop({"near_attempt": attempt_number, "why": "tilt", "tilt_window": window_})
        if ev_.get("far_ref_odom") is None:
            self._raised_stop({"near_attempt": attempt_number, "why": "no_far_reference"})
        generation_ = int(self.slam.get("odom_generation", 0)) if self.slam is not None else 0
        if generation_ != ev_["generation"]:
            self._raised_stop({"near_attempt": attempt_number, "why": "generation",
                               "generation": [ev_["generation"], generation_]})
        x_, y_, yaw_ = compose(invert(self.hooks.slam_odom_base()), ev_["far_ref_odom"])
        yaw_ = math.atan2(math.sin(yaw_), math.cos(yaw_))
        return ExpectedSite(x_, y_, yaw_, NEAR_EXPECTED_RADIUS_M, NEAR_EXPECTED_AXIS_RAD), (x_, y_, yaw_)

    @staticmethod
    def _raised_lift_target(plan_, phase: str) -> float:
        if phase in ("insert", "raise_pick"):
            return plan_.pick_command_m
        if phase in ("lift", "extract", "transport"):
            return plan_.carry_command_m
        if phase in ("lower", "withdraw"):
            return plan_.drop_command_m
        return 0.0

    def _lift_arrived(self, t: float, measured: float, measured_target: float, command_target: float) -> bool:
        """Both halves of a raised arrival: the command ramp has reached its final target, and the measured lift has
        stayed within LIFT_ARRIVAL_TOL_M of its measured target, slower than LIFT_STILL_MPS, for LIFT_STILL_S."""
        ms = self.ms
        key_ = [ms.phase, float(ms.phase_started)]
        st_ = self.state.get("lift_surface")
        if st_ is None or st_.get("key") != key_:
            st_ = self.state["lift_surface"] = {"key": key_, "last": None, "since": None}
        last_, st_["last"] = st_["last"], [float(t), float(measured)]
        still_ = (last_ is not None and t > last_[0]
                  and abs(measured - last_[1]) / (t - last_[0]) < self.LIFT_STILL_MPS)
        ok_ = (abs(float(ms.lift_command) - command_target) <= 1e-9
               and abs(measured - measured_target) <= self.LIFT_ARRIVAL_TOL_M and still_)
        if not ok_:
            st_["since"] = None
            return False
        if st_["since"] is None:
            st_["since"] = float(t)
        return t - st_["since"] >= self.LIFT_STILL_S - 1e-9

    def _raised_load(self, plan_, measured: float) -> str:
        """What the forks carry now (plan 2.5): ``empty``, ``loaded`` or ``unknown`` (a load transfer, or no finite
        reading). Outside the pocket (raise_pick, settle, approach, observe, and return_home, home_settle, complete
        after the drop) the forks are empty by the phase; with the
        blades in the pocket (insert, lift, extract, transport, lower, withdraw) the answer is the runner's contact
        evidence (``hooks.fork_load_state()``: the pallet touching
        the blades and no support is loaded, touching its support and not the blades is empty) -- a height match alone
        does not show who bears the pallet. Anything else is unknown."""
        phase_ = self.ms.phase
        if not math.isfinite(float(measured)):
            return "unknown"
        if phase_ in ("raise_pick", "settle", "approach", "observe", "return_home", "home_settle", "complete"):
            # outside the pocket: before the pick, and after the drop's settle (Codex A2a r2 P2-5)
            return "empty"
        if phase_ not in ("insert", "lift", "lower", "extract", "transport", "withdraw"):
            return "unknown"
        if self._real_vehicle():
            # 17-a: the real truck has no contact reading -- the cargo's load by phase and operator confirmation
            return {"none": "empty", "confirmed": "loaded"}.get(self.cargo.load, "unknown")
        state_ = self.hooks.fork_load_state()
        return state_ if state_ in ("empty", "loaded") else "unknown"

    def _raised_hold(self, plan_, measured: float):
        """(load, hold command or None): measured + the sag of what the forks carry; None when that is unknown."""
        load_ = self._raised_load(plan_, measured)
        if load_ == "unknown":
            return load_, None
        sag_ = plan_.sag_loaded_m if load_ == "loaded" else plan_.sag_empty_m
        return load_, float(measured) + float(sag_)

    def _raised_fail(self, t: float, cause: str, measured: float) -> None:
        """A raised job's failure (plan 2.5): no recover_lower into the pocket -- record the cause and the hold command
        (measured + the sag of what the forks carry), hold it, and end the run as recovery_required:<cause>. With the
        load unknown (a transfer, or no finite reading) there is no hold command: ``hold_command_m`` None tells the
        runner's end boundary to stop the simulation where it is; the command is left as it was."""
        plan_ = self._raised_plan()
        load_, hold_ = self._raised_hold(plan_, measured)
        self.state["raised_end"] = {"cause": cause, "phase": self.ms.phase, "time_s": float(t),
                                    "measured_lift_m": float(measured), "load": load_, "hold_command_m": hold_}
        if hold_ is not None:
            self.ms.lift_command = hold_
        self.hooks.require(False, f"recovery_required:{cause}")

    def raised_end_hold(self, t: float, cause: str) -> dict:
        """The runner's end boundary of a raised job (plan 2.5) for a failure the core did not end itself (a scene
        check, the loop's budget, a delivery verdict): the same record ``_raised_fail`` writes -- measured lift, the
        forks' load, the hold command or None -- without raising; a record the core already wrote is kept and
        returned. The runner applies the wheels' zero and the hold before any further physics step."""
        end_ = self.state.get("raised_end")
        if end_ is not None:
            return end_
        measured_ = float(self.hooks.lift_position())
        load_, hold_ = self._raised_hold(self._raised_plan(), measured_)
        end_ = self.state["raised_end"] = {"cause": cause, "phase": self.ms.phase, "time_s": float(t),
                                           "measured_lift_m": measured_, "load": load_, "hold_command_m": hold_,
                                           "boundary": "runner"}
        if hold_ is not None:
            self.ms.lift_command = hold_
        return end_

    RAISE_TIPS_OUTSIDE_M = 0.05  # plan 2.3: both tips this far outside the pallet face when the stand-and-lift ends

    def raise_pick_wait(self, t: float) -> bool:
        """The stand-and-lift stage (plan 2.3), each control tick: True while the truck stands for it -- the runner
        then skips the follower, the arrival and the cusp and stall counts and commands no wheel speed (the shape of
        loaded_start_wait). The lift ramps only while the stand window is open (lift_and_timers reads it); at the
        measured arrival the tips must still be outside the face, then the insertion starts. No arrival within
        |pick| / rate + 3 s holds the forks and ends recovery_required:raise_timeout."""
        plan_ = self._raised_plan()
        ms, hooks = self.ms, self.hooks
        if plan_ is None or ms.phase != "raise_pick":
            return False
        key_ = float(ms.phase_started)
        real_ = self._real_vehicle()
        st_ = self.state.get("raise_pick")
        if st_ is None or st_.get("phase_started") != key_:
            st_ = self.state["raise_pick"] = {"phase_started": key_, "open": False, "moved_out": 0}
            if not real_:
                self._raise_window = StandWindow()
        was_open_ = bool(st_["open"])
        if real_:
            # 17-a: the loop's wheel stand (the movable frames' effect over, the wheel counts still since, the
            # odometry continuous), rebuilt by the loop on any tick that skipped this call
            st_["open"] = bool(hooks.raise_stand(t))
        else:
            win_ = self._raise_window
            st_["open"] = bool(win_.update(hooks.stand_sample(t), now_s=t))
            st_["moved_out"] = int(win_.moved_out)
        measured_ = float(hooks.lift_position())
        if not math.isfinite(measured_):
            self._raised_fail(t, "lift_reading_invalid", measured_)  # before the window may move the lift
        self._stand_window_edges(t, plan_, st_, was_open_, measured_)
        if real_:
            arrived_ = self._real_lift_at(plan_.pick_command_m)
        else:
            arrived_ = self._lift_arrived(t, measured_, plan_.pick_m, plan_.pick_command_m)
        if arrived_ and st_["open"] and real_ and getattr(hooks, "raise_insert_wait", None) is not None:
            wait_ = hooks.raise_insert_wait(t)  # 17-a (Codex plan r2 P2-3): the loop's run-time check for the insert
            st_["insert_wait"] = wait_
            if wait_ is not None:
                return True
        if arrived_ and st_["open"]:
            tips_ = float(hooks.tips_outside_face_m())
            st_["end"] = {"time_s": float(t), "measured_lift_m": measured_, "tips_outside_face_m": tips_}
            if not tips_ >= self.RAISE_TIPS_OUTSIDE_M:
                self._raised_fail(t, "tips_inside_face", measured_)
            self._insert_clearance_or_fail(t, measured_)
            if self.adoption_check_on():
                self.adoption_check("insert", self.pocket["planning_pickup"])
            self.transition("insert", t)
            return False
        if real_:
            # 17-a (Codex plan r1 P1-1): the floor's real lift limit -- its timed ramp, then the reach limit -- so a host
            # rate above the board's does not end a raise the board is still making
            limit_ = self.REAL_LIFT_RAMP_S + self.LIFT_REACH_LIMIT_S + self._lift_drive_extra_s()
        else:
            limit_ = LIFT_PLAN.stage_timing(plan_.pick_command_m,
                                            float(self.settings["lift_rate_mps"])).motion_limit_s
        over_ = self._lift_over(ms.phase_started, t, limit_)
        if over_ is not None:
            self._raised_fail(t, "raise_timeout" if over_ == "timeout" else "raise_slam_stale", measured_)
        return True

    REAL_LIFT_RAMP_S = 4.5  # the real lift and lower gates open this far into the stage (lift_and_timers)
    def raised_insert_lift_lost(self, t: float) -> None:
        """17-a (Codex impl r1 P2-1, r2), the real loop's call: a fresh reading off the pick height before the
        insert's next moving frame. No stand-and-lift again (the insert stage already holds its D5 and cargo state):
        the raised failure, holding the measured height -- recovery_required:insert_lift_lost."""
        if self.ms.phase == "insert" and self._raised_plan() is not None:
            self._raised_fail(t, "insert_lift_lost", float(self.hooks.lift_position()))

    def _raised_moving_phase(self) -> bool:
        """A raised job's stage in which the lift moves: the stand-and-lift, the lift, the lowering, and the raised
        settle until the forks are down (plan 2.3, 2.4)."""
        if self._raised_plan() is None:
            return False
        if self.ms.phase in ("raise_pick", "lift", "lower"):
            return True
        return (self.ms.phase == "settle" and self._raised_settle_on()
                and (self.state.get("raised_settle") or {}).get("down_s") is None)

    def _lift_resume_mismatch(self) -> bool:
        """R7 at a resume: the lift is not where the stop held it (a raised stage: its held measurement). The lift is
        read only in a phase that checks it (a floor resume reads it in lift and lower only, as before)."""
        ms = self.ms
        if self._raised_moving_phase() and (self.state.get("raised_pause") or {}).get("phase") == ms.phase:
            measured_ = float(self.hooks.lift_position())
            return not abs(measured_ - float(self.state["raised_pause"]["measured_lift_m"])) <= LIFT_RESUME_TOL_M
        if ms.phase in ("lift", "lower"):
            return abs(float(self.hooks.lift_position()) - float(ms.lift_command)) > LIFT_RESUME_TOL_M
        return False

    RAISED_RESUME_MOVE_M = 0.01  # plan 2.3: a raised stand's resume refuses a truck moved this far ...
    RAISED_RESUME_YAW_RAD = math.radians(1.0)  # ... or turned this far since the stop

    def _raised_resume_moved(self, rear) -> bool:
        stop_ = self.commands.stop_pose
        if stop_ is None:
            return True  # no stop pose to compare with: not verified
        dyaw_ = math.atan2(math.sin(float(rear[2]) - stop_[2]), math.cos(float(rear[2]) - stop_[2]))
        return not (math.hypot(float(rear[0]) - stop_[0], float(rear[1]) - stop_[1]) <= self.RAISED_RESUME_MOVE_M
                    and abs(dyaw_) <= self.RAISED_RESUME_YAW_RAD)

    def _restart_raised_evidence(self) -> None:
        """A stop breaks the timed evidence: the measured arrival's and the withdraw permission's 0.2 s count again
        from the first sample after it (plan 2.2, 2.4)."""
        surface_ = self.state.get("lift_surface")
        if isinstance(surface_, dict):
            surface_["last"], surface_["since"] = None, None
        permit_ = self.state.get("withdraw_permit")
        if isinstance(permit_, dict):
            permit_["since"] = None

    def _reset_stand_windows(self) -> None:
        """A resumed raised stand builds its stand window anew (plan 2.3)."""
        self._raise_window, self._settle_window = StandWindow(), StandWindow()
        for key_ in ("raise_pick", "raised_settle"):
            if isinstance(self.state.get(key_), dict):
                self.state[key_]["open"] = False

    SETTLE_DOWN_M = 0.001  # plan 2.4: the raised settle ends only with the measured lift this close to 0

    # the stand window's move allowance at a blade tip: 5 mm along the ground plus 0.3 deg of yaw at the outer blade
    # corner (fork centres +-0.186 m and half a blade width: 0.25 m bounds it; the forward term L(1 - cos) is < 0.02 mm)
    STAND_SWEEP_ALLOWANCE_M = 0.005 + 0.25 * math.sin(math.radians(0.3))

    def _stand_window_edges(self, t: float, plan_, st_: dict, was_open: bool, measured: float) -> None:
        """At each opening of a stand window, before the lift may move: both tips outside the face by 0.05 m plus the
        window's move allowance (the vertical sweep is clear by the site assumption, plan 2.3). At each closing: the
        lift holds the measured height + the empty sag (the joint stops where it is, not at the last command)."""
        if st_["open"] and not was_open:
            tips_ = float(self.hooks.tips_outside_face_m())
            st_["tips_outside_face_m"] = tips_
            st_["openings"] = int(st_.get("openings", 0)) + 1
            need_ = self.RAISE_TIPS_OUTSIDE_M + self.STAND_SWEEP_ALLOWANCE_M
            if not tips_ >= need_:
                self._raised_fail(t, "tips_inside_face", measured)
        elif was_open and not st_["open"]:
            if not math.isfinite(float(measured)):
                self._raised_fail(t, "lift_reading_invalid", measured)
            self.ms.lift_command = float(measured) + float(plan_.sag_empty_m)
            st_["closings"] = int(st_.get("closings", 0)) + 1

    def _raised_settle_on(self) -> bool:
        """A settle after a drop above the floor (plan 2.4); a drop on the floor keeps today's settle."""
        plan_ = self._raised_plan()
        return plan_ is not None and plan_.drop_m > 0.0

    def _raised_settle(self, plan_, t: float) -> bool:
        """The raised settle, each tick of lift_and_timers (plan 2.4): the forks are free (withdraw -> settle) but
        still at the drop height, under the SLAM hold. Stand window -> both tips outside the face (the sweep down is
        clear by the site assumption that no support stands out more than 0.05 m) -> lower to 0 while the window
        stays open -> measured |lift| <= 0.001 -> a SLAM run schedules its release now and stays until it is done
        (and the return replan it issued, if any, is taken) -> return_home / complete. True: the mission completed.
        Not down within |drop| / rate + 3 s of the settle's start holds the forks and ends recovery_required."""
        ms, hooks, slam, state = self.ms, self.hooks, self.slam, self.state
        key_ = float(ms.phase_started)
        st_ = state.get("raised_settle")
        if st_ is None or st_.get("phase_started") != key_:
            st_ = state["raised_settle"] = {"phase_started": key_, "open": False, "moved_out": 0, "lowering": False,
                                            "down_s": None, "release_scheduled_s": None}
            self._settle_window = StandWindow()
        win_ = self._settle_window
        was_open_ = bool(st_["open"])
        st_["open"] = bool(win_.update(hooks.stand_sample(t), now_s=t))
        st_["moved_out"] = int(win_.moved_out)
        measured_ = float(hooks.lift_position())
        if not math.isfinite(measured_):
            self._raised_fail(t, "lift_reading_invalid", measured_)
        if st_["down_s"] is None:
            self._stand_window_edges(t, plan_, st_, was_open_, measured_)
            if not st_["lowering"] and st_["open"]:
                st_["lowering"] = True
                st_["lowering_s"] = float(t)
            if (st_["lowering"] and abs(float(ms.lift_command)) <= 1e-9
                    and abs(measured_) <= self.SETTLE_DOWN_M):
                st_["down_s"] = float(t)
                if slam is not None and slam["tracker"].mode == "holding":
                    slam["pending_release"] = "settle"
                    slam["release_wait_from"] = t
                    st_["release_scheduled_s"] = float(t)
            else:
                limit_ = LIFT_PLAN.stage_timing(plan_.drop_command_m,
                                                float(self.settings["lift_rate_mps"])).motion_limit_s
                if self.commands.work_elapsed(ms.phase_started, t) > limit_:
                    self._raised_fail(t, "settle_timeout", measured_)
                return False
        if not abs(measured_) <= self.SETTLE_DOWN_M:
            self._raised_fail(t, "settle_lift_rose", measured_)  # down once, then up again (or no reading)
        if slam is not None and (slam.get("pending_release") is not None
                                 or (self.pending is not None and self.pending.site != "scene_replan")
                                 or self.release_replan_needed is not None):
            return False  # the release, then the return replan it issued (or one to ask again after a drop)
        st_["end_s"] = float(t)
        if "return_home" in self.trackers:
            self.transition("return_home", t)
            return False
        self.transition("complete", t)
        return True

    def _real_raised_settle(self, t: float) -> bool:
        """The real truck's settle after a drop on a support (docs/plans/2026-12-17-raised-drop.md 4), each tick of
        ``lift_and_timers``: the forks stay at the drop height, the operator is asked once whether they are out, then
        they go down to the floor while the wheels stand, and the SLAM hold is released and the return begins. True:
        the mission completed."""
        ms, hooks, slam, state = self.ms, self.hooks, self.slam, self.state
        key_ = float(ms.phase_started)
        st_ = state.get("raised_settle")
        if st_ is None or st_.get("phase_started") != key_:
            st_ = state["raised_settle"] = {"phase_started": key_, "open": False, "lowering": False, "down_s": None,
                                            "release_scheduled_s": None}
        was_open_, st_["open"] = bool(st_["open"]), bool(hooks.raise_stand(t))
        measured_ = float(hooks.lift_position())
        if not st_["lowering"]:
            if self.commands.work_elapsed(ms.phase_started, t) <= 1.0:
                return False
            if "tips_outside_face_m" not in st_ and st_["open"]:
                st_["tips_outside_face_m"] = float(hooks.tips_outside_face_m())
            verdict_ = self._operator_gate(t, "withdrawn", self._operator_reached("withdrawn"))
            hooks.require(verdict_ != "timeout", "The truck did not stand after the withdraw")
            hooks.require(verdict_ != "slam_stale", "SLAM position too old: the lift was held for it")
            if verdict_ == "reject":
                hooks.require(False, "Forks are not out (operator)")
            if verdict_ == "confirm":
                self.cargo.confirm_out()
                st_["lowering"], st_["lowering_s"] = True, float(t)
            return False
        if st_["down_s"] is None:
            if was_open_ and not st_["open"] and math.isfinite(measured_):
                ms.lift_command = measured_  # it stops where it is, not at the last command
            drive_ = self._lift_drive()
            if (drive_ is not None and drive_.short and st_.get("again", 0) < self.SETTLE_AGAIN
                    and self._real_lift_down(measured_)):
                # the board ended the presses early, and nobody is asked after this lowering: the rest of its time
                st_["again"], st_["lowering_s"] = st_.get("again", 0) + 1, float(t)
                drive_.again()
            if not (abs(float(ms.lift_command)) <= 1e-9 and self._real_lift_down(measured_)):
                limit_ = self.REAL_LIFT_RAMP_S + self.LIFT_REACH_LIMIT_S + self._lift_drive_extra_s()
                over_ = self._lift_over(st_["lowering_s"], t, limit_)
                if over_ is not None:
                    self._raised_fail(t, "settle_timeout" if over_ == "timeout" else "settle_slam_stale", measured_)
                return False
            st_["down_s"] = float(t)
            if slam is not None and slam["tracker"].mode == "holding":
                slam["pending_release"] = "settle"
                slam["release_wait_from"] = t
                st_["release_scheduled_s"] = float(t)
        if slam is not None and (slam.get("pending_release") is not None
                                 or (self.pending is not None and self.pending.site != "scene_replan")
                                 or self.release_replan_needed is not None):
            return False  # the release, then the return replan it issued
        st_["end_s"] = float(t)
        self._spend_lift_plan(t)
        if "return_home" in self.trackers:
            self.transition("return_home", t)
            return False
        self.transition("complete", t)
        return True

    SETTLE_AGAIN = 3  # a lowering by drive time that ended short goes on this often; then told, and the truck goes home

    def _real_lift_down(self, measured: float) -> bool:
        """The forks on the floor as the floor's own real checks read it; by drive time, that drive over."""
        drive_ = self._lift_drive()
        return drive_.done(0.0, -1) if drive_ is not None else measured < self.LIFT_FLOOR_BAND_M

    DROP_OVERHANG_M = 0.05  # raised drop 4, provisional: past it over the support's edge the operator is asked first

    def _drop_overhang_wait(self, t: float) -> bool:
        """Before a real lowering onto a support: True while the operator is asked whether to put the pallet down
        though it would stick out over the support's edge (``hooks.drop_overhang_m``: how far, where the truck stands)."""
        hook_ = getattr(self.hooks, "drop_overhang_m", None)
        if hook_ is None or not self._raised_drop_real():
            return False
        row_ = self.state.get("drop_overhang")
        if row_ is None or row_["phase_started"] != float(self.ms.phase_started):
            got_ = hook_([float(v) for v in self._pallet_at(tuple(float(v) for v in self.hooks.rear()))[0]])
            row_ = self.state["drop_overhang"] = {"phase_started": float(self.ms.phase_started), "time_s": float(t),
                                                  "overhang_m": None if got_ is None else float(got_), "go": False}
        if row_["go"] or row_["overhang_m"] is None or row_["overhang_m"] <= self.DROP_OVERHANG_M:
            return False
        verdict_ = self._operator_gate(t, "overhang", self._operator_reached("overhang"))
        if verdict_ == "reject":
            self.hooks.require(False, "The pallet is not over its support (operator)")
        row_["go"] = verdict_ == "confirm"
        return not row_["go"]

    LOWER_NUDGE_M = 0.01

    def nudge_lower(self, t: float, way: int) -> str | None:
        """Without a lift encoder the drive ends above or on the support: one step of ``LOWER_NUDGE_M`` down (-1) or up
        (+1) while ``settled`` is asked. The refusal, or None: the question closes and comes again after the drive."""
        req_, drive_ = self._operator["request"], self._lift_drive()
        if (req_ is None or req_["kind"] != "settled" or self._operator["answer"] is not None or drive_ is None
                or self.ms.phase != "lower" or not self._raised_drop_real()):
            return "no_lift_step"
        at_ = float(self.hooks.lift_position())
        if way < 0 and at_ < 2 * self.LOWER_NUDGE_M:
            # a goal of 0 is a drive to the floor, far longer than a step: the operator sees them higher than counted
            drive_.stands_at(2 * self.LOWER_NUDGE_M)
            at_ = float(self.hooks.lift_position())
        self.lower_nudge = {"goal_m": max(0.0, at_ + way * self.LOWER_NUDGE_M), "way": way}
        self.lift_goal_m = self.lower_nudge["goal_m"]
        self.state.setdefault("lower_nudges", []).append({"time_s": float(t), "from_m": at_, **self.lower_nudge})
        self.operator_watch(t)
        return None

    @property
    def lower_way(self) -> int:
        return -1 if self.lower_nudge is None else self.lower_nudge["way"]

    POCKET_CLEAR_M = 0.002  # plan 2.1 / 2.4: the blades clear the pocket by this before the insertion and the withdrawal
    POCKET_CLEAR_S = 0.2  # ... held this long before the withdrawal

    def _insert_clearance_or_fail(self, t: float, measured: float) -> None:
        """Plan 2.1: before a raised mission's insertion, the blades' sweep along the insertion at this height clears
        the pocket band (at the pallet's 3D pose) by 2 mm."""
        if self._real_vehicle():
            # 17-a: the sweep is simulation geometry; the real truck records it unmeasured and goes on (plan 1.4)
            self.state["insert_clearance"] = {"time_s": float(t), "clearance_m": "unmeasured_real",
                                              "measured_lift_m": float(measured)}
            warn_ = getattr(self.hooks, "warn", None)
            if warn_ is not None:
                warn_(t, "insert_clearance_unmeasured", {"measured_lift_m": float(measured)}, key=("raised", "insert"))
            return
        clear_ = float(self.hooks.insert_sweep_clearance_m())
        self.state["insert_clearance"] = {"time_s": float(t), "clearance_m": clear_, "measured_lift_m": float(measured)}
        if not clear_ >= self.POCKET_CLEAR_M:  # NaN fails
            self._raised_fail(t, "insert_not_clear", measured)

    def _raised_withdraw_watch(self, plan_, t: float) -> None:
        """Plan 2.4: during a raised withdrawal, the same box check each tick; a contact stops it holding."""
        clear_ = float(self.hooks.fork_pocket_clearance_m())
        if not clear_ >= self.POCKET_CLEAR_M:  # NaN fails
            self.state.setdefault("withdraw_permit", {})["contact_clearance_m"] = clear_
            self._raised_fail(t, "withdraw_contact", float(self.hooks.lift_position()))

    def _raised_lift_stage(self, plan_, t: float, measured_: float) -> bool:
        """The raised lift and lower stages: the verdict opens |delta| / rate + 1.17 s into the stage and needs the
        arrival; no arrival by the limit is a timeout. Lifted = pallet more than 0.06 above the pick surface; seated =
        within 0.008 of the drop surface and tilted less than 2 deg."""
        ms, hooks = self.ms, self.hooks
        lifting_ = ms.phase == "lift"
        if lifting_:
            delta_ = plan_.carry_command_m - plan_.pick_command_m
            command_, measured_target_ = plan_.carry_command_m, plan_.carry_joint_m
        else:
            delta_ = plan_.carry_command_m - plan_.drop_command_m
            command_, measured_target_ = plan_.drop_command_m, plan_.drop_m
        timing_ = LIFT_PLAN.stage_timing(delta_, float(self.settings["lift_rate_mps"]))
        # measured_: the one reading of this tick, already checked finite before the ramp (lift_and_timers)
        arrived_ = self._lift_arrived(t, measured_, measured_target_, command_)
        elapsed_ = self.commands.work_elapsed(ms.phase_started, t)
        if elapsed_ < timing_.verdict_start_s:
            return False
        if not arrived_:
            permit_ = self.state.get("withdraw_permit")
            if permit_ is not None and permit_.get("phase_started") == float(ms.phase_started):
                permit_["since"] = None  # the clearance evidence counts only while the arrival holds
            if elapsed_ > timing_.verdict_limit_s:
                self._raised_fail(t, "lift_timeout" if lifting_ else "lower_timeout", measured_)
            return False
        if lifting_:
            if not float(hooks.pallet_z()) - plan_.pick_m > self.LIFTED_ABOVE_SURFACE_M:
                self._raised_fail(t, "pallet_not_lifted", measured_)
            self.transition("extract", t)
            return False
        if not abs(float(hooks.pallet_z()) - plan_.drop_m) < self.SEATED_TOL_M:
            self._raised_fail(t, "pallet_not_seated", measured_)
        if not abs(float(hooks.pallet_tilt_rad())) < self.SEATED_TILT_RAD:
            self._raised_fail(t, "pallet_tilted", measured_)
        if plan_.drop_m > 0.0:
            # Plan 2.4 withdraw permission: seated, and the 3D fork-pallet box check at the measured lift and the
            # pallet's 3D pose leaves both blades at least 2 mm clear, for 0.2 s.
            permit_ = self.state.setdefault("withdraw_permit", {})
            if permit_.get("phase_started") != float(ms.phase_started):
                permit_.clear()
                permit_.update(phase_started=float(ms.phase_started), since=None)
            clear_ = float(hooks.fork_pocket_clearance_m())
            permit_["clearance_m"] = clear_
            if not clear_ >= self.POCKET_CLEAR_M:  # NaN fails
                permit_["since"] = None
                if elapsed_ > timing_.verdict_limit_s:
                    self._raised_fail(t, "withdraw_not_clear", measured_)
                return False
            if permit_["since"] is None:
                permit_["since"] = float(t)
            if t - permit_["since"] < self.POCKET_CLEAR_S - 1e-9:
                if elapsed_ > timing_.verdict_limit_s:
                    self._raised_fail(t, "withdraw_not_clear", measured_)
                return False
        self.transition("withdraw", t)
        return False

    def _stage_lift_goal(self, raised_) -> float:
        """Where the stage takes the lift, before its own gates."""
        phase = self.ms.phase
        if raised_ is None:
            return self.settings["lift_target_m"] if phase in ("lift", "extract", "transport") else 0.0
        if phase == "lower" and self.lower_nudge is not None:
            return self.lower_nudge["goal_m"]
        return self._raised_lift_target(raised_, phase)

    def lift_on_while_stale(self, dt: float) -> None:
        """One step of the lift's or the lowering's ramp and nothing else: the wheels stand and the SLAM answer is late
        (lead 2026-12-23). The verdicts and the next stage wait for a fresh pose."""
        self.lift_goal_m = float(self._stage_lift_goal(self._raised_plan()))
        step = float(self.settings["lift_rate_mps"]) * dt
        self.ms.lift_command += min(max(self.lift_goal_m - self.ms.lift_command, -step), step)

    def lift_and_timers(self, t: float, dt: float) -> bool:
        """The lift target's ramp and the timed transitions (lift, lower, settle, home settle). True ends the
        mission loop."""
        ms, state, settings, hooks, transition = self.ms, self.state, self.settings, self.hooks, self.transition
        raised_ = self._raised_plan()
        desired_lift = self._stage_lift_goal(raised_)
        if raised_ is not None:
            if ms.phase == "raise_pick" and not (state.get("raise_pick") or {}).get("open"):
                desired_lift = ms.lift_command  # plan 2.3: the lift moves only while the stand window is open
            if ms.phase == "settle" and self._raised_settle_on():
                if (self._real_raised_settle(t) if self._real_vehicle() else self._raised_settle(raised_, t)):
                    return True
                if ms.phase == "settle":
                    st_ = state["raised_settle"]
                    # plan 2.4: down to 0 only after the tips check, and only while the stand window is open
                    desired_lift = 0.0 if st_["lowering"] and st_["open"] else ms.lift_command
                else:
                    desired_lift = 0.0
        self.lift_goal_m = float(desired_lift)  # where the stage takes the lift (the timed lift drives there at once)
        stage_measured_ = None
        if raised_ is not None and ms.phase in ("lift", "lower"):
            measured_ = stage_measured_ = float(hooks.lift_position())
            if not math.isfinite(measured_):
                self._raised_fail(t, "lift_reading_invalid", measured_)  # plan 2.5: the command is left as it was
        if self.baseline is None or self.commands.adopted_id is not None:
            # Plan D14: live, with no mission adopted, the core does not own the lift -- the ended mission's phase
            # ramped a lift lowered by hand back up (the manual lift and the hold own it then).
            ms.lift_command += float(
                np.clip(
                    desired_lift - ms.lift_command,
                    -settings["lift_rate_mps"] * dt,
                    settings["lift_rate_mps"] * dt,
                )
            )
        if raised_ is not None and ms.phase in ("lift", "lower") and not self._real_vehicle():
            return self._raised_lift_stage(raised_, t, stage_measured_)
        if raised_ is not None and ms.phase == "withdraw" and raised_.drop_m > 0.0 and not self._real_vehicle():
            self._raised_withdraw_watch(raised_, t)
        if (ms.phase == "lift" and getattr(self.options, "s10_stop_at_lift", False)
                and self.commands.status != "running"):
            return False  # S10 ended (or no mission runs): no new confirmation request (Codex 4a P3)
        # the ramp's own time, without what the lift was held for the SLAM (over its limit the gate says so)
        held_ = self.lift_held_s(ms.phase_started, t)
        ramp_s_ = math.inf if held_ > self.LIFT_STALE_LIMIT_S else self.commands.work_elapsed(ms.phase_started, t) - held_
        if ms.phase == "lift" and ramp_s_ > self.REAL_LIFT_RAMP_S:
            if self._real_vehicle():
                # 4d-2b-1: the lift at its target, then the operator says the pallet came up (no truth height);
                # refusal bundle 4 item 3: or standing still off the floor band away from it (the residual mode)
                mode_ = self._lift_mode(t)
                if mode_ is not None and mode_[0] == "residual":
                    self._lift_residual_note(t, mode_)
                verdict_ = self._operator_gate(t, "lifted", self._operator_reached("lifted", t))
                hooks.require(verdict_ != "timeout", "Lift did not reach its position")
                hooks.require(verdict_ != "slam_stale", "SLAM position too old: the lift was held for it")
                if verdict_ == "confirm":
                    self._lift_accept(t, mode_)
                if verdict_ == "reject":
                    hooks.require(False, "Pallet was not lifted (operator)")
                elif verdict_ == "confirm" and getattr(self.options, "s10_stop_at_lift", False):
                    self._s10_end(t)  # design 2026-11-19-known-pallet-start 3: no extract, no delivery verdict
                    return False
                elif verdict_ == "confirm":
                    transition("extract", t)
            else:
                hooks.require(hooks.pallet_z() > 0.06, "Pallet was not lifted")
                transition("extract", t)
        if ms.phase == "lower" and ramp_s_ > self.REAL_LIFT_RAMP_S:
            real_core_ = self._real_vehicle() and self.real_transport_core() and self.jobs is not None
            if real_core_ and self.settled_at is not None:
                # transport plan PR-b 1 (2): the check dropped (a pause) is asked again -- not the confirmation
                self._withdraw_ask(t, hooks.rear(), "after_settled", newer_than=self.settled_at)
            elif self._real_vehicle():
                verdict_ = self._operator_gate(t, "settled", self._operator_reached("settled"))
                hooks.require(verdict_ != "timeout", "Lift did not reach its position")
                hooks.require(verdict_ != "slam_stale", "SLAM position too old: the lift was held for it")
                if verdict_ == "reject":
                    hooks.require(False, "Pallet did not settle onto destination floor (operator)")
                elif verdict_ == "confirm" and real_core_:
                    # transport plan PR-b 1: where the pallet now stands, then (2) the withdraw checked again on a
                    # grid holding a scan taken after this confirmation
                    self._settled_down(t)
                    self._place_pallet(t)
                    self.settled_at = float(t)
                    self._withdraw_ask(t, hooks.rear(), "after_settled", newer_than=self.settled_at)
                elif verdict_ == "confirm":
                    self._settled_down(t)
                    transition("withdraw", t)
            else:
                hooks.require(
                    abs(hooks.pallet_z()) < 0.008, "Pallet did not settle onto destination floor"
                )
                hooks.require(
                    hooks.lift_position() < 0.012,
                    "Fork did not lower",
                )
                transition("withdraw", t)
        if ms.phase in ("recover_lower", "recover_withdraw"):
            self.recovery_timers(t)
        if (ms.phase == "settle" and self.commands.work_elapsed(ms.phase_started, t) > 1.0
                and not self._raised_settle_on()):
            if self._real_vehicle():
                # 4d-2b-2: the withdraw straight ran out by the tracker only -- the operator confirms the forks out
                # its precondition: standing with the forks down (a request is dropped when either goes)
                verdict_ = self._operator_gate(t, "withdrawn", self._operator_reached("withdrawn"))
                if verdict_ == "reject":
                    hooks.require(False, "Forks are not out (operator)")
                if verdict_ != "confirm":
                    return False
                self.cargo.confirm_out()
            if "return_home" in self.trackers:
                transition("return_home", t)
            else:
                transition("complete", t)
                return True
        if ms.phase == "home_settle" and self.commands.work_elapsed(ms.phase_started, t) > 1.0:
            truth_rear, home = hooks.truth_rear(), self.options.home_rear
            state["return_home_error"] = None if truth_rear is None else {  # 4d-2a: None = unjudgeable
                "position_m": float(
                    np.hypot(
                        truth_rear[0] - home.x_m,
                        truth_rear[1] - home.y_m,
                    )
                ),
                "yaw_rad": float(
                    math.atan2(
                        math.sin(truth_rear[2] - home.yaw_rad),
                        math.cos(truth_rear[2] - home.yaw_rad),
                    )
                ),
            }
            transition("complete", t)
            return True
        return False

    def live_leg(self, t: float, rear, loaded) -> bool:
        """The executed travel leg planned on the live grid when transport or return starts (retried each
        second, five tries), and the stand while a blocked-path replan waits. True: stand this tick (the
        runner's requested speed becomes 0)."""
        ms, state, obstacle, slam, hooks, options = self.ms, self.state, self.obstacle, self.slam, self.hooks, self.options
        paths, trackers, geometry = self.paths, self.trackers, self.geometry
        planner_config, travel_config, scenario = options.planner_config, options.travel_config, options.scenario
        grid_world, grid_kwargs, return_turnaround_kwargs = hooks.grid_world, hooks.grid_kwargs, self.return_turnaround_kwargs
        stand = False
        if (
            options.grid_planning
            and ms.phase in ("transport", "return_home")
            and ms.phase in trackers
            and not obstacle.setdefault("live_replanned", {}).get(ms.phase)
            and t >= obstacle.get("live_retry_after_s", 0.0)
            # --return-turnaround: the first return plan waits for the SLAM release (settle may hand
            # over to return_home with it still pending), so the turnaround is weighed once, on the
            # released pose (Codex implementation review 2026-10-12, 2nd).
            and not (options.return_turnaround and ms.phase == "return_home" and slam is not None
                     and slam.get("pending_release") is not None)
        ):
            # The mission plan's travel legs saw the pickup pallet's band
            # cleared for the carried part; the executed leg is planned now,
            # on the live grid, where the carried pallet is the truck's own.
            obstacle["live_replanned"][ms.phase] = True
            if options.return_turnaround and ms.phase == "return_home" and slam is not None:
                # Standing, the obstacle block may not have re-projected the grid after the release:
                # do it here as it would, so the plan's grid, the arc check's snapshot and the start
                # pose share one correction.
                applied_now = (tuple(float(v) for v in slam["tracker"].applied[0])
                               if slam["tracker"].applied is not None else (0.0, 0.0, 0.0))
                if applied_now != obstacle["applied"]:
                    obstacle["version"] += 1
                    obstacle["applied"] = applied_now
                    obstacle["reprojections"] = obstacle.get("reprojections", 0) + 1
                    obstacle["return_reprojected_at_s"] = t
                    leg_now, leg_dir_now = trackers[ms.phase].leg_ahead()
                    obstacle["layer"].refresh(
                        t, applied_now, obstacle["version"], current_pose=tuple(float(v) for v in rear),
                        path_ahead=leg_now, loaded=loaded, direction=leg_dir_now,
                    )
            start = PlanningPose(float(rear[0]), float(rear[1]), float(rear[2]))
            obstacle["deadline"] = hooks.wall() + determinism.budget(20.0)  # the cap in a deterministic run (D6)
            if self.jobs is not None and (self.pending is not None or (slam is not None
                                                                       and slam.get("pending_release") is not None)):
                # Real-time plan D8b: one plan waited for at a time; a pending SLAM release goes first (its own
                # replan follows), and the leg is planned after it, on the released pose.
                obstacle["live_replanned"][ms.phase] = False
                obstacle["deadline"] = None
                return True
            worker_ = self.jobs is not None and not self._return_in_tick()
            if worker_ and slam is not None and not slam["stop_now"]:
                # Real-time plan D8b: a leg asked while the truck still rolls out of the last phase is dropped as
                # moving when it comes back, and each drop counts (Isaac V8-4 d8c_6: two drops in 0.25 s at the
                # transport's start). It stands until the stop detector holds, then asks.
                obstacle["live_replanned"][ms.phase] = False
                obstacle["deadline"] = None
                return True
            if worker_:
                # Real-time plan D8b: the worker plans (the tight retry with it, under the same deadline); the leg
                # stands until the plan is taken. Plan D11: a return turnaround goes too, with its arc check frozen.
                def submit_(t_, rear_):
                    # transport plan PR-b 3: the start and the grid of the instant it is asked (now, off the core)
                    start_ = start if rear_ is rear else PlanningPose(float(rear_[0]), float(rear_[1]), float(rear_[2]))
                    if ms.phase == "transport":
                        sc_ = slam.get("transport_scenario", scenario) if slam is not None else scenario
                        payload = self._leg_payload("transport", grid_world(sc_), start_, grid_kwargs(None),
                                                    retry_on=("invalid_start", "no_path"))
                    else:
                        sc_ = scenario if slam is None else slam.get("return_scenario", slam.get("transport_scenario", scenario))
                        sc_ = self._placed_world(sc_)  # transport plan PR-b 1: around the put-down pallet
                        payload = self._leg_payload("return", grid_world(sc_), start_,
                                                    {**grid_kwargs("return", sc_.destination),
                                                     **return_turnaround_kwargs(frozen=True)},
                                                    retry_on=("invalid_start", "no_path"),
                                                    extra_kw=self._return_backoff_kwargs(grid_world(sc_)))
                    obstacle["deadline"] = None
                    payload["near_on"] = ("invalid_goal", "straight_collision", "no_path")  # plan 2026-12-17 far growth
                    self._request("live_leg", "leg", payload, t_, rear_, self._applied_now(),
                                  ctx={"turnaround": bool(options.return_turnaround and ms.phase == "return_home")})
                phase_ = ms.phase

                def undo_():
                    obstacle.setdefault("live_replanned", {})[phase_] = False
                self._ask("live_leg", submit_, undo_, t, rear)
                return True
            if ms.phase == "transport":
                sc_ = slam.get("transport_scenario", scenario) if slam is not None else scenario
                lcfg_, ltravel_ = self.loaded_planner_configs()  # loaded curvature rule (the run's own when off)
                live = hooks.plan_transport_leg(grid_world(sc_), start, lcfg_, geometry=geometry,
                                                travel_config=ltravel_, **grid_kwargs(None))
                if live.status in ("invalid_start", "no_path"):
                    live = hooks.plan_transport_leg(grid_world(sc_), start, replace(lcfg_, clearance_m=0.0),
                                                    geometry=geometry,
                                                    travel_config=replace(ltravel_, clearance_m=0.0) if ltravel_ is not None else None,
                                                    **grid_kwargs(None))
            else:
                sc_ = scenario if slam is None else slam.get("return_scenario", slam.get("transport_scenario", scenario))
                backoff_kw_ = self._return_backoff_kwargs(grid_world(sc_))  # plan 2026-10-27 R2 3
                live = hooks.plan_return_leg(grid_world(sc_), start, options.return_to_pose, planner_config,
                                             geometry=geometry, travel_config=travel_config,
                                             **grid_kwargs("return", sc_.destination), **return_turnaround_kwargs(),
                                             **backoff_kw_)
                first_live_ = live
                if live.status in ("invalid_start", "no_path"):
                    live = hooks.plan_return_leg(grid_world(sc_), start, options.return_to_pose,
                                                 replace(planner_config, clearance_m=0.0), geometry=geometry,
                                                 travel_config=replace(travel_config, clearance_m=0.0) if travel_config is not None else None,
                                                 **grid_kwargs("return", sc_.destination), **return_turnaround_kwargs(),
                                                 **backoff_kw_)
                if first_live_ is not live:  # plan 2026-10-27 R6
                    note_return_backoff(state, "live_leg", getattr(first_live_, "start_backoff", None), False)
                note_return_backoff(state, "live_leg", getattr(live, "start_backoff", None), live.success)
            obstacle["deadline"] = None
            obstacle.setdefault("live_plans", []).append(
                {"phase": ms.phase, "time_s": t, "status": live.status,
                 "turnaround": getattr(live, "turnaround", None)})
            if not live.success:
                # Standing, the grid keeps updating (the cells the carried
                # pallet stood on clear once seen again): retry each second,
                # five times, before giving up (L3c v41 seed 4: no_path at the
                # first transport plan, which v38 planned through).
                tries = sum(1 for lp in obstacle["live_plans"] if lp["phase"] == ms.phase)
                hooks.require(tries < 5, f"obstacle_live_plan_failed in {ms.phase}: {named_failure(live)}")
                obstacle["live_replanned"][ms.phase] = False
                obstacle["live_retry_after_s"] = t + 1.0
            else:
                paths[ms.phase] = live
                state["paths"][ms.phase] = hooks.path_record(live)
                hooks.write_paths()
                trackers[ms.phase] = RearAxlePathTracker(live.poses, live.directions, live.curvatures_inv_m, trackers[ms.phase].config)
                if ms.phase == "transport" and slam is not None:
                    self.arm_docking()
                ms.phase_started = t
            stand = True
        elif (
            options.grid_planning and ms.phase in ("transport", "return_home") and ms.phase in trackers
            and not obstacle["live_replanned"].get(ms.phase)
        ):
            stand = True  # waiting to retry the live plan: stand
        if obstacle is not None and obstacle.get("replan_wait", {}).get(ms.phase):
            check_ = obstacle["layer"].permission.path_check
            if (
                obstacle.get("backoff", {}).get("phase") != ms.phase
                and check_ is not None and check_.blocked is None
            ):
                # The path ahead verified again -- no OCCUPIED and no UNKNOWN
                # cell (a zero blocked count is not that, Codex checkpoint 8
                # P2): the existing path resumes.
                obstacle["replan_wait"].pop(ms.phase, None)
            else:
                stand = True  # a blocked-path replan failed: stand until one succeeds
        return stand

    # --- persistent console plan D4: the recovery of a cancel that stood with the forks in a pocket ------------------
    def recovery_failed(self, t: float, why: str) -> None:
        self.commands.terminate("recovery_required", t, f"recovery:{why}")

    # --- plan D4b: a cancel ends where the next preparation can start ---------------------------------------------
    def observe_motion(self, odom_rear) -> None:
        """Each live tick's end: the last 3 m of odometry rear poses (never the control pose: a correction jump is not
        a move), every 0.02 m, and whether the last of those steps went forward along the heading (plan D4b)."""
        odom_rear = tuple(float(v) for v in odom_rear)
        forward = True
        if self.recent_odom:
            last = self.recent_odom[-1]
            dx, dy = odom_rear[0] - last[0], odom_rear[1] - last[1]
            if math.hypot(dx, dy) < 0.02:
                return
            forward = self.recent_forward = dx * math.cos(odom_rear[2]) + dy * math.sin(odom_rear[2]) >= 0.0
        self.recent_odom.append(odom_rear)
        self.recent_steps.append(forward)
        del self.recent_odom[:-150], self.recent_steps[:-150]

    def end_gate(self, t: float, rear, extra_m: float = 0.0) -> bool:
        """Whether the next preparation's start check passes here with the inputs it would have after the end release
        (the runner's prepare_start_ok); no check (a batch run): passes."""
        check = getattr(self.hooks, "prepare_start_ok", None)
        if check is None or self.baseline is None:
            return True
        return bool(check(tuple(float(v) for v in rear), extra_m=extra_m, preview=True, t=t))

    def finish_cancel(self, t: float, rear) -> bool:
        """A live cancel (or a recovery) ends through the gate: there, cancelled (True, the end goes on); inside the
        next preparation's clearance, a back-out first (False)."""
        cmds = self.commands
        if self.end_gate(t, rear):
            if cmds.status == "cancelling":
                cmds.cancelled(t)
            else:
                self.recovery_done(t)
            return True
        if cmds.status == "cancelling":
            cmds.begin_recovery(t)
        if self.scene_replan.active():
            # escape presteer plan D2-6 (Codex plan round 4): the back-out owns the truck from here -- a scene replan
            # request (its plan out, its escape) ends with the cancel instead of living on into the recovery
            if self.scene_escape is not None:
                self._escape_clip_end(t, rear, "cancelled")  # Codex impl round 6 P3
            self.scene_replan.abort("cancelled:clear_out")
            if self.pending is not None and self.pending.site == "scene_replan":
                self._drop(self.pending, t, "scene_replan_ended", count=False)
            self.scene_mail = None
            if self.obstacle is not None and self.obstacle.get("backoff", {}).get("scene"):
                self.obstacle.pop("backoff", None)
            self.scene_escape = None
        self.clear_out_used_m = 0.0
        self.start_clear_out(t, rear)
        return False

    def _odom_to_control(self, pose):
        slam = self.slam
        if slam is None or slam["tracker"].applied is None:
            return tuple(pose)
        return tuple(float(v) for v in compose(tuple(float(v) for v in slam["tracker"].applied[0]), tuple(pose)))

    def start_clear_out(self, t: float, rear, *, extend_only: bool = False) -> None:
        """The back-out (plan D4b): held; after forward motion the recent odometry trajectory retraced, after reverse
        motion (or to extend) straight back along the heading; it ends at the first sample the next preparation's
        start check passes with CLEAR_OUT_MARGIN_M; none within the budget: recovery_required."""
        slam = self.slam
        if slam is not None and slam["tracker"].mode != "holding":
            self.hold_slam(t, held_frame_pallet=False)  # the back-out moves in one frame
        rear = tuple(float(v) for v in rear)
        budget = CLEAR_OUT_BUDGET_M - self.clear_out_used_m
        if budget < 0.02:
            self.recovery_failed(t, "clear_out:budget")
            return
        if extend_only:
            count = max(2, int(round(CLEAR_OUT_STEP_M / 0.02)) + 1)
            poses = [(rear[0] - s * math.cos(rear[2]), rear[1] - s * math.sin(rear[2]), rear[2])
                     for s in np.linspace(0.0, min(CLEAR_OUT_STEP_M, budget), count)]
        else:
            poses = [rear]
            if self.recent_forward and len(self.recent_odom) >= 2:
                # Only the last forward run (Codex D4b impl round 1 P1-2: a gear change in the trace put forward
                # segments into a reverse path): back to where that run began.
                first = len(self.recent_odom) - 1
                while first > 0 and self.recent_steps[first]:
                    first -= 1
                poses += [self._odom_to_control(p) for p in reversed(self.recent_odom[first:-1])]
            # then straight back along the heading there, for what is left of the budget
            end = poses[-1]
            run = float(np.sum(np.hypot(np.diff(np.asarray(poses)[:, 0]), np.diff(np.asarray(poses)[:, 1])))) \
                if len(poses) > 1 else 0.0
            poses += [(end[0] - s * math.cos(end[2]), end[1] - s * math.sin(end[2]), end[2])
                      for s in np.arange(0.02, budget - run + 1e-9, 0.02)]
            out, length = [poses[0]], 0.0
            for pose in poses[1:]:
                step = math.hypot(pose[0] - out[-1][0], pose[1] - out[-1][1])
                if step < 1e-6:
                    continue
                if length + step > budget + 1e-9:
                    break
                length += step
                out.append(pose)
                if self.end_gate(t, pose, CLEAR_OUT_MARGIN_M):
                    break
            else:
                out = None
            if out is None or len(out) < 2 or not self.end_gate(t, out[-1], CLEAR_OUT_MARGIN_M):
                self.recovery_failed(t, "clear_out:no_start_within_budget")
                return
            poses = out
        if self._install_retreat(t, rear, poses, "clear_out"):
            self.clear_out_used_m += self.paths["clear_out"].length_m
            if self.ms.phase != "clear_out":
                self.transition("clear_out", t)

    @staticmethod
    def _rest_from(poses, cum, done, rear):
        """The rest of a path from the truck's projection on it, in the path's order (Codex D4b impl round 4): the
        segments that end beyond the follower's progress; the nearest one's foot point starts the rest, so it never
        goes back to a sample already passed."""
        here = np.asarray(rear, dtype=float)[:2]
        best = None
        for k in range(len(poses) - 1):
            if cum[k + 1] < done - 1e-9:
                continue  # wholly behind the progress
            a, b = poses[k, :2], poses[k + 1, :2]
            ab = b - a
            span = float(ab @ ab)
            lo = 0.0 if cum[k] >= done else min(1.0, (done - cum[k]) / max(cum[k + 1] - cum[k], 1e-12))
            u = lo if span < 1e-18 else min(1.0, max(lo, float((here - a) @ ab) / span))
            foot = a + u * ab
            dist = float(np.hypot(*(here - foot)))
            if best is None or dist < best[0] - 1e-12:
                best = (dist, k, u, foot)
        if best is None:
            return poses[-1:]
        _, k, u, foot = best
        yaw = float(poses[k, 2] + u * math.atan2(math.sin(poses[k + 1, 2] - poses[k, 2]),
                                                 math.cos(poses[k + 1, 2] - poses[k, 2])))
        rest = poses[k + 1:]
        if u < 1.0 - 1e-9:
            rest = np.vstack((np.asarray([[foot[0], foot[1], yaw]]), rest))
        return rest

    def clear_out_arrived(self, t: float, rear) -> None:
        if self.end_gate(t, rear):
            self.recovery_done(t)
        else:
            self.start_clear_out(t, rear, extend_only=True)

    def restore_pallet_target(self) -> None:
        """The recovered pallet back in the targets (on the floor where the mission's estimate holds it: the pickup's,
        or the destination's once placed there) -- at the ground verdict, so the end's start check sees it."""
        mission = self.commands.mission
        tb = self.targets
        ctx = self.cargo.recovery_context
        if ctx is not None and ctx.get("pose") is not None:
            # Plan D14 (Codex design round 1 P2-7): the mission is gone; the context kept where the pallet is.
            pid = ctx["pallet_id"]
            if pid in tb.pallets and tb.pallets[pid].state == "carried":
                self.put_down_target(pid, TargetPose(*(float(v) for v in ctx["pose"])),
                                     **({} if ctx["placed"] else {"state": "available"}),
                                     uncertainty_m=RECOGNISED_MARGIN_M)
            return
        if mission is None or mission.pallet_id not in tb.pallets or tb.pallets[mission.pallet_id].state != "carried":
            return
        if self.cargo.placed is not None:
            scenario_ = self.options.scenario
            if self.slam is not None:
                scenario_ = self.slam.get("return_scenario", self.slam.get("transport_scenario", scenario_))
            site_ = scenario_.destination
            self.put_down_target(mission.pallet_id, TargetPose(float(site_.x_m), float(site_.y_m),
                                                               float(site_.yaw_rad)), uncertainty_m=RECOGNISED_MARGIN_M)
        else:
            est_ = (self.obstacle or {}).get("pickup_estimate") or (self.pocket or {}).get("planning_pickup")
            if est_ is not None:
                self.put_down_target(mission.pallet_id, TargetPose(float(est_.x_m), float(est_.y_m),
                                                                   float(est_.yaw_rad)),
                                     state="available", uncertainty_m=RECOGNISED_MARGIN_M)

    # --- plan D14: the manual recovery after a live mission ended with the forks in a pocket --------------------
    def capture_recovery_context(self) -> None:
        """Before the mission and its state go (end_reset): what a manual recovery needs -- the pallet's ID and
        estimate, where the destination's pallet stands, the SLAM hold's basis, and whether it is on the floor."""
        cargo, mission = self.cargo, self.commands.mission
        if cargo.field_recovery:
            return  # 4d-2b-2: the real truck has no core-assisted recovery (lead decision 1, B: field recovery)
        if self.baseline is None or cargo.relation not in ("constrained", "unknown") or mission is None:
            return
        slam = self.slam
        holding = slam is not None and slam["tracker"].mode == "holding"
        pallet_held, destination_held = self._held_estimates() if holding else (False, False)
        if cargo.placed is not None:
            site_ = self._destination_estimate()
        else:
            site_ = (self.obstacle or {}).get("pickup_estimate") or (self.pocket or {}).get("planning_pickup")
        pose = None if site_ is None else (float(site_.x_m), float(site_.y_m), float(site_.yaw_rad))
        cargo.recovery_context = {
            "pallet_id": mission.pallet_id, "destination_id": mission.destination_id, "pose": pose,
            "placed": cargo.placed is not None, "pallet_held": bool(pallet_held),
            "destination_held": bool(destination_held), "stage": "in_pocket",
            "grounded": cargo.load == "none", "ground_since": None}

    def recovery_report(self) -> dict | None:
        """The stage the teleop policy reads (plan D14 table): grounded, the evidence, aligned to the pocket axis."""
        cargo, ctx = self.cargo, self.cargo.recovery_context
        if ctx is None:
            return None
        aligned = False
        if cargo.last_rear is not None:
            offset = cargo.alignment(cargo.last_rear)
            aligned = offset is not None and abs(offset[0]) <= cargo.band(cargo.last_rear) + 1e-9 \
                and abs(offset[1]) <= ALIGN_HEADING_RAD + 1e-12
        return {"stage": ctx["stage"], "grounded": bool(ctx["grounded"]), "evidence": bool(cargo.trace_valid),
                "aligned": bool(aligned), "pallet_id": ctx["pallet_id"]}

    def manual_recovery_tick(self, t: float, rear, *, standing: bool) -> bool:
        """Each live tick with no mission adopted: the manual ground verdict (the pallet off the forks onto the
        floor, held 1 s: the evidence moves to the floor and the pallet back into the targets), then the free
        verdict by the automatic recovery's criteria (the release deferred since the end, the cargo carried with
        it), then the manual clear (ended by the runner's permit check). True: a release moved the control pose."""
        cargo, ctx, hooks = self.cargo, self.cargo.recovery_context, self.hooks
        if ctx is None or ctx["stage"] != "in_pocket" or cargo.relation != "constrained":
            return False
        rear = tuple(float(v) for v in rear)
        lowered = standing and hooks.lift_position() < 0.012 and abs(hooks.pallet_z()) < 0.008
        log = self.state.setdefault("manual_recovery", [])
        if not ctx["grounded"]:
            if not lowered:
                ctx["ground_since"] = None
                return False
            ctx["ground_since"] = t if ctx["ground_since"] is None else ctx["ground_since"]
            if t - ctx["ground_since"] < MANUAL_GROUND_HOLD_S:
                return False
            ctx["grounded"] = True
            getattr(hooks, "trace_ground", lambda: None)()  # the evidence's reference moves to the floor
            self.restore_pallet_target()
            log.append({"time_s": t, "event": "grounded", "depth_m": cargo.depth(rear)})
            return False
        out = cargo.depth(rear) < -(APPROACH_GAP_M + cargo.band(rear))
        if not (lowered and out and cargo.trace_valid):
            return False
        cargo.recovered()
        ctx["stage"] = "manual_clear"
        self.restore_pallet_target()
        log.append({"time_s": t, "event": "free", "depth_m": cargo.depth(rear)})
        slam = self.slam
        if slam is not None and slam["tracker"].mode == "holding":
            # The end release deferred since the mission ended constrained (D1 step 4), with the basis kept then.
            self.end_release_due = {"pallet_id": ctx["pallet_id"], "destination_id": ctx["destination_id"],
                                    "pallet_held": ctx["pallet_held"], "destination_held": ctx["destination_held"]}
            self.end_release(t, deferred=True)
            return True
        return False

    def manual_clear_done(self, t: float) -> None:
        """The runner's permit allows the reverse without the recovered pallet's exemption: an ordinary teleop."""
        ctx = self.cargo.recovery_context
        if ctx is None or ctx["stage"] != "manual_clear":
            return
        self.state.setdefault("manual_recovery", []).append({"time_s": t, "event": "clear"})
        self.cargo.recovery_context = None

    def recovery_done(self, t: float) -> None:
        """Backed out: the mission ends cancelled; the pallet is back on the floor in the targets list (Codex 6b impl
        P1-1; already there since the ground verdict)."""
        self.commands.recovered(t)
        self.restore_pallet_target()
        self.cargo.recovered()

    def recovery_timers(self, t: float) -> None:
        """recover_lower's verdict (the lift down and the pallet on the floor -- always read, however low the lift
        started) and both phases' time limit."""
        ms, hooks = self.ms, self.hooks
        if self.commands.status != "recovering":
            return
        elapsed = self.commands.work_elapsed(ms.phase_started, t)
        if elapsed > RECOVERY_PHASE_LIMIT_S:
            self.recovery_failed(t, f"{ms.phase}_timeout")
            return
        if ms.phase == "recover_lower" and elapsed >= RECOVERY_LOWER_MIN_S:
            if self._real_vehicle() and not self.cargo.trace_valid:
                # 4d-2b-1: no automatic retrace on the real truck (never assumed, so not reached; refused before any
                # truth height would be read). The simulation's order is unchanged below.
                self.recovery_failed(t, "trace_invalid")
                return
            if hooks.lift_position() < 0.012 and abs(hooks.pallet_z()) < 0.008:
                if not self.cargo.trace_valid:
                    self.recovery_failed(t, "trace_invalid")
                    return
                self.restore_pallet_target()  # plan D4b: the end's start check sees it (Codex 6b-2 round 2 P2-2)
                self.transition("recover_withdraw", t)
                self.install_recover_withdraw(t, self.cargo.last_rear)

    def install_recover_withdraw(self, t: float, rear) -> None:
        """The retrace from the depth now (plan D4): judged whole by the permission before it moves; none left: the
        end, through the next preparation's start check (plan D4b)."""
        if rear is None:
            self.recovery_failed(t, "no_pose")
            return
        poses = self.cargo.recovery_path(rear, 0.02)
        if len(poses) < 2:
            self.finish_cancel(t, rear)
            return
        if self._install_retreat(t, rear, poses, "recover_withdraw"):
            self.state.setdefault("recoveries", []).append({"time_s": t, "from_depth_m": self.cargo.depth(rear),
                                                           "length_m": self.paths["recover_withdraw"].length_m})

    def _install_retreat(self, t: float, rear, poses, phase: str) -> bool:
        """A reversing path for a recovery phase: judged whole by the permission, then installed with the withdraw's
        tracker settings. False: refused (recovery_required)."""
        poses = np.asarray(poses, dtype=float)
        count = len(poses)
        steps = np.hypot(np.diff(poses[:, 0]), np.diff(poses[:, 1]))
        if "withdraw" in self.trackers:  # the withdraw's own speed and tolerances (Codex 6b impl P1-2)
            config = self.trackers["withdraw"].config
        elif self.trackers:  # another phase's, at the withdraw's speed and docking tolerance (the runner's withdraw)
            config = replace(next(iter(self.trackers.values())).config,
                             cruise_speed_mps=self.settings["withdraw_speed_mps"], position_tolerance_m=0.008)
        else:
            self.recovery_failed(t, "no_tracker_config")
            return False
        # The planner's convention (turn = signed distance x curvature; entry i is the segment arriving at i): a
        # retraced arc keeps its curvature as the follower's feed-forward, within the follower's limit (odometry
        # jitter over a 0.02 m step is not a sharper turn).
        curvatures = np.zeros(count)
        if count > 1:
            turns = np.arctan2(np.sin(np.diff(poses[:, 2])), np.cos(np.diff(poses[:, 2])))
            curvatures[1:] = np.clip(np.where(steps > 1e-9, turns / -np.maximum(steps, 1e-9), 0.0),
                                     -config.max_curvature_inv_m, config.max_curvature_inv_m)
            curvatures[0] = curvatures[1]
        path = RecoveryPath(poses, np.full(count, -1, dtype=np.int8), curvatures, float(np.sum(steps)))
        obstacle = self.obstacle
        if getattr(self.hooks, "test_recovery_blocked", False) == "withdraw" and phase == "recover_withdraw":
            # Plan D14 tests only (U20 c): the retrace refused with its evidence valid -- the manual recovery's case.
            self.recovery_failed(t, "blocked:test")
            return False
        if obstacle is not None:
            check = obstacle["layer"].check_candidate(path.poses, current_pose=tuple(float(v) for v in rear),
                                                      direction=-1, loaded=False, lookahead_m=path.length_m)
            if check.blocked is not None or check.verified_m < path.length_m - 1e-6:
                self.recovery_failed(t, f"blocked:{check.blocked}")
                return False
        self.paths[phase] = path
        self.trackers[phase] = RearAxlePathTracker(path.poses, path.directions, path.curvatures_inv_m, config)
        self.state.setdefault("paths", {})[phase] = self.hooks.path_record(path)  # the record and the map
        self._recovery_install_gen = self.commands.mission_gen
        return True

    def exit_prefix_m(self) -> float:
        """The exit prefix of the transport path being driven (pallet_mission.ExitPrefix, docs/plans/
        2026-10-22-riibotics-trailer-exit.md D1): the straight reverse its planner put first, worked out again from the
        tracker's start pose and the run's ExitPrefix (hooks.exit_prefix) and held only where the path does start with
        that straight -- so a split (arm_docking) keeps it, a replan gets its own, the docked straight none. 0 without an
        exit prefix. Cached per tracker."""
        exit_ = getattr(self.hooks, "exit_prefix", None)
        tracker = self.trackers.get("transport")
        if tracker is None:
            return 0.0
        cached = getattr(self, "_exit_prefix_cache", None)
        if cached is not None and cached[0] is tracker:
            return cached[1]
        if exit_ is not None:
            from forklift_core.planning.pallet_mission import exit_prefix_length_m

            start = PlanningPose(*(float(v) for v in tracker._poses[0]))
            delta = exit_prefix_length_m(start, self.geometry.loaded_footprint, exit_) or 0.0
        else:
            # P1c's keepout prefix (docs/plans/2026-10-23-planner-permission-clearance.md): built by each plan at its
            # own clearance, so read from the installed path's record -- held only while the tracker starts where that
            # path does (an arm_docking split keeps the start, a replan installs its own path and record)
            path = getattr(self, "paths", {}).get("transport")
            record = getattr(path, "exit_prefix", None) or {}
            if record.get("status") != "prefix":
                delta = 0.0  # no prefix on this path: nothing else is read from it (Codex round 3 P2)
            else:
                poses = getattr(path, "poses", None)
                same_start = poses is not None and len(poses) and np.allclose(poses[0], tracker._poses[0])
                delta = float(record.get("length_m", 0.0)) if same_start else 0.0
        value = delta if delta > 0 and tracker.leading_reverse_straight_m() >= delta - 1e-6 else 0.0
        self._exit_prefix_cache = (tracker, value)
        return value

    # docs/plans/2026-10-28-exit-prefix-extract-rules.md D1, D4: the exit-prefix exemption's latch limits
    EXIT_EXEMPT_CAP_M = 0.6
    EXIT_EXEMPT_TIME_S = 8.0
    EXIT_EXEMPT_ARMED_S = 1.0
    EXIT_EXEMPT_LAPSE_S = 0.5
    EXIT_EXEMPT_SPEED_MPS = 0.18

    def exit_exempt_open(self) -> bool:
        """Whether the exit-prefix latch is armed or active (the layer has a watch region)."""
        latch = getattr(self, "_exit_latch", None)
        return latch is not None and latch["state"] in ("armed", "active")

    def exit_exempt_boundary(self, t: float, rear, loaded: bool, path: str) -> str | None:
        """Plan D1's common closing boundary, at the head of every obstacle control path ("permission", "watch",
        "paused"): a pending latch is armed at the transport's first permission tick (after the install's
        arm_docking split, so the tracker it holds is the one driven); an open one is closed for leaving the
        transport, a new tracker, a backoff, a pause, the watch's ring, the length (progress or distance driven),
        8 s, no verification within 1 s of arming, or a lapse of over 0.5 s once active -- the clear and the general
        refresh come here, before this path judges anything. A zero on the transformed snapshot closes it at the
        permission tick's end instead (``exit_exempt_tick_end``)."""
        latch = getattr(self, "_exit_latch", None)
        if latch is None or latch["state"] == "closed":
            return None
        ms, obstacle = self.ms, self.obstacle
        tracker = self.trackers.get("transport")
        if latch["state"] == "pending":
            if ms.phase != "transport" or path == "paused":
                self._exit_close(t, rear, loaded, "phase" if ms.phase != "transport" else "paused", layer=False)
            elif path == "permission" and tracker is not None:
                prefix = float(self.exit_prefix_m())
                if prefix <= 0.0:
                    self._exit_close(t, rear, loaded, "no_prefix", layer=False)
                    return None
                # the exempt part is the path's first min(prefix, 0.6 m), from the path's start (Codex impl P2-3): a
                # tracker already past its start when armed has only the rest of it, by distance driven too
                end_m = min(prefix, self.EXIT_EXEMPT_CAP_M)
                progress0 = float(tracker.progress_m())
                latch.update(state="armed", prefix_m=prefix, length_m=end_m, opened_s=float(t), tracker=tracker,
                             progress0_m=progress0, budget_m=max(0.0, end_m - progress0), driven_m=0.0,
                             last_rear=[float(v) for v in rear][:2], lapse_since=None, transformed_now=False,
                             ticks=0, transformed_ticks=0, skipped={}, max_freed=0)
                if progress0 >= end_m:
                    self._exit_close(t, rear, loaded, "length")
            return None
        r = [float(v) for v in rear][:2]
        latch["driven_m"] += math.hypot(r[0] - latch["last_rear"][0], r[1] - latch["last_rear"][1])
        latch["last_rear"] = r
        status = obstacle["layer"].exit_exempt_status()
        if latch["state"] == "armed" and status.get("verified_s") is not None:
            latch.update(state="active", active_s=float(t))
        transformed = bool(status.get("transformed"))
        latch["transformed_now"] = latch["state"] == "active" and transformed
        if latch["state"] == "active":
            if transformed:
                latch["lapse_since"] = None
            elif latch["lapse_since"] is None:
                latch["lapse_since"] = float(t)
        reason = None
        if ms.phase != "transport":
            reason = "phase"
        elif tracker is not latch["tracker"]:
            reason = "tracker"
        elif obstacle.get("backoff", {}).get("phase") == "transport":
            reason = "backoff"
        elif path == "paused":
            reason = "paused"
        elif status.get("rang") is not None:
            reason = "watch"
        elif float(tracker.progress_m()) >= latch["length_m"]:
            reason = "length"
        elif latch["driven_m"] >= latch["budget_m"]:
            reason = "driven"
        elif t - latch["opened_s"] > self.EXIT_EXEMPT_TIME_S:
            reason = "time"
        elif latch["state"] == "armed" and t - latch["opened_s"] > self.EXIT_EXEMPT_ARMED_S:
            reason = "no_verification"
        elif latch["lapse_since"] is not None and t - latch["lapse_since"] > self.EXIT_EXEMPT_LAPSE_S:
            reason = "verification_lapsed"
        if reason is not None:
            self._exit_close(t, rear, loaded, reason, status=status)
            return reason
        latch["ticks"] += 1
        latch["transformed_ticks"] += int(latch["transformed_now"])
        if status.get("skipped") is not None:
            latch["skipped"][status["skipped"]] = latch["skipped"].get(status["skipped"], 0) + 1
        latch["max_freed"] = max(latch["max_freed"], int(status.get("freed") or 0))
        return None

    def exit_exempt_set_region(self, rear, kappa: float) -> None:
        """Plan D1, D2: the watch input for the next scans -- the remaining exempt path (the transport tracker's from
        its progress to the latch's length), relative to the truck now, the measured and the commanded curvature."""
        from forklift_core.control.exit_prefix_exempt import path_window, relative_to

        latch = self._exit_latch
        tracker = latch["tracker"]
        poses, directions, _ = tracker.path_arrays()
        progress = float(tracker.progress_m())
        window = path_window(poses, progress, latch["length_m"])
        d = int(directions[min(len(directions) - 1, int(np.searchsorted(
            np.concatenate(([0.0], np.cumsum(np.hypot(*np.diff(np.asarray(poses)[:, :2], axis=0).T)))), progress)))])
        self.obstacle["layer"].exit_exempt_set(
            relative_to(tuple(float(v) for v in rear), window), measured_kappa=float(kappa),
            commanded_kappa=float(getattr(self, "_command_curvature", kappa)), direction=d or -1)

    def exit_exempt_tick_end(self, t: float, rear, loaded: bool, allowed: float, why: str, gate_only: bool) -> None:
        """Plan D1: a zero of the permission on the transformed snapshot (not a restart confirmation's) closes the
        latch at the end of the permission tick -- that tick decided once; the clear and the general refresh are for
        the rest of the tick and the next one."""
        latch = getattr(self, "_exit_latch", None)
        if latch is None or latch["state"] != "active" or not latch.get("transformed_now"):
            return
        if allowed == 0.0 and not gate_only:
            self._exit_close(t, rear, loaded, f"zero:{why}")

    def exit_exempt_counts(self, truth_speed: float) -> bool:
        """Whether the truth evaluation books this tick to the exemption (plan D5): a tick on the transformed snapshot,
        and after an active latch closed, every tick until the truth speed first falls below 0.01 m/s."""
        latch = getattr(self, "_exit_latch", None)
        if latch is None:
            return False
        if latch["state"] == "active":
            return bool(latch.get("transformed_now"))
        if latch["state"] == "closed" and latch.get("settling"):
            if abs(float(truth_speed)) < 0.01:
                latch["settling"] = False
                return False
            return True
        return False

    def _exit_close(self, t: float, rear, loaded: bool, reason: str, *, layer: bool = True, status=None) -> None:
        latch = self._exit_latch
        was = latch["state"]
        record = {"reason": reason, "closed_s": float(t), "state_at_close": was,
                  "transition_s": latch.get("transition_s")}
        if was in ("armed", "active"):
            tracker = latch["tracker"]
            record.update(
                prefix_m=latch["prefix_m"], length_m=latch["length_m"], opened_s=latch["opened_s"],
                active_s=latch.get("active_s"), progress0_m=latch["progress0_m"],
                progress_m=float(tracker.progress_m()),
                driven_m=latch["driven_m"], ticks=latch["ticks"], transformed_ticks=latch["transformed_ticks"],
                skipped=dict(latch["skipped"]), max_freed=latch["max_freed"],
                scans=(status or {}).get("scans"), verified_s=(status or {}).get("verified_s"),
                ring=(status or {}).get("rang"))
        latch.clear()
        latch.update(state="closed", settling=was == "active")
        self.state.setdefault("exit_prefix_exempt", []).append(record)
        if layer and was in ("armed", "active"):
            obstacle, ms, trackers = self.obstacle, self.ms, self.trackers
            obstacle["layer"].exit_exempt_clear(reason)
            if ms.phase in trackers:
                leg_now, leg_dir_now = trackers[ms.phase].leg_ahead()
            else:
                leg_now, leg_dir_now = np.array([tuple(float(v) for v in rear)]), 0
            obstacle["layer"].refresh(t, obstacle["applied"], obstacle["version"],
                                      current_pose=tuple(float(v) for v in rear), path_ahead=leg_now, loaded=loaded,
                                      direction=leg_dir_now)

    def permission_acting(self) -> tuple[bool, bool]:
        """Whether the permission acts on this phase's command, and whether the truck is on a docking straight
        (the permission's own reading, shared by the permission tick and its watch while paused)."""
        ms, obstacle, slam, trackers, geometry = self.ms, self.obstacle, self.slam, self.trackers, self.geometry
        # 10b-2: B never docks -- the permission acts on its whole approach (no exemption, no pocket check)
        docking_straight = (ms.phase == "approach" and getattr(self, "mission_kind", "A") != "B"
                            and trackers[ms.phase].remaining_to_goal_m() <= geometry.alignment_straight_m) or (
            ms.phase == "transport" and trackers[ms.phase].remaining_to_goal_m() <= geometry.delivery_straight_m
        )
        if obstacle.get("backoff", {}).get("phase") == ms.phase:
            # A backoff is never the delivery straight, whatever its
            # remaining length: the permission acts on it (Codex
            # checkpoint 8 P1).
            docking_straight = False
        if slam is not None and slam["docking"].get("reapproach"):
            # Nor is a D7c re-approach (Codex D7c review P1-2): the
            # permission, and the safety evaluation, act on all of it.
            docking_straight = False
        if docking_straight and ms.phase == "transport" and (prefix_m := self.exit_prefix_m()) > 0 \
                and trackers["transport"].progress_m() < prefix_m:
            # Nor is the transport's exit prefix (docs/plans/2026-10-22-riibotics-trailer-exit.md D1, Codex 2nd P1): on
            # a short transport the delivery straight's window (after arm_docking's split) can reach back into it.
            docking_straight = False
        acting = (
            ms.phase in ("observe", "approach", "transport", "return_home", "recover_withdraw", "clear_out")
            or (ms.phase == "withdraw" and obstacle["layer"].known_enabled
                and obstacle["layer"].known_config.get("withdraw_mode", "certified") == "certified")  # D5 corridor
        ) and not docking_straight
        return acting, docking_straight

    def pocket_phase_active(self, docking_straight: bool):
        """Whether the pocket check is active (the permission tick's ``pocket_phase``; also the real play
        compensation's exclusion, plan 2026-12-12-real-play-compensation D4)."""
        ms, options, pocket = self.ms, self.options, self.pocket
        pocket_phase = options.pocket_check and (ms.phase == "insert" or (ms.phase == "approach" and docking_straight))
        if (options.pocket_check and ms.phase == "approach" and pocket.get("check") is not None
                and self.operator_target()):
            # a known start's check is built before the straight: from then on the depth check answers wherever its
            # region is waived in the grid (Codex 4a P2) -- the recognised start builds it at the straight's start
            pocket_phase = True
        return pocket_phase

    KNOWN_FRAME_LEAD_M = 0.20  # the first-frame stand begins this far before the D5 straight (the brake's room)
    KNOWN_FRAME_MAX_AGE_S = 0.5  # the first depth frame's age at most when it is taken
    KNOWN_FRAME_WAIT_S = 5.0  # standing for it at most (work time), as a pocket stop

    B_HOLD_M = 0.70  # B's last straight on the wheels alone (lead 2026-12-23)
    B_HOLD_WHOLE_M = 1.5  # a way one hold takes (real_autonomy.HOLD_MAX_M)
    # B's plan, as it was taken, passes close beside another pallet on such a way: it keeps the correction it was planned
    # on. A passing one taken just before the hold turned a fork into a pallet the plan had left 27 mm to (Codex PR 1110
    # round 2 P1); a longer way cannot be driven on the wheels at all. A replan on the way changes nothing here
    b_held_whole = False

    def late_approach_hold(self, kind: str | None = None) -> bool:
        """``known_approach_late_hold`` (the real truck; mock day 2026-12-17): an A mission's registered pallet is a map
        pose, not a capture made with one correction, so its approach follows the map's corrections like a transport
        and the hold begins where the first pocket frame's stand is asked (``follow``: the D5 straight plus its lead).
        The dead reckoning is then that straight and the insert (about 1.43 m) at any distance to the pallet. B's stand
        is a map pose too, and its way round to a turned pallet is many times the hold's 1.5 m: it holds for the last
        ``B_HOLD_M`` (plan 2026-12-23-c-start-from-stand), or all of a short way close beside another pallet and of
        C's move to read. A C plan was accepted on a hold over its whole approach: it holds from the start as before. ``kind``: the mission a plan is asked for, which the core has not taken."""
        return bool(getattr(self.options, "known_approach_late_hold", False)) and (
            kind == "B" or (self.mission_kind == "B" and not self.b_held_whole)
            or (self.mission_kind == "A" and self.state.get("planning_target_source") == "operator_input"))

    def _known_first_frame(self, t: float, rear, speed_):
        """A known start's first pocket-check frame (design 2026-11-19-known-pallet-start 2): from KNOWN_FRAME_LEAD_M
        before the approach's D5 straight until the check is built, the wheels held at 0; once standing, the frame
        from ``known_pocket_frame`` (``scene`` -- what a capture carries for the check --, ``stamp_s``, ``rear``,
        ``base``, ``mission_gen``, ``phase``, ``correction``) builds the check when it is at most
        KNOWN_FRAME_MAX_AGE_S old and was acquired in the still span, and the next tick runs on. No frame
        within KNOWN_FRAME_WAIT_S ends the mission. Returns (0.0, reason) while it holds, else None."""
        ms, pocket, options, hooks = self.ms, self.pocket, self.options, self.hooks
        if not (options.pocket_check and ms.phase == "approach" and pocket.get("check") is None
                and self.operator_target()) or self.mission_kind == "B":  # 10b-2: B never inserts, no D5
            return None
        if not self.slam["stop_now"]:
            pocket.pop("first_frame_still_since", None)  # the still span ends wherever the truck is (Codex 4b P2)
        if self.trackers["approach"].remaining_to_goal_m() > self.geometry.alignment_straight_m + self.KNOWN_FRAME_LEAD_M:
            return None
        since_ = pocket.setdefault("first_frame_since", float(t))
        hooks.require(self.commands.work_elapsed(since_, t) < self.KNOWN_FRAME_WAIT_S,
                      "pocket_stop in approach: pocket_first_frame")  # checked before a late frame is taken
        if self.slam["stop_now"]:
            if self.mission_kind == "C":
                # 10b-3b: C's check is the bypass form on its frozen c_region (the region the C confirmation bound),
                # registered here WITHOUT the layer exemption -- the approach, straight included, runs on the full
                # grid; the exemption opens at the transition (``arrive``)
                region_ = tuple(float(v) for v in self.c_plan["region"])
                pocket["check"] = hooks.build_c_pocket_check(region_)
                self.state.setdefault("pocket_check", {})["first_frame"] = {"source": "c_region", "taken_s": float(t)}
                self.state.setdefault("c_mission", {})["check_registered_s"] = float(t)
                pocket.pop("first_frame_since", None)
                pocket.pop("first_frame_still_since", None)
                return 0.0, "pocket_first_frame"
            if self._real_vehicle() and getattr(self, "d5_bypassed", False):
                # 5d (real safety wiring design 7.2): the operator's D5 bypass, once standing (impl round 1 P1: the
                # first-frame stand is kept) -- no depth frame: the bypass check, built
                # by the hook without side effects, registered first, then the exemption (a failure in between leaves a
                # registered check, so the collection clears the exemption)
                axis_ = float(self.paths["approach"].poses[-1][2])
                check_ = hooks.build_bypass_pocket_check(axis_, pocket["planning_pickup"])
                pocket["check"] = check_
                region_ = check_.region_control()
                self.obstacle["layer"].exempt = region_
                self.state.setdefault("pocket_check", {})["first_frame"] = {"source": "d5_bypass", "taken_s": float(t)}
                self.state.setdefault("d5_bypass_check", []).append(
                    {"t": float(t), "region": [float(v) for v in region_], "axis_yaw": axis_,
                     "pallet": [float(pocket["planning_pickup"].x_m), float(pocket["planning_pickup"].y_m),
                                float(pocket["planning_pickup"].yaw_rad)]})
                pocket.pop("first_frame_since", None)
                pocket.pop("first_frame_still_since", None)
                return 0.0, "pocket_first_frame"  # registered: the next tick runs under the bypass check
            # design 2026-11-19-real-assembly 8: the loop's still span (a fresh stop on new samples and no earlier
            # drive still able to act; the encoder SafetySpeed's bound cannot reach 0.01 m/s on the real truck) --
            # only a frame acquired inside it, for this mission, phase and applied correction, is taken
            # the loop's own still-span start on the frames' clock when it gives one, else this tick's time
            loop_still_ = self.slam.get("still_since")
            still_ = (float(loop_still_) if loop_still_ is not None
                      else pocket.setdefault("first_frame_still_since", float(t)))
            frame_ = hooks.known_pocket_frame()
            fresh_ = (frame_ is not None and 0.0 <= t - float(frame_.stamp_s) <= self.KNOWN_FRAME_MAX_AGE_S
                      and float(frame_.stamp_s) >= still_ and frame_.mission_gen == self.commands.mission_gen
                      and frame_.phase == ms.phase
                      and tuple(float(v) for v in frame_.correction) == tuple(self._applied_now() or (0.0, 0.0, 0.0)))
            if fresh_:
                pocket["capture"] = frame_.scene
                hooks.build_pocket_check(float(self.paths["approach"].poses[-1][2]), rear, frame_.base,
                                         float(frame_.stamp_s), frame_.rear)
                self.state.setdefault("pocket_check", {})["first_frame"] = {
                    "source": "known_pocket_frame", "stamp_s": float(frame_.stamp_s), "taken_s": float(t)}
                pocket.pop("first_frame_since", None)
                pocket.pop("first_frame_still_since", None)
                return 0.0, "pocket_first_frame"  # built: the next tick runs under the check
            reason_ = "pocket_first_frame:none" if frame_ is None else "pocket_first_frame:stale"
        else:
            pocket.pop("first_frame_still_since", None)  # moving again or a gap: the span ends
            reason_ = "pocket_first_frame"
        return 0.0, reason_

    def permission(self, t: float, rear, kappa: float, requested_speed: float, loaded: bool, cusp_handed_) -> SimpleNamespace:
        """One tick of the obstacle permission while the truck follows a path (or a stall is handed over): the
        grid re-projected after a correction change, the permission's limit and its diagnostics dump, the
        docking straight and the pocket check's answer inside the pallet region, the path-blocked count, the
        N9 silence stop, the speed cap and the blocked/no-progress watch. Returns ``allowed``, ``why``,
        ``acting``, ``pocket_phase``, ``obstacle_hold`` and the capped ``requested_speed`` (the runner's
        replan reads the first four)."""
        ms, state, obstacle, slam, pocket, hooks, options = (self.ms, self.state, self.obstacle, self.slam, self.pocket,
                                                            self.hooks, self.options)
        trackers, geometry = self.trackers, self.geometry
        speed_ = self.safety_speed()  # 4d-1: the safety speed (the simulation's is the true speed exactly)
        truth_speed, truth_rear = speed_.signed_mps, hooks.truth_rear()
        obstacle_hold = False
        if slam is not None and slam["tracker"].applied is not None:
            applied_now = tuple(float(v) for v in slam["tracker"].applied[0])
        else:
            applied_now = (0.0, 0.0, 0.0)
        if applied_now != obstacle["applied"]:
            # A correction change since the snapshot (a SLAM release): the
            # grid is re-projected now, never mixed with the new pose
            # (Codex L0b P1).
            self._reproject(t, applied_now, rear, loaded)
        if requested_speed != 0.0:
            direction = 1 if requested_speed > 0 else -1
        elif cusp_handed_ is not None:
            # The stalled leg's direction (the next leg's for an occupied prefix), not the sign of
            # a standing truck's noise -- the e-stop arc must not flip side every tick.
            direction = cusp_handed_.hand_direction
        else:
            direction = None  # the safety speed's (the simulation's rule: 1 if speed > 0 else -1)
        exit_closed_ = None
        if getattr(self, "_exit_latch", None) is not None:  # exit-prefix exemption (plan D1): its common boundary
            exit_closed_ = self.exit_exempt_boundary(t, rear, loaded, "permission")
            if self.exit_exempt_open():
                self.exit_exempt_set_region(rear, kappa)
        self._note_release_standing(rear)  # the start-band release's anchor (a no-op with it off)
        # 5d (design 7.1 6): the real truck asks the layer's evidence at the latest write of this tick's DRIVE; the
        # simulation's call is as recorded (no new argument)
        ev_kw_ = {"evidence_s": float(t) + self.WRITE_MARGIN_S} if self._real_vehicle() else {}

        def layer_fn_(d_, cap_, **target_):
            # ``path_end_slack_m`` only when a real-only possible-motion check gives it (U3e-1b): the simulation's call
            # keeps its arguments as recorded
            return obstacle["layer"].limit(t, current_pose=tuple(float(v) for v in rear), curvature_inv_m=kappa,
                                           direction=d_, loaded=loaded, cap_mps=cap_, **ev_kw_, **target_)

        # U3e-1b (plan 3): the possible motion may stop within the arrival tolerance past the path end in the D5 stages
        # only (approach and insert with a pocket check) -- elsewhere the layer's 0 may not reach the output
        end_slack_ = (self._end_slack(trackers.get(ms.phase), rear)
                      if (self._real_vehicle() and ((bool(options.pocket_check) and ms.phase in ("approach", "insert")
                                                     and pocket.get("check") is not None)
                                                    # 10b-2 (Codex impl round 1 P2-4): B's approach has no pocket
                                                    # check yet ends on the same tracker tolerance
                                                    or (self.mission_kind == "B" and ms.phase == "approach")))
                      else {})
        # transport plan PR-c1 C1 (e): with the real transport core the cruise and return legs ask the requested
        # direction at its whole possible motion too (Codex PR-c rounds 2-3), at the current leg's end slack
        measured_kw_ = None
        if self._real_vehicle() and self.real_transport_core() and ms.phase in self.MEASURED_ASK_PHASES:
            tracker_ = trackers.get(ms.phase)
            leg_dir_ = tracker_.leg_ahead()[1] if tracker_ is not None else None
            # the slack only at the installed path's own end, asked its way (Codex PR-c round 5 P2): another way, none
            measured_kw_ = (self._end_slack(tracker_, rear)
                            if direction is not None and leg_dir_ is not None
                            and (1 if leg_dir_ >= 0 else -1) == direction else {})
        diag_ = self.real_transport_core()
        if diag_:
            self._limit_trace = None
        allowed, why, motion_hold_, directions_, unsure_ = self._direction_limits(
            layer_fn_, speed_, direction, max(abs(requested_speed), speed_.bound_mps), end_slack_,
            measured_kw=measured_kw_, diag=diag_)
        # 8.1 record (docs/plans/2026-12-08-real-leg-end-creep.md): on a hold, the leg end's distance, the reading's
        # width over half a second and whether the leg end's slack decided it, so a stall tells width, distance and
        # arrival apart (the motion_hold row already carries the tracker's leg-end values)
        # 8.1 (docs/plans/2026-12-08-real-leg-end-creep.md): a hold decided by the leg end's slack is the loop's to
        # tell from an obstacle's (``end_hold_t``); without one, the new command near the end is capped under it
        self.end_hold_t = None
        self._leg_end_note = None
        if measured_kw_ and direction is not None and bool(speed_.valid):
            width_ = self._leg_end_width(t, speed_)  # every such tick, held or not
            if motion_hold_:
                if self._end_slack_decided():
                    self.end_hold_t = float(t)
                self._leg_end_note = {"ahead_m": self._diag_value(measured_kw_.get("path_end_ahead_m")),
                                      "width_mps": width_, "end_hold": self.end_hold_t is not None}
            elif allowed > 0.0:
                cap_ = self._leg_end_cap(layer_fn_, direction, speed_, measured_kw_, requested_speed, width_)
                if cap_ is not None and cap_ < allowed:
                    allowed, why = cap_, "leg_end_cap"
        if diag_:
            # 8.1 follow-up 2 D1: this tick's hold values for the loop's motion_hold row (the loop takes the key)
            self._note_motion_hold(t, speed_, measured_kw_, end_slack_)
        limit_basis_ = state.pop("limit_basis", None) if isinstance(state, dict) else None
        if direction is None:
            direction = directions_[0]  # what the rest of the tick records (unsure: the first checked)
        # the layer latency budget (plan 2026-11-11): a watchdog stop over overdue_end_s in a row ends the mission; a
        # watchdog stop holds the wheels in every phase, acting or not (Codex impl review P1)
        if why == "layer_latency_exceeded":  # asked only then: no new hook call on a recorded tick (replay gate)
            hooks.require(False, "layer_latency_exceeded")
        budget_stop_ = why == "layer_overdue"
        # 4d-1: an invalid safety speed, or a failed braking check, holds the wheels, acting or not (Codex 4d-1 3rd P1)
        speed_hold_ = self._speed_hold(speed_) or motion_hold_
        if self._speed_hold(speed_):
            allowed, why = 0.0, "safety_speed_invalid"
        if self.exit_exempt_open() and allowed > self.EXIT_EXEMPT_SPEED_MPS:
            allowed = self.EXIT_EXEMPT_SPEED_MPS  # the extract's cruise while exempt (plan D1)
        if exit_closed_ == "watch":
            # plan D2: the tick the watch rang stops the wheels, whatever the general limit allows beyond the stop arc
            # (Codex impl P1-2)
            allowed, why = 0.0, "exit_watch"
        dumped_phases = obstacle.setdefault("dumped_phases", set())
        if allowed == 0.0 and why in ("unknown", "occupied") and t > 5.0 and (
            obstacle.get("dumps", 0) < 4 or ms.phase not in dumped_phases
        ):
            dumped_phases.add(ms.phase)
            # Diagnostics: the snapshot and the check inputs of the first unknown stops.
            obstacle["dumps"] = obstacle.get("dumps", 0) + 1
            snap_ = obstacle["layer"].snapshot
            hooks.save_npz(
                f"obstacle_dump_{obstacle['dumps']}.npz",
                state=snap_.state, free_stamp=snap_.free_stamp,
                origin=[snap_.origin_x_m, snap_.origin_y_m], res=snap_.resolution_m,
                t=t, rear=np.asarray(rear, dtype=float), truth_rear=self._npz_value(truth_rear),
                **self._npz_flag("truth_rear", truth_rear),
                kappa=kappa, direction=direction, loaded=loaded,
                requested=requested_speed, phase=ms.phase, why=why,
                # (4d-2a: the real truck's speed here is the measured safety speed, not truth -- kept apart)
                truth_speed=self._npz_value(None) if self._real_vehicle() else truth_speed,
                **({"truth_speed_unjudgeable": True, "safety_speed_mps": speed_.signed_mps,
                    "safety_speed_bound_mps": speed_.bound_mps} if self._real_vehicle() else {}),
                leg=(trackers[ms.phase].leg_ahead()[0] if ms.phase in trackers else np.zeros((0, 3))),
                correction=np.asarray(obstacle["applied"], dtype=float), version=obstacle["version"],
                stamp=snap_.stamp_s,
                blocked_cells=np.asarray(
                    getattr(getattr(obstacle["layer"].permission, "last_estop", None), "blocked_cells", ()),
                    dtype=np.int64,
                ).reshape(-1, 2),
                path_blocked_cells=np.asarray(
                    getattr(obstacle["layer"].permission.path_check, "blocked_cells", ()),
                    dtype=np.int64,
                ).reshape(-1, 2),
                **{
                    f"raw_{name}_{part}": np.asarray(arr, dtype=float)
                    for name, values in obstacle.get("last_raw", ({}, None, None))[0].items()
                    for part, arr in zip(("d", "hit", "own", "limit"), values)
                },
                raw_base=obstacle.get("last_raw", ({}, np.zeros(3), np.zeros(4)))[1],
                raw_q=obstacle.get("last_raw", ({}, np.zeros(3), np.zeros(4)))[2],
            )
        ticks = obstacle["ticks"]
        ticks[ms.phase] = ticks.get(ms.phase, 0) + 1
        low = obstacle["min_allowed"]
        low[ms.phase] = min(low.get(ms.phase, float("inf")), allowed)
        acting, docking_straight = self.permission_acting()
        pocket_phase = self.pocket_phase_active(docking_straight)
        first_frame_ = self._known_first_frame(t, rear, speed_)
        if first_frame_ is None:
            stand_ = self.slam_jump_why() or self.insert_side_why()  # stood as the first frame is
            first_frame_ = None if stand_ is None else (0.0, stand_)
        if first_frame_ is not None:
            # design 2026-11-19-known-pallet-start 2: a known start has no capture -- the check's first depth frame is
            # taken standing before the straight it applies to; the straight is not entered without it
            acting, speed_hold_, (allowed, why) = True, True, first_frame_  # held whatever the obstacle switch
        gate_only = False
        if int(getattr(options, "restart_confirm_scans", 0) or 0) > 0 and acting and not pocket_phase:
            # docs/plans/2026-10-25-restart-confirmation.md: on the permission's own limit only (before the pocket
            # check and the D4 path-blocked stop); off, nothing is read
            allowed, why, gate_only = self._restart_gate(t, allowed, why)
        if pocket_phase and first_frame_ is None:
            # D5: the approach straight and the insertion run under the
            # permission too; inside the pallet region the depth check
            # answers (its region is waived in the grid only while set).
            acting = True
            real_ = self._real_vehicle()
            # 5d (design 7.2): the real truck's D5 bypass check (read only on the real truck: a recorded Isaac check
            # proxy answers no new attribute read)
            bypass_ = real_ and pocket["check"] is not None and getattr(pocket["check"], "bypass", False)
            if pocket["check"] is None:
                allowed, why = 0.0, "pocket_missing"
            elif pocket.get("await_still_frame"):
                allowed, why = 0.0, "pocket_settle"
            elif (
                ms.phase == "approach" and not pocket.get("mid_still_done") and not bypass_
                and trackers[ms.phase].remaining_to_goal_m() <= 0.45
            ):
                # D5: one standing frame with the camera about 1.2 m from
                # the face. Closer, the band's sides before the face
                # leave the view; farther, the depth noise is wider than
                # their 5 cm to the face; passing at speed, the frame's
                # pose uncertainty is (L3c v27 seed 2: 27 voxels never seen).
                pocket["mid_still_done"] = True
                pocket["await_still_frame"] = True
                allowed, why = 0.0, "pocket_settle"
            elif real_:
                # 5d (design 7.1): every possible direction, whatever their number (the old direction_unsure stop is
                # replaced by the per-direction answers)
                allowed, why, hold_ = self._pocket_query(t, rear, kappa, requested_speed, speed_,
                                                         float(hooks.lift_position()), allowed, why, layer_fn_,
                                                         end_slack_)
                speed_hold_ = speed_hold_ or hold_
                if ms.phase == "approach" and not pocket.get("mid_still_done") and not bypass_:
                    cap = max(0.05, math.sqrt(2.0 * options.mid_still_decel_mps2
                                              * max(0.0, trackers[ms.phase].remaining_to_goal_m() - 0.45)))
                    if cap < allowed:
                        allowed, why = cap, "pocket_settle_brake"  # the planned standing frame's brake (as below)
                if why not in ("ok", "pocket_settle_brake") and pocket.get("last_reason") != why:
                    pocket["last_reason"] = why  # a stop that ends the run leaves its evidence (as below)
                    state.setdefault("pocket_check", {}).update(
                        pocket["check"].summary(), frames_read=pocket.get("frames_read", 0), last_reason=why,
                        last_reason_s=t, last_reason_rear=[float(v) for v in rear],
                    )
            else:
                lp, wp = pocket["check"].limit(
                    t, tuple(float(v) for v in rear), kappa, direction,
                    max(abs(requested_speed), speed_.bound_mps, self._residual_speed(direction)),
                    float(hooks.lift_position()),
                )
                if lp < allowed:
                    allowed, why = lp, wp
                if self._residual_speed(direction) > lp:  # real only: an unconfirmed faster output holds (P1-9)
                    allowed, why, speed_hold_ = 0.0, (wp if wp != "ok" else "residual_over_allowed"), True
                    self.state["motion_hold"] = why
                if ms.phase == "approach" and not pocket.get("mid_still_done"):
                    # The standing frame is a planned stop: brake into it at
                    # MID_STILL_DECEL_MPS2, not as a step (L3c v35 seed 4: a step
                    # from 0.53 m/s locked an odometry wheel, the held pose fell
                    # 1.85 cm behind and the face read as an obstacle).
                    cap = max(0.05, math.sqrt(2.0 * options.mid_still_decel_mps2
                                              * max(0.0, trackers[ms.phase].remaining_to_goal_m() - 0.45)))
                    if cap < allowed:
                        allowed, why = cap, "pocket_settle_brake"
                if wp != "ok" and pocket.get("last_reason") != wp:
                    # Kept now: a stop that ends the run must leave its evidence.
                    pocket["last_reason"] = wp
                    state.setdefault("pocket_check", {}).update(
                        pocket["check"].summary(), frames_read=pocket["frames_read"], last_reason=wp,
                        last_reason_s=t, last_reason_rear=[float(v) for v in rear],
                    )
            # A docking segment does not replan (plan D4): held at 0 for
            # 5 s, the check's reason ends the run.
            if allowed == 0.0:
                if self._real_vehicle():
                    # ws1 26271 (hil_raised): the real truck's 5 s belong to the stage held -- an approach's last held
                    # tick does not run on through the raise_pick stand into the insert's first tick
                    stage_ = [ms.phase, float(ms.phase_started)]
                    if pocket.get("zero_stage") != stage_:
                        pocket.pop("zero_since", None)
                        pocket["zero_stage"] = stage_
                pocket.setdefault("zero_since", t)
                hooks.require(self.commands.work_elapsed(pocket["zero_since"], t) < 5.0, f"pocket_stop in {ms.phase}: {why}")
            else:
                pocket.pop("zero_since", None)
        # Plan D4: an occupied cell on the path ahead stops the truck where
        # it is, so the replan starts with room to manoeuvre -- creeping up
        # to the obstacle left a 2 m-radius truck boxed in (L3b v24-v27).
        # 0.3 s of a blocked path first: a passing mark does not stop it.
        check_now = obstacle["layer"].permission.path_check
        path_blocked = (
            options.grid_planning and acting and ms.phase in ("observe", "transport", "return_home")
            and check_now is not None and check_now.blocked == "occupied"
        )
        obstacle["path_blocked_ticks"] = obstacle.get("path_blocked_ticks", 0) + 1 if path_blocked else 0
        # The permission's own limit, applied to the wheels as a step
        # (the stop it was measured with); the path-blocked stop below
        # is a planned one and brakes on the slew.
        # (an invalid safety speed holds the wheels whatever the obstacle switch says, Codex 4d-1 2nd P1)
        obstacle["permission_cap"] = (t, float(allowed)) if (
            (options.obstacle_act and (acting or budget_stop_)) or speed_hold_) else None
        if obstacle["permission_cap"] is not None and allowed == 0.0 and why.startswith("sensor_silent"):
            # N9 deadlines: the permission's zero reaches the wheels as a
            # step through the final cap whatever the tracker asks (Codex
            # checkpoint 11): the first such tick, and the stop it ends in.
            trace = obstacle.setdefault("silence_trace", {})
            trace.setdefault("first_zero_s", t)
            trace.setdefault("reason", why)
            trace.setdefault("speed_at_zero_mps", speed_.bound_mps)
            trace.setdefault("rear_at_zero", self._pose_list(truth_rear))
            # The stop is the start of the final standing: a slow instant followed by
            # motion is not it (Codex stage-1 3rd P2), so moving again clears it.
            if speed_.standing(0.01):
                if "stopped_s" not in trace:
                    trace["stopped_s"] = t
                    trace["rear_stopped"] = self._pose_list(truth_rear)
            elif "stopped_s" in trace:
                trace.setdefault("interrupted_stops_s", []).append(trace.pop("stopped_s"))
                trace.pop("rear_stopped", None)
            # The N9 outcome: stopped and standing 1 s (Codex stage-1 P1-1, 2nd P2-4) ends the run.
            hooks.require(not ("stopped_s" in trace and t - trace["stopped_s"] >= 1.0), "sensor_silence_stopped")
        path_stop_ = False
        if obstacle["path_blocked_ticks"] >= ticks_for(self.PATH_BLOCKED_S, self._tick_dt()) and allowed > 0.0:
            allowed, why = 0.0, "occupied"
            path_stop_ = True
        if diag_:
            self._note_occupied_cells(allowed, why, check_now if path_stop_ else None)
        self.last_permission = (float(allowed), why)  # for the safety state's reason (E8)
        if abs(requested_speed) > allowed + 1e-9:
            obstacle["slowed"][ms.phase] = obstacle["slowed"].get(ms.phase, 0) + 1
            key = f"{ms.phase}:{why}"
            obstacle["reasons"][key] = obstacle["reasons"].get(key, 0) + 1
            if (options.obstacle_act and (acting or budget_stop_)) or speed_hold_:
                requested_speed = math.copysign(allowed, requested_speed)
                # Zero allowed: the emergency stop the check assumed --
                # wheels to zero, steering held (Codex L0b P1).
                obstacle_hold = allowed == 0.0
        if budget_stop_ and requested_speed != 0.0:
            # the layer latency budget's online invariant (plan 2026-11-11): a watchdog tick never drives -- the
            # final command, after every override (Codex impl review P1)
            lb_ = self.state.setdefault("layer_budget", {})
            lb_["invariant_violations"] = lb_.get("invariant_violations", 0) + 1
        # Stop, replan, resume (plan D4): blocked by an obstacle and standing.
        stopped_now = slam["stop_now"] if slam is not None else float(np.linalg.norm(self._truth("truth_velocity")[:2])) < 0.01
        # Plan cusp position stall v7: an occupied prefix of the next leg (the current leg's check
        # ends at the cusp and cannot see it) counts as a blocked path while it stays.
        cusp_prefix_blocked_ = cusp_handed_ is not None and cusp_handed_.prefix_occupied_now
        if (
            options.grid_planning
            and acting
            and ms.phase in ("observe", "transport", "return_home")
            and ((allowed == 0.0 and why == "occupied") or cusp_prefix_blocked_)
            and stopped_now
            and not gate_only
        ):
            obstacle["blocked_ticks"] = obstacle.get("blocked_ticks", 0) + 1
        elif not gate_only:
            obstacle["blocked_ticks"] = 0
        # (a restart-confirmation tick neither counts nor resets the blocked stop: the raw limit allowed a restart)
        if self.real_transport_core():
            self._note_covered(t, allowed, why)
        if self.real_transport_core() and not gate_only:
            # 8.1 follow-up D1: the real core's own accumulated hold (blocked_ticks stays the Isaac runner's)
            blocked_now_ = bool(acting and obstacle_hold and why == "occupied")
            self._blocked_tick(t, rear, blocked_now_)
        progress_left = trackers[ms.phase].remaining_to_goal_m()
        watch = obstacle.setdefault("progress", {})
        # #23 C1: on the real core one baseline per installed tracker (a held reference, compared by identity, kept
        # outside the recorded dict): any install mid-phase -- the stop replan's, a live leg's, a release's -- starts
        # it again without a clear at each site. Off the real core the per-site clears stay the only restarts.
        new_tracker = self.real_transport_core() and getattr(self, "_progress_tracker", None) is not trackers[ms.phase]
        if new_tracker or watch.get("phase") != ms.phase or not acting or progress_left < watch["best_m"] - 1.0:
            watch.update(phase=ms.phase, best_m=progress_left, since_s=t)
            if self.real_transport_core():
                self._progress_tracker = trackers[ms.phase]
                self._near_trail, self._blocked_since_s = deque(), None
        if self.real_transport_core() and not gate_only:
            if not stopped_now or self._blocked_seen_s is None or t - self._blocked_seen_s > 1.0:
                self._blocked_since_s = None
            if blocked_now_:
                self._blocked_seen_s = float(t)
                if stopped_now and self._blocked_since_s is None:
                    self._blocked_since_s = float(t)
        stalled_ = options.grid_planning and acting and self.docking_elapsed(watch["since_s"], t) > PROGRESS_LIMIT_S
        goes_on_ = ms.phase in REAL_PROGRESS_WARN_PHASES
        if self.real_transport_core() and ms.phase in ("approach", "insert"):
            # lead 2026-12-17: near the pallet a slow truck is warned and goes on; less than ``TRACKING_GOES_ON_M``
            # nearer over the last minute is the end, and so is a minute at rest before a blocked way (an applied SLAM
            # correction moves the pose, not the truck)
            goes_on_ = self._near_goes_on(t, trackers[ms.phase].here_to_goal_m()) and not (
                self._blocked_since_s is not None
                and self.commands.work_elapsed(self._blocked_since_s, t) > PROGRESS_LIMIT_S)
            stalled_ = stalled_ or (options.grid_planning and acting and not goes_on_)
        if stalled_ and self.real_transport_core() and goes_on_:
            # #23 C2: on the real truck a missing progress in transport / return_home is shown and recorded, the watch
            # restarts from now, and the run goes on under its stopping protections (no replan asked from here: its
            # grid wait would be a new end and it would spend the stop replans a measured cusp stop needs)
            last_ = ms.last_tracking
            hooks.warn(t, "progress_stalled", {
                "phase": ms.phase, "leg": int(getattr(trackers[ms.phase], "leg_index", -1)),
                "best_m": float(watch["best_m"]), "remaining_m": float(progress_left),
                "since_s": float(watch["since_s"]), "stalled_s": float(self.commands.work_elapsed(watch["since_s"], t)),
                "position_error_m": None if last_ is None else float(last_.position_error_m),
                "yaw_error_rad": None if last_ is None else float(last_.yaw_error_rad)},
                key=(ms.phase, float(watch["since_s"])))
            watch.update(phase=ms.phase, best_m=progress_left, since_s=t)
        else:
            if stalled_ and self.blocked_wait(t) is not None:
                hooks.require(False, f"obstacle_no_progress in {ms.phase}: blocked")  # the way ahead, for the operator
            hooks.require(not stalled_, f"obstacle_no_progress in {ms.phase}")
        self.permit_stop_tick(t, rear, allowed, why, acting, gate_only=gate_only)
        if getattr(self, "_exit_latch", None) is not None:
            self.exit_exempt_tick_end(t, rear, loaded, allowed, why, gate_only)
        if getattr(options, "occupied_dumps", False):
            # diagnostic (docs/validation/2026-11-09-live-riib-v2-lifecycle4-confirmation.md 2), on the final allowed of
            # this tick (the D4 path-blocked stop included): a hold's start, ages and release; the transport's entry
            occ_ = self._occupied_state()
            estop_cells_ = getattr(getattr(obstacle["layer"].permission, "last_estop", None), "blocked_cells", ())
            path_cells_ = getattr(obstacle["layer"].permission.path_check, "blocked_cells", ())
            common_ = dict(kappa=kappa, direction=direction, loaded=loaded, why=why, allowed=float(allowed),
                           path_blocked_ticks=int(obstacle.get("path_blocked_ticks", 0)), blocked_cells=estop_cells_,
                           path_blocked_cells=path_cells_)
            holds_ = occ_["holds"]
            age_ = holds_.tick(t, acting and allowed == 0.0 and why in ("unknown", "occupied"))
            if age_ is not None:
                self._occupied_dump("hold", t, rear, truth_rear, hold_age_s=age_, hold_since_s=holds_.since,
                                    hold_episode=holds_.episode, **common_)
            elif holds_.release_due:
                holds_.release_taken()
                self._occupied_dump("hold_release", t, rear, truth_rear, held_s=holds_.released_after_s,
                                    hold_episode=holds_.episode, **common_)
            dest_ = getattr(getattr(options, "scenario", None), "destination", None)
            mid_ = self.commands.mission_id
            if (ms.phase == "transport" and dest_ is not None and mid_ not in occ_["entries"]
                    and math.hypot(float(rear[0]) - float(dest_.x_m), float(rear[1]) - float(dest_.y_m))
                    <= ENTRY_RADIUS_M):
                occ_["entries"].add(mid_)
                self._occupied_dump("entry", t, rear, truth_rear, **common_)
        return SimpleNamespace(allowed=allowed, why=why, acting=acting, pocket_phase=pocket_phase,
                               obstacle_hold=obstacle_hold, requested_speed=requested_speed,
                               direction=direction, motion_hold=bool(motion_hold_), unsure=bool(unsure_),
                               limit_basis=limit_basis_)

    def permit_stop_tick(self, t: float, rear, allowed: float, why: str, acting: bool, *, gate_only: bool = False) -> None:
        """P6 (docs/plans/2026-10-23-planner-permission-clearance.md 3 P6): a scene layout's travel leg the acting
        permission holds at zero for an occupied cell ``PERMIT_STOP_S`` (work time) raises the scene-mode replan
        device's ``permit_stop`` request -- the cells it blocks on, read when the device plans, as obstacles and the
        clearance ``PERMIT_STOP_CLEARANCE_ADD_M`` wider. Not while the device runs a request; a spent budget ends
        the mission with the device's reason. ``--permit-stop-replan off`` (and a record from before the option)
        leaves it out."""
        from forklift_core.mission.permit_stop import (PERMIT_STOP_CLEARANCE_ADD_M, PERMIT_STOP_GAP_S, PERMIT_STOP_S,
                                                       current_blocked_rectangles)

        options, obstacle = self.options, self.obstacle
        tracker_ = self.trackers.get(self.ms.phase)
        key_ = (self.ms.phase, id(tracker_))
        watching = (
            getattr(options, "permit_stop_replan", "off") == "on" and not getattr(options, "grid_planning", False)
            and getattr(options, "obstacle_act", False) and acting and allowed == 0.0 and why == "occupied"
            and obstacle is not None and not self.scene_replan.active() and self.scene_replan_allowed()
            # one request per leg and tracker: a request handed back standing leaves the leg to the permission as
            # without the trigger (a replan that installed starts a new tracker); none after a spent budget
            and key_ != self.permit_stop_raised_key and not self.permit_stop_spent
        )
        if not watching:
            self.permit_stop_since = None
            return
        last_ = self.permit_stop_since
        if gate_only:
            # docs/plans/2026-10-25-restart-confirmation.md R2: the raw limit allowed a restart and only the
            # confirmation held the wheels -- the watch pauses: this tick's work time is kept apart and taken off the
            # held time (its start stays: the work clock skips pauses and plan waits, so moving the start by a
            # tick's work time would not take off the same amount, Codex plan re-review P2), neither counting this
            # tick nor starting over. Only a live stretch pauses: the watch's own checks (eligibility above, the
            # leg and tracker, a gap) come first, and a stretch they end starts again on the next real zero (Codex
            # implementation review P2).
            if last_ is None or last_["key"] != key_ or t - last_["last_s"] > PERMIT_STOP_GAP_S:
                self.permit_stop_since = None
                return
            last_["gate_s"] = last_.get("gate_s", 0.0) + self.commands.work_elapsed(last_["last_s"], t)
            last_["last_s"] = t
            return
        if last_ is None or last_["key"] != key_ or t - last_["last_s"] > PERMIT_STOP_GAP_S:
            # A new stretch: the first tick, another leg or tracker (a replan installed one), or a gap in the watch's
            # ticks -- the device owning them, a pause (Codex implementation review P3).
            self.permit_stop_since = {"since_s": t, "last_s": t, "key": key_}
            return
        last_["last_s"] = t
        since_ = last_["since_s"]
        held_ = self.commands.work_elapsed(since_, t) - last_.get("gate_s", 0.0)
        if held_ < PERMIT_STOP_S - 1e-9:
            return
        self.permit_stop_since = None
        layer_, hooks_, phase_ = obstacle["layer"], self.hooks, self.ms.phase

        def obstacles_():
            # Read when the device plans (after its release and re-projection): the leg ahead and the stop arc
            # checked again on the snapshot of that moment (Codex implementation review P2).
            tr_ = self.trackers.get(phase_)
            esc_ = self.scene_escape
            if esc_ is not None and tr_ is not None and esc_.get("tracker") is tr_:
                tr_ = esc_["leg_tracker"]  # after an escape: the leg it left, not the escape (Codex review P2-3)
            leg_, dir_ = tr_.leg_ahead() if tr_ is not None else (np.zeros((0, 3)), -1)
            return current_blocked_rectangles(
                layer_, rear=hooks_.rear(), leg=leg_, direction=int(dir_) or -1, loaded=bool(hooks_.loaded()),
                kappa=float(hooks_.held_kappa()),
                speed_cap_mps=float(tr_.config.cruise_speed_mps) if tr_ is not None else 0.18)

        self.permit_stop_raised_key = key_
        why_ = self.scene_replan_request(
            t, "permit_stop", rear=rear,
            extra_obstacles_fn=obstacles_,
            clearance_m=float(options.planner_config.clearance_m) + PERMIT_STOP_CLEARANCE_ADD_M,
            detail={"why": why, "since_s": float(since_), "held_s": float(held_)})
        if why_ is not None:
            # A spent budget (the device recorded it): the truck stands under the permission as without the trigger
            # for the rest of the mission -- a stop that may clear never ends the mission (Isaac p6_24f83a14).
            self.permit_stop_spent = True
            self.scene_raised = False

    def blocked_replan(self, t: float, rear, kappa: float, requested_speed: float) -> SimpleNamespace:
        """Stop, replan, resume (plan D4) once the truck has stood blocked for a second or a replan is forced:
        the release a backoff or a D7c re-approach needs, the replan of the leg (an escape straight first when
        the start is inside the clearance, then clearance 0, other observation candidates before recognition,
        the whole mission again after it), and what is installed -- an escape, a backoff, a wait, the same
        path or the new path. Returns the control pose (moved by a release) and the requested speed."""
        if self.bottom_deck_leg_active():
            # Plan 2026-10-19 task 4: a side leg is replanned to its own stand only, released first; its failure
            # ends the face -- never the far candidates or the mission replan below (Codex design round 1 P2).
            self.obstacle["blocked_ticks"] = 0
            out_ = self.bottom_deck_recover(t, rear, "blocked")
            return SimpleNamespace(rear=out_.rear, requested_speed=0.0)
        ms, state, obstacle, slam, pocket, hooks, options = (self.ms, self.state, self.obstacle, self.slam, self.pocket,
                                                            self.hooks, self.options)
        paths, trackers, geometry = self.paths, self.trackers, self.geometry
        planner_config, travel_config, scenario = options.planner_config, options.travel_config, options.scenario
        return_to_pose, pickup_bounds, mission_stages = options.return_to_pose, options.pickup_bounds, options.mission_stages
        observe_bounds_ = self.observe_bounds()
        BACKOFF_M, BACKOFF_SPEED_MPS, BACKOFF_PER_LEG, ESCAPE_PER_LEG = (
            options.backoff_m, options.backoff_speed_mps, options.backoff_per_leg, options.escape_per_leg)
        require, wall, same_path, path_stats, path_record = (hooks.require, hooks.wall, hooks.same_path, hooks.path_stats,
                                                             hooks.path_record)
        realign_active, realign_install, release_and_carry, release_after_backoff, slam_rear = (
            self.realign_active, self.realign_install, self.release_and_carry, self.release_after_backoff,
            hooks.slam_rear)
        grid_world, grid_kwargs, plan_observation_leg, plan_return_leg, plan_transport = (
            hooks.grid_world, hooks.grid_kwargs, hooks.plan_observation_leg, hooks.plan_return_leg, hooks.plan_transport)
        transport_replan, find_escape, escape_leg, final_straight_prefix = (
            self.transport_replan, self.find_escape, self.escape_leg, hooks.final_straight_prefix)
        apply_tracker_profile, arm_docking = self.apply_tracker_profile, self.arm_docking
        # Plan D8 S4c-3 stage 2: as above, an obstacle recovery held in the realignment.
        require(not (ms.phase == "observe" and realign_active() and slam is not None
                     and slam["tracker"].mode == "holding"), "near_capture_realign_held_recovery")
        obstacle["blocked_ticks"] = 0
        perm_ = obstacle["layer"].permission
        # Plan v4 D4: which check stopped the truck, at what steering -- read before a release
        # (a backoff's end released already and kept what it read before).
        pre_ = (obstacle["backoff"].pop("stop_cause", None)
                if obstacle.get("backoff", {}).get("phase") == ms.phase else None)
        stop_cause_ = {
            **(pre_ or {"path": getattr(perm_.path_check, "blocked", None),
                        "estop": getattr(getattr(perm_, "last_estop", None), "blocked", None)}),
            "kappa_inv_m": float(kappa),
            "read": "backoff_end" if pre_ is not None else "recovery",
        }
        if ms.phase == "transport" and slam is not None and slam["docking"].get("reapproach"):
            # Plan D7c: a re-approach path is replaced released, never as
            # a long held manoeuvre (Codex D7c re-review P2-5).
            released_ = release_and_carry(t)
            if released_["released"]:
                rear = slam_rear(t)
                hooks.set_rear(rear)  # the runner's closures (grid_kwargs, ...) read its rear (Codex slice-3 P2)
                slam["control"][-1][1:4] = rear.tolist()
        elif obstacle.get("backoff", {}).get("phase") == ms.phase:
            released_b = release_after_backoff(t, "release_in_backoff_recovery")  # plan v4 E3
            if released_b is not None:
                rear = released_b
                hooks.set_rear(rear)  # the runner's closures (grid_kwargs, ...) read its rear (Codex slice-3 P2)
        start = PlanningPose(float(rear[0]), float(rear[1]), float(rear[2]))
        replan_start = wall()
        tight = replace(planner_config, clearance_m=0.0)
        tight_travel = replace(travel_config, clearance_m=0.0) if travel_config is not None else None
        # One shared 20 s budget for the whole replan (plan D3):
        # retries and other candidates included.
        obstacle["deadline"] = wall() + determinism.budget(20.0)  # the cap in a deterministic run (D6)
        if ms.phase == "observe" and obstacle.get("pickup_estimate") is not None:
            # After recognition half the shared budget goes to this leg,
            # the rest to the mission replan below if it fails
            # (Codex checkpoint P2: one 20 s budget for the whole replan).
            obstacle["deadline"] = replan_start + determinism.budget(10.0)
        if ms.phase == "observe":
            target = PlanningPose(*(float(v) for v in paths["observe"].poses[-1]))
            replanned = plan_observation_leg(
                grid_world(scenario), target, planner_config, geometry=geometry,
                start_rear=start, pickup_bounds=observe_bounds_, extended=False,
                **grid_kwargs("observe"),
            )
        elif ms.phase == "transport":
            replanned = transport_replan(start, *self.loaded_planner_configs())  # the loaded curvature rule
        else:
            back = scenario if slam is None else slam.get("return_scenario", slam.get("transport_scenario", scenario))
            replanned = plan_return_leg(
                grid_world(back), start, return_to_pose, planner_config, geometry=geometry,
                travel_config=travel_config, **grid_kwargs("return", back.destination),
            )
        escape_, escape_cands_, escape_skips_back_ = None, None, False
        leg_dir_e = obstacle.get("backoff", {}).get("leg_dir")
        if leg_dir_e is None and ms.phase in trackers:
            leg_dir_e = trackers[ms.phase].leg_ahead()[1] or 1
        if (
            replanned.status == "invalid_start" and ms.phase in ("transport", "return_home")
            and obstacle.setdefault("escapes", {}).get(ms.phase, 0) < ESCAPE_PER_LEG
            and not (ms.phase == "transport" and slam is not None
                     and (slam["docking"].get("reapproach") or slam["docking"].get("accepted_any")))
        ):
            # Obstacle recovery v4 E1/E2: the start is inside the planning clearance -- look
            # for a straight escape before the clearance-0 replan (smoke 2382).
            escape_, escape_cands_ = find_escape(t, rear, leg_dir_e, kappa)
            old_d_ = -1 if leg_dir_e >= 0 else 1
            escape_skips_back_ = any(
                c.direction == old_d_ and abs(c.length_m - BACKOFF_M) < 1e-9 and not c.sweep_free
                for c in escape_cands_
            )
            if escape_ is not None:
                from forklift_core.control import escape as esc_

                poses_e = esc_.straight(rear, escape_.direction, escape_.length_m)
                replanned = PlanResult(
                    True, "escape", poses_e, np.full(len(poses_e), escape_.direction, dtype=np.int8),
                    np.zeros(len(poses_e)), escape_.length_m, 0,
                )
        # Plan v4 D4: the clearance of the plan finally adopted.
        clearance_used_ = float(
            (travel_config if ms.phase in ("transport", "return_home") and travel_config is not None
             else planner_config).clearance_m)
        if replanned.status in ("invalid_start", "no_path"):
            # The truck stopped closer to the obstacle than the planning
            # clearance (the stop guards the volume ahead, not the
            # sides): replan once with no clearance. The grid's swelling
            # already holds the placement error and the permission
            # still guards every tick.
            if ms.phase == "observe":
                replanned = plan_observation_leg(
                    grid_world(scenario), target, tight, geometry=geometry,
                    start_rear=start, pickup_bounds=observe_bounds_, extended=False,
                    **grid_kwargs("observe"),
                )
            elif ms.phase == "transport":
                replanned = transport_replan(start, *self.loaded_tight_configs(tight, tight_travel))
            else:
                replanned = plan_return_leg(
                    grid_world(back), start, return_to_pose, tight, geometry=geometry,
                    travel_config=tight_travel, **grid_kwargs("return", back.destination),
                )
            obstacle.setdefault("tight_replans", 0)
            obstacle["tight_replans"] += 1
            clearance_used_ = 0.0
        if not replanned.success:
            # Diagnostics: the inputs of the failed replan, for a CPU replay.
            failed_grid = grid_kwargs("observe" if ms.phase == "observe" else None)
            hooks.save_npz(
                f"obstacle_replan_fail_{len(obstacle['replans'])}.npz",
                occupied=failed_grid["occupancy"].occupied,
                origin=[failed_grid["occupancy"].origin_x_m, failed_grid["occupancy"].origin_y_m],
                res=failed_grid["occupancy"].resolution_m,
                start=[start.x_m, start.y_m, start.yaw_rad],
                target=[target.x_m, target.y_m, target.yaw_rad] if ms.phase == "observe" else [np.nan] * 3,
                phase=ms.phase, status=replanned.status,
                pickup_obstacle=(
                    [failed_grid["pickup_obstacle"].x_m, failed_grid["pickup_obstacle"].y_m,
                     failed_grid["pickup_obstacle"].length_m, failed_grid["pickup_obstacle"].width_m,
                     failed_grid["pickup_obstacle"].yaw_rad] if "pickup_obstacle" in failed_grid else []
                ),
            )
        if not replanned.success and ms.phase == "observe" and obstacle.get("pickup_estimate") is None:
            # Before recognition only: the way to this observation point
            # is blocked, so try the remaining observation candidates
            # from here, as an unreachable candidate is handled at the
            # first plan. After recognition the leg goes to the near
            # capture and another observation point would be wrong.
            while ms.next_candidate_index < len(options.observation_waypoints):
                candidate_index = ms.next_candidate_index
                ms.next_candidate_index += 1
                coordinates = options.observation_waypoints[candidate_index]
                candidate_plan = plan_observation_leg(
                    grid_world(scenario), PlanningPose(*(float(v) for v in coordinates)),
                    tight, geometry=geometry, start_rear=start,
                    pickup_bounds=observe_bounds_, extended=False, **grid_kwargs("observe"),
                )
                state["observation_candidates"].append(
                    {"candidate_index": candidate_index, "pose": list(coordinates),
                     "start_rear": [float(v) for v in rear], "success": candidate_plan.success,
                     "status": candidate_plan.status, "after": "obstacle_block",
                     "analytic_expansion_interval": candidate_plan.analytic_expansion_interval,
                     "search_attempts": [list(entry) for entry in candidate_plan.search_attempts]}
                )
                if candidate_plan.success:
                    replanned = candidate_plan
                    clearance_used_ = 0.0  # the candidates are planned tight
                    state["observation_waypoint_selected"] = list(coordinates)
                    break
        if (
            not replanned.success and ms.phase == "observe" and obstacle.get("pickup_estimate") is not None
            and pocket.get("planning_pickup") is not None
        ):
            # After recognition: the near-capture waypoint came from a
            # mission plan made on an earlier grid and may now sit
            # against an obstacle that has grown in view (L3b v24: valid
            # only at zero clearance, no path in 120 000 expansions).
            # The pallet, not the waypoint, is the goal: plan the
            # mission again from here, and its final straight gives the
            # new waypoint. The rest of the shared budget.
            obstacle["deadline"] = replan_start + determinism.budget(20.0)
            planning_trace = []
            mission_again = plan_transport(
                grid_world(scenario), planner_config, geometry=geometry,
                target_pickup=pocket["planning_pickup"], start_rear=start,
                return_to=return_to_pose, pickup_bounds=pickup_bounds, travel_config=travel_config,
                trace=planning_trace, **grid_kwargs("mission", pocket["planning_pickup"]),
                **self._mission_backoff_kwargs(), **self.loaded_mission_kwargs(),
            )
            mission_clearance_ = float(planner_config.clearance_m)
            if "invalid_start" in mission_again.status or "invalid_goal" in mission_again.status:
                mission_clearance_ = 0.0
                # The waypoint next to an obstacle that has grown in
                # view is valid only without the planning clearance
                # (L3b v26); the grid's swelling holds the placement error.
                mission_again = plan_transport(
                    grid_world(scenario), tight, geometry=geometry,
                    target_pickup=pocket["planning_pickup"], start_rear=start,
                    return_to=return_to_pose, pickup_bounds=pickup_bounds, travel_config=tight_travel,
                    trace=planning_trace, **grid_kwargs("mission", pocket["planning_pickup"]),
                    **self._mission_backoff_kwargs(), **self.loaded_mission_kwargs(tight=True),
                )
            near_again = (
                final_straight_prefix(mission_again.approach, geometry.alignment_straight_m)
                if mission_again.success else None
            )
            obstacle.setdefault("mission_replans", []).append(
                {"time_s": t, "status": mission_again.status, "near_found": near_again is not None,
                 "trace": planning_trace}
            )
            note_trace_backoffs(state, "mission_plan", planning_trace, mission_again.success and near_again is not None)
            if near_again is not None:
                for name in mission_stages:
                    paths[name] = getattr(mission_again, name)
                    trackers[name] = RearAxlePathTracker(
                        paths[name].poses, paths[name].directions, paths[name].curvatures_inv_m,
                        trackers[name].config,
                    )
                    state["paths"][name] = path_record(paths[name])
                apply_tracker_profile()
                replanned = near_again
                clearance_used_ = mission_clearance_
                state["near_capture"]["waypoint"] = near_again.poses[-1].tolist()
                state["observation_waypoint_selected"] = near_again.poses[-1].tolist()
        obstacle["deadline"] = None
        obstacle["replans"].append(
            {
                "phase": ms.phase,
                "time_s": t,
                "rear_pose": [float(v) for v in rear],
                "status": replanned.status,
                "planning_wall_s": wall() - replan_start,
                **path_stats(replanned),
                # Plan v4 D4: the clearance the installed plan had, what stopped the truck.
                "clearance_m": clearance_used_,
                "stop": stop_cause_,
            }
        )
        if escape_cands_ is not None:
            obstacle["replans"][-1]["escape_candidates"] = [c.record() for c in escape_cands_]
        if escape_ is not None:
            # Plan v4 E2: driven on the backoff machinery with its own budget and its end
            # tolerance; not a failure, outside the 30 s and per-leg counts.
            obstacle["escapes"][ms.phase] = obstacle["escapes"].get(ms.phase, 0) + 1
            obstacle["replans"][-1].update(
                backoff=True, failed=False, escape=escape_.record(), clearance_m=None,
            )
            config0 = obstacle.get("backoff", {}).get("config", trackers[ms.phase].config)
            obstacle["backoff"] = {"phase": ms.phase, "config": config0, "time_s": t, "leg_dir": leg_dir_e,
                                   "escape": True}
            obstacle.setdefault("replan_wait", {}).pop(ms.phase, None)
            paths[ms.phase] = replanned
            trackers[ms.phase] = RearAxlePathTracker(
                replanned.poses, replanned.directions, replanned.curvatures_inv_m,
                replace(config0, cruise_speed_mps=BACKOFF_SPEED_MPS,
                        position_tolerance_m=esc_.END_POSITION_TOL_M,
                        yaw_tolerance_rad=esc_.END_YAW_TOL_RAD,
                        overshoot_tolerance_m=esc_.END_POSITION_TOL_M),
            )
            ms.phase_started = t  # the escape's own tracking timeout
            requested_speed = 0.0
        elif not replanned.success:
            # Standing, the grid keeps updating: a failed replan is
            # retried when the blocked count comes round again (1 s),
            # five failures per leg at most; the no-progress watch
            # bounds the wait too (L3c v45 seed 5: no_path on the way
            # home after the delivery).
            obstacle["replans"][-1]["failed"] = True
            failures = sum(1 for r in obstacle["replans"] if r["phase"] == ms.phase and r.get("failed"))
            require(failures < 5, f"obstacle_replan_failed in {ms.phase}: {replanned.status}")
            # Held until a replan succeeds (D4: stop, replan, resume
            # only on a plan -- Codex checkpoint 7 P2).
            obstacle.setdefault("replan_wait", {})[ms.phase] = True
            requested_speed = 0.0
            backs = obstacle.setdefault("backoffs", {})
            back_ok_ = not escape_skips_back_  # plan v4: E2 refused this straight by its checker
            if back_ok_ and ms.phase == "return_home":
                # Plan v4: the return's backoff must clear the delivered pallet the single
                # LiDAR cannot see (the leg's rectangles and bounds).
                from forklift_core.control import escape as esc_

                d_b = -1 if (leg_dir_e if leg_dir_e is not None else 1) >= 0 else 1
                back_ok_ = esc_.rectangles_sweep_free(
                    escape_leg(ms.phase)[2], esc_.straight(rear, d_b, BACKOFF_M)
                )
            if not back_ok_:
                obstacle["replans"][-1]["backoff_skipped"] = True
            if (ms.phase in ("transport", "return_home") and backs.get(ms.phase, 0) < BACKOFF_PER_LEG
                    and back_ok_):
                # D4 delta: stood with the outline already on the
                # blocking cells, no forward plan starts (L3c v46 seed
                # 5). Back off straight, against the leg's direction,
                # under the permission every tick (the stop volume of
                # the reverse is checked; unobserved space stops it),
                # then replan from there.
                backs[ms.phase] = backs.get(ms.phase, 0) + 1
                # The blocked leg's direction, kept across repeated
                # backoffs (a second one must not undo the first,
                # Codex checkpoint 8 P2).
                leg_dir = obstacle.get("backoff", {}).get("leg_dir")
                if leg_dir is None:
                    leg_dir = trackers[ms.phase].leg_ahead()[1] or 1
                d = -1 if leg_dir >= 0 else 1
                n_ = max(1, int(math.ceil(BACKOFF_M / 0.04)))
                fr = np.linspace(0.0, 1.0, n_ + 1)
                yaw0 = float(rear[2])
                back = PlanResult(
                    True, "backoff",
                    np.column_stack((float(rear[0]) + fr * d * BACKOFF_M * math.cos(yaw0),
                                     float(rear[1]) + fr * d * BACKOFF_M * math.sin(yaw0),
                                     np.full(n_ + 1, yaw0))),
                    np.full(n_ + 1, d, dtype=np.int8), np.zeros(n_ + 1), BACKOFF_M, 0,
                )
                # The leg's own tracker config survives repeated backoffs.
                config0 = obstacle.get("backoff", {}).get("config", trackers[ms.phase].config)
                obstacle["backoff"] = {"phase": ms.phase, "config": config0, "time_s": t, "leg_dir": leg_dir}
                obstacle["replans"][-1]["backoff"] = True
                obstacle["replan_wait"].pop(ms.phase, None)
                paths[ms.phase] = back
                trackers[ms.phase] = RearAxlePathTracker(
                    back.poses, back.directions, back.curvatures_inv_m,
                    replace(config0, cruise_speed_mps=BACKOFF_SPEED_MPS),
                )
                ms.phase_started = t  # the backoff's own tracking timeout
                if ms.phase == "observe":
                    realign_install("backoff")  # Plan D8 S4c-3 stage 2
        elif same_path(replanned, paths[ms.phase], trackers[ms.phase].remaining_to_goal_m()):
            # D4: the same path again is a wait, not a retry -- it
            # neither restarts the tracker nor the no-progress watch
            # and does not count against the retry limits (Codex P2).
            obstacle["replans"][-1]["same_path"] = True
            obstacle.setdefault("replan_wait", {}).pop(ms.phase, None)
            requested_speed = 0.0
            if ms.phase == "transport" and slam is not None and slam["docking"].get("reapproach"):
                self.hold_reapproach(t, paths["transport"].length_m)  # re-approach hold plan H1 (Codex round 1 P2-1)
        else:
            # D4: a replan may rightly be longer (a detour), so the
            # no-progress watch restarts on the new path; the
            # oscillation it also cut is bounded by a per-leg replan
            # count (L3c v34 seed 4: two good detours tripped the 60 s watch).
            # Checked once the path is known to differ: a same-path wait
            # never counts (Codex checkpoint 6 P2).
            recent = [r for r in obstacle["replans"]
                      if r["phase"] == ms.phase and self.commands.work_elapsed(r["time_s"], t) < 30.0
                      and not r.get("same_path") and not r.get("failed") and not r.get("escape")]
            require(len(recent) <= 3, f"obstacle_blocked in {ms.phase}: {len(recent)} replans in 30 s")
            leg_replans = sum(1 for r in obstacle["replans"] if r["phase"] == ms.phase and not r.get("same_path")
                              and not r.get("failed") and not r.get("escape"))
            require(leg_replans <= 10, f"obstacle_replan_limit in {ms.phase}: {leg_replans}")
            obstacle.setdefault("progress", {}).clear()
            obstacle.setdefault("replan_wait", {}).pop(ms.phase, None)
            paths[ms.phase] = replanned
            state.setdefault("paths", {})[ms.phase] = path_record(replanned)
            hooks.write_paths()
            config_ = trackers[ms.phase].config
            if obstacle.get("backoff", {}).get("phase") == ms.phase:
                config_ = obstacle.pop("backoff")["config"]
            trackers[ms.phase] = RearAxlePathTracker(
                replanned.poses, replanned.directions, replanned.curvatures_inv_m, config_
            )
            if ms.phase == "observe":
                realign_install("obstacle_replan")  # Plan D8 S4c-3 stage 2
            if ms.phase == "transport" and slam is not None and not slam["docking"].get("reapproach"):
                arm_docking()
            if ms.phase == "transport" and slam is not None and slam["docking"].get("reapproach"):
                self.hold_reapproach(t, replanned.length_m)  # re-approach hold plan H1 (Codex round 1 P2-1)
            ms.phase_started = t
            requested_speed = 0.0
        return SimpleNamespace(rear=rear, requested_speed=requested_speed)

    def tracking_time(self, t: float) -> None:
        """The follower's time limit (M-a1 slice 2): work time in the phase against ``tracking_limit``. Off the real core
        and in the other phases its overrun ends the mission as always; on the real core in transport / return_home
        (#23 C2) it is a ``tracking_slow`` warning at each multiple of the limit, ``phase_started`` untouched, the count
        restarting with the tracking clock (a site that sets ``phase_started``), each warning its own key. The approach
        and the insert there too while the truck goes on (lead 2026-12-17): less than ``TRACKING_GOES_ON_M`` nearer in
        the whole stretch since the last multiple is the end."""
        ms = self.ms
        limit = self.tracking_limit(t)
        elapsed = self.docking_elapsed(ms.phase_started, t)
        docking_ = ms.phase in ("approach", "insert")
        if self.real_transport_core() and (docking_ or ms.phase in REAL_PROGRESS_WARN_PHASES):
            clock_ = (ms.phase, float(ms.phase_started))
            slow_ = getattr(self, "_tracking_slow", None)
            if slow_ is None or slow_[0] != clock_:
                slow_ = self._tracking_slow = [clock_, 1, None]
            if docking_ and slow_[2] is None:
                slow_[2] = self.trackers[ms.phase].here_to_goal_m()  # from the first pose the follower read
            if elapsed >= slow_[1] * limit:
                last_ = ms.last_tracking
                remaining_ = self.trackers[ms.phase].remaining_to_goal_m() if ms.phase in self.trackers else None
                if docking_:
                    here_ = self.trackers[ms.phase].here_to_goal_m()
                    if here_ is None or slow_[2] - here_ < TRACKING_GOES_ON_M - 1e-9:
                        self.hooks.dump_tracking("timeout", last_)
                        self.hooks.require(False, f"Tracking timeout in {ms.phase}")
                    slow_[2] = here_
                self.hooks.warn(t, "tracking_slow", {
                    "phase": ms.phase, "elapsed_s": float(elapsed), "limit_s": float(limit), "count": int(slow_[1]),
                    "remaining_m": None if remaining_ is None else float(remaining_),
                    "position_error_m": None if last_ is None else float(last_.position_error_m),
                    "yaw_error_rad": None if last_ is None else float(last_.yaw_error_rad)},
                    key=(*clock_, int(slow_[1])))
                slow_[1] = int(elapsed // limit) + 1 if limit > 0 else slow_[1] + 1
            return
        if elapsed >= limit:
            self.hooks.dump_tracking("timeout", ms.last_tracking)
        self.hooks.require(elapsed < limit, f"Tracking timeout in {ms.phase}")

    _blocked_seen_s = None  # the last tick an occupied cell held the wheels (the real core)
    _blocked_since_s = None  # at rest before an occupied way since then, without a second's gap
    _near_trail = ()  # near the pallet, (when, way left from where the truck was) over the last minute of work time

    steer_stands = ()  # [from, to] of the approach's standing steers (the real loop's, with the measured play table)

    def note_steer_stand(self, since: float, t: float) -> None:
        """The approach stands to steer since ``since``, until now: not counted by its own no-progress clocks."""
        if self.steer_stands and self.steer_stands[-1][0] == float(since):
            self.steer_stands[-1][1] = float(t)
        else:
            self.steer_stands = [*self.steer_stands, [float(since), float(t)]]

    covered_stands = ()  # [from, to] of the stands before a direction the LiDAR gets nothing from though the map has a wall
    covered_sectors = ()

    def _note_covered(self, t: float, allowed: float, why: str | None) -> None:
        """The wheels are held by unknown cells in a direction no beam came back from, where the registered map has
        something (``RealLayer.shut_hold``): warned, and not counted by the no-progress and tracking limits. The truck
        waits for the beams and goes on by itself (lead 2026-12-24)."""
        ask = getattr((self.obstacle or {}).get("layer"), "shut_hold", None)
        sectors = ask() if ask is not None and allowed == 0.0 and why == "unknown" else ()
        if not sectors:
            return
        self.covered_sectors = sectors
        if not self.covered_stands or t - self.covered_stands[-1][1] > COVERED_GAP_S:
            self.covered_stands = [*self.covered_stands, [float(t), float(t)]]
            self.hooks.warn(t, "lidar_covered", {"phase": self.ms.phase, "sectors": list(sectors)}, key=(float(t),))
        self.covered_stands[-1][1] = float(t)

    def covered_wait(self, t: float) -> dict | None:
        """The stand before such a direction now: the phase, how long, and the sectors."""
        if not self.covered_stands or t - self.covered_stands[-1][1] > COVERED_GAP_S:
            return None
        since_ = float(t) - self.covered_stands[-1][0]
        return None if since_ < BLOCKED_SHOWN_S else {"phase": self.ms.phase, "since_s": since_,
                                                      "sectors": list(self.covered_sectors)}

    def docking_elapsed(self, since: float, now: float) -> float:
        """``work_elapsed`` without the approach's standing steers and the covered LiDAR's stands inside that interval."""
        out, end = self.commands.work_elapsed(since, now), float(since)
        for a, b in sorted([*self.steer_stands, *self.covered_stands]):
            a, b = max(a, end), min(b, now)
            if b > a:
                out, end = out - self.commands.work_elapsed(a, b), b
        return out

    def _near_goes_on(self, t: float, here: float | None) -> bool:
        """Note where the truck is on its path and say whether it came ``TRACKING_GOES_ON_M`` nearer over the last
        ``PROGRESS_LIMIT_S`` of work time (True while that much time is not noted yet)."""
        trail = self._near_trail
        if here is not None:
            trail.append((float(t), float(here)))
        if not trail:
            return True
        while len(trail) > 1 and self.docking_elapsed(trail[1][0], t) >= PROGRESS_LIMIT_S - 1e-6:
            trail.popleft()
        now_ = trail[-1][1] if here is None else float(here)
        return self.docking_elapsed(trail[0][0], t) < PROGRESS_LIMIT_S - 1e-6 \
            or trail[0][1] - now_ >= TRACKING_GOES_ON_M - 1e-9

    def blocked_wait(self, t: float) -> dict | None:
        """The truck of the real core stands before an occupied way that ends the mission: the phase, the work time
        counted towards that end, and its limit. None in the phases that go on, and for a stand just begun."""
        ms, watch = self.ms, (self.obstacle or {}).get("progress") or {}
        if (self._blocked_seen_s is None or t - self._blocked_seen_s > 1.0 or watch.get("phase") != ms.phase
                or ms.phase in REAL_PROGRESS_WARN_PHASES):
            return None
        since_, trail = watch["since_s"], self._near_trail
        if ms.phase in ("approach", "insert") and trail:
            since_ = trail[-1][0]  # back to where the truck was not yet within TRACKING_GOES_ON_M of here
            for when_, left_ in reversed(trail):
                if left_ - trail[-1][1] >= TRACKING_GOES_ON_M - 1e-9:
                    break
                since_ = when_
        if self._blocked_since_s is not None:
            since_ = min(since_, self._blocked_since_s)
        waited_ = float(self.commands.work_elapsed(since_, t))
        return None if waited_ < BLOCKED_SHOWN_S else {"phase": ms.phase, "since_s": waited_, "limit_s": PROGRESS_LIMIT_S}

    _slam_standing = False  # the real loop's word of this tick (``slam_stand``); the simulation never says it, so its
    # recorded ticks read the tracker as before

    # --- the docking that follows the SLAM to the insert's end (docs/plans/2026-12-17-insert-follow-slam.md) ----------
    insert_side_margin_m = None  # the forks' room to the pocket's walls on each side (the loop's, from the pallet's
    # spec and the fork setting); None: not known, warned once and nothing limited

    def docking_follows_slam(self) -> bool:
        """The one rule of who keeps taking the SLAM's corrections through the approach's end and the insert instead of
        holding one: the real truck's registered A pallet (a map pose) with D5 bypassed, ``known_insert_follow`` on.
        The steering's play turns the truck with the motor standing, so a held 1.4 m goes where nobody sees."""
        return (bool(getattr(self.options, "known_insert_follow", False)) and self._real_vehicle()
                and bool(getattr(self, "d5_bypassed", False)) and self.mission_kind == "A"
                and self.late_approach_hold())

    _insert_base = (None, None)  # (the insert: its mission and start, the correction its depth is driven by)

    def insert_follow_pose(self, rear):
        """The pose the insert's follower drives by: the SLAM's sideways and in heading, the wheels' along the way in --
        from one correction for the whole insert, as a hold's: of the answers taken in the docking's window before it, the
        middle one along the way in (one answer, or a jump confirmed at the approach's end and gone in the insert, left
        the forks up to 68 mm short -- Codex round 2). A correction leaning along the pallet is seen by neither the jump
        nor the side check and drove the forks deeper, and one gone and back used the path up before its end (round 1);
        the play does not touch the way driven."""
        ms = self.ms
        if ms.phase != "insert" or not self.docking_follows_slam():
            return rear
        key = (self.commands.mission_id, float(ms.phase_started))
        yaw = float(self.trackers["insert"].path_arrays()[0][-1][2])
        c, s = math.cos(yaw), math.sin(yaw)
        applied = tuple(float(v) for v in self.slam["tracker"].applied[0])
        odom = compose(invert(applied), tuple(float(v) for v in rear))
        if self._insert_base[0] != key:
            seen = sorted(getattr(self.slam["tracker"], "watch_taken", None) or [applied],
                          key=lambda a: (lambda p: p[0] * c + p[1] * s)(compose(a, odom)))
            self._insert_base = (key, seen[(len(seen) - 1) // 2])
        held = compose(self._insert_base[1], odom)
        along = (held[0] - float(rear[0])) * c + (held[1] - float(rear[1])) * s
        self.state["insert_along_max_m"] = max(abs(along), float(self.state.get("insert_along_max_m", 0.0)))
        return np.array([float(rear[0]) + along * c, float(rear[1]) + along * s, float(rear[2])])

    def _docking_window(self) -> bool:
        """The insert, a raised pick's stand-and-lift or the approach's last straight before it, of a docking that follows
        the SLAM."""
        ms = self.ms
        if not self.docking_follows_slam():
            return False
        return ms.phase in ("insert", "raise_pick") or (
            ms.phase == "approach" and "approach" in self.trackers
            and self.trackers["approach"].remaining_to_goal_m() <= self.geometry.alignment_straight_m
            + self.KNOWN_FRAME_LEAD_M)

    def _jump_watch(self) -> None:
        """Before this tick's replies: the tracker watches for a jump at the truck's place now, in the window only."""
        watch = getattr(self.slam["tracker"], "watch_jumps", None)  # the tests' own trackers have none
        if watch is None or not self._real_vehicle():
            return
        if self._docking_of != self.commands.mission_id:
            # what a mission before counted and waited for is not this one's (Codex implementation review P2-4)
            self._docking_of, self._side_seen, self._slam_jump = self.commands.mission_id, (None, 0), None
            watch(None)
        if self._docking_window():
            watch(self.hooks.slam_odom_base(), JUMP_LIMIT)
        elif getattr(self.slam["tracker"], "jump_watch", None) is not None:
            watch(None)
            self._slam_jump = None

    _docking_of = None  # the mission the two below are of
    _slam_jump = None  # the jump waiting for its second answer: its row in ``slam_jumps``
    _jump_clock = (None, 0.0)  # (the last tick ``docking_end`` judged it, the standing counted so far, s)
    _note_times = (None, None)  # the last two ticks' times: a tick the jump was not judged at adds nothing

    def _jump_note(self, t: float) -> None:
        """After this tick's replies: the jump's row opened, or closed with how it ended."""
        tracker, open_ = self.slam["tracker"], self._slam_jump
        self._note_times = (self._note_times[1], float(t))
        waiting = getattr(tracker, "jump", None)
        if waiting is not None and open_ is None:
            self._slam_jump = {"phase": self.ms.phase, "time_s": float(t), "correction": [float(v) for v in waiting],
                               "applied": [float(v) for v in tracker.applied[0]], "how": None, "waited_s": None}
            self.state.setdefault("slam_jumps", []).append(self._slam_jump)
            self._jump_clock = (None, 0.0)
        elif waiting is None and open_ is not None:
            open_.update(how=tracker.jump_end, waited_s=float(t) - open_["time_s"])
            self._slam_jump = None

    def slam_jump_why(self) -> str | None:
        """Why the wheels stand while a jump waits for its second answer (None: none does)."""
        return "slam_jump" if self._slam_jump is not None and self._docking_window() else None

    _side_seen = (None, 0)  # (the last answer judged, how many in a row had the forks outside the margin)

    def insert_side_why(self) -> str | None:
        """Why the wheels stand while the forks read outside the margin and the next answers are waited for."""
        return "insert_side" if self._side_seen[1] > 0 and self._docking_window() else None

    def docking_end(self, t: float, rear, tracking) -> tuple[str, str] | None:
        """(outcome, reason) when a docking that follows the SLAM must end here: no two answers agree on a jump, or the
        forks are outside the pocket's margin -- judged on each processed answer (the received correction: a stand
        keeps small ones from the applied one) in the insert, and at the approach's end and a raised pick's stand
        (``tracking`` None) before anything of the pocket begins. ``before``: the cargo is free; ``inside``: the field
        recovery. A jump's seconds count the ticks asked here only: a silent SLAM is the stale wait's, with its own end."""
        ms, slam = self.ms, self.slam
        if slam is None or not self._docking_window():
            self._side_seen = (None, 0)
            return None
        where, outcome = ("inside", "recovery_required") if ms.phase == "insert" else ("before", "failed")
        jump = self._slam_jump
        if jump is not None:
            last, stood = self._jump_clock
            stood += float(t) - last if last is not None and last == self._note_times[0] else 0.0
            self._jump_clock = (float(t), stood)
            return (outcome, f"insert_slam_jump:{where}") if stood >= JUMP_WAIT_S else None
        pickup = self.pocket.get("planning_pickup")
        if pickup is None or not (ms.phase in ("insert", "raise_pick") or tracking.status == "arrived"
                                  or self._side_seen[1] > 0):
            return None
        margin = self.insert_side_margin_m
        if margin is None:
            self.hooks.warn(t, "insert_margin_unknown", {"phase": ms.phase})
            return None
        tracker = slam["tracker"]
        pose = compose(tuple(tracker.received[0]), compose(invert(tuple(tracker.applied[0])), tuple(float(v) for v in rear)))
        tips, face = fork_side_m(pose, (float(pickup.x_m), float(pickup.y_m), float(pickup.yaw_rad)),
                                 tip_m=float(self.geometry.axle_to_fork_tip_m),
                                 pallet_depth_m=float(self.geometry.pallet_depth_m))
        side = max(abs(tips), abs(face))
        self.state["insert_side_max_m"] = max(side, float(self.state.get("insert_side_max_m", 0.0)))
        scan, count = int(tracker.received[2]), self._side_seen[1]
        if scan != self._side_seen[0]:
            count = count + 1 if side > margin else 0
            self._side_seen = (scan, count)
        if count < SIDE_ANSWERS:
            return None
        self.state["insert_side"] = {"phase": ms.phase, "time_s": float(t), "tips_m": float(tips), "face_m": float(face),
                                     "side_m": float(side), "margin_m": float(margin), "rear": [float(v) for v in pose]}
        return outcome, f"insert_side_margin:{where}"

    def _goal_hold_due(self, signed_speed: float) -> bool:
        """The SLAM is tracking and the phase's final goal within its hold's window (``follow``'s last rule)."""
        ms = self.ms
        if ms.phase == "approach" and self.docking_follows_slam() or self.leg_unsearched(ms.phase):
            return False
        return (
            ms.phase in ("observe", "approach", "transport", "return_home")
            and self.slam["tracker"].mode == "tracking"
            and self.trackers[ms.phase].remaining_to_goal_m()
            <= max(0.5 + signed_speed**2 / (2 * self.settings["drive_acceleration_mps2"]),
                   0.0 if ms.phase != "approach" or not self.late_approach_hold() else self.B_HOLD_M
                   if self.mission_kind == "B" else self.geometry.alignment_straight_m + self.KNOWN_FRAME_LEAD_M)
        )

    def follow(self, t: float, rear, signed_speed: float, dt: float) -> SimpleNamespace:
        """The follower's tick: the time limit, the tracker update and the rules that rewrite its result
        before anything else reads it -- the cusp heading holds' records, a re-observation stand, an
        escape's end, the cusp position stall (``cusp_tick``) and the SLAM hold near a final goal. Returns
        the rewritten ``tracking`` and ``cusp_hold``."""
        ms, state, obstacle, slam, hooks, options, near = (self.ms, self.state, self.obstacle, self.slam, self.hooks,
                                                          self.options, self.near)
        trackers, settings, core = self.trackers, self.settings, self
        require, dump_tracking, cusp_heading_end, cusp_heading_offset, cusp_tick = (
            hooks.require, hooks.dump_tracking, self.cusp_heading_end, self.cusp_heading_offset, self.cusp_tick)
        slam_odom_base, slam_error = hooks.slam_odom_base, hooks.slam_error
        cusp_holds, CUSP_HEADING_HOLD_PHASES = hooks.cusp_holds(), options.cusp_heading_hold_phases
        self.scene_raised = False
        self.tracking_time(t)
        real_diag_ = self.real_transport_core()
        if real_diag_:
            trackers[ms.phase].keep_endpoint = True  # D1: the update's own leg-end judgement (records only)
        if self._slam_standing and slam is not None and self._goal_hold_due(signed_speed):
            # the real truck at a stand this near the goal: the correction its stand kept back goes in before the
            # follower reads the pose -- an arrival is judged and held on the latest one (Codex on #948)
            if self.slam_stand(t, False):
                rear = hooks.slam_rear(t)
        tracking = trackers[ms.phase].update(self.insert_follow_pose(rear), signed_speed, dt)
        if real_diag_:
            tr_ = trackers[ms.phase]
            self._raw_tracking = {"t": float(t), "tracker": id(tr_), **(getattr(tr_, "last_endpoint", None) or {}),
                                  "leg_after": int(tr_.leg_index), "legs": int(len(getattr(tr_, "_leg_ends", ()))),
                                  "leg_remaining_m": float(tr_.leg_remaining_m()), "status": tracking.status,
                                  "cusp_pending": bool(tracking.cusp_pending), "failure": tracking.failure,
                                  "speed_mps": float(tracking.speed_mps)}
        if getattr(self, "real_cusp_ready", None) is not None:
            # real cusp continue: the loop's measured stand
            tracking = (self._real_stand_decide(t, rear, tracking)
                        if self.real_cusp_ready["stop"]["reason"] == "no_progress" else self._real_cusp_decide(t, tracking))
        elif self._stand_left is not None:
            tracking = self._stand_left_tick(t, rear, tracking)
        raw_tracking_ = tracking  # the tracker's own result, before any rule below rewrites it
        # Fix A / A' records (cusp_heading_hold): every tracker tick, on the tracker's own
        # result before any rule below rewrites it or replaces the tracker (Codex A' design
        # review 2 P2: a return goal failure was taken by the stall replan first and the
        # watch read "replaced"), a hold or watch of another tracker or phase ends; then the
        # released leg's watch -- when it first moves, its largest lateral and heading offset
        # from the path, and how it ends (ahead of the hold step, so a leg held again at its
        # end counts that tick -- Codex fix A review 2 P3).
        cusp_holds.sync(t, ms.phase, id(trackers[ms.phase]), trackers[ms.phase].leg_index, cusp_heading_end(tracking))
        if ms.phase in CUSP_HEADING_HOLD_PHASES and state["cusp_heading_watch"] is not None:
            cusp_holds.tick(
                t, ms.phase, id(trackers[ms.phase]), trackers[ms.phase].leg_index, cusp_heading_end(tracking),
                tracking.cusp_pending, tracking.speed_mps,
                cusp_heading_offset(trackers[ms.phase], tracking.progress_m, rear)
                if id(trackers[ms.phase]) == state["cusp_heading_watch"]["tracker"] else None)
        retry_stand_ = near is not None and near.get("retry_stand") and ms.phase == "observe"
        if retry_stand_:
            # Plan D8 S4c-2: standing to re-observe -- no follower command, no hold and no
            # observe recovery: the capture follows at once.
            tracking = replace(tracking, status="arrived", speed_mps=0.0)
        escape_now_ = (
            obstacle is not None and obstacle.get("backoff", {}).get("phase") == ms.phase
            and obstacle["backoff"].get("escape")
        )
        if escape_now_:
            # Obstacle recovery v4 E3: an escape's end -- arrived, an endpoint failure, standing
            # at its end, a 120-tick stand on the way -- is the backoff end, never a docking
            # stop, a stall replan or a tracking failure; it stays so until a replan replaces it.
            back_e = obstacle["backoff"]
            standing_e = slam["stop_now"] if slam is not None else abs(signed_speed) < 0.01
            back_e["stand_ticks"] = back_e.get("stand_ticks", 0) + 1 if standing_e else 0
            if (
                "end_s" in back_e or tracking.status == "arrived"
                or (standing_e and (tracking.status == "failed" or trackers[ms.phase].remaining_to_goal_m() <= 1e-6))
                or back_e["stand_ticks"] >= ticks_for(1.0, dt)
            ):
                tracking = replace(tracking, status="arrived", speed_mps=0.0)
            elif tracking.status == "failed":
                # An endpoint failure while still rolling: brake and take the end standing.
                tracking = replace(tracking, status="braking", speed_mps=0.0)
        # Plan cusp position stall v7: a leg standing at its cusp end outside the cusp tolerance
        # is held at zero, then started from the measured pose or handed on (K2/K3).
        tracking, cusp_hold = cusp_tick(t, rear, raw_tracking_, tracking, retry_stand_)
        ms.last_tracking = tracking
        if self.scene_raised:
            # Scene-mode replan plan 2.1 (Codex round 1 P2-1): the request's tick stands -- no SLAM hold below, no
            # stall, recovery, command or arrival after this in the runner; the device takes the next tick.
            return SimpleNamespace(tracking=tracking, cusp_hold=True, scene_raised=True)
        if (
            slam is not None
            and not retry_stand_
            and self._goal_hold_due(signed_speed)
        ):
            # The window grows with the braking distance (Codex v3.5 P2:
            # a correction at 0.507 m and 0.55 m/s left no room to stop).
            # A final goal is judged at 8 mm:
            # a SLAM correction landing in the last half metre moves
            # the estimate by centimetres and leaves the truck stopped
            # outside the tolerance (S2 seed 1 on v3.4, transport).
            # Freeze it there (plan v3.5; approach already holds from
            # the capture). Released at settle as before.
            # A correction the truck's stand kept back goes in first (the goal is a map pose) and the hold begins on
            # the next tick; the grid it re-projects is installing, so nothing drives on this tick's older pose.
            if not (self._slam_standing and self.slam_stand(t, False)):
                self.hold_slam(t, held_frame_pallet=False)
                slam["holds"].append(
                    {"phase": ms.phase, "time_s": t, "event": "hold", "error": slam_error()}
                )
                # 8.1 follow-up D1 scope: an occupied hold inside this hold is the goal's own (warned, no blocked replan)
                self._goal_hold_key = (self.commands.mission_id, ms.phase, id(trackers[ms.phase]))
        return SimpleNamespace(tracking=tracking, cusp_hold=cusp_hold, scene_raised=False)

    # The final goal's creep stall (docs/plans/2026-10-24-goal-creep-stall.md G2).
    GOAL_CREEP_R1_REMAINING_M = 1e-6  # the "remaining 0" rules' own zero
    GOAL_CREEP_R1_NORMAL_M = 1e-5  # the pose at the progress point
    GOAL_CREEP_WINDOW_M = 8e-4  # commanded travel; team-spec counts with hysteresis read >= 0.599 of it (worst case)
    def _tick_dt(self) -> float:
        """The control tick for a window in a method not handed ``dt``: the options' (the runner always passes it;
        the real entry point must). Options built by hand without one -- the unit tests' -- are Isaac's 120 Hz."""
        dt = getattr(self.options, "dt", None)
        return 1 / 120 if dt is None else float(dt)

    PATH_BLOCKED_S = 0.30  # the permission's blocked path this long counts (36 ticks at 120 Hz)
    GOAL_CREEP_WINDOW_S = 1.0  # at least this long of ticks with a nonzero command (120 ticks at 120 Hz)
    GOAL_CREEP_RATIO = 0.25
    # Plan 2026-11-17-goal-band-and-cusp-retry A: a watch that entered through the band only (the filter false) latches
    # only on a truck that hardly moved -- a slow convergence a curvature may still bend in is not taken
    GOAL_CREEP_BAND_RATIO = 0.05

    def goal_creep(self, t: float, tracking, dt: float) -> str | None:
        """Plan 2026-10-24-goal-creep-stall G2, before the docking stop and stall rules read ``tracking``:
        "r1" -- 0 < remaining <= 1 um, the tracker's leg end filter true, the pose at the progress point, its output
        and the last applied wheel speed at the creep's level; "r2" -- 1 um < remaining, the filter true and, over the
        last GOAL_CREEP_WINDOW_M of applied wheel travel (at least GOAL_CREEP_WINDOW_S of ticks, each with a nonzero
        applied speed), odometry travel under GOAL_CREEP_RATIO of it: latched until the filter turns false or the
        tracker, leg or phase changes; None otherwise. Reads slam["applied_speed"] (the wheel speed the last physics
        step ran on) and slam["odom_speed"] (the odometry over that step); without the former (an older record) or
        the tracker's views it does nothing."""
        ms, slam = self.ms, self.slam
        st = self.goal_creep_watch
        tracker = self.trackers.get(ms.phase)
        out_of_reach = getattr(tracker, "leg_end_out_of_reach", None)
        applied = None if slam is None else slam.get("applied_speed")
        # Bound to the tracker by its address: the watch is the core's (CORE_FIELDS), never in the replayed state.
        key = [ms.phase, id(tracker), getattr(tracker, "leg_index", None)]
        if st["key"] != key:
            st.update(key=key, last_t=None, window=[], latched=False)
        # Plan 2026-11-17 A (--goal-creep-band, off by default): R2 also enters in the filter's bend allowance band;
        # R1 keeps the filter alone (Codex plan review P2). Off, the band is never asked and nothing below changes.
        band_on = getattr(getattr(self, "options", None), "goal_creep_band", "off") == "on"
        in_band = getattr(tracker, "leg_end_in_band", None)
        if (out_of_reach is None or applied is None or ms.phase not in ("transport", "return_home")
                or tracking.status not in ("tracking", "braking") or tracking.at_cusp or tracking.off_path):
            st.update(last_t=None, window=[], latched=False)
            return None
        reach = bool(out_of_reach())
        band = (not reach) and band_on and in_band is not None and bool(in_band())
        if not (reach or band):
            st.update(last_t=None, window=[], latched=False)
            return None
        if st["latched"]:
            return "r2"
        remaining = tracker.remaining_to_goal_m()
        gap = st["last_t"] is None or t - st["last_t"] > 1.5 * dt
        st["last_t"] = t
        if remaining <= self.GOAL_CREEP_R1_REMAINING_M:
            st["window"] = []
            creep = 1.5 * remaining + 1e-12
            if (reach and tracking.status == "tracking"
                    and tracker.distance_to_end_normal_m() <= self.GOAL_CREEP_R1_NORMAL_M
                    and abs(tracking.speed_mps) <= creep and abs(applied) <= 1.5 * self.GOAL_CREEP_R1_REMAINING_M + 1e-12):
                return "r1"
            return None
        if gap or applied == 0.0:
            st["window"] = []
            if applied == 0.0:
                return None
        window = st["window"]
        window.append((abs(float(applied)) * dt, abs(float(slam.get("odom_speed", 0.0))) * dt))
        window_ticks = ticks_for(self.GOAL_CREEP_WINDOW_S, dt)
        while (len(window) > window_ticks
               and sum(a for a, _ in window) - window[0][0] >= self.GOAL_CREEP_WINDOW_M):
            window.pop(0)
        commanded, moved = sum(a for a, _ in window), sum(b for _, b in window)
        ratio = self.GOAL_CREEP_RATIO if reach else self.GOAL_CREEP_BAND_RATIO
        if (len(window) >= window_ticks and commanded >= self.GOAL_CREEP_WINDOW_M
                and moved < ratio * commanded):
            st["latched"] = True
            entry = {"phase": ms.phase, "time_s": float(t), "remaining_m": float(remaining),
                     "commanded_m": float(commanded), "odometry_m": float(moved), "ticks": len(window)}
            if band:
                entry["band"] = True  # entered through the band only (plan 2026-11-17 A); off records as before
            self.state.setdefault("goal_creep_stalls", []).append(entry)
            return "r2"
        return None

    def docking_and_stall(self, t: float, rear, tracking, signed_speed: float, dt: float, loaded: bool) -> SimpleNamespace:
        """After the follower's rules: the D7c docking stop at the delivery straight (a), the final goal
        missed in heading under SLAM, and the stall at a path end -- a docking retry (c)/(d) when D7 owns
        the transport, else a SLAM stall replan of the leg (twice at most). Returns ``tracking``, ``rear``,
        ``d7_docking_`` and ``d7_owned`` (the cusp rule after it reads the last two)."""
        ms, state, obstacle, slam, hooks, options = self.ms, self.state, self.obstacle, self.slam, self.hooks, self.options
        paths, trackers, geometry = self.paths, self.trackers, self.geometry
        planner_config, travel_config, scenario = options.planner_config, options.travel_config, options.scenario
        return_to_pose = options.return_to_pose
        require, wall, path_stats, path_record = hooks.require, hooks.wall, hooks.path_stats, hooks.path_record
        dock_at_delivery_straight, start_docking_retry, slam_rear, slam_odom_base, arm_docking = (
            self.dock_at_delivery_straight, self.start_docking_retry, hooks.slam_rear, hooks.slam_odom_base,
            self.arm_docking)
        grid_world, grid_kwargs, plan_transport_leg, plan_return_leg = (
            hooks.grid_world, hooks.grid_kwargs, hooks.plan_transport_leg, hooks.plan_return_leg)
        # The final goal judged out of heading tolerance under SLAM:
        # brake to a stop and replan from there rather than end the
        # mission (S3 seed 3 failed its return at -0.054 rad vs 0.03).
        d7_docking_ = slam["docking"] if (options.d7_docking and slam is not None) else {}
        # Plan D7c: a docked straight or a re-approach is recovered by a
        # docking retry, judged before the stall/cusp budgets (Codex D7c P2).
        d7_owned = ms.phase == "transport" and bool(
            d7_docking_.get("accepted_any") or d7_docking_.get("reapproach")
        )
        creep_ = self.goal_creep(t, tracking, dt) if slam is not None else None
        if creep_ == "r1":
            # Plan 2026-10-24-goal-creep-stall R1: the creep at the "remaining 0" rules' own zero -- a zero command
            # (status kept) lets the stop detector see the stop and those rules take it.
            tracking = replace(tracking, speed_mps=0.0)
        # Re-approach hold plan E1: an exit due brakes the truck (unless it arrived); standing, the exit runs before
        # the docking stop and the stall rules below (a stall needs a tracking status, which braking is not)
        hold_exit_ = self.reapproach_hold_exit_due(t) if d7_owned else None
        if hold_exit_ is not None and tracking.status != "arrived":
            if slam["stop_now"]:
                self.reapproach_hold_exit(t, hold_exit_)
                rear = slam_rear(t)
                hooks.set_rear(rear)  # the runner's closures read its rear (Codex slice-3 P2)
                slam["control"][-1][1:4] = rear.tolist()
                tracking = trackers[ms.phase].update(rear, signed_speed, dt)
                ms.last_tracking = tracking
                ms.slam_stall_ticks = 0
                # this tick's creep verdict and dock wait were the old path's (Codex implementation round 1 P2); the
                # creep watch itself starts over on the new tracker (it is keyed on it)
                creep_ = None
                ms.dock_stop_ticks = 0
            else:
                tracking = replace(tracking, status="braking", speed_mps=0.0)
        dock_stop = (
            ms.phase == "transport"
            and d7_docking_.get("status") == "armed"
            and slam["tracker"].mode == "holding"
            and not tracking.at_cusp
            and not tracking.off_path
            and (
                (tracking.status == "failed" and tracking.failure == "endpoint_heading")
                or (tracking.status == "tracking" and trackers[ms.phase].remaining_to_goal_m() <= 1e-6)
                # R2 at the docking stop: standing outside its tolerance, as the stop above (Codex plan round 1 P2).
                or creep_ == "r2"
            )
        )
        if dock_stop:
            # Plan D7c (a): stopped at the docking stop outside its tolerance
            # (0.03 m, 0.05 rad) -- dock here, as an arrival would, rather
            # than a stall replan (l8_measured seed 1 + N1: 37.5 mm lateral).
            tracking = replace(tracking, status="braking", speed_mps=0.0)
            ms.dock_stop_ticks = ms.dock_stop_ticks + 1 if slam["stop_now"] else 0
            if ms.dock_stop_ticks >= ticks_for(1.0, dt):
                ms.dock_stop_ticks = 0
                state.setdefault("docking_retries", []).append(
                    {"trigger": "a", "time_s": t, "counted": False, "round": d7_docking_.get("round", 1),
                     "reapproach": bool(d7_docking_.get("reapproach")),
                     "position_error_m": tracking.position_error_m, "yaw_error_rad": tracking.yaw_error_rad}
                )
                dock_at_delivery_straight(t)
                if not (self.jobs is not None and self.job_pending()):  # D9b: else the match is asked; it stands
                    rear = slam_rear(t)  # a retry may have released the correction
                    hooks.set_rear(rear)  # the runner's closures (grid_kwargs, ...) read its rear (Codex slice-3 P2)
                    slam["control"][-1][1:4] = rear.tolist()
                    tracking = trackers[ms.phase].update(rear, signed_speed, dt)
                    ms.last_tracking = tracking
        else:
            ms.dock_stop_ticks = 0
        # transport plan PR-b 1: with real_transport_core the withdraw's end is a final goal like the legs' (its miss is
        # warned and taken where the truck stands below, never a stall replan inside the pallet)
        endpoint_phases_ = ("transport", "return_home") + (("withdraw",) if self.real_transport_core() else ())
        # refusal bundle 4 item 2: a real C's approach and insert ends too -- the arrival where it stands goes to C's own
        # physical gates (the transition's measured fit, the insert end's settle and stand); A's the same with no fit
        # judgement (docs/plans/2026-12-07-a-endpoint-warn.md 1-2: the insert, the insert end's warning)
        # only after the final heading miss itself (Codex r4 P1): a plain stall at the path end stays the tracker's
        c_end_, beside_ = self._real_latched_endpoint(), False
        if c_end_:
            key_ = (self.commands.mission_id, self.commands.mission_gen, ms.phase, float(ms.phase_started))
            if (slam is not None and not dock_stop and tracking.status == "failed"
                    and tracking.failure == "endpoint_heading" and not tracking.at_cusp and not tracking.off_path):
                self._end_miss = key_
            elif (slam is not None and self.docking_follows_slam() and tracking.status == "tracking"
                    and tracking.speed_mps == 0.0 and not tracking.at_cusp and not tracking.off_path
                    and trackers[ms.phase].remaining_to_goal_m() <= 1e-6):
                # the path is run out and the truck beside its end: no hold freezes the last centimetres here, and the
                # tracker arrives within 8 mm only (Codex insert-follow plan round 1 P1-1)
                self._end_miss = key_
            elif (slam is not None and self.docking_follows_slam() and tracking.status == "tracking"
                    and not tracking.at_cusp and not tracking.off_path
                    and trackers[ms.phase].here_to_goal_m() <= trackers[ms.phase].config.position_tolerance_m):
                # the last 8 mm of the way with the side outside them: nothing drives the side in there, and the
                # permission may not let the last millimetre be crept (mock day 29704 stood 1.1 mm before its end) --
                # the end is here, as it is for a truck on the path. The way left is the present pose's: one a
                # correction moved back drives on (Codex round 4)
                self._end_miss, beside_ = key_, True
            c_end_ = self._end_miss == key_
        if c_end_:
            endpoint_phases_ = endpoint_phases_ + (ms.phase,)
        if beside_:
            tracking = replace(tracking, speed_mps=0.0)
        goal_heading_miss = (
            slam is not None
            and not dock_stop
            and ms.phase in endpoint_phases_
            and tracking.status == "failed"
            and tracking.failure == "endpoint_heading"
            and not tracking.at_cusp
            and not tracking.off_path
            # a latched A / C end is not a stall replan's (Codex A r1 P3): its miss is warned whatever the budget
            and (len(state["stall_replans"]) < 2 or d7_owned or c_end_)
        )
        if goal_heading_miss:
            # Judged inside the 8 mm brake window, still creeping
            # (S3 rerun: 6.6 mm left at -0.008 m/s): command zero and
            # wait for the stop detector.
            tracking = replace(tracking, status="braking", speed_mps=0.0)
        # Plan 2026-10-24-goal-creep-stall R2: a creep the truck does not follow at a final goal it cannot reach --
        # command zero and take it as a stop at the path end (the same budget as the heading miss above).
        creep_band = (
            creep_ == "r2"
            and not dock_stop
            and ms.phase in ("transport", "return_home")
            and (len(state["stall_replans"]) < 2 or d7_owned)
        )
        if creep_band:
            tracking = replace(tracking, status="braking", speed_mps=0.0)
        # transport plan PR-b 4+0 (Codex PR-b rounds 15-16): a stall the real cusp monitor found inside the final leg's
        # end window (``end_stall``) is this endpoint branch's -- wheels 0 from its first tick, the 1 s measured stand,
        # the warning and the arrival where it stands; never a replan
        mon_stop_ = (getattr(hooks.cusp_monitor(), "stop", None)
                     if self.real_transport_core() and hasattr(hooks, "cusp_monitor") else None)
        end_stall_ = (slam is not None and not d7_owned and ms.phase in ("transport", "return_home")
                      and mon_stop_ is not None and mon_stop_.get("reason") == "end_stall")
        stalled = (
            slam is not None
            and ms.phase in endpoint_phases_
            and not (ms.phase == "withdraw" and (tracking.at_cusp or tracking.off_path))
            and tracking.speed_mps == 0.0
            and slam["stop_now"]
            and (
                goal_heading_miss
                or creep_band
                or end_stall_
                or beside_
                or (
                    tracking.status == "tracking"
                    and trackers[ms.phase].remaining_to_goal_m() <= 1e-6
                )
                # Plan D7c (d): a re-approach stopped at a cusp short of its
                # tolerance (status tracking, no failure -- Codex D7c impl P2-5).
                or (
                    bool(d7_docking_.get("reapproach"))
                    and tracking.status == "tracking"
                    and tracking.at_cusp
                )
            )
        )
        real_end_ = (not d7_owned and ms.phase in endpoint_phases_
                     and (c_end_ or (self.real_transport_core() and ms.phase not in ("approach", "insert"))))
        if real_end_ and (stalled or goal_heading_miss or end_stall_ or beside_):
            # transport plan PR-b 1 (Codex PR-b round 3 P1-2): the miss's wheels 0 from the tick it is seen, as a step
            # (the e-stop's), not the braking ramp's last steps. Not the real loop's wait frame: it holds the steering
            # where it is and its axis watch latches the run while the steering still settles on the last command.
            self.endpoint_stop_t = float(t)
        if stalled and goal_heading_miss and not real_end_:
            # (on the transport core the stand is a whole second from the first stop, Codex PR-b round 3 P2-1)
            ms.slam_stall_ticks = max(ms.slam_stall_ticks, ticks_for(1.0, dt) - 1)
        # the transport core's stand: a whole second from the first measured stand (the loop's ``still_since``),
        # not the stopped ticks counted (Codex PR-b round 4 P3); its counter stays at zero, so no counted branch below
        # (the synchronous stall replan, the docking retry) takes the stand first
        ms.slam_stall_ticks = ms.slam_stall_ticks + 1 if (stalled and not real_end_) else 0
        stand_since_ = slam.get("still_since") if (real_end_ and stalled) else None
        if stand_since_ is not None and end_stall_ and mon_stop_.get("end_hold"):
            # 8.1 (Codex impl round 1 P2-3): the end watch stops a truck that has stood longer than the second -- its
            # arrival waits a second from the stop, the permission asked on those ticks, not on the stop's own tick
            stand_since_ = max(float(stand_since_), float(mon_stop_["t"]))
        refused_ = getattr(self, "_end_refused_t", None)
        if stand_since_ is not None and end_stall_ and refused_ is not None and refused_ >= float(mon_stop_["t"]):
            # 8.1 (Codex impl round 2 P2-2): the delivery straight's C1 cap refusing an occupied cell since the stop --
            # the arrival (and the lowering) stands a second clear of the last refusal
            stand_since_ = max(float(stand_since_), float(refused_))
        if (real_end_ and stalled and stand_since_ is not None and float(t) - float(stand_since_) >= 1.0 - 1e-9
                and not tracking.at_cusp and not tracking.off_path and tracking.failure != "cross_track"):
            # transport plan PR-b 1: stood 1 s at the final goal outside its tolerance -- a warning and a record, and
            # the mission goes on from where the truck stands (the return arrives here, the transport lowers here); no
            # synchronous stall replan (the user's 2026-12-05 rule: an accuracy shortfall is shown, not refused)
            ms.slam_stall_ticks = 0
            row_ = {"phase": ms.phase, "position_error_m": float(tracking.position_error_m),
                    "yaw_error_rad": float(tracking.yaw_error_rad), "failure": tracking.failure,
                    "way_left_m": trackers[ms.phase].here_to_goal_m(),  # in the insert: the depth it falls short by
                    "rear": [float(v) for v in rear], "stand_since_s": float(stand_since_)}
            if getattr(options, "real_swing_creep", False):
                row_["end_stall"] = bool(end_stall_)  # the swing creep's HIL tells a stalled arrival (Codex impl r1 P2-4)
            rows_ = state.setdefault("endpoint_off_tolerance", [])
            if not (rows_ and rows_[-1]["phase"] == ms.phase and rows_[-1]["stand_since_s"] == row_["stand_since_s"]):
                rows_.append({"time_s": float(t), **row_})  # one per stand: a waiting transition re-arrives (A r1 P3)
            warn_ = getattr(hooks, "warn", None)
            if warn_ is not None:
                warn_(t, "endpoint_off_tolerance", row_, key=ms.phase)  # one per stage (Codex PR-b round 3 P2-2)
            tracking = replace(tracking, status="arrived", speed_mps=0.0)
        elif ms.slam_stall_ticks >= ticks_for(1.0, dt) and d7_owned:
            # Plan D7c (c)/(d): after a docked straight or during a
            # re-approach, a retry instead of transport_recovery_after_docking.
            ms.slam_stall_ticks = 0
            start_docking_retry(
                t, "d" if d7_docking_.get("reapproach") else "c", "transport_recovery_after_docking"
            )
            rear = slam_rear(t)
            hooks.set_rear(rear)  # the runner's closures (grid_kwargs, ...) read its rear (Codex slice-3 P2)
            slam["control"][-1][1:4] = rear.tolist()
            tracking = trackers[ms.phase].update(rear, signed_speed, dt)
            ms.last_tracking = tracking
        elif ms.slam_stall_ticks >= ticks_for(1.0, dt) and len(state["stall_replans"]) < (
                getattr(options, "return_stall_budget", STALL_REPLANS) if ms.phase == "return_home" else STALL_REPLANS):
            # (--diag-return-stall-budget: the return's budget, a diagnostic; plan 2026-10-24-leg-end-budget-stands 3)
            # Stopped at the end of the path but outside the goal
            # tolerance (an estimate shift before the hold): plan the
            # leg again from here, in the held frame (Codex v3.5 P2).
            ms.slam_stall_ticks = 0
            start = PlanningPose(float(rear[0]), float(rear[1]), float(rear[2]))
            replan_start = wall()
            # After a docking match the transport is held relative to the
            # station: a Hybrid A* recovery there would drive a held
            # detour in a frame mixed with world obstacles (Codex 5de6c3a
            # P2) -- end the run instead.
            require(
                not (ms.phase == "transport" and slam["docking"].get("accepted_any")),
                "transport_recovery_after_docking",
            )
            if slam["tracker"].mode == "holding":
                # No match is held against (the docking fell back): a
                # recovery planned now may be a long manoeuvre -- a yaw
                # fix at a 2 m radius is a full loop -- and must not run
                # on dead reckoning (L3c v22 seed 1: 15 m held). The truck
                # stands still: let SLAM back in first, as at a capture.
                jump_m, jump_rad = self.release_slam(slam_odom_base())
                slam["holds"].append(
                    {"phase": ms.phase, "time_s": t, "event": "release_before_stall_replan",
                     "jump_m": jump_m, "jump_rad": jump_rad}
                )
                rear_now = slam_rear(hooks.now_s())
                if obstacle is not None and slam["tracker"].applied is not None:
                    # The new correction re-projects the grid before any
                    # plan reads it, and this tick goes on from the new
                    # pose (Codex checkpoint P1: no mixed frames).
                    obstacle["applied"] = tuple(float(v) for v in slam["tracker"].applied[0])
                    obstacle["version"] += 1
                    obstacle["reprojections"] = obstacle.get("reprojections", 0) + 1
                    obstacle["layer"].refresh(
                        t, obstacle["applied"], obstacle["version"],
                        current_pose=tuple(float(v) for v in rear_now),
                        path_ahead=np.array([rear_now]), loaded=loaded,
                    )
                rear = np.asarray(rear_now, dtype=float)
                hooks.set_rear(rear)  # the runner's closures (grid_kwargs, ...) read its rear (Codex slice-3 P2)
                start = PlanningPose(float(rear_now[0]), float(rear_now[1]), float(rear_now[2]))
            if ms.phase == "transport":
                # After docking, the corrected drop (v3.8, Codex P1).
                lcfg_, ltravel_ = self.loaded_planner_configs()  # loaded curvature rule (the run's own when off)
                replanned = plan_transport_leg(
                    grid_world(slam.get("transport_scenario", scenario)), start, lcfg_,
                    geometry=geometry, travel_config=ltravel_,
                    **grid_kwargs(None),
                )
            else:
                replanned = plan_return_leg(
                    grid_world(slam.get("return_scenario", scenario)), start, return_to_pose, planner_config,
                    geometry=geometry, travel_config=travel_config,
                    **grid_kwargs(None),
                )
            state["stall_replans"].append(
                {
                    "phase": ms.phase,
                    "time_s": t,
                    "rear_pose": rear.tolist(),
                    "position_error_m": tracking.position_error_m,
                    "yaw_error_rad": tracking.yaw_error_rad,
                    "status": replanned.status,
                    "planning_wall_s": wall() - replan_start,
                    **path_stats(replanned),
                }
            )
            require(replanned.success, f"stall_replan_failed:{replanned.status}")
            paths[ms.phase] = replanned
            state.setdefault("paths", {})[ms.phase] = path_record(replanned)
            hooks.write_paths()
            hooks.show_path(
                replanned,
                "Transport" if ms.phase == "transport" else "Return",
                (1.0, 0.65, 0.04) if ms.phase == "transport" else (0.55, 0.2, 0.85),
            )
            stall_config = trackers[ms.phase].config
            if obstacle is not None and obstacle.get("backoff", {}).get("phase") == ms.phase:
                # A replan accepted here ends a backoff too (Codex checkpoint 8 P2).
                stall_config = obstacle.pop("backoff")["config"]
                obstacle.setdefault("replan_wait", {}).pop(ms.phase, None)
            trackers[ms.phase] = RearAxlePathTracker(
                replanned.poses,
                replanned.directions,
                replanned.curvatures_inv_m,
                stall_config,
            )
            if ms.phase == "transport":
                arm_docking()  # keep the stop before the delivery straight
            if obstacle is not None:
                # The no-progress watch compares remaining lengths on one path:
                # a replaced path starts its own baseline next tick, after
                # arm_docking, as obstacle replans already do (plan D7d -- a
                # stall replan's 23 m loop was judged against the old path's
                # near-zero remainder, l8_measured seed 1 + N1).
                obstacle.setdefault("progress", {}).clear()
            ms.phase_started = t
            tracking = trackers[ms.phase].update(rear, signed_speed, dt)
            ms.last_tracking = tracking
        elif (
            ms.slam_stall_ticks >= ticks_for(1.0, dt) and ms.slam_stall_ticks % ticks_for(1.0, dt) == 0
            and ms.phase == "return_home"
            and not (obstacle is not None and obstacle.get("backoff", {}).get("phase") == ms.phase)
            and trackers[ms.phase].remaining_to_goal_m() <= 1e-6
            and tracking.position_error_m <= options.observe_arrival_m
            and abs(tracking.yaw_error_rad) <= options.observe_arrival_yaw_rad
        ):
            # Plan 2026-10-24-leg-end-budget-stands R1: the stall budget spent, a stand at the return's final goal
            # within the observe's loose bounds is an arrival -- only where the next preparation's start check passes
            # for every pallet a submit could name next (asked once a second; each answer recorded).
            gate_ = self.next_start_ok(t, rear)
            check_ = {"time_s": float(t), "position_error_m": float(tracking.position_error_m),
                      "yaw_error_rad": float(tracking.yaw_error_rad), "rear_pose": [float(v) for v in rear],
                      "start_checks": dict(gate_.results), "ok": bool(gate_.ok)}
            state.setdefault("return_loose_checks", []).append(check_)
            if gate_.ok:
                state.setdefault("return_loose_arrivals", []).append(check_)
                tracking = replace(tracking, status="arrived", speed_mps=0.0)
                ms.last_tracking = tracking
        return SimpleNamespace(tracking=tracking, rear=rear, d7_docking_=d7_docking_, d7_owned=d7_owned)

    def next_start_ok(self, t: float, rear) -> SimpleNamespace:
        """Plan 2026-10-24-leg-end-budget-stands R1: the next preparation's start check (``prepare_start_ok``) for every
        pallet a submit could name next -- every available or delivered one, all passing. Not narrowed by check_submit:
        the end release still moves this mission's estimates, and a destination it frees opens a submit the list before
        it refuses (Codex implementation review P2-1). With no candidate or no check (a batch run), the end gate."""
        check = getattr(self.hooks, "prepare_start_ok", None)
        candidates = [pid for pid, entry in getattr(self.targets, "pallets", {}).items()
                      if entry.state in ("available", "delivered")]
        if check is None or self.baseline is None or not candidates:
            return SimpleNamespace(ok=self.end_gate(t, rear), results={})
        pose = tuple(float(v) for v in rear)
        results = {pid: bool(check(pose, extra_m=0.0, preview=True, t=t, target_id=pid)) for pid in candidates}
        return SimpleNamespace(ok=all(results.values()), results=results)

    def cusp_and_observe_recovery(self, t: float, rear, tracking, signed_speed: float, dt: float, d7_docking_,
                                  d7_owned: bool, step: int) -> SimpleNamespace:
        """The recoveries at a cusp and on the observe leg: the transport's cusp heading miss (a docking
        retry under D7, else a cusp replan once stopped), the observe/return cusp heading hold (fix A / A':
        judge the next leg from here and release, or latch the failure), and the observe leg's heading miss
        or cusp stall under SLAM (an observe replan, twice per leg). Returns ``tracking`` and ``rear``."""
        ms, state, obstacle, slam, hooks, options = self.ms, self.state, self.obstacle, self.slam, self.hooks, self.options
        paths, trackers, geometry = self.paths, self.trackers, self.geometry
        planner_config, travel_config, scenario = options.planner_config, options.travel_config, options.scenario
        pickup_bounds = options.pickup_bounds
        max_cusp_replans, cusp_stop_needed, cusp_stop_yaw_rate_radps = (
            options.max_cusp_replans, options.cusp_stop_needed, options.cusp_stop_yaw_rate_radps)
        CUSP_HEADING_HOLD_PHASES, CUSP_HEADING_HOLD_POSITION_M, CUSP_HEADING_HOLD_RAD, OBSERVE_REPLANS_PER_LEG = (
            options.cusp_heading_hold_phases, options.cusp_heading_hold_position_m, options.cusp_heading_hold_rad,
            options.observe_replans_per_leg)
        require, wall, path_record, start_docking_retry, slam_rear, arm_docking = (
            hooks.require, hooks.wall, hooks.path_record, self.start_docking_retry, hooks.slam_rear, self.arm_docking)
        grid_world, grid_kwargs, plan_transport_leg, plan_observation_leg = (
            hooks.grid_world, hooks.grid_kwargs, hooks.plan_transport_leg, hooks.plan_observation_leg)
        realign_active, realign_install = self.realign_active, self.realign_install
        cusp_holds, cusp_monitor = hooks.cusp_holds(), hooks.cusp_monitor()
        cusp_heading_motion, cusp_heading_end, cusp_heading_offset = (
            hooks.cusp_heading_motion, self.cusp_heading_end, self.cusp_heading_offset)
        cusp_stopped, cusp_end_recovered, cusp_leg_checker, cusp_sensors = (
            self.cusp_stopped, self.cusp_end_recovered, self.cusp_leg_checker, self.cusp_sensors)
        if (
            tracking.status == "failed"
            and ms.phase == "transport"
            and tracking.failure == "endpoint_heading"
            and tracking.at_cusp
            and not tracking.off_path
            and (len(state["cusp_replans"]) < max_cusp_replans or d7_owned)
        ):
            stopped = (
                slam["stop_now"]
                if slam is not None
                else (
                    tracking.speed_mps == 0.0
                    and float(np.linalg.norm(self._truth("truth_velocity")[:2]))
                    <= trackers[ms.phase].config.stop_speed_mps
                    and abs(float(self._truth("truth_yaw_rate")))
                    <= cusp_stop_yaw_rate_radps
                )
            )
            ms.cusp_stop_ticks = ms.cusp_stop_ticks + 1 if stopped else 0
            if ms.cusp_stop_ticks < cusp_stop_needed:
                # The failed tracker already commands zero; let it stop.
                tracking = replace(tracking, status="braking")
            elif d7_owned:
                # Plan D7c (c)/(d): a cusp after a docked straight or inside a
                # re-approach is a docking retry, not a cusp replan.
                ms.cusp_stop_ticks = 0
                start_docking_retry(
                    t, "d" if d7_docking_.get("reapproach") else "c", "transport_recovery_after_docking"
                )
                rear = slam_rear(t)
                hooks.set_rear(rear)  # the runner's closures read its rear (Codex slice-3 P2)
                slam["control"][-1][1:4] = rear.tolist()
                tracking = trackers[ms.phase].update(rear, signed_speed, dt)
                ms.last_tracking = tracking
            else:
                ms.cusp_stop_ticks = 0
                require(
                    not (slam is not None and slam["docking"].get("accepted_any")),
                    "transport_recovery_after_docking",
                )
                replan_start = wall()
                lcfg_, ltravel_ = self.loaded_planner_configs()  # loaded curvature rule (the run's own when off)
                replanned = plan_transport_leg(
                    grid_world(slam.get("transport_scenario", scenario)
                    if slam is not None
                    else scenario),
                    PlanningPose(float(rear[0]), float(rear[1]), float(rear[2])),
                    lcfg_,
                    geometry=geometry,
                    travel_config=ltravel_,
                    **grid_kwargs(None),
                )
                replan_wall_s = wall() - replan_start
                state["planning_wall_s"] = (
                    state.get("planning_wall_s") or 0.0
                ) + replan_wall_s
                state["cusp_replans"].append(
                    {
                        "time_s": t,
                        "loop_step": step,
                        "rear_pose": rear.tolist(),
                        "position_error_m": tracking.position_error_m,
                        "yaw_error_rad": tracking.yaw_error_rad,
                        "status": replanned.status,
                        "planning_wall_s": replan_wall_s,
                        "search_attempts": [
                            list(entry) for entry in replanned.search_attempts
                        ],
                        "path": path_record(replanned)
                        if replanned.success
                        else None,
                        "replaced_path": path_record(paths[ms.phase]),
                    }
                )
                if replanned.success:
                    paths[ms.phase] = replanned
                    # The active plan everywhere: record, file, display.
                    state.setdefault("paths", {})[ms.phase] = path_record(replanned)
                    hooks.write_paths()
                    hooks.show_path(replanned, "Transport", (1.0, 0.65, 0.04))
                    trackers[ms.phase] = RearAxlePathTracker(
                        replanned.poses,
                        replanned.directions,
                        replanned.curvatures_inv_m,
                        trackers[ms.phase].config,
                    )
                    if slam is not None:
                        arm_docking()
                    if obstacle is not None:
                        obstacle.setdefault("progress", {}).clear()  # plan D7d, as above
                    ms.phase_started = t
                    tracking = trackers[ms.phase].update(rear, signed_speed, dt)
                    ms.last_tracking = tracking
        # EPAL 6 fork spacing plan, fix A (observe) and A' (return): a cusp held for a
        # heading miss of 0.05-0.08 rad (the tracker's cusp_pending). Standing, re-check the
        # window, judge the next leg from here with this cusp's limits only, and release it;
        # anything else latches the tracker's failure for the existing path (the observe
        # replan below; a failed return ends the run as before).
        hold_tracker = trackers[ms.phase]
        if ms.phase in CUSP_HEADING_HOLD_PHASES and tracking.cusp_pending:
            hold = cusp_holds.held(
                t, [ms.phase, id(hold_tracker), hold_tracker.leg_index],
                {"rear": rear.tolist(), "position_error_m": tracking.position_error_m,
                 "yaw_error_rad": tracking.yaw_error_rad, **cusp_heading_motion(signed_speed)},
                cusp_heading_end(tracking))
            decision = None
            if slam is not None and slam["tracker"].mode == "holding" and realign_active():
                decision = "realign_held"  # no recovery in a held realignment (S4c-3)
            elif cusp_stopped():
                if not (tracking.position_error_m <= CUSP_HEADING_HOLD_POSITION_M
                        and hold_tracker.leg_remaining_m() <= hold_tracker.leg_end_window_m()):
                    decision = "window"
                else:
                    from forklift_core.control import escape as esc

                    judged = CUSP_STALL.judge(
                        hold_tracker, rear, tracking, {}, end_recovered=cusp_end_recovered,
                        sweep_free=lambda trajectory_: esc.rectangles_sweep_free(cusp_leg_checker(), trajectory_),
                        sensors=(lambda trajectory_, direction_, t_=t, rear_=rear: cusp_sensors(
                            t_, rear_, trajectory_, direction_)) if obstacle is not None else None,
                        bounds=(CUSP_HEADING_HOLD_POSITION_M, CUSP_HEADING_HOLD_RAD),
                    )
                    hold["judgement"] = judged.record
                    if not (judged.pose_ok and judged.sensor_ok and not judged.prefix_occupied):
                        decision = "judged_out"
                    elif hold_tracker.release_cusp(True):
                        decision = "released"
                    else:
                        decision = "release_refused"
            if decision is not None:
                cusp_holds.decide(
                    t, decision,
                    {"decided_rear": rear.tolist(), "decided_position_error_m": tracking.position_error_m,
                     "decided_yaw_error_rad": tracking.yaw_error_rad,
                     "decided": cusp_heading_motion(signed_speed)},
                    cusp_heading_end(tracking))
                if decision != "released":
                    hold_tracker.fail_pending()
                tracking = hold_tracker.update(rear, signed_speed, dt)
                ms.last_tracking = tracking
                if decision == "released":
                    # The new watch sees this tick's update too: the next leg's first command,
                    # or its end reached at once (Codex fix A implementation review 3 P2).
                    cusp_holds.tick(
                        t, ms.phase, id(hold_tracker), hold_tracker.leg_index, cusp_heading_end(tracking),
                        tracking.cusp_pending, tracking.speed_mps,
                        cusp_heading_offset(hold_tracker, tracking.progress_m, rear))
        tracking, rear = self._return_cusp_replan(t, rear, tracking, signed_speed, dt, step)
        # Under SLAM, an observe leg judged out of heading at a cusp or
        # its end (S2 seed 1: -0.078 rad at a cusp of the near leg, three
        # versions running): brake, then plan the leg again from the
        # stop to the same target, at most twice per run.
        # Also a stop at a cusp outside its tolerance (S3 seed 1: 44.5 mm,
        # command 0, status tracking until the timeout) once it has
        # stood for a second.
        # Plan cusp position stall v7: not while the stall handling holds an observe stall (its
        # sensor wait or hand-off) -- only once it has passed the stall to this rule.
        observe_stalled = (
            slam is not None
            and ms.phase == "observe"
            and tracking.status == "tracking"
            and tracking.at_cusp
            and tracking.speed_mps == 0.0
            and slam["stop_now"]
            and not cusp_monitor.holds_observe()
        )
        ms.observe_stall_ticks = ms.observe_stall_ticks + 1 if observe_stalled else 0
        if (
            slam is not None and ms.phase == "observe" and slam["tracker"].mode == "holding"
            and realign_active()
            and (
                (tracking.status == "failed" and tracking.failure == "endpoint_heading"
                 and not tracking.off_path)
                or ms.observe_stall_ticks >= ticks_for(1.0, dt)
            )
        ):
            # Plan D8 S4c-3 stage 2: no recovery runs held in the realignment (the
            # S4c-2 failure's replan did) -- whatever its budget.
            require(False, "near_capture_realign_held_recovery")
        deck_miss_ = (
            # Plan 2026-10-19 task 4 (Codex implementation round 1 P2): without SLAM the observe replan below never
            # runs; a side leg's heading miss still ends its own way instead of failing the tracker.
            slam is None and self.bottom_deck_leg_active()
            and tracking.status == "failed" and tracking.failure == "endpoint_heading" and not tracking.off_path
        )
        if deck_miss_:
            tracking = replace(tracking, status="braking", speed_mps=0.0)
            # Stopped first (as the transport's cusp recovery without SLAM; Codex implementation round 2 P2): the
            # command stays 0 until the truck stands, then the face ends or the stand is planned again.
            stopped_ = (float(np.linalg.norm(self._truth("truth_velocity")[:2])) <= trackers["observe"].config.stop_speed_mps
                        and abs(float(self._truth("truth_yaw_rate"))) <= cusp_stop_yaw_rate_radps)
            if stopped_:
                out_ = self.bottom_deck_recover(t, rear, "observe_miss")
                rear = out_.rear
                if out_.installed and ms.phase == "observe":
                    tracking = trackers["observe"].update(rear, signed_speed, dt)  # the new leg's, not the old one
                    ms.last_tracking = tracking
        observe_stall_ = (
            slam is not None
            and ms.phase == "observe"
            and (
                (
                    tracking.status == "failed"
                    and tracking.failure == "endpoint_heading"
                    and not tracking.off_path
                )
                or ms.observe_stall_ticks >= ticks_for(1.0, dt)
            )
        )
        observe_miss = (
            observe_stall_
            and len(state["observe_replans"]) - state["observe_replan_leg"]["start"]
            < OBSERVE_REPLANS_PER_LEG
        )
        if observe_stall_ and not observe_miss and self.scene_far_observe():
            # Scene-mode replan plan 2.3 (B, 6판): the waypoint's own replans are spent -- the first far observation
            # takes the remaining observation candidates, one per tick, instead of standing to the timeout; with
            # none left it ends. Called only here, so nothing (not even the release) happens while that budget lasts.
            if not slam["stop_now"]:
                # 7판 (Isaac sr_c582669 random_m s0 m1): a miss while still moving brakes to the stop first, as the
                # waypoint's own replan does, instead of the failed tracking ending the mission.
                return SimpleNamespace(tracking=replace(tracking, status="braking", speed_mps=0.0), rear=rear)
            took_ = self.scene_observe_candidate(t, rear)
            rear = took_.rear  # released or not, the pose every later plan of this tick starts from
            if took_.installed:
                ms.observe_stall_ticks = 0
                tracking = trackers["observe"].update(rear, signed_speed, dt)
                ms.last_tracking = tracking
                return SimpleNamespace(tracking=tracking, rear=rear)
            if took_.tried:  # one candidate planned this tick (live keeps its tick short): the next on the next
                return SimpleNamespace(tracking=replace(tracking, status="braking", speed_mps=0.0), rear=rear)
            self.state.setdefault("scene_replans", []).append(
                {"time_s": float(t), "trigger": "observe_stall", "phase": "observe", "outcome": "exhausted",
                 "rear": [float(v) for v in rear], "candidate_index": ms.next_candidate_index})
            require(False, "observe:stall_exhausted")
        if observe_miss:
            ms.observe_stall_ticks = 0
            tracking = replace(tracking, status="braking", speed_mps=0.0)
            if slam["stop_now"] and self.bottom_deck_leg_active():
                # Plan 2026-10-19 task 4: released before the replan; a retreat makes no detour (design rounds 4-5).
                out_ = self.bottom_deck_recover(t, rear, "observe_miss")
                rear = out_.rear
                if out_.installed and ms.phase == "observe":
                    tracking = trackers["observe"].update(rear, signed_speed, dt)  # the new leg's, not the old one
                    ms.last_tracking = tracking
            elif slam["stop_now"]:
                target = PlanningPose(*(float(v) for v in paths["observe"].poses[-1]))
                replan_start = wall()
                replanned = plan_observation_leg(
                    grid_world(scenario),
                    target,
                    planner_config,
                    geometry=geometry,
                    start_rear=PlanningPose(float(rear[0]), float(rear[1]), float(rear[2])),
                    pickup_bounds=self.observe_bounds(),
                    extended=False,
                    **grid_kwargs("observe"),
                )
                leg_ = state["observe_replan_leg"]
                state["observe_replans"].append(
                    {
                        "time_s": t,
                        "rear_pose": rear.tolist(),
                        "yaw_error_rad": ms.last_tracking.yaw_error_rad,
                        "status": replanned.status,
                        "planning_wall_s": wall() - replan_start,
                        "leg_serial": leg_["serial"],
                        "budget_left": OBSERVE_REPLANS_PER_LEG
                        - (len(state["observe_replans"]) + 1 - leg_["start"]),
                    }
                )
                if (not replanned.success and replanned.status == "invalid_start"
                        and getattr(options, "observe_start_backoff", "off") == "on"
                        and self._observe_backoff_start(t, rear, target)):
                    # docs/plans/2026-10-26-observe-start-backoff.md B2: backed off straight first; the same target is
                    # planned again once the backoff ends. This tick already goes through the backoff's own tick (its
                    # guard and end): the new tracker's first update may already read arrived (Codex impl review P2)
                    tracking = trackers["observe"].update(rear, signed_speed, dt)
                    ms.last_tracking = tracking
                    return self.observe_backoff_tick(t, rear, tracking, signed_speed, dt)
                require(replanned.success, f"observe_replan_failed:{replanned.status}")
                tracking = self._install_observe_replan(t, rear, replanned, trackers["observe"].config, signed_speed, dt)
        if slam is not None and ms.phase == "observe":
            tracking = self.observe_end_stand(t, rear, tracking, signed_speed, dt)
            if getattr(options, "near_end_stand", "off") != "off":  # plan 2026-11-02-near-leg-end-stand-c2
                tracking = self.near_end_stand(t, rear, tracking, signed_speed, dt)
        return SimpleNamespace(tracking=tracking, rear=rear)

    def _install_observe_replan(self, t: float, rear, replanned, config, signed_speed: float, dt: float):
        """The observe leg planned again, installed (the observe miss's replan and the start backoff's, plan
        2026-10-26-observe-start-backoff B5): its path recorded and written, the tracker with ``config``, the phase
        clock restarted, the realignment told; returns the new tracker's first update."""
        ms, state, hooks, paths, trackers = self.ms, self.state, self.hooks, self.paths, self.trackers
        paths["observe"] = replanned
        state.setdefault("paths", {})["observe"] = hooks.path_record(replanned)
        hooks.write_paths()
        hooks.show_path(replanned, "Observe", (0.2, 0.8, 0.8))
        trackers["observe"] = RearAxlePathTracker(
            replanned.poses,
            replanned.directions,
            replanned.curvatures_inv_m,
            config,
        )
        ms.phase_started = t
        self.realign_install("observe_replan")  # Plan D8 S4c-3 stage 2
        tracking = trackers["observe"].update(rear, signed_speed, dt)
        ms.last_tracking = tracking
        return tracking

    # --- docs/plans/2026-10-26-observe-start-backoff.md: the first far observation's start backoff ---
    def _observe_start_check(self):
        """(checker, clearance): the observe leg's start check, built as plan_observation_leg's search builds it
        (pallet_mission.observation_start_checker) from the inputs of this tick."""
        from forklift_core.planning import pallet_mission as pm
        from forklift_core.planning.grid_collision import make_checker

        options, hooks = self.options, self.hooks
        kw = dict(hooks.grid_kwargs("observe"))
        obstacles, footprint, bounds = pm.leg_obstacles(
            "observe", hooks.grid_world(options.scenario), self.geometry, pickup_obstacle=kw.get("pickup_obstacle"),
            pickup_bounds=self.observe_bounds())
        return make_checker(obstacles, footprint, bounds, kw.get("occupancy")), footprint, float(
            options.planner_config.clearance_m)

    def _observe_backoff_start(self, t: float, rear, target) -> bool:
        """B2/B3: after the observe miss's replan came back invalid_start, back off straight by the start check's own
        advice -- the first far observation, once per observe leg, the start free at zero clearance, the advice
        within 0.30 m, the sweep, the permission's candidate check and its start permit all passing. True: the
        backoff installed; False (recorded): the miss ends the mission as before."""
        from forklift_core.control import escape as esc
        from forklift_core.planning import pallet_mission as pm

        ms, state, options, obstacle, trackers = self.ms, self.state, self.options, self.obstacle, self.trackers
        serial = state["observe_replan_leg"]["serial"]
        rec = {"time_s": float(t), "rear": [float(v) for v in rear], "leg_serial": serial, "installed": False}
        state.setdefault("observe_start_backoffs", []).append(rec)
        if not self.scene_far_observe() or serial in self.observe_backoff_used or obstacle is None:
            rec["outcome"] = "not_eligible"
            return False
        checker, footprint, clearance = self._observe_start_check()
        start = PlanningPose(float(rear[0]), float(rear[1]), float(rear[2]))
        if not checker.free((start.x_m, start.y_m, start.yaw_rad), 0.0):
            rec["outcome"] = "overlap"
            return False
        layer = obstacle["layer"]
        pconf = layer.permission.config
        speed = float(options.backoff_speed_mps)
        stop_m = float(pconf.stopping.distance_m(speed) + pconf.step_m)
        kappa = float(self.hooks.held_kappa())
        rec["held_kappa"] = kappa
        pose_ = tuple(float(v) for v in rear)
        tries = rec.setdefault("tries", [])
        chosen = None
        for direction in (-1, 1):
            # back first, forward when the way back is refused for any reason (Isaac survey random_m S2/M2: the hall
            # bound behind, blocked at 0.15 m) -- plan v4 B3; every check below holds for either direction
            try_ = {"direction": direction}
            tries.append(try_)
            advice = pm.straight_start_advice(checker.free, clearance, start, direction, step_m=OBSERVE_BACKOFF_STEP_M,
                                              limit_m=OBSERVE_BACKOFF_LIMIT_M)
            try_["advice"] = advice
            if advice.get("backoff_m") is None:
                try_["outcome"] = "blocked" if "blocked_at_m" in advice else "no_room"
                continue
            length = min(float(advice["backoff_m"]) + OBSERVE_BACKOFF_PAD_M, float(advice["backoff_max_m"]),
                         OBSERVE_BACKOFF_LIMIT_M)
            try_["length_m"] = length
            if length < float(advice["backoff_m"]) + esc.END_POSITION_TOL_M - 1e-9:
                # clipped by the free run: the tracker may stop short of the advice by its end tolerance
                try_["outcome"] = "clipped"
                continue
            poses = esc.straight(rear, direction, length)
            if not esc.rectangles_sweep_free(checker, poses):
                try_["outcome"] = "precheck_sweep"
                continue
            ahead = esc.straight(rear, direction, length + stop_m)
            blocked = layer.check_candidate(ahead, current_pose=pose_, direction=direction, loaded=False).blocked
            if blocked is not None:
                try_["outcome"] = f"precheck_path:{blocked}"
                continue
            permit = layer.candidate_permit(t, poses, current_pose=pose_, direction=direction, loaded=False,
                                            curvature_inv_m=0.0, measured_curvature_inv_m=kappa, cap_mps=speed)
            try_["permit"] = permit
            if not permit["ok"]:
                try_["outcome"] = "precheck_permit"
                continue
            try_["outcome"] = "chosen"
            chosen = (direction, length, poses)
            break
        if chosen is None:
            rec["outcome"] = tries[0]["outcome"] if tries[0]["outcome"] == tries[-1]["outcome"] else "+".join(
                t_["outcome"] for t_ in tries)
            rec["advice"] = tries[0].get("advice")
            return False
        direction, length, poses = chosen
        rec.update(direction=direction, length_m=length, advice=tries[-1]["advice"])
        leg_tracker = trackers["observe"]
        n = len(poses)
        trackers["observe"] = RearAxlePathTracker(
            poses, np.full(n, direction, dtype=np.int8), np.zeros(n),
            replace(leg_tracker.config, cruise_speed_mps=speed, position_tolerance_m=esc.END_POSITION_TOL_M,
                    yaw_tolerance_rad=esc.END_YAW_TOL_RAD, overshoot_tolerance_m=esc.END_POSITION_TOL_M))
        self.observe_backoff = {"time_s": float(t), "serial": serial, "target": target, "leg_tracker": leg_tracker,
                                "config": leg_tracker.config, "tracker": trackers["observe"], "stop_m": stop_m,
                                "direction": direction,
                                "footprint": footprint, "released": False, "stopping": False, "record": rec}
        self.observe_backoff_used.append(serial)
        ms.phase_started = t
        self._refresh_for_new_leg(t, rear)
        rec["installed"] = True
        return True

    def observe_backoff_tick(self, t: float, rear, tracking, signed_speed: float, dt: float) -> SimpleNamespace:
        """B4/B5: the start backoff's tick, ahead of the stall and observe recoveries (the runner skips them while
        it lasts): the guard on the stop from here, braking on a moving failure, and at its end -- standing, the
        hold released, the start check again -- the same target planned once and installed, or the mission ended.
        The tracking it returns is never failed or arrived (no failure end, no observe arrival)."""
        ms, slam, hooks, options = self.ms, self.slam, self.hooks, self.options
        ob = self.observe_backoff
        rec = ob["record"]
        tracker = self.trackers["observe"]
        braking = replace(tracking, status="braking", speed_mps=0.0)
        if ob["stopping"]:
            rec["outcome"] = "stopped"
            hooks.require(False, "observe_start_backoff_stopped")
        checker, footprint, clearance = self._observe_start_check()
        from forklift_core.control.stop_sweep import stop_poses, sweep_margin_m

        margin = sweep_margin_m(footprint)
        if not all(checker.free(p, margin)
                   for p in stop_poses(rear, ob["direction"], ob["stop_m"], float(hooks.held_kappa()))):
            # the stop from here, straight on or with the steering held, reaches a rectangle: a hold on this tick
            # (the command assembly), the mission ends on the next
            ob["stopping"] = True
            self._observe_backoff_stop_t = float(t)
            rec["stop_pose"] = [float(v) for v in rear]
            return SimpleNamespace(tracking=braking, rear=rear)
        standing = slam["stop_now"] if slam is not None else abs(signed_speed) < 0.01
        ended = tracking.status == "arrived" or (
            standing and (tracking.status == "failed" or tracker.remaining_to_goal_m() <= 1e-6))
        if not ended:
            if tracking.status in ("failed", "arrived"):
                return SimpleNamespace(tracking=braking, rear=rear)  # a moving failure: brake to the stop first
            return SimpleNamespace(tracking=tracking, rear=rear)
        if not standing:
            return SimpleNamespace(tracking=braking, rear=rear)
        if not ob["released"]:
            ob["released"] = True
            before = [float(v) for v in rear]
            released = self.release_after_backoff(t, "release_after_observe_backoff")
            if released is not None:
                rear = released
                hooks.set_rear(rear)
            rec["end_rear"] = [float(v) for v in rear]
            rec["release_jump_m"] = float(math.hypot(float(rear[0]) - before[0], float(rear[1]) - before[1]))
            checker, footprint, clearance = self._observe_start_check()
        rec["end_free"] = bool(checker.free(tuple(float(v) for v in rear), clearance))
        if not rec["end_free"]:
            rec["outcome"] = "short"
            hooks.require(False, "observe_start_backoff_short")
        target, grid_world, scenario = ob["target"], hooks.grid_world, options.scenario
        start_ = hooks.wall()
        replanned = hooks.plan_observation_leg(
            grid_world(scenario), target, options.planner_config, geometry=self.geometry,
            start_rear=PlanningPose(float(rear[0]), float(rear[1]), float(rear[2])),
            pickup_bounds=self.observe_bounds(), extended=False, **hooks.grid_kwargs("observe"))
        leg_ = self.state["observe_replan_leg"]
        self.state["observe_replans"].append(
            {"time_s": t, "rear_pose": [float(v) for v in rear], "yaw_error_rad": tracking.yaw_error_rad,
             "status": replanned.status, "planning_wall_s": hooks.wall() - start_, "leg_serial": leg_["serial"],
             "after_backoff": True})
        rec["replan_status"] = replanned.status
        rec["replan_wall_s"] = self.state["observe_replans"][-1]["planning_wall_s"]
        if not replanned.success:
            rec["outcome"] = "replan_failed"
            hooks.require(False, f"observe_replan_failed:{replanned.status}")
        rec["replan_cusps"] = int(np.count_nonzero(np.diff(np.asarray(replanned.directions, dtype=int)) != 0))
        self.observe_backoff = None
        tracking = self._install_observe_replan(t, rear, replanned, ob["config"], signed_speed, dt)
        rec["outcome"] = "replanned"
        return SimpleNamespace(tracking=tracking, rear=rear)

    def observe_end_stand(self, t: float, rear, tracking, signed_speed: float, dt: float):
        """Plan 2026-10-24-leg-end-budget-stands O1: on the first far observation, a stop at the final goal without
        an arrival (remaining 0, tracking, not at a cusp, a zero command) whose zero command lasts OBSERVE_END_STAND_S
        (a stop detector judgement at the end, not 3 s of continuous standing), and on the
        tick it is judged stands (stop_now) outside the loose arrival bounds, is planned again to the same target --
        once per observe leg serial, within the leg's replan budget. The stop is timed through the stop detector's
        flicker and whatever the bounds say on the way (Isaac ler_1451714_random_m_s1 m2: 14 s at 0.055 m / 0.103-0.115
        rad, outside throughout, never fired -- the same stand's earlier cusp latch logged stop_lost / stop_confirmed
        seven times in 5 s); inside the bounds on the tick, the loose arrival's own count is left to finish. A failed
        attempt is recorded only here (no budget spent) and the truck keeps standing, so the loose arrival or the
        timeout follow as before; an installed one counts in observe_replans and restarts the obstacle layer's
        no-progress watch. Returns the tracking for this tick."""
        ms, state, slam, hooks, options, paths, trackers = (self.ms, self.state, self.slam, self.hooks, self.options,
                                                            self.paths, self.trackers)
        leg_ = state["observe_replan_leg"]
        tried_ = any(r.get("leg_serial") == leg_["serial"] for r in state.get("observe_end_stands", ()))
        standing_ = (
            not tried_
            and self.scene_far_observe()
            and tracking.status == "tracking"
            and not tracking.at_cusp
            and abs(tracking.speed_mps) < 1e-12
            and trackers["observe"].remaining_to_goal_m() <= 1e-9
            and not hooks.cusp_monitor().holds_observe()
        )
        if not standing_:
            state.pop("observe_end_stand", None)
            return tracking
        pending_ = state.setdefault("observe_end_stand", {"since_s": float(t)})
        stood_ = self.commands.work_elapsed(pending_["since_s"], t)
        outside_ = (tracking.position_error_m > options.observe_arrival_m
                    or abs(tracking.yaw_error_rad) > options.observe_arrival_yaw_rad)
        if stood_ < OBSERVE_END_STAND_S or not outside_ or not slam["stop_now"]:
            return tracking
        state.pop("observe_end_stand", None)
        record = {"time_s": float(t), "leg_serial": leg_["serial"], "zero_command_s": float(stood_),
                  "position_error_m": float(tracking.position_error_m), "yaw_error_rad": float(tracking.yaw_error_rad),
                  "rear_pose": [float(v) for v in rear]}
        records_ = state.setdefault("observe_end_stands", [])
        if len(state["observe_replans"]) - leg_["start"] >= options.observe_replans_per_leg:
            records_.append({**record, "outcome": "no_budget"})
            return tracking
        grid_world, grid_kwargs, plan_observation_leg = hooks.grid_world, hooks.grid_kwargs, hooks.plan_observation_leg
        planner_config, scenario, geometry = options.planner_config, options.scenario, self.geometry
        target = PlanningPose(*(float(v) for v in paths["observe"].poses[-1]))
        replan_start = hooks.wall()
        replanned = plan_observation_leg(  # the observe_miss replan's call, its names (the planning config audit)
            grid_world(scenario), target, planner_config, geometry=geometry,
            start_rear=PlanningPose(float(rear[0]), float(rear[1]), float(rear[2])),
            pickup_bounds=self.observe_bounds(), extended=False, **grid_kwargs("observe"),
        )
        record["planning_wall_s"] = hooks.wall() - replan_start
        if not replanned.success:
            records_.append({**record, "outcome": f"failed:{replanned.status}"})
            return tracking
        records_.append({**record, "outcome": "installed"})
        state["observe_replans"].append(
            {"time_s": t, "rear_pose": [float(v) for v in rear], "yaw_error_rad": ms.last_tracking.yaw_error_rad,
             "status": replanned.status, "planning_wall_s": record["planning_wall_s"], "leg_serial": leg_["serial"],
             "budget_left": options.observe_replans_per_leg - (len(state["observe_replans"]) + 1 - leg_["start"]),
             "trigger": "observe_end_stand"})
        paths["observe"] = replanned
        state.setdefault("paths", {})["observe"] = hooks.path_record(replanned)
        hooks.write_paths()
        hooks.show_path(replanned, "Observe", (0.2, 0.8, 0.8))
        trackers["observe"] = RearAxlePathTracker(replanned.poses, replanned.directions, replanned.curvatures_inv_m,
                                                  trackers["observe"].config)
        ms.phase_started = t
        if self.obstacle is not None:
            # the no-progress watch starts over on the new leg: its best remaining stood at 0 at the stand, so the new
            # leg's progress would never refresh it (as C2's install, plan 2026-11-02-near-leg-end-stand-c2 1)
            self.obstacle.pop("progress", None)
        self.realign_install("observe_replan")
        tracking = trackers["observe"].update(rear, signed_speed, dt)
        ms.last_tracking = tracking
        return tracking

    def _near_end_shadow_close(self, end: str, t: float | None = None) -> None:
        """C2 5.1: end the open shadow episode -- its record gets ``end`` (and the time)."""
        state = self.state
        open_ = state.pop("near_end_shadow_open", None)
        if open_ is not None:
            state["observe_end_stands"][open_["index"]]["end"] = {"kind": end, "time_s": t}

    def near_end_shadow_tick(self, tracking, t: float) -> None:
        """C2 5.1: on every later observe tick, the open shadow episode ends the moment the stand is no longer the
        judged one -- another tracker (a replan, another leg) or a resumed command, before any arrival. A loose
        arrival of the same tracker ends it in ``command()`` (``near_end_shadow_arrival``); left open, the run's own
        end tells (a timeout, or undecidable)."""
        state, ms = self.state, self.ms
        open_ = state.get("near_end_shadow_open")
        if open_ is None:
            return
        same_ = (open_["leg_serial"] == state["observe_replan_leg"]["serial"]
                 and open_["phase_started_s"] == float(ms.phase_started)
                 and open_["observe_replans_n"] == len(state["observe_replans"]))
        if not same_:
            self._near_end_shadow_close("tracker_changed", float(ms.phase_started))
        elif abs(tracking.speed_mps) >= 1e-12:
            self._near_end_shadow_close("command_resumed", float(t))
        elif tracking.status != "tracking":
            self._near_end_shadow_close(f"status:{tracking.status}", float(t))

    def near_end_shadow_arrival(self, t: float) -> None:
        """C2 5.1: a loose arrival on the observe leg; it ends the open shadow episode as ``loose_arrival`` only when
        it is the same tracker the judgement was on (else the episode had already ended)."""
        open_ = self.state.get("near_end_shadow_open")
        if open_ is None:
            return
        same_ = (open_["leg_serial"] == self.state["observe_replan_leg"]["serial"]
                 and open_["phase_started_s"] == float(self.ms.phase_started)
                 and open_["observe_replans_n"] == len(self.state["observe_replans"]))
        self._near_end_shadow_close("loose_arrival" if same_ else "tracker_changed", float(t))

    def near_reobserve_leg(self) -> bool:
        """Plan 2026-11-02-near-leg-end-stand-c2 1: the near re-observation leg -- installed after the far capture
        (``near_leg_or_recapture``: the near capture pending with its waypoint) and still driven, neither a held
        realignment, the bottom-deck legs, a start backoff nor an obstacle backoff, and never the first far
        observation O1 owns (``near_active()`` holds only in approach / insert, so it cannot tell this leg)."""
        ms, state, obstacle = self.ms, self.state, self.obstacle
        if self.slam is None or ms.phase != "observe":
            return False
        near_capture_ = state.get("near_capture") or {}
        if near_capture_.get("status") != "pending" or "waypoint" not in near_capture_:
            return False
        if self.realign_active() or self.bottom_deck_leg_active() or self.observe_backoff is not None:
            return False
        if obstacle is not None and obstacle.get("backoff", {}).get("phase") == "observe":
            return False
        return not self.scene_far_observe()

    def near_loose_bounds(self, t: float) -> tuple[float, float, str]:
        """K1 (docs/plans/2026-11-13-k1-near-loose-arrival.md 2.1): the loose arrival bounds for this tick and their
        source. The common observe bounds ("common") unless ``--near-observe-arrival`` is given and this is the near
        re-observation leg; there the narrow bounds ("narrow") until C2 was tried on the leg serial (any outcome),
        the leg's replan budget is spent or less than NEAR_LOOSE_DEADLINE_MARGIN_S of its time limit remain, when the
        common bounds come back ("fallback", recorded once per leg serial and reason). Without the option nothing is
        read or written beyond the two common values."""
        options = self.options
        narrow = getattr(options, "near_observe_arrival", None)
        if narrow is None or not self.near_reobserve_leg():
            return options.observe_arrival_m, options.observe_arrival_yaw_rad, "common"
        state, ms = self.state, self.ms
        leg_ = state["observe_replan_leg"]
        reason = None
        if any(r.get("kind") == "near" and r.get("leg_serial") == leg_["serial"]
               for r in state.get("observe_end_stands", ())):
            reason = "c2_tried"
        elif len(state["observe_replans"]) - leg_["start"] >= options.observe_replans_per_leg:
            reason = "budget_spent"
        elif self.tracking_limit(t) - self.commands.work_elapsed(ms.phase_started, t) < NEAR_LOOSE_DEADLINE_MARGIN_S:
            reason = "deadline"
        if reason is None:
            return float(narrow[0]), float(narrow[1]), "narrow"
        fallbacks = state.setdefault("near_loose_fallbacks", [])
        if not any(f["leg_serial"] == leg_["serial"] and f["reason"] == reason for f in fallbacks):
            fallbacks.append({"time_s": float(t), "leg_serial": leg_["serial"], "reason": reason})
        return options.observe_arrival_m, options.observe_arrival_yaw_rad, "fallback"

    def near_loose_event(self, t: float, kind: str, tracking, rear) -> None:
        """K1 2.2: the stand's intervention record, opened once per stand (``blocked_arrival``: the common bounds
        would have started the loose arrival's second; ``extra_c2``: C2 judged outside only by the narrow bounds); a
        later kind on the same stand is added to it. The waypoint-frame components say how the error lay."""
        state = self.state
        if state.get("near_loose_open") is not None:
            open_ = state["near_loose_refusals"][state["near_loose_open"]]
            if kind not in open_["kinds"]:
                open_["kinds"].append(kind)
            return
        if state.get("near_loose_pending") is not None:  # a new stand before the last one's outcome: it ends there
            state["near_loose_refusals"][state.pop("near_loose_pending")]["superseded_by"] = len(
                state["near_loose_refusals"])
        leg_ = state["observe_replan_leg"]
        waypoint = (state.get("near_capture") or {}).get("waypoint")
        along = lateral = None
        if waypoint is not None:
            c_, s_ = math.cos(float(waypoint[2])), math.sin(float(waypoint[2]))
            dx, dy = float(rear[0]) - float(waypoint[0]), float(rear[1]) - float(waypoint[1])
            along, lateral = c_ * dx + s_ * dy, -s_ * dx + c_ * dy
        record = {"time_s": float(t), "mission_id": self.commands.mission_id, "leg_serial": leg_["serial"],
                  "observe_replans_n": len(state["observe_replans"]), "kinds": [kind],
                  "position_error_m": float(tracking.position_error_m), "yaw_error_rad": float(tracking.yaw_error_rad),
                  "along_m": along, "lateral_m": lateral, "rear_pose": [float(v) for v in rear]}
        state.setdefault("near_loose_refusals", []).append(record)
        state["near_loose_open"] = len(state["near_loose_refusals"]) - 1

    def near_loose_close(self, t: float, tracking, source: str, standing: bool) -> None:
        """K1 2.2: the stand and its outcome are two things. The open stand ends at an arrival or when the truck
        stops standing at the leg's end (a command resumed -- C2's replan --, a new leg, the phase left); the record
        then waits (``near_loose_pending``) for its outcome: the first observe arrival after it (the bounds source
        that took it, whether the error was inside the narrow bounds, the leg serial it came on) and the near
        capture's status once it leaves ``pending``. A new stand before that supersedes it."""
        state, options, ms = self.state, self.options, self.ms
        if state.get("near_loose_open") is not None:
            index = state["near_loose_open"]
            record = state["near_loose_refusals"][index]
            if tracking.status != "arrived" and standing:
                return
            if tracking.status != "arrived":
                record.setdefault("ends", []).append({"time_s": float(t), "how": "moved",
                                                      "observe_replans_n": len(state["observe_replans"])})
            state.pop("near_loose_open")
            state["near_loose_pending"] = index
        else:
            record = state["near_loose_refusals"][state["near_loose_pending"]]
        if tracking.status == "arrived" and self.near_reobserve_leg():
            # the near observation goal's own arrival (a backoff's end was already turned back into tracking); one
            # on another leg is kept apart from the recovery's
            key_ = "arrival" if record["leg_serial"] == state["observe_replan_leg"]["serial"] else "other_leg_arrival"
            if key_ in record:
                return
            narrow = options.near_observe_arrival
            record[key_] = {
                "time_s": float(t), "bounds_source": source,
                "inside_narrow": bool(tracking.position_error_m <= narrow[0]
                                      and abs(tracking.yaw_error_rad) <= narrow[1]),
                "position_error_m": float(tracking.position_error_m), "yaw_error_rad": float(tracking.yaw_error_rad),
                "observe_replans_n": len(state["observe_replans"]),
                "leg_serial": state["observe_replan_leg"]["serial"]}

    def near_loose_outcome(self, t: float) -> None:
        """K1 2.2: a waiting record takes the near capture's status when it leaves ``pending`` some way the explicit
        settlements (near_loose_settle) did not see; called at the top of command() only while a record waits."""
        state = self.state
        status = (state.get("near_capture") or {}).get("status")
        if status != "pending":
            self.near_loose_settle(t, status if status is not None else "absent", "next_tick")

    def near_loose_settle(self, t: float, status: str, how: str) -> None:
        """K1 2.2: the waiting record's outcome where the near capture is decided -- accepted (``done``), not
        detected (``failed``, before the run ends on it), refused into a realignment (``realign_refused``, before
        the capture record is moved away). A record still waiting when the run ends some other way keeps no
        ``capture``: the run's own end says how it ended."""
        state = self.state
        record = state["near_loose_refusals"][state.pop("near_loose_pending")]
        record["capture"] = {"time_s": float(t), "status": status, "how": how}

    def near_end_stand(self, t: float, rear, tracking, signed_speed: float, dt: float):
        """Plan 2026-11-02-near-leg-end-stand-c2 (C2): O1's rule on the near re-observation leg. A stop at its final
        goal without an arrival (remaining 0, tracking, not at a cusp, a zero command) whose zero command lasts
        OBSERVE_END_STAND_S, and on the tick it is judged stands (stop_now) outside the loose arrival bounds, is
        planned again to the same target under the final-goal SLAM hold -- once per near leg serial, within the
        leg's replan budget; an installed replan restarts the obstacle layer's no-progress watch. A failed attempt
        or a spent budget is recorded and the truck keeps standing (the loose arrival or the timeout follow as
        before). ``--near-end-stand shadow`` records the judgement only (``shadow`` / ``shadow_no_budget``). Its own
        clock key: O1 clears ``observe_end_stand`` on every tick it does not apply. Returns the tracking."""
        ms, state, slam, hooks, options, paths, trackers = (self.ms, self.state, self.slam, self.hooks, self.options,
                                                            self.paths, self.trackers)
        mode_ = getattr(options, "near_end_stand", "off")
        leg_ = state["observe_replan_leg"]
        self.near_end_shadow_tick(tracking, t)
        tried_ = any(r.get("kind") == "near" and r.get("leg_serial") == leg_["serial"]
                     for r in state.get("observe_end_stands", ()))
        standing_ = (
            not tried_
            and self.near_reobserve_leg()  # a held realignment is not this leg (near_capture_realign_held_recovery's)
            and tracking.status == "tracking"
            and not tracking.at_cusp
            and abs(tracking.speed_mps) < 1e-12
            and trackers["observe"].remaining_to_goal_m() <= 1e-9
            and not hooks.cusp_monitor().holds_observe()
        )
        if not standing_:
            state.pop("near_end_stand", None)
            return tracking
        pending_ = state.setdefault("near_end_stand", {"since_s": float(t)})
        stood_ = self.commands.work_elapsed(pending_["since_s"], t)
        bound_m_, bound_rad_, bound_src_ = self.near_loose_bounds(t)  # K1 2.1: the same bounds as the loose arrival
        outside_ = (tracking.position_error_m > bound_m_
                    or abs(tracking.yaw_error_rad) > bound_rad_)
        if stood_ < OBSERVE_END_STAND_S or not outside_ or not slam["stop_now"]:
            return tracking
        if bound_src_ == "narrow" and not (tracking.position_error_m > options.observe_arrival_m
                                           or abs(tracking.yaw_error_rad) > options.observe_arrival_yaw_rad):
            self.near_loose_event(t, "extra_c2", tracking, rear)  # K1 2.2 (b): before C2 records or installs
        state.pop("near_end_stand", None)
        record = {"time_s": float(t), "kind": "near", "leg_serial": leg_["serial"], "zero_command_s": float(stood_),
                  "position_error_m": float(tracking.position_error_m), "yaw_error_rad": float(tracking.yaw_error_rad),
                  "rear_pose": [float(v) for v in rear], "slam_mode": slam["tracker"].mode}
        records_ = state.setdefault("observe_end_stands", [])
        budget_ = len(state["observe_replans"]) - leg_["start"] < options.observe_replans_per_leg
        if state.get("near_loose_open") is not None:  # K1 2.2: this C2 judgement belongs to the open stand's record
            state["near_loose_refusals"][state["near_loose_open"]]["c2_record_index"] = len(records_)
        if mode_ == "shadow":
            # C2 5.1: what ties the judgement to this very stand -- the mission, the leg, the tracker installed at
            # phase_started, its path and goal, the stand's start and the loose arrivals so far; the episode stays open
            # until the loose arrival, a resumed command, another tracker or the end of the run says how it ended
            poses_ = np.asarray(paths["observe"].poses, dtype=float)
            records_.append({**record, "outcome": "shadow" if budget_ else "shadow_no_budget",
                             "mission_id": self.commands.mission_id, "phase_started_s": float(ms.phase_started),
                             "stand_since_s": float(pending_["since_s"]),
                             "path_sha256": hashlib.sha256(  # the whole path: poses, gears and curvatures
                                 poses_.tobytes()
                                 + np.asarray(paths["observe"].directions, dtype=np.int8).tobytes()
                                 + np.asarray(paths["observe"].curvatures_inv_m, dtype=float).tobytes()).hexdigest(),
                             "goal": [float(v) for v in poses_[-1]],
                             "observe_replans_n": len(state["observe_replans"]),
                             "loose_arrivals_n": len(state.get("observe_loose_arrivals", ()))})
            state["near_end_shadow_open"] = {"index": len(records_) - 1, "leg_serial": leg_["serial"],
                                             "phase_started_s": float(ms.phase_started),
                                             "observe_replans_n": len(state["observe_replans"])}
            return tracking
        if not budget_:
            records_.append({**record, "outcome": "no_budget"})
            return tracking
        grid_world, grid_kwargs, plan_observation_leg = hooks.grid_world, hooks.grid_kwargs, hooks.plan_observation_leg
        planner_config, scenario, geometry = options.planner_config, options.scenario, self.geometry
        target = PlanningPose(*(float(v) for v in paths["observe"].poses[-1]))
        replan_start = hooks.wall()
        replanned = plan_observation_leg(  # the observe_miss replan's call and names, as O1's
            grid_world(scenario), target, planner_config, geometry=geometry,
            start_rear=PlanningPose(float(rear[0]), float(rear[1]), float(rear[2])),
            pickup_bounds=self.observe_bounds(), extended=False, **grid_kwargs("observe"),
        )
        record["planning_wall_s"] = hooks.wall() - replan_start
        if not replanned.success:
            records_.append({**record, "outcome": f"failed:{replanned.status}"})
            return tracking
        records_.append({**record, "outcome": "installed"})
        state["observe_replans"].append(
            {"time_s": t, "rear_pose": [float(v) for v in rear], "yaw_error_rad": ms.last_tracking.yaw_error_rad,
             "status": replanned.status, "planning_wall_s": record["planning_wall_s"], "leg_serial": leg_["serial"],
             "budget_left": options.observe_replans_per_leg - (len(state["observe_replans"]) + 1 - leg_["start"]),
             "trigger": "near_end_stand"})
        paths["observe"] = replanned
        state.setdefault("paths", {})["observe"] = hooks.path_record(replanned)
        hooks.write_paths()
        hooks.show_path(replanned, "Observe", (0.2, 0.8, 0.8))
        trackers["observe"] = RearAxlePathTracker(replanned.poses, replanned.directions, replanned.curvatures_inv_m,
                                                  trackers["observe"].config)
        ms.phase_started = t
        if self.obstacle is not None:
            # C2 1: the no-progress watch starts over on the new leg (its best remaining length stood at 0, so the new
            # leg's progress would never refresh it -- Codex C2 review 1 P2-1)
            self.obstacle.pop("progress", None)
        self.realign_install("observe_replan")
        tracking = trackers["observe"].update(rear, signed_speed, dt)
        ms.last_tracking = tracking
        return tracking

    def command(self, t: float, rear, rear_stamp: float, tracking, signed_speed: float, dwell_hold: bool,
                dwell_standing: bool, safety_hold: bool) -> SimpleNamespace:
        """The follower's command and what stops it before the arrival: a failed tracker ends the run, SLAM
        warming holds still, the D8b dwells and the scheduled safety stops on the approach straight, the
        near-field stop (and its carriage-corner insertion end), a loose observe arrival standing within
        its tolerance, and a backoff's end (stand, release, force the replan). Returns ``requested_speed``,
        ``curvature``, ``tracking``, ``rear`` and the three hold flags."""
        ms, state, obstacle, slam, hooks, options, near = (self.ms, self.state, self.obstacle, self.slam, self.hooks,
                                                          self.options, self.near)
        trackers = self.trackers
        dwells, safety_stops, dwell_d_end_m = options.dwells, options.safety_stops, options.dwell_d_end_m
        OBSERVE_ARRIVAL_M, OBSERVE_ARRIVAL_YAW_RAD = options.observe_arrival_m, options.observe_arrival_yaw_rad
        require, dump_tracking, near_tick, release_after_backoff = (
            hooks.require, hooks.dump_tracking, self.near_tick, self.release_after_backoff)
        if tracking.status == "failed":
            dump_tracking("failed", tracking)
        require(
            tracking.status != "failed",
            f"Tracking failed in {ms.phase}: pos={tracking.position_error_m:.4f},yaw={tracking.yaw_error_rad:.4f}",
        )
        if state.get("near_loose_pending") is not None:  # K1 2.2: only while an intervention waits for its outcome
            self.near_loose_outcome(t)
        requested_speed, curvature = (
            tracking.speed_mps,
            tracking.curvature_inv_m,
        )
        if slam is not None and not slam_may_drive(slam):
            requested_speed = 0.0  # warming up (or no gyro bias yet): hold still
        if (
            dwells is not None and ms.phase == "approach"
            and state.get("near_capture", {}).get("status") == "done"
        ):
            # Plan D8b calibration dwells (recording runs only): stand at the
            # straight's start, at each camera-face gap and after arriving.
            hold_, released_ = dwells.update(
                t, d_est_m=trackers["approach"].remaining_to_goal_m() + dwell_d_end_m,
                still=bool(slam["stop_now"]), arrived=tracking.status == "arrived",
            )
            if hold_:
                requested_speed = 0.0
                # Steering held too: turning at standstill shifted the body
                # 20 um per 0.1 s through a whole stand (matrix 1883 seed 3,
                # 0.18-0.25 rad of steering in every start dwell).
                dwell_hold = True
                # The wheels lock only once the truck has stopped: locked at the
                # trigger, while still braking, they sprang the body back ~0.8 mm
                # (diagnostic 1984).
                dwell_standing = dwells.active is not None and dwells.active["still_since_s"] is not None
                if tracking.status == "arrived":
                    tracking = replace(tracking, status="tracking", speed_mps=0.0)
            elif released_:
                # Accelerate from the stop, not from the slew's held cruise.
                trackers["approach"].restart_speed_slew(0.0)
                requested_speed = 0.0
        if (
            safety_stops is not None and ms.phase == "approach"
            and state.get("near_capture", {}).get("status") == "done"
        ):
            # Plan D8 S4a-1 ⓪: the near-field tracker's safety stop, scheduled --
            # zero command, steering held (the dwell path), no wheel lock.
            hold_, released_ = safety_stops.update(
                t, d_est_m=trackers["approach"].remaining_to_goal_m() + dwell_d_end_m,
                still=bool(slam["stop_now"]),
            )
            if hold_:
                requested_speed = 0.0
                dwell_hold = True
                # A safety stop is a step to zero at the wheels, as the permission's
                # cap and the e-stop are (the stop the stopping model measured), not
                # the slewed braking of a dwell (Codex S4a-1 ⓪ review P1).
                safety_hold = True
                if tracking.status == "arrived":
                    tracking = replace(tracking, status="tracking", speed_mps=0.0)
            elif released_:
                trackers["approach"].restart_speed_slew(0.0)
                requested_speed = 0.0
        if near is not None and near["tracker"] is not None and ms.phase in ("approach", "insert"):
            # Plan D8 S4a ④: the near-field stop, before this tick's arrival --
            # zero command, steering held (the safety stop the drive terms were
            # measured with), arrival deferred; a restart only from standing.
            hold_, released_, arrive_ = near_tick(t, rear_stamp, rear, requested_speed, ms.phase, curvature,
                                                  tracking.status == "arrived")
            if arrive_:
                # Plan D8 S4a-2 ③: the carriage-corner insertion end, standing: the
                # insertion's own arrival processing (insert -> lift) follows.
                requested_speed = 0.0
                dwell_hold = True
                safety_hold = True
                tracking = replace(tracking, status="arrived", speed_mps=0.0)
            elif hold_:
                requested_speed = 0.0
                dwell_hold = True
                safety_hold = True
                if tracking.status == "arrived":
                    tracking = replace(tracking, status="tracking", speed_mps=0.0)
            elif released_:
                trackers[ms.phase].restart_speed_slew(0.0)
                requested_speed = 0.0
        # K1 (docs/plans/2026-11-13-k1-near-loose-arrival.md 2.1): on the near re-observation leg the narrow bounds,
        # with --near-observe-arrival; without the option these are OBSERVE_ARRIVAL_M / _YAW_RAD and nothing is written
        loose_m_, loose_rad_, loose_src_ = (self.near_loose_bounds(t) if ms.phase == "observe"
                                            else (OBSERVE_ARRIVAL_M, OBSERVE_ARRIVAL_YAW_RAD, "common"))
        loose_stand_ = (
            ms.phase == "observe" and tracking.status == "tracking" and self.observe_backoff is None
            and trackers[ms.phase].remaining_to_goal_m() <= 1e-9 and abs(tracking.speed_mps) < 1e-12
            and (slam["stop_now"] if slam is not None else abs(signed_speed) < 0.01)
        )
        if (
            loose_src_ == "narrow" and loose_stand_
            and tracking.position_error_m <= OBSERVE_ARRIVAL_M and abs(tracking.yaw_error_rad) <= OBSERVE_ARRIVAL_YAW_RAD
            and not (tracking.position_error_m <= loose_m_ and abs(tracking.yaw_error_rad) <= loose_rad_)
        ):
            self.near_loose_event(t, "blocked_arrival", tracking, rear)  # K1 2.2 (a)
        if (
            loose_stand_
            and tracking.position_error_m <= loose_m_
            and abs(tracking.yaw_error_rad) <= loose_rad_
        ):
            # The tracker stops at a path end it missed sideways and never
            # arrives (L3c v38 seed 3: 6.1 cm off an arc's end). An
            # observation waypoint is a viewpoint, not a docking pose:
            # perception uses the pose the truck stands at. Standing 1 s
            # within OBSERVE_ARRIVAL_M is arrival there.
            loose = state.setdefault("observe_loose_arrival", {})
            loose.setdefault("since_s", t)
            if self.commands.work_elapsed(loose["since_s"], t) >= 1.0:
                state.setdefault("observe_loose_arrivals", []).append(
                    {"time_s": t, "position_error_m": tracking.position_error_m,
                     "yaw_error_rad": tracking.yaw_error_rad}
                )
                self.near_end_shadow_arrival(t)  # C2 5.1: a shadow episode on this stand ends as a loose arrival
                state.pop("observe_loose_arrival", None)
                tracking = replace(tracking, status="arrived")
        else:
            state.pop("observe_loose_arrival", None)
        if (
            tracking.status == "arrived" and obstacle is not None
            and obstacle.get("backoff", {}).get("phase") == ms.phase
        ):
            # The end of a backoff is not the leg's arrival: stand and
            # replan the leg from here, each second until a replan is
            # accepted (D4 delta).
            back_ = obstacle["backoff"]
            if "end_s" not in back_:
                back_["end_s"] = t
                obstacle.setdefault("backoff_records", []).append(
                    {"phase": ms.phase, "start_s": back_["time_s"], "end_s": t,
                     "rear": [float(v) for v in rear], "escape": bool(back_.get("escape"))}
                )
            # Plan v4 E3: standing first -- then the hold released and the replan forced.
            standing_b = slam["stop_now"] if slam is not None else abs(signed_speed) < 0.01
            if standing_b and not back_.get("released"):
                back_["released"] = True
                # The stop's cause, read before the release refreshes the permission, for the
                # forced replan's record (Codex implementation review 2 P2).
                perm_b = obstacle["layer"].permission
                back_["stop_cause"] = {
                    "path": getattr(perm_b.path_check, "blocked", None),
                    "estop": getattr(getattr(perm_b, "last_estop", None), "blocked", None),
                }
                released_b = release_after_backoff(t, "release_after_backoff")
                if released_b is not None:
                    rear = released_b
                    hooks.set_rear(rear)  # the runner's closures read its rear (Codex slice-3 P2)
            if standing_b and self.commands.work_elapsed(back_.get("forced_s", -1e9), t) >= 1.0:
                back_["forced_s"] = t
                obstacle["force_replan"] = ms.phase
            tracking = replace(tracking, status="tracking", speed_mps=0.0)
            requested_speed = 0.0
        if state.get("near_loose_open") is not None or state.get("near_loose_pending") is not None:
            # K1 2.2, after a backoff's end was turned back into tracking: the stand goes on while the leg stands at
            # its end (stop detection aside: C2's wait spans it)
            stand_on_ = (ms.phase == "observe" and tracking.status == "tracking"
                         and trackers[ms.phase].remaining_to_goal_m() <= 1e-9 and abs(tracking.speed_mps) < 1e-12)
            self.near_loose_close(t, tracking, loose_src_, stand_on_)
        self._command_curvature = float(curvature)  # the exit-prefix watch's commanded stop arc (plan D2)
        return SimpleNamespace(requested_speed=requested_speed, curvature=curvature, tracking=tracking, rear=rear,
                               dwell_hold=dwell_hold, dwell_standing=dwell_standing, safety_hold=safety_hold)

    def observe_failed(self, t: float, rear, attempt: dict, attempt_number: int, observation) -> bool:
        """An observation that did not detect the pallet: a near capture fails outright (no fallback to the
        far estimate); otherwise the remaining observation candidates are planned from here and the first
        reachable one installed as the observe leg (all exhausted ends the run, or the repeat-capture
        diagnostic). True ends the mission loop (the repeat diagnostic's target not reached)."""
        ms, state, hooks, options = self.ms, self.state, self.hooks, self.options
        paths, trackers, geometry, settings, transition = self.paths, self.trackers, self.geometry, self.settings, self.transition
        planner_config, scenario, pickup_bounds, speeds = (options.planner_config, options.scenario, options.pickup_bounds,
                                                           options.speeds)
        CUSP_HEADING_HOLD_RAD, Pose2D = options.cusp_heading_hold_rad, PlanningPose
        require, wall, grid_world, grid_kwargs, plan_observation_leg = (
            hooks.require, hooks.wall, hooks.grid_world, hooks.grid_kwargs, hooks.plan_observation_leg)
        if self.bottom_deck_returning():
            return self._bottom_deck_reobserve_failed(t, rear, attempt, attempt_number, observation)
        far_ = attempt.get("recognition") or {}
        decided_ = str((far_.get("decided") or {}).get("hypothesis") or "")
        if far_.get("status") == "not_pickable" and "fork_spacing_adjust" in (
                list(far_.get("reasons") or []) + [far_.get("reason")]) and decided_ and not decided_.startswith(
                "parametric"):
            # A known shape whose fixed openings do not fit the forks at this spacing (T11 at 0.3725 m, 2026-10-21):
            # another viewpoint changes neither, so the mission ends by name instead of trying the next observation
            # points until the obstacle watch stops it. A measured (parametric) fit may change with a better view and
            # looks again as before (Codex T11 review P2).
            require(False, "not_pickable:fork_spacing_adjust")
        apply_tracker_profile, realign_install, record_tracker_configs = (
            self.apply_tracker_profile, self.realign_install, self.record_tracker_configs)
        attempt["retry_reason"] = (
            f"perception_{observation.status}:{observation.reason}"
        )
        if state.get("near_capture", {}).get("status") == "pending":
            # No silent fallback to the far estimate (v3.6).
            state["near_capture"]["status"] = "failed"
            if state.get("near_loose_pending") is not None:  # K1 2.2: before the run ends on it
                self.near_loose_settle(t, "failed", "observe_failed")
            require(
                False,
                f"near_capture_failed:{attempt['retry_reason']}",
            )
        hooks.set_inset(f"인식 실패 #{attempt_number} · 재관측 이동", f"사유: {observation.reason}")
        if self.jobs is not None and getattr(hooks, "live_abort", None) is not None and not options.repeat_captures:
            # A live run (plan 2026-10-22-live-far-recognition task 10): the remaining candidates are the planning
            # worker's -- the truck stands at the observation pose meanwhile and the ticks go on (D8b).
            self._observe_failed_request(t, rear, {"first": ms.next_candidate_index,
                                                   "retry_reason": attempt["retry_reason"]})
            return False
        planning_start = wall()
        observe_plan = None
        while ms.next_candidate_index < len(
            options.observation_waypoints
        ):
            candidate_index = ms.next_candidate_index
            ms.next_candidate_index += 1
            coordinates = options.observation_waypoints[
                candidate_index
            ]
            waypoint = Pose2D(*coordinates)
            candidate_plan = plan_observation_leg(
                grid_world(scenario),
                waypoint,
                planner_config,
                geometry=geometry,
                start_rear=Pose2D(rear[0], rear[1], rear[2]),
                pickup_bounds=self.observe_bounds(),
                # Re-observation keeps the earlier ladder.
                extended=False,
                **grid_kwargs("observe"),
            )
            state["observation_candidates"].append(
                {
                    "candidate_index": candidate_index,
                    "pose": list(coordinates),
                    "start_rear": rear.tolist(),
                    "success": candidate_plan.success,
                    "status": candidate_plan.status,
                    "analytic_expansion_interval": (
                        candidate_plan.analytic_expansion_interval
                    ),
                    "search_attempts": [
                        list(entry)
                        for entry in candidate_plan.search_attempts
                    ],
                }
            )
            if candidate_plan.success:
                observe_plan = candidate_plan
                state["observation_waypoint_selected"] = list(
                    coordinates
                )
                break
        state["planning_wall_s"] += (
            wall() - planning_start
        )
        if observe_plan is None and options.repeat_captures:
            state["repeat_capture"] = {
                "status": "repeat_target_not_reached",
                "attempts_made": attempt_number,
                "reason": "candidates_exhausted",
            }
            transition("repeat_target_not_reached", t)
            return True
        if observe_plan is None:
            state["planning_status"] = "all_candidates_exhausted"
            reasons = ";".join(
                candidate["status"]
                for candidate in state["observation_candidates"]
            )
            require(
                False,
                f"observe:all_candidates_exhausted:{attempt['retry_reason']}:{reasons}",
            )
        state["planning_status"] = observe_plan.status
        paths["observe"] = observe_plan
        trackers["observe"] = self.observe_tracker(observe_plan)
        ms.phase_started = t
        apply_tracker_profile()
        realign_install("observe_candidate")  # Plan D8 S4c-3 stage 2
        record_tracker_configs()
        return False

    def _observe_failed_request(self, t: float, rear, ctx: dict) -> None:
        """The candidates left after ``ctx["first"]`` asked of the worker from where the truck stands, on the near
        ladder only (as the synchronous re-observation), within 20 s each."""
        options, hooks = self.options, self.hooks
        waypoints = [tuple(float(v) for v in w) for w in options.observation_waypoints[ctx["first"]:]]
        grid = dict(hooks.grid_kwargs("observe"))
        grid.pop("deadline", None)
        world = hooks.grid_world(replace(options.scenario,
                                         start_rear=PlanningPose(float(rear[0]), float(rear[1]), float(rear[2]))))
        payload = {"world": world, "waypoints": waypoints, "config": options.planner_config,
                   "geometry": self.geometry, "pickup_bounds": self.observe_bounds(), "grid_kwargs": grid,
                   "ladders": (False,), "deadline": determinism.deadline(max(1, len(waypoints)) * 20.0)}
        self._request("observe_failed", "observe_ladder", payload, t, rear, self._applied_now(), dict(ctx))

    def _observe_failed_finish(self, p, value, t: float, rear) -> None:
        """The worker's answer for the remaining candidates: the first reachable one installed as the observe leg
        (as the synchronous loop does), else the mission ends as it did (all candidates exhausted)."""
        ms, state, options = self.ms, self.state, self.options
        first = p.ctx["first"]
        for c in value["candidates"]:
            state["observation_candidates"].append(
                {"candidate_index": first + int(c["candidate_index"]), "pose": c["pose"], "start_rear": c["start_rear"],
                 "success": c["success"], "status": c["status"],
                 "analytic_expansion_interval": c.get("analytic_expansion_interval"),
                 "search_attempts": c.get("search_attempts", []), "extended_ladder": c.get("extended_ladder", False)})
        state["planning_wall_s"] += float(value.get("wall_s", 0.0))
        if value["result"] is None:
            ms.next_candidate_index = len(options.observation_waypoints)
            state["planning_status"] = "all_candidates_exhausted"
            reasons = ";".join(c["status"] for c in state["observation_candidates"])
            if value.get("timed_out"):
                reasons += ";timeout"
            self.hooks.require(False, f"observe:all_candidates_exhausted:{p.ctx['retry_reason']}:{reasons}")
        ms.next_candidate_index = first + int(value["selected"]) + 1
        state["observation_waypoint_selected"] = list(state["observation_candidates"][-1]["pose"])
        state["planning_status"] = value["result"].status
        self.paths["observe"] = value["result"]
        self.trackers["observe"] = self.observe_tracker(value["result"])
        ms.phase_started = t
        self.apply_tracker_profile()
        self.realign_install("observe_candidate")
        self.record_tracker_configs()

    def observe_tracker(self, plan):
        """The observation leg's follower, as the setup makes it (shared by the next candidate and a live
        mission's adoption, persistent console plan D2)."""
        speeds, settings, CUSP_HEADING_HOLD_RAD = self.options.speeds, self.settings, self.options.cusp_heading_hold_rad
        return RearAxlePathTracker(
            plan.poses,
            plan.directions,
            plan.curvatures_inv_m,
            TrackerConfig(
                cruise_speed_mps=speeds["observe"],
                max_curvature_inv_m=settings[
                    "tracker_curvature_inv_m"
                ],
                max_acceleration_mps2=settings[
                    "drive_acceleration_mps2"
                ],
                lookahead_m=0.28,
                position_tolerance_m=0.03,
                # Judged like a cusp in heading (P3, above).
                yaw_tolerance_rad=0.05,
                # Gear-change cusps are not goals (2026-09-26): the next leg
                # starts from the measured pose. Final goals keep the rules above.
                cusp_position_tolerance_m=0.03,
                cusp_yaw_tolerance_rad=0.05,
                # Brake and judge the cusp at 8 mm, still accepting 30 mm / 50 mrad
                # (docs/plans/2026-10-02-planner-tracker-robustness.md, P2).
                cusp_brake_window_m=0.008,
                # As the first observe tracker (fix A; Codex fix A implementation
                # review 1 P2: the candidate path dropped it).
                cusp_heading_pending_rad=CUSP_HEADING_HOLD_RAD,
                # Optional path speed caps; absent from the settings = off.
                max_lateral_acceleration_mps2=settings.get(
                    "max_lateral_acceleration_mps2"
                ),
                max_reverse_speed_mps=settings.get(
                    "max_reverse_speed_mps"
                ),
                overshoot_tolerance_m=0.03,
                stop_speed_mps=0.012,
                max_cross_track_error_m=0.35,
            ),
        )

    def observe_succeeded(self, t: float, rear, base, yaw: float, attempt: dict, attempt_number: int, observation,
                          scene_input, capture_diagnostics, step: int) -> SimpleNamespace:
        """A valid observation: the repeat diagnostic's early end, the near-field injection (S4c-1), the pallet
        site from the observation and the capture base (the runner's mixed sample, passed as it stands), the
        near stand and near-capture records, the evaluation records (the runner's, at the same point), the
        planning target, the known pallet, the mission plan and its followers, and the pending near capture
        of the first far observation under SLAM. Returns ``stop`` (the repeat diagnostic ends the loop),
        ``observation`` (biased under a mismatch injection) and ``near_leg``."""
        state, obstacle, pocket, hooks, options, near = (self.state, self.obstacle, self.pocket, self.hooks,
                                                         self.options, self.near)
        geometry, transition = self.geometry, self.transition
        planner_config, travel_config, scenario, pickup_bounds = (options.planner_config, options.travel_config,
                                                                  options.scenario, options.pickup_bounds)
        return_to_pose = options.return_to_pose
        adapter, near_tracking, Pose2D = options.adapter, options.near_tracking, PlanningPose
        wall, known_pallet = hooks.wall, self.known_pallet
        grid_world, grid_kwargs, plan_transport = hooks.grid_world, hooks.grid_kwargs, hooks.plan_transport
        if options.repeat_captures and options.repeat_at_attempt is not None:
            # G2r took another path to a valid detection
            # before the requested attempt: no batch, no plan.
            state["repeat_capture"] = {
                "status": "repeat_target_not_reached",
                "attempts_made": attempt_number,
                "reason": "valid_detection_before_target",
            }
            transition("repeat_target_not_reached", t)
            return SimpleNamespace(stop=True, observation=observation, near_leg=None)
        if options.extra_views:
            attempt["acceptance_simulation_time_s"] = (
                hooks.now_s()
            )
        inherit_ = attempt.get("near_inheritance")
        if inherit_ is not None:
            # A2b plan 2.5 (Codex r2 P1-2): judged before the near pose replaces the target, so a refused inheritance
            # installs no new planning pickup or approach path
            entry_ = {"near_attempt": int(attempt_number), "why": inherit_["why"], "adopted_row": inherit_["adopted_row"],
                      "components": inherit_["components"], "within": inherit_["within"], "applied": inherit_["kept"]}
            state["support_evidence"]["near"].append(entry_)
            if not inherit_["kept"]:
                self._raised_stop(entry_)
        state["perception"] = attempt.copy()
        # Plan D8 S4c-1: a capture before the first tracker is biased once --
        # correction: its target only; mismatch: its observation (so its target
        # and the tracker's start observation too).
        inject_ = (near is not None and options.near_inject is not None
                   and not near.get("injection_closed"))
        raw_observation = observation
        if inject_ and options.near_inject == "mismatch":
            observation = near_tracking.biased_observation(
                observation, geometry.pallet_depth_m,
                options.near_inject_lateral_m, options.near_inject_yaw_rad)
        base_xy = adapter.estimate_pallet_center_m(
            observation, geometry.pallet_depth_m
        )
        target_pickup = adapter.estimate_world_pallet_site(
            base_xy,
            observation.insertion_yaw_rad,
            (base[0], base[1]),
            yaw,
        )
        if inject_:
            raw_target = adapter.estimate_world_pallet_site(
                adapter.estimate_pallet_center_m(raw_observation, geometry.pallet_depth_m),
                raw_observation.insertion_yaw_rad, (base[0], base[1]), yaw)
            if options.near_inject == "correction":
                target_pickup = near_tracking.biased_site(
                    target_pickup, options.near_inject_lateral_m, options.near_inject_yaw_rad)
            state["near_tracking"]["injection"]["captures"].append({
                "attempt": attempt_number,
                "phase": "near" if state.get("near_capture", {}).get("status") == "pending" else "far",
                "time_s": t,
                "capture_base": [float(base[0]), float(base[1]), float(yaw)],
                "raw_target": [raw_target.x_m, raw_target.y_m, raw_target.yaw_rad],
                "target": [target_pickup.x_m, target_pickup.y_m, target_pickup.yaw_rad],
                "raw_observation": asdict(raw_observation),
                "observation": asdict(observation),
            })
        stand_key_ = next(
            (k_ for k_ in ("retry", "realign")
             if near is not None
             and (state["near_tracking"].get(k_) or {}).get("capture_attempt") == attempt_number),
            None)
        retry_capture_ = stand_key_ is not None
        if self.adoption_check_on():
            # Plan 2026-10-28-adoption-zone-check: before anything uses the estimate (records, the side legs, the
            # known pallet, the plan) -- the effective target the plan would take, the raw estimate recorded.
            stage_ = (stand_key_ if retry_capture_
                      else "near" if state.get("near_capture", {}).get("status") == "pending" else "far")
            self.adoption_check_estimate(stage_, target_pickup)
        if retry_capture_:
            # Plan D8 S4c-2 / S4c-3: the re-observation as placed and its target.
            state["near_tracking"][stand_key_].update(
                capture_base=[float(base[0]), float(base[1]), float(yaw)],
                observation=asdict(observation),
                target=[target_pickup.x_m, target_pickup.y_m, target_pickup.yaw_rad])
        if near is not None and state.get("near_capture", {}).get("status") == "pending":
            # Plan D8 S4a ①: the near capture's observation, the control
            # base it was placed with (this map estimate) and its time.
            near["start"] = {
                "observation": observation,
                "pose": (float(base[0]), float(base[1]), float(yaw)),
                "aligned_s": float(attempt["t_before_capture_s"]),
                # The capture's own acquisition stamp: tau's reference
                # before the first frame (Codex S4a-1 review P3).
                "capture_stamp_s": scene_input.stamp_ns * 1e-9 - options.initial_time,
                "attempt": attempt_number,
            }
        start_rear_pose = Pose2D(rear[0], rear[1], rear[2])
        if self.bottom_deck_returning():
            # The re-observation after the side legs (plan 2026-10-19, cycle fix): the same pallet as the one judged
            # -- checked before its estimate becomes the planned pickup, the known pallet or a mission plan. The
            # record is not rebound to it (Codex: a shape and 0.15 m do not prove the same pallet by themselves).
            out_ = self._bottom_deck_reobserved(t, rear, attempt, target_pickup)
            if out_ is not None:
                return SimpleNamespace(stop=True, observation=observation, near_leg=None)
        elif self.bottom_deck_on() and state.get("near_capture", {}).get("status") == "pending":
            # Plan 2026-10-21 task C (Codex plan round 1 P1): the near estimate against the record before it becomes
            # the planned pickup, the known pallet or a plan -- the insert gate alone came after the approach.
            out_ = self._bottom_deck_near_check(t, rear, target_pickup)
            if out_ is not None:
                return SimpleNamespace(stop=True, observation=observation, near_leg=None)
        hooks.set_inset_estimate(observation, (float(base[0]), float(base[1]), yaw), target_pickup, scene_input, attempt_number)
        state["perception"]["perception_pickup_estimate_m"] = {
            "x_m": target_pickup.x_m,
            "y_m": target_pickup.y_m,
            "yaw_rad": target_pickup.yaw_rad,
        }
        # Evaluation (truth): the runner's, at this same point (Codex 4b design: a plain call, explicit inputs).
        hooks.record_capture_evaluation(target_pickup, attempt, attempt_number, capture_diagnostics, step, t)
        planning_pickup, state["planning_target_source"] = hooks.planning_target(target_pickup)
        pocket["planning_pickup"] = planning_pickup
        if inject_:
            state["near_tracking"]["injection"]["captures"][-1]["planned_target"] = [
                planning_pickup.x_m, planning_pickup.y_m, planning_pickup.yaw_rad]
        if retry_capture_:
            state["near_tracking"][stand_key_]["planned_target"] = [
                planning_pickup.x_m, planning_pickup.y_m, planning_pickup.yaw_rad]
        if obstacle is not None and obstacle["layer"].known_enabled:
            # Each detection is a new relative fix: the age restarts
            # even for the same value (Codex stage-1 P2-8).
            known_pallet((planning_pickup.x_m, planning_pickup.y_m, planning_pickup.yaw_rad),
                         obstacle["layer"].known_config.get("r_fix_pickup_m", 0.05),
                         f"recognised:attempt{len(state.get('observation_attempts', []))}")
        if self.bottom_deck_on() and "bottom_deck" not in state:
            # Plan 2026-10-19 task 4: the side legs before the mission plan and any near capture.
            return self._bottom_deck_begin(t, rear, base, yaw, attempt, attempt_number, observation, planning_pickup)
        planning_start = wall()
        planning_trace = []
        if self.jobs is not None:
            # Real-time plan D8b: the mission plan is the worker's; the truck stands at the observation pose until
            # it is taken, and the rest of this observation (its followers, the near leg or the near capture's
            # straight) is finished then, with this capture's acquisition kept apart (_observe_finish).
            kwargs_ = dict(geometry=geometry, target_pickup=planning_pickup, start_rear=start_rear_pose,
                           return_to=return_to_pose, pickup_bounds=pickup_bounds, travel_config=travel_config,
                           trace=planning_trace, **grid_kwargs("mission", planning_pickup),
                           **self._mission_backoff_kwargs(), **self.loaded_mission_kwargs(), **self._exit_prefix_kwargs())
            self._request("observe", "plan_transport", {"args": (grid_world(scenario), planner_config),
                                                        "kwargs": kwargs_},
                          t, rear, self._applied_now(),
                          ctx={"base": tuple(float(v) for v in base), "yaw": float(yaw), "observation": observation,
                               "attempt_number": attempt_number, "planning_start": planning_start,
                               # the world time after the capture: what the tick would have stamped its depth with
                               "acquired_s": float(hooks.now_s()) if self.capture_acquired_s is None
                               else self.capture_acquired_s})
            self.capture_acquired_s = None
            return SimpleNamespace(stop=False, observation=observation, near_leg=None, pending=True)
        plans = plan_transport(
            grid_world(scenario),
            planner_config,
            geometry=geometry,
            target_pickup=planning_pickup,
            start_rear=start_rear_pose,
            return_to=return_to_pose,
            pickup_bounds=pickup_bounds,
            travel_config=travel_config,
            trace=planning_trace,
            **grid_kwargs("mission", planning_pickup),
            **self._mission_backoff_kwargs(),
            **self.loaded_mission_kwargs(),
        )
        near_leg = self._observe_install(plans, planning_trace, planning_start, attempt_number)
        return SimpleNamespace(stop=False, observation=observation, near_leg=near_leg)

    def tracker_config(self, name: str) -> TrackerConfig:
        """The follower configuration of a mission leg (observe excluded: it keeps its own), as the mission plan's
        adoption builds it (persistent console plan D5 6c: the loaded start builds its legs the same way)."""
        settings, speeds = self.settings, self.options.speeds
        CUSP_HEADING_HOLD_RAD, CUSP_HEADING_HOLD_PHASES = (self.options.cusp_heading_hold_rad,
                                                           self.options.cusp_heading_hold_phases)
        # transport plan PR-b 4: the tracker's pending angle may have its own phases and angle (the real truck holds a
        # transport or return cusp miss for its stop replan while the hold phases -- follow()'s watch, the synchronous
        # candidates -- stay empty); absent, the hold settings (Isaac unchanged)
        pending_phases_ = getattr(self.options, "cusp_heading_pending_phases", None)
        if pending_phases_ is not None and self.real_transport_core():
            CUSP_HEADING_HOLD_RAD, CUSP_HEADING_HOLD_PHASES = (float(self.options.cusp_heading_pending_rad),
                                                               tuple(pending_phases_))
        return TrackerConfig(
            cruise_speed_mps=speeds[name],
            max_curvature_inv_m=settings[
                "tracker_curvature_inv_m"
            ],
            max_acceleration_mps2=settings[
                "drive_acceleration_mps2"
            ],
            lookahead_m=INSERT_LOOKAHEAD_M if name == "insert" and self.docking_follows_slam() else 0.28,
            # Same rule as the trackers built
            # without perception (observe is
            # excluded below and keeps its own
            # tracker; the return is 0.03 rad).
            position_tolerance_m=(
                0.03 if name == "observe" else 0.008
            ),
            yaw_tolerance_rad=(
                0.05
                if name == "observe"
                else 0.03
                if name == "return_home"
                else 0.02
            ),
            # Gear-change cusps are not goals (2026-09-26): the next leg
            # starts from the measured pose. Final goals keep the rules above.
            cusp_position_tolerance_m=0.03,
            cusp_yaw_tolerance_rad=0.05,
            # Brake and judge the cusp at 8 mm, still accepting 30 mm / 50 mrad
            # (docs/plans/2026-10-02-planner-tracker-robustness.md, P2).
            cusp_brake_window_m=0.008,
            # The return holds a cusp heading miss of 0.05-0.08 rad for
            # judgement (EPAL 6 fork spacing plan, A'); on the real truck a
            # real_cusp_release_phases leg holds one up to real_cusp_release_rad
            # for the loop's release (real cusp continue; None: off).
            cusp_heading_pending_rad=CUSP_HEADING_HOLD_RAD
            if name in CUSP_HEADING_HOLD_PHASES
            else getattr(self.options, "real_cusp_release_rad", None)
            if name in (getattr(self.options, "real_cusp_release_phases", ()) or ())
            else None,
            # Optional path speed caps; absent from the settings = off.
            max_lateral_acceleration_mps2=settings.get(
                "max_lateral_acceleration_mps2"
            ),
            max_reverse_speed_mps=settings.get(
                "max_reverse_speed_mps"
            ),
            # A stop just past the goal is fine except deeper into
            # the pallet: insertion keeps the round 8 mm.
            overshoot_tolerance_m=None
            if name == "insert"
            else 0.03,
            stop_speed_mps=0.012,
            max_cross_track_error_m=0.35,
        )

    def _install_mission_plan(self, plans, planning_trace: list, planning_start: float, stages=None) -> None:
        """A mission plan's records, its followers and the paths shown and saved -- shared by the observation's
        install and the known-pallet start (design 2026-11-19-known-pallet-start 1; moved as it was)."""
        state, hooks, options = self.state, self.hooks, self.options
        paths, trackers = self.paths, self.trackers
        mission_stages = options.mission_stages if stages is None else tuple(stages)  # 10b-2: B ("approach",)
        require, wall, path_record, record_json = hooks.require, hooks.wall, hooks.path_record, hooks.record_json
        apply_tracker_profile, record_tracker_configs = self.apply_tracker_profile, self.record_tracker_configs
        state.setdefault("planning_traces", []).append(
            planning_trace
        )
        note_trace_backoffs(state, "mission_plan", planning_trace, plans.success)
        state["planning_wall_s"] += (
            wall() - planning_start
        )
        state["planning_status"] = plans.status
        # MissionPlan.status already contains the failing phase.
        require(plans.success, plans.status)
        paths.update(
            {name: getattr(plans, name) for name in mission_stages}
        )
        trackers.update(
            {name: RearAxlePathTracker(path.poses, path.directions, path.curvatures_inv_m, self.tracker_config(name))
             for name, path in paths.items() if name != "observe"}
        )
        apply_tracker_profile()
        record_tracker_configs()
        state["paths"] = {
            name: path_record(path) for name, path in paths.items()
        }
        hooks.write_paths()
        hooks.show_path(paths["approach"], "Approach", (0.05, 0.45, 1.0))
        if "transport" in paths and paths["transport"].status != "not_searched":  # 10b-2: an approach-only mission has none
            hooks.show_path(paths["transport"], "Transport", (1.0, 0.65, 0.04))
        if not self._real_vehicle():  # sim-to-real 4d-2a: a simulation export, none on the real truck
            hooks.export_scene()
        hooks.echo("PLANNED " + record_json(
                {
                    k: {
                        "length_m": v.length_m,
                        "expansions": v.expanded_nodes,
                    }
                    for k, v in paths.items()
                }
            ))

    def _observe_install(self, plans, planning_trace: list, planning_start: float, attempt_number: int):
        """After the mission plan of a valid observation: its records, the followers, the paths shown and saved,
        and (the first far observation under SLAM) the near leg to the near capture point."""
        state, slam, hooks, geometry = self.state, self.slam, self.hooks, self.geometry
        require, final_straight_prefix, paths = hooks.require, hooks.final_straight_prefix, self.paths
        self._install_mission_plan(plans, planning_trace, planning_start)
        near_leg = None
        if slam is not None and "near_capture" not in state:
            # Plan v3.6: see the pallet again where the final
            # straight begins, so only that straight (and the
            # insert/extract) runs on held odometry. Curved
            # approaches drifted 0.02-0.03 rad held (S2 v3.5).
            near_leg = final_straight_prefix(
                paths["approach"], geometry.alignment_straight_m
            )
            # Every approach ends in the 0.8 m alignment straight;
            # not finding it is a failure, not a skip (Codex v3.6 P1).
            require(near_leg is not None, "near_capture_no_final_straight")
            state["near_capture"] = {
                "status": "pending",
                "far_attempt": attempt_number,
                "far_estimate_m": state["perception"][
                    "perception_pickup_estimate_m"
                ],
                "far_error": state["perception"]["perception_error"],
            }
        return near_leg

    def _observe_finish(self, p, value, t: float, rear) -> None:
        """The mission plan taken: install it, then the near leg or the near capture's straight -- the
        observation placed by its capture (base, yaw, the acquisition time and pose for the first depth frame),
        the straight drawn and judged from where the truck stands now (Codex real-time D8 round 3 P1)."""
        ctx = p.ctx
        near_leg = self._observe_install(value["result"], value["trace"], ctx["planning_start"], ctx["attempt_number"])
        built_before = (self.state.get("pocket_check") or {}).get("built_s")
        self.near_leg_or_recapture(t, rear, np.asarray(ctx["base"], dtype=float), ctx["yaw"], ctx["observation"],
                                   ctx["attempt_number"], near_leg, acquired=(ctx["acquired_s"], p.rear))
        built_now = (self.state.get("pocket_check") or {}).get("built_s")
        if built_now is not None and built_now != built_before:
            self.fresh_depth_wait = (float(t), float(ctx["acquired_s"]))  # a fresh pocket frame must follow (D8b)
        self._refresh_for_new_leg(t, rear)  # the new leg's path check before the first move

    # --- plan 2026-10-19 task 4: the bottom-deck side legs (design rounds 1-5, Codex converged) ---
    def bottom_deck_mode(self) -> str:
        """off | on (bottom boards required) | structure (the block rows on both faces, plan 2026-10-27 2.1 g)."""
        return getattr(self.options, "bottom_deck_check", "off")

    def bottom_deck_on(self) -> bool:
        """The side legs run (either mode)."""
        return self.bottom_deck_mode() != "off"

    def bottom_deck_leg_active(self) -> bool:
        """A bottom-deck leg (a stand, a retake's retreat, or the return to the far observation point) is the observe
        leg now: its replans, recoveries and checks use the side stage's bounds."""
        deck_ = self.state.get("bottom_deck")
        return bool(deck_ and deck_.get("leg") is not None and self.ms.phase == "observe")

    def bottom_deck_side_leg(self) -> bool:
        """A stand or a retreat: its arrival is the side capture's and the far recognition takes no driving frames
        on it. The return leg is a far observation leg (Codex return design round 1 P2 3)."""
        return self.bottom_deck_leg_active() and self.state["bottom_deck"]["leg"]["kind"] in ("stand", "retreat")

    def bottom_deck_returning(self) -> bool:
        deck_ = self.state.get("bottom_deck")
        return bool(deck_ and deck_.get("status") == "returning")

    def _bottom_deck_target(self, attempt: dict, pickup):
        """The judged target from the far observation: the pickup estimate's centre and insertion yaw, and -- when
        the far recognition read it -- the used candidate's hypothesis, axis, support and id (Codex design round
        1 P2). The detector path has none of them: the run's shape, the x axis and the floor. Returns the target
        dict or a refusal reason."""
        shape_run = self.pallet_geometry.geometry_version
        far_ = attempt.get("recognition")
        if far_ is not None:
            used_ = far_.get("used") or {}
            if any(used_.get(k) is None for k in ("candidate_id", "hypothesis", "axis", "support_z_m")):
                return "far_record_incomplete"
            shape, axis = str(used_["hypothesis"]).split(":")[0], used_["axis"]
            support, candidate, track = float(used_["support_z_m"]), used_["candidate_id"], far_.get("selected_track")
        else:
            shape, axis, support, candidate, track = shape_run, "x", 0.0, None, None
        if shape != shape_run:
            return "shape_mismatch"
        if axis not in bottom_deck_legs.FACES:
            return "far_record_incomplete"
        return {"centre_xy": [float(pickup.x_m), float(pickup.y_m)], "insertion_yaw_rad": float(pickup.yaw_rad),
                "model_yaw_rad": bottom_deck_legs.model_yaw(float(pickup.yaw_rad), axis), "shape": shape,
                "axis": axis, "support_z_m": support, "candidate_id": candidate,
                "track_id": None if track is None else str(track)}

    def _bottom_deck_stand(self, face: int):
        tg_ = self.state["bottom_deck"]["target"]
        return bottom_deck_legs.stand(tg_["centre_xy"], tg_["insertion_yaw_rad"], tg_["axis"], face,
                                      mount_x_m=self.options.camera_mount_x_m,
                                      rear_axle_offset_m=self.options.rear_axle_offset_m)

    def _bottom_deck_plan(self, rear, face: int, goal=None):
        """A side leg to the face's stand (or to ``goal``) from ``rear``: at the planning clearance, then at none
        (as an observe replan). The planner checks the whole footprint against the map and the grid -- a stand
        or a retreat end that collides is refused (invalid_goal), so is a path through an obstacle."""
        options, hooks, geometry = self.options, self.hooks, self.geometry
        grid_world, grid_kwargs, plan_observation_leg = hooks.grid_world, hooks.grid_kwargs, hooks.plan_observation_leg
        planner_config, scenario = options.planner_config, options.scenario
        side_ = getattr(self, "bottom_deck_bounds", None)  # the side stage's bounds (also before a leg is active)
        observe_bounds_ = side_ if side_ is not None else self.observe_bounds()
        target = PlanningPose(*(self._bottom_deck_stand(face).rear if goal is None else goal))
        start = PlanningPose(float(rear[0]), float(rear[1]), float(rear[2]))
        plan_ = plan_observation_leg(grid_world(scenario), target, planner_config, geometry=geometry,
                                     start_rear=start, pickup_bounds=observe_bounds_, extended=False,
                                     **grid_kwargs("observe"))
        if not plan_.success:
            tight = replace(planner_config, clearance_m=0.0)
            plan_ = plan_observation_leg(grid_world(scenario), target, tight, geometry=geometry,
                                         start_rear=start, pickup_bounds=observe_bounds_, extended=False,
                                         **grid_kwargs("observe"))
        return plan_

    def _bottom_deck_install(self, t: float, path, kind: str, face: int, captures: int) -> None:
        """Install a side leg as the observe leg: its own replan budget and no-progress watch (Codex design
        round 2 P2), the path records."""
        ms, state, obstacle, hooks, paths, trackers = (self.ms, self.state, self.obstacle, self.hooks, self.paths,
                                                       self.trackers)
        paths["observe"] = path
        trackers["observe"] = RearAxlePathTracker(path.poses, path.directions, path.curvatures_inv_m,
                                                  trackers["observe"].config)
        state.setdefault("paths", {})["observe"] = hooks.path_record(path)
        hooks.write_paths()
        state["observe_replan_leg"] = {"serial": state["observe_replan_leg"]["serial"] + 1,
                                       "start": len(state["observe_replans"])}
        if obstacle is not None:
            obstacle.setdefault("progress", {}).clear()
        state["observation_waypoint_selected"] = np.asarray(path.poses[-1]).tolist()
        ms.phase_started = t
        state["bottom_deck"]["leg"] = {"kind": kind, "face": None if face is None else int(face),
                                       "captures": int(captures), "time_s": t}

    def _bottom_deck_release_if_held(self, t: float, event: str):
        """Release a SLAM hold before a side plan or a side capture's judgement reads the pose (Codex design
        rounds 1-4): the grid re-projected, the runner's rear set. The targets are not moved: the judged target, the
        pickup estimate and the planned pickup came from the far observation, made after its own release -- map
        targets the held odometry never carried (Codex return design rounds 1-2; release_and_stand's targets were
        made inside the hold and do move). Returns the released rear, or None when nothing was held."""
        slam = self.slam
        if slam is None or slam["tracker"].mode != "holding":
            return None
        released_ = self._release_reproject(t, event, carry=False)
        self.state["bottom_deck"].setdefault("releases", []).append(
            {"time_s": t, "event": event, "frame_change": [float(v) for v in released_["frame_change"]],
             "jump_m": released_["jump_m"], "after_attempts": len(self.state["bottom_deck"]["attempts"]),
             "carried": False})
        rear_ = np.asarray(released_["after"], dtype=float)
        self.hooks.set_rear(rear_)
        return rear_

    def _bottom_deck_refuse(self, t: float, reason: str, rear, stage: str = "side") -> SimpleNamespace:
        """End the mission at the side stage, the return or the re-observation (Codex design round 1: no reason to
        drive to the insert gate)."""
        state = self.state
        deck_ = state["bottom_deck"]
        deck_["status"] = "failed" if deck_.get("status") in ("pending", "returning") else deck_.get("status")
        deck_["leg"] = None
        deck_["refused"] = {"reason": reason, "time_s": t, "stage": stage}
        state["mission_result"] = "bottom_deck_refused"
        self.transition("bottom_deck_refused", t)
        return SimpleNamespace(stop=True, rear=rear, installed=False)

    def _bottom_deck_begin(self, t: float, rear, base, yaw: float, attempt: dict, attempt_number: int, observation,
                           pickup) -> SimpleNamespace:
        """The first valid far observation with the check on: no mission plan yet, the side legs first (all of
        them before any near capture)."""
        state, obstacle = self.state, self.obstacle
        deck_ = state["bottom_deck"] = {"status": "pending", "leg": None, "faces": [], "attempts": [], "record": None}
        # The first valid far observation's stand: the side legs return to it and observe again from there, so the
        # near leg starts where it always did (the near capture's held yaw drifted after a turn from a side stand).
        waypoint_ = attempt.get("waypoint") or state.get("observation_waypoint_selected")
        self.bottom_deck_far = SimpleNamespace(observation=observation, attempt_number=attempt_number,
                                               base=np.asarray(base, dtype=float), yaw=float(yaw),
                                               waypoint=None if waypoint_ is None else
                                               tuple(float(v) for v in waypoint_))
        target_ = self._bottom_deck_target(attempt, pickup)
        if isinstance(target_, str):
            deck_["target"] = None
            out_ = self._bottom_deck_refuse(t, "bottom_deck_target_mismatch" if target_ == "shape_mismatch"
                                            else "bottom_deck_unobserved", rear)
            deck_["refused"]["detail"] = target_
            return SimpleNamespace(stop=True, observation=observation, near_leg=None, handled=True)
        deck_["target"] = target_
        if obstacle is not None:
            # What grid_kwargs("mission") would have set (Codex design round 1 P2): the side plans see the
            # recognised pallet, not the pickup zone, and a failure is not handed to the far candidates.
            obstacle["pickup_estimate"] = pickup
        order_ = bottom_deck_legs.ordered_faces(target_["axis"], target_["centre_xy"], target_["insertion_yaw_rad"],
                                                rear_xy=(float(rear[0]), float(rear[1])),
                                                mount_x_m=self.options.camera_mount_x_m,
                                                rear_axle_offset_m=self.options.rear_axle_offset_m)
        stands_ = {f: self._bottom_deck_stand(f) for f in order_}
        far_wp_ = self.bottom_deck_far.waypoint
        if far_wp_ is None:
            out_ = self._bottom_deck_refuse(t, "bottom_deck_unobserved", rear)
            deck_["refused"]["detail"] = "no_far_waypoint"
            return SimpleNamespace(stop=True, observation=observation, near_leg=None, handled=True)
        # The side stage's own bounds (Codex A'): the pickup zone confines the pickup legs for the search's sake, not
        # as a wall, and a side stand of a pallet near its edge lies outside it. Every side plan, retreat, recovery,
        # the return and the cusp check use these. The mission is planned after the return, from the far
        # observation point in the zone, so no stand need lie in it (Codex return design round 2 P2 2).
        zone_, fp_ = self.observe_bounds(), self.geometry.unloaded_footprint  # the batch zone; live: the hall
        margin_ = min(float(self.options.planner_config.clearance_m), float(self.geometry.approach_gap_m) / 2)
        # Where the mission after the re-observation starts from: its near_bounds, the pickup bounds or else the
        # scenario's (Codex retry review round 6 P2), with the approach's own clearance.
        mission_zone_ = self.options.pickup_bounds
        self.bottom_deck_zone = (self.options.scenario.bounds if mission_zone_ is None else mission_zone_, fp_, margin_)
        self.bottom_deck_bounds = zone_ if zone_ is None else bottom_deck_legs.side_bounds(
            zone_, self.options.scenario.bounds,
            [stands_[f].rear for f in order_] + [bottom_deck_legs.retreat_pose(stands_[f].rear) for f in order_]
            + [far_wp_], fp_, margin_)
        deck_["order"] = list(order_)
        deck_["stands"] = {str(f): {"rear": list(stands_[f].rear), "camera_xy": list(stands_[f].camera_xy)}
                           for f in order_}
        deck_["return_waypoint"] = list(far_wp_)
        deck_["bounds"] = None if self.bottom_deck_bounds is None else asdict(self.bottom_deck_bounds)
        # The legs in their order reachable before the first side leg starts (task 4: else no side leg at all):
        # from here to the first stand, from the first stand to the second, and from it back to the far stand.
        plans_ = {order_[0]: self._bottom_deck_plan(rear, order_[0]),
                  order_[1]: self._bottom_deck_plan(stands_[order_[0]].rear, order_[1]),
                  "return": self._bottom_deck_plan(stands_[order_[1]].rear, None, goal=far_wp_)}
        deck_["reachable"] = {str(f): p.status for f, p in plans_.items()}
        if not all(p.success for p in plans_.values()):
            out_ = self._bottom_deck_refuse(t, "bottom_deck_unobserved", rear)
            deck_["refused"]["detail"] = "stand_unreachable"
            return SimpleNamespace(stop=True, observation=observation, near_leg=None, handled=True)
        self._bottom_deck_install(t, plans_[order_[0]], "stand", order_[0], 0)
        self.hooks.set_inset_status("옆면 증거 위치로 이동")
        return SimpleNamespace(stop=False, observation=observation, near_leg=None, handled=True)

    def _bottom_deck_scene_target(self, rear_est):
        """The judged target in the capture's base frame, by the control estimate (never the truth)."""
        tg_ = self.state["bottom_deck"]["target"]
        off_ = abs(self.options.rear_axle_offset_m)
        base_ = (float(rear_est[0]) + off_ * math.cos(float(rear_est[2])),
                 float(rear_est[1]) + off_ * math.sin(float(rear_est[2])), float(rear_est[2]))
        cx_, cy_, my_ = compose(invert(base_), (tg_["centre_xy"][0], tg_["centre_xy"][1], tg_["model_yaw_rad"]))
        return BottomDeckTarget((float(cx_), float(cy_)), float(my_), self.options.bottom_deck_spec,
                                float(tg_["support_z_m"])), base_

    def bottom_deck_capture(self, t: float, rear, step: int) -> SimpleNamespace:
        """The side leg's arrival. A retreat's end: release, then the leg back to the same stand (a retake
        arrives afresh). A stand: one standing frame judged on its face, saved; a decision or the third capture
        ends the face, anything else retreats for a retake. Returns ``stop``, ``rear``."""
        state, hooks, options = self.state, self.hooks, self.options
        deck_ = state["bottom_deck"]
        leg_ = deck_["leg"]
        face = leg_["face"]
        if leg_["kind"] == "retreat":
            rear_ = self._bottom_deck_release_if_held(t, "bottom_deck_retreat_end")
            rear = rear if rear_ is None else rear_
            plan_ = self._bottom_deck_plan(rear, face)
            if not plan_.success:
                return self._bottom_deck_face_end(t, rear, "unobserved", f"no_path:{plan_.status}")
            self._bottom_deck_install(t, plan_, "stand", face, leg_["captures"])
            return SimpleNamespace(stop=False, rear=rear, installed=True)
        number_ = len(deck_["attempts"]) + 1
        rec_ = {"face": face, "capture": leg_["captures"] + 1, "time_s": t, "step": step,
                "rear_arrival": [float(v) for v in rear]}
        try:
            scene_, _, capture_attempts_ = hooks.perception_capture().capture(
                max_attempts=options.perception_max_attempts)
        except options.adapter.CaptureFailure as exc:
            rec_.update(verdict="unobserved", reason=f"capture_failed:{exc.reason}")
            scene_ = None
        # Released before the judgement (Codex return design round 2): the map target goes into the capture's base
        # frame by the released map pose, not by the held odometry.
        rear_ = self._bottom_deck_release_if_held(t, "release_at_bottom_deck_capture")
        rear = rear if rear_ is None else rear_
        if scene_ is not None:
            rear_est_ = hooks.slam_rear(hooks.now_s()) if self.slam is not None else rear
            target_b_, base_est_ = self._bottom_deck_scene_target(rear_est_)
            axis_ = deck_["target"]["axis"]
            arrived_ = bottom_deck_evidence.arrival_ok(scene_, target_b_, face=face, axis=axis_)
            cam_ = bottom_deck_evidence.camera_xyz(scene_)[:2]
            rec_.update(capture_attempts=capture_attempts_, base_estimate=list(base_est_),
                        rear_estimate=[float(v) for v in rear_est_],
                        theta_e_deg=bottom_deck_evidence.stand_angle_deg(cam_, target_b_, face),
                        range_m=float(np.linalg.norm(cam_ - np.asarray(target_b_.centre_xy))),
                        truth_rear=self._pose_list(hooks.truth_rear()))
            if not arrived_:
                rec_.update(verdict="unobserved", reason="arrival")
            else:
                ev_ = bottom_deck_evidence.evaluate_side(scene_, target_b_, face=face,
                                                         params=options.bottom_deck_params)
                rec_.update(verdict=ev_.verdict, reason=ev_.reason, gaps=[g.state for g in ev_.gaps])
            rec_["npz"] = f"bottom_deck/side_{number_:02d}.npz"
            hooks.save_npz(rec_["npz"], depth_m=np.asarray(scene_.depth_m, dtype=float),
                           intrinsics=np.asarray([scene_.intrinsics.width, scene_.intrinsics.height,
                                                  scene_.intrinsics.fx, scene_.intrinsics.fy,
                                                  scene_.intrinsics.cx, scene_.intrinsics.cy], dtype=float),
                           intrinsics_frame=scene_.intrinsics.frame_id,
                           mount_translation=np.asarray(scene_.base_from_optical.translation_m, dtype=float),
                           mount_rotation=np.asarray(scene_.base_from_optical.rotation, dtype=float),
                           target_base=np.asarray([*target_b_.centre_xy, target_b_.model_yaw_rad,
                                                   target_b_.support_z_m]),
                           target_map=np.asarray([*deck_["target"]["centre_xy"], deck_["target"]["model_yaw_rad"]]),
                           rear_estimate=np.asarray(rec_["rear_estimate"], dtype=float),
                           truth_rear=self._npz_value(rec_["truth_rear"]),
                           **self._npz_flag("truth_rear", rec_["truth_rear"]),
                           face=face, axis=axis_, shape=deck_["target"]["shape"],
                           params=json.dumps(asdict(options.bottom_deck_params)), verdict=rec_["verdict"],
                           reason=rec_["reason"], stamp_ns=int(scene_.stamp_ns))
        deck_["attempts"].append(rec_)
        leg_["captures"] += 1
        if rec_["verdict"] in ("present", "absent") or leg_["captures"] >= bottom_deck_legs.CAPTURES:
            return self._bottom_deck_face_end(t, rear, rec_["verdict"], rec_["reason"])
        # A retake arrives afresh: back off to a point behind the stand, planned (Codex implementation round 1 P1:
        # the planner checks the footprint along it), then the leg back to the stand. No detour: a retreat the
        # planner can only make long ends the face.
        back_ = bottom_deck_legs.retreat_pose(self._bottom_deck_stand(face).rear)
        plan_ = self._bottom_deck_plan(rear, face, goal=back_)
        if not plan_.success or plan_.length_m > bottom_deck_legs.RETREAT_MAX_M:
            return self._bottom_deck_face_end(t, rear, "unobserved",
                                              "retreat_detour" if plan_.success else f"retreat_blocked:{plan_.status}")
        self._bottom_deck_install(t, plan_, "retreat", face, leg_["captures"])
        return SimpleNamespace(stop=False, rear=rear, installed=True)

    def _bottom_deck_face_end(self, t: float, rear, verdict: str, reason: str) -> SimpleNamespace:
        """One face concluded: the next face's leg, or the two-face policy -- present plans the mission from here
        (the near capture is set up only now), anything else ends the mission (Codex design round 5)."""
        deck_ = self.state["bottom_deck"]
        leg_ = deck_["leg"]
        deck_["faces"].append({"face": leg_["face"], "verdict": verdict, "reason": reason,
                               "captures": leg_["captures"]})
        deck_["leg"] = None
        rest_ = [f for f in deck_["order"] if f not in [x["face"] for x in deck_["faces"]]]
        # on ends at the first absent face (no bottom deck); structure must see both faces (plan 2026-10-27 2.1 g)
        if (verdict != "absent" or self.bottom_deck_mode() == "structure") and rest_:
            rear_ = self._bottom_deck_release_if_held(t, "bottom_deck_next_face")
            rear = rear if rear_ is None else rear_
            plan_ = self._bottom_deck_plan(rear, rest_[0])
            if plan_.success:
                self._bottom_deck_install(t, plan_, "stand", rest_[0], 0)
                return SimpleNamespace(stop=False, rear=rear, installed=True)
            deck_["faces"].append({"face": rest_[0], "verdict": "unobserved", "reason": f"no_path:{plan_.status}",
                                   "captures": 0})
        return self._bottom_deck_conclude(t, rear)

    def _bottom_deck_conclude(self, t: float, rear) -> SimpleNamespace:
        state, pocket, hooks, options = self.state, self.pocket, self.hooks, self.options
        deck_ = state["bottom_deck"]
        # Released before the record is made: the record's centre is the one the planned pickup is carried to
        # (a release after it would move the pickup away from the record -- found with Codex round 2).
        rear_ = self._bottom_deck_release_if_held(t, "bottom_deck_done")
        rear = rear if rear_ is None else rear_
        mode_ = self.bottom_deck_mode()
        verdict = bottom_deck_permit.two_face_verdict(deck_["faces"], mode_)
        tg_ = deck_["target"]
        applied_ = None if self.slam is None else self.slam["tracker"].applied
        deck_["record"] = bottom_deck_permit.BottomDeckRecord(
            verdict=verdict, faces=tuple(deck_["faces"]), centre_xy=tuple(tg_["centre_xy"]),
            model_yaw_rad=tg_["model_yaw_rad"], shape=tg_["shape"], axis=tg_["axis"],
            support_z_m=tg_["support_z_m"], candidate_id=tg_["candidate_id"], track_id=tg_["track_id"],
            captured_s=tuple(a["time_s"] for a in deck_["attempts"]),
            correction_s=None if applied_ is None else float(applied_[1]),
            params_sha256=bottom_deck_permit.params_digest(options.bottom_deck_params)).to_record()
        deck_["status"] = "judged"
        if verdict != "present" and not (mode_ == "structure" and verdict == "absent"):
            return self._bottom_deck_refuse(t, "no_bottom_deck" if verdict == "absent" else "bottom_deck_unobserved",
                                            rear)
        # Two faces present: back to the far observation point, observe again there and go on as without the side
        # legs (the near leg then starts where it always did). The record stays the map target judged.
        self.bottom_deck_return_goal = self.bottom_deck_far.waypoint  # a look-again retry moves it on
        plan_ = self._bottom_deck_plan(rear, None, goal=self.bottom_deck_return_goal)
        if not plan_.success:
            out_ = self._bottom_deck_refuse(t, "bottom_deck_return_failed", rear, stage="return")
            deck_["refused"]["detail"] = plan_.status
            return out_
        deck_["status"] = "returning"
        zone_hook_ = getattr(self.hooks, "far_recognition_zone", None)
        if zone_hook_ is not None:
            # The re-observation looks for the pallet judged, not for any pallet in the pickup zone: another object
            # metres away must not leave it undecided (Isaac dc44a32: a 0.07-score proposal 2.6 m off read as an
            # uncertain candidate in the zone's 1 m radius). The gate's 0.15 m still binds what is adopted.
            zone_hook_(tuple(deck_["record"]["centre_xy"]), bottom_deck_legs.REOBSERVE_RADIUS_M)
            deck_["reobservation_zone"] = {"centre_xy": list(deck_["record"]["centre_xy"]),
                                           "radius_m": bottom_deck_legs.REOBSERVE_RADIUS_M}
        self._bottom_deck_install(t, plan_, "return", None, 0)
        self.hooks.set_inset_status("원거리 관측 위치로 복귀")
        return SimpleNamespace(stop=False, rear=rear, installed=True)

    def _bottom_deck_reobserve_failed(self, t: float, rear, attempt: dict, attempt_number: int, observation) -> bool:
        """A re-observation that did not see the pallet judged. A decision that asks to look again (an uncertain or an
        unresolved object in reach of the record's zone -- Isaac ecf4be5 s1) takes the next fixed observation point,
        as the far observation's own failure does (observe_failed's ladder), as a return leg: planned in the side
        stage's bounds, its recoveries aimed at that point, the record and the zone kept. Any other failure, the
        bound or no plannable point refuses. True ends the mission loop (Codex retry design round 1)."""
        deck_ = self.state["bottom_deck"]
        far_ = attempt.get("recognition") or {}
        reason_ = getattr(observation, "reason", None)
        tries_ = deck_.setdefault("reobservation_attempts", [])
        retries_ = sum(1 for a in tries_ if a["outcome"] == "retry")
        tries_.append({"time_s": t, "attempt": attempt_number, "far_leg": far_.get("leg"), "status": far_.get("status"),
                       "reason": far_.get("reason", reason_), "outcome": "refused"})

        def refuse(detail):
            self._bottom_deck_refuse(t, "bottom_deck_reobservation_failed", rear, stage="reobserve")
            deck_["refused"]["detail"] = detail
            return True

        if (far_.get("status") != "reobserve" or far_.get("reason") not in bottom_deck_legs.REOBSERVE_RETRY_REASONS
                or self.state.get("near_capture", {}).get("status") == "pending"
                or retries_ >= bottom_deck_legs.REOBSERVE_RETRIES):
            return refuse(reason_)
        waypoints_ = self.options.observation_waypoints
        while self.ms.next_candidate_index < len(waypoints_):
            index_ = self.ms.next_candidate_index
            self.ms.next_candidate_index += 1  # the far observation's ladder: a point tried is not tried again
            goal_ = tuple(float(v) for v in waypoints_[index_])
            zone_, fp_, margin_ = self.bottom_deck_zone
            if not bottom_deck_legs.inside(zone_, goal_, fp_, margin_):
                # Reachable in the side bounds, but the mission planned there after the re-observation starts in the
                # pickup bounds (approach:invalid_start; Codex retry review round 5 P2): not a re-observation point.
                plan_ = SimpleNamespace(success=False, status="outside_mission_zone", search_attempts=())
            else:
                plan_ = self._bottom_deck_plan(rear, None, goal=goal_)
            self.state.setdefault("observation_candidates", []).append(
                {"candidate_index": index_, "pose": list(goal_), "start_rear": np.asarray(rear).tolist(),
                 "success": plan_.success, "status": plan_.status, "bottom_deck_reobservation": True,
                 "search_attempts": [list(entry) for entry in plan_.search_attempts]})
            if plan_.success:
                tries_[-1].update(outcome="retry", candidate_index=index_, goal=list(goal_))
                self.bottom_deck_return_goal = goal_
                self._bottom_deck_install(t, plan_, "return", None, 0)  # a fresh replan budget and progress watch
                self.hooks.set_inset_status("다음 관측 위치에서 재관측")
                return False
        tries_[-1]["outcome"] = "exhausted"
        return refuse("candidates_exhausted")

    def _bottom_deck_reobserved(self, t: float, rear, attempt: dict, target_pickup):
        """The re-observation's estimate against the record: the same shape (the far recognition's hypothesis when it
        read one, else the run's), the centre within 0.15 m and the entry axis within 15 deg -- the insert gate's own
        test. Refused (None otherwise) before the estimate is adopted; the record is never moved."""
        deck_ = self.state["bottom_deck"]
        far_ = attempt.get("recognition")
        used_ = (far_ or {}).get("used") or {}
        shape_ = (str(used_["hypothesis"]).split(":")[0] if used_.get("hypothesis")
                  else self.pallet_geometry.geometry_version)
        refusal_ = bottom_deck_permit.insert_refusal(
            bottom_deck_permit.BottomDeckRecord.from_record(deck_["record"]),
            (float(target_pickup.x_m), float(target_pickup.y_m)), float(target_pickup.yaw_rad), shape_,
            mode=self.bottom_deck_mode())
        deck_["reobservation"] = {"time_s": t, "target": [float(target_pickup.x_m), float(target_pickup.y_m),
                                                          float(target_pickup.yaw_rad)],
                                  "shape": shape_, "refusal": refusal_,
                                  "used_error": (far_ or {}).get("used_error"),
                                  "single_error": (far_ or {}).get("single_error")}
        deck_.setdefault("reobservation_attempts", []).append(
            {"time_s": t, "far_leg": (far_ or {}).get("leg"), "status": (far_ or {}).get("status"),
             "outcome": "mismatch" if refusal_ is not None else "accepted"})
        if refusal_ is not None:
            return self._bottom_deck_refuse(t, "bottom_deck_target_mismatch", rear, stage="reobserve")
        deck_["status"] = "done"
        if self.obstacle is not None:
            # The near leg planned next is a new observe leg: the return's no-progress watch must not carry over
            # (Codex cycle implementation round 1 P2 -- the return's small best_m tripped a normal near leg at 60 s).
            self.obstacle.setdefault("progress", {}).clear()
        return None

    def adoption_check_on(self) -> bool:
        """Plan 2026-10-28-adoption-zone-check: --adoption-zone-check on (off in a record from before the option)."""
        return getattr(self.options, "adoption_zone_check", "off") == "on"

    def adoption_check_estimate(self, stage: str, raw) -> None:
        """The check on a capture's raw estimate: the effective target is what the plan would take of it (a pure
        read of the planning target's rule; the plan's own call comes later, unchanged)."""
        self.adoption_check(stage, self.hooks.planning_target(raw)[0], raw=raw)

    def adoption_check(self, stage: str, effective, raw=None) -> None:
        """The adopted estimate's effective target against the mission's rectangle + margin, recorded either way;
        outside, or with no rectangle, the mission ends (MISSION class) before the estimate is used."""
        require = self.hooks.require
        record_ = self.state.setdefault("adoption_zone", {"checks": []})
        zone_ = getattr(self.options, "adoption_zone", None)
        if zone_ is None:
            record_["refused"] = {"stage": stage, "reason": ADOPTION.UNDEFINED}
            reason_ = ADOPTION.UNDEFINED
            require(False, reason_)
        check_ = ADOPTION.check((effective.x_m, effective.y_m), zone_, self.options.adoption_zone_margin_m,
                                stage=stage)
        if raw is not None:
            check_["raw"] = [float(raw.x_m), float(raw.y_m)]
        truth_ = getattr(self.hooks, "adoption_truth", None)
        if truth_ is not None:
            # the simulation's pallet truth, for the evaluation only (plan section 8: a false refusal is one of the
            # instructed true pallet); the decision above never reads it
            xy_ = truth_()
            if xy_ is not None:
                check_["truth"] = [float(xy_[0]), float(xy_[1])]
            elif self._real_vehicle():
                check_["truth"] = None  # 4d-2a: unjudgeable is recorded, not left out
        record_["checks"].append(check_)
        if not check_["inside"]:
            record_["refused"] = check_
            reason_ = f"{ADOPTION.OUTSIDE}:{stage}"
            require(False, reason_)

    def _far_expected_on(self, far_hook) -> bool:
        """docs/plans/2026-10-28-far-target-binding.md F1: --far-capture-expected on, recognition off (no far hook), a
        far capture (not the near capture, a second near capture, a re-observation stand or the bottom-deck return)."""
        near = self.near
        return bool(getattr(self.options, "far_capture_expected", "off") == "on" and far_hook is None
                    and self.state.get("near_capture", {}).get("status") != "pending"
                    and not getattr(self, "_second_capture_active", False)
                    and not (near is not None and near.get("retry_stand"))
                    and not self.bottom_deck_returning())

    def _far_expected_detection(self, attempt: dict, detector_input, prior, params, base, yaw: float, waive_kw):
        """F1: the far capture looks in the mission's adoption rectangle (the circle around rectangle + margin, the
        zone's heading range); a detection inside the circle but outside rectangle + margin fails this observation --
        the ladder goes on -- rather than being adopted and refused by the adoption check."""
        options, hooks = self.options, self.hooks
        zone_ = getattr(options, "adoption_zone", None)
        if zone_ is None:
            reason_ = ADOPTION.UNDEFINED
            hooks.require(False, reason_)
        margin_ = float(getattr(options, "adoption_zone_margin_m", ADOPTION.DEFAULT_MARGIN_M))
        site_ = ADOPTION.far_site(zone_, margin_, base_xy=(float(base[0]), float(base[1])), base_yaw=float(yaw))
        detection, candidates_ = hooks.detect_pockets_expected(detector_input, prior, params, site_, **waive_kw)
        record_ = {"site": [site_.x_m, site_.y_m, site_.yaw_rad], "radius_m": site_.radius_m,
                   "axis_tolerance_rad": site_.axis_tolerance_rad, "zone": zone_.bounds(),
                   "zone_source": zone_.source, "candidates": [asdict(c_) for c_ in candidates_]}
        attempt["far_expected"] = record_
        observation_ = detection.observation
        if observation_.status == "valid":
            depth_ = float(options.pallet_prior_loaded.overall_depth_m)
            world_ = options.adapter.estimate_world_pallet_site(
                options.adapter.estimate_pallet_center_m(observation_, depth_), observation_.insertion_yaw_rad,
                (float(base[0]), float(base[1])), float(yaw))
            check_ = ADOPTION.check((world_.x_m, world_.y_m), zone_, margin_, stage="far_expected")
            if not check_["inside"]:
                record_["outside_zone"] = check_
                detection = replace(detection, observation=replace(
                    observation_, status="no_pallet", left=None, right=None, insertion_yaw_rad=None,
                    position_sigma_m=None, yaw_sigma_rad=None, reason="no_expected_candidate:outside_zone"))
        return detection

    def _near_expected_on(self) -> bool:
        """Plan 2026-10-22 task A: a near capture (pending) under --near-capture-expected on."""
        return bool(getattr(self.options, "near_capture_expected", "off") == "on"
                    and (self.state.get("near_capture", {}).get("status") == "pending"
                         or getattr(self, "_second_capture_active", False)))  # C3: the second near capture too

    def _near_plane_options(self, params):
        """Plan 2026-11-06 near-capture plane refit: the parameters and keywords of the near expected-site detections.
        Unset (--near-capture-refit 0, --near-capture-ransac-iterations equal to the derived value) they are the
        frozen call -- the same parameters and no new keyword -- so a boundary record from before matches; set, the
        attempt records what ran."""
        refit_ = int(getattr(self.options, "near_capture_refit", 0))
        ransac_ = getattr(self.options, "near_capture_ransac_iterations", None)
        if ransac_ is not None and int(ransac_) != params.ransac_iterations:
            params = replace(params, ransac_iterations=int(ransac_))
        return params, ({"plane_refit_iterations": refit_} if refit_ else {})

    def _near_waiver_on(self) -> bool:
        """Plan 2026-10-22 task C: --near-capture-lower waive_far_confirmed (needs --near-capture-expected on)."""
        return getattr(self.options, "near_capture_lower", "gate") == "waive_far_confirmed"

    def _near_lower_waived(self) -> bool:
        """Plan 2026-10-27-bottomless-and-bundled-pallets section 2.1 c: --near-capture-lower waive -- a pallet
        without a bottom deck is a pick target, so the expected-site detection does not gate on the lower band."""
        return getattr(self.options, "near_capture_lower", "gate") == "waive"

    def _expected_record(self, site: ExpectedSite, candidates_) -> dict:
        pickup_ = self.pocket["planning_pickup"]
        return {
            "site": [site.x_m, site.y_m, site.yaw_rad], "radius_m": site.radius_m,
            "axis_tolerance_rad": site.axis_tolerance_rad,
            "planning_pickup": [float(pickup_.x_m), float(pickup_.y_m), float(pickup_.yaw_rad)],
            "candidates": [asdict(c_) for c_ in candidates_],
        }

    def _far_waiver_refusal(self) -> tuple[str | None, dict]:
        """Condition 1 of the user's decision: the far capture this near capture follows passed the full detector at
        its own thresholds, and the pallet that detector saw is the adopted far estimate. (refusal or None, record)."""
        near_ = self.state["near_capture"]
        number_ = near_.get("far_attempt")
        record_ = {"far_attempt": number_}
        attempts_ = self.state.get("observation_attempts") or []
        if not isinstance(number_, int) or not 1 <= number_ <= len(attempts_):
            return "far_attempt_missing", record_
        far_ = attempts_[number_ - 1]
        detector_ = far_.get("detector_reference", far_.get("pocket_observation")) or {}
        record_["far_detector_status"] = detector_.get("status")
        if detector_.get("status") != "valid":
            return f"far_detector:{detector_.get('status')}", record_
        if far_.get("lower_evidence", True) is not True:
            return "far_lower_waived", record_
        if far_.get("expected") is not None or far_.get("far_expected") is not None:  # F1's far site restricts too
            return "far_restricted", record_
        site_ = far_.get("detector_site")
        if site_ is None:
            return "far_detector_site_missing", record_
        estimate_ = near_["far_estimate_m"]
        link_m_ = math.hypot(float(site_[0]) - float(estimate_["x_m"]), float(site_[1]) - float(estimate_["y_m"]))
        link_rad_ = abs(math.atan2(math.sin(float(site_[2]) - float(estimate_["yaw_rad"])),
                                   math.cos(float(site_[2]) - float(estimate_["yaw_rad"]))))
        record_.update(far_detector_site=[float(v) for v in site_],
                       far_estimate=[float(estimate_[k]) for k in ("x_m", "y_m", "yaw_rad")],
                       far_link_m=link_m_, far_link_rad=link_rad_)
        if link_m_ > NEAR_WAIVER_RADIUS_M or link_rad_ > NEAR_WAIVER_AXIS_RAD:
            return "far_link", record_
        return None, record_

    def _near_lower_waiver(self, attempt: dict, detection, site: ExpectedSite, detector_input, prior, params,
                           **plane_kw):
        """Plan 2026-10-22 task C (user decision 2026-10-22, conditional): a near capture with the check off that found
        no valid pocket inside its expected site is detected once more with the lower band waived -- only after a far
        capture that passed in full (condition 1), only among candidates within 0.15 m and 15 deg of the expected site
        (condition 2), and recorded each time with its conditions (condition 3). The first result stands otherwise."""
        first_ = detection.observation
        refusal_, record_ = self._far_waiver_refusal()
        record_["first"] = {"status": first_.status, "reason": first_.reason}
        if refusal_ is None:
            narrow_ = ExpectedSite(site.x_m, site.y_m, site.yaw_rad, NEAR_WAIVER_RADIUS_M, NEAR_WAIVER_AXIS_RAD)
            second_, candidates_ = self.hooks.detect_pockets_expected(detector_input, prior, params, narrow_,
                                                                      lower_evidence=False, **plane_kw)
            record_["second"] = self._expected_record(narrow_, candidates_)
            if second_.observation.status == "valid":
                record_["applied"] = True
                record_["first"]["expected"] = attempt["expected"]
                attempt["expected"] = record_["second"]
                attempt["lower_evidence"] = False
                attempt["lower_waiver"] = record_
                return second_
            refusal_ = f"second:{second_.observation.status}:{second_.observation.reason}"
        record_.update(applied=False, why=refusal_)
        attempt["lower_waiver"] = record_
        return detection

    def _near_expected_site(self, base, yaw: float) -> ExpectedSite:
        """The planned pickup in base_link at the capture's control base (x, y, yaw)."""
        pickup_ = self.pocket["planning_pickup"]
        dx, dy = float(pickup_.x_m) - float(base[0]), float(pickup_.y_m) - float(base[1])
        c_, s_ = math.cos(yaw), math.sin(yaw)
        rel_ = math.atan2(math.sin(float(pickup_.yaw_rad) - yaw), math.cos(float(pickup_.yaw_rad) - yaw))
        return ExpectedSite(c_ * dx + s_ * dy, -s_ * dx + c_ * dy, rel_, NEAR_EXPECTED_RADIUS_M,
                            NEAR_EXPECTED_AXIS_RAD)

    def _bottom_deck_lower_waived(self) -> bool:
        """The near capture after a present bottom-deck record and its checked re-observation (plan 2026-10-21 task C)."""
        deck_ = self.state.get("bottom_deck") or {}
        permitted_ = ("present", "absent") if self.bottom_deck_mode() == "structure" else ("present",)
        return bool(self.bottom_deck_on() and self.state.get("near_capture", {}).get("status") == "pending"
                    and deck_.get("status") == "done" and (deck_.get("record") or {}).get("verdict") in permitted_)

    def _bottom_deck_near_check(self, t: float, rear, target_pickup):
        """The near capture's estimate against the record, before adoption (plan 2026-10-21 task C): the insert gate's
        own test (the run's shape -- the near detector reads no hypothesis). Refused (None otherwise); recorded."""
        deck_ = self.state["bottom_deck"]
        shape_ = self.pallet_geometry.geometry_version
        refusal_ = None
        if deck_.get("record") is not None:
            refusal_ = bottom_deck_permit.insert_refusal(
                bottom_deck_permit.BottomDeckRecord.from_record(deck_["record"]),
                (float(target_pickup.x_m), float(target_pickup.y_m)), float(target_pickup.yaw_rad), shape_,
                mode=self.bottom_deck_mode())
        deck_["near_check"] = {"time_s": t, "target": [float(target_pickup.x_m), float(target_pickup.y_m),
                                                       float(target_pickup.yaw_rad)],
                               "shape": shape_, "refusal": refusal_}
        if refusal_ is not None:
            return self._bottom_deck_refuse(t, "bottom_deck_target_mismatch", rear, stage="near")
        return None

    def bottom_deck_recover(self, t: float, rear, why: str) -> SimpleNamespace:
        """A recovery that would replace a side leg's path (blocked, a heading miss or a stall): released first
        (Codex design rounds 3-5). A retreat makes no detour -- the face's retakes end there; a stand is planned
        again to the same stand, and a failure ends the face. Returns ``stop``, ``rear``, ``installed``."""
        deck_ = self.state["bottom_deck"]
        leg_ = deck_["leg"]
        rear_ = self._bottom_deck_release_if_held(t, f"bottom_deck_{why}")
        rear = rear if rear_ is None else rear_
        deck_.setdefault("recoveries", []).append({"time_s": t, "why": why, "kind": leg_["kind"],
                                                   "face": leg_["face"]})
        if leg_["kind"] == "return":
            deck_["recoveries"][-1]["goal"] = list(self.bottom_deck_return_goal)
        if leg_["kind"] == "retreat":
            return self._bottom_deck_face_end(t, rear, "unobserved", f"retreat_{why}")
        if leg_["kind"] == "return":
            # Back to the far observation point (or a retry's next point): a detour is allowed (it is a far observation
            # leg), bounded apart for each point.
            goal_ = list(self.bottom_deck_return_goal)
            if (sum(1 for r in deck_["recoveries"] if r["kind"] == "return" and r.get("goal") == goal_)
                    > bottom_deck_legs.RETURN_RECOVERIES):
                return self._bottom_deck_refuse(t, "bottom_deck_return_failed", rear, stage="return")
            plan_ = self._bottom_deck_plan(rear, None, goal=self.bottom_deck_return_goal)
            if not plan_.success:
                return self._bottom_deck_refuse(t, "bottom_deck_return_failed", rear, stage="return")
            if self.hooks.same_path(plan_, self.paths["observe"], self.trackers["observe"].remaining_to_goal_m()):
                deck_["recoveries"][-1]["same_path"] = True
                return SimpleNamespace(stop=False, rear=rear, installed=False)
            self._bottom_deck_install(t, plan_, "return", None, 0)
            return SimpleNamespace(stop=False, rear=rear, installed=True)
        if sum(1 for r in deck_["recoveries"] if r["face"] == leg_["face"]) > bottom_deck_legs.RECOVERIES_PER_FACE:
            # Every install restarts the leg's replan budget, so the face carries its own bound.
            return self._bottom_deck_face_end(t, rear, "unobserved", f"{why}:recovery_limit")
        plan_ = self._bottom_deck_plan(rear, leg_["face"])
        if not plan_.success:
            return self._bottom_deck_face_end(t, rear, "unobserved", f"{why}:{plan_.status}")
        if self.hooks.same_path(plan_, self.paths["observe"], self.trackers["observe"].remaining_to_goal_m()):
            # The same path again is a wait (as blocked_replan's D4): it does not restart the no-progress watch.
            deck_["recoveries"][-1]["same_path"] = True
            return SimpleNamespace(stop=False, rear=rear, installed=False)
        self._bottom_deck_install(t, plan_, "stand", leg_["face"], leg_["captures"])
        return SimpleNamespace(stop=False, rear=rear, installed=True)

    def _sweep_clear(self, trajectory, rectangles) -> bool:
        """The empty outline swept along ``trajectory`` (rear-axle poses) meets none of ``rectangles``."""
        from forklift_core.planning.geometry import Bounds, collision_free_path

        return collision_free_path(np.asarray(trajectory, dtype=float), list(rectangles),
                                   self.geometry.unloaded_footprint, Bounds(-1e6, 1e6, -1e6, 1e6))

    def near_leg_or_recapture(self, t: float, rear, base, yaw: float, observation, attempt_number: int, near_leg,
                              acquired=None) -> None:
        """After the mission plan: the first far observation under SLAM drives the near leg to the near capture
        point; the near capture itself re-draws the approach straight from where the truck stands (box,
        dry run, the S4c-3 re-draw acceptance, the once-per-pickup realignment), installs it with the pocket
        check and the near-field tracker, and moves to the approach."""
        ms, state, slam, hooks, options, near = self.ms, self.state, self.slam, self.hooks, self.options, self.near
        paths, trackers, geometry, transition = self.paths, self.trackers, self.geometry, self.transition
        speeds, near_tracking, Pose2D = options.speeds, options.near_tracking, PlanningPose
        require, path_record, final_straight_prefix, realign_active, realign_install = (
            hooks.require, hooks.path_record, hooks.final_straight_prefix, self.realign_active, self.realign_install)
        straight_from_pose, bicycle_rollout, near_capture_redraw, start_near_realign = (
            hooks.straight_from_pose, hooks.bicycle_rollout, self.near_capture_redraw, self.start_near_realign)
        record_tracker_configs, build_pocket_check, build_near_tracker = (
            self.record_tracker_configs, hooks.build_pocket_check, self.build_near_tracker)
        if near_leg is not None:
            # Fix (1): a near leg opens its own observe replan budget.
            state["observe_replan_leg"] = {
                "serial": state["observe_replan_leg"]["serial"] + 1,
                "start": len(state["observe_replans"]),
            }
            paths["observe"] = near_leg
            trackers["observe"] = RearAxlePathTracker(
                near_leg.poses,
                near_leg.directions,
                near_leg.curvatures_inv_m,
                trackers["observe"].config,
            )
            state["observation_waypoint_selected"] = (
                near_leg.poses[-1].tolist()
            )
            state["near_capture"]["waypoint"] = near_leg.poses[-1].tolist()
            ms.phase_started = t
            hooks.set_inset_status("근접 재관측 위치로 이동")
            realign_install("near_leg")  # Plan D8 S4c-3 stage 2
        else:
            near_realign_ = False  # Plan D8 S4c-3: stage 2 began at this capture
            if state.get("near_capture", {}).get("status") == "pending":
                # The new estimate moves the straight by a few
                # cm; re-draw it from where the truck stands
                # instead of a Hybrid A* manoeuvre that would
                # run held (Codex v3.6 P2).
                new_prefix = final_straight_prefix(
                    paths["approach"], geometry.alignment_straight_m
                )
                require(
                    new_prefix is not None,
                    "near_capture_no_final_straight",
                )
                line_start = Pose2D(*new_prefix.poses[-1])
                line_end = Pose2D(*paths["approach"].poses[-1])
                straight, offsets = straight_from_pose(
                    Pose2D(float(rear[0]), float(rear[1]), float(rear[2])),
                    line_start,
                    line_end,
                    # The box stays at 5 cm / 0.05 rad: the dry run
                    # checks arrival only, not the swept footprint,
                    # and a wider box admitted a collision (Codex v3.7 P1).
                    # A smoke may narrow the heading (plan D8 S4c-3).
                    max_lateral_m=0.05,
                    max_yaw_rad=options.near_capture_box_yaw_rad,
                    min_length_m=0.3,
                )
                state["near_capture"]["offsets_to_new_line"] = offsets
                state["near_capture"]["box"] = {
                    "lateral_m": 0.05, "yaw_rad": options.near_capture_box_yaw_rad, "length_m": 0.3}
                # The box above only bounds the projection; whether
                # the approach tracker converges within this straight
                # is checked by a dry run with margin (v3.7, Codex
                # v3.6 re-review P2).
                acceptance_config = trackers["approach"].config
                if options.approach_straight_speed_mps is not None:
                    # Plan D8b: the baseline cruise, also when an earlier
                    # near capture left a custom-cruise tracker here.
                    acceptance_config = replace(acceptance_config,
                                                cruise_speed_mps=speeds["approach"])
                refusal = f"near_capture_misaligned:{offsets}"
                if straight is not None:
                    dry = bicycle_rollout(
                        straight.poses,
                        straight.directions,
                        straight.curvatures_inv_m,
                        acceptance_config,
                        rear,
                    )
                    state["near_capture"]["dry_run"] = asdict(dry)
                    if not (
                        dry.status == "arrived"
                        and dry.position_error_m <= 0.006
                        and abs(dry.yaw_error_rad) <= 0.015
                    ):
                        refusal = f"near_capture_misaligned:dry_run:{asdict(dry)}"
                        straight = None
                    elif getattr(options, "near_capture_neighbour_sweep", False):
                        # Plan 2026-10-22-rigid-session-pallets 2.6: a session's default straight is driven past the
                        # other pallets -- its dry run's empty outline swept against them (as planned: nominal + D1,
                        # or the estimate + its uncertainty); a meeting is refused to the redraw, which checks its own.
                        neighbours_ = list(hooks.session_neighbour_rects())
                        clear_ = (not neighbours_ or not len(dry.trajectory) or self._sweep_clear(
                            dry.trajectory, neighbours_))
                        state["near_capture"]["neighbour_sweep"] = {"neighbours": len(neighbours_), "clear": clear_}
                        if not clear_:
                            refusal = "near_capture_misaligned:neighbour_sweep"
                            straight = None
                redraw_entry = None
                if straight is None and self._near_capture_redraw_allowed():
                    # Plan D8 S4c-3 stage 1: the S4b re-draw acceptance at the near
                    # capture -- the heading box 0.12 rad with both dry runs' ends,
                    # their swept footprints and the correction points checked.
                    driven_config = acceptance_config
                    if options.approach_straight_speed_mps is not None:
                        driven_config = replace(acceptance_config,
                                                cruise_speed_mps=options.approach_straight_speed_mps)
                    redraw_plans, redraw_entry = near_capture_redraw(
                        rear, (float(base[0]), float(base[1]), float(yaw)), observation,
                        attempt_number, acceptance_config, driven_config, t)
                    if redraw_plans is not None:
                        straight = redraw_plans["approach"]
                        for name_ in ("insert", "extract"):
                            paths[name_] = redraw_plans[name_]
                            state["paths"][name_] = path_record(redraw_plans[name_])
                            trackers[name_] = RearAxlePathTracker(
                                redraw_plans[name_].poses, redraw_plans[name_].directions,
                                redraw_plans[name_].curvatures_inv_m, trackers[name_].config)
                    state["near_capture"].setdefault("recoveries", []).append(redraw_entry)
                if straight is not None and realign_active() and (
                        straight.length_m < near_tracking.REALIGN_MIN_LEFT_M):
                    # Plan D8 S4c-3 stage 2: the re-capture keeps at least 1.5 m of
                    # straight -- the approach starts before the near-field section.
                    refusal = f"near_capture_realign_short:{straight.length_m:.3f}"
                    straight = None
                if (straight is None and near is not None
                        and state["near_tracking"].get("realigns", 0) == 0):
                    # Plan D8 S4c-3 stage 2: once per pickup, instead of ending.
                    start_near_realign(t, attempt_number)
                    near_realign_ = True
                if not near_realign_:
                    require(straight is not None, refusal)
                    approach_config = acceptance_config
                    if options.approach_straight_speed_mps is not None:
                        # Plan D8b: only the driven cruise changes. The acceptance
                        # above stays the baseline's: at a slow cruise the tracker
                        # arrives where 1.5 x remaining meets the 0.012 m/s stop
                        # speed, ~8 mm short, past the 6 mm acceptance (smoke run
                        # seed 1 at 0.30: 7.76 mm). That dry run is kept as a record.
                        approach_config = replace(approach_config,
                                                  cruise_speed_mps=options.approach_straight_speed_mps)
                        state["near_capture"]["dry_run_driven"] = asdict(bicycle_rollout(
                            straight.poses, straight.directions, straight.curvatures_inv_m,
                            approach_config, rear,
                        ))
                    paths["approach"] = straight
                    state["paths"]["approach"] = path_record(straight)
                    hooks.write_paths()
                    hooks.show_path(straight, "Approach", (0.05, 0.45, 1.0))
                    trackers["approach"] = RearAxlePathTracker(
                        straight.poses,
                        straight.directions,
                        straight.curvatures_inv_m,
                        approach_config,
                    )
                    if options.approach_straight_speed_mps is not None:
                        record_tracker_configs()  # the straight's own cruise
                    if redraw_entry is not None:
                        # Plan D8 S4c-3: what was installed, by content and by the
                        # followers' own copies.
                        redraw_entry["installed"] = {
                            name_: {
                                "sha256": near_tracking.path_digest(
                                    paths[name_].poses, paths[name_].directions,
                                    paths[name_].curvatures_inv_m),
                                "tracker_sha256": near_tracking.path_digest(
                                    *trackers[name_].path_arrays()),
                                "poses": np.asarray(paths[name_].poses).tolist(),
                                "directions": np.asarray(paths[name_].directions).tolist(),
                                "curvatures_inv_m": np.asarray(paths[name_].curvatures_inv_m).tolist(),
                            }
                            for name_ in ("approach", "insert", "extract")
                        }
                    if options.pocket_check:
                        if acquired is None:
                            build_pocket_check(float(straight.poses[-1][2]), rear, base)
                        else:  # real-time plan D8b: the capture's depth at its own time and pose
                            build_pocket_check(float(straight.poses[-1][2]), rear, base, acquired[0], acquired[1])
                    state["near_capture"].update(
                        status="done",
                        near_attempt=attempt_number,
                        near_estimate_m=state["perception"][
                            "perception_pickup_estimate_m"
                        ],
                        near_error=state["perception"]["perception_error"],
                    )
                    if state.get("near_loose_pending") is not None:  # K1 2.2
                        self.near_loose_settle(t, "done", "accepted")
                    # C3 (plan 2026-10-27 T2): the follower stops at the second capture's gap first (off: no change).
                    self.second_near_split(t, rear, straight, approach_config)
                    if realign_active():
                        # Plan D8 S4c-3 stage 2: the re-capture accepted ends the
                        # realignment.
                        state["near_tracking"]["realign"]["end"] = {
                            "reason": "recaptured", "attempt": attempt_number, "time_s": t,
                            "length_left_m": float(straight.length_m),
                            # the observe follower the truck came by (the last install)
                            "observe_tracker_sha256": near_tracking.path_digest(
                                *trackers["observe"].path_arrays())}
            if not near_realign_:
                transition("approach", t)
                if near is not None and state.get("near_capture", {}).get("status") == "done":
                    build_near_tracker(t)  # in the hold the transition began

    # --- C3: the second near capture on the approach straight (docs/plans/2026-10-27-insertion-lateral-drift.md T2) ---
    def second_near_split(self, t: float, rear, straight, approach_config) -> None:
        """After the first near capture's straight is installed: with --near-recapture-gap-m the approach follower
        ends where the estimated fork tip is that far before the entry face (the straight's end has it
        approach_gap_m before), and the second capture is pending there. A final straight too short for the gap
        (skipped_short), or a shortened straight the follower does not reach from where the truck stands
        (skipped_prefix: the whole straight converged, the shorter one need not -- Codex C3 review P2), is
        recorded and driven whole. Off: nothing."""
        gap_ = getattr(self.options, "near_recapture_gap_m", None)
        if gap_ is None:
            return
        keep_ = SECOND_NEAR.keep_m(gap_, self.geometry.approach_gap_m)
        record_ = {"status": "pending", "gap_m": float(gap_), "keep_m": keep_, "split_s": float(t)}
        prefix_ = self.hooks.final_straight_prefix(straight, keep_)
        if prefix_ is None:
            record_["status"] = "skipped_short"
            self.state["near_capture"]["second"] = record_
            return
        record_["split_length_m"] = float(prefix_.length_m)
        dry_ = self.hooks.bicycle_rollout(prefix_.poses, prefix_.directions, prefix_.curvatures_inv_m,
                                          approach_config, np.asarray(rear, dtype=float))
        record_["split_dry_run"] = SECOND_NEAR.dry_record(dry_)
        if dry_.status != "arrived":
            record_["status"] = "skipped_prefix"
            self.state["near_capture"]["second"] = record_
            return
        line_start_, line_end_ = SECOND_NEAR.line_of(straight, self.geometry.alignment_straight_m)
        self.second_near = {"line": (line_start_, line_end_), "config": approach_config}
        self.trackers["approach"] = RearAxlePathTracker(prefix_.poses, prefix_.directions, prefix_.curvatures_inv_m,
                                                        approach_config)
        self.state["near_capture"]["second"] = record_

    def second_near_due(self) -> bool:
        """The approach follower stands at the second capture's gap (its arrival is that capture, not the insertion)."""
        return (self.ms.phase == "approach"
                and (self.state.get("near_capture", {}).get("second") or {}).get("status") == "pending")

    def second_near_capture(self, t: float, rear, step: int) -> SimpleNamespace:
        """The second near capture at the gap: captured as the first near capture is (the expected site, the run's
        lower mode, the detector's parameters; the SLAM hold kept, not a far capture), its straight re-drawn with the
        first one's acceptance (projection box, dry run). Accepted: the approach, the insertion and extraction moved
        with the pallet and the pickup replace the old ones together. Refused or not seen: the pickup, the docking
        paths and their followers stay, and the approach resumes on the first line from where the truck stands.
        Returns the control ``rear`` (and its stamp) the capture took."""
        state, hooks, options, geometry = self.state, self.hooks, self.options, self.geometry
        paths, trackers, pocket, obstacle = self.paths, self.trackers, self.pocket, self.obstacle
        second_ = state["near_capture"]["second"]
        second_["stop_s"] = float(t)
        self._second_capture_active = True
        try:
            captured_ = self.capture_and_detect(t, rear, step)
        finally:
            self._second_capture_active = False
        now_ = float(hooks.now_s())
        rear_now = np.asarray(captured_.rear, dtype=float)
        observation_ = captured_.observation
        second_.update(capture_attempt=captured_.attempt_number, capture_time_s=now_,
                       stand_s=now_ - float(t), captured_rear=[float(v) for v in rear_now],
                       observation={"status": observation_.status, "reason": observation_.reason})
        old_pickup_ = pocket["planning_pickup"]
        second_["previous_target"] = list(SECOND_NEAR.site_tuple(old_pickup_))
        here_ = PlanningPose(float(rear_now[0]), float(rear_now[1]), float(rear_now[2]))
        adopted_ = None
        if observation_.status != "valid":
            status_, reason_ = "no_detection", f"{observation_.status}:{observation_.reason}"
        else:
            from forklift_core.planning.pallet_mission import site_poses

            adapter_ = options.adapter
            target_ = adapter_.estimate_world_pallet_site(
                adapter_.estimate_pallet_center_m(observation_, geometry.pallet_depth_m),
                observation_.insertion_yaw_rad, (float(captured_.base[0]), float(captured_.base[1])),
                float(captured_.yaw))
            new_pickup_, _ = hooks.planning_target(target_)
            second_["target"] = list(SECOND_NEAR.site_tuple(new_pickup_))
            sites_ = site_poses(new_pickup_, geometry)
            candidate_, offsets_ = hooks.straight_from_pose(
                here_, sites_["prealign"], sites_["approach"], max_lateral_m=SECOND_NEAR.BOX_LATERAL_M,
                max_yaw_rad=options.near_capture_box_yaw_rad, min_length_m=SECOND_NEAR.BOX_MIN_LENGTH_M)
            second_["offsets"] = offsets_
            if candidate_ is None:
                status_, reason_ = "box_refused", f"near_capture_misaligned:{offsets_}"
            else:
                acceptance_ = self.second_near["config"]
                if options.approach_straight_speed_mps is not None:
                    acceptance_ = replace(acceptance_, cruise_speed_mps=options.speeds["approach"])
                dry_ = hooks.bicycle_rollout(candidate_.poses, candidate_.directions, candidate_.curvatures_inv_m,
                                             acceptance_, rear_now)
                second_["dry_run"] = SECOND_NEAR.dry_record(dry_)
                if SECOND_NEAR.accepted(dry_):
                    # The plan's acceptance passed; the docking straights are then drawn and checked as at an S4b
                    # correction point (redraw_docking: the approach, its dry-run sweep, the insertion and the loaded
                    # extraction against the props, the bounds and the corrected grid) -- not carried rigidly, which
                    # skipped those checks (Codex C3 review round 2 P1).
                    plans_, docking_, _ = hooks.redraw_docking_traced(
                        hooks.grid_world(options.scenario), here_, new_pickup_, options.planner_config,
                        start_rear=rear_now, dry_configs=(acceptance_,), geometry=geometry,
                        pickup_bounds=options.pickup_bounds, max_lateral_m=SECOND_NEAR.BOX_LATERAL_M,
                        max_yaw_rad=options.near_capture_box_yaw_rad, min_length_m=SECOND_NEAR.BOX_MIN_LENGTH_M,
                        **hooks.correction_grid(new_pickup_, new_pickup_, rear_now))
                    second_["docking"] = {"refused": docking_.get("refused"), "offsets": docking_.get("offsets"),
                                          "dry_runs": [SECOND_NEAR.dry_record(SimpleNamespace(**d_))
                                                       for d_ in docking_.get("dry_runs", [])]}
                    if plans_ is None:
                        status_, reason_ = "docking_refused", f"redraw_docking:{docking_.get('refused')}"
                    else:
                        status_, reason_, adopted_ = "adopted", None, (plans_, new_pickup_)
                else:
                    status_, reason_ = "dry_run_refused", f"near_capture_misaligned:dry_run:{second_['dry_run']}"
        second_.setdefault("offsets", None)
        second_.setdefault("dry_run", None)
        second_.setdefault("target", None)
        second_.update(status=status_, reason=reason_)
        config_ = self.second_near["config"]
        if adopted_ is not None and self.adoption_check_on():
            # Plan 2026-10-28-adoption-zone-check: only an adopted pickup -- a refused one leaves the first in place.
            self.adoption_check("second_near", adopted_[1], raw=target_)
        if adopted_ is not None:
            plans_, new_pickup_ = adopted_
            approach_ = plans_["approach"]
            for name_ in ("insert", "extract"):
                paths[name_] = plans_[name_]
                trackers[name_] = RearAxlePathTracker(paths[name_].poses, paths[name_].directions,
                                                      paths[name_].curvatures_inv_m, trackers[name_].config)
            pocket["planning_pickup"] = new_pickup_
            if obstacle is not None:
                obstacle["pickup_estimate"] = new_pickup_
                if obstacle["layer"].known_enabled:
                    self.known_pallet(SECOND_NEAR.site_tuple(new_pickup_),
                                      obstacle["layer"].known_config.get("r_fix_pickup_m", 0.05), "second_near")
        else:
            line_start_, line_end_ = self.second_near["line"]
            approach_, resume_ = hooks.straight_from_pose(
                here_, PlanningPose(*line_start_), PlanningPose(*line_end_), max_lateral_m=SECOND_NEAR.BOX_LATERAL_M,
                max_yaw_rad=options.near_capture_box_yaw_rad, min_length_m=0.0)
            second_["resume_offsets"] = resume_
            hooks.require(approach_ is not None, f"near_capture_second_resume:{resume_}")
        paths["approach"] = approach_
        trackers["approach"] = RearAxlePathTracker(approach_.poses, approach_.directions, approach_.curvatures_inv_m,
                                                   config_)
        trackers["approach"].restart_speed_slew(0.0)  # from the stop
        for name_ in ("approach", "insert", "extract"):
            state["paths"][name_] = hooks.path_record(paths[name_])
        hooks.write_paths()
        if obstacle is not None:
            obstacle.setdefault("progress", {}).clear()
            leg_, dir_ = trackers["approach"].leg_ahead()
            obstacle["layer"].refresh(now_, obstacle["applied"], obstacle["version"],
                                      current_pose=tuple(float(v) for v in rear_now), path_ahead=leg_,
                                      loaded=hooks.loaded(), direction=dir_)
        self.ms.phase_started = t
        return SimpleNamespace(rear=rear_now, rear_stamp=captured_.rear_stamp)

    def _reproject(self, t: float, applied_now, rear, loaded) -> None:
        """The grid re-projected with a new correction (the permission tick's statements)."""
        ms, obstacle, trackers = self.ms, self.obstacle, self.trackers
        old = tuple(float(v) for v in (obstacle.get("applied") or (0.0, 0.0, 0.0)))
        if self.cargo.recovery_context is not None and tuple(float(v) for v in applied_now) != old:
            # Plan D14 (Codex design round 4 P2): every applied correction change carries the cargo's map poses.
            self.cargo.reexpress(compose(tuple(float(v) for v in applied_now), invert(old)))
        obstacle["version"] += 1
        obstacle["applied"] = applied_now
        obstacle["reprojections"] = obstacle.get("reprojections", 0) + 1
        if ms.phase in trackers:
            leg_now, leg_dir_now = trackers[ms.phase].leg_ahead()
        else:  # a phase without a follower (lift, lower, settle): the truck's own place
            leg_now, leg_dir_now = np.array([tuple(float(v) for v in rear)]), 0
        obstacle["layer"].refresh(
            t, applied_now, obstacle["version"], current_pose=tuple(float(v) for v in rear),
            path_ahead=leg_now, loaded=loaded, direction=leg_dir_now,
        )

    def slam_stand(self, t: float, standing: bool, loaded=None) -> bool:
        """The wheel stand for the tracker's stand width (the real truck's, ``SlamPoseTracker.stand_correction``), after
        the tick's replies (the pose read here is as fresh as they make it); the correction it lets in as the truck
        starts re-projects the grid as a reply's does. True: one came in."""
        tracker, obstacle, hooks = self.slam["tracker"], self.obstacle, self.hooks
        self._slam_standing = bool(standing)
        set_stand = getattr(tracker, "set_stand", None)  # the tests' own trackers have none
        if set_stand is None or not set_stand(hooks.slam_odom_base() if standing else None) or obstacle is None:
            return False
        self._reproject(t, tuple(float(v) for v in tracker.applied[0]), hooks.slam_rear(t),
                        hooks.loaded() if loaded is None else loaded)  # read only now: no new hook call on a recorded tick
        return True

    def slam_replies(self, t: float, replies, loaded) -> None:
        """Real-time plan D9a: the SLAM replies in since the last tick, applied at this tick's start -- before any
        mission work, plan or permission reads the pose -- in order, each recorded with its scan's own record and
        what it changed; a changed applied correction re-projects the grid here, so this tick's pose and grid
        share it (Codex D9 1st P2-4)."""
        slam, obstacle, hooks = self.slam, self.obstacle, self.hooks
        tracker = slam["tracker"]
        before = tracker.applied
        self._jump_watch()
        # Scene-mode replan plan 2.4: the correction's contribution -- the same odometry under the correction before
        # and after -- per reply and over the tick (a scene run only; the others compute nothing new).
        # (the transforms composed with the same odometry pose -- not slam_rear, whose freshness check may refuse
        # before the reply that makes it fresh is in, Codex impl round 1 P2-1)
        watch_ = bool(getattr(self.options, "pickup_prior", False)) and replies and before is not None
        odom_ = tuple(float(v) for v in hooks.slam_odom_base()) if watch_ else None
        rear0_ = prev_ = (tuple(float(v) for v in compose(tuple(before[0]), odom_)) if watch_ else None)
        reply_max_ = 0.0
        for reply, meta, sent_mono, received_mono in replies:
            tracker.receive(reply.scan_id, reply.stamp_s, reply.status, reply.map_from_odom)
            if watch_ and tracker.applied is not None:
                now_ = tuple(float(v) for v in compose(tuple(tracker.applied[0]), odom_))
                reply_max_ = max(reply_max_, math.hypot(now_[0] - prev_[0], now_[1] - prev_[1]))
                prev_ = now_
            slam["records"].append({
                **meta, "link": "async", "status": reply.status, "map_from_odom": list(reply.map_from_odom),
                "received_after": list(tracker.received[0]) if tracker.received is not None else None,
                "applied_after": list(tracker.applied[0]) if tracker.applied is not None else None,
                "mode": tracker.mode, "hold": self.hold_count(), "sent_mono": sent_mono,
                "received_mono": received_mono, "applied_tick_s": float(t), "slam_wall_s": reply.slam_wall_s})
        if self._real_vehicle():
            self._jump_note(t)
        if watch_:
            self.scene_correction_note(t, math.hypot(prev_[0] - rear0_[0], prev_[1] - rear0_[1]), reply_max_,
                                       math.remainder(prev_[2] - rear0_[2], math.tau))
        if obstacle is None or tracker.applied is None or tracker.applied is before:
            return
        applied_now = tuple(float(v) for v in tracker.applied[0])
        if applied_now != obstacle["applied"]:
            self._reproject(t, applied_now, hooks.slam_rear(t), loaded)

    def _selected_candidate_index(self) -> int:
        """The candidate the selected waypoint came from: the last one tried before the next, unless a scene observe
        stall tried later ones that failed and fell back to the waypoint (Codex impl round 2 P3)."""
        ms, selected = self.ms, list(self.state["observation_waypoint_selected"])
        waypoints_ = getattr(self.options, "observation_waypoints", None) or ()
        for index_ in range(min(ms.next_candidate_index, len(waypoints_)) - 1, -1, -1):
            if list(waypoints_[index_]) == selected:
                return index_
        return ms.next_candidate_index - 1

    def _new_attempt(self, t: float, rear, step: int):
        """The observation attempt's record, appended (capture_and_detect's first statements)."""
        ms, state = self.ms, self.state
        attempt_number = len(state["observation_attempts"]) + 1
        attempt = {
            "candidate_index": self._selected_candidate_index(),
            "waypoint": list(state["observation_waypoint_selected"]),
            "arrived_pose": rear.tolist(),
            "pocket_observation": None,
            "frame_diagnostics": None,
            "detection_diagnostics": None,
            "capture_attempts": None,
            # Main-loop step and the t the next phase starts from:
            # together they fix the remaining time budget.
            "loop_step": step,
            "t_before_capture_s": t,
        }
        state["observation_attempts"].append(attempt)
        return attempt, attempt_number

    def _capture_failed(self, attempt: dict, exc) -> SimpleNamespace:
        """A capture failure: a STOP inside it pauses (``aborted``), anything else ends the run."""
        hooks = self.hooks
        attempt["capture_failure"] = exc.reason
        attempt["capture_diagnostics"] = asdict(exc.diagnostics)
        attempt["capture_attempts"] = exc.diagnostics.attempts
        live_abort = getattr(hooks, "live_abort", None)
        if live_abort is not None and live_abort():
            # A STOP inside a failing capture (the truck stopped mid-capture) pauses, it does not end the run.
            attempt["aborted"] = "live_stop"
            return SimpleNamespace(aborted=True)
        if self.bottom_deck_returning():
            # The re-observation could not be captured: refused by name, and the runner ends the loop (Codex return
            # design round 1 P2 4 -- not a bare require).
            self._bottom_deck_refuse(float(hooks.now_s()), "bottom_deck_reobservation_failed",
                                     None, stage="reobserve")
            self.state["bottom_deck"]["refused"]["detail"] = f"capture_failed:{exc.reason}"
            self.state["bottom_deck"].setdefault("reobservation_attempts", []).append(
                {"time_s": float(hooks.now_s()), "outcome": "capture_failed", "reason": exc.reason})
            return SimpleNamespace(aborted=False, refused=True)
        hooks.require(False, f"perception_capture_failed:{exc.reason}")

    # --- real-time plan D9c: the capture over control ticks (live runs with the planning worker only) ----------------
    def capture_begin(self, t: float, rear, step: int):
        """Open the capture at the observe arrival and run it to its first render step (the guard, the start pose
        and time taken now). None: it waits for the render steps; else the failure's result (``aborted``)."""
        attempt, attempt_number = self._new_attempt(t, rear, step)
        session = self.hooks.perception_capture().session(max_attempts=self.options.perception_max_attempts)
        self.capture_live = SimpleNamespace(session=session, attempt=attempt, attempt_number=attempt_number, raw=None)
        try:
            session.start()
        except self.options.adapter.CaptureFailure as exc:
            self.capture_live = None
            return self._capture_failed(attempt, exc)
        return None

    def capture_stepped(self, stopped: bool):
        """Right after a render step, before the next tick's start (the step's own STOP is still known): a STOP
        or an expiry at the step ends the capture as the blocking one did (``aborted``); else the capture reads
        on, and once it accepted a frame ``capture_live.raw`` holds it for the next tick (``capture_and_detect``
        with ``raw``)."""
        c = self.capture_live
        if stopped:
            c.session.close()
            c.attempt["aborted"] = "live_stop"
            self.capture_live = None
            return SimpleNamespace(aborted=True)
        try:
            if c.session.stepped():
                c.raw = c.session.result
        except self.options.adapter.CaptureFailure as exc:
            self.capture_live = None
            return self._capture_failed(c.attempt, exc)
        return None

    def capture_abandon(self) -> None:
        """A pause or a cancel while the capture runs: it is dropped; the arrival opens a new one when running."""
        if self.capture_live is not None:
            self.capture_live.session.close()
            self.capture_live.attempt["aborted"] = "paused"
            self.capture_live = None

    FAR_LEG_RECAPTURES = 1  # a live far stop whose leg ended before its decision: captured again once (T1 (A) 3)

    def observation_freeze(self, t: float, captured) -> None:
        """D9c: the observation is handled on the next tick; what it rests on is fixed now (Codex D9 1st P1). A
        live far stop's decision is still being worked on: the work clocks stand until it is taken or dropped."""
        far = getattr(captured, "far_pending", None)
        self.observation_live = SimpleNamespace(captured=captured, applied=self._applied_now(),
                                                gen=self.commands.mission_gen, phase=self.ms.phase,
                                                acquired_s=float(self.hooks.now_s()), t=float(t), far=far,
                                                far_wait=False)
        if far is not None and not (self.commands.waits and self.commands.waits[-1][1] is None):
            self.commands.begin_wait(t)
            self.observation_live.far_wait = True

    def _far_wait_end(self, o, t: float) -> None:
        if getattr(o, "far_wait", False):
            self.commands.end_wait(t)
            o.far_wait = False

    def observation_drop(self, t: float, why: str) -> None:
        """A pause, a cancel or a mission end drops the frozen observation; a far decision still pending is
        dropped with it (``recognition_discarded``) -- the arrival captures again when running."""
        o, self.observation_live = self.observation_live, None
        if o is None:
            return
        self._far_wait_end(o, t)
        if getattr(o, "far", None) is not None:
            cancel = getattr(self.hooks, "far_recognition_cancel", None)
            if cancel is not None:
                cancel(why)
            self.state.setdefault("recognition_discarded", []).append(
                {"time_s": float(t), "captured_s": o.t, "why": why})

    def _far_take(self, t: float, o):
        """A frozen far stop's decision: None while it is worked on (the observation stays frozen), else the
        captured namespace with the decided observation -- or with a ``no_pallet`` one once its leg ended twice
        (observe failed: the next candidate). A leg that ended once drops the observation and captures again."""
        got = self.hooks.far_recognition_poll(o.far)  # may raise recognition_timeout / recognition_error:
        if got.state == "waiting":
            return None
        self.observation_live = None
        self._far_wait_end(o, t)
        captured = o.captured
        if got.state == "done":
            self.far_leg_recaptures = 0
            captured.observation = got.observation
            self._far_adopt(captured.attempt, got.record)
            captured.attempt["pocket_observation"] = asdict(got.observation)
            return captured
        self.state.setdefault("recognition_discarded", []).append(
            {"time_s": float(t), "captured_s": o.t, "why": got.why})
        if got.why != "leg":
            return False  # a STOP or cancel cleared it: nothing to take, the pause handles the rest
        self.far_leg_recaptures = getattr(self, "far_leg_recaptures", 0) + 1
        if self.far_leg_recaptures <= self.FAR_LEG_RECAPTURES:
            return False  # captured again where the truck stands, in the new leg
        self.far_leg_recaptures = 0
        captured.observation = got.observation
        captured.attempt["observation_source"] = "none"
        captured.attempt["recognition"] = {"status": "invalid", "reason": got.observation.reason, "source": None}
        captured.attempt["pocket_observation"] = asdict(got.observation)
        return captured

    def observation_take(self, t: float):
        """The fixed observation if nothing it rests on changed (the correction, the run, the phase); else it is
        dropped (counted, 3 at most per run) and None -- the arrival captures again. A live far stop's decision
        is waited for first (None, the observation kept frozen)."""
        o = self.observation_live
        if getattr(o, "far", None) is not None:
            taken = self._far_take(t, o)
            if taken is None or taken is False:
                return None
        self.observation_live = None
        why = ("mission" if self.commands.status != "running" or self.commands.mission_gen != o.gen
               else "phase" if self.ms.phase != o.phase
               else "correction" if self._applied_now() != o.applied else None)
        if why is None:
            self.capture_acquired_s = o.acquired_s
            return o.captured
        drops = self.state.setdefault("observation_drops", [])
        drops.append({"time_s": float(t), "captured_s": o.t, "why": why})
        if getattr(o, "far", None) is not None:  # a far decision taken, then dropped with its observation
            self.state.setdefault("recognition_discarded", []).append(
                {"time_s": float(t), "captured_s": o.t, "why": why})
        self.hooks.require(len(drops) <= self.ASYNC_MAX_DISCARDS, f"observation_discarded:{why}")
        return None

    def capture_and_detect(self, t: float, rear, step: int, raw=None) -> SimpleNamespace:
        """The observe leg's arrival with perception: the attempt record, the capture (a port that steps the
        physics until the truck stands, refused on a capture failure), its diagnostic dumps (the runner's), the
        accepted pose as the capture base -- under SLAM the hold let go (except before the near capture) and
        the control pose taken from the estimate at this instant, kept as the runner's mixed sample (q the
        accepted truth, base/yaw/forward/rear the estimate's) -- the detector input and the detection, and the
        re-observation stand's check. Returns everything the runner reads after it."""
        ms, state, slam, pocket, hooks, options, near = (self.ms, self.state, self.slam, self.pocket, self.hooks,
                                                         self.options, self.near)
        adapter, G2, yaw_and_tilt = options.adapter, options.G2, options.yaw_and_tilt
        perception_capture = hooks.perception_capture()
        require, slam_odom_base, slam_rear, slam_error, detect_pockets = (
            hooks.require, hooks.slam_odom_base, hooks.slam_rear, hooks.slam_error, hooks.detect_pockets)
        rear_stamp = None  # set only under SLAM, as the runner's was
        if self.bottom_deck_returning() and (state["bottom_deck"].get("leg") or {}).get("kind") == "return":
            state["bottom_deck"]["leg"] = None  # arrived back: this is the re-observation (still "returning")
        if raw is None:
            attempt, attempt_number = self._new_attempt(t, rear, step)
            try:
                scene_input, frame_diagnostics, capture_attempts = (
                    perception_capture.capture(
                        max_attempts=options.perception_max_attempts,
                    )
                )
            except adapter.CaptureFailure as exc:
                return self._capture_failed(attempt, exc)
        else:  # D9c: the capture ran over the ticks before this one (capture_begin, capture_stepped)
            attempt, attempt_number, (scene_input, frame_diagnostics, capture_attempts) = raw
        live_abort = getattr(hooks, "live_abort", None)  # M-c: set only by the live runner
        if live_abort is not None and live_abort():
            # A STOP or an expiry at a physics step inside the capture (M-c plan C2): nothing after the raw capture
            # runs -- no SLAM release, no detection, no re-observation state; the next tick pauses the mission.
            attempt["aborted"] = "live_stop"
            return SimpleNamespace(aborted=True)
        attempt["depth_sha256"] = G2.depth_sha256(scene_input.depth_m)
        pocket["capture"] = scene_input
        # Diagnostic dump for offline root-cause analysis (a Sink, the runner's statements).
        hooks.save_capture(attempt_number, scene_input)
        # Use the accepted end pose as the stationary acquisition
        # representative; no timestamp interpolation is implied.
        capture_diagnostics = perception_capture.state.diagnostics
        attempt["capture_diagnostics"] = asdict(capture_diagnostics)
        attempt["accepted_pose"] = [
            np.asarray(v, dtype=float).tolist()
            for v in capture_diagnostics.accepted_pose
        ]
        base, q = map(np.asarray, capture_diagnostics.accepted_pose)
        yaw, _ = yaw_and_tilt(q)
        forward = np.array([math.cos(yaw), math.sin(yaw)])
        rear = np.array(
            [
                base[0] - abs(options.rear_axle_offset_m) * forward[0],
                base[1] - abs(options.rear_axle_offset_m) * forward[1],
                yaw,
            ]
        )
        if slam is not None:
            now_s = hooks.now_s()
            # C3 (plan 2026-10-27 T2): the second near capture keeps the hold as the first does.
            near_pending = (
                state.get("near_capture", {}).get("status") == "pending"
                or getattr(self, "_second_capture_active", False)
            )
            if slam["tracker"].mode == "holding" and not near_pending:
                # An observe leg ends held (below). Anything but the
                # near capture is followed by more driving, so let
                # SLAM back in now, while the truck stands still
                # for the capture (plan v3.6).
                jump_m, jump_rad = self.release_slam(slam_odom_base())
                slam["holds"].append(
                    {
                        "phase": ms.phase,
                        "time_s": now_s,
                        "event": "release_at_capture",
                        "jump_m": jump_m,
                        "jump_rad": jump_rad,
                    }
                )
                if self.bottom_deck_on():
                    # Plan 2026-10-19 (Codex return design round 2 P2 1): the plan made right after this capture --
                    # the side legs from the first far one, the mission from the re-observation -- reads the grid at
                    # the released correction, not the held one. Off runs keep what they always did.
                    slam["holds"][-1]["reprojected"] = self._reproject_after_release(
                        now_s, slam_rear(now_s), hooks.loaded())
            # The accepted ground-truth pose only validated the
            # capture; control takes the estimate at this instant.
            # (4d-2a: the real truck's capture pose is an estimate, not truth -- none recorded as truth)
            truth_rear_capture = None if self._real_vehicle() else [float(v) for v in rear]
            rear = slam_rear(now_s)
            rear_stamp = now_s
            yaw = float(rear[2])
            forward = np.array([math.cos(yaw), math.sin(yaw)])
            base = np.array(
                [
                    rear[0] + abs(options.rear_axle_offset_m) * forward[0],
                    rear[1] + abs(options.rear_axle_offset_m) * forward[1],
                    float(base[2]),
                ]
            )
            attempt["control_pose_source"] = "slam_estimate"
            attempt["slam_error"] = slam_error()
            # Plan D8 S4c-2 (x) v3: the control sample of this instant (the
            # control record has none -- the capture ends between loop ticks).
            attempt["capture_control"] = {
                "time_s": now_s,
                "control_rear": [float(v) for v in rear],
                "truth_rear": truth_rear_capture,
            }
        attempt.update(
            {
                "frame_diagnostics": asdict(frame_diagnostics),
                "capture_attempts": capture_attempts,
            }
        )
        prior = options.pallet_prior_loaded
        params = DetectorParams.derived_for(prior)
        state["detector_params"] = asdict(params)
        # B1c: the detector sees millimetre depth when asked; the
        # saved depth above stays raw (G3 applies the same rounding).
        detector_input = adapter.detector_input(
            scene_input, options.depth_quantize_mm
        )
        attempt["base_from_optical"] = {
            "translation_m": np.asarray(
                scene_input.base_from_optical.translation_m
            ).tolist(),
            "rotation": np.asarray(
                scene_input.base_from_optical.rotation
            ).tolist(),
        }
        attempt["depth_quantize_mm"] = options.depth_quantize_mm
        # The far recognition (--recognition far, docs/plans/2026-10-18-isaac-recognition-far-capture.md): only the
        # far observation -- not the near capture, not a re-observation stand. The detector still runs first, in
        # the same call order, and stays as the reference; the mission reads the new recognition's observation.
        far_hook = getattr(hooks, "far_recognition", None)
        far_capture = (far_hook is not None and state.get("near_capture", {}).get("status") != "pending"
                       and not (near is not None and near.get("retry_stand"))
                       and not getattr(self, "_second_capture_active", False))  # C3: a near capture, not a far one
        waive_kw = {}
        if self._bottom_deck_lower_waived():
            # Plan 2026-10-21 task C: the side faces proved the bottom deck of the pallet this near capture looks at
            # (record present, the re-observation checked against it); the near detector's lower band -- a
            # sub-millimetre sign test on the face's own bottom board, no discrimination against deckless shapes --
            # no longer gates it. The count is still recorded; the estimate is checked against the record before
            # adoption (_bottom_deck_near_check).
            attempt["lower_evidence"] = False
            waive_kw = {"lower_evidence": False}
        if self._near_expected_on():
            # Plan 2026-10-22 task A: the near capture looks for the pallet the mission is approaching -- the
            # planned pickup in the control base this capture was placed with -- not for the strongest pattern in
            # view (aisle_out picked the neighbour 0.94 m away). Continuity of the far choice, not identity.
            raised_ = self._raised_perception()
            raised_ref_ = None
            if raised_ is None:
                site = self._near_expected_site(base, yaw)
            else:
                site, raised_ref_ = self._raised_near_site(attempt, attempt_number)
                support_m_ = self._support_frame_m()
                attempt["support_frame_m"] = support_m_
                detector_input = SUPPORT_FRAME.lowered(detector_input, support_m_)
            if self._near_lower_waived():
                # Plan 2026-10-27 section 2.1 c/c': the lower band off from the first call, in the site narrowed to
                # 0.15 m / 15 deg (call and record alike), no far condition; recorded on success and failure.
                site = ExpectedSite(site.x_m, site.y_m, site.yaw_rad, NEAR_WAIVER_RADIUS_M, NEAR_WAIVER_AXIS_RAD)
                attempt["lower_evidence"] = False
                waive_kw = {"lower_evidence": False}
            near_params_, plane_kw_ = self._near_plane_options(params)
            if plane_kw_ or near_params_ is not params:
                attempt["near_plane_options"] = {"refit": plane_kw_.get("plane_refit_iterations", 0),
                                                 "ransac_iterations": near_params_.ransac_iterations}
            detection, candidates_ = hooks.detect_pockets_expected(detector_input, prior, near_params_, site,
                                                                   **waive_kw, **plane_kw_)
            attempt["expected"] = self._expected_record(site, candidates_)
            if not waive_kw and detection.observation.status != "valid" and self._near_waiver_on():
                detection = self._near_lower_waiver(attempt, detection, site, detector_input, prior, near_params_,
                                                    **plane_kw_)
            if raised_ is not None:
                detection = SUPPORT_FRAME.raised(detection, attempt["support_frame_m"])
                if detection.observation.status == "valid":
                    # plan 2.5: the rows of the call whose result was adopted (the waiver's when it applied)
                    from forklift_core.perception.pocket_detector import ExpectedCandidate as _EC
                    rows_ = [_EC(**{**r_, "centre_m": tuple(r_["centre_m"])}) for r_ in attempt["expected"]["candidates"]]
                    attempt["near_inheritance"] = NEAR_INHERIT.inherit(
                        rows_, detection.observation, float(prior.overall_depth_m), raised_ref_)
        elif self._far_expected_on(far_hook):
            detection = self._far_expected_detection(attempt, detector_input, prior, params, base, yaw, waive_kw)
        else:
            if far_capture and self._raised_perception() is not None and self._support_frame_m() > 0.0:
                # plan 2.6 (Codex r3 P2): the far reference detection the lower waiver later rests on, read on the
                # support; the learned far fit still gets the original scene_input
                attempt["support_frame_m"] = self._support_frame_m()
                detection = SUPPORT_FRAME.raised(
                    detect_pockets(SUPPORT_FRAME.lowered(detector_input, attempt["support_frame_m"]), prior, params,
                                   **waive_kw), attempt["support_frame_m"])
            else:
                detection = detect_pockets(detector_input, prior, params, **waive_kw)
            if self._near_waiver_on() and detection.observation.status == "valid":
                # Plan 2026-10-22 task C condition 1: the pallet this capture's own detector saw, in the control
                # frame of this capture -- a far capture's adopted estimate may be the learned recognition's.
                depth_ = float(options.pallet_prior_loaded.overall_depth_m)
                site_ = options.adapter.estimate_world_pallet_site(
                    options.adapter.estimate_pallet_center_m(detection.observation, depth_),
                    detection.observation.insertion_yaw_rad, (float(base[0]), float(base[1])), float(yaw))
                attempt["detector_site"] = [float(site_.x_m), float(site_.y_m), float(site_.yaw_rad)]
        observation = detection.observation
        far_pending = None
        if far_capture:
            reference = observation
            attempt["detector_reference"] = asdict(reference)
            far_submit = getattr(hooks, "far_recognition_submit", None)
            if far_submit is not None:
                # A live run (plan 2026-10-22-live-far-recognition T1 (A)): the decision's work goes to the far
                # worker; the observation is frozen with it (observation_freeze) and taken once it is decided
                # (observation_take). The detector's stays as the reference only, never adopted.
                far_pending = far_submit(scene_input, base, yaw, reference)
                attempt["observation_source"] = "pending"
            else:
                observation, far_record = far_hook(scene_input, base, yaw, reference)
                self._far_adopt(attempt, far_record)
                if self._raised_perception() is not None:
                    self._raised_far_adopted(attempt, attempt_number, observation)
        if near is not None and near.get("retry_stand"):
            # Plan D8 S4c-2 / S4c-3: the re-observation must see the pallet; no
            # candidate moves on old estimates.
            near["retry_stand"] = False
            stand_key_ = near.get("stand_record", "retry")
            state["near_tracking"][stand_key_].update(
                capture_attempt=attempt_number, capture_status=observation.status)
            if observation.status != "valid":
                reason_ = ("near_field_retry_no_detection" if stand_key_ == "retry"
                           else "near_capture_realign_no_detection")
                state["near_tracking"]["outcome"] = reason_
                require(False, reason_)
        attempt.update(
            {
                "pocket_observation": asdict(observation),
                "frame_diagnostics": asdict(frame_diagnostics),
                "detection_diagnostics": asdict(detection.diagnostics),
                "capture_attempts": capture_attempts,
            }
        )
        return SimpleNamespace(attempt=attempt, attempt_number=attempt_number, scene_input=scene_input,
                               frame_diagnostics=frame_diagnostics, capture_attempts=capture_attempts,
                               capture_diagnostics=capture_diagnostics, base=base, q=q, yaw=yaw, forward=forward,
                               rear=rear, rear_stamp=rear_stamp, prior=prior, params=params, detection=detection,
                               observation=observation, far_pending=far_pending)

    @staticmethod
    def _far_adopt(attempt: dict, far_record: dict) -> None:
        """The far recognition's decision on the attempt's record."""
        attempt["observation_source"] = far_record.get("source") or "none"
        attempt["recognition"] = {k: far_record.get(k) for k in (
            "status", "reasons", "reason", "source", "observations", "selected_track", "frames", "drive_frames",
            "used_error", "single_error", "detector_error", "lag_fit", "leg",
            "used", "decided")}  # the candidate read: its id, hypothesis, axis and support are the side evidence's target
        if "raised_capture" in far_record:  # A2b plan 2.3: a raised job's only (no None key on a floor record)
            attempt["recognition"]["raised_capture"] = far_record["raised_capture"]

    # --- M-a3: the paused tick and the resume (docs/plans/2026-10-16-m-a3-mission-commands.md E3-E6) ---
    def _note_release_standing(self, rear, standing=None) -> None:
        """The start-band release's anchor (docs/plans/2026-10-24-start-band-release.md): the permission latches it at
        the first standing tick, and again while standing once a correction dropped it. Every tick that reads the
        permission tells it -- the driving tick, the watch while a plan is waited for, the scene replan's escape and
        candidate checks (Codex round 3 P2: the device's ticks run the watch, not the driving tick). A no-op with the
        release off or a permission without it."""
        obstacle, slam = self.obstacle, self.slam
        if obstacle is None or getattr(self.options, "start_band_release", "off") != "on":
            return  # off: not even a read of the permission (a replay records every port read)
        perm = obstacle["layer"].permission
        note = getattr(perm, "note_standing", None)
        if note is None or getattr(perm.config, "start_band_m", 0.0) <= 0.0:
            return
        if standing is None:
            standing = slam["stop_now"] if slam is not None else float(np.linalg.norm(self._truth("truth_velocity")[:2])) < 0.01
        note(bool(standing), tuple(float(v) for v in rear), obstacle["version"])

    def permission_watch(self, t: float, rear, kappa: float, loaded: bool) -> SimpleNamespace:
        """The permission while paused (E3): the grid re-projected after a correction change, the layer's limit
        with its emergency stop and sensor silence, and the cap the command assembly steps to -- every tick,
        whatever the speed. No work counter (path blocked, blocked and standing), no progress watch, no N9 end:
        a silent sensor is reported and keeps the resume from finishing."""
        ms, obstacle, slam, trackers, options = (self.ms, self.obstacle, self.slam, self.trackers,
                                                        self.options)
        speed_ = self.safety_speed()  # 4d-1
        applied_now = (tuple(float(v) for v in slam["tracker"].applied[0])
                       if slam is not None and slam["tracker"].applied is not None else (0.0, 0.0, 0.0))
        if applied_now != obstacle["applied"]:
            obstacle["version"] += 1
            obstacle["applied"] = applied_now
            obstacle["reprojections"] = obstacle.get("reprojections", 0) + 1
            if ms.phase in trackers:
                leg_now, leg_dir_now = trackers[ms.phase].leg_ahead()
            else:  # no follower in this phase: the pose itself, as the physics-tick scan does
                leg_now, leg_dir_now = np.array([tuple(float(v) for v in rear)]), 0
            obstacle["layer"].refresh(t, applied_now, obstacle["version"], current_pose=tuple(float(v) for v in rear),
                                      path_ahead=leg_now, loaded=loaded, direction=leg_dir_now)
        exit_closed_ = None
        if getattr(self, "_exit_latch", None) is not None:  # exit-prefix exemption (plan D1): its common boundary
            exit_closed_ = self.exit_exempt_boundary(t, rear, loaded, "watch")
        self._note_release_standing(rear)
        allowed, why, motion_hold_, _, _ = self._direction_limits(lambda d_, cap_, **target_: obstacle["layer"].limit(
            t, current_pose=tuple(float(v) for v in rear), curvature_inv_m=kappa,
            direction=d_, loaded=loaded, cap_mps=cap_, **target_,
        ), speed_, None, speed_.bound_mps)
        if why == "layer_latency_exceeded":  # plan 2026-11-11 layer budget; no new hook call on a recorded tick
            self.hooks.require(False, "layer_latency_exceeded")
        budget_stop_ = why == "layer_overdue"  # holds the wheels whether the phase acts or not (Codex impl review P1)
        speed_hold_ = self._speed_hold(speed_) or motion_hold_  # 4d-1: held, acting or not
        if self._speed_hold(speed_):
            allowed, why = 0.0, "safety_speed_invalid"
        if exit_closed_ == "watch":
            allowed, why = 0.0, "exit_watch"  # plan D2: the ringing tick stops (Codex impl P1-2)
        acting = False
        gate_applies_ = False
        if ms.phase in trackers:
            acting, docking_straight = self.permission_acting()
            pocket_now_ = bool(options.pocket_check and (
                ms.phase == "insert" or (ms.phase == "approach" and docking_straight)))
            gate_applies_ = acting and not pocket_now_  # the confirmation's own scope (R1), as in permission()
            # D5: the approach straight and the insertion act too (as in the permission tick) -- their pocket
            # work does not run while paused, the layer's own cap does.
            acting = acting or pocket_now_
        gate_ = self.__dict__.get("_restart_confirm")
        if (gate_ is not None and int(getattr(options, "restart_confirm_scans", 0) or 0) > 0 and gate_.armed
                and gate_applies_ and gate_.key == (ms.phase, id(trackers.get(ms.phase)))):
            # R1: a plan wait reads the permission at the standing direction -- no confirmation, the count over;
            # only this leg's own confirmation, and only where it applies (not the pocket or docking stretch,
            # Codex implementation review P2)
            gate_.observation_gap(self._clearing_scans())
            if allowed > 0.0:
                allowed, why = 0.0, "occupied"
        self.last_permission = (float(allowed), why)  # for the safety state's reason (E8)
        holds_ = (options.obstacle_act and (acting or budget_stop_)) or speed_hold_  # the hold: whatever the switch
        obstacle["permission_cap"] = (t, float(allowed)) if holds_ else None
        return SimpleNamespace(allowed=allowed, why=why, acting=acting,
                               obstacle_hold=bool(holds_ and allowed == 0.0))

    def paused_tick(self, t: float, rear, kappa: float, loaded: bool) -> SimpleNamespace:
        """One control tick while the mission is paused, resuming or cancelling (E3, E5, E6): nothing of the
        mission's own work runs (no follower, no arrival, no lift ramp, no replan); the permission watches, a
        lift on its way is held where it stood at the stop's first tick, and the stop is watched. A cancel ends once standing; a resume
        steps through its checks. Returns ``requested_speed`` (0), ``obstacle_hold``, ``stop`` (the run ends) and
        ``rear`` (a replan inside the resume may move it)."""
        ms, slam, obstacle, hooks, cmds = self.ms, self.slam, self.obstacle, self.hooks, self.commands
        if getattr(self, "_exit_latch", None) is not None:  # exit-prefix exemption (plan D1): closed on a pause
            self.exit_exempt_boundary(t, rear, loaded, "paused")
        standing = bool(slam["stop_now"]) if slam is not None else self.safety_speed().standing(0.01)  # 4d-1
        if cmds.pause_hold_count is None:  # M-a3c: the stop's hold, as it began (R3, R4n, R11, R9/R14)
            cmds.pause_hold_count = self.hold_count()
            cmds.pause_holding = slam is not None and slam["tracker"].mode == "holding"
            cmds.pause_release_pending = slam is not None and slam.get("pending_release") is not None
            raised_hold_ = self._raised_moving_phase()
            if raised_hold_:
                # Lift height plan 2.3: a raised stage holds the measured height plus the sag the forks carry now
                # (the measurement alone settles 3.9 mm lower empty in Isaac); the resume compares against it.
                measured_ = float(hooks.lift_position())
                load_, hold_ = self._raised_hold(self._raised_plan(), measured_)
                if not math.isfinite(measured_):
                    # no reading to hold at: the command stays, and the raised job ends (the runner's end boundary
                    # stops the simulation where it is, plan 2.5)
                    self._raised_fail(t, "lift_reading_invalid", measured_)
                # an unknown load (a transfer): the measurement alone, as a floor stop holds it
                ms.lift_command = measured_ if hold_ is None else hold_
                self.state["raised_pause"] = {"phase": ms.phase, "time_s": float(t), "measured_lift_m": measured_,
                                              "load": load_, "hold_command_m": float(ms.lift_command)}
                self._restart_raised_evidence()
            elif ms.phase in ("lift", "lower", "recover_lower"):
                # E3/R7: a lift on its way stops where it is -- the target is set to the measured lift once, at the
                # stop's first tick, and held. Synchronising every tick ratcheted a loaded lift down by its sag
                # (Isaac ma3_p_tr: 2.8 mm a tick, the pallet dropped 0.27 s into a transport pause). A lift that is
                # not being moved (transport and the rest) keeps its target.
                measured_ = float(hooks.lift_position())
                tolerance_ = self.lift_hold_tolerance() if self.lift_hold_tolerance is not None else None
                if self.baseline is not None and tolerance_ is not None:
                    # Live (plan D14, main 2026-10-19; Codex impl round 5 P1): as the gate's latch -- the target
                    # within the hold tolerance of the measurement, so a loaded sag is not taken for a new target.
                    ms.lift_command = float(min(measured_ + tolerance_, max(measured_ - tolerance_,
                                                                              float(ms.lift_command))))
                else:
                    ms.lift_command = measured_
        if standing and cmds.stop_seen_s is None:
            cmds.stop_seen_s = t
            cmds.stop_pose = tuple(float(v) for v in rear)  # R11 measures a move from where it stood, not braking
        # E3: not standing 10 s after the stop began -- reported for the arbiter (the run goes on).
        cmds.not_stopped = (cmds.status != "held" and cmds.stop_seen_s is None and cmds.paused_since is not None
                            and t - cmds.paused_since >= NOT_STOPPED_S)  # held: the operator drives (M-b B6)
        obstacle_hold = False
        if obstacle is not None:
            obstacle_hold = self.permission_watch(t, rear, kappa, loaded).obstacle_hold
        stop = False
        applied_zero = abs(float((self.state.get("applied_command") or (0.0,))[0])) < 1e-12
        if cmds.status == "cancelling" and standing and applied_zero:
            # Cancelled once standing and the wheels already commanded to zero (the slew may still be stepping
            # down while the stop detector reads standing): this tick's output is zero too. Live (plan D4): the forks
            # still in a pocket back out first; without the evidence to, the mission needs a recovery by hand.
            decision = (self.cargo.cancel_decision(rear, in_withdraw=ms.phase == "withdraw")
                        if self.baseline is not None else "cancelled")
            if decision == "recover" and getattr(self.hooks, "test_recovery_blocked", False) == "lower":
                # Plan D14 tests only (U20 c, lifted): the recovery refused before its lowering, the pallet left on
                # the forks for the manual lowering and ground verdict.
                cmds.begin_recovery(t)
                self.recovery_failed(t, "blocked:test_lower")
                stop = True
            elif decision == "recover":
                cmds.begin_recovery(t)
                self.transition("recover_lower", t)
            elif decision == "recovery_required":
                cmds.terminate("recovery_required", t, "recovery:" + ("trace_invalid" if not self.cargo.trace_valid
                                                                    else self.cargo.relation))
                stop = True
            elif self.baseline is not None and self.cargo.relation == "free":
                # plan D4b: empty forks end through the next preparation's start check; a loaded cancel keeps its
                # cargo where it stands (plan D5a: cargo_held -- Codex D4b impl round 1 P1-1)
                stop = self.finish_cancel(t, rear)
            else:
                cmds.cancelled(t)
                stop = True
        elif cmds.status == "resuming":
            rear = self.resume_step(t, rear, loaded, standing)
        return SimpleNamespace(requested_speed=0.0, obstacle_hold=obstacle_hold, stop=stop, rear=rear)

    def resume_step(self, t: float, rear, loaded: bool, standing: bool):
        """The resume's checks this tick (E5), by the resume table's rows (M-a0.5 part 2, section 8): standing
        first; a stop that began held keeps its hold (mode and episode) unless a pending release was due; a held
        realignment does not resume (R3x); a docking straight moved off since the stop retries the docking or does
        not resume (R11); a phase without a follower (lift, lower, settle) and a re-observation stand (R2a) resume
        as they are; otherwise the follower must rejoin (a copy updated once from here must not fail) and, where
        the permission acts, the path ahead must be clear and the sensors alive -- a free travel leg (R1, R2b, R10,
        R12) is replanned from here by its obstacle recovery, a held one (R3, R4n) or one without a recovery (R8,
        R13) does not resume; with the D5 check its own answer must allow the move. ``no_resume`` puts the mission
        back to paused (a new resume is needed); a wait stays resuming. Returns the control pose."""
        import copy

        ms, obstacle, trackers, cmds, options = self.ms, self.obstacle, self.trackers, self.commands, self.options
        slam, near, pocket = self.slam, self.near, self.pocket
        cmds.resume_check = check = {"time_s": t, "step": "stop_confirmed"}
        if not standing:
            return rear

        def refuse(reason):
            check["reason"] = reason
            check["refused"] = True  # kept with the check: later commands must not hide that this resume failed
            cmds.refuse_resume(t, reason)
            return rear

        def accept_hold_state():
            # A release the resume's own recovery made (a docking retry, a re-approach or backoff replan) is the
            # expected state from here on: the hold checks take its mode and episode as their reference.
            cmds.pause_holding = slam is not None and slam["tracker"].mode == "holding"
            cmds.pause_hold_count = self.hold_count()

        def finish():
            length = cmds.resumed(t)
            check["step"] = "running"
            if obstacle is not None and "live_retry_after_s" in obstacle:
                obstacle["live_retry_after_s"] += length  # E4: a deadline-type anchor moves by the pause
            monitor = self.hooks.cusp_monitor() if hasattr(self.hooks, "cusp_monitor") else None
            if monitor is not None:
                monitor.shift_time(length)
            self.scene_replan.shift_time(length)
            if self.scene_escape is not None and self.scene_escape.get("zero_since") is not None:
                # escape presteer plan D2-6 (Codex plan round 3 P2-2): the escape's 1 s zero wait does not count the
                # pause either
                self.scene_escape["zero_since"] += length
            if ms.phase in trackers:
                trackers[ms.phase].restart_speed_slew(0.0)  # from standing, not from the held cruise
            return rear

        check["step"] = "state_verified"
        if self.near_active():
            # M-b B5: a stop inside the near-field contract (an arbiter STOP; a pause is refused there) is not resumed
            # -- pausing near tracking (R4-R6) is not built; what follows is a recovery action.
            return refuse("no_resume:near_tracking")
        if self._lift_resume_mismatch():
            return refuse("state_verified:lift_mismatch")  # R7: the lift is not where the stop held it
        if self._raised_moving_phase():
            if self._raised_resume_moved(rear):
                return refuse("state_verified:raised_moved")  # plan 2.3: 0.01 m / 1 deg from where it stopped
            self._reset_stand_windows()
        holding_now = slam is not None and slam["tracker"].mode == "holding"
        if ms.phase == "clear_out" and slam is not None and not holding_now:
            self.recovery_failed(t, "clear_out:hold_released")  # plan D4b: the back-out moves in its hold only
            return rear
        if cmds.pause_holding and not cmds.pause_release_pending:
            if not holding_now:
                return refuse("state_verified:hold_state_mismatch")
            if self.hold_count() != cmds.pause_hold_count:
                return refuse("state_verified:hold_episode_changed")
        if ms.phase == "observe" and holding_now and self.realign_active():
            return refuse("no_resume:realign_held")  # R3x: no recovery runs held in a realignment
        request_ = self.scene_replan.request_
        if (request_ is not None and ms.phase in ("transport", "return_home")
                and request_["record"].get("phase") == ms.phase):
            # escape presteer plan D2-6 (Codex plan rounds 2-4): this phase's scene replan request owns the ticks after
            # the resume -- its states check the stop and the permission again -- so neither the docking retry (R11)
            # nor the path recheck's own recovery changes the path under it
            check["step"] = "scene_request"
            return finish()
        docking_ = slam["docking"] if slam is not None else {}
        recovering_ = obstacle is not None and obstacle.get("backoff", {}).get("phase") == ms.phase
        straight_row = (ms.phase == "transport" and holding_now and not docking_.get("reapproach")
                        and docking_.get("status") in ("armed", "done", "fallback") and not recovering_)
        if straight_row and cmds.stop_pose is not None:
            # R11: the docking straight was dry-run and swept from where the match ran; moved since the stop,
            # it is not that straight -- a D7c docking retry from here (its budget first), or no resume.
            dx_, dy_ = float(rear[0]) - cmds.stop_pose[0], float(rear[1]) - cmds.stop_pose[1]
            dyaw_ = math.atan2(math.sin(float(rear[2]) - cmds.stop_pose[2]), math.cos(float(rear[2]) - cmds.stop_pose[2]))
            if math.hypot(dx_, dy_) > PAUSE_MOVED_M or abs(dyaw_) > PAUSE_MOVED_RAD:
                if not options.d7_docking:
                    return refuse("no_resume:docking_moved")
                if sum(1 for r_ in self.state.get("docking_retries", []) if r_.get("counted")) >= 2:
                    return refuse("no_resume:docking_retry_budget")
                self.start_docking_retry(t, "resume", "docking_moved_while_paused")
                rear = self.hooks.slam_rear(t)  # the retry released the correction
                cmds.stop_pose = tuple(float(v) for v in rear)  # the re-approach starts here
                accept_hold_state()
                check["reason"] = "docking_retry"
                return rear
        retry_stand = near is not None and near.get("retry_stand") and ms.phase == "observe"
        if ms.phase == "clear_out" and self._recovery_install_gen != cmds.mission_gen:
            # Plan D4b: the back-out goes on from its path, the progress the follower made along it and the budget
            # (the hold kept -- checked before the general hold rows).
            path_ = self.paths.get("clear_out")
            remaining = None
            if path_ is not None and "clear_out" in trackers:
                poses_ = np.asarray(path_.poses, dtype=float)
                cum_ = np.concatenate(([0.0], np.cumsum(np.hypot(np.diff(poses_[:, 0]), np.diff(poses_[:, 1])))))
                done_ = float(path_.length_m) - float(trackers["clear_out"].remaining_to_goal_m())
                remaining = self._rest_from(poses_, cum_, done_, rear)
            if remaining is None or len(remaining) < 2:
                self.clear_out_arrived(t, rear)
            else:
                # The progress made plus the rest is the planned path; the way back onto it from where the truck
                # stands now is part of the path the permission checks (Codex D4b impl round 2 P2-2), and only what it
                # adds beyond the rest the follower had left is new travel for the budget (round 3: a stop between
                # samples is still on the path).
                here_ = tuple(float(v) for v in rear)
                join_ = float(math.hypot(remaining[0][0] - here_[0], remaining[0][1] - here_[1]))
                if join_ > 1e-3:
                    remaining = np.vstack((np.asarray([here_]), remaining))
                new_ = float(np.sum(np.hypot(np.diff(remaining[:, 0]), np.diff(remaining[:, 1]))))
                added_ = max(0.0, new_ - float(trackers["clear_out"].remaining_to_goal_m()))
                if self.clear_out_used_m + added_ > CLEAR_OUT_BUDGET_M + 1e-9:
                    self.recovery_failed(t, "clear_out:budget")
                    return rear
                if self._install_retreat(t, rear, remaining, "clear_out"):
                    self.clear_out_used_m += added_
            if cmds.status != "resuming":
                return rear
        if ms.phase in ("recover_lower", "recover_withdraw") and not self.cargo.trace_valid:
            self.recovery_failed(t, "trace_invalid")  # the evidence went while paused (Codex 6b impl P1-3)
            return rear
        if ms.phase == "recover_withdraw" and not (self.hooks.lift_position() < 0.012
                                                   and abs(self.hooks.pallet_z()) < 0.008):
            self.transition("recover_lower", t)  # not on the floor any more: lower again first
            cmds.resumed(t)
            return rear
        if ms.phase == "recover_withdraw" and self._recovery_install_gen != cmds.mission_gen:
            # Plan D4: the retrace made again from the depth now (the trace's placement does not move), once per
            # resume -- a resume that waits does not install it every tick (Codex 6b impl round 2 P2); it may end
            # here (already out) or refuse (blocked).
            self.install_recover_withdraw(t, rear)
            if cmds.status != "resuming":
                return rear
        if ms.phase in trackers and not retry_stand:
            check["step"] = "path_rechecked"
            probe = copy.deepcopy(trackers[ms.phase])
            rejoined = probe.update(rear, 0.0, options.dt).status != "failed"
            acting, docking_straight = self.permission_acting() if obstacle is not None else (False, False)
            pocket_row = bool(options.pocket_check and (
                ms.phase == "insert" or (ms.phase == "approach" and docking_straight)))
            held_observe = ms.phase == "observe" and holding_now  # R3
            free_leg = ms.phase in ("observe", "transport", "return_home") and not held_observe and not straight_row
            if self.observe_backoff is not None:
                free_leg = False  # plan 2026-10-26-observe-start-backoff B4: the backoff goes on or the resume waits
            blocked, silent, verified_m = None, False, None
            if obstacle is not None and acting and not straight_row:
                silent = not self.cusp_alive(t)
                leg_, dir_ = trackers[ms.phase].leg_ahead()
                check_ = obstacle["layer"].check_candidate(leg_, current_pose=tuple(float(v) for v in rear),
                                                           direction=dir_, loaded=loaded)
                blocked, verified_m = check_.blocked, check_.verified_m
            check.update(rejoined=rejoined, blocked=blocked, silent=silent, free_leg=free_leg)
            if silent:
                check["reason"] = "path_blocked:sensor_silent"
                return rear
            if not rejoined or blocked == "occupied":
                if not free_leg or obstacle is None:
                    return refuse("no_resume:" + ("rejoin_failed" if not rejoined else "path_blocked:occupied"))
                if t < cmds.resume_retry_s:
                    return rear  # a replan without a path waits a second (E5 (c))
                before_path = self.paths.get(ms.phase)
                out = self.blocked_replan(t, rear, 0.0, 0.0)
                rear = out.rear
                accept_hold_state()  # a release the recovery made (re-approach, backoff) is expected from here
                installed = self.paths.get(ms.phase)
                if installed is before_path:
                    cmds.resume_retry_s = t + 1.0
                    check["reason"] = "replan_waiting"
                    return rear
                if installed.status not in ("backoff", "escape"):
                    check["reason"] = "replanned"  # (a) a new path: rejoined and checked again next tick
                    return rear
                check["reason"] = "recovery_installed"  # (b) the backoff machinery drives it from here
            elif blocked is not None and obstacle["layer"].permission.config.stopping.speed_for(verified_m) <= 0.0:
                # Unknown or an edge so close that the permission would allow nothing: wait for evidence. Farther
                # out it resumes as a running leg drives -- up to the verified distance, the permission slowing it
                # (Isaac ma3b_p_tr: a carried pallet hides the floor ahead, standing never sees it, and a resume
                # waiting for the whole leg to be known waited 300 s).
                check["reason"] = f"path_blocked:{blocked}"
                return rear
            elif pocket_row:
                # R4n with D5: the depth check's own answer for the move from here.
                if pocket["check"] is None or pocket.get("await_still_frame"):
                    check["reason"] = "path_blocked:pocket_settle"
                    return rear
                lp_, wp_ = pocket["check"].limit(t, tuple(float(v) for v in rear), 0.0, 1,
                                                 trackers[ms.phase].config.cruise_speed_mps,
                                                 float(self.hooks.lift_position()))
                if lp_ <= 0.0:
                    check["reason"] = f"path_blocked:pocket:{wp_}"
                    return rear
        return finish()

    def near_active(self) -> bool:
        """The near-field contract applies this tick: a near tracker exists and the phase is one ``near_tick`` runs in
        (approach, insert)."""
        near = self.near
        return near is not None and near.get("tracker") is not None and self.ms.phase in ("approach", "insert")

    def release_slam(self, odom_from_base):
        """The one place the core releases a SLAM hold: applies the received correction and counts the frame change
        the targets list follows (M-a4). Returns the tracker's (position, yaw) jump."""
        # 4d-2b-2 (real truck): a pallet lifted in this hold keeps its last known pose in the hold's frame -- carried
        # into the map frame by this release, once (whichever release path ends the hold; the simulation reads nothing)
        move_ = (self.cargo.field_recovery and self._last_pose_hold is not None
                 and self._last_pose_hold[1] == self.slam_releases)
        before_ = self._applied_or_identity() if move_ else None
        jump = self.slam["tracker"].release(odom_from_base=odom_from_base)
        if move_:
            change_ = compose(self._applied_or_identity(), invert(before_))
            pid_ = self._last_pose_hold[0]  # kept with the mark: a deferred end release runs after the mission is gone
            if pid_ in self.targets.pallets:
                self.targets.move_last_pose(pid_, lambda p_: TargetPose(
                    *compose(change_, (float(p_.x_m), float(p_.y_m), float(p_.yaw_rad)))))
            self._last_pose_hold = None
        self.slam_releases += 1
        self.in_hold = False
        self.put_downs_in_hold.clear()  # the hold they were put down in is over (end_release read them first)
        return jump

    def _applied_or_identity(self) -> tuple:
        applied = self.slam["tracker"].applied
        return (0.0, 0.0, 0.0) if applied is None else tuple(float(v) for v in applied[0])

    def put_down_target(self, pallet_id: str, pose, **kwargs) -> bool:
        """TargetsBook.put_down, noting a put-down made under a SLAM hold (plan 2026-10-28-adoption-zone-check). The
        hold is the core's own record (hold_slam / release_slam), not the tracker's mode: no port is read in a tick."""
        if self.in_hold:
            self.put_downs_in_hold.add(pallet_id)
        return self.targets.put_down(pallet_id, pose, **kwargs)

    def refresh_targets(self) -> None:
        """M-a4 (plan D7): the targets list follows the mission each control tick, from what the core holds (no
        port call). The correction version counts the SLAM releases (every ``tracker.release`` the core makes, whatever event
        records it) -- the frame changes the core re-expresses its
        estimates across (while tracking, the correction moves with every scan and the map poses do not jump).
        The destination follows the core's current estimate of it (a docking match, a release's re-expression);
        the pallet takes its recognised estimate once seen, is carried from the lift to the lowering (no pose) and
        is put down where that estimate stands, which it then follows."""
        tb, ms, slam, pocket = self.targets, self.ms, self.slam, self.pocket
        mission = self.commands.mission
        if mission is None or mission.pallet_id not in tb.pallets or mission.destination_id not in tb.destinations:
            return
        if self.commands.adopted_id != self.commands.mission_id:
            # Not adopted (preparing, or a preparation that ended): what the core holds is the last mission's
            # (persistent console plan D2; Codex stage 2 design P1 and round 2 P1).
            return
        pid, did = mission.pallet_id, mission.destination_id
        tb.set_correction_version(self.slam_releases)
        scenario_ = self.options.scenario
        if slam is not None:
            scenario_ = slam.get("return_scenario", slam.get("transport_scenario", scenario_))
        site_ = scenario_.destination
        site_pose = TargetPose(float(site_.x_m), float(site_.y_m), float(site_.yaw_rad))
        tb.update_destination(did, site_pose)
        if ms.phase in ("recover_lower", "recover_withdraw", "clear_out"):
            return  # plan D4/D4b: the recovery puts the pallet back itself; no branch below applies
        if ms.phase in ("lift", "extract", "transport", "lower"):
            if tb.carried(pid) and self.cargo.field_recovery and self.in_hold:
                self._last_pose_hold = (pid, self.slam_releases)  # 4d-2b-2: its last pose is this hold's estimate
        elif ms.phase in ("withdraw", "settle", "return_home", "home_settle", "complete"):
            if tb.pallets[pid].state == "carried":
                self.put_down_target(pid, site_pose, uncertainty_m=RECOGNISED_MARGIN_M)  # plan D10
            elif tb.pallets[pid].state == "delivered":
                tb.update_pose(pid, site_pose, carry_put_down=True)  # this mission's own put-down, re-expressed
        elif pocket.get("planning_pickup") is not None:
            site_ = pocket["planning_pickup"]
            tb.update_pose(pid, TargetPose(float(site_.x_m), float(site_.y_m), float(site_.yaw_rad)),
                           basis=("operator_input" if self.state.get("planning_target_source") == "operator_input"
                                  else "recognised"),
                           uncertainty_m=RECOGNISED_MARGIN_M)  # the observation (or the operator) placed it (D10)

    def safety_state(self, t: float | None) -> dict:
        """The mission's safety state for the arbiter (plan E8, M-a0.5 section 4), from what the core already holds
        this tick; its only port read is the SLAM mode (served from the record in a replay, which runs it too).
        ``basis`` says what a value rests on. ``t`` None: before the first control tick (no work time yet)."""
        ms, state, slam, obstacle, near, cmds = self.ms, self.state, self.slam, self.obstacle, self.near, self.commands
        phase_ = ms.phase
        applied_ = state.get("applied_command")
        hold_ = "none"
        if slam is not None and slam["tracker"].mode == "holding":
            hold_ = ("docking" if phase_ == "transport" else phase_ if phase_ in ("approach", "insert") else "held")
        out = {
            "t": t,
            "mission": {"id": cmds.mission_id, "status": cmds.status, "generation": cmds.mission_gen,
                        "pallet_id": None if cmds.mission is None else cmds.mission.pallet_id,
                        "destination_id": None if cmds.mission is None else cmds.mission.destination_id,
                        "phase": phase_,
                        "phase_elapsed_s": (cmds.work_elapsed(ms.phase_started, t)
                                            if phase_ is not None and t is not None else None),
                        # the follower's distance left in this phase (None without one): U7's cancel at a leg's end
                        "remaining_m": self._remaining_m(phase_),
                        "resume": dict(cmds.resume_check) if cmds.resume_check else None,
                        "stop_seen_s": cmds.stop_seen_s, "not_stopped": cmds.not_stopped},
            "load": {"loaded": phase_ in ("lift", "extract", "transport", "lower"), "basis": "phase",
                     "lift_target_m": float(ms.lift_command)},
            "fork_in_pocket": {"value": phase_ in ("insert", "lift", "extract", "lower", "withdraw"), "basis": "phase"},
            "near": None if near is None else {
                "tracker_built": near.get("tracker") is not None,
                # M-b B7: the near-field contract applies now (the condition the core runs near_tick under);
                # tracker_built stays true after a normal near-field end.
                "active": self.near_active(),
                "stop_reason": getattr(near.get("stop_state"), "reason", None),
                "terminal": bool(getattr(near.get("stop_state"), "terminal", False)),
                "protect": near.get("protect") is not None},
            "frame": {"correction_version": None if obstacle is None else obstacle.get("version"), "hold": hold_,
                      "slam": slam is not None},
            "command": {"applied_speed_mps": None if applied_ is None else float(applied_[0]),
                        "steering_rad": None if applied_ is None else [float(v) for v in applied_[1]]},
            "blocked": {"cap": None if obstacle is None or obstacle.get("permission_cap") is None
                        else float(obstacle["permission_cap"][1]),
                        "reason": None if self.last_permission is None else self.last_permission[1]},
        }
        if self.baseline is not None:
            # A live session (persistent console plan D5a): what the forks are in is the session's cargo state, kept
            # across a mission's end; a batch run's record stays as it was (the replay compares it).
            fields_ = self.cargo.safety_fields()
            out["load"] = {**fields_["load"], "lift_target_m": float(ms.lift_command)}
            out["fork_in_pocket"] = fields_["fork_in_pocket"]
            if self.cargo.field_recovery and self.cargo.relation == "carrying":
                # 4d-2b-2: no loaded teleop on the real truck, a hold's included (an exception to audit 3a's teleop
                # without SLAM; looked at again with the core-assisted recovery, decision A)
                out["teleop_refused"] = "real_loaded"
        if cmds.adopted_id is None and self.baseline is not None:
            # A live mission ended (the batch run's mission is always the adopted one): the forks in a pocket refuse
            # a submit and teleop until the recovery; the load held refuses a submit until the cargo submit (6c).
            # The key only when it holds, so a batch run's safety record is as it was.
            refusal_ = self.cargo.submit_refusal()
            if refusal_ is not None:
                out[refusal_] = True

            report_ = self.recovery_report()
            if report_ is not None:
                out["recovery"] = report_  # plan D14: the recovery stage the teleop policy reads
        return out

    def release_gate(self, t: float, rear, waiting: bool = False) -> SimpleNamespace:
        """At each control tick's start: a pending SLAM release waits for the truck to stand (10 s at most), then
        releases and re-reads the control pose; SLAM warming up holds the follower. Returns ``releasing``,
        ``warming`` and ``rear``. ``waiting`` (the real loop's SLAM stale wait, refusal bundle 1 plan 2.4): nothing is
        released -- no deferred end release, scheduled release or stop replan release -- while the release watchdog
        keeps running."""
        slam, hooks = self.slam, self.hooks
        require, slam_release, slam_rear = hooks.require, self.slam_release, hooks.slam_rear
        if (self.commands.status == "recovering" and self.ms.phase in ("recover_lower", "recover_withdraw")
                and not self.cargo.trace_valid):
            # Plan D4: the evidence went after the retrace was installed -- ended at the tick's start, before the
            # follower and the command run (Codex 6b impl round 2 P1).
            self.recovery_failed(t, "trace_invalid")
        if self.end_release_due is not None and slam is not None:
            # A live mission's end release, waiting for the truck to stand (plan D1 step 4).
            if slam["tracker"].mode != "holding" or not self.cargo.release_allowed():
                # gone already, or the forks' state no longer allows it (a pallet check failed since the reservation:
                # unknown keeps the hold, plan D5a, Codex impl round 1 P2)
                self.end_release_due = None
            elif slam["stop_now"] and not waiting:
                self.end_release(t, deferred=True)
                rear = slam_rear(t)
        releasing = slam is not None and slam.get("pending_release") is not None
        if releasing and self.ms.phase == "settle" and self._raised_settle_on():
            # plan 2.4: the raised settle released its hold once down; the lift must still be down when it fires
            measured_ = float(hooks.lift_position())
            if not (self._real_lift_down(measured_) if self._real_vehicle()
                    else abs(measured_) <= self.SETTLE_DOWN_M):
                self._raised_fail(t, "settle_lift_rose", measured_)
        if releasing:
            waited = self.commands.work_elapsed(slam["release_wait_from"], t)
            require(waited < 10.0, f"slam_release_no_stop after {waited:.1f} s")
            if slam["stop_now"] and not waiting:
                slam_release(t)
                releasing = False
                rear = slam_rear(t)  # the released estimate, this very tick
                hooks.set_rear(rear)  # the runner's closures read its rear (Codex slice-3 P2)
                slam["control"][-1][1:4] = rear.tolist()
        sn_ = self.stop_need
        if (sn_ is not None and sn_.get("kind", "stop") == "stop" and not sn_.get("b") and slam is not None
                and not releasing and not waiting and sn_["released"] is None
                and slam["tracker"].mode == "holding" and slam.get("pending_release") is None
                and self.release_replan_needed is None and self.pending is None and self.grid_need is None
                and self._stop_need_owned(t)):
            # transport plan PR-b 4+0 (Codex PR-b round 14 P1, rounds 15-17): the stop replan's own release of the hold
            # near the goal -- standing (the stop detector and the speed bound), owned, inside its limit; never a
            # pending release, so slam_release() runs no second replan for it. The released pose goes out this tick.
            self._stop_need_deadline(t)
            if self._stop_standing():
                jump_m, jump_rad = self.release_slam(hooks.slam_odom_base())
                event_ = {"phase": self.ms.phase, "time_s": t, "event": "release", "reason": "stop_replan",
                          "jump_m": jump_m, "jump_rad": jump_rad}
                slam["holds"].append(event_)
                sn_["released"] = event_
                rear = slam_rear(t)
                hooks.set_rear(rear)
                slam["control"][-1][1:4] = rear.tolist()
        warming = slam is not None and not slam_may_drive(slam)
        return SimpleNamespace(releasing=releasing, warming=warming, rear=rear)

    def _clearing_scans(self) -> dict:
        """The newest scan stamp of each obstacle sensor that may clear cells (restart confirmation, R1)."""
        layer = self.obstacle["layer"]
        if self.obstacle.get("layer_worker"):
            # with a layer worker (real-time plan 5.28 D3) the scans the installed refresh checked: a scan received but
            # not yet installed has not been checked, so it may not count as a clearing scan (Codex 5.28 round 1 P1-2)
            # (keyed on the obstacle dict: a recorded run's layer is a recording proxy, where a read is recorded)
            return {sensor.name: float(layer.checked_scan_s.get(sensor.name, -math.inf))
                    for sensor in layer.sensors if sensor.may_clear}
        return {sensor.name: float(layer.last_scan_s.get(sensor.name, -math.inf))
                for sensor in layer.sensors if sensor.may_clear}

    def _restart_gate(self, t: float, allowed: float, why: str):
        """(allowed, why, gate_only) through this leg's restart confirmation (R1), its record kept in the obstacle
        state."""
        from forklift_core.control.restart_confirm import RestartConfirm

        gate = self.__dict__.get("_restart_confirm")
        if gate is None:
            gate = self._restart_confirm = RestartConfirm(int(self.options.restart_confirm_scans))
        key = (self.ms.phase, id(self.trackers.get(self.ms.phase)))
        out = gate.step(key, allowed, why, self._clearing_scans())
        self.obstacle["restart_confirm"] = gate.record()
        return out.allowed_mps, out.why, out.gate_only

    LOW_CLEARANCE_PHASES = ("observe", "approach", "insert", "extract", "transport", "withdraw", "return_home",
                            "recover_withdraw", "clear_out")

    def low_clearance_tick(self, t: float, rear, kappa: float, requested_speed: float, loaded: bool) -> None:
        """The low-clearance guard (docs/plans/2026-10-25-low-clearance-guard.md, stage 1): the props below the LiDAR
        plane along the stop arc of the estimated pose, each check held to the leg's planned clearance the same distance
        ahead; the cap is applied after the wheel-speed slew in assemble_command. Off (and a record from before the
        option): nothing is read and no cap is set."""
        options, state = self.options, self.state
        if getattr(options, "low_clearance_guard", "off") != "on":
            return
        from forklift_core.control.drive_permission import StoppingModel
        from forklift_core.control.low_clearance import LegClearance, LowClearanceConfig, guard_cap, low_props

        ms, trackers, geometry, obstacle = self.ms, self.trackers, self.geometry, self.obstacle
        self._low_clearance_cap = None  # (t, cap) -- not in state: state is the run record
        tracker_ = trackers.get(ms.phase)
        if ms.phase not in self.LOW_CLEARANCE_PHASES or tracker_ is None:
            return
        guard = state.setdefault("low_clearance", {
            "config": {"margin_m": float(options.low_clearance_margin_m),
                       "deviation_m": float(options.low_clearance_deviation_m)},
            "capped_ticks": {}, "zero_ticks": {}, "min_clearance_m": {}, "holds": [], "legs": [],
        })
        cache = self.__dict__.setdefault("_low_clearance_legs", {})
        shape = geometry.loaded_footprint if loaded else options.low_clearance_unloaded_shape
        key = (id(tracker_), bool(loaded))
        leg = cache.get(key)
        if leg is None:
            poses = tracker_.path_arrays()[0]
            length = float(np.sum(np.hypot(np.diff(poses[:, 0]), np.diff(poses[:, 1])))) if len(poses) > 1 else 0.0
            slot_from = None
            if ms.phase == "withdraw":
                slot_from = 0.0
            elif ms.phase == "transport" and not (
                    (obstacle is not None and obstacle.get("backoff", {}).get("phase") == "transport")
                    or (self.slam is not None and self.slam.get("docking", {}).get("reapproach"))):
                # the delivery straight is the slot stage's -- only on a tracker that runs to the planned transport's
                # end (arm_docking's prefix stops before it; Codex round 4 P2-2), never a backoff or an escape
                # (Codex round 5 P2) nor a docking re-approach (planned on the search props, Codex round 6 P2), which
                # replace paths["transport"] too
                # A tracker on the planned transport path, or on its start (arm_docking's prefix, D7's second-round
                # prefix of the delivery straight): the slot boundary of that path, in its own length (Codex round 7
                # P2: the second-round prefix lies wholly on the straight).
                full_ = self.paths.get("transport")
                full_poses_ = None if full_ is None else np.asarray(getattr(full_, "poses", full_), dtype=float)
                if full_ is not None and full_ is getattr(self, "_delivery_straight_path", None):
                    # D7's delivery straight and its second-round prefix: all of it the slot stage, whatever length the
                    # corrected goal gave it (Codex round 8 P2)
                    slot_from = 0.0
                elif full_poses_ is not None and full_poses_.ndim == 2 and len(full_poses_):
                    full_length_ = float(np.sum(np.hypot(np.diff(full_poses_[:, 0]), np.diff(full_poses_[:, 1]))))
                    if np.allclose(full_poses_[0], poses[0], atol=1e-6):
                        slot_from = max(0.0, full_length_ - float(geometry.delivery_straight_m))
                    elif np.allclose(full_poses_[-1], poses[-1], atol=1e-6):
                        slot_from = max(0.0, length - float(geometry.delivery_straight_m))
            plane = float(getattr(geometry, "lidar_plane_m", 1.05))
            slot_props_ = low_props(options.scenario, "slot", plane)
            slot_to = None
            backed_ = self.paths.get("return_home") if ms.phase == "return_home" else None
            backoff_ = getattr(backed_, "start_backoff", None)
            if (backoff_ is not None and backoff_.get("status") == "prefix" and len(backed_.poses) == len(poses)
                    and np.allclose(np.asarray(backed_.poses, dtype=float), poses, atol=1e-9)):
                # plan 2026-10-27-return-start-withdraw-extension R5: the start backoff of the return this tracker
                # follows (no other tracker -- an escape keeps paths["return_home"] and installs its own) is the slot
                # stage, against the slot props as the backoff checked them (moved with the destination)
                slot_to = float(backoff_["length_m"])
                world_ = self.slam.get("return_scenario", self.slam.get("transport_scenario", options.scenario)) \
                    if self.slam is not None else options.scenario
                slot_props_ = [p_.rectangle for p_ in moved_slot_props(options.scenario.destination, world_)
                               if p_.asset.height_m <= plane]
            leg = LegClearance(poses, shape, search_props=low_props(options.scenario, "search", plane),
                               slot_props=slot_props_, slot_from_m=slot_from, slot_to_m=slot_to)
            cache.clear()  # one leg at a time: the tracker being followed
            cache[key] = leg
            guard["legs"].append({"t": float(t), "phase": ms.phase, "length_m": leg.length_m, "slot_from_m": slot_from,
                                  **({} if slot_to is None else {"slot_to_m": slot_to}),
                                  "min_planned_m": _finite_or_none(float(np.min(leg.c)) if len(leg.c) else None)})
        cfg = LowClearanceConfig(margin_m=float(options.low_clearance_margin_m),
                                 deviation_m=float(options.low_clearance_deviation_m))
        stopping = (obstacle["layer"].permission.config.stopping if obstacle is not None
                    else StoppingModel(0.15, 1.5, 0.05))
        tcfg = tracker_.config
        end_allowance = tcfg.overshoot_tolerance_m if tcfg.overshoot_tolerance_m is not None else tcfg.position_tolerance_m
        # The arc of the motion the truck has (Codex round 4 P2-1): a truck still rolling stops the way it rolls, at
        # the largest of the speeds it has or is asked for.
        has_speed_ = (getattr(self.hooks, "safety_speed", None) is not None
                      or getattr(self.hooks, "truth_speed", None) is not None)
        # 4d-1: the real truck has no speed-less fallback (a missing hook raises in safety_speed)
        speed_ = self.safety_speed() if (has_speed_ or self._real_vehicle()) else SafetySpeed.exact(0.0)
        commanded = float(state.get("command_speed", 0.0))
        speed_cap = max(abs(float(requested_speed)), abs(commanded), speed_.bound_mps)
        # 4d-1: an invalid speed, or moving in a direction it cannot tell, stops the wheels this tick (real truck only;
        # the guard below still runs for its record, on the first possible direction)
        unsure_stop_ = self._speed_hold(speed_) or (len(speed_.directions) == 2
                                                     and not speed_.standing(self.STANDING_MPS))
        if speed_.bound_mps > 0.01:
            direction = speed_.directions[0]
        elif abs(commanded) > 1e-6:
            direction = 1 if commanded > 0 else -1
        elif requested_speed != 0.0:
            direction = 1 if requested_speed > 0 else -1
        else:
            direction = int(tracker_.leg_ahead()[1]) or 1
        out = guard_cap(tuple(float(v) for v in rear), float(kappa), direction, speed_cap, shape, leg,
                        progress_m=tracker_.progress_m(), leg_remaining_m=tracker_.leg_remaining_m(),
                        end_allowance_m=float(end_allowance), stopping=stopping, config=cfg)
        from forklift_core.control.low_clearance import shape_clearance

        now_ = shape_clearance(tuple(float(v) for v in rear), shape, leg.props_at(tracker_.progress_m()))
        low_ = guard["min_clearance_m"]
        if math.isfinite(now_):
            low_[ms.phase] = min(low_.get(ms.phase, float(now_)), float(now_))
        if math.isfinite(out.allowed_mps):
            self._low_clearance_cap = (t, float(out.allowed_mps))
            if out.allowed_mps < speed_cap:
                guard["capped_ticks"][ms.phase] = guard["capped_ticks"].get(ms.phase, 0) + 1
            if out.allowed_mps == 0.0:
                guard["zero_ticks"][ms.phase] = guard["zero_ticks"].get(ms.phase, 0) + 1
                holds = guard["holds"]
                if not holds or holds[-1]["phase"] != ms.phase or t - holds[-1]["last_s"] > 0.5:
                    if len(holds) < 50:
                        holds.append({"since_s": float(t), "last_s": float(t), "phase": ms.phase,
                                      "lower_bound_m": _finite_or_none(out.lower_bound_m),
                                      "threshold_m": _finite_or_none(out.threshold_m),
                                      "clearance_now_m": _finite_or_none(now_)})
                else:
                    holds[-1]["last_s"] = float(t)
        if unsure_stop_:
            self._low_clearance_cap = (t, 0.0)
            guard["zero_ticks"][ms.phase] = guard["zero_ticks"].get(ms.phase, 0) + 1

    @property
    def kinematics(self):
        """The vehicle kinematics (sim-to-real 4a', docs/design/2026-11-11-p04a-kinematics-and-command.md D1/D2):
        ``options.kinematics`` when given (the real entry point's), else the simulation's Ackermann on the drive
        geometry -- today's arithmetic, made here so no setup snapshot or recorded state holds it."""
        if self._kinematics is None:
            given = getattr(self.options, "kinematics", None)
            self._kinematics = given if given is not None else AckermannKinematics(
                self.options.drive_geometry, lambda: self.settings["steering_command_rate_rad_s"])
        return self._kinematics

    # --- plan 2026-12-10-sim-real-defects 3.1: the steering play inverse (option steer_play_learn) ----------------
    STEER_PLAY_PHASES = ("observe", "approach", "transport", "return_home")  # path following; never the pocket phases
    # ... but the approach's docking straight and the insert where the docking follows the SLAM (``_real_play_applies``)

    @property
    def steer_play(self) -> SteeringPlayLearner | None:
        """The learner when ``options.steer_play_learn`` is on (made on first use), else None. Kept for the run: the
        truck's own play."""
        if getattr(self.options, "steer_play_learn", "off") != "on":
            return None
        if getattr(self, "_steer_play", None) is None:
            self._steer_play = SteeringPlayLearner(float(self.options.drive_geometry.wheelbase_m),
                                                   STEERING_BACKLASH_RAD / 2.0)
        return self._steer_play

    def steer_play_observe(self, ds_m: float, dyaw_rad: float) -> None:
        """The step since the last tick: signed encoder travel and the heading change from a source that sees the
        wheels (the runner's gyro heading), before this tick's assembly."""
        if self.steer_play is not None:
            self.steer_play.observe(ds_m, dyaw_rad)

    def steer_play_target(self, steering_target, motor_measured):
        """The motor target for a steering target (a TELEOP tick's): unchanged when off."""
        if self.steer_play is None:
            return np.asarray(steering_target, dtype=float)
        return self.steer_play.target(steering_target, motor_measured, self.options.drive_geometry.max_steering_rad)

    def steer_play_preview(self, steering_target, motor_measured):
        """What ``steer_play_target`` would command, nothing changed (the TELEOP creep's steering error)."""
        if self.steer_play is None:
            return np.asarray(steering_target, dtype=float)
        return self.steer_play.preview(steering_target, motor_measured, self.options.drive_geometry.max_steering_rad)

    def _steer_play_applies(self, insert: bool = False) -> bool:
        near = self.near
        replan = getattr(self, "scene_replan", None)
        return ((self.ms.phase in self.STEER_PLAY_PHASES or (insert and self.ms.phase == "insert"))
                and not (near is not None and near.get("tracker") is not None)
                and getattr(self, "scene_escape", None) is None
                # a scene replan's standing presteer settles on the nominal angle (Codex fix round 5 P2)
                and not (replan is not None and replan.active()))

    def _real_play_target(self, t, play, target_steering, actual_steering, requested_speed: float, held_: bool):
        """The real play compensation's tick: on path following outside the pocket check, while on with the contact side
        known, the motor target goes past the wheel target by the half (D2a, D4). The model is fed once per STATE on
        the STATE path (``odom_history.odometry_step``: one place judges a reading and re-references, Codex PR-1b r1);
        the gate is ``real_play_gate``'s."""
        q = float(np.asarray(actual_steering, dtype=float)[0])  # the model is fed on the STATE path (odometry_step)
        self._play_presteer_t = None  # set again below on a presteer tick only
        self.steer_asked = None
        if held_ or not math.isfinite(q) or not self._real_play_applies():
            return target_steering
        if self.ms.phase == "insert":
            # between the pocket's walls no standing turn: a side lost there goes on with the bare target until the
            # steering shows it again (lead 2026-12-17); it was found on the docking straight
            if play.active and not play.contact_known and requested_speed != 0.0:
                key = (self.commands.mission_id, float(self.ms.phase_started))
                if getattr(self, "_play_unknown_warned", None) != key:
                    self._play_unknown_warned = key
                    self.hooks.warn(t, "play_side_unknown", {"phase": self.ms.phase, "motor_rad": q})
            return self._real_play_motor(t, play, target_steering, q)
        # docs/plans/2026-12-11-real-blocked-escape.md section 8 (Codex r5 P2): the backoff's standing steer (its request
        # zeroed) learns an unknown contact side with the same presteer first -- a turn to the prefix shorter than the
        # play would never show it
        if requested_speed != 0.0 or getattr(self, "standing_steer_t", None) == t:
            fresh = play.presteer_started() is False
            pre = play.presteer_target(q)
            if pre is not None:
                # D2b: the contact side unknown -- no translation; the motor turns one full play one way standing
                if fresh:
                    self.hooks.warn(t, "play_presteer", {"from_rad": q, "target_rad": pre, "phase": self.ms.phase})
                self._play_presteer_t = t
                return np.array([pre])
            if play.outside_auto(q):
                # the wheels turned in standing to a target inside the AUTO angles (Codex PR-2a r1-r2)
                self._play_presteer_t = t
                target = play.settle_target(float(np.asarray(target_steering, dtype=float)[0]))
                return np.array([play.motor_target(target, q)])
        return self._real_play_motor(t, play, target_steering, q)

    def _real_play_motor(self, t: float, play, target_steering, q: float):
        """The motor's target for the wheels' (steering-map angles), kept with it for the tick's record
        (``steer_asked``; None on a held tick, docs/plans/2026-12-22-operating-link-play.md 2a)."""
        target = float(np.asarray(target_steering, dtype=float)[0])
        motor = play.motor_target(target, q)
        self.steer_asked = {"t": t, "target_rad": target, "motor_rad": float(motor),
                            "moves": float(motor) != q, "q_rad": q}
        return np.array([motor])

    def real_play_gate(self, t: float, requested_speed: float) -> bool:
        """The partial-use gate (lead 2026-12-12), asked by the real loop before the tick's drive permission so the
        permission reads the new segment's setting: at a confirmed standing start (the vehicle side's ``play_standing``:
        encoders still, no motion frame outstanding; without the hook it never moves, Codex PR-1a r1) the segment's
        direction and load set it; a condition not measured runs as before, with one warning. True: the request needs
        another condition than the gate holds and the standstill is not yet confirmed -- the loop holds the wheels at
        zero until it is, so no first DRIVE of a new direction or load inherits the old setting (Codex PR-1b r1 P2)."""
        play = getattr(self.kinematics, "play", None)
        if play is None or requested_speed == 0.0 or getattr(play, "everywhere", False):
            return False  # the measured table (``link_play``) knows no segment: nothing to wait for
        direction, loaded = (1 if requested_speed > 0 else -1), bool(self.hooks.loaded())
        standing = getattr(self.hooks, "play_standing", None)
        if standing is None or not standing():
            return play.condition != condition_of(direction, loaded)
        n = len(play.warnings)
        play.segment(direction=direction, loaded=loaded)
        for w in play.warnings[n:]:
            self.hooks.warn(t, "play_compensation_off", {"condition": w["condition"], "phase": self.ms.phase})
        return False

    def _real_play_applies(self) -> bool:
        """Path following outside the pocket check (D4) -- and, where the docking follows the SLAM to its end, its
        straight and the insert too: steered there through the bare play, an exact entry still left the tips 24 mm off
        (docs/plans/2026-12-17-insert-follow-slam.md). The measured table: everywhere but a scene replan's standing
        presteer (docs/plans/2026-12-22-operating-link-play.md)."""
        if getattr(getattr(self.kinematics, "play", None), "everywhere", False):
            replan = getattr(self, "scene_replan", None)
            return not (replan is not None and replan.active())
        follows = self.ms.phase in ("approach", "insert") and self.docking_follows_slam()
        if not self._steer_play_applies(insert=follows):
            return False
        if follows:
            return True
        docking = self.permission_acting()[1] if self.obstacle is not None else False
        return not self.pocket_phase_active(docking)

    def steer_play_record(self) -> dict | None:
        return None if self.steer_play is None else self.steer_play.record()

    def _real_vehicle(self) -> bool:
        return bool(getattr(self.options, "real_vehicle", False))

    def _truth(self, name: str):
        """A simulation-truth hook read on a SLAM-off fallback branch (truth audit: FALLBACK). The real truck never
        reads truth (sim-to-real 4d-1): it raises TruthAccessViolation; the simulation calls the hook as before."""
        if self._real_vehicle():
            raise TruthAccessViolation(name)
        return getattr(self.hooks, name)()

    LIFT_REACH_M = 0.005  # 4d-2b-1: the lift is at its target within this (and a confirmation holds only while so)
    LIFT_REACH_LIMIT_S = 10.0  # 4d-2b-1: the motion stage's limit once the timed ramp is over
    # PROVISIONAL (lead 2026-12-23): the most the lift may be held in one stage, in all, by waits for a fresh SLAM pose.
    # They are taken off the reach limit: the lift stood on the loop's order (UBAI 1166550 / 1166552: 38 % and 58 % of the
    # stage, the lift at its usual 18 mm/s between them, both ended as if it had not reached)
    LIFT_STALE_LIMIT_S = 30.0

    def lift_stale_tick(self, t: float, held: bool) -> None:
        """The loop, once a tick after its output: whether this tick was held by a stale SLAM pose (wheels and lift).
        Kept for the stage running now."""
        kept = getattr(self, "_lift_stale", None)
        if kept is None or kept["stage"] != self.ms.phase_started:
            kept = self._lift_stale = {"stage": self.ms.phase_started, "spans": [], "from": None}
        if kept["from"] is not None:
            spans = kept["spans"]
            if spans and spans[-1][1] == kept["from"]:
                spans[-1][1] = float(t)
            else:
                spans.append([kept["from"], float(t)])
        kept["from"] = float(t) if held else None

    def _lift_over(self, since: float, t: float, limit_s: float) -> str | None:
        """``"timeout"``: the lift had ``limit_s`` to move since ``since`` and is not there; ``"slam_stale"``: it was
        held longer than ``LIFT_STALE_LIMIT_S`` in all since the stage began for want of a fresh SLAM pose. None: it
        may go on."""
        if self.lift_held_s(self.ms.phase_started, t) > self.LIFT_STALE_LIMIT_S:
            return "slam_stale"
        return "timeout" if self.commands.work_elapsed(since, t) - self.lift_held_s(since, t) > limit_s else None

    def lift_held_s(self, since: float, t: float) -> float:
        """The work time in [since, t] of this stage the lift was held for the SLAM, up to now: what the last tick
        said holds until this one (Codex r1 P2-3)."""
        kept = getattr(self, "_lift_stale", None)
        if kept is None or kept["stage"] != self.ms.phase_started:
            return 0.0
        spans = kept["spans"] if kept["from"] is None else [*kept["spans"], [kept["from"], float(t)]]
        work = self.commands.work_elapsed
        return work(since, t) - work(since, t, spans) if spans else 0.0

    # refusal bundle 4 item 3: a raise standing still within LIFT_RESIDUAL_STILL_M over LIFT_RESIDUAL_STILL_S of
    # observed STATEs, above the floor band and away from its target, is the residual mode (a warning and the operator
    # check at that height). Its own names: the raised stages' LIFT_STILL_S (0.2 s) is another rule (Codex r4 P2-1).
    LIFT_RESIDUAL_STILL_M = 0.002
    LIFT_RESIDUAL_STILL_S = 1.0
    LIFT_SAMPLE_GAP_S = 0.1  # two read STATEs farther apart than this (receipt): the stretch between was not observed
    LIFT_FLOOR_BAND_M = 0.012

    def _operator_key(self, kind: str, t: float | None = None) -> tuple:
        ms, cmds = self.ms, self.commands
        key = (kind, cmds.mission_id, cmds.mission_gen, ms.phase, float(ms.phase_started))
        if kind == "lifted" and t is not None:
            return key + (self._lift_mode(t),)  # bundle 4 item 3: the mode and the accepted height
        return key

    @property
    def lift_accepted_m(self):
        """Refusal bundle 4 item 3: the residual height the operator confirmed for the load on the forks now (the
        cargo's, cleared when the forks are empty), or None."""
        acc = getattr(self.cargo, "lift_accepted", None)
        return None if acc is None else float(acc["measured_m"])

    def _lift_read(self):
        """The measured lift (value, receipt s, delay bound s, usable, low, high): the assembly's ``lift_sample()`` --
        its newest STATE's receipt and delay bound on the loop's clock, its acquisition freshness and the extremes of
        every STATE received within LIFT_SAMPLE_GAP_S up to it (Codex r5 P2-1: one read carries several STATEs) --
        else the height alone (no receipt: the target mode only, never a residual stand)."""
        sample = getattr(self.hooks, "lift_sample", None)
        if sample is None:
            v = float(self.hooks.lift_position())
            return v, None, None, math.isfinite(v), v, v
        v, rx, delay, fresh, lo, hi = sample()
        v, lo, hi = float(v), float(lo), float(hi)
        rx = None if rx is None else float(rx)
        delay = None if delay is None or not math.isfinite(float(delay)) else float(delay)
        usable = bool(fresh) and math.isfinite(v) and math.isfinite(lo) and math.isfinite(hi)
        return v, rx, delay, usable, lo, hi

    def _lift_mode(self, t: float):
        """Refusal bundle 4 item 3, the raise on the real truck, judged once per tick: ``("target",)`` within
        LIFT_REACH_M of the target, ``("residual", accepted mm)`` standing still above the floor band away from the
        target, else None (moving, at the floor, or a stale reading). The stand is observed, not inferred (Codex r4
        P2-2): distinct STATEs by receipt, none LIFT_SAMPLE_GAP_S after the one before, every STATE received (each
        read's extremes, Codex r5 P2-1) within LIFT_RESIDUAL_STILL_M, from the oldest one's receipt to the newest one's earliest acquisition (its receipt less
        its delay bound) at least LIFT_RESIDUAL_STILL_S. A reading without a receipt or a delay bound is never a stand.
        The accepted height is the stand's first; a stand more than LIFT_REACH_M from it is a new one."""
        op, ms, cmds = self._operator, self.ms, self.commands
        memo = op.get("lift_memo")
        if memo is not None and memo[0] == float(t):
            return memo[1]
        v, rx, delay, usable, lo, hi = self._lift_read()
        target = self._carry_target_m()  # 17-a: a raised plan's carry, else lift_target_m
        plan_ = self._raised_plan()
        # 17-a (Codex plan r2 P1-2): above the pick height's band -- forks left at a raised pick's height are no stand
        band_ = self.LIFT_FLOOR_BAND_M + (0.0 if plan_ is None else float(plan_.pick_command_m))
        key = (cmds.mission_id, cmds.mission_gen, ms.phase, float(ms.phase_started))
        st = op.get("lift_stand")
        if st is None or st["key"] != key:
            st = op["lift_stand"] = {"key": key, "samples": [], "accepted": None, "noted": set()}
        mode, drive_ = None, self._lift_drive()
        if drive_ is not None:
            # lift by drive time: the drive's end is the stand, short or not -- the estimate is no evidence against it
            if v == v and drive_.done(self.lift_goal_m, 1):
                st["accepted"] = v
                mode = ("target",) if abs(v - target) <= self.LIFT_REACH_M else ("residual", int(round(v * 1000.0)))
        elif not usable:
            st["samples"] = []
        else:
            if abs(v - target) <= self.LIFT_REACH_M:
                mode = ("target",)
            s_ = st["samples"]
            if rx is None or delay is None:
                s_.clear()  # no receipt or delay bound: never a residual stand
            else:
                if s_ and rx - s_[-1][0] > self.LIFT_SAMPLE_GAP_S + 1e-9:
                    s_.clear()  # an unobserved stretch breaks the stand
                if not s_ or s_[-1][0] != rx:
                    s_.append((rx, lo, hi, rx - delay))  # (receipt, the read's low, high, earliest acquisition)
                if max(x[2] for x in s_) - min(x[1] for x in s_) > self.LIFT_RESIDUAL_STILL_M:
                    s_[:] = [s_[-1]] if s_[-1][2] - s_[-1][1] <= self.LIFT_RESIDUAL_STILL_M else []
                while len(s_) >= 2 and s_[-1][3] - s_[1][0] >= self.LIFT_RESIDUAL_STILL_S - 1e-9:
                    s_.pop(0)
            if (mode is None and s_ and min(x[1] for x in s_) > band_  # the whole stand (r6 P3)
                    and s_[-1][3] - s_[0][0] >= self.LIFT_RESIDUAL_STILL_S - 1e-9):
                acc = st["accepted"]
                if acc is None or abs(v - acc) > self.LIFT_REACH_M:
                    acc = st["accepted"] = v
                mode = ("residual", int(round(acc * 1000.0)))
        op["lift_memo"] = (float(t), mode)
        return mode

    def _lift_residual_note(self, t: float, mode) -> None:
        """Once per accepted height: the warning row (screen and record) and the mission state's row."""
        st = self._operator["lift_stand"]
        if mode[1] in st["noted"]:
            return
        st["noted"].add(mode[1])
        target = self._carry_target_m()
        acc = float(st["accepted"])
        row = {"measured_m": acc, "target_m": target, "residual_m": acc - target,
               "note": "an accepted height more than 10 mm from the carry height turns the inside-free gate off"}
        self.state.setdefault("lift_target_residual", []).append({"time_s": float(t), **row})
        warn_ = getattr(self.hooks, "warn", None)
        if warn_ is not None:
            warn_(t, "lift_target_residual", row, key=("lift", mode[1]))

    def _lift_accept(self, t: float, mode) -> None:
        """The operator confirmed the raise: in the residual mode its accepted height is kept (the mission's
        ``lift_accepted`` and ``lift_accepted_m`` for a later loaded wait); at the target, none."""
        if mode is None or mode[0] != "residual":
            self.cargo.lift_accepted = None
            return
        acc = float(self._operator["lift_stand"]["accepted"])
        row = {"time_s": float(t), "measured_m": acc, "target_m": self._carry_target_m(),
               "mission_id": self.commands.mission_id, "pallet_id": self.cargo.pallet_id}
        self.cargo.lift_accepted = dict(row)  # the load's, handed to a loaded restart (Codex r4 P2-3)
        self.state["lift_accepted"] = row

    lift_goal_m = 0.0

    def _lift_drive(self):
        """The assembly's lift without an encoder (``hooks.lift_drive()``), None while the lift is measured."""
        drive_ = getattr(self.hooks, "lift_drive", None)
        return None if drive_ is None else drive_()

    def _lift_drive_extra_s(self) -> float:
        drive_ = self._lift_drive()
        return 0.0 if drive_ is None else float(drive_.limit_s())

    def _operator_reached(self, kind: str, t: float | None = None) -> bool:
        """The precondition of the real truck's operator check ``kind`` (4d-2b-1): ``lifted`` the lift at its target,
        ``settled`` the forks down, ``withdrawn`` the forks down and standing -- standing as the SLAM-off standing reads
        it (4d-1): the measured stand when a SLAM hold runs; the encoder bound alone never falls under STANDING_MPS
        once the STATE's age is past ~8 ms (HIL full transport 2026-12-06: the check never asked, the run stood in
        settle)."""
        drive_ = self._lift_drive()
        if drive_ is not None and kind in ("lifted", "settled"):
            # lift by drive time: the question opens when the drive is over and its output off, whatever the estimate
            # says -- a lowering the board ended early is the operator's to see
            if not drive_.done(self.lift_goal_m, 1 if kind == "lifted" else self.lower_way):
                return False
            if kind == "settled":
                return True
        if kind == "lifted" and t is not None:
            return self._lift_mode(t) is not None  # bundle 4 item 3: the target or a residual stand, fresh
        lift_ = float(self.hooks.lift_position())
        if kind == "lifted":
            return abs(lift_ - self._carry_target_m()) <= self.LIFT_REACH_M
        if kind == "settled":
            if self._raised_drop_real():
                return abs(lift_ - self._raised_plan().drop_command_m) <= self.LIFT_REACH_M
            return lift_ < 0.012
        if kind == "overhang":
            return True  # nothing moves until the answer, whatever is measured
        if kind == "withdrawn" and self._raised_drop_real():
            # the forks go down after this answer, whatever they read: the wheels' stand alone, for the stop detector
            # waits for a lift that stays a few mm off its command
            return bool((self.state.get("raised_settle") or {}).get("open"))
        if kind == "withdrawn":
            slam_ = self.slam
            return lift_ < 0.012 and (bool(slam_["stop_now"]) if slam_ is not None
                                      else self.safety_speed().standing(self.STANDING_MPS))
        raise ValueError(f"operator check kind {kind!r}")

    def operator_watch(self, t: float) -> bool:
        """The open operator check's precondition, judged on a tick that skips the lift and timer step (a layer wait,
        a pause, a plan wait; Codex PR-a independent round 5 P2): broken, the request goes with its answer, as the gate
        drops it, and the next gate asks again. True when one was dropped."""
        req_ = self._operator["request"]
        if req_ is None:
            return False
        if req_["key"] == self._operator_key(req_["kind"], t) and self._operator_reached(req_["kind"], t):
            return False
        # broken, or (bundle 4 item 3) its key moved on -- the raise's mode or accepted height -- it goes with its
        # answer; the gate asks again under the new key
        self._operator_record(t, req_, "dropped:precondition")
        self._operator["request"], self._operator["answer"] = None, None
        return True

    def _operator_gate(self, t: float, kind: str, reached: bool) -> str:
        """The real truck's operator check for ``kind`` (4d-2b-1, truth audit 4-3): ``"motion"`` while the lift has
        not reached its position, ``"timeout"`` once that took longer than the reach limit (work time, its own key's),
        else ``"wait" | "confirm" | "reject"``. One request at a time, keyed by the kind, the mission and its
        generation and the phase; a request whose key changed, or whose precondition broke, is dropped with its answer.
        The hook answers ``(serial, verdict)``: only the current request's serial (an int, not a bool) and only
        confirm or reject count; anything else is a wait."""
        op = self._operator
        key = self._operator_key(kind, t)
        if not reached:
            if op["request"] is not None:
                self._operator_record(t, op["request"], "dropped:precondition")
            op["request"], op["answer"] = None, None
            if op["motion_since"] is None or op["motion_key"] != key:
                op["motion_since"], op["motion_key"] = t, key  # (Codex 4d-2b-1 P2-1: never another key's timer)
            limit_ = self.LIFT_REACH_LIMIT_S + self._lift_drive_extra_s()
            return self._lift_over(op["motion_since"], t, limit_) or "motion"
        op["motion_since"] = op["motion_key"] = None
        if op["request"] is not None and op["request"]["key"] != key and kind == "lifted":
            self._operator_record(t, op["request"], "dropped:precondition")  # bundle 4 item 3: the mode moved on
        if op["request"] is None or op["request"]["key"] != key:
            self._operator_issue(t, key)
        if op["answer"] is None:
            got = self.hooks.operator_check(dict(op["request"]))
            if (isinstance(got, tuple) and len(got) == 2 and type(got[0]) is int and got[0] == op["request"]["serial"]
                    and got[1] in ("confirm", "reject")):
                op["answer"] = got[1]
                self._operator_record(t, op["request"], got[1])
                drive_, plan_ = self._lift_drive(), self._raised_plan()
                if drive_ is not None and kind == "settled" and got[1] == "confirm":
                    if plan_ is None or not plan_.drop_m > 0.0:
                        drive_.floor()  # the operator saw the pallet down and the forks with it
                    else:
                        drive_.stands_at(plan_.drop_command_m)  # ... on the support, whose height is known
        return op["answer"] or "wait"

    def _operator_issue(self, t: float, key: tuple) -> None:
        op = self._operator
        op["serial"] += 1
        op["request"] = {"serial": op["serial"], "key": key, "kind": key[0], "mission_id": key[1],
                         "mission_gen": key[2], "phase": key[3], "phase_started": key[4], "issued_s": float(t)}
        plan_ = self._raised_plan()
        if plan_ is not None and key[0] == "lifted":
            op["request"]["pick_surface_m"] = float(plan_.pick_m)  # 17-a: the console asks about the support
            stand_, mode_ = op.get("lift_stand") or {}, self._lift_mode(t)
            if plan_.drop_m > 0.0 and mode_ is not None and mode_[0] == "residual":
                room_ = plan_.rise_drop_m + float(stand_["accepted"]) - plan_.carry_command_m
                if room_ < LIFT_PLAN.RISE_MIN_M - 1e-9:
                    op["request"]["drop_room_m"] = float(room_)  # raised drop 4: carried this low over its support
        if self._raised_drop_real():
            if key[0] == "settled":
                op["request"].update(drop_surface_m=float(plan_.drop_m), lift_steps=self._lift_drive() is not None)
            elif key[0] == "withdrawn":
                tips_ = (self.state.get("raised_settle") or {}).get("tips_outside_face_m")
                op["request"].update(drop_surface_m=float(plan_.drop_m),
                                     tips_over=tips_ is not None and tips_ < self.RAISE_TIPS_OUTSIDE_M)
            elif key[0] == "overhang":
                op["request"]["overhang_m"] = float(self.state["drop_overhang"]["overhang_m"])
        op["answer"] = None
        self._operator_record(t, op["request"], "requested")

    def operator_open(self) -> dict | None:
        """The open operator check, read only (real safety wiring 5c-1: the console's answer is matched to it):
        ``{"kind", "serial", "phase"}``, or None."""
        req = self._operator["request"]
        if req is None:
            return None
        out = {"kind": req["kind"], "serial": req["serial"], "phase": req["phase"]}
        # 17-a: a raised pick's lifted check; raised drop 4: what its drop's checks show
        out.update({k: req[k] for k in ("pick_surface_m", "drop_room_m", "drop_surface_m", "lift_steps", "tips_over",
                                        "overhang_m") if k in req})
        return out

    def operator_request_again(self, t: float) -> bool:
        """The operator asks again (4d-2b-1): the open request gets a new serial and no answer -- a wrong reject is
        not fixed until the pose changes. False with nothing open."""
        op = self._operator
        if op["request"] is None:
            return False
        self._operator_record(t, op["request"], "dropped:again")
        self._operator_issue(t, op["request"]["key"])
        return True

    def _operator_record(self, t: float, request: dict, event: str) -> None:
        self.state.setdefault("operator_checks", []).append(
            {"time_s": float(t), "serial": request["serial"], "kind": request["kind"],
             "mission_id": request["mission_id"], "phase": request["phase"], "event": event})

    def _open_field_recovery(self, t: float) -> None:
        """4d-2b-2 (real truck): a mission ended with the forks not confirmed out -- every core-driven motion and teleop
        stays refused (the submit refusal and the safety report's ``recovery_required``) until ``field_recovery_done``."""
        cargo = self.cargo
        if not cargo.field_recovery or self.field_recovery is not None:
            return
        if not (cargo.pocket_entered or cargo.relation != "free"):
            return
        mission = self.commands.mission
        self._field_recovery_serial += 1
        self.field_recovery = {"id": self._field_recovery_serial, "since_s": float(t),
                               "mission_id": self.commands.mission_id,
                               "pallet_id": None if mission is None else mission.pallet_id,
                               "relation": cargo.relation}
        self.state.setdefault("field_recoveries", []).append({**self.field_recovery, "event": "opened"})

    def restore_field_recovery(self, t: float, *, mission_id=None, pallet_id=None) -> int:
        """P4b-2 (docs/design/2026-12-04-p4b-executor-wiring.md §2 item 8): the durable record was open at the claim --
        a restart, or another run left it -- so the core starts in the field recovery whatever its own cargo state
        says (the forks' state is unknown: the submit and teleop refusals follow). An already open recovery is kept
        and its id returned. The record's string id stays with the real loop."""
        if not self.cargo.field_recovery:
            raise RuntimeError("restore_field_recovery: the field recovery is the real truck's")
        if self.field_recovery is not None:
            return self.field_recovery["id"]
        self.cargo.relation, self.cargo.load = "unknown", "unknown"
        self.cargo.lift_accepted = None  # refusal bundle 4 (Codex r6 P3): no known load, no accepted height
        self._field_recovery_serial += 1
        self.field_recovery = {"id": self._field_recovery_serial, "since_s": float(t), "mission_id": mission_id,
                               "pallet_id": pallet_id, "relation": "unknown"}
        self.state.setdefault("field_recoveries", []).append({**self.field_recovery, "event": "restored"})
        return self._field_recovery_serial

    def field_recovery_done(self, t: float, recovery_id: int, *, disarmed: bool, outstanding: bool):
        """The operator's 'recovery done' after the field procedure (audit 4-3 decision 1: DISARM, motor power off, the
        truck lifted away or the pallet taken off, the forks seen out). Accepted only for the open recovery's id, with
        no active mission, a fresh DISARM and no command outstanding (both given by the vehicle side, 4e-2). In order:
        the relocalization block, the pending work dropped, the pallet unlocated, then the forks free. No resume.
        Returns (accepted, refusal reason)."""
        why = self.field_recovery_refusal(recovery_id, disarmed=disarmed, outstanding=outstanding)
        if why is not None:
            return False, why
        self.field_recovery_apply(t)
        return True, None

    def field_recovery_refusal(self, recovery_id: int, *, disarmed: bool, outstanding: bool) -> str | None:
        """'recovery done''s acceptance alone (P4b-2b-3: the real loop closes the durable record between it and
        ``field_recovery_apply``)."""
        open_ = self.field_recovery
        if open_ is None:
            return "no_open_recovery"
        if type(recovery_id) is not int or recovery_id != open_["id"]:
            return "stale_recovery"
        if type(disarmed) is not bool or type(outstanding) is not bool:
            return "state_unknown"  # an unknown DISARM or outstanding state is not a yes
        if self.commands.status not in ("idle", "done", "failed", "cancelled", "recovery_required"):
            return "mission_active"
        if not disarmed:
            return "not_disarmed"
        if outstanding:
            return "commands_outstanding"
        return None

    def field_recovery_apply(self, t: float) -> None:
        """'recovery done''s change, once accepted (and, on the real truck with a claim, once the record closed)."""
        open_ = self.field_recovery
        # 1: the truck may have been carried away -- no submit before a relocalization of this generation (one asked
        # before it, answering late, does not count; 4e-2 voids the SLAM, pose and match evidence from before)
        self._relocalize_serial += 1
        self.cargo.relocalize_required = self._relocalize_serial
        self.abandon_jobs(t)  # 2: the ended mission's plan wait, re-asks, capture and observation, no resume's undo
        pallet_id = open_["pallet_id"]
        if pallet_id is not None and pallet_id in self.targets.pallets:  # 3: kept as an obstacle, never a pick
            self.targets.unlocate(pallet_id)
        self.cargo.recovered()  # 4
        self.cargo.pocket_entered = False
        self.cargo.recovery_context = None
        self.state.setdefault("field_recoveries", []).append({**open_, "event": "done", "time_s": float(t)})
        self.field_recovery = None

    def require_relocalization(self, t: float, reason: str) -> int:
        """The real truck's relocalization lock without a field recovery (docs/design/2026-11-19-real-loop.md 2.2): a
        new generation, a deferred release dropped (the hold is not trusted any more); returns the generation."""
        self._relocalize_serial += 1
        self.cargo.relocalize_required = self._relocalize_serial
        self.end_release_due = None
        self.state.setdefault("field_recoveries", []).append({"event": "relocalize_required", "time_s": float(t),
                                                              "reason": reason,
                                                              "generation": int(self._relocalize_serial)})
        return self._relocalize_serial

    def relocalize_generation(self):
        """The relocalization generation a field recovery's end asked for (None: none needed)."""
        return self.cargo.relocalize_required or None

    def relocalization_reset(self, t: float) -> None:
        """The real truck's relocalization reset (docs/design/2026-11-19-real-safety-wiring.md 6, 2): the core's own
        SLAM hold marks and a deferred release go with the tracker's ``reset_for_relocalization`` (the real loop calls
        both together, after the mission is over). The relocalization lock itself is untouched."""
        self.in_hold = False
        self.put_downs_in_hold.clear()
        self._last_pose_hold = None
        self.end_release_due = None
        self.state.setdefault("field_recoveries", []).append({"event": "relocalization_reset", "time_s": float(t)})

    def relocalized(self, t: float, generation: int) -> bool:
        """A relocalization confirmed the truck's place for ``generation`` (4e-2 wires the start relocalization, asked
        after ``field_recovery_done`` with ``relocalize_generation()``): submits are taken again -- still no automatic
        resume. Another generation's answer changes nothing (False)."""
        if (not self.cargo.relocalize_required or type(generation) is not int
                or generation != self.cargo.relocalize_required):
            return False
        self.cargo.relocalize_required = False
        self.end_release_due = None  # the old hold's deferred release goes with the new place (real-loop design 2.2)
        self.state.setdefault("field_recoveries", []).append({"event": "relocalized", "time_s": float(t),
                                                              "generation": int(generation)})
        return True

    def _stage(self):
        """The simulation's stage for the path displays; the real truck has none (4d-2a: not even read)."""
        return None if self._real_vehicle() else self.hooks.stage()

    @staticmethod
    def _pose_list(value):
        """An evaluation pose for a JSON record: None (unjudgeable, the real truck) stays None."""
        return None if value is None else [float(v) for v in value]

    @staticmethod
    def _npz_value(value):
        """An evaluation value for an NPZ record: an empty array for None (np.asarray(None, float) is a NaN scalar,
        not 'unjudgeable'); the flag beside it is ``_npz_flag``."""
        return np.zeros(0) if value is None else np.asarray(value, dtype=float)

    @staticmethod
    def _npz_flag(name: str, value) -> dict:
        return {f"{name}_unjudgeable": True} if value is None else {}

    def safety_speed(self) -> SafetySpeed:
        """The speed a safety decision reads (4d-1): the hooks' ``safety_speed`` when given (the real truck's
        encoder-based one), else the true speed exactly (the simulation's, and a test's hooks without it)."""
        fn = getattr(self.hooks, "safety_speed", None)
        if fn is not None:
            return fn()
        if self._real_vehicle():
            raise TruthAccessViolation("truth_speed")
        return SafetySpeed.exact(self.hooks.truth_speed())

    STANDING_MPS = 0.01  # the stop confirmation's speed (the N9 trace's, the SLAM-off standing)
    # 8.1 follow-up 2 (docs/plans/2026-12-08-motion-hold-diagnostics.md): the real core's records, never set off it
    _limit_trace = None  # this tick's traced questions of _direction_limits (permission() only)
    _occupied_cells = None  # the cells behind this tick's occupied zero (D3)
    _raw_tracking = None  # the last tracker update's own leg-end judgement and result (D1)

    def _speed_hold(self, speed: SafetySpeed) -> bool:
        """An invalid safety speed holds the wheels (4d-1, truth audit 3a); the simulation's is always valid."""
        return self._real_vehicle() and not speed.valid

    def _commanded_now(self) -> float:
        """The wheel command still in effect (the slew's start), read by the real truck's direction checks only -- 0
        in the simulation, so its caps stay as before."""
        return float(self.state.get("command_speed", 0.0)) if self._real_vehicle() else 0.0

    # transport plan PR-c1 C1 (e): the acting stretches whose requested direction is also asked at its possible motion
    MEASURED_ASK_PHASES = ("transport", "return_home", "extract", "withdraw")

    # the real loop's word (direction) -> bool that the wheels' counts bear the asked way out since a measured stand
    # (``real_teleop.FromStand``, PR #1078); None: no such word, both ways of a two-direction reading are asked
    from_stand = None

    def _direction_limits(self, limit_fn, speed: SafetySpeed, direction, cap_mps: float, end_kw: dict | None = None,
                          measured_kw: dict | None = None, diag: bool = False):
        """The layer's limit ``limit_fn(direction, cap)`` over the motion directions a safety check covers (4d-1).
        Returns ``(allowed, why, hold, driving, unsure)``.

        The simulation: one call at ``cap_mps`` in the caller's ``direction`` (the request, a cusp hand-over) or else
        the true speed's -- as before; never a hold, never unsure.

        The real truck: the motion the truck may have unasked -- every direction the measured speed may have, at the
        speed bound (a standing reading is not a standstill, Codex 4d-1 2nd P2), and the command still in effect, at
        its magnitude (a slew keeps its direction for a while whatever is asked now, 5th P1). The driving check is the
        caller's direction at ``cap_mps`` (asked none: every direction of that motion, at the largest of its speeds).
        Every motion direction other than the caller's is also checked at its own speed: one that does not allow it
        stops the truck as a hold, whatever the permission's activity (3rd P1) and whether or not it is also a driving
        direction (6th P1); its reason is kept, or ``direction_unsure`` when the layer named none. A two-direction
        reading's opposite share is not asked while ``from_stand`` bears the caller's direction out: beside an obstacle
        0.22-0.30 m ahead a truck told to back out never started. A command or output that way still is, and so is all of
        it where the asked way is refused or its limit does not reach the output (there that hold is the only stop).
        ``unsure`` is more
        than one possible direction (the motion's and the caller's) -- the pocket check answers one only."""
        if not self._real_vehicle():
            d_ = direction if direction is not None else speed.directions[0]
            allowed, why = limit_fn(d_, cap_mps)
            return allowed, why, False, [d_], False
        motion, residual = self._possible_motion(speed)
        # 8.1 follow-up 2 (docs/plans/2026-12-08-motion-hold-diagnostics.md D1): ``permission()`` on the real core
        # traces every question of this call with the layer's own answer (records only; off it nothing is read)
        trace = [] if (diag and self.real_transport_core()) else None
        ask = limit_fn if trace is None else self._traced_limit(limit_fn, trace)
        possible = set(motion) | ({direction} if direction is not None else set())
        # told of every asked way, used or not: its track follows the direction driven (Codex round 2 P2: a reverse it was
        # not told of counted as a forward start's rolling back and used up its allowance)
        word_ = getattr(self, "from_stand", None)
        stood_ = direction is not None and word_ is not None and bool(word_(direction))
        if direction is not None:
            # the asked direction at the larger of the request and what the loop's outputs may still do that way
            driving, cap = [direction], max(cap_mps, residual.get(direction, 0.0))
        else:
            driving = list(motion) or [speed.directions[0]]
            cap = max([cap_mps, *motion.values()])
        if trace is None:
            allowed, why = min((limit_fn(d_, cap) for d_ in driving), key=lambda r: r[0])
            decided_ = None
        else:
            answers_ = [(ask(d_, cap, role_="driving"), len(trace) - 1) for d_ in driving]
            (allowed, why), decided_ = min(answers_, key=lambda r: r[0][0])
        basis_ = ("layer", driving[0] if len(driving) == 1 else None)  # PR-c1 C2a: what decided a zero, and which way
        hold = False
        if direction is not None and residual.get(direction, 0.0) > allowed:
            # what the loop's outputs may still do the asked way is beyond what the layer allows that way (a slowing
            # request does not slow an unconfirmed faster output): the wheels hold (Codex 4c impl P1-9)
            allowed, why, hold = 0.0, (why if why != "ok" else "residual_over_allowed"), True
            basis_ = ("residual", direction)
        if measured_kw is not None and direction is not None and not hold:
            n_ = None if trace is None else len(trace)
            # PR-c1 C1 (e) (Codex PR-c rounds 2-3): the asked way's whole possible motion -- the measured bound with the
            # loop's outputs, not the request -- must stop within what the layer allows that way: ``_motion_covered``'s
            # two questions (outputs and command at no slack; outputs and reading together at the leg end's slack),
            # never the reading alone at the slack. A cap below the possible motion alone does not stop it
            covered_, w_ = self._motion_covered(ask, direction, motion, measured_kw, role_="measured")
            if not covered_:
                allowed, why, hold = 0.0, (w_ if w_ != "ok" else "measured_over_allowed"), True
                basis_ = ("measured", direction)
                if trace is not None and len(trace) > n_:
                    decided_ = len(trace) - 1  # _motion_covered returns at its first uncovered question
        # the asked way refused too: nothing would start, so its hold and reason stay as before
        stood_ = (stood_ and not hold and allowed > 0.0 and len(speed.directions) == 2 and speed.bound_mps > 0.0
                  and MissionCore._limit_applies(self, measured_kw))
        if stood_:
            acts_ = self._output_motion().get(-direction, 0.0)  # what a command or an output may still do that way
            motion = {d_: (v_ if d_ == direction else acts_) for d_, v_ in motion.items() if d_ == direction or acts_ > 0.0}
        # a possible motion against the installed path, from the reading alone, held to its own stop arc (HIL
        # 2026-12-06) -- only where the permission acts on the request (Codex review P1: on a docking straight this
        # hold is the only stop); computed once, only when another direction is checked
        acting_ = None
        for d_ in motion:
            if d_ == direction:
                continue  # the asked direction: the permission's own limit
            if acting_ is None:
                # no layer, no leg or nothing asked (the watch, a zero request): no arc-only answer (Codex round 2)
                # PR-c1 C1 (Codex PR-c round 5 P1-1): also where the possible motion is asked (``measured_kw``), acting or
                # not -- a two-direction standing reading's opposite way must not stall the truck short of the end
                acting_ = direction is not None and MissionCore._limit_applies(self, measured_kw)
                asked_v_ = motion.get(direction, 0.0) if direction is not None else 0.0
                if acting_ and asked_v_ > 0.0:
                    # the asked way's own stop arc covers what the truck may already do that way (Codex round 2 P1:
                    # a request capped under its limit does not stop a motion already faster than that limit)
                    acting_ = (ask(direction, asked_v_, stop_arc_only=True, role_="own_arc") if trace is not None
                               else limit_fn(direction, asked_v_, stop_arc_only=True))[0] >= asked_v_
            n_ = None if trace is None else len(trace)
            covered, w_ = self._motion_covered(ask, d_, motion, end_kw,  # U3e-1b: D5 stages' end slack
                                               reading_arc=acting_, role_="opposite")
            if not covered:
                allowed, why, hold = 0.0, (w_ if w_ != "ok" else "direction_unsure"), True
                if trace is not None and len(trace) > n_:
                    decided_ = len(trace) - 1
                # the opposite way's check (Codex PR-c1 impl rounds 2-3 P2-2: whether only its stop arc or the path
                # too decided is the permission's own, not told here -- one name for both)
                basis_ = ("opposite", d_)
        if hold and isinstance(getattr(self, "state", None), dict):
            self.state["motion_hold"] = why  # the real loop's wait frame: wheels 0 and the old queue dropped (P1-4)
        if isinstance(getattr(self, "state", None), dict):
            self.state["limit_basis"] = basis_  # the real truck only (the simulation returned above)
        if trace is not None:
            self._limit_trace = {"questions": trace, "decided_by": decided_, "hold": bool(hold), "why": why,
                                 "basis": list(basis_), "direction": direction, "motion": dict(motion), "from_stand": stood_,
                                 "residual": dict(residual)}
        return allowed, why, hold, driving, len(possible) > 1

    def _limit_applies(self, measured_kw) -> bool:
        """Whether the asked way's limit reaches the output: the permission acts on this phase's request, or the loop
        caps the drive with it (``measured_kw``, the real transport core's stretches)."""
        return (getattr(self, "obstacle", None) is not None and self.ms.phase in self.trackers
                and (measured_kw is not None or bool(self.permission_acting()[0])))

    @staticmethod
    def _diag_value(v):
        """A JSON-ready copy of a recorded value (tuples of cells to lists, numpy scalars to floats)."""
        if isinstance(v, dict):
            return {str(k): MissionCore._diag_value(x) for k, x in v.items()}
        if isinstance(v, (list, tuple)):
            return [MissionCore._diag_value(x) for x in v]
        if isinstance(v, (bool, str)) or v is None:
            return v
        if isinstance(v, (int, np.integer)):
            return int(v)
        try:
            return float(v)
        except (TypeError, ValueError):
            return repr(v)

    def _traced_limit(self, limit_fn, trace: list):
        """D1: ``limit_fn`` with each question appended to ``trace`` -- its role, direction, speed asked, keywords, the
        layer's answer and that answer's ``last_answer`` (the permission's branch and values, read right after it)."""
        layer_ = (self.obstacle or {}).get("layer")

        def ask(d_, v_, role_="question", **kw):
            a_, w_ = limit_fn(d_, v_, **kw)
            perm_ = getattr(layer_, "permission", None)
            ans_ = getattr(perm_, "last_answer", None)
            trace.append({"role": role_, "direction": int(d_), "asked_mps": float(v_), "kw": self._diag_value(kw),
                          "allowed": float(a_), "why": str(w_),
                          "answer": None if not isinstance(ans_, dict) else self._diag_value(ans_)})
            return a_, w_
        ask.traced = True
        return ask

    end_hold_t = None  # 8.1: the tick a hold was decided by the leg end's slack (the loop's cusp watch counts it)
    _leg_end_note = None
    LEG_END_REACH_M = 0.15  # the cap is asked only this near the leg end
    LEG_END_LOOK_S = 0.1  # the end distance one response lag ahead (the measured speed trails a slowing command)
    LEG_END_WIDTH_S = 0.5  # the reading's width: the largest over this long (it varies 0.015-0.028 m/s in the HIL)
    LEG_END_FLOOR_MPS = 0.01  # never under this: the hold, not the cap, stops a truck the slack cannot cover

    def _end_slack_decided(self) -> bool:
        """This tick's hold was decided by the measured question's leg-end slack answer (the trace's deciding one) and
        the stop arc alone would have let the asked speed through -- an arc under it refuses it by itself, so the hold
        is the obstacle side's even where the slack's lower limit is the recorded branch (Codex 8.1 impl round 1
        P2-2)."""
        lt_ = self._limit_trace
        if lt_ is None or not lt_.get("hold") or (lt_.get("basis") or (None,))[0] != "measured":
            return False
        qs_, k_ = lt_.get("questions") or [], lt_.get("decided_by")
        q_ = qs_[k_] if k_ is not None and k_ < len(qs_) else {}
        ans_ = q_.get("answer") or {}
        if ans_.get("branch") != "slack_end":
            return False
        arc_, asked_ = ans_.get("arc_limit"), q_.get("asked_mps")
        return arc_ is not None and asked_ is not None and float(arc_) >= float(asked_)

    def obstacle_evidence(self) -> bool:
        """8.1 (Codex impl round 1 P2-1): this tick's traced permission met an obstacle -- a blocked stop arc or path
        (occupied or unknown cells) whose limit refuses the speed asked (a cell at the end of an arc that still lets it
        through stops nothing, round 2 P2-1), or stale evidence, in any of its questions."""
        for q_ in (self._limit_trace or {}).get("questions") or ():
            a_, asked_ = q_.get("answer") or {}, float(q_.get("asked_mps") or 0.0)
            if a_.get("branch") == "evidence_stale":
                return True
            for blocked_, limit_ in (("arc_blocked", "arc_limit"), ("path_blocked", "path_limit")):
                lim_ = a_.get(limit_)
                if a_.get(blocked_) and (lim_ is None or float(lim_) < asked_):
                    return True
        return False

    def _leg_end_width(self, t: float, speed: SafetySpeed) -> float:
        """The measured reading's width (its bound less its magnitude), the largest over ``LEG_END_WIDTH_S``."""
        seen_ = getattr(self, "_leg_end_widths", None)
        if seen_ is None:
            seen_ = self._leg_end_widths = []
        seen_.append((float(t), max(0.0, float(speed.bound_mps) - abs(float(speed.signed_mps)))))
        while seen_ and float(t) - seen_[0][0] > self.LEG_END_WIDTH_S + 1e-9:
            seen_.pop(0)
        return max(w for _, w in seen_)

    def _leg_end_cap(self, limit_fn, d_: int, speed: SafetySpeed, end_kw: dict, requested: float, width_: float):
        """8.1: the new command's cap near the leg end (None: not near it) -- the slack's limit for the asked way at
        the end distance one ``LEG_END_LOOK_S`` ahead, less the reading's width ``width_``, at least
        ``LEG_END_FLOOR_MPS``. Asked untraced: the hold's record keeps its own questions; the cap is noted for the
        motion_hold row."""
        ahead_ = end_kw.get("path_end_ahead_m")
        if ahead_ is None or float(ahead_) > self.LEG_END_REACH_M or requested == 0.0:
            return None
        look_ = float(ahead_) - max(abs(float(requested)), abs(float(speed.signed_mps))) * self.LEG_END_LOOK_S
        a_, _w = limit_fn(d_, abs(float(requested)), path_end_slack_m=float(end_kw["path_end_slack_m"]),
                          path_end_ahead_m=look_)
        cap_ = max(float(a_) - width_, self.LEG_END_FLOOR_MPS)
        self._leg_end_note = {"ahead_m": float(ahead_), "look_m": look_, "slack_mps": float(a_), "width_mps": width_,
                              "cap_mps": cap_}
        return cap_

    def _note_motion_hold(self, t: float, speed: SafetySpeed, measured_kw, end_kw) -> None:
        """D1: on a hold of this tick's ``_direction_limits`` (traced), ``state["motion_hold_diag"]`` -- the questions,
        the deciding one, the possible motion and the speed reading; the loop adds the tracker and the cusp monitor."""
        lt_ = self._limit_trace
        if lt_ is None or not lt_["hold"]:
            self.state.pop("motion_hold_diag", None)
            return
        tracker_ = self.trackers.get(self.ms.phase)
        self.state["motion_hold_diag"] = {
            "time": float(t), "mission_id": self.commands.mission_id, "phase": self.ms.phase, "why": lt_["why"],
            "basis": lt_["basis"], "direction": lt_["direction"], "questions": lt_["questions"],
            "decided_by": lt_["decided_by"],
            "speed": {"signed": float(speed.signed_mps), "bound": float(speed.bound_mps),
                      "directions": [int(d) for d in speed.directions], "valid": bool(speed.valid),
                      "age_s": None if speed.age_s is None else float(speed.age_s)},
            "commanded": float(self._commanded_now()),
            "outstanding": self._diag_value(dict((self.state.get("outstanding_motion") or {}))),
            "motion": self._diag_value(lt_["motion"]), "residual": self._diag_value(lt_["residual"]),
            "measured_kw": self._diag_value(measured_kw), "end_kw": self._diag_value(end_kw),
            # 8.1: the leg end's reading -- its distance, the reading's width over half a second, the slack's hold
            "leg_end": self._diag_value(self._leg_end_note),
            "tracker_id": None if tracker_ is None else id(tracker_),
            "remaining_to_goal_m": None if tracker_ is None else float(tracker_.remaining_to_goal_m())}

    def _note_occupied_cells(self, allowed: float, why: str, path_check) -> None:
        """D3 (Codex plan r2 P2-2): the cells behind this tick's occupied zero, as world centres on the installed
        snapshot -- the permission's own path-blocked stop's ``check_now`` cells, or the deciding question's winning
        check (its stop arc or its path); None without an occupied zero."""
        if not (allowed == 0.0 and why == "occupied"):
            self._occupied_cells = None
            return
        cells = ()
        if path_check is not None:
            cells, source = tuple(getattr(path_check, "blocked_cells", ()) or ()), "path_blocked"
        else:
            lt_ = self._limit_trace or {}
            qs_, k_ = lt_.get("questions") or [], lt_.get("decided_by")
            ans_ = (qs_[k_].get("answer") if k_ is not None and k_ < len(qs_) else None) or {}
            source = ans_.get("branch")
            arc_ = source in ("stop_arc", "against_path_arc", "stop_arc_only")  # Codex impl r1 P2-1: every arc branch
            cells = tuple((ans_.get("arc_cells") if arc_ else ans_.get("path_cells")) or ())
        layer_ = (self.obstacle or {}).get("layer")
        snap_ = getattr(getattr(layer_, "permission", None), "snapshot", None)
        try:
            ox, oy, res = float(snap_.origin_x_m), float(snap_.origin_y_m), float(snap_.resolution_m)
        except (AttributeError, TypeError, ValueError):
            ox = oy = res = None
        xy_ = None if res is None else [[ox + (int(i) + 0.5) * res, oy + (int(j) + 0.5) * res] for i, j in cells[:20]]
        self._occupied_cells = {"source": source, "cells": [[int(i), int(j)] for i, j in cells[:20]],
                                "cells_xy": xy_, "applied": self._diag_value(self.obstacle.get("applied")),
                                "version": self.obstacle.get("version")}

    def _possible_motion(self, speed: SafetySpeed) -> tuple[dict, dict]:
        """The real truck's motion it may have unasked, by direction (4d-1; shared by ``_direction_limits`` and the
        real pocket query, real safety wiring design 7.1): every direction the measured speed may have at its bound,
        the command still in effect at its magnitude, the loop's outputs that may still act -- the largest of them
        per direction. Returns (motion, residual): ``residual`` the loop's outputs alone."""
        motion = {}
        if speed.bound_mps > 0.0:
            for d_ in speed.directions:
                motion[d_] = speed.bound_mps
        commanded = self._commanded_now()
        if commanded != 0.0:
            c_ = 1 if commanded > 0 else -1
            motion[c_] = max(motion.get(c_, 0.0), abs(commanded))
        # docs/design/2026-11-19-real-loop.md 2.5: the real loop's outputs that may still act, by direction -- only the
        # real loop records them; without the record (the teleop bridge's copy of this rule) everything is as before
        state_ = getattr(self, "state", None) or {}
        residual = {int(d_): float(v_) for d_, v_ in (state_.get("outstanding_motion") or {}).items()
                    if float(v_) > 0.0}
        for d_, v_ in residual.items():
            motion[d_] = max(motion.get(d_, 0.0), v_)
        return motion, residual

    # U3e-1b (docs/plans/2026-11-27-real-path-end-hold.md 3): in the D5 stages the real truck's possible motion (not
    # its new command) may stop up to this far past the path end -- the approach and insert trackers' arrival tolerance
    # (position_tolerance_m 0.008): a stop there has arrived. Without it a standing reading's error width (about
    # 0.021 m/s at a 27.8 ms delay bound) above the end creep (0.02) held the truck 11 mm short for good.
    POCKET_END_SLACK_M = 0.008

    def _end_slack(self, tracker, rear) -> dict:
        """The layer keywords of the D5 stages' end slack (U3e-1b plan 3): ``path_end_slack_m`` and
        ``path_end_ahead_m``, the signed distance from ``rear`` to the current leg's end pose along its heading and the
        leg's direction (negative past it). The layer's own ``path_left`` counts from the progress its snapshot was
        asked at -- before this tick's progress, or clipped at the end when asked past it -- so the stop is measured
        from the nearer of the two (Codex rounds 4 P1, 5 P2). No leg: {} (no slack, as before)."""
        if tracker is None:
            return {}
        poses, d_ = tracker.leg_ahead()
        if not len(poses):
            return {}
        rear = self.insert_follow_pose(rear)  # the end the follower drives to: the insert's depth is the wheels'
        ex, ey, eyaw = (float(v) for v in poses[-1])
        ahead = (1 if d_ >= 0 else -1) * ((ex - float(rear[0])) * math.cos(eyaw) + (ey - float(rear[1])) * math.sin(eyaw))
        return {"path_end_slack_m": self.POCKET_END_SLACK_M, "path_end_ahead_m": float(ahead)}

    def _output_motion(self) -> dict:
        """The real loop's own outputs that may still act, by direction: the command in effect and the unconfirmed
        outputs (``_possible_motion`` without the measured reading)."""
        out = {}
        commanded = self._commanded_now()
        if commanded != 0.0:
            out[1 if commanded > 0 else -1] = abs(commanded)
        state_ = getattr(self, "state", None) or {}
        for d_, v_ in (state_.get("outstanding_motion") or {}).items():
            if float(v_) > 0.0:
                out[int(d_)] = max(out.get(int(d_), 0.0), float(v_))
        return out

    def _motion_covered(self, limit_fn, d_, motion: dict, end_kw: dict | None,
                        reading_arc: bool = False, role_: str | None = None) -> tuple[bool, str]:
        """Whether the layer covers the possible motion in direction ``d_``. Without an end slack: one question at
        ``motion[d_]``, as before. With it (U3e-1b, the D5 stages): the loop's own outputs and the command in effect
        at no slack -- a command is held to the path end (Codex round 4 P2: else a 0 request kept slewing on an
        unexpired output) -- and the whole possible motion, the reading's bound included, at the slack, always: the
        no-slack question keeps the end creep floor, so it cannot stand in for the slack's stop (Codex round 6 P2).
        ``reading_arc`` (the permission acting): a motion in ``d_`` that only the measured reading may have -- no
        command or output of the loop's still acting that way (Codex review P2) -- is asked held to its own stop arc
        when it is against the installed path, not to that path's end (HIL 2026-12-06: the possible reverse of a truck
        creeping to a forward end stood on the end creep for 30 s)."""
        v_ = motion.get(d_, 0.0)
        o_ = self._output_motion().get(d_, 0.0) if (reading_arc or end_kw) else 0.0  # unread when neither asks
        arc_ = {"against_path_arc_only": True} if reading_arc and o_ <= 0.0 else {}
        # D1 (8.1 follow-up 2): a traced ``limit_fn`` (``_traced_limit``) is told each question's role
        tr_ = role_ is not None and getattr(limit_fn, "traced", False)
        if not end_kw:
            a_, w_ = limit_fn(d_, v_, **arc_, **({"role_": f"{role_}_single"} if tr_ else {}))
            return (a_ >= v_), w_
        if o_ > 0.0:
            a_, w_ = limit_fn(d_, o_, **arc_, **({"role_": f"{role_}_output"} if tr_ else {}))
            if a_ < o_:
                return False, w_
        if v_ > 0.0:
            a_, w_ = limit_fn(d_, v_, **end_kw, **arc_, **({"role_": f"{role_}_reading"} if tr_ else {}))
            if a_ < v_:
                return False, w_
        return True, "ok"

    # the latest instant a DRIVE decided this tick may be written (the real loop's SLOW_TICK_S + EVIDENCE_READ_MAX_S;
    # a test pins the sum): the real truck's permission asks the evidence there (real safety wiring design 7.1 6)
    WRITE_MARGIN_S = 0.035

    def _pocket_query(self, t: float, rear, kappa: float, requested_speed: float, speed_: SafetySpeed, lift: float,
                      allowed: float, why: str, layer_fn, end_kw: dict | None = None):
        """The real truck's pocket query (design 7.1 2-4): every possible direction asked at its own speed (the asked
        one at the larger of the request and its possible speed), at the write margin; a possible motion a direction
        does not allow holds (the asked one's layer asked again at its possible speed too). Returns (allowed, why,
        hold)."""
        check = self.pocket["check"]
        t_q = float(t) + self.WRITE_MARGIN_S
        motion, _ = self._possible_motion(speed_)
        req = None if requested_speed == 0.0 else (1 if requested_speed > 0 else -1)
        dirs = sorted(set(motion) | ({req} if req is not None else set()))
        hold_why, req_lim = None, (math.inf, "ok")
        for d_ in dirs:
            poss = motion.get(d_, 0.0)
            v_ = max(abs(requested_speed), poss) if d_ == req else poss
            a_, w_ = check.limit(t_q, tuple(float(v) for v in rear), kappa, d_, v_, lift)
            if d_ == req:
                req_lim = (a_, w_)
            if a_ < poss and hold_why is None:
                hold_why = w_ if w_ != "ok" else ("residual_over_allowed" if d_ == req else "pocket_other_direction")
        if hold_why is None and req is not None and motion.get(req, 0.0) > 0.0:
            # outside the region: the asked direction's possible motion too (U3e-1b: with the D5 stages' end slack)
            covered, lw_ = self._motion_covered(layer_fn, req, motion, end_kw)
            if not covered:
                hold_why = lw_ if lw_ != "ok" else "residual_over_allowed"
        if hold_why is not None:
            self.state["motion_hold"] = hold_why
            return 0.0, hold_why, True
        if req_lim[0] < allowed:
            allowed, why = req_lim
        return allowed, why, False

    def _residual_speed(self, direction) -> float:
        """The real loop's output that may still act in ``direction`` (0 in the simulation: no such record)."""
        if not self._real_vehicle() or direction is None:
            return 0.0
        return float((self.state.get("outstanding_motion") or {}).get(int(direction), 0.0))

    def _kinematic_refusal(self, t: float, reason: str, requested_curvature: float, curvature_range) -> None:
        """Design D3 as built in 4a': latch a stop with the steering held, record it, and pause the mission -- the
        operator decides (resume to retry, or cancel). An automatic scene replan after a refusal waits for its own
        change: it needs the scene replan's stop check tied to the port's release conditions (Codex 4a' impl P2-4).
        Only a kinematics that refuses (the real truck's) gets here."""
        phase = self.ms.phase
        tracker = self.trackers.get(phase)
        serial = None if tracker is None else (getattr(tracker, "_book", None) or {}).get("serial", id(tracker))
        if self._refusal is not None and self._refusal["plan"] == serial:
            self._refusal["repeats"] += 1
            return
        self.refusal_events.append({"t": float(t), "phase": phase, "reason": reason,
                                    "requested_curvature_inv_m": float(requested_curvature),
                                    "curvature_range": [float(v) for v in curvature_range], "plan": serial,
                                    "mission_id": getattr(self.commands, "mission_id", None)})
        near_active = self.near is not None and self.near.get("tracker") is not None
        if near_active:
            # A pause is refused while the near tracker runs (commands: near_tracking_active), so the mission would
            # keep running with its wheels at zero (Codex 4a' re-review P2-1): end it instead -- the operator submits
            # it again.
            self.commands.terminate("failed", t, "kinematic_refusal")
        else:
            self.commands.queue(Pause(request_id="kinematic_refusal"))
        pauses = getattr(self.commands, "pauses", None)
        if pauses is None or near_active:
            pause_index = None
        elif getattr(self.commands, "paused_since", None) is not None and pauses:
            pause_index = len(pauses) - 1  # already paused (or held): its open stop is the one the resume closes
        else:
            pause_index = len(pauses)  # the pause queued above opens the next one
        self._refusal = {"plan": serial, "phase": phase, "repeats": 0, "pause_index": pause_index}

    def _refusal_clear_if_new_plan(self) -> None:
        """The latch ends with a new plan (another tracker serial or phase), an operator's resume (the paused
        mission resuming: the retry re-evaluates the command) or no adopted mission (design D3 step 5, 8)."""
        if self._refusal is None:
            return
        phase = self.ms.phase
        tracker = self.trackers.get(phase)
        serial = None if tracker is None else (getattr(tracker, "_book", None) or {}).get("serial", id(tracker))
        status = getattr(self.commands, "status", None)
        # The operator's resume: the refusal's pause closed -- also when the resume checks passed earlier in this
        # same tick (paused_tick before the assembly) and the mission is running again (Codex 4a' re-review P2-2).
        pauses, idx = getattr(self.commands, "pauses", None), self._refusal["pause_index"]
        resumed = status == "resuming" or (pauses is not None and idx is not None and len(pauses) > idx
                                          and pauses[idx][1] is not None)
        if phase != self._refusal["phase"] or serial != self._refusal["plan"] or self.commands.adopted_id is None \
                or resumed:
            self._refusal = None

    def _swing_creep_state(self) -> dict:
        """docs/plans/2026-12-18-swing-creep.md: the halved creep's legs -- the last tick each sent less for the half
        (Codex impl rounds 1-2: than the same slew and caps would have sent without it), each leg's moving ticks of the
        stall window (that or not), the legs given their creep back and the watch's release of the tick, its warning
        ``pending`` until the next tick (made on the first moving tick with the option on: a core without it never
        makes it)."""
        sw_ = getattr(self, "_swing_creep", None)
        mission_ = getattr(getattr(self, "commands", None), "mission_id", None)
        if sw_ is None or sw_["mission"] != mission_:
            sw_ = self._swing_creep = {"mission": mission_, "applied": {}, "off": set(), "trackers": {}, "ticks": 0,
                                       "window": {}, "pending": {}}
        return sw_

    def _swing_leg_key(self, phase=None, tracker=None):
        """(phase, tracker, leg): the tracker held by the state so its id names it alone within the mission."""
        phase = self.ms.phase if phase is None else phase
        tracker = self.trackers.get(phase) if tracker is None else tracker
        self._swing_creep_state()["trackers"][id(tracker)] = tracker
        return (phase, id(tracker), int(getattr(tracker, "leg_index", 0)))

    def swing_creep_summary(self, mission_id) -> dict | None:
        """The mission's halved creep for its result (the real truck only): the legs halved, the decision ticks that
        halved, the legs given their creep back; None when nothing was halved in that mission."""
        sw_ = getattr(self, "_swing_creep", None)
        if sw_ is None or sw_["mission"] != mission_id or not sw_["applied"]:
            return None
        return {"legs": len(sw_["applied"]), "ticks": int(sw_["ticks"]), "given_back": len(sw_["off"])}

    def swing_creep_release(self, now_s: float, phase: str, tracker, by: str = "stall_watch",
                            since_s: float | None = None) -> bool:
        """The real cusp monitor's ask (lead 2026-12-18) -- before it stops a leg on a stall (``stall_watch``), or when
        3 cm of confirmed applied drive went by without a quarter of it in odometry across the loop's waits
        (``no_motion``, Codex impl round 1 P2-1): True -- and the leg keeps its quarter creep from here, with one
        ``swing_creep_stalled`` warning on the next tick -- when the option is on, the leg not given back yet, and at
        least half of the leg's moving ticks in the stall window sent less for the half (Codex impl rounds 1-2: a half
        the slew or a cap made no difference to changed nothing) -- counted from ``since_s``, where the monitor's own
        window or run began (Codex impl round 3 P2-2: a half before an obstacle's stand does not excuse the creep
        after it); False otherwise (the stall stops as it would)."""
        from forklift_core.live.real_cusp import STALL_WINDOW_S

        if not getattr(self.options, "real_swing_creep", False) or phase not in self.STOP_REPLAN_PHASES:
            return False
        if getattr(self, "_swing_creep", None) is None:
            return False  # never a moving tick with the option on: nothing to give back (and no state made)
        leg_ = self._swing_leg_key(phase, tracker)
        sw_ = self._swing_creep_state()
        now_ = float(now_s)
        if leg_ in sw_["off"]:
            return False
        from_ = now_ - STALL_WINDOW_S - 1e-9 if since_s is None else max(float(since_s), now_ - STALL_WINDOW_S - 0.1)
        moving_ = [less for tt, less in sw_["window"].get(leg_, ()) if tt >= from_ - 1e-9]
        less_n = sum(moving_)
        if less_n == 0 or 2 * less_n < len(moving_):
            return False
        sw_["off"].add(leg_)
        sw_["pending"][leg_] = (now_, {"phase": phase, "leg": int(leg_[2]), "by": str(by),
                                       "remaining_m": float(tracker.remaining_to_goal_m())})
        return True

    def swing_creep_cancel(self) -> None:
        """The watch's release of this tick withdrawn with its stall (Codex impl round 1 P2-3): the leg stays halved,
        no warning."""
        sw_ = getattr(self, "_swing_creep", None)
        if sw_ is None:
            return
        for leg_ in sw_["pending"]:
            sw_["off"].discard(leg_)
        sw_["pending"].clear()

    def _swing_creep_flush(self, t: float, sw_: dict) -> None:
        """The watch's releases of earlier ticks, kept: their warnings (one per leg)."""
        for leg_, (t0, payload) in list(sw_["pending"].items()):
            if t0 < float(t):
                del sw_["pending"][leg_]
                self.hooks.warn(t0, "swing_creep_stalled", payload, key=(payload["phase"], payload["leg"], t0))

    def _swing_creep_note(self, t: float, sw_: dict, leg_, less: bool) -> None:
        """A moving tick of a transport or return leg with the option on: whether it sent less for the half."""
        from forklift_core.live.real_cusp import STALL_WINDOW_S

        win_ = sw_["window"].setdefault(leg_, deque())
        win_.append((float(t), bool(less)))
        while win_ and float(t) - win_[0][0] > STALL_WINDOW_S + 0.1:
            win_.popleft()
        if less:
            sw_["applied"][leg_] = float(t)
            sw_["ticks"] += 1

    def assemble_command(self, t: float, dt: float, requested_speed: float, curvature: float, kappa: float,
                         steering_command, estop_holding: bool, obstacle_hold: bool, dwell_hold: bool,
                         cusp_hold: bool, safety_hold: bool) -> SimpleNamespace:
        """The tick's command (boundary design section 1): a hold zeroes the wheels with the steering held, the
        Ackermann command, the creep while the steering catches up, the wheel-speed slew with the permission's
        own cap and the e-stop/safety step to zero, the steering rate limit (``steering_command`` is the
        runner's array, changed in place) and the applied command record. Returns ``drive``,
        ``steering_command``, ``actual_steering`` (the measured steering it compared) and the held
        ``requested_speed``."""
        state, obstacle, hooks, options, near = self.state, self.obstacle, self.hooks, self.options, self.near
        COMMAND_ACCEL_MPS2 = options.command_accel_mps2
        self._refusal_clear_if_new_plan()
        if getattr(options, "low_clearance_guard", "off") == "on":
            cap_ = getattr(self, "_low_clearance_cap", None)
            # the guard's zero cap is a hold: wheels to zero, steering held (Codex round 4 P2-3)
            obstacle_hold = obstacle_hold or (cap_ is not None and cap_[0] == t and cap_[1] == 0.0)
        observe_stop_ = self._observe_backoff_stop_t is not None and self._observe_backoff_stop_t == float(t)
        obstacle_hold = obstacle_hold or observe_stop_  # plan 2026-10-26-observe-start-backoff B4: the guard's hold
        escape_stop_ = (getattr(options, "escape_start_release", "off") == "on"
                        and getattr(self, "_escape_guard_stop_t", None) == float(t))
        obstacle_hold = obstacle_hold or escape_stop_  # a released escape stopped: a hold, then a step to zero
        # transport plan PR-b 1: a final goal missed -- the wheels stepped to zero below, the steering free (a hold
        # would make the real loop's wait frame, whose axis watch latches while the steering settles)
        endpoint_stop_ = self.endpoint_stop_t is not None and self.endpoint_stop_t == float(t)
        field_open_ = getattr(self, "field_recovery", None) is not None
        if field_open_:
            # 4d-2b-2: an open field recovery holds the wheels whatever is asked (the steering held; the vehicle side's
            # AUTO gate is 4e-2's) -- and steps them to zero after the slew below (Codex 4d-2b-2 re-review P2-1)
            obstacle_hold = True
        if estop_holding or obstacle_hold or dwell_hold or cusp_hold:
            # Zero every wheel target at once, steering held (plan D4; D8b dwells; a cusp stall).
            requested_speed = 0.0
        # A dwell's braking keeps the wheels on the curvature the held steering holds,
        # not the tracker's, so the wheel speeds agree with the steering (Codex D8b
        # confirmation review P2) -- here and in the applied command below.
        wheel_curvature = kappa if (dwell_hold or cusp_hold) else curvature
        kin = self.kinematics
        drive = kin.command(requested_speed, wheel_curvature)
        refused = False
        if isinstance(drive, DriveRefusal):
            self._kinematic_refusal(t, drive.reason, drive.requested_curvature_inv_m, drive.curvature_range)
        actual_steering = hooks.steering_position()
        if kin.held_curvature(actual_steering) is None:
            # The measured steering cannot be read as a curvature (an invalid or out-of-map q): a refusal too
            # (Codex 4a' impl P1-2). The simulation's kinematics always reads one.
            self._kinematic_refusal(t, "steering_unknown", float("nan"), (float("nan"), float("nan")))
        if self._refusal is not None:
            # Sim-to-real 4a' D3 (a refusing kinematics only): a stop with the steering held, the wheels braking on
            # the held steering's curvature -- none when it is unknown.
            refused = True
            requested_speed = 0.0
            wheel_curvature = kin.held_curvature(steering_command)
            drive = kin.stopped(steering_command) if wheel_curvature is None else kin.command(0.0, wheel_curvature)
        held_ = estop_holding or obstacle_hold or dwell_hold or cusp_hold or refused
        target_steering = steering_command.copy() if held_ else np.asarray(drive.steering_rad)
        if self.steer_play is not None:
            if not held_ and self._steer_play_applies():
                target_steering = self.steer_play_target(target_steering, actual_steering)
            else:
                self.steer_play.follow(actual_steering)  # another controller or a hold: the model follows
        play = getattr(kin, "play", None)
        if play is not None:  # the real truck's fixed play compensation (plan 2026-12-12-real-play-compensation)
            target_steering = self._real_play_target(t, play, target_steering, actual_steering, requested_speed, held_)
        # Creep while steering catches up; log the measured physical response.
        steering_error = kin.steering_error(target_steering, actual_steering)
        wheel_speed = creep(requested_speed, steering_error, kin.creep_threshold_rad)
        swing_ = None
        if getattr(options, "real_swing_creep", False):
            self.swing_less_now = False  # this tick's drive sent less for the half (its DRIVE record, the HIL's proof)
        if getattr(options, "real_swing_creep", False) and self.ms.phase in self.STOP_REPLAN_PHASES:
            # docs/plans/2026-12-18-swing-creep.md: the swing loses less heading -- never faster than the creep, never
            # below the floor unless the creep was; a leg given its creep back keeps it, and the leg's last 5 cm (the
            # cusp watch's reach, the final end window: no stall there asks to give it back) is not halved (Codex
            # impl round 1 P2-2)
            sw_ = self._swing_creep_state()
            self._swing_creep_flush(t, sw_)
            leg_ = self._swing_leg_key()
            swing_ = [sw_, leg_, None, wheel_speed]  # the halved speed (when lower), the creep it came from
            tracker_ = self.trackers.get(self.ms.phase)
            left_ = getattr(tracker_, "leg_remaining_m", None)
            if (steering_error > kin.creep_threshold_rad and leg_ not in sw_["off"]
                    and (left_ is None or float(left_()) > SWING_CREEP_END_M + 1e-9)):
                halved_ = math.copysign(min(abs(wheel_speed), max(abs(wheel_speed) / 2.0, SWING_CREEP_FLOOR_MPS)),
                                        wheel_speed)
                if abs(halved_) < abs(wheel_speed):
                    swing_[2] = halved_
                wheel_speed = halved_
        if obstacle is not None and options.obstacle_act:
            # A step wheel target locked an odometry wheel (L3c v35/v36 seed 4:
            # the held pose lost 1.85 and 2.80 cm). The final wheel speed is
            # slewed -- braking at the stopping model's deceleration, pulling
            # away at COMMAND_ACCEL_MPS2 -- and the permission's own limit (a
            # sensor falling silent included) and the e-stop probe still cut
            # it as a step, the stop their distances were measured with
            # (Codex checkpoint 6 P1). The steering creep is slewed too: as a
            # step from 0.6 m/s it skidded a rear wheel and the held pose
            # fell 3 cm behind (L3c v43 seed 1, pocket_obstacle).
            # The deceleration is read only on a braking tick and the cap after the slew, as before the
            # extraction: both are recorded reads and a replay compares their order.
            prev_speed_ = state.get("command_speed", 0.0)

            def capped_(wheel_speed):
                wheel_speed = slew_cap_stop(prev_speed_, wheel_speed,
                                            decel_mps2=lambda: obstacle["layer"].permission.config.stopping.decel_mps2,
                                            accel_mps2=COMMAND_ACCEL_MPS2, dt=dt, cap_mps=None)
                cap = obstacle.get("permission_cap")
                if cap is not None and cap[0] == t and abs(wheel_speed) > cap[1]:
                    wheel_speed = math.copysign(cap[1], wheel_speed)
                if getattr(options, "low_clearance_guard", "off") == "on":
                    wheel_speed = self._low_clearance_capped(t, wheel_speed)
                if estop_holding or safety_hold or field_open_:
                    wheel_speed = 0.0
                if observe_stop_:
                    wheel_speed = 0.0  # the start backoff's guard stopped it: the same step as the e-stop's
                if escape_stop_:
                    wheel_speed = 0.0  # a released escape's guard stopped it: the same step as the e-stop's
                if endpoint_stop_:
                    wheel_speed = 0.0  # transport plan PR-b 1: a final goal missed -- the same step as the e-stop's
                return wheel_speed

            if swing_ is not None and swing_[2] is not None:
                swing_[3] = capped_(swing_[3])  # what the creep would have sent (the swing creep's option only)
            wheel_speed = capped_(wheel_speed)
            state["command_speed"] = wheel_speed
        elif getattr(options, "low_clearance_guard", "off") == "on":
            # no slew without the obstacle layer: the guard's cap as a step (plan D4)
            wheel_speed = self._low_clearance_capped(t, wheel_speed)
            if swing_ is not None and swing_[2] is not None:
                swing_[3] = self._low_clearance_capped(t, swing_[3])
        if play is not None and getattr(self, "_play_presteer_t", None) == t:
            wheel_speed = 0.0  # the standing presteer (D2b): nothing translates while the contact side is unknown
            if obstacle is not None and options.obstacle_act:
                state["command_speed"] = 0.0
        if getattr(self, "standing_steer_t", None) == t:
            # docs/plans/2026-12-11-real-blocked-escape.md section 8 (Codex r4 P1): the standing steer's frame turns the
            # steering only -- both wheels cut to zero whatever the slew carried
            wheel_speed = 0.0
            if obstacle is not None:
                state["command_speed"] = 0.0
        if swing_ is not None and wheel_speed != 0.0 and wheel_curvature is not None:
            # whether the half sent less than the creep would have, through the same slew and caps
            less_ = swing_[2] is not None and abs(wheel_speed) < abs(float(swing_[3])) - 1e-9
            self._swing_creep_note(t, swing_[0], swing_[1], less_)
            self.swing_less_now = less_
        if wheel_curvature is None:  # a latched refusal on an unknown steering: zero wheels, no curvature
            drive = kin.stopped(steering_command)
        else:
            drive = kin.command(wheel_speed, wheel_curvature)
        asked_ = getattr(self, "steer_asked", None)
        if asked_ is not None and asked_["t"] == t and getattr(play, "everywhere", False):
            steering_command[0] = slew_start(float(steering_command[0]), asked_["motor_rad"], asked_["q_rad"])
        kin.slew_steering(steering_command, target_steering, dt)
        drive = kin.finalize(drive, steering_command)
        # Plan D8 S4a-1 ⓪: what the wheels and steering run this tick, for the recorder --
        # the speed after the Ackermann wheel-rate limit (Codex review P3).
        state["applied_command"] = (float(drive.speed_mps), [float(v) for v in steering_command])
        if near is not None and near["tracker"] is not None:
            near["commands"].add(t + dt, drive.speed_mps)  # the interval [t, t + dt]
        return SimpleNamespace(drive=drive, steering_command=steering_command, actual_steering=actual_steering,
                               requested_speed=requested_speed)

    def _low_clearance_capped(self, t: float, wheel_speed: float) -> float:
        """The wheel speed under this tick's low-clearance cap (sign kept; plan D4)."""
        cap = getattr(self, "_low_clearance_cap", None)
        if cap is not None and cap[0] == t and abs(wheel_speed) > cap[1]:
            return math.copysign(cap[1], wheel_speed)
        return wheel_speed

    # --- M-a1 slice 6a: closures moved from run(), statement for statement ---
    def cusp_excluded(self, phase_) -> str | None:
        """K2: where another rule owns a cusp stop -- D7 transport (docking accepted or re-approaching,
        whatever --d7-docking says), a held S4c-3 realignment, the legacy tracker profile."""
        options = self.options
        realign_active = self.realign_active
        slam = self.slam
        if options.tracker_profile == "20260921":
            return "tracker_profile"
        if phase_ == "transport" and slam is not None and (
            slam["docking"].get("accepted_any") or slam["docking"].get("reapproach")
        ):
            return "d7_transport"
        if phase_ == "observe" and slam is not None and slam["tracker"].mode == "holding" and realign_active():
            return "realign_held"
        return None

    def cusp_stopped(self) -> bool:
        """K1's stopped: standing with a zero command applied at the wheels on the last tick."""
        cusp_standing = self.hooks.cusp_standing
        state = self.state
        return cusp_standing() and state.get("applied_command", (None, None))[0] == 0.0

    def cusp_heading_end(self, tracking_now) -> dict:
        """The tracking result a hold record keeps (fix A)."""
        return {"status": tracking_now.status, "failure": tracking_now.failure,
                "position_error_m": tracking_now.position_error_m, "yaw_error_rad": tracking_now.yaw_error_rad}

    def cusp_heading_offset(self, tracker_, progress_m, pose) -> tuple[float, float]:
        """Signed lateral and heading offset of pose from tracker_'s path at progress_m."""
        path_ = tracker_._poses
        i_ = int(np.clip(np.searchsorted(tracker_._distance, progress_m, side="right") - 1, 0, len(path_) - 2))
        f_ = float(np.clip((progress_m - tracker_._distance[i_]) / tracker_._lengths[i_], 0.0, 1.0))
        point_ = path_[i_, :2] + f_ * (path_[i_ + 1, :2] - path_[i_, :2])
        y0_, y1_ = float(path_[i_, 2]), float(path_[i_ + 1, 2])
        yaw_ = y0_ + f_ * math.atan2(math.sin(y1_ - y0_), math.cos(y1_ - y0_))
        d_ = np.asarray(pose[:2], dtype=float) - point_
        return (float(math.cos(yaw_) * d_[1] - math.sin(yaw_) * d_[0]),
                math.atan2(math.sin(float(pose[2]) - yaw_), math.cos(float(pose[2]) - yaw_)))

    def cusp_alive(self, now_s) -> bool:
        """Every obstacle sensor within its timeout -- checked every tick: a silent one sends no scan."""
        obstacle = self.obstacle
        if obstacle is None:
            return True
        layer_ = obstacle["layer"]
        timeout_ = layer_.permission.config.sensor_timeout_s
        return all(now_s - last_ <= timeout_ for last_ in layer_.last_scan_s.values())

    def cusp_scan_id(self, now_s):
        """Which scan a standing decision belongs to: the obstacle layer's last stamp (0.1 s without one). With a layer
        worker (real-time plan 5.28 D3) the stamp of the scan the installed snapshot checked: the decision reads that
        snapshot, so a scan received but not yet installed is not consumed on the older one."""
        obstacle = self.obstacle
        if obstacle is not None:
            if "checked_stamp" in obstacle:
                return obstacle["checked_stamp"]
            return obstacle.get("last_stamp")
        return math.floor(now_s * 10.0 + 1e-9)

    def cusp_ownership(self, now_s, rear_now, command_mps) -> tuple[bool, dict | None]:
        """K2: whether the obstacle side leaves this stop alone, judged on the layer's latest snapshot
        now -- the current leg's path ahead and the e-stop arc at the held curvature in the leg's
        direction (the permission's own cap, max(|command|, |measured|)) unblocked and every sensor
        alive. Without a layer the planner obstacles alone decide, so the stall handling owns it."""
        held_kappa = self.hooks.held_kappa
        loaded = self.hooks.loaded()
        ms = self.ms
        obstacle = self.obstacle
        real_ = self._real_vehicle()
        # (4d-2a: the real truck's arc reads the safety speed, never the tracker's -- truth audit 3a)
        signed_speed = None if real_ else self.hooks.signed_speed()
        trackers = self.trackers
        if obstacle is None:
            return True, None
        layer_ = obstacle["layer"]
        if layer_.snapshot is None:
            return False, {"time_s": now_s, "why": "no_snapshot"}
        leg_, dir_ = trackers[ms.phase].leg_ahead()
        pose_ = tuple(float(v) for v in rear_now)
        kappa_ = held_kappa()
        path_ = layer_.check_candidate(leg_, current_pose=pose_, direction=dir_, loaded=loaded)
        if not real_:
            arc_ = layer_.check_arc_candidate(
                current_pose=pose_, curvature_inv_m=kappa_, direction=dir_, loaded=loaded,
                cap_mps=max(abs(float(command_mps)), abs(float(signed_speed))),
            )
        else:
            speed_ = self.safety_speed()
            if self._speed_hold(speed_):
                return False, {"time_s": now_s, "why": "safety_speed_invalid"}
            # every direction the truck may move in (the leg's, the measured speed's, the command's), at the largest
            # of the speeds it may have (4d-1's rule): any blocked arc keeps the stop with the obstacle side
            dirs_ = [dir_]
            for d_ in (speed_.directions if speed_.bound_mps > 0.0 else ()):
                if d_ not in dirs_:
                    dirs_.append(d_)
            if float(command_mps) != 0.0 and (1 if command_mps > 0 else -1) not in dirs_:
                dirs_.append(1 if command_mps > 0 else -1)
            cap_ = max(abs(float(command_mps)), speed_.bound_mps)
            arcs_ = [layer_.check_arc_candidate(current_pose=pose_, curvature_inv_m=kappa_, direction=d_,
                                                loaded=loaded, cap_mps=cap_) for d_ in dirs_]
            arc_ = next((a_ for a_ in arcs_ if a_.blocked is not None), arcs_[0])
        timeout_ = layer_.permission.config.sensor_timeout_s
        silent_ = sorted(name_ for name_, last_ in layer_.last_scan_s.items() if now_s - last_ > timeout_)
        record_ = {
            "time_s": now_s, "path": path_.blocked, "path_verified_m": path_.verified_m, "arc": arc_.blocked,
            "arc_verified_m": arc_.verified_m, "kappa_inv_m": kappa_, "silent": silent_,
        }
        return path_.blocked is None and arc_.blocked is None and not silent_, record_

    def cusp_leg_checker(self):
        """K3: the leg's planner rectangles and bounds -- transport and return as their replans check
        them (leg_obstacles), observe as plan_observation_leg does (the pickup obstacle, the pickup and
        scene bounds)."""
        escape_leg = self.escape_leg
        geometry = self.geometry
        grid_planning = self.options.grid_planning
        grid_world = self.hooks.grid_world
        ms = self.ms
        obstacle = self.obstacle
        pickup_zone = self.options.pickup_zone
        scenario = self.options.scenario
        from forklift_core.planning.grid_collision import FootprintCollisionChecker as GridChecker
        from forklift_core.planning.pallet_mission import leg_obstacles

        if ms.phase in ("transport", "return_home"):
            return escape_leg(ms.phase)[2]
        pickup_ = None
        # A grid plan, and a --layout scene run on its prior map (options.pickup_prior; absent in older records),
        # never plan on the pickup pallet's true pose: the zone before recognition, the estimate after it.
        if grid_planning or getattr(self.options, "pickup_prior", False):
            known_ = obstacle.get("pickup_estimate")
            pickup_ = pickup_zone if known_ is None else Rectangle(
                known_.x_m, known_.y_m, geometry.pallet_depth_m, geometry.pallet_width_m, known_.yaw_rad
            )
        rects_, footprint_, bounds_ = leg_obstacles(
            "observe", grid_world(scenario), geometry, pickup_obstacle=pickup_, pickup_bounds=self.observe_bounds()
        )
        return GridChecker(rects_, footprint_, bounds_)

    def cusp_sensors(self, now_s, rear_now, trajectory, direction):
        """K3's sensor checks on the next leg's prefix: no unknown or edge cell within the stopping
        distance (at the leg's cruise, plus a step), no occupied cell anywhere in it (walking past
        unknown), the FREE evidence it relied on within the permission's age limit, sensors alive."""
        loaded = self.hooks.loaded()
        ms = self.ms
        obstacle = self.obstacle
        trackers = self.trackers
        layer_ = obstacle["layer"]
        pconf_ = layer_.permission.config
        pose_ = tuple(float(v) for v in rear_now)
        plain_ = layer_.check_candidate(trajectory, current_pose=pose_, direction=direction, loaded=loaded)
        passes_ = layer_.check_candidate(trajectory, current_pose=pose_, direction=direction, loaded=loaded,
                                         unknown_passes=True)
        stop_need_ = pconf_.stopping.distance_m(trackers[ms.phase].config.cruise_speed_mps) + pconf_.step_m
        unknown_near_ = plain_.blocked in ("unknown", "edge") and plain_.verified_m < stop_need_
        # Every FREE cell either walk relied on, past the first unknown too (Codex implementation review P1).
        age_ = now_s - min(plain_.oldest_free_s, passes_.oldest_free_s)
        silent_ = sorted(n_ for n_, last_ in layer_.last_scan_s.items() if now_s - last_ > pconf_.sensor_timeout_s)
        occupied_ = passes_.blocked == "occupied"
        ok_ = not unknown_near_ and not occupied_ and age_ <= pconf_.evidence_max_age_s and not silent_
        return ok_, occupied_, {
            "plain": plain_.blocked, "plain_verified_m": plain_.verified_m, "stop_need_m": stop_need_,
            "passes": passes_.blocked, "first_unknown_m": passes_.first_unknown_m,
            "evidence_age_s": age_ if math.isfinite(age_) else None, "silent": silent_,
        }

    REAL_CUSP_RELEASE_POSITION_M = 0.03  # the cusp's own acceptance, read as a straight line (Codex round 2)

    STAND_STEPS = 12  # of the next leg's check in one control tick
    STAND_MOVED = 0.005  # m, rad: the stand's pose moved this much: the check starts over

    def _others_on(self, way):
        """The registered pallets and the supports, which the LiDAR passes over, met by the truck's parts (and the
        carried pallet) along ``way`` as the transport's and the return's plans judge them: one a step."""
        from forklift_core.planning.pallet_mission import others_blocking

        kind = {"transport": "transport", "return_home": "return"}[self.ms.phase]
        return others_blocking(kind, self.hooks.grid_world(self.options.scenario), self.geometry, way)

    STAND_LEFT_MOVED = 0.002  # m, rad: the pose was corrected between the release and the first command (a stand
    # keeps corrections under 3 cm and 0.5 deg back, ``SLAM_STAND_CORRECTION``: one that comes is no jitter)

    def _stand_left_tick(self, t: float, rear, tracking):
        """After a stand's release, until the next leg's first command: that leg was checked from where the truck then
        stood. A pose corrected since by more than ``STAND_LEFT_MOVED`` is a stop replan from the new one (Codex r2
        P1); with none left the leg starts as at every gear change."""
        left, ms = self._stand_left, self.ms
        tracker = self.trackers.get(ms.phase)
        if (id(tracker) != left["tracker"] or int(tracker.leg_index) != left["leg"]
                or float(self.state.get("command_speed", 0.0)) != 0.0):
            self._stand_left = None
            return tracking
        at = left["row"]["rear"]
        moved = max(math.hypot(float(rear[0]) - at[0], float(rear[1]) - at[1]),
                    abs(math.remainder(float(rear[2]) - at[2], 2.0 * math.pi)))
        if moved <= self.STAND_LEFT_MOVED:
            return tracking
        self._stand_left, left["row"]["moved_m"] = None, moved
        if not self.stop_replan(t, "no_progress", left["stop"]):
            return tracking
        return replace(tracking, status="braking", speed_mps=0.0)

    _stand_left = None

    def _real_stand_decide(self, t: float, rear, tracking):
        """The real truck stood before a gear change, just outside the tracker's 8 mm window (``no_progress``; HIL
        31606: 8.0-8.5 mm left, then 5.4 s of stand and replan each): within the cusp's own acceptance (3 cm, 0.05 rad)
        the next leg starts from where it stands, as at every gear change, once that leg passes its checks from there
        -- ``next_leg_steps`` (the steering, the other pallets and the field) over the ticks of the stand, then the
        obstacle map's newest snapshot; a pose corrected before it starts is ``_stand_left_tick``'s. Otherwise the stop's own rule replans it as before. Transport and return_home only: never at a pallet (B's stand, C's
        insert). The row goes to ``state["cusp_releases"]``."""
        from forklift_core.control import escape as esc

        ready, ms = self.real_cusp_ready, self.ms
        stop, tracker = ready["stop"], self.trackers.get(ms.phase)
        if not (getattr(self.options, "real_cusp_stand_release", False) and ms.phase in self.STOP_REPLAN_PHASES
                and ms.phase == stop["phase"] and tracker is not None and id(tracker) == ready["tracker"]
                and int(tracker.leg_index) == int(stop["leg"])
                and int(tracker.leg_end_index) < len(tracker.path_arrays()[0]) - 1):
            self.real_cusp_ready = self._stand_check = None
            return tracking
        bound_m, bound_rad = CUSP_STALL.cusp_tolerances(tracker.config)
        pose = tuple(float(v) for v in rear)
        why = None
        if tracking.status == "failed" or not (tracking.position_error_m <= bound_m
                                               and abs(tracking.yaw_error_rad) <= bound_rad):
            why = "errors"
        else:
            check = getattr(self, "_stand_check", None)
            if check is None or check["ready"] is not ready or max(
                    math.hypot(pose[0] - check["from"][0], pose[1] - check["from"][1]),
                    abs(math.remainder(pose[2] - check["from"][2], 2.0 * math.pi))) > self.STAND_MOVED:
                rects = self.cusp_leg_checker()
                check = self._stand_check = {
                    "ready": ready, "from": pose, "way": None,
                    "steps": CUSP_STALL.next_leg_steps(tracker, pose, lambda p: esc.rectangles_sweep_free(rects, [p]))}
            try:
                for _ in range(self.STAND_STEPS):
                    if check["way"] is None:
                        next(check["steps"])
            except StopIteration as done:
                why, check["way"] = done.value
                if why is None:
                    check["others"] = self._others_on(check["way"])
                    return tracking  # those and the obstacle map from the next tick on, one a tick
            if check["way"] is None:
                return tracking
            if why is None and check["others"] is not None:
                try:
                    next(check["others"])
                    next(check["others"])
                    return tracking
                except StopIteration as done:
                    check["others"] = None
                    if done.value is None:
                        return tracking
                    why = f"other_pallet:{done.value}"
            if why is None:
                layer = (self.obstacle or {}).get("layer")
                _, directions, _ = tracker.path_arrays()
                after = int(directions[min(tracker.leg_end_index + 1, len(directions) - 1)]) or 1
                blocked = None if layer is None else layer.next_leg_blocked(
                    check["way"], current_pose=pose, direction=after, loaded=self.hooks.loaded(),
                    speed_mps=tracker.config.cruise_speed_mps)
                why = None if blocked is None else f"obstacle:{blocked}"
        remaining = float(tracker.leg_remaining_m())
        if why is None and not tracker.release_cusp(True, within_m=bound_m):
            why = "remaining"
        self.real_cusp_ready = self._stand_check = None
        self.state.setdefault("cusp_releases", []).append({
            "t": float(t), "phase": ms.phase, "leg": int(stop["leg"]), "stop_t": float(stop["t"]),
            "reason": stop["reason"], "decision": "released" if why is None else "refused", "why": why,
            "bound_rad": bound_rad, "bound_m": bound_m, "rear": list(pose),
            "stop_position_error_m": float(stop["position_error_m"]), "stop_yaw_error_rad": float(stop["yaw_error_rad"]),
            "decided_position_error_m": float(tracking.position_error_m),
            "decided_yaw_error_rad": float(tracking.yaw_error_rad), "remaining_m": remaining})
        if why is not None:
            return tracking
        self._stand_left = {"tracker": id(tracker), "leg": int(tracker.leg_index), "stop": dict(stop),
                            "row": self.state["cusp_releases"][-1]}
        return replace(tracking, status="braking", speed_mps=0.0)

    def _real_cusp_decide(self, t: float, tracking):
        """Real cusp continue (lead 2026-12-06; docs/plans/2026-12-03-real-full-pipeline.md): the loop asked for a
        decision on a ``cusp_pending`` stop it saw stand (``real_cusp_ready``: the stop and its tracker). Judged on this
        tick's tracking, never the stop's (Codex round 1 P1): the same tracker and leg still held, a
        ``real_cusp_release_phases`` phase, not failed, position <= 3 cm and heading <= ``real_cusp_release_rad`` ->
        ``release_cusp`` (the next leg starts from the measured pose); otherwise ``fail_pending`` (the stop ends by its
        own rule). The row goes to ``state["cusp_releases"]`` with the stop's and the decision's errors. The tick
        itself stays at zero (``braking``): the next leg's first command is the next tick's update, after the loop's
        installing wait for the new leg (Codex round 1 P2). A stale ask (another tracker, leg or phase, no longer
        held) decides nothing."""
        ready, self.real_cusp_ready = self.real_cusp_ready, None
        ms, options = self.ms, self.options
        stop, tracker = ready["stop"], self.trackers.get(ms.phase)
        bound = getattr(options, "real_cusp_release_rad", None)
        if not (bound is not None and ms.phase in (getattr(options, "real_cusp_release_phases", ()) or ())
                and ms.phase == stop["phase"] and tracker is not None and id(tracker) == ready["tracker"]
                and int(tracker.leg_index) == int(stop["leg"]) and tracking.cusp_pending):
            return tracking
        ok_ = (tracking.status != "failed" and tracking.position_error_m <= self.REAL_CUSP_RELEASE_POSITION_M
               and abs(tracking.yaw_error_rad) <= float(bound))
        released = bool(ok_ and tracker.release_cusp(True))
        if not released:
            tracker.fail_pending()
        self.state.setdefault("cusp_releases", []).append({
            "t": float(t), "phase": ms.phase, "leg": int(stop["leg"]), "stop_t": float(stop["t"]),
            "decision": "released" if released else "refused", "bound_rad": float(bound),
            "bound_m": self.REAL_CUSP_RELEASE_POSITION_M,
            "stop_position_error_m": float(stop["position_error_m"]), "stop_yaw_error_rad": float(stop["yaw_error_rad"]),
            "decided_position_error_m": float(tracking.position_error_m),
            "decided_yaw_error_rad": float(tracking.yaw_error_rad), "remaining_m": float(stop["remaining_m"])})
        if released:
            return replace(tracking, status="braking", speed_mps=0.0, cusp_pending=False)
        return replace(tracking, status="failed", speed_mps=0.0, cusp_pending=False, failure="endpoint_heading")

    def _return_cusp_replan(self, t: float, rear, tracking, signed_speed: float, dt: float, step: int):
        """docs/plans/2026-10-31-return-cusp-replan.md D1: a heading failure at a return_home cusp, after the cusp
        heading hold (it may have latched it this tick), is braked at zero until the truck stands, then the return is
        planned again from there as the goal-stall recovery plans it -- a held SLAM released first, no turnaround, no
        start backoff, no tight retry -- at most ``return_cusp_replans`` times per return (0: off, as before).
        Returns ``tracking`` and ``rear``."""
        ms, state, obstacle, slam, hooks, options = self.ms, self.state, self.obstacle, self.slam, self.hooks, self.options
        budget = int(getattr(options, "return_cusp_replans", 0) or 0)
        if budget <= 0:
            return tracking, rear  # off: nothing read or written, every earlier run
        trackers = self.trackers
        if not (ms.phase == "return_home" and tracking.status == "failed"
                and tracking.failure == "endpoint_heading" and tracking.at_cusp and not tracking.off_path
                and len(state.get("return_cusp_replans", ())) < budget):
            self._return_cusp_wait = None  # a wait belongs to one failure on one tracker (Codex impl review P2-2)
            return tracking, rear
        if slam is not None:
            stopped = bool(slam["stop_now"])
        else:  # the commanded speed is forced to zero below; the stand is the true one
            stopped = (float(np.linalg.norm(self._truth("truth_velocity")[:2])) <= trackers[ms.phase].config.stop_speed_mps
                       and abs(float(self._truth("truth_yaw_rate"))) <= options.cusp_stop_yaw_rate_radps)
        # Its own stand count, keyed to this phase's tracker: a path replaced while it waited (an obstacle replan, a
        # resume) starts the count again, and the transport's ms.cusp_stop_ticks is left alone.
        key = (ms.phase, id(trackers[ms.phase]))
        wait = getattr(self, "_return_cusp_wait", None)
        if wait is None or wait["key"] != key:
            # Where the rule first acted on this failure (the batch tells a run it touched from one it did not:
            # docs/plans/2026-11-01-return-cusp-replan-batch.md 5)
            state.setdefault("return_cusp_waits", []).append(
                {"time_s": t, "loop_step": step, "rear_pose": np.asarray(rear, dtype=float).tolist(),
                 "position_error_m": tracking.position_error_m, "yaw_error_rad": tracking.yaw_error_rad,
                 "replans_before": len(state.get("return_cusp_replans", ()))})
        ticks = (wait["ticks"] if wait is not None and wait["key"] == key else 0) + 1 if stopped else 0
        self._return_cusp_wait = {"key": key, "ticks": ticks}
        if ticks < options.cusp_stop_needed:
            # Zero, not the failed tracker's last command (BF s6 left 0.0095 m/s, Codex plan review 2).
            return replace(tracking, status="braking", speed_mps=0.0), rear
        self._return_cusp_wait = None
        record = {"time_s": t, "loop_step": step, "rear_pose": np.asarray(rear, dtype=float).tolist(),
                  "position_error_m": tracking.position_error_m, "yaw_error_rad": tracking.yaw_error_rad,
                  "released": None}
        if slam is not None and slam["tracker"].mode == "holding":
            # As before the goal-stall replan: a long new return must not be driven held (Codex plan review 2 P2-2).
            jump_m, jump_rad = self.release_slam(hooks.slam_odom_base())
            slam["holds"].append({"phase": ms.phase, "time_s": t, "event": "release_before_return_cusp_replan",
                                  "jump_m": jump_m, "jump_rad": jump_rad})
            record["released"] = {"jump_m": jump_m, "jump_rad": jump_rad}
            rear_now = hooks.slam_rear(hooks.now_s())
            if obstacle is not None and slam["tracker"].applied is not None:
                obstacle["applied"] = tuple(float(v) for v in slam["tracker"].applied[0])
                obstacle["version"] += 1
                obstacle["reprojections"] = obstacle.get("reprojections", 0) + 1
                obstacle["layer"].refresh(
                    t, obstacle["applied"], obstacle["version"],
                    current_pose=tuple(float(v) for v in rear_now), path_ahead=np.array([rear_now]), loaded=False,
                )
            rear = np.asarray(rear_now, dtype=float)
            hooks.set_rear(rear)  # the runner's closures (grid_kwargs) read its rear
        start = PlanningPose(float(rear[0]), float(rear[1]), float(rear[2]))
        record["plan_start_pose"] = [start.x_m, start.y_m, start.yaw_rad]  # after a release, not the failure's pose
        scenario_ = options.scenario if slam is None else slam.get("return_scenario", options.scenario)
        grid_world, grid_kwargs, plan_return_leg = hooks.grid_world, hooks.grid_kwargs, hooks.plan_return_leg
        replan_start = hooks.wall()
        replanned = plan_return_leg(
            grid_world(scenario_), start, options.return_to_pose, options.planner_config,
            geometry=self.geometry, travel_config=options.travel_config, **grid_kwargs(None),
        )
        wall_s = hooks.wall() - replan_start
        state["planning_wall_s"] = (state.get("planning_wall_s") or 0.0) + wall_s
        record.update(status=replanned.status, planning_wall_s=wall_s,
                      search_attempts=[list(a) for a in (getattr(replanned, "search_attempts", None) or ())],
                      path=hooks.path_record(replanned) if replanned.success else None,
                      replaced_path=hooks.path_record(self.paths[ms.phase]))
        state.setdefault("return_cusp_replans", []).append(record)  # made at the first one: off adds no key
        hooks.require(replanned.success, f"return_cusp_replan_failed: {failed_plan_reason(replanned)}")
        self.paths[ms.phase] = replanned
        state.setdefault("paths", {})[ms.phase] = hooks.path_record(replanned)
        hooks.write_paths()
        hooks.show_path(replanned, "Return", (0.55, 0.2, 0.85))
        trackers[ms.phase] = RearAxlePathTracker(replanned.poses, replanned.directions, replanned.curvatures_inv_m,
                                                 trackers[ms.phase].config)
        if obstacle is not None:
            obstacle.setdefault("progress", {}).clear()  # as the transport's cusp replan
        ms.phase_started = t
        tracking = trackers[ms.phase].update(rear, signed_speed, dt)
        ms.last_tracking = tracking
        return tracking, rear

    def cusp_end_recovered(self, goal: bool) -> bool:
        """A short next leg's end missed (in heading, or a stall at the final goal -- cusp design
        amendment) that an existing rule recovers within its budget: a transport cusp by the cusp
        replan, a transport or return goal by the stall replan (SLAM only); a return cusp and the
        observe leg are refused."""
        max_cusp_replans = self.options.max_cusp_replans
        ms = self.ms
        slam = self.slam
        state = self.state
        if ms.phase == "transport" and not goal:
            return len(state["cusp_replans"]) < max_cusp_replans
        if ms.phase in ("transport", "return_home") and goal and slam is not None:
            return len(state["stall_replans"]) < 2
        return False

    def cusp_tick(self, now_s, rear_now, raw_, tracking_, retry_stand) -> tuple:
        """K2/K3 for this tick: (tracking, hold the steering); a hand-off forces the obstacle replan,
        an unrecoverable stall ends the run."""
        require = self.hooks.require  # a module-level function of the runner
        cusp_alive = self.cusp_alive
        cusp_end_recovered = self.cusp_end_recovered
        cusp_excluded = self.cusp_excluded
        cusp_leg_checker = self.cusp_leg_checker
        cusp_monitor = self.hooks.cusp_monitor()
        cusp_ownership = self.cusp_ownership
        cusp_scan_id = self.cusp_scan_id
        cusp_sensors = self.cusp_sensors
        cusp_standing = self.hooks.cusp_standing
        cusp_stopped = self.cusp_stopped
        dt = self.options.dt
        dump_tracking = self.hooks.dump_tracking
        grid_planning = self.options.grid_planning
        loaded = self.hooks.loaded()
        ms = self.ms
        obstacle = self.obstacle
        signed_speed = self.hooks.signed_speed()
        trackers = self.trackers
        from forklift_core.control import escape as esc

        tracker_ = trackers[ms.phase]
        pose_ = tuple(float(v) for v in rear_now)

        def judge_now(latch_):
            return CUSP_STALL.judge(
                tracker_, rear_now, raw_, latch_.cache, end_recovered=cusp_end_recovered,
                sweep_free=lambda trajectory_: esc.rectangles_sweep_free(cusp_leg_checker(), trajectory_),
                sensors=(lambda trajectory_, direction_: cusp_sensors(now_s, rear_now, trajectory_, direction_))
                if obstacle is not None else None,
            )

        def replan_pending():
            return obstacle is not None and (
                obstacle.get("force_replan") == ms.phase or bool(obstacle.get("replan_wait", {}).get(ms.phase))
            )

        def prefix_occupied(latch_):
            return obstacle["layer"].check_candidate(
                latch_.prefix_trajectory, current_pose=pose_, direction=latch_.hand_direction, loaded=loaded,
                unknown_passes=True,
            ).blocked == "occupied"

        result_ = cusp_monitor.tick(
            now_s, ms.phase, tracker_, raw_, tracking_, rear=rear_now, excluded=cusp_excluded(ms.phase),
            retry_stand=bool(retry_stand), standing=cusp_standing, stopped=cusp_stopped,
            alive=lambda: cusp_alive(now_s),
            ownership=lambda command_: cusp_ownership(now_s, rear_now, command_), judge_now=judge_now,
            scan_id=lambda: cusp_scan_id(now_s), replan_pending=replan_pending, prefix_occupied=prefix_occupied,
            release_update=lambda: tracker_.update(rear_now, signed_speed, dt),
            watch_since_s=(obstacle.get("progress", {}).get("since_s") if obstacle is not None else None),
        )
        if result_.force_replan and obstacle is not None:
            if grid_planning:
                obstacle["force_replan"] = ms.phase
            elif self.scene_replan_allowed():
                # Scene-mode replan plan 2.2: the hand-off goes to the device (no grid replan in a scene layout).
                why_ = self.scene_replan_raise(now_s, "cusp_handed", rear_now, detail={"latch": "handed"})
                require(why_ is None, why_ or "")
                return replace(result_.tracking, speed_mps=0.0), True
            elif cusp_monitor.latch is not None:
                # The obstacle replan exists only with grid planning (Codex implementation review P1).
                cusp_monitor.latch.record["events"].append({"time_s": now_s, "event": "force_skipped_no_grid"})
        if result_.end is not None:
            if result_.end == "cusp_position_stall" and self.scene_replan_allowed():
                # Scene-mode replan plan 2.2 (the stall recovery design v7 revised): a stall refused on its pose bounds
                # after its stop was confirmed is planned again from where the truck stands, not ended.
                rec_ = cusp_monitor.latch.record if cusp_monitor.latch is not None else {}
                why_ = self.scene_replan_raise(now_s, "cusp_pose", rear_now, deviation={
                    "position_m": rec_.get("position_error_m"), "yaw_rad": rec_.get("yaw_error_rad"),
                    "far": bool((rec_.get("judged") or {}).get("far")) if isinstance(rec_.get("judged"), dict) else None})
                require(why_ is None, why_ or "")
                return replace(result_.tracking, speed_mps=0.0), True
            dump_tracking(result_.end, result_.tracking)
            require(False, result_.end)
        return result_.tracking, result_.hold

    # --- M-a1 slice 6b: closures moved from run(), statement for statement ---
    def set_withdraw(self, poses) -> None:
        paths = self.paths
        path_record = self.hooks.path_record  # a runner module-level name
        state = self.state
        trackers = self.trackers
        paths["withdraw"] = replace(paths["withdraw"], poses=np.asarray(poses, dtype=float))
        state["paths"]["withdraw"] = path_record(paths["withdraw"])
        trackers["withdraw"] = RearAxlePathTracker(
            paths["withdraw"].poses,
            paths["withdraw"].directions,
            paths["withdraw"].curvatures_inv_m,
            trackers["withdraw"].config,
        )

    def move_withdraw(self, frame_change) -> None:
        """The withdraw follows the docked goal: move it by the goal's change."""
        paths = self.paths
        set_withdraw = self.set_withdraw
        if "withdraw" in paths:
            set_withdraw(np.array([compose(tuple(frame_change), tuple(pose)) for pose in paths["withdraw"].poses]))

    def docking_stop_config(self):
        """A stop to look, judged like arm_docking's (3 cm, 0.05 rad)."""
        slam = self.slam
        trackers = self.trackers
        base_ = slam.get("transport_config", trackers["transport"].config)
        return replace(base_, position_tolerance_m=0.03, yaw_tolerance_rad=0.05)

    def reapproach_tracker_config(self):
        """Leg-failures plan B2 (docs/plans/2026-10-25-leg-failures.md): the D7 re-approach's dry run and its tracker
        -- the docking stop's, its cruise capped at ``d7_reapproach_cruise_mps`` when a launcher sets one (None: as
        before). The round-two stop keeps docking_stop_config itself."""
        base_ = self.docking_stop_config()
        cap_ = getattr(self.options, "d7_reapproach_cruise_mps", None)
        return base_ if cap_ is None else replace(base_, cruise_speed_mps=min(base_.cruise_speed_mps, float(cap_)))

    def reapproach_planner_config(self, config):
        """Leg-failures plan B1: the re-approach plans with its curvature limit capped at
        ``d7_reapproach_curvature_inv_m`` when a launcher sets one -- a gentler S whose reversal the steering rate
        follows (None: the config as given). The curvature ladder's margin is not used here
        (docs/plans/2026-12-11-mission-curvature-ladder.md D4: its box, length and dry-run checks follow the search)."""
        if getattr(config, "margin_ratio", None) is not None:
            config = replace(config, margin_ratio=None)
        cap_ = getattr(self.options, "d7_reapproach_curvature_inv_m", None)
        if cap_ is None:
            return config
        return replace(config, curvature_limit_inv_m=min(config.curvature_limit_inv_m, float(cap_)))

    def unaligned_delivery_check(self) -> None:
        """The delivery straight about to be driven with no accepted docking (docs/plans/2026-10-22-slot-anchored-
        neighbours.md 2.3): the runner's hook re-checks it as it was checked before slot anchors -- None, or the
        anchored pallets whose estimates block it, and the mission ends before the straight. No hook: nothing."""
        refusal = getattr(self.hooks, "unaligned_delivery_refusal", None)
        if refusal is None:
            return
        anchored = refusal()
        self.hooks.require(anchored is None, f"session_anchor_unaligned:{anchored}")

    def arm_docking(self) -> None:
        """Drive transport only to where its delivery straight begins (v3.8)."""
        final_straight_prefix = self.hooks.final_straight_prefix
        geometry = self.geometry
        paths = self.paths
        slam = self.slam
        trackers = self.trackers
        docking = slam["docking"]
        if docking["status"] not in ("pending", "armed") or self.leg_unsearched("transport"):
            return  # (the live leg arms it on its own path)
        full = paths["transport"]
        # The current round's stop: 1.5 m, then 0.4 m (Codex 5de6c3a P2).
        prefix = final_straight_prefix(full, docking.get("keep_m", geometry.delivery_straight_m))
        if prefix is None:
            docking["status"] = "no_final_straight"
            self.unaligned_delivery_check()  # the straight is driven without a docking (Codex CT-1 PR 4 plan r4 P2)
            return
        docking.update(
            status="armed",
            delivery_rear=[float(v) for v in full.poses[-1]],
            predelivery_rear=[float(v) for v in prefix.poses[-1]],
        )
        # A stop to look, not a final goal: judged like an observe stop (3 cm,
        # 0.05 rad); the docked straight that follows keeps the 8 mm goal.
        slam.setdefault("transport_config", trackers["transport"].config)
        trackers["transport"] = RearAxlePathTracker(
            prefix.poses,
            prefix.directions,
            prefix.curvatures_inv_m,
            replace(
                slam["transport_config"],
                position_tolerance_m=0.03,
                yaw_tolerance_rad=0.05,
            ),
        )

    def reapproach_plan(self, start_rear, line, config=None):
        """Plan D7c ③: the re-approach to the docking line's start, accepted only
        inside its box and length, and when the transport tracker's dry run stops
        at the line start within the stop's tolerance."""
        time = self.hooks.time_module()  # the runner's time (the recorded Clock proxy when recording)
        bicycle_rollout = self.hooks.bicycle_rollout
        docking_stop_config = self.reapproach_tracker_config  # B2: the tracker install_reapproach puts in
        geometry = self.geometry
        grid_kwargs = self.hooks.grid_kwargs
        grid_world = self.hooks.grid_world
        plan_docking_reapproach = self.hooks.plan_docking_reapproach
        planner_config = self.options.planner_config
        scenario = self.options.scenario
        slam = self.slam
        planned_at = time.monotonic()
        # The grid around the start pose (after a release: the released one, Codex
        # D7c impl P1-2), and an obstacle replan's shared budget when one runs (P1-1).
        grid_ = grid_kwargs(None, own=tuple(float(v) for v in start_rear))
        deadline_ = grid_.get("deadline")
        path, record = plan_docking_reapproach(
            grid_world(slam.get("transport_scenario", scenario)),
            PlanningPose(*(float(v) for v in start_rear)),
            PlanningPose(*(float(v) for v in line)),
            self.reapproach_planner_config(config if config is not None else self.loaded_planner_configs()[0]),
            geometry=geometry,
            keep_m=geometry.delivery_straight_m,
            deadline=deadline_ if deadline_ is not None else SearchBudget(determinism.budget(20.0)),
            **({"occupancy": grid_["occupancy"]} if "occupancy" in grid_ else {}),
        )
        record["planning_wall_s"] = time.monotonic() - planned_at
        if path is not None:
            dry = bicycle_rollout(
                path.poses, path.directions, path.curvatures_inv_m, docking_stop_config(), np.asarray(start_rear)
            )
            record["dry_run"] = {k: v for k, v in asdict(dry).items() if k != "trajectory"}
            if not (dry.status == "arrived" and dry.position_error_m <= 0.03 and abs(dry.yaw_error_rad) <= 0.05):
                record["refused"] = "dry_run"
                path = None
        return path, record

    def install_reapproach(self, t: float, path, goal) -> None:
        """Plan D7c ④: the re-approach replaces the transport path; the docking waits
        at its end (no arm_docking: a re-approach may end on a reverse curve)."""
        path_record = self.hooks.path_record  # a runner module-level name
        add_path_display = self.hooks.add_path_display
        docking_stop_config = self.reapproach_tracker_config  # B2: the config its dry run was accepted with
        geometry = self.geometry
        ms = self.ms
        obstacle = self.obstacle
        paths = self.paths
        slam = self.slam
        stage = self._stage()
        state = self.state
        trackers = self.trackers
        state.setdefault("paths_replaced", []).append(
            {"leg": "transport", "time_s": t, "by": "reapproach", "path": state["paths"].get("transport")})
        paths["transport"] = path
        state["paths"]["transport"] = path_record(path)
        self.hooks.write_paths()
        add_path_display(stage, path, "Transport", (1.0, 0.65, 0.04))
        # the transport's own settings stay the base of later stops (B2's capped cruise is the re-approach's alone)
        slam.setdefault("transport_config", trackers["transport"].config)
        trackers["transport"] = RearAxlePathTracker(
            path.poses, path.directions, path.curvatures_inv_m, docking_stop_config()
        )
        slam["docking"].update(
            status="armed", round=1, keep_m=geometry.delivery_straight_m, reapproach=True,
            await_retry_match=True, retry_seed_goal=[float(v) for v in goal],
        )
        self.hold_reapproach(t, path.length_m)  # re-approach hold plan H1 (off: nothing)
        if obstacle is not None:
            if obstacle.get("backoff", {}).get("phase") == "transport":
                obstacle.pop("backoff")
            obstacle.setdefault("replan_wait", {}).pop("transport", None)
            obstacle.setdefault("progress", {}).clear()
        ms.phase_started = t

    # Re-approach hold plan (docs/plans/2026-10-25-reapproach-slam-hold.md) E1 exits
    REAPPROACH_HOLD_GAP_M = 0.12  # the delivery straight's lateral box (straight_from_pose max_lateral_m)
    REAPPROACH_HOLD_GAP_RAD = 0.08  # and its yaw box (max_yaw_rad)
    REAPPROACH_HOLD_TIME_S = 40.0  # work time; recorded re-approaches took 2.2-23.6 s

    def hold_reapproach(self, t: float, length_m: float) -> None:
        """Plan H1: hold the SLAM correction through a D7 re-approach (``--d7-reapproach-hold on``), from its install to
        the retry match at the line start -- the correction steps it would otherwise follow stall it at a cusp. Not
        once its docking spent the exits (``reapproach_hold_spent``), nor when the tracker is not tracking."""
        slam = self.slam
        if getattr(self.options, "d7_reapproach_hold", "off") != "on" or slam is None:
            return
        docking = slam["docking"]
        if docking.get("reapproach_hold_spent") or slam["tracker"].mode != "tracking":
            return
        self.hold_slam(t, held_frame_pallet=False)
        docking["reapproach_hold"] = {"since_s": float(t), "length_m": float(length_m)}
        slam["holds"].append({"phase": self.ms.phase, "time_s": t, "event": "hold_reapproach",
                              "length_m": float(length_m)})

    def reapproach_hold_exit_due(self, t: float) -> str | None:
        """Plan E1: why the re-approach hold must end now -- the received correction off the applied one by more than
        the docking straight's box at this odometry (``correction_gap``), the hold's travel past max(2L, L + 2 m)
        (``hold_travel``) or its work time past 40 s (``hold_time``); None while it may go on, or without one."""
        slam = self.slam
        if slam is None or self.ms.phase != "transport":
            return None
        docking = slam["docking"]
        hold = docking.get("reapproach_hold")
        tracker = slam["tracker"]
        if hold is None or not docking.get("reapproach") or tracker.mode != "holding":
            return None
        if tracker.received is not None and tracker.applied is not None:
            # both on the same present odometry, as release() applies it; the received stamp is a liveness time
            odom = self.hooks.slam_odom_base()
            got, now = compose(tracker.received[0], odom), compose(tracker.applied[0], odom)
            gap_m = math.hypot(got[0] - now[0], got[1] - now[1])
            gap_rad = abs(math.atan2(math.sin(got[2] - now[2]), math.cos(got[2] - now[2])))
            if gap_m > self.REAPPROACH_HOLD_GAP_M or gap_rad > self.REAPPROACH_HOLD_GAP_RAD:
                return "correction_gap"
        length = hold["length_m"]
        if tracker.hold_travel_m > max(2.0 * length, length + 2.0):
            return "hold_travel"
        if self.commands.work_elapsed(hold["since_s"], t) > self.REAPPROACH_HOLD_TIME_S:
            return "hold_time"
        return None

    def reapproach_hold_exit(self, t: float, reason: str) -> None:
        """Plan E1, the truck standing: release the hold (the goal and withdraw carried), then -- the docking's first
        exit -- re-plan the re-approach from here and hold again, uncounted; a second exit leaves the hold and its
        watch off until this docking ends (the end-of-leg hold as on main)."""
        slam, state, geometry = self.slam, self.state, self.geometry
        docking = slam["docking"]
        used = int(docking.get("reapproach_hold_exits", 0))
        docking["reapproach_hold_exits"] = used + 1
        docking.pop("reapproach_hold", None)
        event = {"trigger": "h", "time_s": t, "counted": False, "exit": reason, "exit_number": used + 1}
        state.setdefault("docking_retries", []).append(event)
        event["release"] = self.release_and_carry(t)
        if used >= 1:
            docking["reapproach_hold_spent"] = True
            event["spent"] = True
            return
        goal = tuple(docking["previous_goal"])
        line = self.options.DOCKING_RETRY.line_start(goal, geometry.delivery_straight_m)
        start_now = self.hooks.slam_rear(t)
        path, record = self.reapproach_plan(start_now, line)
        event.update(goal=list(goal), line_start=list(line), start=[float(v) for v in start_now], plan=record)
        self.hooks.require(path is not None, f"docking_retry_no_plan:{record.get('refused')}:{record.get('status')}")
        self.install_reapproach(t, path, goal)

    def release_and_carry(self, t: float) -> dict:
        """Plan D7c: release a held correction; a goal still in the held frame moves
        with everything held by T = after o before^-1, once (docking_retry.py)."""
        DOCKING_RETRY = self.options.DOCKING_RETRY  # a runner module-level name
        loaded = self.hooks.loaded()
        ms = self.ms
        obstacle = self.obstacle
        paths = self.paths
        scenario = self.options.scenario
        set_withdraw = self.set_withdraw
        slam = self.slam
        slam_odom_base = self.hooks.slam_odom_base
        slam_rear = self.hooks.slam_rear
        docking = slam["docking"]
        if slam["tracker"].mode != "holding":
            return {"released": False}
        before = slam_rear(t)
        jump_m, jump_rad = self.release_slam(slam_odom_base())
        after = slam_rear(t)
        site = slam.get("transport_scenario", scenario).destination
        carry = DOCKING_RETRY.carry_on_release(
            docking,
            tuple(float(v) for v in before),
            tuple(float(v) for v in after),
            withdraw_poses=paths["withdraw"].poses if "withdraw" in paths else None,
            destination=(site.x_m, site.y_m, site.yaw_rad),
        )
        if carry["moved"]:
            if "withdraw" in paths:
                set_withdraw(carry["withdraw_poses"])
            sc_ = slam.get("transport_scenario", scenario)
            x_, y_, yaw_ = carry["destination"]
            slam["transport_scenario"] = replace(
                sc_, destination=replace(sc_.destination, x_m=x_, y_m=y_, yaw_rad=yaw_)
            )
        event = {"phase": ms.phase, "time_s": t, "event": "release_docking_retry", "jump_m": jump_m,
                 "jump_rad": jump_rad, "frame_change": carry["frame_change"], "goal_moved": carry["moved"]}
        slam["holds"].append(event)
        if obstacle is not None and slam["tracker"].applied is not None:
            # The grid is re-projected with the released correction before any
            # plan reads it, as for a stall replan's release (Codex checkpoint P1).
            obstacle["applied"] = tuple(float(v) for v in slam["tracker"].applied[0])
            obstacle["version"] += 1
            obstacle["reprojections"] = obstacle.get("reprojections", 0) + 1
            obstacle["layer"].refresh(
                t, obstacle["applied"], obstacle["version"],
                current_pose=tuple(float(v) for v in after),
                path_ahead=np.array([after]), loaded=loaded,
            )
        return {"released": True, **{k: event[k] for k in ("jump_m", "jump_rad", "frame_change", "goal_moved")},
                "rear": [float(v) for v in after]}

    def start_docking_retry(self, t: float, trigger: str, failure: str) -> None:
        """Plan D7c (delivery): release, plan back to the docking line's start, and
        match again on arrival. At most two per delivery; the third ends the run with
        the failure the retry replaced."""
        DOCKING_RETRY = self.options.DOCKING_RETRY  # a runner module-level name
        require = self.hooks.require  # a runner module-level name
        geometry = self.geometry
        install_reapproach = self.install_reapproach
        reapproach_plan = self.reapproach_plan
        release_and_carry = self.release_and_carry
        slam = self.slam
        slam_rear = self.hooks.slam_rear
        state = self.state
        retries = state.setdefault("docking_retries", [])
        require(sum(1 for r in retries if r.get("counted")) < 2, failure)
        event = {"trigger": trigger, "time_s": t, "counted": True, "replaces": failure}
        retries.append(event)
        if "previous_goal" not in slam["docking"]:
            # No match committed a goal (a refused first match): the prior, a map pose
            # that a release does not move (Codex D7c impl P2-4).
            slam["docking"]["previous_goal"] = list(slam["docking"]["delivery_rear_prior"])
            slam["docking"]["goal_frame"] = "map"
        event["release"] = release_and_carry(t)
        goal = tuple(slam["docking"]["previous_goal"])
        line = DOCKING_RETRY.line_start(goal, geometry.delivery_straight_m)
        start_now = slam_rear(t)
        path, record = reapproach_plan(start_now, line)
        event.update(goal=list(goal), goal_frame=slam["docking"].get("goal_frame"), line_start=list(line),
                     start=[float(v) for v in start_now], plan=record)
        require(path is not None, f"docking_retry_no_plan:{record.get('refused')}:{record.get('status')}")
        install_reapproach(t, path, goal)

    def transport_replan(self, start, config, travel):
        """The transport leg -- or, during a D7c re-approach, the re-approach to the
        docking line's start (an obstacle replan must not undo it: Codex D7c P2)."""
        DOCKING_RETRY = self.options.DOCKING_RETRY  # a runner module-level name
        geometry = self.geometry
        grid_kwargs = self.hooks.grid_kwargs
        grid_world = self.hooks.grid_world
        initial_time = self.options.initial_time
        plan_transport_leg = self.hooks.plan_transport_leg
        reapproach_plan = self.reapproach_plan
        scenario = self.options.scenario
        slam = self.slam
        state = self.state
        world = self.hooks.world()
        if slam is not None and slam["docking"].get("reapproach"):
            line = DOCKING_RETRY.line_start(slam["docking"]["previous_goal"], geometry.delivery_straight_m)
            path, record = reapproach_plan((start.x_m, start.y_m, start.yaw_rad), line, config)
            state.setdefault("docking_retries", []).append(
                {"trigger": "obstacle_replan", "time_s": world.current_time - initial_time, "counted": False,
                 "plan": record}
            )
            if path is not None:
                return path
            # A search failure keeps its own status (invalid_start / no_path drive the
            # zero-clearance retry -- Codex D7c impl P2-6); an operating refusal is named.
            status_ = record.get("status") if record.get("refused") == "no_path" else f"reapproach_{record.get('refused')}"
            return PlanResult(False, status_, np.empty((0, 3)), np.empty(0, dtype=np.int8), np.empty(0), 0.0,
                              int(record.get("expansions", 0)))
        return plan_transport_leg(
            grid_world(slam.get("transport_scenario", scenario) if slam is not None else scenario),
            start, config, geometry=geometry, travel_config=travel, **grid_kwargs(None),
        )

    PRECISION_CUMULATIVE_M = 0.20

    @classmethod
    def _precision_cumulative(cls, result, delivery):
        """D2's cumulative bound (plan 2026-10-22 open-zone docking): a weak-direction acceptance must not move the
        delivery goal more than 0.20 m from the first SLAM goal over all rounds -- a D7c re-approach seeds from the
        latest goal, so each round's own bound does not limit the sum. Measured as the goal positions' distance (a
        frame change of the whole path would mix in the yaw about the origin, Codex v4 P2)."""
        if not getattr(result, "accepted", False) or getattr(result, "reason", None) != "ok:precision":
            return result
        moved = math.hypot(result.goal_estimate[0] - delivery[0], result.goal_estimate[1] - delivery[1])
        record = dict(result.precision or {}, cumulative_m=moved)
        if moved <= cls.PRECISION_CUMULATIVE_M:
            return replace(result, precision=record)
        return replace(result, accepted=False, reason="degenerate:cumulative", goal_estimate=None, precision=record)

    def dock_at_delivery_straight(self, t: float, answer=None) -> None:
        """Match the live scan to the delivery reference and re-place the goal.

        Real-time plan D9b: in a real-time run (``self.jobs``) the first call stops at the match and asks the
        worker for it; the truck stands; once the answer passes the D8 checks this is called again with
        ``answer`` = (the asking call's inputs, the match result, its wall time) and goes on from the match with
        those inputs -- the estimate, the scan and the truth it was matched on -- and the pose, grid and obstacles
        of now. Nothing of the docking's state changes before the answer, so a dropped match leaves it armed.

        Codex v3.8: goal_est = A o R^-1 with R = X o Q o X^-1; the whole rest
        of the drop (delivery straight, withdraw, any transport replan) is
        moved by the same correction E = goal_est o D^-1; an accepted match
        whose straight cannot be redrawn is re-aligned by a collision-checked
        plan, not dropped; a refused match falls back to the SLAM goal.
        """
        DOCKING_RETRY = self.options.DOCKING_RETRY  # a runner module-level name
        ROUND2_KEEP_M = self.options.ROUND2_KEEP_M  # a runner module-level name
        path_record = self.hooks.path_record  # a runner module-level name
        require = self.hooks.require  # a runner module-level name
        time = self.hooks.time_module()  # the runner's time (the recorded Clock proxy when recording)
        options = self.options
        add_path_display = self.hooks.add_path_display
        beam_angles = self.hooks.beam_angles()  # bound only under SLAM in run()
        bicycle_rollout = self.hooks.bicycle_rollout
        dock = self.hooks.dock
        docking_stop_config = self.docking_stop_config
        final_straight_prefix = self.hooks.final_straight_prefix
        geometry = self.geometry
        grid_kwargs = self.hooks.grid_kwargs
        grid_planning = self.options.grid_planning
        laser_mount = self.hooks.laser_mount()  # bound only under SLAM in run()
        move_withdraw = self.move_withdraw
        ms = self.ms
        if self._real_vehicle() and not grid_planning:
            # 4d-2a (truth audit: conditional CONTROL): the dry run without the grid checks against the scene's true
            # obstacles; the real truck plans on the grid only
            raise TruthAccessViolation("truth_obstacles (grid_planning off)")
        obstacles = self.hooks.truth_obstacles()
        paths = self.paths
        rear = self.hooks.rear()  # the runner's, read when called
        scenario = self.options.scenario
        slam = self.slam
        stage = self._stage()
        start_docking_retry = self.start_docking_retry
        state = self.state
        straight_from_pose = self.hooks.straight_from_pose
        trackers = self.trackers
        truth_rear = self.hooks.truth_rear()  # the runner's, read when called
        docking = slam["docking"]
        state["delivery_docking"] = docking  # linked first: kept if a step fails
        delivery = tuple(docking["delivery_rear_prior"])
        path_end = docking["delivery_rear"]
        docking["path_end_vs_prior_m"] = float(math.hypot(path_end[0] - delivery[0], path_end[1] - delivery[1]))
        # A: the estimate at the instant of the scan being matched (Codex P3).
        # Re-expressed with the correction applied now, so a release between
        # the scan and this match cannot mix frames (Codex 5de6c3a P2).
        bx, by, byaw = compose(slam["tracker"].applied[0], slam["last_scan_odom_base"])
        estimate = (
            bx - abs(options.rear_axle_offset_m) * math.cos(byaw),
            by - abs(options.rear_axle_offset_m) * math.sin(byaw),
            byaw,
        )
        offset = abs(options.rear_axle_offset_m)
        rear_from_laser = (
            offset + float(laser_mount.xyz_m[0]),
            float(laser_mount.xyz_m[1]),
            float(laser_mount.yaw_rad),
        )
        live = laser_points(slam["last_sent_ranges"], beam_angles)
        # The station the reference scan was taken at (the prior differs only with
        # --destination-prior-error-m). After a D7c retry the first match is seeded
        # from the latest goal, not the prior (Codex D7c re-review P2-3).
        reference = tuple(docking.get("delivery_rear_reference", delivery))
        seeded = docking.get("retry_seed_goal") is not None
        seed = tuple(docking["retry_seed_goal"]) if seeded else delivery
        # Plan 2026-10-22 open-zone docking D2 (sim only, off by default): the weak-direction acceptance, passed only
        # when it is on so the recorded calls of every other run keep their shape.
        acceptance_ = getattr(options, "docking_acceptance", "information")
        acceptance_kw = {} if acceptance_ == "information" else {"acceptance": acceptance_}
        if answer is None and self.jobs is not None:
            self._request("dock", "dock", {"args": (slam["reference_points"], live), "kwargs": dict(
                rear_from_laser=rear_from_laser, estimate_rear=estimate, delivery_rear=seed, **acceptance_kw)},
                t, rear, self._applied_now(), ctx={"estimate": estimate, "live": live, "rear_from_laser": rear_from_laser,
                                                   "reference": reference, "seed": seed, "seeded": seeded,
                                                   "truth_rear": (None if truth_rear is None
                                                                  else tuple(float(v) for v in truth_rear))})
            return
        if answer is not None:
            asked, result, answer_wall_s = answer
            estimate, live, rear_from_laser = asked["estimate"], asked["live"], asked["rear_from_laser"]
            reference, seed, seeded, truth_rear = asked["reference"], asked["seed"], asked["seeded"], asked["truth_rear"]
        else:
            match_start = time.monotonic()
            result = dock(
                slam["reference_points"],
                live,
                rear_from_laser=rear_from_laser,
                estimate_rear=estimate,
                delivery_rear=seed,
                **acceptance_kw,
            )
        result = self._precision_cumulative(result, delivery)
        # docs/plans/2026-11-04-line2-delivery-robustness.md V3b (sim only): the mission's first non-retry round-1
        # match is taken as refused by degenerate at every start; what the matcher said is kept beside it
        if (getattr(options, "inject_round1_degenerate", False) and docking.get("round", 1) == 1
                and not docking.get("await_retry_match", False) and "round1_injected" not in docking):
            docking["round1_injected"] = {"accepted": bool(result.accepted), "reason": result.reason,
                                          "start_reasons": [why for _ok, why, _q in result.starts]}
            result = _refused_degenerate(result)
        # Evaluation only: where the delivery pose really is in the estimate frame.
        # (4d-2a: no truth on the real truck -- every evaluation field below is None, the docking goes on)
        expected = None if truth_rear is None else compose(estimate, compose(invert(tuple(truth_rear)), reference))
        docking.update(
            match_wall_s=time.monotonic() - match_start if answer is None else answer_wall_s,
            live_beams=int(len(live)),
            accepted=result.accepted,
            reason=result.reason,
            correction=result.correction,
            starts=[[ok, why, list(q)] for ok, why, q in result.starts],
            start_details=[dict(d) for d in result.start_details],  # iterations, cycle, gates (2026-10-13)
            goal_error_vs_truth=None
            if result.goal_estimate is None or expected is None
            else [
                float(result.goal_estimate[0] - expected[0]),
                float(result.goal_estimate[1] - expected[1]),
                float(math.atan2(math.sin(result.goal_estimate[2] - expected[2]), math.cos(result.goal_estimate[2] - expected[2]))),
            ],
            slam_goal_error_vs_truth=None if expected is None else [
                float(delivery[0] - expected[0]),
                float(delivery[1] - expected[1]),
            ],
        )
        # The match inputs, so a refused match can be replayed offline (2026-10-13:
        # every not_converged refusal so far had all starts within 0.11 mm). Record
        # only: a failed write is noted and the match goes on (Codex P2).
        try:
            self.hooks.save_npz(
                f"delivery_match_{len(docking.get('rounds', [])) + 1}.npz",
                reference=slam["reference_points"], live=live, rear_from_laser=rear_from_laser,
                estimate=estimate, seed=seed, reference_rear=reference,
                truth_rear=self._npz_value(truth_rear) if truth_rear is None else tuple(truth_rear),
                **self._npz_flag("truth_rear", truth_rear),
            )
        except OSError as exc:
            docking.setdefault("match_input_errors", []).append(f"{type(exc).__name__}: {exc}")
        if options.d7_docking:
            docking["match_seed"] = "latest_goal" if seeded else "prior"
        retry_match = docking.pop("await_retry_match", False)
        round_number = docking.get("round", 1)
        keep_m = docking.get("keep_m", geometry.delivery_straight_m)
        previous_goal = tuple(docking.get("previous_goal", delivery))
        # A refused match keeps the best goal so far (the SLAM goal in round 1).
        goal = result.goal_estimate if result.accepted else previous_goal
        shift = compose(goal, invert(delivery))  # E: planned -> corrected (total)
        step_shift = compose(goal, invert(previous_goal))  # since the last round
        docking.setdefault("rounds", []).append(
            {
                "round": round_number,
                "keep_m": keep_m,
                "accepted": result.accepted,
                "reason": result.reason,
                "goal_error_vs_truth": docking["goal_error_vs_truth"],
                "estimate_vs_truth_at_match": None if truth_rear is None else [
                    float(estimate[0] - truth_rear[0]),
                    float(estimate[1] - truth_rear[1]),
                ],
                # Each round's own starts: the top-level ones are the last match's.
                "starts": docking["starts"],
                "start_details": docking["start_details"],
                # the D2 checks of this round (only with --docking-acceptance precision)
                **({"precision": result.precision} if getattr(result, "precision", None) is not None else {}),
            }
        )
        if options.d7_docking:
            # Plan D7c records: when, how long, and the errors in the docking line's
            # frame (along, lateral, yaw) rather than world dx/dy.
            entry_ = docking["rounds"][-1]
            entry_.update(time_s=t, match_wall_s=docking["match_wall_s"], retry_match=retry_match,
                          estimate_error_truck_frame=(None if truth_rear is None
                                                      else list(compose(invert(tuple(truth_rear)), estimate))))
            if result.goal_estimate is not None:
                entry_["goal_error_line_frame"] = (None if expected is None  # 4d-2a: unjudgeable, kept as null
                                                   else list(compose(invert(expected), tuple(result.goal_estimate))))
        # docs/plans/2026-11-04-line2-delivery-robustness.md D1: a first non-retry round refused by degenerate at all
        # of its starts goes on to the round-2 stop on the SLAM goal instead of the whole straight (off: as before)
        degenerate_continue_ = getattr(options, "docking_degenerate_continue", "off") == "on"
        continue_ = (degenerate_continue_ and options.d7_docking and round_number == 1 and not retry_match
                     and not result.accepted and len(result.starts) > 0
                     and all((not ok) and why == "degenerate" for ok, why, _q in result.starts)
                     and not docking.get("degenerate_continued"))
        if degenerate_continue_:
            verdicts_ = {}
            for _ok, why, _q in result.starts:
                verdicts_[why] = verdicts_.get(why, 0) + 1
            docking["rounds"][-1]["start_verdicts"] = verdicts_
            docking["rounds"][-1]["degenerate_continue"] = {"eligible": bool(continue_)}
        if retry_match:
            # Plan D7c: the first match after a retry must be accepted -- no
            # falling back to the previous goal (Codex D7c review P1-4).
            docking.pop("retry_seed_goal", None)
            require(result.accepted, f"docking_retry_match_refused:{result.reason}")
        if result.accepted:
            docking["accepted_any"] = True
        # A refused second round keeps the first round's valid correction
        # (Codex 5de6c3a P2): still "done", and its world map W is reused.
        docking["status"] = "done" if docking.get("accepted_any") else "fallback"
        if not docking.get("accepted_any"):
            self.unaligned_delivery_check()
        committed = False
        if options.d7_docking and result.accepted:
            # Plan D7c: commit the matched goal before the straight check, so a
            # refused straight retries from it (Codex D7c review P1-3). The goal is
            # in the held frame the match ran in.
            docking["to_world"] = list(compose(compose(reference, result.relative_rear), invert(estimate)))
            move_withdraw(step_shift)
            docking["previous_goal"] = list(goal)
            docking["goal_frame"] = "held"
            committed = True
        line_start = compose(goal, (-keep_m, 0.0, 0.0))
        # Delivery corrections of ~10 cm are the point of docking (seed 0: 92 mm),
        # so the box is wider than the insertion one; what makes it safe is the
        # dry run arriving AND its swept loaded footprint staying clear.
        # D9b: an asynchronous match is placed with the estimate it was matched on, but the straight starts where
        # the truck stands when it is taken (Codex D9 impl P2).
        straight, offsets = straight_from_pose(
            PlanningPose(*(estimate if answer is None else tuple(float(v) for v in rear))),
            PlanningPose(*line_start),
            PlanningPose(*goal),
            max_lateral_m=0.12,
            max_yaw_rad=0.08,
            min_length_m=0.3,
        )
        docking["offsets_to_new_line"] = offsets
        path = None
        round_dry_, round_prefix_ = None, None  # this round's own checks (line2 robustness D6; top-level ones carry over)
        if straight is not None:
            config = slam.get("transport_config", trackers["transport"].config)
            dry = bicycle_rollout(
                straight.poses, straight.directions, straight.curvatures_inv_m, config, rear
            )
            # The obstacles are in world; the dry run is in the estimate frame.
            # After an accepted match the truck's world pose is D o R, so
            # W = (D o R) o A^-1 carries estimate poses into world (Codex v3.8
            # impl P1). Without a match the estimate is the best world guess.
            if result.accepted:
                to_world = compose(compose(reference, result.relative_rear), invert(estimate))
                docking["to_world"] = list(to_world)  # the held frame keeps it valid
            elif docking.get("to_world") is not None:
                to_world = tuple(docking["to_world"])
            else:
                to_world = (0.0, 0.0, 0.0)
            if grid_planning:
                # The LiDAR grid, not the ground truth (plan audit table): the
                # dry run is in the estimate frame, which the grid shares.
                from forklift_core.planning.grid_collision import GridFootprintChecker

                swept_checker = GridFootprintChecker(
                    grid_kwargs("docking")["occupancy"], geometry.loaded_footprint, scenario.bounds
                )

                def pose_clear(pose):
                    return swept_checker.free(tuple(pose))
            else:

                def pose_clear(pose):
                    return collision_free_pose(
                        np.asarray(compose(to_world, tuple(pose))),
                        obstacles,
                        geometry.loaded_footprint,
                        scenario.bounds,
                    )
            swept_clear = all(pose_clear(pose) for pose in dry.trajectory)
            docking["dry_run"] = {
                **{k: v for k, v in asdict(dry).items() if k != "trajectory"},
                "trajectory_samples": len(dry.trajectory),
                "swept_clear": swept_clear,
            }
            round_dry_ = docking["dry_run"]
            # The tracker stops anywhere inside its own tolerance (Codex v3.8 P2:
            # a clean 0.7 m straight stops at 7.8 mm); require yaw margin only.
            if (
                dry.status == "arrived"
                and dry.position_error_m <= config.position_tolerance_m
                and abs(dry.yaw_error_rad) <= 0.75 * config.yaw_tolerance_rad
                and swept_clear
            ):
                path = straight
                if options.d7_docking and round_number == 1 and result.accepted:
                    # Plan D7c: what is driven after an accepted first round is the
                    # straight cut at the round-2 stop, judged at the stop's tolerance
                    # -- dry-run that, not only the whole straight (Codex D7 Isaac review
                    # P1: seed 1, whole straight 0.0145 rad, the 0.90 m stop path 0.086).
                    stop_ok, docking["prefix_dry_run"] = DOCKING_RETRY.round_two_stop_check(
                        straight, rear, docking_stop_config(), ROUND2_KEEP_M, clear=pose_clear
                    )
                    round_prefix_ = docking["prefix_dry_run"]
                    if not stop_ok:
                        path = None
                elif continue_:
                    # line2 robustness D2: the SLAM-goal straight passed its checks; its cut at the round-2 stop is
                    # judged too, and a refused stop drives the checked whole straight, as the fallback does
                    stop_ok, docking["prefix_dry_run"] = DOCKING_RETRY.round_two_stop_check(
                        straight, rear, docking_stop_config(), ROUND2_KEEP_M, clear=pose_clear
                    )
                    round_prefix_ = docking["prefix_dry_run"]
                    docking["rounds"][-1]["degenerate_continue"]["stop_check"] = bool(stop_ok)
                    if not stop_ok:
                        continue_ = False
        corrected = replace(
            scenario,
            destination=replace(
                scenario.destination,
                **dict(
                    zip(
                        ("x_m", "y_m", "yaw_rad"),
                        compose(shift, (scenario.destination.x_m, scenario.destination.y_m, scenario.destination.yaw_rad)),
                    )
                ),
            ),
        )
        slam["transport_scenario"] = corrected
        # No long held detour: a Hybrid A* re-alignment for a 9 cm correction
        # drove 13.3 m forward-only on held odometry and drifted 0.5 m (S2 v3.8
        # seed 0). A straight that cannot be accepted ends the run instead.
        if degenerate_continue_:
            # line2 robustness D6: each round's own checks and choice (the top-level ones are the last round's)
            # finite only: a rollout that timed out reports NaN errors, which a later round overwrites at the top but
            # this round's copy kept -- and result.json is written without NaN (ddc_on_v3a_line_2_s8 lost its record)
            docking["rounds"][-1].update(offsets_to_new_line=_finite(offsets), straight_refused=straight is None,
                                         dry_run=_finite(round_dry_), prefix_dry_run=_finite(round_prefix_), chosen=(
                "retry_b" if path is None and options.d7_docking
                else "round2_stop" if continue_ or (round_number == 1 and result.accepted) else "straight"))
        if path is None and options.d7_docking:
            # Plan D7c (b): back to the line's start and match again.
            start_docking_retry(t, "b", f"docking_unaligned:{offsets}:{docking.get('dry_run')}")
            return
        require(path is not None, f"docking_unaligned:{offsets}:{docking.get('dry_run')}")
        docking.pop("reapproach", None)  # plan D7c: a straight ends the re-approach
        docking.pop("reapproach_hold", None)  # and the re-approach hold's watch (the hold stays the docking's)
        # The path being replaced, kept (paths.json holds only the latest): the transport search
        # path's cusps are judged from it (fork spacing plan, V5 cusp arrivals).
        state.setdefault("paths_replaced", []).append(
            {"leg": "transport", "time_s": t, "by": "delivery_straight", "path": state["paths"].get("transport")})
        paths["transport"] = path
        self._delivery_straight_path = path  # the low-clearance guard's slot stage, whatever its length (no other use)
        state["paths"]["transport"] = path_record(path)
        trackers["transport"] = RearAxlePathTracker(
            path.poses, path.directions, path.curvatures_inv_m, slam.get("transport_config", trackers["transport"].config)
        )
        if not committed:
            move_withdraw(step_shift)
        self.hooks.write_paths()
        add_path_display(stage, path, "Transport", (1.0, 0.65, 0.04))
        ms.phase_started = t
        docking["previous_goal"] = list(goal)
        if continue_:
            docking["degenerate_continued"] = True  # once per mission: a later refusal falls back as before
        if round_number == 1 and (result.accepted or continue_):
            # Second round: loaded wheels slip (~5 % over the 1.5 m straight,
            # S2 v3.8c seed 3: 8 cm short), so stop again 0.6 m out and match
            # once more; the last 0.6 m then carries only that slip (~3 cm).
            # 0.4 m left the tracker too little straight to settle its yaw: a
            # 1.1 cm / 6 mrad start failed the 0.015 rad dry-run margin (L3c v15
            # seed 3: 0.016); 0.6 m settles it to 0.0045 (offline dry run, Codex).
            final_keep = ROUND2_KEEP_M
            prefix = final_straight_prefix(path, final_keep)
            if prefix is not None:
                docking.update(status="armed", round=2, keep_m=final_keep)
                trackers["transport"] = RearAxlePathTracker(
                    prefix.poses,
                    prefix.directions,
                    prefix.curvatures_inv_m,
                    replace(slam["transport_config"], position_tolerance_m=0.03, yaw_tolerance_rad=0.05),
                )

    # --- M-a1 slice 6c: closures moved from run(), statement for statement ---
    def release_and_stand(self, now_s: float, hold_event: str) -> dict:
        """Plan D8 S4c-2 / S4c-3 (shared): release the SLAM hold and re-project the grid,
        carry the pickup estimate and planning target into the released frame, and install
        the two-pose stand in observe -- its follower result, end hold and recoveries are
        bypassed until the re-observation (near["retry_stand"]). Returns the release record."""
        near_tracking = self.options.near_tracking  # a runner module-level name
        near, paths, trackers = self.near, self.paths, self.trackers
        from forklift_core.planning.hybrid_astar import PlanResult as _PlanResult

        released_ = self._release_reproject(now_s, hold_event)
        jump_m, jump_rad, frame_change, before_, after_ = (released_["jump_m"], released_["jump_rad"],
                                                           released_["frame_change"], released_["before"],
                                                           released_["after"])
        applied_before_, reprojected_ = released_["applied_before"], released_["reprojected"]
        heading_ = np.array([math.cos(float(after_[2])), math.sin(float(after_[2]))])
        stand_ = np.array([[*(np.asarray(after_[:2], dtype=float) - near_tracking.RETRY_STAND_M * heading_),
                            float(after_[2])], [float(after_[0]), float(after_[1]), float(after_[2])]])
        paths["observe"] = _PlanResult(True, "success", stand_, np.ones(2, dtype=np.int8), np.zeros(2),
                                       near_tracking.RETRY_STAND_M, 0)
        trackers["observe"] = RearAxlePathTracker(stand_, np.ones(2), np.zeros(2), trackers["observe"].config)
        near["retry_stand"] = True
        return {"jump_m": jump_m, "jump_rad": jump_rad, "frame_change": list(frame_change),
                "rear_before": [float(v) for v in before_], "rear_after": [float(v) for v in after_],
                "applied_before": applied_before_, "reprojected": reprojected_}

    def _reproject_after_release(self, now_s: float, after_, loaded) -> dict | None:
        """The grid re-projected with the tracker's released correction (None without a grid or a correction)."""
        obstacle, slam = self.obstacle, self.slam
        if obstacle is None or slam["tracker"].applied is None:
            return None
        obstacle["applied"] = tuple(float(v) for v in slam["tracker"].applied[0])
        obstacle["version"] += 1
        obstacle["reprojections"] = obstacle.get("reprojections", 0) + 1
        obstacle["layer"].refresh(now_s, obstacle["applied"], obstacle["version"],
                                  current_pose=tuple(float(v) for v in after_), path_ahead=np.array([after_]),
                                  loaded=loaded)
        return {"version": obstacle["version"], "applied": list(obstacle["applied"]),
                "reprojections": obstacle["reprojections"]}

    def _release_reproject(self, now_s: float, hold_event: str, carry: bool = True) -> dict:
        """Release the SLAM hold, re-project the grid with the released correction before any plan reads it, and
        carry the pickup estimate and the planning target into the released frame (release_and_stand's first
        half; the bottom-deck side legs release the same way, plan 2026-10-19 task 4). Returns what it did."""
        loaded = self.hooks.loaded()
        ms, obstacle, pocket, slam = self.ms, self.obstacle, self.pocket, self.slam
        slam_odom_base, slam_rear = self.hooks.slam_odom_base, self.hooks.slam_rear
        from forklift_core.localization.slam_pose import compose as pose_compose
        from forklift_core.localization.slam_pose import invert as pose_invert

        before_ = slam_rear(now_s)
        applied_before_ = [float(v) for v in slam["tracker"].applied[0]]
        jump_m, jump_rad = self.release_slam(slam_odom_base())
        after_ = slam_rear(now_s)
        frame_change = pose_compose(tuple(float(v) for v in after_), pose_invert(tuple(float(v) for v in before_)))
        slam["holds"].append({"phase": ms.phase, "time_s": now_s, "event": hold_event, "jump_m": jump_m,
                              "jump_rad": jump_rad})
        # As a D7c release: the grid re-projected with the released correction before any plan reads it.
        reprojected_ = self._reproject_after_release(now_s, after_, loaded)

        def carried(site_):
            x_, y_, yaw_ = pose_compose(frame_change, (site_.x_m, site_.y_m, site_.yaw_rad))
            return replace(site_, x_m=x_, y_m=y_, yaw_rad=yaw_)

        # The estimates made inside the hold move with it (release_and_stand's); map targets made before it do not
        # (carry False -- the bottom-deck side stage's).
        if carry and obstacle is not None and obstacle.get("pickup_estimate") is not None:
            obstacle["pickup_estimate"] = carried(obstacle["pickup_estimate"])
        if carry and pocket.get("planning_pickup") is not None:
            pocket["planning_pickup"] = carried(pocket["planning_pickup"])
        return {"jump_m": jump_m, "jump_rad": jump_rad, "frame_change": frame_change, "before": before_,
                "after": after_, "applied_before": applied_before_, "reprojected": reprojected_}

    def release_after_backoff(self, now_s, event):
        """Obstacle recovery v4 E3: a SLAM hold -- whenever it began -- released at a backoff's or
        escape's end, or in a recovery during one, the way the stall replan does: the grid
        re-projected before any plan reads it; returns the released rear. Not while the delivery
        docking is accepted or re-approaching."""
        initial_time = self.options.initial_time
        loaded = self.hooks.loaded()
        ms = self.ms
        obstacle = self.obstacle
        slam = self.slam
        slam_odom_base = self.hooks.slam_odom_base
        slam_rear = self.hooks.slam_rear
        world = self.hooks.world()  # the runner's, read when called
        if slam is None or slam["tracker"].mode != "holding":
            return None
        if ms.phase == "transport" and (slam["docking"].get("accepted_any") or slam["docking"].get("reapproach")):
            return None
        jump_m, jump_rad = self.release_slam(slam_odom_base())
        slam["holds"].append({"phase": ms.phase, "time_s": now_s, "event": event, "jump_m": jump_m, "jump_rad": jump_rad})
        rear_now = slam_rear(world.current_time - initial_time)
        if obstacle is not None and slam["tracker"].applied is not None:
            obstacle["applied"] = tuple(float(v) for v in slam["tracker"].applied[0])
            obstacle["version"] += 1
            obstacle["reprojections"] = obstacle.get("reprojections", 0) + 1
            obstacle["layer"].refresh(
                now_s, obstacle["applied"], obstacle["version"],
                current_pose=tuple(float(v) for v in rear_now), path_ahead=np.array([rear_now]), loaded=loaded,
            )
        slam["control"][-1][1:4] = np.asarray(rear_now, dtype=float).tolist()
        return np.asarray(rear_now, dtype=float)

    def slam_release(self, t: float) -> None:
        """Apply the received correction while stopped; replan the next leg
        from the new estimate if it moved more than 2 cm or 0.02 rad."""
        path_record = self.hooks.path_record  # a runner module-level name
        require = self.hooks.require  # a runner module-level name
        time = self.hooks.time_module()  # the runner's time (the recorded Clock proxy when recording)
        add_path_display = self.hooks.add_path_display
        core = self
        geometry = self.geometry
        grid_kwargs = self.hooks.grid_kwargs
        grid_planning = self.options.grid_planning
        grid_world = self.hooks.grid_world
        ms = self.ms
        paths = self.paths
        plan_return_leg = self.hooks.plan_return_leg
        plan_transport_leg = self.hooks.plan_transport_leg
        planner_config = self.options.planner_config
        return_to_pose = self.options.return_to_pose
        scenario = self.options.scenario
        slam = self.slam
        slam_odom_base = self.hooks.slam_odom_base
        slam_rear = self.hooks.slam_rear
        stage = self._stage()  # the runner's, read when called
        state = self.state
        trackers = self.trackers
        travel_config = self.options.travel_config
        leg = "transport" if slam["pending_release"] == "transport" else "return_home"
        slam["pending_release"] = None
        before = slam_rear(t)
        jump_m, jump_rad = self.release_slam(slam_odom_base())
        after = slam_rear(t)
        event = {
            "phase": ms.phase,
            "time_s": t,
            "event": "release",
            "jump_m": jump_m,
            "jump_rad": jump_rad,
            "rear_before": before.tolist(),
            "rear_after": after.tolist(),
            "replanned": False,
        }
        slam["holds"].append(event)
        # After an accepted docking match the withdraw (and so the return's
        # start) has moved: the return is replanned whatever the jump (Codex
        # 8428113 P2: a 0 jump left the old return start 366 mm away).
        docked_return = leg == "return_home" and slam["docking"].get("accepted_any")
        if leg not in trackers or (
            jump_m <= 0.02 and abs(jump_rad) <= 0.02 and not docked_return
        ):
            if leg == "transport":
                core.arm_docking()
            return
        start = PlanningPose(float(after[0]), float(after[1]), float(after[2]))
        released_ = (tuple(float(v) for v in slam["tracker"].applied[0])
                     if slam["tracker"].applied is not None else None)
        replan_start = time.monotonic()
        if self.jobs is not None:
            # Real-time plan D8b: the release itself is this tick's; the leg's replan is the worker's, and the leg
            # stands until it is taken (its delivered pallet carried into the released frame here, as below).
            return_scenario = None
            if leg != "transport":
                return_scenario = slam.get("transport_scenario", scenario)
                if slam["docking"].get("accepted_any"):
                    frame_change = compose(tuple(after), invert(tuple(before)))
                    site = return_scenario.destination
                    moved_site = compose(frame_change, (site.x_m, site.y_m, site.yaw_rad))
                    return_scenario = replace(
                        return_scenario,
                        destination=replace(site, x_m=moved_site[0], y_m=moved_site[1], yaw_rad=moved_site[2]),
                    )
                    event["pallet_frame_change"] = list(frame_change)
                    slam["return_scenario"] = return_scenario
            if self.leg_unsearched(leg):
                return  # the live leg plans it from the released pose; its own replan here would be a second search
            need_ = {"leg": leg, "event": event, "after": tuple(float(v) for v in after),
                     "return_scenario": return_scenario, "redo": False}
            if self.real_transport_core():
                # transport plan PR-b 3 (Codex PR-b round 1 P1): on the released correction's grid, from where the
                # truck stands when it is asked
                need_["redo"] = True
                self._ask("release", lambda t_, rear_, n_=need_: self._release_request(t_, n_),
                          lambda n_=need_: setattr(self, "release_replan_needed", n_), t, after)
            else:
                self._release_request(t, need_)
            return
        if leg == "transport":
            lcfg_, ltravel_ = self.loaded_planner_configs()  # loaded curvature rule (the run's own when off)
            replanned = plan_transport_leg(
                grid_world(scenario), start, lcfg_, geometry=geometry, travel_config=ltravel_,
                **grid_kwargs(None, own=after, applied=released_),
            )
        else:
            # The delivered pallet sits where docking put it -- right in the
            # held frame. Carry it into the released frame with the same
            # change of frame as the truck, T = after o before^-1, so the
            # truck-pallet relation survives the release (S3 seed 1 on a351056:
            # invalid_start against the nominal pallet after a docked drop).
            return_scenario = slam.get("transport_scenario", scenario)
            if slam["docking"].get("accepted_any"):
                frame_change = compose(tuple(after), invert(tuple(before)))
                site = return_scenario.destination
                moved_site = compose(frame_change, (site.x_m, site.y_m, site.yaw_rad))
                return_scenario = replace(
                    return_scenario,
                    destination=replace(
                        site, x_m=moved_site[0], y_m=moved_site[1], yaw_rad=moved_site[2]
                    ),
                )
                event["pallet_frame_change"] = list(frame_change)
                slam["return_scenario"] = return_scenario  # later return recoveries too
            backoff_kw_ = self._return_backoff_kwargs(grid_world(return_scenario))  # plan 2026-10-27 R2 2
            replanned = plan_return_leg(
                grid_world(return_scenario),
                start,
                return_to_pose,
                planner_config,
                geometry=geometry,
                travel_config=travel_config,
                **grid_kwargs(None, own=after, applied=released_),
                **backoff_kw_,
            )
        first_ = replanned
        if replanned.status == "invalid_start" and grid_planning:
            # The released pose may sit inside the planning clearance of a grid
            # mark (L3b seed 3: transport after the extract); as for the obstacle
            # replans, once more with no clearance -- the grid's swelling holds
            # the placement error and the permission guards every tick.
            tight_cfg = replace(planner_config, clearance_m=0.0)
            tight_travel_cfg = replace(travel_config, clearance_m=0.0) if travel_config is not None else None
            if leg == "transport":
                ltight_, ltight_travel_ = self.loaded_tight_configs(tight_cfg, tight_travel_cfg)
                replanned = plan_transport_leg(
                    grid_world(scenario), start, ltight_, geometry=geometry, travel_config=ltight_travel_,
                    **grid_kwargs(None, own=after, applied=released_),
                )
            else:
                replanned = plan_return_leg(
                    grid_world(return_scenario), start, return_to_pose, tight_cfg, geometry=geometry,
                    travel_config=tight_travel_cfg, **grid_kwargs(None, own=after, applied=released_), **backoff_kw_,
                )
            event["tight_retry"] = True
        if leg == "return_home":  # plan 2026-10-27 R6: each try's backoff, the one taken marked
            if first_ is not replanned:
                note_return_backoff(state, "release_replan", getattr(first_, "start_backoff", None), False)
            note_return_backoff(state, "release_replan", getattr(replanned, "start_backoff", None), replanned.success)
        event.update(
            replaced_path=path_record(paths[leg]),
            replanned=True,
            replan_status=replanned.status,
            planning_wall_s=time.monotonic() - replan_start,
        )
        if not replanned.success:  # ③b: the ladder of a replan that ends the run (and of the tight retry's first try)
            event.update(failed_plan=failed_plan_record(replanned))
            if first_ is not replanned:
                event["first_failed_plan"] = failed_plan_record(first_)
        require(replanned.success, f"slam_release_replan_failed: {blocked_by(replanned)}{failed_plan_reason(replanned)}")
        paths[leg] = replanned
        state.setdefault("paths", {})[leg] = path_record(replanned)
        self.hooks.write_paths()
        trackers[leg] = RearAxlePathTracker(
            replanned.poses,
            replanned.directions,
            replanned.curvatures_inv_m,
            trackers[leg].config,
        )
        add_path_display(
            stage,
            replanned,
            "Transport" if leg == "transport" else "Return",
            (1.0, 0.65, 0.04) if leg == "transport" else (0.55, 0.2, 0.85),
        )
        if leg == ms.phase:
            ms.phase_started = t
        if leg == "transport":
            core.arm_docking()

    def escape_leg(self, phase_):
        """Obstacle recovery v4: (kind, the leg's grid_kwargs args, its rectangle checker, outline)
        for transport or return_home -- the rectangles, outline and bounds its replan checks."""
        geometry = self.geometry
        grid_world = self.hooks.grid_world
        scenario = self.options.scenario
        slam = self.slam
        from forklift_core.planning.grid_collision import FootprintCollisionChecker
        from forklift_core.planning.pallet_mission import leg_obstacles

        if phase_ == "transport":
            sc_ = slam.get("transport_scenario", scenario) if slam is not None else scenario
            kind_, args_ = "transport", (None, None)
        else:
            sc_ = scenario if slam is None else slam.get("return_scenario", slam.get("transport_scenario", scenario))
            kind_, args_ = "return", ("return", sc_.destination)
        rects_, footprint_, bounds_ = leg_obstacles(kind_, grid_world(sc_), geometry)
        return kind_, args_, FootprintCollisionChecker(rects_, footprint_, bounds_), (rects_, footprint_, bounds_)

    def find_escape(self, now_s, rear_now, leg_dir_, kappa_now):
        """Obstacle recovery v4 E2: the straight escape for a stop inside the planning clearance --
        (the chosen candidate or None, every candidate). The candidates' checks: the leg's planner
        checker over the sweep (the permission's own-cell rule on the grid), the permission's path
        check to the length plus the stop length (and with the extra margin ramping in), the stop arcs
        at the held steering, and the end region on the grid rebuilt for the end pose."""
        BACKOFF_SPEED_MPS = self.options.backoff_speed_mps  # a runner module-level name
        escape_leg = self.escape_leg
        grid_kwargs = self.hooks.grid_kwargs
        loaded = self.hooks.loaded()
        ms = self.ms
        obstacle = self.obstacle
        planner_config = self.options.planner_config
        travel_config = self.options.travel_config
        from forklift_core.control import escape as esc
        from forklift_core.planning.grid_collision import make_checker

        _, args_, rect_checker_, (rects_, footprint_, bounds_) = escape_leg(ms.phase)
        pose_ = tuple(float(v) for v in rear_now)
        occ_now_ = grid_kwargs(*args_, label="escape")["occupancy"]
        layer_ = obstacle["layer"]
        loaded_now_ = bool(loaded)
        pconf_ = layer_.permission.config
        stop_len_ = pconf_.stopping.distance_m(BACKOFF_SPEED_MPS) + pconf_.step_m
        psi_ = float(layer_.error_table.at(layer_.grid_config.occupied_max_age_s)[1])
        clearance_ = float((travel_config or planner_config).clearance_m)

        def end_clearance(region):
            # One grid per candidate for its whole end region: the remembered cells under the truck
            # now come back once it has left them, and only the cells under every region pose stay
            # out (the return band likewise) -- each pose's own grid is contained in it.
            occ_end_ = grid_kwargs(*args_, own=list(region), band_pose=list(region), label="escape_end")["occupancy"]
            checker_ = make_checker(rects_, footprint_, bounds_, occ_end_)
            values_ = [esc.clearance_m(checker_.free, p_) for p_ in region]
            return min(values_) >= 0.0, min(values_)

        candidates_ = esc.evaluate(
            pose_,
            sweep_free=lambda poses, d: esc.rectangles_sweep_free(rect_checker_, poses)
            and esc.grid_sweep_blocked(occ_now_, footprint_, pose_, d, poses) is None,
            path_blocked=lambda poses, d, extra, ramp: layer_.check_candidate(
                poses, current_pose=pose_, direction=d, loaded=loaded_now_, extra_margin_m=extra, extra_ramp_m=ramp
            ).blocked,
            arc_blocked=lambda k, d: layer_.check_arc_candidate(
                current_pose=pose_, curvature_inv_m=k, direction=d, loaded=loaded_now_, cap_mps=BACKOFF_SPEED_MPS
            ).blocked,
            end_clearance=end_clearance,
            kappa_now=float(kappa_now), stop_length_m=stop_len_, planner_clearance_m=clearance_, psi_rad=psi_,
            cell_m=float(occ_now_.resolution_m),
        )
        choice_ = esc.choose(candidates_, int(leg_dir_))
        dumps_ = obstacle.setdefault("recovery_dumps", 0)
        if dumps_ < 6:
            # Plan v4 D4: the inputs of the decision, for a CPU replay.
            obstacle["recovery_dumps"] = dumps_ + 1
            snap_ = layer_.snapshot
            self.hooks.save_npz(
                f"obstacle_recovery_{dumps_ + 1}.npz",
                state=snap_.state, free_stamp=snap_.free_stamp, origin=[snap_.origin_x_m, snap_.origin_y_m],
                res=snap_.resolution_m, planner_occupied=occ_now_.occupied,
                planner_origin=[occ_now_.origin_x_m, occ_now_.origin_y_m], planner_res=occ_now_.resolution_m,
                t=now_s, rear=np.asarray(pose_), kappa=float(kappa_now), leg_dir=int(leg_dir_), phase=ms.phase,
                loaded=loaded_now_, candidates=json.dumps([c.record() for c in candidates_]),
                chosen=json.dumps(None if choice_ is None else choice_.record()),
            )
        return choice_, candidates_

    # --- M-a1 slice 6d: closures moved from run(), statement for statement ---
    # --- real-time plan D8: waiting for a plan without stopping the control loop -----------------------------------
    RETURN_CORRECTION_FALLBACK = 3  # plan D11: correction drops of a return turnaround before the tick plan
    ASYNC_DRIFT_M = 0.02
    ASYNC_DRIFT_RAD = math.radians(1.0)
    ASYNC_MAX_DISCARDS = 3
    ASYNC_FRESH_DEPTH_S = 2.0
    ASYNC_STAND_CONFIRM_S = 2.0  # how long a finished plan waits for the stop detector before it is dropped
    GRID_WAIT_S = 10.0  # transport plan PR-b 3: the planning grid's wait from the first need (as the release wait)
    GRID_SITES = ("live_leg", "release", "withdraw", "stop_replan")  # the real truck's plans asked on the applied correction's grid

    def real_transport_core(self) -> bool:
        """Transport plan PR-b: the real truck's transport core behaviour (off: every call as before)."""
        return bool(getattr(self.options, "real_transport_core", False))

    def _wait_open(self) -> bool:
        waits = self.commands.waits
        return bool(waits) and waits[-1][1] is None

    def _grid_ok(self, newer_than=None) -> bool:
        """The planning grid the worker would see is the applied correction's: the obstacle block's correction is the
        one applied now and its grid is installed (transport plan PR-b 3) -- with ``newer_than``, a grid holding a scan
        whose first beam is later than it (PR-b 1: a fresh observation, a retry on a newer grid)."""
        applied_ = self._applied_now() or (0.0, 0.0, 0.0)
        if tuple(float(v) for v in self.obstacle["applied"]) != tuple(applied_):
            return False
        ready_ = getattr(self.hooks, "grid_ready", None)
        if ready_ is None:
            return True
        return bool(ready_() if newer_than is None else ready_(newer_than))

    def _ask(self, site: str, submit, undo, t: float, rear, newer_than=None) -> None:
        """A plan for ``site``: ``submit(t, rear)`` asks the worker, building its start and grid at that instant. Off
        the transport core it is asked now (every call as before). On it, it waits -- the plan wait open, one wait
        from the first need through drops and re-asks -- until the applied correction's grid is installed, at most
        ``GRID_WAIT_S`` from the first need (transport plan PR-b 3)."""
        if not self.real_transport_core():
            submit(t, rear)
            return
        if self.grid_since is None:
            self.grid_since = float(t)
        if not self._wait_open():
            self.commands.begin_wait(t)
        self.grid_need = SimpleNamespace(site=site, submit=submit, undo=undo, newer_than=newer_than)
        self._grid_try(t, rear)

    @staticmethod
    def _grid_wait_moving(t: float, truth_speed) -> bool:
        """The plan wait's motion test (4d-1): the safety speed's bound, or the speed, over 0.05 m/s."""
        return (truth_speed.bound_mps if isinstance(truth_speed, SafetySpeed) else abs(float(truth_speed))) > 0.05

    def _grid_limit(self, site: str) -> float:
        """The wait's limit from its first need: a standing replan's own (``_second_try``), ``GRID_WAIT_S`` else."""
        sn = self.stop_need if site == "stop_replan" else None
        return self.GRID_WAIT_S if sn is None else float(sn.get("limit_s", self.GRID_WAIT_S))

    def _grid_try(self, t: float, rear) -> None:
        need = self.grid_need
        sn_ = self.stop_need
        limit_ = self._grid_limit(need.site)
        if (need.site == "stop_replan" and sn_ is not None and sn_.get("kind") == "blocked"
                and t - float(self.grid_since) > limit_):
            self._blocked_close(t, "timeout")  # 8.1 follow-up D3: on every wait branch, not the run's end
            return
        # the limit first (Codex PR-b round 1 P2-3): a grid ready only past it, or a re-ask after a late drop, ends too
        self.hooks.require(t - float(self.grid_since) <= limit_, f"grid_wait_timeout:{need.site}")
        if self._grid_ok(getattr(need, "newer_than", None)):
            if need.site == "stop_replan" and not self._stop_standing():
                return  # PR-b 4+0 (Codex PR-b round 16 P2-1): submitted only on a stand, the same need waits
            self.grid_need = None
            self._asking = need
            try:
                need.submit(t, rear)
            finally:
                self._asking = None

    def _grid_drop(self, t: float) -> None:
        """A pause, a cancel or the mission's end while a plan waits for its grid: the wait closes, the site's own
        undo asks it again when the mission runs."""
        need, self.grid_need, self.grid_since = self.grid_need, None, None
        self._moving_carry = None
        if need is not None:
            if self._wait_open():
                self.commands.end_wait(t)
            need.undo()

    def loaded_planner_configs(self):
        """docs/plans/2026-11-14-loaded-curvature-rule.md 3: the (planner, travel) configs for a path driven loaded in
        transport -- the rule's (curvature k x kappa_sat) with ``--loaded-curvature-rule``, the run's own objects
        otherwise, so every call is as before."""
        options = self.options
        if getattr(options, "loaded_planner_config", None) is None:
            return options.planner_config, getattr(options, "travel_config", None)
        return options.loaded_planner_config, options.loaded_travel_config

    def loaded_tight_configs(self, tight, tight_travel):
        """The zero-clearance retry's configs for a loaded transport plan: the caller's own tight pair when the rule is
        off, the rule's configs with no clearance otherwise."""
        cfg, travel = self.loaded_planner_configs()
        if cfg is self.options.planner_config:
            return tight, tight_travel
        return replace(cfg, clearance_m=0.0), (replace(travel, clearance_m=0.0) if travel is not None else None)

    def loaded_mission_kwargs(self, tight: bool = False) -> dict:
        """The mission planner's transport-stage config (plan_transport's ``transport_travel_config``) under the rule;
        nothing when off, so the call is as before. The transport search uses the travel config (the planner config
        when the run has none)."""
        cfg, travel = self.loaded_planner_configs()
        if cfg is self.options.planner_config:
            return {}
        chosen = travel if travel is not None else cfg
        return {"transport_travel_config": replace(chosen, clearance_m=0.0) if tight else chosen}

    def _leg_payload(self, kind: str, scenario_, start, grid_kw: dict, *, retry_on, extra_kw=None) -> dict:
        """A ``leg`` job: the leg planner's call and its tight retry, as the tick would make them; ``extra_kw`` goes to
        both (the return-start backoff, plan 2026-10-27 R2)."""
        options = self.options
        # a transport leg is driven loaded: the loaded curvature rule's configs (the run's own when off)
        cfg, travel = self.loaded_planner_configs() if kind == "transport" else (options.planner_config,
                                                                                 options.travel_config)
        tight_cfg = replace(cfg, clearance_m=0.0)
        tight_travel = replace(travel, clearance_m=0.0) if travel is not None else None
        exit_kw = dict(extra_kw or {})
        if kind == "transport":
            args, tight_args = (scenario_, start, cfg), (scenario_, start, tight_cfg)
            exit_kw.update(self._exit_prefix_kwargs())
        else:
            args = (scenario_, start, options.return_to_pose, cfg)
            tight_args = (scenario_, start, options.return_to_pose, tight_cfg)
        return {"kind": kind, "args": args,
                "kwargs": dict(geometry=self.geometry, travel_config=travel, **grid_kw, **exit_kw),
                "retry_on": tuple(retry_on), "tight_args": tight_args,
                "tight_kwargs": dict(geometry=self.geometry, travel_config=tight_travel, **grid_kw, **exit_kw)}

    def _mission_backoff_kwargs(self) -> dict:
        """docs/plans/2026-10-27-return-start-withdraw-extension.md R2 1: the mission plan's return-start backoff cap
        for the core's plan_transport calls (sync and worker), as _exit_prefix_kwargs gives the exit prefix; none when
        off, so the calls are as before."""
        limit = float(getattr(self.options, "return_start_backoff_m", 0.0) or 0.0)
        return {"return_start_backoff_m": limit, **boxed_backoff_kwargs(self.options)} if limit > 0.0 else {}

    def _return_backoff_kwargs(self, world) -> dict:
        """docs/plans/2026-10-27-return-start-withdraw-extension.md R2 2-3 / R5: the return-start backoff for a return
        replanned at the withdrawal end (the docking release's, the first live return), on ``world`` -- the scenario as
        the planner gets it. The slot-stage props the straight is checked against are its untagged props and its @slot
        props moved with the destination since the preparation, T = destination now o destination then^-1 (the anchors
        were made once, from the destination then; a release moves only the destination); @search props, bounds and
        grid stay. None when off."""
        limit = float(getattr(self.options, "return_start_backoff_m", 0.0) or 0.0)
        if limit <= 0.0:
            return {}
        return {"return_start_backoff_m": limit,
                "backoff_slot_props": [p_.rectangle for p_ in moved_slot_props(self.options.scenario.destination,
                                                                                world)],
                **boxed_backoff_kwargs(self.options)}

    def _blocked_backoff_kwargs(self, world, base: dict) -> dict:
        """docs/plans/2026-12-11-real-blocked-escape.md D2/D3: a real 8.1 blocked return replan's start backoff -- an
        invalid start backs straight off up to ``real_blocked_backoff_m``, the straight checked for contact only
        (``backoff_straight_clearance_m`` 0, against the leg's obstacles and the slot props), its end and the return
        after it at the planner's own clearance. ``base`` (the run's own return backoff) unchanged when the option is
        0 or absent."""
        limit = float(getattr(self.options, "real_blocked_backoff_m", 0.0) or 0.0)
        if limit <= 0.0:
            return base
        slot_ = base.get("backoff_slot_props")
        if slot_ is None:
            slot_ = [p_.rectangle for p_ in moved_slot_props(self.options.scenario.destination, world)]
        return {**base, "return_start_backoff_m": max(limit, float(base.get("return_start_backoff_m", 0.0))),
                "backoff_slot_props": slot_, "backoff_straight_clearance_m": 0.0}

    def _exit_prefix_kwargs(self) -> dict:
        """The worker's transport planners get the run's exit prefix as the hooks' do (the runner binds it there;
        docs/plans/2026-10-22-riibotics-trailer-exit.md D1); none when the run has none."""
        exit_ = getattr(self.hooks, "exit_prefix", None)
        return {} if exit_ is None else {"exit_prefix": exit_}

    def _refresh_for_new_leg(self, t: float, rear) -> None:
        """Right after a plan is taken: the permission's path check on the new leg before the first move (D8b)."""
        obstacle, ms, trackers = self.obstacle, self.ms, self.trackers
        if obstacle is None or ms.phase not in trackers:
            return
        leg_now, leg_dir_now = trackers[ms.phase].leg_ahead()
        obstacle["layer"].refresh(
            t, obstacle["applied"], obstacle["version"], current_pose=tuple(float(v) for v in rear),
            path_ahead=leg_now, loaded=ms.phase in ("lift", "extract", "transport", "lower"), direction=leg_dir_now)

    def _release_request(self, t: float, need: dict) -> None:
        """The release replan of ``need["leg"]``: from the released pose the first time, from where the truck
        stands now when asked again after a drop; its grid and the start share the correction applied now."""
        hooks, options = self.hooks, self.options
        leg = need["leg"]
        after = tuple(float(v) for v in (hooks.slam_rear(t) if need["redo"] else need["after"]))
        start = PlanningPose(*after)
        released_ = self._applied_now()
        grid_kw = hooks.grid_kwargs(None, own=after, applied=released_)
        if leg == "transport":
            payload = self._leg_payload("transport", hooks.grid_world(options.scenario), start, grid_kw,
                                        retry_on=("invalid_start",) if options.grid_planning else ())
        else:
            world_ = hooks.grid_world(self._placed_world(need["return_scenario"]))  # PR-b 1: the put-down pallet
            payload = self._leg_payload("return", world_, start, grid_kw,
                                        retry_on=("invalid_start",) if options.grid_planning else (),
                                        extra_kw=self._return_backoff_kwargs(world_))
        self._request("release", "leg", payload, t, after, released_, ctx={"need": dict(need, redo=True)})

    def _release_finish(self, p, value, t: float, rear) -> None:
        ms, state, paths, trackers, hooks = self.ms, self.state, self.paths, self.trackers, self.hooks
        need = p.ctx["need"]
        leg, event = need["leg"], need["event"]
        replanned = value["result"]
        if value.get("tight"):
            event["tight_retry"] = True
        if leg == "return_home":  # plan 2026-10-27 R6: the first try's backoff (replaced by the tight retry) too
            note_return_backoff(state, "release_replan", value.get("first_backoff"), False)
            note_return_backoff(state, "release_replan", getattr(replanned, "start_backoff", None), replanned.success)
        event.update(replaced_path=hooks.path_record(paths[leg]), replanned=True, replan_status=replanned.status,
                     planning_wall_s=hooks.wall() - p.wall, async_taken_s=float(t))
        if not replanned.success:  # ③b: as the batch path (the worker sends the final try only)
            event.update(failed_plan=failed_plan_record(replanned))
        hooks.require(replanned.success,
                      f"slam_release_replan_failed: {blocked_by(replanned)}{failed_plan_reason(replanned)}")
        paths[leg] = replanned
        state.setdefault("paths", {})[leg] = hooks.path_record(replanned)
        hooks.write_paths()
        trackers[leg] = RearAxlePathTracker(replanned.poses, replanned.directions, replanned.curvatures_inv_m,
                                            trackers[leg].config)
        hooks.add_path_display(self._stage(), replanned, "Transport" if leg == "transport" else "Return",
                               (1.0, 0.65, 0.04) if leg == "transport" else (0.55, 0.2, 0.85))
        if leg == ms.phase:
            ms.phase_started = p.t
        if leg == "transport":
            self.arm_docking()
        self._refresh_for_new_leg(t, rear)

    def _live_leg_finish(self, p, value, t: float, rear) -> None:
        ms, obstacle, state, paths, trackers, hooks, slam = (self.ms, self.obstacle, self.state, self.paths,
                                                             self.trackers, self.hooks, self.slam)
        live = value["result"]
        obstacle.setdefault("live_plans", []).append(
            {"phase": ms.phase, "time_s": p.t, "status": live.status, "turnaround": getattr(live, "turnaround", None),
             "async": True, "taken_s": float(t)})
        if "near_try" in value:  # mock day 30125: a failed near try's own end, for the mission's result
            state.setdefault("live_leg_tries", []).append(
                {"phase": ms.phase, "asked_s": float(p.t), "taken_s": float(t), "status": live.status,
                 "near_try": value["near_try"]})
        if ms.phase == "return_home":  # plan 2026-10-27 R6
            note_return_backoff(state, "live_leg", value.get("first_backoff"), False)
            note_return_backoff(state, "live_leg", getattr(live, "start_backoff", None), live.success)
        if not live.success:
            tries = sum(1 for lp in obstacle["live_plans"] if lp["phase"] == ms.phase)
            if self.real_transport_core():
                # docs/plans/2026-12-24-c-start-without-carry.md (lead): no way yet ends nothing and calls nobody -- the
                # truck stands and asks again; STOP and the other ends stay the operator's
                if tries >= 5:
                    hooks.warn(t, "leg_search_goes_on", {"phase": ms.phase, "tries": tries,
                                                         "status": named_failure(live)}, key=ms.phase)
            else:
                hooks.require(tries < 5, f"obstacle_live_plan_failed in {ms.phase}: {named_failure(live)}")
            obstacle["live_replanned"][ms.phase] = False
            obstacle["live_retry_after_s"] = t + 1.0  # from now: the wait is not a retry interval (Codex D8 P2-6)
            return
        paths[ms.phase] = live
        state["paths"][ms.phase] = hooks.path_record(live)
        hooks.write_paths()
        trackers[ms.phase] = RearAxlePathTracker(live.poses, live.directions, live.curvatures_inv_m,
                                                 trackers[ms.phase].config)
        if ms.phase == "transport" and slam is not None:
            self.arm_docking()
        ms.phase_started = p.t  # with the wait out of the work clock, as the tick that asked would have set it
        self._refresh_for_new_leg(t, rear)

    # --- transport plan PR-b 4+0: the stop replan from the measured pose -------------------------------------------
    STOP_REPLAN_PHASES = ("transport", "return_home")
    STOP_REPLANS_STAGE = 6  # a stage's most (``real_stop_replans_stage``): no mission goes round for ever
    STOP_PLACE_M = 0.30  # stops this near each other are the same place: the truck is not getting on

    def stop_replans_left(self, phase: str, rear) -> bool:
        """Whether a stop of ``phase`` at ``rear`` may still be replanned: ``real_stop_replans`` at one place and
        ``STOP_REPLANS_STAGE`` in one stage (lead 2026-12-17: ws1 29839's carry left its return none)."""
        most = int(getattr(self.options, "real_stop_replans", 0) or 0)
        stage = int(getattr(self.options, "real_stop_replans_stage", self.STOP_REPLANS_STAGE))
        own = [(x, y) for p, x, y in self.stop_replans_at if p == phase]
        here = sum(math.hypot(x - float(rear[0]), y - float(rear[1])) <= self.STOP_PLACE_M for x, y in own)
        return here < most and len(own) < stage

    # docs/plans/2026-12-18-approach-stop-replan.md: the real A approach's stop, before the D5 lead
    def approach_lead_m(self) -> float:
        """The approach's last stretch kept forward and straight: the D5 straight and the first frame's lead."""
        return float(self.geometry.alignment_straight_m) + self.KNOWN_FRAME_LEAD_M

    def approach_line(self) -> tuple:
        """The replanned approach's final straight: the installed approach's end, and the pose ``approach_lead_m`` plus
        the lead retry's margin before it on the end's heading -- the straight the operating run's lead retry plans."""
        end = np.asarray(self.paths["approach"].poses[-1], dtype=float)
        back = self.approach_lead_m() + self.LEAD_RETRY_MARGIN_M
        start = (float(end[0] - back * math.cos(end[2])), float(end[1] - back * math.sin(end[2])), float(end[2]))
        return PlanningPose(*start), PlanningPose(float(end[0]), float(end[1]), float(end[2]))

    def approach_replan_open(self) -> bool:
        """An approach stop the stop replan takes on: ``real_approach_stop_replan``, an A mission, and the truck still
        before the D5 lead -- the pocket check not built, no first-frame stand, no near capture taken or pending.
        Otherwise the stop ends the mission as before."""
        ms, pocket = self.ms, self.pocket
        if self.mission_kind == "B":
            return self.b_replan_open()
        if not (getattr(self.options, "real_approach_stop_replan", False) and ms.phase == "approach"
                and self.mission_kind == "A" and "approach" in self.trackers and "approach" in self.paths):
            return False
        near_ = self.state.get("near_capture") or {}
        if (pocket.get("check") is not None or pocket.get("first_frame_since") is not None
                or near_.get("status") == "done" or (near_.get("second") or {}).get("status") == "pending"
                or pocket.get("planning_pickup") is None):
            return False
        return self.trackers["approach"].remaining_to_goal_m() > self.approach_lead_m()

    def approach_answer_refusal(self, path) -> str | None:
        """A replanned approach taken only when it ends on the installed approach's end (1 mm, 1 mrad) and no reverse
        ends inside its lead (the adoption's own rule); else the refusal, answered as no path."""
        from forklift_core.planning.path_compare import reverse_within_end

        end, new = np.asarray(self.paths["approach"].poses[-1], float), np.asarray(path.poses[-1], float)
        yaw_ = math.atan2(math.sin(new[2] - end[2]), math.cos(new[2] - end[2]))
        if math.hypot(new[0] - end[0], new[1] - end[1]) > 1e-3 or abs(yaw_) > 1e-3:
            return "approach_end_moved"
        if reverse_within_end(path, self.approach_lead_m()):
            return "approach_reverse_in_lead"
        return None

    def stop_replan(self, t: float, reason: str, stop: dict) -> bool:
        """The loop's held stop (a cusp miss or stall, off the path, a stall elsewhere) after its 5 s measured stand:
        True when a replan from the measured pose to the stage's final goal is taken on (the real transport core, a
        planning worker, transport or return_home, ``stop_replans_left``, none open). The plan is
        asked by job_hold on the next ticks (the hold near the goal released first, standing) on the applied
        correction's grid, in one plan wait at most ``GRID_WAIT_S`` from now; False: the caller ends as before."""
        ms, options = self.ms, self.options
        open_ = self.stop_need
        if not (self.real_transport_core() and getattr(options, "grid_planning", False) and self.jobs is not None
                and (ms.phase in self.STOP_REPLAN_PHASES or self.approach_replan_open()) and ms.phase in self.trackers
                and (open_ is None or open_.get("kind") == "blocked")
                and self.stop_replans_left(ms.phase, self.hooks.rear())):
            return False
        at_ = self.hooks.rear()
        if open_ is not None:
            self._blocked_close(t, "superseded")  # 8.1 follow-up D4: the held stop takes over
        row = {"time_s": float(t), "phase": ms.phase, "reason": reason, "leg": stop.get("leg"),
               "position_error_m": stop.get("position_error_m"), "yaw_error_rad": stop.get("yaw_error_rad"),
               "status": "asked"}
        self.state.setdefault("stop_replans", []).append(row)
        self.stop_need = {"kind": "stop", "phase": ms.phase, "reason": reason, "mission_id": self.commands.mission_id,
                          "tracker_id": id(self.trackers[ms.phase]), "first_s": float(t), "charged": False,
                          "asked": False, "retry_after_s": float(t), "newer_than": None, "released": None, "row": row,
                          "at": (float(at_[0]), float(at_[1])),  # the place counted: as judged here, before any release
                          # 3b-1: B's replan stays inside its hold (no release; asked and taken under it)
                          "b": self.mission_kind == "B" and ms.phase == "approach"}
        return True

    def _stop_standing(self) -> bool:
        """The stop replan's stand: the stop detector holds and the safety speed's bound is at most 0.05 m/s."""
        slam = self.slam
        return (slam is None or bool(slam["stop_now"])) and not self._grid_wait_moving(0.0, self.safety_speed())

    def _stop_need_owned(self, t: float) -> bool:
        """The open stop need still belongs to the mission running now, its stage and its tracker; otherwise it is
        dropped first (a cancel, the mission's end, a replan that replaced the tracker) -- before any limit is judged
        (Codex PR-b round 17 P2-2). Ownership is the mission id, not its generation (round 18 P2-2)."""
        sn = self.stop_need
        cmds = self.commands
        why = None
        if cmds.status != "running" or cmds.mission_id != sn["mission_id"]:
            why = "mission"
        elif self.ms.phase != sn["phase"] or id(self.trackers.get(sn["phase"])) != sn["tracker_id"]:
            why = "superseded"
        if why is None:
            return True
        if sn.get("kind") == "blocked":
            self._blocked_close(t, why)  # 8.1 follow-up D4: dropped as a stop need, through the one closing step
            return False
        sn["row"]["status"] = why
        self.stop_need = None
        if self.pending is not None and self.pending.site == "stop_replan":
            self._drop(self.pending, t, why, count=False)
        if self.grid_need is not None and self.grid_need.site == "stop_replan":
            self._grid_drop(t)
        return False

    STOP_DETOUR_S, STOP_ANSWER_S = 4.0, 1.0  # docs/plans/2026-12-17-other-pallets-as-obstacles.md

    STOP_LONG_S, STOP_LONG_DETOUR = other_pallets.DETOUR_S, 0.75  # docs/plans/2026-12-17-standing-detour-second-try.md

    def _stop_world(self, scenario_, left_s: float = GRID_WAIT_S, long: bool = False):
        """The stop replan's scenario; with other pallets in it, the ways round them have at most half of what is left
        of the need's time (the retry may want the other half), the second try's most of it."""
        world = self.hooks.grid_world(scenario_)
        others = getattr(world, "others", None)
        left_ = max(left_s, 0.0)
        return world if others is None else replace(
            world, others=replace(others, budget_s=left_ * self.STOP_LONG_DETOUR if long
                                  else min(self.STOP_DETOUR_S, left_ / 2)))

    def _second_try(self, sn: dict, short: bool, t: float) -> bool:
        """A standing replan that failed for want of time with other pallets in its world is asked once more, now, its
        limit ``STOP_LONG_S`` from the first need (docs/plans/2026-12-17-standing-detour-second-try.md). A blocked
        need's only once a stand: five of them never stand that long each."""
        row = sn["row"]
        if not short or sn.get("limit_s") is not None:
            return False
        if sn.get("kind") == "blocked" and any(
                r_ is not row and r_.get("second_try_s") is not None and r_["phase"] == row["phase"]
                and math.hypot(r_["rear"][0] - row["rear"][0], r_["rear"][1] - row["rear"][1]) <= self.BLOCKED_RESET_M
                for r_ in self.state.get("blocked_replans", ())):
            return False
        sn.update(limit_s=self.STOP_LONG_S, asked=False, retry_after_s=float(t), newer_than=None)
        row["second_try_s"] = float(t)
        return True

    def _stop_need_deadline(self, t: float) -> None:
        sn = self.stop_need
        spent_ = t - sn["first_s"] > self._grid_limit("stop_replan")
        if sn.get("kind") == "blocked":
            if spent_:
                self._blocked_close(t, "timeout")  # 8.1 follow-up D3: the limit closes it, the mission goes on
            return
        if spent_:
            sn["row"]["status"] = "timeout"
        names_ = sn["row"].get("blocking_pallets")
        beside_ = f": blocked_by_pallet:{','.join(names_)}:" if names_ else ""
        self.hooks.require(not spent_, f"grid_wait_timeout:stop_replan{beside_}")

    def _stop_need_tick(self, t: float, rear, truth_speed) -> SimpleNamespace:
        """job_hold with no plan out and no grid need: the stop need's own wait -- its 1 s motion watch, and the ask
        once the hold is released, any SLAM release goes first and the retry time has come."""
        sn, slam = self.stop_need, self.slam
        if self._grid_wait_moving(t, truth_speed):
            self._moving_carry = t if self._moving_carry is None else self._moving_carry
            self.hooks.require(t - self._moving_carry <= 1.0, "planning_wait_moving")
        else:
            self._moving_carry = None
        # 3b-1 (Codex design round 2 P1-1): B asks under the hold it started with -- its distance and 1.5 m expiry run on
        held_ = slam is not None and slam["tracker"].mode == "holding" and not sn.get("b")
        first_ = slam is not None and (slam.get("pending_release") is not None or self.release_replan_needed is not None)
        if not sn["asked"] and t >= sn["retry_after_s"] and not held_ and not first_:
            sn["asked"] = True
            self.grid_since = sn["first_s"]  # one limit: the first need's (the grid wait's own anchor too)

            def undo_(sn_=sn):
                if self.stop_need is sn_:
                    sn_["asked"] = False
            self._ask("stop_replan", lambda t_, rear_, sn_=sn: self._stop_replan_submit(t_, rear_, sn_), undo_, t,
                      rear, newer_than=sn["newer_than"])
        elif not self._wait_open():
            self.commands.begin_wait(t)
        return SimpleNamespace(hold=True)

    def _stop_replan_submit(self, t: float, rear, sn: dict) -> None:
        """The worker's plan from ``rear`` (the asking instant, after the release) to the stage's final goal on the
        grid of that instant: the transport planner, or the return planner around the put-down pallet without the
        first return's turnaround (Codex PR-b round 14 P3). The first submit charges the mission's count."""
        hooks, slam, options = self.hooks, self.slam, self.options
        start = PlanningPose(float(rear[0]), float(rear[1]), float(rear[2]))
        blocked_ = sn.get("kind") == "blocked"
        # 8.1 follow-up D2: a blocked need has no clearance-0 or newer-grid retry -- the clearance keeps the detour off
        # the cell that stopped the truck
        retry_ = () if blocked_ else ("invalid_start", "no_path")
        # with other pallets a search may be long: the whole answer keeps the need's limit (Codex PR B round 2 P2-4)
        # -- in the last moments half of what is left goes to the first way, none to ways round (round 3 P2-3)
        limit_ = float(sn.get("limit_s") or self.GRID_WAIT_S)
        long_ = limit_ > self.GRID_WAIT_S  # the second try: a longer limit, most of it for the ways round
        rest_ = limit_ - (t - float(sn["first_s"]))
        left_ = rest_ - self.STOP_ANSWER_S
        if sn["phase"] == "transport":
            sc_ = slam.get("transport_scenario", options.scenario) if slam is not None else options.scenario
            payload = self._leg_payload("transport", self._stop_world(sc_, left_, long_), start, hooks.grid_kwargs(None),
                                        retry_on=retry_)
        elif sn["phase"] == "approach" and sn.get("b"):
            # 3b-1: the first B request again from the measured pose -- its range rectangle, stand distances and
            # pallets beside, the target fixed on the map; the grid and correction of now
            req_ = self.b_request
            payload = self._b_approach_payload(req_, start, self._stop_world(req_["scenario"], left_, long_))
            if payload["kwargs"].get("others") or getattr(payload["args"][0], "others", None) is not None:
                # the ways round them (seen beside the target or on the map) get the transport's share (Codex impl r1
                # P2-3, r2 P2-2)
                payload["kwargs"]["budget_s"] = (left_ * self.STOP_LONG_DETOUR if long_
                                                 else min(self.STOP_DETOUR_S, max(left_, 0.0) / 2))
        elif sn["phase"] == "approach":
            payload = self._approach_payload(self._stop_world(options.scenario, left_, long_), start)
        else:
            sc_ = options.scenario if slam is None else slam.get("return_scenario",
                                                                 slam.get("transport_scenario", options.scenario))
            sc_ = self._placed_world(sc_)
            backoff_kw_ = self._return_backoff_kwargs(self._stop_world(sc_, left_, long_))
            if blocked_:
                backoff_kw_ = self._blocked_backoff_kwargs(self._stop_world(sc_, left_, long_), backoff_kw_)
            payload = self._leg_payload("return", self._stop_world(sc_, left_, long_), start,
                                        hooks.grid_kwargs("return", sc_.destination),
                                        retry_on=retry_, extra_kw=backoff_kw_)
        # the need ends after its limit: no first try with steering room in front of the search, which may use it up
        # (8 s against 22 s for one transport, 2026-12-17)
        steering_room(payload, drop=True)
        others_ = getattr(payload["args"][0], "others", None) is not None or bool(payload["kwargs"].get("others"))
        if others_:
            for kw_ in (payload["kwargs"], payload.get("tight_kwargs", {})):
                kw_["deadline"] = time.monotonic() + max(left_, rest_ / 2, 0.0)
        if blocked_:
            # D3 (Codex impl r2 P2-2): the worker judges the same path on the current path as asked (the whole Isaac
            # rule, off the control tick)
            cur_ = self.trackers[sn["phase"]]
            payload["same_as"] = {"poses": np.asarray(self.paths[sn["phase"]].poses, dtype=float),
                                  "remaining_m": float(cur_.remaining_to_goal_m())}
        if not sn["charged"]:
            sn["charged"] = True
            if blocked_:
                self.blocked_replans_used += 1
            else:
                self.stop_replans_used += 1
                self.stop_replans_at.append((sn["phase"], *sn["at"]))
        newest_ = getattr(hooks, "grid_newest_s", None)
        # the grid the worker sees: a no-path answer's retry waits for one newer than it (Codex PR-b round 19 P2-1)
        self._request("stop_replan", "plan_approach" if sn.get("b") else "leg", payload, t, rear, self._applied_now(),
                      ctx={"need": sn, "grid_newest_s": None if newest_ is None else newest_(),
                           "others": others_})
        if blocked_:
            self._note_blocked_submit(sn, payload, t)

    def _approach_payload(self, world, start) -> dict:
        """The approach's ``leg`` job (plan_approach_leg): to the approach line on the mission plan's grids -- the shared
        one with the target pallet as an obstacle, the straight on the grid without its own cells -- with the scene's
        bounds as the real preparation plans (no pickup bounds), and no clearance-0 retry."""
        options, geometry = self.options, self.geometry
        pick = self.pocket["planning_pickup"]
        target = PlanningPose(float(pick.x_m), float(pick.y_m), float(pick.yaw_rad))
        grid_ = dict(self.hooks.grid_kwargs("mission", target))
        grid_["pickup_obstacle"] = Rectangle(target.x_m, target.y_m, geometry.pallet_depth_m, geometry.pallet_width_m,
                                             target.yaw_rad)
        line_start, line_end = self.approach_line()
        args = (world, start, line_start, line_end, options.planner_config)
        kwargs = dict(geometry=geometry, pickup_bounds=None, **grid_)
        return {"kind": "approach", "args": args, "kwargs": kwargs, "retry_on": (), "tight_args": args,
                "tight_kwargs": dict(kwargs)}

    def _stop_replan_finish(self, p, value, t: float, rear) -> None:
        """A stop replan's answer taken: a path replaces the stage's whole remaining path and its tracker (as the first
        live leg's install); none -- asked again from a newer grid after 1 s, in the same wait and limit."""
        ms, state, paths, trackers, hooks, slam = (self.ms, self.state, self.paths, self.trackers, self.hooks,
                                                   self.slam)
        sn = p.ctx["need"]
        live = value["result"]
        row = sn["row"]
        row.setdefault("answers", []).append({"asked_s": float(p.t), "taken_s": float(t), "status": live.status,
                                              **({"near_try": value["near_try"]} if "near_try" in value else {})})
        row.pop("blocking_pallets", None)  # the last answer's only
        if not live.success:
            names_ = (getattr(live, "other_pallets", None) or {}).get("blocking")
            if names_:
                row["blocking_pallets"] = list(names_)
            if self.stop_need is sn and p.ctx.get("others") and self._second_try(
                    sn, out_of_time(live) or bool(value.get("late")), t):
                return
        if sn.get("kind") == "blocked" and self.stop_need is sn:
            # 8.1 follow-up D3: no path, or the path the truck is on -- closed, the truck stands under the permission
            if not live.success:
                backoff_ = getattr(live, "start_backoff", None)
                if backoff_ is not None:
                    row["start_backoff"] = dict(backoff_)  # how far back it looked, what was in the way
                self._blocked_close(t, str(live.status))
                return
            if value.get("same_path"):
                self._blocked_close(t, "same_path")
                return
        if not live.success:
            if self.stop_need is sn:
                sn.update(asked=False, retry_after_s=float(t) + 1.0, newer_than=p.ctx.get("grid_newest_s"))
                if sn.get("limit_s") is not None:
                    sn["limit_s"] = self.GRID_WAIT_S  # the one longer try is spent: the ten seconds again
            return
        phase = sn["phase"]
        paths[phase] = live
        state["paths"][phase] = hooks.path_record(live)
        hooks.write_paths()
        trackers[phase] = RearAxlePathTracker(live.poses, live.directions, live.curvatures_inv_m,
                                              trackers[phase].config)
        if phase == "transport" and slam is not None:
            self.arm_docking()
        if sn.get("b"):
            self.b_replanned = True  # 3b-1 (Codex design round 2 P1-2): the transmit sweep keeps to the confirmed area
        ms.phase_started = p.t
        if sn.get("kind") == "blocked" and self.obstacle is not None:
            # Codex impl r2 P2-1: the path from the measured pose on the grid of now is the stage's live leg too -- a
            # first live leg still to come (its first answer had no path) must not replace it
            self.obstacle.setdefault("live_replanned", {})[phase] = True
        self._refresh_for_new_leg(t, rear)
        row.update(status="success", taken_s=float(t), length_m=float(getattr(live, "length_m", 0.0)))
        backoff_ = getattr(live, "start_backoff", None)
        if sn.get("kind") == "blocked" and backoff_ is not None:
            # docs/plans/2026-12-11-real-blocked-escape.md: whether the installed path starts with the backoff straight
            row["start_backoff"] = dict(backoff_)
            if backoff_.get("status") == "prefix":
                # docs/plans/2026-12-11-real-blocked-escape.md section 8: the backoff straight starts after the real loop's
                # standing steer -- the truck stands blocked on the old path's steering, whose stop arc the permission
                # asks (HIL 28135: the prefix installed five times and never started)
                self.install_backoff_steer(t, {
                    "phase": phase, "tracker": id(trackers[phase]), "mission_id": self.commands.mission_id,
                    "since_s": float(t), "count": int(row["count"]),
                    "kappa_inv_m": float(np.asarray(live.curvatures_inv_m, dtype=float)[0]), "noted": []})
        self.stop_need = None
        dirs_ = np.asarray(getattr(live, "directions", ()), dtype=int)
        if sn.get("kind") != "blocked" and dirs_.size > 1 and dirs_[1] < 0:
            # lead 2026-12-18: a stop replan's way that starts in reverse is shown -- one line, no wait or confirmation
            # (the truck has stood its 5 s; the rear obstacle check stays)
            back_ = int(np.argmax(dirs_[1:] > 0)) + 1 if (dirs_[1:] > 0).any() else len(dirs_)
            seg_ = np.asarray(live.poses, dtype=float)[:back_, :2]
            hooks.warn(t, "stop_replan_reverse", {"phase": phase,
                                                  "reverse_m": float(np.hypot(*np.diff(seg_, axis=0).T).sum())},
                       key=(phase, float(t), "reverse"))
        if sn.get("kind") == "blocked":
            self._blocked_acc = None
            hooks.warn(t, "obstacle_replan", {"phase": phase, "stage": "answered", "status": "success", "installed": True,
                                              "count": row["count"], "length_m": row["length_m"],
                                              **({} if backoff_ is None else
                                                 {"backoff_m": float(backoff_.get("length_m", 0.0)),
                                                  "backoff_status": backoff_.get("status")})},
                       key=(phase, row["count"], "answered"))

    # --- 8.1 follow-up: the blocked replan (docs/plans/2026-12-07-real-blocked-replan.md) ------------------------
    BLOCKED_REPLAN_S = 1.0  # accumulated held output for an occupied cell before a plan is asked (the Isaac runner's)
    BLOCKED_RESET_S = 2.0  # work time without the hold that starts the accumulation again
    BLOCKED_RESET_M = 0.10  # odometry travel since the accumulation's start that starts it again
    BLOCKED_RETRY_S = 5.0  # a closed blocked need: the next one not before this much work time (and a fresh 1 s)
    BLOCKED_DROPS = 3  # adoption drops (moving, drift, slam_mode) that close a blocked need

    def _blocked_odom(self, rear) -> tuple:
        """The odometry base position the accumulation's travel is measured on (the control pose when it answers none)."""
        pose = self.hooks.slam_odom_base()
        pose = rear if pose is None else pose
        return float(pose[0]), float(pose[1])

    def _blocked_tick(self, t: float, rear, held: bool, *, at_goal: bool = False) -> None:
        """D1: one tick of the real core's accumulated occupied hold -- ``held``: the permission held the output at
        zero for an occupied cell this tick (``at_goal``: the loop's C1 cap where the permission does not act). Keyed by
        (mission, phase, tracker, leg direction, inside the goal's hold); a tick without the hold neither adds nor
        resets; 2 s of work time without it or 0.10 m of odometry travel since its start resets it. At 1 s the need is
        judged (_blocked_due)."""
        ms, trackers, cmds = self.ms, self.trackers, self.commands
        limit = int(getattr(self.options, "real_blocked_replans", 0) or 0)
        if limit <= 0 or ms.phase not in self.STOP_REPLAN_PHASES or ms.phase not in trackers:
            self._blocked_acc = None
            return
        tracker = trackers[ms.phase]
        leg_dir = tracker.leg_ahead()[1]
        at_goal = at_goal or self._goal_hold_key == (cmds.mission_id, ms.phase, id(tracker))
        # the goal's hold is its own count (Codex impl r3 P2): a second held outside it is not carried in
        key = (cmds.mission_id, ms.phase, id(tracker), 1 if float(leg_dir or 0.0) >= 0.0 else -1, bool(at_goal))
        odom = self._blocked_odom(rear)
        acc = self._blocked_acc
        # the key is judged on a held tick only: a tick without the hold neither adds nor resets (the delivery
        # straight's permission tick, not held, comes before the loop's C1 cap tick in the same cycle)
        if acc is not None and ((held and acc["key"] != key)
                                or cmds.work_elapsed(acc["last_s"], t) > self.BLOCKED_RESET_S
                                or math.hypot(odom[0] - acc["odom"][0], odom[1] - acc["odom"][1])
                                > self.BLOCKED_RESET_M):
            acc = self._blocked_acc = None
        if not held:
            return
        if (not at_goal and self._blocked_retry_s is not None
                and cmds.work_elapsed(self._blocked_retry_s, t) < self.BLOCKED_RETRY_S):
            # D3 (Codex impl r1 P2-3): after a close the fresh second is counted from the retry time on -- not the
            # goal's warning, which keeps its own second (impl r2 P2-3)
            return
        if acc is None:
            acc = self._blocked_acc = {"key": key, "held_s": 0.0, "odom": odom, "last_s": float(t)}
        acc["held_s"] += self._tick_dt()
        acc["last_s"] = float(t)
        if acc["held_s"] + 1e-9 >= self.BLOCKED_REPLAN_S:
            self._blocked_due(t, rear, tracker, limit, at_goal)

    def blocked_cap_tick(self, t: float, rear, held: bool) -> None:
        """D1 scope (Codex plan r3 P2): the loop's C1 final cap where the permission does not act (the transport's
        delivery straight) held at zero for an occupied cell -- the goal's own approach: its second warns
        ``obstacle_at_goal``, no plan is asked."""
        if self.real_transport_core():
            if held:
                self.note_end_refusal(t)
            self._blocked_tick(t, rear, held, at_goal=True)

    _end_refused_t = None

    # docs/plans/2026-12-11-real-blocked-escape.md section 8: the installed backoff prefix's standing steer (the real loop
    # runs it): None, or the stage's phase, tracker, mission, start, count, the prefix's first curvature and its notes
    backoff_steer = None
    standing_steer_t = None  # the tick (t) whose frame the real loop made a standing steer: its wheels are cut to zero
    BACKOFF_STEER_MAX_S = 5.0  # work time from the install; past it the stage ends and the loop goes on as before

    # docs/plans/2026-12-19-cusp-presteer.md (``real_cusp_presteer``): a new transport / return leg's standing steer runs
    # in the same slot (``kind: "cusp"``); its limit is longer (a 0.5 rad swing at the snapshot-slowed 0.06 rad/s is 7.5 s)
    CUSP_PRESTEER_MAX_S = 10.0

    def install_backoff_steer(self, t: float, stage: dict) -> None:
        """The blocked escape's stage goes into the slot; a cusp presteer stage there gives way (noted ``ended``)."""
        self.cusp_presteer_end(t, "blocked")
        self.backoff_steer = stage

    def cusp_presteer_end(self, t: float, why: str) -> None:
        """A cusp presteer stage in the slot ends before its own end (another leg, path, phase or mission, a blocked
        stage): one ``ended`` warning, the slot cleared. Nothing when the slot holds no cusp stage."""
        st = self.backoff_steer
        if st is None or st.get("kind") != "cusp":
            return
        if not {"steered", "timeout"} & set(st["noted"]):
            self.cusp_presteer_note(t, "ended", why=why)
        self.backoff_steer = None

    def cusp_presteer_note(self, t: float, status: str, **values) -> None:
        """The cusp presteer stage's warnings: ``install``, ``steered``, ``timeout``, ``ended`` -- once per stage and
        status; the mission's counts for its result."""
        st = self.backoff_steer
        if st is None or st.get("kind") != "cusp" or status in st["noted"]:
            return
        st["noted"].append(status)
        sm_ = self._cusp_presteer_state()
        if status == "install":
            sm_["legs"] += 1
        elif status in ("steered", "timeout", "ended"):
            sm_[{"steered": "steered", "timeout": "timeouts", "ended": "ended"}[status]] += 1
            sm_["stand_s"] += float(self.commands.work_elapsed(st["since_s"], t))
        self.hooks.warn(t, "cusp_presteer", {"phase": st["phase"], "leg": int(st["leg"]), "stage_s": float(st["since_s"]),
                                             "status": status, **values},
                        key=(st["phase"], st["tracker"], int(st["leg"]), float(st["since_s"]), status))

    def _cusp_presteer_state(self) -> dict:
        mission_ = self.commands.mission_id
        sm_ = getattr(self, "_cusp_presteer", None)
        if sm_ is None or sm_["mission"] != mission_:
            sm_ = self._cusp_presteer = {"mission": mission_, "legs": 0, "steered": 0, "timeouts": 0, "ended": 0,
                                         "stand_s": 0.0}
        return sm_

    def cusp_presteer_summary(self, mission_id) -> dict | None:
        """The mission's cusp presteer stages for its result; None when none was installed in that mission."""
        sm_ = getattr(self, "_cusp_presteer", None)
        if sm_ is None or sm_["mission"] != mission_id or not sm_["legs"]:
            return None
        return {k: (round(float(v), 3) if k == "stand_s" else int(v)) for k, v in sm_.items() if k != "mission"}

    def backoff_steer_note(self, t: float, status: str, **values) -> None:
        """One warning per stage and status (``stop_wait``, ``steer``, ``steered``, ``timeout``)."""
        st = self.backoff_steer
        if st is None or status in st["noted"]:
            return
        if st.get("kind") == "cusp":
            # plan r1 P1: a cusp stage has no ``count``; its steps are not warned, its ends are its own warnings
            if status in ("steered", "timeout"):
                self.cusp_presteer_note(t, status, **values)
            return
        st["noted"].append(status)
        self.hooks.warn(t, "backoff_steer", {"phase": st["phase"], "count": st["count"], "status": status,
                                             "kappa_inv_m": st["kappa_inv_m"], **values},
                        key=(st["phase"], st["count"], status))

    def note_end_refusal(self, t: float) -> None:
        """8.1 (Codex impl rounds 2-3): the delivery straight's C1 cap refused an obstacle this tick -- an end stall's
        arrival (and the lowering) stands a second clear of the last such refusal since the stop."""
        self._end_refused_t = float(t)

    def _blocked_refusal(self) -> str | None:
        """Why no blocked need may open now (None: it may): off, another plan or need open, the real cusp monitor
        holding a stop (it goes first), the SLAM tracker holding or a release pending (D3a)."""
        options, slam = self.options, self.slam
        if not (self.real_transport_core() and getattr(options, "grid_planning", False) and self.jobs is not None):
            return "off"
        if (self.stop_need is not None or self.pending is not None or self.grid_need is not None
                or self.withdraw_guard is not None):
            return "busy"
        mon_ = self.hooks.cusp_monitor() if hasattr(self.hooks, "cusp_monitor") else None
        if mon_ is not None and getattr(mon_, "stop", None) is not None:
            return "cusp_stop"
        if slam is not None and (slam["tracker"].mode == "holding" or slam.get("pending_release") is not None
                                 or self.release_replan_needed is not None):
            return "slam_hold"
        return None

    def _blocked_due(self, t: float, rear, tracker, limit: int, at_goal: bool) -> None:
        """D1-D5 at 1 s of accumulated hold: inside the final goal hold a warning only; otherwise, unless refused or
        before the retry time, a blocked need -- or, the budget spent, its warning once per (mission, phase)."""
        ms, cmds, hooks = self.ms, self.commands, self.hooks
        values = {"phase": ms.phase, "leg": int(getattr(tracker, "leg_index", -1)),
                  "pose": [float(v) for v in tuple(rear)[:3]]}
        if at_goal:
            hooks.warn(t, "obstacle_at_goal", {**values, "remaining_m": float(tracker.remaining_to_goal_m())},
                       key=(ms.phase,))
            return
        if self._blocked_refusal() is not None:
            return
        if self._blocked_retry_s is not None and cmds.work_elapsed(self._blocked_retry_s, t) < self.BLOCKED_RETRY_S:
            return
        rows = self.state.setdefault("blocked_replans", [])
        if self.blocked_replans_used >= limit:
            hooks.warn(t, "obstacle_replans_spent", {**values, "used": int(self.blocked_replans_used),
                                                     "last_status": rows[-1]["status"] if rows else None,
                                                     **(self._blocked_why(rows[-1]) if self._same_stand(rows, values)
                                                        else {})},
                       key=(ms.phase,))
            return
        row = {"time_s": float(t), "phase": ms.phase, "leg": values["leg"], "rear": values["pose"],
               "count": len(rows) + 1, "status": "asked", "submits": []}
        if self._occupied_cells is not None:
            row["cells"] = dict(self._occupied_cells)  # 8.1 follow-up 2 D3: what stopped the truck, as asked
        rows.append(row)
        self.stop_need = {"kind": "blocked", "phase": ms.phase, "reason": "occupied", "mission_id": cmds.mission_id,
                          "tracker_id": id(tracker), "first_s": float(t), "charged": False, "asked": False,
                          "retry_after_s": float(t), "newer_than": None, "released": None, "row": row}
        self._blocked_acc = None
        hooks.warn(t, "obstacle_replan", {**values, "stage": "asked", "count": row["count"]},
                   key=(ms.phase, row["count"], "asked"))

    def _note_blocked_submit(self, sn: dict, payload: dict, t: float) -> None:
        """8.1 follow-up 2 D3 (Codex plan r1-r2 P2-4): the planning grid this submit gave the worker, looked up at the
        cells that stopped the truck -- ``occupied``, ``free`` (unknown is free to the planner) or ``out_of_grid`` --
        with the job and the correction it was asked on; ``no_occupancy`` when the payload carries none."""
        row = sn["row"]
        cells_ = row.get("cells") or {}
        grid_ = (payload.get("kwargs") or {}).get("occupancy")
        applied_ = self._diag_value(self.obstacle.get("applied"))
        entry = {"t": float(t), "job": None if self.pending is None else self._diag_value(self.pending.job),
                 "applied": applied_, "correction_changed": cells_.get("applied", applied_) != applied_}
        if grid_ is None:
            entry["states"] = "no_occupancy"
        elif entry["correction_changed"]:
            entry["states"] = "not_comparable"  # Codex impl r1 P2-3: the cells were seen on another correction
        else:
            states = []
            for x, y in cells_.get("cells_xy") or []:
                i, j = grid_.cell_of(float(x), float(y))
                if 0 <= i < grid_.occupied.shape[0] and 0 <= j < grid_.occupied.shape[1]:
                    states.append("occupied" if bool(grid_.occupied[i, j]) else "free")
                else:
                    states.append("out_of_grid")
            entry["states"] = states
        row.setdefault("submits", []).append(entry)

    def _same_stand(self, rows: list, values: dict) -> bool:
        """The last blocked row is this very stand's: its phase and, within the accumulation's travel, its place."""
        last = rows[-1] if rows else None
        return (last is not None and last["status"] != "success" and last["phase"] == values["phase"]
                and math.hypot(last["rear"][0] - values["pose"][0], last["rear"][1] - values["pose"][1])
                <= self.BLOCKED_RESET_M)

    @staticmethod
    def _blocked_why(row: dict | None) -> dict:
        """What a blocked row that installed nothing tells the operator: the backoff's result, the distance looked over,
        the one the search home was tried from, and one cell in the way (world, m) -- the backoff's own, else one that
        stopped the truck and was occupied in the plan's grid too."""
        row = row or {}
        back = row.get("start_backoff") or {}
        by = back.get("blocked_by") or {}
        out = {} if not row.get("blocking_pallets") else {"blocking_pallets": list(row["blocking_pallets"])}
        if back:
            out.update(backoff_status=back.get("status"), backoff_limit_m=back.get("limit_m"),
                       backoff_need_m=back.get("advice_m"))
            if str(back.get("status", "")).startswith("unmet:search_"):  # the planner's own length (its record holds 0)
                out["backoff_tried_m"] = min(back["advice_m"] + back["pad_m"], back["last_m"], back["limit_m"])
        if by:
            out.update(backoff_blocked=by.get("kind"), backoff_blocked_at_m=by.get("at_m"))
        cells = by.get("cells_xy")
        if not by:
            states = ((row.get("submits") or [{}])[-1]).get("states")
            cells = [c for c, s in zip((row.get("cells") or {}).get("cells_xy") or (), states) if s == "occupied"] \
                if isinstance(states, list) else None
        if cells:
            out["cell_xy"] = [float(v) for v in cells[0]]
        return out

    def _blocked_close(self, t: float, status: str) -> None:
        """D3: the one closing step of a blocked need that installs nothing -- its job and grid need dropped, the plan
        wait ended (the work clock runs again), the next need after BLOCKED_RETRY_S and a fresh second of hold. Never
        the mission's end; a submitted need was charged at its submit."""
        sn, self.stop_need = self.stop_need, None
        row = sn["row"]
        row.update(status=status, closed_s=float(t))
        if not row.get("submits"):
            row["not_submitted"] = True  # D3: closed before the worker was asked
        p = self.pending
        if p is not None and p.site == "stop_replan" and (p.ctx or {}).get("need") is sn:
            self._drop(p, t, status, count=False)
        if self.grid_need is not None and self.grid_need.site == "stop_replan":
            self.grid_need = None
        if self.pending is None and self.grid_need is None and self.withdraw_guard is None:
            # only the need's own wait and grid anchor (Codex impl r1 P2-1): another plan's stay as they are
            if self._wait_open():
                self.commands.end_wait(t)
            self.grid_since = None
            self._moving_carry = None
        self._blocked_retry_s, self._blocked_acc = float(t), None
        self.hooks.warn(t, "obstacle_replan", {"phase": sn["phase"], "stage": "answered", "status": status,
                                               "installed": False, "count": row["count"], **self._blocked_why(row)},
                        key=(sn["phase"], row["count"], "answered"))

    def _dock_finish(self, p, value, t: float, rear) -> None:
        """D9b: the match taken -- the rest of the docking from it, then this tick's pose as the asking call sites
        read it after the docking (a retry may have released the correction)."""
        hooks, slam = self.hooks, self.slam
        self.state["async_plans"][-1]["dock_reason"] = getattr(value["result"], "reason", None)
        self.dock_at_delivery_straight(t, answer=(p.ctx, value["result"], value.get("wall_s", 0.0)))
        rear_ = hooks.slam_rear(t)
        hooks.set_rear(rear_)
        slam["control"][-1][1:4] = rear_.tolist()

    def leg_unsearched(self, leg: str) -> bool:
        """Whether ``leg`` still is the placeholder of ``plan_transport(search_later_legs=False)``: no path to follow, hold
        or arm by -- the live leg plans it (docs/plans/2026-12-24-c-start-without-carry.md)."""
        return leg in ("transport", "return_home") and getattr(self.paths.get(leg), "status", None) == "not_searched"

    def job_pending(self) -> bool:
        return self.pending is not None or self.grid_need is not None

    def _applied_now(self):
        slam = self.slam
        if slam is None or slam["tracker"].applied is None:
            return None
        return tuple(float(v) for v in slam["tracker"].applied[0])

    def _request(self, site: str, name: str, payload: dict, t: float, rear, applied, ctx: dict) -> None:
        """Ask the worker for a plan; the work clocks stand still until it is taken or dropped (D8c)."""
        slam = self.slam
        if self.pending is not None:  # one plan waited for at a time (Codex D8 implementation P1)
            self._drop(self.pending, t, "superseded", count=False)
        # a plan of the grid wait: whether its search tries with steering room first (``job_hold``'s drop)
        roomy_ = self._asking is not None and steering_room(payload, drop=getattr(self._asking, "bare", False))
        job = self.jobs.submit(name, payload)
        if not (self.real_transport_core() and self._wait_open()):  # PR-b 3: the grid wait's own wait goes on
            self.commands.begin_wait(t)
        self.pending = SimpleNamespace(
            site=site, job=job, t=float(t), rear=tuple(float(v) for v in rear), applied=applied,
            mode=slam["tracker"].mode if slam is not None else None, hold=self.hold_count(),
            gen=self.commands.mission_gen, phase=self.ms.phase, ctx=ctx, wall=self.hooks.wall(), moving_since=None,
            answer=None, answered_s=None, grid=self._asking, roomy=roomy_,
            # PR-b 3 (Codex PR-b round 2 P2): the grid generation a grid plan was asked on
            version=None if self.obstacle is None else self.obstacle.get("version"))
        self.state.setdefault("async_plans", []).append(
            {"site": site, "job": job, "requested_s": float(t), "phase": self.ms.phase,
             "asked": self._plan_context(rear, applied)})

    def _plan_context(self, rear, applied) -> dict:
        """What a plan was asked on and taken on, for the run's record (Codex real-time D8 round 10: the async
        runs could not be told apart from the synchronous ones without it): the control and true rear poses, the
        applied correction, the SLAM mode and hold count."""
        slam = self.slam
        return {"rear": [float(v) for v in rear], "truth_rear": self._pose_list(self.hooks.truth_rear()),
                "applied": None if applied is None else [float(v) for v in applied],
                "mode": slam["tracker"].mode if slam is not None else None, "hold": self.hold_count()}

    def _job_invalid(self, p, t: float, rear) -> str | None:
        """Why the plan p may not be taken now (None: it may), judged on the current state (D8b). A preparation
        (persistent console plan D2) is judged on its own status and on the targets list it was asked on."""
        cmds, slam = self.commands, self.slam
        if p.site == "prepare":
            if cmds.status != "preparing" or cmds.mission_gen != p.gen:
                return "mission"
            if self.targets.revision != p.ctx["targets_revision"]:
                return "targets"
            if p.ctx.get("loaded") and not self.hooks.loaded_cargo_ok():
                return "cargo"  # plan D5 6c item 4a: the carried pallet is no longer what the submit delivers
        elif cmds.status != "running" or cmds.mission_gen != p.gen:
            return "mission"
        elif self.ms.phase != p.phase:
            return "phase"
        if self._applied_now() != p.applied:
            return "correction"
        if (getattr(p, "grid", None) is not None and self.obstacle is not None
                and self.obstacle.get("version") != getattr(p, "version", None)):
            # transport plan PR-b 3 (Codex PR-b round 2 P2): a correction A -> B -> A while the worker computed leaves
            # the applied correction as asked but the grid two generations old -- asked again on the grid of now
            return "correction"
        if (p.site == "live_leg" and (p.ctx or {}).get("turnaround")
                and getattr(self.hooks, "test_return_correction_drops", 0) > 0):
            self.hooks.test_return_correction_drops -= 1  # plan D11 tests only: the fallback forced
            return "correction"
        if slam is not None and (slam["tracker"].mode != p.mode or self.hold_count() != p.hold):
            return "slam_mode"
        if slam is not None and not slam["stop_now"]:
            return "moving"
        dx, dy = float(rear[0]) - p.rear[0], float(rear[1]) - p.rear[1]
        dyaw = math.atan2(math.sin(float(rear[2]) - p.rear[2]), math.cos(float(rear[2]) - p.rear[2]))
        if math.hypot(dx, dy) > self.ASYNC_DRIFT_M or abs(dyaw) > self.ASYNC_DRIFT_RAD:
            return "drift"
        return None

    def job_hold(self, t: float, rear, truth_speed: float, paused: bool, adopt: bool = True) -> SimpleNamespace:
        """At each control tick's start in a real-time run (D8b): whether this tick stands for a plan. A finished
        plan is checked and taken (or dropped) here, once; a dropped release replan is asked again when the
        mission runs; the first fresh depth frame after an asynchronous near build is watched.

        ``adopt`` false (the real loop's SLAM stale wait, refusal bundle 1 plan 2.4): the watches run (motion during
        planning, the grid and withdraw limits, the stop replan's deadline, the fresh depth frame), but nothing is
        asked on this tick's pose and an arrived answer is neither taken nor dropped -- the wait's end judges it."""
        hooks, state = self.hooks, self.state
        if self.stop_need is not None and self._stop_need_owned(t):
            self._stop_need_deadline(t)  # PR-b 4+0: from the first need, whatever the state (Codex PR-b round 15 P2-1)
        p = self.pending
        if p is not None and paused:
            # A pause or a cancel: the plan belongs to the mission as it was; drop it, ask again when running.
            self._drop(p, t, "paused", count=False)
            return SimpleNamespace(hold=False)
        if p is None and self.grid_need is not None:  # transport plan PR-b 3
            if paused or self.commands.status != "running":
                self._grid_drop(t)
                return SimpleNamespace(hold=False)
            # the plan wait's motion watch runs while the ask waits for its grid too (Codex PR-b round 11 P2): one
            # start for the whole wait, carried into the job asked from it; a stand clears it
            if self._grid_wait_moving(t, truth_speed):
                self._moving_carry = t if self._moving_carry is None else self._moving_carry
                hooks.require(t - self._moving_carry <= 1.0, "planning_wait_moving")
            else:
                self._moving_carry = None
            if adopt:
                self._grid_try(t, rear)
            else:  # the limit still runs (Codex impl round 1 P2-3); only the ask waits for the wait's end
                hooks.require(t - float(self.grid_since) <= self._grid_limit(self.grid_need.site),
                              f"grid_wait_timeout:{self.grid_need.site}")
            return SimpleNamespace(hold=True)
        if p is None and self.withdraw_guard is not None:
            if not adopt:
                g_ = self.withdraw_guard
                if not paused and self.commands.status == "running":
                    # the guard's watches without its check (Codex impl round 1 P2-3): the wait's limit and the 1 s
                    # motion watch, as _withdraw_guard_tick runs them
                    hooks.require(t - float(g_["since"]) <= self.GRID_WAIT_S, "grid_wait_timeout:withdraw")
                    speed_ = truth_speed.bound_mps if isinstance(truth_speed, SafetySpeed) else abs(float(truth_speed))
                    if speed_ > 0.05:
                        g_["moving_since"] = t if g_.get("moving_since") is None else g_["moving_since"]
                        hooks.require(t - float(g_["moving_since"]) <= 1.0, "planning_wait_moving")
                    else:
                        g_["moving_since"] = None
                return SimpleNamespace(hold=True)
            return self._withdraw_guard_tick(t, rear, paused, truth_speed)
        if p is None:
            if self.fresh_depth_wait is not None:
                since, stamp = self.fresh_depth_wait
                check = self.pocket.get("check")
                last_new = getattr(check, "last_new_s", None) if check is not None else None
                cfg = getattr(check, "config", None)
                lag, max_age = getattr(cfg, "frame_lag_s", 0.0), getattr(cfg, "frame_max_age_s", 0.2)
                if last_new is not None and last_new > stamp and t - (last_new - lag) <= max_age:
                    self.fresh_depth_wait = None  # a new pocket frame the check itself takes as fresh
                else:
                    hooks.require(t - since <= self.ASYNC_FRESH_DEPTH_S, "async_near_no_fresh_depth")
            if not adopt:
                running_ = not paused and self.commands.status == "running"
                if running_ and self.stop_need is not None:
                    if self._grid_wait_moving(t, truth_speed):
                        self._moving_carry = t if self._moving_carry is None else self._moving_carry
                        hooks.require(t - self._moving_carry <= 1.0, "planning_wait_moving")
                    else:
                        self._moving_carry = None  # a stand ends the motion watch (Codex impl round 1 P2-3)
                return SimpleNamespace(hold=running_ and (self.release_replan_needed is not None
                                                          or self.observe_failed_needed is not None
                                                          or self.stop_need is not None
                                                          or self.leg_unsearched(self.ms.phase)))
            if self.release_replan_needed is not None and not paused and self.commands.status == "running":
                need, self.release_replan_needed = self.release_replan_needed, None
                self._ask("release", lambda t_, rear_, need_=need: self._release_request(t_, need_),
                          lambda need_=need: setattr(self, "release_replan_needed", need_), t, rear)
                return SimpleNamespace(hold=True)
            if self.observe_failed_needed is not None and not paused and self.commands.status == "running":
                ctx, self.observe_failed_needed = self.observe_failed_needed, None
                self._observe_failed_request(t, rear, ctx)
                return SimpleNamespace(hold=True)
            if self.stop_need is not None and not paused and self.commands.status == "running":
                return self._stop_need_tick(t, rear, truth_speed)
            if (self.leg_unsearched(self.ms.phase) and not paused and self.commands.status == "running"
                    and (self.slam is None or self.slam.get("pending_release") is None)):
                # the leg is asked here and the truck stands between the tries too: nothing follows the placeholder
                self.live_leg(t, rear, self.ms.phase == "transport")
                return SimpleNamespace(hold=True)
            return SimpleNamespace(hold=False)
        moving_ = (truth_speed.bound_mps if isinstance(truth_speed, SafetySpeed) else abs(float(truth_speed))) > 0.05
        if moving_:  # 4d-1: a safety speed (the runner passes the true speed exactly in the simulation)
            # a re-ask inside the same wait keeps the watch's start (Codex PR-b round 10 P2)
            carry_ = getattr(self, "_moving_carry", None)
            p.moving_since = (carry_ if carry_ is not None else t) if p.moving_since is None else p.moving_since
            hooks.require(t - p.moving_since <= 1.0, "planning_wait_moving")
        else:
            p.moving_since = None
            self._moving_carry = None
        if self.real_transport_core() and p.site == "withdraw" and self.grid_since is not None:
            # PR-b 1: the limit runs from the first need to the adoption, whatever the answer's state -- not come
            # (Codex PR-b round 5 P2-1), kept for the stand confirmation (round 6 P2-2), or taken past it (round 4
            # P2-3: not taken, the wait's own end, as a grid ready only past the limit)
            hooks.require(t - float(self.grid_since) <= self.GRID_WAIT_S, "grid_wait_timeout:withdraw")
        if not adopt:
            return SimpleNamespace(hold=True)  # the answer stays where it is until the wait ends
        out = p.answer if p.answer is not None else self.jobs.poll(p.job)
        if out is None:
            return SimpleNamespace(hold=True)
        if not out[0] and str(out[1]).startswith("DeterministicBroken: "):
            # the worker reached the deterministic cap (worker_env passes the switch): the run ends as it would here,
            # before any site's own handling -- prepare and the drop branches included (Codex ladder impl round 2 P2)
            reason_ = str(out[1]).splitlines()[0][len("DeterministicBroken: "):]
            determinism.mark(reason_)
            raise determinism.DeterministicBroken(reason_)
        why = self._job_invalid(p, t, rear)
        if why is None and moving_ and self.real_transport_core() and p.site in ("withdraw", "stop_replan"):
            why = "moving"  # PR-b 1 (Codex PR-b round 9 P1): the adoption's stand is the guard's -- the speed bound too
        if why == "moving" and (p.answered_s is None or t - p.answered_s <= self.ASYNC_STAND_CONFIRM_S):
            # The stop detector confirms a stand some ticks after the wheels stop (Isaac d8e_p: a plan asked as the
            # truck came to rest came back 0.18 s later, 0.3 s before the confirmation, and was dropped). The
            # answer is kept and judged again each tick; a real motion still ends the run (planning_wait_moving),
            # and a stand never confirmed drops it after ASYNC_STAND_CONFIRM_S.
            if p.answer is None:
                p.answer, p.answered_s = out, float(t)
            return SimpleNamespace(hold=True)
        ok, value = out
        if not ok and getattr(self.jobs, "_dead", None) is not None:
            # No worker any more (its restart failed): not the plan's failure, the session's (Codex D6 P2-4).
            hooks.require(False, f"plan_worker_dead: {self.jobs._dead}")
        self.pending = None
        # transport plan PR-b 3: a correction drop of a grid plan keeps the wait (re-asked on the new grid inside it)
        keep_wait_ = self.real_transport_core() and why == "correction" and p.site in self.GRID_SITES
        # PR-b 1 (Codex PR-b round 7 P2): a withdraw answer dropped as ``moving`` (the stand never confirmed) is asked
        # again inside the same wait -- the first need's limit and the scan floor it waited for go on
        keep_wait_ = keep_wait_ or (self.real_transport_core() and why in ("moving", "drift", "slam_mode")
                                    and p.site in ("withdraw", "stop_replan"))  # round 9 P2-2: drift and slam_mode alike
        if keep_wait_ and why == "correction" and getattr(p, "roomy", False):
            # the try with steering room may have used the limit up: asked again as without it, on a limit of its own,
            # once (Codex 2026-12-17: a correction during a 12 s search ended the mission where a 5 s one went on)
            p.grid.bare, self.grid_since = True, float(t)
        if p.site == "withdraw":
            p.first_need_s = self.grid_since  # the guard's limit is the wait's (Codex PR-b round 7 P1)
        if (self.real_transport_core() and p.site == "withdraw" and why is None and ok and isinstance(value, dict)
                and getattr(value.get("result"), "success", False)):
            value = self._withdraw_recheck(p, value, rear)  # Codex PR-b rounds 5-6: true here, on this grid
            out = (ok, value)
        if (self.real_transport_core() and p.site == "withdraw" and why is None and ok
                and isinstance(value, dict) and not getattr(value.get("result"), "success", True)):
            keep_wait_ = True  # PR-b 1: a blocked withdraw is asked again on a newer grid inside the same wait
        if (self.real_transport_core() and p.site == "stop_replan" and why is None and ok and isinstance(value, dict)
                and p.ctx["need"].get("b")):
            # 3b-1: the worker's B answer is a plan whose approach is the path (the rig answers the path itself) -- taken
            # only on the installed end, clear of the range rectangle and inside the confirmed area
            res_ = value.get("result")
            path_ = getattr(res_, "approach", res_)
            refused_ = (None if path_ is None or not getattr(res_, "success", False)
                        else self.b_answer_refusal(path_))
            if path_ is None or not getattr(res_, "success", False) or refused_ is not None:
                status_ = refused_ or str(getattr(res_, "status", "no_path"))
                blocking_ = (value.get("b") or {}).get("blocking_pallets")
                value = {**value, "result": PlanResult(
                    False, "timeout" if status_.endswith(":timeout") else status_, np.empty((0, 3)),
                    np.empty(0, dtype=np.int8), np.empty(0), 0.0, 0,
                    other_pallets={"blocking": list(blocking_)} if blocking_ else None)}
            else:
                value = {**value, "result": path_}
            out = (ok, value)
        elif (self.real_transport_core() and p.site == "stop_replan" and why is None and ok and isinstance(value, dict)
                and p.ctx["need"]["phase"] == "approach" and getattr(value.get("result"), "success", False)):
            # 2026-12-18 (Codex plan r1 P2-5): an approach answer that moves the end or reverses in the lead is no path
            # -- judged here, before the wait is kept or ended, as the withdraw's recheck is
            refused_ = self.approach_answer_refusal(value["result"])
            if refused_ is not None:
                value = {**value, "result": PlanResult(False, refused_, np.empty((0, 3)), np.empty(0, dtype=np.int8),
                                                       np.empty(0), 0.0, 0)}
                out = (ok, value)
        if (self.real_transport_core() and p.site == "stop_replan" and why is None and ok
                and isinstance(value, dict) and not getattr(value.get("result"), "success", True)):
            keep_wait_ = True  # PR-b 4+0: a stop replan without a path is asked again on a newer grid, same wait
        if not keep_wait_:
            self.commands.end_wait(t)
            self.grid_since = None
            self._moving_carry = None
        record = state["async_plans"][-1]
        record.update(finished_s=float(t), wall_s=hooks.wall() - p.wall, ok=bool(ok), dropped=why,
                      taken=self._plan_context(rear, self._applied_now()))
        if ok and why is None and isinstance(value, dict) and value.get("near_growth"):
            record["near_growth"] = value["near_growth"]  # planned past a far wall's growth (2026-12-17)
        if p.site == "prepare":
            if ok and isinstance(value, dict) and value.get("lead_retry") is not None:
                record["lead_retry"] = value["lead_retry"]
            self._prepare_answer(p, why, ok, value, t)
            return SimpleNamespace(hold=True)
        if why is not None:
            sn_drop_ = (p.ctx or {}).get("need") if p.site == "stop_replan" else None
            if (keep_wait_ and sn_drop_ is not None and sn_drop_.get("kind") == "blocked"
                    and why in ("moving", "drift", "slam_mode")):
                # 8.1 follow-up D3: counted on the need, not in the stop replan's drop limit; the third closes it
                sn_drop_["row"]["drops"] = sn_drop_["row"].get("drops", 0) + 1
                if sn_drop_["row"]["drops"] >= self.BLOCKED_DROPS and self.stop_need is sn_drop_:
                    record["dropped"] = why
                    self._blocked_close(t, "dropped")
                    return SimpleNamespace(hold=True)
            elif keep_wait_ and p.site == "stop_replan" and why in ("moving", "drift", "slam_mode"):
                # PR-b 4+0 (Codex PR-b round 19 P2-2): kept in the same wait and limit, but counted as any such drop
                drops_ = state.setdefault("async_plan_drops", {})
                drops_[p.site] = drops_.get(p.site, 0) + 1
                hooks.require(drops_[p.site] <= self.ASYNC_MAX_DISCARDS, f"async_plan_discarded:{p.site}:{why}")
            if keep_wait_ and getattr(p, "grid", None) is not None:
                self._moving_carry = p.moving_since  # the motion watch goes on with the re-ask (round 10 P2)
                # transport plan PR-b 3 (Codex PR-b round 1 P2-2): asked again on the new correction's grid from this
                # tick -- the plan wait stays visible, no tracker tick runs between the drop and the re-ask
                record["dropped"] = why
                self.grid_need = p.grid
                self._grid_try(t, rear)
                return SimpleNamespace(hold=True)
            self._drop(p, t, why, count=True)
            return SimpleNamespace(hold=True)
        if not ok and p.site == "scene_replan":
            self.scene_replan.abort("async_plan_failed")  # its record closed (Codex impl round 1 P3)
        hooks.require(ok, f"async_plan_failed:{str(value).splitlines()[0] if value else ''}")
        taken_ = {"observe": self._observe_finish, "release": self._release_finish,
                  "live_leg": self._live_leg_finish, "dock": self._dock_finish,
                  "observe_failed": self._observe_failed_finish, "scene_replan": self._scene_finish,
                  "withdraw": self._withdraw_finish, "stop_replan": self._stop_replan_finish}[p.site](p, value, t, rear)
        # PR-b 1 (Codex PR-b round 6 P1-2): check (1) taken, the lower starts in this very tick -- on the grid the check
        # was rechecked on (the installs run at the tick's head), no tick between the adoption and the lift's move
        return SimpleNamespace(hold=taken_ != "lowering")

    def _drop(self, p, t: float, why: str, *, count: bool) -> None:
        if self.pending is p:
            self.pending = None
            self.commands.end_wait(t)
            self.grid_since = None  # the wait closed: a later need starts its own limit (Codex PR-b round 1 P2-5)
            self._moving_carry = None
            self.jobs.discard(p.job)
            self.state["async_plans"][-1].update(finished_s=float(t), dropped=why)
        if (count and why == "correction" and p.site == "live_leg" and (p.ctx or {}).get("turnaround")):
            # Plan D11: a return turnaround's correction drop has its own count (the shared one ended the mission
            # before the fallback could run -- Codex design round 4 P2); the other reasons count as before.
            key = p.phase
            self.return_correction_drops[key] = self.return_correction_drops.get(key, 0) + 1
            self.state.setdefault("return_correction_drops", []).append(
                {"time_s": float(t), "phase": p.phase, "count": self.return_correction_drops[key]})
            count = False
        if count and why == "correction" and self.real_transport_core() and p.site in self.GRID_SITES:
            count = False  # transport plan PR-b 3: bounded by the grid wait's limit, not the drop count
        if p.site == "scene_replan":
            # Scene-mode replan plan 2.1 (Codex round 2 P2-3): the device asks again and bounds its own drops (3 per
            # request, 4 requests); outside the shared per-site count.
            self.scene_mail = ("dropped", why)
            count = False
        if count:
            drops = self.state.setdefault("async_plan_drops", {})
            drops[p.site] = drops.get(p.site, 0) + 1
            self.hooks.require(drops[p.site] <= self.ASYNC_MAX_DISCARDS, f"async_plan_discarded:{p.site}:{why}")
        if p.site == "release":
            self.release_replan_needed = p.ctx["need"]
        elif p.site == "live_leg":
            self.obstacle.setdefault("live_replanned", {})[p.phase] = False
        elif p.site == "observe_failed":
            self.observe_failed_needed = p.ctx  # asked again from where the truck stands when the mission runs
        elif p.site == "stop_replan" and (p.ctx or {}).get("need") is self.stop_need and self.stop_need is not None:
            self.stop_need["asked"] = False  # PR-b 4+0: asked again inside its own limit, not charged again
        # observe: nothing to undo -- the truck stands at the observation pose and captures again

    # --- a live mission's preparation (docs/plans/2026-10-18-persistent-live-console.md D2) ------------------------
    PREPARE_ATTEMPTS = 2  # a preparation whose inputs changed is asked again once

    def prepare_request(self, t: float, rear, inputs: dict, payload: dict, job: str = "observe_ladder", *,
                        targets_revision: int | None = None, kind: str | None = None) -> None:
        """Ask the worker for a submitted mission's first leg (``observe_ladder``) from where the truck stands -- or,
        a loaded submit (plan D5 6c), its whole delivery (``loaded_delivery``). ``inputs`` (the mission's scenario,
        waiting pose, candidates, bounds, prior zone) are fixed here and used as they are at the adoption; nothing of
        the running state changes before it (plan principle P4)."""
        cmds = self.commands
        if cmds.status == "accepted":
            cmds.begin_prepare()
            self.prepare_attempts = 0
        self.prepare_attempts += 1
        self._request("prepare", job, payload, t, rear, self._applied_now(),
                      {"inputs": inputs,
                       "targets_revision": self.targets.revision if targets_revision is None else targets_revision,
                       "loaded": job == "loaded_delivery", "known": job in ("plan_transport", "plan_approach"),
                       "kind": kind if kind is not None else ("B" if job == "plan_approach" else None)})

    def known_pallet_refusal(self) -> str | None:
        """Why a known-pallet start may not be asked (design 2026-11-19-known-pallet-start 1): near tracking or the
        bottom-deck check configured, no SLAM or SLAM not tracking (a hold included), no plan worker, or the obstacle
        layer's known pallets on (an operator's pose is map-fixed; the layer keeps its rectangles in odometry -- the
        real layer runs them off). None: it may."""
        slam, obstacle = self.slam, self.obstacle
        if self.near is not None:
            return "near_tracking"
        if self.bottom_deck_on():
            return "bottom_deck_check"
        if slam is None:
            return "no_slam"
        if slam["tracker"].mode != "tracking":
            # holding too: an operator's map pose taken inside a hold would read as the hold's estimate (Codex 4a P2)
            return "slam_not_tracking"
        if self.jobs is None:
            return "no_worker"
        if obstacle is not None and obstacle["layer"].known_enabled:
            return "known_pallets_on"
        return None

    def known_pallet_request(self, t: float, rear, inputs: dict, pickup, targets_revision: int | None = None) -> str | None:
        """A submit whose pallet pose the operator entered in map coordinates (design 2026-11-19-known-pallet-start 1;
        the S10 case A): the mission plan asked from where the truck stands, as an observation's would be (the worker's
        ``plan_transport`` on the mission's inputs), through the preparation. ``pickup``: (x, y, yaw) in the map --
        recorded as operator_input, never as recognition. Refused (the submit fails, the reason returned) under
        ``known_pallet_refusal``; None when asked. ``targets_revision``: the submit's, fixed with the operator's pose
        (design 2026-11-19-real-assembly 2) -- a registration changed since ends the preparation, asked or re-asked."""
        hooks, options, cmds = self.hooks, self.options, self.commands
        why = self.known_pallet_refusal()
        if why is None and targets_revision is not None and self.targets.revision != targets_revision:
            why = "targets_changed"
        if why is not None:
            if cmds.status in ("accepted", "preparing"):  # a preparation asked again refused too (Codex 4a P2)
                cmds.terminate("failed", t, f"prepare:known:{why}")
            return why
        target = PlanningPose(float(pickup[0]), float(pickup[1]), float(pickup[2]))
        inputs = {**inputs, "known_pickup": [target.x_m, target.y_m, target.yaw_rad]}
        kwargs_ = dict(geometry=self.geometry, target_pickup=target,
                       start_rear=PlanningPose(float(rear[0]), float(rear[1]), float(rear[2])),
                       return_to=inputs["wait_pose"], pickup_bounds=inputs["pickup_bounds"],
                       travel_config=options.travel_config, trace=[], **hooks.grid_kwargs("mission", target),
                       **self._mission_backoff_kwargs(), **self.loaded_mission_kwargs(), **self._exit_prefix_kwargs())
        payload_ = {"args": (hooks.grid_world(inputs["scenario"]), options.planner_config), "kwargs": kwargs_}
        if getattr(options, "known_approach_lead_retry", False):
            # the real truck (mock day 2026-12-17): a plan that reverses inside the D5 lead, which the adoption refuses,
            # is planned once more with a straight just longer than the lead
            lead_ = float(self.geometry.alignment_straight_m) + self.KNOWN_FRAME_LEAD_M
            payload_["lead_retry"] = {"lead_m": lead_, "straight_m": lead_ + self.LEAD_RETRY_MARGIN_M}
        self.prepare_request(t, rear, inputs, payload_, job="plan_transport", targets_revision=targets_revision)
        return None

    LEAD_RETRY_MARGIN_M = 0.01

    B_FORK_MARGIN_M = 0.05  # plan 10b-2: tip-to-hull below stop_error + this refuses the adoption

    def b_replan_open(self) -> bool:
        """3b-1: a B approach's held stop (off its path, a cusp) replanned from the measured pose to the same stand on
        the first request's inputs -- ``real_b_stop_replan``, its request kept, the approach installed."""
        return bool(getattr(self.options, "real_b_stop_replan", False) and self.mission_kind == "B"
                    and self.ms.phase == "approach" and self.b_request is not None
                    # never on C's relook move: off its path, the move ends (design 2026-12-22 c-relook 2.4)
                    and (self.b_request.get("b") or {}).get("relook_m") is None
                    and "approach" in self.trackers and "approach" in self.paths)

    def b_answer_refusal(self, path) -> str | None:
        """3b-1: a B stop replan's path taken only when it ends on the installed approach's end (1 mm, 1 mrad), both
        blades clear of the range rectangle as at the first adoption, and the whole path inside the confirmed area
        alone (no preview: the operator confirmed none for it); else the refusal, answered as no path."""
        from forklift_core.planning import b_approach as ba
        from forklift_core.planning.geometry import Rectangle

        end, new = np.asarray(self.paths["approach"].poses[-1], float), np.asarray(path.poses[-1], float)
        yaw_ = math.atan2(math.sin(new[2] - end[2]), math.cos(new[2] - end[2]))
        if math.hypot(new[0] - end[0], new[1] - end[1]) > 1e-3 or abs(yaw_) > 1e-3:
            return "approach_end_moved"
        b = self.b_request["b"]
        poses = np.asarray(path.poses, float)
        fp = self.geometry.unloaded_footprint
        hull = self.b_hull(b)
        if (ba.fork_clearance(poses[-1], fp, hull) < float(b["bounds"]["stop_error_m"]) + self.B_FORK_MARGIN_M
                or not ba.hull_clear_of_reach(poses, fp, hull, float(b.get("hull_reach_m", 0.0)))):
            return "b_fork_clearance"
        if not ba.path_inside(poses, fp, Rectangle(*(float(v) for v in b["area"])),
                              margin_m=float(b.get("stop_reach_m", 0.0))):
            return "b_outside_area"
        return None

    def b_hull(self, b: dict):
        """What a B keeps off, in the map: its confirmed range rectangle; C's move to read, what its look saw instead
        (``hull_odom``, plan 2026-12-23-c-near-read 3) under the correction the truck itself is put there by."""
        from forklift_core.planning.geometry import Rectangle

        if b.get("hull_odom") is None:
            return Rectangle(*(float(v) for v in b["hull"]))
        cx, cy, length, width, yaw = (float(v) for v in b["hull_odom"])
        x, y, yaw = compose(tuple(self._applied_now() or (0.0, 0.0, 0.0)), (cx, cy, yaw))
        return Rectangle(float(x), float(y), length, width, float(yaw))

    def _b_approach_payload(self, inputs: dict, start: PlanningPose, world=None) -> dict:
        """The ``plan_approach`` job of a B request: the range rectangle (``search_hull``) as the target obstacle on the
        mission grid of now (no docking grid: B never enters the pallet), the pallets beside it under the correction of
        now."""
        hooks = self.hooks
        from forklift_core.planning.b_approach import search_hull
        from forklift_core.planning.geometry import Rectangle

        b = inputs["b"]
        pick = inputs["known_pickup"]
        target = PlanningPose(float(pick[0]), float(pick[1]), float(pick[2]))
        grid_ = dict(hooks.grid_kwargs("mission", target))
        grid_.pop("docking_occupancy", None)
        hull_ = self.b_hull(b)
        if b.get("relook_m") is None:  # (the relook's straight has its own rules for how near it goes)
            gap_ = float(b["c_stop_distance_m"]) - float(b["lens_to_fork_tip_m"])
            hull_ = search_hull(hull_, float(b.get("hull_reach_m", 0.0)),
                                min(float(self.options.planner_config.clearance_m), gap_ / 2))
        grid_["pickup_obstacle"] = hull_
        kwargs_ = dict(geometry=self.geometry, target_pickup=target, start_rear=start,
                       pickup_bounds=inputs["pickup_bounds"], c_stop_distance_m=float(b["c_stop_distance_m"]),
                       lens_to_fork_tip_m=float(b["lens_to_fork_tip_m"]), trace=[], **grid_)
        if b.get("relook_m") is not None:  # C's relook move: a straight from where the truck stands (c-relook 2.4)
            kwargs_["relook_m"] = float(b["relook_m"])
        if b.get("others"):  # the pallets seen beside the target (plan 2026-12-17); none: the request as before
            from forklift_core.planning.other_pallets import OtherPallet

            # under the correction of this request, as its grid: a later one asks again (Codex round 2 P1-1). A B that
            # follows the SLAM goes to a place in the map: they stay where they stood beside it, whatever the wheels
            # drift on the way
            applied_ = tuple((b.get("others_correction") if self.late_approach_hold("B") else None)
                             or self._applied_now() or (0.0, 0.0, 0.0))
            kwargs_.update(others=tuple(OtherPallet(o["name"], *(float(v) for v in compose(applied_, o["odom"])),
                                                    o["depth_m"], o["width_m"], o["error_m"], o["error_deg"])
                                        for o in b["others"]),
                           truck_parts=tuple(tuple(q) for q in b["truck_parts"]))
        world = hooks.grid_world(inputs["scenario"]) if world is None else world
        return {"args": (world, self.options.planner_config), "kwargs": kwargs_}

    def _b_adoption_refusal(self, plan, inputs: dict) -> str | None:
        """10b-2 at adoption: both blades clear of the range rectangle at the stand (``b_fork_clearance``), and the
        whole path inside the confirmed envelope or the confirmed preview (``b_plan_changed``, the plan kept as the
        operator's next preview)."""
        from forklift_core.planning import b_approach as ba
        from forklift_core.planning.geometry import Rectangle

        b = inputs.get("b") or {}
        poses = np.asarray(plan.approach.poses, float)
        fp = self.geometry.unloaded_footprint
        hull = self.b_hull(b)
        need = float(b["bounds"]["stop_error_m"]) + self.B_FORK_MARGIN_M
        if ba.fork_clearance(poses[-1], fp, hull) < need:
            return "b_fork_clearance"
        shape = b.get("stop_shape")  # C's move to read (plan 2026-12-23-c-near-read 2): the stop's own shape
        if not (ba.hull_clear_of_reach(poses, fp, hull, float(b.get("hull_reach_m", 0.0))) if shape is None
                else ba.stop_shape_clear(poses, fp, hull, *shape)):
            return "b_fork_clearance"  # a pose the transmit sweep would stop at (Codex 10b-2 impl round 4 P2)
        if shape is not None:
            inside = ba.stop_shape_inside(poses, fp, Rectangle(*(float(v) for v in b["area"])), *shape)
            return None if inside else "b_plan_changed"
        h = ba.b_path_hash(poses)
        # the outline grown by the transmit sweep's stopping reach (Codex 10b-2 impl round 3 P2): a plan the sweep would
        # refuse near an edge becomes a preview before the ARM, never a b_sweep_bound mid-run
        reach = float(b.get("stop_reach_m", 0.0))
        if ba.path_inside(poses, fp, Rectangle(*(float(v) for v in b["area"])), margin_m=reach):
            return None
        if h == b.get("preview_ok") and b.get("preview_area") is not None \
                and ba.path_inside(poses, fp, Rectangle(*(float(v) for v in b["preview_area"])), margin_m=reach):
            return None  # the confirmed preview itself, inside the area drawn with it
        wide = ba.widened_area(Rectangle(*(float(v) for v in b["area"])), poses, fp,
                               grow_m=float(b.get("stop_reach_m", 0.0)))
        self.b_preview = {"hash": h, "poses": [[float(v) for v in q] for q in poses[:: max(1, len(poses) // 50)]],
                          "pallet_id": (self.commands.mission.pallet_id if self.commands.mission else None),
                          # the area the gate allows once confirmed, drawn with the preview (round 1 P1-2)
                          "area": [wide.x_m, wide.y_m, wide.length_m, wide.width_m, wide.yaw_rad],
                          "b_key": b.get("key")}
        return "b_plan_changed"

    def b_approach_request(self, t: float, rear, inputs: dict, pickup, targets_revision: int | None, b: dict) -> str | None:
        """10b-2: a B submit's approach-only plan (the worker's ``plan_approach``), asked as a known start's is
        (``known_pallet_refusal``, the frozen revision). ``b``: ``c_stop_distance_m``, ``lens_to_fork_tip_m`` and
        ``hull`` (the range rectangle, (x, y, length, width, yaw)) -- the target obstacle in place of the registered
        pose's rectangle; no docking grid (B never enters the pallet)."""
        cmds = self.commands
        why = self.known_pallet_refusal()
        if why is None and targets_revision is not None and self.targets.revision != targets_revision:
            why = "targets_changed"
        if why is not None:
            if cmds.status in ("accepted", "preparing"):
                cmds.terminate("failed", t, f"prepare:known:{why}")
            return why
        target = PlanningPose(float(pickup[0]), float(pickup[1]), float(pickup[2]))
        inputs = {**inputs, "known_pickup": [target.x_m, target.y_m, target.yaw_rad], "kind": "B", "b": dict(b)}
        self.prepare_request(t, rear, inputs, self._b_approach_payload(
            inputs, PlanningPose(float(rear[0]), float(rear[1]), float(rear[2]))), job="plan_approach",
            targets_revision=targets_revision)
        return None

    C_ALIGNMENT_STRAIGHT_M = 0.50  # 10b-3b (design 11판 5.3): C's final straight (0.30 m floor, 3b-2's hold rule)

    def c_mission_request(self, t: float, rear, inputs: dict, pickup, targets_revision: int | None,
                          c: dict) -> str | None:
        """10b-3b: a C submit's whole mission plan (the worker's ``plan_transport``), asked as A's known start is
        (``known_pallet_refusal``, the frozen revision) on the C geometry -- the registered spec's deck depth and
        width, C's final straight and approach gap -- with its outline (``approach_rect``) as the approach's target
        obstacle and the stage grids of ``hooks.c_grid_kwargs(c)`` (the raw raster for the approach, the region cleared for
        the insert, the lifted target's returns only from the extract on). ``c``: ``region``, ``pose_rect``,
        ``approach_rect``, ``deck_depth_m``, ``deck_width_m``, ``approach_gap_m``, ``alignment_straight_m``, ``stop_error_m``,
        ``register_serial``, ``warnings``."""
        hooks, options, cmds = self.hooks, self.options, self.commands
        why = self.known_pallet_refusal()
        if why is None and targets_revision is not None and self.targets.revision != targets_revision:
            why = "targets_changed"
        if why is not None:
            if cmds.status in ("accepted", "preparing"):
                cmds.terminate("failed", t, f"prepare:known:{why}")
            return why
        from forklift_core.planning.geometry import Rectangle

        target = PlanningPose(float(pickup[0]), float(pickup[1]), float(pickup[2]))
        inputs = {**inputs, "known_pickup": [target.x_m, target.y_m, target.yaw_rad], "kind": "C", "c": dict(c)}
        c = inputs["c"]
        c["straight_in"] = self._c_straight_in(rear, c)
        if c["straight_in"].get("target") is not None:
            target = PlanningPose(*c["straight_in"]["target"])  # the way only: ``known_pickup`` stays the pallet's place
        geometry_ = self.c_geometry(c)
        grid_ = dict(hooks.c_grid_kwargs(c))
        grid_["pickup_obstacle"] = Rectangle(*(float(v) for v in c["approach_rect"]))
        kwargs_ = dict(geometry=geometry_, target_pickup=target,
                       start_rear=PlanningPose(float(rear[0]), float(rear[1]), float(rear[2])),
                       return_to=inputs["wait_pose"], pickup_bounds=inputs["pickup_bounds"],
                       travel_config=options.travel_config, trace=[], **grid_,
                       # docs/plans/2026-12-24-c-start-without-carry.md: a stop at the lift drives no later leg, and
                       # a carry's are planned again from where the truck stands (``live_leg``)
                       search_later_legs=not (options.grid_planning and self.real_transport_core()),
                       **self._mission_backoff_kwargs(), **self.loaded_mission_kwargs(), **self._exit_prefix_kwargs())
        self.prepare_request(t, rear, inputs, {"args": (hooks.grid_world(inputs["scenario"]), options.planner_config),
                                               "kwargs": kwargs_}, job="plan_transport",
                             targets_revision=targets_revision, kind="C")
        return None

    _c_straight_failed = None  # the mission whose straight way in could not be planned
    C_STRAIGHT_IN_LEAST_M = 0.02  # less than this before the approach's end is no straight to drive

    def _c_straight_in(self, rear, c: dict) -> dict:
        """docs/plans/2026-12-23-c-near-read.md 5: the truck standing in line with the pallet goes straight in from there --
        the way is its own axis -- instead of backing up for C's ``C_ALIGNMENT_STRAIGHT_M``. ``c["line_up"]`` (the
        loop's: the pallet as registered, the blades' room, the checks the insert will be asked) says whether. Carried on,
        the load's outline and its place at the drop are reckoned as if it lay square and centred on the forks
        (``_pallet_at``): a run that does not end at the lift goes straight in only where it will lie on that seat
        (``on_the_seat``; docs/plans/2026-12-23-c-load-pose.md). {"why": None | the reason for the plan as ever, "target":
        [x, y, yaw] on the axis, "straight_m", "load_rel" the pallet from the axle at the insert's end, what was judged}."""
        before = c.get("straight_in") or {}
        if self._c_straight_failed is not None and self._c_straight_failed == self.commands.mission_id:
            # failed once in this mission: a request made anew for a newer map knows nothing of it
            return before if before.get("why") == "not_planned" else {"why": "not_planned"}
        if before.get("why") == "not_planned" or c.get("line_up") is None:
            return before or {"why": "off"}
        said = dict(c["line_up"](rear, float(c["approach_gap_m"])))
        if said["why"] is not None:
            return said
        straight = said.pop("tips_to_face_m") - float(c["approach_gap_m"])
        if straight < self.C_STRAIGHT_IN_LEAST_M:
            return {**said, "why": "too_near"}
        if straight >= float(c["alignment_straight_m"]):
            return {**said, "why": "far"}
        x, y, yaw = (float(v) for v in rear)
        geometry_ = self.c_geometry(c)  # the seat is the C mission's own: its deck and its depth
        ahead = straight + float(c["approach_gap_m"]) + geometry_.axle_to_fork_tip_m + float(c["deck_depth_m"]) / 2.0
        seat = float(geometry_.inserted_offset_m)
        said["load_rel"] = list(compose(invert(compose((x, y, yaw), (ahead - seat, 0.0, 0.0))), said.pop("pallet")))
        if not getattr(self.options, "s10_stop_at_lift", False) and not on_the_seat(said["load_rel"], seat):
            return {**said, "why": "load_off_seat"}
        return {**said, "straight_m": straight, "target": [x + ahead * math.cos(yaw), y + ahead * math.sin(yaw), yaw]}

    C_GAP_STEP_M = 0.03  # a C approach end short of the region is moved back by this ...
    C_GAP_PUSHES = 3  # ... at most this many times (plan "Grids": moved back and re-planned)
    C_STRAIGHT_FLOOR_M = 0.30  # design 11판 5.3: C's straight shortened toward this when the hold would pass

    def _c_adoption_refusal(self, plan, inputs: dict) -> str | None:
        """10b-3b at adoption. Refusals are physical only: both blades at the planned approach end clear of the
        registered outline under its pose error by at least the stop error (``c_fork_clearance``), and the loop's
        judgement (``c["judge"]``: ``depth_unknown`` without even a nominal depth, ``past_forward_limit`` against a
        measured usable depth). Warnings go to ``c["adoption"]``: the judge's (``depth_estimated``, ``d7_budget`` at
        the final gap, ``support_short_predicted``), ``case_reverse_unapproved`` (a reverse in the approach) and
        ``hold_budget`` (the approach and insert longer than the hold's travel limit)."""
        from forklift_core.planning import b_approach as ba
        from forklift_core.planning.geometry import Rectangle

        c = inputs.get("c") or {}
        poses = np.asarray(plan.approach.poses, float)
        outline = Rectangle(*(float(v) for v in c["pose_rect"]))
        need = float(c.get("stop_error_m") or 0.0)
        if ba.fork_clearance(poses[-1], self.geometry.unloaded_footprint, outline) < need:
            return "c_fork_clearance"
        why, warnings, record = (None, [], {}) if c.get("judge") is None else c["judge"](plan, c)
        warnings = list(warnings)
        if np.any(np.asarray(getattr(plan.approach, "directions", ()), float) < 0):
            warnings.append("case_reverse_unapproved")
        travel = c_hold_travel_m(plan)
        if c.get("hold_limit_m") is not None and travel > float(c["hold_limit_m"]):
            warnings.append("hold_budget")
        c["adoption"] = {"warnings": list(dict.fromkeys(warnings)), "hold_travel_m": travel, **dict(record)}
        return why

    def _c_replan(self, p, value, t: float) -> bool:
        """10b-3b (plan 3b-1 item 1, Codex 3b-1 impl P2-1/P2-3): a C plan asked again, once per rule, instead of
        ending the preparation -- an approach straight that collides moved back by C_GAP_STEP_M (at most
        C_GAP_PUSHES times); an approach that fails with the nominal ``e_along`` in its gap asked with the measured
        terms alone; a plan whose approach and insert pass the hold's travel limit asked once with C's straight at
        C_STRAIGHT_FLOOR_M, and that shorter straight failing asks C's own straight once more on the grids of now.
        The approach rules stay in force after that restore (a push, the measured terms); any other failure of the
        restored plan ends the preparation. True when asked again."""
        if p.ctx.get("kind") != "C" or not isinstance(value, dict):
            return False
        res = value.get("result")
        inputs = p.ctx["inputs"]
        c = {k: v for k, v in inputs["c"].items() if k != "adoption"}
        retries = list(c.get("retries", []))
        if res is not None and not res.success and (c.get("straight_in") or {}).get("target") is not None:
            c["straight_in"] = {**{k: v for k, v in c["straight_in"].items() if k not in ("target", "straight_m")},
                                "why": "not_planned", "status": str(res.status)}
            self._c_straight_failed = self.commands.mission_id
            retries.append({"rule": "straight_in_failed", "status": str(res.status)})
        elif res is not None and not res.success and c.get("straight_floored") and not c.get("straight_restored"):
            # Codex 3b-1 impl r2 P2-1 / r3 P2: the shorter straight could not be planned -- C's own straight is asked
            # again on the grids of now (never the earlier answer: the grid may have changed since); planned, its
            # hold over the budget is the ``hold_budget`` warning
            c["alignment_straight_m"], c["straight_restored"] = float(c["straight_original_m"]), True
            retries.append({"rule": "straight_floor_failed", "status": str(res.status)})
        elif res is not None and not res.success:
            status = str(res.status)
            pushes = int(c.get("gap_pushes", 0))
            # the measured terms' gap keeps the pushes already made (r2 P3: never undoes a collision's push)
            measured = None if c.get("approach_gap_measured_m") is None else (
                float(c["approach_gap_measured_m"]) + pushes * self.C_GAP_STEP_M)
            if status.startswith("approach") and ("straight" in status or "collision" in status) \
                    and pushes < self.C_GAP_PUSHES:
                c["approach_gap_m"] = float(c["approach_gap_m"]) + self.C_GAP_STEP_M
                c["gap_pushes"] = pushes + 1
                retries.append({"rule": "gap_pushed_back", "status": status, "gap_m": c["approach_gap_m"]})
            elif status.startswith("approach") and not c.get("gap_measured_used") and measured is not None \
                    and measured < float(c["approach_gap_m"]) - 1e-9:
                c["approach_gap_m"], c["gap_measured_used"] = measured, True
                retries.append({"rule": "gap_measured_terms", "status": status, "gap_m": c["approach_gap_m"]})
            else:
                return False
        elif res is not None and c.get("hold_limit_m") is not None and not c.get("straight_floored") \
                and c_hold_travel_m(res) > float(c["hold_limit_m"]) \
                and float(c["alignment_straight_m"]) > self.C_STRAIGHT_FLOOR_M + 1e-9:
            c["straight_original_m"] = float(c["alignment_straight_m"])
            c["alignment_straight_m"], c["straight_floored"] = self.C_STRAIGHT_FLOOR_M, True
            retries.append({"rule": "straight_floored", "hold_travel_m": c_hold_travel_m(res)})
        else:
            return False
        c["retries"] = retries
        self.c_mission_request(t, p.rear, inputs, inputs["known_pickup"], p.ctx.get("targets_revision"), c)
        return True

    def _prepare_answer(self, p, why: str | None, ok: bool, value, t: float) -> None:
        """A preparation's answer: dropped and asked again once when what it rests on changed (not counted as a
        plan drop), failed when it planned nothing, else adopted."""
        cmds = self.commands
        loaded = bool(p.ctx.get("loaded"))
        if why == "cargo":
            cmds.terminate("failed", t, "prepare:loaded:cargo_changed")
            return
        if why == "targets" and p.ctx.get("known"):
            cmds.terminate("failed", t, "prepare:known:targets_changed")  # a new pose is a new submit (design 4b 2)
            return
        if why is not None:
            if why != "mission" and self.prepare_attempts >= self.PREPARE_ATTEMPTS:
                cmds.terminate("failed", t, f"prepare:{why}")
            return  # the runner asks again on the next tick (preparing, nothing pending)
        if not ok:
            cmds.terminate("failed", t, f"prepare:error:{str(value).splitlines()[0] if value else ''}")
        elif p.ctx.get("kind") == "C" and self._c_replan(p, value, t):
            return  # 10b-3b: asked again on the C rules (moved back, measured terms, shorter straight)
        elif p.ctx.get("known") and not value["result"].success:
            names = (value.get("b") or value.get("c") or {}).get("blocking_pallets") \
                or getattr(value["result"], "blocking_pallets", None) or ()
            # a planned failure is no plan; the pallets in the way named for the operator (plan 2026-12-17)
            cmds.terminate("failed", t, "prepare:known:" + (f"blocked_by_pallet:{','.join(names)}:" if names else "")
                           + value["result"].status)
        elif p.ctx.get("kind") == "B" and getattr(value["result"], "approach", None) is None:
            cmds.terminate("failed", t, "prepare:known:no_approach")
        elif p.ctx.get("kind") == "B" and (why_b := self._b_adoption_refusal(value["result"], p.ctx["inputs"])):
            cmds.terminate("cancelled", t, why_b)  # 10b-2: no ARM -- the operator sees why (and a preview)
        elif p.ctx.get("kind") == "C" and (why_c := self._c_adoption_refusal(value["result"], p.ctx["inputs"])):
            cmds.terminate("cancelled", t, why_c)  # 10b-3b: a physical refusal, cargo free, no ARM
        elif loaded and not value["result"].success:
            for rec_ in value.get("return_backoffs", ()):  # R6: the refused attempts too
                note_return_backoff(self.state, "mission_plan", rec_, False)
            cmds.terminate("failed", t, f"prepare:loaded:{value['result'].status}")  # its stage and status (item 3)
        elif value["result"] is None:
            cmds.terminate("failed", t, "prepare:timeout" if value["timed_out"] else
                           "prepare:all_candidates_failed:" + ";".join(c["status"] for c in value["candidates"]),
                           advice=value.get("advice"))  # plan D13 item 6: the worker's, on this job's inputs
        else:
            try:  # what can fail is made before anything changes (Codex stage 2 impl P2-6): the docking reference
                ready = self.hooks.live_mission_ready(t, p.ctx["inputs"])
            except Exception as exc:  # noqa: BLE001 -- the preparation fails, the session goes on (P4)
                cmds.terminate("failed", t, f"prepare:reference:{exc}")
                return
            if p.ctx.get("known"):
                self.start_known_pallet_mission(t, value["result"], p.ctx["inputs"], ready,
                                                trace=value.get("trace") or [], planning_start=p.wall,
                                                b=value.get("b") if p.ctx.get("kind") == "B" else None,
                                                c=p.ctx["inputs"].get("c") if p.ctx.get("kind") == "C" else None)
            elif loaded:
                self.start_loaded_mission(t, value["result"], p.ctx["inputs"], ready)
                recs_ = list(value.get("return_backoffs", ()))
                for i_, rec_ in enumerate(recs_):  # R6, after the adoption's baseline reset
                    note_return_backoff(self.state, "mission_plan", rec_, i_ == len(recs_) - 1
                                        and getattr(value["result"].return_home, "start_backoff", None) is not None)
            else:
                self.start_mission(t, value["result"], p.ctx["inputs"], value, ready)

    # --- the scene-mode replan device (docs/plans/2026-10-23-scene-replan.md) ---------------------------------------
    SCENE_PHASES = ("transport", "return_home")

    def scene_replan_allowed(self) -> bool:
        """A request may be raised: a scene layout, a travel leg, none of the rules that keep their own recoveries
        (plan 2.1: a docking accepted or re-approaching, near, the bottom-deck legs, a backoff or escape)."""
        ms, slam, obstacle = self.ms, self.slam, self.obstacle
        if not getattr(self.options, "pickup_prior", False) or ms.phase not in self.SCENE_PHASES:
            return False
        if ms.phase == "transport" and slam is not None and (
                slam["docking"].get("accepted_any") or slam["docking"].get("reapproach")):
            # The delivery docking's own (Isaac sr_d163dd3 random_m s2 m3: its mark stays set after the delivery and
            # kept the return's stall from the device).
            return False
        if obstacle is not None and obstacle.get("backoff", {}).get("phase") == ms.phase:
            return False
        if self.near_active() or self.bottom_deck_leg_active():
            return False
        return True

    def scene_far_observe(self) -> bool:
        """Plan 2.3 (B): the first far observation in a scene layout -- before recognition, and none of the near
        capture, its realignment, the bottom-deck legs or a backoff."""
        ms, obstacle = self.ms, self.obstacle
        if not getattr(self.options, "pickup_prior", False) or ms.phase != "observe":
            return False
        if obstacle is not None and (obstacle.get("pickup_estimate") is not None
                                     or obstacle.get("backoff", {}).get("phase") == "observe"):
            return False
        if self.pocket.get("planning_pickup") is not None:
            return False
        if self.observe_backoff is not None:
            return False  # plan 2026-10-26-observe-start-backoff B4: a start backoff in progress
        return not (self.near_active() or self.realign_active() or self.bottom_deck_leg_active())

    def scene_observe_candidate(self, t: float, rear):
        """Plan 2.3 (B, 6판): once the waypoint's own replans are spent, from the stop -- the hold released first
        (the candidates are map poses, Codex impl round 1 P2-3) -- the next observation candidate, one per call (the
        tick stays short live as the waypoint's own replan does, P2-2); installed with its own replan budget when it
        plans, the mission ended by the caller when none is left. Returns (installed, tried, rear)."""
        ms, state, slam, hooks, options = self.ms, self.state, self.slam, self.hooks, self.options
        paths, trackers, geometry = self.paths, self.trackers, self.geometry
        grid_world, grid_kwargs, plan_observation_leg = hooks.grid_world, hooks.grid_kwargs, hooks.plan_observation_leg
        scenario, planner_config = options.scenario, options.planner_config  # the names the plan audit evaluates
        rear_ = np.asarray(rear, dtype=float)
        if slam is not None and slam["tracker"].mode == "holding":
            out_ = self.release_and_carry(t)
            if out_.get("released"):
                rear_ = np.asarray(out_["rear"], dtype=float)
                hooks.set_rear(rear_)
                if slam.get("control"):
                    slam["control"][-1][1:4] = rear_.tolist()
        if ms.next_candidate_index >= len(options.observation_waypoints or ()):
            return SimpleNamespace(installed=False, tried=False, rear=rear_)
        start = PlanningPose(float(rear_[0]), float(rear_[1]), float(rear_[2]))
        if ms.next_candidate_index < len(options.observation_waypoints):
            index_ = ms.next_candidate_index
            ms.next_candidate_index += 1
            coordinates = options.observation_waypoints[index_]
            plan_ = plan_observation_leg(
                grid_world(scenario), PlanningPose(*(float(v) for v in coordinates)),
                planner_config, geometry=geometry, start_rear=start, pickup_bounds=self.observe_bounds(),
                extended=False, **grid_kwargs("observe"))
            state["observation_candidates"].append(
                {"candidate_index": index_, "pose": list(coordinates), "start_rear": [float(v) for v in rear_],
                 "success": plan_.success, "status": plan_.status, "after": "scene_observe_stall",
                 "analytic_expansion_interval": plan_.analytic_expansion_interval,
                 "search_attempts": [list(entry) for entry in plan_.search_attempts]})
            state.setdefault("scene_replans", []).append(
                {"time_s": float(t), "trigger": "observe_stall", "phase": "observe", "candidate_index": index_,
                 "rear": [float(v) for v in rear_], "status": plan_.status,
                 "outcome": "installed" if plan_.success else "failed"})
            if plan_.success:
                state["observation_waypoint_selected"] = list(coordinates)
                state["observe_replan_leg"] = {"serial": state["observe_replan_leg"]["serial"] + 1,
                                               "start": len(state["observe_replans"])}
                paths["observe"] = plan_
                state.setdefault("paths", {})["observe"] = hooks.path_record(plan_)
                hooks.write_paths()
                trackers["observe"] = RearAxlePathTracker(plan_.poses, plan_.directions, plan_.curvatures_inv_m,
                                                          trackers["observe"].config)
                ms.phase_started = t
                return SimpleNamespace(installed=True, tried=True, rear=rear_)
        return SimpleNamespace(installed=False, tried=True, rear=rear_)

    def scene_correction_note(self, t: float, net_m: float, reply_max_m: float, net_yaw_rad: float = 0.0) -> None:
        """Plan 2.4: the largest correction contribution since the current gear leg began (its tracker and leg)."""
        ms, trackers = self.ms, self.trackers
        key_ = (id(trackers[ms.phase]), trackers[ms.phase].leg_index) if ms.phase in trackers else None
        c_ = self.scene_correction
        if "key" not in c_ or c_["key"] != key_:  # no tracker yet (key None) starts a record too
            c_.clear()
            c_.update(key=key_, since_s=float(t), net_max_m=0.0, net_at_s=None, reply_max_m=0.0, net_yaw_rad=0.0)
        if net_m > c_["net_max_m"]:
            c_.update(net_max_m=float(net_m), net_at_s=float(t), net_yaw_rad=float(net_yaw_rad))
        c_["reply_max_m"] = max(c_["reply_max_m"], float(reply_max_m))

    def _scene_control_jump(self) -> dict | None:
        """Plan 2.4 (simulation): the largest one-tick change of control minus truth since the current gear leg began."""
        slam = self.slam
        since_ = self.scene_correction.get("since_s")
        if slam is None or since_ is None or not slam.get("control") or self._real_vehicle():
            return None  # (4d-2a: the real truck's control rows carry no truth -- not a zero jump)
        best_, at_, prev_ = 0.0, None, None
        for row in slam["control"]:
            if row[0] < since_ or len(row) < 7:
                continue
            d_ = (row[1] - row[4], row[2] - row[5])
            if prev_ is not None:
                step_ = math.hypot(d_[0] - prev_[0], d_[1] - prev_[1])
                if step_ > best_:
                    best_, at_ = step_, float(row[0])
            prev_ = d_
        return {"step_max_m": best_, "at_s": at_}

    def scene_replan_raise(self, t: float, trigger: str, rear, *, deviation=None, extra_obstacles_fn=None,
                           clearance_m=None, detail=None) -> str | None:
        """Raise the device's request (plan 2.1): None when taken or noted, the end reason when the budget is spent.
        The tick that raises it stands (``scene_raised``)."""
        ms, trackers, hooks = self.ms, self.trackers, self.hooks
        self.scene_replan.records = self.state.setdefault("scene_replans", [])
        tracker_ = trackers.get(ms.phase)
        truth_ = getattr(hooks, "truth_rear", None)
        correction_ = {k: v for k, v in self.scene_correction.items() if k != "key"} or None
        jump_ = self._scene_control_jump()
        why_ = self.scene_replan.request(
            t, trigger, phase=ms.phase, tracker_serial=None if tracker_ is None else id(tracker_) % 10**6,
            leg=None if tracker_ is None else tracker_.leg_index, rear=rear,
            truth_rear=None if truth_ is None else truth_(),
            deviation=deviation, correction_jump={"slam": correction_, "control_minus_truth": jump_},
            extra_obstacles_fn=extra_obstacles_fn, clearance_m=clearance_m, detail=detail)
        if why_ is None:
            self.scene_raised = True
        return why_

    def scene_replan_request(self, t: float, trigger: str, *, rear=None, extra_obstacles_fn=None, clearance_m=None,
                             detail=None) -> str | None:
        """The device's entry for a trigger outside the follower (plan 2.1, the permit-stop trigger of the
        permission-clearance session): the same as a follower's raise; ``rear`` defaults to the runner's."""
        rear_ = rear if rear is not None else self.hooks.rear()
        return self.scene_replan_raise(t, trigger, rear_, extra_obstacles_fn=extra_obstacles_fn,
                                       clearance_m=clearance_m, detail=detail)

    def _scene_finish(self, p, value, t: float, rear) -> None:
        result = value["result"]
        self.scene_mail = ("ok", result) if result.success else ("ok_fail", result.status)

    def _scene_preview(self, tracker, t: float, rear, dt: float, uncut=None) -> dict:
        """Plan 2.1 steps 6 and 9: a tracker copy's first command from the stop pose -- its status branched first; a
        failure-free braking (a cusp switch) previewed one tick further -- and the permission's candidate check on
        the leg it starts, at that command's curvature and at the wheels' measured one."""
        obstacle, hooks = self.obstacle, self.hooks
        pose_ = np.asarray(rear, dtype=float)
        pv = tracker.update(pose_, 0.0, dt)
        for _ in range(2):
            if pv.status == "failed":
                return {"status": "failed", "ok": False, "why": f"failed:{pv.failure}"}
            if getattr(pv, "off_path", False):
                return {"status": "off_path", "ok": False, "why": "off_path"}
            if pv.status == "arrived":
                return {"status": "arrived", "ok": True, "why": "arrived"}
            if getattr(pv, "cusp_pending", False):
                return {"status": "cusp_pending", "ok": True, "why": "cusp_pending"}
            if pv.status != "braking":
                break
            pv = tracker.update(pose_, 0.0, dt)  # the switch to the next gear leg: the leg actually started
        else:
            return {"status": "failed", "ok": False, "why": "braking_twice"}
        leg_, direction_ = tracker.leg_ahead()
        kappa_ = float(pv.curvature_inv_m)
        wheelbase_ = float(self.options.drive_geometry.wheelbase_m)
        out = {"status": "tracking", "kappa": kappa_, "steer": kappa_, "direction": int(direction_),
               "wheelbase_m": wheelbase_}
        if obstacle is None:
            out.update(ok=True, why="no_layer")
            return out
        strict_ = self._scene_permit_strict(tracker, leg_, uncut)
        # Leg-failures plan A1: the strict check covers the zone's part of the leg only, from where it begins
        zone_start_ = self._scene_zone_start_m(tracker, uncut) if strict_ else None
        dumps_ = getattr(self.options, "occupied_dumps", False)
        # plan 2026-11-17 B: the retry needs this check's own cells; off (and no dumps): the call as before
        req_ = getattr(self.scene_replan, "request_", None)
        cells_ = dumps_ or (getattr(self.options, "cusp_replan_retry", "off") == "on" and req_ is not None
                            and req_.get("trigger") == "cusp_pose")  # its own trigger's checks only (Codex review P3)
        permit_ = obstacle["layer"].candidate_permit(
            t, leg_, current_pose=tuple(float(v) for v in pose_), direction=int(direction_), loaded=hooks.loaded(),
            curvature_inv_m=kappa_, measured_curvature_inv_m=float(hooks.held_kappa()),
            cap_mps=float(tracker.config.cruise_speed_mps), strict=strict_,
            strict_from_m=max(0.0, float(zone_start_)) if zone_start_ is not None else 0.0,
            **({"with_cells": True} if cells_ else {}))  # the diagnostic's or the retry's cells; off: as before
        out.update(ok=bool(permit_["ok"]), why=permit_["why"], permit=permit_)
        if dumps_:
            self._candidate_dump("candidate", t, pose_, permit_, leg=np.asarray(leg_, dtype=float),
                                 direction=int(direction_), loaded=bool(hooks.loaded()))
        return out

    def _occupied_state(self) -> dict:
        """``--occupied-dumps``' run state: the hold episodes, the budget, the refusal pacer, the missions whose
        transport entry was dumped; the manifest is the run record's ``state["occupied_dumps"]``."""
        from forklift_core.mission.occupied_dumps import DumpBudget, HoldDumps, RefusalPacer

        occ_ = self.__dict__.get("_occupied")
        if occ_ is None:
            occ_ = self._occupied = {"holds": HoldDumps(), "budget": DumpBudget(), "pacer": RefusalPacer(),
                                     "entries": set(), "seq": 0}
            self.state.setdefault("occupied_dumps", {"files": [], "drops": []})
        return occ_

    def _occupied_new_mission(self, t: float, plan=None) -> None:
        """``--occupied-dumps`` at a mission's start: no hold episode carried over, the mission's budget, and the
        grid as the mission starts (Codex review P2-4; repro registration: the snapshot before the mission runs). The
        estimated pose is the plan's first pose (the estimate it was planned from -- no new estimate is read, which
        could move the tracker's state; Codex review P2); NaN without a plan."""
        occ_ = self._occupied_state()
        occ_["holds"].new_mission()
        occ_["budget"].new_mission()
        if self.obstacle is not None:
            poses_ = None if plan is None else getattr(plan, "poses", None)
            rear_ = (np.asarray(poses_, dtype=float)[0] if poses_ is not None and len(poses_)
                     else np.full(3, np.nan))
            self._occupied_dump("mission_start", t, rear_, self.hooks.truth_rear(), rear_source="plan_start")

    def _occupied_dump(self, kind: str, t: float, rear, truth_rear, *, blocked_cells=(), path_blocked_cells=(),
                       **fields) -> None:
        """A diagnostic dump of ``--occupied-dumps``: the permission's snapshot (grid, free stamps, origin, resolution),
        the pose, the correction and the blocked cells (grid indices i, j -> x, y cell centres), plus ``fields``; named
        ``<kind>_dump_<run sequence>.npz`` and listed in ``state["occupied_dumps"]`` (a refused budget is listed under
        drops)."""
        obstacle, ms = self.obstacle, self.ms
        occ_ = self._occupied_state()
        manifest_ = self.state["occupied_dumps"]
        snap_ = None if obstacle is None else obstacle["layer"].snapshot
        entry_ = {"kind": kind, "t": float(t), "phase": ms.phase, "mission_id": self.commands.mission_id,
                  "why": None if fields.get("why") is None else str(fields.get("why"))}
        if snap_ is None:
            manifest_["drops"].append({**entry_, "reason": "no_snapshot"})
            return
        if not occ_["budget"].take():
            manifest_["drops"].append({**entry_, "reason": "budget"})
            return
        occ_["seq"] += 1
        name = f"{kind}_dump_{occ_['seq']}.npz"
        file_ = {**entry_, "name": name}
        manifest_["files"].append(file_)
        started_ = self.hooks.wall()  # the write's wall time through the recorded clock port (a replay compares it)
        try:
            self._occupied_write(name, snap_, t, rear, truth_rear, kind, blocked_cells, path_blocked_cells, fields)
        except Exception as exc:  # noqa: BLE001 -- a failed diagnostic write never ends the run; it is listed
            file_["error"] = f"{type(exc).__name__}: {exc}"
        file_["write_s"] = self.hooks.wall() - started_

    def _occupied_write(self, name, snap_, t, rear, truth_rear, kind, blocked_cells, path_blocked_cells, fields):
        obstacle, ms = self.obstacle, self.ms
        self.hooks.save_npz(
            name, state=snap_.state, free_stamp=snap_.free_stamp, origin=[snap_.origin_x_m, snap_.origin_y_m],
            res=snap_.resolution_m, stamp=snap_.stamp_s, t=t, phase=ms.phase, kind=kind,
            mission_id=str(self.commands.mission_id), rear=np.asarray(rear, dtype=float),
            truth_rear=self._npz_value(truth_rear), correction=np.asarray(obstacle["applied"], dtype=float),
            **self._npz_flag("truth_rear", truth_rear),
            version=obstacle["version"], blocked_cells=np.asarray(blocked_cells, dtype=np.int64).reshape(-1, 2),
            path_blocked_cells=np.asarray(path_blocked_cells, dtype=np.int64).reshape(-1, 2), **fields)

    def _candidate_dump(self, kind: str, t: float, pose, permit, **fields) -> None:
        """``--occupied-dumps``: a scene-replan candidate refused for a blocked reason (``kind`` "candidate") or an
        escape evaluation that chose nothing or whose permit refused (``kind`` "escape"), the first of a mission's phase
        at once and then at most once a second. The cells are the permit's own walks (``candidate_permit(...,
        with_cells=True)`` -- its fresh permission, so the driving permission is never touched; Codex review P2-1,
        P2-2): walk, ahead (unknown passes) and the strict zone's."""
        from forklift_core.mission.occupied_dumps import blocked_candidate

        if self.obstacle is None or (kind == "candidate" and not blocked_candidate(permit)):
            return
        if not self._occupied_state()["pacer"].due((kind, self.commands.mission_id, self.ms.phase), t):
            return
        cells_ = (permit or {}).get("cells") or {}
        self._occupied_dump(
            kind, t, tuple(float(v) for v in pose), self.hooks.truth_rear(), why=str((permit or {}).get("why")),
            permit_json=json.dumps({k: v for k, v in (permit or {}).items() if k != "cells"}, default=str),
            blocked_cells=cells_.get("walk", ()), path_blocked_cells=cells_.get("ahead", ()),
            zone_blocked_cells=np.asarray(cells_.get("zone", ()), dtype=np.int64).reshape(-1, 2), **fields)

    @staticmethod
    def _poses_length(poses) -> float:
        poses = np.asarray(poses, dtype=float)
        return float(np.sum(np.hypot(np.diff(poses[:, 0]), np.diff(poses[:, 1])))) if len(poses) > 1 else 0.0

    def _scene_zone_start_m(self, tracker, uncut=None) -> float | None:
        """Leg-failures plan A1 (docs/plans/2026-10-25-leg-failures.md): how far along the candidate tracker the zone
        the permission does not act on begins -- the transport's docking straight, the last delivery straight of the
        tracker permission_acting reads. ``uncut``: the candidate's plan before install's arm_docking, which cuts the
        tracker back to where the final straight keeps keep_m; the length it cuts (measured, not the nominal keep --
        the cut falls on a sample, Codex impl round 5 P2-1) widens the zone. None: the tracker is the installed one,
        already cut. A return has no such zone (None)."""
        if self.ms.phase != "transport":
            return None
        cut_ = 0.0
        docking_ = (self.slam or {}).get("docking") or {}
        if uncut is not None and docking_.get("status") in ("pending", "armed"):
            prefix_ = self.hooks.final_straight_prefix(uncut, docking_.get("keep_m", self.geometry.delivery_straight_m))
            if prefix_ is not None:
                cut_ = self._poses_length(uncut.poses) - self._poses_length(prefix_.poses)
        return float(tracker.remaining_to_goal_m()) - (cut_ + float(self.geometry.delivery_straight_m))

    def _scene_permit_strict(self, tracker, leg, uncut=None) -> bool:
        """Plan 2.1 step 6 (7판, Codex Isaac round 2 P2): whether the first gear leg reaches where the permission stops
        acting, so its cells there must be verified before it is installed -- the leg's length reaching the zone start
        (``_scene_zone_start_m``). A return always has the permission."""
        zone_ = self._scene_zone_start_m(tracker, uncut)
        return zone_ is not None and self._poses_length(leg) >= zone_ - 1e-6

    def _scene_ports(self, t: float, rear, signed_speed: float, dt: float) -> SimpleNamespace:
        """The device's world this tick (plan 2.1)."""
        import copy

        from forklift_core.control import escape as esc
        from forklift_core.planning.grid_collision import FootprintCollisionChecker
        from forklift_core.planning.pallet_mission import AssetSpec, PlacedProp

        ms, slam, obstacle, hooks, options = self.ms, self.slam, self.obstacle, self.hooks, self.options
        paths, trackers, state, geometry = self.paths, self.trackers, self.state, self.geometry
        core = self
        box = SimpleNamespace(rear=np.asarray(rear, dtype=float))

        def stopped():
            return bool(slam["stop_now"]) if slam is not None else abs(float(signed_speed)) < 0.01

        def busy():
            pending_ = core.pending is not None and core.pending.site != "scene_replan"
            return pending_ or (slam is not None and slam.get("pending_release") is not None)

        def release_hold():
            if slam is None or slam["tracker"].mode != "holding":
                return
            out_ = core.release_and_carry(t)
            if out_.get("released"):
                box.rear = np.asarray(out_["rear"], dtype=float)
                hooks.set_rear(box.rear)
                if slam.get("control"):
                    slam["control"][-1][1:4] = box.rear.tolist()

        def scenario_now(extra):
            scenario = options.scenario
            if ms.phase == "transport":
                sc_ = slam.get("transport_scenario", scenario) if slam is not None else scenario
            else:
                sc_ = scenario if slam is None else slam.get("return_scenario", slam.get("transport_scenario", scenario))
            if extra:
                sc_ = replace(sc_, props=tuple(sc_.props) + tuple(
                    PlacedProp(AssetSpec("scene_replan:extra", float(r.length_m), float(r.width_m), 1.0), r)
                    for r in extra))
            return sc_

        def submit(extra, clearance_m):
            # a transport replan is driven loaded: the loaded curvature rule's configs (the run's own when off)
            cfg_, travel_ = (core.loaded_planner_configs() if ms.phase == "transport"
                             else (options.planner_config, options.travel_config))
            if clearance_m is not None:
                cfg_ = replace(cfg_, clearance_m=float(clearance_m))
                travel_ = replace(travel_, clearance_m=float(clearance_m)) if travel_ is not None else None
            world_, grid_world = scenario_now(extra), hooks.grid_world
            start_ = PlanningPose(float(box.rear[0]), float(box.rear[1]), float(box.rear[2]))
            kwargs_ = dict(geometry=geometry, travel_config=travel_)
            if core.jobs is not None:
                if ms.phase == "transport":
                    kind_, args_, extra_kw_ = "transport", (grid_world(world_), start_, cfg_), core._exit_prefix_kwargs()
                else:
                    kind_, args_, extra_kw_ = "return", (grid_world(world_), start_, options.return_to_pose, cfg_), {}
                worker_kw_ = {**kwargs_, **extra_kw_}  # the worker's planner is unbound: the exit prefix goes along
                payload_ = {"kind": kind_, "args": args_, "kwargs": {**worker_kw_, "deadline": determinism.deadline(20.0)},
                            "retry_on": (), "tight_args": args_, "tight_kwargs": worker_kw_}
                core._request("scene_replan", "leg", payload_, t, box.rear, core._applied_now(), ctx={})
                return
            # the batch hooks bind the exit prefix themselves; called by name so the plan audit sees them
            if ms.phase == "transport":
                result_ = hooks.plan_transport_leg(grid_world(world_), start_, cfg_, **kwargs_)
            else:
                result_ = hooks.plan_return_leg(grid_world(world_), start_, options.return_to_pose, cfg_, **kwargs_)
            core.scene_mail = ("ok", result_) if result_.success else ("ok_fail", result_.status)

        def poll():
            mail_, core.scene_mail = core.scene_mail, None
            return mail_

        def candidate(result):
            core._note_release_standing(box.rear, stopped())  # the device plans standing (after its release)
            tracker_ = RearAxlePathTracker(result.poses, result.directions, result.curvatures_inv_m,
                                           trackers[ms.phase].config)
            return core._scene_preview(tracker_, t, box.rear, dt, uncut=result)

        def install(result):
            paths[ms.phase] = result
            state["paths"][ms.phase] = hooks.path_record(result)
            hooks.write_paths()
            config_ = (core.scene_escape or {}).get("config", trackers[ms.phase].config)
            core.scene_escape = None  # consumed: a later install keeps its own leg's settings (Codex impl round 1 P2-4)
            trackers[ms.phase] = RearAxlePathTracker(result.poses, result.directions, result.curvatures_inv_m, config_)
            state.setdefault("paths_replaced", []).append(
                {"leg": ms.phase, "time_s": float(t), "by": "scene_replan", "path": state["paths"].get(ms.phase)})
            if ms.phase == "transport" and slam is not None:
                core.arm_docking()
            ms.phase_started = t
            core._refresh_for_new_leg(t, box.rear)

        def escape_evaluate(extra, clearance_m, kappa_now_, permission_=None):
            """The escape's candidates, choice and install permit at the steering kappa_now_ (escape_plan's at the held
            steering; the escape presteer probe's at a set one, on a permission copy so the driving permission's
            start-band anchor and counts stay as they are -- docs/plans/2026-10-27-escape-presteer.md D2-2)."""
            _, _, _, (rects_, footprint_, bounds_) = core.escape_leg(ms.phase)
            checker_ = FootprintCollisionChecker(list(rects_) + list(extra), footprint_, bounds_)
            layer_ = obstacle["layer"]
            loaded_ = bool(hooks.loaded())
            pose_ = tuple(float(v) for v in box.rear)
            pconf_ = (permission_ or layer_.permission).config
            speed_ = options.backoff_speed_mps
            stop_len_ = pconf_.stopping.distance_m(speed_) + pconf_.step_m
            psi_ = float(layer_.error_table.at(layer_.grid_config.occupied_max_age_s)[1])
            clear_ = float(clearance_m) if clearance_m is not None else float(
                (options.travel_config or options.planner_config).clearance_m)
            cell_ = float(layer_.snapshot.resolution_m) if layer_.snapshot is not None else 0.05
            if (getattr(options, "start_band_release", "off") == "on"
                    or getattr(options, "escape_start_release", "off") == "on"):
                # start-band release (docs/plans/2026-10-24-start-band-release.md): the trigger's rectangles the stop
                # already comes within the sweep pad of pass the sweep while it stays as far from them; the end's
                # clearance still counts every rectangle. --escape-start-release turns on this part alone, the
                # permission keeping its own start rule (docs/plans/2026-10-25-escape-start-release.md E2)
                near_, far_ = esc.start_band_rectangles(list(extra), footprint_, pose_)
                sweep_checker_ = FootprintCollisionChecker(list(rects_) + far_, footprint_, bounds_)
            else:
                near_, sweep_checker_ = [], checker_
            candidates_ = esc.evaluate(
                pose_,
                sweep_free=lambda poses_, d_: esc.rectangles_sweep_free(sweep_checker_, poses_, near_, footprint_),
                path_blocked=lambda poses_, d_, x_, r_: layer_.check_candidate(
                    poses_, current_pose=pose_, direction=d_, loaded=loaded_, extra_margin_m=x_, extra_ramp_m=r_,
                    permission=permission_).blocked,
                arc_blocked=lambda k_, d_: layer_.check_arc_candidate(
                    current_pose=pose_, curvature_inv_m=k_, direction=d_, loaded=loaded_, cap_mps=speed_,
                    permission=permission_).blocked,
                end_clearance=lambda region_: (lambda v_: (min(v_) >= 0.0, min(v_)))(
                    [esc.clearance_m(checker_.free, p_) for p_ in region_]),
                kappa_now=kappa_now_, stop_length_m=stop_len_, planner_clearance_m=clear_, psi_rad=psi_, cell_m=cell_)
            leg_dir_ = trackers[ms.phase].leg_ahead()[1]
            choice_ = esc.choose(candidates_, int(leg_dir_))
            poses_, permit_ = None, None
            if choice_ is not None:
                poses_ = esc.straight(pose_, choice_.direction, choice_.length_m)
                permit_ = layer_.candidate_permit(t, poses_, current_pose=pose_, direction=int(choice_.direction),
                                                  loaded=loaded_, curvature_inv_m=0.0,
                                                  measured_curvature_inv_m=kappa_now_, cap_mps=speed_,
                                                  permission=permission_,
                                                  **({"with_cells": True}
                                                     if getattr(options, "occupied_dumps", False) else {}))
            return SimpleNamespace(candidates=candidates_, choice=choice_, permit=permit_, poses=poses_, near=near_,
                                   pose=pose_, checker=checker_, rects=rects_, footprint=footprint_, bounds=bounds_,
                                   stop_len=stop_len_, leg_dir=leg_dir_)

        def escape_plan(extra, clearance_m, presteered=False):
            if obstacle is None:
                return None
            core._note_release_standing(box.rear, stopped())  # re-latched after the release's correction, if any
            kappa_now_ = float(hooks.held_kappa())
            ev_ = escape_evaluate(extra, clearance_m, kappa_now_)
            candidates_, choice_, near_, pose_ = ev_.candidates, ev_.choice, ev_.near, ev_.pose
            state.setdefault("scene_escape_candidates", []).append(
                {"time_s": float(t), "candidates": [c_.record() for c_ in candidates_],
                 "chosen": None if choice_ is None else choice_.record()})
            if presteered:
                # after the escape presteer (D2-4): evaluated at the steering measured now
                state["scene_escape_candidates"][-1].update(presteered=True, kappa_measured=kappa_now_)
            if near_:
                # the start-band release's rectangles (the device's author: a pass by the moving-away rule is told
                # apart in the record); the key is absent with the release off or nothing released
                state["scene_escape_candidates"][-1]["released"] = [
                    {"x_m": float(r_.x_m), "y_m": float(r_.y_m), "length_m": float(r_.length_m),
                     "width_m": float(r_.width_m), "yaw_rad": float(r_.yaw_rad)} for r_ in near_]
                if getattr(options, "escape_start_release", "off") == "on":
                    core._escape_release_count("escapes_released")
            if getattr(options, "occupied_dumps", False) and (choice_ is None or not (ev_.permit or {}).get("ok")):
                # diagnostic (Codex review P2-5): an escape that chose nothing or whose permit refused
                core._candidate_dump("escape", t, pose_, ev_.permit,
                                     candidates_json=json.dumps(state["scene_escape_candidates"][-1], default=str))
            if choice_ is None:
                return None
            poses_, permit_ = ev_.poses, ev_.permit
            state["scene_escape_candidates"][-1]["permit"] = permit_
            if not permit_["ok"]:
                return None  # the prefix itself must start (Codex counterexample: an end clear, a start held at 0)
            guard_ = None
            if near_ and getattr(options, "escape_start_release", "off") == "on":
                # docs/plans/2026-10-25-escape-start-release.md E4 (Codex plan review P2-1, P2-2): the released
                # rectangles and the end criterion go with the escape, watched on the pose it is driven from
                from forklift_core.control.start_release import footprint_rect_distance

                footprint_ = ev_.footprint
                guard_ = {"rects": list(near_), "d0": [float(footprint_rect_distance(pose_, footprint_, r_))
                                                       for r_ in near_],
                          "footprint": footprint_, "checker": ev_.checker, "threshold_m": float(choice_.threshold_m),
                          # the stop ahead of each watched pose (the escape's own speed), and what a correction
                          # change re-expresses: the trigger's rectangles come from the grid (Codex re-review P2-2)
                          "direction": int(choice_.direction), "stop_m": float(ev_.stop_len),
                          "scene": list(ev_.rects), "extra": list(extra), "bounds": ev_.bounds,
                          "applied": tuple(float(v) for v in (obstacle.get("applied") or (0.0, 0.0, 0.0)))}
            chosen_ = (poses_, int(choice_.direction), int(ev_.leg_dir), guard_)
            if presteered:
                # D3: an escape the presteer set the steering for keeps its command between the measured steering and 0
                chosen_ += ((min(kappa_now_, 0.0), max(kappa_now_, 0.0)),)
            return chosen_

        def escape_probe(extra, clearance_m, kappa):
            """D2-2: the escape as if the steering held kappa -- its install permit at that steering too -- on a copy of
            the driving permission; nothing installed, recorded or counted. None without the obstacle layer."""
            if obstacle is None:
                return None
            # the anchor as escape_plan left it just before (the device probes only after it) -- the probe latches
            # nothing itself (Codex impl round 5 P3)
            ev_ = escape_evaluate(extra, clearance_m, float(kappa), copy.deepcopy(obstacle["layer"].permission))
            c_ = ev_.choice
            return {"ok": bool(c_ is not None and ev_.permit is not None and ev_.permit["ok"]),
                    "qualifying": sum(1 for x_ in ev_.candidates if x_.qualifies),
                    "chosen": None if c_ is None else f"{c_.direction:+d}x{c_.length_m:g}",
                    "end_clearance_m": None if c_ is None else c_.end_clearance_m,
                    "permit": None if ev_.permit is None else ev_.permit["why"]}

        def grid_current():
            # the grid projected with the SLAM correction applied now (escape presteer plan D2-4, Codex impl round 6)
            applied_ = core._applied_now()
            return obstacle is None or applied_ is None or tuple(
                float(v) for v in (obstacle.get("applied") or (0.0, 0.0, 0.0))) == tuple(applied_)

        def correction_version():
            # the grid's re-projection count and the SLAM correction applied now: a correction the grid has not been
            # re-projected to yet changes it as well (Codex impl round 5 P2-2, the synchronous path with the obstacle
            # scans silent)
            return None if obstacle is None else (obstacle.get("version"), core._applied_now())

        def escape_install(chosen):
            poses_, direction_, leg_dir_, guard_, *rest_ = chosen
            kappa_range_ = rest_[0] if rest_ else None
            leg_tracker_ = trackers[ms.phase]
            config0_ = leg_tracker_.config
            n_ = len(poses_)
            trackers[ms.phase] = RearAxlePathTracker(
                poses_, np.full(n_, direction_, dtype=np.int8), np.zeros(n_),
                replace(config0_, cruise_speed_mps=options.backoff_speed_mps,
                        position_tolerance_m=esc.END_POSITION_TOL_M, yaw_tolerance_rad=esc.END_YAW_TOL_RAD,
                        overshoot_tolerance_m=esc.END_POSITION_TOL_M))
            # The existing escape's ownership, so the permission acts on it every tick (Codex round 3 P2-2).
            obstacle["backoff"] = {"phase": ms.phase, "config": config0_, "time_s": float(t), "leg_dir": leg_dir_,
                                   "escape": True, "scene": True}
            # the leg it left: the P6 trigger's obstacles are found again on that leg, not on the escape (Codex plan
            # review P2-3)
            core.scene_escape = {"status": "running", "config": config0_, "zero_since": None,
                                 "tracker": trackers[ms.phase], "leg_tracker": leg_tracker_}
            if guard_ is not None:
                core.scene_escape["guard"] = guard_
                core._escape_release_count("installed")
            if kappa_range_ is not None:
                # escape presteer plan D3: the command kept within the evaluated steering, its cuts and end recorded
                core.scene_escape["clip"] = {"range": [float(v) for v in kappa_range_], "clipped": 0,
                                             "raw_min": None, "raw_max": None, "goal": [float(v) for v in poses_[-1]]}
            ms.phase_started = t
            core._refresh_for_new_leg(t, box.rear)

        def escape_state():
            return (core.scene_escape or {}).get("status", "done")

        def escape_clear():
            if obstacle is not None and obstacle.get("backoff", {}).get("scene"):
                obstacle.pop("backoff", None)  # the ownership goes; install restores the tracker settings
            if core.scene_escape is not None:
                core.scene_escape["status"] = "cleared"

        def wheel_targets(kappa_):
            return self.kinematics.steering_targets(kappa_)

        def steering_error(target_kappa):
            # each front wheel against its own Ackermann angle (Codex impl round 1 P3: the mean held curvature
            # hides +0.08 / -0.08 rad); through the kinematics (4a': shapes checked, an unreachable target is
            # never satisfied)
            actual_ = np.asarray([float(v) for v in hooks.steering_actual()])
            targets_ = wheel_targets(target_kappa)
            return math.inf if targets_ is None else self.kinematics.steering_error(np.asarray(targets_), actual_)

        def steer_gap(a_, b_):
            ta_, tb_ = wheel_targets(a_), wheel_targets(b_)
            if ta_ is None or tb_ is None:
                return math.inf
            return self.kinematics.steering_error(np.asarray(ta_), np.asarray(tb_))

        def preview():
            return core._scene_preview(copy.deepcopy(trackers[ms.phase]), t, box.rear, dt)

        def resumable():
            # P6 (Codex round 3 P2): a standing-safe request handed back without an install leaves the follower's own
            # tracker -- from the pose after the hold release it must still follow (no failure, not off its path).
            if ms.phase not in trackers:
                return False
            pv_ = copy.deepcopy(trackers[ms.phase]).update(np.asarray(box.rear, dtype=float), 0.0, dt)
            return pv_.status != "failed" and not getattr(pv_, "off_path", False)

        def abandon():
            # P6 (the device author's PR #116 review P2): a request that ends with its plan still out -- the request's
            # time limit in wait_plan -- leaves no job and no answer behind for the mission's next request.
            if core.pending is not None and core.pending.site == "scene_replan":
                core._drop(core.pending, t, "scene_replan_ended", count=False)
            core.scene_mail = None

        def snapshot_id():  # a new processed snapshot: a standing re-check has something new to see (round 5 P3)
            layer_ = (obstacle or {}).get("layer")
            snap_ = getattr(layer_, "snapshot", None)
            return None if snap_ is None else (id(snap_), snap_.stamp_s)

        def blocked_rectangles_(candidate_):
            """Plan 2026-11-17 B: the candidate check's own cells (its walk, the ahead check, the zone) that the same
            snapshot marks OCCUPIED -- an unknown cell is never an obstacle here -- grown into rectangles."""
            from forklift_core.mission.permit_stop import candidate_blocked_rectangles

            snap_ = getattr((obstacle or {}).get("layer"), "snapshot", None)
            return candidate_blocked_rectangles(snap_, (candidate_.get("permit") or {}).get("cells") or {})

        return SimpleNamespace(stopped=stopped, busy=busy, release_hold=release_hold, submit=submit, poll=poll,
                               snapshot_id=snapshot_id, blocked_rectangles=blocked_rectangles_,
                               candidate=candidate, install=install, escape_plan=escape_plan,
                               escape_probe=escape_probe, correction_version=correction_version,
                               grid_current=grid_current,
                               escape_install=escape_install, escape_state=escape_state, escape_clear=escape_clear,
                               steering_error=steering_error, steer_gap=steer_gap, preview=preview, box=box,
                               resumable=resumable, abandon=abandon)

    # --- the P6 escape's own start-pad release (docs/plans/2026-10-25-escape-start-release.md E3, E4) ---
    def _escape_release_count(self, key: str) -> None:
        rec_ = self.obstacle.setdefault("escape_start_release", {"escapes_released": 0})
        rec_[key] = rec_.get(key, 0) + 1

    @staticmethod
    def _escape_guard_breached(guard, rear, kappa: float = 0.0) -> bool:
        """Whether the outline at rear, or anywhere ahead of it for the escape's stop length in its direction --
        on the straight and on the arc of the held steering ``kappa`` (a stop keeps the steering; Codex re-review 3
        P2-2), swept continuously -- comes nearer a released rectangle than half its start gap."""
        from forklift_core.control import start_release as sr

        x0, y0, yaw0 = (float(v) for v in rear)
        d = 1.0 if guard["direction"] >= 0 else -1.0
        poses = [(x0, y0, yaw0)]
        for k in {0.0, float(kappa)}:
            # the walk's dense spacing, and its bound on how much nearer the continuous sweep can come between the
            # samples taken off every distance (Codex re-review 4 P2: 5 mm samples missed an overlap at -0.62 m^-1)
            n = max(1, int(math.ceil(max(guard["stop_m"] / sr.DENSE_STEP_M,
                                         abs(k) * guard["stop_m"] / sr.DENSE_YAW_RAD))))
            for i in range(1, n + 1):
                s_ = d * guard["stop_m"] * i / n
                if abs(k) < 1e-9:
                    poses.append((x0 + s_ * math.cos(yaw0), y0 + s_ * math.sin(yaw0), yaw0))
                else:
                    yaw_ = yaw0 + k * s_
                    poses.append((x0 + (math.sin(yaw_) - math.sin(yaw0)) / k,
                                  y0 - (math.cos(yaw_) - math.cos(yaw0)) / k, yaw_))
        err = sr.dense_error_m(sr.shape_radius(guard["footprint"]))
        # 1e-9: the rounding sweep_keeps_away allows (Codex re-review 5 P3: d0 at min_d0 stopped by 1.7e-17 m)
        return any(sr.footprint_rect_distance(p, guard["footprint"], r) - err < d0 / 2.0 - 1e-9
                   for p in poses for r, d0 in zip(guard["rects"], guard["d0"]))

    def _escape_guard_sync(self) -> None:
        """The guard's rectangles, found on the grid under the correction it was planned with, re-expressed under
        the correction applied now (the grid and the control pose moved together)."""
        guard = (self.scene_escape or {}).get("guard")
        if guard is None:
            return
        now = tuple(float(v) for v in (self.obstacle.get("applied") or (0.0, 0.0, 0.0)))
        if now != guard["applied"]:
            self._escape_guard_reexpress(compose(now, invert(guard["applied"])))
            guard["applied"] = now

    def _escape_guard_reexpress(self, delta) -> None:
        """Move the guard's grid rectangles by ``delta`` (the scene's props stay) and rebuild its end checker."""
        from forklift_core.planning import Rectangle
        from forklift_core.planning.geometry import FootprintCollisionChecker

        guard = (self.scene_escape or {}).get("guard")
        if guard is None:
            return

        def moved(r):
            x, y, yaw = compose(tuple(float(v) for v in delta), (float(r.x_m), float(r.y_m), float(r.yaw_rad)))
            return Rectangle(x, y, float(r.length_m), float(r.width_m), yaw)

        guard["rects"] = [moved(r) for r in guard["rects"]]
        guard["extra"] = [moved(r) for r in guard["extra"]]
        guard["checker"] = FootprintCollisionChecker(list(guard["scene"]) + guard["extra"], guard["footprint"],
                                                     guard["bounds"])
        self._escape_release_count("reexpressed")

    @staticmethod
    def _escape_guard_end_ok(guard, rear) -> bool:
        """The escape's end criterion at the pose it ended at: the clearance to every rectangle, the released ones
        included, at least the chosen candidate's end threshold."""
        from forklift_core.control import escape as esc

        return esc.clearance_m(guard["checker"].free, tuple(float(v) for v in rear)) >= guard["threshold_m"]

    def scene_replan_tick(self, t: float, rear, signed_speed: float, dt: float) -> SimpleNamespace:
        """The device's tick ahead of the follower (plan 2.1): owned or not, what the wheels and steering get, the
        control pose after a release; a request that ends raises its reason."""
        ms, trackers, slam = self.ms, self.trackers, self.slam
        self.scene_raised = False
        if not self.scene_replan.active():
            return SimpleNamespace(owned=False, rear=rear)
        ports = self._scene_ports(t, rear, signed_speed, dt)
        out_ = self.scene_replan.step(t, ports)
        if (out_.end is not None or not self.scene_replan.active()) and self.scene_escape is not None:
            self._escape_clip_end(t, ports.box.rear, "request_ended")  # a request limit while it runs (round 5 P3)
        self.hooks.require(out_.end is None, out_.end or "")
        result = SimpleNamespace(owned=out_.owned, output=out_.output, rear=ports.box.rear, requested_speed=0.0,
                                 curvature=0.0)
        if out_.output == "presteer":
            result.curvature = float(out_.steer)  # the target is the first command's curvature
        elif out_.output == "escape" and self.scene_escape is not None:
            tracker_ = trackers[ms.phase]
            tracking = tracker_.update(ports.box.rear, signed_speed, dt)
            ms.last_tracking = tracking
            standing_ = ports.stopped()
            guard_ = self.scene_escape.get("guard")
            if guard_ is not None:
                self._escape_guard_sync()  # every correction path (the reprojection, the watch, the scan) changes
                # obstacle["applied"]; the guard follows it here, before it judges (Codex re-review 3 P2-3)
            if guard_ is not None and self._escape_guard_breached(guard_, ports.box.rear,
                                                                  float(self.hooks.held_kappa())):
                # nearer a released rectangle than half its start gap, now or within the stop ahead: the wheels to
                # zero on this tick, steering held (Codex re-review P2-1)
                self.scene_escape["status"] = "stopped"
                self._escape_guard_stop_t = float(t)
                self._escape_release_count("stopped_approach")
            elif tracking.status == "arrived" or (
                    standing_ and (tracking.status == "failed" or tracker_.remaining_to_goal_m() <= 1e-6)):
                if guard_ is not None and not self._escape_guard_end_ok(guard_, ports.box.rear):
                    # the end region was checked for the planned end; the escape may end elsewhere (Codex plan
                    # review P2-2): its own end pose must keep the same criterion -- a stop as the approach's
                    # (Codex re-review 3 P2-1)
                    self.scene_escape["status"] = "stopped"
                    self._escape_guard_stop_t = float(t)
                    self._escape_release_count("stopped_end")
                else:
                    self.scene_escape["status"] = "done"
                    if guard_ is not None:
                        self._escape_release_count("done")
            else:
                allowed_ = self.last_permission[0] if self.last_permission is not None else None
                if allowed_ is not None and allowed_ <= 0.0 and standing_:
                    self.scene_escape["zero_since"] = self.scene_escape.get("zero_since") or float(t)
                    if t - self.scene_escape["zero_since"] >= 1.0:
                        self.scene_escape["status"] = "stopped"
                else:
                    self.scene_escape["zero_since"] = None
                result.requested_speed, result.curvature = tracking.speed_mps, tracking.curvature_inv_m
                clip_ = self.scene_escape.get("clip")
                if clip_ is not None:
                    # escape presteer plan D3: between the measured steering the escape was evaluated at and 0
                    raw_ = float(result.curvature)
                    lo_, hi_ = clip_["range"]
                    clip_["raw_min"] = raw_ if clip_["raw_min"] is None else min(clip_["raw_min"], raw_)
                    clip_["raw_max"] = raw_ if clip_["raw_max"] is None else max(clip_["raw_max"], raw_)
                    if raw_ < lo_ or raw_ > hi_:
                        result.curvature = min(max(raw_, lo_), hi_)
                        clip_["clipped"] += 1
            if self.scene_escape["status"] in ("done", "stopped"):
                self._escape_clip_end(t, ports.box.rear, self.scene_escape["status"])
        return result

    def _escape_clip_end(self, t: float, rear, status: str) -> None:
        """A presteered escape's end (escape presteer plan D3): its cuts and the end pose against its goal, recorded
        once in the mission's escape_presteer_drives."""
        clip_ = (self.scene_escape or {}).get("clip")
        if clip_ is None or "end" in clip_:
            return
        gx_, gy_, gyaw_ = clip_["goal"]
        x_, y_, yaw_ = (float(v) for v in rear)
        c_, s_ = math.cos(gyaw_), math.sin(gyaw_)
        clip_["end"] = {"status": status, "along_m": (x_ - gx_) * c_ + (y_ - gy_) * s_,
                        "across_m": -(x_ - gx_) * s_ + (y_ - gy_) * c_,
                        "yaw_rad": math.atan2(math.sin(yaw_ - gyaw_), math.cos(yaw_ - gyaw_))}
        self.state.setdefault("escape_presteer_drives", []).append(
            {"time_s": float(t), **{k_: v_ for k_, v_ in clip_.items() if k_ != "goal"}})

    def end_reset(self, t: float, release_allowed=None) -> dict:
        """A live mission's end (D1 steps 3 and 8): the pocket check closed as the insertion's end closes it, then
        the mission-owned state back to the baseline. Returns the mission's records (for its own record).
        ``release_allowed`` (the real loop's, docs/design/2026-11-19-real-loop.md 2.2): None -- the hold released now
        when ``slam["stop_now"]`` (as before); True/False -- the loop's own decision at this moment (False defers);
        "relocalize" -- not released and the relocalization lock opened (a hold no new reply can release)."""
        pocket, obstacle, state, slam = self.pocket, self.obstacle, self.state, self.slam
        self.capture_recovery_context()  # plan D14: before the mission-owned state goes
        self._open_field_recovery(t)  # 4d-2b-2 (real truck): before the mission-owned state goes too
        # 4d-2b-1: an ended mission's confirmation request, answer and reach timer go with it; the serial goes on
        self._operator.update(request=None, answer=None, motion_since=None, motion_key=None)
        self._operator.pop("lift_stand", None)  # refusal bundle 4 item 3: the raise's stand goes with the mission
        self._operator.pop("lift_memo", None)
        if slam is not None:
            # The mission's release reservation goes with it (Codex D6 P2-3: its 10 s limit failed every tick after);
            # a hold left with the forks free is released for the end (D1 step 4), now or once standing.
            slam["pending_release"] = slam["release_wait_from"] = None
            if release_allowed == "relocalize":
                self.require_relocalization(t, "hold_unrecoverable")
            elif slam["tracker"].mode == "holding" and self.cargo.release_allowed():  # free or carrying (plan D5a)
                if slam["stop_now"] if release_allowed is None else bool(release_allowed):
                    self.end_release(t, deferred=False)
                else:
                    mission = self.commands.mission
                    pallet_held, destination_held = self._held_estimates()
                    self.end_release_due = {"pallet_id": None if mission is None else mission.pallet_id,
                                            "destination_id": None if mission is None else mission.destination_id,
                                            "pallet_held": pallet_held, "destination_held": destination_held}
        # The list takes the mission's last estimates (a docking match, a release's re-expression) now, and the
        # ended mission moves it no more: the scenarios it read from are dropped below (Codex stage 2 round 2 P2).
        self.refresh_targets()
        self.commands.adopted_id = None
        if pocket.get("check") is not None:
            if obstacle is not None:
                obstacle["layer"].exempt = None
                obstacle["layer"].depth_support = None
            state.setdefault("pocket_check", {}).update(pocket["check"].summary(), frames_read=pocket["frames_read"])
            pocket["check"] = None
        began = time.perf_counter()
        records = self.baseline.restore(self) if self.baseline is not None else {}
        self.restore_wall_s = time.perf_counter() - began  # plan U29: holds the records' handover (top-level copies)
        # 10b-3b: a C mission's geometry ends with it -- the next known request plans on the assembly's
        self._mission_geometry(None)
        self.scene_replan.reset()  # a mission's budget (never a tracker's or a pause's)
        self.scene_mail, self.scene_raised, self.scene_escape, self.scene_correction = None, False, None, {}
        self.permit_stop_since = None  # P6: a new mission starts its own watch
        self.permit_stop_raised_key, self.permit_stop_spent = None, False
        return records

    def hold_slam(self, t: float, *, held_frame_pallet: bool) -> None:
        """Hold the SLAM correction, keeping which estimates the hold began with: those were made under earlier
        corrections and stay map estimates at an end release; what the hold finds itself -- the docking match's
        destination, a capture's pallet -- is in its frame. ``held_frame_pallet``: the pallet estimate in hand was
        made with this very correction (the approach's hold begins at the accepted capture)."""
        slam, obstacle, pocket = self.slam, self.obstacle, self.pocket
        slam["tracker"].hold(odom_from_base=self.hooks.slam_odom_base())
        self.in_hold = True  # the core's own record (no port read in a tick): release_slam clears it
        # the mission the hold began in (the real readiness's hold ownership, 4b "a hold must be this mission's"; 6a-2b
        # impl round 1 P2) -- the mission, not its control generation, which a pause or a wait also moves
        self.hold_mission_id = self.commands.mission_id
        self.hold_basis = {
            "pallet": (_HELD, _HELD) if held_frame_pallet else (
                pocket.get("planning_pickup"), None if obstacle is None else obstacle.get("pickup_estimate")),
            "destination": self._destination_estimate()}

    def _destination_estimate(self):
        """The destination the core steers to now (a docking match's, a release's re-expression, or the prior)."""
        slam = self.slam
        scenario_ = slam.get("return_scenario", slam.get("transport_scenario", getattr(self.options, "scenario", None)))
        return getattr(scenario_, "destination", None)

    def _held_estimates(self) -> tuple[bool, bool]:
        """Whether the pallet estimate and the destination in hand were found under the current hold."""
        obstacle, pocket = self.obstacle, self.pocket
        destination = self._destination_estimate()
        # Without a recorded basis: the pallet estimate in hand is the hold's, the destination a map goal.
        basis = self.hold_basis or {"pallet": (_HELD, _HELD), "destination": destination}
        planning, estimate = pocket.get("planning_pickup"), None if obstacle is None else obstacle.get("pickup_estimate")
        pallet = ((planning is not None and planning is not basis["pallet"][0])
                  or (estimate is not None and estimate is not basis["pallet"][1]))
        return pallet, destination is not None and destination is not basis["destination"]

    def end_release(self, t: float, *, deferred: bool) -> None:
        """The end release of a SLAM hold (plan D1 step 4): the received correction applied, the hold-frame pallet
        estimate carried by the frame change once -- the destinations are map goals and stay -- the grid
        re-projected and the release recorded. No plan, no path, no re-observation (U28). Deferred (the truck was
        moving at the end), the ended mission's pallet target is carried instead, its correction version raised."""
        slam, hooks, obstacle, pocket = self.slam, self.hooks, self.obstacle, self.pocket
        before = hooks.slam_rear(t)
        put_in_hold_ = set(self.put_downs_in_hold)  # read before the release clears it
        jump_m, jump_rad = self.release_slam(hooks.slam_odom_base())
        after = hooks.slam_rear(t)
        frame_change = compose(tuple(float(v) for v in after), invert(tuple(float(v) for v in before)))

        def carried(site):
            x_, y_, yaw_ = compose(frame_change, (float(site.x_m), float(site.y_m), float(site.yaw_rad)))
            return replace(site, x_m=x_, y_m=y_, yaw_rad=yaw_)

        if deferred:  # the ended mission's own targets, in the list (refresh_targets no longer runs for it)
            due, tb = self.end_release_due or {}, self.targets
            pid, did = due.get("pallet_id"), due.get("destination_id")
            if due.get("destination_held") and did in tb.destinations:
                # the docking hold: the docked destination and the pallet delivered there
                old = tb.destinations[did]
                tb.update_destination(did, carried(old))
                if pid in tb.pallets and tb.pallets[pid].state == "delivered" and tb.pallets[pid].pose == old:
                    tb.update_pose(pid, carried(old), carry_put_down=True)  # put down in this hold
            elif due.get("pallet_held") and pid in tb.pallets and tb.pallets[pid].pose is not None:
                # the near capture's hold: its pallet; or one a manual recovery put down in it. Plan
                # 2026-10-28-adoption-zone-check: a put-down made in this hold goes with it; an older one stays
                tb.update_pose(pid, carried(tb.pallets[pid].pose), carry_put_down=pid in put_in_hold_)
            tb.set_correction_version(self.slam_releases)
        else:
            # Only what this hold found is in its frame (Codex D6 rounds 4-5): the docked destination, carried as
            # slam_release carries it (the delivered pallet follows it in the list), or a capture's pallet.
            pallet_held, destination_held = self._held_estimates()
            if destination_held:
                scenario_ = slam.get("return_scenario", slam.get("transport_scenario", self.options.scenario))
                slam["return_scenario"] = replace(scenario_, destination=carried(scenario_.destination))
            if pallet_held:
                if obstacle is not None and obstacle.get("pickup_estimate") is not None:
                    obstacle["pickup_estimate"] = carried(obstacle["pickup_estimate"])
                if pocket.get("planning_pickup") is not None:
                    pocket["planning_pickup"] = carried(pocket["planning_pickup"])
            mission, tb = self.commands.mission, self.targets
            if self.ms.phase in ("recover_lower", "recover_withdraw", "clear_out") and mission is not None:
                # Plan D4b item 4: the recovery put the pallet back from the hold's estimate and the list no longer
                # follows the core there -- carried with what it was put back from (the truck's gap to it kept).
                entry = tb.pallets.get(mission.pallet_id)
                held = destination_held if entry is not None and entry.state == "delivered" else pallet_held
                if held and entry is not None and entry.pose is not None:
                    # the put-back was made in this hold: its snapshot goes with it
                    tb.update_pose(mission.pallet_id, carried(entry.pose), carry_put_down=True)
        if obstacle is not None and slam["tracker"].applied is not None:
            self._reproject(t, tuple(float(v) for v in slam["tracker"].applied[0]), after, False)
        slam["holds"].append({"phase": self.ms.phase, "time_s": float(t), "event": "release", "reason": "mission_end",
                              "deferred": deferred, "jump_m": jump_m, "jump_rad": jump_rad,
                              "frame_change": [float(v) for v in frame_change]})
        hooks.set_rear(after)
        if slam.get("control"):
            slam["control"][-1][1:4] = [float(v) for v in after]
        self.end_release_due = None

    def _mission_geometry(self, c: dict | None) -> None:
        """10b-3b (Codex 3b-1 impl P2-2): a C mission plans and runs on one geometry -- the registered spec's deck,
        C's straight and gap (the first-frame lead, the permission's docking straight, the loaded outline, the live
        legs); any other mission gets the assembly's back."""
        if c is None:
            if self._geometry_outside_c is not None:
                self.geometry, self._geometry_outside_c = self._geometry_outside_c, None
            return
        if self._geometry_outside_c is None:
            self._geometry_outside_c = self.geometry
        self.geometry = self.c_geometry(c)

    def c_geometry(self, c: dict):
        """The C mission's geometry: the assembly's truck with the spec's deck and C's straight and gap."""
        straight = (c.get("straight_in") or {}).get("straight_m")
        return replace(self.geometry_for_c(), pallet_depth_m=float(c["deck_depth_m"]),
                       pallet_width_m=float(c["deck_width_m"]), approach_gap_m=float(c["approach_gap_m"]),
                       alignment_straight_m=float(c["alignment_straight_m"] if straight is None else straight))

    def geometry_for_c(self):
        """The assembly's truck, whatever mission's geometry runs."""
        return self._geometry_outside_c if self._geometry_outside_c is not None else self.geometry

    def start_mission(self, t: float, plan, inputs: dict, ladder: dict, ready=None) -> None:
        """The adoption (D2 start processing): the mission-owned state back to the session's baseline (D0), the
        mission's inputs into the options, the observation leg and its records, the runner's own start
        (``hooks.live_mission_start``: its locals, trackers, prior zone, docking reference), then running."""
        ms, state, options = self.ms, self.state, self.options
        self._mission_geometry(None)
        # The last mission's end restored the baseline (end_reset); what came since -- this mission's preparation --
        # stays with this mission; the rest (the follower's counters, the near and SLAM run keys) starts clean.
        for owner, kept in self.baseline.restore(self).items():
            getattr(self, owner).update(kept)
        options.scenario = inputs["scenario"]
        options.return_to_pose = options.home_rear = inputs["wait_pose"]
        options.observation_waypoints[:] = inputs["waypoints"]
        options.pickup_bounds, options.observe_bounds = inputs["pickup_bounds"], None
        options.pickup_zone = inputs["pickup_zone"]
        options.adoption_zone = inputs.get("adoption_zone")  # plan 2026-10-28-adoption-zone-check: this mission's
        ms.next_candidate_index = ladder["selected"] + 1
        ms.lift_command = float(self.hooks.lift_position())
        state["observation_candidates"] = list(ladder["candidates"])
        state["observation_waypoint_selected"] = list(ladder["candidates"][-1]["pose"])
        state["planning_status"] = plan.status
        self.paths.clear()
        self.paths["observe"] = plan
        getattr(self.trackers, "close", lambda: None)()  # the last mission's leg switches into the record first
        self.trackers.clear()
        self.trackers["observe"] = self.observe_tracker(plan)
        self.apply_tracker_profile()
        self.record_tracker_configs()
        self.hooks.live_mission_start(t, inputs, plan, ready)
        state["transitions"].append({"from": ms.phase, "to": "observe", "time_s": t,
                                     "mission_id": self.commands.mission_id})
        ms.phase, ms.phase_started = "observe", t
        state["phase"] = ms.phase
        self.commands.adopt()
        if getattr(options, "occupied_dumps", False):
            self._occupied_new_mission(t, plan)
        if self.record_start_digest:
            self.start_digest = start_digest(self)

    def start_loaded_mission(self, t: float, plan, inputs: dict, ready=None) -> None:
        """A loaded submit's adoption (plan D5 6c item 4): the baseline back, the mission's inputs into the options,
        the delivery's legs (transport, withdraw, return) and their followers built as the mission plan's are, the
        runner's own start, then transport entered directly -- not through ``transition()``: a transport entry books
        a SLAM release, and the cancel that left the pallet on the forks already released (Codex 6c P2-1). The cargo
        stays as it is (the session's). The docking is armed on the planned leg, and the truck stands in its start
        wait (``loaded_start_wait``) until the lift, the first live leg and the docking are ready."""
        ms, state, options, paths, trackers = self.ms, self.state, self.options, self.paths, self.trackers
        self._mission_geometry(None)
        for owner, kept in self.baseline.restore(self).items():
            getattr(self, owner).update(kept)
        options.scenario = inputs["scenario"]
        options.return_to_pose = options.home_rear = inputs["wait_pose"]
        options.observation_waypoints[:] = inputs["waypoints"]
        options.pickup_bounds, options.observe_bounds = inputs["pickup_bounds"], None
        options.pickup_zone = inputs["pickup_zone"]
        options.adoption_zone = None  # a loaded start adopts no pickup (plan 2026-10-28-adoption-zone-check)
        ms.lift_command = float(self.hooks.lift_position())  # the ramp starts from the measured lift (item 5)
        state["planning_status"] = plan.status
        paths.clear()
        paths.update({name: getattr(plan, name) for name in ("transport", "withdraw", "return_home")
                      if getattr(plan, name) is not None})
        getattr(trackers, "close", lambda: None)()  # the last mission's leg switches into the record first
        trackers.clear()
        trackers.update({name: RearAxlePathTracker(path.poses, path.directions, path.curvatures_inv_m,
                                                   self.tracker_config(name)) for name, path in paths.items()})
        self.apply_tracker_profile()
        self.record_tracker_configs()
        state["paths"] = {name: self.hooks.path_record(path) for name, path in paths.items()}
        self.hooks.write_paths()
        self.hooks.live_mission_start(t, inputs, plan, ready)
        state["transitions"].append({"from": ms.phase, "to": "transport", "time_s": t,
                                     "mission_id": self.commands.mission_id, "loaded": True})
        ms.phase, ms.phase_started = "transport", t
        state["phase"] = ms.phase
        if self.slam is not None:
            self.arm_docking()
        self.loaded_wait = {"since": float(t)}
        state.setdefault("loaded_lift_wait", []).append({"start_s": float(t)})
        self.commands.adopt()
        if getattr(options, "occupied_dumps", False):
            self._occupied_new_mission(t, getattr(plan, "transport", plan))  # a loaded start's plan holds its transport
        if self.record_start_digest:
            self.start_digest = start_digest(self)

    def operator_target(self) -> bool:
        """This mission's pallet pose is a map-fixed registration taken as it is -- the operator's entry (design
        2026-11-19-known-pallet-start 1) or a C registration (10b-3b: A's known-pallet path on the registered C
        pose)."""
        return self.state.get("planning_target_source") in ("operator_input", "recognition_c")

    def start_known_pallet_mission(self, t: float, plan, inputs: dict, ready=None, *, trace=(),
                                   planning_start: float | None = None, b: dict | None = None,
                                   c: dict | None = None) -> None:
        """A known-pallet start's adoption (design 2026-11-19-known-pallet-start 1, the pair of ``start_mission``): the
        baseline back, the mission's inputs into the options (no observation waypoints, no adoption zone), the
        operator's pallet pose recorded as operator_input, the mission plan installed as an observation's would be
        (``_install_mission_plan``, none of the observation's own after-steps), the runner's own start, then the
        approach entered through ``transition`` -- its SLAM hold keeps the pallet a map estimate."""
        ms, state, options, pocket, hooks = self.ms, self.state, self.options, self.pocket, self.hooks
        for owner, kept in self.baseline.restore(self).items():
            getattr(self, owner).update(kept)
        # 10b-2: the kind and B's plan values after the baseline restore (the restore puts "A" back)
        self.mission_kind = inputs.get("kind") if inputs.get("kind") in ("B", "C") else "A"
        self.b_plan = None if self.mission_kind != "B" else {**(b or {}), "kind": "B"}
        self.b_request = None if self.mission_kind != "B" else inputs  # 3b-1: what a stop replan asks again
        self.b_replanned = False
        # (C's move to read: only as far as its look saw the floor before the forks -- a correction on the way moves that end)
        self.b_held_whole = (self.mission_kind == "B" and float(plan.approach.length_m) <= self.B_HOLD_WHOLE_M
                             and ("other_pallet_close" in self.b_plan.get("warnings", ())
                                  or (inputs.get("b") or {}).get("relook_m") is not None))
        if self.b_plan is not None:
            state["b_approach"] = dict(self.b_plan)
        # 10b-3b: C is A's known-pallet mission on the registered C pose; its frozen region is the D5 check's
        self.c_plan = None if self.mission_kind != "C" else {**(c or inputs.get("c") or {}), "kind": "C"}
        self._mission_geometry(self.c_plan)
        if self.c_plan is not None:
            adopted_ = dict(self.c_plan.get("adoption") or {})
            state["c_mission"] = {"region": [float(v) for v in self.c_plan["region"]],
                                  "register_serial": self.c_plan.get("register_serial"),
                                  "approach_gap_m": self.c_plan.get("approach_gap_m"),
                                  "alignment_straight_m": self.c_plan.get("alignment_straight_m"),
                                  "straight_in": self.c_plan.get("straight_in"),
                                  "retries": list(self.c_plan.get("retries", [])), "adoption": adopted_,
                                  "warnings": list(dict.fromkeys(list(self.c_plan.get("warnings", []))
                                                                 + list(adopted_.get("warnings", []))))}
        options.scenario = inputs["scenario"]
        options.return_to_pose = options.home_rear = inputs["wait_pose"]
        options.observation_waypoints[:] = []
        options.pickup_bounds, options.observe_bounds = inputs["pickup_bounds"], None
        options.pickup_zone = inputs["pickup_zone"]
        options.adoption_zone = None  # no recognition to check against a zone
        ms.lift_command = float(hooks.lift_position())
        x_, y_, yaw_ = (float(v) for v in inputs["known_pickup"])
        pocket["planning_pickup"] = PlanningPose(x_, y_, yaw_)
        if self.obstacle is not None:
            # what grid_kwargs("mission", target) sets after an observation (the plans see this pallet); the same
            # object as the planned pickup, as there
            self.obstacle["pickup_estimate"] = pocket["planning_pickup"]
        state["planning_target_source"] = "recognition_c" if self.mission_kind == "C" else "operator_input"
        state["perception"] = {"perception_pickup_estimate_m": {"x_m": x_, "y_m": y_, "yaw_rad": yaw_},
                               "source": ("recognition_c, the registered C face" if self.mission_kind == "C"
                                          else "operator_input, not recognition")}
        self.paths.clear()
        getattr(self.trackers, "close", lambda: None)()  # the last mission's leg switches into the record first
        self.trackers.clear()
        self._install_mission_plan(plan, list(trace), hooks.wall() if planning_start is None else planning_start,
                                   stages=("approach",) if self.mission_kind == "B" else None)
        hooks.live_mission_start(t, inputs, plan, ready)
        self.commands.adopt()
        self.transition("approach", t)
        state["transitions"][-1]["mission_id"] = self.commands.mission_id
        if getattr(options, "occupied_dumps", False):
            self._occupied_new_mission(t, getattr(plan, "approach", plan))
        if self.record_start_digest:
            self.start_digest = start_digest(self)

    LOADED_START_WAIT_S = 60.0

    def lift_ramps_in_plan_wait(self) -> bool:
        """Whether the lift ramp runs on a tick standing for a plan (plan D5 6c item 5): in a loaded start wait, so the
        lift reaches the carry height while the first live leg is planned (Codex 6c impl round 1 P2)."""
        return self.loaded_wait is not None

    def loaded_start_wait(self, t: float) -> bool:
        """A loaded mission's start wait (plan D5 6c item 5), each control tick: True while the truck stands for
        it -- the runner then skips the follower, the arrival and the cusp and stall counts, and commands no wheel
        speed; the lift ramp, the live leg and the permission watch run. It ends when the measured lift is at the
        carry target less the loaded sag (within the loaded tolerance), the first live leg is taken and the docking
        armed on it; the cargo is checked again then (item 4a), and the tracking clock starts there. A live leg with
        no delivery straight, or 60 s of waiting outside the operator's pauses (a plan's wait counts), fails the
        mission. Outside a running mission it only stands."""
        wait, cmds = self.loaded_wait, self.commands
        if wait is None:
            return False
        if cmds.status != "running":
            return True
        slam, obstacle = self.slam, self.obstacle
        docking = (slam or {}).get("docking") or {}
        if docking.get("status") == "no_final_straight":
            cmds.terminate("failed", t, "prepare:loaded:no_final_straight")
            return True
        sag, tolerance = self.loaded_lift_band if self.loaded_lift_band is not None else (0.0, 0.01)
        left = []
        if abs(float(self.hooks.lift_position()) - (self.settings["lift_target_m"] - sag)) > tolerance:
            left.append("lift")
        taken = (bool((obstacle or {}).get("live_replanned", {}).get("transport"))
                 and (self.pending is None or self.pending.site != "live_leg"))
        if not taken:
            left.append("leg")
        if slam is not None and docking.get("status") != "armed":
            left.append("docking")
        if not left:
            if not self.hooks.loaded_cargo_ok():
                cmds.terminate("failed", t, "prepare:loaded:cargo_changed")
                return True
            self.loaded_wait = None
            self.ms.phase_started = t
            self.state["loaded_lift_wait"][-1]["end_s"] = float(t)
            return False
        paused = sum(max(0.0, min(t, end if end is not None else t) - max(wait["since"], start))
                     for start, end in cmds.pauses)
        if t - wait["since"] - paused > self.LOADED_START_WAIT_S:
            cmds.terminate("failed", t, "prepare:loaded:start_wait:" + ",".join(left))
        return True

    def observe_bounds(self):
        """The bounds of the observation travel (persistent console plan D2): a live run plans it in the hall
        (``options.observe_bounds`` None) wherever the operator left the truck; a batch run's options have none, so
        its observation keeps the pickup bounds. On a bottom-deck side leg, the side stage's own bounds (plan 2026-10-19
        task 5): every check of that leg -- its replans and the cusp check -- sees the bounds it was planned in."""
        side_ = getattr(self, "bottom_deck_bounds", None)
        if side_ is not None and self.bottom_deck_leg_active():
            return side_
        options = self.options
        return options.observe_bounds if hasattr(options, "observe_bounds") else options.pickup_bounds

    def abandon_jobs(self, t: float) -> None:
        """A live mission's end (docs/plans/2026-10-18-persistent-live-console.md D1 step 2): the plan waited for,
        the capture and the observation belong to the mission that ended. Each is dropped without ``_drop``'s
        undo for a resume (a release replan asked again, a live leg planned again) and without counting it."""
        p = self.pending
        if p is not None:
            self.jobs.discard(p.job)
            self.commands.end_wait(t)
            self.state["async_plans"][-1].update(finished_s=float(t), dropped="abandoned")
            self.pending = None
        if self.grid_need is not None:
            self.grid_need = None
            if self._wait_open():
                self.commands.end_wait(t)
        self.grid_since = None
        self.release_replan_needed = None
        self.stop_need, self.stop_replans_used, self.stop_replans_at = None, 0, []  # PR-b 4+0: per mission
        self.blocked_replans_used, self._blocked_acc, self._blocked_retry_s, self._goal_hold_key = 0, None, None, None
        self.cusp_presteer_end(t, "mission_end")
        self.backoff_steer, self.steer_stands = None, ()
        self.observe_failed_needed = None
        self.fresh_depth_wait = None
        self.capture_abandon()
        self.observation_drop(t, "mission_end")
        self.far_leg_recaptures = 0
        far_end = getattr(self.hooks, "far_recognition_mission_end", None)
        if far_end is not None:  # plan 2026-10-22-live-far-recognition task 7: the mission's far summary, every end
            far_end(t)
        self.capture_acquired_s = None

    def hold_count(self) -> int:
        """SLAM hold episodes so far: the near-field tracker's frame_version."""
        slam = self.slam
        return sum(1 for h in slam["holds"] if h.get("event") == "hold") if slam is not None else 0

    def near_tick(self, now_s: float, rear_stamp_: float, rear_now, requested_mps: float, phase_: str,
                  curvature_cmd: float, arrived_: bool = False) -> tuple[bool, bool, bool]:
        """Plan D8 S4a ④⑤ and S4a-2: one approach/insert tick of the near-field stop, decided
        before the tick's arrival. Returns (hold, released, arrive): hold -- command zero,
        steering held, arrival deferred; released -- a stop just ended standing (restart the
        slew); arrive -- the carriage-corner insertion end, standing with nothing waiting:
        the caller turns it into the insertion's arrival.

        Reasons by priority (near_tracking.decide_stop): terminal (failed, mismatch,
        unbounded, stuck -- latched, ending the run once the stop detector sees the truck
        stand) > the insertion end (latched) > waiting (lost, budget, gap_wait,
        carriage_uncertain, an open correction point -- released only standing, once none
        is left). S4b: a correction point re-draws the docking straights once standing."""
        near_tracking = self.options.near_tracking  # a runner module-level name
        require = self.hooks.require  # a runner module-level name
        options = self.options
        hold_count = self.hold_count
        near = self.near
        near_install = self.near_install
        near_protection_prediction = self.near_protection_prediction
        near_redraw = self.near_redraw
        slam = self.slam
        start_pickup_retry = self.start_pickup_retry
        state = self.state
        steering_command = self.hooks.steering_command()
        tracker_ = near["tracker"]
        revision_used = near["path_revision"]  # this tick's follower update ran before
        require(slam["tracker"].mode == "holding" and hold_count() == near["episode"],
                "near_field_frame_released")  # S4a: the near-capture hold lasts through insert
        episode = near["episode"]
        near["history"].add(rear_stamp_, rear_now, episode)
        base_now = near["history"].base_at(rear_stamp_, episode)
        bounds_, terms_ = near["bounds"], near["terms"]
        latest_ = tracker_.latest
        widths_ = (latest_.observation.left.width_m, latest_.observation.right.width_m)
        if not tracker_.armed:
            face_x = near_tracking.face_min_x_m(latest_.held, widths_, base_now)
            if near_tracking.section_entered(face_x, near["fork_tip_x_m"]):
                tracker_.arm(now_s)
                near["events"].append({"time_s": now_s, "event": "armed", "face_x_m": face_x,
                                       "lost": tracker_.status(now_s).lost})
        status_ = tracker_.status(now_s)
        pixel_s = latest_.stamp_s - bounds_.max_latency_s
        age = now_s - pixel_s
        path = near["history"].path_length_since(pixel_s, episode)
        tau = near_tracking.result_wait_s(now_s, near["last_stamp"], bounds_.render_period_s, bounds_.read_delay_s)
        vbar = near["commands"].vbar(now_s, terms_.delta_v_mps, pending_mps=requested_mps)
        budget = near_tracking.travel_budget(path, age, tau, vbar, terms_)
        terminal = ("lost" if status_.failed else "mismatch" if near.get("mismatch")
                    else "unbounded" if near.get("unbounded")
                    # plan 2026-10-28-near-front-range R2: no roof handoff before the front's range ran out
                    else "handoff_missed" if near.get("handoff_missed") else None)
        waits = []
        if tracker_.armed:
            if status_.lost:
                waits.append("lost_wait")
            if not budget.ok:
                waits.append(f"budget:{budget.reason}")
        # Plan D8 S4a-2: the blade-wall gaps and the carriage corners, from the protection's
        # start (within W of the estimated face, or the insertion) on.
        face = near_tracking.carried_face(latest_.held, widths_, base_now)
        tip_x, rear_x = near["fork_tip_x_m"], -abs(options.rear_axle_offset_m)
        face_distance = near_tracking.face_distance_m(face, tip_x)
        if (options.near_drop_frames_from_m is not None and near.get("drop_latch") is None
                and face_distance <= options.near_drop_frames_from_m):
            # Plan D8 S4c-1: from here no frame reaches the tracker (feed_near_frame).
            near["drop_latch"] = {"time_s": now_s, "face_distance_m": face_distance, "latest_stamp_s": latest_.stamp_s}
            near["events"].append({"time_s": now_s, "event": "drop_latch", **near["drop_latch"]})
        # Each front wheel's curvature, measured and as the held steering command (a stop
        # keeps steering_command -- Codex S4a-2 code review P2), and this tick's request.
        kappa_b = abs(curvature_cmd)
        for steer_ in (self.hooks.steering_position(), steering_command):  # the measured steering, the held command
            bound_ = self.kinematics.curvature_bound(steer_)  # each wheel's |curvature| (4a' D1); unknown: no bound
            kappa_b = max(kappa_b, math.inf if bound_ is None else bound_)
        s_term = terms_.at(terms_.delta_s_m, near_tracking.STOP_LATENCY_S)
        sweep = near_tracking.stop_distance_m(vbar) + (s_term if s_term is not None else math.inf)
        odometry_ = bounds_.odometry(age)
        eps_yaw = latest_.bound["yaw_rad"]
        protection = {}
        insert_end_now = False
        if near["protect"] is None and (phase_ == "insert" or face_distance <= near_tracking.PROTECT_W_M):
            rho_face = max(math.hypot(face[s_][w_][0] - rear_x, face[s_][w_][1])
                           for s_ in ("left", "right") for w_ in ("outer", "inner"))
            along_e = (latest_.bound["along_m"] + odometry_[0] + rho_face * odometry_[1]
                       if odometry_ is not None else math.inf)
            k_tip = near_tracking.corner_sweep_factor((tip_x, near["blade_y_max_m"]), face, eps_yaw, kappa_b, rear_x)
            near["protect"] = {"time_s": now_s, "phase": phase_, "face_distance_m": face_distance,
                               "along_error_m": along_e, "tip_sweep_m": k_tip * sweep, "kappa_b": kappa_b}
            near["events"].append({"time_s": now_s, "event": "protect", **near["protect"]})
            if odometry_ is None or not math.isfinite(sweep):
                terminal = terminal or "unbounded"  # no bound: not a measured shortfall
            elif face_distance - along_e <= k_tip * sweep:
                terminal = terminal or "stuck"
        if near["protect"] is not None:
            if odometry_ is None or not math.isfinite(sweep):
                terminal = terminal or "unbounded"
            else:
                gaps_ = near_tracking.blade_gaps(face, near["blades"], (0.0, near["carriage_limit_m"]), rear_x)
                lat_sweep = near_tracking.lateral_sweep_m(kappa_b, sweep, tip_x - rear_x, near["blade_y_max_m"])
                margins_ = [p_["gap_m"] - near_tracking.gap_threshold_m(p_, latest_.bound, odometry_, gaps_["rho_m"],
                                                                     face, lat_sweep) for p_ in gaps_["points"]]
                worst_ = int(np.argmin(margins_))
                fresh = age <= bounds_.max_latency_s + bounds_.read_delay_s + near_tracking.TICK_S + 1e-9
                stale_now = set()  # waits raised on an observation that is not fresh
                if margins_[worst_] < 0:
                    if fresh:
                        terminal = terminal or "stuck"  # confirmed on a new observation
                    else:
                        stale_now.add("gap_wait")
                ghat = near_tracking.carriage_gaps(face, near["corners"])
                ks = [near_tracking.corner_sweep_factor(c_, face, eps_yaw, kappa_b, rear_x) for c_ in near["corners"]]
                sigmas = [near_tracking.carriage_uncertainty_m(latest_.bound, odometry_, c_, face, rear_x, vbar)
                          for c_ in near["corners"]]
                inside = near_tracking.entered(face, tip_x)
                certain = max(sigmas) < near_tracking.INSERT_RESERVE_M
                if phase_ == "insert" and min(g_ - k_ * sweep for g_, k_ in zip(ghat, ks, strict=True)) <= (
                        near_tracking.INSERT_RESERVE_M):
                    if fresh and certain:
                        insert_end_now = True  # latched only on a fresh, certain observation
                    else:
                        stale_now.add("insert_end_unconfirmed")  # stand; the next result decides
                if inside and not certain:
                    stale_now.add("carriage_uncertain")
                # A wait raised on old evidence holds until a new accepted observation, which
                # then decides it afresh (Codex S4a-2 code review P2).
                held_waits = {r_: st_ for r_, st_ in near["stale_waits"].items() if st_ >= latest_.stamp_s}
                held_waits.update({r_: latest_.stamp_s for r_ in stale_now})
                near["stale_waits"] = held_waits
                waits += sorted(held_waits)
                protection = {
                    "inside": inside, "fresh": fresh, "min_margin_m": margins_[worst_],
                    "worst": {k_: v_ for k_, v_ in gaps_["points"][worst_].items()}, "rho_m": gaps_["rho_m"],
                    "lateral_sweep_m": lat_sweep, "corner_gaps_m": ghat, "corner_sweep_k": ks,
                    "corner_sigma_m": sigmas, "face_distance_m": face_distance,
                }
        standing = bool(slam["stop_now"])
        # Plan D8 S4b: the correction points (approach, before entry), a waiting reason while
        # open; decided standing on an observation whose pixel time is after t_s.
        corr_prev = near["correction"]
        if near["stop_state"].terminal:
            # A latched terminal stop only stands and records until it ends the run: no correction
            # is decided, recorded or installed meanwhile (Codex S4c-1 review P2 -- the terminal
            # hold would otherwise re-decide a refused correction).
            corr, corr_act = corr_prev, {"wait": None, "decide": False, "refuse": None, "event": None}
        else:
            corr, corr_act = near_tracking.correction_update(
                corr_prev, now_s, phase=phase_, entered=near_tracking.entered(face, tip_x),
                face_distance_m=face_distance, standing=standing, pixel_s=pixel_s, source=latest_.source,
                frame_version=latest_.frame_version, episode=episode,
            )
        if corr_act["event"] == "trigger":
            near["corrections"].append({"point_m": corr.point_m, "episode": episode, "trigger_s": now_s,
                                        "face_distance_m": face_distance,
                                        "standing_s": [], "moved_s": [], "accepted": None})
            near["events"].append({"time_s": now_s, "event": "correction_trigger", "point_m": corr.point_m,
                                   "face_distance_m": face_distance})
        corr_record = near["corrections"][-1] if near["corrections"] else None
        if corr.standing_s is not None and corr.standing_s != corr_prev.standing_s and corr_act["event"] != "closed":
            corr_record["standing_s"].append(now_s)
        if corr_prev.standing_s is not None and corr.standing_s is None and corr_prev.installed_s is None:
            corr_record["moved_s"].append(now_s)  # the stop detector saw motion again: t_s restarts
        if corr_act["refuse"] is not None:
            corr_record.update(accepted=False, decision_s=now_s, refused=corr_act["refuse"])
            terminal = terminal or "replan_rejected"
        elif corr_act["decide"] and terminal is None:
            plans_, record_, target_ = near_redraw(latest_, rear_now)
            if plans_ is not None and abs(corr.point_m - near_tracking.PREDICT_POINT_M) < 1e-9:
                # Plan D8 S4 near field, protection prediction 3판: the last correction screens the
                # protection's first fresh margin; short with a retry left, it is refused into the retry.
                record_["protection_prediction"] = pred_ = near_protection_prediction(
                    plans_["approach"], latest_, widths_, rear_now, face_distance)
                if pred_["disposition"] == "refused":
                    record_["refused"] = "protection_predicted"
                    plans_ = None
            corr_record.update(
                decision_s=now_s, observation={"stamp_s": latest_.stamp_s, "pixel_s": pixel_s, "source": latest_.source,
                                               "frame_version": latest_.frame_version, "aligned_s": latest_.aligned_s},
                redraw=record_, accepted=plans_ is not None,
            )
            if plans_ is None:
                terminal = "replan_rejected"
            else:
                if self.adoption_check_on():
                    self.adoption_check("tracked_redraw", target_)  # plan 2026-10-28-adoption-zone-check
                corr_record["revision"] = near_install(now_s, plans_, target_, corr.point_m, rear_now)["revision"]
                corr = near_tracking.correction_installed(corr, now_s)
        if corr_act["event"] == "closed" and corr_record is not None:
            corr_record["closed_s"] = now_s
        near["correction"] = corr
        if corr_act["wait"] is not None:
            waits.append(corr_act["wait"])
        if phase_ == "approach" and arrived_ and near_tracking.corrections_missed(corr) and not near["stop_state"].terminal:
            terminal = terminal or "correction_missed"
        previous = near["stop_state"]
        near["stop_state"], action = near_tracking.decide_stop(
            previous, now_s, terminal=terminal, insert_end=insert_end_now, waits=tuple(waits), standing=standing
        )
        current = near["stop_state"]
        if action["changed"] and current.reason is not None:
            near["events"].append({"time_s": now_s, "event": "stop", "reason": current.reason})
            if previous.reason is None:  # a new stop: what the stopping model was given (judgement (vii))
                near["stop_events"].append({
                    "start_s": now_s, "episode": episode, "reason": current.reason, "vbar_mps": vbar,
                    "d_stop_m": near_tracking.stop_distance_m(vbar), "sweep_m": sweep, "kappa_b": kappa_b,
                    "corner_sweep_k": protection.get("corner_sweep_k"), "lateral_sweep_m": protection.get("lateral_sweep_m"),
                    "standing_s": None,
                })
        if ((current.reason is not None or action["released"]) and standing and near["stop_events"]
                and near["stop_events"][-1]["standing_s"] is None):
            near["stop_events"][-1]["standing_s"] = now_s  # also when this tick releases it
        if action["released"]:
            near["events"].append({"time_s": now_s, "event": "release", "reason": previous.reason,
                                   "stopped_s": now_s - previous.since_s})
            last_corr = near["corrections"][-1] if near["corrections"] else None
            if last_corr is not None and last_corr.get("revision") is not None and "release_s" not in last_corr:
                last_corr["release_s"] = now_s  # the stop the correction held ends here
        if action["arrive"]:
            near["arrival"] = {"reason": "insert_end", "time_s": now_s, **protection}
            near["events"].append({"time_s": now_s, "event": "insert_end_arrival"})
        near["ticks"].append({
            "t": now_s, "rear_stamp_s": rear_stamp_, "base": list(base_now), "armed": tracker_.armed,
            "age_s": age, "lost": status_.lost, "failed": status_.failed, "pixel_s": pixel_s,
            "path_m": path, "len_term_m": budget.len_term_m, "d_m": budget.d_m, "tau_s": tau,
            "horizon_s": budget.horizon_s, "vbar_mps": vbar, "s_term_m": budget.s_term_m,
            "travel_m": budget.travel_m, "total_m": budget.total_m, "budget_reason": budget.reason,
            "terminal": terminal, "waits": list(waits), "insert_end": current.insert_end, "reason": current.reason,
            "standing": standing, "hold": action["hold"], "released": action["released"], "arrive": action["arrive"],
            "mode": tracker_.mode, "latest_stamp_s": latest_.stamp_s, "last_received_stamp_s": near["last_stamp"],
            "kappa_b": kappa_b, "sweep_m": sweep if math.isfinite(sweep) else None,
            "protect": near["protect"] is not None, **({"protection": protection} if protection else {}),
            "path_revision": revision_used,
            "episode": episode,
            "face_distance_m": face_distance,
            "correction": None if corr.point_m is None else {
                "point_m": corr.point_m, "standing_s": corr.standing_s, "installed_s": corr.installed_s},
        })
        if action["end"]:
            # A terminal stop ends the run only after the stop detector has seen the truck stand
            # for TERMINAL_HOLD_S: its 12 mm/s mean stands while the truck still creeps, and the
            # record must show the standstill (judgement (vii); S4c-1 mismatch smoke).
            since_ = near.setdefault("terminal_standing_since", now_s)
            if now_s - since_ < near_tracking.TERMINAL_HOLD_S - 1e-9:
                return action["hold"], action["released"], action["arrive"]
        else:
            near.pop("terminal_standing_since", None)
        if action["end"] and near_tracking.retry_allowed(
                current.reason, near.get("retries", 0), near["protect"] is not None, face_distance):
            # Plan D8 S4c-2: a mismatch or a refused correction before the protection, far
            # enough to see the pallet again -- release, re-observe here, plan again.
            start_pickup_retry(now_s, current.reason, face_distance, episode)
            return True, False, False
        if action["end"]:
            near["events"].append({"time_s": now_s, "event": "terminal_standing", "reason": current.reason})
            state["near_tracking"]["outcome"] = f"near_field_{current.reason}"
            require(False, f"near_field_{current.reason}")
        return action["hold"], action["released"], action["arrive"]

    def tracked_target(self, latest_):
        """(site, target): the tracker's latest observation placed with its own pose, and the plan's target of it."""
        options, adapter = self.options, self.options.adapter
        obs_, pose_ = latest_.observation, latest_.pose
        base_xy_ = adapter.estimate_pallet_center_m(obs_, self.geometry.pallet_depth_m)
        site_ = adapter.estimate_world_pallet_site(base_xy_, obs_.insertion_yaw_rad, (pose_[0], pose_[1]), pose_[2])
        target_, _ = options.G2.planning_target(options.planning_target, site_, options.scenario.pickup)
        return site_, target_

    def near_redraw(self, latest_, rear_now):
        """Plan D8 S4b: the docking straights re-drawn from the tracker's latest accepted
        observation, placed with its own pose (the near capture's path to a target), from
        where the truck stands: redraw_docking with the near capture's acceptance dry run
        (baseline cruise) and one at the driven cruise. Returns (plans or None, record,
        target)."""
        near_tracking = self.options.near_tracking  # a runner module-level name
        options = self.options
        bicycle_rollout = self.hooks.bicycle_rollout
        correction_grid = self.hooks.correction_grid
        geometry = self.geometry
        grid_world = self.hooks.grid_world
        near = self.near
        pickup_bounds = self.options.pickup_bounds
        planner_config = self.options.planner_config
        pocket = self.pocket
        redraw_docking = self.hooks.redraw_docking
        scenario = self.options.scenario
        speeds = self.options.speeds
        trackers = self.trackers
        site_, target_ = self.tracked_target(latest_)
        driven_ = trackers["approach"].config
        acceptance_ = driven_
        if options.approach_straight_speed_mps is not None:
            acceptance_ = replace(driven_, cruise_speed_mps=speeds["approach"])  # as the near capture
        start_ = np.asarray(rear_now, dtype=float)

        def dry(config_):
            run_ = lambda st_: bicycle_rollout(st_.poses, st_.directions, st_.curvatures_inv_m, config_, start_)  # noqa: E731
            run_.callback_spec = rollout_callback_spec(config_, start_)
            return run_

        plans_, record_ = redraw_docking(
            grid_world(scenario), PlanningPose(*(float(v) for v in rear_now)), target_, planner_config,
            geometry=geometry, pickup_bounds=pickup_bounds, dry_runs=(dry(acceptance_), dry(driven_)),
            # The heading box covers the follower's own S-curve after the 1.0 m correction (up to
            # 110.3 mrad from a start inside the box); the dry runs' end and swept checks guard
            # it (plan D8 S4b revision, S4c-1 smoke). The near capture keeps 0.05 rad.
            max_yaw_rad=near_tracking.CORRECTION_MAX_YAW_RAD,
            **correction_grid(near["first_target"], target_, rear_now),
        )
        previous_ = pocket["planning_pickup"]
        record_.update(
            site=[site_.x_m, site_.y_m, site_.yaw_rad],
            previous_target=[previous_.x_m, previous_.y_m, previous_.yaw_rad],
            dry_run_cruise_mps=[acceptance_.cruise_speed_mps, driven_.cruise_speed_mps],
        )
        return plans_, record_, target_

    def _near_capture_redraw_allowed(self) -> bool:
        """Stage 1 at a refused near capture: `on` with the near-field tracking (plan D8 S4c-3), `always` also
        without it (plan 2026-10-21 task B), `off` never."""
        mode_ = getattr(self.options, "near_capture_redraw", "on")
        return mode_ == "always" or (mode_ == "on" and self.near is not None)

    def near_capture_redraw(self, rear_now, capture_base, observation_, attempt_, acceptance_, driven_, now_s):
        """Plan D8 S4c-3 stage 1: the near capture's docking straights re-drawn as at an S4b
        correction point, before any tracker exists -- redraw_docking for the planning target
        this capture made (its correction injection included), the heading box 0.12 rad, the
        baseline- and driven-cruise dry runs, on the grid with only this target's band cleared,
        and both dry runs' first poses within 1.0 and 0.6 m of the face (estimated fork tip to
        face along the new line) inside the S4b correction box. Returns (plans or None, the
        recovery entry)."""
        near_tracking = self.options.near_tracking  # a runner module-level name
        options = self.options
        adapter = self.options.adapter
        correction_grid = self.hooks.correction_grid
        geometry = self.geometry
        grid_world = self.hooks.grid_world
        pickup_bounds = self.options.pickup_bounds
        planner_config = self.options.planner_config
        pocket = self.pocket
        redraw_docking_traced = self.hooks.redraw_docking_traced
        scenario = self.options.scenario
        from forklift_core.perception.near_field_tracking import held_pockets
        from forklift_core.planning.pallet_mission import site_poses

        target_ = pocket["planning_pickup"]
        base_xy_ = adapter.estimate_pallet_center_m(observation_, geometry.pallet_depth_m)
        raw_ = adapter.estimate_world_pallet_site(base_xy_, observation_.insertion_yaw_rad,
                                                 (capture_base[0], capture_base[1]), capture_base[2])
        tracking_ = self.near is not None
        # Plan 2026-10-22 task D: the untracked re-draw may take a wider lateral box (random_1 stood 6.7 / 9.8 cm off
        # the new line); the default leaves the keyword out, so the recorded port call is unchanged.
        lateral_ = float(getattr(options, "near_capture_redraw_lateral_m", 0.05))
        lateral_kw_ = {"max_lateral_m": lateral_} if (not tracking_ and lateral_ != 0.05) else {}
        # The dry runs run inside the Planner port, so their trajectories come back in its response:
        # a replay that does not run the callbacks still checks the same correction points (M-a1 6d).
        plans_, record_, trajectories_ = redraw_docking_traced(
            grid_world(scenario), PlanningPose(*(float(v) for v in rear_now)), target_, planner_config,
            start_rear=rear_now, dry_configs=(acceptance_, driven_), geometry=geometry, pickup_bounds=pickup_bounds,
            max_yaw_rad=near_tracking.CORRECTION_MAX_YAW_RAD, **lateral_kw_,
            **correction_grid(target_, target_, rear_now),
        )
        sites_ = site_poses(target_, geometry)
        points_, tip_x_ = [], None
        if tracking_:
            # The correction trigger's own distance: this observation placed at the capture base
            # (the tracker's anchor), its four wall points seen from the base at each rolled-out
            # pose, less the fork tip x (Codex S4c-3 implementation review P2: measured along the
            # line it checked later poses than the run would).
            held_ = held_pockets(observation_, tuple(float(v) for v in capture_base))
            widths_ = (observation_.left.width_m, observation_.right.width_m)
            tip_x_ = self.hooks.tracking_frame().fork_tip_x_m  # read from the chassis URDF by the runner
            face_distance_ = near_tracking.rollout_face_distance(held_, widths_, tip_x_, options.rear_axle_offset_m)
            if plans_ is not None:
                points_, inside_ = near_tracking.correction_points_check(
                    list(trajectories_), sites_["prealign"], face_distance_)
                if not inside_:
                    record_["refused"] = "correction_point"
                    plans_ = None
        # Without the near-field tracking (--near-capture-redraw always, plan 2026-10-21 task B) no correction fires
        # on the way in, so there are no correction points to check; redraw_docking's own checks stand.
        entry = {
            "stage": "redraw", "attempt": attempt_, "time_s": now_s,
            "capture_base": [float(v) for v in capture_base], "rear": [float(v) for v in rear_now],
            "observation": asdict(observation_),
            "raw_target": [raw_.x_m, raw_.y_m, raw_.yaw_rad],
            "target": [target_.x_m, target_.y_m, target_.yaw_rad],
            "line": [[float(v) for v in (p_.x_m, p_.y_m, p_.yaw_rad)] for p_ in (sites_["prealign"], sites_["approach"])],
            "dry_run_cruise_mps": [acceptance_.cruise_speed_mps, driven_.cruise_speed_mps],
            # The dry runs' full follower settings: the judge rolls them out again.
            "dry_run_configs": [asdict(acceptance_), asdict(driven_)],
            "record": record_, "accepted": plans_ is not None,
        }
        if tracking_:
            entry.update({"fork_tip_x_m": tip_x_, "correction_points": points_})
        else:
            # Only the untracked re-draw is marked: a tracking run's entry keeps its recorded shape (Codex task B
            # implementation review 1 P2 -- the boundary replay compares the final state exactly).
            entry["tracking"] = False
            if lateral_kw_:
                entry["max_lateral_m"] = lateral_
        return plans_, entry

    def near_protection_prediction(self, path_, latest_, widths_, rear_now, face_distance_) -> dict:
        """Plan D8 S4 near field, protection prediction 3판: near_tracking.protection_prediction for the
        re-drawn approach from where the truck stands, its disposition (the retry permission the same
        predicate the terminal stop uses, the lost injection from the arguments) and every input the
        judgement (xii) recomputes it from."""
        near_tracking = self.options.near_tracking  # a runner module-level name
        record_json = self.hooks.record_json  # a runner module-level name
        options = self.options
        near = self.near
        state = self.state
        trackers = self.trackers
        config_ = trackers["approach"].config
        arrays_ = (np.asarray(path_.poses, dtype=float), np.asarray(path_.directions),
                   np.asarray(path_.curvatures_inv_m, dtype=float))
        pred_ = near_tracking.protection_prediction(
            arrays_, config_, rear_now, latest_.held, widths_, rear_axle_offset_m=options.rear_axle_offset_m,
            fork_tip_x_m=near["fork_tip_x_m"], camera_xy=near["tracker"].config.camera_xy_m,
            blades=near["blades"], carriage_limit_m=near["carriage_limit_m"], blade_y_max_m=near["blade_y_max_m"],
            bounds=near["bounds"], terms=near["terms"],
        )
        retry_ = near_tracking.retry_allowed("replan_rejected", near.get("retries", 0), near["protect"] is not None,
                                             face_distance_)
        lost_ = options.near_drop_frames_from_m is not None
        pred_.update(
            retry_allowed=bool(retry_), lost_injection=lost_,
            disposition=near_tracking.prediction_disposition(pred_["margin_phys_m"], lost_injection=lost_,
                                                             retry_allowed=retry_),
            inputs={
                "rear": [float(v) for v in rear_now], "face_distance_m": float(face_distance_),
                "retries": int(near.get("retries", 0)), "protected": near["protect"] is not None,
                "approach": {"sha256": near_tracking.path_digest(*arrays_), "poses": arrays_[0].tolist(),
                             "directions": arrays_[1].tolist(), "curvatures_inv_m": arrays_[2].tolist()},
                "tracker_config": asdict(config_), "held": json.loads(record_json(latest_.held)),
                "widths_m": [float(v) for v in widths_], "observation_stamp_s": float(latest_.stamp_s),
                "camera_xy_m": [float(v) for v in near["tracker"].config.camera_xy_m],
                "carriage_limit_m": float(near["carriage_limit_m"]), "fork_tip_x_m": float(near["fork_tip_x_m"]),
                "bounds_sha256": state["near_tracking"]["bounds_sha256"],
                "drive_terms_sha256": state["near_tracking"]["drive_terms_sha256"],
                "constants": {"loss_per_rad": near_tracking.PREDICT_LOSS_PER_RAD, "loss_m": near_tracking.PREDICT_LOSS_M,
                              "kappa_pad": near_tracking.PREDICT_KAPPA_PAD, "protect_w_m": near_tracking.PROTECT_W_M},
            },
        )
        return pred_

    def near_install(self, now_s: float, plans_: dict, target_, point_m: float, rear_now) -> dict:
        """Plan D8 S4b: install an accepted correction at once -- the approach, insertion and
        extraction paths and their followers (each keeps its config), the pickup target the
        lift and the extraction read, the phase's start time (the timeout is measured on
        the new, shorter path), the obstacle permission's path, and a path revision with
        the paths and the followers' own copies by content."""
        near_tracking = self.options.near_tracking  # a runner module-level name
        path_record = self.hooks.path_record  # a runner module-level name
        add_path_display = self.hooks.add_path_display
        known_pallet = self.known_pallet
        loaded = self.hooks.loaded()
        ms = self.ms
        near = self.near
        obstacle = self.obstacle
        paths = self.paths
        pocket = self.pocket
        stage = self._stage()  # the runner's, read when called
        state = self.state
        trackers = self.trackers
        revision_ = near["path_revision"] + 1
        previous_ = pocket["planning_pickup"]
        entry_ = {"revision": revision_, "episode": near["episode"], "time_s": now_s, "point_m": point_m,
                  "target": [target_.x_m, target_.y_m, target_.yaw_rad],
                  "previous_target": [previous_.x_m, previous_.y_m, previous_.yaw_rad], "paths": {}, "trackers": {}}
        for name_ in ("approach", "insert", "extract"):
            path_ = plans_[name_]
            paths[name_] = path_
            trackers[name_] = RearAxlePathTracker(path_.poses, path_.directions, path_.curvatures_inv_m,
                                                  trackers[name_].config)
            state["paths"][name_] = path_record(path_)
            entry_["paths"][name_] = {
                "sha256": near_tracking.path_digest(path_.poses, path_.directions, path_.curvatures_inv_m),
                "poses": path_.poses.tolist(), "directions": path_.directions.tolist(),
                "curvatures_inv_m": path_.curvatures_inv_m.tolist(),
            }
            entry_["trackers"][name_] = near_tracking.path_digest(*trackers[name_].path_arrays())
        self.hooks.write_paths()
        add_path_display(stage, plans_["approach"], "Approach", (0.05, 0.45, 1.0))
        pocket["planning_pickup"] = target_
        if obstacle is not None:
            obstacle["pickup_estimate"] = target_
            if obstacle["layer"].known_enabled:
                known_pallet((target_.x_m, target_.y_m, target_.yaw_rad),
                             obstacle["layer"].known_config.get("r_fix_pickup_m", 0.05), f"correction:{point_m}")
            obstacle.setdefault("progress", {}).clear()
            leg_, dir_ = trackers["approach"].leg_ahead()
            obstacle["layer"].refresh(now_s, obstacle["applied"], obstacle["version"],
                                      current_pose=tuple(float(v) for v in rear_now), path_ahead=leg_, loaded=loaded,
                                      direction=dir_)
        ms.phase_started = now_s
        near["path_revision"] = revision_
        near["path_revisions"].append(entry_)
        near["events"].append({"time_s": now_s, "event": "path_revision", "revision": revision_, "point_m": point_m})
        return entry_

    def start_pickup_retry(self, now_s: float, reason: str, face_distance_m: float, episode_: int) -> None:
        """Plan D8 S4c-2: end the episode, release the SLAM hold and re-project the grid,
        carry the old pickup estimate and target into the released frame, forget the near
        capture (the next valid capture is a far one), and stand in observe to re-observe
        here -- the observe leg's hold and its follower are bypassed until that capture."""
        near_tracking = self.options.near_tracking  # a runner module-level name
        core = self
        near = self.near
        state = self.state
        transition = self.transition
        retry_ = {"time_s": now_s, "reason": reason, "episode": episode_, "face_distance_m": face_distance_m,
                  "min_face_distance_m": min((r["face_distance_m"] for r in near["ticks"]
                                              if r.get("episode") == episode_), default=None)}
        near["events"].append({"time_s": now_s, "event": "retry_start", "reason": reason, "episode": episode_})
        near["retries"] = near.get("retries", 0) + 1
        near["tracker"] = None  # frames stop reaching it and near_tick stops
        near["mismatch"] = near["unbounded"] = False
        near.pop("handoff_missed", None)  # set only when a handoff is missed: records before it never had the key
        near["stale_waits"], near["protect"], near["arrival"] = {}, None, None
        near["stop_state"] = near_tracking.StopState()
        near.pop("terminal_standing_since", None)
        state.setdefault("near_capture_history", []).append(state.pop("near_capture"))
        retry_.update(core.release_and_stand(now_s, "release_pickup_retry"))
        state["near_tracking"]["retry"] = retry_
        near["stand_record"] = "retry"
        transition("observe", now_s)

    # --- M-a1 slice 6e: closures moved from run(), statement for statement ---
    def control_correction(self):
        """The correction control applies now (the one an estimate made now is expressed in)."""
        slam = self.slam
        try:
            slam_ref_ = slam
        except NameError:
            slam_ref_ = None
        if slam_ref_ is not None and slam_ref_["tracker"].applied is not None:
            return tuple(float(v) for v in slam_ref_["tracker"].applied[0])
        return (0.0, 0.0, 0.0)

    def known_pallet(self, rect_xyyaw, r_fix_m: float, event: str) -> None:
        """Replace the known pallet with a fresh fix (plan v10 D5: the age restarts).

        Stored with the correction control applies at this instant -- the one the
        estimate is in -- not the layer's last-scan copy, which lags a capture's
        release (Codex stage-1 2nd P1-1: 0.30 m shown 0.30 m off).
        """
        control_correction = self.control_correction
        geometry = self.geometry
        obstacle = self.obstacle
        state = self.state
        from forklift_core.perception.known_obstacles import KnownRect

        stamp_ = float(obstacle.get("last_stamp", 0.0))
        applied_ = control_correction()
        obstacle["layer"].known = [KnownRect(
            (float(rect_xyyaw[0]), float(rect_xyyaw[1]), geometry.pallet_depth_m, geometry.pallet_width_m,
             float(rect_xyyaw[2])),
            fix_stamp_s=stamp_, r_fix_m=float(r_fix_m), rho_m=None, frame_correction=tuple(applied_))]
        state.setdefault("known_pallets", []).append(
            {"event": event, "time_s": stamp_, "rect": [float(v) for v in rect_xyyaw], "r_fix_m": float(r_fix_m)})

    def _return_in_tick(self) -> bool:
        """Plan D11: this return turnaround is planned in the tick -- its worker answers were dropped for a changed
        correction RETURN_CORRECTION_FALLBACK times in this mission's return (the way it ran before D11)."""
        options, ms = self.options, self.ms
        if not (options.return_turnaround and ms.phase == "return_home"):
            return False
        return self.return_correction_drops.get(ms.phase, 0) >= self.RETURN_CORRECTION_FALLBACK

    def return_turnaround_kwargs(self, frozen: bool = False) -> dict:
        """--return-turnaround: the plan_return_leg options for the return path the truck sets off
        with -- the first live plan on the grid, which runs after the SLAM release and the obstacle
        block's re-projection, so the arc check's snapshot and the plan's grid share one correction
        (the release replan itself is replaced by it and passes none; Codex implementation review
        2026-10-12 P2). Later return replans pass none. Each turnaround arc is checked on the drive
        permission's snapshot before it is compared: the planner's grid takes UNKNOWN cells as free,
        the permission does not enter them (Codex design review 2026-10-12)."""
        options = self.options
        grid_planning = self.options.grid_planning
        obstacle = self.obstacle
        slam = self.slam
        if not options.return_turnaround:
            return {}
        try:  # as grid_kwargs: the first plans run before the SLAM link exists
            slam_link_ = slam
        except NameError:
            slam_link_ = None
        if slam_link_ is not None and slam_link_.get("pending_release") is not None:
            return {}  # not before the release: the snapshot is re-projected after it

        def arc_check(poses):
            if not grid_planning:
                return None
            layer_ = obstacle["layer"]
            if getattr(layer_, "snapshot", None) is None:
                return "no_snapshot"
            # The start part verified as the permission's own walk, no known occupied cell on the whole
            # arc (ObstacleLayer.check_turnaround_arc; Codex implementation reviews 2026-10-12).
            return layer_.check_turnaround_arc(poses, current_pose=tuple(float(v) for v in poses[0]))

        # What the check runs with, without asking the layer anything (M-a1 replay plan 3.4): the grid switch and
        # the obstacle snapshot's version the arcs are checked on.
        arc_check.callback_spec = {"kind": "turnaround_arc", "grid_planning": bool(grid_planning),
                                   "obstacle_version": obstacle.get("version") if obstacle is not None else None}
        if frozen:
            # Plan D11: for the worker -- the permission and its snapshot copied now (the plan's grid is fixed now
            # too); no grid planning: no check, as the closure's None.
            checker = (obstacle["layer"].turnaround_arc_check(dict(arc_check.callback_spec)) if grid_planning
                       else None)
            return {"forward_turnaround": True, "turnaround_check": checker}

        return {"forward_turnaround": True, "turnaround_check": arc_check}

    def realign_active(self) -> bool:
        """Plan D8 S4c-3 stage 2: a realignment started and its re-capture not yet accepted."""
        state = self.state
        rec_ = (state.get("near_tracking") or {}).get("realign")
        return rec_ is not None and rec_.get("end") is None

    def realign_install(self, reason: str) -> None:
        """Plan D8 S4c-3 stage 2: every observe path installed during the realignment, by
        content and by its follower's copy, with the SLAM mode then; a path longer than
        REALIGN_MAX_LENGTH_M ends the run (no recovery reaches past it)."""
        near_tracking = self.options.near_tracking  # a runner module-level name
        require = self.hooks.require  # a runner module-level name
        initial_time = self.options.initial_time
        obstacle = self.obstacle
        paths = self.paths
        realign_active = self.realign_active
        slam = self.slam
        state = self.state
        trackers = self.trackers
        world = self.hooks.world()  # the runner's, read when called
        if not realign_active():
            return
        path_ = paths["observe"]
        poses_ = np.asarray(path_.poses, dtype=float)
        length_ = float(np.sum(np.hypot(*np.diff(poses_[:, :2], axis=0).T))) if len(poses_) > 1 else 0.0
        installs_ = state["near_tracking"]["realign"]["installs"]
        installs_.append({
            "n": len(installs_), "time_s": world.current_time - initial_time, "reason": reason,
            "slam_mode": slam["tracker"].mode, "length_m": length_, "poses": poses_.tolist(),
            "directions": np.asarray(path_.directions).tolist(),
            "curvatures_inv_m": np.asarray(path_.curvatures_inv_m).tolist(),
            "sha256": near_tracking.path_digest(path_.poses, path_.directions, path_.curvatures_inv_m),
            "tracker_sha256": near_tracking.path_digest(*trackers["observe"].path_arrays()),
        })
        if obstacle is not None:
            obstacle.setdefault("progress", {}).clear()  # the no-progress watch restarts on it
        require(length_ <= near_tracking.REALIGN_MAX_LENGTH_M + 1e-9, f"near_capture_realign_too_long:{length_:.3f}")

    def start_near_realign(self, now_s: float, attempt_: int) -> None:
        """Plan D8 S4c-3 stage 2: a near capture refused by its acceptance and by stage 1 --
        once per pickup -- releases SLAM, re-projects the grid, carries the estimates, keeps
        the refused capture apart (near_capture_refused, not near_capture_history) and stands
        to re-observe here; the next valid capture is a far one and the normal flow follows.
        No tracker exists yet: no retry event, no retry count, no episode closed."""
        record_json = self.hooks.record_json  # a runner module-level name
        core = self
        near = self.near
        realign_install = self.realign_install
        state = self.state
        transition = self.transition
        state["near_tracking"]["realigns"] = state["near_tracking"].get("realigns", 0) + 1
        state["near_capture"]["refused_attempt"] = attempt_
        if state.get("near_loose_pending") is not None:  # K1 2.2: before the capture record moves away
            self.near_loose_settle(now_s, "realign_refused", "start_near_realign")
        state.setdefault("near_capture_refused", []).append(json.loads(record_json(state.pop("near_capture"))))
        record_ = {"time_s": now_s, "refused_attempt": attempt_, "installs": [], "end": None}
        state["near_tracking"]["realign"] = record_
        record_.update(core.release_and_stand(now_s, "release_near_realign"))
        near["stand_record"] = "realign"
        realign_install("stand")
        transition("observe", now_s)

    def apply_tracker_profile(self) -> None:
        apply_tracker_profile_to(self.trackers, self.options.tracker_profile)

    def record_tracker_configs(self) -> None:
        record_tracker_configs_in(self.state, self.trackers)

    def build_near_tracker(self, now_s: float) -> None:
        """Plan D8 S4a ①: the D8c 3판 tracker from the near capture, in the SLAM hold that
        follows it -- the capture's observation, the control base it was placed with and
        t_before_capture_s. M-a1 slice 6e: the mission side (the hold and contract checks, the
        episode, the injection latch, the tracker's state and records); the runner builds the
        service -- NearFieldConfig and the detectors (near_tracker_config, reading the URDF),
        the tracker and its recording proxy (near_tracker_create) and the fork geometry
        (near_fork_geometry) -- in the order the closure did."""
        near_tracking = self.options.near_tracking  # a runner module-level name
        record_json = self.hooks.record_json  # a runner module-level name
        require = self.hooks.require  # a runner module-level name
        near, slam, state, pocket, trackers = self.near, self.slam, self.state, self.pocket, self.trackers
        start = near["start"]
        require(start is not None, "near_field_without_capture")
        require(slam is not None and slam["tracker"].mode == "holding", "near_field_without_hold")
        service = self.hooks.near_tracker_config()
        config, frame_geo = service.config, service.frame_geo
        # The followers as the measurement runs drove them (Codex S4a-1 2nd review P2):
        # their configs exist only once the mission is planned, so they are checked here,
        # standing at the near capture, before any near-field driving.
        tracker_problems = near_tracking.tracker_config_problems(
            near["terms"].condition.get("tracker_configs"), json.loads(record_json(state.get("tracker_configs")))
        )
        state["near_tracking"]["tracker_config_problems"] = tracker_problems
        require(not tracker_problems, "near_field_contract:" + "; ".join(tracker_problems))
        episode = self.hold_count()
        near["injection_closed"] = True  # Plan D8 S4c-1: no capture after this one is biased
        near["tracker"] = self.hooks.near_tracker_create(service, start, episode)
        blades_, corners_ = self.hooks.near_fork_geometry()
        near.update(episode=episode, fork_tip_x_m=frame_geo.fork_tip_x_m,
                    last_stamp=start["capture_stamp_s"], last_fed_stamp=None,
                    # Plan D8 S4a-2: the blades, the carriage front corners and the depth
                    # past which the carriage meets the face first.
                    blades=blades_, blade_y_max_m=max(max(abs(b_[2]), abs(b_[3])) for b_ in blades_),
                    corners=corners_,
                    carriage_limit_m=frame_geo.carriage_limit_m,
                    protect=None, stop_state=near_tracking.StopState(), arrival=None,
                    stale_waits={},
                    # Plan D8 S4b: the correction points, from the mission the near capture planned.
                    correction=near_tracking.CorrectionState(), first_target=pocket["planning_pickup"],
                    # Plan D8 S4c-2: an episode's execution latches start clean; its records
                    # (stop records, events, corrections, revisions, tick rows) accumulate.
                    mismatch=False, unbounded=False, path_revision=0)
        near.pop("handoff_missed", None)  # set only when a handoff is missed (plan 2026-10-28-near-front-range R2)
        near.setdefault("stop_events", [])
        near.pop("terminal_standing_since", None)
        near["history"].clear()
        state["near_tracking"]["start"] = {
            "built_s": now_s,
            "attempt": start["attempt"],
            "pose": list(start["pose"]),
            "aligned_s": start["aligned_s"],
            "capture_stamp_s": start["capture_stamp_s"],
            "episode": episode,
            "gate_front_x_m": config.handoff_start_front_x_m,
            "fork_tip_x_m": frame_geo.fork_tip_x_m,
            "observation": asdict(start["observation"]),
            # Plan D8 S4c-3: the paths the tracker starts on (path revision 0), by the followers'
            # own copies.
            "paths0": {name_: near_tracking.path_digest(*trackers[name_].path_arrays())
                       for name_ in ("approach", "insert", "extract")},
        }
        state["near_tracking"].setdefault("starts", []).append(state["near_tracking"]["start"])
        near["events"].append({"time_s": now_s, "event": "tracker_built", "episode": episode})
