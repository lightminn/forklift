"""The real truck's 50 Hz control loop (docs/design/2026-11-19-real-loop.md; contract
docs/design/2026-11-18-real-control-tick.md). No device here: the transport is injected (4c: a fake MCU only).

``RealSession`` is the minimal mission lifecycle (the Isaac ``LiveRuntime``'s: the console cycle, a mission's end
collected once, the results). ``RealLoop.cycle(now_ns)`` is one tick, in the contract's order: the head (STATEs,
the host, the AUTO permit, the output record, the watches, the console), SLAM and the preparation, the adoption and
the arming, the control (S10-A's branches only -- anything else latches before it acts), the output assembly, one
output branch (emergency DISARM -> S10 control stop -> an output wait -> the normal AUTO DRIVE) and the send.
"""

from __future__ import annotations

import collections
import contextlib
import copy
import dataclasses
import math
import numbers
import re
import secrets
import time
from collections import Counter, deque
from dataclasses import dataclass, field
from types import SimpleNamespace

import numpy as np

from forklift_core.hostclock import ELAPSED_SCALE, RATE_RHO_MAX, mcu_span_ms, mono_floor_ns
from forklift_core.live.loaded_stop import LoadedStopWatch, sent_of
from forklift_core.live import real_autonomy as ra
from forklift_core.live import real_case_a as rca
from forklift_core.live import real_slam_end
from forklift_core.live import stop_why
from forklift_core.live.link_rate import LinkRate
from forklift_core.live.real_hold import HoldAllowance
from forklift_core.live.real_layer import V_SCAN_SHARE_PLAIN, scan_motion_s
from forklift_core.safety.real_watch import current_skip
from forklift_core.live.odom_history import ENCODER_CUT, odom_entry, odometry_step
from forklift_core.live.output_book import Frame, OutputBook
from forklift_core.live.real_assembly import freeze_submit, known_request
from forklift_core.live.real_channels import send_boundary
from forklift_core.live.real_teleop import FromStand, counts_still, encoder_speed, real_auto_refusal
from forklift_core.live import recovery_record as rrec
from forklift_core.live.recovery_writer import RecoveryWriter
from forklift_core.localization.slam_pose import SlamPoseTracker, compose, invert
from forklift_core.localization.slam_real_scan import stood_through
from forklift_core.localization.start_reloc import base_from_rear, rear_from_base
from forklift_core.mcu_link.battery import battery_view
from forklift_core.mcu_link.build_policy import Client
from forklift_core.mcu_link.messages import FW_STOP_FAULTS, FaultFlag, Mode
from forklift_core.mission.commands import FINAL
from forklift_core.mission.insert_follow import face_from_rear
from forklift_core.plant.bringup import Sample
from forklift_core.plant.mcu_host import McuLinkHost
from forklift_core.perception.fork_height import PLACE_M
from forklift_core.plant.put_down import on_platform
from forklift_core.plant.real_vehicle import STEERING_BACKLASH_RAD, wheel_count_delta
from forklift_core.plant.steer_push import SteerPush, slew_start
from forklift_core.safety.arbiter import DEFERRED, Feedback, OperatorWait
from forklift_core.safety.truth_access import SafetySpeed

TICK_S = 1 / 50
# a decision's absolute life from its tick: the MCU's own cap. At 0.10 a cycle of 40 ms followed by a slow one left the board without
# a command 58 times in one round trip of the truck (2026-12-28 20:52), each a new ARM of 2-3 s. The stop it is planned with
# (obstacle_layer_real.yaml ``latency_s`` 0.30) and the travel of a silence (``cap_ms``) had the cap in them already
DRIVE_LIFE_S = 0.15
# U3b-2 (Codex round 2 P1): the truck as the eyes left it, from the used D5 confirmation to the first ARM written --
# odometry travel and heading, and the lift beyond the port's own still tolerance
D5_STILL_M = 0.01
D5_STILL_RAD = math.radians(0.5)
PARTS_TICK_S = 0.020  # a tick longer than this says in its row where its time went (``TickRecord.slow_parts``)
# the tick's own elapsed time before its first write: over this, a wait (design 3). 30 ms until 2026-12-28, 25 with the read below:
# 28 % of the truck's 28369 moving frames that night came later (p50 of its ticks 18 ms), at 40 ms 0.4 % do. What it bounds, the age
# of what the frame was decided on, is asked for at ``WRITE_MARGIN_S``, which moves with it
SLOW_TICK_S = 0.040
OWN_LATE_S = 0.030  # over this a STATE grown old in the tick is the tick's doing, not the link's: the truck stands armed
LATE_TICK_S = 0.060  # over this once: the driving truck stands and goes on; else the emergency branch
# the same for the start interval: the last command still lives. At 60 ms the truck's ordinary third 20 ms slot (60.1) was one,
# 178 stands of 0.5 s in that round trip
LATE_START_S = 0.085
LATE_HOLD_S = 0.130  # a zero-wheel frame still goes out this late in its tick, with a sample as old: it stops sooner than no frame
# this many start intervals over SLOW_START_S in a row: the truck stands (docs/plans/2026-12-17-short-stall-hold.md). One missed
# 20 ms start (40 ms) is none of them, however often: the truck, 2026-12-28 (op1), stood 0.5 s for every three and got nowhere
SLOW_STARTS = 3
SLOW_START_S = 0.065
MAX_STATES_PER_TICK = 64
EVIDENCE_READ_MAX_S = 0.005  # the first byte's evidence read must take no longer (its ages are judged at its start)
SAMPLES_KEPT = 128
# a silence of the STATEs carried over by the wheel counts (docs/validation/2026-12-24-counts-over-a-silence.md, from the truck's
# record of 2026-12-23): the longest roll after the drive duty went to zero over the speed it had, and the most the counts of a
# standing truck changed over 5 s
SILENCE_NS = 200_000_000
TICK_S = 0.02
ROLL_OUT_S = 0.069
COUNTS_STILL_M = 0.0003
DUTY_FALL_S2_PER_M = 0.09  # and what the board's falling duty (#1136, 5.0/s) adds, times the speed squared: over every row of its table
WRITE_MARGIN_S = SLOW_TICK_S + EVIDENCE_READ_MAX_S  # 5d (7.1 6): the latest write of a tick's DRIVE (core.WRITE_MARGIN_S)
# 6a (docs/design/2026-11-20-real-hil-6a.md 2): the last clock read is this much before the bound it is held to (the
# read-to-write latency, measured on the board day); a position-holding frame's sample at most this old, at the frame's
# making and again at its write; the axis watch's alarm thresholds over a holding span (provisional, S4)
WRITE_ALLOWANCE_S = 0.001
HOLD_SAMPLE_MAX_AGE_S = 0.080  # one 20 ms read period + link delay headroom 10 ms + W 45 ms + the 5 ms lookahead
WAIT_LIFT_RISE_M = 0.005
WAIT_STEER_MOVE_RAD = 0.02
# with the measured table: how far the wheels may turn in one stand. A turned steering lets go as the truck waits: the wheels by
# up to 0.042 rad in the 2751 stands of the truck's 2026-12-28, twice that here; a motor that goes on by itself passes it
WAIT_WHEELS_TURN_RAD = 0.08
HOLDING_KINDS = ("hold", "stop")
# the send's own lateness: the board's command runs out behind it; and the tilt watch's samples missing for a moment
WHEELS_STAND = "wheels_stand"  # both wheels asked to turn and neither did (docs/plans/2026-12-30-both-wheels-stand.md)
# one cycle of the board came too late to read the encoders over it, the wheels turning (docs/plans/2026-12-30-board-late-while-driving.md)
BOARD_LATE = "board_late"
# with the SLAM's correction held (the insertion, the last way before a put) no scan gives the lost step back: at most this much of
# it. The truck's own board starts anew after 54 ms at the latest, 13 mm at 0.25 m/s; the shallowest pallet leaves 20 mm
LOST_HELD_M = 0.02
LET_GO = ("tick_late", "measurement_stale", "evidence_slow", "imu_late", WHEELS_STAND, BOARD_LATE)
KEPT_FOR = ("loop_slow", "computer_too_slow", "layer_latency_exceeded", "layer:missing", "moved_in_silence", WHEELS_STAND)  # did not pass in time: the mission is kept for a person
REVOKED_FOR_GOOD = ("arm_gen_changed", "boot_changed", "build_refused", "steering_invalid")  # not a want of commands
ARM_REFUSED = tuple(f"rejected: {r}" for r in (  # by the board's state; its others (a stale echo, still stopping) pass by themselves
    "latched", "estop_active", "driver_not_ready", "sensor_invalid", "wrong_build", "estop_unwired"))
LOOP_SLOW = "wait:loop_slow"  # the truck stands for the program's slow ticks (docs/plans/2026-12-17-short-stall-hold.md)
OPERATOR_LOST = "wait:operator_lost"  # the lost operator is waited for, armed and standing (plan 2026-12-17)
# after the operator's wait, no raise back here: the stage's own ramp takes the forks to their height, or (insert) the
# forks are in the pocket and a raised pick's lost height is that stage's own failure
NO_LIFT_BACK = ("raise_pick", "insert", "lift", "lower", "settle")
LOWERING = ("lower", "settle")
OWNER_LOST = "send:recovery_owner_lost"  # the recovery guard's not_owner as the gate's ① (P4b §1-3 ⓑ)


def recovery_verdict(reason: str, *, kind: str, booked_kind: str | None, booked_speed: float | None,
                     continuing: bool) -> tuple | None:
    """The durable recovery record's send guard result for one piece as the gate's (reason, class), or None to pass
    (docs/design/2026-12-04-p4b-executor-wiring.md §1-3 ⓑ, ⓔ). ``not_owner`` is ① whatever the frame; a continuation
    refused or busy is not written (the gate's ``link_stuck``); a first piece busy stays queued (``keep``, judged again --
    a normal clash with the run's own record write must not become a DISARM); a first piece refused by its record:
    S10's stop drops (its DISARM follows), a hold or a zero DRIVE (it may carry a lift target) is ①, a moving DRIVE
    waits, an ARM or the host's arming zero takes the ARM wait rule (①)."""
    if reason == "ok":
        return None
    if reason == "not_owner":
        return OWNER_LOST, "alarm"
    if continuing:
        return ("recovery_busy" if reason == "busy" else str(reason)), "wait"
    if reason == "busy":
        return "recovery_busy", "keep"
    if booked_kind == "stop":
        return "recovery_refused", "drop"
    if booked_kind == "hold" or (booked_kind == "drive" and float(booked_speed or 0.0) == 0.0):
        return "send:recovery_refused", "alarm"
    if kind == "ARM" or booked_kind is None:
        return "arm_wait:wait:recovery_record", "alarm"
    return "wait:recovery_record", "wait"


WAY_POINTS = 200  # real_status.path: the most points of the way shown
SAME_HOME_M, SAME_HOME_RAD = 0.15, math.radians(5.0)  # a start pressed this near the last job's ends at that one
RECORD_CLOSE_SHOWN_NS = 1_000_000_000  # P4b-2b-3 (§2 item 10): a close this long shows as pending on real_status


def _close_reason(err) -> str:
    """P4b-2b-3 (§2 item 10): the record close's failure as the console's final answer."""
    if isinstance(err, rrec.LockTimeout):
        return "record_close_busy"
    if isinstance(err, rrec.RecordUncertain):
        return "record_close_uncertain"
    if isinstance(err, rrec.RecordWriteError):
        return "record_close_failed"
    if isinstance(err, rrec.NotOwner):
        return "record_close_owner_lost"
    if isinstance(err, rrec.StaleRecovery):
        return "record_close_boot_changed" if str(err) == "boot_changed" else "record_close_stale"
    return "record_close_failed"


def _ranked(judged: tuple, reason: str, **frame) -> tuple:
    """The gate's own judgement ranked with the guard's result (§1-3): ⓐ the gate's alarm, ⓑ ``not_owner``, ⓒ the
    gate's keep, ⓓ its cancel / drop / wait, ⓔ the guard's other results on a frame the gate passed."""
    if judged[1] == "alarm":
        return judged
    if reason == "not_owner":
        return OWNER_LOST, "alarm"
    if judged[0] is not None and not (judged[1] == "retry" and reason not in ("ok", "busy")):
        return judged  # (row 10: the record's own refusal of an ARM is no passing failure)
    return recovery_verdict(reason, **frame) or (None, None)  # the book's position-holding frames (a wait's control stop and holds, S10's stop)
# 5c-2 (docs/design/2026-11-19-real-safety-wiring.md 6): relocalization
RELOCALIZE_WAIT_S = 3.0  # an attempt's limit from its acceptance (provisional)
# PR 7 design 6.1, 2: a declaration on a source with seed end states waits for its seed's end state (the executor's 20 s
# seed limit) and commits within 0.5 s after it -- one limit from the acceptance (provisional)
SEED_WAIT_S = 20.0
DECLARE_COMMIT_S = 0.5
START_TOL_M = 0.10  # the registered start's tolerance (provisional)
# C's relook moves (docs/design/2026-12-22-c-relook-mission-path.md 2.4-2.6, docs/plans/2026-12-23-c-near-read.md 3):
# straight moves, forward to where the lens reads, then one back; 5 s standing with the move shown before it is submitted
RELOOK_MOVES = 2  # forward; and one back
RELOOK_STEP_M = 0.10  # back, once, from a stand as near as the lens should be or the way there lets it
RELOOK_STAND_LOOKS = 2  # where nothing is read and no nearer stand is left: looks more from there before that step
RELOOK_SHUT_S = 30.0  # something before the openings or the blades is looked at again from the same stand this long (provisional)
RELOOK_HIDDEN_S = 60.0  # one press: with the pallet hidden whole for so long on end it is one not read, no more a thing before it
RELOOK_LOWS = 8  # of the looks at a thing waited for, so many last ones' low points are kept
RELOOK_CLEAR = 2  # clear looks on end after which what an earlier one saw there is gone
RELOOK_WAIT_S = 5.0
SCAN_SPEED_OVER = 1.1  # a scan's own speed is taken this much over what was read or commanded (lead 2026-12-25)
# the lens' place C reads from: sure at 0.52 and 0.66 m on the truck, not at 0.83 (2026-12-23); 0.70-0.75 not measured yet
RELOOK_LENS_M = 0.68
RELOOK_LEAST_M = 0.03  # less than this to gain is no move
# a read from afar, however few its frames, may be this wrong and no more where the way is judged by it (plan
# 2026-12-23-c-near-read 3; the largest seen: 32 mm at 0.83 m)
RELOOK_FALSE_M, RELOOK_FALSE_RAD = 0.10, math.radians(5.0)
RELOOK_TIP_KEEP_M = 0.10  # nor the fork tip nearer the face than this
RELOOK_SURFACE_KEEP_M = 0.15  # nor, where nothing was read, nearer the nearest surface the depth shows (lead 2026-12-25)
RELOOK_SURFACE_LOOK_M = 0.45  # of the lane past the tips is looked over: the floor just past them is not in the picture
RELOOK_HANDOFF_S = 30.0  # after a move, the new handoff and its C within this or the person
RELOOK_WAY_TAKEN = "prepare:known:approach:straight_collision"  # the planner's word on a straight move with something in its way
RELOOK_ENDS = ("done", "failed", "cancelled", "recovery_required")
# one press (docs/plans/2026-12-25-one-press-camera.md): refusals that pass by themselves, asked again for up to
# RELOOK_HANDOFF_S; how long a way drawn anew at each try is asked for; the reads an insert needs, as the round tool's
GO_WAITS = ("not_still", "slam_stale", "recognition_busy", "still_changed", "armed", "not_stopped",
            "no_feedback:rear_axle_speed", "real_rearm_refused", "record_closing",
            "not_ready:operator_start:unconfirmed")
# and what the readiness says of a map, a scan, the layer or the board's word not in yet: the same check, asked again. 0.2 s of
# a late map called the person (mock, 2026-12-29; docs/plans/2026-12-29-asked-again-after-a-refusal.md)
GO_WAITS_FOR = tuple(f"not_ready:{k}:" for k in ("wait", "slam", "snapshot", "layer", "link"))
# a look that ended with nothing said of the pallet: its stand not shown, no frame in time, a gap in the frames, an exception
# the page away for a moment
LOOK_LOST = ("stop_ended", "stop_changed", "frames_short", "camera_changed", "worker_failed", "lease_changed")
GO_WAY_S = 120.0
# the approach's own ends the way is drawn anew after, from where it stopped; until GO_WAY_S goes by with the truck no
# GO_NEARER_M nearer. Read out of line at its stand, it comes up again to where the camera had the pallet, until GO_WAYS
# ways left no more room beside the blades (by GO_ROOMIER_M) than the best before them: a way that helped is not counted
GO_STOPS = ("cusp_off_tolerance", "b_off_path", "mid_leg_stall", "cross_track_off")
GO_NEARER_M = 0.05
GO_PERSONS = frozenset({"real:stop", "real:console_disarm", "real:signal"})  # an approach the person ended: nobody is called
GO_WAYS = 2
GO_ROOMIER_M = 0.002
GO_SAME_M, GO_SAME_RAD = 0.05, math.radians(3.0)  # reads this near one another are of the pallet standing where it stood
GO_BACK_ROOM_M = 0.03  # farther back than a way there needs: where a short straight ends
GO_IN_LINE = (None, "far", "off", "not_planned")  # what the insert's own plan is left to
GO_VOTES = 2
# the way in ended before the forks went in, something seen where they would go: come up again and read anew, this often
GO_BLOCKED = "blade_way_blocked"
# or before it moved, no way in from where it read the pallet: the same (docs/plans/2026-12-31-way-in-without-a-way.md)
GO_NO_WAY = re.compile(r"prepare:known:(blocked_by_pallet:[^:]*:)?(approach|insert):")
# the insert ended with the tips still before the pallet, the camera having the blades end at a leg: lined up again, as often as
# it takes; after two of them the approach's last straight is this much longer (docs/plans/2026-12-29-lines-up-again.md)
GO_ASIDE, GO_ASIDES_NEAR, GO_FARTHER_M = "insert_aside", 2, 0.30
# a start too close to the pallet with no way to its stand (docs/plans/2026-12-27-too-close-read-first.md)
READ_HALF_RAD = math.radians(38.0)  # both ends of the face this near the lens' axis are in the depth picture (0.82 of the way ahead)
TURNS_S = 60.0  # a way of short turns is looked for this long at most, once the pallet was read from near: 18 to 24 s for the first
# with something 1 m behind and the pallet 45 cm aside (laptop, mock h3_d_100's request), 8 s had none
START_TOL_RAD = math.radians(5.0)


def _view_poses(poses, directions, spacing_m: float) -> list:
    """Refusal bundle 2 (plan 4): a stage's poses as ``[x, y, dir]`` thinned to ``spacing_m`` -- the first and last
    sample, every gear change and both ends of each direction run are kept, so a reverse piece shorter than the
    spacing still shows. ``dir`` of sample i is the piece i-1 -> i's (``directions[0]`` a copy)."""
    n = len(poses)
    if n == 0:
        return []
    dirs = [1] * n if directions is None else [int(directions[min(i, len(directions) - 1)]) for i in range(n)]
    keep = {0, n - 1}
    for i in range(1, n):
        if dirs[i] != dirs[i - 1]:
            keep.update((i - 1, i))
    out, last, acc = [], None, 0.0
    for i in range(n):
        x, y = float(poses[i][0]), float(poses[i][1])
        if last is not None:
            acc += math.hypot(x - last[0], y - last[1])
        last = (x, y)
        if i in keep or acc >= spacing_m:
            out.append([round(x, 4), round(y, 4), dirs[i]])
            acc = 0.0
    return out
DECLARED_SPEED_MPS = 0.06  # the slam-bypass / declared-start cap (provisional, S10 speed approval)


def real_host(cfg, *, initial_seq: int | None = None, client: Client = Client.REAL, **kw) -> McuLinkHost:
    """The executor's host: the real client unless the run says HIL (6a-2b design 10.1: the HIL board's ARM is refused
    to Client.REAL), its first seq random unless given (4c design: a new executor's frames are never mistaken for an
    earlier one's by seq; the teleop bridge does the same)."""
    seq = secrets.randbelow(0x10000) if initial_seq is None else int(initial_seq)
    return McuLinkHost(cfg, client=Client(client), initial_seq=seq, **kw)


def motion_allowed(transport) -> bool:
    """The device block (4c design 5): ARM and every DRIVE (the normal one, the host's zero after ARM, the wait frame,
    S10's stop frame) go out only on a transport that declares itself the internal fake MCU (``fake_mcu is True``);
    any other transport -- an operating serial link included -- passes the DISARM only. The real MCU's AUTO opens
    with PR 5 and S10's preconditions. 6a (design 1): or a transport that verified an output-locked HIL board
    (``hil_plant is True``, the loop TTY transport's own check of every STATE of the current boot). The operating
    unlock (docs/plans/2026-11-26-real-operating-assembly.md 2.1): or the real link's own permission
    (``real_operating is True``: granted after the operating preconditions held, revoked on a loss, a boot or build
    change) -- every other send check stays."""
    return (getattr(transport, "fake_mcu", False) is True or getattr(transport, "hil_plant", False) is True
            or getattr(transport, "real_operating", False) is True)


# The ARM's longest wait on a frame the read pool's fallback reads in this process (one Jetson frame took up to
# about 8 s on 2026-12-07); past it the mission ends as cancelled "parent_read_hold" (Codex GIL round 3 P2-2)
PARENT_READ_HOLD_S = 30.0
# row 10 (plan 2026-12-17-start-retry): before any ARM byte went out, a passing failure of the start is tried again
# standing, this long from the first one (the limit of the other hold at the same place)
START_RETRY_S = PARENT_READ_HOLD_S
SLAM_OLD = "slam:stale"  # the readiness's name for a pose reply past SLAM_MAX_AGE_S
START_PASSING = ("not_still", "outstanding", SLAM_OLD)  # the pre-ARM refusals a standing truck passes by itself
IMU_PASSING = ("imu_wait_expired", "not_still", "imu_no_baseline", "imu_not_still", "imu_backlog", "imu_generation",
               "imu_baseline_unsteady")  # (the truck touched as it starts)
# no baseline for the tilt watch because its samples are missing: standing so long for them (one takes 0.05 s of them),
# the start goes on without the watch, as before there was one, told and recorded (lead 2026-12-28)
IMU_ABSENT, IMU_WAIT_S = ("imu_no_baseline", "imu_wait_expired", "imu_backlog", "imu_generation"), 5.0
# plan 2026-12-10-rate-guard-autonomy-observe D3 (lead 2026-12-10): a mission submitted before the MCU clock rate is
# verified waits at its ARM for the verdict; past this the mission ends with the reason (about b / rho of baseline:
# 10-40 s on the real link)
RATE_HOLD_S = 90.0
SNAPSHOT_WAIT = "wait:snapshot_installing"
ROLL_ON_S = 0.07  # a snapshot wait this short (about three ticks) never stands the truck: ``_roll_on``


@dataclass
class TickRecord:
    t: float
    start_interval_s: float | None
    branch: str = ""  # emergency | s10 | wait | auto | none
    reason: str | None = None
    seqs: list = field(default_factory=list)
    phase: str | None = None
    permit: str | None = None
    elapsed_s: float | None = None  # the tick's own time before its first write
    notes: list = field(default_factory=list)  # 6a: what the tick skipped (wait_frame_skipped:<why>)
    stop_decided_ns: int | None = None  # 6a-2b (design 10.7): when the tick body first decided a stop or a wait
    steer: dict | None = None  # with the measured play table: this tick's steering (``_steer_row``)
    parts_ms: dict | None = None  # of a slow tick (``slow_parts``)
    marks: list = field(default_factory=list)  # where its time went: (the part just ended, the clock)

    def mark(self, part: str) -> None:
        self.marks.append((part, time.perf_counter_ns()))

    def slow_parts(self, over_s: float) -> dict | None:
        """Milliseconds by part of a tick longer than ``over_s``, and how much of it this thread ran (``cpu``: far less
        than their sum, the computer was busy with something else). None: a tick in time."""
        (_, began), (_, ended) = self.marks[0], self.marks[-1]
        if ended - began <= over_s * 1e9:
            return None
        out: dict = {}
        for (_, a), (part, b) in zip(self.marks, self.marks[1:], strict=False):
            out[part] = round(out.get(part, 0.0) + (b - a) / 1e6, 2)
        return out


class RealSession:
    """The console cycle and a mission's end (the Isaac ``LiveRuntime``'s minimum)."""

    def __init__(self, core, link) -> None:
        self.core, self.link = core, link
        self.results: list = []
        self._ended_id = None
        # 6a (design 5): this tick's apply records once made (None: not yet), and whether link.begin was entered
        self.last_records: list | None = None
        self.began = False
        # a mission collection that raised (6a impl rounds 2-5): not retried part-way (its steps are not idempotent);
        # the run refuses new missions until the executor restarts (the stopping side)
        self.collect_failed: str | None = None

    def tick_start(self, t: float, now_mono: float, feedback, context_kwargs: dict, collect=None,
                   submit_check=None, submit_first=None, submit_own=None) -> tuple:
        """``link.begin`` -> collect -> ``commands.apply`` -> collect (design 2.1 5): a mission the head ended (a latch
        in ``permit.tick``) is collected before the apply could clear its final status. ``submit_check(queue)``: the
        operating run's judgement of this batch's submit itself (unlock U3b-1) -- read after ``link.begin`` took the
        console's requests in, it refuses through the batch's ``submit_refusal`` (the commands' first submit is the
        only one a batch can accept; the commands themselves are not changed)."""
        from forklift_core.mission.commands import Context

        self.began = True  # before the call: a begin that raises part-way has taken requests in (6a design 5)
        stop_kind = self.link.begin(now_mono, feedback)
        if collect is not None:
            collect()
        queued = list(getattr(self.core.commands, "_queue", ()))  # read only (U3b-1)
        has_submit = any(getattr(c, "kind", None) == "submit" for c in queued)
        first = submit_first(queued) if submit_first is not None and has_submit else None
        own = submit_own(queued) if submit_own is not None and has_submit and first is None else None
        if first is not None:
            # 10b plan 3.4: a recognition registration's submit is classified before any other refusal of its batch
            context_kwargs = {**context_kwargs, "submit_refusal": first}
        elif own is not None:
            # c-relook: the loop's own submit meets its own readiness (the relook record for the operator's check),
            # then the operating run's judgement as any submit
            refusal = own[0]
            if refusal is None and submit_check is not None:
                refusal = submit_check(queued)
            context_kwargs = {**context_kwargs, "submit_refusal": refusal}
        elif submit_check is not None and context_kwargs.get("submit_refusal") is None and has_submit:
            context_kwargs = {**context_kwargs, "submit_refusal": submit_check(queued)}
        records = self.core.commands.apply(t, Context(stop_kind=stop_kind, **context_kwargs))
        self.last_records = records  # kept before the second collect (a failing collect leaves them settled)
        if collect is not None:
            collect()
        return stop_kind, records

    def tick_end(self, now_mono: float, records: list, safety: dict, candidate: tuple, drive: dict | None):
        return self.link.end(now_mono, records, safety, candidate, drive)

    def ended_unclaimed(self) -> bool:
        cmds = self.core.commands
        return cmds.status in FINAL and cmds.mission_id is not None and cmds.mission_id != self._ended_id

    def end_mission(self, t: float, *, lift_m: float | None, release_allowed, bypassed=None) -> dict | None:
        """Collect the mission the commands ended, once: the lift held at its measured place, the jobs dropped, the
        open stops closed, the clock taken, the end reset (the loop's release decision passed), the result kept."""
        core, cmds = self.core, self.core.commands
        mission_id, mission = cmds.mission_id, cmds.mission
        if mission_id is None or mission_id == self._ended_id:
            return None
        self._ended_id = mission_id
        clock = None
        try:
            if lift_m is not None:
                core.ms.lift_command = float(lift_m)
            core.abandon_jobs(t)
            cmds.close_open(t)
            if cmds.end_logged_for != mission_id:
                cmds.note_end(t, cmds.end_reason)
            clock = cmds.take_clock()
            records = core.end_reset(t, release_allowed=release_allowed) or {}
        except Exception as exc:
            # 6a impl rounds 2-5: kept as collected with the failure; the caller's emergency latches, and no new
            # mission runs on a half-reset core until the executor restarts
            self.collect_failed = f"{type(exc).__name__}:{exc}"
            self.results.append({"mission_id": mission_id, "outcome": cmds.status, "reason": cmds.end_reason,
                                 "ended_s": float(t), "pallet_id": None if mission is None else mission.pallet_id,
                                 "destination_id": None if mission is None else mission.destination_id,
                                 "clock": clock, "collect_failed": self.collect_failed,
                                 **({} if bypassed is None else {"bypassed": list(bypassed)}),
                                 **_excluded(bypassed)})
            raise
        entry = {"mission_id": mission_id, "outcome": cmds.status, "reason": cmds.end_reason, "ended_s": float(t),
                 "pallet_id": None if mission is None else mission.pallet_id,
                 "destination_id": None if mission is None else mission.destination_id, "clock": clock,
                 **({} if bypassed is None else {"bypassed": list(bypassed)}), **_excluded(bypassed)}
        swing_ = core.swing_creep_summary(mission_id) if hasattr(core, "swing_creep_summary") else None
        if swing_ is not None:
            entry["swing_creep"] = swing_  # docs/plans/2026-12-18-swing-creep.md: the legs halved, given back
        presteer_ = core.cusp_presteer_summary(mission_id) if hasattr(core, "cusp_presteer_summary") else None
        if presteer_ is not None:
            entry["cusp_presteer"] = presteer_  # docs/plans/2026-12-19-cusp-presteer.md: the legs stood, their ends
        releases_ = (records.get("state") or {}).get("cusp_releases") if isinstance(records, dict) else None
        if releases_:
            entry["cusp_releases"] = list(releases_)  # real cusp continue: the mission's release decisions
        state_ = (records.get("state") or {}) if isinstance(records, dict) else {}
        for key_ in ("lift_target_residual", "lift_accepted", "a_mission", "b_over_speed"):  # refusal bundle 4 (r5 P2-3), A's warning
            if state_.get(key_):
                entry[key_] = state_[key_]
        stops_ = (records.get("state") or {}).get("stop_replans") if isinstance(records, dict) else None
        if stops_:
            entry["stop_replans"] = list(stops_)  # PR-b 4+0: the mission's stop replans (asked, taken, timed out)
        tries_ = (records.get("state") or {}).get("live_leg_tries") if isinstance(records, dict) else None
        if tries_:
            entry["live_leg_tries"] = list(tries_)  # mock day 30125: the live legs whose near try failed too
        ahead_ = (records.get("state") or {}).get("carry_ahead") if isinstance(records, dict) else None
        if ahead_:
            entry["carry_ahead"] = dict(ahead_)  # the carry planned as the forks went in, and whether it was taken
        back_ = (records.get("state") or {}).get("return_ahead") if isinstance(records, dict) else None
        if back_:
            entry["return_ahead"] = dict(back_)  # the way back planned on the way, and whether it was taken
        blocked_ = (records.get("state") or {}).get("blocked_replans") if isinstance(records, dict) else None
        if blocked_:
            entry["blocked_replans"] = list(blocked_)  # 8.1 follow-up D6: the mission's blocked replans
        b_rec = (records.get("state") or {}).get("b_approach") if isinstance(records, dict) else None
        if b_rec is not None:
            entry["b_approach"] = b_rec  # 10b-2 (round 3 P3): the B record in its mission's result
        c_rec = (records.get("state") or {}).get("c_mission") if isinstance(records, dict) else None
        if c_rec is not None:
            entry["c_mission"] = c_rec  # 10b-3b (Codex 3b-1 impl r2 P3): C's warnings and times in its result
        self.results.append(entry)
        return entry


def _excluded(bypassed) -> dict:
    """A mission run with the F1 start block bypassed counts in neither the F1 nor the validation figures (lead #623
    decision 2, 7c-2b): marked on its result entry, and the runner's counts leave it out."""
    return {"excluded_counts": ["f1", "validation"]} if bypassed is not None and "f1" in bypassed else {}


def mission_done(results) -> bool:
    """The full transport's success (transport plan PR-a 8): the session's last mission ended ``done`` with
    ``complete`` and its collection held (a ``collect_failed`` entry is no success). PR-c2 C6: B's
    ``approach_only_done`` is no end -- the session stays open for C, and after a transport it changes nothing (map
    placement D8: a run goes on to the next pallet)."""
    rows = [r for r in results if r.get("reason") != "approach_only_done" or r.get("collect_failed")]
    return (bool(rows) and rows[-1].get("outcome") == "done" and rows[-1].get("reason") == "complete"
            and not rows[-1].get("collect_failed"))


def mission_counts(results) -> dict:
    """The session's missions for the F1 and validation figures: all, those counted, those left out (f1 bypassed)."""
    rows = list(results)
    out = [r for r in rows if "f1" in (r.get("excluded_counts") or [])]
    return {"all": len(rows), "counted": len(rows) - len(out), "excluded_f1": len(out)}


# real safety wiring design 5 (5c-1): the checks the operator may bypass for the session, and the names refused
BYPASSABLE = ra.READY_BYPASSABLE + ("imu", "watch_current", "watch_wheel", "start_pose",  # start_pose: 5c-2 (6, 7)
                                    "d5_pocket",  # 5d (7.2)
                                    "f1")  # PR 7 design 6.1, 7 (7c-2b, lead #623 decision 2): the F1 start block
NOT_BYPASSABLE = ("stop", "disarm", "lease", "rearm", "link", "measurement_stale", "link_stuck", "layer_worker",
                  "obstacle_layer", "overspeed", "loop_slow", "worker", "baseline", "core",
                  "relocalize",  # relocalize: the declaration's session mark is no toggle (5c-2, 7b)
                  "wait_axis_moved")  # 6a: the axis watch over a holding span (design 2, lead decision A')

# PR-c2 (Ay-1, Cx-P2-5): on the full transport, the operating preconditions' scope -- C5 covers the start to the
# insert corridor, C11 the test pallet, its mass and the lift, C13 the unloaded braking
PRECONDITION_SCOPE = {"C5": "start_to_insert_corridor", "C11": "test_pallet_mass_lift", "C13": "unloaded_braking"}

# the operating REAL run's checks that are not bypassable there although they are elsewhere (unlock U3a, plan 2.5:
# with no deadline judged a late layer drives on old evidence -- a stopping-side protection)
OPERATING_NOT_BYPASSABLE = ("layer_timing",)

# the layer watchdog's ends: the latch at once (a wait is "layer_overdue"); scan_generation_changed: the operating
# run's scan evidence boundary (U3a)
LAYER_ENDS = ("layer_latency_exceeded", "layer_first_map_missing", "layer_worker_dead", "scan_source_lost", "scan_generation_changed")
SCANS_AWAY = ("layer_latency_exceeded", "scan_source_lost", "scan_generation_changed")  # they may come back by themselves


def _evidence(reply) -> tuple:
    """PR 7 design 6.1, 0: a reply's first-beam evidence interval [Flo, Fhi] (core seconds); a source without one (the
    synthetic and Isaac ones) has Flo = Fhi = its order stamp."""
    stamp = float(reply.stamp_s)
    lo, hi = getattr(reply, "evidence_lo_s", None), getattr(reply, "evidence_hi_s", None)
    return (stamp if lo is None else float(lo)), (stamp if hi is None else float(hi))


def _imu_int(v):
    return None if isinstance(v, bool) or not isinstance(v, numbers.Integral) else int(v)


def _imu_item(item):
    """``(gen, lo, hi, accel)`` from a source's sample -- ``(stamp, accel)`` is the point ``lo == hi`` with no
    generation --, or ``hi`` None when its times are not integers or it has neither shape (PR 7 design 5). A source
    that has generations sends its point samples as ``(gen, t, t, accel)`` too: a 2-tuple among them reads as a
    generation change (a lost watch while armed)."""
    try:
        if len(item) == 2:
            stamp, accel = item
            t = _imu_int(stamp)
            return None, t, t, accel
        gen, lo, hi, accel = item
    except (TypeError, ValueError):
        return None, None, None, None
    lo, hi = _imu_int(lo), _imu_int(hi)
    if lo is None or hi is None or (gen is not None and _imu_int(gen) is None):
        return None, None, None, None
    return gen, lo, hi, accel


# 10b-3b-2 (Codex 3b-2 r1 P1): the steering axis's response error past its targets -- unmeasured until S4, so a nominal
# value with the warning ``steer_response_nominal`` (the size of the presteer tolerance, vehicle.yaml)
STEER_RESPONSE_NOMINAL_RAD = 0.02
# 10b-3b-3 (lead 2026-12-06, R7): how many times the same C registration is retried after a hold expiry before the
# insert; past it the operator goes back to B
C_HOLD_RETRIES = 2

# the stages the lift moves in without its encoder, and the only way it goes there (+1 up, -1 down)
TIMED_LIFT_WAY = {"raise_pick": 1, "lift": 1, "lower": -1, "settle": -1, "recover_lower": -1}


def lift_of(loop, state):
    """The fork height at ``state``: the encoder's, or without it the one estimated from the drive time
    (``loop.timed_lift``, docs/plans/2026-12-17-lift-by-drive-time.md 4)."""
    tl = getattr(loop, "timed_lift", None)
    return state.lift_m if tl is None else tl.of(state)


GAP_REPORT_US = 1_000_000  # how long the board repeats one gap (firmware DRIVE_PART_REPORT_HOLD_MS)


class RealLoop:
    def __init__(self, *, core, session: RealSession, permit, port, host, link, channels, transport, params,
                 odometry, kinematics, max_speed_mps: float, start_ns: int, slam_source, evidence: ra.Evidence,
                 base_scenario, wait_pose, delay_s: float = 0.0, steering_ok=None, record=None,
                 depth_source=None, watches=None, clock=None, operator_start=None, real_layer=None,
                 delay_bound=None, state_delay_s: float = 0.03, v_scan_mps: float | None = None,
                 kappa_max_inv_m: float = 0.0, pallet_size=None, imu_source=None, start_rear=None,
                 rear_offset_m: float | None = None, declared_speed_mps: float = DECLARED_SPEED_MPS,
                 scan_feed=None, events=None, operating: bool = False, scan_events=None,
                 imu_unqualified: bool = False, d5_region=None, recognition=None, recovery_writer=None,
                 rate_rho: float = RATE_RHO_MAX) -> None:
        self.core, self.session, self.permit, self.port, self.host = core, session, permit, port, host
        # P4b-2 (design 2026-12-04-p4b-executor-wiring §2 items 8, 9, 11): the durable record's wiring, inert
        # without a claim (``transport.ownership``); made at the first claim when not given
        self.recovery_writer = recovery_writer
        self.recovery_ids: dict = {}  # the core's field recovery id -> the record's recovery id
        self._record_own = None  # the claim the restore was judged for
        self._insert_record = None  # this claim's insert record: mission_id, job, state (pending|durable|failed)
        self._frame_mission: dict = {}  # seq -> the mission a loop frame was queued for (Codex round 1 P2-3)
        self._press_seqs: set = set()  # the booked frames that carry a press of the lift without its encoder
        self._frame_motion: dict = {}  # seq -> (purpose, speed, lift) of a loop frame (PR-b 1 withdraw guard)
        self._closes: dict = {}  # P4b-2b-3: (claim, record id) -> the close under way (job, core id, accepted at)
        self.close_results: list = []  # P4b-2b-3b: every close's answer in order ({recovery_id, reason})
        # the operating REAL run (unlock U3a, named by the assembly -- not inferred from the client, which the 4c rigs
        # share): its non-bypassable checks, its scan source's events judged at the tick head before any install, and
        # an IMU that did not qualify (C7: no watch, no source; readiness refuses imu:unqualified until bypassed)
        self.operating, self.scan_events = bool(operating), scan_events
        self.imu_unqualified = bool(imu_unqualified) and self.operating
        self.scan_boundaries = 0
        # U3b-1 (plan 2.2, 2.4): the run's single deadline and stop flag (the run sets them), the run-time margins,
        # and S10-A's approved placement (case A); whether this mission's insert moves now (a resume is the first
        # moving frame after a zero one)
        self.run_deadline_ns: int | None = None
        # map placement D8: the arbiter's stops counted at a mission's clean end; the same later: nobody pressed STOP since
        self._clean_end_stops: int | None = None
        # the D5 bypass a raised pick's start turned on: None, "set", then "used" by its mission -- it goes with it
        self._raised_bypass: str | None = None
        self._withdraw_lift_low = None  # the withdraw off a support whose forks did not come back up
        self._not_still: list = []  # what the last still judgement lacked (an operator check's dropped row names it)
        self._checks_told = 0  # the core's operator_checks rows already in the record
        self.run_ends_ns: int | None = None  # the planned end, also while a mission puts the deadline off (status)
        self.run_stopping = None
        self.mission_time_budget_s = rca.MISSION_TIME_BUDGET_S
        self.mission_budget_of = None  # (pallet pose, drop pose) -> that budget for what is placed now (the assembly's)
        self.insert_time_min_s = rca.INSERT_TIME_MIN_S
        self.check_pallet_pose = None
        # map placement (docs/plans/2026-12-17-map-placement.md): the assembly's real_placement.MapPlacement, or None
        self.placement = None
        # U3c (plan 2.9): the assembly's passed preconditions and the load the pallet confirmation's sixth line shows
        # ({lift_target_m, test_pallet, pallet_mass_kg} from the record the assembly judged) -- the run sets them
        self.preconditions_passed: tuple = ()
        # refusal bundle 2 (plan 2.2): the assembly's warnings ({precondition, file, key, line, applied}), shown on the
        # preconditions panel as ``warned`` and warned once at the run's start
        self.precondition_warnings: list = []
        # #27: the start's D435i reset, what stayed silent and what that turned off (camera, IMU face, recognition)
        # -- set by the operating CLI before the session; shown first among the preconditions, never a block
        self.camera_notice: dict | None = None
        self.raised_lift = None  # 17-a: the run's frozen real_lift_plan.RealLift (None or no plan: a floor job)
        self.operator_load: dict | None = None
        self._insert_moving = False
        self._zero_judged = False
        self.scan_refusal = None  # () -> the scan source's newest refusal reason (the run sets it; plan 2.5 console)
        # 6a-2b (design 10): the run's scan feed after the tick's STATE (None: the rig feeds before cycle), a source's
        # fatal error (set by the run's source guard or here; the run ends on it), the closing state (DISARM only,
        # no source called) with the DISARMs written in it, an event sink for the run's record (never blocks)
        self.scan_feed, self.events = scan_feed, events
        self.fatal_source: str | None = None
        self._fatal_exc = None  # refusal bundle 1 (plan 2.6): the first fatal cause's exception, for its class
        # refusal bundle 1 (plan 2.4): the SLAM stale wait while driving -- its timer (mission id, epoch, first stale
        # instant, absolute deadline) and this tick's choice of a closed pose read
        self._stale_wait: dict | None = None
        self._stale_read = False
        self._steer_wanted: float | None = None  # this tick's path curvature, once the tracker gave it
        self._steer_told: tuple | None = None  # the motor angles this tick's permission was asked with
        self._push_t = 0.0  # the tick the permission is asked in
        self._pushed = 0.0  # what this tick's DRIVE adds to the slewed angle for a motor that stops short
        self._processed_rx_ns: int | None = None  # the receipt bound of the newest processed reply passed this epoch
        self._stale_tick_ns: int | None = None  # the tick a wait ended in: that tick's collection still sees it open
        self._restored_open = False  # a field recovery restored from an open record of an earlier claim
        self.closing = False
        self.closing_started_ns: int | None = None
        self.closing_disarms: list = []  # (boot, seq, written_ns) of each DISARM written whole while closing
        self.closing_confirmed_ns: int | None = None
        self.link, self.channels, self.transport, self.params = link, channels, transport, params
        # a connection change that is not the lease holder's holds no write back (lead 2026-12-17)
        channels.lease_client = lambda: None if link.a.lease is None else link.a.lease.client_id
        link.a.operator_may_wait = self._operator_may_wait
        self._operator_row: dict | None = None  # the open ``operator_wait`` row
        self._operator_wait_t: float | None = None  # the tick before of the stand for the operator
        self._lift_back: dict | None = None  # the height held before that wait, and since when it is taken up again
        self.odometry, self.kin, self.max_speed_mps = odometry, kinematics, float(max_speed_mps)
        self.start_ns, self.slam_source, self.evidence = int(start_ns), slam_source, evidence
        self.base_scenario, self.wait_pose = base_scenario, wait_pose
        # docs/plans/2026-12-25-operating-start-place.md: the place on the map a person has to say (None: known), where they
        # wrote it for the next start (``leave_place``, the CLI's), and where the truck stood at their press of the start
        self.start_choice: dict | None = None
        self.leave_place = None
        self._press_rear: tuple | None = None
        self.home_pressed: tuple | None = None  # the last started job's
        self.delay_s = delay_s
        self.steering_ok = steering_ok or (lambda q: kinematics.cfg.steering.curvature(q) is not None)
        self.record = record or (lambda rec: None)
        self.book = OutputBook()
        self.samples: deque = deque(maxlen=SAMPLES_KEPT)
        self.from_stand = FromStand(params)  # which way the wheels turned since the truck stood, for the core's permission
        core.from_stand = self._from_stand
        self.odom_pose = tuple(float(v) for v in getattr(odometry, "pose", (0.0, 0.0, 0.0)))
        self.odom_travel = 0.0  # the raw odometry's path length (both directions), for the layer's verified distance
        self._travel_ticked = 0.0  # the path length the layer was last told about
        self._break_open = False  # a same-boot odometry break has asked its relocalization (once per break)
        self._ever_continuous = False  # the start's own first reference is not a break of anything
        self._odom_good = False  # the newest STATE did not break the odometry
        self._resession = False  # a reboot seen: the session check runs again once the permit is off or latched
        self.odom_continuous = False
        self.speed = SafetySpeed(0.0, 0.0, (1, -1), valid=False)
        self.still_since_ns: int | None = None
        self.frozen = None
        self.adopted_for = None  # the mission id the ARM was asked for
        self.waiting = None  # the output wait's own target (steering, lift) while one lasts
        # ``_roll_on``: (the speed commanded before it, since ns) of a wait whose every tick waited for the snapshot
        # alone -- this tick's, and the one the last tick left
        self._snapshot_wait: tuple | None = None
        self._rolling: tuple | None = None
        self._snapshot_only = True  # nothing else holds the truck this tick
        self._s10_stopping = False
        self.last_start_ns: int | None = None
        self.slow_starts = 0
        self._sent_late = False  # the last tick was too late to move (``_own_late``)
        self._slow_times: collections.deque = collections.deque()  # when the starts were slow in a row, the window's
        self._late_lift: tuple | None = None  # (since when the obstacle map is late, the lift measured then)
        self._slow_at: dict[int, tuple] = {}  # each of those times: the mission, its phase, the path driven
        self._slow_hold: dict | None = None  # the hold open on the newest of them: its ``slow_hold`` row
        self._lift_seen, self._lift_was = None, None  # the measured lift at this tick's and the last tick's start
        self._let_go: dict | None = None  # the board let go and the mission stands for the new ARM
        self.serial = 0
        self.steering_command = None
        self.records: list = []
        self.depth_source = depth_source  # frames(now_ns) -> [frame(stamp_s, depth, mission_gen, phase, correction)]
        # (t, rear, continuous, speed bound, lift) per tick: a depth frame's own pose and motion at its acquisition
        self.pose_history: deque = deque(maxlen=64)
        self._wait_started_s = None  # the current D5 still-frame wait's start (core seconds)
        host._on_state_cb = self._on_state  # noqa: SLF001 -- every STATE the host accepts, once
        # PR 7 7r (plan 2-3): the replay run's anchor -- called once with the receipt of the first STATE whose delay
        # bound is finite -- and the HIL check's round (raised at each loss and boot change the HIL transport shows;
        # an attempt completes only on the round it began in, with the check held)
        self.on_first_bounded_state = None
        self.anchor_rx_ns: int | None = None
        self._hil_client = getattr(host, "client", None) is Client.HIL
        self.hil_check_round = 0
        self._hil_seen = None
        self.operator_start = operator_start  # the operator's physical check, one submit only (4b design 2, 13)
        # 5a (docs/design/2026-11-19-real-safety-wiring.md 1-3): the real obstacle layer, the delay bound for the
        # STATEs' measurement intervals, the raw odometry history the layer places scans on
        self.real_layer = real_layer
        # 10b-3a-ii: the grid the C region's raster margin is drawn for -- (GridConfig, the largest LiDAR offset from
        # the rear axle) of the real layer; None: a C registration refuses c_region_unknown
        self.c_grid = None if real_layer is None or getattr(real_layer, "grid_config", None) is None else (
            real_layer.grid_config, max((math.hypot(float(m[0][0]), float(m[0][1]))
                                         for m in getattr(real_layer, "sensors", {}).values()), default=0.0))
        if real_layer is not None:
            real_layer.defer_submit = True  # placements at the tick head, the computation after this tick's track()
        self.delay_bound = delay_bound
        # the MCU clock-rate guard on the delay bound's anchors (plan 2026-12-10-rate-guard-autonomy-observe D1): the
        # readiness's link reason and, on a strict bound, the drift allowance; none without a bound (the CPU rigs)
        self.rate = None if delay_bound is None else LinkRate(delay_bound, rate_rho)
        self._rate_out_edge = False  # an out-of-range verdict found in this tick's receive: latched before permit.tick
        self._rate_hold: tuple | None = None  # (mission_id, since ns): a submitted mission's ARM waiting for the verdict
        self._start_retry: dict | None = None  # the start's passing failure: mission_id, since_ns, why, tries
        self._withdraw_arm: str | None = None  # this send's ARM refused before its first byte for such a failure
        self._rate_wait = None  # the work-clock wait the hold opened (the commands' list entry), None when none
        self._rate_seen = None if self.rate is None else self.rate.guard.verdict
        # the console hub's hand-over gate (plan 2026-12-10-console-hub 3; ``set_handover``): a hub-started run holds
        # its session DISARM and its ARM until this connection saw the truck stand -- the ARM through the same hold
        self.handover = None
        self.state_delay_s = float(state_delay_s)
        self.v_scan_mps = (V_SCAN_SHARE_PLAIN * float(max_speed_mps)) if v_scan_mps is None else float(v_scan_mps)
        self.kappa_max = float(kappa_max_inv_m)
        # U3b-2: pose -> the D5 bypass region on the assembly's own geometry (RealHooks.bypass_region, the one source
        # the confirmation and the mission's bypass check share); None: no D5 confirmation on this run
        self.d5_region = d5_region
        self.pallet_size = pallet_size  # (depth, width) of the S10-A pallet (s10a.yaml): the planning grid's split
        self.odom_history: deque = deque(maxlen=256)  # (lo_s, hi_s, pose, continuous, included, speed_ok, yaw_ok, speed, yaw rate)
        self._arm_wait = None  # the ARM's open wait (the commands' list entry), None when none
        self.hold_allowance = HoldAllowance(ra.HOLD_MAX_M)  # transport plan PR-a 5: the hold's limit over the extract
        self._layer_asked = None  # the last (mission gen, path id, loaded) a refresh was asked for
        self._planning_gen = None  # the correction generation the planning request used (design 1.2, round 3 P2-3)
        # the watches as build_watches assembled them, whole (5b, safety wiring design 4: the policy travels with
        # the watches -- no SafetyWatch alone without its IMU policy); None: off (the 4c and 5a rigs)
        safety, imu_watch, imu_policy = (None, None, None) if watches is None else (
            watches.safety, watches.imu, watches.imu_policy)
        if watches is not None and imu_policy not in ("required", "none"):
            raise ValueError(f"imu_policy {imu_policy!r}")
        if self.imu_unqualified:
            imu_watch, imu_source = None, None  # nothing judged from a source that did not qualify (plan 2.7)
        elif imu_policy == "required" and (imu_watch is None or imu_source is None):
            raise ValueError("imu_required")
        if (imu_watch is None) != (imu_source is None):
            raise ValueError("imu_watch and imu_source go together")
        self.watch = safety  # the real safety watch (currents and wheels, design 3)
        # docs/validation/2026-12-22-low-speed-start/README.md: how the real wheels start (wheel_start.WheelStart) -- the
        # start's least speed, and the wheel watch and the stall windows once both turned. The run sets it; None: as before
        self.wheel_start = None
        # docs/plans/2026-12-30-slow-wheel-goes-on.md: a wheel turning the way asked a little off its speed is told, not the run's end.
        # The operating run sets it
        self.wheel_off_goes_on = False
        self._start_raised_ns: int | None = None  # the tick whose DRIVE went out at the start's speed
        self.imu_watch, self.imu_source, self.imu_policy = imu_watch, imu_source, imu_policy
        # the raw gyro for the record (``ImuSource.keep_gyro``), judged by nothing: the run sets it, qualified or not
        self.gyro_source = None
        self._gyro_on, self._gyro_ns = False, 0
        self.held_heading = None  # (``localization.held_heading.HeldHeading``) the heading over B's hold and the insert by that gyro
        self._gyro_rows: list = []  # its samples taken since the record's last batch
        self.imu_backlog = False  # the last IMU read reached its per-call cap (6a-2b design 10.7)
        self.imu_gen_unknown = False  # the last read could not ask the source's generation (PR 7 design 5)
        self.imu_off: str | None = None  # why the truck goes without the tilt watch, until a stand has a baseline again
        self._imu_absent = None  # (mission id, since ns): standing for the samples of a baseline
        self._imu_wait_until: dict = {}  # mission id -> the baseline's wait deadline (host ns), set once
        self._watch_rx: int | None = None
        # the host monotonic clock the tick's own elapsed time is read on before the first write (design 3); the
        # tests' fake clock passes the tick's instant
        self.clock = clock or time.monotonic_ns
        self._console_disarm = False
        self._odom_broken = False  # a continuity break among this tick's STATEs
        self._board_late: float | None = None  # a cycle of the board among them that came this late (s), the wheels turning
        self._carried = None  # the longest-rolled silence the counts were carried over among them
        self._wheel_stuck = 0  # the board's ENCODER_STUCK bits in this tick's breaks
        self._stuck_told = False  # those bits are of a stand of both wheels: the counts went on, no motion is lost
        self._wheels_stood: dict | None = None  # the stands of both wheels at this place: their count, the way driven at it
        # PR 7 design 6.1, 2 (7c-1b-2a): raised at every odometry break, reboot and device loss, never lowered -- the
        # real SLAM source compares it with a seed's own, since a break clears the history it would otherwise read
        self.odom_gen = 0
        # (odometry history entry) -> None, called with every entry as it is made: the real SLAM source judges a
        # seed's stillness, continuity and inclusion on every one, not only those a poll still finds in the history
        # (Codex 7c-1b-2a rounds 3-4)
        self.odom_listeners: list = []
        # real play PR-2b: called with every STATE after its odometry step (the HIL run's wheel-side truth)
        self.state_listeners: list = []
        # 5c-1 (design 5): the session's bypass set (applied at a tick head; this tick's copy judges), the operator's
        # answers by serial (the first only), the last refusal told on real_status
        self.bypass: set = set()
        self._bypass_epoch = link.a.session_epoch
        self._bypass_pending: list = []
        self._tick_bypass: frozenset = frozenset()
        self.operator_answers: dict = {}
        self._self_told: tuple | None = None  # (request serial, its answer): judged once
        self._self_again: set = set()  # the stages whose lift was pressed on once already
        self.self_check_rows: list = []
        self.last_refusal = None
        self.bypass_events: list = []
        if getattr(link.a.config, "real_requests", False):
            link.a.real_request = self._real_request
            link.a.real_rejected = self._real_rejected  # the arbiter's own refusals of them too (r5 P3-2)
        # a person's press lets the board's fault go (docs/plans/2026-12-25-clear-fault-operating.md): asked for this tick,
        # then the newest one queued: (its time, its seq)
        self._clear_asked = False
        self._clear_sent: tuple | None = None
        self._fault_held, self._stops_seen = False, 0  # the board's fault and the stops as of the last tick
        if getattr(link.a.config, "fault_clear_requests", False):
            link.a.fault_clear_request = self._fault_clear_request
        self._rebooted = False  # a boot change seen (not the first boot)
        self._disconnects = host.disconnects  # the host's device losses seen so far
        self._last_seen = None  # the newest STATE's (boot, MCU time)
        self._gap_from: tuple[int, int] | None = None  # (boot, MCU time) a gap report began at with the wheels standing
        self._lift_before = None  # the lift target before this tick's ramp
        self._written_now: list = []
        self._written_all: list = []
        self._in_transmit = False
        self._motion_mcu_until: int | None = None  # the latest MCU time a movable frame may act to (its boot's clock)
        # 17-a (Codex plan r2 P1-1): the latest MCU time a frame moving the wheels may act to -- the stand-and-lift's
        # wheel stand counts STATEs after it (a lift step is no wheel motion); and where the stand restarts
        self._wheel_mcu_until: int | None = None
        self._until_before: tuple | None = None  # (the last movable frame, both as they were before it)
        self._raise_from_us: int | None = None
        self._raise_reset = True
        self._watch_trip: str | None = None  # the safety watch's trip on a STATE of this tick
        self._binding: dict = {}  # seq -> (lease id, arbiter control generation) a loop frame was decided under
        # 6a (design 2): the clock value the last judgement compared (passed to the write), each position-holding
        # frame's sample acquisition (host ns), the wait frames made this tick, the axis watch and its trip, the
        # per-STATE delay bounds by (boot, MCU time), the watch's judging instants (the HIL bound's evidence)
        self._judged_ns: int | None = None
        self._arm_binding: tuple | None = None  # (lease id, control generation) the ARM was asked under (6a)
        self._kept: set = set()  # seqs of ARMs / arming zeros sent back to the queue once (re-judged on echo windows)
        self._cancel_arm: str | None = None  # an arming exchange to give up after this send (6a)
        self._lost_seen = False  # the transport's device loss handled once (6a-2a)
        self._hold_acq: dict = {}
        self._wait_frames_tick = 0
        self._axis: dict | None = None
        self._stand: dict | None = None  # the steering's account over a whole stand: its waits and the zero-wheel DRIVEs between
        self._axis_trip: str | None = None
        self._axis_turned = False  # that steering trip turned the wheels too, by more than a steering let go does
        self.axis_slips: deque = deque(maxlen=64)  # the motor moving in its play while the truck stood
        self._sample_delay: dict = {}
        self.axis_watch_times: deque = deque(maxlen=1024)
        # (clock ns, reason) of each stop the permit decides -- a latch or a DISARM, the loop's or its own -- taken at
        # the transition, before anything is queued or sent (6a impl rounds 1-4: the axis watch's last gap ends here)
        self.disarm_decisions: deque = deque(maxlen=256)
        permit.on_stop = self._on_stop_decided
        self._cause = None  # 6a-2b (impl round 5): this tick's latest latching evidence (instant, reason)
        self._tick_ns = None
        self._steer_of: dict = {}  # seq -> the steering command a loop frame carries (the next slew's start once written)
        link.a.on_disarm = self._on_console_disarm  # AUTO has no arbiter `armed` to drop: the loop's ① (design 2.1 4)
        # 5c-2 (design 6): relocalization. The registered start (rear axle, map) and the rear-axle offset (base_link ->
        # rear) come from the S10-A config and the chassis model; None only in rigs built without them
        self.start_rear = None if start_rear is None else tuple(float(v) for v in start_rear)
        self.rear_offset_m = None if rear_offset_m is None else float(rear_offset_m)
        self.run_id: str | None = None  # the executor's run id (set by tools/real_autonomy.py; Codex round 4 P3)
        self.declared_speed_mps = float(declared_speed_mps)
        tracker_ = (core.slam or {}).get("tracker") if core.slam is not None else None
        if isinstance(tracker_, SlamPoseTracker) and abs(float(tracker_.max_age_s) - ra.SLAM_MAX_AGE_S) > 1e-12:
            raise ValueError("tracker_max_age")  # the freshness evidence and the tracker's age limit are one value (2b)
        # a source with the epoch contract (relocalize / seed / request_processed): the loop filters its replies and
        # builds the SLAM freshness evidence itself (design 6, 4); the older rigs' sources keep their behaviour
        self._epoch_mode = callable(getattr(slam_source, "relocalize", None))
        self.epoch, self.t_epoch = 0, -math.inf
        self._last_stamp = None  # the newest reply stamp passed to the core (the tracker's time order)
        self._last_scan = None  # the newest scan id passed in this epoch
        self.provenance = None  # (epoch, attempt, scan id, stamp) of the reply the applied correction came from
        self._fresh_ns = None  # the newest real processed reply of this epoch (first beam, host ns)
        # U3a: no reply whose evidence began before the operating run's last scan evidence boundary refreshes it
        # (core seconds; a late reply of the old generation never vouches for the new one -- Codex U3a round 1 P2)
        self._evidence_floor_s = float("-inf")
        self.reloc_dropped: Counter = Counter()
        self.reloc_gen = None  # the relocalization generation the loop opened
        self._reloc_reset_due = False  # the tracker's and the core's reset, after the mission is over
        self.attempt: dict | None = None
        self._attempt_serial = 0
        self.relocalize_status = {"generation": None, "attempt": None, "kind": None, "state": "idle", "reason": None,
                                  "start_pose_m": None, "start_pose_deg": None}
        self.declared_epoch = None  # the session epoch carrying a declaration's mark (7b)
        self.stand_since_ns: int | None = None  # the MCU sample stand, no SLAM term (design 6, 3)
        # transport plan PR-a 3: the cusp stall being stood out (its first zero frame written, the stand after it)
        self._cusp_wait: dict | None = None
        # 3b-1 (docs/design/2026-12-22-b-stop-replan-late-hold.md 2.10): B off its path, held as one stop until a new
        # approach tracker or the mission's end
        self._b_off_stop: dict | None = None
        self._cusp_obstacle = False  # this tick's obstacle-side stand, read by the cusp release (follow-up r1 P2-1)
        self._stop_clock: list | None = None  # PR-b 4+0: the plan wait a monitor stop opened (the work clock stands)
        self._followed_ns: int | None = None  # PR-b 4+0: the tick whose follow ran (a stall withdrawn only on it)
        # the user's 2026-12-05 rule: accuracy shortfalls are a warning (a record row, the last few on the status)
        self.warnings: list = []
        self._warned: set = set()
        # #23: how many warnings passed the dedup, per (mission, kind, phase) -- the status keeps only the last few rows
        # of all kinds, so a count shown or judged on is kept here
        self.warn_counts: dict = {}
        self.end_snapshot: dict | None = None  # #23 C3: the run's end as the core stood when a clean end was found
        self._loaded_stop = LoadedStopWatch()  # C2b: the loaded stop record (record only)
        self._fork_driven: deque = deque(maxlen=1000)  # (ns, the way the lift was driven by then), to set a camera's frame beside
        self.timed_lift = None  # TimedLift: the lift without its encoder; None or not active: STATE's own lift_m
        self.battery_volts_of = None  # (state) -> volts for its speed, None without a battery scale
        self.battery_scale = None  # the same scale, for the console's battery
        self._way_shown = (None, None)  # the tracker real_status.path was made of, and that path
        self.inside_free = None  # PR-c1 C5: the inside-body gate (InsideFreeGate) the loop feeds, None without one
        self._ls_trigger = self._ls_leg_end = False
        self._moved_for = None  # the mission whose first moving DRIVE has been written whole (design 6, 6)
        # U3b-2: (mission id, odometry pose, lift) when the D5 confirmation was used, and the mission whose first ARM
        # has been written; between the two the truck must not move (Codex round 2 P1)
        self._d5_base = None
        self._d5_armed_for = None
        self._d5_moved_for = None  # the mission a STATE showed moved within that span (latched)
        self._stop_fault_for = None  # the mission a STATE showed a stop fault in while it was armed, cleared since or not
        self._arm_from: tuple | None = None  # (boot, arm generation) the newest ARM was asked at
        self._start_since: dict | None = None  # the start made again: mission_id, ns of its first loss (START_RETRY_S)
        self._register_serial = 0  # every pallet registration on this run (Codex round 2 P2-1: same pose, same rev)
        # U3c (Codex round 1 P1-2): the bypass region of the newest registration, shown before the eyes check it
        self._register_region: dict | None = None
        # 10b-1 (plan 2-4): the still-observation path, None when the run has recognition off (nothing of it runs).
        # Bundle 3 (plan docs/plans/2026-12-05-recognition-attempt.md 1): a run given a recognition Setup registers B
        # -- an operating one too, its feed on (#758) -- with the warning evidence_pending (10b-4's evidence not yet
        # in); the B/C missions run since 10b-2/3 (real_recognition.C_MISSION_OPEN) and recognition_cases_approved()
        # stays False
        self.recognition = None
        self.fork_look = None if recognition is None else getattr(recognition, "fork_look", None)  # ``_fork_look_tick``
        # the read pool's fallback in this process (real_recognition_feed.ParentReadGate; None: no pool): published
        # each tick, and the ARM held while a frame is read here (2026-12-07 Jetson, Codex GIL rounds 1-2 P2)
        self.parent_read_gate = None
        self._latch_disarm_seen = False  # a DISARMED seen since the permit last left OFF / LATCHED
        self._parent_hold_since_ns: int | None = None  # the ARM held on a frame read here since
        if recognition is not None:
            from forklift_core.live.real_recognition import Recognition

            self.recognition = Recognition(recognition, session=f"run-{int(start_ns)}", approved=True,
                                           emit=self._emit, evidence_pending=bool(operating))
            self.recognition.c_preflight = self._c_region_why  # 10b-3a-ii: a C row shows the region check too
            self.recognition.openings_apart = self._relook_open()  # C goes near to read: plan 2026-12-23-c-near-read 4
            # Codex 10b-1 round 1 P1-1: a submit is classified by the origin it was sent under, before it is queued
            link.a.submit_admit = self._submit_admit
            # c-relook 2.4: a due relook move is judged and submitted after the cycle's console requests
            link.a.before_context = self._relook_due
        # U3c (Codex round 2 P1): every still span (standing, continuous odometry, fresh SLAM) gets a number; the
        # pallet confirmation names the span its six lines were ticked in, so a move in between voids them
        self._still_serial = 0
        # its start on the D5-confirmation run: the odometry pose, the lift and the relocalization state -- a span
        # ends when they move past the eyes' tolerance however slowly (Codex round 3 P1) or a relocalization opens or
        # closes (round 3 P2), so the next span gets a new number
        self._span_base: dict | None = None
        # the span of the confirmation a submit used: its range keeps growing on every STATE until the mission's
        # first ARM is written (Codex round 5 P2-2: the eyes' tolerance is from what they saw, not from the submit)
        self._d5_used_span: dict | None = None
        self._rear_now = None  # this tick's control rear pose (the transmit gate's start comparison)
        # refusal bundle 2 (docs/plans/2026-12-07-refusal-bundle2-start-placement.md): the A submit's judged rear
        # (warned after the apply, on the accepted mission), the start residuals judged at a write (warned once that
        # frame is written whole), the figures of a frame the gate refused on the plan start, the adopted approach's
        # first pose and the console's view of the adopted path
        self._submit_rear = None
        self._start_figs: dict = {}
        self._gate_figs: dict | None = None
        self._plan_start_rear = None
        self.case_a_view: dict | None = None
        self.case_a_no_room: dict | None = None  # the last start refused for no way back: {need_m, push_m, pallets}
        self._prepare: dict | None = None  # the preparation under way: its mission, start, dropped plans, last row
        self._case_a_paths: tuple = ()
        self._reverse_notice: list | None = None  # [mission id, since ns: its reversing approach on the channel]
        self._view_sent = None
        self._c_first_write = None  # 10b-3b-2: the mission whose first C insert piece's byte went out after its check
        self._c_first_pend = None  # that piece judged, its byte not yet out: {mission_id, seq, lw_before}
        self._b_held = None  # an approach held for its speed of a moment alone: when and where
        self._c_slow = None  # an insert over its fit by its speed alone: since when, the last hold and where
        self._c_way = None  # the look at the blades' way before this mission's insert (``_c_way_before_insert``)
        # 10b-3b-3 (R7, Codex plan r1 P2-2): the running C's hold expiry before the insert, wherever it was found
        # (the transition, the recognition write gate, the readiness, the SLAM pose read) -- the end is classified
        # by it; and the retry record's still span (every STATE, as the B handoff's)
        self._c_hold_seen = None
        self._hold_warned: set = set()  # refusal bundle 1 (plan 2.3): holds already warned
        self._hold_seen = self._allowance_seen = None
        self._c_retry_span: dict | None = None
        # 10b-2 (plan decision 2): a B/C mission's first moving DRIVE until a STATE proves it applied, the per-write
        # refusal latched for its mission, and the B end kept until the DISARM and the hold release (the handoff)
        self._first_drive: dict | None = None
        self._fd_pending: dict | None = None  # the first moving frame passed by the gate, its first byte not yet out
        self._rec_checked = False  # the last gate piece ran the recognition identity check (final_check again)
        self._rec_write_latch: tuple | None = None
        self._b_done: dict | None = None
        # docs/design/2026-12-22-c-relook-mission-path.md (``real_c_relook``): per B registration, the observations
        # handled and the relooks taken; the newest outcome for the console
        self._relook: dict | None = None
        self.relook_last: dict | None = None
        # 10b-3a (Codex impl round 1 P2-3): the published handoff's own span, noted on every STATE as the observation
        # span is (``_span_note``): the MCU stand and the odometry since B's settled end, no SLAM term
        self._handoff_span: dict | None = None
        self.reloc_events: list = []
        self._disarms_taken = 0
        # PR 7 design 6.1, 2: the session's manual-only latch (a declaration completed on a `not_localized` seed) --
        # kept to the session's end; the three start boundaries read it with the slam bypass each judgement
        self.manual_only: dict | None = None
        # PR 7 design 6.1, 7 (7c-2b): every seed of the session (loop-made, never the console's or a reply's) and the
        # F1 start block judged when a generation closes -- one-way to the session's end
        self.seed_log: list = []
        self.f1_block: dict | None = None
        self._f1_epoch = link.a.session_epoch
        self._mission_bypass: set = set()
        if hasattr(link.a, "start_gate"):
            link.a.start_gate = self._start_gate
        if self._epoch_mode:
            src_ = evidence.slam

            def slam_(n):
                s_ = src_(n)
                return ra.SlamView(s_.mode, self._fresh_ns, s_.hold_travel_m, s_.hold_mission_gen, s_.hold_limit_m)

            self.evidence = dataclasses.replace(evidence, slam=slam_)

    # --- 5c-1: the real console requests, the bypass, real_status (design 5) --------------------------------------
    def _ready(self, now_ns: int, stage: str, observed_ns: int | None = None):
        ev, tick_ns = self.evidence, getattr(self, "_tick_ns", None)
        if stage == "drive" and tick_ns is not None and self._own_late(int(tick_ns), int(now_ns)):
            # the STATE this tick began on is old by the tick's own time alone: nothing moves on it, the zero may go out
            ev = dataclasses.replace(ev, link_reason=lambda n: self.evidence.link_reason(tick_ns),
                                     measurement=lambda n: self.evidence.measurement(tick_ns))
        why = ra.auto_ready_refusal(now_ns, stage, ev, bypass=self._tick_bypass,
                                    slam_wait=self._stale_wait_eligible if stage == "drive" else None)
        if why is None and stage == "drive" and self._stale_read and self._stale_wait_eligible():
            # the tracker's received stamp aged past the limit before the readiness's first-beam evidence did: this
            # tick's pose was read as the wait's, so its output is the wait frame too
            why = "wait:slam_stale"
        if why is None and stage == "drive" and self._stale_read and self._start_standing():
            # the same before the ARM, and after a silence of the scans whose answer is not yet a new one (Codex
            # 2026-12-17): no ARM is asked or written on it -- the start's retry waits
            why = SLAM_OLD
        if why == "wait:slam_stale":
            # plan 2.4: the wait's timer from where it is first met (the write boundary's observed instant there)
            self._stale_wait_note(int(now_ns if observed_ns is None else observed_ns))
            if self._lift_needs_no_pose(now_ns):
                # the rest of the readiness as with a fresh answer: anything else that waits or latches still does
                fresh = dataclasses.replace(ev, slam=lambda n: dataclasses.replace(
                    self.evidence.slam(n), pose_reply_ns=n))
                why = ra.auto_ready_refusal(now_ns, stage, fresh, bypass=self._tick_bypass)
        if stage == "drive" and self._awaits_scans() and (why is None or why == SLAM_OLD or why.startswith(("layer:", "wait:"))):
            why = self.NEW_SCANS  # nothing is asked, adopted or armed on what was seen before the break
        if stage == "drive" and not ra.latches(why):
            # P4b-2 §2 item 9 (None without a claim): a failed record latches ahead of an ordinary wait (Codex
            # P4b-2b-2 round 1 P2-2); its own wait only when nothing else is in the way
            record_ = self._record_refusal()
            if ra.latches(record_) or why is None:
                why = record_ or why
        if why is not None and str(why).endswith("slam:hold_too_long"):
            self._hold_expired("readiness", why)
        if why is not None and ra.latches(why):
            # 6a-2b (impl round 4): a latching reason with the instant its evidence was judged at
            self._emit({"t": "cause", "ns": int(now_ns), "why": why, "where": "ready"})
            self._cause = (int(now_ns), why)
        return why

    def _inserting(self) -> bool:
        """The running mission's own ``insert``: until it is adopted, the phase is still the one the last mission ended in."""
        core = self.core
        return core.ms.phase == "insert" and core.commands.status in self.MISSION_ACTIVE \
            and core.commands.adopted_id == core.commands.mission_id

    def _recovery_tick(self, now_ns: int, t: float) -> None:
        """P4b-2 (design §2 items 8, 9, 11), at the tick head; nothing without a claim. A new claim whose record was
        open (or missing or broken: open unconfirmed) restores the core's field recovery. The mission entering
        ``insert`` asks the writer thread for its durable record (once per mission and claim). A finished write is
        read here; the field recovery S10's lifted end opens keeps that record (paired, not closed)."""
        own = getattr(self.transport, "ownership", None)
        if own is None:
            return
        core = self.core
        if own is not self._record_own:
            self._record_own, self._insert_record = own, None  # a record a former claim opened never passes here
            held = own.record
            if held is not None and held.status == "open" and held.recovery_id is not None:
                opened = held.opened or {}
                cid = core.restore_field_recovery(t, mission_id=opened.get("mission_id"),
                                                  pallet_id=opened.get("pallet_id"))
                self._restored_open = True
                self.recovery_ids[cid] = held.recovery_id
                self._emit({"t": "recovery_record", "event": "restored", "recovery_id": held.recovery_id,
                            "field_recovery": cid})
        if self.recovery_writer is None:
            self.recovery_writer = RecoveryWriter()
        cmds, ir = core.commands, self._insert_record
        if (self._inserting() and core.field_recovery is None
                and (ir is None or ir["mission_id"] != cmds.mission_id)):  # a restored recovery holds the wheels
            mission = cmds.mission
            state = self.host.state
            context = {"mission_id": cmds.mission_id, "pallet_id": None if mission is None else mission.pallet_id,
                       "phase": "insert",
                       "pose": None if self._rear_now is None else [float(v) for v in self._rear_now],
                       "boot_id": None if state is None else int(state.boot_id)}
            ir = self._insert_record = {"mission_id": cmds.mission_id, "job": None, "state": "pending",
                                        "recovery_id": None, "error": None}
            ir["job"] = self.recovery_writer.submit(
                "open_insert", lambda own=own, context=context: own.open_record("insert", context=context))
        self._poll_writer(t)
        self._pair_recovery()

    def poll_recovery(self, now_ns: int, in_time=None) -> None:
        """P4b-2b-3b: the end path's wait for a close under way, outside a tick -- the board's STATEs taken first (a
        new boot or a loss moves the transport's last boot or revocation, which the close's check reads right before
        its rename; Codex round 1 P1), then the writer's finished jobs -- only while ``in_time()`` still holds after
        the receive (an answer first read past the end path's deadline is unresolved; round 2 P2-2)."""
        try:
            self.transport.receive(self.host, now_ns, limit=MAX_STATES_PER_TICK)
        except Exception:  # noqa: BLE001 -- a lost device is the transport's own record, which the close's check reads
            pass
        if in_time is not None and not in_time():
            return
        if self.recovery_writer is not None:
            self._poll_writer(self._t(now_ns))

    def insert_record_settled(self) -> bool | None:
        """Whether this claim's insert record is closed (map placement D8: a run goes on only then); None while its close
        is under way."""
        ir = self._insert_record
        if ir is not None and ir["state"] == "closed":
            return True
        return None if ir is not None and ir["recovery_id"] in self.closes_under_way() else False

    def closes_under_way(self) -> list:
        """The record ids of the closes not answered yet (P4b-2b-3b)."""
        return [c["rid"] for c in self._closes.values()]

    def _poll_writer(self, t: float) -> None:
        for job, kind, value, error in self.recovery_writer.poll():
            if kind == "close_record":
                self._close_result(job, error, t)
                continue
            ir = self._insert_record
            if kind != "open_insert" or ir is None or ir["job"] != job:
                continue  # a former claim's or mission's write: its answer changes nothing now
            if error is None:
                ir["state"], ir["recovery_id"] = "durable", str(value)
                if ir.get("out"):
                    self._withdrawn_close(int(self.clock()), ir["mission_id"])
            else:
                ir["state"], ir["error"] = "failed", type(error).__name__
            self._emit({"t": "recovery_record", "event": f"insert_{ir['state']}", "mission_id": ir["mission_id"],
                        "recovery_id": ir["recovery_id"], "error": ir["error"]})

    def _record_close_request(self, msg: dict, now_ns: int):
        """§2 item 10 (P4b-2b-3): 'recovery done' with a claim. A press while this claim's close of this recovery is
        under way joins it (it only waits for that close's answer); else the core's acceptance, then the record's
        close on the writer thread, bound to this claim and to the link's boot it was accepted under (the transport's
        own revocation and last boot, read on the writer thread right before the rename -- Codex P4b-2b-3a round 1
        P1). Answered when the close finished (the arbiter's deferred reply)."""
        own = self.transport.ownership
        cid = int(msg["recovery_id"])
        rid = self.recovery_ids.get(cid)
        key = None if rid is None else (id(own), rid)
        if key is not None and key in self._closes:
            return DEFERRED, {"defer_key": ("record_close",) + key}
        tr = self.transport
        if getattr(tr, "revoked", None) is not None or getattr(tr, "lost", None) is not None:
            return "record_close_link_revoked", {}  # the run is ending: no new close (round 2 P2-2)
        why = self.core.field_recovery_refusal(cid, disarmed=self._disarm_confirmed(now_ns),
                                               outstanding=self.port.outstanding(now_ns)[0] != "settled")
        if why is not None:
            return why, {}
        if rid is None:
            return "record_unpaired", {}  # never closed blind (fail closed)
        still_valid = self._close_still_valid()
        if self.recovery_writer is None:
            self.recovery_writer = RecoveryWriter()
        job = self.recovery_writer.submit(
            "close_record", lambda: own.close_record(rid, "field_recovery", still_valid=still_valid))
        self._closes[key] = {"job": job, "cid": cid, "since_ns": int(now_ns), "own": own, "rid": rid}
        self._emit({"t": "recovery_record", "event": "close_asked", "recovery_id": rid, "field_recovery": cid})
        return DEFERRED, {"defer_key": ("record_close",) + key}

    def _release_scheduled(self) -> bool:
        """The hold's release scheduled in this tick after the gate read it (the extract -> transport or withdraw ->
        settle transition; Codex transport plan round 18 P2): the core's own reading (``release_gate``)."""
        core = self.core
        slam = core.slam
        if slam is None or slam.get("pending_release") is None:
            return False
        return True  # a raised settle schedules it with the forks down (``MissionCore._real_raised_settle``)

    def _withdrawn_close(self, now_ns: int, mission_id) -> None:
        """Transport plan PR-a 7: the operator's withdrawn answer was applied (``cargo.confirm_out``) in this mission --
        this claim's durable insert record of the same mission closes as ``withdrawn`` on the writer thread, bound to
        this claim and to the link's boot now (``_close_still_valid``, rechecked right before the rename). Registered
        in ``_closes`` (the end path waits for it), answered by ``_close_result`` without a console request. Nothing
        without a claim, a durable record of this mission or with the link already revoked."""
        own = getattr(self.transport, "ownership", None)
        ir = self._insert_record
        if own is None or own is not self._record_own or ir is None or ir["mission_id"] != mission_id:
            return
        if ir["state"] == "pending":
            ir["out"] = True  # closed as soon as it is written (``_poll_writer``)
        if ir["state"] != "durable":
            return
        tr = self.transport
        if getattr(tr, "revoked", None) is not None or getattr(tr, "lost", None) is not None:
            return
        rid = ir["recovery_id"]
        key = (id(own), rid)
        if key in self._closes:
            return
        still_valid = self._close_still_valid()
        if self.recovery_writer is None:
            self.recovery_writer = RecoveryWriter()
        job = self.recovery_writer.submit(
            "close_record", lambda: own.close_record(rid, "withdrawn", still_valid=still_valid))
        self._closes[key] = {"job": job, "cid": None, "since_ns": int(now_ns), "own": own, "rid": rid,
                             "auto": "withdrawn", "mission_id": mission_id}
        self._emit({"t": "recovery_record", "event": "close_asked", "recovery_id": rid, "how": "withdrawn",
                    "mission_id": mission_id})

    def _withdrawn_close_result(self, key, close, error, t: float) -> None:
        """The withdrawn close's answer: the insert record is closed (frames stop carrying it), or it stays open --
        the next claim restores a field recovery -- with one warning; ``NotOwner`` revokes the link as for a console
        close. No console request waits on it."""
        if error is not None and not isinstance(error, rrec.AlreadyClosed):
            reason = _close_reason(error)
        elif close["own"] is not getattr(self.transport, "ownership", None):
            reason = "record_close_claim_changed"
        else:
            reason = None
        ir = self._insert_record
        if reason is None and ir is not None and ir["recovery_id"] == close["rid"]:
            ir["state"] = "closed"
        if isinstance(error, rrec.NotOwner) and close["own"] is getattr(self.transport, "ownership", None):
            revoke = getattr(self.transport, "revoke", None)
            if revoke is not None:
                revoke("record_owner_lost")
        if reason is not None:
            self.warn(t, "record_close_failed", {"how": "withdrawn", "recovery_id": close["rid"], "reason": reason})
        self.close_results.append({"recovery_id": close["rid"], "reason": reason, "how": "withdrawn"})
        self._emit({"t": "recovery_record", "event": "closed" if reason is None else "close_failed",
                    "recovery_id": close["rid"], "reason": reason, "how": "withdrawn"})

    def _close_still_valid(self):
        """The close's check right before its rename: the link not revoked or lost and its boot the one now (the
        transport's ``last_boot`` when it keeps one, else the host's state)."""
        tr = self.transport

        def boot_now():
            if hasattr(tr, "last_boot"):
                return tr.last_boot
            st = self.host.state
            return None if st is None else int(st.boot_id)

        boot = boot_now()

        def still_valid() -> bool:
            if getattr(tr, "revoked", None) is not None or getattr(tr, "lost", None) is not None:
                return False
            now = boot_now()
            return boot is not None and now is not None and int(now) == int(boot)

        return still_valid

    def _close_outcome(self, close, error):
        """A close's answer before the core's change: None on a close (or the same id already closed), else the
        failure's reason; a close that landed for a claim no longer current is ``record_close_claim_changed`` (the
        core's recovery is the new claim's now, round 2 P2-1)."""
        if error is not None and not isinstance(error, rrec.AlreadyClosed):
            return _close_reason(error)
        if (close["own"] is not getattr(self.transport, "ownership", None)
                or self.recovery_ids.get(close["cid"]) != close["rid"]):
            return "record_close_claim_changed"
        return None

    def _close_result(self, job, error, t: float) -> None:
        """A close's answer at a tick head: the core's change once on a close (or the same id already closed); the
        waiting requests are answered either way and sent at once (an emergency tick never reaches Link.end --
        round 1 P2-1); a failure leaves the record and the core's recovery open. ``NotOwner`` revokes the link (the
        run ends through the one release path, round 1 P2-2). A core change that raises after the record closed is
        answered and asks the executor's restart (round 1 P2-3)."""
        key = next((k for k, c in self._closes.items() if c["job"] == job), None)
        if key is None:
            return
        close = self._closes.pop(key)
        if close.get("auto") == "withdrawn":
            self._withdrawn_close_result(key, close, error, t)
            return
        reason = self._close_outcome(close, error)
        try:
            if reason is None:
                fr = self.core.field_recovery
                if fr is not None and fr["id"] == close["cid"]:
                    self.core.field_recovery_apply(t)
                    if self.operator_start is not None:
                        self.operator_start.void("field_recovery")
                self.recovery_ids.pop(close["cid"], None)
        except Exception as exc:  # noqa: BLE001 -- the record closed, the core part-changed: restart the executor
            reason = "record_closed_core_failed"
            self.session.collect_failed = f"record_close_apply:{type(exc).__name__}:{exc}"
        finally:
            if isinstance(error, rrec.NotOwner) and close["own"] is getattr(self.transport, "ownership", None):
                revoke = getattr(self.transport, "revoke", None)  # before the answer's send, which may raise (3b r2 P2-3)
                if revoke is not None:
                    revoke("record_owner_lost")
            if reason is not None:
                self.last_refusal = {"kind": "recovery", "reason": reason}
            self.close_results.append({"recovery_id": close["rid"], "reason": reason})  # before the send (3b r1 P3-1)
            self.link.a.settle_deferred(("record_close",) + key, reason)
            deliver = getattr(self.link, "deliver_settled", None)
            if deliver is not None:
                deliver()
        self._emit({"t": "recovery_record", "event": "closed" if reason is None else "close_failed",
                    "recovery_id": close["rid"], "reason": reason})

    def _pair_recovery(self) -> None:
        """§2 item 11: the field recovery S10's lifted end opens keeps this claim's durable insert record (paired)."""
        fr, ir = getattr(self.core, "field_recovery", None), self._insert_record
        if (fr is not None and fr["id"] not in self.recovery_ids and ir is not None and ir["state"] == "durable"
                and fr.get("mission_id") == ir["mission_id"]):
            self.recovery_ids[fr["id"]] = ir["recovery_id"]

    def _record_refusal(self) -> str | None:
        """§2 item 9: with a claim, no motion inside ``insert`` before this mission's record is durable; a failed write
        never starts the insert."""
        if getattr(self.transport, "ownership", None) is None:
            return None
        core = self.core
        if not self._inserting():
            return None
        ir = self._insert_record
        if ir is not None and ir["mission_id"] == core.commands.mission_id:
            if ir["state"] == "durable":
                return None
            if ir["state"] == "failed":
                return "recovery_record_failed"
        return "wait:recovery_record"

    def _record_landing(self, rec) -> bool:
        """Codex P4b-2b-2 round 1 P2-1: this claim's insert write is pending here while the guard already read the record
        it opened (the rename landed after the tick head's poll). The piece then waits as for a busy record."""
        ir = self._insert_record
        opened = getattr(rec, "opened", None) or {}
        return (ir is not None and ir["state"] == "pending" and getattr(rec, "status", None) == "open"
                and opened.get("reason") == "insert" and not opened.get("unconfirmed")
                and opened.get("mission_id") == ir["mission_id"])

    def _record_kwargs(self, frame) -> dict:
        """§2 item 9: a DRIVE (never an ARM) of the mission whose record this claim made durable carries it -- the
        autonomy exception of the guard (insert, lift, S10's stop). The mission is the one the frame was booked for
        (S10's stop is booked before the end clears the id); an unbooked frame (the host's zero) carries nothing. The new
        ARM after the board let go, and its zero, go on with that same mission: they carry it too."""
        ir = self._insert_record
        if ir is not None and ir["state"] == "durable" and self.permit.rearming and self.core.commands.status == "running" \
                and ir["mission_id"] == self.core.commands.mission_id \
                and (frame.kind == "ARM" or frame.kind == "DRIVE" and self._booked_kind(frame) is None):
            return {"recovery_id": ir["recovery_id"], "mission_id": ir["mission_id"]}
        if frame.kind != "DRIVE" or ir is None or ir["state"] != "durable" \
                or self._frame_mission.get(int(frame.seq) & 0xFFFF) != ir["mission_id"]:
            return {}
        return {"recovery_id": ir["recovery_id"], "mission_id": ir["mission_id"]}

    def _insert_follow_view(self) -> dict:
        """docs/plans/2026-12-17-insert-follow-slam.md: ``MissionCore.docking_follows_slam`` before there is a mission."""
        why = "switched_off" if not getattr(self.core.options, "known_insert_follow", False) else \
            "d5_pocket_on" if "d5_pocket" not in self.bypass else None
        return {"on": why is None, "why": why}

    def _shown_bypass(self, bypass=None) -> set:
        """The bypass set as told and recorded: the session's (this tick's by default) with the declaration's mark."""
        return set(self._tick_bypass if bypass is None else bypass) | ({"relocalize"} if self._declared() else set())

    def _bypassed(self, check: str) -> bool:
        return check in self._tick_bypass

    def _apply_bypass(self, now_ns: int) -> None:
        """The tick head (before the submit is judged): the session's set (a new session or an accepted session end
        empties it), then the toggles accepted since -- only while the permit is off or latched -- and this tick's
        copy every judgement uses."""
        a = self.link.a
        if a.session_epoch != self._bypass_epoch or a.session_request is not None:
            if self.bypass or self._bypass_pending:
                self.bypass_events.append({"ns": int(now_ns), "event": "bypass_cleared:session"})
            self._bypass_epoch = a.session_epoch
            self.bypass.clear()
            self._bypass_pending.clear()
            self.declared_epoch = None  # 5c-2 (7b): the declaration's mark is the session's
        if a.session_epoch != self._f1_epoch:
            # 6.1, 7: a new session is a new bridge with no seed -- its records and block start empty. Only a new
            # session: an accepted session end keeps them for the end record (Codex 7c-2b round 1 P2)
            self._f1_epoch = a.session_epoch
            self.seed_log = []
            self.f1_block = None
        # the check and the change under one channel lock: a connection event queued between them cannot slip past
        # (r7 P2-1; the channels' lock is re-entrant)
        with self.channels.lock:
            self._apply_pending(int(self.clock()))  # the lease judged at the instant it applies (r8 P2)
        self._bypass_pending.clear()
        active_ = self.core.commands.status in self.MISSION_ACTIVE
        if active_ and self._raised_bypass is not None:
            self._raised_bypass = "used"
        elif self._raised_bypass == "used" or (self._raised_bypass == "set" and not self._raised_start()):
            # that pick is over, or never began and another pallet is placed: the next one may stand on the floor
            self._raised_bypass = None
            if "d5_pocket" in self.bypass:
                self.bypass.discard("d5_pocket")
                self.bypass_events.append({"ns": int(now_ns), "event": "bypass_off:raised_pick_over",
                                           "check": "d5_pocket"})
        self._tick_bypass = frozenset(self.bypass)
        if active_:
            self._mission_bypass |= self._shown_bypass()  # 6.1, 2: every bypass applied while the mission lasted
        if self.real_layer is not None:
            self.real_layer.timing_bypassed = "layer_timing" in self._tick_bypass
            self.real_layer.correction_bypassed = "snapshot" in self._tick_bypass
        self.core.d5_bypassed = "d5_pocket" in self._tick_bypass  # 5d (7.2): read by the core's first-frame stand

    def _apply_pending(self, now_ns: int) -> None:
        for check, on, lease_id, for_start in self._bypass_pending:
            why = self._bypass_refusal(lease_id, now_ns)
            if why is not None:
                # still off, no mission, the same lease -- else not applied (r4 P1, P2-1); real_status shows the set
                self.bypass_events.append({"ns": int(now_ns), "event": f"bypass_dropped:{why}", "check": check,
                                           "on": bool(on), "lease_id": lease_id})
                continue
            if check == "d5_pocket" and not (for_start and check in self.bypass):  # already on: whoever turned it on
                self._raised_bypass = "set" if on and for_start and self.placement is not None \
                    and self.depth_source is not None else None
            if on:
                self.bypass.add(check)
            else:
                self.bypass.discard(check)
            if check == "operator_start" and self.operator_start is not None:
                self.operator_start.void("bypass_changed")  # a check given before is not carried across (r2 P2-2)
            self.bypass_events.append({"ns": int(now_ns), "event": "bypass_on" if on else "bypass_off", "check": check,
                                       "lease_id": lease_id})

    MISSION_ACTIVE = ("accepted", "preparing", "running", "paused", "resuming", "held", "cancelling", "recovering")

    def _bypass_refusal(self, lease_id, now_ns: int | None = None) -> str | None:
        """A bypass toggle needs the truck disarmed, no mission under way and the lease that asked -- not expired by
        the arbiter's own rule and its holder's connection not being closed (5c-1 r1 P1, r4, r5 P2)."""
        if self.permit.state not in (ra.OFF, ra.LATCHED):
            return "armed"
        if self.core.commands.status in self.MISSION_ACTIVE:
            return "mission_active"
        lease = self.link.a.lease
        if lease is None or lease.lease_id != lease_id:
            return "lease_changed"
        if now_ns is not None and not self._lease_valid(int(now_ns)):
            return "lease_changed"
        with self.channels.lock:
            # a disconnect, or a new connection of the same client (it takes the lease back), waiting (r5 P2, r6 P2-1)
            current = self.link.a.conns.get(lease.client_id)  # only the holder's own connection closing counts (r7 P3)
            closing = any(ev[2] == lease.client_id and (ev[0] == "connect" or ev[1] == current)
                          for ev in list(getattr(self.channels, "_conns", ())))
        if closing:
            return "lease_changed"
        return None

    def _issue_registration(self, pallet_id: str, rev_: int, pose: tuple, *, c_region=None) -> dict:
        """A registration the targets took: its serial and (with a D5 geometry) its bypass region. U3b-2 (Codex rounds
        1-2 P2): a pallet registered again -- even at the same pose and revision, as when a pallet is swapped --
        needs the eyes again, and a confirmation sent from the screen before it is stale. 10b-3a-ii: a C registration's
        region is its frozen ``c_region`` -- the one rectangle drawn, confirmed, bound and acknowledged (Codex plan
        P2), never ``d5_region(pose)``."""
        if c_region is not None:
            region = [float(v) for v in c_region]
        else:
            region = None if self.d5_region is None else [float(v) for v in self.d5_region(tuple(pose))]
        self._register_serial += 1
        if self.operator_start is not None:
            self.operator_start.void("registered")
        self._register_region = {"pallet_id": pallet_id, "register_serial": self._register_serial,
                                 "targets_revision": rev_, "region": region,
                                 "kind": "c_region" if c_region is not None else "d5_region"}
        fields = {"targets_revision": rev_, "register_serial": self._register_serial}
        if region is not None:
            fields["region"] = region
        return fields

    def registration_stage(self, pallet_id: str) -> str | None:
        """The registration in force for ``pallet_id``: A (its placed or typed pose), B, C, or None."""
        reg = self._register_region
        if reg is None or reg["pallet_id"] != pallet_id:
            return None
        o = None if self.recognition is None else self.recognition.origin.get(pallet_id)
        return "A" if o is None or o.register_serial != reg["register_serial"] else o.stage

    @property
    def register_serial(self) -> int:
        """Of the last registration: one on the very same place moves no revision of the list."""
        return self._register_serial

    def registration_revision(self) -> int | None:
        return None if self._register_region is None else int(self._register_region["targets_revision"])

    def carry_registration(self, pallet_id: str, was: int) -> None:
        """The list moved on without that pallet (its drop placed again, plan D3): the registration that was good on
        ``was`` keeps its serial, stage and region on the new revision; one already stale stays so."""
        if self.registration_stage(pallet_id) is None or self.registration_revision() != int(was):
            return
        self._register_region["targets_revision"] = int(self.core.targets.revision)
        if self.recognition is not None:
            self.recognition.targets_moved(pallet_id, int(self.core.targets.revision))

    def drop_registration(self, pallet_id: str) -> None:
        """The pallet was taken off the map: no registration, and none given before comes back."""
        self._register_serial += 1
        if self.registration_stage(pallet_id) is not None:
            self._register_region = None
        if self.recognition is not None:
            self.recognition.note_origin(pallet_id, "A", self._register_serial, int(self.core.targets.revision))

    def _raised_start(self) -> bool:
        """The placed pallet stands on a support and the run has the camera's depth: the D5 bypass is this pick's."""
        return (self.placement is not None and self.depth_source is not None
                and self._raised_pick())

    def _raised_pick(self) -> bool:
        """The next pick stands on a support; a job raised only at its drop picks off the floor (raised drop 4)."""
        plan = self.core._raised_plan()  # noqa: SLF001
        return plan is not None and plan.pick_m > 0.0

    def _start_bypass(self) -> list:
        """What a start of the placed (A) pallet needs on first (map placement D5): the D5 bypass where the run has no
        depth source (a HIL run takes the submit without it and ends at the first pocket frame) or the pallet stands
        raised (``_operating_submit_refusal_of``)."""
        need = self.registration_stage(self.placement.pallet_id) == "A" and (
            self.depth_source is None or self._raised_pick())
        return ["d5_pocket"] if need and "d5_pocket" not in self.bypass else []

    def _register_recognised(self, pallet_id: str, pose: tuple, stage: str, candidate_id: str, *, c=None) -> tuple:
        """A B/C registration inside the ring's lock (plan 3.2 steps 3-4): the serial only when the targets took the
        pose, and the origin noted with it. 10b-3a-ii: a C one freezes its region and nominal budget first (``c``:
        ``Recognition.c_register_inputs``), before the targets move."""
        from forklift_core.live.real_assembly import register_pallet

        c_frozen = None
        if stage == "C":
            c_why = self._c_region_why(c)
            if c_why is not None:
                return c_why, {}
            c_frozen = self._c_region_of(c)
        rev_ = register_pallet(self.core, pallet_id, pose)
        got = self.core.targets.pallets[pallet_id].pose
        if got is None or math.hypot(got.x_m - pose[0], got.y_m - pose[1]) > 1e-9 \
                or abs(math.remainder(got.yaw_rad - pose[2], math.tau)) > 1e-9:
            return "pallet_not_registered", {}
        fields = self._issue_registration(pallet_id, rev_, pose,
                                          c_region=None if c_frozen is None else c_frozen["rect"])
        self.recognition.note_origin(pallet_id, stage, fields["register_serial"], rev_, candidate_id)
        if c_frozen is not None:
            fields["c_region"] = {**c_frozen, "register_serial": int(fields["register_serial"])}
            fields["c_warnings"] = list(c_frozen["warnings"])
        return None, {**fields}

    # --- one press (docs/plans/2026-12-25-one-press-camera.md) ------------------------------------------------------
    def goes_on_open(self) -> bool:
        """The run may go on by itself from the approach to the look and the insert (with C's relook)."""
        return self._relook_open()

    def register_from_map(self, pallet_id: str, pose: tuple, *, again: bool = False, near: tuple | None = None) -> tuple:
        """The placed pallet registered for the approach from the map alone: (why not, fields). ``again``: the same place,
        from another stand; ``near``: its outline as the camera read it from near."""
        now_ns = int(self.clock())
        self._rec_boundary()
        why, fields = self.recognition.register_from_map(pallet_id, pose, self._rec_view(now_ns), self._register_recognised,
                                                         again=again, **({} if near is None else {"near": near}))
        if why is None and self._stand_left():
            self.recognition.invalidate_handoff("registered_from_map")
        return why, fields

    def _stand_left(self) -> bool:
        """The way in from the kept stand is over and the truck has not moved since (it ended before its first move,
        2026-12-26): nothing looks from there any more, and the next start registers the pallet anew."""
        rl = self._relook or {}
        last = self.session.results[-1] if self.session.results else {}
        return bool(self.recognition.handoff is not None and rl.get("goes_on") and rl.get("state") == "gone_in"
                    and rl.get("step") != "way" and self.core.commands.status not in self.MISSION_ACTIVE
                    and last.get("mission_id") is not None and last["mission_id"] != rl.get("way_mission")
                    and last["outcome"] != "done")

    def map_registration_due(self, pallet_id: str) -> bool:
        """The placed pallet waits for a way to the camera from where the truck stands now: registered as placed (A), or
        by a registration that ended with its stand or that the targets' list left behind, and no stand kept in front of
        the pallet (one whose way in is over is not: ``_stand_left``), no look."""
        rec_, stage = self.recognition, self.registration_stage(pallet_id)
        if (not self.goes_on_open() or stage is None or self.still_since_ns is None or rec_.busy()
                or (rec_.handoff is not None and not self._stand_left())
                or self._b_done is not None or rec_.c_retry is not None
                or self.core.relocalize_generation() is not None or getattr(self.core, "field_recovery", None) is not None):
            return False
        if stage == "A":
            return not (self.placement.pallet or {}).get("no_camera")
        o, stop = rec_.observe or {}, rec_.tracker.current()
        if o.get("stage") == "B" and stop is not None and o.get("stop_id") == [stop.session, stop.serial]:
            return False  # the operator looks for it from this stand
        rl = self._relook or {}
        if rl.get("state") in ("waiting", "submitted", "moving", "moved", "going"):
            return False
        if rl.get("goes_on") and rl.get("state") is None and self.core.commands.end_reason in ("b_plan_changed", *GO_STOPS):
            return False  # the way drawn anew is about to be taken (``_go_way``)
        if self._relook_open() and self._go_failure(rl, int(self.clock())) is not None:
            return False  # the person is told of this one first (``_go_failed``)
        if stage == "B" and not rec_.from_map(pallet_id):
            return False  # the camera's own: the operator's to look again
        return (self.registration_revision() != int(self.core.targets.revision)
                or rec_.registration_why(self._rec_view(int(self.clock()))) is not None)

    def _c_region_why(self, c) -> str | None:
        """Why the C region cannot be drawn (None: it can): no inputs, no layer grid, a margin the grid cannot give."""
        if not isinstance(c, dict) or self.c_grid is None:
            return "c_region_unknown"
        try:
            self._c_raster(c)
        except ValueError:
            return "c_region_unknown"
        return None

    _raster_last = None  # (the grid's settings, what it was asked for, its answer)

    def _c_raster(self, c) -> tuple:
        """(raster margin, rho) for ``c``'s outline: the scans' rear within the handoff's distance of the outline's far
        corner plus what the operating speed cap covers in ``occupied_max_age_s``."""
        from forklift_core.live import c_region as cr

        cfg, lidar_m = self.c_grid
        rho = (cr.far_corner_m(c["pose_rect"], c["handoff_rear_map"][:2])
               + float(self.max_speed_mps) * float(cfg.occupied_max_age_s))
        key, had = (rho, float(lidar_m)), self._raster_last  # asked up to three times of one read, a few ms each on the truck
        if had is None or had[0] is not cfg or had[1] != key:
            got = cr.raster_margin_m(cfg, rho_m=rho, range_m=rho + float(lidar_m), lidar_m=float(lidar_m))
            had = self._raster_last = (cfg, key, got)
        return dict(had[2]), rho

    def _c_region_of(self, c) -> dict:
        """10b-3a-ii (design 5.3; Codex plan rounds 1-2): the C registration's frozen region and nominal budget.

        The region is the outline under the face pose's error (``c["pose_rect"]``) grown by the rasterizer's margin
        for the scans that can still mark the pallet at 10b-3b's checks: their rear within the handoff's distance of
        the outline's far corner plus what the operating speed cap covers in ``occupied_max_age_s`` (the approach end
        is nearer than the handoff; 3b judges the current scans against ``sized_for`` and stops past it). The budget
        is ``c_region.c_budget`` with the tracker's arrival tolerances and B's stop error -- a warning only."""
        from forklift_core.live import c_region as cr
        from forklift_core.live import fork_trial as ft
        from forklift_core.perception.pallet_geometry import target_insertion_depth_m

        cfg, lidar_m = self.c_grid
        speed, age = float(self.max_speed_mps), float(cfg.occupied_max_age_s)
        raster, rho = self._c_raster(c)
        rect = cr.grow(c["pose_rect"], raster["margin_m"])
        g = self.core.geometry
        fit = c["fit"]
        try:
            target = target_insertion_depth_m(float(c["deck_depth_m"]), g.carriage_limit_m, g.insertion_reserve_m, g.kind_insert_m)
        except (TypeError, ValueError):
            target = None
        tracker = {"lateral_m": cr.TRACKER_LATERAL_M, "yaw_rad": cr.TRACKER_YAW_RAD, "stop_m": c.get("stop_error_m")}
        budget = cr.c_budget(fit, recog=c["recognition"], drift=c["drift"], tracker=tracker,
                             axle_to_fork_tip_m=g.axle_to_fork_tip_m, target_m=target, blades=c.get("blades"),
                             approach_gap_m=float(getattr(g, "approach_gap_m", cr.APPROACH_GAP_M)))
        warnings = ([] if fit is None else ft.fit_warnings(fit)) + list(budget["warnings"])
        return {"rect": [float(v) for v in rect], "pose_rect": [float(v) for v in c["pose_rect"]],
                "recognition": [float(v) for v in c["recognition"]], "drift": [float(v) for v in c["drift"]],
                "pose_error": [float(v) for v in c["pose_error"]], "allowance": [float(v) for v in c["allowance"]],
                "correction": [float(v) for v in c["correction"]], "raster": raster,
                "sized_for": {"rho_m": rho, "range_m": rho + float(lidar_m), "speed_mps": speed, "age_s": age},
                "budget": budget, "warnings": warnings}

    def _rec_view(self, now_ns: int):
        """The recognition path's view of this instant: the applied correction, the odometry pose (rear axle) and
        the relocalization key (the loop's generation and the core's open one)."""
        from forklift_core.live.real_recognition import view_of

        applied = self.core._applied_now()  # noqa: SLF001 -- the applied map <- odom correction
        return view_of(now_ns, applied, self.odom_pose, (self.reloc_gen, self.core.relocalize_generation()))

    def _rec_boundary(self) -> None:
        """The console lease now (Codex 10b-1 rounds 1-2 P2-5/P2-3): read wherever the candidates are shown or used,
        so a lease changed inside a tick never shows or registers the old operator's candidates."""
        lease_ = self.link.a.lease
        self.recognition.boundary(None if lease_ is None else lease_.lease_id)

    def _rec_current(self) -> bool:
        """Whether the newest registration is a recognition one (10b plan 3.3): its confirmation is bound whatever
        the D5 state of the run."""
        reg, rec = self._register_region, self.recognition
        if rec is None or reg is None:
            return False
        o = rec.origin.get(reg["pallet_id"])
        return o is not None and o.stage in ("B", "C") and o.register_serial == reg["register_serial"]

    def _pallet_confirm_required(self) -> bool:
        """The per-pallet confirmation: the D5 run's (U3b-2), or a recognition registration's (10b plan 3.3)."""
        return self._d5_confirm_required() or self._rec_current()

    def _recognition_submit_refusal(self, queued) -> str | None:
        """10b plan 3.4, every run with recognition on: each submit of the batch classified by its pallet's
        registration origin and the registration the console showed (before every other refusal of the batch)."""
        for sub in queued:
            if getattr(sub, "kind", None) == "submit":
                why = self.recognition.submit_refusal(sub)
                if why is not None:
                    return why
        return None

    def _submit_admit(self, msg: dict) -> str | None:
        """Codex 10b-1 round 1 P1-1: the arbiter asks at receipt (the batch's later registrations not yet made); the
        batch's own check at the apply stays (a registration before the apply is judged there)."""
        from types import SimpleNamespace

        why = self.recognition.submit_refusal(SimpleNamespace(pallet_id=msg.get("pallet_id"),
                                                              register_serial=msg.get("register_serial")))
        return why

    def _real_rejected(self, kind: str, reason: str) -> None:
        self.last_refusal = {"kind": kind, "reason": reason}

    def _real_request(self, kind: str, msg: dict, now_mono: float):
        """The arbiter's real requests after its checks (design 5): (refusal reason or None, reply fields)."""
        reason, fields = self._real_request_(kind, msg)
        if kind == "operator_start" and reason is None and self.operating:
            # a person's press (the vehicle's own go through ``_real_request_``): the job ends where it began. The
            # insertion they start from an approach's stand is still that approach's job
            going_in = fields.get("stage") == "C" and self.recognition is not None and self.recognition.handoff is not None
            self._press_rear = None if going_in else self._home_of_press()
        if reason is not None and reason != DEFERRED:  # a deferred one is not a refusal (P4b-2b-3a round 1 P3-1)
            self.last_refusal = {"kind": kind, "reason": reason}
        return reason, fields

    def _home_of_press(self):
        """Where a job started now ends: here, or the last job's own start while the truck stands beside it. A way back
        ends some 3 cm short, always the same way, and that would add up from job to job."""
        here, last = self.rear_in_map(), self.home_pressed
        if here is None or last is None or math.dist(here[:2], last[:2]) > SAME_HOME_M or (
                abs(math.remainder(here[2] - last[2], math.tau)) > SAME_HOME_RAD):
            return here
        return last

    def _real_request_(self, kind: str, msg: dict, *, relook: bool = False):
        """``relook``: the loop's own C relook (``_relook_tick``) -- an argument, never a field a console can send."""
        core, permit = self.core, self.permit
        now_ns = int(self.clock())  # the instant it is judged at, not the tick's start (r3 P2-2)
        if not self._lease_valid(now_ns):
            return "no_lease", {}  # the lease ran out during the tick: nothing changes (r7 P2-2, r9 P2)
        disarmed = permit.state in (ra.OFF, ra.LATCHED)
        if kind == "pallet_register":
            from forklift_core.live.real_assembly import register_pallet

            if core.commands.status in ("accepted", "preparing", "running", "paused", "resuming", "held",
                                        "cancelling", "recovering"):
                return "mission_active", {}
            placing = self.placement is not None and "candidate_id" not in msg and self.placement.names(msg["pallet_id"])
            if msg["pallet_id"] not in core.targets.pallets and not placing:
                return "unknown_pallet", {}
            if "candidate_id" in msg:
                if self.recognition is None:
                    return "recognition_off", {}  # 10b plan 3.2: the B/C form needs a run with recognition on
                self._rec_boundary()  # round 2 P2-3
                self._handoff_guard(now_ns)  # 10b-3a: a moved handoff is dropped before a C registers on it
                return self.recognition.register(msg, self._rec_view(now_ns), self._register_recognised)
            if placing:
                return self.placement.register(self, msg["pallet_id"], msg["pose"])
            rev_ = register_pallet(core, msg["pallet_id"], msg["pose"])
            if not self._d5_confirm_required() and self.recognition is None:
                return None, {"targets_revision": rev_}
            # U3c (Codex round 2 P2-2): a registration the targets did not take (a carried pallet keeps no pose)
            # changes nothing here -- no serial, no region, the earlier confirmation as it was
            pose = core.targets.pallets[msg["pallet_id"]].pose
            if pose is None or (self.d5_region is None and self._d5_confirm_required()):
                return "pallet_not_registered", {}
            # 10b plan 3.4 (re-review 3 P2-3): on a recognition run an A registration issues its own serial too, so
            # a late B submit never carries the A pose's number
            fields = self._issue_registration(msg["pallet_id"], rev_, (pose.x_m, pose.y_m, pose.yaw_rad))
            if self.recognition is not None:
                self.recognition.note_origin(msg["pallet_id"], "A", fields["register_serial"], rev_)
            return None, {**fields}
        if kind == "place":
            if self.placement is None:
                return "unsupported", {}
            return self.placement.request(self, msg)
        if kind == "recognize":
            if self.recognition is None:
                return "recognition_off", {}
            if core.commands.status in self.MISSION_ACTIVE:
                return "mission_active", {}
            if not disarmed:
                return "armed", {}
            if core.relocalize_generation() is not None:
                return "relocalize_required", {}
            if self.still_since_ns is None:
                return ("slam_stale" if self.stand_since_ns is not None else "not_still"), {}
            if msg["pallet_id"] not in core.targets.pallets:
                return "unknown_pallet", {}
            self._rec_boundary()
            bound = None if self.operator_start is None else self.operator_start.binding
            self._handoff_guard(now_ns)
            observe_why, fields = self.recognition.request(msg, now_ns, view=self._rec_view(now_ns),
                                                           odom_gen=self.odom_gen, relook=relook)
            if observe_why is None and not relook and msg["stage"] == "C" and msg.get("goes_on") is True:
                self._go_again(now_ns)
            if (observe_why is None and bound is not None and bound.get("pallet_id") == msg["pallet_id"]
                    and bound.get("stage") in ("B", "C")):
                # Codex 10b-1 round 2 P2-2: the confirmation of the recognition registration this observation voids
                # (round 3 P2-1: only that one -- another pallet's, or an A one, stays)
                self.operator_start.void("observed_again")
            return observe_why, {**fields}
        if kind == "operator_start":
            if core.relocalize_generation() is not None:
                return "relocalize_required", {}  # 5c-2 (6, 2): no start check while the place is not known
            if not disarmed:
                return "armed", {}
            if self.still_since_ns is None:
                # U3c (Codex round 6 P3): not still now, so the span a confirmation names has ended -- the truck
                # moved since its six lines were ticked
                if self._pallet_confirm_required() and type(msg.get("still_serial")) is int:
                    return "still_changed", {}
                # standing on the MCU samples but no fresh SLAM: say so (5c-2, 6, 3)
                return ("slam_stale" if self.stand_since_ns is not None else "not_still"), {}
            lease = self.link.a.lease
            if self.operator_start is None or lease is None:
                return "unsupported", {}
            binding = None
            if self._pallet_confirm_required():
                why = self._d5_refusal(msg)
                if why is not None:
                    return why, {}
                if self._rec_current():
                    # Codex 10b-1 round 1 P2-3: an invalid recognition registration is not confirmed
                    invalid = self.recognition.registration_why(self._rec_view(now_ns))
                    if invalid is not None:
                        return invalid, {}
                binding = self._d5_binding(msg)
                if binding.get("stage") == "B":
                    why_b = self._b_confirm_refusal(msg, binding)
                    if why_b is not None:
                        return why_b, {}
            if not self.operator_start.confirm(int(msg["session_epoch"]), lease.lease_id, binding):
                return "stale_epoch", {}
            if binding is None:
                return None, {}
            self._emit({"t": "operator_start", "ns": int(now_ns), "lease_id": lease.lease_id,
                        "session_epoch": int(msg["session_epoch"]), **binding})
            reply_ = {"pallet_id": binding["pallet_id"], "targets_revision": binding["targets_revision"],
                      "register_serial": binding["register_serial"], "region": list(binding["region"])}
            if "stage" in binding:  # a run with recognition on (round 1 P3: off, the reply is as before)
                reply_.update(stage=binding["stage"], scope=binding["scope"])
            return None, {**reply_}
        if kind == "operator_answer":
            open_ = core.operator_open()
            if open_ is None:
                return "no_operator_request", {}
            if open_["kind"] != msg["kind"] or open_["serial"] != msg["serial"]:
                return "stale_operator_request", {}
            if msg["serial"] in self.operator_answers:
                return "already_answered", {}
            if msg["verdict"] in ("lift_down", "lift_up"):
                return core.nudge_lower(self._t(now_ns), -1 if msg["verdict"] == "lift_down" else 1), {}
            self.operator_answers[msg["serial"]] = msg["verdict"]
            return None, {"received": True}
        if kind == "check_bypass":
            check = msg["check"]
            if check in NOT_BYPASSABLE or (self.operating and check in OPERATING_NOT_BYPASSABLE) or (
                    check == "operator_start" and self._pallet_confirm_required()):
                return "not_bypassable", {}  # U3b-2: without depth the per-pallet confirmation is not bypassable
            if check not in BYPASSABLE:
                return "unknown_check", {}
            lease = self.link.a.lease
            lease_id = None if lease is None else lease.lease_id
            refusal = self._bypass_refusal(lease_id, now_ns)  # at the instant it is taken (r6 P3-1)
            if refusal is not None:
                return refusal, {}
            # applied at the next tick head (r3); ``for_start``: a press of the page's start asked, not the operator
            self._bypass_pending.append((check, bool(msg["on"]), lease_id, msg.get("for_start") is True))
            return None, {"applies": "next_tick"}
        if kind in ("relocalize_confirm", "relocalize_declare"):
            return self._attempt_request(kind, msg, now_ns)
        if kind == "start_place":
            return self._start_place_request(msg, disarmed)
        if kind == "recovery":
            if getattr(self.transport, "ownership", None) is not None:
                return self._record_close_request(msg, now_ns)  # P4b-2b-3: the record first (design §2 item 10)
            done = core.field_recovery_done(self._t(now_ns), int(msg["recovery_id"]),
                                            disarmed=self._disarm_confirmed(now_ns),
                                            outstanding=self.port.outstanding(now_ns)[0] != "settled")
            if not done[0]:
                return done[1], {}  # the core's refusal reason (accepted, reason)
            if self.operator_start is not None:
                self.operator_start.void("field_recovery")
            if self.recognition is not None:
                self.recognition.discard("field_recovery")  # Codex 10b-1 round 1 P2-5
            return None, {}
        return "unsupported", {}

    def _disarm_confirmed(self, now_ns: int) -> bool:
        """Design 5: no DISARM episode awaited, no console DISARM accepted and not yet run, no DISARM queued or half
        written (the anchor's included), and the newest DISARM written answered by a fresh DISARMED of its seq."""
        permit = self.permit
        if getattr(permit, "_disarm_first_ns", None) is not None or self._console_disarm:
            return False
        with self.channels.lock:  # a console DISARM in the channel, not yet through the arbiter (r6 P2-2)
            if list(getattr(self.channels, "_disarms", ())):
                return False
        if any(getattr(o, "kind", None) == "DISARM" for o in getattr(self.host, "_outbox", ())):
            return False
        partial = getattr(self.transport, "partial_frame", None)
        if partial is not None and getattr(partial, "kind", None) == "DISARM":
            return False
        st = self.host.state
        if st is None or getattr(permit, "disarm_boot", None) != int(st.boot_id):
            return False  # the answer must come from the boot the DISARM was written to (r4 P2-2)
        return permit._disarmed_after_write(int(now_ns))  # noqa: SLF001 -- the permit's own answer check

    def operator_check(self, request):
        """The core's operator hook (RealHooks.operator): the operator's first answer for this request's serial."""
        verdict = self.operator_answers.get(request.get("serial"))
        if verdict is None and self.self_checks:
            verdict = self._self_check(request)
        return None if verdict is None else (request["serial"], verdict)

    # --- the way's three questions, answered by the vehicle where it can tell (docs/plans/2026-12-25-fewer-presses.md) --
    self_checks = False
    SELF_CHECKS_KEPT = 12

    def _self_check(self, request) -> str | None:
        """``confirm``, or None: the person's to answer (or the forks lowered once more and asked again). Told once per
        request, with how it was known: ``not_checked`` says nothing measured it."""
        kind, serial = request.get("kind"), int(request["serial"])
        if self._self_told is not None and self._self_told[0] == serial:
            return "confirm" if self._self_told[1] == "confirm" else None
        tl, stage = self.lift_drive(), (kind, request.get("mission_id"), request.get("phase_started"))
        how, verdict, seen = "person", None, {}
        if kind in ("lifted", "settled") and tl is not None:
            seen = {"height_m": tl.height_m, "error_m": tl.error_m, "short": tl.short, "landed_m": tl.landed_m}
        if kind == "lifted":
            if "drop_room_m" in request:
                pass  # carried this low over its support: the person's choice
            elif tl is None:
                mode = (self.core._operator.get("lift_memo") or (None, None))[1]  # noqa: SLF001
                if mode is None or mode[0] == "target":  # a stand short of the height is the person's to judge
                    how, verdict = "measured", "confirm"
            elif not tl.short:
                how, verdict = "not_checked", "confirm"  # the time went by; what the forks hold nothing here sees
        elif kind == "settled":
            on_m = float(request.get("drop_surface_m") or 0.0)
            if tl is None:
                how, verdict = "measured", "confirm"
            else:
                # onto the floor only where something held the motor; the person's own steps, once begun, are theirs to end
                felt, hangs = tl.landed_m is not None, tl.over_m is not None
                there = None if on_m > 0.0 and self.core.lower_nudge is not None else on_platform(
                    felt=felt, driven=on_m > 0.0 and tl.sensed and not tl.short, platform_m=on_m,
                    counted_m=float(tl.landed_m if felt else tl.height_m),
                    from_m=self.core._carry_target_m())  # noqa: SLF001
                # held well above the lowest, or above the support: pressed on once, and if it is held there again told and
                # gone on from (lead 2026-12-25). Held at a support or below its height never: what is pressed there lifts the
                # truck's front (truck 2026-12-29)
                if hangs:  # over the platform by the camera, the pallet standing there, the blades free in its holes
                    how, verdict = "camera", "confirm"
                    seen.update(over_m=tl.over_m, on_m=on_m)
                elif there is not None and (there.sure or not there.felt or on_m > 0.0 >= there.off_m or stage in self._self_again):
                    how, verdict = "current" if there.sure else "current_off" if there.felt else "not_felt", "confirm"
                    seen.update(off_m=there.off_m, on_m=on_m)
        elif kind == "withdrawn":
            out = self._tips_out_m()
            seen = {"tips_out_m": out}
            if out is not None and out >= self.core.RAISE_TIPS_OUTSIDE_M:
                how, verdict = "distance", "confirm"
        else:
            return None  # another question is always the person's
        if verdict is None and tl is not None and kind in ("lifted", "settled") and ("drop_room_m" not in request or tl.short) \
                and stage not in self._self_again:
            self._self_again.add(stage)
            if (tl.press_on if kind == "settled" else tl.again)():
                how = "again"  # this question closes with the next tick
        self._self_told = (serial, verdict or how)
        row = {"kind": kind, "how": how, "serial": serial, "mission_id": request.get("mission_id"), **seen}
        self.self_check_rows = [*self.self_check_rows, row][-self.SELF_CHECKS_KEPT:]
        self._emit({"t": "self_check", "time_s": self._t(int(self.clock())), **row})
        return verdict

    def _board_holds_fault(self) -> bool:
        """The board is in FAULT or ESTOP and no authority of this run is open: what a clear is for."""
        s = self.host.state
        return s is not None and s.mode in (Mode.FAULT, Mode.ESTOP) and self.permit.state in (ra.OFF, ra.LATCHED)

    def _standing_fault(self, now_ns: int) -> None:
        """A fault the board latches while nothing is armed is a stop of its own, as one while the truck drives: the page says
        it, and a press made before it neither clears it nor starts (Codex 2026-12-25). One boundary a fault: not another
        where this very tick's latch stopped the run already."""
        a, held, stops = self.link.a, self._board_holds_fault(), self._stops_seen
        new = held and not self._fault_held
        self._fault_held = held
        if new and not self.closing and a.stops == stops:
            why = "mcu_estop" if self.host.state.mode == Mode.ESTOP else "mcu_fault"
            self._emit({"t": "standing_fault", "ns": int(now_ns), "why": why, "faults": int(self.host.state.fault_flags)})
            a.stop(now_ns / 1e9, why)
        self._stops_seen = a.stops

    def _fault_clear_request(self, msg: dict, now_mono: float):
        """The operating page's press on a fault: the board's CLEAR_FAULTS, as the driving screen's (``teleop_bridge``). The
        board decides. A stop boundary first: nothing asked before it runs once the board is DISARMED again; a new start
        takes a rearm."""
        now_ns, s = int(self.clock()), self.host.state
        fresh = s is not None and self.host.health(now_ns).fresh
        why = ("no_lease" if not self._lease_valid(now_ns) else "no_state" if not fresh
               else "not_latched" if s.mode not in (Mode.FAULT, Mode.ESTOP)
               else "armed" if not self._board_holds_fault() or self.closing else None)
        self._emit({"t": "fault_clear", "ns": now_ns, "refused": why, "mode": None if s is None else s.mode.name,
                    "faults": None if s is None else int(s.fault_flags)})
        if why is not None:
            return why, {}
        self.link.a.stop(now_ns / 1e9, "fault_clear")
        self._clear_asked = True
        return None, {}

    def _clear_now(self, now_ns: int) -> None:
        """Queued behind this tick's DISARM and written with it: the permit asks a DISARM anew every 0.1 s while the board
        answers none, and each drops what is queued before it."""
        self._clear_asked = False
        if not self._board_holds_fault() or self.closing or self.host.request_clear_faults(now_ns) is not None:
            self._emit({"t": "fault_clear", "ns": int(now_ns), "queued": None})
            return
        self._clear_sent = (int(now_ns), self.host.last_queued_seq)
        self._emit({"t": "fault_clear", "ns": int(now_ns), "queued": self.host.last_queued_seq})

    def _clear_told(self, s) -> str | None:
        if s is None or s.mode not in (Mode.FAULT, Mode.ESTOP):
            self._clear_sent = None  # the fault is over
        sent, seq = self._clear_sent or (None, None)
        return stop_why.clear_answer(s, self.host.state_rx_ns, sent, seq, self.host.last_dropped.get("CLEAR_FAULTS"),
                                     disarms_after=True)

    def _stop_view(self) -> dict | None:
        """Why the truck is stopped, as the teleop state's ``why`` (``stop_why.why_view``); None while it is not, and
        after a mission's own clean end. Display only."""
        permit, s = self.permit, self.host.state
        if not self._board_holds_fault() and (permit.state != ra.LATCHED or self._clean_end_stops == self.link.a.stops):
            return None
        reason, was = str(permit.reason or ""), None
        while reason != was:
            was, reason = reason, reason.removeprefix("first_byte:").removeprefix("send:")
        flags = 0 if s is None else int(s.fault_flags)
        return stop_why.why_view(mcu_mode=None if s is None else s.mode, fault_flags=flags, mode="STOPPED",
                                 stop=(reason, flags), arm_wait=None, clear_answer=self._clear_told(s))

    def _question_open(self) -> dict | None:
        """The question a person is to answer now; None with none open or one the vehicle answered itself."""
        open_, told = self.core.operator_open(), self._self_told
        return None if open_ is not None and told in ((open_["serial"], "confirm"), (open_["serial"], "again")) else open_

    def _tips_out_m(self) -> float | None:
        """How far the fork tips stand in front of the pallet just put down, by the way driven since; None: not known."""
        from forklift_core.live import real_lift_plan as rlp

        core, rear, at = self.core, self._rear_now, self.core.placed_pose_now()
        if rear is None or at is None:
            return None
        g = core.geometry
        w, tip = float(g.pallet_width_m) / 2, float(g.axle_to_fork_tip_m)
        out = rlp.tips_outside_face_m(tuple(float(v) for v in rear[:2]), float(rear[2]), [(0.0, tip, -w, w)],
                                      tuple(float(v) for v in at[:2]), float(at[2]), float(g.pallet_depth_m))
        return out if math.isfinite(out) else None

    def real_status(self, now_ns: int) -> dict:
        """real_status (design 5): what the console needs beyond the arbiter's tick."""
        a, core, permit = self.link.a, self.core, self.permit
        rec_view, reg_why = None, None
        if self.recognition is not None:
            self._rec_boundary()  # round 2 P2-3: the lease this status is published under
            # Codex 10b-1 round 4 P2: the registration judged once for this status -- its validity and the
            # confirmation shown come from the same judgement
            rec_view = self._rec_view(int(self.clock()))
            if self.recognition.registration is not None:
                reg_why = self.recognition.registration_why(rec_view)
        recovery = getattr(core, "field_recovery", None)
        start = self.operator_start
        return {
            "t": "real_status", "session_epoch": a.session_epoch, "control_gen": a.control_gen,
            "lease": {"holder": None if a.lease is None else a.lease.client_id},
            # start_rearms: latched by nothing but a mission's own clean end -- the next start's press rearms first
            "permit": {"state": permit.state, "reason": permit.reason,
                       "start_rearms": permit.state == ra.LATCHED and self._clean_end_stops == a.stops
                       and self.insert_record_settled() is not None},  # its record's close first: a start waits for it
            "mission": {"status": core.commands.status, "mission_id": core.commands.mission_id,
                        # 10b-2 (Codex impl round 2 P3): why the last mission ended, for the real panel
                         "end_reason": getattr(core.commands, "end_reason", None), "phase": core.ms.phase},
            "why": self._stop_view(),
            "operator_wait": self._operator_wait_view(now_ns),
            "slow_hold": self._slow_hold_view(now_ns),
            "layer_wait": self._layer_wait_view(now_ns),
            "operator_request": self._question_open(),
            "self_checks": [dict(r) for r in self.self_check_rows],
            "field_recovery": None if recovery is None else recovery.get("id"),
            # P4b-2b-3: a close still under way after 1.0 s (not a failure: it may still close)
            "record_close_pending": sorted(c["cid"] for c in self._closes.values()
                                           if int(now_ns) - c["since_ns"] >= RECORD_CLOSE_SHOWN_NS),
            "relocalize_generation": core.relocalize_generation(),
            # whether the SLAM would take a [재위치 확인] (mock day 29797: 12 s of slam_not_ready); False only while a seed
            # is on its way and waiting helps, None where it would not (a seed cancelled by a move: declare again)
            "relocalize_ready": (None if core.relocalize_generation() is None
                                 else self._source_accepts("relocalize_confirm")
                                 or (None if self._source_accepts("relocalize_declare") else False)),
            # why the start's place was not taken: the walls in sight fit, something new hides the others
            **({"start_walls_hidden": True} if getattr(self.slam_source, "start_walls_hidden", False) else {}),
            "operator_start": None if start is None else self._start_shown(a, reg_why=reg_why),
            # U3b-2: what the D5 confirmation bound (pallet, revision, relocalization generation, region), or None
            "operator_start_binding": None if start is None or start.binding is None else dict(start.binding),
            "register_serial": self._register_serial
            if self._d5_confirm_required() or self.recognition is not None else None,
            # U3c (Codex round 2 P1): the still span now (None while not still) -- the confirmation names it
            "still_serial": self._still_serial if self.still_since_ns is not None else None,
            # U3c: the region the newest registration's confirmation would bind (the same d5_region), before it
            "register_region": None if self._register_region is None
            or not (self._d5_confirm_required() or self.recognition is not None)
            else {**self._register_region, "region": list(self._register_region["region"] or [])},
            # 10b-1 (plan 4): the observation, the candidates and the recognition registration; None: recognition off
            "recognition": None if self.recognition is None else self.recognition.status(
                rec_view, observe_only=self.operating and not self.recognition.approved, reg_why=reg_why,
                register_block="mission_active" if self.core.commands.status in self.MISSION_ACTIVE else None),
            # 10b-2 (plan decision 2): the B end's handoff, in memory (handoff_not_durable); None: none valid
            "recognition_handoff": None if self.recognition is None or self.recognition.handoff is None
            else dict(self.recognition.handoff),
            # 2026-12-22 c-relook: the relook in progress or how the last one ended (None: none)
            "c_relook": None if self.relook_last is None else dict(self.relook_last),
            # Codex 10b-2 impl round 1 P1-2: the geometry a B confirmation binds (drawn; named by its key)
            "b_confirm": (b_conf_ := self._b_confirm_status()),
            # 10b-3a-ii: the newest C registration's frozen region (= register_region.region) and nominal budget
            "c_confirm": self._c_confirm_status(),
            # 10b-3b-3: the C hold retry -- the live record, or what ended the last one (the console's line)
            "c_retry": self._c_retry_status(),
            # 10b-3b-2: the C mission's warnings (adoption, transition, insert end) -- shown, never blocking
            "c_mission_warnings": list((self.core.state.get("c_mission") or {}).get("warnings", []))
            if self.core.mission_kind == "C" else [],
            # plan 2026-12-17: the running B's plan warnings (``other_pallet_close``) -- shown, never blocking
            "b_mission_warnings": list((self.core.b_plan or {}).get("warnings", []))
            if self.core.mission_kind == "B" else [],
            # 10b-2 (lead 2026-12-06): the B start's warnings, shown on the existing start confirmation
            "b_start_warnings": [] if self.recognition is None else self.recognition.b_start_warnings(),
            # 10b-2: the last B plan refused outside the confirmed area -- the operator's next confirmation may name it
            # only a preview made for the current B registration and its geometry (Codex 10b-2 impl round 2
            # P2-3): the console draws and sends this same object, never a stale one by pallet
            "b_preview": None if (core.b_preview is None or b_conf_ is None or b_conf_.get("key") is None
                                  or core.b_preview["pallet_id"] != b_conf_["pallet_id"]
                                  or core.b_preview.get("b_key") != b_conf_["key"])
            else {"hash": core.b_preview["hash"], "pallet_id": core.b_preview["pallet_id"],
                  "poses": list(core.b_preview["poses"]), "area": list(core.b_preview["area"])},
            "targets_revision": core.targets.revision,
            # the survey map, the truck on it (its rear axle; None while its place is not known) and what is placed
            "map": None if self.placement is None else self.placement.map_view(self.rear_in_map()),
            "path": self.way_in_map(),
            "battery": battery_view(None if self.host.state is None else self.host.state.battery_adc, self.battery_scale),
            "placement": None if self.placement is None else self.placement.view(
                start_bypass=self._start_bypass(), camera_missing=self.recognition is None and not self._raised_pick()
                and bool(getattr(self.core.options, "real_c_relook", False))),
            "last_refusal": self.last_refusal,
            "restart_required": self.session.collect_failed,  # 6a: a mission collection raised (restart the executor)
            "bypassed": sorted(self._shown_bypass(self.bypass)),
            # whether a registered pallet's insert, submitted now, follows the SLAM to its end; else why not
            "insert_follow": self._insert_follow_view(),
            "insert_camera": None if self.deck_seen is None else dict(self.deck_seen),
            "mode": a.mode,
            "start_choice": None if self.start_choice is None else dict(self.start_choice),
            "relocalize": dict(self.relocalize_status),  # 5c-2 (6, 8): the last attempt's, kept after the close
            # PR 7 design 6.1, 2: the latch itself and whether it blocks now (the slam bypass off) -- the console's
            # notice reads these, not the SLAM state, so a later ready seed does not clear it
            "manual_only": None if self.manual_only is None else dict(self.manual_only),
            "manual_only_blocking": self._latch_blocks(),
            # 6.1, 7 (7c-2b): the F1 block itself and whether it blocks now (the f1 bypass off)
            "f1_block": None if self.f1_block is None else dict(self.f1_block),
            "f1_blocking": self._f1_blocks(),
            # the MCU sample stand (6, 3) with its link on the clock now: not_still's own value (impl round 6 P2-1)
            "standing": self.stand_since_ns is not None and bool(self.host.health(int(self.clock())).fresh),  # the arbiter's (STOPPED: a rearm is needed -- the console's real panel, 5c-1b)
            # the operating run (U3a): whether it is one, its IMU's qualification (C7) and the scan source's newest
            # refusal and evidence boundaries (plan 2.5)
            "operating": self.operating,
            "imu_unqualified": self.imu_unqualified,
            "imu_off": self.imu_off,
            # plan D4: the MCU clock-rate verdict (None without a delay bound)
            "rate": None if self.rate is None else {**self.rate.view(),
                                                     "holding_arm_s": None if self._rate_hold is None
                                                     or not self.rate.waiting()
                                                     else round((int(self.clock()) - self._rate_hold[1]) / 1e9, 1),
                                                     "hold_limit_s": RATE_HOLD_S},
            # the console hub's hand-over (plan 2026-12-10-console-hub 3): None when not hub-started
            "handover": None if self.handover is None else self.handover.view(int(self.clock())),
            "scan": {"last_refusal": self._scan_refusal_now(), "boundaries": self.scan_boundaries,
                     # bundle 5a: each sensor's open sparse or empty episode, for the console's warning line
                     "sparse": self._scan_sparse_view(),
                     # bundle 5b: the run's no-return policy view and each sensor's newest format and closed sectors
                     "no_return": self._no_return_view()},
            # U3c (plan 2.9): the operating run's precondition rows (None elsewhere)
            "preconditions": self._preconditions_view(a) if self.operating else None,
            # PR-c2 console and records: the transport mode (also inside the lifted prompt), the live warnings
            # (duration_capped, run_time_short, withdraw_blocked, ...), the zero cap holding now (C2a) and, on the
            # full transport, what the preconditions covered (C5 start to insert, C11 test pallet, C13 unloaded)
            "transport_mode": self.transport_mode(),
            "warnings": [dict(w) for w in self.warnings],
            # an operating run's time: at 0 it closes once the running mission has ended
            "run_left_s": None if not self.operating or self.run_ends_ns is None
            else max(0, -((int(now_ns) - int(self.run_ends_ns)) // 10 ** 9)),  # rounded up: 0 is over
            "case_a_view": self._case_a_view_now(),  # refusal bundle 2 (plan 4): the adopted path while it runs
            "case_a_no_room": self.case_a_no_room,
            "lift_estimate": self.lift_view(),  # lift by drive time: never shown as a measured height
            "warning_counts": self.mission_warning_counts(),
            "prepare_wait": self._prepare_wait_view(self._t(now_ns)),
            "plan_wait": self._plan_wait_view(self._t(now_ns)),
            "approach_again": self._approach_again_view(),
            "live_search": self._live_search_view(self._t(now_ns)),
            "slam_wait": None if self._stale_wait is None else {
                "since_s": max(0.0, (int(now_ns) - self._stale_wait["since_ns"]) / 1e9), "limit_s": self.STALE_WAIT_S},
            "blocked_wait": self._with_side(self.core.blocked_wait(self._t(now_ns)), self._t(now_ns))
            if self.core.commands.status == "running" else None,
            "covered_wait": self.core.covered_wait(self._t(now_ns)) if self.core.commands.status == "running" else None,
            "cap_zero": None if self._cap_zero_now is None
            else dict(zip(("check", "direction", "reason"), self._cap_zero_now)),
            "precondition_scope": dict(PRECONDITION_SCOPE) if self.transport_mode() == "full" else None,
        }

    def set_pick_lift(self, lift) -> None:
        """Map placement D9: the next pick's plan, whole -- the core's targets, the tips' geometry, the pallet
        confirmation's load. Between missions only (``MapPlacement.request``)."""
        self.raised_lift, self.core.options.lift_plan = lift, lift.plan
        if self.operator_load is not None:
            load = {k: v for k, v in self.operator_load.items() if k not in ("carry_m", "pick_surface_m", "drop_surface_m")}
            if lift.plan is not None:
                load.update(carry_m=float(lift.plan.carry_command_m), pick_surface_m=float(lift.plan.pick_m))
                if lift.plan.drop_m > 0.0:
                    load["drop_surface_m"] = float(lift.plan.drop_m)
            self.operator_load = load

    def record_pick_lift(self) -> None:
        """The plan this pick goes by from here on, in the record: none for one off the floor."""
        plan = self.core._raised_plan()  # noqa: SLF001
        self._emit({"t": "lift_plan", "ns": int(self.clock()), "pick_m": 0.0 if plan is None else float(plan.pick_m),
                    "lift_plan": None if plan is None or self.raised_lift is None else self.raised_lift.record})

    def start_warnings(self, t: float) -> None:
        """PR-c2 (plan row 4b): a full transport whose row-4b approval cannot free a cargo state's scans on the board of
        now -- none written, or one bound to another boot, origin, epoch, calibration or LiDAR file, or its terms
        unmeasured (``InsideFreeGate.start_issues``, Codex PR-c2 impl round 2 P2) -- goes on with the existing obstacle
        handling over the body: one ``layer_inside_free_unconfirmed`` warning naming those states and why."""
        lift_ = self.raised_lift if self.core._raised_plan() is not None else None  # noqa: SLF001 -- this pick's (D9)
        for w in ([] if lift_ is None else lift_.warnings):
            # 17-a (plan 1.3): a raised pick goes on with what is not proven named
            self.warn(t, w["kind"], {k: v for k, v in w.items() if k != "kind"}, key=("lift", "plan"))
        for w in self.precondition_warnings:
            # refusal bundle 2 (plan 2.2): the assembly's nominal-value warnings, ahead of the transport-mode check
            self.warn(t, "precondition_unmeasured", {"precondition": w["precondition"], "file": w["file"],
                                                     "key": w["key"], "applied": w.get("applied"),
                                                     "line": w.get("line"),
                                                     # C11 (2026-12-12): the lift test's pallet and this run's
                                                     **{k: w[k] for k in ("tested_pallet", "pallet", "attended", "stop_check",
                                                                       "stop_check_why") if k in w}},
                      key=(w["file"], w["key"]))
        if not self.inside_free_start_check or self.transport_mode() != "full":
            return
        gate = self.inside_free
        issues = ({c: "no_approval" for c in ("loaded", "unloaded")} if gate is None
                  else gate.start_issues(getattr(self.host, "state", None)))
        self.inside_free_start_issues = dict(issues)  # the run's end names them (round 6 P2: the teleop rule's day)
        if issues:
            self.warn(t, "layer_inside_free_unconfirmed", {"states": sorted(issues), "reasons": dict(issues)})

    def transport_mode(self) -> str:
        """PR-c2 C6: ``s10`` (the stop at the carry height) or ``full`` (the full transport), from the core's option."""
        return "s10" if getattr(self.core.options, "s10_stop_at_lift", True) else "full"

    def _scan_sparse_view(self) -> dict:
        lay = self.real_layer
        sparse = getattr(lay, "sparse", None) if lay is not None else None
        if not isinstance(sparse, dict):
            return {}
        keys = ("since_s", "reason", "fraction", "usable_fraction", "min_fraction")
        return {str(s): {k: ep[k] for k in keys} for s, ep in sparse.items()}

    def _no_return_view(self) -> dict | None:
        lay = self.real_layer
        static = getattr(lay, "no_return_static", None) if lay is not None else None
        state = getattr(lay, "no_return_state", None) if lay is not None else None
        if static is None and not state:
            return None
        return {"policy": None if static is None else dict(static),
                "sensors": {str(s): {"mode": v["mode"], "closed": list(v["closed"])} for s, v in (state or {}).items()}}

    def _preconditions_view(self, a) -> dict:
        """The console's precondition rows (plan 2.9): the assembly's passed items, then the run-time ones -- C7 IMU,
        C8 D5 (the bypass, and without depth the per-pallet confirmation, which no bypass replaces) and the scan
        source's newest refusal. A row's state is ``pass``, ``blocked`` or ``bypassed`` (the scan row: ``note``), with
        the refusal as ``why``."""
        def row(cid, item, state, why=None):
            return {"id": cid, "item": item, "state": state, "why": why}

        bypass = self.bypass
        if "imu" in bypass:
            imu = row("C7", "imu", "bypassed", "imu:unqualified" if self.imu_unqualified else None)
        else:
            imu = row("C7", "imu", "blocked", "imu:unqualified") if self.imu_unqualified else row("C7", "imu", "pass")
        rows = [imu]
        # the bypass first: with a depth source too it turns the pocket check off (Codex U3c round 1 P2-3)
        if "d5_pocket" in bypass:
            rows.append(row("C8", "d5_pocket", "bypassed"))
        elif self.depth_source is not None:
            rows.append(row("C8", "d5_pocket", "pass"))
        else:
            rows.append(row("C8", "d5_pocket", "blocked", "d5_pocket:no_depth_source"))
        if self.depth_source is None:
            shown = self.operator_start is not None and self._start_shown(a)
            rows.append(row("C8", "pallet_confirm", "pass") if shown
                        else row("C8", "pallet_confirm", "blocked", "operator_start:unconfirmed"))
        # the scan source keeps its newest refusal after later frames are taken: told, not a block (``note``)
        refusal = self._scan_refusal_now()
        rows.append(row("C5", "scan", "note", None if refusal is None else str(refusal)))
        # refusal bundle 2 (plan 2.2): an item run on nominal values shows as warned, not passed, with every key
        warned = [dict(w) for w in self.precondition_warnings]
        warned_ids = {w["precondition"] for w in warned}
        return {"passed": [c for c in self.preconditions_passed if c not in warned_ids], "warned": warned,
                "load": self._operator_load_now(), "runtime": rows,
                "camera": None if self.camera_notice is None else dict(self.camera_notice)}

    def _scan_refusal_now(self):
        try:
            return None if self.scan_refusal is None else self.scan_refusal()
        except Exception:  # noqa: BLE001 -- a status line, never a reason to stop
            return None

    # --- 5c-2: relocalization (design 6) -------------------------------------------------------------------------
    @property
    def outputs_closed(self) -> bool:
        """The permit off or latched and no mission under way (design 6, 2b): the real pose hooks read without the
        age comparison then (their contract, PR 7; the rigs' fake hooks honour it)."""
        return self.permit.state in (ra.OFF, ra.LATCHED) and self.core.commands.status not in self.MISSION_ACTIVE

    def physical_stop(self, now_s: float) -> tuple:
        """The arbiter's stop evidence (design 6, 2b): the link fresh and the MCU sample stand -- no SLAM term."""
        return bool(self.host.health(int(now_s * 1e9)).fresh), self.stand_since_ns is not None

    def rearm_stand(self, now_ns: int):
        """The rearm's stand (design 6, 2b): (since, boot) of the MCU sample stand, or None."""
        s = self.host.state
        return None if self.stand_since_ns is None or s is None else (self.stand_since_ns, s.boot_id)

    def _declared(self) -> bool:
        return self.declared_epoch is not None and self.declared_epoch == self.link.a.session_epoch

    def _speed_cap(self) -> float:
        """The rear-axle command cap: 0.06 m/s while slam or f1 is bypassed or the session carries a declaration (6, 7b;
        f1: 7c-2b, lead #623 decision 2) -- the position itself is in doubt then, on every leg. Where the pallet is not
        checked by the camera's pocket gate (the d5_pocket bypass, B, C), it is 0.06 at the pallet alone: the insert, the
        extract, the withdraw and an approach's last ``NEAR_PALLET_M`` (lead 2026-12-24; C whatever the session toggle,
        its depth is the spec's). The way there, the transport and the way home keep the session's cap."""
        low, full = self._b_speed_cap(), self.max_speed_mps
        # (a start from a stand alone may ask more: ``_start_speed``)
        if self._b_softer():
            return min(low, self.INSERT_SLOW_MPS)
        if "slam" in self._tick_bypass or "f1" in self._tick_bypass or self._declared():
            return low
        kind, phase = self.core.mission_kind, self.core.ms.phase
        if not ("d5_pocket" in self._tick_bypass or kind in ("B", "C")) or phase in ("transport", "return_home"):
            return full
        if phase != "approach":
            return low
        if kind == "B":
            return self._b_approach_cap(low, full)
        left = getattr(self.core.trackers.get(phase), "leg_remaining_m", None)
        if left is None:
            return low
        # (the speed from which NEAR_PALLET_DECEL_MPS2 is back at the low one where the last stretch begins)
        return min(full, math.sqrt(low ** 2 + 2.0 * self.NEAR_PALLET_DECEL_MPS2 * max(
            0.0, float(left()) - self.NEAR_PALLET_M)))

    NEAR_PALLET_M = 0.5
    NEAR_PALLET_DECEL_MPS2 = 0.1
    BACK_OFF_SLOW_M = 0.03  # the straight back out is at the low speed this far before its end: past it the check lets no more
    NEAR_STEP_MPS = 0.15  # the short moves nearer the pallet to read it (lead 2026-12-30); the insert keeps 0.06
    slow_steps_file = None  # while it is there, those and the straight back out from too near at the low speed as before
    _slow_steps = (None, False)

    def _b_approach_cap(self, low: float, full: float) -> float:
        """B's approach: the fastest speed whose whole stop, with the reading's slack, still fits from here -- off the
        pallet's outline and inside the confirmed area, as the write check asks (``_b_sweep_refusal``). C's move nearer to
        read (``relook_m``) is chosen by the low speed's stop, so its end is reached at that; before it up to ``NEAR_STEP_MPS``.
        The straight back out from too near keeps the low speed until the blades are out of the outline, and is down at it again
        where the outline is asked about again."""
        fz = self.frozen
        if fz is None or fz.kind != "B":
            return low
        step, back = (fz.b or {}).get("relook_m"), self._b_backing_off()
        if step is not None or back:
            if self._slow_steps[0] is not fz:  # asked once a move
                self._slow_steps = (fz, self.slow_steps_file is not None and self.slow_steps_file.exists())
            if self._slow_steps[1] or back and (step is not None or not self._b_blades_out()):
                return low
            if back:
                left = self._b_off[1] - float(self.core.trackers["approach"].progress_m()) - self.BACK_OFF_SLOW_M
                full = min(full, math.sqrt(low ** 2 + 2.0 * self.NEAR_PALLET_DECEL_MPS2 * max(0.0, left)))
            else:
                full = max(low, min(full, self.NEAR_STEP_MPS))
        if self._b_sweep_at(self._b_read_at(full)) is None:
            return full
        fits, over = low, full  # (half a millisecond each: three looks, to within an eighth of the way between)
        for _ in range(3):
            v = 0.5 * (fits + over)
            if self._b_sweep_at(self._b_read_at(v)) is None:
                fits = v
            else:
                over = v
        return fits

    def _b_speed_cap(self) -> float:
        """The command cap at the pallet (A's supervised one), whatever mission runs now: the confirmation and the
        preparation size B's reach at the pallet by it (Codex 10b-2 impl round 6 P2)."""
        return min(self.max_speed_mps, self.declared_speed_mps)

    def _tracker(self):
        return None if self.core.slam is None else self.core.slam.get("tracker")

    def _hold_key(self):
        """The running hold's key -- (mission id, the tracker's releases so far, hold start) -- or None when not
        holding. The release count makes a hold begun again at the same pose a new hold (Codex transport plan round
        17 P1: the start is an odometry pose, not a time)."""
        tr = self._tracker()
        if tr is None or getattr(tr, "mode", None) != "holding":
            return None
        start = getattr(tr, "_hold_start", None)
        mid = getattr(self.core, "hold_mission_id", None)
        return (self.core.commands.mission_id if mid is None else mid, len(getattr(tr, "release_log", ()) or ()),
                None if start is None else tuple(float(v) for v in start))

    def hold_limit_now(self) -> float:
        """Transport plan PR-a 5: the hold's travel limit now -- ``HOLD_MAX_M``, or this hold's extract allowance. The
        tracker (``slam_rear``), the readiness's SLAM view and the loop's three hold checks all read this one value."""
        key = self._hold_key()
        if self.hold_allowance.key is not None:
            # refusal bundle 1 (plan 2.3): the allowance as it was before a stop or a release discards it
            self._allowance_seen = (self.hold_allowance.key, self.hold_allowance.value)
        if self.outputs_closed or (self.hold_allowance.key is not None and key != self.hold_allowance.key):
            self.hold_allowance.discard()  # closed outputs, a release, another mission or a new hold end it
        limit = self.hold_allowance.limit(key)
        if key is not None:
            self._hold_seen = (key, float(limit))
        return limit

    def _hold_extract_grant(self, t: float) -> None:
        """At the extract's first tick under a hold: h0 (the hold's travel so far) and the extract path's length give
        the allowance; its first extension past the base is one record line."""
        core = self.core
        tracker = core.trackers.get("extract") if core.ms.phase == "extract" and core.trackers else None
        key = self._hold_key()
        if tracker is None or key is None or self.outputs_closed:
            return
        h0 = float(getattr(self._tracker(), "hold_travel_m", 0.0))
        poses = np.asarray(tracker.path_arrays()[0], dtype=float)
        length = float(np.hypot(*np.diff(poses[:, :2], axis=0).T).sum()) if len(poses) > 1 else 0.0
        value = self.hold_allowance.grant(key, h0, length)
        if value is not None and value > self.hold_allowance.base_m:
            self.warn(t, "hold_extract_allowance", {"h0_m": h0, "extract_m": length, "limit_m": value})

    def _new_epoch(self, t: float) -> None:
        self.epoch += 1
        self.t_epoch = float(t)
        self._last_scan = None
        self._fresh_ns = None  # the freshness evidence is the new epoch's own (6, 4; round 6 P1)
        self._processed_rx_ns = None

    def _sync_relocalization(self, now_ns: int, t: float) -> None:
        """Design 6, 1: open the core's newest generation once; the tracker's and the core's reset once no mission is
        under way."""
        gen = self.core.relocalize_generation()
        if gen is not None and gen != self.reloc_gen:
            self._open_relocalization(now_ns, t, gen)
        if self._reloc_reset_due and self.core.commands.status not in self.MISSION_ACTIVE:
            self._reloc_reset_due = False
            tr = self._tracker()
            if tr is not None and hasattr(tr, "reset_for_relocalization"):
                tr.reset_for_relocalization()
            self.core.relocalization_reset(t)
            self.reloc_events.append({"t": float(t), "event": "reset", "generation": self.reloc_gen})

    def _open_relocalization(self, now_ns: int, t: float, gen: int) -> None:
        self.reloc_gen = gen
        if self.attempt is not None:
            self._attempt_end(t, "refused", "relocalize_superseded")
        self._end_still()
        self.stand_since_ns = None
        if self.operator_start is not None:
            self.operator_start.void("relocalize")
        self.provenance = None
        if self.real_layer is not None:
            self._reset_layer(now_ns)
        if self._epoch_mode:
            self._new_epoch(t)
            self.slam_source.relocalize(self.epoch)
        self._reloc_reset_due = True
        self.reloc_events.append({"t": float(t), "event": "opened", "generation": gen, "epoch": self.epoch})

    def _start_place_request(self, msg: dict, disarmed: bool):
        """The person's word on where the truck stands: kept with the wheels' counts for the run's next start, which
        begins there (the odometry and the obstacle grid are laid out at the start)."""
        if self.start_choice is None or self.leave_place is None:
            return "start_place_known", {}
        if msg["id"] != self.start_choice["id"]:
            return "stale_start_choice", {}
        if self.core.commands.status in self.MISSION_ACTIVE:
            return "mission_active", {}
        if not disarmed:
            return "armed", {}
        if self.stand_since_ns is None:
            return "not_still", {}
        pose = tuple(float(v) for v in msg["pose"])
        if not self.leave_place(pose, "person"):
            return "start_place_not_written", {}
        self.start_choice["said"] = True
        self._emit({"t": "start_place_said", "id": msg["id"], "pose": list(pose)})
        return None, {"restart": True}

    def _attempt_request(self, kind: str, msg: dict, now_ns: int):
        """relocalize_confirm / relocalize_declare (design 6, 5): answered at once; the verdict on real_status."""
        t = self._t(now_ns)
        self._sync_relocalization(now_ns, t)
        gen = self.core.relocalize_generation()
        if gen is None:
            return "no_relocalization", {}
        if int(msg["generation"]) != gen:
            return "stale_relocalization", {}
        if self._reloc_reset_due or self.reloc_gen != gen:
            return "mission_active", {}
        if self.permit.state not in (ra.OFF, ra.LATCHED):
            return "armed", {}
        if self._console_disarm or self._emergency_pending():
            return "emergency_pending", {}  # impl round 4 P1: a DISARM taken in this batch, or a STOP/DISARM queued
        if self.stand_since_ns is None or not self.host.health(now_ns).fresh:
            return "not_still", {}  # the stand and its link on the clock now (impl round 5 P1)
        if self.start_rear is None or self.rear_offset_m is None:
            return "no_start_pose", {}
        # PR 7 design 6.1, 2: the source's own acceptance, asked before anything changes (no attempt ended, no layer
        # cut): a confirmation needs a `ready` source, a declaration no seed in progress
        hil = self._hil_watch()
        if hil is not None and not hil[0]:
            return "hil_check_lost", {}  # 7r plan 3: nothing completes while it is lost
        if not self._source_accepts(kind):
            return ("slam_not_ready" if kind == "relocalize_confirm" else "seed_in_progress"), {}
        if self.attempt is not None:
            self._attempt_end(t, "refused", "relocalize_superseded")
        self._attempt_serial += 1
        lease = self.link.a.lease
        self.attempt = {"kind": "confirm" if kind == "relocalize_confirm" else "declare", "generation": gen,
                        "attempt": self._attempt_serial, "lease_id": None if lease is None else lease.lease_id,
                        "control_gen": self.link.a.control_gen, "bypass": frozenset(self.bypass),
                        "stand": self.stand_since_ns, "t": t, "reference": False, "seeded": False,
                        # a DISARM taken after this voids it (impl round 3: the taken ones counted, not the queue)
                        "disarms": self._disarms_taken,
                        # 6.1, 2: the declaration completes on its seed's end state (a source that reports them)
                        "seed_states": self._seed_states(), "seed_epoch": None, "seed_id": None, "seed_end": None,
                        "hil_round": None if hil is None else hil[1]}
        if self.real_layer is not None:
            self._reset_layer(now_ns)  # the scans from before the truck was carried are cut (6, 5; round 2 P1-1)
        if self.attempt["kind"] == "confirm" and self._epoch_mode:
            self.slam_source.request_processed(self.epoch, self._attempt_serial, not_before=t)
        self.relocalize_status = {"generation": gen, "attempt": self._attempt_serial, "kind": self.attempt["kind"],
                                  "state": "waiting", "reason": None, "start_pose_m": None, "start_pose_deg": None}
        return None, {"generation": gen, "attempt": self._attempt_serial}

    def _source_accepts(self, kind: str) -> bool:
        """The source's side-effect-free acceptance (``can_confirm()`` -> bool: ready; ``can_seed()`` -> bool: no seed
        in progress), when it has one; the refusal codes are the loop's own (the console's texts)."""
        if self.start_choice is not None:
            return False  # where the truck stands is not known: neither its scans' word nor the start's goes for it
        if not self._epoch_mode:
            return True
        ask = getattr(self.slam_source, "can_confirm" if kind == "relocalize_confirm" else "can_seed", None)
        return True if ask is None else ask() is True

    def _seed_states(self) -> bool:
        return self._epoch_mode and callable(getattr(self.slam_source, "seed_state", None))

    def _attempt_deadline(self, a: dict) -> float:
        """6.1, 2: an attempt's last instant (core s). A confirmation, and a declaration on a source without seed end
        states, has 3 s from its acceptance; a declaration on one with them has the 20 s seed limit plus 0.5 s from
        its acceptance, and once its end state is seen the commit within 0.5 s of it (Codex 7c-1b-1 round 1 P3)."""
        if a["kind"] == "declare" and a.get("seed_states"):
            limit = a["t"] + SEED_WAIT_S + DECLARE_COMMIT_S
            end = a.get("seed_end")
            return limit if end is None else min(limit, end[2] + DECLARE_COMMIT_S)
        return a["t"] + RELOCALIZE_WAIT_S

    def _latch_blocks(self) -> bool:
        return self.manual_only is not None and "slam" not in self._tick_bypass

    def _f1_blocks(self) -> bool:
        return self.f1_block is not None and "f1" not in self._tick_bypass

    def _start_gate(self):
        """The arbiter's start gate (6.1, 2 and 7), read at each judgement by the request check, the AUTO entry and
        (through ``_start_blocked``) the Context: ``(F1 block ∧ f1 off) ∨ (manual_only ∧ slam off)``. On the real path
        F1 lives here, not in the arbiter's one-way ``start_block``: the gate's refusals leave the field recovery's
        report open, and an f1 bypass toggled in the session is read at once (7c-2b)."""
        if self._f1_blocks():
            return {"reason": "operator_placed_start", "source": "f1", **self.f1_block}
        if not self._latch_blocks():
            return None
        return {"reason": "operator_placed_start", "source": "manual_only", **self.manual_only}

    def _start_blocked(self) -> bool:
        """6.1, 2 / 7: the one expression the three boundaries read -- the arbiter's own one-way block (never set on the
        real path), F1 with the f1 bypass off, or the latch with the slam bypass off."""
        return (getattr(self.link.a, "start_block", None) is not None or self._f1_blocks()
                or self._latch_blocks())

    def _attempt_end(self, t: float, state: str, reason) -> None:
        a = self.attempt
        self.attempt = None
        if a is None:
            return
        self.relocalize_status.update(state=state, reason=reason)
        self.reloc_events.append({"t": float(t), "event": state, "reason": reason, "attempt": a["attempt"],
                                  "kind": a["kind"]})
        # refusal bundle 1 (plan 2.5): the void stays; the operator's next declaration is the retry
        if reason == "relocalize_voided:seed:seed_moved":
            self.warn(t, "seed_moved", {"attempt": a["attempt"], "declaration": a["kind"]}, key=a["attempt"])
        elif reason == "relocalize_moved":
            self.warn(t, "relocalize_moved", {"attempt": a["attempt"], "declaration": a["kind"]}, key=a["attempt"])

    def _hil_watch(self):
        """PR 7 7r plan 3: ``(held, round)`` of the HIL check now -- the round raised at every loss and every boot
        change the HIL transport shows -- or None off HIL (another client). Read at each tick's receive, when an
        attempt starts and in its every void check, the last just before it completes."""
        if not self._hil_client:
            return None
        tr = self.transport
        held = getattr(tr, "hil_plant", False) is True
        # the transport's loss count too: a loss and a new boot within one read leave only the new boot showing
        seen = (held, getattr(tr, "hil_boot", None) if held else None, getattr(tr, "hil_losses", 0))
        if self._hil_seen is not None and seen != self._hil_seen:
            self.hil_check_round += 1
            self._emit({"t": "hil_check", "held": held, "boot": seen[1], "round": self.hil_check_round,
                        "ns": int(self.clock())})
        self._hil_seen = seen
        return held, self.hil_check_round

    def _attempt_void(self, now_ns: int, t: float):
        a, arb = self.attempt, self.link.a
        if self.real_layer is not None and self.real_layer.watchdog(t) in LAYER_ENDS:
            return "relocalize_voided:layer"  # the fault before any unlock (round 3 P2-2)
        if a.get("hil_round") is not None:
            # 7r plan 3 (Codex plan round 4 P1): a completion while the HIL check was lost, or across a boot change, is
            # no evidence -- whatever the source (the synthetic HIL too)
            hil = self._hil_watch()
            if hil is None or not hil[0] or hil[1] != a["hil_round"]:
                return "hil_check_lost"
        if arb.lease is None or arb.lease.lease_id != a["lease_id"] or not self._lease_valid(now_ns):
            return "relocalize_voided:lease"
        if arb.control_gen != a["control_gen"]:
            return "relocalize_voided:control"
        if self.permit.state not in (ra.OFF, ra.LATCHED):
            return "relocalize_voided:armed"
        if frozenset(self.bypass) != a["bypass"]:
            return "relocalize_voided:bypass"
        if self.stand_since_ns != a["stand"]:
            return "relocalize_moved"
        if self._disarms_taken != a["disarms"]:
            # impl rounds 2-4: a DISARM taken since (a STOP taken moves the control generation); one still waiting in
            # the channel holds the commit until the arbiter has judged it (_emergency_pending); a viewer's connection
            # does not count
            return "relocalize_voided:emergency"
        return None

    def _emergency_pending(self) -> bool:
        with self.channels.lock:
            return bool(getattr(self.channels, "_stops", None)) or bool(getattr(self.channels, "_disarms", None))

    def _commit_void(self, t: float, closing: bool = True):
        """Just before a commit (the source's seed, the generation's close): the attempt's own voids and then the
        lease judged on the clock now with the channel's pending connection changes (impl round 1 P1-1: a lease
        expired or a disconnect queued since the tick began)."""
        a = self.attempt
        now_ns = int(self.clock())
        t_now = self._t(now_ns)
        if self._emergency_pending():
            return "wait"  # a STOP or DISARM waiting: no commit until it is judged (impl round 4 P2)
        why = self._attempt_void(now_ns, t_now)  # the layer's watchdog at the commit's own instant (impl round 3 P1-2)
        if why is None and not self.host.health(now_ns).fresh:
            why = "relocalize_voided:link"  # the stand's own evidence on the clock now (impl round 5 P1)
        if why is None and self._bypass_refusal(a["lease_id"], now_ns) is not None:
            why = "relocalize_voided:lease"
        # impl round 2 P1-2/P1-3: the limit, the freshness and the layer on the clock now, not the tick's start
        lay = self.real_layer
        if why is None and closing and lay is not None and (not lay.worker.alive or not lay.ok(t_now)):
            why = "relocalize_voided:layer"
        if why is None and t_now > self._attempt_deadline(a):
            why = "relocalize_timeout"
        prov = self.provenance
        if why is None and closing and a["kind"] == "confirm" and not self._bypassed("slam") and (
                prov is None or t_now - prov[3] > ra.SLAM_MAX_AGE_S):
            why = "relocalize_stale"
        return why

    def _declare_apply(self, now_ns: int, t: float, loaded: bool) -> None:
        """The declaration's pose (design 6, 5 / 7b), on its first judgement, before the source's replies: the source
        seeded at the start's base_link pose, a synthetic processed reply alone through the core."""
        a = self.attempt
        target = base_from_rear(self.start_rear, self.rear_offset_m)
        odom = tuple(float(v) for v in self.core.hooks.slam_odom_base())
        c = tuple(float(v) for v in compose(target, invert(odom)))
        with self.channels.lock:  # the check and the seed under one lock: no connection change slips between
            why = self._commit_void(t, closing=False)  # the layer was just cut: its result is judged at the close
            if why == "wait":
                return  # seeded on a later tick, once the waiting STOP/DISARM is judged
            if why is not None:
                self._attempt_end(t, "refused", why)
                return
            self._new_epoch(t)
            seed_id = self.slam_source.seed(self.epoch, target, t)
            # issued: never a second seed for this attempt (Codex 7c-1b-1 round 1 P2-3)
            a["seed_epoch"], a["seed_id"] = self.epoch, seed_id
            # 6.1, 7: the seed recorded as the source took it (a seed cancelled before its frame went out is still
            # the session's last seed)
            self.seed_log.append({"session_epoch": self.link.a.session_epoch, "generation": a["generation"],
                                  "attempt": a["attempt"], "epoch": self.epoch, "seed_id": seed_id, "declared": False,
                                  "t": float(t)})
            # the mark, the cap and the record from the seed on, before anything else can fail (impl rounds 1-2)
            self.declared_epoch = self.link.a.session_epoch
            self.reloc_events.append({"t": float(t), "event": "relocalize_seeded", "generation": a["generation"],
                                      "attempt": a["attempt"], "odom_from_base": list(odom),
                                      "start_rear": list(self.start_rear), "base_target": list(target)})
        reply = SimpleNamespace(scan_id=-1, stamp_s=float(t), status="processed", map_from_odom=c, slam_wall_s=None,
                                epoch=self.epoch, attempt=None)
        tr = self._tracker()
        before = None if tr is None else tr.applied
        try:
            self.core.slam_replies(t, [(reply, {"source": "operator_declared"}, None, None)], loaded)
        except Exception:
            self._attempt_end(t, "refused", "relocalize_declare_failed")  # seeded once, never retried (round 1 P2-3)
            raise
        self._last_stamp = float(t) if self._last_stamp is None else max(self._last_stamp, float(t))
        if tr is not None and tr.applied is not before:
            self.provenance = (self.epoch, None, "operator_declared", float(t))
        a["seeded"] = True

    def _filter_replies(self, t: float, raw) -> list:
        """Design 6, 4: the replies the core may take (the epoch mode only)."""
        tr = self._tracker()
        out = []
        has_received = tr is not None and tr.received is not None
        for item in raw:
            reply = item[0]
            ep = getattr(reply, "epoch", None)
            ep = 0 if ep is None else int(ep)
            stamp, sid = float(reply.stamp_s), int(reply.scan_id)
            lo, hi = _evidence(reply)
            why = None
            if ep != self.epoch:
                why = "epoch"
            elif lo < self.t_epoch:
                why = "before_epoch"
            elif lo < self._evidence_floor_s:
                why = "before_scan_boundary"
            elif hi > t + 1e-9:
                why = "future"
            elif self._last_stamp is not None and stamp < self._last_stamp:
                why = "out_of_order"
            elif self._last_scan is not None and sid <= self._last_scan:
                why = "repeated"
            elif reply.status == "skipped" and not has_received:
                why = "skipped_first"  # a processed earlier in this batch counts (impl round 1 P2-2)
            if why is not None:
                self.reloc_dropped[why] += 1
                continue
            self._last_stamp, self._last_scan = stamp, sid
            out.append(item)
            if reply.status == "processed":
                has_received = True
                # the age from this reply's first beam's earliest instant, this reply's own (Codex 7c-1b-1 round 1 P1:
                # a later reply's Flo may be earlier than an older one's; the evidence is the newest reply, as the
                # provenance is, never a max over replies)
                self._fresh_ns = self.start_ns + int(round(lo * 1e9))
                a = self.attempt
                if (a is not None and a["kind"] == "confirm" and getattr(reply, "attempt", None) == a["attempt"]
                        and lo >= a["t"]):
                    a["reference"] = True
        return out

    def _slam_step(self, now_ns: int, t: float, loaded: bool) -> None:
        """This tick's SLAM replies into the core (the epoch mode: the declaration first, then the filtered replies,
        the applied correction's provenance kept)."""
        raw = self.slam_source.replies(now_ns)
        if not self._epoch_mode:
            self.core.slam_replies(t, raw, loaded)
            return
        if self.attempt is not None and self.attempt["kind"] == "declare" and self.attempt["seed_epoch"] is None:
            self._declare_apply(now_ns, t, loaded)
        passed = self._filter_replies(t, raw)
        tr = self._tracker()
        self.core.slam_replies(t, passed, loaded)
        self._docking_rows(now_ns, t, passed)
        if any(it[0].status == "processed" for it in passed):
            # refusal bundle 1 (plan 2.4; Codex impl rounds 1-2 P1): the clock once the tracker has taken this read's
            # processed reply into ``received`` -- no earlier than its receipt; the stale wait ends only on one taken in
            # before its deadline
            self._processed_rx_ns = int(self.clock())
        # the applied correction's source (impl round 1 P2-2): outside a hold every processed becomes applied, so the
        # batch's last processed is it -- a later skipped only refreshes the stamp; under a hold nothing was applied
        last = next((it[0] for it in reversed(passed) if it[0].status == "processed"), None)
        if last is not None and tr is not None and getattr(tr, "mode", None) != "holding":
            self.provenance = (self.epoch, getattr(last, "attempt", None), int(last.scan_id), _evidence(last)[0])

    def _docking_end_row(self, now_ns: int, end) -> None:
        """What the docking ended on, before the mission's end takes its records away."""
        st = self.core.state
        self._emit({"t": "docking_end", "ns": int(now_ns), "phase": self.core.ms.phase, "outcome": end[0], "reason": end[1],
                    **{k: st.get(k) for k in ("insert_side", "insert_side_max_m", "insert_along_max_m", "slam_jumps")}})

    deck_seen = None  # what the camera last read of the pallet on this way in (``_deck_look_tick``); shown
    _deck_rows = "deck_track"  # the name its rows go by

    def _deck_look_tick(self, now_ns: int, rear) -> None:
        """The camera on the pallet's deck while the forks go in (docs/plans/2026-12-26-insert-deck-tracking.md): ``deck_track`` per
        read, ``deck_track_end`` when the insert is over. Recorded and shown; the insert is steered by it only with the switch
        insert_steer (``DeckLook.seen`` -> ``MissionCore.insert_sight``). The pallet put down is looked at the same way as the forks
        come out of it (``put_look``, ``put_look_end``): records alone, ``by_map`` against ``face`` how it stands off its place."""
        self.core.insert_sight = self._insert_ends = None
        look = None if self.recognition is None else getattr(self.recognition.s, "deck_look", None)
        if look is None:
            return
        name = self._deck_rows
        try:
            phase, pallet = self.core.ms.phase, None
            if self.core.commands.status in self.MISSION_ACTIVE:
                # on a platform: not read yet, the nominal mount stands 6 cm too low for it
                if phase == "insert" and not self._raised_pick():
                    pickup = self.core.pocket.get("planning_pickup")
                    pallet = None if pickup is None else (float(pickup.x_m), float(pickup.y_m), float(pickup.yaw_rad))
                elif phase == "withdraw" and not self.core._raised_drop_real():  # noqa: SLF001
                    pallet = self.core.placed_pose_now()
            if phase != "insert" or pallet is None:
                self.core.insert_seen_depth_m = None
            if pallet is None:
                self.deck_seen = None
                done = look.end()
                if done is not None:
                    self._emit({"t": f"{name}_end", "ns": int(now_ns), **done})
                return
            name = self._deck_rows = "deck_track" if phase == "insert" else "put_look"
            s, g = self.recognition.s, self.core.geometry
            off = float(s.rear_offset_m)
            face = face_from_rear(tuple(float(v) for v in rear), pallet, float(g.pallet_depth_m))
            by_map = (face[0] - off, face[1], face[2])
            row = look.step(now_ns, by_map, float(g.axle_to_fork_tip_m) - off, self.odom_pose, -off,
                            self.samples[-1].host_ns if self.samples else None)
            seen = self.core.insert_sight = getattr(look, "seen", None) if phase == "insert" else None
            self.core.insert_sight_n = getattr(look, "seen_n", 0)
            self._insert_ends = self._insert_ends_as_seen(getattr(look, "newest", None), by_map, off) if phase == "insert" else None
        except Exception as exc:  # noqa: BLE001 -- a record's failure is never the insert's
            self._emit({"t": name, "ns": int(now_ns), "why": f"failed:{type(exc).__name__}"})
            return
        if row is not None:
            ends = {} if self._insert_ends is None else {"ends_gap_m": self._insert_ends["gap_m"]}
            self._emit({"t": name, "ns": int(now_ns), "by_map": list(by_map), "steered_by": seen, **row, **ends})
            if row.get("face") and phase == "insert":
                self.deck_seen = {k: row[k] for k in ("tip_m", "side_m", "gap_m", "yaw_deg")} | {"steers": seen is not None, **ends}
                self.core.insert_seen_depth_m = -float(row["tip_m"])

    # docs/plans/2026-12-29-lines-up-again.md. From the stand, 24 cm out, half of the ways in that would touch are told; from here
    # nine of ten (mock, the camera's own error on it). Nearer than TO the stop would end in the pocket's mouth
    ASIDE_FROM_M, ASIDE_TO_M = 0.10, 0.02
    ASIDE_READ_S = 2.5  # a read is asked for each second: one missed is waited past, a camera that reads no more is not gone by
    ASIDE_GAP_M = 0.012  # the blades 34 mm off the middle of the openings (lead 2026-12-29)
    _insert_ends = None  # where the blades come to by the camera's newest reads, going straight on (``_insert_ends_as_seen``)
    _aside_said = None  # the mission it was said of
    ASIDE_CLOSE_S, _aside_close_ns = 1.0, -(10 ** 18)  # its record's close, not written, is asked for again this often

    def _insert_ends_as_seen(self, newest, by_map, rear_offset_m: float) -> dict | None:
        """The room left beside the blades at the insert's end, by where the camera's last reads have the truck (its side and its
        heading off the way in, ``DeckLook.newest``) and going straight on from there. On the truck's seven ways in of 2026-12-28 it
        told the end from 10 cm out to 3 mm (rms), from 25 cm to 4. The face is as near as the map or the camera has it;
        ``tips_to_face_m``: of the nearer blade."""
        from forklift_core.perception.pallet_geometry import target_insertion_depth_m

        fit = None if newest is None else self._c_fit(self._c_stop_error_m())
        if fit is None or not fit.ready or fit.m_eff_m is None:
            return None
        g, s = self.core.geometry_for_c(), self.recognition.s
        side, off, read_ns, by_camera = newest
        tip, by_map = float(g.axle_to_fork_tip_m), by_map[0] + rear_offset_m
        to_face = min(by_map, by_camera)
        ahead = min(by_map - tip, by_camera - tip * math.cos(off) - self._blades_half_m() * abs(math.sin(off)))
        deep = target_insertion_depth_m(float(s.spec.deck_depth_m), g.carriage_limit_m, g.insertion_reserve_m, g.kind_insert_m)
        face, end = (side + math.tan(off) * (to_face + d) for d in (0.0, deep))
        return {"side_m": side + math.tan(off) * tip, "yaw_deg": math.degrees(off), "tips_to_face_m": ahead, "read_ns": int(read_ns),
                "gap_m": float(fit.m_eff_m) - max(abs(face), abs(end)), "ends_side_m": end}

    def _insert_aside(self, now_ns: int) -> bool:
        """The camera has the blades end at a leg, and the tips are still before the pallet: this way in ends here and the joined
        start lines up again (``_go_blocked_again``). Steered by the camera, without a start that goes on by itself or with the file
        ``goes_in_aside`` it is recorded alone; with no word of the camera nothing changes."""
        core, seen, rl = self.core, self._insert_ends, self._relook
        mid = core.commands.mission_id
        if (seen is None or self._aside_said == mid or not self._inserting()
                or not self.ASIDE_TO_M <= seen["tips_to_face_m"] <= self.ASIDE_FROM_M or seen["gap_m"] >= self.ASIDE_GAP_M
                or int(now_ns) - seen["read_ns"] > self.ASIDE_READ_S * 1e9):
            return False
        file_ = getattr(self.recognition.s, "goes_in_aside", None)
        back = (core.insert_sight is None and rl is not None and bool(rl.get("goes_on")) and rl.get("state") == "gone_in"
                and rl.get("step") == "in" and rl.get("in_mission") == mid and not (file_ is not None and file_.exists()))
        self._aside_said = mid
        self._emit({"t": GO_ASIDE, "ns": int(now_ns), "mission_id": mid, "goes_back": back, "tips_to_face_m": seen["tips_to_face_m"],
                    "side_m": seen["side_m"], "yaw_deg": seen["yaw_deg"], "ends_side_m": seen["ends_side_m"], "ends_gap_m": seen["gap_m"]})
        return back

    GYRO_BATCH_S = 0.2

    def _gyro_take(self) -> None:
        """The gyro's samples up to now into the held heading; those of the approach and the insert kept for the record."""
        g = self.gyro_source
        if getattr(g, "keep_gyro", None) is None:
            return
        g.keep_gyro(True)
        got = g.drain_gyro()
        if self._gyro_on:
            self._gyro_rows += got
        for s in got:
            self.held_heading.push_gyro(int(s[0]), s[2:5])

    _held_phase = None  # of the last STATE: the approach's hold and the insert's are told apart

    def _held_before(self, held, state, rx_ns: int) -> dict:
        """The gyro's samples up to this STATE, in the hold or out of it, and what the odometry's step needs. Whatever
        fails here is the wheels' to turn: the STATE is taken as ever."""
        try:
            tr = self._tracker()
            phase = self.core.ms.phase
            on = tr is not None and tr.mode == "holding" and phase in ("approach", "insert") and not held.off()
            if held.on and (not on or phase != self._held_phase):
                self._emit({"t": "held_heading", "ns": rx_ns, "mission_id": self.core.commands.mission_id, "phase": self._held_phase,
                            **held.take_row(rx_ns)})
            self._held_phase = phase
            # the axis is watched by the tilt watch's samples: without it the gyro's is not known
            held.refused = "imu_bypassed" if self._bypassed("imu") else None if self.imu_off is None else "imu_off"
            held.begin(on)
            self._gyro_take()
            c_ = self.book.confirmed
            return held.timing(rx_ns=rx_ns, lift_m=float(lift_of(self, state)),
                               drive_zero=c_ is None or float(c_.speed_mps) == 0.0)
        except Exception as exc:  # noqa: BLE001
            held.failed(exc)
            return {"rx_ns": rx_ns}

    def _held_step(self, held, step, rx_ns: int):
        """The odometry's step with B's heading over its hold turned by the gyro."""
        try:
            step = held.after(step)
            stand = held.stand_row(rx_ns)
            if stand is not None:
                self._emit({"t": "gyro_stand", "ns": rx_ns, **stand})
        except Exception as exc:  # noqa: BLE001
            held.failed(exc)
        return step

    def _docking_rows(self, now_ns: int, t: float, passed) -> None:
        """docs/plans/2026-12-17-insert-follow-slam.md 3.6: what the SLAM said and the gyro measured on the approach and
        the insert, held or followed -- ``docking_slam`` per processed answer, ``imu_gyro`` in batches of raw samples.
        Records only."""
        tr, phase = self._tracker(), self.core.ms.phase
        on = phase in ("approach", "insert")
        gyro, keep = self.gyro_source, getattr(self.gyro_source, "keep_gyro", None)
        if keep is not None:
            if on and not self._gyro_on:
                self._gyro_on, self._gyro_ns = True, int(now_ns)
                keep(True)
                self._gyro_rows = []
            elif self._gyro_on and (not on or now_ns - self._gyro_ns >= int(self.GYRO_BATCH_S * 1e9)):
                if self.held_heading is None:
                    samples = gyro.drain_gyro()
                else:  # taken as the STATEs came
                    samples, self._gyro_rows = self._gyro_rows, []
                if samples:
                    self._emit({"t": "imu_gyro", "ns": int(now_ns), "phase": phase, "samples": [list(v) for v in samples]})
                self._gyro_ns = int(now_ns)
                if not on:
                    self._gyro_on = False
                    keep(self.held_heading is not None)
        last = next((it[0] for it in reversed(passed) if it[0].status == "processed"), None)
        if not on or last is None or tr is None or getattr(tr, "applied", None) is None:
            return
        odom = [float(v) for v in self.core.hooks.slam_odom_base()]
        rear = None if self._rear_now is None else [float(v) for v in self._rear_now]
        self._emit({"t": "docking_slam", "ns": int(now_ns), "time_s": float(t), "phase": phase,
                    "scan_id": int(last.scan_id), "stamp_s": float(last.stamp_s),
                    "received": [float(v) for v in tr.received[0]], "applied": [float(v) for v in tr.applied[0]],
                    "jump": getattr(tr, "jump", None) is not None, "mode": tr.mode, "odom": odom, "rear": rear})

    def _start_gap(self, rear):
        """(distance m, |yaw| rad) of a rear-axle pose from the registered start."""
        sx, sy, syaw = self.start_rear
        return (math.hypot(float(rear[0]) - sx, float(rear[1]) - sy),
                abs(math.atan2(math.sin(float(rear[2]) - syaw), math.cos(float(rear[2]) - syaw))))

    def _mission_start(self):
        """10b-2 (plan 1.12): (kind, start reference) of the accepted or frozen mission -- A: ("A", None), the tape
        start; B: the range's b_observe_rear in the map."""
        fz = self.frozen
        if fz is not None:
            if fz.kind == "C" and self.recognition is not None and self.recognition.registration is not None \
                    and int(self.recognition.registration.register_serial) == int(fz.register_serial):
                # Codex 3b-3 r2 P2-4: the C's odometry stand (handoff or retry record) under the correction now, so a
                # correction moved after the submit does not move the stand the gates compare with
                live = self._c_start_rear()
                if live is not None:
                    return fz.kind, live
            return fz.kind, fz.start_rear
        m_ = self.core.commands.mission
        if self.recognition is None or m_ is None or self.core.commands.status not in ("accepted", "preparing"):
            return "A", None
        rl_ = self._relook_for(m_)
        if rl_ is not None:  # C's relook move: from where the truck stands, the handoff's stand (c-relook 2.4)
            return "B", self._relook_stand(rl_)
        kind = self.recognition.kind_of(m_)
        if kind == "C":
            return kind, self._c_start_rear()
        return kind, (self.recognition.b_start_rear(m_.pallet_id) if kind == "B" else None)

    def _c_start_rear(self):
        """10b-3b: C's start reference in the map -- the B end's handoff stand (its odometry rear under the applied
        correction now); None without a handoff."""
        rec_ = self.recognition
        rt = None if rec_ is None else rec_.c_retry_live(rec_.registration)
        if rt is not None:
            # 10b-3b-3 (R7): a retry starts where its record's stand is, not at the B handoff (gone with the first C)
            applied = self.core._applied_now()  # noqa: SLF001
            return tuple(float(v) for v in compose(tuple(applied), tuple(rt["stand_odom_rear"])))
        h = None if rec_ is None else rec_.handoff
        if h is None:
            return None
        applied = self.core._applied_now()  # noqa: SLF001 -- the applied map <- odom correction
        return tuple(float(v) for v in compose(tuple(applied), tuple(h["end_odom_rear"])))

    def _b_sweep_refusal(self, booked) -> str | None:
        """10b-2 (plan "B path-following stop"): the outline through the full stop at the larger of the possible
        motion's bound and this frame's speed, over the whole mechanical steering range (the interval seeded at
        ARM), against the range rectangle and the confirmed area; no pose: refused."""
        if float(booked.speed_mps) > 0.0 and self._b_backing_off():
            return "b_sweep_bound"
        return self._b_sweep_at(self._b_motion_mps(booked))

    def _b_over_speed(self, booked, why: str) -> tuple:
        """The verdict on a piece whose stop does not fit (``why``). Read faster than ``_b_read_at`` lets for the speed at
        the pallet, and its stop fitting at that: only the speed of this moment does not fit -- the truck is held and goes on (lead
        2026-12-25, as in the insert), and the approach ends only where it was held again and again in one place.
        Without a sample to hold at, no zero frame would go out this tick and the board would drive on: ended (Codex)."""
        v, usual = self._b_motion_mps(booked), self._b_read_at(self._b_speed_cap())
        if v <= usual or self._b_sweep_at(usual) is not None or self._hold_sample(self._hold_age_s())[0] is None:
            return why, "alarm"
        st = self._b_held
        if st is None or st["mission_id"] != self.core.commands.mission_id:
            st = self._b_held = {"mission_id": self.core.commands.mission_id, "held": None, "held_from": None, "at": None}
        o = self.core.state.setdefault("b_over_speed", {"held": 0, "here": 0, "most_mps": 0.0})
        o["most_mps"] = max(float(o["most_mps"]), v)
        return (why, "alarm") if self._held_again(st, o, float(self.odom_travel)) else ("wait:approach_speed", "wait")

    def _b_softer(self) -> bool:
        """The approach was held ``INSERT_HOLDS_PUSH`` times here: the push that starts the wheels is half."""
        st, o = self._b_held, self.core.state.get("b_over_speed") or {}
        return (st is not None and st["mission_id"] == self.core.commands.mission_id and self.core.mission_kind == "B"
                and o.get("here", 0) >= self.INSERT_HOLDS_PUSH and abs(float(self.odom_travel) - st["at"]) <= self.INSERT_PLACE_M)

    def _b_motion_mps(self, booked) -> float:
        """The larger of the possible motion's bound and this frame's speed."""
        motion, _ = self.core._possible_motion(self.speed)  # noqa: SLF001
        return max([abs(float(booked.speed_mps)), *[float(x) for x in motion.values()]])

    def _b_sweep_at(self, v: float) -> str | None:
        """``_b_sweep_refusal`` at the speed ``v`` from where the truck is now."""
        from forklift_core.planning import b_approach as ba
        from forklift_core.planning.geometry import Pose2D, Rectangle

        b = self.frozen.b or {}
        rear = self._rear_now
        if rear is None or "hull" not in b or "area" not in b:
            return "b_sweep_bound"
        # 3b-1 (Codex design round 2 P1-2): once a stop replan was taken, the confirmed area alone -- the preview's grown
        # area was confirmed for the first path only
        asked = (self.core.b_request or {}).get("b") or b  # grown by a way round found on the way (``b_area_next``)
        drawn = asked.get("preview_area") or b.get("preview_area")  # with the one press, around the way as it was taken
        area = Rectangle(*(float(x) for x in (drawn if drawn is not None and not self.core.b_replanned
                                              else asked["area"] if self.core.b_replanned else b["area"])))
        if b.get("relook_m") is not None:  # C's move to read: the stop's own shape (plan 2026-12-23-c-near-read 2)
            model = self._b_stop_model()
            kappa, fp = float(model.pop("kappa_max_inv_m")), self.core.geometry.unloaded_footprint
            s, at = ba.stop_way(speed_mps=v, **model), [tuple(float(x) for x in rear)]
            clear = self._b_backing_off() or ba.stop_shape_clear(at, fp, self.core.b_hull(b), s, kappa)
            return None if clear and ba.stop_shape_inside(at, fp, area, s, kappa) else "b_sweep_bound"
        hull = None if self._b_backing_off() else self.core.b_hull({**b, "clip_m": asked.get("clip_m")})
        return ba.b_sweep_refusal(Pose2D(*(float(x) for x in rear)), self.core.geometry.unloaded_footprint,
                                  hull, area, speed_mps=v, **self._b_stop_model())

    def _b_blades_out(self) -> bool:
        """The truck's outline, its blades too, off the pallet's outline grown by the error of its place."""
        from forklift_core.planning import b_approach as ba

        return self._rear_now is not None and "hull" in (self.frozen.b or {}) and ba.hull_clear_of_reach(
            [self._rear_now], self.core.geometry.unloaded_footprint, self.core.b_hull({**self.frozen.b, "clip_m": None}), 0.0)

    _b_off = (None, 0.0)  # (the way, how far straight back it begins)

    def _b_backing_off(self) -> bool:
        """The truck is on the straight back out of the pallet's reach that a way from too close begins with (plan
        2026-12-27-too-close-start): going back it only leaves the pallet, whose outline is asked about again from the
        end of that straight on (the tracker's own progress, which no correction takes back). It is kept straight that
        far. A piece that goes forward is asked about it here too (``_b_sweep_refusal``). C's move back to read is that
        straight and nothing else."""
        core, step = self.core, None if self.frozen is None else (self.frozen.b or {}).get("relook_m")
        if step is not None:
            return float(step) < 0.0
        path, tracker = core.paths.get("approach"), core.trackers.get("approach")
        if not core.b_back_off_m() > 0.0 or path is None or tracker is None or int(tracker.leg_start_index) != 0:
            return False
        if self._b_off[0] is not path:
            from forklift_core.planning import b_approach as ba

            b = (core.b_request or {}).get("b") or self.frozen.b or {}
            poses = np.asarray(path.poses, float)
            n = 0 if "hull" not in b else ba.leaving(poses, path.directions, core.geometry.unloaded_footprint, core.b_hull(b),
                                                     float(b.get("hull_reach_m", 0.0)))
            self._b_off = (path, math.dist(poses[0][:2], poses[n][:2]))
        far = self._b_off[1]
        tracker.straight_first_m = far
        return float(tracker.progress_m()) < far

    # the preview's speed above the cap: the standing reading's error width (about 0.021 m/s at a 27.8 ms delay
    # bound, U3e-1b) with room -- the speed the preview's area is grown for (Codex 10b-2 impl round 2 P2-4)
    B_PREVIEW_SPEED_SLACK_MPS = 0.06  # round 3 P2: a valid standing bound reaches 0.054 m/s (real-parts harness)
    B_SPEED_SLACK_SHARE = 0.2  # over the low cap the reading's error grows too: 0.264 m/s read at 0.210 (Codex 2026-12-24)

    def _b_read_at(self, cap_mps: float) -> float:
        """The most a valid reading shows of B driving at ``cap_mps``: what the write check asks its sweep with."""
        return (float(cap_mps) + self.B_PREVIEW_SPEED_SLACK_MPS
                + self.B_SPEED_SLACK_SHARE * max(0.0, float(cap_mps) - self._b_speed_cap()))

    def _b_stop_model(self, *, mechanical: bool = False) -> dict:
        """The B sweep's stopping model: the link's own latency and the drive deceleration, never shorter than the
        operating permission's stop (latency, deceleration, margin; Codex 10b-2 impl round 1 P2-2), over AUTO's
        command range widened by the nominal steering response -- B is driven in AUTO, whose commands stay inside
        it (since the 2026-12-08 truck night the map reaches the mechanism ends at +-45 deg for the teleop alone).
        ``mechanical``: the whole map, for a check that has no measured angle to narrow it (lead 2026-12-09).
        With the measured play table (docs/plans/2026-12-22-operating-link-play.md 5) the motor goes anywhere in its own
        range for those commands, and the wheels' curvatures there are the table's, both sides of the play."""
        latency = float(self.host.cfg.cap_ms) / 1000.0 + float(self.host.cfg.state_max_age_s)
        decel = float(self.core.settings.get("drive_acceleration_mps2", 0.3))
        margin = 0.0
        perm_ = getattr(getattr(self.real_layer, "permission", None), "config", None)
        if perm_ is not None:
            stop_ = perm_.stopping
            latency, decel = max(latency, float(stop_.latency_s)), min(decel, float(stop_.decel_mps2))
            margin = float(stop_.margin_m)
        steering = self.kin.cfg.steering
        kappa = max(abs(float(k)) for k in steering.curvature_range)
        if not mechanical:
            # from the measured steering to AUTO's command ends, widened by the response and the backlash (Codex #869
            # r4 P1-1: a q left at 30 deg by a manual drive is turned from); no measured q: the whole map
            st = self.host.state
            q = None if st is None or int(st.fault_flags) & int(FaultFlag.STEER_SENSOR_INVALID) \
                else float(st.steering_rad)
            play = self._link_play()
            if play is not None:
                k_auto = None if q is None else self._link_curvature_max(q, -play.q_max, play.q_max)
            else:
                auto = [steering.angle(float(k)) for k in self.kin.cfg.auto_command_curvature_range]
                k_auto = None if q is None or None in auto else steering.curvature_bound(
                    [float(q), *auto], STEER_RESPONSE_NOMINAL_RAD + STEERING_BACKLASH_RAD)
            kappa = kappa if k_auto is None else min(kappa, float(k_auto))
        return {"latency_s": latency, "decel_mps2": decel, "kappa_max_inv_m": kappa, "margin_m": margin}

    def _link_curvature_max(self, *angles: float) -> float | None:
        """The largest |curvature| the wheels may hold by the table with the motor anywhere between ``angles``, widened by
        the axis' response alone: the play is in the table's band. None for an angle no steering has."""
        play = self._link_play()
        if not all(play.valid(float(a)) for a in angles):
            return None
        low, high = self.kin.cfg.steering.angle_range
        return max(abs(float(k)) for k in play.curvature_band(max(min(angles) - STEER_RESPONSE_NOMINAL_RAD, low),
                                                              min(max(angles) + STEER_RESPONSE_NOMINAL_RAD, high)))

    def _recognition_write_check(self, frame, limit_ns) -> tuple | None:
        """10b-2 (plan decision 2): the identity checks at a B/C mission's ARM and its first moving DRIVE (every
        piece): the latch, the SLAM hold, the registration it was prepared on, the geometry under the current
        correction, then the camera token last, judged at the latest permitted write time. A second moving frame
        waits for the first one's STATE proof."""
        self._rec_checked = False
        fz, rec_ = self.frozen, self.recognition
        mid = self.core.commands.mission_id
        if fz is None or fz.kind not in ("B", "C") or rec_ is None or frame.kind not in ("ARM", "DRIVE") \
                or frame.kind == "ARM" and self.permit.rearming:  # its first move was proven long since
            return None
        booked = None
        if frame.kind == "DRIVE":
            booked = next((b for b in self.book.frames if b.seq == (int(frame.seq) & 0xFFFF)), None)
            if booked is None or booked.kind != "drive" or float(booked.speed_mps) == 0.0:
                return None
        # every B/C ARM or moving piece past here is followed by a fresh final verdict, the proven frames' hold
        # check included (Codex 10b-2 impl round 2 P1-1)
        self._rec_checked = True
        latch = self._rec_write_latch
        if latch is not None and latch[0] == mid:
            return latch[1], "alarm"
        if self.core.slam is not None:
            # Codex 10b-2 impl round 1 P2-2: the SLAM hold on every ARM and moving piece, whatever the slam bypass
            sl_ = self.evidence.slam(int(self.clock()))
            if sl_.mode == "holding" and sl_.hold_travel_m > self.hold_limit_now():
                self._hold_expired("rec_write", "rec_write:hold_expired")
                self._rec_write_latch = (mid, "rec_write:hold_expired")
                return "rec_write:hold_expired", "alarm"
        fd = self._first_drive
        if fd is not None and fd["mission_id"] != mid:
            fd = self._first_drive = None
        pend = self._fd_pending
        if pend is not None and pend["mission_id"] != mid:
            pend = self._fd_pending = None
        base = None  # a piece of the first frame after its first pass: judged against that pass's baseline
        if booked is not None and fd is not None:
            if fd["proven"]:
                return None  # frames after the proof
            if fd["superseded"] and fd["seq"] != booked.seq and self._fd_wait_applied(fd):
                # a wait's frame went out before the proof (one tick without a fresh scan, 2026-12-26) and the board has
                # it: this frame is the first one now, against the baseline the truck stood at -- it still ends where the
                # truck has left it
                self._emit({"t": "first_drive_again", "ns": int(self.clock()), "mission_id": mid,
                            "seq": int(booked.seq), "before": int(fd["seq"])})
                pend = self._fd_pending = {**fd, "again": True}
                fd = self._first_drive = None
        if booked is not None and fd is not None:
            if fd["seq"] != booked.seq:
                # no second moving frame before the first one is applied -- deferred, no HOLD in its place (Codex
                # 10b-2 impl round 1 P2-1: a wait frame would supersede the first and end the attempt)
                return "first_drive_wait", "drop"
            base = fd
        elif booked is not None and pend is not None:
            # the same frame again, or its replacement after no byte of it went out (Codex 10b-2 impl round 2
            # P2-1): the pre-write baseline stays, under the same continuity checks; the pending row follows the frame
            base = pend
            if pend["seq"] != booked.seq:
                pend.update(seq=booked.seq, boot=booked.boot_id, arm_gen=booked.arm_gen,
                            expires_ns=int(booked.expires_ns), speed_mps=abs(float(booked.speed_mps)),
                            lw_before=self._last_write_of(booked.seq), wn_before=self._written_of(booked.seq))
        why = self._recognition_identity(fz, limit_ns, base=base)
        if why is not None:
            self._rec_write_latch = (mid, why)
            return why, "alarm"
        if booked is not None and fd is None and pend is None:
            # the first moving frame's first pass: the identity baseline (the truck still stands in the window
            # just checked); the watch itself starts at its first byte (``_first_drive_started``)
            self._fd_pending = {"mission_id": mid, "seq": booked.seq, "boot": booked.boot_id,
                                "arm_gen": booked.arm_gen, "expires_ns": int(booked.expires_ns),
                                "speed_mps": abs(float(booked.speed_mps)), "violated": None,
                                # the transport's entry for this sequence before this frame (round 3 P2: a reused
                                # sequence's old write is not this frame's progress)
                                "lw_before": self._last_write_of(booked.seq),
                                "wn_before": self._written_of(booked.seq), **self._fd_snapshot()}
        return None

    def _fd_wait_applied(self, fd) -> bool:
        """The board names a zero frame written after the unproven first one: that one moves nothing any more."""
        c = self.book.confirmed
        return (c is not None and c.confirmed_ns is not None and int(c.confirmed_ns) >= int(fd["superseded_ns"])
                and (c.boot_id, c.arm_gen) == (fd["boot"], fd["arm_gen"])
                and (c.kind in HOLDING_KINDS or c.kind == "drive" and float(c.speed_mps) == 0.0))

    def _first_drive_open(self) -> bool:
        """This mission's first moving frame went out or passed the gate, and no STATE has proven it."""
        mid = self.core.commands.mission_id
        return any(fd is not None and fd["mission_id"] == mid and not fd.get("proven", False)
                   for fd in (self._first_drive, self._fd_pending))

    def _fd_snapshot(self) -> dict:
        lift_ = lift_of(self, self.samples[-1].state) if self.samples else None
        return {"odom": tuple(float(v) for v in self.odom_pose), "lift": None if lift_ is None else float(lift_),
                "odom_gen": self.odom_gen}

    def _fd_lift_tol(self) -> float:
        """The lift's still tolerance before the first DRIVE's proof: the port's, as the D5 still watch (Codex 10b-2
        impl round 2 P1-2)."""
        from forklift_core.plant.port import LIFT_STILL_M

        return float(getattr(self.port, "lift_still_m", LIFT_STILL_M) or LIFT_STILL_M)

    def _fd_moved(self, base) -> bool:
        """The truck off the frozen baseline (position, heading, lift) or its odometry broken since."""
        from forklift_core.live.recognition_worker import D5_STILL_M, D5_STILL_RAD

        if base.get("violated") is not None:
            return True  # an intervening STATE left it (latched; round 3 P1)
        if self.odom_gen != base["odom_gen"] or not self.odom_continuous:
            return True
        o, b = self.odom_pose, base["odom"]
        dyaw = abs((float(o[2]) - float(b[2]) + math.pi) % (2 * math.pi) - math.pi)
        lift_ = lift_of(self, self.samples[-1].state) if self.samples else None
        lift_off = base["lift"] is not None and lift_ is not None and abs(float(lift_) - base["lift"]) > self._fd_lift_tol()
        return math.hypot(o[0] - b[0], o[1] - b[1]) > D5_STILL_M or dyaw > D5_STILL_RAD or lift_off

    def _first_drive_started(self) -> None:
        """After the transmit: the pending first frame whose first byte went out starts the watch, its baseline
        frozen now (Codex 10b-2 impl round 1 P1-4: at the byte, not at the gate)."""
        fd_ = self._first_drive
        if fd_ is not None and fd_.get("whole_ns") is None and not fd_["proven"] \
                and self._written_whole(int(fd_["seq"]), fd_.get("wn_before")):
            fd_["whole_ns"] = int(self.clock())  # its motion allowance starts now (Codex round 4 P1)
        pend = self._fd_pending
        if pend is None or self._first_drive is not None:
            return
        seq = int(pend["seq"])
        if not self._bytes_out(seq, pend.get("lw_before")):
            return
        fb = getattr(self.transport, "first_byte_ns", None) or {}
        self._fd_pending = None
        # the baseline stays the pre-write one (a STATE between the gate and this byte was judged against it)
        self._first_drive = {**self._fd_snapshot(), **pend, "first_byte_ns": int(fb.get(seq, self.clock())),
                             "whole_ns": int(self.clock()) if self._written_whole(seq, pend.get("wn_before")) else None,
                             "proven": False, "superseded": False, "violated": pend.get("violated"),
                             "proven_ns": None}

    def _written_of(self, seq: int):
        wn = getattr(self.transport, "written_ns", None)
        return None if wn is None else wn.get(int(seq) & 0xFFFF)

    def _written_whole(self, seq: int, before=None) -> bool:
        """This frame written whole (Codex 10b-2 impl round 4 P1): the transport's ``written_ns`` entry newer than
        the one before it was queued, or written whole this tick; a frame still being written is not."""
        pf = getattr(self.transport, "partial_frame", None)
        if pf is not None and (int(pf.seq) & 0xFFFF) == int(seq):
            return False
        wn = getattr(self.transport, "written_ns", None)
        if wn is not None and int(seq) in wn and wn[int(seq)] != before:
            return True
        return int(seq) in self._written_now

    def _last_write_of(self, seq: int):
        lw = getattr(self.transport, "last_write_ns", None)
        return None if lw is None else lw.get(int(seq) & 0xFFFF)

    def _bytes_out(self, seq: int, before=None) -> bool:
        """At least one byte of ``seq`` reached the device (Codex 10b-2 impl round 2 P2-1): the transport's
        ``last_write_ns`` (set only on a positive write -- ``first_byte_ns`` is taken before the write, an EAGAIN
        included), the frame being written, or one written whole this tick."""
        lw = getattr(self.transport, "last_write_ns", None)
        if lw is not None and seq in lw and lw[seq] != before:
            return True  # a write of this frame (an entry newer than the one before it was queued)
        pf = getattr(self.transport, "partial_frame", None)
        if pf is not None and (int(pf.seq) & 0xFFFF) == seq:
            return True
        return seq in self._written_now

    def _fd_on_state(self, state, rx_ns: int, broken: bool = False) -> None:
        """Every STATE before the proof: the lift kept within its still tolerance of the baseline -- a violation is
        latched, a later in-tolerance sample never clears it (Codex 10b-2 impl round 1 P1-4)."""
        from forklift_core.live.recognition_worker import D5_STILL_M, D5_STILL_RAD

        fd = self._first_drive
        pend = self._fd_pending
        if fd is None and pend is not None and pend.get("violated") is None:
            # Codex 10b-2 impl round 3 P1: before any byte of the first frame went out, every STATE within the still
            # tolerances of the pre-write baseline -- latched, kept across a sequence replacement
            o, b = self.odom_pose, pend["odom"]
            dyaw = abs((float(o[2]) - float(b[2]) + math.pi) % (2 * math.pi) - math.pi)
            if pend["lift"] is not None and abs(float(lift_of(self, state)) - pend["lift"]) > self._fd_lift_tol():
                pend["violated"] = "lift_moved"
            elif broken or self.odom_gen != pend["odom_gen"]:
                pend["violated"] = "odometry_broken"
            elif math.hypot(o[0] - b[0], o[1] - b[1]) > D5_STILL_M or dyaw > D5_STILL_RAD:
                pend["violated"] = "pose_moved"
            return
        if fd is None or fd["proven"] or fd["violated"] is not None:
            return
        if fd["lift"] is not None and abs(float(lift_of(self, state)) - fd["lift"]) > self._fd_lift_tol():
            fd["violated"] = "lift_moved"
            return
        if broken or self.odom_gen != fd["odom_gen"]:
            fd["violated"] = "odometry_broken"
            return
        # position and heading (Codex 10b-2 impl round 2 P1-2): within the still tolerance plus what the frame could
        # have moved since it was written whole at its own speed -- before that, nothing (the MCU cannot act on a part
        # of a frame; round 4 P1)
        whole = fd.get("whole_ns")
        # a STATE only counts as taken after the frame was whole when its earliest acquisition -- the receipt less its
        # delay bound (the STATE age limit when there is none) -- is past that instant: a buffered sample delivered
        # after the write still has the still tolerance (Codex 10b-2 impl round 5 P1)
        key_ = (int(getattr(state, "boot_id", -1)), int(getattr(state, "mcu_time_us", -1)))
        d_ = (self._sample_delay.get(key_) or (None, None))[1]
        if d_ is None or not math.isfinite(float(d_)):
            d_ = float(self.host.cfg.state_max_age_s)
        acquired_lo = int(rx_ns) - int(float(d_) * 1e9)
        # once a wait's frame went out after it, the still tolerance alone, as the next first frame is judged
        travel = 0.0 if (whole is None or acquired_lo <= int(whole) or fd["superseded"]) \
            else fd["speed_mps"] * max(0.0, (int(rx_ns) - int(whole)) / 1e9 + 0.1)
        o, b = self.odom_pose, fd["odom"]
        dyaw = abs((float(o[2]) - float(b[2]) + math.pi) % (2 * math.pi) - math.pi)
        kappa = max(abs(float(k)) for k in self.kin.cfg.steering.curvature_range)
        if math.hypot(o[0] - b[0], o[1] - b[1]) > D5_STILL_M + travel or dyaw > math.radians(0.5) + kappa * travel:
            fd["violated"] = "pose_moved"

    def _recognition_identity(self, fz, limit_ns, base=None) -> str | None:
        rec_ = self.recognition
        ns = int(self.clock())
        if self.core.slam is not None:
            sl = self.evidence.slam(ns)
            if sl.mode == "holding" and sl.hold_travel_m > self.hold_limit_now():
                self._hold_expired("rec_write", "rec_write:hold_expired")
                return "rec_write:hold_expired"  # whatever the slam bypass
        reg = rec_.registration
        if reg is None or reg.pallet_id != fz.pallet_id or reg.register_serial != fz.register_serial:
            return "rec_write:registration_changed"
        at = max(ns, int(limit_ns))
        if base is not None and self._fd_moved(base):
            return "rec_write:stop_ended"  # a later piece: the truck must still stand where the first one passed
        if base is None:
            self._handoff_guard(ns)
        if fz.kind == "B" and (fz.b or {}).get("relook_m") is not None:
            # C's relook move stands on its own record, not on B's registration (observed again by C): design 2.2
            rl_ = self._relook
            if rl_ is None or rl_.get("state") not in ("submitted", "moving"):
                return "rec_write:relook_gone"
            why = self._relook_why(rl_, at)
            if why is not None:
                return f"rec_write:relook:{why}"
            if base is None and (rec_.handoff is None or int(rec_.handoff_gen) != int(rl_["handoff_gen"])):
                # the first pass: still at the stand the move was submitted from (Codex impl round 1 P1-2)
                return "rec_write:relook:handoff_gone"
            if rec_.s.mount_now() != rl_["mount"]:
                return "rec_write:mount_changed"
            now_ = int(self.clock())
            if not rec_.token_ok(rl_["token"], now_, max(now_, int(limit_ns))):
                return "rec_write:camera_changed"  # the camera the C was observed with (round 1 P1-3)
            return None
        # a later piece of the first frame: the still window closed when it was queued -- the frozen baseline above
        # stands in for it (Codex 10b-2 impl round 1 P2-1); the rest of the identity is judged again as at its start
        why = rec_.registration_why(self._rec_view(at), token=False, stop=base is None)
        if why is not None:
            return f"rec_write:{why}"
        # a first frame again after a wait: the face may have come nearer by a correction meanwhile
        first_ = base is None or bool(base.get("again")) and self._first_drive is None
        why = self._c_face_nearer(fz) if fz.kind == "C" and fz.c is not None and first_ else None
        if why is not None:
            return why
        now_ = int(self.clock())
        if not rec_.token_ok(reg.candidate.token, now_, max(now_, int(limit_ns))):
            return "rec_write:camera_changed"  # read last (plan decision 2, Codex round 6 P1-2)
        return None

    def _first_drive_end(self, now_ns: int) -> str | None:
        """The first moving DRIVE's proof: a STATE naming it applied (``OutputBook`` exact confirmation, same boot and
        arm generation) before its expiry, the odometry unbroken and within the still tolerance plus its own travel;
        no proof by the expiry ends the attempt ``stop_ended``. A zero frame written first leaves it open: the next
        moving frame is the first one then (``_recognition_write_check``)."""
        from forklift_core.live.recognition_worker import D5_STILL_M

        fd = self._first_drive
        if fd is None or fd["proven"] or fd["mission_id"] != self.core.commands.mission_id:
            return None
        if fd["violated"] is not None:
            return "stop_ended"  # an intervening STATE left the baseline (latched)
        c = self.book.confirmed
        if (c is not None and c.seq == fd["seq"] and (c.boot_id, c.arm_gen) == (fd["boot"], fd["arm_gen"])
                and c.confirmed_ns is not None and c.confirmed_ns <= fd["expires_ns"]):
            # a sample measured after the application and before the expiry (round 1 P1-4, round 2 P1-2): the STATE that
            # names the frame is one, and those read with it have its time (truck 2026-12-28)
            fresh = [int(s.host_ns) for s in self.samples
                     if int(c.confirmed_ns) <= int(s.host_ns) <= int(fd["expires_ns"])]
            if not fresh:
                return "stop_ended" if int(now_ns) > int(fd["expires_ns"]) and not fd["superseded"] else None
            last_rx = max(fresh)
            o, b = self.odom_pose, fd["odom"]
            travel = fd["speed_mps"] * max(0.0, (int(last_rx) - int(c.confirmed_ns)) / 1e9 + 0.1)
            dyaw = abs((float(o[2]) - float(b[2]) + math.pi) % (2 * math.pi) - math.pi)
            kappa = max(abs(float(k)) for k in self.kin.cfg.steering.curvature_range)
            if (self.odom_gen != fd["odom_gen"] or not self.odom_continuous
                    or math.hypot(o[0] - b[0], o[1] - b[1]) > D5_STILL_M + travel
                    or dyaw > math.radians(0.5) + kappa * travel):
                return "stop_ended"
            fd["proven"], fd["proven_ns"] = True, int(last_rx)
            return None
        if int(now_ns) > int(fd["expires_ns"]) and not fd["superseded"]:
            return "stop_ended"
        return None

    _stand_gone: str | None = None  # why the newest B end was dropped before it was handed over
    _b_followed: tuple | None = None  # (B's registration, whether its way followed the SLAM)

    def _b_done_note(self, t: float) -> None:
        """The B end (plan handoff): the settled odometry rear and the registered face in that base frame, kept until
        the DISARM and the hold release; dropped by a broken odometry or a new registration."""
        from forklift_core.live import recognition_worker as rw

        rec_ = self.recognition
        fz = self.frozen
        if rec_ is None or fz is None or fz.kind != "B" or rec_.registration is None:
            return
        reg = rec_.registration
        end = tuple(float(v) for v in self.odom_pose)
        # B went to a place in the map; a relook's move, itself on one correction, stands where its B's way ended
        kept = self._b_followed if (fz.b or {}).get("relook_m") is not None else None
        followed = kept[1] if kept is not None and kept[0] == reg.register_serial else self.core.late_approach_hold()
        self._b_followed = (reg.register_serial, followed)
        self._stand_gone = None
        self._b_done = {"mission_id": self.core.commands.mission_id, "pallet_id": fz.pallet_id,
                        "b_register_serial": reg.register_serial, "b_candidate_id": reg.candidate.candidate_id,
                        "arrival_odom_rear": list(end),
                        "b_openings_through": bool(reg.candidate.openings_through), "odom_gen": self.odom_gen,
                        **({"reads_first": True} if ((self.core.b_plan or {}).get("back_off") or {}).get("reads") else {}),
                        "handoff_gen": rec_.handoff_gen, "t": float(t),
                        # a place on the map nobody has seen: it is where the map says, whatever the wheels drifted
                        "followed": followed or rec_.from_map(fz.pallet_id), "from_map": rec_.from_map(fz.pallet_id),
                        # the relocalization it was made under (Codex 10b-2 impl round 2 P2-5)
                        "reloc_key": list(self._rec_view(int(self.clock())).reloc_key)}

    def _handoff_guard(self, now_ns: int) -> None:
        """A published handoff lives only while its odometry, relocalization, the absence of a field recovery
        (Codex 10b-2 impl round 1 P2-3) and its own span last: ``parent_moved`` once the span went out, an out-and-back
        included. Every STATE goes through the span, so the MCU stand beginning anew tells nothing more: STATEs come late
        end it with the wheels where they were (UBAI 1174251). A SLAM freshness loss alone keeps it too. Run before the
        recognition tick, every request, every register and the first pass of a first frame."""
        rec_ = self.recognition
        h = None if rec_ is None else rec_.handoff
        if h is None:
            return
        why_ = None
        if self.odom_gen != h["odom_gen"] or not self.odom_continuous:
            why_ = "odometry_broken"
        elif list(self._rec_view(now_ns).reloc_key) != list(h["reloc_key"]):
            why_ = "relocalized"
        elif getattr(self.core, "field_recovery", None) is not None:
            why_ = "field_recovery"
        elif self._handoff_span is None or self._span_out(self._handoff_span):
            why_ = "parent_moved"
        if why_ is not None:
            rec_.invalidate_handoff(why_)
            self._handoff_span, self._stand_gone = None, "handoff_gone" if why_ == "parent_moved" else why_

    def _c_retry_note_end(self) -> None:
        """10b-3b-3 (R7): at a mission's end. Any end takes the record it ran on with it; a C ended ``cancelled /
        hold_expired_before_insert`` (cargo free, no pocket entered, no field recovery) leaves a pending record --
        count + 1, at most ``C_HOLD_RETRIES``, the relocalization generation the end opened, the odometry
        generation -- issued only after the stand that follows."""
        rec_, cmds = self.recognition, self.core.commands
        hold_end = self._c_hold_end()
        seen, self._c_hold_seen = self._c_hold_seen, None
        if rec_ is None:
            return
        rec_.invalidate_c_retry("mission_ended")
        self._c_retry_span = None
        fz, reg = self.frozen, rec_.registration
        # the frozen submit's kind: the core's own is reset with the end
        if (not hold_end or fz is None or fz.kind != "C" or reg is None
                or reg.stage != "C" or int(reg.register_serial) != int(fz.register_serial)
                or self.core.cargo.pocket_entered or self.core.cargo.relation != "free"
                or getattr(self.core, "field_recovery", None) is not None):
            return
        prev = reg.extra.get("c_retry") or {}
        count = int(prev.get("count", 0)) + 1
        root = int(prev.get("root_serial", reg.register_serial))
        gen = self.core.relocalize_generation()
        if count > C_HOLD_RETRIES or gen is None:
            why_ = "exhausted" if gen is not None else "no_relocalization"
            rec_.c_retry_last = {"why": why_, "root_serial": root, "count": count - 1}
            if rec_._emit is not None:  # noqa: SLF001
                rec_._emit({"t": "c_retry_exhausted" if gen is not None else "c_retry_unavailable",  # noqa: SLF001
                            "root_serial": root, "count": count - 1})
            return
        cause = {k: v for k, v in seen.items() if k != "mission_id"}
        rec_.c_retry = {"state": "pending", "root_serial": root, "register_serial": int(reg.register_serial),
                        "pallet_id": reg.pallet_id, "count": count, "odom_gen": self.odom_gen,
                        "reloc_open_gen": gen, "stand_odom_rear": None, "bound_reloc_gen": None, "reloc_key": None,
                        "cause": cause}

    def _c_retry_tick(self, now_ns: int) -> None:
        """10b-3b-3 (R7; Codex plan r1 P2-3, P2-4): guard the record from the end on -- an odometry break, a field
        recovery, a relocalization other than the one the end opened, a second one after it; once issued, the truck
        off its stand (every STATE, as the B handoff's span) until the retry's first moving DRIVE. A pending record
        is issued once the DISARM is confirmed and the MCU measures a stand (not ``_still()``: a hold expiry has no
        fresh SLAM). When the end's own generation closes, the record binds it and the same C is registered again."""
        rec_ = self.recognition
        rt = rec_.c_retry
        if rt is None:
            self._c_retry_span = None
            return
        active = self.core.commands.status in self.MISSION_ACTIVE
        if active and self._moved_for == self.core.commands.mission_id:
            return  # the retry's first moving DRIVE is out: its own gates judge it, its end takes the record
        open_ = self.core.relocalize_generation()
        why_ = None
        if self.odom_gen != rt["odom_gen"] or not self.odom_continuous:
            why_ = "odometry_broken"
        elif getattr(self.core, "field_recovery", None) is not None:
            why_ = "field_recovery"
        elif rt["bound_reloc_gen"] is None and open_ not in (None, rt["reloc_open_gen"]):
            why_ = "relocalized"  # the end's generation superseded before it closed
        elif rt["bound_reloc_gen"] is not None and (open_ is not None or self.reloc_gen != rt["bound_reloc_gen"]):
            why_ = "relocalized"  # a second relocalization
        elif rt["state"] != "pending" and (self._c_retry_span is None or self._span_out(self._c_retry_span)):
            why_ = "parent_moved"
        if why_ is None and rt["state"] != "pending":
            sx, sy, sh = (float(v) for v in rt["stand_odom_rear"])
            x, y, h = (float(v) for v in self.odom_pose)
            if math.hypot(x - sx, y - sy) > D5_STILL_M or abs(math.remainder(h - sh, math.tau)) > D5_STILL_RAD:
                why_ = "parent_moved"
        if why_ is not None:
            rec_.invalidate_c_retry(why_)
            self._c_retry_span = None
            return
        if rt["state"] == "pending":
            if active or self.stand_since_ns is None or not self._disarm_confirmed(now_ns):
                return
            rt["state"], rt["stand_odom_rear"] = "standing", tuple(float(v) for v in self.odom_pose)
            lift = float(lift_of(self, self.samples[-1].state)) if self.samples else None
            self._c_retry_span = {"pose": rt["stand_odom_rear"], "lo": lift, "hi": lift,
                                  "bad": lift is None or not math.isfinite(lift)}
            if rec_._emit is not None:  # noqa: SLF001
                rec_._emit({"t": "c_retry_issued", "root_serial": rt["root_serial"], "count": rt["count"],  # noqa: SLF001
                            "stand_odom_rear": list(rt["stand_odom_rear"]), "reloc_open_gen": rt["reloc_open_gen"],
                            "cause": dict(rt["cause"])})
        if rt["state"] == "standing" and open_ is None and self.reloc_gen == rt["reloc_open_gen"]:
            rs = self.relocalize_status or {}
            if rs.get("generation") != rt["reloc_open_gen"] or rs.get("state") != "confirmed":
                # Codex 3b-3 r2 P2-1: closed by the tape declaration (seeded at the start, not where it stands)
                rec_.invalidate_c_retry("declared")
                self._c_retry_span = None
                return
            view = self._rec_view(now_ns)
            if view.correction is None:
                return
            rt["state"], rt["bound_reloc_gen"], rt["reloc_key"] = "bound", self.reloc_gen, tuple(view.reloc_key)
            why_ = self._c_retry_register(view, rt)
            if why_ is not None:
                rec_.invalidate_c_retry(why_)
                self._c_retry_span = None

    def _c_retry_status(self):
        rec_ = self.recognition
        if rec_ is None or (rec_.c_retry is None and rec_.c_retry_last is None):
            return None
        rt = rec_.c_retry
        rec = None if rt is None else {
            "state": rt["state"], "count": int(rt["count"]), "root_serial": int(rt["root_serial"]),
            "register_serial": int(rt["register_serial"]), "pallet_id": rt["pallet_id"],
            "reloc_open_gen": rt["reloc_open_gen"], "cause": dict(rt["cause"])}
        return {"record": rec, "last": None if rt is not None else dict(rec_.c_retry_last), "max": C_HOLD_RETRIES}

    def _c_retry_in_place(self, generation) -> bool:
        """10b-3b-3 (Codex plan r1 P2-1): the generation a C hold expiry opened closes where the truck stands -- the
        confirmation's new SLAM reply, layer and stand as for any, without the tape start (the truck is mid-field). A
        wrong fix is caught by the frozen ``c_region`` at the retry's transition. The tape declaration is not this."""
        rt = None if self.recognition is None else self.recognition.c_retry
        return rt is not None and rt["state"] == "standing" and rt["reloc_open_gen"] == generation

    def _c_retry_register(self, view, rt) -> str | None:
        """The same C registered again (R7): the pose is the candidate's ``face_odom`` under the correction now; the
        confirmed and exempted rectangle is the root's frozen ``c_region``, the planner's outline (``pose_rect``)
        drawn again under the correction now (Codex plan r1 P2-5); a new targets revision and serial (the
        confirmation binds them; the root serial keeps the lineage and the count). Only the fork fit's physical
        refusal is judged again."""
        from forklift_core.live import c_region as cr
        from forklift_core.live.real_assembly import register_pallet
        from forklift_core.live.real_recognition import Registration
        from forklift_core.live.recognition_worker import compose
        from forklift_core.perception import bundled_decision as bd

        rec_ = self.recognition
        reg = rec_.registration
        if reg is None or reg.stage != "C" or int(reg.register_serial) != int(rt["register_serial"]) \
                or "c_region" not in reg.extra:
            return "registration_changed"
        fit = rec_.s.fork_fit
        if fit is not None and not fit.ready and "m_eff_negative" in fit.not_ready:
            return "m_eff_negative"
        pid, old = reg.pallet_id, reg.extra["c_region"]
        face_map = compose(view.correction, reg.candidate.face_odom)
        depth = float(reg.result.frozen.deck_depth_m)
        pose = tuple(float(v) for v in bd.pallet_centre(face_map, depth))
        err = old["pose_error"]
        pose_rect = cr.pose_rect(face_map, depth, float(rec_.s.spec.deck_width_m), lateral_m=float(err[0]),
                                 along_m=float(err[1]), yaw_rad=float(err[2]))
        rev_ = register_pallet(self.core, pid, pose)
        got = self.core.targets.pallets[pid].pose
        if got is None or math.hypot(got.x_m - pose[0], got.y_m - pose[1]) > 1e-9 \
                or abs(math.remainder(got.yaw_rad - pose[2], math.tau)) > 1e-9:
            return "pallet_not_registered"
        fields = self._issue_registration(pid, rev_, pose, c_region=old["rect"])
        serial = int(fields["register_serial"])
        rec_.note_origin(pid, "C", serial, rev_, reg.candidate.candidate_id, retry=True)
        # the region's ``correction`` stays the root's: the transition's allowance is judged from it (Codex 3b-3 r2
        # P2-5); the registration's own correction is the new one
        extra = {**reg.extra, "c_region": {**old, "pose_rect": [float(v) for v in pose_rect],
                                           "register_serial": serial},
                 "c_retry": {"root_serial": int(rt["root_serial"]), "count": int(rt["count"])}}
        rec_.registration = Registration(pid, "C", reg.candidate, reg.result, serial, int(rev_),
                                         tuple(view.correction), pose, reg.range_revision, extra)
        rt["register_serial"] = serial
        if rec_._emit is not None:  # noqa: SLF001
            rec_._emit({"t": "c_retry_registered", "register_serial": serial, "targets_revision": int(rev_),  # noqa: SLF001
                        "root_serial": int(rt["root_serial"]), "count": int(rt["count"]),
                        "pose": [float(v) for v in pose], "reloc_gen": rt["bound_reloc_gen"]})
        return None

    def _b_handoff_tick(self, now_ns: int) -> None:
        """The first tick with the DISARM confirmed, the hold released and the stand open builds the in-memory row
        (handoff_not_durable); a broken odometry or a new registration drops the pending B end."""
        from forklift_core.live import recognition_worker as rw

        d, rec_ = self._b_done, self.recognition
        if rec_ is None:
            return
        self._handoff_guard(now_ns)
        if d is None:
            return
        gone = ("odometry_broken" if self.odom_gen != d["odom_gen"] or not self.odom_continuous
                else "registration_changed" if rec_.handoff_gen != d["handoff_gen"]
                else "field_recovery" if getattr(self.core, "field_recovery", None) is not None
                else "relocalized" if list(self._rec_view(now_ns).reloc_key) != list(d["reloc_key"]) else None)
        if gone is not None:
            self._b_done, self._stand_gone = None, gone  # round 2 P2-5: never across a relocalization
            return
        if not self._disarm_confirmed(now_ns):
            return
        if self.core.slam is not None and self.evidence.slam(now_ns).mode != "tracking":
            return  # the hold released by tracking again, not by any other mode (round 2 P2-5)
        stop = rec_.tracker.current()
        if stop is None or rec_.registration is None:
            return
        # the settled pose at the publish, not the arrival's (round 1 P2-3); a stand that moved since is no handoff
        end = tuple(float(v) for v in self.odom_pose)
        arr = d["arrival_odom_rear"]
        if math.hypot(end[0] - arr[0], end[1] - arr[1]) > rw.D5_STILL_M * 3:
            self._b_done, self._stand_gone = None, "handoff_gone"
            return
        view = self._rec_view(now_ns)
        face_ = tuple(float(v) for v in rec_.registration.candidate.face_odom)
        if d["followed"]:
            if view.correction is None:
                return
            face_ = rec_.settle_odom(view.correction)
        read = (self._relook or {}).get("read_face")
        if read is not None and read[0] == int(rec_.registration.register_serial) and view.correction is not None:
            face_ = compose(rw.inverse(view.correction), read[1])  # read since, from where it backed off to (Codex)
        # the face in base_link at the settled pose, not in the rear-axle frame (round 2 P2-5)
        off_ = float(self.rear_offset_m if self.rear_offset_m is not None else rec_.s.rear_offset_m)
        base_ = rw.base_pose(end, off_)
        rec_.handoff = {**{k: v for k, v in d.items() if k not in ("mission_id", "arrival_odom_rear", "followed")},
                        "end_odom_rear": list(end),
                        "b_face_base": list(rw.compose(rw.inverse(base_), face_)),
                        # B's face in odom frozen with its serial: every C's window anchor (Codex 10b-3a plan check P2)
                        "b_face_odom": [float(v) for v in face_],
                        # the executor's run id, as in the run record, and the session epoch apart (round 4 P3)
                        "run_id": self.run_id, "session_epoch": int(self.link.a.session_epoch),
                        # the loop's MCU stand, no SLAM term (Codex 10b-3a impl round 1 P2-3)
                        "stand_since_ns": self.stand_since_ns,
                        "reloc_key": list(view.reloc_key), "warnings": ["handoff_not_durable"]}
        lift = float(lift_of(self, self.samples[-1].state)) if self.samples else None
        self._handoff_span = {"pose": end, "lo": lift, "hi": lift, "bad": lift is None or not math.isfinite(lift)}
        self._b_done = None
        # the handoff's own "t" (the mission's end, core s) is told as ``ended_s``: it took the row's kind (relook HIL)
        self._emit({**{k: v for k, v in rec_.handoff.items() if k != "t"}, "t": "b_handoff",
                    "ended_s": rec_.handoff.get("t")})

    def _relook_open(self) -> bool:
        return bool(getattr(self.core.options, "real_c_relook", False)) and self.recognition is not None

    # --- C's relook (docs/design/2026-12-22-c-relook-mission-path.md, ``real_c_relook``) -------------------------
    def _relook_bind(self, now_ns: int, b_in: dict) -> None:
        """2.2: at the B submit the operator confirmed, the relook's own authority -- B's serial, the targets
        revision, session, lease, the confirmed geometry (no preview), the moves left, the odometry and
        relocalization it was given under and the STOP count. B's registration rules stay as they are."""
        a, m_ = self.link.a, self.core.commands.mission
        seen = self.recognition.observe  # what an earlier job read is not this one's (the truck, 2026-12-28 21:06)
        self._relook = {
            "before": None if seen is None else seen.get("observe_id"),
            "serial": int(m_.register_serial), "pallet_id": m_.pallet_id, "handled": None, "looks": 0, "moves": 0,
            "steps": [], "state": None, "way_mission": self.core.commands.mission_id,
            "auth": {"b": {k: v for k, v in b_in.items() if k not in ("preview_ok", "preview_area", "relook_m", "goes_on")},
                     "destination_id": m_.destination_id, "targets_revision": int(m_.targets_revision),
                     "session_epoch": int(a.session_epoch), "lease_id": None if a.lease is None else a.lease.lease_id,
                     "client_id": None if a.lease is None else a.lease.client_id,
                     "stops": int(a.stops), "odom_gen": self.odom_gen,
                     "reloc_key": list(self._rec_view(now_ns).reloc_key)}}
        self.relook_last = None

    def _relook_submit_ready(self, queued):
        """``tick_start``'s ``submit_own`` (c-relook 2.2, Codex impl round 1 P1-1): None when the batch's first submit
        is not the relook record's own; else (refusal,) -- the readiness the console's submit meets, judged now, with
        the live relook record in the operator's start check's place."""
        rl = self._relook
        first = next((c for c in queued if getattr(c, "kind", None) == "submit"), None)
        if rl is None or first is None or rl.get("state") != "submitted" \
                or getattr(first, "request_id", None) != rl.get("request_id"):
            return None
        now_ns = int(self.clock())
        why = self._relook_why(rl, now_ns)
        if why is not None:
            return (f"relook:{why}",)
        if self.session.collect_failed is not None:
            return ("not_ready:collect_failed",)
        why = self.core.cargo.submit_refusal()
        if why is None:
            ready = ra.auto_ready_refusal(now_ns, "submit", self.evidence,
                                          bypass=frozenset(self._tick_bypass) | {"operator_start"})
            why = None if ready is None else f"not_ready:{ready}"
        return (why,)

    def _relook_clean_end(self) -> None:
        """2.4: the STOP count the relook record allows is the one its B's (or its move's, or its blocked C's) own clean
        end left -- a latch by that end alone; any STOP after it ends the record."""
        rl, fz = self._relook, self.frozen
        if rl is None or rl.get("auth") is None or fz is None or int(fz.register_serial or -1) != int(
                rl["serial"] if fz.kind == "B" else rl.get("c_serial") or -2):
            return
        rl["auth"]["stops"] = int(self._clean_end_stops)

    def _relook_why(self, rl: dict, now_ns: int) -> str | None:
        """2.2: the relook record alive (None) -- at the move's submit, in the operator confirmation's place at the
        preparation, at ARM and at the first DRIVE. ``c_serial``: the C registration this record's own going on made."""
        auth, rec_, a, core = rl.get("auth"), self.recognition, self.link.a, self.core
        if auth is None:
            return "relook_unbound"
        reg = rec_.registration
        if reg is None or int(reg.register_serial) != int(rl.get("c_serial") or rl["serial"]) \
                or reg.pallet_id != rl["pallet_id"]:
            return "registration_changed"
        if int(a.session_epoch) != auth["session_epoch"]:
            return "session_changed"
        if a.lease is None:
            return "lease_changed"
        if a.lease.lease_id != auth["lease_id"]:
            if a.lease.client_id != auth.get("client_id") or a.lease_lost == (a.lease.client_id, "lease_released"):
                return "lease_changed"  # another's, or taken again after it was given up: neither is a connection back
            auth["lease_id"] = a.lease.lease_id  # the same operator's page, back from a lost connection
        if self.odom_gen != auth["odom_gen"] or not self.odom_continuous:
            return "odometry_broken"
        if list(self._rec_view(now_ns).reloc_key) != list(auth["reloc_key"]):
            return "relocalized"
        if getattr(core, "field_recovery", None) is not None:
            return "field_recovery"
        if int(a.stops) != int(auth["stops"]):
            return "stopped"
        # not the targets revision: it goes up with every mission state and correction (B's own end included); the
        # pallet is bound by its registration serial above, the move's submit takes the revision of now
        return None

    def _relook_for(self, mission):
        """The relook record whose move ``mission`` is (None: another submit)."""
        rl = self._relook
        if rl is None or mission is None or rl.get("state") not in ("submitted", "moving"):
            return None
        return rl if getattr(mission, "request_id", None) == rl.get("request_id") else None

    def _relook_stand(self, rl):
        applied = self.core._applied_now()  # noqa: SLF001 -- the applied map <- odom correction
        return tuple(float(v) for v in compose(tuple(applied), tuple(rl["stand_odom_rear"])))

    def _relook_person(self, rl: dict, why: str, **extra) -> None:
        rl["state"] = "person"
        self.relook_last = {"b_register_serial": rl["serial"], "looks": rl["looks"], "moves": rl["moves"],
                            "steps": list(rl["steps"]), "state": "person", "why": why,
                            **({"goes_on": True} if rl.get("goes_on") else {}), **extra}
        self._emit({"t": "c_relook", **self.relook_last})

    def _relook_note(self, rl: dict, state: str, **extra) -> None:
        self.relook_last = {"b_register_serial": rl["serial"], "looks": rl["looks"], "moves": rl["moves"],
                            "steps": list(rl["steps"]), "state": state,
                            **({"goes_on": True} if rl.get("goes_on") else {}),
                            **({"why": "not_in_line", "lines": rl["lines"]} if rl.get("aim") and rl.get("lines") else {}), **extra}
        self._emit({"t": "c_relook", **self.relook_last})

    def _relook_tick(self, now_ns: int) -> None:
        """2.1, 2.6: a C observation that ended with the worker's relook verdict -- nothing read with nothing held for
        not a pallet, or the openings blocked in most reads as the registration's only refusal -- is observed once
        more from the same stand by the loop itself, through the console's own ``recognize`` checks, on the widened
        window about B's pallet centre; then up to two straight moves (2.3, 2.4), a C after each. Counted per B
        registration: a mission's end does not reset it. A read held for not a pallet, two pallets, the moves spent
        or a refused move go to the person."""
        rec_, self._page_away = self.recognition, None
        if not self._relook_open():
            return
        self._go_record_open(now_ns)  # closed whatever becomes of the way back: a STOP or a lost lease leaves it to nobody else
        rl = self._relook
        if rl is not None and rl.get("state") in ("waiting", "submitted", "moving", "moved"):
            self._relook_move_tick(rl, now_ns)
            return
        if rl is not None and rl.get("state") in ("going", "gone_in"):
            self._go_tick(rl, now_ns)
            return
        if self._look_waits_for_page(rl, now_ns):
            return
        if (rec_.busy() or self._go_way(rl, now_ns) or self._go_stranded(rl, now_ns) or self._go_look(rl, now_ns)
                or self._go_read(rl, now_ns)):
            return
        o, h = rec_.observe, rec_.handoff
        if h is None and rl is not None and rl.get("state") is None and (self.relook_last or {}).get("state") == "observing":
            # its own look ended without the stand (stop_ended, a move): the person takes over (Codex 5b-2 round 3 P2-1)
            self._relook_person(rl, "handoff_gone")
            return
        if o is None or o.get("stage") != "C" or o.get("status") in ("observing", "computing") or h is None:
            return
        serial = int(h["b_register_serial"])
        if rl is None or rl["serial"] != serial:
            rl = self._relook = {"serial": serial, "pallet_id": h["pallet_id"], "handled": None, "looks": 0,
                                 "moves": 0, "steps": [], "state": None, "auth": None}
        if o["observe_id"] in (rl["handled"], rl.get("before")):
            return
        if self._relook_broken_off(rl, o, now_ns):
            if rl.get("shut") is not None:
                rl["shut"].update(clear=0, hidden_ns=None)  # two on end, of one camera
            if rl.get("taken") is not None:
                rl["taken"]["hidden_ns"] = None
            return
        rl["handled"] = o["observe_id"]
        rl.pop("broken", None)
        # what each look from this very stand saw low: the loop's own look again may miss what the one before it saw
        gen, kept = rl.get("low") or (None, [])
        oid, low = rec_.observed_low or (None, ())
        if gen != rec_.handoff_gen or not o.get("relook_asked"):
            kept = []
        if rl.get("shut") is not None:
            saw = rl["shut"].get("saw")  # the last look that saw the thing in the blades' way counts till two on end are clear
            kept = [*(k for k in kept[:-RELOOK_LOWS] if k is saw), *kept[-RELOOK_LOWS:]]  # it may be waited for all day
        elif rl.get("taken") is not None:
            kept = kept[-RELOOK_LOWS:]
        rl["low"] = (rec_.handoff_gen, [*kept, *([low] if oid == o["observe_id"] and low else [])])
        why = self._relook_verdict(o, now_ns)
        base = {"observe_id": o["observe_id"], "status": o.get("status")}
        rl["seen"] = self._relook_seen(rl, o, now_ns)
        if self._relook_clearing(rl, o, low if oid == o["observe_id"] else (), now_ns, base):
            return
        if why != "read" and not (why is None and self._go_by_this(o, now_ns)) and self._go_line_first(rl, o, now_ns, base):
            return
        if o.get("look_for") is not None and why is None and self._relook_nearer(rl, o, now_ns, base):
            return
        if why is not None:
            if why != "read":
                self._relook_person(rl, why, **base)
            elif rl.get("goes_on"):
                if rl.get("state") != "person":  # called for: only the press that says so goes on
                    self._go_in(rl, o, now_ns, base)
            elif o.get("relook_asked"):
                rl["state"] = "read"
                self._relook_note(rl, "read", **base)
            return
        if rl.get("state") == "person" or any(x < 0 for x in rl["steps"]):  # not read a step back either: its last look
            self._relook_person(rl, "relook_spent", **base)
            return
        if self.core.commands.status in self.MISSION_ACTIVE:
            return
        if rl.get("c_serial"):  # read once already: the moves are B's, whose registration that read has replaced
            if not self._go_anew(rl, "not_read_again", now_ns, base):
                self._relook_person(rl, "not_read_again", **base)
            return
        why = self._relook_why(rl, now_ns)
        rl["unread"] = o.get("status") != "c_result"  # else its openings were seen blocked: not looked at until they are not
        step, why_step = (None, None) if why is not None else self._relook_step(rl)
        if why is None and why_step != "blade_way_blocked" and rl["unread"] and self._relook_taken(rl, step, now_ns, base):
            return
        # 2.6 1: once more from the same stand, nothing moves -- unless one press has it go on and it can go nearer: from
        # its first stand the truck read next to nothing, the second look as little as the first (2026-12-28)
        if rl["looks"] == 0 and rl["moves"] == 0 and not (rl.get("goes_on") and rl["unread"] and step is not None and step > 0):
            self._relook_same_stand(rl, base)
            return
        if (why is None and why_step != "blade_way_blocked" and (step is None or step < 0) and rl["unread"]
                and rl.get("stood", (None, 0)) != (rec_.handoff_gen, RELOOK_STAND_LOOKS)):
            self._relook_same_stand(rl, base)
            return
        if why is not None or step is None:
            if why is None and why_step == "blade_way_blocked" and self._relook_past(rl, why_step, now_ns, base):
                return
            self._relook_person(rl, why or why_step, **base)
            return
        self._relook_wait(rl, o, step, now_ns, base)

    def _relook_past(self, rl: dict, why: str, now_ns: int, base: dict) -> bool:
        """Something seen before the openings or in the blades' way: a foot there goes away, so it is looked at again from
        this very stand for ``RELOOK_SHUT_S`` before the person is called (docs/plans/2026-12-29-looks-past-a-foot.md); with one press
        the person is only told then, and it is looked at till it is gone (2026-12-31-blocked-way-waits.md)."""
        gen, shut = self.recognition.handoff_gen, rl.get("shut")
        if shut is None or shut["gen"] != gen:
            shut = rl["shut"] = {"gen": gen, "since_ns": int(now_ns), "clear": 0}
        lost = self._relook_waited(rl, shut, now_ns)
        shut.update(why=why, clear=0, way=rl.get("low_way") if why == "blade_way_blocked" else None)
        shut["openings"] = shut.get("openings") or self._relook_openings_shut(self.recognition.observe)
        if shut["way"] is not None:
            shut["saw"] = next((k for k in reversed(rl["low"][1])
                                if self._relook_low_in_way([k], self.recognition.handoff, *shut["way"])), shut.get("saw"))
        if lost:
            return False
        self._relook_look_past(rl, now_ns, base)
        return True

    def _relook_way_taken(self, rl: dict, now_ns: int) -> None:
        """With one press: the planner has something in the way of the look's own straight move, which has not begun. Looked at
        again from this very stand and asked for anew by what that look says, until it is gone or a STOP (2026-12-31-blocked-way-waits.md)."""
        taken, gen = rl.get("taken"), self.recognition.handoff_gen
        if taken is None or taken["gen"] != gen:
            taken = rl["taken"] = {"gen": gen, "since_ns": int(now_ns), "why": "way_taken"}
        taken.update(step_m=float(rl["step_m"]), hidden_ns=None)
        if rl.get("aim") is not None:  # straight back to line up again (``_go_line``): not made, it is no try, and the next look says anew
            rl.update(aim=None, near_rect=None, lines=(rl.get("lines") or [])[:-1])
        rl["state"] = None
        self._relook_look_past(rl, now_ns, {"shut_step_m": taken["step_m"]}, taken)

    def _relook_taken(self, rl: dict, step: float | None, now_ns: int, base: dict) -> bool:
        """After ``_relook_way_taken``: this look has no such move any more, so near is what stands there or so much of the pallet
        hidden by it. Looked at again for ``RELOOK_HIDDEN_S`` on end before it is judged as where nothing stands."""
        taken = rl.get("taken")
        if taken is None or taken["gen"] != self.recognition.handoff_gen or (step is not None and step * taken["step_m"] > 0):
            return False
        taken["hidden_ns"] = taken["hidden_ns"] or int(now_ns)
        if now_ns - taken["hidden_ns"] >= RELOOK_HIDDEN_S * 1e9:
            return False
        self._relook_look_past(rl, now_ns, {**base, "shut_step_m": taken["step_m"]}, taken)
        return True

    def _relook_look_past(self, rl: dict, now_ns: int, base: dict, shut: dict | None = None) -> None:
        shut, stood = shut or rl["shut"], rl.get("stood")
        why = self._relook_why(rl, now_ns) if rl.get("goes_on") else None
        if why is not None:  # a STOP, the lease given up, the place lost: it would not go on when the way is clear either
            self._relook_person(rl, why, **base)
            return
        waited = (now_ns - shut["since_ns"]) / 1e9
        self._relook_same_stand(rl, {**base, "shut": shut["why"], "shut_s": round(waited, 1),
                                     **({"called": True} if rl.get("goes_on") and waited >= RELOOK_SHUT_S else {})})
        rl["stood"] = stood or (None, 0)  # none of the looks more where nothing is read

    @staticmethod
    def _relook_waited(rl: dict, shut: dict, now_ns: int) -> bool:
        """Whether it was waited for as long as it is: with one press only a place not seen at all ends the wait."""
        if rl.get("goes_on"):
            return shut.get("hidden_ns") is not None and now_ns - shut["hidden_ns"] >= RELOOK_HIDDEN_S * 1e9
        return now_ns - shut["since_ns"] >= RELOOK_SHUT_S * 1e9

    def _relook_clearing(self, rl: dict, o: dict, low, now_ns: int, base: dict) -> bool:
        """A look after one that saw something there: clear itself, it is taken once more, and with ``RELOOK_CLEAR`` clear on
        end what the ones before them saw is gone; one alone may have missed it. One that did not see the place at all, no depth
        there or the pallet hidden whole, says neither: again, as long as ``_relook_waited`` has it. False: the look is
        judged as any."""
        shut = rl.get("shut")
        if shut is None or shut["gen"] != self.recognition.handoff_gen:
            rl.pop("shut", None)
            return False
        if self.core.commands.status in self.MISSION_ACTIVE:
            return False
        clear = self._relook_clear(rl, shut, o, low)
        shut["clear"] = shut["clear"] + 1 if clear else 0
        # read, its openings only not looked into: never time enough to go in by, something was seen there
        read = self._relook_candidate(o)[0]
        hidden = clear is None and (read is None or int(read.votes) < GO_VOTES)
        shut["hidden_ns"] = (shut.get("hidden_ns") or int(now_ns)) if hidden else None
        if clear is False:
            shut["openings"] = shut.get("openings") or self._relook_openings_shut(o)
            # what lies in the blades' way lies there however well the pallet reads by now: no way in is begun over it
            return (bool(rl.get("goes_on")) and shut["way"] is not None
                    and self._relook_low_in_way([low] if low else [], self.recognition.handoff, *shut["way"])
                    and self._relook_past(rl, "blade_way_blocked", now_ns, base))
        if clear is None and self._relook_waited(rl, shut, now_ns):
            return False
        if shut["clear"] < RELOOK_CLEAR:
            self._relook_look_past(rl, now_ns, base)
            return True
        gen, looks = rl["low"]
        rl["low"] = (gen, looks[-RELOOK_CLEAR:])
        rl.pop("shut")
        return False

    def _relook_openings_shut(self, o: dict | None) -> bool:
        from forklift_core.live.recognition_worker import c_gate

        cand = None if o is None else self._relook_candidate(o)[0]
        return cand is not None and c_gate(cand) is not None

    def _relook_clear(self, rl: dict, shut: dict, o: dict, low) -> bool | None:
        """Whether this look saw the place free where ``shut`` was seen; None: it did not see it."""
        from forklift_core.perception import blade_way as bw

        cand, _ = self._relook_candidate(o)
        if self._relook_openings_shut(o):
            return False
        few = rl.get("goes_on") and cand is not None and int(cand.votes) < GO_VOTES  # it could not go in by this look
        seen = cand is not None and not few and "openings_unseen" not in cand.flags
        if shut["way"] is None:
            return True if seen else None
        if self._relook_low_in_way([low] if low else [], self.recognition.handoff, *shut["way"]):
            return False
        # both were seen blocked: with one press both are seen free
        return True if bw.looked(low) >= bw.FRAMES and (seen or not (rl.get("goes_on") and shut.get("openings"))) else None

    def _relook_same_stand(self, rl: dict, base: dict) -> None:
        gen, n = rl.get("stood", (None, 0))
        rl["stood"] = (self.recognition.handoff_gen, n + 1 if gen == self.recognition.handoff_gen else 1)
        rl["looks"] += 1
        refused, fields = self._real_request_("recognize", {"stage": "C", "pallet_id": rl["pallet_id"]}, relook=True)
        if refused in GO_WAITS and rl.get("goes_on"):  # the stand settles first: ``_go_look`` asks
            rl.update(broken=(int(self.clock()), f"recognize:{refused}"), handled=None, looked=False)
        elif refused is not None:
            self._relook_person(rl, f"recognize:{refused}", **base)
        else:
            self._relook_note(rl, "observing", next_observe_id=fields.get("observe_id"), **base)

    def _go_anew(self, rl: dict, why: str, now_ns: int, base: dict) -> bool:
        """The way in was refused after the pallet had been registered as read, and the look after it needs a move: none of B's
        can be asked for any more, so the joined start comes up again from here with a registration of its own."""
        if not rl.get("goes_on") or rl.get("state") == "person" or self.placement is None:
            return False
        at = self.core.targets.pallets[rl["pallet_id"]].pose
        rl.update(aim=(float(at.x_m), float(at.y_m), float(at.yaw_rad)), near_rect=None, state="moved", since_ns=int(now_ns))
        self._relook_note(rl, "moved", why=why, **base)
        return True

    def _relook_wait(self, rl: dict, o: dict, step: float, now_ns: int, base: dict) -> None:
        if rl.get("c_serial"):  # a move of the approach's own registration, which the read has replaced, would be refused
            if not self._go_anew(rl, "not_read_again", now_ns, base):
                self._relook_person(rl, "not_read_again", **base)
            return
        for was in ("asked_ns", "asked_why"):
            rl.pop(was, None)  # another move's
        cam = self.recognition.observed_camera
        if cam is None or cam[0] != o["observe_id"]:
            self._relook_person(rl, "camera_unknown", **base)
            return
        bend = self._relook_bend(rl, float(step))
        rl.update(state="waiting", since_ns=int(now_ns), step_m=float(step), observe_id=o["observe_id"], bend=bend,
                  token=tuple(cam[1]), mount=cam[2], due=False, wait_s=0.0 if rl.get("goes_on") else RELOOK_WAIT_S)
        if rl.get("handled") is not None:
            rl["observe_id"] = rl["handled"]  # the last look, though it had no frame and the camera is the one's before it
        self._relook_note(rl, "waiting", step_m=float(step), wait_s=rl["wait_s"],
                          **({} if bend is None else {"bend_inv_m": [round(k, 4) for k in bend]}), **base)

    def _relook_candidate(self, o: dict) -> tuple:
        """(the C candidate the observation made, its result), or (None, None)."""
        rec_ = self.recognition
        for cid, oid in rec_._observe_of.items():  # noqa: SLF001
            res = rec_._results.get(cid) if oid == o["observe_id"] else None  # noqa: SLF001
            cand = None if res is None else next((c for c in res.candidates if c.candidate_id == cid), None)
            if cand is not None:
                return cand, res
        return None, None

    def _relook_seen(self, rl: dict, o: dict, now_ns: int) -> dict | None:
        """What this stand's look saw of the pallet, for the move from this very stand: its face and the outline it may
        fill, in odom -- the read's own errors, or ``RELOOK_FALSE_M`` where they are less. Nothing seen: B's read, unless
        a look since B saw another pallet too."""
        from forklift_core.live import c_region as cr

        cand, res = self._relook_candidate(o)
        two = o.get("two_seen") if cand is None else bool(cand.rivals)
        rl["two_seen"] = bool(rl.get("two_seen") or two)
        oid, ahead = self.recognition.observed_ahead or (None, ())
        rl["ahead"] = None if cand is not None else tuple(ahead) if oid == o["observe_id"] else ()
        if cand is None:
            return None if rl["two_seen"] else self._relook_far_read()
        if two:
            return None  # which one is it is not known
        spec = self.recognition.s.spec
        try:
            err = self.recognition.c_register_inputs(cand, res, self._rec_view(now_ns))["pose_error"]
            rect = cr.pose_rect(cand.face_odom, float(res.frozen.deck_depth_m), float(spec.deck_width_m),
                                lateral_m=max(err[0], RELOOK_FALSE_M), along_m=max(err[1], RELOOK_FALSE_M),
                                yaw_rad=max(err[2], RELOOK_FALSE_RAD))
        except (TypeError, ValueError):
            return None
        return {"face_odom": tuple(float(v) for v in cand.face_odom), "rect_odom": rect}

    def _relook_far_read(self) -> dict | None:
        """The pallet where B's camera read it from afar, as wrong as such a read may be (lead 2026-12-25): B's range
        rectangle ended the way at a lens distance of 0.72 m or more, short of where it reads for sure. A place a person
        put on the map, which no camera has read, the same: ``_relook_surface`` keeps the forks off what really stands there."""
        from forklift_core.live import c_region as cr

        rec_ = self.recognition
        reg, h = rec_.registration, rec_.handoff
        if reg is None or h is None or reg.stage != "B" or int(h["b_register_serial"]) != int(reg.register_serial):
            return None
        face = tuple(float(v) for v in h["b_face_odom"])
        try:
            rect = cr.pose_rect(face, float(reg.result.frozen.deck_depth_m), float(rec_.s.spec.deck_width_m),
                                lateral_m=RELOOK_FALSE_M, along_m=RELOOK_FALSE_M, yaw_rad=RELOOK_FALSE_RAD)
        except (TypeError, ValueError):
            return None
        return {"face_odom": face, "rect_odom": rect, "from": "b"}

    def _relook_nearer(self, rl: dict, o: dict, now_ns: int, base: dict) -> bool:
        """Plan 2026-12-23-c-near-read 4: the pallet was read, its place or its openings not for sure. From afar: nearer,
        and looked at again. As near as it goes: openings seen blocked are looked at again for a while, then the person; a place still unsure or
        openings not seen are warned, and the read is the person's to register. False: the look is judged as before."""
        from forklift_core.live.recognition_worker import c_gate

        if self.core.commands.status in self.MISSION_ACTIVE or rl.get("state") == "person":
            return False
        base = {**base, "look_for": o["look_for"]}
        if self._relook_may_go_on(rl) and self._relook_why(rl, now_ns) is None:
            step, why = self._relook_forward(rl)
            if step is not None:
                self._relook_wait(rl, o, step, now_ns, base)
                return True
            if why == "blade_way_blocked":
                if not self._relook_past(rl, why, now_ns, base):
                    self._relook_person(rl, why, **base)
                return True
        cand, _ = self._relook_candidate(o)
        if c_gate(cand) is not None:
            if not self._relook_past(rl, "opening_blocked", now_ns, base):
                self._relook_person(rl, "opening_blocked", **base)
            return True
        if rl.get("goes_on"):
            self._go_in(rl, o, now_ns, base)
            return True
        rl["state"] = "read"
        self._relook_note(rl, "read", unsure=o["look_for"], **base)
        return True

    @staticmethod
    def _relook_may_go_on(rl: dict) -> bool:
        """Two moves forward at most, and none after the step back: it was not read there."""
        return rl["moves"] < RELOOK_MOVES and not any(x < 0 for x in rl["steps"])

    def _relook_hull(self, rl: dict):
        """What the move keeps off, in the map now: what this stand's look saw, else B's read (``_relook_seen``); B's
        range rectangle where another pallet was seen too."""
        seen = rl.get("seen")
        return self.core.b_hull({**rl["auth"]["b"], "hull_odom": None if seen is None else seen["rect_odom"]})

    def _relook_way_blocked(self, rl: dict, h: dict, d: float, way=None) -> bool:
        """Something at the blades' height where the forks would go, in the frames of any look from this stand (plan
        2026-12-21 2.2's judgement, C's before its insert): the LiDAR does not see it. ``way``: the steered step's poses
        from the axle, else ``d`` straight on."""
        gen, looks = rl.get("low") or (None, [])
        blocked = gen == self.recognition.handoff_gen and self._relook_low_in_way(looks, h, d, way)
        if blocked and way is None:
            rl["low_way"] = (d,)  # where a later look is asked whether it is gone
        return blocked

    def _relook_low_in_way(self, looks, h: dict, d: float, way=None) -> bool:
        from forklift_core.perception import blade_way as bw

        rec_ = self.recognition
        if rec_.s.fork_blades is None:
            return False
        x, y, yaw = (float(v) for v in h["end_odom_rear"])
        path = np.array([(x, y, yaw), (x + d * math.cos(yaw), y + d * math.sin(yaw), yaw)] if way is None else
                        [compose((x, y, yaw), tuple(float(v) for v in p)) for p in way])
        tip = float(self.core.geometry.axle_to_fork_tip_m)
        return any(bw.judge(bw.in_the_way(low, path, blades=rec_.s.fork_blades, tip_m=tip), seen=len(low), looked=bw.looked(low))["why"]
                   for low in looks)

    def _relook_step(self, rl: dict) -> tuple:
        """docs/plans/2026-12-23-c-near-read.md 3: (signed metres, None) of the next move, or (None, why): forward to where
        the lens reads for sure, or as far that way as the rules let it. Already there and not read: 0.10 m back, once --
        also where the pallet's outline ends the way sooner (lead 2026-12-25: 0.72 m, and the person was called at once)."""
        d, why = self._relook_forward(rl) if self._relook_may_go_on(rl) else (None, "relook_spent")
        if d is not None:
            return d, None
        if (why == "lens_too_close" or rl.get("unread") and why not in ("blade_way_blocked", "handoff_gone", "ahead_unseen")) \
                and not any(x < 0 for x in rl["steps"]):
            if rl.get("ahead") is not None and self._relook_surface(rl["ahead"], 0.0) is None:
                return None, "ahead_unseen"  # a camera without depth reads nothing from 0.10 m farther off either
            d, stop = self._relook_free(rl, self.recognition.handoff, -RELOOK_STEP_M)
            return (None, stop) if stop is not None else (d, None)
        return None, why

    def _relook_stop(self) -> tuple:
        """(the way through a full stop, the largest curvature the steering may hold meanwhile) of the relook's move, at
        the speed the confirmed area was drawn for."""
        from forklift_core.planning import b_approach as ba

        model = self._b_stop_model()
        kappa = model.pop("kappa_max_inv_m")
        return ba.stop_way(speed_mps=self._b_speed_cap() + self.B_PREVIEW_SPEED_SLACK_MPS, **model), float(kappa)

    def _relook_forward(self, rl: dict) -> tuple:
        """How far forward from the handoff's stand: the lens at ``RELOOK_LENS_M`` from the face, the fork tip no nearer
        than 0.10 m, every stop on the way off the pallet's outline (``_relook_hull``) and inside the confirmed area.
        (None, why) when less than ``RELOOK_LEAST_M`` is left."""
        from forklift_core.live import c_region as cr

        rec_, core = self.recognition, self.core
        h = rec_.handoff
        if h is None:
            return None, "handoff_gone"
        off_ = float(self.rear_offset_m if self.rear_offset_m is not None else rec_.s.rear_offset_m)
        face_x = float(h["b_face_base"][0])
        if rl.get("seen") is not None:
            face_x = cr.lens_to_face_m(h["end_odom_rear"], (off_, 0.0), rl["seen"]["face_odom"])
        room = {"lens_too_close": face_x - float(rec_.s.camera_xy[0]) - RELOOK_LENS_M,
                "tip_too_close": face_x - (float(core.geometry.axle_to_fork_tip_m) - off_) - RELOOK_TIP_KEEP_M}
        why = min(room, key=room.get)
        if room[why] >= RELOOK_LEAST_M and rl.get("ahead") is not None:
            left = self._relook_surface(rl["ahead"], room[why])
            if left is None:
                return None, "ahead_unseen"
            if left < room[why]:
                room, why = {"surface_too_close": left}, "surface_too_close"
        if room[why] < RELOOK_LEAST_M:
            return None, why
        d, stop = self._relook_free(rl, h, room[why])
        if d < RELOOK_LEAST_M:
            return None, stop or why
        return (None, "blade_way_blocked") if self._relook_way_blocked(rl, h, d) else (d, None)

    def _relook_bend(self, rl: dict, d: float) -> list | None:
        """docs/plans/2026-12-28-steered-step.md: the two bends the step of ``d`` m forward takes to stand better in line with
        the pallet -- as this stand's look read it, else as registered. None, straight on: too short, in line already, one
        of two pallets, the file ``straight_step`` there, or the steered way nearer the pallet or something low than a step may
        go. What the LiDAR sees and the pallet's outline are asked of it by the planner, which goes straight instead."""
        from forklift_core.planning import step_bend

        rec_, h, file_ = self.recognition, self.recognition.handoff, self.recognition.s.straight_step
        if h is None or rec_.s.fork_blades is None or rl.get("two_seen") or d < step_bend.LEAST_M \
                or (file_ is not None and file_.exists()):
            return None
        fit = self._c_fit(self._c_stop_error_m())
        if fit is None or not fit.ready or fit.depth_line_m is None or fit.m_eff_m is None:
            return None
        back, face = invert(tuple(h["end_odom_rear"])), h["b_face_odom"] if rl.get("seen") is None else rl["seen"]["face_odom"]
        fx, fy, turn = compose(back, tuple(float(v) for v in face))
        turn = math.remainder(turn, math.tau)
        bend = step_bend.pick((fx, fy, turn), d, depth_m=float(fit.depth_line_m),
                              room_m=float(fit.m_eff_m) - self.LINED_UP_GAP_M, centre_m=float(rec_.s.spec.deck_depth_m) / 2,
                              seat=(self.core.C_SEAT_SIDE_M, self.core.C_SEAT_RAD))
        if bend is None or not any(bend):
            return None
        way, _ = step_bend.way((0.0, 0.0, 0.0), bend, d)
        tip, half = float(self.core.geometry.axle_to_fork_tip_m), self._blades_half_m()
        x, y, yaw = way.T
        tips = [(x + tip * np.cos(yaw) - s * np.sin(yaw), y + tip * np.sin(yaw) + s * np.cos(yaw)) for s in (-half, half)]
        if max(float(np.max((tx - fx) * math.cos(turn) + (ty - fy) * math.sin(turn))) for tx, ty in tips) > -RELOOK_TIP_KEEP_M:
            return None
        if rl.get("ahead") is not None:
            go = max(float(np.max(tx)) for tx, _ in tips) - tip  # the outer blade of a turn goes farther on than the axle
            left = self._relook_surface(rl["ahead"], go, aside_m=float(np.max(np.abs(y + tip * np.sin(yaw)))))
            if left is None or left < go - 1e-6:
                return None
        return None if self._relook_way_blocked(rl, h, d, way) else [float(v) for v in bend]

    def _blades_half_m(self) -> float:
        """From the truck's axis to the outer edge of its blades (unknown: the body's)."""
        blades = self.recognition.s.fork_blades
        return (float(self.core.geometry.unloaded_footprint.half_width_m) if blades is None else
                max(abs(at) + width / 2 for at, width in blades))

    def _relook_surface(self, ahead: tuple, to: float, aside_m: float = 0.0) -> float | None:
        """How far of ``to`` metres forward the fork tips keep ``RELOOK_SURFACE_KEEP_M`` to the nearest surface in the
        blades' way, a pallet or not, by the depth of the look that read nothing (lead 2026-12-25: a pallet nearer than
        it was put on the map, the camera not reading it). ``aside_m``: how far to a side the tips swing on a steered step.
        None: too little depth there to say."""
        from forklift_core.perception import blade_way as bw

        rec_ = self.recognition
        off_ = self.rear_offset_m if self.rear_offset_m is not None else rec_.s.rear_offset_m
        tip_x_m = float(self.core.geometry.axle_to_fork_tip_m) - float(off_)
        x, saw = bw.nearest_ahead(ahead, tip_x_m=tip_x_m, half_y_m=self._blades_half_m() + aside_m,
                                   to_x_m=tip_x_m + max(to + RELOOK_SURFACE_KEEP_M, RELOOK_SURFACE_LOOK_M))
        if saw < bw.FRAMES:
            return None
        return to if x is None else min(to, x - tip_x_m - RELOOK_SURFACE_KEEP_M)

    def _relook_free(self, rl: dict, h: dict, to: float) -> tuple:
        """(how far of ``to`` metres, signed, the truck may go straight from the handoff's stand, what ends it): every stop
        on the way off the pallet's outline and inside the confirmed area, as the adoption and the transmit check ask."""
        from forklift_core.planning import b_approach as ba
        from forklift_core.planning.geometry import Rectangle

        core, b = self.core, rl["auth"]["b"]
        hull, area = self._relook_hull(rl), Rectangle(*(float(v) for v in b["area"]))
        start = compose(tuple(core._applied_now()), tuple(h["end_odom_rear"]))  # noqa: SLF001
        s, kappa = self._relook_stop()
        return ba.straight_free(start, to, core.geometry.unloaded_footprint, hull, area, s_m=s, kappa_max_inv_m=kappa,
                                need_m=float(b["bounds"]["stop_error_m"]) + float(core.B_FORK_MARGIN_M))

    def _relook_move_tick(self, rl: dict, now_ns: int) -> None:
        """2.4: the 5 s standing with the move shown, the rearm of B's own clean latch, the loop's own submit through
        the arbiter, the move, the new handoff and its C."""
        rec_, a, core = self.recognition, self.link.a, self.core
        cmds = core.commands
        state = rl["state"]
        if state == "waiting":
            why = self._relook_why(rl, now_ns)
            o = rec_.observe
            if why is None and (o is None or o.get("observe_id") != rl["observe_id"]):
                why = "observed_again"  # a person's observation meanwhile (Codex design round 2 P1-2)
            if why is None and cmds.status in self.MISSION_ACTIVE:
                why = "mission_submitted"
            h = rec_.handoff
            if why is None and (h is None or int(h["b_register_serial"]) != int(rl["serial"])):
                why = "handoff_gone"
            if why is not None:
                self._relook_person(rl, why)
                return
            # the 5 s over: the rearm and the submit wait for the cycle's console requests (``_relook_due``, the arbiter's
            # ``before_context``) -- a person's observation or submit of this same cycle comes first (round 1 P1-1)
            rl["due"] = int(now_ns) - int(rl["since_ns"]) >= int(rl.get("wait_s", RELOOK_WAIT_S) * 1e9)
            return
        if state == "submitted":
            got = [r for r in a.internal_replies if r.get("request_id") == rl["request_id"]]
            a.internal_replies = [r for r in a.internal_replies if r.get("request_id") != rl["request_id"]]
            if not got:
                if int(now_ns) - int(rl["since_ns"]) > int(RELOOK_HANDOFF_S * 1e9):
                    self._relook_person(rl, "submit:unanswered")
                return
            if got[-1].get("t") != "ack":
                why = str(got[-1].get("reason"))
                rl.setdefault("asked_ns", int(rl["since_ns"]))
                if why.startswith(GO_WAITS_FOR) and int(now_ns) - rl["asked_ns"] <= int(RELOOK_HANDOFF_S * 1e9):
                    rl.update(state="waiting", asked_why=why)  # a late map or tick passes by itself: asked again
                    return
                self._relook_person(rl, f"submit:{why}")
                return
            rl.pop("asked_ns", None)
            rl.update(state="moving", mission_id=got[-1].get("mission_id"))
            return
        if state == "moving":
            if cmds.mission_id != rl.get("mission_id") or cmds.status not in RELOOK_ENDS:
                return
            if cmds.status != "done":
                if rl.get("goes_on") and cmds.status == "failed" and cmds.end_reason == RELOOK_WAY_TAKEN:
                    self._relook_way_taken(rl, now_ns)
                    return
                self._relook_person(rl, f"move_ended:{cmds.end_reason or cmds.status}")
                return
            rl.pop("taken", None)
            rl["moves"] += 1
            rl["steps"].append(float(rl["step_m"]))
            rl.update(state="moved", since_ns=int(now_ns))
            way = core.paths.get("approach")  # ``steered``: the planner took the bends, and did not go straight instead
            self._relook_note(rl, "moved", step_m=rl["step_m"], **({} if rl.get("bend") is None else {
                "steered": way is not None and bool(np.any(np.asarray(way.curvatures_inv_m)))}))
            return
        # moved: the new handoff (DISARM, the hold released, a new stand), then C on the widened window
        why = self._relook_why(rl, now_ns)
        if why is not None:
            self._relook_person(rl, why)
            return
        if int(now_ns) - int(rl["since_ns"]) > int(RELOOK_HANDOFF_S * 1e9):
            self._relook_person(rl, "handoff_not_made")
            return
        if rl.get("aim") is not None:  # far enough back for a way to start here (``_go_line``)
            fields = self.placement.register_from_here(self, rl["aim"], rl.get("near_rect"))
            if fields is not None:
                again = (self.relook_last or {}).get("why")
                rl.update(serial=int(fields["register_serial"]), c_serial=None, way_ns=None, near=None, aim=None, near_rect=None)
                self._go_out(rl, now_ns, **({"why": "not_in_line", "lines": rl["lines"]} if rl.get("lines") else
                                        {"why": again if again in (GO_BLOCKED, GO_ASIDE, "not_read_back") or GO_NO_WAY.match(str(again)) else "read_back"}))
            return
        h = rec_.handoff
        if h is None or int(rec_.handoff_gen) <= int(rl["handoff_gen"]) or rec_.busy() \
                or int(h["b_register_serial"]) != int(rl["serial"]):
            return
        refused, fields = self._real_request_("recognize", {"stage": "C", "pallet_id": rl["pallet_id"]}, relook=True)
        if refused in ("not_still", "slam_stale", "recognition_busy"):
            return  # the stand settles first
        if refused is not None:
            self._relook_person(rl, f"recognize:{refused}")
            return
        rl["state"] = None
        self._relook_note(rl, "observing", next_observe_id=fields.get("observe_id"))

    def _relook_due(self, now_mono: float) -> None:
        """The arbiter's ``before_context`` (c-relook 2.4, Codex impl round 1 P1-1, P2-1): after this cycle's console
        requests and before its mission requests are queued, a waiting move whose 5 s are over is judged again -- the
        record, the observation it was bound to, no submit of the person's in this cycle, the lease live, the stand
        and camera -- then B's own clean latch is rearmed and the move submitted into this very queue."""
        rl, rec_, a, core = self._relook, self.recognition, self.link.a, self.core
        if rl is not None and rl.get("state") == "going" and self._relook_open():
            self._go_due(rl, now_mono)
            return
        if rl is None or rl.get("state") != "waiting" or not self._relook_open():
            return
        if any(p.get("kind") in ("mission_submit", "mission_resume") and not p.get("settled") and not p.get("internal")
               for p in a.pending):
            # a person's submit in any cycle of the 5 s, taken or refused (Codex 5b-2 round 2 P2-1)
            self._relook_person(rl, "mission_submitted")
            return
        if not rl.get("due"):
            return
        now_ns = int(self.clock())
        if now_ns - int(rl.get("asked_ns", now_ns)) > int(RELOOK_HANDOFF_S * 1e9):
            self._relook_person(rl, f"submit:{rl.get('asked_why', 'not_ready:wait')}")
            return
        why = self._relook_why(rl, now_ns)
        o, h = rec_.observe, rec_.handoff
        if why is None and (o is None or o.get("observe_id") != rl["observe_id"] or rec_.busy()):
            why = "observed_again"
        if why is None and (core.commands.status in self.MISSION_ACTIVE or any(
                p.get("kind") in ("mission_submit", "mission_resume") and not p.get("settled") for p in a.pending)):
            why = "mission_submitted"
        if why is None and not self._lease_valid(now_ns):
            why = "lease_lost"
        if why is None and (h is None or int(h["b_register_serial"]) != int(rl["serial"])):
            why = "handoff_gone"
        if why is None and rec_.s.mount_now() != rl["mount"]:
            why = "mount_changed"
        if why is None and not rec_.token_ok(rl["token"], now_ns):
            why = "camera_changed"
        if why is not None:
            self._relook_person(rl, why)
            return
        if a.mode == "STOPPED":
            if not (self.permit.state == ra.LATCHED and self._clean_end_stops == a.stops):
                self._relook_person(rl, "latched")  # latched by more than B's own clean end (design round 2 P1-1)
                return
            why = a.internal_rearm(float(now_mono))
            if why in GO_WAITS and rl.get("goes_on") and now_ns - int(rl["since_ns"]) <= int(RELOOK_HANDOFF_S * 1e9):
                return  # no 5 s went by since the stand here
            if why is not None:
                self._relook_person(rl, f"rearm:{why}")
                return
        rid = f"relook-{rl['serial']}-{rl['moves'] + 1}-{secrets.token_hex(3)}"
        why = a.internal_submit(rid, rl["pallet_id"], rl["auth"]["destination_id"], int(core.targets.revision),
                                int(rl["serial"]), float(now_mono))
        if why in GO_WAITS and rl.get("goes_on"):
            rl.setdefault("asked_ns", now_ns)  # not even taken, a sample of the stand missing: as one refused for a moment
            rl["asked_why"] = why
            return
        if why is not None:
            self._relook_person(rl, f"submit:{why}")
            return
        rl.update(state="submitted", request_id=rid, stand_odom_rear=[float(v) for v in h["end_odom_rear"]],
                  handoff_gen=int(rec_.handoff_gen), since_ns=now_ns)
        if "asked_ns" not in rl:  # one row for one move, however often it is asked
            self._relook_note(rl, "submitted", step_m=rl["step_m"], request_id=rid)

    # --- going on by itself (docs/plans/2026-12-25-one-press-camera.md): the one press covered the look and the insert --
    def _go_look(self, rl: dict | None, now_ns: int) -> bool:
        """The first C from B's stand, asked by the loop: True while it is this one's to ask."""
        h = self.recognition.handoff
        if (rl is None or not rl.get("goes_on") or rl.get("state") is not None or rl["handled"] is not None or h is None
                or int(h["b_register_serial"]) != int(rl["serial"]) or rl.get("looked")
                or self.core.commands.status in self.MISSION_ACTIVE):
            return False
        broken = rl.get("broken")
        if broken is not None and now_ns - broken[0] > RELOOK_HANDOFF_S * 1e9:
            rl["handled"] = (self.recognition.observe or {}).get("observe_id")  # judged, or lost: not once more after the call
            self._relook_person(rl, broken[1])  # the stand did not come back in time
            return True
        why = self._relook_why(rl, now_ns)
        if why is None:
            # backed off to read it: from there the far read has it, whose openings are not looked into
            stage = "B" if h.get("reads_first") else "C"
            why, fields = self._real_request_("recognize", {"stage": stage, "pallet_id": rl["pallet_id"]}, relook=True)
            if why in GO_WAITS:  # the stand settles first; one that does not is told, never waited for without a word
                since = rl["settling"] = rl.get("settling") or int(now_ns)
                if now_ns - since > RELOOK_HANDOFF_S * 1e9:
                    self._relook_person(rl, f"recognize:{why}")
                return True
            if why is None:
                rl["looked"], rl["settling"] = True, None
                first = rl.get("out_of_line")
                if first is not None and first["gen"] == self.recognition.handoff_gen:
                    first["asked"] = fields.get("observe_id")  # that look broken off by a stop: this one is in its place
                if stage == "B":
                    rl.update(reading=fields.get("observe_id"), reads=rl.get("reads", 0) + 1)
                self._relook_note(rl, "observing", next_observe_id=fields.get("observe_id"))
                return True
        self._relook_person(rl, f"recognize:{why}")
        return True

    def _go_read(self, rl: dict | None, now_ns: int) -> bool:
        """The read from where a start too close backed off to (``reads_first``): the way is asked anew from here, to the
        pallet where it was read, kept off as wide as that read may be wrong. True while it is this one's to say."""
        from forklift_core.live import recognition_worker as rw
        from forklift_core.perception.bundled_decision import pallet_centre

        rec_ = self.recognition
        o, h = rec_.observe, rec_.handoff
        if (rl is None or rl.get("reading") is None or rl.get("state") is not None or h is None or not h.get("reads_first")
                or o is None or o.get("observe_id") != rl["reading"]):
            return False
        view = self._rec_view(now_ns)
        mark = tuple(float(v) for v in h["b_face_odom"])
        found = [] if view.correction is None else [
            (c, res) for c, res in self._read_here(o)
            if int(c.votes) >= GO_VOTES and rw.b_gate(c, res, tuple(view.correction)) is None]
        why, lost = self._relook_why(rl, now_ns), not found and o.get("status") in LOOK_LOST
        if why is None and lost and not self._look_lost_for_good(rl, str(o["status"]), now_ns):
            rl["reads"] -= 1  # the camera or its reader gave nothing to read: no read without the pallet
            rl["looked"], rl["reading"] = False, None
            return True
        if why is None and not found:
            if not lost and rl["reads"] < RELOOK_STAND_LOOKS:
                rl["looked"], rl["broken"] = False, None  # once more from the same stand
                return True
            why = rl["broken"][1] if lost else "not_read_back"
        rl["reading"], rl["broken"] = None, None
        if why == "not_read_back" and rl.get("unread_back", 0) < GO_WAYS and self._go_anew(
                rl, why, now_ns, {"observe_id": o["observe_id"], "status": o.get("status")}):
            rl["unread_back"], rl["reads"] = rl.get("unread_back", 0) + 1, 0  # too far to be read: nearer again, by the map
            return True
        if why is not None:
            self._relook_person(rl, why, observe_id=o["observe_id"], status=o.get("status"))
            return True
        cand, res = min(found, key=lambda f: math.dist(f[0].face_odom[:2], mark[:2]))
        rec_.read_again(cand, res, tuple(view.correction))
        face = compose(tuple(view.correction), tuple(float(v) for v in cand.face_odom))
        depth = float(res.frozen.deck_depth_m)
        lined, _ = self._in_line(self.core.hooks.rear(), cand.face_odom)
        if lined["why"] is None:  # straight before it already: no way to look for, C from here and nearer as it needs
            base = rw.base_pose(tuple(h["end_odom_rear"]), float(self.rear_offset_m if self.rear_offset_m is not None
                                                                 else rec_.s.rear_offset_m))
            at = tuple(float(v) for v in cand.face_odom)
            rec_.handoff = {**{k: v for k, v in h.items() if k != "reads_first"}, "b_face_odom": list(at),
                            "b_face_base": list(rw.compose(rw.inverse(base), at))}
            rl["looked"], rl["read_face"] = False, (int(rl["serial"]), face)
            self._relook_note(rl, "read_back", observe_id=o["observe_id"], votes=int(cand.votes), in_line=True,
                              **{k: lined[k] for k in ("side_m", "yaw_deg", "gap_m")})
            return True
        rl.update(aim=tuple(float(v) for v in pallet_centre(face, depth)), state="moved", since_ns=int(now_ns),
                  near_rect=self._near_rect(face, depth))
        self._relook_note(rl, "read_back", observe_id=o["observe_id"], votes=int(cand.votes), pose=list(rl["aim"]))
        return True

    def _read_here(self, o: dict) -> list:
        """[(candidate, its result), ...] the observation made."""
        rec_ = self.recognition
        got = [(cid, rec_._results.get(cid)) for cid, oid in rec_._observe_of.items() if oid == o["observe_id"]]  # noqa: SLF001
        return [(c, res) for cid, res in got if res is not None for c in res.candidates if c.candidate_id == cid]

    def _relook_broken_off(self, rl: dict, o: dict, now_ns: int) -> bool:
        """The loop's own look ended with its stand, the board silent for a moment or a tick late, or without the camera or
        its reader (``LOOK_LOST``), and the truck has not left the place (``handoff`` is kept): asked for anew by
        ``_go_look`` once it stands again, for ``RELOOK_HANDOFF_S``."""
        if (o.get("status") not in LOOK_LOST or not rl.get("goes_on") or rl.get("state") is not None
                or not (o.get("relook_asked") or o["observe_id"] == rl.get("pressed")) or self.core.commands.status in self.MISSION_ACTIVE
                or self._relook_why(rl, now_ns) is not None):
            return False
        first = rl.get("out_of_line")
        if (first is not None and first["gen"] == self.recognition.handoff_gen and first["asked"] == o["observe_id"]
                and o["status"] not in ("stop_ended", "stop_changed", "lease_changed")):
            return False  # the stand is there and the look before this one read: ``_go_line_first`` goes on by it
        if self._look_lost_for_good(rl, str(o["status"]), now_ns):
            return False
        rl["handled"], rl["looked"] = None, False
        return True

    def _look_waits_for_page(self, rl: dict | None, now_ns: int) -> bool:
        """At the look's stand and nobody at the page: nothing moves and nothing is judged for as long as a lost operator is
        waited for on the way (``operator_wait_s``); the same operator's page back, the camera looks from here again. Given
        up by the operator, or a STOP: the person, as ever."""
        a = self.link.a
        if rl is None or self._lease_valid(now_ns):
            if rl is not None and rl.pop("no_page", None) is not None:  # nothing has its time from while nobody was there
                rl["settling"] = None
                if rl.get("broken") is not None:
                    rl["broken"] = (int(now_ns), rl["broken"][1])
                if rl.get("shut") is not None:
                    rl["shut"]["hidden_ns"] = None
                if rl.get("taken") is not None:
                    rl["taken"]["hidden_ns"] = None
            return False
        auth = rl.get("auth")
        if (auth is None or not rl.get("goes_on") or rl.get("state") is not None or self.recognition.handoff is None
                or a.config.auto_lease_loss != "wait" or self.core.commands.status in self.MISSION_ACTIVE
                or int(a.stops) != int(auth["stops"])
                or a.lease is None and (a.lease_lost or (None, None))[1] == "lease_released"):
            return False
        since = rl["no_page"] = rl.get("no_page") or int(now_ns)
        left = a.config.operator_wait_s - (now_ns - since) / 1e9
        if left < 0.0:
            return False
        self._page_away = {"id": int(since), "client_id": auth.get("client_id"), "left_s": left, "reason": "lease_lost", "losses": 1,
                           "resume": False, "phase": self.core.ms.phase, "loaded": bool(self.loaded()), "look": True}
        return True

    _page_away: dict | None = None  # what the page is told meanwhile: it asks for its lease again by it (protocol.js)

    @staticmethod
    def _look_lost_for_good(rl: dict, why: str, now_ns: int) -> bool:
        """Whether looks have been lost here one after the other for ``RELOOK_HANDOFF_S``."""
        if rl.get("broken") is None:
            rl["broken"] = (int(now_ns), why)
        return now_ns - rl["broken"][0] > RELOOK_HANDOFF_S * 1e9

    def _go_again(self, now_ns: int) -> None:
        """The person called for has set the pallet right and pressed on: this look, and what the first press covered, from
        here -- under the lease and the STOP count of now."""
        rl, a = self._relook, self.link.a
        if rl is None or not rl.get("goes_on") or rl.get("auth") is None or a.lease is None:
            return
        for was in ("asked_ns", "asked_why", "request_id", "confirmed", "registered", "arrived_ns", "settling", "reads", "reading", "unread_back", "taken"):
            rl.pop(was, None)  # what was asked before the person was called has no say in this press
        rl["pressed"] = (self.recognition.observe or {}).get("observe_id")
        rl.update(state=None, looks=0, moves=0, steps=[], looked=True, lines=None, out_of_line=None, aim=None,
                  stood=(None, 0), broken=None, blocked=None, aside=None, no_way=None, faces=[])
        if rl.get("shut") is not None:
            rl["shut"].update(since_ns=int(now_ns), clear=0, hidden_ns=None)
        rl["auth"].update(lease_id=a.lease.lease_id, client_id=a.lease.client_id, stops=int(a.stops), session_epoch=int(a.session_epoch))
        self._relook_note(rl, "observing")

    def go_ends(self, why: str) -> None:
        """What the one press confirmed is another job now: the rest waits for the person's."""
        rl = self._relook
        if (rl is not None and rl.get("goes_on") and rl.get("state") not in ("person", "gone_in")
                and (self.recognition is not None and self.recognition.handoff is not None or rl.get("state") is not None)):
            self._relook_person(rl, why)

    def _go_stopped(self, row: dict) -> bool:
        """An approach of the joined start ended by a stop of its own on the way (``GO_STOPS``)."""
        rl = self._relook
        return (rl is not None and bool(rl.get("goes_on")) and self.frozen is not None and self.frozen.kind == "B"
                and int(self.frozen.register_serial or -1) == int(rl["serial"]) and row.get("reason") in GO_STOPS)

    def _go_way(self, rl: dict | None, now_ns: int) -> bool:
        """B's way leaves the area drawn around it (``b_plan_changed``; nothing has moved), or B stopped on it: drawn now,
        and taken by the same press. Until ``GO_WAY_S`` goes by with no way kept, or no ground gained."""
        cmds = self.core.commands
        why = cmds.end_reason
        if (rl is None or not rl.get("goes_on") or rl.get("state") is not None or cmds.status in self.MISSION_ACTIVE
                or self.recognition.handoff is not None or rl["handled"] is not None or rl.get("looked")
                or self.frozen is None and cmds.status == "done"):
            return False
        if not (why in GO_STOPS or (why == "b_plan_changed" and self.core.b_preview is not None)):
            return self._go_failed(rl, now_ns)
        if why in GO_STOPS:
            rl["way_ns"] = None
            at = self.core.targets.pallets[rl["pallet_id"]].pose
            rear = self.core.hooks.rear()
            d, near = math.hypot(at.x_m - rear[0], at.y_m - rear[1]), rl.get("near")
            if near is None or d < near[0] - GO_NEARER_M:
                near = rl["near"] = (d, int(now_ns))
            since = near[1]
        else:
            since = rl["way_ns"] = int(now_ns) if rl.get("way_ns") is None else int(rl["way_ns"])
        if int(now_ns) - int(since) > int(GO_WAY_S * 1e9):
            self._relook_person(rl, why)
            return True
        self._go_out(rl, now_ns, **({"why": why} if why in GO_STOPS else {}))
        return True

    def _go_failed(self, rl: dict, now_ns: int) -> bool:
        """The approach of the joined start ended by something it cannot go on from by itself (no way from here, a stand
        too near): the person is told, never left with a truck that only stands there."""
        why = self._go_failure(rl, now_ns)
        if why is not None:
            self._relook_person(rl, why, step="way")
        return why is not None

    def _go_failure(self, rl: dict, now_ns: int) -> str | None:
        """Why the approach of the joined start failed, while nobody was told."""
        last = self.session.results[-1] if self.session.results else {}
        early = rl.get("state") == "gone_in" and rl["step"] == "way"  # before its own record was made: this one's looks are over
        if (not rl.get("goes_on") or not (early or rl.get("state") is None and rl["handled"] is None and not rl.get("looked"))
                or last.get("mission_id") is None or last["mission_id"] != rl.get("way_mission") or last["outcome"] == "done"
                or self.core.commands.status in self.MISSION_ACTIVE or last["reason"] in GO_PERSONS
                # a latch of the loop's own counts as a stop too (UBAI 1174181: ``rec_write:stop_changed``)
                or self._relook_why(rl, now_ns) in ("relook_unbound", "registration_changed", "session_changed",
                                                    "lease_changed")):
            return None
        return str(last["reason"])

    def _go_stranded(self, rl: dict | None, now_ns: int) -> bool:
        """The approach arrived and its stand is not to be looked from: dropped (the place lost, the truck moved), or not made
        in ``RELOOK_HANDOFF_S``. The person is told why, never left with a truck that only stands there (UBAI, 2026-12-27)."""
        last = self.session.results[-1] if self.session.results else {}
        if (rl is None or not rl.get("goes_on") or rl.get("state") is not None or rl["handled"] is not None or rl.get("looked")
                or self.recognition.handoff is not None or last.get("outcome") != "done" or last.get("mission_id") is None
                or last["mission_id"] != rl.get("way_mission") or self.core.commands.status in self.MISSION_ACTIVE):
            return False
        since = rl.setdefault("arrived_ns", (last["mission_id"], int(now_ns)))
        if since[0] != last["mission_id"]:
            since = rl["arrived_ns"] = (last["mission_id"], int(now_ns))
        if self._relook_why(rl, now_ns) in ("relook_unbound", "registration_changed", "session_changed", "lease_changed"):
            return False  # a person's own doing, or another's truck now (``_go_failure``)
        if self._b_done is not None and int(now_ns) - since[1] <= int(RELOOK_HANDOFF_S * 1e9):
            return False
        why = "handoff_not_made" if self._b_done is not None else self._stand_gone or "handoff_gone"
        self._b_done = None  # what is not looked from any more keeps no registration from where the truck stands waiting (Codex)
        self._relook_person(rl, why, step="stand")
        return True

    def _go_out(self, rl: dict, now_ns: int, **extra) -> None:
        """The approach, asked by the loop from where the truck stands (``_go_due``)."""
        rl.update(state="going", step="way", since_ns=int(now_ns), registered=None, request_id=None, confirmed=None)
        self._relook_note(rl, "going", step="way", **extra)

    def _go_line(self, rl: dict, o: dict, cand, res, now_ns: int, base: dict) -> bool:
        """The pallet read, the truck not in line with it: going in from here would back up and come on again on the wheels
        alone, farther than they are trusted. True: the approach, which follows the map, brings it up again to where the
        camera has the pallet -- first straight back when a way cannot start this near (UBAI 1174103: ``invalid_start``) --
        or the person is called, the figures shown. Judged before the read is registered: the move back is B's."""
        from types import SimpleNamespace

        from forklift_core.perception.bundled_decision import pallet_centre

        rec_, view = self.recognition, self._rec_view(now_ns)
        if self.placement is None or view.correction is None or rec_.c_why(cand, res, view) is not None:
            return False  # the registration's to say
        cand, res = self._go_same_angle(rl, cand, res, view.correction)
        c = rec_.c_register_inputs(cand, res, view)
        pose = tuple(float(v) for v in pallet_centre(c["face_map"], float(rec_.s.spec.deck_depth_m)))
        said = self.core.c_in_line(self._c_inputs_of(SimpleNamespace(
            pallet_id=rl["pallet_id"], register_serial=0, candidate=cand, result=res, pose=pose,
            correction=tuple(view.correction), extra={"c_region": self._c_region_of(c)})))
        if said.get("why") in GO_IN_LINE:
            return False
        line = {k: said.get(k) for k in ("why", "side_m", "yaw_deg", "gap_m")}
        first, rl["out_of_line"] = rl.get("out_of_line"), None
        if first is None or first["gen"] != rec_.handoff_gen:
            # one read's angle is up to 3 degrees out (truck 2026-12-28 23:10: 2.9 off, and in line at the next read with
            # nothing moved): backed off for only when a second one from this stand has it out of line too
            refused, fields = self._real_request_("recognize", {"stage": "C", "pallet_id": rl["pallet_id"]}, relook=True)
            if refused is None:
                rl["out_of_line"] = {"gen": rec_.handoff_gen, "read": (cand, res), "o": o,
                                     "asked": fields.get("observe_id")}
                self._relook_note(rl, "observing", why="out_of_line_once", line=line, next_observe_id=fields.get("observe_id"),
                                  **base)
                return True
        lines = [*(rl.get("lines") or ()), line]
        rl["lines"] = lines
        room = [-1.0 if x["gap_m"] is None else float(x["gap_m"]) for x in lines]
        if sum(x <= max(room[:i]) + GO_ROOMIER_M for i, x in enumerate(room) if i) >= GO_WAYS:
            self._relook_person(rl, "not_in_line", lines=lines)
            return True
        aim = pallet_centre(self._go_face(rl, c["face_map"]), float(rec_.s.spec.deck_depth_m))
        aim = tuple(float(v) for v in aim)
        near = None  # come up from too close, on its near read's outline: on this one's again
        if rec_.registration.extra.get("near") is not None:
            near = self._near_rect(c["face_map"], float(rec_.s.spec.deck_depth_m))
        rl["near_rect"] = near
        back = self._go_back_m(rl["pallet_id"], aim, *(() if near is None else (near,)))
        if back > 0.0:
            far, stop = self._relook_free(rl, rec_.handoff, -(back + GO_BACK_ROOM_M))
            if -far < back:
                self._relook_person(rl, stop or "no_room_behind", lines=lines)
                return True
            rl["aim"] = aim
            self._relook_wait(rl, o, far, now_ns, base)
            return True
        rl.update(aim=aim, state="moved", since_ns=int(now_ns))  # registered at the next tick, once it stands
        return True

    def _go_line_first(self, rl: dict, o: dict, now_ns: int, base: dict) -> bool:
        """The look again (``_go_line``) read nothing to go by: the truck is out of line as the one before it had the pallet."""
        first, cam = rl.get("out_of_line"), self.recognition.observed_camera
        if (first is None or first["gen"] != self.recognition.handoff_gen or first["asked"] != o["observe_id"]
                or rl.get("state") == "person"):
            return False
        if cam is None or cam[0] != o["observe_id"]:
            o = first["o"]  # not a frame came in the look again: the camera is the first one's
        return self._go_line(rl, o, *first["read"], now_ns, base)

    def _go_by_this(self, o: dict, now_ns: int) -> bool:
        """A look to look nearer after (``look_for``) read the pallet all the same, for a registration to take."""
        from forklift_core.live.recognition_worker import c_gate

        cand, res = self._relook_candidate(o)
        return (o.get("look_for") is not None and cand is not None and int(cand.votes) >= GO_VOTES and c_gate(cand) is None
                and self.recognition.c_why(cand, res, self._rec_view(now_ns)) is None)

    def _go_same_angle(self, rl: dict, cand, res, correction) -> tuple:
        """(the read noted, its angle the one all reads of this start have it at (``_go_face``), its result): what is judged,
        registered and gone in on. Its place is its own: that repeats to millimetres where a read's angle, of two frames
        sometimes, is 1-3 degrees out (truck 2026-12-28 23:10, ten reads)."""
        rec_, face = self.recognition, tuple(float(v) for v in compose(tuple(correction), tuple(cand.face_odom)))
        noted = rl.setdefault("noted", set())
        if cand.candidate_id not in noted:
            noted.add(cand.candidate_id)
            rl.setdefault("faces", []).append((face, max(1, int(cand.votes))))
            if self._go_turned(self._go_same_place(rl, face)):
                rl["faces"] = rl["faces"][-1:]  # the pallet was turned since: what was read before says nothing of it
        turn = math.remainder(self._go_face(rl, face)[2] - face[2], math.tau)
        if abs(turn) < 1e-9 or cand.candidate_id not in rec_._results:  # noqa: SLF001
            return cand, res
        x, y, yaw = (float(v) for v in cand.face_odom)
        same = dataclasses.replace(cand, face_odom=(x, y, math.remainder(yaw + turn, math.tau)))
        res = dataclasses.replace(res, candidates=tuple(same if c.candidate_id == cand.candidate_id else c for c in res.candidates))
        row = rec_.table._rows.get(cand.candidate_id)  # noqa: SLF001
        if row is not None:
            rec_.table._rows[cand.candidate_id] = (same, *row[1:])  # noqa: SLF001
        rec_._results[cand.candidate_id] = res  # noqa: SLF001
        self._emit({"t": "read_angle", "candidate_id": cand.candidate_id, "votes": int(cand.votes),
                    "read_deg": math.degrees(face[2]), "used_deg": math.degrees(face[2] + turn), "reads": len(rl["faces"])})
        return same, res

    @staticmethod
    def _go_same_place(rl: dict, face_map) -> list:
        """The reads so far that have the pallet where ``face_map`` has it, against it, by their angle: (x, y, yaw, votes)."""
        x, y, yaw = (float(v) for v in face_map)
        same = [(fx - x, fy - y, math.remainder(fyaw - yaw, math.tau), n) for (fx, fy, fyaw), n in rl.get("faces") or ()]
        return sorted((q for q in same if math.hypot(q[0], q[1]) <= GO_SAME_M), key=lambda q: q[2])

    @staticmethod
    def _go_middle(same: list) -> float:
        """The angle most votes give."""
        total, so_far, middle = sum(q[3] for q in same), 0, 0.0
        for q in same:
            so_far, middle = so_far + q[3], q[2]
            if 2 * so_far >= total:
                break
        return middle

    @classmethod
    def _go_turned(cls, same: list) -> bool:
        return abs(cls._go_middle(same)) > RELOOK_FALSE_RAD  # farther out than a read is

    @classmethod
    def _go_face(cls, rl: dict, face_map) -> tuple:
        """The face (map) the next way goes to: the reads of this start so far, by their votes, that have the pallet where
        ``face_map`` has it (nobody moved it between) and near the angle most votes give. One read's place repeats to a
        centimetre or two and its angle to 1-2 degrees only, 3-5 cm at the rear axle: aimed at the last one alone, five
        ways in turn missed (truck 2026-12-28)."""
        x, y, yaw = (float(v) for v in face_map)
        same = cls._go_same_place(rl, face_map)
        if not same:
            return x, y, yaw
        middle = 0.0 if cls._go_turned(same) else cls._go_middle(same)
        same = [q for q in same if abs(q[2] - middle) <= GO_SAME_RAD]
        total = sum(q[3] for q in same)
        dx, dy, dyaw = (sum(q[i] * q[3] for q in same) / total for i in range(3))
        return x + dx, y + dy, yaw + dyaw

    def _near_rect(self, face_map, depth_m: float) -> tuple:
        """The outline (map) a pallet read from near just now may fill: as wrong as such a read may be."""
        from forklift_core.live import c_region as cr

        return tuple(float(v) for v in cr.pose_rect(tuple(face_map), depth_m, float(self.recognition.s.spec.deck_width_m),
                                                    lateral_m=RELOOK_FALSE_M, along_m=RELOOK_FALSE_M, yaw_rad=RELOOK_FALSE_RAD))

    def _go_back_m(self, pallet_id: str, pose, near=None) -> float:
        """How far straight back from here the approach to the pallet at ``pose`` (its outline ``near``) may start: its
        search keeps the same room to the pallet at both ends of the way."""
        from forklift_core.planning import b_approach as ba
        from forklift_core.planning.geometry import Pose2D, Rectangle

        b, core = self._b_inputs_for(pallet_id, pose, near), self.core
        if isinstance(b, str):
            return 0.0  # the approach's own refusal says it
        clearance = min(float(core.options.planner_config.clearance_m),
                        (float(b["c_stop_distance_m"]) - float(b["lens_to_fork_tip_m"])) / 2)
        reach = float(b["hull_reach_m"])
        return float(ba.stand_back(Pose2D(*(float(v) for v in core.hooks.rear())), core.geometry.unloaded_footprint,
                                   Rectangle(*(float(v) for v in b["hull"])), need_m=reach + 0.005, reach_m=reach,
                                   clearance_m=clearance)[1])

    def _go_in(self, rl: dict, o: dict, now_ns: int, base: dict) -> None:
        """Read: registered, confirmed and submitted by the loop (``_go_due``, after the cycle's console requests)."""
        cand, res = self._relook_candidate(o)
        if cand is None or int(cand.votes) < GO_VOTES:
            if not self._go_line_first(rl, o, now_ns, base):
                self._relook_person(rl, "few_reads", **base)
            return
        if self._go_line(rl, o, cand, res, now_ns, base):
            return
        rl.update(state="going", step="in", since_ns=int(now_ns), candidate_id=cand.candidate_id, registered=None,
                  request_id=None, confirmed=None, observe_id=o["observe_id"])
        self._relook_note(rl, "going", step="in", **base)

    def _go_due(self, rl: dict, now_mono: float) -> None:
        """What the page does at a start -- rearm the last clean end, register, confirm, submit -- by the loop, through the
        same requests and checks. What passes by itself (a late map, the stand settling) is asked again."""
        a, core, rec_ = self.link.a, self.core, self.recognition
        now_ns = int(self.clock())
        if rl.get("request_id") is not None:
            return  # its answer is waited for (``_go_tick``)
        why = self._go_stand(rl, now_ns) or self._relook_why(rl, now_ns)
        if why is None and rl["step"] == "way" and self._go_record_open(now_ns):
            why = "record_closing"
        if why is None and (core.commands.status in self.MISSION_ACTIVE or any(
                p.get("kind") in ("mission_submit", "mission_resume") and not p.get("settled") for p in a.pending)):
            why = "mission_submitted"
        if why is None and not self._lease_valid(now_ns):
            why = "lease_lost"
        if why is None and rl["step"] == "in" and (rec_.busy() or rec_.observe.get("observe_id") != rl["observe_id"]):
            why = "observed_again"
        if why is None and a.mode == "STOPPED":
            why = ("latched" if not (self.permit.state == ra.LATCHED and self._clean_end_stops == a.stops)
                   else a.internal_rearm(float(now_mono)))
        pid = rl["pallet_id"]
        if why is None and rl["step"] == "in" and (rl["registered"] is None or self.registration_revision()
                                                   != int(core.targets.revision)):
            why, fields = self._real_request_("pallet_register", {"pallet_id": pid, "candidate_id": rl["candidate_id"]})
            if why is None:
                rl["registered"] = rl["c_serial"] = int(fields["register_serial"])
        if why is None:
            serial = int(rl["serial"] if rl["step"] == "way" else rl["registered"])
            msg = {"session_epoch": int(a.session_epoch), "pallet_id": pid, "targets_revision": int(core.targets.revision),
                   "register_serial": serial, "still_serial": self._still_serial}
            if rl["step"] == "way":
                got = self._b_inputs_for(pid)
                key_, prev = None if isinstance(got, str) else got["key"], core.b_preview
                msg.update(b_key=key_, relook=True, goes_on=True,  # a way drawn from another stand is not this one's
                           **({"b_preview": prev["hash"]} if prev is not None and prev.get("b_key") == key_ else {}))
            key = (serial, msg["targets_revision"], msg["still_serial"])
            if rl.get("confirmed") != key:
                why, _ = self._real_request_("operator_start", msg)
                if why is None:
                    rl["confirmed"] = key
                    return  # the submit in the next cycle: this one's admission was judged before the confirmation
        if why is None:
            rl["confirmed"] = None  # one submit's; refused, it is given again
            rid = f"go-{serial}-{secrets.token_hex(3)}"
            why = a.internal_submit(rid, pid, rl["auth"]["destination_id"], int(core.targets.revision), serial,
                                    float(now_mono))
            if why is None:
                rl.update(request_id=rid, asked_ns=now_ns)
                return
        self._go_refused(rl, why, now_ns)

    def _go_record_open(self, now_ns: int) -> bool:
        """The record of a way in that ended before the pallet (``_insert_aside``) is not closed yet: with it open the next start's
        ARM is refused. A write that failed is asked for again."""
        ir = self._insert_record
        if ir is None or ir["state"] == "closed" or ir["mission_id"] != self._aside_said or self.core.commands.end_reason != GO_ASIDE:
            return False
        if ir["state"] not in ("pending", "durable"):
            return False
        if ir["recovery_id"] not in self.closes_under_way() and now_ns - self._aside_close_ns >= self.ASIDE_CLOSE_S * 1e9:
            self._aside_close_ns = int(now_ns)
            self._withdrawn_close(now_ns, ir["mission_id"])
        return True

    def _go_stand(self, rl: dict, now_ns: int) -> str | None:
        """The stand the pallet was registered from, placed or read by the camera, ended (a slow tick is enough; a way that stopped moved the truck
        and the list): registered from the stand of now. ``not_still`` until there is one."""
        rec_, pid = self.recognition, rl["pallet_id"]
        if rl["step"] != "way" or self.placement is None or self.placement.pallet is None or self.placement.pallet_id != pid:
            return None
        if self._relook_why(rl, now_ns) is not None or (
                self.registration_revision() == int(self.core.targets.revision)
                and rec_.registration_why(self._rec_view(now_ns)) != "stop_changed"):
            return None
        fields = self.placement.register_from_here(self)
        if fields is None:
            return "not_still"
        rl["serial"] = int(fields["register_serial"])
        return None

    def _go_refused(self, rl: dict, why: str, now_ns: int) -> None:
        passing = why in GO_WAITS or why.startswith(GO_WAITS_FOR)
        if passing and int(now_ns) - int(rl["since_ns"]) <= int(RELOOK_HANDOFF_S * 1e9):
            return
        self._relook_person(rl, why, step=rl["step"])

    def _go_tick(self, rl: dict, now_ns: int) -> None:
        """The answer to the loop's own submit."""
        a, rid = self.link.a, rl.get("request_id")
        if rl["state"] == "gone_in" and rl["step"] == "way":
            self._go_failed(rl, now_ns)  # ended before it was this record's own
            return
        if rl["state"] == "gone_in" and self._go_blocked(rl):
            self._go_blocked_again(rl, now_ns)
            return
        if rl["state"] == "gone_in" or rid is None:
            return
        got = [r for r in a.internal_replies if r.get("request_id") == rid]
        a.internal_replies = [r for r in a.internal_replies if r.get("request_id") != rid]
        if not got:
            if int(now_ns) - int(rl["asked_ns"]) > int(RELOOK_HANDOFF_S * 1e9):
                self._relook_person(rl, "submit:unanswered")
            return
        rl["request_id"] = None
        rl.pop("asked_ns", None)  # this submit's: a move asked for later has its own 30 s
        if got[-1].get("t") != "ack":
            self._go_refused(rl, str(got[-1].get("reason")), now_ns)
            return
        rl["state"] = "gone_in"
        rl["way_mission"] = got[-1].get("mission_id") if rl["step"] == "way" else None
        rl["in_mission"] = got[-1].get("mission_id") if rl["step"] == "in" else None
        if rl["step"] == "in":
            self._relook_note(rl, "gone_in", mission_id=got[-1].get("mission_id"))

    def _go_blocked(self, rl: dict | None, row: dict | None = None) -> bool:
        """The joined start's way in ended (``row``: the last mission's result) before the forks went in: something seen where they
        would go, or their end at a leg, or no way in from where the pallet was read."""
        row = row if row is not None else self.session.results[-1] if self.session.results else {}
        return (rl is not None and bool(rl.get("goes_on")) and rl.get("state") == "gone_in" and rl.get("step") == "in"
                and rl.get("in_mission") is not None and row.get("mission_id") == rl["in_mission"]
                and (row.get("reason") in (GO_BLOCKED, GO_ASIDE) or GO_NO_WAY.match(str(row.get("reason"))))
                and self.core.commands.status not in self.MISSION_ACTIVE)

    def _go_blocked_again(self, rl: dict, now_ns: int) -> None:
        """The approach once more from here, which backs off first and has the camera read the pallet anew: what one look saw
        there and no thing stands at is not seen again (truck 2026-12-28). Seen, or without a way in, ``GO_WAYS`` times more, the
        person's; out of line it is lined up again as often as it takes, from the third time on from farther off (lead 2026-12-29)."""
        why = str(self.session.results[-1]["reason"])
        count = "aside" if why == GO_ASIDE else "blocked" if why == GO_BLOCKED else "no_way"
        n = rl[count] = int(rl.get(count) or 0) + 1
        if why != GO_ASIDE and n > GO_WAYS:
            self._relook_person(rl, why, **{count: n})
            return
        at = self.core.targets.pallets[rl["pallet_id"]].pose
        rl.update(aim=(float(at.x_m), float(at.y_m), float(at.yaw_rad)), near_rect=None, lines=None,
                  out_of_line=None, state="moved",
                  since_ns=int(now_ns), in_mission=None)  # registered at the next tick, once it stands
        self._relook_note(rl, "moved", why=why, **{count: n})

    def _relook_verdict(self, o: dict, now_ns: int) -> str | None:
        """None when the ended observation is one to look at again (design 2.1); "read" when it read the pallet; else
        why it goes to the person. A ``c_result`` needs its candidate refused by the blocked openings alone: the
        register's other checks (``c_why``: the fork fit, the region) pass (Codex design round 2 P2-1)."""
        rec_ = self.recognition
        if not o.get("relook"):
            if o.get("status") == "c_result":
                return "read"
            return o.get("status") or "unknown"
        if o.get("status") != "c_result":
            return None
        cand, res = self._relook_candidate(o)
        if cand is not None:
            return None if rec_.c_why(cand, res, self._rec_view(now_ns)) is None else "c_register_refused"
        return "candidate_gone"

    def _b_off_watch(self, t: float, rear) -> None:
        """3b-1 (design 2.1, 2.9, 2.10): with ``real_b_stop_replan`` B off its path is held as one stop -- the wheels 0,
        the 5 s stand, then the core's stop replan -- from the tick it is first seen until a new approach tracker or
        the mission's end; never while the first moving DRIVE is unproven (its own end goes first) or without a
        replan left (it ends ``b_off_path`` at once, as before)."""
        core = self.core
        st = self._b_off_stop
        tracker = core.trackers.get("approach")
        if st is not None and (st["gen"] != core.commands.mission_gen or core.ms.phase != "approach"
                               or st["tracker"] != id(tracker)):
            st = self._b_off_stop = None
        fd = self._first_drive
        monitor_ = core.hooks.cusp_monitor() if hasattr(core.hooks, "cusp_monitor") else None
        if (st is not None or getattr(monitor_, "stop", None) is not None or core.mission_kind != "B" or core.ms.phase != "approach" or self.frozen is None
                or self.frozen.kind != "B" or tracker is None or not core.b_replan_open()
                or (fd is not None and not fd["proven"] and fd["mission_id"] == core.commands.mission_id)
                or not core.stop_replans_left("approach", core.hooks.rear()) or not self._b_off_path(rear)):
            return
        ct, hd = self._b_deviation(rear)
        self._b_off_stop = {"phase": "approach", "leg": int(tracker.leg_index), "t": float(t), "reason": "b_off_path",
                            "failure": None, "remaining_m": float(tracker.remaining_to_goal_m()),
                            "position_error_m": float(ct), "yaw_error_rad": float(hd),
                            "gen": core.commands.mission_gen, "tracker": id(tracker)}

    def _b_deviation(self, rear) -> tuple[float, float]:
        """``path_deviation`` of ``rear`` on the leg B drives now: a way that backs up and comes on passes the same ground
        again turned otherwise, and the nearest segment of the whole path may be that later leg's."""
        from forklift_core.planning import b_approach as ba

        poses = np.asarray(self.core.paths["approach"].poses, float)
        tracker = self.core.trackers.get("approach")
        if tracker is not None:
            poses = poses[int(tracker.leg_start_index):int(tracker.leg_end_index) + 1]
        return ba.path_deviation(poses, tuple(float(v) for v in rear))

    def _b_off_path(self, rear) -> bool:
        bounds = (self.frozen.b or {}).get("bounds") or {}
        path = self.core.paths.get("approach")
        if path is None or rear is None or not bounds:
            return True
        ct, hd = self._b_deviation(rear)
        return ct > float(bounds["cross_track_max_m"]) or hd > math.radians(float(bounds["heading_max_deg"]))

    def _mission_start_unknown(self, rear) -> bool:
        """B / C: the mission's own start reference or the pose missing -- the one start refusal left to them (hardware
        day review 18, lead 2026-12-08: a residual past the tolerance is warned, ``_mission_start_figs``). A ("A" /
        "stale") is never unknown here: its tape start is warned and a stale one ends at the preparation."""
        kind, ref = self._mission_start()
        return kind not in ("A", "stale") and (ref is None or rear is None)

    def _mission_start_figs(self, rear, where: str) -> dict | None:
        """B / C: the residual from the mission's own start reference past its tolerance -- B's b_observe_rear within
        START_TOL whatever the start_pose bypass, C's handoff (or retry) stand within D5_STILL (10b-3b) -- as the
        ``start_off_mission`` warning's values (review 18: warned, recorded, the mission goes on); None within the
        tolerance, for A, or without a reference or pose (``_mission_start_unknown`` refuses those)."""
        kind, ref = self._mission_start()
        if kind in ("A", "stale") or ref is None or rear is None:
            return None
        d = math.hypot(float(rear[0]) - ref[0], float(rear[1]) - ref[1])
        yaw = abs(math.atan2(math.sin(float(rear[2]) - ref[2]), math.cos(float(rear[2]) - ref[2])))
        tol_m, tol_rad = (D5_STILL_M, D5_STILL_RAD) if kind == "C" else (START_TOL_M, START_TOL_RAD)
        if d <= tol_m and yaw <= tol_rad:
            return None
        return {"case": str(kind), "start_m": float(d), "start_deg": float(math.degrees(yaw)), "tol_m": float(tol_m),
                "tol_deg": float(math.degrees(tol_rad)), "where": where}

    def _off_start(self, rear) -> bool:
        # the operating run checks the start whatever the start_pose bypass says (plan 2.4, U3b-1)
        if self.start_rear is None or (self._bypassed("start_pose") and not self.operating) or rear is None:
            return False
        d, yaw = self._start_gap(rear)
        return d > START_TOL_M or yaw > START_TOL_RAD

    def _attempt_judge(self, now_ns: int, t: float) -> None:
        """Design 6, 5: an attempt's verdict after this tick's replies and installs."""
        a = self.attempt
        if a is None:
            return
        why = self._attempt_void(now_ns, t)
        if why is not None:
            self._attempt_end(t, "refused", why)
            return
        if self.core.relocalize_generation() != a["generation"]:
            self._attempt_end(t, "refused", "relocalize_superseded")
            return
        failed = None
        prov = self.provenance
        if a["kind"] == "confirm":
            if not a["reference"]:
                failed = "relocalize_no_reply"
            elif prov is None or prov[0] != self.epoch or (
                    not self._bypassed("slam") and t - prov[3] > ra.SLAM_MAX_AGE_S):
                failed = "relocalize_stale"
        elif prov is None or prov[0] != self.epoch:
            failed = "relocalize_no_reply"
        elif a.get("seed_states") and a["seed_epoch"] is None:
            failed = "relocalize_seeding"  # not issued yet (a STOP/DISARM waiting): nothing to ask (round 1 P2-2)
        elif a.get("seed_states"):
            # 6.1, 2: the seed's end state (ready / not_localized) completes it; void refuses it at once
            end = self.slam_source.seed_state(a["seed_epoch"])
            # the instant it was seen, on the clock now -- not the tick's start (Codex 7c-1b-1 round 2 P2): the 0.5 s
            # to the commit and the void's limit judged from it
            seen = self._t(int(self.clock()))
            kind, reason = (None, None) if end is None else end
            if kind == "void":
                # the limit first (impl round 1 P2-1): a void seen past it is the declaration's timeout
                self._attempt_end(t, "refused", "relocalize_timeout" if seen > self._attempt_deadline(a)
                                  else f"relocalize_voided:seed:{reason}")
                return
            if kind in ("ready", "not_localized"):
                if a["seed_end"] is None:
                    a["seed_end"] = (kind, reason, float(seen))
                    self.reloc_events.append({"t": float(t), "event": "seed_end", "kind": kind, "reason": reason,
                                              "attempt": a["attempt"], "epoch": a["seed_epoch"],
                                              "seed_id": a.get("seed_id")})
            else:
                failed = "relocalize_seeding"
        tr = self._tracker()
        rear = None
        if failed is None:
            if tr is None or tr.applied is None:
                failed = "not_at_start"
            else:
                odom = tuple(float(v) for v in self.core.hooks.slam_odom_base())
                rear = rear_from_base(compose(tuple(tr.applied[0]), odom), self.rear_offset_m)
                d, yaw = self._start_gap(rear)
                self.relocalize_status.update(start_pose_m=float(d), start_pose_deg=float(math.degrees(yaw)))
                # refusal bundle 2 (plan 1.1 #1): a residual no longer refuses the attempt -- the latest judgement's
                # figures are kept (none when back within tolerance) and warned once the generation closed, outside
                # the lock
                a["start_off"] = (rear, (d, yaw)) if self._off_start(rear) and not (
                    a["kind"] == "confirm" and self._c_retry_in_place(a["generation"])) else None
        if failed is None:
            lay = self.real_layer  # no layer: no generation closes (impl round 1 P2-3)
            newest = None if lay is None else lay.installed_newest_s()
            if lay is None or not lay.ok(t) or lay.installing(ignore_correction=False) or newest is None \
                    or newest < a["t"]:
                failed = "relocalize_layer"
        if t > self._attempt_deadline(a):
            # the limit first (impl round 1 P2-1); a seed still running is the declaration's own timeout
            self._attempt_end(t, "refused", "relocalize_timeout" if failed in (None, "relocalize_seeding") else failed)
            return
        if failed is None:
            with self.channels.lock:
                why = self._commit_void(t)
                if why == "wait":
                    return  # judged again next tick
                if why is not None:
                    self._attempt_end(t, "refused", why)
                    return
                self._close_generation(t, a)
            if a.get("start_off") is not None:
                self._warn_start(t, a["start_off"][0], "reloc", key=("reloc", a["generation"], a["attempt"]),
                                 gap=a["start_off"][1], generation=a["generation"], attempt=a["attempt"])
            return

    def _close_generation(self, t: float, a: dict) -> None:
        tr = self._tracker()
        self.core.relocalized(t, a["generation"])
        self._f1_judge(t, a)  # at the close, before the next batch's link.begin() and Context (6.1, 7)
        if tr is not None and getattr(tr, "_relocalizing", False):
            tr.relocalization_done()
        if self.operator_start is not None:
            self.operator_start.void("relocalized")
        end = a.get("seed_end")
        if end is not None and end[0] == "not_localized" and self.manual_only is None:
            # 6.1, 2: the session is manual-only from here to its end (lifted for a start only by the slam bypass)
            self.manual_only = {"reason": "not_localized", "session_epoch": self.link.a.session_epoch,
                                "generation": a["generation"], "attempt": a["attempt"], "epoch": a["seed_epoch"],
                                "seed_id": a.get("seed_id"), "since": float(t)}
            self.reloc_events.append({"t": float(t), "event": "manual_only", **self.manual_only})
            # refusal bundle 1 (plan 2.2): kept for the session -- the line says to end it and start again
            self.warn(t, "slam_not_localized", {"seed_id": a.get("seed_id"), "attempt": a["attempt"]})
        # the bridge's own words with this seed's ready, or (a confirmation: no seed) with the session's start
        said = getattr(self.slam_source, "start_reason", None) if end is None else end[1] if end[0] == "ready" else None
        if said:
            self.warn(t, "slam_map_differs", {"detail": str(said), "attempt": a["attempt"]}, key=a["attempt"])
        self._attempt_end(t, "confirmed" if a["kind"] == "confirm" else "declared", None)

    def _f1_judge(self, t: float, a: dict) -> None:
        """6.1, 7: once a generation closes. A declaration closing marks its own seed row (the whole key must match --
        a declaration without one is unsourced); then the session's last seed must be a completed declaration, else
        the F1 start block holds to the session's end. Never judged right after a seed (it would block a declaration
        still finishing)."""
        session = self.link.a.session_epoch
        if a["kind"] == "declare":
            key = (session, a["generation"], a["attempt"], a.get("seed_epoch"))
            rows = [r for r in self.seed_log
                    if (r["session_epoch"], r["generation"], r["attempt"], r["epoch"]) == key]
            if len(rows) == 1:
                rows[0]["declared"] = True
            elif self.f1_block is None:
                self._f1_set(t, "declare_unsourced", a, None)
                return
        seeds = [r for r in self.seed_log if r["session_epoch"] == session]
        if seeds and not seeds[-1]["declared"] and self.f1_block is None:
            self._f1_set(t, "seed_not_declared", a, seeds[-1])

    def _f1_set(self, t: float, source: str, a: dict, seed) -> None:
        self.f1_block = {"source_kind": source, "session_epoch": self.link.a.session_epoch,
                         "closed_generation": a["generation"], "closed_kind": a["kind"],
                         "seed": None if seed is None else {k: seed[k] for k in ("generation", "attempt", "epoch",
                                                                                 "seed_id")},
                         "since": float(t)}
        self.reloc_events.append({"t": float(t), "event": "f1_block", **self.f1_block})

    def _on_console_disarm(self, now_mono: float) -> None:
        self._disarms_taken += 1  # 5c-2: a waiting relocalization attempt is void after any DISARM taken
        self._console_disarm = True  # taken inside the console cycle; the emergency branch runs right after it
        rl_ = self._relook
        if rl_ is not None and rl_.get("auth") is not None:
            # c-relook 2.4 (Codex design round 3 P1-1): a DISARM taken -- on a latch too, where no STOP is counted --
            # takes the relook's authority and any move waiting with it
            rl_["auth"] = None
            if rl_.get("state") in ("waiting", "submitted"):
                self._relook_person(rl_, "disarm")

    # --- the head -------------------------------------------------------------------------------------------------
    def set_handover(self, gate) -> None:
        """A hub-started run (plan 2026-12-10-console-hub 3): ``gate`` (``handover_gate.HandoverGate``) takes every
        STATE; the permit holds its session DISARM, and the ARM waits in the clock-rate hold, until it opens."""
        self.handover = gate
        self.permit.handover = gate

    @property
    def gap_standing(self) -> bool:
        """The gap the board reports now is one the wheels stood over."""
        return self._gap_from is not None

    def _both_wheels_stand(self, state, rx_ns: int) -> bool:
        """Something is asked of the wheels and neither has turned over the board's own time for a stuck one: one wheel that
        does not turn beside one that does is a broken part, two that stand are held up."""
        wheels = self._confirmed_wheels() if self.permit.armed else None
        if wheels is None or not all(wheels):
            return False
        now = (int(state.wheel_count_left), int(state.wheel_count_right))
        for s in reversed(self.samples):
            if s.state.boot_id != state.boot_id:
                return False
            then = (int(s.state.wheel_count_left), int(s.state.wheel_count_right))
            if any(abs(wheel_count_delta(n, w)) * 2.0 * math.pi * r / c >= self.WHEEL_STANDS_M for n, w, r, c in
                   zip(now, then, self.params.radius_m, self.params.counts_per_rev, strict=True)):
                return False
            if int(state.mcu_time_us) - int(s.state.mcu_time_us) >= self.WHEEL_STANDS_S * 1e6:
                return not self._motor_turns(state, int(s.state.mcu_time_us))
        return False

    def _motor_turns(self, state, since_us: int) -> bool:
        """Whether a wheel motor turns by its current though its count stands: its encoder stopped, not the wheel. One that
        draws nothing turns nothing; without a current to go by the counts alone say it."""
        states = [s.state for s in self.samples if s.state.boot_id == state.boot_id and int(s.state.mcu_time_us) >= since_us]
        if any(s.fault_flags & FaultFlag.CURRENT_SENSE_INVALID for s in (*states, state)):
            return False
        for i in (0, 1):
            duty = sum(abs(s.duty_e4[i]) for s in (*states, state)) / 1e4
            amps = sum(abs(s.current_ma[i]) for s in (*states, state)) / 1e3
            if self.MOTOR_IDLE_A_PER_DUTY * duty < amps < self.MOTOR_STOOD_A_PER_DUTY * duty:
                return True
        return False

    WHEEL_STANDS_S = 0.2  # board_config.c enc_stuck_ms
    # the truck's records of 2026-12-21/22: 5-20 A per duty turning, 22 at most with much friction, 35-36 stood
    MOTOR_IDLE_A_PER_DUTY, MOTOR_STOOD_A_PER_DUTY = 2.0, 28.0  # the latter ``AssistConfig.stood_a_per_duty``
    WHEEL_STANDS_M = 0.002  # wheel_start's own ``turned_m``: a stopped wheel rocks 0.4 mm

    def _stuck_while_standing(self, state, rx_ns: int):
        """The STATE without its ``ENCODER_STUCK`` bits where they began with both wheels standing: their counts went on
        and nothing turned, so no motion was lost. The board tells them for a second after it let go; until they are gone
        they are that stand's. A bit that comes with one wheel alone standing is left, a break as before."""
        stuck, flags = int(FaultFlag.ENCODER_STUCK_L | FaultFlag.ENCODER_STUCK_R), int(state.fault_flags)
        if not flags & stuck:
            self._stuck_told = False
            return state
        if not self._stuck_told and self._both_wheels_stand(state, rx_ns):
            self._stuck_told, self._watch_trip = True, self._watch_trip or WHEELS_STAND
        return dataclasses.replace(state, fault_flags=FaultFlag(flags & ~stuck)) if self._stuck_told else state

    def _gap_while_standing(self, state, rx_ns: int):
        """The STATE without its ``ENCODER_GAP`` where that report began with the wheels standing: the board's cycle came
        late once and dropped that cycle's step while nothing turned, so no motion was lost -- neither the position nor
        the stand ends on it (2026-12-24: a mission cancelled as moved with both wheels at 0). The board repeats one gap
        for ``GAP_REPORT_US``, over an ARM too: the counts of that second are good and followed as any. A report going on
        past it is another gap: judged by the wheels again, a break as before unless they stand (or have all but stopped:
        ``_gap_rolled_out``). In the operating run one with the wheels turning is no break either: that cycle's step is lost,
        its speed times the gap, so the truck stands until the LiDAR has placed it anew (``BOARD_LATE``). Where the correction
        is held, that little is not given back (``LOST_HELD_M``)."""
        flags = int(state.fault_flags)
        if not flags & int(FaultFlag.ENCODER_GAP):
            self._gap_from = None
            return state
        if flags & int(ENCODER_CUT) & ~int(FaultFlag.ENCODER_GAP):
            return state
        clean = dataclasses.replace(state, fault_flags=FaultFlag(flags & ~int(FaultFlag.ENCODER_GAP)))
        boot, us = int(state.boot_id), int(state.mcu_time_us)
        if self._gap_from is None or not self.samples or self._gap_from[0] != boot or us - self._gap_from[1] > GAP_REPORT_US:
            self._gap_from = None
            if not self._undriven_since_last(state) or not (
                    counts_still([*self.samples, Sample(int(rx_ns), clean)], self.params) or self._gap_rolled_out(clean)):
                if not (self.odometry.carry_gaps and self.samples and self.samples[-1].state.boot_id == boot
                        and self.permit.state in (ra.READY, ra.DRIVING, ra.REARMING)):
                    return state
                late_s = (us - int(self.samples[-1].state.mcu_time_us)) / 1e6
                if getattr(self._tracker(), "mode", None) == "holding" \
                        and max(abs(self.speed.signed_mps), self.speed.bound_mps) * late_s > LOST_HELD_M:
                    return state
                self._board_late = late_s  # told and stood for
                self._gap_from = (boot, us)
                return clean
            self._gap_from = (boot, us)
            self.warn(self._t(int(rx_ns)), "gap_standing", {"phase": self.core.ms.phase}, key=us)
        return clean

    def _undriven_since_last(self, state) -> bool:
        """No wheel command acted from the STATE before this one on, or the step dropped may be its start (Codex): the last one had
        run out by then, or the board had been let go by then and was not armed since (what it was sent before that cannot act)."""
        until, last = self._wheel_mcu_until, self.samples[-1].state if self.samples else None
        return until is None or last is not None and last.boot_id == state.boot_id and (
            int(last.mcu_time_us) > until or last.mode == state.mode == Mode.DISARMED and last.arm_gen == state.arm_gen)

    def _gap_rolled_out(self, state) -> bool:
        """Nothing drives the wheels and they have all but stopped: over the gap, and over as long just before it, each rolled
        no more than a standing truck's counts wander (``COUNTS_STILL_M``). The step dropped was no longer than those
        (UBAI, 2026-12-27: the board 32 ms late 0.2 s after the stop, the wheels 6 um on; the truck then stood for 19 min)."""
        last = self.samples[-1].state if self.samples else None
        if last is None or last.boot_id != state.boot_id or (int(last.fault_flags) | int(state.fault_flags)) & int(ENCODER_CUT):
            return False
        gap = int(state.mcu_time_us) - int(last.mcu_time_us)
        first = next((s.state for s in reversed(self.samples) if s.state.boot_id != last.boot_id
                      or int(s.state.fault_flags) & int(ENCODER_CUT) or int(last.mcu_time_us) - int(s.state.mcu_time_us) >= gap), None)
        if first is None or first.boot_id != last.boot_id or int(first.fault_flags) & int(ENCODER_CUT):
            return False
        return all(abs(wheel_count_delta(getattr(b, n), getattr(a, n))) * 2 * math.pi * r / c <= COUNTS_STILL_M
                   for a, b in ((first, last), (last, state))
                   for n, r, c in zip(("wheel_count_left", "wheel_count_right"), self.params.radius_m, self.params.counts_per_rev))

    def _on_state(self, state, rx_ns: int) -> None:
        last = self._last_seen  # (boot, MCU time) of the newest STATE taken -- kept across sample clears
        if last is not None and state.boot_id == last[0] and state.mcu_time_us <= last[1]:
            return  # a duplicate (or older) sample of this boot: no second count
        if self.handover is not None and not self.handover.opened:
            self.handover.on_state(int(rx_ns), state)
            if self.handover.opened:  # the record's evidence of the hand-over stand, before any ARM it allowed
                self._emit({"t": "handover_open", "ns": int(rx_ns), **(self.handover.evidence or {})})
        if last is not None and state.boot_id != last[0]:
            # a new boot (also after a device loss and empty ticks, round 3 P1-3): the old boot's samples are no
            # evidence of anything now
            self.samples.clear()
            self._rebooted = True
            if self.rate is not None:
                self.rate.reset()  # the old boot's rate and narrowed allowance go now (Codex plan r1); the guard
                # would reset at the first new anchor, but the bound must not keep the narrowed allowance till then
            self.odom_gen += 1
            self._motion_mcu_until = None  # another clock; a rebooted MCU acts on no earlier frame
            self._wheel_mcu_until = None
            self._raise_reset = True
        self._last_seen = (state.boot_id, state.mcu_time_us)
        if self._stops_board(state) and self.permit.state not in (ra.OFF, ra.LATCHED):
            self._stop_fault_for = self.core.commands.mission_id  # a CLEAR in the same read does not hide it
        raw_faults, state = int(state.fault_flags), self._gap_while_standing(self._stuck_while_standing(state, rx_ns), rx_ns)
        sample_ = Sample(int(rx_ns), state)
        self.samples.append(sample_)
        self.from_stand.observe(state)
        if self.timed_lift is not None:
            self._timed_lift_on_state(state)
        if self.delay_bound is not None:
            # every STATE's delay bound, kept by (boot, MCU time) -- a read's STATEs share one receipt time (6a design 2)
            self.delay_bound.add(sample_)
            if self.rate is not None:
                if self.rate.on_sample():
                    self._rate_out_edge = True  # plan D3: the permit is latched after this receive, before its tick
                if self.rate.guard.verdict != self._rate_seen:
                    self._rate_seen = self.rate.guard.verdict
                    self._emit({"t": "rate", "ns": int(rx_ns), "boot": int(state.boot_id), **self.rate.view()})
            self._sample_delay[(int(state.boot_id), int(state.mcu_time_us))] = (int(rx_ns),
                                                                                self.delay_bound.delay_s(sample_))
            if self.on_first_bounded_state is not None and self.anchor_rx_ns is None:
                d_ = self._sample_delay[(int(state.boot_id), int(state.mcu_time_us))][1]
                if d_ is not None and math.isfinite(d_):
                    self.anchor_rx_ns = int(rx_ns)
                    try:
                        self.on_first_bounded_state(int(rx_ns))
                    except Exception as exc:  # noqa: BLE001 -- the run ends on it
                        self.mark_fatal(f"anchor:{type(exc).__name__}:{exc}", exc)
            if len(self._sample_delay) > 4 * SAMPLES_KEPT:
                for key in list(self._sample_delay)[: len(self._sample_delay) - 2 * SAMPLES_KEPT]:
                    self._sample_delay.pop(key, None)
        if self.inside_free is not None:
            self._inside_free_sample(state, int(rx_ns))
        if self.events is not None:
            stood = raw_faults & ~int(state.fault_flags)
            if self._board_late is not None and self._gap_from == (int(state.boot_id), int(state.mcu_time_us)):
                stood &= ~int(FaultFlag.ENCODER_GAP)  # this one lost a step: a break for the replays
            # 6a-2b (design 10.3): what the gate judged this STATE by -- its receipt, its delay bound and the rule
            sd_ = self._sample_delay.get((int(state.boot_id), int(state.mcu_time_us)))
            self._emit({"t": "state", "boot": int(state.boot_id), "mcu_us": int(state.mcu_time_us), "rx_ns": int(rx_ns),
                        "last_rx_seq": int(state.last_rx_seq), "mode": int(state.mode),
                        "faults": raw_faults, "reject": int(state.reject_reason),
                        # ... of them those told over a stand, taken as no loss of motion
                        **({"stood": stood} if stood else {}),
                        "delay_bound_s": None if sd_ is None else sd_[1], "rule": self.host.health(int(rx_ns)).gap_rule,
                        "max_age_s": float(self.host.cfg.state_max_age_s),
                        # whether the wheels turned across a gap of these rows (lead 2026-12-17)
                        "wheel_l": int(state.wheel_count_left), "wheel_r": int(state.wheel_count_right),
                        # battery plan 3: the board's averaged PC5 counts (None: a 109-byte STATE), raw -- volts come
                        # from config/real/battery.yaml, so a corrected scale leaves no wrong numbers behind
                        "battery_adc": state.battery_adc,
                        # what each motor drew and was given (mA, duty x 1e4): a push against something, a heavy start
                        "ma": [int(x) for x in state.current_ma], "duty": [int(x) for x in state.duty_e4]})
        held = self.held_heading
        step = odometry_step(self.odometry, state, getattr(self.kin, "play", None),  # play: the wheel side (PR-1b)
                             **({} if held is None else self._held_before(held, state, int(rx_ns))))
        if held is not None:
            step = self._held_step(held, step, int(rx_ns))
        if self._board_late is not None and self._gap_from == (int(state.boot_id), int(state.mcu_time_us)) \
                and not step.continuity_broken and step.reason != "carried":
            # the counts went on but for the late cycle's step: as after a silence, nobody watched over it
            self.odometry.carried = (self._board_late, math.dist(self.odom_pose[:2], step.pose[:2]))  # what was counted of it
            step = dataclasses.replace(step, reason="carried")
            if (play := getattr(self.kin, "play", None)) is not None:
                play.lost()
        before = self.odom_pose
        self.odom_pose = tuple(float(v) for v in step.pose)
        for listener in self.state_listeners:
            listener(state)
        lost = bool(step.continuity_broken) or step.reason == "carried"  # nobody watched: no evidence goes over it
        # U3b-2 (Codex round 3 P2): every STATE is judged against the eyes' baseline, latched until the first ARM --
        # a later sample of the same read never hides an earlier one past the tolerance (a broken odometry too)
        self._span_note(float(lift_of(self, state)), lost)
        self._d5_watch(float(lift_of(self, state)), lost)
        # 10b-2: the first DRIVE's watch reads every STATE before its proof, after its odometry step (round 2 P1-2)
        self._fd_on_state(state, rx_ns, lost)
        if step.integrated:
            self.odom_travel += math.hypot(self.odom_pose[0] - before[0], self.odom_pose[1] - before[1])
        if step.continuity_broken:
            self._odom_broken = True  # sticky for the tick: a later good sample does not mend this tick's break
            self._wheel_stuck |= int(state.fault_flags) & int(FaultFlag.ENCODER_STUCK_L | FaultFlag.ENCODER_STUCK_R)
            self.odom_gen += 1
            self._odom_good = False
            self._end_still()
            self.stand_since_ns = None
        else:
            self._odom_good = True
        if step.reason == "carried":
            self._carry(sample_)
        self._axis_judge(state)  # 6a: the displacement first, on every STATE, before the book takes it
        self._table_stand_seen(float(state.steering_rad))
        if self.closing and self.closing_confirmed_ns is None:
            # 6a-2b (design 10.5): judged on each STATE -- a later one of the same read must not hide it
            fresh = int(self.clock()) - int(rx_ns) <= int(self.host.cfg.state_max_age_s * 1e9)
            seq_ = int(state.last_rx_seq) & 0xFFFF
            if fresh and state.mode == Mode.DISARMED and any(
                    b == state.boot_id and q == seq_ and int(rx_ns) > int(w) for b, q, w in self.closing_disarms):
                self.closing_confirmed_ns = int(self.clock())
        self.book.on_state(state, int(rx_ns))
        self._axis_end(state, int(rx_ns))
        self.permit.on_state(state, int(rx_ns))
        if self.real_layer is not None:
            self._odom_entry(state, int(rx_ns), step)
        dead_ = self._wheel_start_state(state, int(rx_ns))
        watched = self._watch_state(state) if self.watch is not None and self._watch_trip in (None, WHEELS_STAND) else None
        if "watch_wheel" in (watched, dead_) and watched in (None, "watch_wheel") and self._both_wheels_stand(state, rx_ns):
            watched, dead_ = WHEELS_STAND, None
        if watched not in (None, WHEELS_STAND):  # an overcurrent too: that one first
            self._watch_trip = watched
        self._watch_trip = self._watch_trip or watched or dead_

    def _wheel_start_state(self, state, rx_ns: int) -> str | None:
        """The wheels' start on one STATE, against the confirmed DRIVE; ``watch_wheel`` for a wheel that never turned
        (dead, or its encoder), unless the operator bypassed that watch."""
        ws = self.wheel_start
        if ws is None:
            return None
        if not self.permit.armed:
            ws.reset()
            return None
        c = self.book.confirmed
        found = ws.step(state, 0.0 if c is None else float(c.speed_mps), self._confirmed_wheels())
        for row in ws.take_done():
            self._emit({"t": "wheel_start", "ns": int(rx_ns), **row})
        if found is None:
            return None
        bypassed = "watch_wheel" in self._tick_bypass
        self._emit({"t": "wheel_dead", "ns": int(rx_ns), "bypassed": bypassed, **found})
        return None if bypassed else "watch_wheel"

    def _odom_entry(self, state, rx_ns: int, step) -> None:
        """5a (design 1.1): this STATE's history entry (``odom_history.odom_entry``, the observe run's too -- PR 7
        design 6.1, 8): its measurement interval with the delay bound the head recorded for it, its raw odometry pose,
        ``included`` and the motion bounds against ``v_scan``."""
        b = None
        if self.delay_bound is not None:
            b = (self._sample_delay.get((int(state.boot_id), int(state.mcu_time_us))) or (None, None))[1]  # _on_state
        play = getattr(self.kin, "play", None)
        entry, self._odom_prev = odom_entry(
            state, step, hi_s=self._t(rx_ns), delay_b=b, state_delay_s=self.state_delay_s,
            prev=getattr(self, "_odom_prev", None), has_history=bool(self.odom_history), params=self.params,
            v_scan_mps=self.v_scan_mps, kappa_max=self.kappa_max,
            # the play compensation: the bound widened around the wheel estimate, not the motor q past it (PR-1b r2)
            steering_rad=None if play is None else play.odometry_angle(float(state.steering_rad)))
        c = self.book.confirmed
        if c is not None and entry[7] is not None:  # the command of now: ended, it is gone when the scan is placed
            v = abs(float(c.speed_mps))
            entry = (*entry[:7], max(entry[7], v), max(entry[8], v * abs(float(c.curvature_inv_m))))
        self.odom_history.append(entry)
        for listener in self.odom_listeners:
            listener(entry)
        if self.insert_depth is not None:
            self._insert_depth_state(entry, state, int(rx_ns))

    def loaded(self) -> bool:
        """Transport plan PR-a 4: the one loaded state -- the cargo's permit outline (the load's while it is carried,
        acquired or released) -- that the permission, its watch, the paused tick, the live leg, the stall step, the SLAM
        replies, the layer key and the core's ``hooks.loaded`` all read. On the normal path it is the core's own phase
        list (lift, extract, transport, lower: ``_refresh_for_new_leg``)."""
        return bool(self.core.cargo.loaded_outline())

    def _layer_context(self):
        core = self.core
        tracker = core.trackers.get(core.ms.phase) if getattr(core, "trackers", None) else None
        leg = getattr(tracker, "leg_index", 0) if tracker is not None else 0
        leg = leg() if callable(leg) else leg
        path_id = (core.ms.phase,) if tracker is None else (
            core.ms.phase, (getattr(tracker, "_book", None) or {}).get("serial", id(tracker)), int(leg or 0))
        return core.commands.mission_gen, path_id, self.loaded()

    def _layer_tick(self, t: float, rear) -> None:
        """5a (design 1.2 (c)): the key's parts this tick; when they changed, a refresh with the current path; the
        frozen pallet the planning grid suppresses."""
        core, lay = self.core, self.real_layer
        mission_gen, path_id, loaded = self._layer_context()
        lay.context = (mission_gen, path_id)
        self._layer_rear = tuple(float(v) for v in rear)
        self._layer_pallet(lay)  # 10b-3b (Codex 3b-1 impl P3-2): before any request of this context
        lay.note_way(rear, core.obstacle["applied"], loaded)
        lay.backs_out, lay.open_ahead_m = core.ms.phase in core.WAY_OUT_PHASES, core.way_out_open_m()
        tracker = core.trackers.get(core.ms.phase) if getattr(core, "trackers", None) else None
        path, direction = None, 0
        if tracker is not None and hasattr(tracker, "leg_ahead"):
            poses, direction = tracker.leg_ahead()  # the gear leg's direction too (Codex 5a impl round 2 P2-5)
            path, direction = np.asarray(poses, dtype=float), int(direction)
        if (mission_gen, path_id, loaded) != self._layer_asked:
            self._layer_asked = (mission_gen, path_id, loaded)
            lay.refresh(t, core.obstacle["applied"], int(core.obstacle["version"]),
                        current_pose=tuple(float(v) for v in rear), path_ahead=path, loaded=loaded,
                        direction=direction)
        else:
            # the next scan's check from here, along what is left
            lay.track(tuple(float(v) for v in rear), path, direction)

    def _layer_pallet(self, lay) -> None:
        """The frozen pallet's planning rectangle, a C mission's raw-snapshot request and the loaded outline of the
        mission's geometry (C's deck for C: Codex 3b-1 impl P2-2) -- set before the layer is asked."""
        lay.loaded = self.core.geometry.loaded_footprint
        if self.frozen is not None:
            depth, width = self.pallet_size
            x, y, yaw = self.frozen.pose
            # the registered pallet's half sizes: the worker grows them by the range bound of each stored scan's
            # own sensor position (Codex 5a impl round 6 P2-1)
            rect = (x, y, yaw, depth / 2, width / 2)
            if self.frozen.kind == "C" and self.frozen.c is not None:
                # 10b-3b: C's lifted target is its outline under the pose error (pose_rect), not the nominal size
                cx, cy, ln_, wd_, cyaw = (float(v) for v in self.frozen.c["pose_rect"])
                rect = (cx, cy, cyaw, ln_ / 2, wd_ / 2)
            lay.planning_pallet = (rect, self._planning_key())
        else:
            lay.planning_pallet = None
        # 10b-3b: a C mission's jobs return the raw snapshot and its placed scans (one result for every C grid)
        lay.c_raw = self.frozen is not None and self.frozen.kind == "C"

    def planning_occupancy(self):
        """The assembly's planning-grid hook (design 1.2): the installed planning grid of the frozen pallet and the
        applied correction generation, or ``planning_grid_not_ready`` (no grid-less plan)."""
        from forklift_core.live.real_assembly import RealRequireFailed

        grid = None if self.real_layer is None else self.real_layer.planning_grid(self._planning_key())
        if grid is None:
            raise RealRequireFailed("planning_grid_not_ready")
        return grid

    OTHER_PALLET_M = 0.21  # a map pallet whose record names no error: the range registration's own (plan 2026-12-17)
    OTHER_PALLET_MIN_M, OTHER_PALLET_DEG = 0.12, 15.0  # and never less than an observation's: the map's pose moves too

    _same_pallet = (None, frozenset())  # (mission, the book's other names of its target)

    def others_on_route(self):
        """The pallets that are not this mission's target, for its plans (docs/plans/2026-12-17-other-pallets-as-
        obstacles.md): every other one in the book that has a pose, and what B saw beside the target, under the
        correction applied now. None: none known, or no mission to plan. One in the book on the target's own place
        is the target (two pallets cannot), and is left out of the whole mission."""
        from forklift_core.live.real_recognition import truck_parts
        from forklift_core.planning.other_pallets import OtherPallet, OthersOnRoute

        core, rec = self.core, self.recognition
        mission = core.commands.mission
        if mission is None:
            return None
        pid, book, g = mission.pallet_id, core.targets.pallets, core.geometry
        if self.frozen is not None and self.frozen.kind == "C" and self.frozen.c is not None:
            g = core.c_geometry(self.frozen.c)  # its first plan is asked before the core takes it (round 3 P1-2)
        size = core._geometry_outside_c or core.geometry  # noqa: SLF001 -- a C mission's geometry is its target's alone
        out = [OtherPallet(p.pallet_id, float(p.pose.x_m), float(p.pose.y_m), float(p.pose.yaw_rad),
                           float(p.depth_m or size.pallet_depth_m),
                           float(p.width_m or size.pallet_width_m),
                           max(self.OTHER_PALLET_MIN_M, float(self.OTHER_PALLET_M if p.uncertainty_m is None
                                                              else p.uncertainty_m)), self.OTHER_PALLET_DEG)
               for p in book.values() if p.pallet_id != pid and p.pose is not None]
        # judged once, at the mission's first plan: both stand in the map then (Codex PR B round 2 P2-3)
        own, mine = book.get(pid), core.commands.mission_id
        if self._same_pallet[0] != mine and own is not None and own.pose is not None:
            self._same_pallet = (mine, frozenset(
                o.name for o in out if math.hypot(o.x_m - own.pose.x_m, o.y_m - own.pose.y_m)
                <= min(o.depth_m, o.width_m, g.pallet_depth_m, g.pallet_width_m) / 2))
        if self._same_pallet[0] == mine:
            out = [o for o in out if o.name not in self._same_pallet[1]]
        if rec is not None:
            applied = tuple(core._applied_now() or (0.0, 0.0, 0.0))  # noqa: SLF001
            kind = core.mission_kind if self.frozen is None else self.frozen.kind  # (the core takes it with its plan)
            if rec.others is not None and kind == "B" and core.late_approach_hold("B"):
                applied = rec.others["correction"]  # beside B's target, which is a place in the map
            out += rec.others_for(pid, applied, g)
        supports = None if self.placement is None else self.placement.route_supports(self)
        if not out and supports is None:
            return None
        blades = None if rec is None else rec.s.fork_blades
        load = ((core.state.get("c_mission") or {}).get("insert_end_fit") or {}).get("load_rel")
        return OthersOnRoute(tuple(out), tuple(tuple(q) for q in truck_parts(g, blades)), supports=supports,
                             load=None if load is None else tuple(float(v) for v in load))

    def planning_ready(self, newer_than_s=None) -> bool:
        """The planning grid of the frozen pallet and the applied correction generation is installed, and the layer is
        not installing a newer result (transport plan PR-b 3, Codex PR-b round 1 P2-4): the core asks its plans on it.
        The layer's last job can still carry the previous phase's path on a transition tick (Codex PR-b round 2): the
        planning occupancy does not read the path or the exemption (``real_layer._compute``: the raw snapshot at the
        job's correction generation with the frozen pallet suppressed), so it is the one this key names."""
        if not (self._planning_ready() and (self.real_layer is None or not self.real_layer.installing())):
            return False
        if newer_than_s is None or self.real_layer is None:
            return True
        newest = self.real_layer.installed_newest_s()  # PR-b 1: a scan taken after it is in the installed grid
        return newest is not None and float(newest) > float(newer_than_s)

    def grid_newest_s(self):
        """Transport plan PR-b 1: the installed layer result's newest scan's first beam (None: no layer or none)."""
        return None if self.real_layer is None else self.real_layer.installed_newest_s()

    def _planning_map(self):
        """The obstacle layer's planning grid of now, None: there is none."""
        return None if self.real_layer is None else self.real_layer.planning_grid(self._planning_key())

    def _planning_ready(self) -> bool:
        if self.real_layer is None:
            return True
        if self._awaits_scans():
            return False
        if self.frozen is not None and self.frozen.kind == "C" and self.real_layer.installed_c_raw() is None:
            return False  # 10b-3b: C's grids all come from one result carrying the raw snapshot
        return self.real_layer.planning_grid(self._planning_key()) is not None

    def c_planning_grids(self, c) -> dict:
        """10b-3b (plan "Grids"): a C mission's ``plan_transport`` grids, all from the one installed layer result:
        the raw raster for the approach search and straight (nothing in it taken for the pallet's own; the pallet itself is
        ``approach_rect``),
        ``exempt_region(raw, c_region)`` for the insert, and the planning snapshot (the lifted target's returns
        suppressed by ``pose_rect``) for the extract and every later stage. ``c_grid_not_ready`` (no grid-less C plan)
        when that result is not installed."""
        from forklift_core.live.real_assembly import RealRequireFailed
        from forklift_core.live.real_layer import exempt_region
        from forklift_core.perception.obstacle_grid import snapshot_to_occupancy

        if self.real_layer is None:
            return {}
        got = self.real_layer.installed_c_raw()
        later = self.real_layer.planning_grid(self._planning_key())
        if got is None or later is None:
            raise RealRequireFailed("c_grid_not_ready")
        raw = got[2]  # with the marks of a truck in motion: this one may stand now
        raw_occ = snapshot_to_occupancy(raw)
        insert = snapshot_to_occupancy(exempt_region(raw, tuple(float(v) for v in c["region"])))
        return {"occupancy": raw_occ, "stage_occupancy": {"insert": insert, "extract": later, "later": later}}

    def _c_inputs_for(self, pallet_id, register_serial):
        """10b-3b: C's plan inputs from its registration (``Recognition.registration``, stage C, the submit's serial):
        the frozen region and outline, the spec's deck, C's straight and the approach gap -- max(physical: max(0.10,
        along pose error + nominal ``e_along`` + stop error), grid: the approach's outline (``c_region.approach_rect``) +
        the planner's clearance + the stop arc at B's cap) -- and the warnings (the region's, ``c_odom_terms_nominal``,
        ``evidence_pending``)."""
        rec_ = self.recognition
        reg = None if rec_ is None else rec_.registration
        if (reg is None or reg.stage != "C" or reg.pallet_id != pallet_id or "c_region" not in reg.extra
                or (register_serial is not None and int(reg.register_serial) != int(register_serial))):
            return "c_registration_missing"
        return self._c_inputs_of(reg)

    def _c_inputs_of(self, reg) -> dict:
        from forklift_core.live import c_region as cr

        rec_ = self.recognition
        fz = reg.extra["c_region"]
        stop_err = (rec_.s.b_bounds or {}).get("stop_error_m")
        stop_err = 0.0 if stop_err is None else float(stop_err)
        along = float(fz["pose_error"][1])
        physical = max(cr.APPROACH_GAP_M, along + cr.E_ALONG_NOMINAL_M + stop_err)
        measured = max(cr.APPROACH_GAP_M, along + stop_err)  # the same without the nominal odometry term
        model, v = self._b_stop_model(), self._b_speed_cap()
        arc = v * float(model["latency_s"]) + v * v / (2.0 * float(model["decel_mps2"])) + float(model["margin_m"])
        # the tips stand the planner's approach clearance and the stop arc in front of the outline the approach keeps off,
        # measured from the registered face along its axis. Not the region's: that holds the grid's spread of the pallet's
        # own returns too (0.59 m), which no stand C is read from is out of (plan 2026-12-23-c-start-from-stand)
        fzn = reg.result.frozen
        ahead = float(fzn.rear_offset_m) + float(rec_.s.camera_xy[0])
        lens = cr.lens_to_face_m(fzn.odom_rear, (ahead, float(rec_.s.camera_xy[1])), reg.candidate.face_odom)
        keep = cr.approach_rect(fz["pose_rect"], lens, fz["recognition"][1])
        nearer = self._c_nearer_m(reg)
        cx, cy, length, width, ryaw = keep
        keep = (cx - nearer / 2 * math.cos(ryaw), cy - nearer / 2 * math.sin(ryaw), length + nearer, width, ryaw)
        clearance = float(getattr(self.core.options.planner_config, "clearance_m", 0.0))
        front = cr.region_front_offset_m(keep, reg.pose, float(rec_.s.spec.deck_depth_m))
        grid = front + clearance + arc
        warnings = [w for w in fz.get("warnings", []) if w != "d7_budget"] + ["c_odom_terms_nominal"]
        if rec_.evidence_pending:
            warnings.append("evidence_pending")
        return {"region": [float(v_) for v_ in fz["rect"]], "pose_rect": [float(v_) for v_ in fz["pose_rect"]],
                "approach_rect": [float(v_) for v_ in keep], "lens_to_face_m": lens, "face_nearer_m": nearer,
                "deck_depth_m": float(rec_.s.spec.deck_depth_m), "deck_width_m": float(rec_.s.spec.deck_width_m),
                "approach_gap_m": max(physical, grid), "approach_gap_measured_m": max(measured, grid),
                "alignment_straight_m": self.core.C_ALIGNMENT_STRAIGHT_M,
                "stop_error_m": stop_err, "register_serial": int(reg.register_serial),
                "hold_limit_m": float(self.hold_limit_now()),
                "gap": {"physical_m": physical, "measured_m": measured, "grid_m": grid, "front_m": front,
                        "clearance_m": clearance, "stop_arc_m": arc},
                "judge": self._c_judge(fz, stop_err), "warnings": warnings,
                **({"line_up": self._c_line_up(reg)} if self._relook_open() else {})}

    # the blades' room on the narrow side at the insert's end. 0.020 (2026-12-23) sent the truck back five times of eight for
    # 0-4 mm of it (2026-12-28), which had 16-31 mm in truth. 12: the camera has an insert move 1-8 mm sideways on the
    # truck (lead). Under 25 it is warned (``insert_gap_narrow``)
    LINED_UP_GAP_M = 0.012

    def _c_line_up(self, reg):
        """docs/plans/2026-12-23-c-near-read.md 5: is the truck, going straight ahead from ``rear``, in line with the pallet
        as registered? By the room beside the blades on the narrow side, and by the checks the insert is asked before and
        at every DRIVE (``c_transition_check``, ``_c_insert_write_refusal``: the fit, the reach), at both ends of the
        way in and over the stop the insert goes on with (``_c_straight_envelope``), the wheels straight. {"why": None | "gap" | the check's,
        "tips_to_face_m" along the truck's axis, the offset, the angle and the room}."""
        from forklift_core.live import c_region as cr
        from forklift_core.perception.pallet_geometry import target_insertion_depth_m

        rec_, region = self.recognition, reg.extra["c_region"]

        def line_up(rear, gap_m):
            out, face = self._in_line(rear, reg.candidate.face_odom)
            if out["why"] is not None:
                return out
            g = self.core.geometry_for_c()
            x, y, yaw = (float(v) for v in rear)
            env = self._c_straight_envelope()
            deep = target_insertion_depth_m(float(rec_.s.spec.deck_depth_m), g.carriage_limit_m, g.insertion_reserve_m, g.kind_insert_m)
            for tips in (-float(gap_m), deep):  # where the insert begins, and its end
                go = out["tips_to_face_m"] + tips
                at = (x + go * math.cos(yaw), y + go * math.sin(yaw), yaw)
                fit_ = self._c_fits(self._c_fit(env["stop_m"], at, face), rear=at, face=face, recog=region["recognition"],
                                    envelope=(env["lateral_m"], env["yaw_rad"]))
                if fit_["why"] is not None:
                    return {**out, "why": fit_["why"]}
                reach = self._c_reach(fit_, region, stop_m=env["stop_m"], yaw_rad=env["yaw_rad"])
                if reach is not None and reach > float(rec_.s.fork_fit.usable_depth_m) + 1e-12:
                    return {**out, "why": "reach"}
            return out

        return line_up

    def _in_line(self, rear, face_odom) -> tuple:
        """({"why": None | "gap", the offset, the angle and the room beside the blades, ...}, the face in the map) of the truck
        going straight ahead from ``rear`` to the face."""
        from forklift_core.live import c_region as cr, fork_trial as ft
        from forklift_core.perception.bundled_decision import pallet_centre

        # the pallet where it was read, under the correction the truck itself is put there by (as the transition's)
        applied = tuple(float(v) for v in self.core._applied_now())  # noqa: SLF001
        face = tuple(float(v) for v in compose(applied, face_odom))
        along, side, turn = cr.relative_pose(rear, face)
        out = {"why": None, "side_m": side, "yaw_deg": math.degrees(turn), "gap_m": None, "applied": list(applied),
               "pallet": list(pallet_centre(face, self.recognition.s.spec.deck_depth_m))}
        fit = self._c_fit(self._c_stop_error_m())
        if fit is None or not abs(math.degrees(turn)) < ft.YAW_MAX_DEG:
            return {**out, "why": "gap"}, face
        ahead = -along / math.cos(turn)  # the axle to the face plane on the truck's axis
        out["tips_to_face_m"] = ahead - float(self.core.geometry_for_c().axle_to_fork_tip_m)
        out["gap_m"] = ft.insert_gap_m(fit, offset_m=ft.offset_at_face_m(side, yaw_deg=math.degrees(turn),
                                                                       reference_to_face_m=-along), yaw_rad=turn)
        if out["gap_m"] is None or out["gap_m"] < self.LINED_UP_GAP_M:
            out["why"] = "gap"
        return out, face

    # what the encoders may read over the insert's own speed, as the send check takes their upper bound: 0.028 m/s at most
    # in the HIL's inserts (2026-12-23), 0.033 on the truck. A bound past it is still the send check's to slow or stop
    INSERT_READ_OVER_MPS = 0.03

    def _c_straight_envelope(self) -> dict:
        """``_c_envelope`` before there is a piece to judge: the insert's own speed as the encoders may read it, slowed as
        the insert slows it where only that speed's stop does not fit (``_c_fit_at_stop``, ``_slowed_mps``; judged at
        the full speed, a truck 1 mm and 0.5 deg off was brought up again three times and the person called, UBAI
        1176741), the wheels asked straight ahead."""
        model = self._b_stop_model(mechanical=True)
        v = self._slowed_mps(float(self.core.options.speeds["insert"]) + self.INSERT_READ_OVER_MPS)
        play = self._link_play()
        wide = STEER_RESPONSE_NOMINAL_RAD + (0.0 if play is not None else STEERING_BACKLASH_RAD)
        ks = [self._link_curvature_max(0.0)] if play is not None else [self.kin.held_curvature((q,)) for q in (-wide, wide)]
        kappa = float(model["kappa_max_inv_m"])
        if all(k is not None for k in ks):
            kappa = min(kappa, max(abs(float(k)) for k in ks))
        return self._stop_envelope(v, kappa, model)

    @staticmethod
    def _stop_envelope(v: float, kappa: float, model: dict) -> dict:
        """The travel of a stop from ``v`` and, turning as hard as ``kappa`` over it, the yaw and the rear axle's sideways
        move; ``stop_m`` with the permission's margin along (a clearance kept, not distance driven)."""
        travel = v * float(model["latency_s"]) + v * v / (2.0 * float(model["decel_mps2"]))
        yaw = kappa * travel
        return {"speed_mps": v, "travel_m": travel, "stop_m": travel + float(model["margin_m"]), "yaw_rad": yaw,
                "lateral_m": (1.0 - math.cos(yaw)) / kappa if kappa > 0.0 else 0.0, "kappa_inv_m": kappa}

    def _c_nearer_m(self, reg) -> float:
        """How much nearer the registered outline reaches under the correction of now than where the registration put it
        in the map, its corner when it turned too, past the drift it holds: the way there ends before the place in the
        map, and the pallet is where the camera saw it from the wheels."""
        from forklift_core.live import c_region as cr

        now = self.core._applied_now()  # noqa: SLF001 -- what the approach is driven by
        if now is None:
            return 0.0
        fz = reg.extra["c_region"]
        nearer = cr.nearer_m(fz["pose_rect"], compose(now, invert(tuple(reg.correction))))
        return max(0.0, nearer - max(float(fz["drift"][1]), cr.DRIFT_FLOOR_M))

    def _c_face_nearer(self, fz) -> str | None:
        """Before C's first DRIVE: the face nearer than its plan was made for by all the clearance the plan kept."""
        reg = self.recognition.registration
        room = float(getattr(self.core.options.planner_config, "clearance_m", 0.0))
        return "rec_write:c_face_nearer" if self._c_nearer_m(reg) - float(fz.c["face_nearer_m"]) > room else None

    def _c_judge(self, fz: dict, stop_err: float):
        """10b-3b adoption judgement on the loop's inputs (Codex 3b-1 impl P2-4), called by the core with the adopted
        plan and C inputs: (refusal, warnings, record). The insertion target is the depth rule on the spec's deck
        (a nominal depth: ``depth_estimated``; none: ``depth_unknown``, the only depth refusal without a measurement).
        The reach is the nominal budget's at the final gap (``d7_budget`` when it does not fit); against a measured
        trial's usable depth it refuses ``past_forward_limit``. The predicted minimum support (the target less the
        along errors) below the lift floor (the deck depth / 2) warns ``support_short_predicted``."""
        from forklift_core.live import c_region as cr
        from forklift_core.perception.pallet_geometry import target_insertion_depth_m

        rec_ = self.recognition
        fit, blades = rec_.s.fork_fit, rec_.s.fork_blades
        g = self.core._geometry_outside_c or self.core.geometry  # noqa: SLF001 -- the truck's own carriage values

        def judge(plan, c):
            depth = getattr(rec_.s.spec, "deck_depth_m", None)
            if depth is None:
                return "depth_unknown", [], {}
            try:
                target = target_insertion_depth_m(float(depth), g.carriage_limit_m, g.insertion_reserve_m, g.kind_insert_m)
            except (TypeError, ValueError):
                return "depth_unknown", [], {}
            warnings = ["depth_estimated"]  # the spec's deck, not a measured one (lead 2026-12-06)
            tracker = {"lateral_m": cr.TRACKER_LATERAL_M, "yaw_rad": cr.TRACKER_YAW_RAD, "stop_m": stop_err}
            budget = cr.c_budget(fit, recog=fz.get("recognition"), drift=fz.get("drift"), tracker=tracker,
                                 axle_to_fork_tip_m=g.axle_to_fork_tip_m, target_m=target, blades=blades,
                                 approach_gap_m=float(c["approach_gap_m"]))
            warnings += list(budget["warnings"])
            along = sum(float(fz[k][1]) for k in ("recognition", "drift") if fz.get(k) is not None) + stop_err
            if target - along < float(depth) / 2.0:
                warnings.append("support_short_predicted")
            usable = None if fit is None or getattr(fit, "basis", "trial") != "trial" else fit.usable_depth_m
            reach = cr.physical_reach_m(target, recog=fz.get("recognition"), drift=fz.get("drift"),
                                        tracker=tracker, blades=blades)
            record = {"target_m": target, "budget": {k: v for k, v in budget.items() if k != "tracker"},
                      "usable_depth_m": usable, "support_predicted_m": target - along, "reach_m": reach}
            if usable is not None and reach > float(usable) + 1e-12:
                return "past_forward_limit", warnings, record
            way = record["blade_way"] = self._c_way_adopted(plan, blades, g, c.get("straight_in"))
            if way["warning"] is not None:
                warnings.append(way["warning"])
            return way["why"], warnings, record

        return judge

    def _c_way_adopted(self, plan, blades, geometry, straight_in=None) -> dict:
        """The blades' way along the adopted approach and insert, on the registered look's frames (plan 2026-12-21
        2.2): what the C look saw at the blades' height, carried into the map as the registration was. The looks the loop
        took from this very stand before it count as well: one of them blocked is blocked. ``straight_in``
        (``MissionCore._c_straight_in``): its way starts from where the truck is, under the correction it was planned with,
        not at the registered pose -- the points go by that one."""
        from forklift_core.live.recognition_worker import compose
        from forklift_core.perception import blade_way as bw

        reg = self.recognition.registration
        cand = None if reg is None else reg.candidate
        low = getattr(cand, "low", ())
        path = [np.asarray(q, float).reshape(-1, 3) for q in
                (getattr(getattr(plan, name, None), "poses", None) for name in ("approach", "insert")) if q is not None]
        if not low or blades is None or not path:
            return {**bw.judge((), seen=0), "detail": "not_looked"}
        way = straight_in if (straight_in or {}).get("target") is not None else {"applied": reg.correction}
        back = tuple(float(v) for v in way["applied"])  # else the plan's target was registered with this one

        def counts(look):
            return bw.in_the_way([bw.moved(p, back) for p in look], np.concatenate(path), blades=blades,
                                 tip_m=float(geometry.axle_to_fork_tip_m))

        gen, looks = (self._relook or {}).get("low") or (None, [])
        for before in looks if gen is not None and gen == reg.extra.get("handoff_gen") else ():
            verdict = None if before is low else bw.judge(counts(before), seen=len(before), looked=bw.looked(before))
            if verdict is not None and verdict["why"] is not None:
                return {**verdict, "detail": "earlier_look"}
        return bw.judge(counts(low), seen=int(cand.low_seen), looked=bw.looked(low))

    WAY_LOOK_FRAMES = 5
    WAY_LOOK_S = 4.0  # past it the insert goes on with the first look, warned
    WAY_LOOK_FRESH_S = 2.0  # a clear look older than this when the insert would start is taken again
    WAY_LOOK_AGAIN = 3

    def _c_way_before_insert(self, now_ns: int, tip_depth_m: float, record: dict):
        """The same look once more from the stand, straight in (plan 2026-12-21 2.2): five new frames, five more when
        one of them shows something, all ten judged together (``blade_way.needed``: half of them, at one place). None (go on), "wait:blade_way" or ``blade_way_blocked``.
        A clear look holds ``WAY_LOOK_FRESH_S`` from its last frame: past it (the truck waited for an operator, the
        layer, a slow read) it is taken again, ``WAY_LOOK_AGAIN`` times at most, then the insert goes on warned."""
        from forklift_core.perception import blade_way as bw
        from forklift_core.perception.pallet_geometry import target_insertion_depth_m

        s, g = self.recognition.s, self.core.geometry
        look, blades, mid = getattr(s, "way_look", None), s.fork_blades, self.core.commands.mission_id
        st = self._c_way
        if st is not None and st["mission_id"] == mid and st["done"] == "looked" \
                and now_ns - st["at_ns"] > int(self.WAY_LOOK_FRESH_S * 1e9) and st["again"] < self.WAY_LOOK_AGAIN:
            st = self._c_way = self._c_way_start(look, blades, mid, now_ns, again=st["again"] + 1)
            return "wait:blade_way"
        if st is None or st["mission_id"] != mid:
            st = self._c_way = self._c_way_start(look, blades, mid, now_ns, again=0)
        gap = now_ns - st.get("polled_ns", now_ns)
        if gap > int(0.5e9):  # the loop stood elsewhere (an operator, the link): the look's time starts again
            st["began_ns"] += gap
        st["polled_ns"] = now_ns
        while st["done"] is None:
            got = look.poll(now_ns)
            if got is None:
                if now_ns - st["began_ns"] <= int(self.WAY_LOOK_S * 1e9):
                    return "wait:blade_way"
                st["done"] = "timeout"
            elif isinstance(got, str):
                st["done"] = got
            else:
                low, floor_seen, st["at_ns"] = got[0], got[1], int(got[2])
                depth = target_insertion_depth_m(float(s.spec.deck_depth_m), g.carriage_limit_m, g.insertion_reserve_m, g.kind_insert_m)
                ahead = max(0.0, depth - float(tip_depth_m))
                rear = (float(s.rear_offset_m), 0.0, 0.0)
                st["frames"] += [bw.moved(q, rear) for q in low if q is not None]
                way = {"rears": [(0.0, 0.0, 0.0), (ahead, 0.0, 0.0)], "blades": blades, "tip_m": float(g.axle_to_fork_tip_m)}
                st["points"] = bw.in_the_way(st["frames"], **way)
                st["seen"] += sum(1 for q, f in zip(low, floor_seen, strict=True)
                                  if f and q is not None and len(q) >= bw.SAW_POINTS)
                st["rounds"] += 1
                if st["rounds"] == 1 and bw.fullest(st["frames"], **way) >= bw.POINTS:
                    look.start(st["at_ns"] + 1, self.WAY_LOOK_FRAMES)
                    st["began_ns"] = now_ns
                    return "wait:blade_way"
                st["done"] = "looked"
        verdict = bw.judge(st["points"], seen=st["seen"], looked=bw.looked(st["frames"]))
        if verdict["why"] is None and st["done"] == "looked" and st["again"] < self.WAY_LOOK_AGAIN \
                and now_ns - st["at_ns"] > int(self.WAY_LOOK_FRESH_S * 1e9):
            # a passing look read too late (a wait while its frames were read): new frames first
            self._c_way = self._c_way_start(look, blades, mid, now_ns, again=st["again"] + 1)
            return "wait:blade_way"
        record["blade_way"] = {**verdict, "look": st["done"], "again": st["again"]}
        if verdict["warning"] is not None:
            warn = self.core.state.setdefault("c_mission", {}).setdefault("warnings", [])
            if verdict["warning"] not in warn:
                warn.append(verdict["warning"])
        return verdict["why"]

    def _c_way_start(self, look, blades, mid, now_ns: int, *, again: int) -> dict:
        st = {"mission_id": mid, "began_ns": now_ns, "frames": [], "points": [], "seen": 0, "done": None, "rounds": 0,
              "again": int(again), "at_ns": int(now_ns)}
        if look is None or blades is None:
            st["done"] = "no_reader"
        else:
            look.start(now_ns, self.WAY_LOOK_FRAMES)
        return st

    def _c_fit(self, extra_m: float, rear=None, face=None):
        """The fork fit judged as deep as the forks really go (plan 2026-12-21 2.3): the insertion target, or the tips'
        depth now at ``rear`` against ``face`` when they are already past it, and the ``extra_m`` they may run on,
        never past the deck. A nominal fit stood for the whole deck's depth; a measured trial keeps its own line."""
        from forklift_core.live import c_region as cr
        from forklift_core.perception.pallet_geometry import target_insertion_depth_m

        s, g = self.recognition.s, self.core.geometry
        fit = s.fork_fit
        if fit is None or getattr(fit, "basis", "trial") != "nominal":
            return fit
        try:
            deep = target_insertion_depth_m(float(s.spec.deck_depth_m), g.carriage_limit_m, g.insertion_reserve_m, g.kind_insert_m)
        except (TypeError, ValueError):
            return fit
        if rear is not None and face is not None:
            deep = max(deep, cr.relative_pose(rear, face)[0] + float(g.axle_to_fork_tip_m))
        return dataclasses.replace(fit, depth_line_m=min(float(fit.depth_line_m), deep + max(0.0, float(extra_m))))

    def _c_fits(self, fit, *, rear, face, recog, envelope=(0.0, 0.0)) -> dict:
        """``c_region.fit_check``, the reads' own error left to a warning: a pallet in line as it was read, with the room
        the line-up asks for (``LINED_UP_GAP_M``: 12 mm, or 2.3 degrees over the deck), was refused for the widest its
        single frames lay apart, added up at the worst (truck 2026-12-28: 5 mm and 0.4 degrees off, "yaw"). Without room as
        read, or over the stop, it is refused as before."""
        from forklift_core.live import c_region as cr

        worst = cr.fit_check(fit, rear=rear, face=face, recog=recog, envelope=envelope)
        if worst["why"] is None:
            return worst
        got = cr.fit_check(fit, rear=rear, face=face, recog=(0.0, 0.0, 0.0), envelope=envelope)
        return worst if got["why"] is not None else {**got, "worst": worst["why"], "worst_yaw_rad": worst["yaw_interval_rad"],
                                                     "worst_budget_m": worst["budget_m"]}

    def _c_stop_error_m(self) -> float:
        got = (self.recognition.s.b_bounds or {}).get("stop_error_m")
        return 0.0 if got is None else float(got)

    def c_transition_check(self, t: float):
        """10b-3b-2 (plan 3b-2 items 1 and 5, R2, R8): C's check at the approach end, still in ``approach`` and after
        the core proved the stand, before ``transition("insert")`` (cargo free): the SLAM hold within its travel
        limit (``hold_expired_before_insert``; the end then asks for a relocalization, ``_release_allowed``), the
        registration's ``c_region`` on the installed layer result of the current key (``c_raw``: its raw snapshot's
        placed scans; ``c_region_exceeded`` / ``c_region_unknown``; a result still installing waits), and the
        measured fork fit at both ends of the yaw interval (``insert_start_misaligned`` / ``insert_yaw_bound``).
        None (go on), "wait:<why>" or the refusal; the verdict is kept in ``state["c_mission"]["transition"]``."""
        from forklift_core.live import c_region as cr
        from forklift_core.live.recognition_worker import compose

        fz, rec_ = self.frozen, self.recognition
        reg = None if rec_ is None else rec_.registration
        if fz is None or fz.kind != "C" or reg is None or reg.register_serial != fz.register_serial \
                or "c_region" not in reg.extra:
            return "c_registration_lost"
        now_ns = int(self.clock())
        record = {"time_s": float(t)}
        self.core.state.setdefault("c_mission", {})["transition"] = record
        sl = self.evidence.slam(now_ns)
        record["hold"] = {"mode": sl.mode, "travel_m": float(sl.hold_travel_m), "limit_m": float(self.hold_limit_now())}
        if sl.mode == "holding" and sl.hold_travel_m > self.hold_limit_now():
            record["why"] = "hold_expired_before_insert"
            self._hold_expired("transition", record["why"])
            return record["why"]
        region = reg.extra["c_region"]
        if self.real_layer is None:
            record["region"] = {"why": None, "detail": "no_layer"}  # rigs without the layer only
        else:
            if self.real_layer.installing(ignore_correction=False):
                return "wait:c_region_installing"
            got_ = record["region"] = self._c_first_region(reg)
            if got_["why"] is not None:
                record["why"] = got_["why"]
                return record["why"]
        applied = self.core._applied_now()  # noqa: SLF001 -- the applied map <- odom correction
        rear_, face_ = compose(applied, self.odom_pose), compose(applied, reg.candidate.face_odom)
        fit_ = self._c_fits(self._c_fit(self._c_stop_error_m(), rear_, face_), rear=rear_, face=face_,
                            recog=region["recognition"])
        record["fit"] = fit_
        if fit_["why"] is not None:
            record["why"] = {"lateral": "insert_start_misaligned", "yaw": "insert_yaw_bound"}[fit_["why"]]
            return record["why"]
        if fit_.get("gap_m") is not None and fit_["gap_m"] < cr.GAP_WARN_M:
            warn = self.core.state.setdefault("c_mission", {}).setdefault("warnings", [])
            if "insert_gap_narrow" not in warn:
                warn.append("insert_gap_narrow")  # plan 2026-12-21 2.3: goes in, warned
        # R3 at the proven stand (Codex 3b-2 r1 P2): already past a measured usable depth ends here, cargo free
        reach = self._c_reach(fit_, region, stop_m=0.0, yaw_rad=0.0)
        record["reach_m"] = reach
        if reach is not None and reach > float(rec_.s.fork_fit.usable_depth_m) + 1e-12:
            record["why"] = "past_forward_limit"
            return record["why"]
        self._c_height_note(self.core.state.setdefault("c_mission", {}))  # R4 at the transition
        # R6: the tips' along distance to the face at this proven stand (negative before it): the insert's start depth
        record["tip_depth_m"] = float(fit_["along_m"]) + float(self.core.geometry.axle_to_fork_tip_m)
        why = self._c_way_before_insert(now_ns, record["tip_depth_m"], record)
        if why is not None and not why.startswith("wait:"):
            record["why"] = why
        return why

    def c_insert_end_check(self, t: float):
        """Refusal bundle 4 (Codex r4 P1): C's settled insert end, before the lift -- the measured fork fit at the stand
        (no envelope: the truck stands) against the registered face (``insert_fit_bound`` / ``insert_yaw_bound``) and,
        with a measured trial's usable depth, the reach (``past_forward_limit``). None (lift) or the refusal; the
        verdict is kept in ``state["c_mission"]["insert_end_fit"]``."""
        from forklift_core.live import c_region as cr
        from forklift_core.live.recognition_worker import compose
        from forklift_core.localization.slam_pose import invert
        from forklift_core.perception.bundled_decision import pallet_centre

        fz, rec_ = self.frozen, self.recognition
        reg = None if rec_ is None else rec_.registration
        if fz is None or fz.kind != "C" or reg is None or reg.register_serial != fz.register_serial \
                or "c_region" not in reg.extra:
            return "c_registration_lost"
        region = reg.extra["c_region"]
        rear_, face_ = self._c_rear_face(reg)
        fit_ = self._c_fits(self._c_fit(self._c_stop_error_m(), rear_, face_), rear=rear_, face=face_,
                            recog=region["recognition"])
        # where the load lies on the forks, the pallet's centre from the axle: the plans past other pallets, the lowering
        # and the place put down go by it (docs/plans/2026-12-23-c-load-pose.md)
        record = {"time_s": float(t), "fit": fit_, "load_rel": [float(v) for v in compose(
            invert(rear_), pallet_centre(face_, rec_.s.spec.deck_depth_m))]}
        self.core.state.setdefault("c_mission", {})["insert_end_fit"] = record
        reach = self._c_reach(fit_, region, stop_m=0.0, yaw_rad=0.0)
        record["reach_m"] = reach
        if reach is not None and reach > float(rec_.s.fork_fit.usable_depth_m) + 1e-12:
            record["why"] = "past_forward_limit"  # first: a fit that reads outside is lifted with a warning, this is not
            return record["why"]
        if fit_["why"] is not None:
            record["why"] = {"lateral": "insert_fit_bound", "yaw": "insert_yaw_bound"}[fit_["why"]]
            return record["why"]
        return None

    def lift_sample(self):
        """Refusal bundle 4 item 3 (Codex r4 P2-2, r5 P2-1, P3): the newest STATE's lift, its receipt on the loop's
        clock, its delay bound, whether its acquisition age (receipt age + delay bound, as ``_c_height_note``) is within
        ``state_max_age_s``, and the lowest and highest lift of every STATE received within the core's
        LIFT_SAMPLE_GAP_S up to it (one read carries several STATEs) -- (m, receipt s, delay s, fresh, low, high). No
        delay estimator or no bound for this STATE: delay None (never a residual stand) and freshness by the receipt
        age alone, so the target height still counts (Codex r6 P2)."""
        nan = float("nan")
        smp = self.samples[-1] if self.samples else None
        if smp is None:
            return nan, None, None, False, nan, nan
        st = smp.state
        lift = nan if lift_of(self, st) is None else float(lift_of(self, st))
        rx_s = self._t(int(smp.host_ns))
        b = None if self.delay_bound is None else \
            (self._sample_delay.get((int(st.boot_id), int(st.mcu_time_us))) or (None, None))[1]
        bound = None if b is None or not math.isfinite(float(b)) else float(b)
        since_ns = int(smp.host_ns) - int(round(float(self.core.LIFT_SAMPLE_GAP_S) * 1e9))
        lifts = [nan if lift_of(self, s.state) is None else float(lift_of(self, s.state))
                 for s in self.samples if int(s.host_ns) >= since_ns]
        age = (int(self.clock()) - int(smp.host_ns)) / 1e9 + (0.0 if bound is None else bound)
        fresh = all(math.isfinite(x) for x in lifts) and age <= float(self.host.cfg.state_max_age_s) + 1e-9
        return lift, rx_s, bound, bool(fresh), min(lifts), max(lifts)

    INSERT_SLOW_MPS = 0.03  # what the insert goes on at while the speed it has does not fit
    INSERT_SLOWING_S = 0.5  # ... for this long; not slower by then, it is held
    INSERT_HOLDS_PUSH, INSERT_HOLDS_END = 3, 6  # holds in one place: half the start's push from then on; the end
    INSERT_PLACE_M = 0.01
    INSERT_CORNER_M = 0.15  # half the forks' outer width, and more, where their record is missing

    def _c_rear_face(self, reg) -> tuple:
        """Where C's fork fit is judged: the rear axle and the pallet's face on the map -- the axle's side and heading the
        camera's while the insert is steered by it (``MissionCore.insert_sight``), or the correction would read as a miss."""
        from forklift_core.live.recognition_worker import compose
        from forklift_core.mission.insert_follow import rear_as_seen

        applied, seen = self.core._applied_now(), self.core.insert_sight  # noqa: SLF001
        rear, face = compose(applied, self.odom_pose), compose(applied, reg.candidate.face_odom)
        return (rear if seen is None else rear_as_seen(rear, face, *seen)), face

    def _c_fit_at_stop(self, booked, reg) -> dict:
        """The fork fit over the stop this piece leaves room for (``_c_envelope``). ``over``: what of it is the speed's
        alone, the truck fitting as it stands here -- None (it does not), ``"outside"`` (the stop ends with the forks'
        foremost corner still before the face, where there is no wall to meet), ``"speed"`` (slowed to
        ``INSERT_SLOW_MPS`` its stop fits, ``_slowed_mps``) or ``"slow"`` (not at that either)."""
        from forklift_core.live import c_region as cr
        from forklift_core.live import fork_trial as ft

        recog = reg.extra["c_region"]["recognition"]
        rear, face = self._c_rear_face(reg)

        def at_stop(env):
            return self._c_fits(self._c_fit(env["stop_m"], rear, face), rear=rear, face=face, recog=recog,
                                envelope=(env["lateral_m"], env["yaw_rad"]))

        env = self._c_envelope(booked)
        fit = at_stop(env)
        tips = float(fit["along_m"]) + float(self.core.geometry.axle_to_fork_tip_m)
        over = None
        if fit["why"] is not None and self._c_fits(self._c_fit(0.0, rear, face), rear=rear, face=face,
                                                   recog=recog)["why"] is None:
            blades = self.recognition.s.fork_blades
            corner = (self.INSERT_CORNER_M if blades is None else ft.outer_corner_m(blades)) + abs(float(fit["offset_m"]))
            swung = math.sin(min(math.pi / 2, abs(float(fit["yaw_rad"])) + abs(float(recog[2])) + float(env["yaw_rad"])))
            if tips + env["stop_m"] + abs(float(recog[1])) + corner * swung <= 0.0:
                over = "outside"
            else:
                over = "speed" if at_stop(self._c_envelope(booked, self._slowed_mps(env["speed_mps"])))["why"] is None \
                    else "slow"
        return {"envelope": env, "fit": fit, "over": over, "tips_m": tips}

    def _slowed_mps(self, v: float) -> float:
        """The speed whose stop is as long as slowing down from ``v`` to ``INSERT_SLOW_MPS`` and stopping from there: the
        frames go out this very tick, so the time without one (the stop model's latency) is driven at the slower speed
        (Codex 2026-12-25: judged at the slower speed alone, the way there was left out)."""
        model, slow = self._b_stop_model(mechanical=True), self.INSERT_SLOW_MPS
        if v <= slow:
            return v
        late, a = float(model["latency_s"]), float(model["decel_mps2"])
        return a * (math.sqrt(late ** 2 + 2.0 * (late * slow + v ** 2 / (2.0 * a)) / a) - late)

    def _c_over_speed(self, booked, got: dict, writes: dict):
        """The piece's stop does not fit for the speed the truck has at this moment (the push that starts the wheels: on
        the truck up to 0.033 m/s over what was asked, 2026-12-23/24), and it does as it stands: None (let go) or the
        verdict. Outside the pallet it goes on; inside slower (``_c_insert_speed``), held when that does not slow it,
        and ended where it was held again and again in one place (``insert_speed_bound``)."""
        now = int(self.clock())
        o = writes.setdefault("over_speed", {"outside": 0, "slowed": 0, "held": 0, "here": 0, "most_mps": 0.0})
        o["most_mps"] = max(float(o["most_mps"]), float(got["envelope"]["speed_mps"]))
        if got["over"] == "outside":
            o["outside"] += 1
            return None
        st = self._c_slow
        if st is None or st["mission_id"] != self.core.commands.mission_id:
            st = self._c_slow = {"mission_id": self.core.commands.mission_id, "since": now, "last": None, "held": None,
                                 "held_from": None, "at": None}
        if st["last"] is None or now - st["last"] > int(0.3e9):
            st["since"] = now  # another time over
        fresh, st["last"] = st["since"] == now, now
        if got["over"] == "speed" and abs(float(booked.speed_mps)) <= self.INSERT_SLOW_MPS + 1e-9 \
                and now - st["since"] <= int(self.INSERT_SLOWING_S * 1e9):
            o["slowed"] += int(fresh)
            return None
        if self._held_again(st, o, got["tips_m"]):
            return "insert_speed_bound", "alarm"
        return "wait:insert_speed", "wait"

    def _held_again(self, st: dict, o: dict, at: float) -> bool:
        """One more look at a truck held for its speed, ``at`` metres on its way: counted in ``o`` (``held`` in all, ``here``
        in this place). True: held ``INSERT_HOLDS_END`` times here and no further on."""
        now = int(self.clock())
        if st["at"] is None or abs(at - st["at"]) > self.INSERT_PLACE_M:
            st["at"], o["here"] = at, 0
        if st["held"] is None or now - st["held"] > int(0.3e9) or now - st["held_from"] > int(1e9):
            o["held"], o["here"] = o["held"] + 1, o["here"] + 1  # another hold, or this one's next second
            st["held_from"] = now
        st["held"] = now
        return o["here"] > self.INSERT_HOLDS_END

    def _c_insert_speed(self, speed: float, steer) -> float:
        """The insert's speed for this tick: ``INSERT_SLOW_MPS`` at most while the stop from the speed asked or had
        does not fit inside the pallet and the truck does as it stands, and where it was held ``INSERT_HOLDS_PUSH`` times:
        the push that starts the wheels is half there."""
        rec_, fz = self.recognition, self.frozen
        reg = None if rec_ is None else rec_.registration
        if (abs(speed) <= self.INSERT_SLOW_MPS or self.core.mission_kind != "C" or self.core.ms.phase != "insert"
                or fz is None or fz.kind != "C" or reg is None or reg.register_serial != fz.register_serial
                or "c_region" not in reg.extra):
            return speed
        got = self._c_fit_at_stop(SimpleNamespace(speed_mps=speed, seq=None, steering=steer), reg)
        st, o = self._c_slow, (self.core.state["c_mission"].get("insert_writes") or {}).get("over_speed") or {}
        softer = (st is not None and st["mission_id"] == self.core.commands.mission_id and st["at"] is not None
                  and o.get("here", 0) >= self.INSERT_HOLDS_PUSH and abs(got["tips_m"] - st["at"]) <= self.INSERT_PLACE_M)
        return math.copysign(self.INSERT_SLOW_MPS, speed) if softer or got["over"] in ("speed", "slow") else speed

    def _c_envelope(self, booked, speed_mps: float | None = None) -> dict:
        """The stopping envelope of a C insert piece (plan "Refusal inputs", R3): B's transmit sweep model at the larger
        of the piece's speed and the motion the truck may still have -- the travel to a stop (latency and deceleration)
        and over it the yaw and the rear axle's sideways move at the largest curvature the axis can reach before the
        stop (Codex 3b-2 r1 P1): the steering between the measured angle and every target still in force (each booked
        frame not yet expired, this piece's included), widened by the axis response error -- unmeasured until S4, so
        the nominal ``STEER_RESPONSE_NOMINAL_RAD`` with the warning ``steer_response_nominal`` (lead rule 7a: an
        unmeasured input takes a stated nominal value and warns; Codex 3b-2 r2 keeps a P1 that a contact check needs a
        verified bound -- the lead's to decide) -- inside the mechanical range; without a measured angle, the
        mechanical range's largest. The angles are the motor's; with the measured play table the curvatures over them and
        the middle are the table's (``_link_curvature_max``). ``stop_m`` adds the permission's margin along (the
        reach). ``speed_mps``: at this speed instead."""
        model = self._b_stop_model(mechanical=True)  # narrowed below by the measured angle when there is one
        motion, _ = self.core._possible_motion(self.speed)  # noqa: SLF001
        v = max([abs(float(booked.speed_mps)), *[float(x) for x in motion.values()]]) if speed_mps is None else speed_mps
        kappa, basis, q_span = float(model["kappa_max_inv_m"]), "mechanical", None
        q_meas = self._measured_steering()
        q_cmd = booked.steering if booked.seq is None else self._steer_of.get(int(booked.seq) & 0xFFFF)
        play = self._link_play()
        held = self.kin.held_curvature if play is None else self.kin.held_wheel_curvature
        k_meas = None if q_meas is None or not math.isfinite(q_meas) else held((q_meas,))
        k_cmd = None if q_cmd is None else held(tuple(float(x) for x in q_cmd))
        if k_meas is not None:
            now_ns = int(self.clock())
            targets = [float(q_meas)] + ([] if q_cmd is None else [float(q_cmd[0])])
            for f in [*self.book.frames, self.book.confirmed]:
                if f is not None and f.steering and int(f.expires_ns) > now_ns:
                    targets.append(float(f.steering[0]))
            if play is not None:
                targets.append(0.0)  # an axis let go by a disarm turns back to the middle while the truck rolls out
            lo_, hi_ = self.kin.cfg.steering.angle_range
            wide = STEER_RESPONSE_NOMINAL_RAD + (0.0 if play is not None else STEERING_BACKLASH_RAD)  # Codex #869 r4
            lo, hi = max(min(targets) - wide, float(lo_)), min(max(targets) + wide, float(hi_))
            ks = [self.kin.held_curvature((q,)) for q in (lo, hi)] if play is None else [self._link_curvature_max(*targets)]
            if all(k is not None for k in ks):
                kappa, basis, q_span = min(kappa, max(abs(float(k)) for k in ks)), "steer_bound", [lo, hi]
        return {**self._stop_envelope(v, kappa, model), "kappa_basis": basis, "steer_span_rad": q_span,
                "kappa_measured_inv_m": None if k_meas is None else float(k_meas),
                "kappa_command_inv_m": None if k_cmd is None else float(k_cmd)}

    _c_region_known = None  # (the installed scans, the registration, the correction, ``c_region``'s answer on them)

    def _c_first_region(self, reg) -> dict:
        """``c_region`` on the installed result. The write asks it again of the same scans, inside its 5 ms: the answer is
        kept, and asked first before the piece is queued (``_auto_drive``). 2026-12-28, the loaded HIL: 6.5 ms at the write,
        every tick, held the first insert piece until the insert's time was up."""
        from forklift_core.live import c_region as cr

        got, correction = self.real_layer.installed_c_raw(), self.real_layer.installed_correction()
        known = self._c_region_known
        if got is None or known is None or known[0] is not got or known[1] is not reg or known[2] != correction:
            cfg, lidar_m = self.c_grid
            spec = self.recognition.s.spec
            tc = cr.transition_check(reg.extra["c_region"], face_odom=reg.candidate.face_odom, correction=correction,
                                     placed=None if got is None else got[1], config=cfg, lidar_m=float(lidar_m),
                                     depth_m=float(spec.deck_depth_m), width_m=float(spec.deck_width_m))
            known = self._c_region_known = (got, reg, correction, tc)
        return known[3]

    def _c_first_region_ahead(self) -> None:
        """Before a C mission's first insert piece is queued: ``_c_first_region``, outside the write's own time."""
        reg = None if self.recognition is None else self.recognition.registration
        if self.core.mission_kind == "C" and self.core.ms.phase == "insert" and self.real_layer is not None \
                and self._c_first_write != self.core.commands.mission_id and reg is not None and "c_region" in reg.extra \
                and not self.real_layer.installing(ignore_correction=False):
            self._c_first_region(reg)

    def _c_insert_write_refusal(self, booked):
        """10b-3b-2 (plan items 2, 3 and 8; R3, R4, R5): a C mission's check on every moving insert piece, the first
        and its continuations alike, bound to the mission and the phase (not ``_recognition_write_check``'s first-frame
        proof), judged once the insert record is durable. The mission's first insert piece, until a byte of it is out,
        judges ``c_region`` again on the installed result of the current key -- the exemption's snapshot (a result
        still installing waits) -- with its placed scans' ages. Every piece: the measured fit over the stopping envelope
        (``insert_fit_bound`` / ``insert_yaw_bound``; over it by the speed alone: ``_c_over_speed``) and, with a measured
        usable depth, the reach at the stop (``past_forward_limit``). The pocket height has no measured entry or blade
        top yet: the warning ``pocket_height_estimated`` (R4). (reason, class) or None."""
        fz, rec_ = self.frozen, self.recognition
        reg = None if rec_ is None else rec_.registration
        mid = self.core.commands.mission_id
        if reg is None or reg.register_serial != fz.register_serial or "c_region" not in reg.extra:
            return "c_registration_lost", "alarm"
        region = reg.extra["c_region"]
        cm = self.core.state.setdefault("c_mission", {})
        writes = cm.setdefault("insert_writes", {"judged": 0})
        pend = self._c_first_pend
        if self._c_first_write != mid and pend is not None and pend["mission_id"] == mid \
                and self._bytes_out(int(pend["seq"]), pend["lw_before"]):
            self._c_first_write = mid  # a byte of the judged first piece went out (Codex 3b-2 r1 P2: not at the pass)
        if self._c_first_write != mid:
            if self.real_layer is not None:
                if self.real_layer.installing(ignore_correction=False):
                    return "wait:c_exemption_snapshot", "wait"
                tc = writes["first_region"] = self._c_first_region(reg)
                if tc["why"] is not None:
                    return tc["why"], "alarm"
            # judged again on every pass until a byte of it is out (a zero-byte write is judged once more)
            seq_ = int(booked.seq) & 0xFFFF
            if pend is None or pend["mission_id"] != mid or int(pend["seq"]) != seq_:
                self._c_first_pend = {"mission_id": mid, "seq": seq_, "lw_before": self._last_write_of(seq_)}
        self._c_height_note(cm)
        if self._c_first_write != mid and self._c_way is not None and self._c_way["mission_id"] == mid:
            # the look before the insert holds until the first byte is out (Codex: a wait after the transition)
            tip_ = (cm.get("transition") or {}).get("tip_depth_m")
            why_ = self._c_way_before_insert(int(self.clock()), 0.0 if tip_ is None else float(tip_),
                                             writes.setdefault("blade_way", {}))
            if why_ is not None:
                return (why_, "wait") if why_.startswith("wait:") else (why_, "alarm")
        fit = rec_.s.fork_fit
        got = self._c_fit_at_stop(booked, reg)
        env, fit_ = got["envelope"], got["fit"]
        if env["kappa_basis"] == "steer_bound" and "steer_response_nominal" not in cm.setdefault("warnings", []):
            cm["warnings"].append("steer_response_nominal")
        writes["judged"] = int(writes.get("judged", 0)) + 1
        writes["last"] = {"envelope": env, "fit": fit_}
        if fit_["why"] is not None:
            why_ = {"lateral": "insert_fit_bound", "yaw": "insert_yaw_bound"}[fit_["why"]]
            if got["over"] is None:
                return why_, "alarm"
            held = self._c_over_speed(booked, got, writes)
            if held is not None:
                return held
        reach = self._c_reach(fit_, region, stop_m=env["stop_m"], yaw_rad=env["yaw_rad"])
        if reach is not None:
            writes["last"]["reach_m"] = reach
            if reach > float(fit.usable_depth_m) + 1e-12:
                return "past_forward_limit", "alarm"
        return None

    def _c_reach(self, fit_: dict, region: dict, *, stop_m: float, yaw_rad: float) -> float | None:
        """R3: the blades' deepest point past the face at the stop -- the tips' measured along distance, the stop
        travel, the recognition's along error and the outer corner swung by the yaw -- against a measured trial's
        usable depth only; None without one (a nominal fit has no usable depth)."""
        from forklift_core.live import fork_trial as ft

        fit, rec_ = self.recognition.s.fork_fit, self.recognition
        if fit is None or getattr(fit, "basis", "trial") != "trial" or fit.usable_depth_m is None:
            return None
        tip = float(fit_["along_m"]) + float(self.core.geometry.axle_to_fork_tip_m)  # tips past the face
        yaw_deg = math.degrees(abs(float(fit_["yaw_rad"])) + abs(float(region["recognition"][2])) + float(yaw_rad))
        blades = rec_.s.fork_blades
        corner = 0.0 if blades is None else ft.outer_corner_m(blades)
        lateral = abs(float(fit_.get("offset_at_face_m", fit_["offset_m"]))) + float(fit_["budget_m"])
        return (tip + float(stop_m) + abs(float(region["recognition"][1]))
                + (corner + lateral) * math.sin(math.radians(min(yaw_deg, 89.0))))

    def _c_height_note(self, cm: dict) -> None:
        """R4 (Codex 3b-2 r1 P2): the pocket height where the fit is judged -- the transition and every insert piece.
        No measured pocket entry or blade top exists yet (⑨-2 measurements), so it never refuses: the warning
        ``pocket_height_estimated``, the newest lift sample recorded (``height``), and ``lift_sample_unusable`` when
        there is none, its delay bound is missing or its acquisition is older than ``state_max_age_s``. A refusal needs a measured entry and blade top."""
        now_ns = int(self.clock())
        smp = self.samples[-1] if self.samples else None
        age = None
        if smp is not None:
            st = smp.state
            b = 0.0 if self.delay_bound is None else \
                (self._sample_delay.get((int(st.boot_id), int(st.mcu_time_us))) or (None, None))[1]
            # the acquisition age as ``_hold_sample`` (Codex 3b-2 r2 P2): receipt age plus the STATE's delay bound
            age = None if b is None else (now_ns - int(smp.host_ns) + int(round(float(b) * 1e9))) / 1e9
        lift = None if smp is None or lift_of(self, smp.state) is None else float(lift_of(self, smp.state))
        usable = lift is not None and math.isfinite(lift) and age is not None \
            and age <= float(self.host.cfg.state_max_age_s) + 1e-9
        cm["height"] = {"lift_m": lift, "age_s": age, "usable": bool(usable)}
        warn = cm.setdefault("warnings", [])
        for w in ("pocket_height_estimated", None if usable else "lift_sample_unusable"):
            if w is not None and w not in warn:
                warn.append(w)

    def c_confirmed_region(self):
        """10b-3b (R9, Codex 3b-1 impl P2-5): the region of the C confirmation the running C mission consumed -- its
        mission, stage C and the frozen registration's serial -- whatever the depth source; None otherwise."""
        used = None if self.operator_start is None else self.operator_start.used
        fz = self.frozen
        if (used is None or fz is None or fz.kind != "C" or used.get("mission_id") != self.core.commands.mission_id
                or used.get("stage") != "C" or used.get("register_serial") != fz.register_serial):
            return None
        return used.get("region")

    def _planning_key(self):
        """The frozen pallet -- its id and its registered pose (a re-registration of the same id elsewhere is another
        grid, Codex 5a impl P2-4) -- and the applied correction generation."""
        if self.frozen is None:
            return None
        return (self.frozen.pallet_id, tuple(float(v) for v in self.frozen.pose), int(self.core.obstacle["version"]))

    def scan_boundary(self, now_ns: int, sensor) -> None:
        """The operating run's scan evidence boundary (U3a, plan 2.5; Codex U3 split rounds 1-3): a producer change or a
        lost qualification. The layer's end latches (``scan_generation_changed``: stop, DISARM, no resume of its
        own); its grid, installed result, planning grid and placed scans go and the computing ones are stale by their
        key; this epoch's processed freshness goes (a reply already taken never vouches for the new generation); a
        relocalization attempt in progress is refused -- even while already latched, where the emergency returns
        early. A rearm then needs the new generation's own install and its own processed."""
        t = self._t(now_ns)
        self.scan_boundaries += 1
        if self.real_layer is not None:
            lay = self.real_layer
            lay.grid = type(lay.grid)(lay.grid_config)
            lay._installed = None  # noqa: SLF001 -- the layer's own reset (as _reset_layer)
            lay._unplaced.clear()  # noqa: SLF001
            lay.exempt_serial += 1  # a computing job's key is stale: its late answer is never installed
            lay._placed_id = 0  # noqa: SLF001
            lay.last_scan_s.clear()
            lay.last_beam_s.clear()
            drop = getattr(lay.worker, "drop_pending", None)
            if drop is not None:
                drop()  # a request not started yet would compute the old grid (Codex U3a round 1 P2)
            lay.evidence_boundary()
        self._fresh_ns = None
        self._evidence_floor_s = t
        if self.attempt is not None:
            self._attempt_end(t, "refused", "relocalize_voided:scan_boundary")
        self._emit({"t": "scan_boundary", "ns": int(now_ns), "sensor": str(sensor), "count": self.scan_boundaries})

    def _reset_layer(self, now_ns: int) -> None:
        """A new grid, no installed or computing result (the worker's late answer is stale by its key) -- the odometry
        the stored scans were placed on is gone."""
        lay = self.real_layer
        lay.grid = type(lay.grid)(lay.grid_config)
        lay._installed = None  # noqa: SLF001 -- the layer's own reset
        lay._unplaced.clear()  # noqa: SLF001 -- placed on the old odometry or not at all
        lay.exempt_serial += 1
        lay._placed_id = 0  # noqa: SLF001 -- 5c-2 (6, 2): an empty job after the reset carries no old scan id
        lay.last_scan_s.clear()
        lay.last_beam_s.clear()
        self.odom_history.clear()

    def place_scan(self, first_s: float, last_s: float):
        """The layer's placer (design 1.1, the teleop scan bridge's way): a continuous, included history whose
        entries reach before the first beam and after the last, every entry in between within the motion bounds;
        the bounds checked from the first beam less the timing uncertainty ``scan_motion_s`` (the
        age table's, Codex 5a impl P1-4); the pose interpolated at the first beam (entry interval midpoints), or
        None."""
        h = list(self.odom_history)
        dt = scan_motion_s(self.real_layer.scan_period_s, self.state_delay_s)
        before = [k for k, e in enumerate(h) if e[1] <= first_s]
        early = [k for k, e in enumerate(h) if e[1] <= first_s - dt]
        after = [k for k, e in enumerate(h) if e[0] >= last_s]
        if not before or not early or not after:
            return None
        k0, k1, ke = before[-1], after[0], early[-1]
        span = h[k0:k1 + 1]
        if not all(e[3] for e in h[ke:k1 + 1]) or not all(e[5] and e[6] for e in h[ke + 1:k1 + 1]) or not (
                all(e[4] for e in h[ke:k1 + 1]) or stood_through(h, ke, k1)):
            return None  # a break, an excluded STATE on the move or a motion over the bound inside the scan's window
        mids = [((e[0] + e[1]) / 2, e[2]) for e in span]
        for (ta, pa), (tb, pb) in zip(mids, mids[1:]):
            if ta <= first_s <= tb:
                a = 0.0 if tb <= ta else (first_s - ta) / (tb - ta)
                dyaw = math.atan2(math.sin(pb[2] - pa[2]), math.cos(pb[2] - pa[2]))
                return (pa[0] + a * (pb[0] - pa[0]), pa[1] + a * (pb[1] - pa[1]), pa[2] + a * dyaw)
        return mids[0][1] if first_s < mids[0][0] else mids[-1][1]

    def scan_less_error(self, first_s: float, last_s: float) -> tuple[float, float]:
        """The layer's ``scan_less`` (docs/plans/2026-12-25-scan-own-speed.md): the error table counts ``v_scan`` for
        ``scan_motion_s``; what the wheels read over ``place_scan``'s own window, their error width with it, or the
        speed commanded in it when that is more (``_odom_entry``), is how fast the truck went. (0, 0), the table's, with any reading missing."""
        dt = scan_motion_s(self.real_layer.scan_period_s, self.state_delay_s)
        h = list(self.odom_history)
        early = [k for k, e in enumerate(h) if e[1] <= first_s - dt]
        after = [k for k, e in enumerate(h) if e[0] >= last_s]
        if not early or not after:
            return (0.0, 0.0)
        read = [e[7:9] for e in h[early[-1] + 1:after[0] + 1]]
        if not read or any(len(b) != 2 or None in b for b in read):
            return (0.0, 0.0)
        c = self.book.confirmed
        v = 0.0 if c is None else abs(float(c.speed_mps))
        w = 0.0 if c is None else v * abs(float(c.curvature_inv_m))
        speed, turn = (SCAN_SPEED_OVER * max(asked, *(b[k] for b in read)) for k, asked in ((0, v), (1, w)))
        return (max(self.v_scan_mps - speed, 0.0) * dt, max(self.v_scan_mps * self.kappa_max - turn, 0.0) * dt)

    def _confirmed_wheels(self) -> tuple[float, float]:
        """The confirmed DRIVE's wheel targets (rad/s; zero once none is confirmed)."""
        c = self.book.confirmed
        if c is None or c.speed_mps == 0.0:
            return (0.0, 0.0)
        return tuple(float(w) for w in self.kin.command(float(c.speed_mps), float(c.curvature_inv_m)).wheel_rates_rad_s)

    def _watch_state(self, st):
        """The safety watch on one STATE (design 3; Codex 4c impl round 2 P2-4: every STATE of a batch, on its own MCU
        time) against the wheels of the confirmed target (zero once none is confirmed); returns its trip or None."""
        target = self._confirmed_wheels()
        res = self.watch.step(st.mcu_time_us / 1e6, armed=self.permit.armed, fresh=True, new_state=True,
                              currents_a=st.current_a, wheel_targets_rad_s=target,
                              wheel_rates_rad_s=(st.wheel_rate_left_rad_s, st.wheel_rate_right_rad_s),
                              skip=(self._tick_bypass & {"watch_current", "watch_wheel"}) | current_skip(st)
                              | (frozenset({"watch_wheel"}) if self.wheel_start is not None
                                 and self.wheel_start.watch_waits() else frozenset()),
                              off_goes_on=self.wheel_off_goes_on)
        if res.warn is not None:
            self.warn(self._t(int(self.samples[-1].host_ns) if self.samples else 0), res.warn, {
                "phase": self.core.ms.phase, "wheel": "LR"[res.values["off_wheel"]], "off_mps": round(res.values["off_mps"], 3)},
                      key=(self.core.ms.phase, res.values["off_mps"] > 0.0))
        return res.trip

    # --- 17-a (docs/plans/2026-12-08-real-raised-surface-17a.md 1.5): the real raised pick ------------------------
    def raise_stand(self, t: float) -> bool:
        """The stand-and-lift's wheel stand: STATEs after every wheel-moving frame's MCU deadline and after this stand
        began (a skipped tick starts it again), contiguous over the still window with the wheel counts still, the speed
        reading valid and the odometry continuous. The lift's own motion does not close it."""
        newest = self.samples[-1].state.mcu_time_us if self.samples else None
        if self._raise_reset:
            self._raise_from_us, self._raise_reset = newest, False
        if newest is None or not self.speed.valid or not self.odom_continuous:
            self._raise_reset = True
            return False
        floor = max(v for v in (self._wheel_mcu_until, self._raise_from_us, -1) if v is not None)
        after = [x for x in self.samples if x.state.mcu_time_us > floor]
        return bool(after) and counts_still(after, self.params)

    def raise_tips(self) -> float:
        """Both blade tips' distance outside the registered pallet's entry face (m; NaN without an estimate): this
        tick's control pose (base = rear + offset forward), the plan's blades and the adopted pickup on the map. After
        a raised drop: outside the put-down pallet's face and its support's, which is in line with the face of the
        drop as placed (docs/plans/2026-12-17-raised-drop.md 2)."""
        from forklift_core.live import real_lift_plan as rlp

        lift, rear = self.raised_lift, self._rear_now
        if self.core.ms.phase == "settle":
            at = [p for p in (self.core.placed_pose_now(), self.placement and self.placement.drop and self.placement.drop["pose"]) if p]
        else:
            pick = self.core.pocket.get("planning_pickup") if isinstance(self.core.pocket, dict) else None
            # the real core keeps a Pose2D there (Codex impl r1 P1-1); a tuple (x, y, yaw) is read alike
            at = [] if pick is None else [(pick.x_m, pick.y_m, pick.yaw_rad) if hasattr(pick, "x_m") else tuple(pick)[:3]]
        if lift is None or not lift.blades_xy or rear is None or not at:
            return float("nan")
        off = abs(float(self.core.options.rear_axle_offset_m))
        yaw = float(rear[2])
        base = (float(rear[0]) + off * math.cos(yaw), float(rear[1]) + off * math.sin(yaw))
        return min(rlp.tips_outside_face_m(base, yaw, lift.blades_xy, (float(px), float(py)), float(pyaw),
                                           float(self.core.geometry.pallet_depth_m)) for px, py, pyaw in at)

    def raise_insert_wait(self, t: float):
        """The insert's run-time margin, judged where the stand-and-lift would enter it (Codex plan r2 P2-3)."""
        if self.operating and rca.remaining_s(self.run_deadline_ns, int(self.clock())) < self.insert_time_min_s:
            return "run_time_short:insert"
        # the SLAM's next answers say first whether the forks may go in (docs/plans/2026-12-17-insert-follow-slam.md 3)
        return self.core.slam_jump_why() or self.core.insert_side_why()

    def _raised_insert_lift_off(self) -> bool:
        """A raised pick's fresh, finite lift reading outside the core's reach of the pick height (Codex 17-a impl r1
        P2-1); a stale or missing one is the gate's wait, not this."""
        plan = self.core._raised_plan()  # noqa: SLF001
        if plan is None or plan.pick_m <= 0.0:
            return False
        v, _rx, _delay, fresh, _lo, _hi = self.lift_sample()
        return bool(fresh) and math.isfinite(v) and abs(v - float(plan.pick_command_m)) > self.core.LIFT_REACH_M

    def _raised_insert_lift_refusal(self):
        """A raised pick's first moving insert frame (and a resume's) waits unless a fresh reading is within the
        core's reach of the pick height (Codex plan r2 P1-4)."""
        plan = self.core._raised_plan()  # noqa: SLF001 -- the core's own plan accessor
        if plan is None or plan.pick_m <= 0.0:
            return None
        v, _rx, _delay, fresh, _lo, _hi = self.lift_sample()
        if not fresh or not math.isfinite(v) or abs(v - float(plan.pick_command_m)) > self.core.LIFT_REACH_M:
            return "raised_insert_lift"
        return None

    def _operator_load_now(self):
        """The pallet confirmation's load; a raised plan's carry and support once the plan is spent are dropped (the
        next pick is a floor one; Codex 17-a impl r1 P2-3)."""
        if self.operator_load is None:
            return None
        load = dict(self.operator_load)
        if self.core._raised_plan() is None:  # noqa: SLF001
            load.pop("carry_m", None)
            load.pop("pick_surface_m", None)
            load.pop("drop_surface_m", None)
        return load

    def _timed_lift_on_state(self, state) -> None:
        tl = self.timed_lift
        was = tl.active
        tl.observe(state, loaded=getattr(self.core.cargo, "load", "none") != "none",
                   volts=None if self.battery_volts_of is None else self.battery_volts_of(state))
        if tl.est is not None:
            now, driven = int(self.clock()), tl.est.driven_m
            if self._fork_driven and driven != self._fork_driven[-1][1]:
                self._fork_moved_ns = now
            self._fork_driven.append((now, driven))
        if tl.active != was:
            self._emit({"t": "lift_source", "source": tl.source, "lost": tl.lost, "height_m": tl.height_m,
                        "boot": int(state.boot_id), "arm_gen": int(state.arm_gen), "mcu_us": int(state.mcu_time_us)})

    def lift_drive(self):
        """The core's view of a lift without its encoder; None while the lift is measured."""
        return self.timed_lift if self.timed_lift is not None and self.timed_lift.active else None

    def lift_view(self) -> dict | None:
        """``real_status.lift_estimate``: the estimated height and how far it may be off; None with an encoder."""
        tl = self.lift_drive()
        if tl is None or tl.height_m is None:
            return None
        told = tl.told(int(self.clock()) / 1e9)
        by_camera = {} if tl.fused is None else {"source": told.source, "camera_age_s": None if told.camera_age_s is None else round(told.camera_age_s, 1),
                                                 "counted_m": round(tl.height_m, 4)}
        return {"height_m": round(told.m, 4), "error_m": round(PLACE_M if told.source == "camera" else tl.error_m, 4), "lost": tl.lost, **by_camera,
                "uncertain": tl.est.uncertain, "duty_differs": tl.est.duty_differs, "raised": self._lift_raised_fit()}

    def _timed_lift_floor(self) -> None:
        """The lift's count starts again from the floor; the open still spans' lift goes with it (it did not move)."""
        tl = self.timed_lift
        self._timed_lift_moved(0.0 if tl is None else tl.floor())

    def _timed_lift_moved(self, off: float) -> None:
        """The height given out is ``off`` lower than it was, the forks where they were."""
        if off:
            for b in {id(b): b for b in (self._span_base, self._d5_used_span, self._handoff_span, self._c_retry_span)
                      if b is not None and b["lo"] is not None}.values():
                b["lo"], b["hi"] = b["lo"] - off, b["hi"] - off

    _fork_moved_ns = 0  # when the lift last moved by its count
    FORKS_STAND_NS = 300_000_000  # after a lift's drive, before a frame shows where it ended

    def _fork_look_tick(self, now_ns: int) -> None:
        """How high the forks stand by the camera on them (docs/plans/2026-12-30-fork-height-used.md): shown and recorded, a row
        ``fork_look`` a read, and where the lift goes by drive time what its drives are made good by (``TimedLift.looked``). A frame
        without the floor, or no camera, leaves the count as it is; nothing waits longer for it than the lift's own few seconds."""
        tl, look = self.timed_lift, self.fork_look
        if tl is None or tl.est is None:
            return
        if look is None or not tl.active or not self.samples or not self._fork_driven:
            return
        try:
            core = self.core
            plan, phase = core._raised_plan(), core.ms.phase  # noqa: SLF001
            onto = phase == "lower" and core._raised_drop_real()  # noqa: SLF001
            on_m = 0.0 if plan is None else float(plan.drop_m) if onto else float(plan.pick_m) if phase == "raise_pick" else 0.0
            since = self._fork_moved_ns + self.FORKS_STAND_NS
            row = look.step(now_ns, since_ns=since if tl.looking else 0, hurry=tl.looking and now_ns >= since, driving=not self._wheels_stand(),
                            on_m=on_m if tl.looking else 0.0)
            if row is None:
                return
            at = row["at_ns"]
            driven = next((d for t, d in reversed(self._fork_driven) if t <= at), self._fork_driven[0][1])
            taken = tl.sees(at / 1e9, driven, row["lens_m"], look.settings.lens_down_m,
                            () if plan is None else [float(h) for h in (plan.pick_m, plan.drop_m) if h > 0.0])
            if tl.looking and at >= since and not row["why"].startswith("failed"):
                over = row["over_m"]
                high = on_m + over if over is not None else tl.told(now_ns / 1e9).m if taken else None
                tl.looked(high, over)
                off, tl.shifted_m = tl.shifted_m, 0.0
                self._timed_lift_moved(off)
            told = tl.told(now_ns / 1e9)
            self._emit({"t": "fork_look", "ns": int(now_ns), **row, "taken": taken, "phase": phase, "height_m": told.m, "source": told.source,
                        "counted_m": tl.height_m, "looking": tl.looking})
        except Exception as exc:  # noqa: BLE001 -- the count goes on without the camera
            self._emit({"t": "fork_look", "ns": int(now_ns), "why": f"failed:{type(exc).__name__}: {exc}"})

    def _lift_raised_fit(self) -> dict | None:
        """A raised pick by drive time (shown, never blocking): how far the forks may be off at the pick height and
        the room the pocket leaves them there; None for a floor job."""
        from forklift_core.plant.lift_timed import SPEED_ERROR

        rec = self.raised_lift.record if self.raised_lift is not None and self.core._raised_plan() is not None else None
        if not rec or not rec["pick_m"] > 0.0:
            return None
        at, (bottom, top) = rec["pick_command_m"], rec["blades_m"]
        room = min(at + bottom - rec["pick_m"], rec["pick_m"] + rec["pocket_ceiling_m"] - (at + top))
        tl = self.lift_drive()
        by_camera = tl is not None and tl.fused is not None and tl.told(int(self.clock()) / 1e9).source == "camera"
        return {"error_m": round(PLACE_M if by_camera else SPEED_ERROR * at, 4), "room_m": round(room, 4)}

    def _timed_lift_frame(self, t: float):
        """This tick's press without a lift encoder: None while the lift is measured or stands where it should, else
        ``(lift_mode, duty or None)`` -- None: between two presses, or the wheels not standing yet; the wheels hold at 0
        for all of it. Upward only in the stages that raise and down only in those that lower: never inside a pocket."""
        tl, core = self.timed_lift, self.core
        if tl is None or not tl.active or tl.height_m is None or not self.samples:
            return None
        goal, phase = float(core.lift_goal_m), core.ms.phase
        stage = (core.state.get("raise_pick") or {}) if phase == "raise_pick" else \
            (core.state.get("raised_settle") or {}) if phase == "settle" and core._raised_plan() is not None else None
        if stage is not None and not stage.get("open"):
            tl.let_go()
            return None
        way = core.lower_way if phase == "lower" else TIMED_LIFT_WAY.get(phase)
        if way is None:
            return None
        if tl.done(goal, way):
            if tl.short:
                self.warn(t, "lift_drive_short", {"phase": phase, "goal_m": goal, "height_m": tl.height_m}, key=phase)
            return None
        # the wheels' stand: ``raise_stand`` without its restart on a skipped tick (only the stand-and-lift asks that one)
        if not self._wheels_stand():
            tl.let_go()
            return "hold", None
        tl.support_m = float(core._raised_plan().drop_m) if phase == "lower" and core._raised_drop_real() else 0.0  # noqa: SLF001
        # a person's own steps on a platform are theirs
        tl.eye = None if self.fork_look is None or not self.fork_look.on else "raise" if phase in ("raise_pick", "lift") else \
            "support" if tl.support_m > 0.0 and core.lower_nudge is None else None
        press = tl.step(goal, self.samples[-1].state, way)
        return ("hold", None) if press is None else press

    def _measured_lift(self):
        s = self.host.state
        return None if s is None or not math.isfinite(lift_of(self, s)) else float(lift_of(self, s))

    def _link_play(self):
        """The measured play table's model, or None (docs/plans/2026-12-22-operating-link-play.md)."""
        play = getattr(self.kin, "play", None)
        return play if getattr(play, "everywhere", False) else None

    def _steer_row(self, t: float) -> dict | None:
        """The tick's steering with the table: the newest STATE's motor angle, the wheel's estimate, what the tick asked
        of the wheels and the motor's target for it (None: held, or another branch than AUTO). What each frame carried
        is in its ``frame_queued`` row."""
        play, s = self._link_play(), self.host.state
        if play is None or s is None:
            return None
        num = lambda v: round(float(v), 6) if v is not None and math.isfinite(v) else None  # noqa: E731
        q, curvature = float(s.steering_rad), self.kin.cfg.steering.curvature
        wheel = play.wheel(q)
        asked = getattr(self.core, "steer_asked", None)
        asked = asked if asked is not None and asked["t"] == t else None
        return {"mcu_us": int(s.mcu_time_us), "q_rad": num(q), "wheel_rad": num(wheel),
                "wheel_inv_m": num(curvature(wheel)) if math.isfinite(wheel) else None, "side_known": play.side_known,
                "asked_inv_m": None if asked is None else num(curvature(asked["target_rad"])),
                "motor_target_rad": None if asked is None else num(asked["motor_rad"])}

    def steer_reach(self) -> tuple:
        """The motor angles the permit's stop arc must cover with the measured play table: where it was read (NaN when it
        was not), where every DRIVE that may still act sends it, and what this tick turns it to from the last one
        written: the permit is asked before the steering is slewed, but the path's request already says to where (either
        way without one; 2b, Codex r1-r3)."""
        s, now = self.host.state, int(self.clock())
        read = s is not None and not int(s.fault_flags) & int(FaultFlag.STEER_SENSOR_INVALID)
        q = float(s.steering_rad) if read else math.nan
        last = q if self.steering_command is None else float(self.steering_command[0])
        step, most = self.kin.steering_rate_rad_s * TICK_S, max(self.kin.play.q_max, abs(last))
        low, high = max(last - step, -most), min(last + step, most)
        wheels = None if self._steer_wanted is None else self.kin.steering_targets(self._steer_wanted)
        if wheels is not None and math.isfinite(q):
            goal = self.kin.play.motor_target(wheels[0], q)
            from_ = slew_start(last, goal, q)  # as the core slews it
            low = high = min(max(goal, from_ - step), from_ + step)
            # 3b: with what is added to it, standing or driven (the permission decides which)
            both = [self._push_cut(low, self._push_step(copy.copy(self._leg_push()), self._push_t, goal, q, driven))
                    for driven in (True, False)]
            low, high = min(low, *both), max(low, *both)
        out = (q, *(float(f.steering[0]) for f in (self.book.confirmed, *self.book.frames)
                    if f is not None and f.steering and int(f.expires_ns) > now),
               last, low, high)
        told = [v for v in out if math.isfinite(v)]
        self._steer_told = (min(told), max(told)) if told else None
        return out

    def _leg_push(self) -> SteerPush:
        """What is added to this leg's steering for the motor that stops short (3b); a new leg begins without."""
        ms = self.core.ms
        tracker = self.core.trackers.get(ms.phase)
        key = (self.core.commands.mission_id, ms.phase, tracker, getattr(tracker, "leg_index", None))
        if getattr(self, "_steer_push", None) is None or self._steer_push[0] != key:
            self._steer_push = (key, SteerPush())
        return self._steer_push[1]

    @staticmethod
    def _push_step(push: SteerPush, t: float, goal: float, q: float, driven: bool) -> float:
        """The addition for a motor read at ``q`` on its way to ``goal``: judged on the goal, not on the slewed angle, which
        every wait puts back to where the motor was read -- each time a new move, and never a motor that stopped. An
        addition for another way than the goal's goes at once when driving, and any when the angle read is to be kept."""
        if goal == q or (driven and (goal - q) * push.push < 0.0):
            push.push = 0.0
        push.step(t, goal, q, driven)
        return push.push

    def _push_cut(self, want: float, push: float) -> float:
        """The push stays within the motor's range; an angle past it already is kept as it is."""
        most = max(self.kin.play.q_max, abs(want))
        return min(max(want + push, -most), most)

    def _found_ways(self) -> dict | None:
        """What the map's check found for the pair of the start (docs/plans/2026-12-25-start-with-found-way.md)."""
        judge = getattr(self.placement, "judge", None)
        return None if judge is None or self.frozen.kind != "A" else judge.ways(self.frozen.pose, self.frozen.destination)

    def _steer_sent(self, now_ns: int, want: float, speed: float) -> float:
        """The motor angle this tick's DRIVE carries for the slewed ``want`` (3b): with the play table and a target asked,
        past it by what the motor stops short -- never past what the permission was asked with, nothing on a frame that
        keeps the steering, nor standing between the pocket's sides."""
        t, q, asked = self._t(now_ns), self._measured_steering(), getattr(self.core, "steer_asked", None)
        if (self._link_play() is None or asked is None or asked["t"] != t or q is None or not self.kin.play.valid(q)
                or self.core.trackers.get(self.core.ms.phase) is None):
            return want
        driven = speed != 0.0 or abs(self.speed.signed_mps) > 0.02
        if self.core.ms.phase == "insert" and not driven:
            self._steer_push = None
            return want
        sent = self._push_cut(want, self._push_step(self._leg_push(), t, float(asked["motor_rad"]), q, driven))
        if self._steer_told is not None:
            sent = min(max(sent, min(want, self._steer_told[0])), max(want, self._steer_told[1]))
        return sent

    def _measured_steering(self):
        s = self.host.state
        return None if s is None else float(s.steering_rad)

    # --- 6a (docs/design/2026-11-20-real-hil-6a.md 2): position-holding frames and the axis watch -------------------
    def _hold_age_s(self) -> float:
        return LATE_HOLD_S if self._may_stand(ra.READY, ra.DRIVING) else HOLD_SAMPLE_MAX_AGE_S

    def _hold_sample(self, max_age_s: float = HOLD_SAMPLE_MAX_AGE_S):
        """``((steering, lift, acquisition_ns), None)`` from this tick's newest STATE when its acquisition age -- the
        clock now minus its receipt plus its own delay bound -- is at most ``max_age_s``; else ``(None, why)``:
        ``no_state`` (none received this tick), ``no_delay_bound``, ``state_old`` or ``no_measurement``. A rig without
        the delay evidence (``delay_bound`` None) counts the receipt age alone; the HIL and real assemblies always pass
        one (6a-2)."""
        if not self.samples or self.last_start_ns is None or self.samples[-1].host_ns < self.last_start_ns:
            return None, "no_state"
        smp = self.samples[-1]
        st = smp.state
        if self.delay_bound is None:
            b = 0.0
        else:
            b = (self._sample_delay.get((int(st.boot_id), int(st.mcu_time_us))) or (None, None))[1]
            if b is None:
                return None, "no_delay_bound"
        acq = int(smp.host_ns) - int(round(float(b) * 1e9))
        if int(self.clock()) - acq > int(max_age_s * 1e9):
            return None, "state_old"
        if not math.isfinite(lift_of(self, st)) or not math.isfinite(st.steering_rad):
            return None, "no_measurement"
        return (float(st.steering_rad), float(lift_of(self, st)), acq), None

    def _skip_hold(self, now_ns: int, rec, why: str) -> None:
        """No position-holding frame this tick (design 2): the unsent DRIVEs go too (an older hold sent back to the
        queue head must not go out now); a frame accepted earlier is stopped by its MCU expiry."""
        self.host.drop_drives("wait_skipped")
        partial = getattr(self.transport, "partial_frame", None)
        partial_seq = None if partial is None else int(partial.seq) & 0xFFFF
        for f in [f for f in self.book.frames if f.written_ns is None and f.seq != partial_seq]:
            self.book.discarded(f.seq)
        if rec is not None:
            rec.notes.append(f"wait_frame_skipped:{why}")

    def _axis_start(self, frame) -> None:
        """A position-holding frame written: the watch starts at its sample's lift and steering (design 2); a holding
        frame written while the end waits cancels the end."""
        if self._axis is None:
            self._axis = {"h0": float(frame.lift_m), "end_pending": False,
                          "seq": int(frame.seq) & 0xFFFF, **self._axis_from(frame)}
            # 6a-2b (design 2 (가)): the span the HIL judge reads, from the frame's own sample
            self._emit({"t": "axis_watch", "event": "start", "ns": int(self.clock()), "seq": int(frame.seq) & 0xFFFF,
                        "h0": self._axis["h0"], "q0": self._axis["q0"]})
        else:
            self._axis["end_pending"] = False
        own = (frame.boot_id, frame.arm_gen)
        if self._stand is None or self._stand["own"] != own:
            self._stand = {"own": own, **self._axis_from(frame)}
        self._stand["turning"] = False

    def _axis_from(self, frame) -> dict:
        """What ``_axis_span`` starts from at the position-holding ``frame``."""
        books = [f for f in (self.book.confirmed, *self.book.frames) if f is not None]
        play, q0 = self._link_play(), float(frame.steering[0])
        return {"q0": q0, "wheel_in": math.nan if play is None else play.wheel(q0), "before": {f.seq for f in books if f.seq != frame.seq},
                "acting": [float(f.steering[0]) for f in books[:1] if f is self.book.confirmed and f.kind == "drive"]}

    def _axis_drive(self, frame, last) -> None:
        """A normal DRIVE written after ``last`` (the steering written before it). Rolling wheels end the stand: until
        then its span goes on whatever watches begin and end in it. Waits and zero-wheel DRIVEs in turn began the watch
        anew each time, and a motor turning by itself was never stopped (docs/plans/2026-12-22-operating-link-play.md 2a,
        Codex r6 P1). Without the table the book does not tell a DRIVE that keeps the steering: it is the one at the angle
        written last, unless that was a turn, which it then asks again."""
        s = self._stand
        if float(frame.speed_mps) != 0.0:
            if s is not None and self._axis is not None:
                self._axis["wheel_in"] = s["wheel_in"]  # what the stand let pass is no move while the watch lasts
            self._stand = None
        elif s is not None:
            if last is None or abs(float(frame.steering[0]) - float(last[0])) > 1e-9:
                s["turning"] = True
            if self._link_play() is None:
                frame.asks_steer = s["turning"]

    def _axis_span(self, state, a) -> tuple[float, float]:
        """The motor angles this STATE may show without a move of the axis' own, ``a`` the watch's or the stand's own
        account. For the watch only with the measured play table (without it the hold's one angle): there, going into or
        out of a wait, the same wheels may ask the motor over the play, more than the watch's tolerance. Then: from where the motor had come to, to what the frame the STATE names asks (the one before
        too on the STATE that names it first) -- never one the MCU has not taken -- closing behind the motor. A hold
        (and a DRIVE that keeps the steering) asks its own angle only after a DRIVE that steers, and only as far as those
        let the motor go; holds alone keep the first angle. The DRIVE confirmed as the wait began counts until its
        first STATE (docs/plans/2026-12-22-operating-link-play.md 2a, Codex r1-r6)."""
        at, aim = a.get("at", a["q0"]), a.get("aim", a["q0"])
        before = [aim, *a.get("acting", ())]
        if a.pop("acting", None):
            a["reach"] = (min(at, *before), max(at, *before))
        seq, own = int(state.last_rx_seq) & 0xFFFF, (state.boot_id, state.arm_gen)
        named = next((f for f in (self.book.confirmed, *self.book.frames) if f is not None and f.seq == seq
                      and f.written_ns is not None and (f.boot_id, f.arm_gen) == own), None)
        if named is not None and named.kind == "drive" and named.asks_steer:
            aim = float(named.steering[0])
            a["reach"] = (min(aim, *a.get("reach", (at,))), max(aim, *a.get("reach", (at,))))
        elif named is not None and named.kind in ("drive", *HOLDING_KINDS) and "reach" in a:
            # a frame written before the wait's first hold: that hold is not taken yet
            lo, hi = a["reach"] if named.seq in a.get("before", ()) else a.pop("reach")
            aim = min(max(float(named.steering[0]), lo), hi)
        lo, hi = min(at, aim, *before), max(at, aim, *before)
        a["at"], a["aim"] = min(max(float(state.steering_rad), lo), hi), aim
        return lo, hi

    def _axis_judge(self, state) -> None:
        a, s = self._axis, self._stand
        over, turned = 0.0, False
        if math.isfinite(state.steering_rad):
            q = float(state.steering_rad)
            spans = [] if s is None else [self._axis_span(state, s)]
            if a is not None:
                spans.append((a["q0"], a["q0"]) if self._link_play() is None else self._axis_span(state, a))
            over = max((max(q - hi, lo - q) for lo, hi in spans), default=0.0)
            turned = self._wheels_turned(q, over, a if s is None else s)
        if a is None or self._axis_trip == "lift" or self._axis_trip is not None and self._axis_turned:
            return
        # (clock, valid): valid when the sample's acquisition is known to be within HOLD_SAMPLE_MAX_AGE_S (impl round 3
        # P2-2) -- the HIL bound counts the gaps between valid judgements only
        now_c = int(self.clock())
        rx_b = self._sample_delay.get((int(state.boot_id), int(state.mcu_time_us)))
        smp = self.samples[-1] if self.samples else None
        if self.delay_bound is None:
            b = 0.0
        else:
            b = None if rx_b is None else rx_b[1]
        valid = smp is not None and b is not None and \
            now_c - (int(smp.host_ns) - int(round(float(b) * 1e9))) <= int(HOLD_SAMPLE_MAX_AGE_S * 1e9) \
            and math.isfinite(lift_of(self, state)) and math.isfinite(state.steering_rad)  # impl round 4 P2-2
        self.axis_watch_times.append((now_c, bool(valid)))
        self._emit({"t": "axis_judge", "ns": now_c, "valid": bool(valid), "lift": float(lift_of(self, state)),
                    "steer": float(state.steering_rad), "mcu_us": int(state.mcu_time_us), "span": a.get("seq")})
        if math.isfinite(lift_of(self, state)) and float(lift_of(self, state)) - a["h0"] > WAIT_LIFT_RISE_M:
            self._axis_trip = "lift"
        elif over > WAIT_STEER_MOVE_RAD:
            self._axis_trip, self._axis_turned = "steer", turned

    def _wheels_turned(self, q: float, over: float, span: dict | None) -> bool:
        """The motor is ``over`` the watch's tolerance: whether the wheels, by the measured table's play, turned by more than
        ``WAIT_WHEELS_TURN_RAD`` since the motor was last within it. Without the table the motor is the wheels."""
        play = self._link_play()
        if play is None or span is None:
            return True
        wheel = play.wheel(q)
        if over <= WAIT_STEER_MOVE_RAD:
            span["wheel_in"] = wheel
            return False
        return not abs(wheel - span.get("wheel_in", math.nan)) <= WAIT_WHEELS_TURN_RAD  # (NaN: not known to have held)

    def _axis_slipped(self, ns: int) -> None:
        """The motor moved in its play as the truck stood, or a turned steering let go with the wheels: told once a stand, and
        the stand goes on (the truck, 2026-12-28: turned, back by 0.028 rad in a 0.2 s wait, by 0.043 in one of 0.5 s -- the
        run ended for a person)."""
        a = self._axis
        if a is None or a.get("slipped"):
            return
        a["slipped"] = True
        q = self._measured_steering()
        row = {"ns": ns, "q_rad": None if q is None else round(float(q), 6), "q0_rad": round(float(a["q0"]), 6)}
        self.axis_slips.append(row)
        self._emit({"t": "axis_slipped", **row, "span": a.get("seq")})

    def _axis_end(self, state, rx_ns: int) -> None:
        """The watch ends once the MCU confirmed the exact seq of a normal DRIVE of this boot and arm generation (the
        book's confirmation) with no later position-holding frame written and still on the book, judged on that STATE
        and the next one; or on DISARMED (design 2, rounds 17-19)."""
        a = self._axis
        if a is None:
            return
        if state.mode == Mode.DISARMED:
            self._axis = self._stand = None
            self._emit({"t": "axis_watch", "event": "end", "ns": int(rx_ns), "why": "disarmed", "span": a.get("seq")})
            return
        c = self.book.confirmed
        later_hold = any(f.kind in HOLDING_KINDS and f.written_ns is not None for f in self.book.frames)
        ok = c is not None and c.kind == "drive" and c.confirmed_ns is not None and not later_hold
        if not ok:
            a["end_pending"] = False
        elif a["end_pending"]:
            self._axis = None
            self._emit({"t": "axis_watch", "event": "end", "ns": int(rx_ns), "why": "drive_confirmed",
                        "span": a.get("seq")})
        else:
            a["end_pending"] = True

    def _still(self, now_ns: int) -> bool:
        """The still span (design 2.2, 8 축별 정지): the earlier commands settled, then a measured stand on samples
        measured after them on the MCU's own clock -- later than every movable frame's MCU deadline (its echo time plus
        the host's validity cap: the MCU stops acting on it there whatever the link's delay) --, with the link fresh,
        the speed reading valid, the lift steady over them, the odometry continuous and SLAM fresh."""
        kind, since = self.port.outstanding(now_ns)
        # B3-2: the tick's own look with the MCU deadline it was judged against, for the insert-depth STATEs
        self._look_serial += 1
        self._outstanding_kind = (self._look_serial, kind, self._motion_mcu_until)
        standing = False
        lacks = [n for n, ok in (("commands_settled", kind == "settled" and since is not None),
                                 ("link_fresh", self.host.health(now_ns).fresh), ("speed_valid", self.speed.valid)) if not ok]
        if not lacks:
            until = self._motion_mcu_until
            after = [x for x in self.samples if until is None or x.state.mcu_time_us > until]
            lifts = [float(lift_of(self, x.state)) for x in after]
            steady = bool(lifts) and all(math.isfinite(v) for v in lifts) \
                and max(lifts) - min(lifts) <= self.port.lift_still_m
            standing = steady and counts_still(after, self.params)
            lacks = [] if standing else ["lift_steady"] if not steady else ["wheels_still"]
        stand = standing and self.odom_continuous  # 5c-2 (6, 3): the MCU sample stand, no SLAM term
        if not stand:
            self.stand_since_ns = None
        elif self.stand_since_ns is None:
            self.stand_since_ns = int(now_ns)
        sl = self.evidence.slam(now_ns)
        fresh_slam = sl.pose_reply_ns is not None and now_ns - sl.pose_reply_ns <= ra.SLAM_MAX_AGE_S * 1e9
        still = standing and self.odom_continuous and fresh_slam
        self._not_still = lacks + [n for n, ok in (("odom_continuous", self.odom_continuous), ("slam_fresh", fresh_slam))
                                   if not ok]
        lift = lifts[-1] if standing else None
        if still and self.still_since_ns is not None and self._span_moved():
            still = False  # the span ends here; the next still tick starts a new one with a new number
            self._not_still = ["span_moved"]
        if not still:
            if self.still_since_ns is not None:
                self._span_ended()
            self.still_since_ns = None
        elif self.still_since_ns is None:
            self.still_since_ns = int(now_ns)
            self._still_serial += 1
            self._span_base = {"pose": tuple(float(v) for v in self.odom_pose), "lo": lift, "hi": lift,
                               "bad": lift is None, "gen": self.reloc_gen, "open": self.core.relocalize_generation()}
        return still

    def _span_moved(self) -> bool:
        """On the D5-confirmation run: whether the truck moved within the still span by more than the eyes' tolerance
        between any two of its moments (Codex U3c rounds 4-5) -- the STATEs' notes (``_span_note``) -- or the
        relocalization state is not the start's."""
        b = self._span_base
        if not (self._d5_confirm_required() or self.recognition is not None) or b is None:
            return False
        return self._span_out(b) or b["gen"] != self.reloc_gen or b["open"] != self.core.relocalize_generation()

    def _span_out(self, b: dict) -> bool:
        """A span's notes past the tolerance: a bad sample, the lift range over the port's tolerance, or the odometry
        more than half of D5_STILL_M / D5_STILL_RAD from the span's start (so any two poses are within the whole)."""
        if b["bad"] or b["lo"] is None or b["hi"] - b["lo"] > float(getattr(self.port, "lift_still_m", 0.0)):
            return True
        x0, y0, h0 = b["pose"]
        x, y, h = (float(v) for v in self.odom_pose)
        return math.hypot(x - x0, y - y0) > D5_STILL_M / 2 or abs(math.remainder(h - h0, math.tau)) > D5_STILL_RAD / 2

    def _span_note(self, lift: float, broken: bool) -> None:
        """Every STATE (each of a read on its own): the lift into the open span's range and the used span's, and
        whether the odometry left them (D5-confirmation run, or recognition on: 10b plan 7)."""
        if not (self._d5_confirm_required() or self.recognition is not None):
            return
        for b in (self._span_base, self._d5_used_span, self._handoff_span, self._c_retry_span):
            if b is None:
                continue
            if broken or not math.isfinite(lift) or b["lo"] is None:
                b["bad"] = True
                continue
            b["lo"], b["hi"] = min(b["lo"], lift), max(b["hi"], lift)
            if self._span_out(b):
                b["bad"] = True

    def _end_still(self) -> None:
        """The still span ends outside ``_still`` (an odometry break, a relocalization opened): as there."""
        if self.still_since_ns is not None:
            self._span_ended()
        self.still_since_ns = None

    def _operator_check_rows(self) -> None:
        """The operator's questions as they were put, answered or taken back into the run's record; one taken back with
        what the stand or the lift lacked then (a question asked twice, HIL 2026-12-17, left no reason)."""
        rows = self.core.state.get("operator_checks") or []
        told, self._checks_told = self._checks_told if len(rows) >= self._checks_told else 0, len(rows)  # a new mission's list
        for row in rows[told:]:
            why = {"not_still": list(self._not_still), "lift_m": float(self.core.hooks.lift_position())} \
                if str(row["event"]).startswith("dropped") else {}
            self._emit({"t": "operator_check", **row, **why})

    def _span_ended(self) -> None:
        """A still span ended: on the D5-confirmation run a confirmation given in it and not yet used is void (the
        truck moved after the eyes checked)."""
        self._span_base = None
        st = self.operator_start
        if self._pallet_confirm_required() and st is not None and st.binding is not None \
                and st.binding.get("still_serial") == self._still_serial:
            st.void("moved")

    def _t(self, now_ns: int) -> float:
        return (int(now_ns) - self.start_ns) / 1e9

    # --- one tick -------------------------------------------------------------------------------------------------
    def cycle(self, now_ns: int) -> TickRecord:
        if self.closing:
            return self._closing_tick(now_ns)
        core, permit, host = self.core, self.permit, self.host
        t = self._t(now_ns)
        interval = None if self.last_start_ns is None else (now_ns - self.last_start_ns) / 1e9
        self.last_start_ns = int(now_ns)
        rec = TickRecord(t, interval)
        cpu_ = time.thread_time_ns()
        rec.mark("start")
        self._rolling, self._snapshot_wait = self._snapshot_wait, None  # (``_roll_on``) kept by a snapshot wait's frame
        self._rec = rec
        self._lift_before = None
        self._written_now = []  # the seqs written whole in this tick, in order
        self._written_all = []  # (kind, seq) of every frame written whole in this tick (C2a / C2b)
        self._stop_decided = False  # 5d (7.1 6): this tick decided a stop or a wait (no moving continuation then)
        self._ls_trigger = self._ls_leg_end = False  # C2b: this tick's zero limit / loaded arrival
        self._speed_now = False  # C2b: this tick computed its own speed (Codex PR-c1 impl rounds 5-6 P2)
        self._cap_zero_now = None  # PR-c2: the zero cap this tick judged (the console's; Codex impl r1 P2-8)
        self._wait_frames_tick = 0  # 6a: at most one wait frame per tick (design 2, round 10 P2-1)
        self.session.last_records, self.session.began = None, False  # 6a (design 5)
        self._tick_end_tried = False
        self._cause, self._tick_ns = None, int(now_ns)
        if self.inside_free is not None:
            # PR-c1 C5 (Codex PR-c1 impl round 2 P1-2): every command out so far was decided by a noted segment --
            # beams up to this tick's start are judged on them (this tick's own decision is not taken yet)
            self.inside_free.confirm(t)
        try:
            self._recovery_tick(now_ns, t)
            self._head(now_ns, t, interval, rec)
            rec.mark("head")
            if rec.branch != "emergency":
                self._control_and_output(now_ns, t, rec)
        except Exception as exc:  # noqa: BLE001 -- any failure before the output is the emergency branch
            rec.branch, rec.reason = "emergency", f"exception:{type(exc).__name__}:{exc}"
            if type(exc).__name__ == "LocalizationStale" and "while holding" in str(exc):
                self._hold_expired("slam_rear", rec.reason)  # 10b-3b-3: the hold raised inside slam_rear()
            self._emergency(now_ns, rec.reason)
            self._settle_exception(now_ns, t, rec.reason)
        rec.mark("control")
        if self.inside_free is not None:
            # PR-c1 C5: this tick's travel segment (phase, cargo, a pending job) on the loop's clock -- before its
            # send, whatever the control did (an emergency tick too: the next tick confirms on it)
            core_ = self.core
            try:
                self.inside_free.note_segment(t, core_.ms.phase, self.loaded(),
                                              bool(core_.jobs is not None and core_.job_pending()))
            except Exception:  # noqa: BLE001 -- the gate never holds the tick; a tick left unnoted ends its use
                self.inside_free.broken = True
        try:
            self._send(now_ns, rec)  # S10's control stop goes out before the collection (design 4)
        except Exception as exc:  # noqa: BLE001 -- a failing final submit is ① too: DISARM queued and written
            rec.branch, rec.reason = "emergency", f"exception:send:{type(exc).__name__}:{exc}"
            self._emergency(now_ns, rec.reason)
            self._settle_exception(now_ns, t, rec.reason)
            try:
                self._transmit(now_ns)
            except Exception as exc2:  # noqa: BLE001 -- the DISARM stays queued; the permit retries it next tick
                rec.reason = f"{rec.reason};transmit:{type(exc2).__name__}"
        rec.mark("send")
        # the record: the frames written whole in this tick -- queued now or finished from an earlier tick (round 8 P3)
        rec.seqs = list(self._written_now)
        partial_ = getattr(self.transport, "partial_frame", None)
        if partial_ is not None:
            rec.notes.append(f"partial:{int(partial_.seq) & 0xFFFF}:{getattr(self.transport, 'partial_since_ns', None)}")
        # PR-c2 C-hw: before the collection -- S10 ends on its lifted confirmation's tick and the end resets the core's
        # operator_checks (Codex PR-c2 impl round 1 P2-7)
        self._standstill_tick()
        self._operator_check_rows()
        self._insert_depth_tick(now_ns)  # B3: as the standstill record, before the collection
        if self.placement is not None:  # before the collection too: its reset takes the settled answer with it
            try:
                self.placement.note(self)
            except Exception as err:  # noqa: BLE001 -- as the placement's tick below
                self._emit({"t": "placement_error", "error": f"{type(err).__name__}: {err}"[:300]})
        try:
            self._collect(now_ns, t, rec)
        except Exception as exc:  # noqa: BLE001 -- 6a impl round 1 P1-2: a failing collection is ① too, DISARM written
            rec.branch, rec.reason = "emergency", f"exception:collect:{type(exc).__name__}:{exc}"
            self._emergency(now_ns, rec.reason)
            try:
                self._transmit(now_ns)
            except Exception as exc2:  # noqa: BLE001 -- the DISARM stays queued; the permit retries it next tick
                rec.reason = f"{rec.reason};transmit:{type(exc2).__name__}"
            self._settle_exception(now_ns, t, rec.reason)  # impl round 2 P2-1: the tick's requests answered once
        written_ = self._written_frames()
        if self._cap_zero_row is not None:
            # C2a (Codex PR-c1 impl rounds 1-3 P2-2): after the transmit and the collection -- the send's verdict and
            # every frame written whole this tick (none, a wait frame, a DISARM a failing collection wrote, ...)
            row_, self._cap_zero_row = self._cap_zero_row, None
            row_["sent"] = f"{rec.branch}:{rec.reason}" if rec.reason else str(rec.branch or "none")
            row_["written"] = [k for k, _v in written_]
            self._emit(row_)
        if core.real_transport_core():
            # 8.1 follow-up 2 (docs/plans/2026-12-08-motion-hold-diagnostics.md D2-D3): after the send, as cap_zero
            self._motion_hold_tick(t, rec, written_)
            self._held_side_tick(t)
            self._blocked_rows_tick()
        self._loaded_stop_tick(now_ns, t, rec, written_)
        # a wait first met at the send too, not one the lift went on in
        held_ = bool(self._stale_read or self._stale_wait is not None) and rec.branch != "auto"
        core.lift_stale_tick(t, held_)
        if self._lift_back is not None:
            self._lift_back["held"] = held_
        rec.phase, rec.permit = core.ms.phase, permit.state
        rec.steer = self._steer_row(t)
        rec.mark("after")
        rec.parts_ms = rec.slow_parts(PARTS_TICK_S)
        if rec.parts_ms is not None:
            rec.parts_ms["cpu"] = round((time.thread_time_ns() - cpu_) / 1e6, 2)
        self.records.append(rec)
        self.record(rec)
        n_results = len(self.session.results)
        if self.placement is not None:
            try:
                self.placement.tick(self, self._t(now_ns))
            except Exception as err:  # noqa: BLE001 -- what the map shows is no reason to stop the truck
                self._emit({"t": "placement_error", "error": f"{type(err).__name__}: {err}"[:300]})
        view_ = self._case_a_view_now()
        view_key = None if view_ is None else (view_["mission_id"], view_["adopted_s"], view_["replanned_since"])
        if getattr(self.link.a.config, "real_requests", False) and (self.link.state_due(now_ns / 1e9)
                                                                     or n_results != self._status_results
                                                                     or view_key != self._view_sent):
            # a mission result collected this tick goes out on this tick's status: the next tick may already close
            # the session, and its final verdict must follow the result (Codex PR-c2 impl round 1 P2-6). Refusal
            # bundle 2 (plan 4): so does a changed case-A view -- put on the channel before the mission's first moving
            # DRIVE (publish order only; the screen's arrival is not a start condition)
            self._status_results = n_results
            try:
                self.channels.put(None, self.real_status(now_ns))  # 5c-1: the console's real fields (design 5)
                out_ns, n_ = int(self.clock()), self._reverse_notice  # one time for the record, the notice and its limit
                if view_key != self._view_sent and view_ is not None:
                    self._emit({"t": "case_a_view_published", "mission_id": view_["mission_id"], "mono_ns": out_ns})
                    if n_ is not None and n_[0] == view_["mission_id"] and n_[1] is None:
                        n_[1] = out_ns
                self._view_sent = view_key
                h_ = self._rate_hold
                if h_ is not None and not h_[2] and out_ns - h_[1] <= RATE_HOLD_S * 1e9 \
                        and self._arm_hold_reason(now_ns) == "reverse_notice_unpublished":
                    self._rate_hold = (h_[0], h_[1], True)  # out in time, the rest met: only its own seconds are left
            except Exception:  # noqa: BLE001 -- a status the console misses is not a reason to stop
                pass
        rec.mark("shown")
        whole_ = rec.slow_parts(PARTS_TICK_S)
        if whole_ is not None:  # what came after the cycle's own row: the map's places and the console's status
            self._emit({"t": "tick_shown", "tick": rec.t, "ms": whole_["shown"]})
        rec.marks.clear()
        return rec

    def _rate_hold_step(self, now_ns: int, t: float, ms) -> bool:
        """D3 (lead 2026-12-10): whether this tick's ARM is held for the clock-rate verdict. The hold is bound to the
        mission from its first tick until its ARM is asked (a tick where another wait keeps the ARM back does not
        restart it) and its deadline is judged before a verdict may release it (impl r2 P2-3). While it holds, the work
        clocks stand still (impl r2 P2-1) and the host's lift ramp does not step (``ramp_hold``, impl r2 P2-2)."""
        cmds, permit = self.core.commands, self.permit
        pending = (((self.rate is not None and self.rate.strict) or self.handover is not None
                    or self._reverse_notice is not None)
                   and cmds.status == "running"
                   and cmds.adopted_id == cmds.mission_id and ms.phase == "approach"
                   and self.adopted_for != cmds.mission_id and permit.state == ra.OFF)
        hold = self._rate_hold
        if hold is not None and (not pending or hold[0] != cmds.mission_id):
            self._rate_hold = hold = None
            w = self._rate_wait
            if w is not None and w[1] is None and cmds.waits and cmds.waits[-1] is w:
                cmds.end_wait(t)  # a hold that ends without its ARM gives the clocks back
            self._rate_wait = None
        if hold is None and pending and self._arm_hold_reason(now_ns) is not None:
            self._rate_hold = hold = (cmds.mission_id, int(now_ns), False)
        if hold is None:
            return False
        why = self._arm_hold_reason(now_ns)
        if not hold[2] and now_ns - hold[1] > RATE_HOLD_S * 1e9:
            self._rate_hold = None
            # closes the hold's wait too; the reason is the hold's own (the clock rate first, then the hand-over)
            cmds.terminate("cancelled", t, why or "clock_rate_unverified")
            self._rate_wait = None
            return True
        if why is None:
            # verified (or out of range: the ARM's readiness latches it) within the deadline: released, the deadline no
            # longer counts while another wait keeps the ARM back
            self._rate_hold = (hold[0], hold[1], True)
            return False
        # a reversing approach already on the channel has only its own seconds left: the limit, for what may never come,
        # was kept. Otherwise it counts (again: a boot change took the verdict back)
        shown = why == "reverse_notice_unpublished" and self._reverse_notice[1] is not None
        if hold[2] != shown:
            self._rate_hold = hold = (hold[0], hold[1], shown)
        if not (cmds.waits and cmds.waits[-1][1] is None):
            cmds.begin_wait(t)
            self._rate_wait = cmds.waits[-1]
        return True

    def _start_failed(self, now_ns: int, t: float, why: str) -> None:
        """Row 10: a passing failure of this mission's start, no ARM byte out: tried again standing. From the first one
        on the ARM's wait is open, so the work clock stands still, and the lift ramp does not step (``ramp_hold``)."""
        cmds, r = self.core.commands, self._start_retry
        if r is None or r["mission_id"] != cmds.mission_id:
            self._start_retry = r = {"mission_id": cmds.mission_id, "since_ns": int(now_ns), "why": None, "tries": 0}
            self.warn(t, "arm_retry", {"why": why, "limit_s": START_RETRY_S})
        self.permit.hold_mission()  # any latch from here ends it, a STOP's own included
        if not (cmds.waits and cmds.waits[-1][1] is None):
            cmds.begin_wait(t)
            self._arm_wait = cmds.waits[-1]
        r["tries"] += 1
        if why != r["why"]:
            self._emit({"t": "arm_retry", "event": "start" if r["why"] is None else "again", "time": float(t), **r,
                        "why": why})
            r["why"] = why

    def _start_retry_tick(self, now_ns: int, t: float) -> str | None:
        """Each tick before the ARM is asked: the retry is over once armed or its mission gone; its limit, also while
        another wait keeps the ARM back, gives the last reason the mission ends for."""
        cmds, r = self.core.commands, self._start_retry
        if r is None:
            return None
        if self._rate_hold is not None and self._arm_hold_reason(now_ns) in ("clock_rate_unverified",
                                                                             "handover_unconfirmed"):
            r["since_ns"] = int(now_ns)  # the clock rate's (or the hand-over's) hold keeps the ARM, on its own limit
        if self._awaits_scans() or self._scans_silent(t):
            r["since_ns"] = int(now_ns)
        armed = self.permit.state in (ra.READY, ra.DRIVING)
        gone = cmds.status != "running" or cmds.mission_id != r["mission_id"]
        late = self.permit.state == ra.OFF and now_ns - r["since_ns"] > START_RETRY_S * 1e9
        if not (armed or gone or late):
            return None
        self._start_retry = None
        self._emit({"t": "arm_retry", "event": "end", "time": float(t), "mission_id": r["mission_id"],
                    "why": "armed" if armed else "mission_gone" if gone else r["why"], "tries": r["tries"],
                    "length_s": (int(now_ns) - r["since_ns"]) / 1e9})
        return r["why"] if late and not (armed or gone) else None

    def _arm_hold_reason(self, now_ns: int) -> str | None:
        """What holds a submitted mission's ARM: the clock-rate verdict (D3), then the hub's hand-over stand, then the
        notice of an approach that backs up."""
        notice = self._reverse_notice_on(now_ns)  # read first: its seconds run beside the others'
        if self.rate is not None and self.rate.strict and self.rate.waiting():
            return "clock_rate_unverified"
        if self.handover is not None and self.handover.motion_hold(int(now_ns)) is not None:
            return "handover_unconfirmed"
        if notice:
            return "reverse_notice_unpublished"  # as an end: the view never went out within the hold's limit
        return None

    def _rate_latch(self, now_ns: int) -> None:
        """plan D3 (Codex plan r1 P2-2): a rate found out of range in this tick's receive takes the authorization away
        before the permit's tick -- in STOP_PENDING there may be no new frame for the readiness to judge before the
        stop's own confirmation. Called on both the receive's normal and failed paths (impl r1 P2-3)."""
        if not self._rate_out_edge:
            return
        self._rate_out_edge = False
        permit = self.permit
        if permit.state in (ra.ARMING, ra.READY, ra.DRIVING, ra.STOP_PENDING, ra.REARMING):
            self._emit({"t": "cause", "ns": int(now_ns), "why": "link:clock_rate", "where": "rate"})
            self._cause = (int(now_ns), "link:clock_rate")
            self._bind_permit(now_ns)
            try:
                permit.latch(now_ns, "link:clock_rate")
            except Exception:  # noqa: BLE001 -- its DISARM is queued before anything that can fail
                pass

    def _head(self, now_ns: int, t: float, interval, rec: TickRecord) -> None:
        core, permit, host = self.core, self.permit, self.host
        if core.slam is not None:
            core.slam["stop_now"] = False  # nothing this tick stands before the stand is judged again (receive may fail)
        self._odom_broken, self._wheel_stuck, self._carried, self._board_late = False, 0, None, None
        core.state.pop("motion_hold", None)  # a hold is this tick's only (round 3 P2-2)
        self._apply_bypass(now_ns)  # 5c-1: the session's bypass for every judgement of this tick
        try:
            self.transport.receive(host, now_ns, limit=MAX_STATES_PER_TICK)
            rec.mark("receive")
        except Exception as exc:  # noqa: BLE001 -- RX failing: the permit still retries its DISARM and judges its deadline
            self._odometry_head(now_ns, t)  # the STATEs taken before the failure count (a break among them locks)
            self._rate_latch(now_ns)  # a rate found out of range before the failure still comes first (impl r1 P2-3)
            host.tick(now_ns)
            self._bind_permit(now_ns)
            permit.tick(now_ns)
            rec.branch, rec.reason = "emergency", f"receive:{type(exc).__name__}:{exc}"
            self._emergency(now_ns, rec.reason)
            return
        self._hil_watch()  # 7r plan 3: the round follows every loss and boot change as the receive shows it
        self._rate_latch(now_ns)
        if host.disconnects != self._disconnects:
            # a device loss (a same-boot reconnect included): the queue, the samples and the stand go with it
            self._disconnects = host.disconnects
            if self.operator_start is not None:
                self.operator_start.void("link_lost")  # 5c-1: a check given before a device loss does not count
            self.samples.clear()
            self._odom_broken = True
            self.odom_gen += 1
            self._odom_good = False
            self._end_still()
            self.stand_since_ns = None
        if self.operating and self.scan_events is not None and self.fatal_source is None:
            # U3a (Codex U3 split round 1 P1-2): the scan source's events before any install this tick -- a boundary
            # throws the layer's evidence away before an older result could be installed
            try:
                self.scan_events(now_ns)
            except Exception as exc:  # noqa: BLE001 -- a source's error ends the run (the run reads fatal_source)
                self.mark_fatal(f"scan:{type(exc).__name__}:{exc}", exc)
        moved = self._carried is not None and self._carried["moved_m"] > self._carried["limit_m"] and not self._odom_broken
        if moved and not self._keep_for_person(now_ns, "moved_in_silence"):
            moved, self._odom_broken, self._odom_good = False, True, False  # nothing to keep: a break, as before
            self.odom_gen += 1
        self._odometry_head(now_ns, t)  # before any early return: a break's lock is never skipped (round 2 P1-3)
        self._sync_relocalization(now_ns, t)  # 5c-2 (6, 1): a reboot's or a break's generation
        if self.scan_feed is not None and self.fatal_source is None:
            try:
                self.scan_feed(now_ns)  # 6a-2b (design 10.1): after the STATE, the reboot and the odometry
            except Exception as exc:  # noqa: BLE001 -- a source's error ends the run (the run reads fatal_source)
                self.mark_fatal(f"scan:{type(exc).__name__}:{exc}", exc)
        if self.fatal_source is not None:
            rec.branch, rec.reason = "emergency", f"source_fatal:{self.fatal_source}"
            self._emergency(now_ns, rec.reason)
            return
        stuck = self._cut_stuck_write(now_ns)
        if stuck:
            # the host's and the permit's ticks still run (its DISARM asked again on the new link, its deadline kept)
            host.tick(now_ns)
            self._bind_permit(now_ns)
            permit.tick(now_ns)
            permit.link_reset(now_ns)
            rec.branch, rec.reason = "emergency", stuck
            self._emergency(now_ns, stuck)
            return
        if moved:
            rec.branch, rec.reason = "emergency", "moved_in_silence"
            return
        if self._board_late is not None and not self._odom_broken and permit.state in (ra.READY, ra.DRIVING):
            rec.branch, rec.reason = "emergency", BOARD_LATE
            self._emergency(now_ns, BOARD_LATE)
            return
        if self._odom_broken and permit.state in (ra.ARMING, ra.READY, ra.DRIVING, ra.STOP_PENDING, ra.REARMING):
            # S10-A does not drive across a broken odometry; a wheel that did not turn under its duty (or whose encoder
            # stopped: the board cannot tell them apart) is named in the end (lead 2026-12-23)
            side = "".join(n for n, bit in (("l", FaultFlag.ENCODER_STUCK_L), ("r", FaultFlag.ENCODER_STUCK_R))
                           if self._wheel_stuck & int(bit))
            rec.branch = "emergency"
            rec.reason = "odometry_break" + (f":wheel_stuck_{side}" if side else "")
            self._emergency(now_ns, rec.reason)
            return
        host.tick(now_ns)
        self._bind_permit(now_ns)
        permit.may_rearm = lambda: self._may_rearm(now_ns)
        permit.tick(now_ns)
        self._let_go_seen(now_ns, t)
        self._standing_fault(now_ns)
        if self.parent_read_gate is not None:
            # a frame may be read in this process only with the DISARMED seen (``armed`` stays on after a latch until
            # then; Codex GIL round 2 P2-2) and no mission. Once seen, the stand's periodic DISARM (the reference's
            # refresh, answered a tick later) does not shut it again (round 3 P2-1)
            if permit.state not in (ra.OFF, ra.LATCHED):
                self._latch_disarm_seen = False
            elif not permit.armed:
                self._latch_disarm_seen = True
            self.parent_read_gate.publish(
                core.commands.status not in self.MISSION_ACTIVE
                and (permit.state == ra.OFF or (permit.state == ra.LATCHED and self._latch_disarm_seen)))
        if self._s10_stopping and permit.state == ra.LATCHED:
            # the control stop confirmed and DISARMED seen (or the DISARM after a failure): the arbiter STOPPED with
            # the permit, so only a rearm in STOPPED goes on (design 4 5)
            self._s10_stopping = False
            if self.link.a.mode != "STOPPED":
                self.link.a.stop(now_ns / 1e9, permit.reason or "s10_stopped")
        self.book.settle(now_ns)
        q = self._measured_steering()
        self.book.publish(core.state, core.slam, now_ns, (0.0 if q is None else q,))
        # 6a (design 2): a STATE read after the tick's start counts as received at it for this evaluation
        samples_ = [smp if smp.host_ns <= now_ns else Sample(int(now_ns), smp.state) for smp in self.samples]
        reading = encoder_speed(samples_, now_ns, self.params, self.steering_ok, self._speed_delay_s(),
                                # the transport's PairClock: the receipt age as real time (hostclock, v3)
                                elapsed_scale=ELAPSED_SCALE if getattr(self.delay_bound, "raw_of", None) is not None
                                else 1.0)
        self.speed = reading.speed
        self._speed_now = True
        still = self._still(now_ns)
        if self.recognition is not None:
            self._rec_boundary()  # round 1 P2-5
            self._handoff_guard(now_ns)  # before the commit: a C result never lands on a moved handoff
            self.recognition.tick(self._rec_view(now_ns), self._still_serial if still else None)
            self._b_handoff_tick(now_ns)  # 10b-2: the B end's in-memory handoff once DISARM and hold allow
            self._c_retry_tick(now_ns)  # 10b-3b-3: the C retry record -- issue, guard, bind and register again
            self._relook_tick(now_ns)  # 2026-12-22 c-relook: a C not read is looked at again by the loop itself
        if not still and self.operator_start is not None:
            self.operator_start.void("moved")  # 5c-1: a check given before the truck moved does not count
        if self.operator_start is not None and self._d5_confirm_required() and self._d5_disturbed():
            # U3b-2 (Codex rounds 1-2 P1): the truck moved between the submit that used the D5 confirmation and the
            # first ARM written (an ARM queued and not yet out included) -- what the eyes cleared no longer holds;
            # the mission ends (a new check, a new submit)
            self.operator_start.used, self._d5_base, self._d5_used_span = None, None, None
            core.commands.terminate("cancelled", t, "operator_start_moved")
        if core.slam is not None:
            core.slam["stop_now"] = still
            core.slam["still_since"] = None if self.still_since_ns is None else self._t(self.still_since_ns)
        # the watches (design 3): the start interval, the absolute wheel cap
        if interval is not None:
            # the start interval (design 3): three in a row over ``SLOW_START_S``, or one over ``LATE_START_S`` (Codex 4c impl P1-11), or the
            # tick before was as late itself
            self.slow_starts = self.slow_starts + 1 if interval > SLOW_START_S else 0
            late_, self._sent_late = interval > LATE_START_S or self._sent_late, False
            self._lift_seen, self._lift_was = self._measured_lift(), self._lift_seen
            slow_ = self._slow_start(now_ns, t) if late_ or self.slow_starts >= SLOW_STARTS else None
            if slow_ is not None:
                rec.branch, rec.reason = "emergency", slow_
                self._emergency(now_ns, slow_)
                return
        if reading.wheel_mps is not None and permit.armed:
            cap = self.max_speed_mps * 1.5 * self.params.turn_factor
            if max(abs(v) + e for v, e in zip(reading.wheel_mps, reading.wheel_err)) > cap:
                rec.branch, rec.reason = "emergency", "overspeed"
                self._emergency(now_ns, "overspeed")
                return
        s = host.state
        if self.imu_watch is not None and not self._bypassed("imu"):
            self._imu_read_ns = self._pull_imu()  # up to the clock read now, not the tick's start (round 3 P2-3)
            if self.fatal_source is not None:
                rec.branch, rec.reason = "emergency", f"source_fatal:{self.fatal_source}"  # 6a-2b: SourceFatal
                self._emergency(now_ns, rec.reason)
                return
            if self.imu_off is not None and permit.state in (ra.READY, ra.DRIVING) and not self.imu_watch.armed \
                    and self.still_since_ns is not None and not (self.imu_backlog or self.imu_gen_unknown):
                base_, why_ = self.imu_watch.baseline(self.still_since_ns)  # the samples are back: watched from this stand on
                if why_ is None:
                    self._imu_watch_arm(now_ns, base_)
            if permit.state in (ra.OFF, ra.LATCHED):
                self.imu_watch.disarm()
            elif permit.state in (ra.ARMING, ra.READY, ra.DRIVING, ra.STOP_PENDING):
                # judged first: samples taken while the ARM was unanswered still meet the ARMING rule on the tick
                # the permit turned READY (5b round 7 P2-1); then the tilt hold rules
                trip_ = self.imu_watch.judge(now_ns)
                why_ = None if trip_ is None else self._imu_trip_reason(trip_, now_ns)
                if why_ == "imu_late" and permit.state == ra.ARMING and not (permit.arm_written or permit.rearming):
                    why_ = None  # not a byte of the ARM is out: the send gate takes it back, the start is tried again (row 10)
                if why_ is not None:
                    # design 4: a lost watch or a tilt is ①
                    rec.branch, rec.reason = "emergency", why_
                    self._emergency(now_ns, rec.reason)
                    return
                if permit.state != ra.ARMING:
                    # the ARM answered: samples taken up to this tick's read meet the ARMING rule (by their own time,
                    # at the head or the first byte), later ones the tilt hold -- conservative: READY came no later
                    self.imu_watch.settled(self._imu_read_ns)
        if self._watch_trip is not None:
            trip, self._watch_trip = self._watch_trip, None
            why_ = self._wheels_stand_why(now_ns, t) if trip == WHEELS_STAND else f"watch:{trip}"
            kept_ = why_ == WHEELS_STAND and self._keep_wheels_stand(now_ns)
            if why_ != WHEELS_STAND or kept_ or permit.state != ra.REARMING:  # else it was let go of already: arming anew for both
                rec.branch, rec.reason = "emergency", why_
                if not kept_:
                    self._emergency(now_ns, rec.reason)
                return
        trip, self._axis_trip = self._axis_trip, None
        if trip == "steer" and not self._axis_turned:
            trip = self._axis_slipped(now_ns)
        self._axis_turned = False
        if trip is not None:
            rec.branch, rec.reason = "emergency", f"wait_axis_moved:{trip}"  # 6a (design 2, A'): not bypassable
            self._emergency(now_ns, rec.reason)
            return
        # a STATE read after the tick's start is taken as received at it for the tick's own evaluations (6a design 2)
        feedback = None if s is None or not self.samples else Feedback(
            stamp_mono=min(self.samples[-1].host_ns, now_ns) / 1e9, rear_axle_speed_mps=float(self.speed.signed_mps),
            lift_m=self._measured_lift(), steering_rad=abs(float(s.steering_rad)), odom_xy=self.odom_pose[:2])
        # 6a impl round 6: a failed collection's restart need comes first (the cargo state after it is half-reset)
        refusal = ("not_ready:collect_failed" if self.session.collect_failed is not None else None) \
            or core.cargo.submit_refusal() or self._submit_refusal(now_ns)
        self.serial = self.link.emergency(now_ns / 1e9)  # the emergency batch first (its serial: the send's reference)
        self._submit_rear = None
        self._stop_kind, self._cmd_records = self.session.tick_start(
            t, now_ns / 1e9, feedback, {"submit_refusal": refusal, "clear_for_submit": True,
                                        "localization_ok": True, "start_blocked": self._start_blocked()}, collect=lambda: self._collect(now_ns, t, rec),
            submit_check=(lambda q: self._operating_submit_refusal(q, now_ns)) if self.operating else None,
            submit_first=None if self.recognition is None else self._recognition_submit_refusal,
            submit_own=self._relook_submit_ready if self._relook_open() else None)
        self._submit_warnings(t)  # refusal bundle 2 (plan 2.1): on the mission the apply accepted
        if self._stop_kind != "none" and core.commands.status == "accepted":
            # a stop (the operator lost included) ends a preparation in ``commands.apply``; one still waiting for its
            # planning map ends here the same way, before its pose is read or its SLAM wait goes on (Codex 2026-12-17)
            core.commands.terminate("failed", t, "prepare:stopped" if self._stop_kind == "preempt" else "prepare:paused")
        self._sync_relocalization(now_ns, t)  # 5c-2 (6, 1): after the batch's requests and the end's collection
        if self.fatal_source is not None:
            # 6a-2b (design 10.5): a source call made by the console's requests (relocalize, request_processed); the
            # tick's requests are answered once (design 10.6)
            rec.branch, rec.reason = "emergency", f"source_fatal:{self.fatal_source}"
            self._emergency(now_ns, rec.reason)
            self._settle_exception(now_ns, t, rec.reason)
            return
        a = self.link.a
        if self._console_disarm:
            self._console_disarm = False
            rec.branch, rec.reason = "emergency", "console_disarm"
            self._emergency(now_ns, "console_disarm")
            return
        # while an authority lasts (arming to the S10 stop; a latched permit retries its own DISARM, design 4 7):
        # STOPPED or the lease gone in any arbiter mode -- PAUSED after S10's end included -- is ①
        if permit.state in (ra.ARMING, ra.READY, ra.DRIVING, ra.STOP_PENDING, ra.DISARMING, ra.REARMING):
            if a.mode == "STOPPED":
                why_ = "operator_lost" if getattr(a, "stopped_for", None) == "operator_lost" else "stop"
                rec.branch, rec.reason = "emergency", why_
                self._emergency(now_ns, why_)
            elif a.lease is None and a.operator_wait is None:
                rec.branch, rec.reason = "emergency", "lease_lost"
                self._emergency(now_ns, "lease_lost")

    IMU_BATCH = 64  # the most samples taken from the source per read (its contract: non-blocking, ascending)

    def _own_gap(self, trip: str, now_ns: int) -> bool:
        """The samples are missing because this program stood still itself since the tick began: a late tick, after which the
        board has let go and the mission arms anew on a baseline of its own (HIL 2026-12-27). The source's new generation counts
        too: it opens one after 0.1 s without a sample. A tilt, a move and samples missing as the tick began are none."""
        w = self.imu_watch
        return trip in ("watch_imu_gap", "watch_imu_stale") and w.lost_from_ns is not None \
            and now_ns - w.lost_from_ns <= w.cfg.gap_max_s * 1e9 and (int(self.clock()) - now_ns) / 1e9 > LATE_TICK_S

    def _imu_trip_reason(self, trip: str, now_ns: int, prefix: str = "") -> str:
        """What a trip of the tilt watch is called. Samples that only do not come, from a camera that is still there, are no
        tilt: the truck stands, and goes on with a baseline of its own or, past ``IMU_WAIT_S``, without the watch."""
        if self._own_gap(trip, now_ns):
            return "tick_late"
        late = trip in ("watch_imu_gap", "watch_imu_stale") and not getattr(self.imu_source, "gone", False)
        return "imu_late" if late else f"{prefix}watch:{trip}"

    def _pull_imu(self, upto_ns: int | None = None) -> int:
        """The source's samples taken up to ``upto_ns`` (the clock read just before, by default) into the IMU watch,
        in acquisition order (design 4: later ones stay in the source for the next read); a failing source gives
        none this time (the watch's stale and gap judgements take it). Returns the instant used.

        A sample is ``(stamp, accel)`` (a point, no generation: the 5b contract) or ``(gen, lo, hi, accel)`` (PR 7
        design 5: an acquisition interval and its producer generation). A source with ``generation()`` is asked for
        its current generation after a read that did not stop at its cap, so a restart reaches the watch with no new
        sample (design 5, Codex round 5 P2); after a capped read the older samples still waiting come first. The
        generation is asked even when the samples could not be read; when it cannot be asked, ``imu_gen_unknown``
        holds the ARM and every moving DRIVE until a read can (Codex 7b round 1 P1-1). A source that stops a read at
        its own cost cap (``last_read_capped``, raw items counted) is a capped read too (round 1 P2)."""
        upto = int(self.clock()) if upto_ns is None else int(upto_ns)
        self.imu_backlog = False
        self.imu_gen_unknown = False
        try:
            batch = list(self.imu_source.samples(upto, self.IMU_BATCH))[: self.IMU_BATCH]
        except Exception:  # noqa: BLE001
            batch = []  # no samples this time (the watch's stale and gap judgements take it)
        else:
            # 6a-2b (design 10.7-10.8): a read that reached the per-call cap may have left samples up to ``upto``
            self.imu_backlog = (len(batch) >= self.IMU_BATCH
                                or getattr(self.imu_source, "last_read_capped", False) is True)
        good = []
        for item in batch:
            gen, lo, hi, accel = _imu_item(item)
            if hi is None:
                # host ns are integers: anything else is that sample's fault only, kept at full precision otherwise
                # (design 4; 5b rounds 4-5 P2)
                self.imu_watch.counts["not_finite"] += 1
                continue
            good.append((gen, lo, hi, accel))
        for gen, lo, hi, accel in sorted(good, key=lambda b: b[2]):
            refused = self.imu_watch.add_interval(gen, lo, hi, accel, upto)
            if self.insert_depth is not None and refused is None:  # only the samples the watch counted
                self._insert_depth_imu(lo, hi, accel)
            if self.held_heading is not None and refused is None and self.held_heading.wants:
                self.held_heading.push_accel(hi, accel)
        current = getattr(self.imu_source, "generation", None)
        if current is not None and not self.imu_backlog:
            try:
                gen = current()
            except Exception:  # noqa: BLE001 -- a SourceFatal was marked by the guard
                self.imu_gen_unknown = True
            else:
                self.imu_watch.note_generation(gen)
        return upto

    def _imu_arm_gate(self, now_ns: int, mission_id, *, not_still: bool = False):
        """Before the ARM (design 4), after the existing refusals: ("ok", baseline), ("wait", reason) within the
        mission's one deadline for the stand and the baseline to gather, or ("refuse", reason). Once the start is
        being tried again (row 10) that retry's own limit holds instead."""
        retrying = self._start_retry is not None and self._start_retry["mission_id"] == mission_id
        if self.imu_backlog or self.imu_gen_unknown:
            # samples still waiting or a generation not known: no baseline is frozen on them (Codex 7b round 1 P2)
            base, why = None, "imu_backlog" if self.imu_backlog else "imu_generation"
        else:
            base, why = (None, "not_still") if not_still else self.imu_watch.baseline(self.still_since_ns)
        if not not_still and self._imu_go_without(now_ns, why):
            return "ok", None
        if why is None:
            until = self._imu_wait_until.get(mission_id)
            # judged on the clock read now, just before the baseline is frozen -- not the tick's start (round 3 P1-2)
            if not retrying and until is not None and max(int(now_ns), int(self.clock())) >= until:
                return "refuse", "imu_wait_expired"  # ready only after the mission's one deadline (round 2 P2)
            return "ok", base
        if why in ("not_still", "imu_no_baseline", "imu_not_still", "imu_backlog", "imu_generation"):
            until = self._imu_wait_until.setdefault(
                mission_id, int(now_ns) + int(self.imu_watch.cfg.baseline_wait_s * 1e9))
            if retrying or int(now_ns) < until:
                return "wait", why
        return "refuse", why

    def _imu_go_without(self, now_ns: int, why: str | None) -> bool:
        """Standing for a baseline whose samples do not come: past ``IMU_WAIT_S`` the truck goes without the tilt watch.
        Once gone so, or with a source that gives nothing more, the usual short wait is enough."""
        mid = self.core.commands.mission_id
        if why not in IMU_ABSENT:
            self._imu_absent = None
            return False
        if self._imu_absent is None or self._imu_absent[0] != mid:
            self._imu_absent = (mid, int(now_ns))
        short = self.imu_off is not None or getattr(self.imu_source, "stopped", None) is not None
        if now_ns - self._imu_absent[1] < (self.imu_watch.cfg.baseline_wait_s if short else IMU_WAIT_S) * 1e9:
            return False
        t = self._t(now_ns)
        if self.imu_off is None:
            self._emit({"t": "imu_watch", "event": "off", "ns": int(now_ns), "why": why})
        self.imu_off, self._imu_absent = why, None
        self.imu_watch.disarm()  # what it was let go for (``watch_imu_stale``) would hold the new ARM back
        self.warn(t, "imu_watch_off", {"why": why}, key=mid)
        return True

    def _imu_watch_arm(self, now_ns: int, base) -> None:
        self.imu_watch.arm(base)
        if self.imu_off is not None:
            self._emit({"t": "imu_watch", "event": "on", "ns": int(now_ns), "why": self.imu_off})
            self.imu_off = None

    _scans_away = None  # {mission_id, since_s, last_s}: the mission waits for new scans (docs/plans/2026-12-29-new-scans.md)
    NEW_SCANS = "wait:new_scans"
    SCANS_SILENT_S = 1.0  # as the page's: no scan for so long

    def _awaits_scans(self) -> bool:
        a, cmds = self._scans_away, self.core.commands
        return (a is not None and a["mission_id"] == cmds.mission_id and cmds.status in ("accepted", "preparing", "running")
                and self.permit.state in (ra.OFF, ra.REARMING))

    def _scans_silent(self, t: float) -> bool:
        if self.real_layer is None:
            return False
        newest = max(self.real_layer.last_beam_s.values(), default=None)
        return newest is None or t - newest >= self.SCANS_SILENT_S

    def _scans_back(self, now_ns: int, t: float) -> bool:
        """What was seen after the break is in: its own map, and the pose of a scan of it."""
        last, newest = self._scans_away["last_s"], self.real_layer.installed_newest_s()
        if not self.real_layer.ok(t) or newest is None or newest <= last:
            return False
        return not self._epoch_mode or self._bypassed("slam") or (
            self._fresh_ns is not None and self._t(self._fresh_ns) > last and not self._stale_now(now_ns, t))

    def _scans_broke(self, t: float, why: str) -> None:
        """The scans' stream broke, was lost or its map came too late, and the truck stands disarmed: the mission waits for
        the new map and pose and goes on by itself, however long. A map process that died is no such break."""
        self.real_layer.end_taken()
        a, mid = self._scans_away, self.core.commands.mission_id
        if a is None or a["mission_id"] != mid:
            a = self._scans_away = {"mission_id": mid, "since_s": float(t), "last_s": float(t)}
            self.warn(t, "waits_for_scans", {"why": why, "phase": self.core.ms.phase}, key=float(t))
        a["last_s"] = float(t)
        if self._slow_hold is not None:
            self._slow_hold["why_held"] = "new_scans"

    def _stand_for_scans(self, now_ns: int, why: str) -> bool:
        """The same as it drives (the lead, 2026-12-29): the truck disarms and stands with its mission and its load."""
        permit = self.permit
        if why not in SCANS_AWAY or self.real_layer is None or not self._may_rearm(now_ns) or permit.state not in (ra.READY, ra.DRIVING, ra.REARMING) \
                and not (permit.state == ra.ARMING and (permit.rearming or permit.arm_written)):
            return False
        t = self._t(now_ns)
        if permit.state != ra.REARMING:
            if self._cause is None:
                self._cause = (int(now_ns), why)
            self._mark_stop()
            self._bind_permit(now_ns)
            permit.let_go(now_ns, why)
            self._let_go_seen(now_ns, t)
        if permit.state == ra.REARMING:
            self._scans_broke(t, why)
        return True

    def _scans_tick(self, now_ns: int, t: float) -> None:
        """Every tick: a break before the ARM is taken (nothing is armed, nothing moves: what was asked on the old map goes),
        and the wait ends once what was seen after the break is in."""
        cmds = self.core.commands
        if cmds.status in ("accepted", "preparing", "running") and self.permit.state == ra.OFF:
            end = self.real_layer.watchdog(t)
            if end in SCANS_AWAY:
                if cmds.status != "running":
                    self.core.abandon_jobs(t)
                    self.core.prepare_attempts = 0  # broken off for it, no input that changed
                self._scans_broke(t, end)
        if self._scans_away is None:
            return
        if not self._awaits_scans():
            self._scans_away = None
        elif self._scans_back(now_ns, t):
            self._scans_away = self._start_since = None
            if self._slow_hold is not None:  # their time is counted from here
                self._slow_hold.update(ns=int(now_ns), why_held="new_pose")

    def _before_arm(self) -> bool:
        """A mission the permit does not collect yet: accepted or preparing, or adopted and running with the permit
        still off before its ARM (``AutoPermit`` collects from ``adopted()`` on)."""
        cmds = self.core.commands
        if cmds.status in ("accepted", "preparing"):
            return True
        return (cmds.status == "running" and self.permit.state == ra.OFF and self.adopted_for != cmds.mission_id)

    def _odometry_head(self, now_ns: int, t: float) -> None:
        """The odometry's part of the head, whatever follows: the continuity, the layer's reset on a break, the path
        driven and the installs, and the relocalization lock of a reboot or a same-boot break."""
        core = self.core
        # continuous: no break this tick and a good STATE since the last one (an empty tick does not mend a break,
        # Codex 5a impl round 3 P2-2)
        self.odom_continuous = bool(self.samples) and not self._odom_broken and self._odom_good and self._carried is None \
            and now_ns - int(self.samples[-1].host_ns) <= SILENCE_NS
        if self.real_layer is not None:
            if self._odom_broken:
                self._reset_layer(now_ns)  # a same-boot break: the layer starts again (design 1.1, round 6 P1-3)
            # the path driven since the last tick off the verified distance, then the installs (whose own travel
            # since their request replaces it) -- Codex 5a impl P2-3
            self.real_layer.advance(self.odom_travel - self._travel_ticked)
            self._travel_ticked = self.odom_travel
            self.real_layer.install_ready(self._t(now_ns), self.odom_travel)
        if self._rebooted:
            # an MCU reboot (design 8 재시작): the position evidence goes too -- relocalize before any submit
            self._rebooted = False
            self._break_open = True
            core.require_relocalization(t, "mcu_reboot")
            if self.delay_bound is not None:
                self._resession = True  # the new boot's session check and delay anchors (round 2 P2-4)
        elif self._odom_broken and self._ever_continuous and not self._break_open:
            # a same-boot break (a gap, an encoder cut, an invalid steering, a device loss): the motion meanwhile
            # was not integrated, so the map pose is not trusted either (Codex 5a impl P1-3)
            self._break_open = True
            core.require_relocalization(t, "odometry_break")
        if self.odom_continuous:
            self._break_open = False
            self._ever_continuous = True
        if self._resession and self.permit.state in (ra.OFF, ra.LATCHED) \
                and getattr(self.permit, "_disarm_first_ns", None) is None:
            self._resession = False
            self.delay_bound.restart_check()
            if self.rate is not None:
                self.rate.reset()
            self.permit.restart_session(now_ns)

    def _d5_confirm_required(self) -> bool:
        """The operating run with no depth source (7e-2b on hold): D5 is the session's bypass, and the operator's
        per-pallet confirmation stands in for the eyes (plan 2.6, U3b-2)."""
        return self.operating and self.depth_source is None

    def _d5_refusal(self, msg) -> str | None:
        """Why the D5 confirmation cannot bind: the console must name the pallet and registration revision it shows
        (the server never puts its own newest revision in their place), and they must be the current registration."""
        from forklift_core.live import real_assembly as asm_

        pid, rev, serial = msg.get("pallet_id"), msg.get("targets_revision"), msg.get("register_serial")
        still = msg.get("still_serial")
        if not isinstance(pid, str) or type(rev) is not int or type(serial) is not int or type(still) is not int:
            return "operator_start_needs_registration"
        reg = self._register_region
        if reg is None:
            return "pallet_not_registered"  # no registration on this run yet
        # the registration itself (Codex U3c round 2 P2-1): its own pallet and revision -- a list moved on since
        # (a pose correction) is not what the eyes were shown
        if (rev != int(self.core.targets.revision) or serial != self._register_serial
                or reg["register_serial"] != serial or reg["targets_revision"] != rev or reg["pallet_id"] != pid):
            return "targets_changed"
        if self.still_since_ns is None or still != self._still_serial:
            return "still_changed"  # the truck moved since the six lines were ticked (Codex U3c round 2 P1)
        if asm_.s10_submit_refusal(self.core, pid) is not None:
            return "pallet_not_registered"
        if self.d5_region is None and self._d5_confirm_required():
            return "unsupported"
        return None

    def _d5_binding(self, msg) -> dict:
        """The binding of a confirmation ``_d5_refusal`` passed: the whole bypass region computed from that
        registration (plan 2.6: the region the eyes must clear is the region exempted)."""
        pid, rev = msg["pallet_id"], int(msg["targets_revision"])
        # the region computed at that registration with the check's own geometry -- the one the console showed
        # (U3c); _d5_refusal made sure the registration is this one and the list has not moved since
        region = self._register_region["region"] or []
        # 10b plan 3.3: the stage and scope come from the server's own record of the registration, never the console
        binding = {"pallet_id": pid, "targets_revision": rev, "register_serial": int(msg["register_serial"]),
                   "still_serial": int(msg["still_serial"]), "reloc_gen": self.reloc_gen,
                   "region": [float(v) for v in region]}
        if self.recognition is None:
            return binding  # round 1 P3: recognition off, the binding is as before
        o = self.recognition.origin.get(pid)
        stage = "A" if o is None or o.register_serial != int(msg["register_serial"]) else o.stage
        from forklift_core.live.real_recognition import SCOPE

        out = {**binding, "stage": stage, "scope": SCOPE[stage]}
        prev = self.core.b_preview
        if stage == "B" and prev is not None and msg.get("b_preview") == prev["hash"] and prev["pallet_id"] == pid:
            # 10b-2: the operator confirmed the refused plan shown on screen, and the area drawn with it
            out["b_preview"], out["b_preview_area"] = prev["hash"], list(prev["area"])
        if stage == "B":
            out["b_key"] = msg.get("b_key")
            # c-relook (Codex impl round 1 P2-2): the console showed and the operator confirmed the relook moves
            out["relook"] = bool(msg.get("relook") is True and self._relook_open())
            # the console showed, and the operator confirmed, that the truck looks, goes in and carries on by itself
            out["goes_on"] = bool(out["relook"] and msg.get("goes_on") is True)
        return out

    def _b_confirm_refusal(self, msg, binding) -> str | None:
        """Codex 10b-2 impl round 1 P1-2: a B confirmation names the geometry the console drew (``b_key``: hull,
        area, stand) and, if any, the preview drawn (``b_preview``); either changed since is refused."""
        got = self._b_inputs_for(binding["pallet_id"])
        if isinstance(got, str):
            return "b_inputs_unknown"  # the detail is in real_status.b_confirm.refusal
        if msg.get("b_key") != got["key"]:
            return "b_geometry_changed"
        prev = self.core.b_preview
        if msg.get("b_preview") is not None and (prev is None or msg["b_preview"] != prev["hash"]
                                                 or prev["pallet_id"] != binding["pallet_id"]
                                                 or prev.get("b_key") != got["key"]):
            return "b_preview_changed"
        return None

    def _b_inputs_for(self, pallet_id, pose=None, near=None):
        """B's plan inputs for that pallet's registered pose (the preparation's and the confirmation's), or for it at
        ``pose``, read from near with the outline ``near``."""
        core = self.core
        pal_ = core.targets.pallets.get(pallet_id)
        if pal_ is None or pal_.pose is None or self.recognition is None:
            return "pallet_not_registered"
        got = self.recognition.b_plan_inputs(
            pallet_id, core.geometry,
            core.targets.shapes.get(getattr(pal_, "kind", None),
                                    (core.geometry.pallet_depth_m, core.geometry.pallet_width_m)),
            (pal_.pose.x_m, pal_.pose.y_m, pal_.pose.yaw_rad) if pose is None else pose, START_TOL_M,
            stop_reach_m=self._b_preview_reach(),
            hull_reach_m=self._b_hull_reach(), fork_margin_m=core.B_FORK_MARGIN_M,
            clearance_m=float(getattr(core.options.planner_config, "clearance_m", 0.0)), **({} if near is None else {"near": near}))
        rl = self._relook
        reg = self.recognition.registration
        if (not isinstance(got, str) and rl is not None and rl.get("goes_on") and rl.get("pallet_id") == pallet_id
                and int(rl.get("aside") or 0) >= GO_ASIDES_NEAR and rl.get("state") != "person"
                and reg is not None and int(reg.register_serial) == int(rl["serial"])):  # this job's own way back alone
            got["farther_m"] = GO_FARTHER_M
        return got

    def _b_hull_reach(self) -> float:
        """The sweep's reach against the hull near the stand (Codex 10b-2 impl rounds 4-5 P2): at the cap plus the
        possible-motion slack, the bound a valid moving reading stays under (0.081 m/s seen at a 45 ms delay bound
        with the 0.06 cap): B is down at the low cap there (``_b_approach_cap``)."""
        return self._b_reach_at(self._b_speed_cap())

    def _b_preview_reach(self) -> float:
        """The stopping reach B's confirmed area and previews are grown by: the sweep's model at the fastest B may drive
        on its way (``_b_approach_cap``) plus the possible-motion slack (Codex 10b-2 impl round 3 P2)."""
        return self._b_reach_at(self.max_speed_mps)

    def _b_reach_at(self, cap_mps: float) -> float:
        from forklift_core.planning import b_approach as ba

        return ba.sweep_reach(self.core.geometry.unloaded_footprint,
                              speed_mps=self._b_read_at(cap_mps), **self._b_stop_model())

    def _c_confirm_status(self):
        """real_status.c_confirm: the newest registration's frozen C region and its nominal budget and warnings, for
        the confirmation's text (the rectangle itself is ``register_region.region``)."""
        reg, rec_ = self._register_region, self.recognition
        if rec_ is None or reg is None or rec_.registration is None:
            return None
        r = rec_.registration
        o = rec_.origin.get(reg["pallet_id"])
        if (o is None or o.stage != "C" or o.register_serial != reg["register_serial"] or r.stage != "C"
                or r.register_serial != reg["register_serial"] or "c_region" not in r.extra):
            return None
        cr_ = r.extra["c_region"]
        return {"pallet_id": reg["pallet_id"], "register_serial": reg["register_serial"], "region": list(cr_["rect"]),
                "budget": dict(cr_["budget"]), "warnings": list(cr_["warnings"]),
                "margin_m": float(cr_["raster"]["margin_m"])}

    def _b_confirm_status(self):
        """real_status.b_confirm: the geometry a B confirmation would bind, for the newest registration when it is
        a B one -- drawn by the console and named by its key."""
        reg, rec_ = self._register_region, self.recognition
        if rec_ is None or reg is None:
            return None
        o = rec_.origin.get(reg["pallet_id"])
        if o is None or o.stage != "B" or o.register_serial != reg["register_serial"]:
            return None
        # under a mission nothing can be confirmed: what was last shown stays, not worked out again at every status
        # while the truck drives (UBAI 1174183: 5 ms of a 20 ms cycle)
        kept, serial = self._b_confirm_kept, (reg["pallet_id"], reg["register_serial"])
        if self.core.commands.status in self.MISSION_ACTIVE and kept is not None and kept[0] == serial:
            return kept[1]
        self._b_confirm_kept = (serial, self._b_confirm_of(reg))
        return self._b_confirm_kept[1]

    _b_confirm_kept = None  # ((pallet, registration), its last shown)

    def _b_confirm_of(self, reg) -> dict:
        got = self._b_inputs_for(reg["pallet_id"])
        base = {"pallet_id": reg["pallet_id"], "register_serial": reg["register_serial"]}
        if isinstance(got, str):
            return {**base, "refusal": got}
        return {**base, "hull": list(got["hull"]), "area": list(got["area"]), "stand": list(got["stand"]),
                "key": got["key"], "warnings": list(got.get("warnings", [])),
                "stand_moved_back_m": float(got.get("stand_moved_back_m", 0.0)),
                # c-relook 2.2: the confirmation's scope names the relook moves the vehicle may make by itself
                **({"relook": True, "goes_on": True} if self._relook_open() else {})}

    def _d5_moved(self, lift, broken: bool = False) -> bool:
        """This odometry pose and this lift against the baseline the D5 confirmation was used at, and the range of the
        still span the confirmation was given in, from the eyes' check on (Codex U3c round 5 P2-2)."""
        if self._d5_used_span is not None and self._span_out(self._d5_used_span):
            return True
        b = self._d5_base
        x0, y0, h0 = b[1]
        x, y, h = (float(v) for v in self.odom_pose)
        if broken or math.hypot(x - x0, y - y0) > D5_STILL_M or abs(math.remainder(h - h0, math.tau)) > D5_STILL_RAD:
            return True
        return (lift is None or b[2] is None or not math.isfinite(lift)
                or abs(lift - b[2]) > float(getattr(self.port, "lift_still_m", 0.0)))

    def _d5_span(self):
        """The mission inside the eyes' span (its confirmation used, no ARM of it written), or None."""
        b = self._d5_base
        mid = self.core.commands.mission_id
        if b is None or b[0] != mid or self._d5_armed_for == mid:
            return None
        return mid

    def _d5_watch(self, lift, broken: bool) -> None:
        mid, b, fd = self._d5_span(), self._d5_base, self._first_drive
        if mid is None and b is not None and b[0] == self.core.commands.mission_id and self._moved_for != b[0] \
                and (fd is None or not fd["proven"]):
            mid = b[0]  # armed, its first move not out: read when the start is made again (``_start_over``)
        if mid is not None and self._d5_moved(lift, broken):
            self._d5_moved_for = mid

    def _d5_disturbed(self) -> bool:
        """The truck moved (odometry or lift, on any STATE since) after this mission used its D5 confirmation, and no
        ARM of it has been written yet."""
        mid = self._d5_span()
        if mid is None:
            return False
        if self._d5_moved_for == mid:
            return True
        lift = float(lift_of(self, self.samples[-1].state)) if self.samples else None
        return self._d5_moved(lift)

    def _start_shown(self, a, *, reg_why: str | None | bool = False) -> bool:
        """The start check as the console shows it: given under this lease and, on a D5 confirmation, still for the
        current registration revision and relocalization generation (Codex U3b-2 round 1 P2-3)."""
        lease = None if a.lease is None else a.lease.lease_id
        b = self.operator_start.binding
        if not self._pallet_confirm_required():
            return self.operator_start.ok(lease)
        if reg_why is False and self._rec_current():  # not judged by the caller: judged here
            reg_why = self.recognition.registration_why(self._rec_view(int(self.clock())))
        if self._rec_current() and reg_why not in (None, False):
            return False  # Codex 10b-1 round 3 P2-3: an invalid recognition registration's confirmation counts for nothing
        return b is not None and self.operator_start.ok_for(
            lease, (b.get("pallet_id"), int(self.core.targets.revision), self.reloc_gen))

    def rear_in_map(self):
        """The rear axle's pose in the map at this tick, or None while the truck's place there is not known."""
        return self._rear_now if self.core.relocalize_generation() is None else None

    def way_in_map(self):
        """The way being followed now, for the console's map: the rear axle's [x, y] (m) from its start to its end, at
        most ``WAY_POINTS`` with every change of gear kept. None without one, and while the truck's place is not known
        (the way is in the frame the truck is followed in, the map's only then). Made once for each way."""
        running = self.core.commands.status in self.MISSION_ACTIVE and self.core.commands.status not in ("accepted", "preparing")
        tracker = self.core.trackers.get(self.core.ms.phase) if running and self.rear_in_map() is not None else None
        if tracker is None:
            return None
        if self._way_shown[0] is not tracker:
            poses, gears, _ = tracker.path_arrays()
            ends = [0, *(np.flatnonzero(gears[1:-1] != gears[2:]) + 1).tolist(), len(poses) - 1][:WAY_POINTS]
            keep = np.unique(np.r_[ends, np.linspace(0, len(poses) - 1, WAY_POINTS - len(ends)).astype(int)])
            self._way_shown = (tracker, [[round(float(x), 3), round(float(y), 3)] for x, y in poses[keep, :2]])
        return self._way_shown[1]

    def rear_received(self):
        """``rear_in_map`` on the SLAM's newest correction: at a stand the tracker keeps a small change back (30 mm,
        0.5 deg) and takes it as the truck moves, which a pose registered at the stand would be off by."""
        tr = self._tracker()
        if self.rear_in_map() is None or getattr(tr, "received", None) is None:
            return self.rear_in_map()
        odom = tuple(float(v) for v in self.core.hooks.slam_odom_base())
        return rear_from_base(compose(tuple(tr.received[0]), odom), self.rear_offset_m)

    def disarmed_now(self, now_s: float) -> bool:
        """Whether the board itself says its drives are off: a truck that moves now is moved by hand."""
        st = self.host.state
        return st is not None and st.mode == Mode.DISARMED and bool(self.host.health(int(now_s * 1e9)).fresh)

    def mission_running(self) -> bool:
        return self.core.commands.status in self.MISSION_ACTIVE

    def mission_to_finish(self) -> bool:
        """A mission the run's end waits for (map placement D7): one under way -- not one a STOP paused with the forks
        free before its ARM, which nothing collects and which never goes on, nor one kept for a person without a limit."""
        cargo = self.core.cargo
        if self.core.waits_for_a_way():
            return False  # nothing begun, the forks empty: the run's time is what ends this wait (lead 2026-12-29)
        return self.mission_running() and not self.kept_for_person and not (self.core.commands.status == "paused" and cargo.relation == "free"
                                               and not cargo.pocket_entered)

    def confirmed_region(self):
        """The region the D5 confirmation used by the running mission named (the bypass check's comparison)."""
        used = None if self.operator_start is None else self.operator_start.used
        if used is None or used.get("mission_id") != self.core.commands.mission_id:
            return None
        return used.get("region")

    def _partial_is_zero(self) -> bool:
        """The frame left half written is a zero or a hold (some of its bytes are out)."""
        partial = getattr(self.transport, "partial_frame", None)
        if partial is None:
            return False
        b = next((f for f in self.book.frames if f.seq == (int(partial.seq) & 0xFFFF)), None)
        return b is not None and (b.kind in HOLDING_KINDS or (b.kind == "drive" and float(b.speed_mps) == 0.0))

    def _operating_submit_refusal(self, queued, now_ns: int) -> str | None:
        """The operating run's judgement of this batch's submit (plan 2.2, 2.4): enough run time left, the truck at
        the taped start whatever the start_pose bypass, and the submitted pallet on the approved placement. PR-c2 D4:
        on the full transport a short remainder is a warning with its numbers on a submit that passes the rest, and
        the run goes on; the insert's minimum-time waits and the absolute deadline before each write still hold."""
        judged = int(self.clock())  # the instant it is judged at, not the tick's start (Codex U3b-1 round 1 P2-3)
        left = rca.remaining_s(self.run_deadline_ns, judged)
        if left <= 0.0:
            return "run_time_short"  # the run's time passed within this tick: no new job (map placement D7)
        short = left < self.mission_time_budget_s
        if short and getattr(self.core.options, "s10_stop_at_lift", True):
            return "run_time_short"
        why = self._operating_submit_place_refusal(queued, judged)
        if why is None and short:
            self.warn(self._t(judged), "run_time_short", {"remaining_s": round(float(left), 3),
                                                          "budget_s": float(self.mission_time_budget_s)},
                      key=("submit", int(self.core.targets.revision), judged))
        return why

    def _operating_submit_place_refusal(self, queued, judged: int) -> str | None:
        """The submit's start and placement checks (``_operating_submit_refusal``), at the judgement's instant."""
        try:
            # this tick's odometry under the applied correction (the tick's own control pose comes later)
            rear = tuple(float(v) for v in self.core.hooks.slam_rear(self._t(judged)))
        except Exception:  # noqa: BLE001 -- no pose now: no submit
            rear = None
        subs_ = [c for c in queued if getattr(c, "kind", None) == "submit"]
        if (self._raised_pick() and self.recognition is not None and subs_
                and self.recognition.kind_of(subs_[0]) in ("B", "C")):
            # 17-a (Codex impl r1 P2-5): a raised pick is A's alone -- refused here, before any motion
            return "surface_unsupported:real_recognised"
        if self.recognition is not None and subs_ and self.recognition.kind_of(subs_[0]) == "B":
            # 10b-2 (plan 1.12): B at the range's b_observe_rear; placement_refusal and D5 are A's
            ref = self.recognition.b_start_rear(subs_[0].pallet_id)
            if ref is None or rear is None:
                return "b:start_unknown"
            # review 18 (lead 2026-12-08): the residual is warned after the apply (``_submit_warnings``)
            self._submit_rear = rear
            return None
        if self.recognition is not None and subs_ and self.recognition.kind_of(subs_[0]) == "C":
            # 10b-3b-2 (plan "Start guards"): C at the B end's handoff stand within D5_STILL; the tape start, the
            # placement and the D5 depth source are A's (C's own confirmation binds its region)
            ref = self._c_start_rear()
            if ref is None or rear is None:
                return "c:start_unknown"
            self._submit_rear = rear  # review 18: warned after the apply, as B
            return None
        if self.start_rear is None or rear is None:
            return "case_a:start_unknown"
        # refusal bundle 2 (plan 1.1 #3): a residual from the tape start is warned after the apply, on the mission it
        # accepted (``_submit_warnings``); the checks go on
        self._submit_rear = rear
        # on the D5 run every submit of the batch is judged on its own and the first refusal refuses the batch (Codex
        # U3b-2 round 1 P2-2: a later submit must never ride an earlier one's judgement); elsewhere the batch's first
        # submit as before (round 2 P2-2: the commands accept only the first submit of a batch)
        subs = [c for c in queued if getattr(c, "kind", None) == "submit"]
        for sub in (subs if self._d5_confirm_required() else subs[:1]):
            why = self._operating_submit_refusal_of(sub)
            if why is not None:
                return why
        return None

    def _operating_submit_refusal_of(self, sub) -> str | None:
        pallet = self.core.targets.pallets.get(getattr(sub, "pallet_id", None))
        pose = None if pallet is None or pallet.pose is None else (
            float(pallet.pose.x_m), float(pallet.pose.y_m), float(pallet.pose.yaw_rad))
        why = rca.placement_refusal(pose, self.check_pallet_pose)
        if why == "case_a:placement_unset":
            return why
        if self._raised_pick() and "d5_pocket" not in self._tick_bypass:
            # 17-a (Codex plan r1 P1-2): the real D5 check is floor-based (17-b); a raised pick runs under its bypass
            return "d5_pocket:raised_floor_based"
        # refusal bundle 2 (plan 1.3 #6): a placement outside the tolerance is warned after the apply
        # (``_submit_warnings``) and never skips the D5 checks below
        if not self._d5_confirm_required():
            return None
        # U3b-2 (plan 2.6): no depth source -- the D5 bypass is the only way, and the operator's confirmation must be
        # for this very submit's pallet and registration revision, this lease and relocalization generation
        if "d5_pocket" not in self._tick_bypass:
            return "d5_pocket:no_depth_source"
        lease = self.link.a.lease
        if self.operator_start is None or not self.operator_start.ok_for(
                None if lease is None else lease.lease_id, self._d5_key(sub)):
            return "operator_start:unconfirmed"
        return None

    def _submit_warnings(self, t: float) -> None:
        """Refusal bundle 2 (plan 2.1): the A submit's start residual and placement, recomputed after the apply for the
        mission it accepted -- its new mission id and the accepted record's request id. A refused submit warns
        nothing (its refusal is recorded); a batch not judged here (``_submit_rear`` unset) neither."""
        rear, self._submit_rear = self._submit_rear, None
        if rear is None:
            return
        acc = next((r for r in (self._cmd_records or ()) if r.get("command") == "submit" and r.get("accepted")), None)
        kind_ = self._mission_start()[0]
        if acc is None or kind_ not in ("A", "B", "C"):
            return
        extra = {} if acc.get("request_id") is None else {"request_id": acc["request_id"]}
        if kind_ in ("B", "C"):  # review 18: the residual from the mission's own start reference, nothing else
            figs = self._mission_start_figs(rear, "submit")
            if figs is not None:
                self.warn(t, "start_off_mission", {**figs, **extra})
            return
        if self._off_start(rear):
            self._warn_start(t, rear, "submit", **extra)
        pid = getattr(self.core.commands.mission, "pallet_id", None)
        pallet = self.core.targets.pallets.get(pid)
        pose = None if pallet is None or pallet.pose is None else (
            float(pallet.pose.x_m), float(pallet.pose.y_m), float(pallet.pose.yaw_rad))
        why, figs = rca.placement_check(pose, self.check_pallet_pose)
        if why == "case_a:placement":
            self.warn(t, "case_a_placement", {**figs, "pallet_id": pid, **extra}, key=pid)

    def _warn_start(self, t: float, rear, where: str, key=None, gap=None, **extra) -> None:
        """``start_off_tape`` (plan 2.1): the residual from the taped start, once per mission (the first site's
        ``where``) unless keyed (a relocalization attempt). ``gap``: (distance, yaw) as judged earlier (a write's
        judgement), else measured from ``rear`` now."""
        d, yaw = self._start_gap(rear) if gap is None else gap
        self.warn(t, "start_off_tape", {"start_m": float(d), "start_deg": float(math.degrees(yaw)),
                                        "tol_m": float(START_TOL_M), "tol_deg": float(math.degrees(START_TOL_RAD)),
                                        "where": where, **extra}, key=key)

    def _note_start(self, frame, where: str) -> None:
        """Inside the write gate (plan 1.1 #4, #5): an A residual is noted for this frame only; the warning goes out
        once the frame is written whole (``_transmit``), never from inside the judgement."""
        rear = self._rear_now
        key = (self.core.commands.mission_id, int(frame.seq) & 0xFFFF)
        if self._mission_start()[0] not in ("A", "stale"):
            figs = self._mission_start_figs(rear, where)  # review 18: B / C's residual, warned the same way
            if figs is not None:
                self._start_figs[key] = ("start_off_mission", figs)
        elif rear is not None and self._off_start(rear):
            # the figures as judged now: the frame's warning tells what its own judgement saw
            self._start_figs[key] = ("start_off_tape", (rear, where, self._start_gap(rear)))

    def _plan_start_refusal(self) -> tuple | None:
        """Plan 1.2: the operating A mission's first moving DRIVE against the adopted approach's first pose -- the
        planar distance and the body yaw (constant time); outside START_TOL the frame is refused ``not_at_plan_start``
        (the mission ends, a new submit plans from where the truck is). No pose now passes (the ARM holds it)."""
        ps, rear = self._plan_start_rear, self._rear_now
        if not self.operating or ps is None or ps[0] != self.core.commands.mission_id or rear is None:
            return None
        ref = ps[1]
        d = math.hypot(float(rear[0]) - ref[0], float(rear[1]) - ref[1])
        yaw = abs(math.atan2(math.sin(float(rear[2]) - ref[2]), math.cos(float(rear[2]) - ref[2])))
        if d <= START_TOL_M and yaw <= START_TOL_RAD:
            return None
        self._gate_figs = {"moved_m": float(d), "yaw_deg": float(math.degrees(yaw)), "tol_m": float(START_TOL_M),
                           "tol_deg": float(math.degrees(START_TOL_RAD))}
        return "not_at_plan_start", "alarm"

    def _view_unsent(self) -> bool:
        """The operating A mission's adopted path not yet put on the console's channel (``_view_sent`` names the
        mission and adoption of the last status that went out with it)."""
        if not self.operating or not getattr(self.link.a.config, "real_requests", False):
            return False
        v = self._case_a_view_now()
        return v is not None and (self._view_sent is None
                                  or tuple(self._view_sent[:2]) != (v["mission_id"], v["adopted_s"]))

    VIEW_SPACING_M = 0.05
    VIEW_MAX_POSES = 400
    REVERSE_NOTICE_S = 5.0  # the adopted approach backs up: shown this long before the ARM, which then goes by itself

    def _reverse_notice_on(self, now_ns: int) -> bool:
        """The running mission's approach reverses and its view has been on the console's channel for less than
        REVERSE_NOTICE_S, or is not there yet (lead 2026-12-17: the operator can clear the rear or cancel; no answer
        is asked)."""
        n = self._reverse_notice
        if n is None or n[0] != self.core.commands.mission_id:
            return False
        if n[1] is None and not self._view_unsent():
            n[1] = int(now_ns)
        return n[1] is None or now_ns - n[1] < self.REVERSE_NOTICE_S * 1e9

    def case_a_adopted(self, t: float, plan, check, segment) -> None:
        """Refusal bundle 2 (plan 1.2, 4): the operating A adoption passed its structural checks -- the approach's first
        pose fixed for the first moving DRIVE's recheck, a ``case_a_path`` warning when the path leaves the corridor
        or reverses on the approach, and the console's view of the adopted path (filled whether or not it breaches)."""
        mid = self.core.commands.mission_id
        p0 = plan.approach.poses[0]
        self._plan_start_rear = (mid, (float(p0[0]), float(p0[1]), float(p0[2])))
        f = check.figures
        if check.warnings:
            self.warn(t, "case_a_path", {"reasons": list(check.warnings), "stage": f["stage"],
                                         "max_off_m": float(f["max_off_m"]), "half_m": float(f["half_m"]),
                                         "reverse_m": float(f["reverse_m"]),
                                         "reverse_after_m": f.get("reverse_after_m"),
                                         "reverse_runs_m": [float(x) for x in f.get("reverse_runs_m") or []],
                                         "planned_again": bool(f.get("planned_again")),
                                         "starts_after_s": self.REVERSE_NOTICE_S if f["reverse_m"] > 0.0 else 0.0})
        self._reverse_notice = [mid, None] if f["reverse_m"] > 0.0 else None
        poses = []
        for name in ("approach", "insert"):
            stage = getattr(plan, name)
            poses.extend(_view_poses(stage.poses, getattr(stage, "directions", None), self.VIEW_SPACING_M))
        if len(poses) > self.VIEW_MAX_POSES:
            # the first, the last and both sides of every direction change stay (Codex impl r1 P3-2); the rest evenly
            must = {0, len(poses) - 1} | {j for i in range(1, len(poses)) if poses[i][2] != poses[i - 1][2]
                                         for j in (i - 1, i)}
            if len(must) > self.VIEW_MAX_POSES:
                # more gear changes than the cap holds (Codex impl r2-r3 P3): the first and the last, and gear changes
                # picked evenly, each with both its sides -- so the reverse pieces stay drawn
                changes = [i for i in range(1, len(poses)) if poses[i][2] != poses[i - 1][2]]
                k = (self.VIEW_MAX_POSES - 2) // 2
                picked = [changes[round(j * (len(changes) - 1) / (k - 1))] for j in range(k)] if k > 1 else changes[:k]
                must = {0, len(poses) - 1} | {j for i in picked for j in (i - 1, i)}
            rest = [i for i in range(len(poses)) if i not in must]
            room = max(0, self.VIEW_MAX_POSES - len(must))
            pick = set(rest[round(k * (len(rest) - 1) / (room - 1))] for k in range(room)) if room > 1 and rest \
                else set(rest[:room])
            poses = [poses[i] for i in sorted(must | pick)]
        self.case_a_view = {"mission_id": mid, "adopted_s": float(t), "poses": poses,
                            "corridor": [[float(v) for v in segment[0]], [float(v) for v in segment[1]]],
                            "half_m": float(f["half_m"]), "breach": list(check.warnings) or None,
                            # what the operator is told before the ARM: here, not in the last few warnings
                            "reverse": None if self._reverse_notice is None else {
                                "reverse_m": float(f["reverse_m"]), "reverse_after_m": f.get("reverse_after_m"),
                                "starts_after_s": self.REVERSE_NOTICE_S}}
        self._case_a_paths = (self.core.paths.get("approach"), self.core.paths.get("insert"))

    def _case_a_view_now(self) -> dict | None:
        """The adopted path while its mission is the running one (cleared when it ends or another starts); after a
        replan it is shown greyed (``replanned_since``)."""
        v = self.case_a_view
        cmds = self.core.commands
        if v is None or v["mission_id"] != cmds.mission_id or cmds.status in FINAL:
            return None
        now = (self.core.paths.get("approach"), self.core.paths.get("insert"))
        return {**v, "replanned_since": any(a is not b for a, b in zip(now, self._case_a_paths))}

    def _d5_key(self, sub) -> tuple:
        """(pallet id, registration revision, relocalization generation) of a submit; a revision that is not an int
        (missing, a bool) keys as None and never matches a confirmation (Codex U3b-2 round 1 P2-1)."""
        rev = getattr(sub, "targets_revision", None)
        return (getattr(sub, "pallet_id", None), rev if type(rev) is int else None, self.reloc_gen)

    def _submit_refusal(self, now_ns: int) -> str | None:
        if self.session.collect_failed is not None:
            return "not_ready:collect_failed"  # 6a: a mission collection raised -- restart the executor
        why = self._ready(now_ns, "submit")
        return None if why is None else f"not_ready:{why}"

    def _bind_permit(self, now_ns: int) -> None:
        """The permit's callbacks at this instant (a latch's or an unanswered DISARM's deadline)."""
        a = self.link.a

        def arbiter_stop(r):
            if a.mode != "STOPPED":
                a.stop(now_ns / 1e9, r)

        self.permit.bind(transmit=lambda: self._transmit(now_ns, escalate=False), arbiter_stop=arbiter_stop,
                         collect=lambda r: self._end_now(now_ns, r))

    def _on_stop_decided(self, reason) -> None:
        """The permit decided a stop (a latch or a DISARM): kept with the evidence instant and reason that led to it in
        this tick -- the readiness's, the send's or the gate's own instant; else this tick's start (6a-2b round 5)."""
        if self.permit.state != ra.REARMING:  # (the mission goes on after it)
            self.hold_allowance.discard()  # PR-a 5: only a real authority stop ends the extract's allowance
        now_c = int(self.clock())
        self.disarm_decisions.append((now_c, str(reason)))
        cause = self._cause
        if cause is not None and str(cause[1]).removeprefix("send:") not in str(reason):  # a kept mission's reason is without it
            cause = None  # an evidence read this tick that is not what this stop names (round 6 P2-1)
        self._emit({"t": "stop_decision", "ns": now_c, "reason": str(reason), "tick_ns": self._tick_ns,
                    "cause_ns": self._tick_ns if cause is None else cause[0],
                    "cause_why": None if cause is None else str(cause[1])})

    def _emergency(self, now_ns: int, reason: str) -> None:
        if str(reason).removeprefix("first_byte:") in LET_GO \
                and (self.permit.state in (ra.READY, ra.DRIVING) or self.permit.state == ra.ARMING and (self.permit.rearming or self.permit.arm_written)) and self._may_rearm(now_ns):
            self._mark_stop()
            self._bind_permit(now_ns)
            self.permit.let_go(now_ns, str(reason))
            self._let_go_seen(now_ns, self._t(now_ns))
            return
        why = str(reason).removeprefix("first_byte:").removeprefix("send:")
        if why == "snapshot:scan_stale" and self.real_layer is not None:
            end = self.real_layer.watchdog(self._t(int(self.clock())))  # the map's own limit passed since the tick's decision
            why = end if end in SCANS_AWAY else why
        if self._stand_for_scans(now_ns, why) or self._keep_for_person(now_ns, why):
            return
        self._emit({"t": "cause", "ns": int(now_ns), "why": str(reason), "where": "emergency"})
        self._operator_row_end(self._t(now_ns), str(reason))
        self._slow_hold_end(now_ns, self._t(now_ns), str(reason))
        self._lift_back = None
        self._stale_wait_drop(now_ns, f"emergency:{reason}")  # refusal bundle 1: the wait's end row (Codex r2 P3)
        if self._cause is None:
            self._cause = (int(now_ns), str(reason))
        self.waiting = None
        self._mark_stop()  # 5d (7.1 6)
        if self.permit.state == ra.LATCHED:
            if reason in ra.OPERATOR_DISARMS:
                # the operator's DISARM after an automatic latch: a latch while latched retries the DISARM only, now
                # explicit -- never held by the hub's hand-over (Codex PR-1a r3 P1)
                self._bind_permit(now_ns)
                try:
                    self.permit.latch(now_ns, reason)
                except Exception:  # noqa: BLE001 -- as below
                    pass
            return  # latched already: its DISARM is retried every 100 ms, not renewed each tick (round 2 P2-2)
        # a mission the permit does not collect yet (before its ARM) ends with any latch, whatever the cause (5a,
        # Codex impl round 6 P2-2): read before the latch moves the permit off OFF
        # -- one paused before its ARM too: neither the permit collects it nor would it end (Codex 2026-12-17)
        before_arm = self.real_layer is not None and (self._before_arm() or (
            self.core.commands.status == "paused" and self.permit.state == ra.OFF
            and self.adopted_for != self.core.commands.mission_id))
        # the DISARM is tried before the arbiter's stop and the collection (4b design 7)
        self._bind_permit(now_ns)
        try:
            self.permit.latch(now_ns, reason)
        except Exception:  # noqa: BLE001 -- the DISARM is queued and the arbiter stopped before a collection fails
            pass
        if before_arm:
            self._end_now(now_ns, reason)

    def _end_now(self, now_ns: int, reason: str) -> None:
        cmds = self.core.commands
        if cmds.status in ("accepted", "preparing", "running", "paused", "resuming", "held"):
            outcome = "recovery_required" if (self.core.cargo.pocket_entered
                                              or self.core.cargo.relation != "free") else "cancelled"
            seen = self._c_hold_seen
            if outcome == "cancelled" and seen is not None and seen["mission_id"] == cmds.mission_id \
                    and self._hold_latch(reason):
                # 10b-3b-3 (R7, re-review 3 P2; Codex plan r1 P2-2): a C before the transition ends with the same
                # reason wherever its hold expiry was found -- whatever prefix or later stop (``first_byte:``,
                # ``link_stuck``) the latch carries; the DISARM went first, the latch reason stays in the cause
                seen["latch"] = str(reason)
                cmds.terminate(outcome, self._t(now_ns), "hold_expired_before_insert")
                return
            cmds.terminate(outcome, self._t(now_ns), f"real:{reason}")

    @staticmethod
    def _hold_latch(reason) -> bool:
        """Codex 3b-3 r2 P2-3: the latch reason adopted is the hold itself (the write gate's, the readiness's or the
        pose read's), not another stop taken after the hold was seen."""
        r_ = str(reason)
        return (r_.endswith("rec_write:hold_expired") or r_.endswith("slam:hold_too_long")
                or ("LocalizationStale" in r_ and "while holding" in r_))

    def _c_hold_end(self) -> bool:
        """The mission now ending is a C ended ``cancelled / hold_expired_before_insert`` on this mission's own hold
        mark (Codex 3b-3 r2 P2-2: an immediate cancel leaves the last end's reason in place)."""
        cmds, seen = self.core.commands, self._c_hold_seen
        return (seen is not None and seen["mission_id"] == cmds.mission_id and cmds.status == "cancelled"
                and cmds.end_reason == "hold_expired_before_insert")

    def _hold_expired(self, where: str, reason) -> None:
        """Refusal bundle 1 (plan 2.3): a hold's travel past its limit, on any of its expiry paths -- C's in-place
        retry mark first, then one warning row per hold (by the hold's key, not the mission: the collection keeps it
        to one) with the travel, the limit in force and the extract allowance as it was before a stop discarded it.
        The latch, the re-registration and C's retry stay as they were."""
        self._c_hold_mark(where, reason)
        key = self._hold_key()
        seen = getattr(self, "_hold_seen", None)
        if key is None and seen is not None:
            key = seen[0]  # the hold just released by the stop: its last key
        if key is None or key in self._hold_warned:
            return
        self._hold_warned.add(key)
        tr = self._tracker()
        allowance = getattr(self, "_allowance_seen", None)
        limit = seen[1] if seen is not None and seen[0] == key else float(self.hold_allowance.base_m)
        self.warn(self._t(int(self.clock())), "slam_hold_too_long", {
            "where": str(where), "reason": str(reason), "hold_key": repr(key),
            "travel_m": None if tr is None else float(getattr(tr, "hold_travel_m", 0.0)), "limit_m": limit,
            "allowance_m": allowance[1] if allowance is not None and allowance[0] == key else None},
            key=("hold", repr(key)))

    def _c_hold_mark(self, where: str, reason) -> None:
        """10b-3b-3: the running C mission's hold expiry while its cargo is free (before the transition), once."""
        cmds, cargo = self.core.commands, self.core.cargo
        c_ = self.core.mission_kind == "C" or (self.frozen is not None and self.frozen.kind == "C")
        if not c_ or cmds.status not in self.MISSION_ACTIVE or cargo.pocket_entered or cargo.relation != "free":
            return
        if self._c_hold_seen is None or self._c_hold_seen["mission_id"] != cmds.mission_id:
            self._c_hold_seen = {"mission_id": cmds.mission_id, "where": str(where), "reason": str(reason)}

    CUSP_STAND_S = 5.0  # transport plan PR-a 3: the stand at a cusp stall before the mission ends
    CUSP_RELEASE_STAND_S = 0.5  # real cusp continue: the settle on a measured stand before a held cusp is judged

    def _cusp_stand(self, now_ns: int, t: float) -> str | None:
        """Transport plan PR-a 3: the real cusp monitor's stall stood out -- ``"cusp_stop"`` (this tick waits, wheels
        0) while it holds; after ``CUSP_STAND_S`` of a measured stand that began once its first zero frame was written
        (never an earlier stand), a ``cusp_off_tolerance`` warning and the mission's end. None: no stall held.

        Real cusp continue (lead 2026-12-06): a ``cusp_pending`` stop (a heading miss the tracker holds within the
        core's ``real_cusp_release_rad``) is put to the core once, ``CUSP_RELEASE_STAND_S`` into that measured stand
        (``core.real_cusp_ready``); the core decides on its next tick's tracking. Released: the warning marked
        ``continued`` and the next leg; refused: the stand runs on to the end as before. Each stop's warning has its
        own key (Codex round 1 P3). A ``no_progress`` stand at a gear change is asked the same way
        (``stand_release_open``): the core lets the next leg start where the truck stands once that leg passes its
        checks from there, over the next ticks."""
        monitor = self.core.hooks.cusp_monitor()
        # 3b-1 (Codex impl r1 P2-2): a B off-path stop, once held, stays the one stop until its new tracker
        stop = self._b_off_stop or getattr(monitor, "stop", None)
        w = self._cusp_wait
        released_now = False
        if w is not None and w.get("asked") and not w.get("decided"):
            row = next((x for x in reversed(self.core.state.get("cusp_releases") or ())
                        if x.get("stop_t") == w["stop"]["t"] and x.get("leg") == w["stop"]["leg"]
                        and x.get("phase") == w["stop"]["phase"]), None)
            if row is not None:
                w["decided"] = row["decision"]
                released_now = row["decision"] == "released"
                if released_now:
                    self.warn(t, "cusp_off_tolerance", {
                        "phase": row["phase"], "leg": row["leg"], "reason": row.get("reason", "cusp_pending"), "failure": None,
                        "remaining_m": row["remaining_m"], "position_error_m": row["decided_position_error_m"],
                        "yaw_error_rad": row["decided_yaw_error_rad"], "continued": True,
                        "stop_yaw_error_rad": row["stop_yaw_error_rad"]}, key=w["key"])
        if stop is None:
            self._cusp_wait = None
            self._stop_clock_close(t)  # PR-b 4+0: a (ga) release, a new tracker, a withdrawn stall
            # the release's own tick stays a wait frame (measured steering and lift held): the next leg's first
            # command is the next tick's, after its installing wait (Codex round 3 P2)
            return "cusp_stop" if released_now else None
        key = (self.core.commands.mission_gen, stop["phase"], stop["leg"], stop["t"])
        if w is None or w["key"] != key:
            w = self._cusp_wait = {"key": key, "seqs": set(), "sent_ns": None, "since_ns": None, "stop": dict(stop)}
            self._emit({"t": "cusp_stall", "ns": int(now_ns), **{k: v for k, v in stop.items() if k != "t"},
                        "time_s": float(stop["t"])})
            self._stop_clock_open(t)
        if stop["reason"] == "end_stall":
            # PR-b 4+0: the final leg's end window -- the core's endpoint branch stops the wheels this tick, stands 1 s,
            # warns and arrives where it stands (Codex PR-b round 16 P1-1)
            return None
        if w.get("replanning"):
            return "cusp_stop"  # PR-b 4+0: the stop replan asked; the plan wait holds the truck until the new path
        stand = self.stand_since_ns
        if w["sent_ns"] is None or stand is None:
            w["since_ns"] = None
        elif w["since_ns"] is None:
            w["since_ns"] = max(int(w["sent_ns"]), int(stand))
        askable_ = (getattr(self.core.options, "real_cusp_release_rad", None) is not None
                    if stop["reason"] == "cusp_pending" else
                    stop["reason"] == "no_progress" and self.core.stand_release_open(stop["phase"]))
        if (askable_ and not w.get("asked") and w["since_ns"] is not None
                and not w.get("replanning")
                and not self._cusp_obstacle
                and now_ns - max(w["since_ns"], w.get("obstacle_ns") or 0) >= self.CUSP_RELEASE_STAND_S * 1e9):
            w["asked"], w["ask_stand_ns"] = True, self.stand_since_ns
            self.core.real_cusp_ready = {"stop": dict(stop), "tracker": id(self.core.trackers.get(stop["phase"]))}
        if w["since_ns"] is not None and now_ns - w["since_ns"] >= self.CUSP_STAND_S * 1e9:
            # PR-b 4+0: the stop's warning, then a replan from the measured pose when the core takes it on (budget,
            # stage, option); otherwise the mission ends with it as before
            kind_ = {"off_path": "cross_track_off", "stalled": "mid_leg_stall",
                     "b_off_path": "b_off_path"}.get(stop["reason"], "cusp_off_tolerance")
            values_ = {k: stop[k] for k in (
                "phase", "leg", "reason", "failure", "remaining_m", "position_error_m", "yaw_error_rad")}
            if stop.get("end_hold"):
                values_["end_hold"] = True  # 8.1: the leg end's slack held it, not an obstacle
            stop_replan_ = getattr(self.core, "stop_replan", None)
            if stop_replan_ is not None and stop_replan_(t, stop["reason"], stop):
                w["replanning"] = True
                self.warn(t, kind_, {**values_, "replan_asked": True}, key=key)
            elif stop.get("wheels_stand") and self._keep_for_person(now_ns, WHEELS_STAND):
                monitor.stand_given_back()  # no end: as at the third stand anywhere else, a person looks and it goes on
                self._wheels_stood = None
            else:
                self.warn(t, kind_, values_, key=key)
                self.core.commands.terminate("failed", t, kind_)
                self._mark_stop()
        return "cusp_stop"

    def _stop_clock_open(self, t: float) -> None:
        """PR-b 4+0 (Codex PR-b round 14 P2-2, round 16 P2-3): a monitor stop stops the work clock from its first tick
        -- one plan wait, carried across a key change (end_stall -> off_path), reused by the stop replan's ask and
        closed by its adoption, a release, the stop's end or the arrival. Not when another wait is open already."""
        if not self.core.real_transport_core():
            return
        cmds = self.core.commands
        c = self._stop_clock
        if c is not None and c[1] is None and cmds.waits and cmds.waits[-1] is c:
            return
        self._stop_clock = None
        if cmds.waits and cmds.waits[-1][1] is None:
            return
        cmds.begin_wait(t)
        self._stop_clock = cmds.waits[-1]

    def _stop_clock_close(self, t: float) -> None:
        c, cmds = self._stop_clock, self.core.commands
        if c is not None and c[1] is None and cmds.waits and cmds.waits[-1] is c:
            cmds.end_wait(t)
        self._stop_clock = None

    def _cusp_ask_still_valid(self, now_ns: int) -> None:
        """Before the core takes a release ask: the measured stand it was made on still holds (the same stand, not
        broken and begun again by this tick's samples) and the obstacle side does not hold the truck
        (``_cusp_obstacle``); otherwise the ask is withdrawn and the settle is measured again -- after an obstacle
        stand, from its last tick (Codex round 3 P2; follow-up round 1 P2-1)."""
        w = self._cusp_wait
        if self._cusp_obstacle and w is not None:
            w["obstacle_ns"] = int(now_ns)
        if getattr(self.core, "real_cusp_ready", None) is None:
            return
        if (w is None or self._cusp_obstacle or self.stand_since_ns is None
                or self.stand_since_ns != w.get("ask_stand_ns")):
            self.core.real_cusp_ready = None
            if w is not None:
                w["asked"], w["since_ns"] = False, None

    def _end_stall_new(self) -> bool:
        """8.1: the cusp monitor's end-hold watch stopped the truck in this very tick's follow."""
        mon_ = self.core.hooks.cusp_monitor() if hasattr(self.core.hooks, "cusp_monitor") else None
        return (mon_ is not None and hasattr(mon_, "new_end_stall") and self._followed_ns is not None
                and self._followed_ns == getattr(self, "_tick_ns", None) and bool(mon_.new_end_stall()))

    def _withdraw_stall_this_tick(self) -> None:
        """PR-b 4+0 (Codex PR-b rounds 18-19): this tick's output turned into a wait found after ``follow`` (readiness,
        the first-byte gate, a motion hold) -- a stall the monitor decided in this very tick's follow is withdrawn."""
        mon_ = self.core.hooks.cusp_monitor() if hasattr(self.core.hooks, "cusp_monitor") else None
        if (mon_ is not None and hasattr(mon_, "withdraw_new_stall") and self._followed_ns is not None
                and self._followed_ns == getattr(self, "_tick_ns", None)):
            mon_.withdraw_new_stall()

    def _cusp_withhold(self, now_ns: int) -> None:
        """A wait the send's readiness found (after the tick's own checks): an open release ask is withdrawn and the
        settle counts again from this tick, as for a wait seen before ``follow`` (Codex follow-up round 3 P2). PR-b 4+0
        (Codex PR-b round 18 P2-4): a stall the monitor decided in this very tick's follow is withdrawn (this tick's
        output is the wait's zero; the window starts over)."""
        self._withdraw_stall_this_tick()
        w = self._cusp_wait
        if w is None:
            return
        w["obstacle_ns"] = int(now_ns)
        if w.get("asked") and not w.get("decided"):
            self.core.real_cusp_ready = None
            w["asked"], w["since_ns"] = False, None

    # --- control and output ---------------------------------------------------------------------------------------
    CONTROL_ROWS = 500  # the recent control rows kept (10 s at 50 Hz): the core only rewrites the last one

    def _control_row(self, t: float, rear) -> None:
        """This tick's ``slam["control"]`` row, the Isaac runner's columns (t, rear x y yaw, truth x y yaw) with no
        truth on the real truck (NaN): the core rewrites the last row's rear after a re-read past the lift (transport
        plan PR-a 2); only the recent rows are kept."""
        slam = self.core.slam
        if slam is None:
            return
        rows = slam.setdefault("control", [])
        rows.append([float(t), *(float(v) for v in rear), math.nan, math.nan, math.nan])
        if len(rows) > 2 * self.CONTROL_ROWS:
            del rows[:-self.CONTROL_ROWS]

    _last_tick = None  # (its time, its record): what the last tick did
    HELD_REASONS = ("cap_zero", "hold:occupied", "hold:unknown")

    def _control_and_output(self, now_ns: int, t: float, rec: TickRecord) -> None:
        core, permit, cmds, ms = self.core, self.permit, self.core.commands, self.core.ms
        last_, self._last_tick = self._last_tick, (t, rec)
        if last_ is not None and last_[1].branch not in ("auto", "s10"):  # nothing was driven since then
            core.note_stand(last_[0], t, held=str(last_[1].reason).startswith(self.HELD_REASONS))
        stale_out_ = self._stale_wait_head(now_ns)  # plan 2.4: before this tick's replies -- a late one undoes nothing
        self._slam_step(now_ns, t, self.loaded())
        self._hold_extract_grant(t)
        # a lost scan source latches below (the watchdog): the pose it aged is not read open ahead of that
        self._steer_wanted = self._steer_told = None
        self._stale_read = self._stale_wait_read(now_ns, t, stale_out_) or self._start_pose_old(now_ns, t) or self._awaits_scans() or (
            self.real_layer is not None and self.real_layer.source_ended)
        if core.slam is not None:
            # this tick's wheel stand (no SLAM term), before the control pose and after the stale wait's word on its read
            core.slam_stand(t, self.stand_since_ns is not None)
        rear = np.asarray(core.hooks.slam_rear(t), dtype=float)
        core.hooks.set_rear(rear)
        self._rear_now = tuple(float(v) for v in rear)
        self._control_row(t, rear)
        self._deck_look_tick(now_ns, rear)
        self._fork_look_tick(now_ns)
        if self.outputs_closed and core.slam is not None:
            # 5c-2 (6, 2b; round 9 P2-2, round 10 P2-4): the hold's travel over its limit while the outputs are
            # closed opens a generation, whether or not a release is deferred (the read raised nothing)
            sl_ = self.evidence.slam(now_ns)
            if sl_.mode == "holding" and sl_.hold_travel_m > self.hold_limit_now() \
                    and core.relocalize_generation() is None:
                self._hold_expired("closed_outputs", "hold_too_long")
                core.require_relocalization(t, "hold_too_long")
            self._sync_relocalization(now_ns, t)
        if self._stale_read:
            # plan 2.4: the travel the closed read charged, against the hold's limit now -- over it, the latch
            sl_ = self.evidence.slam(now_ns)
            if sl_.mode == "holding" and sl_.hold_travel_m > self.hold_limit_now():
                self._hold_expired("stale_wait", "slam:hold_too_long")
                self._stale_wait_drop(now_ns, "hold_too_long")
                rec.branch, rec.reason = "emergency", "slam:hold_too_long"
                self._emergency(now_ns, rec.reason)
                return
        lift_ = self._measured_lift()
        applied_ = tuple(float(v) for v in (core._applied_now() or (0.0, 0.0, 0.0)))  # noqa: SLF001
        self.pose_history.append((t, tuple(float(v) for v in rear), self.odom_continuous,
                                  max(abs(self.speed.signed_mps), self.speed.bound_mps), lift_, applied_))
        self._feed_depth(now_ns, t)
        if self.real_layer is not None:
            self._layer_tick(t, rear)
            self._scans_tick(now_ns, t)
            if self._before_arm():
                # a fault before the ARM latches and ends the mission whether or not a plan is out yet (design 1.2,
                # round 3 P2-4; Codex 5a impl P2-2: waiting for the planning grid included; round 3 P1: the adopted
                # mission waiting for its new grid before the ARM too)
                why_ = self._ready(now_ns, "drive")
                lw_ = self.real_layer.watchdog(t)
                if lw_ in LAYER_ENDS:
                    why_ = f"layer:{lw_}"  # the layer's own end names the cause, not "missing" (round 5 P3)
                elif why_ == "layer:missing" and self._odom_broken:
                    why_ = "odometry_break"  # the break emptied the layer this tick (``_reset_layer``): told as it is
                if why_ == SLAM_OLD and cmds.status == "running":
                    self._start_failed(now_ns, t, why_)  # row 10: passing, the ARM is not asked on it
                elif why_ is not None and ra.latches(why_):
                    rec.branch, rec.reason = "emergency", f"prepare:{why_}"
                    self._emergency(now_ns, rec.reason)
                    self._end_now(now_ns, rec.reason)
                    return
        self._attempt_judge(now_ns, t)  # 5c-2 (6, 5): after this tick's replies and installs
        kind_, start_ref_ = self._mission_start()
        from forklift_core.live import real_recognition as rreco

        if cmds.status == "accepted" and self.frozen is None and (
                kind_ == "stale" or (kind_ == "C" and not rreco.C_MISSION_OPEN)):
            # 10b-2: C opens in 10b-3b-2 (C_MISSION_OPEN); a submit naming a registration replaced since (an A one in
            # its batch) is never run as the new registration's kind (plan 3.4) -- judged before the start check,
            # which has no reference for either
            cmds.terminate("cancelled", t, "c_mission_not_open" if kind_ == "C" else "registration_changed")
            return
        if self._before_arm() and kind_ in ("A", "stale"):
            if self._off_start(rear):
                self._warn_start(t, rear, "prepare")  # refusal bundle 2 (plan 1.1 #2): A's residual is a warning
        elif self._before_arm() and self._mission_start_unknown(rear):
            cmds.terminate("cancelled", t, "not_at_start")  # 5c-2 (6, 6): no reference or pose until the first move
            return
        elif self._before_arm():
            figs_ = self._mission_start_figs(rear, "prepare")  # review 18: B / C's residual is a warning
            if figs_ is not None:
                self.warn(t, "start_off_mission", figs_)
        # the preparation (design 2.2 5)
        if cmds.status == "accepted" and self.frozen is None:
            b_in_ = c_in_ = None
            relook_ = self._relook_for(cmds.mission) if kind_ == "B" else None
            if relook_ is not None:
                # C's relook move (design 2.2, 2.4): the B's confirmed geometry from its record, the straight's length;
                # no preview (the basic area only)
                b_in_ = {**relook_["auth"]["b"], "relook_m": float(relook_["step_m"]), "preview_ok": None,
                         "preview_area": None, "stop_shape": list(self._relook_stop()),
                         **({} if relook_.get("bend") is None else {"relook_bend": list(relook_["bend"])})}
                if relook_.get("seen") is not None:
                    b_in_["hull_odom"] = tuple(relook_["seen"]["rect_odom"])
            elif kind_ == "B":
                b_in_ = self._b_inputs_for(cmds.mission.pallet_id)
                if isinstance(b_in_, str):
                    cmds.terminate("cancelled", t, f"b_inputs:{b_in_}")  # round 2 P3: a head with a text
                    return
            if kind_ == "C":
                c_in_ = self._c_inputs_for(cmds.mission.pallet_id, getattr(cmds.mission, "register_serial", None))
                if isinstance(c_in_, str):
                    cmds.terminate("cancelled", t, f"c_inputs:{c_in_}")
                    return
            if relook_ is not None:
                why_ = self._relook_why(relook_, now_ns)  # in the operator's confirmation's place (design 2.2)
                if why_ is not None:
                    cmds.terminate("cancelled", t, f"relook:{why_}")
                    return
                self._timed_lift_floor()
            # 10b-2 (plan 1.4): a B or C submit takes the operator's bound confirmation whatever the bypass says
            elif self.operator_start is not None and (not self._bypassed("operator_start") or kind_ in ("B", "C")):
                lease = self.link.a.lease
                m_ = cmds.mission
                key = None
                bound = self.operator_start.binding
                if self._d5_confirm_required() or (self.recognition is not None and bound is not None):
                    # never None here; with recognition on a bound confirmation is that registration's only (Codex
                    # 10b-1 round 1 P1-2: P1's B confirmation is not P2's A mission's)
                    key = ("", None, None) if m_ is None else self._d5_key(m_)
                from forklift_core.live.real_recognition import SCOPE as SCOPE_

                if self.recognition is not None and bound is not None and (
                        bound.get("scope", "insert") != SCOPE_[kind_]
                        or (kind_ != "A" and bound.get("register_serial") != getattr(m_, "register_serial", None))):
                    key = ("", None, None)  # an approach-only confirmation never starts an insertion mission (nor
                    # an insertion one an approach); a B/C one only the registration it was given for
                if kind_ != "A" and bound is None:
                    key = ("", None, None)  # 10b-2: B/C never start on an unbound check
                if not self.operator_start.take(None if lease is None else lease.lease_id, key, cmds.mission_id):
                    cmds.terminate("cancelled", t, "operator_start_unconfirmed")  # its check was used or voided
                    return
                self._timed_lift_floor()  # a start is with the forks down: whatever the last mission left counted
                if self._press_rear is not None:
                    from forklift_core.planning.geometry import Pose2D

                    self.home_pressed, self._press_rear = self._press_rear, None
                    self.wait_pose = Pose2D(*self.home_pressed)
                if self.operator_start.used is not None:
                    self._emit({"t": "operator_start_used", "ns": int(now_ns), **self.operator_start.used})
                    lift_ = float(lift_of(self, self.samples[-1].state)) if self.samples else None
                    self._d5_base = (cmds.mission_id, tuple(float(v) for v in self.odom_pose), lift_)
                    self._d5_used_span = self._span_base  # the same notes go on, until the first ARM is written
            else:
                self._timed_lift_floor()  # the start's check bypassed: the same footing
            if kind_ == "B" and relook_ is None:
                used_ = None if self.operator_start is None else self.operator_start.used
                if used_ is None or used_.get("b_key") != b_in_["key"]:
                    # round 1 P1-2: only the geometry the operator was shown and confirmed
                    cmds.terminate("cancelled", t, "b_geometry_changed")
                    return
                # stop_reach_m came with the inputs (the confirmed area and any later preview are grown by it)
                b_in_ = {**b_in_, "preview_ok": used_.get("b_preview"), "preview_area": used_.get("b_preview_area"),
                         **({} if not used_.get("goes_on") else {"goes_on": True, **(
                             {"turns_s": TURNS_S} if b_in_.get("hull_from") == "near" else {"read_half_rad": READ_HALF_RAD})})}
            self.frozen = freeze_submit(core, kind=kind_, start_rear=start_ref_,
                                        register_serial=getattr(cmds.mission, "register_serial", None), b=b_in_,
                                        c=c_in_)
            if kind_ == "C":
                self._emit({"t": "c_mission", "ns": int(now_ns), "mission_id": cmds.mission_id,
                            "pallet_id": cmds.mission.pallet_id, "register_serial": self.frozen.register_serial,
                            "start_rear": None if start_ref_ is None else list(start_ref_),
                            "c": {k: v for k, v in c_in_.items() if k not in ("warnings", "judge")},
                            "warnings": list(c_in_["warnings"])})
            if kind_ == "B" and relook_ is None:
                # an operator's B: whatever relook an earlier B left goes first (Codex 5b-2 round 2 P1-1); a new one only
                # when this confirmation named the relook moves
                last_ = self._relook or {}
                # the loop's own next start goes on counting; a person's begins anew (the job before had been nearer)
                own_ = last_.get("step") == "way" and (last_.get("state") == "going" or last_.get("state") == "gone_in"
                                                       and last_.get("way_mission") == cmds.mission_id)
                kept_ = ({k: last_[k] for k in ("way_ns", "near", "lines", "faces", "blocked", "aside", "no_way", "unread_back") if last_.get(k) is not None}
                         if last_.get("goes_on") and own_ else {})
                self._relook, self.relook_last = None, None
                if self._relook_open() and (used_ or {}).get("relook"):
                    self._relook_bind(now_ns, b_in_)  # the relook's own authority, at the B the operator confirmed
                    self._relook["goes_on"] = bool(used_.get("goes_on"))
                    self._relook.update(kept_)
            if kind_ == "B":
                self._emit({"t": "b_mission", "ns": int(now_ns), "mission_id": cmds.mission_id,
                            "pallet_id": cmds.mission.pallet_id, "register_serial": self.frozen.register_serial,
                            "start_rear": list(start_ref_), "b": dict(b_in_),
                            "warnings": (["evidence_pending"] if self.recognition.evidence_pending else [])
                            + list(b_in_.get("warnings", []))
                            + [w for w in self.recognition.b_start_warnings() if w not in b_in_.get("warnings", [])]})
        rl_ = self._relook
        if rl_ is not None:  # GO_WAY_S counts what the truck does, not the time something stands before it
            was, rl_["shut_ns"] = rl_.get("shut_ns"), int(now_ns) if core.waits_for_a_way() else None
            if was is not None and rl_["shut_ns"] is not None:
                past = int(now_ns) - was
                if rl_.get("near") is not None:
                    rl_["near"] = (rl_["near"][0], rl_["near"][1] + past)
                if rl_.get("way_ns") is not None:
                    rl_["way_ns"] += past
        if (core.waits_for_a_way() and self.frozen is not None and not self._awaits_scans()
                and core.no_way_opened(t, self._planning_map()) and core.job_pending()):
            core.abandon_jobs(t)  # looked for on a map with what is gone by now in it
        if cmds.status in ("accepted", "preparing") and not core.job_pending() and core.no_way_due(t):
            if self.frozen is not None and self._planning_ready():
                self._planning_gen = int(core.obstacle["version"]) if self.real_layer is not None else None
                known_request(core, t, rear, self.frozen, base_scenario=self.base_scenario, wait_pose=self.wait_pose,
                              found=self._found_ways())
        if core.end_release_due is not None:
            sl = self.evidence.slam(now_ns)
            if sl.mode == "holding" and sl.hold_travel_m > self.hold_limit_now():
                # a deferred release re-checks the hold's travel each tick, not only at the collection (Codex 4c impl
                # P1-10): too long a hold is not released -- a relocalization instead
                self._hold_expired("deferred_release", "hold_too_long")
                core.require_relocalization(t, "hold_too_long")
                self._sync_relocalization(now_ns, t)  # 5c-2 (6, 1)
        gate_ = core.release_gate(t, rear, waiting=self._stale_read)
        rear = gate_.rear
        # the layer latency watchdog on every tick, whatever the phase (as the Isaac loop with its budget on; Codex 4c
        # impl P1-12): past its end it is ①, a watchdog stop holds the wheels and the lift (the wait frame)
        layer_ = None if core.obstacle is None else core.obstacle.get("layer")
        self.scan_sparse_warnings(t)  # bundle 5a: a sparse or empty episode's start and end, once each
        layer_stop = layer_.watchdog(t) if layer_ is not None and hasattr(layer_, "watchdog") else None
        if layer_stop in LAYER_ENDS:
            rec.branch, rec.reason = "emergency", layer_stop
            before_arm = self._before_arm()  # read before the latch turns the permit off OFF (round 4 P2-1)
            self._emergency(now_ns, layer_stop)
            if before_arm:
                self._end_now(now_ns, layer_stop)  # a mission the latch does not collect yet (design 3, round 3 P2-1)
            if layer_stop in ("layer_latency_exceeded", "layer_first_map_missing", "scan_source_lost",
                              "scan_generation_changed") \
                    and hasattr(layer_, "end_taken") \
                    and self.permit.state in (ra.LATCHED, ra.DISARMING):
                layer_.end_taken()  # latched on it: the next result's deadlines start afresh (a rearm follows)
            return
        if self.real_layer is not None and (not getattr(core.options, "obstacle_act", False)
                                            or layer_ is not self.real_layer):
            rec.branch, rec.reason = "emergency", "obstacle_layer_off"  # never released while running (design 3)
            before_arm = self._before_arm()
            self._emergency(now_ns, "obstacle_layer_off")
            if before_arm:
                self._end_now(now_ns, "obstacle_layer_off")  # before the ARM too (Codex 5a impl round 2 P2-3)
            return
        if self.real_layer is not None and cmds.status in ("accepted", "preparing") and core.job_pending():
            # before the adoption (design 1.2, round 3 P2-3/P2-4): a planning answer from another correction
            # generation is dropped and asked again; a fault latches and ends the preparation; a wait defers it
            if self._planning_gen is not None and int(core.obstacle["version"]) != self._planning_gen:
                core.abandon_jobs(t)
                if self._prepare is not None:
                    self._prepare["dropped"] += 1
        if self.link.a.operator_wait is None and not self._awaits_scans() and not self._scans_silent(t) \
                and getattr(self.real_layer, "overdue_since", None) is None:
            self._operator_wait_t = None
        else:
            if self._operator_wait_t is not None:
                core.limits_without(float(t) - self._operator_wait_t)
            self._operator_wait_t = float(t)
        # as the Isaac loop: paused, resuming or cancelling, or no mission yet (or over) -- a preparation is not
        paused_ = cmds.stopped or cmds.status in ("idle", *FINAL)
        defer_ = self.real_layer is not None and cmds.status in ("accepted", "preparing") and (
            layer_stop is not None or (self._ready(now_ns, "drive") or "").startswith("wait:"))
        plan_wait_ = core.jobs is not None and (defer_ or core.job_hold(t, rear, self.speed, paused_,
                                                                         adopt=not self._stale_read).hold)
        if core.approach_anew is not None:
            anew_, core.approach_anew = core.approach_anew, None
            if anew_ == cmds.mission_id and cmds.status == "running":
                # as off its way below, before what the end needs of the mission (``frozen``) is dropped: the one press goes on
                cmds.terminate("failed", t, "b_off_path")
                self._mark_stop()
                rec.branch, rec.reason = "b_off_path", "b_off_path"
                self._assemble_and_arbitrate(now_ns, t, rear, 0.0, 0.0, True, rec, sink=True)
                return
        self._prepare_note(t)  # after a drop and an adoption: the row and the status say the same
        self._plan_jobs_note()
        if cmds.status in ("accepted", "preparing"):
            plan_wait_ = True
        if cmds.status in FINAL:
            self.frozen = None
        if stale_out_ and self._stale_read and self.kept_for_person:
            self._stale_wait_drop(now_ns, "kept")  # it stands disarmed for a person already: nothing goes on before the pose is new
        elif stale_out_ and self._stale_read:
            # refusal bundle 1 (plan 2.4): past the deadline, after the layer's own ends and the plan watches above
            # (Codex impl rounds 1-2 P2) -- an independent latch (the tick head judged STOP, DISARM and the authority)
            # names the end first; else the run ends on the SLAM link, once (the first fatal cause wins)
            # Codex impl rounds 3-5 P2: decided as the send boundary decides a write -- under the channels' lock, only
            # with no emergency event (a STOP, a DISARM, a connection change) since this tick's batch and the lease
            # still valid, after the time-bound protections judged on the clock now; otherwise the wait (output
            # closed) goes on and the next tick's head takes the event
            decided_ = False
            with self.channels.lock:
                ns_ = int(self.clock())
                if not self.channels.moved_since(self.serial) and self._authority_stands(ns_):
                    why_ = self._stale_end_latch(now_ns)
                    # compared again after the checks, as send_boundary does (round 6 P2): an event, a lease run out,
                    # the run's stop flag or its deadline reached while they ran is taken first (round 8 P2)
                    if (not self.channels.moved_since(self.serial) and self._authority_stands(int(self.clock()))
                            and not self._run_ending(int(self.clock()))):
                        decided_ = True
                        self._stale_wait_drop(now_ns, "deadline")
                        if why_ is None:
                            self.mark_fatal(real_slam_end.STALE_TIMEOUT)
                            why_ = f"source_fatal:{self.fatal_source}"
            if decided_:
                rec.branch, rec.reason = "emergency", why_
                self._emergency(now_ns, why_)
                return
        if self.real_layer is not None:
            # the adoption may have changed the mission, the tracker or the leg this tick: the key and the request
            # follow before readiness is read (Codex 5a impl P2-1); then the computation the placements asked for
            self._layer_tick(t, rear)
            self.real_layer.flush(t)
        slow_ = self._layer_late(now_ns, t, layer_stop)
        if slow_ is not None:
            rec.branch, rec.reason = "emergency", slow_
            self._emergency(now_ns, slow_)
            return
        if self._slow_hold is not None and self.permit.rearming and self.host.state is not None \
                and int(self.host.state.fault_flags) & int(FaultFlag.ENCODER_GAP):
            # the board still reports a late cycle, this or another: no ARM meanwhile, what is waited for is of after it, and
            # its time is counted from there
            self._slow_hold.update(ns=int(now_ns), slow_ns=int(now_ns))
        if self._slow_hold is not None and now_ns - self._slow_hold["ns"] >= self.SLOW_HOLD_S * 1e9 and not self._awaits_scans():
            rec.branch, rec.reason = "emergency", "loop_slow"
            self._emergency(now_ns, "loop_slow")
            return
        self._rearm_tick(now_ns)
        if (self._operator_wait_tick(now_ns, t, layer_stop) or self._slow_hold_tick(now_ns, t, layer_stop)
                or self._lift_back_tick(now_ns, t)
                or (self._raised_withdraw_lift(now_ns, t) and self._lift_back_tick(now_ns, t))):
            # plan 2026-12-17: nothing of the mission runs -- no arming, follow, timer, ramp, steer, leg or permission
            mon_ = core.hooks.cusp_monitor() if hasattr(core.hooks, "cusp_monitor") else None
            if mon_ is not None and hasattr(mon_, "note_request"):
                mon_.note_request(0.0, self.odom_travel, held=True)
            self._lift_before, self._raise_reset = float(ms.lift_command), True
            core.operator_watch(t)
            self._assemble_and_arbitrate(now_ns, t, rear, 0.0, 0.0, True, rec)
            return
        # the adoption and the arming (design 2.3)
        ready_wait = self._ready(now_ns, "drive")
        layer_wait = (self.real_layer is not None and (self.real_layer.installing() or layer_stop is not None)) \
            or bool(self._bypass_pending)  # 5c-1: no ARM while a bypass toggle waits for the next tick head
        arm_due = (cmds.status == "running" and cmds.adopted_id == cmds.mission_id and ms.phase == "approach"
                   and self.adopted_for != cmds.mission_id and permit.state == ra.OFF and not layer_wait
                   and not (ready_wait or "").startswith("wait:"))  # no ARM while a wait holds (Codex 4c impl P2-3)
        # a frame read in this process holds the ARM to the next tick; none -> the gate shuts in the same step. A hold
        # past PARENT_READ_HOLD_S ends the mission (Codex GIL round 3 P2-2); the read itself is left to finish
        # D3 (lead 2026-12-10): the submit was taken; its ARM waits for a verified clock rate, then goes by itself (an
        # out-of-range verdict is a latch reason, never a wait)
        expired_ = self._start_retry_tick(now_ns, t)
        if expired_ is not None:
            rec.branch, rec.reason = "emergency", f"arm:pre_arm:{expired_}"
            self._emergency(now_ns, f"pre_arm:{expired_}")
            return
        rate_held = self._rate_hold_step(now_ns, t, ms)
        held = (arm_due and not self._reverse_notice_on(now_ns) and self.parent_read_gate is not None
                and self.parent_read_gate.hold_arm())
        if not held:
            self._parent_hold_since_ns = None
        else:
            if self._parent_hold_since_ns is None:
                self._parent_hold_since_ns = now_ns
            if now_ns - self._parent_hold_since_ns > PARENT_READ_HOLD_S * 1e9:
                self._parent_hold_since_ns = None
                cmds.terminate("cancelled", t, "parent_read_hold")
        if arm_due and not held and not rate_held:
            why = self._pre_arm_refusal(now_ns)  # the existing refusals first (round 3 P2-2)
            gate_imu = ("ok", None)
            if self.imu_watch is not None and not self._bypassed("imu") and why in (None, "not_still"):
                gate_imu = self._imu_arm_gate(now_ns, cmds.mission_id, not_still=why == "not_still")
                if gate_imu[0] == "refuse":
                    why = gate_imu[1]
            if gate_imu[0] != "wait" and why in (START_PASSING if gate_imu[0] == "ok" else IMU_PASSING):
                self._start_failed(now_ns, t, why)  # asked again next tick, 30 s at most (row 10)
            elif gate_imu[0] == "wait" and self._start_retry is not None:
                self._start_failed(now_ns, t, gate_imu[1])  # the reason that lasts is the one told
            elif gate_imu[0] != "wait":  # a wait leaves adopted_for unset: the ARM is asked again next tick
                self.adopted_for = cmds.mission_id
                if self.imu_watch is not None and why is None and gate_imu[1] is not None:
                    self._imu_watch_arm(now_ns, gate_imu[1])  # frozen before the ARM is asked (design 4)
                if not (cmds.waits and cmds.waits[-1][1] is None
                        and any(cmds.waits[-1] is w for w in (self._rate_wait, self._arm_wait))):
                    cmds.begin_wait(t)
                # the ARM's own wait: the one the ready permit closes (PR-a 12); after a clock-rate hold, the hold's
                # wait goes on as the ARM's (impl r2 P2-1: the hold is no work time)
                self._arm_wait = cmds.waits[-1]
                self._rate_wait = None
                a_ = self.link.a
                # 6a (premise review round 2 P1-3): the authority the ARM and its zero are written under
                self._arm_binding = (None if a_.lease is None else a_.lease.lease_id, a_.control_gen)
                self._kept = set()
                if self.host.state is not None:
                    self._arm_from = (int(self.host.state.boot_id), int(self.host.state.arm_gen))
                if not permit.adopted(now_ns, pre_arm_refusal=why):
                    if self.imu_watch is not None:
                        self.imu_watch.disarm()
                    rec.branch, rec.reason = "emergency", f"arm:{permit.reason}"
                    self._emergency(now_ns, permit.reason or "arm")
                    return
        bad = self._unsupported()
        if bad is not None:
            rec.branch, rec.reason = "emergency", f"unsupported:{bad}"
            self._emergency(now_ns, f"unsupported:{bad}")
            return
        if permit.state == ra.ARMING and self.real_layer is not None and ra.latches(ready_wait) \
                and (ready_wait != SLAM_OLD or permit.arm_written):  # (row 10: before its first byte the gate retries)
            # a fault while the ARM is answered: no frame of this tick may carry it to the first byte (round 4 P1)
            rec.branch, rec.reason = "emergency", f"arming:{ready_wait}"
            self._emergency(now_ns, rec.reason)
            return
        if permit.state == ra.ARMING:
            rec.branch = "none"  # no loop DRIVE while arming (the host's own zero only)
            self._assemble_and_arbitrate(now_ns, t, rear, 0.0, 0.0, True, rec, sink=True)
            return
        if permit.state in (ra.READY, ra.DRIVING) and self._arm_wait is not None:
            # transport plan PR-a 12: only the ARM's wait closes here; a plan wait the core opened (a live leg's
            # request) stays open until the core adopts or discards its answer, so it stays out of work_elapsed
            if cmds.waits and cmds.waits[-1] is self._arm_wait and self._arm_wait[1] is None:
                cmds.end_wait(t)
            self._arm_wait = None
        requested_speed, curvature, dwell_hold, cusp_hold, safety_hold = 0.0, 0.0, False, False, False
        tracking = None
        arrival_wait = cusp_wait_ = None
        if (ms.phase in core.trackers and not gate_.releasing and not gate_.warming and not paused_
                and not plan_wait_ and not self._stale_read and permit.state in (ra.READY, ra.DRIVING)):
            # (plan 2.4: the SLAM stale wait freezes the mission as a plan wait does -- no follow, arrival or hold)
            monitor_ = core.hooks.cusp_monitor() if hasattr(core.hooks, "cusp_monitor") else None
            # the obstacle side's stand (this tick's layer stop or readiness wait, the last tick's hold): no release
            # is asked or taken on it (Codex follow-up round 1 P2-1, round 2 P2)
            self._cusp_obstacle = bool(layer_stop is not None or (ready_wait or "").startswith("wait:")
                                       or getattr(monitor_, "obstacle_owned", False))
            self._cusp_ask_still_valid(now_ns)
            cusp_st_ = core.backoff_steer
            if (monitor_ is not None and cusp_st_ is not None and cusp_st_.get("kind") == "cusp"
                    and cusp_st_.get("outcome") is None):
                monitor_.note_stand()  # docs/plans/2026-12-19-cusp-presteer.md 6: the stand is not a stall
            if cusp_st_ is not None and "ledger" in cusp_st_ and cusp_st_["phase"] == ms.phase == "approach":
                core.note_steer_stand(cusp_st_["since_s"], t)  # before ``follow`` reads its clocks (Codex 3a impl r1)
            if monitor_ is not None and hasattr(monitor_, "note_request"):
                # PR-b 4+0 (Codex PR-b rounds 16-17): the stall window's input -- the confirmed applied speed (zero
                # while this tick's obstacle side or a readiness wait holds) and the raw odometry travel
                applied_ = float((core.slam or {}).get("applied_speed", 0.0) or 0.0) if core.slam is not None else 0.0
                # (nor while the wheels start: a stall is judged from where they turn)
                monitor_.note_request(applied_, self.odom_travel, held=self._cusp_obstacle or (
                    self.wheel_start is not None and self.wheel_start.holds_stall()))
            self._followed_ns = int(now_ns)
            tr_pre_ = core.trackers.get(ms.phase)
            self._pre_follow = (ms.phase, tr_pre_, None if tr_pre_ is None else int(tr_pre_.leg_index))
            if core.mission_kind == "B" and ms.phase == "approach":
                self._b_backing_off()  # tells the tracker how far to keep straight before its first command
            follow_ = core.follow(t, rear, self.speed.signed_mps, TICK_S)
            if getattr(follow_, "scene_raised", False):
                rec.branch, rec.reason = "emergency", "unsupported:scene_raised"
                self._emergency(now_ns, "unsupported:scene_raised")
                return
            tracking, cusp_hold = follow_.tracking, follow_.cusp_hold
            if core.mission_kind == "B" and core.b_replan_open():
                # 3b-1 (Codex impl r1 P2-1): the first moving DRIVE's proof before either held stop -- proven this
                # tick, an off-path is held; unproven and superseded, the attempt ends as before
                fd_end_ = self._first_drive_end(now_ns)
                if fd_end_ is not None:
                    cmds.terminate("failed", t, fd_end_)
                    self._mark_stop()
                    rec.branch, rec.reason = fd_end_, fd_end_
                    self._assemble_and_arbitrate(now_ns, t, rear, 0.0, 0.0, True, rec, sink=True)
                    return
            self._b_off_watch(t, rear)  # 3b-1: before the command, which the off tracker may fail
            cusp_wait_ = self._cusp_stand(now_ns, t)
            if cusp_wait_ is not None:
                # PR-a 3: a cusp stall stands -- no stall branch, command or arrival this tick (the core's command
                # would raise on the tracker's failure); a wait frame (wheels 0) instead
                arrival_wait = cusp_wait_
            else:
                stall_ = core.docking_and_stall(t, rear, tracking, self.speed.signed_mps, TICK_S, self.loaded())
                tracking, rear = stall_.tracking, stall_.rear
                recover_ = core.cusp_and_observe_recovery(t, rear, tracking, self.speed.signed_mps, TICK_S,
                                                          stall_.d7_docking_, stall_.d7_owned, 0)
                tracking, rear = recover_.tracking, recover_.rear
                command_ = core.command(t, rear, None, tracking, self.speed.signed_mps, dwell_hold, False,
                                        safety_hold)
                fd_end_ = self._first_drive_end(now_ns)
                if fd_end_ is not None:
                    # 10b-2 (plan decision 2): the first moving DRIVE not proven applied -- the start attempt ends
                    cmds.terminate("failed", t, fd_end_)
                    self._mark_stop()
                    rec.branch, rec.reason = fd_end_, fd_end_
                    self._assemble_and_arbitrate(now_ns, t, rear, 0.0, 0.0, True, rec, sink=True)
                    return
                dock_end_ = core.docking_end(t, rear, tracking)
                if dock_end_ is not None:
                    # docs/plans/2026-12-17-insert-follow-slam.md 3: the forks outside the pocket's margin or the SLAM's
                    # answers never agreeing -- before this tick's arrival, wheels 0 in this tick
                    self._docking_end_row(now_ns, dock_end_)
                    cmds.terminate(dock_end_[0], t, dock_end_[1])
                    self._mark_stop()
                    rec.branch, rec.reason = dock_end_[1], dock_end_[1]
                    self._assemble_and_arbitrate(now_ns, t, rear, 0.0, 0.0, True, rec, sink=True)
                    return
                if self._insert_aside(now_ns):
                    # nothing of the pocket has begun: no field recovery, and the record of it closes as withdrawn
                    core.cargo.not_entered()
                    self._withdrawn_close(now_ns, cmds.mission_id)
                    cmds.terminate("failed", t, GO_ASIDE)
                    self._mark_stop()
                    rec.branch, rec.reason = GO_ASIDE, GO_ASIDE
                    self._assemble_and_arbitrate(now_ns, t, rear, 0.0, 0.0, True, rec, sink=True)
                    return
                if (core.mission_kind == "B" and ms.phase == "approach" and self.frozen is not None
                        and self.frozen.kind == "B" and self._b_off_path(rear)):
                    # 10b-2: B's own path bounds (cross-track, heading to the local segment) -- the mission ends,
                    # wheels 0 in this tick
                    cmds.terminate("failed", t, "b_off_path")
                    self._mark_stop()
                    rec.branch, rec.reason = "b_off_path", "b_off_path"
                    self._assemble_and_arbitrate(now_ns, t, rear, 0.0, 0.0, True, rec, sink=True)
                    return
                requested_speed, curvature, tracking, rear = (command_.requested_speed, command_.curvature,
                                                              command_.tracking, command_.rear)
                dwell_hold, safety_hold = command_.dwell_hold, command_.safety_hold
                if (tracking.status == "arrived" and self.operating and ms.phase == "approach"
                        and core.mission_kind != "B"  # 10b-2: B ends here, no insert
                        and rca.remaining_s(self.run_deadline_ns, int(self.clock())) < self.insert_time_min_s):
                    # U3b-1 (plan 2.2): too little run time for the insert -- its entry is withheld, a wait frame
                    arrival_wait = "run_time_short:insert"
                elif tracking.status == "arrived" and (core.slam_jump_why() or core.insert_side_why()) is not None:
                    arrival_wait = core.slam_jump_why() or core.insert_side_why()  # the next answers say first
                elif tracking.status == "arrived":
                    self._stop_clock_close(t)  # PR-b 4+0: an end stall's wait ends with the arrival
                    self._ls_leg_end = self.loaded()  # C2b: a planned loaded leg end's deceleration
                    arrival_ = core.arrive(t, tracking)
                    if arrival_.rear is not None:
                        rear = arrival_.rear
                    arrival_wait = getattr(arrival_, "wait", None)
                    if ms.phase == "approach_stopped" and cmds.terminate("done", t, "approach_only_done"):
                        # 10b-2: B's normal end, once -- no motion in this tick (a pending moving frame's
                        # continuation is refused by the stop); the collection below takes the common latch
                        self._mark_stop()
                        self._b_done_note(t)
                        requested_speed, curvature, dwell_hold = 0.0, 0.0, True
        else:
            mon_ = core.hooks.cusp_monitor() if hasattr(core.hooks, "cusp_monitor") else None
            if mon_ is not None and hasattr(mon_, "note_request"):
                mon_.note_request(0.0, self.odom_travel, held=True)  # PR-b 4+0: a tick without follow cuts the windows
        if core.jobs is not None and not plan_wait_ and core.job_pending():
            plan_wait_ = True
        self._lift_before = float(ms.lift_command)  # undone if the output turns into a wait at the first byte
        ramp_hold = layer_stop is not None or self._stale_read or self._rate_hold is not None \
            or self._start_retry is not None or (
            permit.state in (ra.READY, ra.DRIVING) and (ready_wait or "").startswith("wait:"))
        if (self._stale_read and ready_wait is None and layer_stop is None and self._rate_hold is None
                and self._start_retry is None and not paused_ and not plan_wait_
                and permit.state in (ra.READY, ra.DRIVING) and self._lift_needs_no_pose(now_ns)):
            core.lift_on_while_stale(TICK_S)
        out_before = (bool(core.cargo.pocket_entered), cmds.mission_id)  # PR-a 7: the withdrawn answer's edge
        stepped_ = not ramp_hold and not paused_ and (not plan_wait_ or core.lift_ramps_in_plan_wait())
        if (ms.phase == "insert" and stepped_ and not self._insert_moving and self._raised_insert_lift_off()
                and permit.state in (ra.READY, ra.DRIVING) and not self._stale_read):
            # 17-a (Codex impl r1 P2-1, r2): the forks left the pick height before the insert's next moving frame (its
            # first or a resume) -- the raised failure, holding where they stand; this tick's request never goes out
            core.raised_insert_lift_lost(t)
        if ms.phase == "settle" and stepped_ and core._raised_settle_on():  # noqa: SLF001
            pass  # raised drop 4: the settle counts its own wheel stand through ``raise_stand``
        elif ms.phase != "raise_pick" or not stepped_:
            self._raise_reset = True  # 17-a: a skipped tick (or another phase) starts the wheel stand again
        elif permit.state in (ra.READY, ra.DRIVING) and not self._stale_read:
            dock_end_ = core.docking_end(t, rear, None)
            if dock_end_ is not None:
                # as at the approach's end: nothing entered, the cargo free
                self._docking_end_row(now_ns, dock_end_)
                cmds.terminate(dock_end_[0], t, dock_end_[1])
                self._mark_stop()
                rec.branch, rec.reason = dock_end_[1], dock_end_[1]
                self._assemble_and_arbitrate(now_ns, t, rear, 0.0, 0.0, True, rec, sink=True)
                return
            core.raise_pick_wait(t)  # 17-a (plan 1.5): stands (no tracker: wheels 0) and lifts on the wheel stand
        else:
            self._raise_reset = True
        if not stepped_:
            core.operator_watch(t)  # an open check whose precondition broke goes now, not when the step resumes
        elif core.lift_and_timers(t, TICK_S):
            # the full transport reached complete (transport plan PR-a 8): the mission ends done in this tick -- no
            # moving candidate, no older frame finished after it; the collection below takes it through the common
            # latch. (S10 never gets here: it ends at the lift.)
            if ms.phase == "complete" and cmds.terminate("done", t, "complete"):
                self._mark_stop()
                requested_speed, curvature, dwell_hold = 0.0, 0.0, True
        if out_before[0] and not core.cargo.pocket_entered and cmds.mission_id == out_before[1]:
            self._withdrawn_close(now_ns, out_before[1])
        if (not plan_wait_ and core.jobs is not None and core.real_transport_core() and stepped_
                and core.job_pending()):
            # transport plan PR-b 1 (Codex PR-b round 4 P2-2): a plan the timers step asked this tick (the withdraw's
            # check after the settled confirmation) waits from this tick, as one asked before it
            plan_wait_ = True
        if core.take_s10_stop() is not None:
            rec.branch = "s10"
            self._assemble_and_arbitrate(now_ns, t, rear, 0.0, 0.0, True, rec, sink=True)
            return
        play_wait_ = getattr(self.kin, "play", None) is not None and core.real_play_gate(t, requested_speed)
        steer_ = None
        if (tracking is not None and arrival_wait is None and not plan_wait_ and not paused_ and not self._stale_read
                and not play_wait_ and permit.state in (ra.READY, ra.DRIVING)):
            # (after the play gate, Codex r6 P2: the prefix's own direction and load set at the confirmed standstill
            # before the stage judges the wheel -- the gate asked with the tracker's request, not the stage's zero)
            # docs/plans/2026-12-11-real-blocked-escape.md section 8: an installed backoff prefix first stands (the stop
            # confirmed) and steers to its own curvature with the wheels at zero; the permission then asks its arc at
            # the steering the wheels hold
            if getattr(core.options, "real_cusp_presteer", False) or self._link_play() is not None:
                # docs/plans/2026-12-19-cusp-presteer.md: a new transport / return leg's first valid request judges it
                # (with the measured play table by itself: docs/plans/2026-12-22-operating-link-play.md 3a)
                self._cusp_presteer_judge(t, tracking, requested_speed, curvature,
                                          dwell_hold or safety_hold or cusp_hold)
            steer_ = self._backoff_steer(t, requested_speed, dwell_hold or safety_hold or cusp_hold)
            if steer_ is not None:
                st_ = core.backoff_steer
                if st_ is not None and st_.get("kind") == "cusp":
                    self._presteer_frame = (int(now_ns), int(st_["leg"]), steer_[0],  # plan r2 P2-5: the HIL's tie
                                            float(st_["since_s"]))
                requested_speed, curvature = 0.0, steer_[1]
                dwell_hold = steer_[0] in ("stop", "hand")  # the hand-over frame keeps the steering where it is
        steering_ = steer_ is not None and steer_[0] in ("hand", "steer")
        if steering_:
            # section 8 (Codex r4 P1): this tick's frame is a standing steer -- the core cuts its wheels to zero and
            # ``_auto_drive`` holds the lift at its fresh measurement
            core.standing_steer_t, self._steer_frame_ns = t, int(now_ns)
        if play_wait_:
            # the play compensation's segment, before its permission (PR-1b): a new direction or load waits standing
            # for the confirmed standstill that sets it -- on wait frames (below), wheels 0 at once, so nothing of the
            # new segment goes out under the old setting (Codex PR-1b r1-r3 P2)
            requested_speed, curvature, dwell_hold = 0.0, 0.0, True
        self._steer_wanted = float(curvature)  # ``steer_reach``: what a DRIVE of this tick would steer to
        self._steer_told, self._push_t = None, t  # what this tick's permission is asked with (3b: no push past it)
        # the wheels' curvature: through the play compensation's wheel estimate when it is on (PR-1b)
        kappa = float(self.kin.held_wheel_curvature((self._measured_steering() or 0.0,)) or 0.0)
        obstacle_hold = obstacle_zero_ = False
        perm_ = perm_at_ = None
        if (not paused_ and core.obstacle is not None and ms.phase in core.trackers and not plan_wait_ and not steering_
                and (self._permission_needed(requested_speed) or self._c1_stretch())):
            rec.mark("follow")
            perm_ = core.permission(t, rear, kappa, requested_speed, self.loaded(), None)
            rec.mark("permission")
            perm_at_ = (ms.phase, self._layer_key())  # PR-c1 C1: the key the limit was asked under
            requested_speed, obstacle_hold = perm_.requested_speed, perm_.obstacle_hold
            obstacle_zero_ = float(getattr(perm_, "allowed", 1.0)) == 0.0
            self._ls_trigger = self._ls_trigger or obstacle_zero_  # C2b: a zero limit is a stop to record
            if core.stop_need is not None and core.stop_need.get("kind") == "blocked":
                # 8.1 follow-up (Codex impl r1 P2-1): a blocked need the permission opened this tick waits from this
                # tick -- no live leg is asked beside it
                plan_wait_ = True
        elif (plan_wait_ or paused_) and core.obstacle is not None and not paused_:
            watch_ = core.permission_watch(t, rear, kappa, self.loaded())
            obstacle_hold = watch_.obstacle_hold
        after_ = getattr(self, "_presteer_after", None)
        if after_ is not None:
            tr_now_ = core.trackers.get(ms.phase)
            if (core.commands.mission_id != after_["mission"] or tr_now_ is None or tr_now_ is not after_["tracker"]
                    or int(tr_now_.leg_index) != after_["leg"]):
                self._presteer_after = after_ = None
        if (after_ is not None and self._link_play() is None and self._axis is not None and requested_speed != 0.0
                and not obstacle_hold and not dwell_hold and not plan_wait_ and not paused_
                and self._presteer_would_trip(curvature)):
            # docs/plans/2026-12-19-cusp-presteer.md 4 (Codex r7-r8 P1): a leg the stage steered, back from a wait whose
            # axis watch is on (before or after its first move: the steering may still be on its way) -- the permission
            # allowed the move, so this tick's frame is the hand-over (wheels 0 at the held steering) that ends the
            # watch; the next tick drives. Kept for the whole leg.
            requested_speed, dwell_hold = 0.0, True
            core.standing_steer_t, self._steer_frame_ns = t, int(now_ns)
            self._presteer_frame = (int(now_ns), after_["leg"], "hand", after_["stage_s"])
        if paused_:
            pt_ = core.paused_tick(t, rear, kappa, self.loaded())
            rear, obstacle_hold = pt_.rear, pt_.obstacle_hold
            requested_speed, curvature, dwell_hold = 0.0, 0.0, True
        elif plan_wait_ or self._stale_read:
            # (refusal bundle 1 plan 2.4: the SLAM stale wait asks no leg on its pose -- the wait's end does)
            requested_speed, curvature, dwell_hold = 0.0, 0.0, True
        elif core.live_leg(t, rear, self.loaded()):
            requested_speed = 0.0
            if core.jobs is not None and core.real_transport_core() and core.job_pending():
                plan_wait_ = True  # PR-b 3 (Codex PR-b round 1 P2-2): the plan asked this tick waits from this tick
        c1_wait_ = None
        self._c1_key = perm_at_  # the (phase, key) this tick's limit was asked under (None: not asked)
        if not paused_ and not plan_wait_ and not steering_ and self._c1_stretch():
            # transport plan PR-c1 C1 (b)-(c): where the permission does not act, the same tick's layer limit is the
            # final DRIVE cap, applied after follow / arrive / lift_and_timers / live_leg -- under the key it was asked
            # with (a transition since then waits for the new key's answer: no old-key cap, Codex PR-c round 1 P1-1);
            # a zero is an obstacle hold on a wait frame
            # the final state's context too (Codex PR-c1 impl round 1 P1-1): the request was refreshed at the tick
            # head; a leg, phase or load change since leaves it -- and its installed result -- on the old context
            stale_ = self.real_layer is not None and self._layer_context() != self._layer_asked
            if perm_ is None or perm_at_ != (ms.phase, self._layer_key()) or stale_:
                c1_wait_ = "cap_key_wait"
                self._cap_zero_note(t, ("key_wait", None, "cap_key_wait", self._layer_key()))
            else:
                cap_ = float(perm_.allowed)
                prev_ = core.obstacle.get("permission_cap")
                if prev_ is not None and prev_[0] == t:
                    cap_ = min(cap_, float(prev_[1]))
                core.obstacle["permission_cap"] = (t, cap_)
                if cap_ == 0.0:
                    obstacle_hold, c1_wait_ = True, "cap_zero"
                    basis_ = getattr(perm_, "limit_basis", None) or ("layer", getattr(perm_, "direction", None))
                    self._cap_zero_note(t, (basis_[0], basis_[1], str(perm_.why), perm_at_[1]))
                else:
                    self._cap_zero_last = None
                # 8.1 follow-up D1 scope (Codex plan r3 P2): a zero cap for an occupied cell on the delivery straight is
                # the goal's own approach -- its second is warned obstacle_at_goal, no plan asked
                core.blocked_cap_tick(t, rear, cap_ == 0.0 and str(perm_.why) in ("occupied", "unknown"),
                                      str(perm_.why))
                if cap_ == 0.0 and core.obstacle_evidence():
                    # 8.1 (Codex impl round 3 P2-1): a refusal the traced evidence shows, whatever the final reason
                    # (an occupied arc one way under the other way's direction_unsure) -- an end stall's arrival
                    # stands clear of it
                    core.note_end_refusal(t)
        else:
            self._cap_zero_last = None
        note_ = getattr(core.hooks.cusp_monitor(), "note_obstacle", None) if hasattr(core.hooks, "cusp_monitor") \
            else None
        # 8.1 (docs/plans/2026-12-08-real-leg-end-creep.md): a hold the leg end's slack decided is not the obstacle
        # side's -- the cusp watch times it (END_HOLD_S) and its stop is not withdrawn on that hold's wait
        end_hold_ = getattr(core, "end_hold_t", None) == t and layer_stop is None
        self._end_hold_now = end_hold_
        if note_ is not None:
            # the next tick's cusp watch: a stand the obstacle side holds is the layer's (Codex PR-a ind. round 1 P2-2;
            # after the permission's branches, round 3 P2-1)
            owned_ = bool(obstacle_hold or obstacle_zero_ or layer_stop is not None) and not end_hold_
            # docs/plans/2026-12-18-swing-creep.md (Codex impl round 3 P2-1): a zero limit that is only the layer
            # waiting for its snapshot or a scan is told apart -- the swing creep's no-motion run goes on across it
            waiting_ = (owned_ and not obstacle_hold and layer_stop is None
                        and getattr(perm_, "why", None) in ("snapshot_installing", "scan_stale"))
            if end_hold_:
                note_(owned_, end_hold=True)
            elif waiting_:
                note_(owned_, waiting=True)
            else:
                note_(owned_)
        # 8.1 (Codex impl round 1 P2-1): the end watch's stop decided this tick makes its own zero request, which the
        # permission asks both ways without the slack (direction_unsure) -- not an obstacle's wait unless the
        # permission met one (a blocked arc or path, stale evidence) or the layer stopped
        self._end_stall_kept = (perm_ is not None and layer_stop is None and not core.obstacle_evidence()
                                and self._end_stall_new())
        if ((obstacle_hold or obstacle_zero_ or layer_stop is not None) and not end_hold_
                and not self._end_stall_kept):
            # PR-b 4+0 (Codex PR-b round 22 P2): this tick's stand is the obstacle side's (its zero limit with or
            # without a hold, or a layer stop) -- a stall the monitor decided in this tick's follow is withdrawn
            self._withdraw_stall_this_tick()
        self._wait_reason = None
        if permit.state in (ra.READY, ra.DRIVING):
            if layer_stop is not None:
                requested_speed, curvature, dwell_hold = 0.0, 0.0, True
                self._wait_reason = f"layer:{layer_stop}"
            elif arrival_wait is not None:
                requested_speed, curvature, dwell_hold = 0.0, 0.0, True
                self._wait_reason = arrival_wait  # the wait frame: wheels 0 at once, the old queue dropped
            elif gate_.releasing or self._release_scheduled():
                # transport plan PR-a 5 (Codex round 17 P2): the hold's deferred release stands on wait frames -- no
                # continuation of an earlier moving DRIVE while the release waits (the extract's allowance holds)
                requested_speed, curvature, dwell_hold = 0.0, 0.0, True
                self._wait_reason = "slam_release"
            elif c1_wait_ is not None:
                requested_speed, curvature, dwell_hold = 0.0, 0.0, True
                self._wait_reason = c1_wait_  # PR-c1 C1 (c): the wait frame, not a zero that keeps the old motion
            elif steer_ is not None and steer_[0] == "stop":
                self._wait_reason = "backoff_steer_stop"  # section 8: the stand before the steer, on wait frames
            elif play_wait_:
                self._wait_reason = "play_segment"  # the wait frame: no decaying DRIVE of the old segment
            elif plan_wait_:
                self._wait_reason = "plan_wait"
        self._assemble_and_arbitrate(now_ns, t, rear, requested_speed, curvature, dwell_hold, rec,
                                     obstacle_hold=obstacle_hold, cusp_hold=cusp_hold, safety_hold=safety_hold)

    def _feed_depth(self, now_ns: int, t: float) -> None:
        """The D5 depth feed (design 2.2 4): each new frame of this mission, phase and correction, younger than the
        check's own age limit and covered by a continuous pose interval, goes to ``add_frame`` at its interpolated
        pose; the still-frame wait is released only by a frame the check took as new, acquired after the wait began
        and inside the still span."""
        core, pocket = self.core, self.core.pocket
        check = pocket.get("check")
        if self.depth_source is None or check is None or getattr(check, "bypass", False):
            return  # 5d (7.2): under the D5 bypass the depth source is not read at all
        if pocket.get("await_still_frame"):
            if self._wait_started_s is None:
                self._wait_started_s = t
        else:
            self._wait_started_s = None
        applied = tuple(float(v) for v in (core._applied_now() or (0.0, 0.0, 0.0)))  # noqa: SLF001
        max_age = float(getattr(getattr(check, "config", None), "frame_max_age_s", 0.2))
        lag = float(getattr(getattr(check, "config", None), "frame_lag_s", 0.0))
        for frame in self.depth_source.frames(now_ns):
            stamp = float(frame.stamp_s)
            if (frame.mission_gen != core.commands.mission_gen or frame.phase != core.ms.phase
                    or tuple(float(v) for v in frame.correction) != applied):
                continue
            if stamp > t + 1e-6 or stamp <= float(getattr(check, "last_new_s", -math.inf)) \
                    or t - (stamp - lag) > max_age:
                continue
            at_ = self._pose_at(stamp, applied)
            if at_ is None:
                continue  # no continuous pose interval covers it (or no valid lift then)
            rear_at, speed_at, yaw_rate_at, lift_at = at_
            # the frame's own motion and lift at its acquisition, not this tick's (Codex 4c impl P1-15)
            out = check.add_frame(stamp, frame.depth, rear_at, speed_mps=speed_at, yaw_rate_rps=yaw_rate_at,
                                  lift_m=lift_at)
            pocket["frames_read"] = pocket.get("frames_read", 0) + 1
            still_from = None if self.still_since_ns is None else self._t(self.still_since_ns)
            if (pocket.get("await_still_frame") and (out or {}).get("new") and self._wait_started_s is not None
                    and stamp >= self._wait_started_s and still_from is not None and stamp >= still_from
                    and t - (stamp - lag) <= max_age):
                pocket["await_still_frame"] = False
                pocket["still_frame_s"] = stamp

    def _pose_at(self, stamp: float, correction=None):
        """The pose interpolated at ``stamp`` over a continuous interval, with the motion bounding it: the larger
        speed bound of its two ends, the interval's yaw rate (at least the bound of either neighbouring interval) and
        the lift nearer in time -- None when no continuous interval covers it or the lift was not valid then."""
        # only adjacent poses both under the frame's own SLAM correction (round 2 P1-8): a pose of another correction
        # between two of its own breaks the interval (round 3 P1-4) -- such a pose is kept, marked not continuous
        h = [e[:5] if correction is None or e[5] == tuple(correction) else (e[0], e[1], False, e[3], e[4])
             for e in self.pose_history]

        def rate(i):
            if i < 0 or i + 1 >= len(h) or not (h[i][2] and h[i + 1][2]) or h[i + 1][0] <= h[i][0]:
                return 0.0
            d = h[i + 1][1][2] - h[i][1][2]
            return abs(math.atan2(math.sin(d), math.cos(d))) / (h[i + 1][0] - h[i][0])

        for i, ((t0, p0, c0, v0, l0), (t1, p1, c1, v1, l1)) in enumerate(zip(h, h[1:])):
            if t0 <= stamp <= t1 and c0 and c1:
                a = 0.0 if t1 <= t0 else (stamp - t0) / (t1 - t0)
                lift = l0 if a < 0.5 else l1
                if lift is None:
                    return None
                return (tuple(p0[k] + a * (p1[k] - p0[k]) for k in range(3)), max(v0, v1),
                        max(rate(i - 1), rate(i), rate(i + 1)), float(lift))
        if h and abs(h[-1][0] - stamp) < 1e-9 and h[-1][2] and h[-1][4] is not None:
            return h[-1][1], h[-1][3], rate(len(h) - 2), float(h[-1][4])
        return None

    C1_PHASES = ("extract", "withdraw", "transport")  # PR-c1 C1: where a non-acting stretch takes the final cap
    _speed_now = False  # C2b: the speed was computed this tick (a head that returned early leaves the last one)
    _cap_zero_last = None  # C2a: the (check, direction, reason, key) of the zero cap last recorded
    _cap_zero_now = None  # PR-c2: (check, direction, reason) of the zero cap judged this tick, else None
    inside_free_start_check = False  # PR-c2 4b: the operating client warns at the start what row 4b cannot free
    inside_free_start_issues: dict | None = None  # PR-c2 4b: what that start check found (None: not judged)
    _status_results = 0  # PR-c2: the session results the last real_status carried
    _cap_zero_row = None  # C2a: this tick's row, emitted after the assembly with its final send
    standstill = None  # PR-c2 C-hw: the StandstillScans the run feeds raw scans to (None: no record)
    insert_depth = None  # B3: the InsertDepthObserver of an ``observe`` run (None: off)
    _outstanding_kind = None  # (serial, kind, MCU deadline): the latest ``port.outstanding`` look ``_still`` made
    _look_serial = 0
    _id_states = ()  # the STATE entries not yet judged: (entry, state, gens at receipt, looks made before receipt)
    _id_last_state = None  # the last StateEntry offered
    _id_seen = 0
    _id_src_gen = None  # the replay source's last producer generation seen on a scan, and its changes so far
    _id_src_changes = 0
    _id_open = None  # (mission id, insert start s) while the observer holds an insertion open
    _id_scan_serial = 0

    # --- B3 (docs/plans/2026-12-11-real-insert-depth-observe.md): the insert-depth check observed; nothing here
    # changes a command, every call is inside a try and an error is a record row
    def _insert_depth_gens(self) -> tuple:
        imu = getattr(self, "imu_watch", None)
        return (int(self.odom_gen), int(self.scan_boundaries) + int(self._id_src_changes),
                int((getattr(imu, "counts", None) or {}).get("generation", 0)))

    def _insert_depth_error(self, where: str, exc: Exception) -> None:
        self._emit({"t": "insert_depth_real", "reason": f"exception:{where}:{type(exc).__name__}:{exc}"})

    def _insert_depth_state(self, entry, state, rx_ns: int) -> None:
        """Each STATE's history entry kept with its generations as received; judged at the tick's insert-depth step."""
        self._id_states = (*self._id_states, (entry, state, self._insert_depth_gens(), self._look_serial))

    def _insert_depth_states(self, now_ns: int) -> None:
        """Each STATE judged by the first look ``_still()`` made after its receipt, as ``_still`` judges its samples
        (Codex impl rounds 1-3 P2-1): no movable command outstanding at that look (a look of its own would move the
        port's settled-since) and measured on the MCU clock after the movable frames' MCU deadline known at that look
        (a DRIVE sent later in the tick does not reach back). A STATE received after the newest look waits for the
        next. Then an odometry or scan boundary seen after the last STATE (a scan boundary or a replay producer change read
        after this tick's STATEs, round 3 P2-2) is offered as a zero-length, unsettled entry: no stand runs across it."""
        look = self._outstanding_kind
        ready = [p for p in self._id_states if look is not None and p[3] < look[0]]
        self._id_states = tuple(p for p in self._id_states if not (look is not None and p[3] < look[0]))
        try:
            from forklift_core.live.insert_depth_real import StateEntry

            for entry, state, gens, _ in ready:
                until = look[2]
                settled = look[1] == "settled" and (until is None or int(state.mcu_time_us) > until)
                lift = float("nan") if lift_of(self, state) is None else float(lift_of(self, state))
                lo, hi, pose, cont, incl = entry[:5]
                self._id_last_state = StateEntry(float(lo), float(hi), tuple(float(v) for v in pose), bool(cont),
                                                 bool(incl), lift, bool(settled), gens)
                self.insert_depth.offer_state(self._id_last_state)
            last, gens = self._id_last_state, self._insert_depth_gens()
            if last is not None and tuple(last.gens)[:2] != gens[:2]:  # an IMU-only change stays tilt_unknown
                self._id_last_state = StateEntry(last.hi, last.hi, last.pose, False, False, last.lift_m, False, gens)
                self.insert_depth.offer_state(self._id_last_state)
        except Exception as exc:  # noqa: BLE001
            self._insert_depth_error("state", exc)

    def _insert_depth_imu(self, lo, hi, accel) -> None:
        try:
            from forklift_core.live.insert_depth_real import ImuSample

            self.insert_depth.offer_imu(ImuSample(self._insert_depth_gens()[2], self._t(int(lo)), self._t(int(hi)),
                                                  tuple(float(x) for x in accel)))
        except Exception as exc:  # noqa: BLE001
            self._insert_depth_error("imu", exc)

    def insert_depth_source_gen(self, src) -> None:
        """A replay source's producer generation (None: none), per scan or the newest it told SLAM -- a change is a
        boundary for the observer, also when the new generation's scans never reach the layer (round 2 P2-2)."""
        if src is not None and src != self._id_src_gen:
            if self._id_src_gen is not None:
                self._id_src_changes += 1
            self._id_src_gen = src

    def insert_depth_scans(self, scans, told_gen=None) -> None:
        """The run's raw layer scans (core-second beam times, per-beam limits) as the observer's scans; then the
        source's newest told generation."""
        try:
            from forklift_core.live.insert_depth_real import RealScan as IdScan

            rmin = float(self.real_layer.grid_config.range_min_m) if self.real_layer is not None else 0.0
            for sc in scans:
                self.insert_depth_source_gen(getattr(sc, "source_gen", None))
                self._id_scan_serial += 1
                n = len(sc.ranges_m)
                lim = sc.limit_m if sc.limit_m is not None else np.full(n, np.inf)
                self.insert_depth.offer_scan(IdScan(float(sc.first_s), float(sc.last_s), sc.angles_rad, sc.ranges_m,
                                                    sc.valid, sc.self_hit, lim, rmin, self._insert_depth_gens()[1],
                                                    self._id_scan_serial))
            self.insert_depth_source_gen(told_gen)
        except Exception as exc:  # noqa: BLE001
            self._insert_depth_error("scan", exc)

    def _insert_depth_end(self, t: float, *, lifted: bool, reason: str | None = None) -> None:
        core = self.core
        candidate = False
        if lifted:
            rec = core.state.get("c_mission") or core.state.get("a_mission") or {}
            off = rec.get("insert_end_off_target")
            off = off is not None and float(off.get("time_s", -1.0)) >= self._id_open[1]
            reason, candidate = ("insert_end_off_target", False) if off else ("path_end", True)
        self.insert_depth.insert_ended(t, lifted=lifted, odom=tuple(self.odom_pose), reason=str(reason),
                                       candidate=candidate)
        self._id_open = None

    def _insert_depth_tick(self, now_ns: int) -> None:
        """The core's insert transitions this tick (after the send, before the collection): into ``insert`` the
        insertion opens with the odometry, the map rear and the insert goal of this tick; out of it to ``lift`` it
        ends lifted, any other way out (a refusal, a cancel, the mission's end) ends it without a lift. Then the
        observer's rows, files and warnings."""
        ob = self.insert_depth
        if ob is None:
            return
        self._insert_depth_states(now_ns)
        try:
            from forklift_core.mission.commands import ACTIVE

            core, cmd = self.core, self.core.commands
            t = self._t(int(now_ns))
            trs = core.state.get("transitions") or []
            if len(trs) < self._id_seen:
                self._id_seen = 0  # a new core state (the end reset)
            new, self._id_seen = trs[self._id_seen:], len(trs)
            for tr in new:
                # the core appends a row before it changes the phase: the newest row whose phase never changed (an
                # exception between) is neither a start nor an end (Codex impl rounds 1-2 P2-3)
                failed = tr is trs[-1] and core.ms.phase != tr.get("to")
                if tr.get("to") == "insert" and tr.get("from") != "insert" and not failed:
                    if self._id_open is not None:
                        self._insert_depth_end(float(tr["time_s"]), lifted=False, reason="insert_again")
                    goal = tuple(float(v) for v in core.paths["insert"].poses[-1])
                    ob.insert_started(float(tr["time_s"]), odom=tuple(self.odom_pose),
                                      rear=tuple(float(v) for v in core.hooks.rear()), goal=goal,
                                      mission_id=cmd.mission_id, mission_gen=cmd.mission_gen)
                    self._id_open = (cmd.mission_id, float(tr["time_s"]))
                elif (tr.get("from") == "insert" and tr.get("to") != "insert" and self._id_open is not None
                      and not (failed and core.ms.phase == "insert")):
                    lifted = tr.get("to") == "lift"
                    self._insert_depth_end(float(tr["time_s"]), lifted=lifted,
                                           reason=None if lifted else f"to:{tr.get('to')}")
            if self._id_open is not None and (cmd.mission_id != self._id_open[0] or cmd.status not in ACTIVE
                                              or core.ms.phase != "insert"):
                self._insert_depth_end(t, lifted=False, reason=str(cmd.end_reason or f"left_insert:{core.ms.phase}"))
            for ev in ob.poll(t, mission_id=cmd.mission_id, mission_gen=cmd.mission_gen):
                self._insert_depth_event(t, ev)
        except Exception as exc:  # noqa: BLE001 -- the observation never holds the tick
            self._insert_depth_error("tick", exc)

    def _insert_depth_event(self, t: float, ev: dict) -> None:
        kind = ev.get("kind")
        if kind == "warning":
            self.warn(t, ev["key"], {"serial": ev.get("serial")}, key=ev.get("serial"))
        else:
            self._emit({k: v for k, v in ev.items() if k != "kind"})

    def insert_depth_close(self) -> None:
        """At the run's end (after the closing and the device's release): the worker shut, the last rows emitted."""
        ob, self.insert_depth = self.insert_depth, None
        if ob is None:
            return
        try:
            evs = ob.close(self._t(int(self.clock())))
        except Exception as exc:  # noqa: BLE001
            self._insert_depth_error("close", exc)
            return
        for ev in evs:
            if ev.get("kind") != "warning":
                self._emit({k: v for k, v in ev.items() if k != "kind"})
    _ops_seen = 0  # PR-c2 C-hw: the core's operator_checks entries already looked at
    STANDSTILL_KINDS = ("lifted", "settled")

    def _standstill_tick(self) -> None:
        """PR-c2 C-hw (Cx4-P2-2): a ``lifted`` or ``settled`` confirmation the core took this tick -> one
        ``standstill_scan`` row, judged on this tick's still span (computed at the head, before any motion the
        confirmation releases). A record only: nothing here holds the tick or the transport."""
        if self.standstill is None:
            return
        try:
            checks = self.core.state.get("operator_checks") or []
            if len(checks) < self._ops_seen:
                self._ops_seen = 0  # a new core state (the end reset)
            new, self._ops_seen = checks[self._ops_seen:], len(checks)
            for c in new:
                if c.get("event") != "confirm" or c.get("kind") not in self.STANDSTILL_KINDS:
                    continue
                since = None if self.still_since_ns is None else self._t(self.still_since_ns)
                lift = [(self._t(x.host_ns), float(lift_of(self, x.state))) for x in self.samples]
                self._emit(self.standstill.confirm(c["kind"], c["serial"], t_s=float(c["time_s"]),
                                                   still_since_s=since, lift_samples=lift))
        except Exception as exc:  # noqa: BLE001 -- the record never holds the tick (design 10.3)
            self._emit({"t": "standstill_scan", "reason": f"exception:{type(exc).__name__}:{exc}"})

    def _inside_free_sample(self, state, rx_ns: int) -> None:
        """PR-c1 C5: one received STATE's lift evidence for the inside-body gate -- its receipt and delay bound on the
        loop's clock (the bound the head recorded for it; None when it has none: the gate is off over it)."""
        from forklift_core.live.inside_free_gate import LiftSample

        sd_ = self._sample_delay.get((int(state.boot_id), int(state.mcu_time_us)))
        delay = None if sd_ is None or sd_[1] is None or not math.isfinite(float(sd_[1])) else float(sd_[1])
        self.inside_free.note_sample(LiftSample(
            rx_s=self._t(rx_ns), delay_s=delay, boot_id=int(state.boot_id),
            vehicle_calibration=int(state.vehicle_calibration), count=int(state.lift_count),
            origin=int(state.lift_origin_count), epoch=int(state.lift_epoch), status=int(state.lift_status),
            age_us=int(state.lift_count_age_us), mcu_time_us=int(state.mcu_time_us),
            slot=int(getattr(state, "state_slot", 0)), lift_duty_e4=int(state.duty_e4[3]),
            # the transport's PairClock: the MCU age as a MONOTONIC duration (hostclock, v3)
            raw_link=getattr(self.delay_bound, "raw_of", None) is not None))

    LS_TRIGGER_REASONS = ("cap_zero", "hold:", "layer:")  # C2b: the wait frames that are a stop to record

    def _written_frames(self) -> list:
        """The frames written whole this tick, in order, as (kind, speed): a DRIVE by the kind it was booked as and its
        booked speed (None unbooked; the booked kinds are lower case: ``hold``, ``stop``, ...), any other frame by its
        own frame kind in upper case (``DISARM``, ``ARM``, ``STOP``) and None (Codex PR-c1 impl rounds 2-3 P2-2/P2-3)."""
        out = []
        for k, q in self._written_all:
            if k == "DRIVE":
                m_ = self._frame_motion.get(int(q) & 0xFFFF)
                out.append(("drive", None) if m_ is None else (str(m_[0]), float(m_[1])))
            else:
                out.append((str(k).upper(), None))
        return out

    def _loaded_stop_tick(self, now_ns: int, t: float, rec: TickRecord, written=None) -> None:
        """C2b (transport plan PR-c1): feed the loaded stop record one step -- the tick's zero limit, motion hold or
        STOP while loaded and moving, the frame actually sent, the reading's freshness, a moving frame written again
        (a resume before standstill) and a link loss. A record only: it never holds the tick."""
        core = self.core
        if not core.real_transport_core():
            return
        try:
            reason = str(rec.reason or "")
            disarm = rec.branch == "emergency" or self.permit.state in (ra.OFF, ra.LATCHED)
            trigger = (self._ls_trigger or disarm
                       or (rec.branch == "wait" and reason.startswith(self.LS_TRIGGER_REASONS)))
            # the frame actually written whole (Codex PR-c1 impl rounds 1-2 P2-3): none written is no stop sent
            sent = sent_of(self._written_frames() if written is None else written, wait=rec.branch == "wait")
            moving_ = any(self._frame_motion.get(int(q) & 0xFFFF, ("", 0.0, 0.0))[1] != 0.0
                          for q in self._written_now)
            fresh = bool(self.host.health(now_ns).fresh)
            perm_cfg = getattr(getattr(self.real_layer, "permission", None), "config", None)
            model = None if perm_cfg is None else {
                "latency_s": float(perm_cfg.stopping.latency_s), "decel_mps2": float(perm_cfg.stopping.decel_mps2),
                "margin_m": float(perm_cfg.stopping.margin_m)}
            if model is None:
                b_ = self._b_stop_model()
                model = {k: b_[k] for k in ("latency_s", "decel_mps2", "margin_m")}
            rows = self._loaded_stop.step(
                t, speed=float(self.speed.signed_mps), odom=float(self.odom_travel), loaded=self.loaded(),
                trigger=trigger, sent=sent, fresh=fresh, resumed=moving_ and not trigger,
                link_lost=(not fresh) or "link_stuck" in reason, model=model,
                odom_broken=bool(getattr(self, "_odom_broken", False)), speed_valid=bool(self._speed_now and self.speed.valid))
            if self._ls_leg_end:
                end_ = self._loaded_stop.leg_end(t, float(self.speed.signed_mps))
                if end_ is not None:
                    rows.append(end_)
            for row in rows:
                row["phase"], row["mission_id"] = core.ms.phase, core.commands.mission_id
                self._emit(row)
                if row.get("verdict") == "over":
                    self.warn(t, "loaded_stop_over_model", {"distance_m": row["distance_m"],
                                                            "model_m": row["model_m"],
                                                            "speed_mps": row["speed_mps"]}, key=row["time"])
        except Exception:  # noqa: BLE001 -- the record never holds the tick (design 10.3)
            pass

    MOTION_HOLD_ROW_S = 1.0  # D2: at most one motion_hold row a second while holds go on (the entry row first)
    MOTION_HOLD_KEYS = 8  # D2: by_limit keys kept per row, the rest counted under "other"
    _mh = None  # D2: the open stretch of holds -- last row's time, counts since it, the last diag
    _blocked_emitted = None  # D3: ids of the blocked replan rows already emitted

    def _motion_hold_tick(self, t: float, rec, written_) -> None:
        """D2: the permission's hold values of this tick (``state["motion_hold_diag"]``, taken here) with the tracker's
        own judgement of this tick's update and the cusp monitor -- a row on entry to a hold, then at most one a second
        while holds go on, each with the held / released ticks since the last row and the held ones counted per
        (deciding question's role, its answer's branch) with one answer each (Codex plan r2 P2-3); a released stretch
        over a second ends it with a closing row of its counts."""
        core = self.core
        diag = core.state.pop("motion_hold_diag", None)
        mh = self._mh
        if diag is None:
            if mh is not None:
                mh["released"] += 1
                if t - mh["last_t"] >= self.MOTION_HOLD_ROW_S:
                    if mh["held"]:
                        self._emit({"t": "motion_hold", "time": float(t), "end": True, "phase": core.ms.phase,
                                    "ticks": {"held": mh["held"], "released": mh["released"]},
                                    "by_limit": mh["by"]})
                    self._mh = None
            return
        qs_, k_ = diag.get("questions") or [], diag.get("decided_by")
        q_ = qs_[k_] if k_ is not None and k_ < len(qs_) else {}
        key, inputs_ = self._motion_hold_key(diag, q_)
        if mh is None:
            mh = self._mh = {"last_t": None, "held": 0, "released": 0, "by": {}}
        mh["held"] += 1
        by = mh["by"]
        if key not in by and len(by) >= self.MOTION_HOLD_KEYS:
            key = "other"
        slot = by.setdefault(key, {"ticks": 0, "why": diag.get("why"), "answer": q_.get("answer"),
                                   "asked_mps": q_.get("asked_mps"), "allowed": q_.get("allowed"), **inputs_})
        slot["ticks"] += 1
        if mh["last_t"] is not None and t - mh["last_t"] < self.MOTION_HOLD_ROW_S:
            return
        raw_ = core._raw_tracking  # noqa: SLF001 -- this tick's update only (Codex plan r2 P2-1)
        tracker_ = None
        if raw_ is not None and raw_.get("t") == float(t) and raw_.get("tracker") == diag.get("tracker_id"):
            tracker_ = {k: v for k, v in raw_.items() if k not in ("t", "tracker")}
        try:
            mon_ = core.hooks.cusp_monitor() if hasattr(core.hooks, "cusp_monitor") else None
        except Exception:  # noqa: BLE001 -- a record never stops the tick
            mon_ = None
        stop_ = getattr(mon_, "stop", None)
        cusp_ = {"stop": None if stop_ is None else core._diag_value(  # noqa: SLF001
            {k: v for k, v in dict(stop_).items() if k in ("reason", "phase", "leg", "t")}),
            "ready": core.real_cusp_ready is not None if hasattr(core, "real_cusp_ready") else None}
        row = {"t": "motion_hold", **{k: v for k, v in diag.items() if k != "tracker_id"}, "time": float(t),
               "tracker": tracker_, "cusp": cusp_, "ticks": {"held": mh["held"], "released": mh["released"]},
               "by_limit": by,
               "sent": f"{rec.branch}:{rec.reason}" if rec.reason else str(rec.branch or "none"),
               "written": [k for k, _v in written_]}
        self._emit(row)
        mh.update(last_t=float(t), held=0, released=0, by={})

    HELD_SIDE_M = 0.12  # the held cells' middle this far off the truck's own is a side
    _layer_rear = None  # where the truck is in the layer's map (``_layer_tick``)
    _held_side = None  # (when, why, side) of the last hold that named its cells

    def _held_side_tick(self, t: float) -> None:
        """This tick's zero, taken from the core: the places it named (``_note_occupied_cells``), whichever rule made it. A
        tick that asked for none leaves the last as it is (``_with_side`` forgets it after a second)."""
        held, self.core._held_xy = self.core._held_xy, None  # noqa: SLF001
        body, at = getattr(self.real_layer, "unloaded", None), getattr(self.real_layer, "as_installed", None)
        if held is not None and body is not None and at is not None and self._layer_rear is not None:
            self._note_held_side(t, held[0], held[1], at(self._layer_rear), (body.front_m - body.rear_m) / 2)

    def _note_held_side(self, t: float, why, places, rear, middle_m: float) -> None:
        """Which side of the truck the cells that hold it are on, for the page (docs/plans/2026-12-30-wall-end-beams.md: two mock
        runs stood 25 minutes before unseen cells and the page said only that the way ahead was not seen). ``rear``: the
        truck in the map the ``places`` are of."""
        self._held_side = None  # the hold before was for something else
        if not len(places):
            return
        dx, dy = (sum(float(q[k]) for q in places) / len(places) - float(rear[k]) for k in (0, 1))
        c, s = math.cos(rear[2]), math.sin(rear[2])
        u, v = dx * c + dy * s, dy * c - dx * s
        side = "" if abs(v) <= self.HELD_SIDE_M else "_left" if v > 0.0 else "_right"
        self._held_side = (float(t), why, ("front" if u >= middle_m else "rear") + side)

    def _with_side(self, wait: dict | None, t: float) -> dict | None:
        """``blocked_wait`` with the ``side`` of the hold it is about, when that hold named its cells within the last second."""
        held = self._held_side
        if wait is None or held is None or t - held[0] > 1.0 or held[1] != wait.get("why"):
            return wait
        return {**wait, "side": held[2]}

    @classmethod
    def _motion_hold_key(cls, diag: dict, q_: dict) -> tuple[str, dict]:
        """The ``by_limit`` slot of a held tick: the deciding question's role, its answer's branch and limiting term,
        the input that set the asked speed (Codex impl r1 P2-2) and the inputs over that question's allowed speed (Codex
        impl r2 P2; not by itself what must go for a release -- without an output the next question may be another,
        e.g. the slack's) -- so one cause per slot. Returns (key, inputs)."""
        ans_ = q_.get("answer") or {}
        inputs_ = cls._motion_inputs(diag, q_)
        return (f"{q_.get('role', 'none')}:{ans_.get('branch')}:{ans_.get('limited_by')}:{inputs_['source']}"
                f":over={inputs_['over']}"), inputs_

    @staticmethod
    def _motion_inputs(diag: dict, q_: dict) -> dict:
        """The possible-motion inputs in the deciding question's direction -- the speed reading's bound (when that
        direction is one it may have), the command in effect, the loop's outstanding output -- and which of them the
        asked speed equals (``source``, joined with ``+``; ``none`` when it is none of them, e.g. a driving request) and
        which of them are over the question's allowed speed (``over``)."""
        d_ = q_.get("direction")
        sp_ = diag.get("speed") or {}
        bound_ = float(sp_.get("bound") or 0.0) if d_ in (sp_.get("directions") or []) else 0.0
        c_ = float(diag.get("commanded") or 0.0)
        cmd_ = abs(c_) if d_ is not None and c_ != 0.0 and (1 if c_ > 0 else -1) == d_ else 0.0
        out_d = diag.get("outstanding") or {}
        out_ = float(out_d.get(d_, out_d.get(str(d_), 0.0)) or 0.0)
        a_ = q_.get("asked_mps")
        names = [] if a_ is None else [n for n, v in (("bound", bound_), ("command", cmd_), ("output", out_))
                                       if v > 0.0 and math.isclose(float(a_), v, rel_tol=1e-9, abs_tol=1e-12)]
        al_ = q_.get("allowed")
        over_ = [] if al_ is None else [n for n, v in (("bound", bound_), ("command", cmd_), ("output", out_))
                                        if v > float(al_)]
        return {"source": "+".join(names) or "none", "over": "+".join(over_) or "none", "bound": bound_,
                "commanded": cmd_, "outstanding": out_}

    def _blocked_rows_tick(self) -> None:
        """D3: each closed blocked replan row once, as ``blocked_replan`` (its cells and every submit's lookup)."""
        rows_ = self.core.state.get("blocked_replans") or []
        if not rows_:
            return
        if self._blocked_emitted is None:
            self._blocked_emitted = set()
        for row in rows_:
            if row.get("status") != "asked" and id(row) not in self._blocked_emitted:
                self._blocked_emitted.add(id(row))
                self._emit({"t": "blocked_replan", **self.core._diag_value(row)})  # noqa: SLF001

    def _cap_zero_note(self, t: float, key) -> None:
        """C2a (transport plan PR-c1): one ``cap_zero`` row on entry to a zero cap and on each change of its winning
        check, direction, reason or layer key -- never for newer scan times alone (bounded: one row per change)."""
        self._cap_zero_now = tuple(key[:3])  # what holds now, whatever the record's dedup says
        if key == self._cap_zero_last:
            return
        if self._cap_zero_last is not None and key[2] == "snapshot_installing" and key[3] == self._cap_zero_last[3]:
            # a re-install under the same layer key (one per scan) is no new cause (bounded rows); under a new key it
            # is that key's own row (Codex PR-c1 impl round 4 P2)
            return
        self._cap_zero_last = key
        layer = (self.core.obstacle or {}).get("layer")
        newest_ = getattr(layer, "installed_newest_s", None)
        check, direction, reason, layer_key = key
        self._cap_zero_row = {"t": "cap_zero", "time": float(t), "phase": self.core.ms.phase, "check": check,
                              "direction": direction, "reason": reason,
                              "key": None if layer_key is None else repr(layer_key),
                              "scan_s": newest_() if callable(newest_) else None}
    _c1_key = None  # the (phase, layer key) the last tick's C1 limit was asked under

    def _c1_stretch(self) -> bool:
        """Transport plan PR-c1 C1: a stretch of the real transport core where the obstacle permission does not act
        (extract, the non-certified withdraw, the transport's delivery straight) -- the loop applies the layer's limit
        there itself, asked every tick (no skip on a zero request, C1 (d))."""
        core = self.core
        # only these three: the approach's docking straight and the insert are the pocket check's (D5)
        return bool(core.real_transport_core() and core.obstacle is not None
                    and core.ms.phase in self.C1_PHASES and core.ms.phase in core.trackers
                    and not core.permission_acting()[0])

    def _layer_key(self):
        """The layer's current request key (None without a real layer)."""
        layer = (self.core.obstacle or {}).get("layer")
        key_ = getattr(layer, "current_key", None)
        return key_() if callable(key_) else None

    def _permission_needed(self, requested_speed: float) -> bool:
        """Whether this tick asks the permission (4c: a request, or a measured speed over 0.05 m/s); 5d (design 7.1 5):
        under a pocket check (the bypass check too) also a remaining output or a possible motion with no request."""
        if requested_speed != 0.0 or abs(self.speed.signed_mps) > 0.05:
            return True
        core = self.core
        return core.pocket.get("check") is not None and (
            bool(core.state.get("outstanding_motion")) or self.speed.bound_mps > 0.0)

    def _unsupported(self) -> str | None:
        core = self.core
        if core.commands.status in ("paused", "resuming", "held", "recovering"):
            return f"mission_{core.commands.status}"  # S10-A has no pause and resume: DISARM and collect
        if getattr(core, "capture_live", None) is not None or getattr(core, "observation_live", None) is not None:
            return "observation_capture"
        if core.scene_replan.active():
            return "scene_replan"
        if core.loaded_start_wait(self._t(self.last_start_ns)):
            return "loaded_start"
        if core.observe_backoff is not None:
            return "observe_backoff"
        if core.near is not None or core.bottom_deck_on():
            return "near_or_bottom_deck"
        return None

    # section 8: past the time limit, how long a standing stage still hands the wait's axis watch over before the normal
    # DRIVE (a hand-over that cannot end the watch by then is left to the loop as before)
    BACKOFF_HAND_GRACE_S = 5.0

    def _backoff_steer(self, t: float, requested_speed: float, held: bool):
        """docs/plans/2026-12-11-real-blocked-escape.md section 8: the installed backoff prefix's standing steer. None:
        no stage (or it ended this tick: the tick goes on as before); ``("stop", kappa)``: a wait frame until the
        standstill is confirmed (no motion frame outstanding, the encoders still -- the play gate's); ``("hand",
        kappa)``: while the wait's axis watch is on, a zero-wheel DRIVE at the held steering that ends it;
        ``("steer", kappa)``: a zero-wheel DRIVE toward the prefix's first curvature. Neither of the last two asks the
        permission (nothing translates: the wheels cut to zero, the lift held at its measurement). It ends when every
        angle the wheel may hold is within the presteer tolerance of the prefix's, or after BACKOFF_STEER_MAX_S of work
        time (then as before: the permission at the held steering, a blocked need, ...)."""
        core = self.core
        st = core.backoff_steer
        if st is None:
            return None
        cusp_ = st.get("kind") == "cusp"
        stale_ = self._stage_stale(st)
        if stale_ is not None:
            if cusp_:
                core.cusp_presteer_end(t, stale_)
            core.backoff_steer = None  # another path, phase or mission: the stage is not its
            return None
        if "ledger" in st:
            return self._table_stand(t, st, requested_speed, held)
        q = self._measured_steering()
        target_q = self.kin.cfg.steering.angle(float(st["kappa_inv_m"]))
        play = getattr(self.kin, "play", None)
        if q is None or not math.isfinite(q):
            wheel_lo = wheel_hi = None
        elif play is not None and play.active:
            # Codex r4 P2: with the play compensation on, every angle the wheel may hold (its estimate once the contact
            # side is known, the whole play before) must be within the tolerance
            wheel_lo, wheel_hi = play.wheel_range(q)
        else:
            wheel_lo = wheel_hi = float(q)
        wheel_q = None if wheel_lo is None else 0.5 * (wheel_lo + wheel_hi)
        elapsed = core.commands.work_elapsed(st["since_s"], t)
        # Codex r5 P2: the end (or the time limit) goes on to a normal DRIVE -- not while the wait's axis watch is on:
        # the hand-over below ends it first (the time limit waits one second more for it, then ends anyway)
        watched = self._axis is not None
        timed_out_ = cusp_ and st.get("outcome") == "timeout"  # plan r1 P2-7: the outcome is decided once
        unknown_ = cusp_ and play is not None and play.active and not play.contact_known  # r3 P2-2
        if cusp_ and elapsed > float(st["max_s"]):
            timed_out_ = True  # r4 P2-4: the limit comes before a late success
        if (not watched and not timed_out_ and not unknown_ and wheel_lo is not None and target_q is not None
                and max(abs(wheel_lo - target_q), abs(wheel_hi - target_q))
                <= st.get("done_rad", self.kin.presteer_threshold_rad)):
            core.backoff_steer_note(t, "steered", wheel_rad=float(wheel_q), target_rad=float(target_q),
                                    elapsed_s=float(elapsed))
            if cusp_:
                # Codex r7 P1/P2: the leg until its first moving DRIVE is written (a later wait's watch handed over,
                # the HIL's move tied to this stage)
                self._presteer_after = {"tracker": st["tracker_ref"], "leg": int(st["leg"]),
                                        "mission": st["mission_id"], "stage_s": float(st["since_s"])}
            core.backoff_steer = None
            return None
        standing = (requested_speed != 0.0 and not held and wheel_q is not None and self._measured_lift() is not None
                    and self.play_standing())
        max_s_ = float(st.get("max_s", core.BACKOFF_STEER_MAX_S))
        if target_q is None or elapsed > max_s_ or timed_out_:
            if cusp_:
                st["outcome"] = "timeout"
            core.backoff_steer_note(t, "timeout", wheel_rad=None if wheel_q is None else float(wheel_q),
                                    target_rad=None if target_q is None else float(target_q), elapsed_s=float(elapsed))
            if cusp_ and watched:
                # Codex plan r3 P1: the stage's own wait started this watch -- no normal DRIVE while it is on; the
                # hand-over frame (wheels 0 at the held steering) ends it whatever the stand, without a time bound
                if requested_speed == 0.0 or held:
                    return None
                return "hand", float(st["kappa_inv_m"])
            if watched and target_q is not None and elapsed <= max_s_ + self.BACKOFF_HAND_GRACE_S:
                # Codex r6 P2: no steering any more, but the normal DRIVE after the limit waits for the watch's end too
                # (standing: the hand-over; not yet: the wait goes on; another hold's tick: as theirs)
                if requested_speed == 0.0 or held:
                    return None
                if standing:
                    core.backoff_steer_note(t, "hand_over", wheel_rad=float(wheel_q), target_rad=float(target_q))
                    return "hand", float(st["kappa_inv_m"])
                return "stop", float(st["kappa_inv_m"])
            core.backoff_steer = None
            return None
        if requested_speed == 0.0 or held:
            return None  # the tracker asks nothing, or another hold owns this tick: the stage waits
        if not standing:
            core.backoff_steer_note(t, "stop_wait", wheel_rad=None if wheel_q is None else float(wheel_q),
                                    target_rad=float(target_q))
            return "stop", float(st["kappa_inv_m"])
        if self._axis is not None:
            # Codex r4 P2: the wait's axis watch ends on a confirmed normal DRIVE and the STATE after it -- a zero-wheel
            # DRIVE at the held steering first, the steering only after the watch ended (again after a return to wait)
            core.backoff_steer_note(t, "hand_over", wheel_rad=float(wheel_q), target_rad=float(target_q))
            return "hand", float(st["kappa_inv_m"])
        core.backoff_steer_note(t, "steer", wheel_rad=float(wheel_q), target_rad=float(target_q),
                                elapsed_s=float(elapsed))
        return "steer", float(st["kappa_inv_m"])

    # docs/plans/2026-12-22-operating-link-play.md 3a: the standing steer with the measured play table
    TABLE_STAND_RAD = math.radians(6.0)  # the motor farther than this from its target at a start: stand and steer first
    TABLE_STILL_S = 3.0  # steering DRIVEs written this long ...
    TABLE_STILL_RAD = math.radians(0.5)  # ... without the motor turning more than this: it does not turn any more
    TABLE_ROLLED_M = 0.01  # the wheels rolled: a stand after it has its own time

    def _motor_error(self, curvature: float) -> float | None:
        """How far the motor is from where the table sends it for ``curvature``; None without a reading or a target."""
        play, q = self._link_play(), self._measured_steering()
        target_q = self.kin.cfg.steering.angle(float(curvature))
        if target_q is None or q is None or not play.valid(float(q)):
            return None
        return float(play.motor_target(float(target_q), float(q))) - float(q)

    def _stand_ledger(self, key, tracker) -> dict:
        """What this leg stood and steered since the wheels last rolled; ``at``: where its
        last stand to steer ended (None: not yet)."""
        led, now_ = getattr(self, "_stand_led", None), self.odom_pose
        at = None if led is None else led["at"]
        if led is None or led["key"] != key or led["tracker"] is not tracker \
                or (at is not None and math.hypot(now_[0] - at[0], now_[1] - at[1]) > self.TABLE_ROLLED_M):
            led = self._stand_led = {"key": key, "tracker": tracker, "at": None, "used_s": 0.0, "over": False}
        return led

    def _table_judge(self, t: float, key, tracker, curvature: float) -> None:
        """A valid request with no stage in the slot: the motor over ``TABLE_STAND_RAD`` from its target installs one, on
        the leg's first request (the stage confirms the stop itself) or from a confirmed stand -- never between the first
        moving DRIVE and its proof, nor after a limit until the wheels have rolled."""
        core, first_ = self.core, key not in self._cusp_judged
        self._cusp_judged[key] = tracker
        led, fd = self._stand_ledger(key, tracker), self._first_drive
        left_s = float(core.CUSP_PRESTEER_MAX_S) - led["used_s"]
        if (led["over"] or left_s <= 0.0 or not (first_ or self.play_standing())
                or (fd is not None and not fd["proven"] and fd["mission_id"] == core.commands.mission_id)):
            return
        err = self._motor_error(curvature)
        if err is None or abs(err) <= self.TABLE_STAND_RAD:
            return
        core.backoff_steer = {"kind": "cusp", "phase": key[0], "tracker": id(tracker), "tracker_ref": tracker,
                              "leg": key[2], "mission_id": core.commands.mission_id, "since_s": float(t),
                              "kappa_inv_m": float(curvature), "max_s": left_s, "noted": [], "outcome": None,
                              "done_rad": float(self.kin.creep_threshold_rad), "ledger": led, "asked_t": float(t),
                              "seqs": deque(maxlen=8), "turned": deque(maxlen=round(self.TABLE_STILL_S / TICK_S))}
        core.cusp_presteer_note(t, "install", error_rad=err, motor_rad=float(self._measured_steering()))

    def _table_stand(self, t: float, st: dict, requested_speed: float, held: bool):
        """The stage's tick: ``("stop", kappa)`` until the stop is confirmed, ``("steer", kappa)``, None once it is over
        (the motor there at a request, the motor not turning any more, or its time) or while nothing is asked. No
        hand-over: the wait's watch knows what the DRIVEs ask of the motor (2a)."""
        core, kappa, led = self.core, float(st["kappa_inv_m"]), st["ledger"]
        elapsed = float(core.commands.work_elapsed(st["since_s"], t))
        err, turned = self._motor_error(kappa), st["turned"]
        end = why = None
        if elapsed > float(st["max_s"]):
            end, why = "timeout", "time"
        elif st["asked_t"] == float(t) and err is not None and abs(err) <= st["done_rad"]:
            end = "steered"
        elif len(turned) == turned.maxlen \
                and max(x[1] for x in turned) - min(x[0] for x in turned) < self.TABLE_STILL_RAD:
            end, why = "timeout", "motor_still"
        if end is not None:
            core.backoff_steer_note(t, end, error_rad=err, elapsed_s=elapsed, **({} if why is None else {"why": why}))
            led["used_s"] += elapsed
            led["over"] = end == "timeout"
            led["at"] = self.odom_pose
            if st["phase"] == "approach":
                core.note_steer_stand(st["since_s"], t)
            self._presteer_after = {"tracker": st["tracker_ref"], "leg": int(st["leg"]), "mission": st["mission_id"],
                                    "stage_s": float(st["since_s"])}  # the record's: the leg's first move after it
            core.backoff_steer = None
            return None
        if requested_speed == 0.0 or held:
            return None
        if err is None or self._measured_lift() is None or not self.play_standing():
            return "stop", kappa
        return "steer", kappa

    def _table_stand_written(self, seq: int) -> None:
        """A DRIVE went out: one of the stage's own steering ones notes where the motor is."""
        st, q = self.core.backoff_steer, self._measured_steering()
        if st is not None and int(seq) in st.get("seqs", ()) and q is not None and math.isfinite(q):
            st["turned"].append((float(q), float(q)))

    def _table_stand_seen(self, q: float) -> None:
        """Every STATE's reading: what the motor did since the stage's last DRIVE."""
        turned = (self.core.backoff_steer or {}).get("turned")
        if turned and math.isfinite(q):
            turned[-1] = (min(turned[-1][0], q), max(turned[-1][1], q))

    def _presteer_would_trip(self, curvature: float) -> bool:
        """Codex r9 P2: the steered leg's hand-over only where this tick's steering would move the wait's watch past
        half its tolerance (a short snapshot wait mid-drive keeps its steering and its roll-on as before)."""
        target_q = self.kin.cfg.steering.angle(float(curvature))
        q = self._measured_steering()
        if target_q is None or q is None or not math.isfinite(q):
            return True
        play = getattr(self.kin, "play", None)
        motor_ = float(target_q)
        if play is not None and play.active:
            if not play.contact_known:
                return True  # the core's standing presteer target: not this loop's to predict
            # Codex r10 P1: as the core's ``_real_play_target`` turns it -- a wheel outside the AUTO angles settles in
            # (``outside_auto``'s test read without its ``_settled`` update), then the motor target past the play
            if not getattr(play, "everywhere", False):  # the measured table settles nothing in
                from forklift_core.plant.real_play import SETTLE_BAND_RAD
                lo, hi = play.comp.auto_angle_range
                band = SETTLE_BAND_RAD if getattr(play, "_settled", False) else 0.0
                w = play.wheel(q)
                if not lo - band <= w <= hi + band:
                    motor_ = play.settle_target(motor_)
            motor_ = play.motor_target(motor_, q)
        return abs(float(motor_) - float(self._axis["q0"])) > 0.5 * WAIT_STEER_MOVE_RAD

    def _stage_stale(self, st: dict) -> str | None:
        """Why the standing steer stage is not this tick's (its phase, path, mission, or a cusp stage's leg), else
        None."""
        core = self.core
        tracker = core.trackers.get(core.ms.phase)
        if core.commands.mission_id != st["mission_id"]:
            return "mission"
        if core.ms.phase != st["phase"]:
            return "phase"
        if tracker is None or id(tracker) != st["tracker"] or st.get("tracker_ref", tracker) is not tracker:
            return "tracker"
        if st.get("kind") == "cusp" and int(tracker.leg_index) != int(st["leg"]):
            return "leg"
        return None

    def _stage_within(self, st: dict) -> bool | None:
        """Every angle the wheel may hold within the stage's tolerance of its target; None without a reading."""
        q = self._measured_steering()
        target_q = self.kin.cfg.steering.angle(float(st["kappa_inv_m"]))
        if q is None or not math.isfinite(q) or target_q is None:
            return None
        play = getattr(self.kin, "play", None)
        if play is not None and play.active and not play.contact_known:
            return False  # Codex plan r3 P2-2: the core's presteer has not shown the side yet
        lo, hi = play.wheel_range(q) if play is not None and play.active else (float(q), float(q))
        return max(abs(lo - target_q), abs(hi - target_q)) <= st.get("done_rad", self.kin.presteer_threshold_rad)

    CUSP_PRESTEER_PHASES = ("transport", "return_home")
    CUSP_PRESTEER_MIN_MPS = 1e-3  # plan r1 P2-2: a leg switch's residual request (1.7e-18) is no request

    def _cusp_presteer_judge(self, t: float, tracking, requested_speed: float, curvature: float, held: bool) -> None:
        """docs/plans/2026-12-19-cusp-presteer.md 0-3: once per leg, on its first valid request (tracking, a speed in
        the leg's own direction, the leg the same as on the last judged tick, no other hold), the wheel more than the
        creep threshold from the request's steering installs the standing steer stage (``kind: "cusp"``). An installed
        stage's target follows the tracker's valid requests; a leg a blocked stage owns counts as judged."""
        core = self.core
        phase = core.ms.phase
        tracker = core.trackers.get(phase)
        table_ = self._link_play() is not None  # 3a: the approach too, and at every start from a stand
        if tracker is None or not (phase in self.CUSP_PRESTEER_PHASES or (table_ and phase == "approach")):
            return
        leg = int(tracker.leg_index)
        pre_ = getattr(self, "_pre_follow", None)  # Codex plan r3 P2-3: no leg switch inside this tick's follow
        valid = (not held and tracking is not None and getattr(tracking, "status", None) == "tracking"
                 and abs(float(requested_speed)) >= self.CUSP_PRESTEER_MIN_MPS
                 and pre_ is not None and pre_[0] == phase and pre_[1] is tracker and pre_[2] == leg
                 and math.copysign(1.0, float(requested_speed)) == float(tracker.leg_ahead()[1]))
        mission_ = core.commands.mission_id
        if getattr(self, "_cusp_judged_mission", None) != mission_:
            self._cusp_judged_mission, self._cusp_judged = mission_, {}
        key = (phase, id(tracker), leg)
        st = core.backoff_steer
        if st is not None:
            stale_ = self._stage_stale(st)  # r4 P2-3: a stale stage of either kind gives way to the new leg first
            if stale_ is not None:
                if st.get("kind") == "cusp":
                    core.cusp_presteer_end(t, stale_)
                core.backoff_steer = st = None
        if st is not None:
            if st.get("kind") != "cusp":
                if st.get("tracker") == id(tracker):
                    self._cusp_judged[key] = tracker  # the blocked stage owns this leg's start (plan r1 P2-6)
                    if table_:  # ... until the wheels have rolled
                        self._stand_ledger(key, tracker).update(over=True, at=self.odom_pose)
            elif valid and st.get("outcome") is None:
                st["kappa_inv_m"] = float(curvature)  # plan r1 P2-5: the target follows the tracker
                if "ledger" in st:
                    st["asked_t"] = float(t)
            return
        if table_:
            if valid:
                self._table_judge(t, key, tracker, curvature)
            return
        if not valid or key in self._cusp_judged:
            return
        self._cusp_judged[key] = tracker  # held: its id names it alone within the mission
        q = self._measured_steering()
        target_q = self.kin.cfg.steering.angle(float(curvature))
        if q is None or not math.isfinite(q) or target_q is None:
            return
        play = getattr(self.kin, "play", None)
        lo, hi = play.wheel_range(q) if play is not None and play.active else (float(q), float(q))
        err = max(abs(lo - target_q), abs(hi - target_q))
        unknown_ = play is not None and play.active and not play.contact_known  # r3 P2-2: the stage takes it
        if err <= self.kin.creep_threshold_rad and not unknown_:
            return
        core.backoff_steer = {"kind": "cusp", "phase": phase, "tracker": id(tracker), "tracker_ref": tracker,
                              "leg": leg, "mission_id": mission_, "since_s": float(t), "kappa_inv_m": float(curvature),
                              "max_s": float(core.CUSP_PRESTEER_MAX_S), "done_rad": float(self.kin.creep_threshold_rad),
                              "noted": [], "outcome": None}
        core.cusp_presteer_note(t, "install", error_rad=float(err), target_rad=float(target_q),
                                wheel_rad=float(0.5 * (lo + hi)))

    def play_standing(self) -> bool:
        """The play compensation's standing start (plan 2026-12-12-real-play-compensation section 6): no motion frame
        outstanding and the encoders still."""
        return self.port.outstanding(int(self.clock()))[0] == "settled" and bool(self.core.slam.get("stop_now"))

    def _pre_arm_refusal(self, now_ns: int) -> str | None:
        why = self._ready(now_ns, "drive")
        if why is not None and ra.latches(why):
            return why
        s = self.host.state
        if s is None or s.mode.name != "DISARMED":
            return "mcu_not_disarmed"
        if self.port.outstanding(now_ns)[0] != "settled":
            return "outstanding"
        if not self.core.slam.get("stop_now"):
            return "not_still"
        return None

    def _assemble_and_arbitrate(self, now_ns, t, rear, requested_speed, curvature, dwell_hold, rec, *, sink=False,
                                obstacle_hold=False, cusp_hold=False, safety_hold=False) -> None:
        core = self.core
        q = self._measured_steering() or 0.0
        if self.steering_command is None:
            self.steering_command = np.array([q], dtype=float)
        steer = self.steering_command.copy()  # the candidate's own copy (design 2.5 1)
        kappa = float(self.kin.held_wheel_curvature((q,)) or 0.0)
        if not (obstacle_hold or dwell_hold or cusp_hold or safety_hold):
            self._roll_on(now_ns, requested_speed)
        try:
            command_ = core.assemble_command(t, TICK_S, requested_speed, curvature, kappa, steer, False,
                                             obstacle_hold, dwell_hold, cusp_hold, safety_hold)
        finally:
            self.book.publish(core.state, core.slam, now_ns, (q,))  # the core reads applied values only
        core.cargo.observe(core.ms.phase, rear)
        core.observe_motion(np.asarray(self.odom_pose, dtype=float))
        safety = core.safety_state(t)
        self._tick_end_tried = True  # 6a (design 5): set before the call -- a tick_end that raises is not repeated
        out = self.session.tick_end(now_ns / 1e9, self._cmd_records, safety,
                                    (float(command_.drive.speed_mps), float(command_.drive.curvature_inv_m)), None)
        self._candidate = (command_, command_.steering_command, out, sink)

    def _speed_delay_s(self):
        """The newest STATE's measurement-to-receipt delay the safety speed adds to its age (6a-2b impl round 1 P1-1):
        its round-trip bound when the loop keeps them (None, unknown: no safety speed), else the fixed ``delay_s``."""
        if self.delay_bound is None:
            return self.delay_s
        if not self.samples:
            return None
        st = self.samples[-1].state
        return (self._sample_delay.get((int(st.boot_id), int(st.mcu_time_us))) or (None, None))[1]

    def _mark_stop(self) -> None:
        """This tick decided a stop or a wait (5d 7.1 6): no older moving frame is finished after it; the first such
        decision's clock is the tick record's (6a-2b design 10.7)."""
        self._stop_decided = True
        rec = getattr(self, "_rec", None)
        if rec is not None and rec.stop_decided_ns is None:
            rec.stop_decided_ns = int(self.clock())

    # --- 6a-2b (design 10.3): the session's start and the closing ---------------------------------------------------
    def start_session(self, now_ns: int) -> None:
        """The permit's callbacks bound at this instant and its session check started (the two DISARM exchanges)."""
        self._bind_permit(now_ns)
        self.permit.start_session(now_ns)

    def begin_closing(self, now_ns: int, reason: str = "run_end") -> None:
        """The run ends: no new command (the arbiter STOPPED, a rearm refused by the run), the gate passes the DISARM
        only, no source is called; the permit's latch asks a DISARM (a latched permit retries it)."""
        if self.closing:
            return
        self.closing, self.closing_started_ns = True, int(self.clock())
        self._cause, self._tick_ns = None, int(now_ns)  # the closing's own decision (round 6 P2-1)
        self._operator_row_end(self._t(now_ns), f"closing:{reason}")
        self._stale_wait_drop(now_ns, f"closing:{reason}")  # refusal bundle 1: the wait's end row (Codex r3 P3)
        cancel = getattr(self.permit, "cancel_session", None)
        if cancel is not None:
            cancel()  # design 10.6: no second session DISARM while closing
        a = self.link.a
        try:
            if a.mode != "STOPPED":
                a.stop(now_ns / 1e9, reason)
        except Exception:  # noqa: BLE001 -- the DISARM below is what matters
            pass
        self._bind_permit(now_ns)
        try:
            self.permit.latch(now_ns, reason)
        except Exception:  # noqa: BLE001 -- its DISARM is queued before anything that can fail
            pass
        try:
            self._transmit(now_ns, escalate=False)
        except Exception:  # noqa: BLE001 -- retried by the closing ticks
            pass

    def _closing_tick(self, now_ns: int) -> TickRecord:
        """A closing tick: the STATEs, the permit (its DISARM retries) and the DISARM out -- nothing else."""
        t = self._t(now_ns)
        rec = TickRecord(t, None if self.last_start_ns is None else (now_ns - self.last_start_ns) / 1e9, "closing")
        self.last_start_ns = int(now_ns)
        self._rec = rec
        self._written_now = []
        self._written_all = []
        for row in self._loaded_stop.close(t):  # C2b: a stop still measured when the run closes is undetermined
            row["phase"], row["mission_id"] = self.core.ms.phase, self.core.commands.mission_id
            self._emit(row)
        try:
            self.transport.receive(self.host, now_ns, limit=MAX_STATES_PER_TICK)
        except Exception as exc:  # noqa: BLE001 -- a lost device is the transport's own record
            rec.reason = f"receive:{type(exc).__name__}"
        try:
            self.host.tick(now_ns)
            self._bind_permit(now_ns)
            self.permit.tick(now_ns)
            self._transmit(now_ns, escalate=False)
        except Exception as exc:  # noqa: BLE001
            rec.reason = f"{rec.reason or ''};closing:{type(exc).__name__}"
        rec.seqs = list(self._written_now)
        rec.permit = self.permit.state
        self.records.append(rec)
        self.record(rec)
        return rec

    WARNINGS_KEPT = 8

    def scan_sparse_warnings(self, t: float, *, closing: bool = False) -> None:
        """Bundle 5a (user 2026-12-06: a sparse scan is warned and recorded, not dropped): the real layer's sparse
        episodes as warnings -- ``scan_sparse`` at an episode's start, ``scan_sparse_end`` at its end, keyed by (sensor,
        episode) so a second episode of the same mission is its own row. ``closing``: the run ends, an open episode is
        ended first (every way out of the run, the device's loss included)."""
        lay = self.real_layer
        if lay is None or not hasattr(lay, "take_sparse_events"):
            return
        if closing:
            lay.close_sparse(t)
        for kind, sensor, episode, values in lay.take_sparse_events():
            self.warn(t, kind, {"sensor": sensor, "episode": episode, **values}, key=(sensor, episode))
        for row in getattr(lay, "take_inside_free_events", lambda: [])():
            self._emit(row)  # PR-c1 C5: each placed scan's inside-body verdict, kept with the scan in the record
        for row in getattr(lay, "take_compute_rows", lambda: [])():
            self._emit(row)

    STALE_WAIT_S = 5.0  # refusal bundle 1 (lead decision 4): the longest wheels-zero wait for a fresh SLAM answer

    @property
    def slam_read_closed(self) -> bool:
        """The control pose read without the age check: closed outputs, or this tick's SLAM stale wait (plan 2.4: only
        that read -- ``outputs_closed`` and the extract allowance stay as they are)."""
        return bool(self.outputs_closed or self._stale_read)

    def _stale_wait_stage(self) -> bool:
        """Driving under a running mission, or standing with the permit off while one is prepared (lead 2026-12-17,
        ws1 job 29826: a pause of the SLAM's answers before the start cancelled the mission). Between the adoption and
        the ARM the start's own retry waits (row 10)."""
        status, permit = self.core.commands.status, self.permit.state
        return (status == "running" and (permit in (ra.READY, ra.DRIVING) or self.permit.rearming)) or (
            status in ("accepted", "preparing") and permit == ra.OFF)

    def _stale_wait_eligible(self) -> bool:
        """Plan 2.4: a stale answer may wait (rather than latch) -- the real source's epochs, driving under a running
        mission, SLAM not bypassed, the tracker past its warm-up with a correction, a processed reply seen in this
        epoch, and a timer (if any) of this mission and epoch."""
        if not self._epoch_mode or self._bypassed("slam") or self._awaits_scans():
            return False
        cmds = self.core.commands
        if not self._stale_wait_stage() or cmds.mission_id is None or self._fresh_ns is None:
            return False
        tr = self._tracker()
        if tr is None or getattr(tr, "applied", None) is None or getattr(tr, "mode", None) not in (
                "tracking", "holding") or getattr(tr, "_relocalizing", False):
            return False
        w = self._stale_wait
        return w is None or (w["mission_id"] == cmds.mission_id and w["epoch"] == self.epoch)

    def _lift_needs_no_pose(self, ns: int) -> bool:
        """The lift and the lowering with the wheels asked nothing and standing by their encoders: the forks go on while
        the SLAM answer is late (lead 2026-12-23; its 5 s end stays, at the send too). Wheels that slip hold them again."""
        state = self.core.state
        if self._stale_wait is not None and int(ns) >= self._stale_wait["deadline_ns"]:
            return False
        return (self.core.ms.phase in ("lift", "lower") and self.core.commands.status == "running"
                and float(state.get("command_speed", 0.0)) == 0.0 and not state.get("outstanding_motion")
                and self._wheels_stand())

    def _stale_wait_note(self, observed_ns: int) -> None:
        if self._stale_wait is not None:
            return
        self._stale_wait = {"mission_id": self.core.commands.mission_id, "epoch": self.epoch,
                            "since_ns": int(observed_ns),  # integer ns: no float rounding at long uptimes
                            "deadline_ns": int(observed_ns) + round(self.STALE_WAIT_S * 1e9)}
        self._emit({"t": "slam_stale_wait", "event": "start", "ns": int(observed_ns), **self._stale_wait})

    def _stale_wait_drop(self, now_ns: int, why: str) -> None:
        w, self._stale_wait = self._stale_wait, None
        if w is not None:
            self._stale_tick_ns = getattr(self, "_tick_ns", None)  # Codex impl round 3 P2-1: the collection reads it
            # the end row at the instant it ended (round 4 P3: a wait begun at a write boundary began after the tick)
            end_ns = max(int(now_ns), int(self.clock()))
            self._emit({"t": "slam_stale_wait", "event": "end", "why": str(why), "ns": end_ns, **w})

    def _stale_wait_head(self, now_ns: int) -> bool:
        """At the tick head: a timer whose mission ended, whose epoch changed or whose authority went (STOP, DISARM,
        an independent latch) is discarded; True when the open one is past its deadline."""
        w = self._stale_wait
        if w is None:
            return False
        if self.core.commands.mission_id != w["mission_id"] \
                or self.core.commands.status not in ("accepted", "preparing", "running"):
            self._stale_wait_drop(now_ns, "mission")
        elif self.epoch != w["epoch"]:
            self._stale_wait_drop(now_ns, "epoch")
        elif not self._stale_wait_stage():
            self._stale_wait_drop(now_ns, f"permit_{self.permit.state.lower()}")
        w = self._stale_wait
        if w is not None and self._scans_silent(self._t(now_ns)):  # no scan, no answer: its time counts from the scans' return
            w["deadline_ns"] = int(now_ns) + round(self.STALE_WAIT_S * 1e9)
        return w is not None and int(now_ns) >= w["deadline_ns"]

    def _stale_now(self, now_ns: int, t: float) -> bool:
        """The SLAM answer is stale now: the readiness's evidence (the first beam of the newest processed reply of this
        epoch) or the tracker's received stamp older than the limit -- or, after the scans' silence stood the truck, the
        answer is still of a scan from before it (lead 2026-12-17: it goes on with a new map and a new pose)."""
        sl = self.evidence.slam(now_ns)
        if sl.pose_reply_ns is None or now_ns - sl.pose_reply_ns > ra.SLAM_MAX_AGE_S * 1e9:
            return True
        quiet = None if self.real_layer is None else self.real_layer.quiet_from_s
        if quiet is not None:
            if self._t(sl.pose_reply_ns) <= quiet + 1e-6:
                return True
            self.real_layer.quiet_from_s = None
        tr = self._tracker()
        rcv = None if tr is None else getattr(tr, "received", None)
        return rcv is not None and t - float(rcv[1]) > float(getattr(tr, "max_age_s", ra.SLAM_MAX_AGE_S)) + 1e-12

    def _stale_end_latch(self, now_ns: int) -> str | None:
        """Plan 2.4, Codex impl rounds 5-7 P2: the protections the send boundary judges, on the clock after the IMU read
        (the samples and the producer's generation up to now come first) -- the tick's own time, the measurement, the
        IMU watch, the layer's ends, the run's deadline and the readiness's latches; the first one that holds names the
        run's end ahead of the SLAM timeout, else None. An IMU read that could not judge its newest samples (the gate's
        wait) is no latch: the 5 s bound still ends the run, on the SLAM timeout."""
        imu_ = self.imu_watch is not None and not self._bypassed("imu")
        if imu_:
            self._pull_imu()
            if self.fatal_source is not None:
                return f"source_fatal:{self.fatal_source}"
        ns = int(self.clock())
        if not self._own_late(now_ns, ns):
            if (ns - now_ns) / 1e9 > LATE_TICK_S:
                return "tick_late"
            if not self.host.health(ns).fresh:
                return "measurement_stale"
        if imu_:
            trip = self.imu_watch.judge(ns)
            if trip is not None:
                return self._imu_trip_reason(trip, now_ns, "send:")
        if self.real_layer is not None:
            lw = self.real_layer.watchdog(self._t(ns))
            if lw in LAYER_ENDS:
                return f"send:{lw}"
        if self.operating and self.run_deadline_ns is not None and ns >= int(self.run_deadline_ns):
            return "run_deadline"
        why = self._ready(ns, "drive")
        return why if why is not None and ra.latches(why) else None

    def _run_ending(self, ns: int) -> bool:
        """The operating run's own end at ``ns`` -- its stop flag (a signal) or its deadline -- as the send gate reads
        them; the run's stop_reason names that end, not the SLAM timeout."""
        if not self.operating:
            return False
        if self.run_deadline_ns is not None and ns >= int(self.run_deadline_ns):
            return True
        return bool(self.run_stopping is not None and self.run_stopping())

    def _stale_wait_read(self, now_ns: int, t: float, timed_out: bool) -> bool:
        """After this tick's replies: whether the control pose is read closed. Past the deadline it stays closed (the
        travel is charged, then the end is judged); an eligible stale answer opens or keeps the timer; a processed
        reply taken in before the deadline that made the answer fresh ends it."""
        if timed_out:
            return True
        if not self._stale_wait_eligible():
            self._stale_wait_drop(now_ns, "not_eligible")
            return False
        w = self._stale_wait
        if self._stale_now(now_ns, t):
            self._stale_wait_note(now_ns)
            return True
        if w is not None:
            # Codex impl round 1 P1-1: only a processed reply of this epoch, taken in after the wait began and received
            # before its deadline, ends it -- not a tick that merely started before the deadline
            rx = self._processed_rx_ns
            if rx is None or rx <= w["since_ns"] or rx >= w["deadline_ns"]:
                return True
        self._stale_wait_drop(now_ns, "fresh")
        return False

    def _start_standing(self) -> bool:
        """An adopted mission whose ARM has not gone out, its pose from the real source."""
        return (self._epoch_mode and self.core.commands.status == "running" and not self._bypassed("slam")
                and (self.permit.state == ra.OFF or (self.permit.state == ra.ARMING and not self.permit.arm_written)))

    def _start_pose_old(self, now_ns: int, t: float) -> bool:
        """Row 10: the adopted mission stands before its ARM and the SLAM answer is old: the control pose is read closed
        (the wheels are off, the odometry carries it) so that the start's retry judges it, not the read's exception."""
        tr = self._tracker()
        return (self._start_standing() and tr is not None and getattr(tr, "applied", None) is not None
                and self._stale_now(now_ns, t))

    def mark_fatal(self, why: str, exc=None) -> None:
        """A source's fatal error: the first one is the run's end cause (``fatal_source``), kept with its exception so
        the end can say whether it was SLAM's link or integrity (refusal bundle 1, plan 2.6)."""
        if self.fatal_source is None:
            self.fatal_source, self._fatal_exc = str(why), exc

    def slam_end_fields(self, now_ns: int) -> dict | None:
        """Plan 2.6: the run's SLAM end -- the classified cause and the evidence the console's teleop line needs (the
        device's release is the runner's, added by ``final_verdict``) -- or None when the run did not end on SLAM."""
        got = real_slam_end.classify(self.fatal_source, self._fatal_exc)
        if got is None:
            return None
        core = self.core
        try:
            disarmed = bool(self._disarm_confirmed(now_ns))
        except Exception:  # noqa: BLE001 -- unknown is no evidence
            disarmed = None
        try:
            sf = core.cargo.safety_fields()
            fork, loaded = sf["fork_in_pocket"]["value"], sf["load"]["loaded"]  # as they are: handoff asks `is False`
        except Exception:  # noqa: BLE001
            fork = loaded = None
        ir = self._insert_record
        return {**got, "evidence": {
            "disarm_confirmed": disarmed, "field_recovery_open": core.field_recovery is not None,
            "insert_record": None if ir is None else {"state": ir.get("state")},
            "restored_open": bool(self._restored_open and core.field_recovery is not None),
            "fork_in_pocket": fork, "loaded": loaded}}

    PREPARE_WAIT_SHOWN_S = 5.0  # a plan's ordinary time (3-4 s on the laptop): no wait is named before it
    PREPARE_WAIT_ROW_S = 10.0  # one record row this often while it goes on

    def _prepare_note(self, t: float) -> None:
        """The preparation's start and its record rows (mock day 2026-12-17: a mission stood in ``preparing`` for 900 s
        and neither the console nor the record said on what). Shown and recorded only: nothing waits or ends on it."""
        cmds = self.core.commands
        if cmds.status not in ("accepted", "preparing"):
            self._prepare = None
            return
        p = self._prepare
        if p is None or p["mission_id"] != cmds.mission_id:
            p = self._prepare = {"mission_id": cmds.mission_id, "t0": float(t), "dropped": 0, "row_s": None}
        view = self._prepare_wait_view(t)
        if view is not None and (p["row_s"] is None or t - p["row_s"] >= self.PREPARE_WAIT_ROW_S):
            p["row_s"] = float(t)
            self._emit({"t": "prepare_wait", "time_s": float(t), "mission_id": p["mission_id"], **view})

    def _prepare_wait_view(self, t: float) -> dict | None:
        """What the preparation waits on now: ``plan`` (asked: being computed, or its answer not taken yet) or
        ``planning_grid`` (the obstacle grid of the applied SLAM correction), since when, and the plans dropped by a
        newer correction. None once the mission left the preparation, in that very tick too."""
        p, cmds = self._prepare, self.core.commands
        if p is None or cmds.status not in ("accepted", "preparing") or p["mission_id"] != cmds.mission_id:
            return None
        if self._awaits_scans():
            return {"on": "scans", "since_s": float(t - self._scans_away["since_s"]), "dropped": int(p["dropped"])}
        nw = self.core.no_way
        if nw is not None and nw["mission_id"] == cmds.mission_id:  # something stands there: said at once
            return {"on": "way", "since_s": float(t - p["t0"]), "dropped": int(p["dropped"]), "search": self.core.narrow_search(), "no_way": {
                "status": nw["status"], "since_s": float(t - nw["since_s"]), "tries": int(nw["tries"]), "opened": bool(nw["opened"]),
                "narrow": nw.get("long") is not None,  # a narrow aisle's own searches had none
                "at": None if nw["shut"] is None else [float(v) for v in nw["shut"]["at"]]}}
        if t - p["t0"] < self.PREPARE_WAIT_SHOWN_S:
            return None
        return {"on": "plan" if self.core.job_pending() else "planning_grid", "since_s": float(t - p["t0"]),
                "dropped": int(p["dropped"]), "search": self.core.narrow_search()}

    def _plan_wait_view(self, t: float) -> dict | None:
        """The truck of a running mission stands for a plan (docs/plans/2026-12-17-standing-detour-second-try.md): the
        phase, since when (the wait's first need), and, where the way ahead is being replaced (``detour``), the limit."""
        core = self.core
        sn = core.stop_need
        since = core.grid_since if sn is None else sn.get("stands_since_s", sn["first_s"])
        if core.commands.status != "running" or since is None or t - since < self.PREPARE_WAIT_SHOWN_S:
            return None
        return {"phase": core.ms.phase, "since_s": float(t - since), "detour": sn is not None,
                **({"tries": int(sn["again"]) + 1} if sn is not None and sn.get("again") else {}),
                # a held stop's search has no end of its own (``_second_try``)
                "limit_s": None if sn is None or sn.get("kind") != "blocked"
                else float(sn.get("limit_s") or core.GRID_WAIT_S)}

    # In the mock the widths that get there searched again on the way twice at most (2.40 m and up, 21 runs); 2.35 m was
    # at its fourth after 4 to 11 minutes and never done (six runs) (docs/plans/2026-12-31-narrow-aisle-approach.md)
    APPROACH_AGAIN_SHOWN = 4

    def _approach_again_view(self) -> dict | None:
        """An approach in a narrow aisle whose way is searched for again and again: for the screen alone, which offers the
        round; the mission goes on."""
        core = self.core
        n = int(core.approach_searches)
        if (core.commands.status != "running" or core.ms.phase != "approach" or n < self.APPROACH_AGAIN_SHOWN
                or not core._narrow_aisle()):  # noqa: SLF001
            return None
        return {"n": n}

    def _live_search_view(self, t: float) -> dict | None:
        """Mock day 30125: the stage's live plan failed and the core asks again (``live_plans``, its last answer of the
        stage not a path) -- the phase, the failed answers and the time since the first was asked; for the screen only."""
        core = self.core
        if core.commands.status != "running" or core.obstacle is None:
            return None
        phase = core.ms.phase
        own = [lp for lp in core.obstacle.get("live_plans", ()) if lp.get("phase") == phase]
        if not own or own[-1].get("status") == "success":
            p = core.pending  # its first search, no answer yet: up to a minute where there is no way (lead 2026-12-29)
            if getattr(p, "site", None) != "live_leg" or t - p.t < self.PREPARE_WAIT_SHOWN_S:
                return None
            return {"phase": phase, "failed": 0, "since_s": float(t - p.t)}
        # only while the live leg is still to be had: asked now (a request or its grid wait) or to be asked again -- a
        # blocked replan's path installs the stage too and leaves the failed answer last (Codex PR-1027 round 1 P2)
        asking = any(getattr(n, "site", None) == "live_leg" for n in (core.pending, core.grid_need))
        if not asking and core.obstacle.get("live_replanned", {}).get(phase):
            return None
        failed = [lp for lp in own if lp.get("status") != "success"]
        drop = None if self.placement is None else self.placement.drop_offer(self)
        return {"phase": phase, "failed": len(failed), "since_s": float(t - float(failed[0]["time_s"])),
                **({} if drop is None else {"drop": drop})}

    def warn(self, t: float, kind: str, values: dict, key=None) -> None:
        """A warning (the user's 2026-12-05 rule: an accuracy or quality shortfall is shown and recorded, the run goes
        on or ends by its own rule): one record row and the status's last few, once per (mission, kind, key)."""
        mid = self.core.commands.mission_id
        if (mid, kind, key) in self._warned:
            return
        self._warned.add((mid, kind, key))
        count_key = (mid, str(kind), values.get("phase"))
        self.warn_counts[count_key] = self.warn_counts.get(count_key, 0) + 1
        row = {"t": "warning", "kind": str(kind), "time_s": float(t), "mission_id": mid, **dict(values)}
        self.warnings.append(row)
        del self.warnings[:-self.WARNINGS_KEPT]
        self._emit(row)

    def note_end(self, cause: str, now_ns: int) -> None:
        """#23 C3: the run's end snapshot, on the first call only (``RealRun.stop_reason`` on the deadline or the stop
        flag): the core read now -- every earlier tick has run, so a cancel taken or a home arrival in the last tick is
        seen -- with whether the permit latched since this mission was accepted (any latch withholds the teleop
        handoff: the send boundary's deadline refusal, a link alarm, the permit's own latches) and whether a STOP or
        DISARM still waits in the channels."""
        if self.end_snapshot is not None:
            return
        core = self.core
        cmds = core.commands
        mid = cmds.mission_id
        withdrawn = mid is not None and any(
            c.get("event") == "confirm" and c.get("kind") == "withdrawn" and c.get("mission_id") == mid
            for c in core.state.get("operator_checks", []))
        accepted = [r["t"] for r in cmds.log
                    if r.get("command") == "submit" and r.get("accepted") and r.get("mission_id") == mid]
        latch_ns = getattr(self.permit, "last_latch_ns", None)
        latched = (mid is not None and latch_ns is not None and bool(accepted)
                   and self._t(latch_ns) >= float(accepted[-1]))
        self.end_snapshot = {
            "cause": str(cause), "time_s": self._t(now_ns), "mission_id": mid,
            "phase": None if mid is None else core.ms.phase, "status": cmds.status, "withdrawn": bool(withdrawn),
            "latched_in_mission": bool(latched), "emergency_queued": bool(self._emergency_pending())}

    def mission_warning_counts(self, mission_id=None) -> dict:
        """#23: this mission's warnings by kind (every phase), as counted past the dedup (default: the active one)."""
        mid = self.core.commands.mission_id if mission_id is None else mission_id
        out: dict = {}
        for (m, kind, _phase), n in self.warn_counts.items():
            if m == mid:
                out[kind] = out.get(kind, 0) + n
        return out

    def stall_warnings(self, mission_id) -> int:
        """#23 C3: the evidence a return was stalling -- this mission's progress_stalled / tracking_slow in return_home."""
        return sum(n for (m, kind, phase), n in self.warn_counts.items()
                   if m == mission_id and phase == "return_home" and kind in ("progress_stalled", "tracking_slow"))

    _plan_jobs = None  # the rows of the mission's list told so far, and whether the last of them was told open

    def _plan_jobs_note(self) -> None:
        """``plan_job`` rows: each request to the planning worker as it is asked and as it ends -- the times, the status,
        why an answer was thrown away (mock day 2026-12-26: 175 s at a stand with one answer in the record)."""
        now = self.core.state.get("async_plans")
        before, told, open_ = self._plan_jobs or (None, 0, None)
        for list_ in ((before, now) if before is not None and before is not now else (now,)):
            if list_ is None:
                continue
            if list_ is not before and not (told and len(list_) >= told and list_[told - 1] is before[told - 1]):
                told, open_ = 0, None  # another mission's; an adoption only copies the list
            while open_ is not None or told < len(list_):
                if open_ is None:
                    open_, told = list_[told], told + 1
                    self._emit({"t": "plan_job", "stage": "asked", **self.core._diag_value(  # noqa: SLF001
                        {k: open_[k] for k in ("site", "job", "phase", "requested_s", "asked") if k in open_})})
                if "finished_s" not in open_:
                    break
                self._emit({"t": "plan_job", "stage": "ended", **self.core._diag_value(open_)})  # noqa: SLF001
                open_ = None
        self._plan_jobs = None if now is None else (now, told, open_)

    def _emit(self, event: dict) -> None:
        if self.events is not None:
            try:
                self.events(event)
            except Exception:  # noqa: BLE001 -- the record never holds the tick (design 10.3)
                pass

    def _settle_exception(self, now_ns: int, t: float, reason: str) -> None:
        """6a (design 5): after the emergency (DISARM first, and its own mission end), the tick's console requests are
        answered now rather than ``invalid`` next tick: this tick's apply records, or -- none made -- what an apply under
        way recorded plus ``tick_failed`` for every command not recorded or still queued (the queue emptied either
        way); ``tick_end`` once, only when this tick's ``link.begin`` was entered and no ``tick_end`` was tried."""
        session, cmds = self.session, self.core.commands
        try:
            records = session.last_records if session.last_records is not None else cmds.abandon(t)
        except Exception:  # noqa: BLE001 -- the queue is emptied by force: nothing old runs in a later generation
            cmds._queue, cmds.applying = [], None  # noqa: SLF001
            records = []
        if not session.began or self._tick_end_tried:
            return
        try:
            safety = self.core.safety_state(t)
        except Exception:  # noqa: BLE001 -- the least state: the exception itself
            safety = {"real_exception": reason}
        self._tick_end_tried = True
        try:
            session.tick_end(now_ns / 1e9, records, safety, (0.0, 0.0), None)
        except Exception:  # noqa: BLE001 -- the rest is answered invalid next tick (the present behaviour)
            pass

    # --- collection, then the one output branch and the send ---------------------------------------------------------
    def _collect(self, now_ns: int, t: float, rec: TickRecord) -> None:
        try:
            self._collect_(now_ns, t, rec)
        finally:
            self._pair_recovery()  # S10's end opens the core's recovery here (Codex round 1 P3-1)

    def _collect_(self, now_ns: int, t: float, rec: TickRecord) -> None:
        if self.session.ended_unclaimed():
            release = self._release_allowed(now_ns)
            # PR 7 design 6.1, 2: the bypasses applied during this mission, in its result whether the collection
            # holds or fails (Codex 7c-1b-1 round 1 P2-4) -- an aggregate of F1 / SLAM evidence leaves out the runs
            # that had any (a session's end state cannot tell one turned off mid-session)
            if self.core.mission_kind == "C":
                # Codex 3b-2 r1 P3 (R1): C is always the D5 bypass form over its region, whatever the session toggle
                self._mission_bypass.add("d5_pocket")
            # whatever ended it: a hold or an operator's wait of this mission is no wait of the next one's (the permit's
            # own latch comes here without ``_emergency``), and its standing is off this one's work clock
            if self._operator_row is not None:
                self._clock_without(self._operator_row["time"], t, now_ns)
                self._operator_row_end(t, str(self.core.commands.end_reason or "end"))
            self._slow_hold_end(now_ns, t, str(self.core.commands.end_reason or "end"))
            self._lift_back = None
            used, self._mission_bypass = sorted(self._mission_bypass | self._shown_bypass()), set()
            self._clean_end_stops, n_ = None, len(self.session.results)
            self.session.end_mission(t, lift_m=self._measured_lift(), release_allowed=release, bypassed=used)
            self._c_retry_note_end()
            # S10's end leaves the authority through its own control stop (STOP_PENDING); any other end latches
            if self.permit.state in (ra.ARMING, ra.READY, ra.DRIVING):
                self.permit.mission_ended(now_ns, self.core.commands.end_reason or "end")
            row_ = dict(self.session.results[-1]) if len(self.session.results) > n_ else {}
            self._emit({"t": "mission_result", **row_})  # on disk at once: the run may go on for an hour
            # latched by this end and by nothing before it (a late send latches in the same tick)
            if (row_.get("outcome") == "done" or self._go_stopped(row_) or self._go_blocked(self._relook, row_)) and not row_.get("collect_failed") \
                    and str(self.permit.reason).startswith("mission_end:"):
                self._clean_end_stops = self.link.a.stops
                self._relook_clean_end()
            self.frozen, self.adopted_for, self.waiting = None, None, None

    def _release_allowed(self, now_ns: int):
        if self._c_hold_end():
            return "relocalize"  # 10b-3b-3 (Codex plan r1 P2-2): by the end's cause, not the hold read again now
        sl = self.evidence.slam(now_ns)
        if sl.mode == "holding" and sl.hold_travel_m > self.hold_limit_now():
            self._hold_expired("collection", "hold_too_long")
            return "relocalize"
        if self._stale_wait is not None or (self._stale_tick_ns is not None
                                            and self._stale_tick_ns == getattr(self, "_tick_ns", None)):
            # refusal bundle 1 (plan 2.4): no hold released on a stale correction (its expiry first) -- in the tick the
            # wait ended in too, whatever ended it (Codex impl round 3 P2-1)
            return False
        fresh = sl.pose_reply_ns is not None and now_ns - sl.pose_reply_ns <= ra.SLAM_MAX_AGE_S * 1e9
        return bool(fresh and self.odom_continuous and self.core.slam.get("stop_now"))

    def _send(self, now_ns: int, rec: TickRecord) -> None:
        permit, port = self.permit, self.port
        send_ns = int(self.clock())
        elapsed = max(0.0, (send_ns - now_ns) / 1e9)  # the tick's own time before its first write (design 3)
        rec.elapsed_s = elapsed
        late = None
        if rec.branch != "emergency" and permit.state in (ra.READY, ra.DRIVING) \
                and (rec.branch == "s10" or getattr(self, "_candidate", None) is not None):
            late = self._send_refusal(now_ns, send_ns, elapsed)
        if rec.branch == "emergency":
            pass  # the latch queued the DISARM
        elif late is not None:
            # the authority and the evidence at the send, not at the tick's start (round 2 P1-1): S10's stop included
            rec.branch, rec.reason = "emergency", late
            self._emergency(now_ns, late)
        elif rec.branch == "s10" and permit.state in (ra.READY, ra.DRIVING):
            self._mark_stop()  # 6a: S10's stop is this tick's stop too
            sample, why = self._hold_sample()  # 6a (design 2): the same fresh-sample rule as a wait's frame
            if self._measured_lift() is None or self._measured_steering() is None or why == "no_measurement":
                self._emergency(now_ns, "s10_measurement")
            elif sample is None:
                self._emergency(now_ns, f"s10_no_sample:{why}")  # no position-holding stop: the DISARM stops
            else:
                q, lift, acq = sample
                r = port.control_stop(steering_rad=q, lift_m=lift, now_ns=now_ns,
                                      expires_ns=now_ns + int(DRIVE_LIFE_S * 1e9))
                if r.kind != "queued":
                    self._emergency(now_ns, f"s10_stop:{r.reason}")
                else:
                    self._book(now_ns, r.seq, 0.0, 0.0, (q,), lift, False, "stop", steer=(q,))
                    self._hold_acq[int(r.seq) & 0xFFFF] = acq
                    permit.control_stop(now_ns, r.seq)
                    self._s10_stopping = True
                    rec.seqs.append(r.seq)
        elif permit.state in (ra.READY, ra.DRIVING) and getattr(self, "_candidate", None) is not None:
            command_, steer, out, sink = self._candidate
            wait = self._wait_reason_now(send_ns, out)
            if wait is None and elapsed > SLOW_TICK_S:
                self._withdraw_stall_this_tick()  # PR-b 4+0 (Codex PR-b round 20 P2): the late send's own wait
            if wait is not None or elapsed > SLOW_TICK_S:
                rec.branch, rec.reason = "wait", wait or ("tick_late" if self._sent_late else "tick_slow")
                self._snapshot_only = self._snapshot_only and elapsed <= SLOW_TICK_S
                self._wait_frame(now_ns, rec)
            elif out.source == "auto" and permit.drive_allowed():
                rec.branch = "auto"
                self._auto_drive(now_ns, command_, steer, rec)
            else:
                rec.branch, rec.reason = "wait", f"output:{out.source}"
                self._wait_frame(now_ns, rec)
        else:
            rec.branch = rec.branch or "none"
        self._candidate = None
        if self._clear_asked:
            self._clear_now(now_ns)
        self._transmit(now_ns)

    def _cut_stuck_write(self, now_ns: int):
        """A frame started and not finished by its own expiry (design 8), read on the clock (round 3 P1-2): the link
        is lost -- closed and reopened (the half frame abandoned, never finished), the stop left to the MCU's command
        expiry meanwhile, the first frame after it the DISARM. True when it cut."""
        partial = getattr(self.transport, "partial_frame", None)
        stuck = getattr(self.transport, "partial_since_ns", None)
        deadline = None
        if partial is not None and getattr(partial, "expires_ns", None) is not None:
            deadline = int(partial.expires_ns)  # the frame's own expiry, not its first byte's (round 2 P2-1)
        elif stuck is not None:
            deadline = int(stuck) + int(DRIVE_LIFE_S * 1e9)
        if deadline is None or int(self.clock()) < deadline:
            return None
        try:
            self.transport.resync(self.host, now_ns)
        except Exception as exc:  # noqa: BLE001 -- still stuck: judged again next tick, the permit still ticking
            return f"link_stuck:resync_failed:{type(exc).__name__}"
        return "link_stuck"

    def _lease_valid(self, ns: int) -> bool:
        """The operator's lease still held at ``ns`` by the arbiter's own expiry rule (a lease the next ``begin`` would
        drop is no authority now)."""
        a = self.link.a
        lease = a.lease
        return lease is not None and ns / 1e9 <= lease.renewed_mono + a.config.lease_timeout_s

    # --- the lost operator waited for (docs/plans/2026-12-17-operator-loss-pause.md) --------------------------------
    def _operator_may_wait(self, lease) -> bool:
        """Whether a lease lost now is waited for, not the end: the mission drives (armed, running, its first moving
        DRIVE proven, no S10 stop or release under way) and the operator did not ask for the end just before."""
        cmds = self.core.commands
        if self.frozen is not None and (self.frozen.b or {}).get("relook_m") is not None:
            return False  # C's relook move ends with its lease (design 2.2): never waited for, never resumed
        return ((self.permit.state == ra.DRIVING or self.permit.rearming) and cmds.status == "running" and not self._s10_stopping
                and not self.closing and self.core.end_release_due is None
                and (not self._first_drive_open() or self.link.a.operator_wait is not None)
                and not self.channels.end_asked(lease.client_id, lease.lease_id))

    def _operator_waits(self) -> bool:
        """The operator is waited for now, or would be at the next tick head (the lease ran out or its holder's
        connection changed since the batch)."""
        a = self.link.a
        if a.mode != "AUTO" or a.config.auto_lease_loss != "wait":
            return False
        return a.operator_wait is not None or (a.lease is not None and self._operator_may_wait(a.lease))

    def _authority_stands(self, ns: int) -> bool:
        return self._lease_valid(ns) or self.link.a.operator_wait is not None

    def _lease_refusal(self, booked, ns: int) -> tuple | None:
        """The gate's lease check: without one only this wait's hold frames go out; a DRIVE becomes one."""
        if self._lease_valid(ns):
            return None
        if booked is None or booked.kind == "stop" or not self._operator_waits():
            return "lease_expired", "alarm"
        return None if booked.kind == "hold" else (OPERATOR_LOST, "wait")

    def _booked_kind(self, frame) -> str | None:
        return next((f.kind for f in self.book.frames if f.seq == (int(frame.seq) & 0xFFFF)), None)

    def _operator_evidence_new(self) -> bool:
        """The pose answered and the map installed are of scans whose first beam is later than the newest loss."""
        return self._evidence_after(round(self.link.a.operator_wait.lost_at * 1e9))

    def _evidence_after(self, lost_ns: int) -> bool:
        if self._fresh_ns is None or self._fresh_ns <= lost_ns:
            return False  # whatever is bypassed: the truck may have been moved while nobody watched
        newest = None if self.real_layer is None else self.real_layer.installed_newest_s()
        return self.real_layer is None or (newest is not None and newest > self._t(lost_ns))

    def _operator_wait_view(self, now_ns: int) -> dict | None:
        w = self.link.a.operator_wait
        if w is None:
            return self._page_away
        # ``id``: one per wait, a second loss inside it included (a page's repeated press goes to its own wait only)
        return {"id": round(w.since * 1e9), "client_id": w.client_id, "left_s": None if w.until == math.inf else max(0.0, w.until - int(now_ns) / 1e9), "reason": w.reason, "losses": w.losses,
                "resume": w.resume, "phase": self.core.ms.phase, "loaded": bool(self.loaded())}

    def _operator_row_end(self, t: float, why: str) -> None:
        row, self._operator_row = self._operator_row, None
        if row is not None:
            length = max(0.0, float(t) - row["time"])
            self._emit({**row, "event": "end", "time": float(t), "length_s": length, "why": why,
                        "lift_sank_m": None if self._lift_back is None else self._lift_back["sank_m"]})

    def _operator_wait_tick(self, now_ns: int, t: float, layer_stop) -> bool:
        """True while the lost operator is waited for: this tick sends a hold frame and runs nothing of the mission.
        It ends when the operator is back (``Arbiter._renew``) or asked to go on, the truck stands and the evidence is newer
        than the loss."""
        a, cmds = self.link.a, self.core.commands
        w = a.operator_wait
        if w is None:
            return False
        if self._operator_row is None or self._operator_row["losses"] != w.losses:
            again = self._operator_row is not None
            start = self._operator_row["time"] if again else float(t)
            self._operator_row = {"t": "operator_wait", "event": "again" if again else "start", "time": start,
                                  "reason": w.reason, "losses": w.losses, "phase": self.core.ms.phase,
                                  "mission_id": cmds.mission_id}
            self._emit({**self._operator_row, "time": float(t)})
            self.port.new_control_generation()  # no frame of the lost authority stays queued
            if self._slow_hold is not None:  # this wait stands the truck from here: one closed wait for each
                self._slow_hold_end(now_ns, t, "operator_lost" if w.until != math.inf else "kept")
            self._lift_back_open(t, now_ns)
        self._cusp_withhold(now_ns)
        self._lift_sank(t)
        if not (w.resume and not self.permit.rearming and a.stop_confirmed and layer_stop is None and not self._stale_read
                and (self.real_layer is None or not self.real_layer.installing())
                and self._ready(now_ns, "drive") is None and self._operator_evidence_new()):
            return True
        ns_ = int(self.clock())  # the decision's own instant: a deadline, a lease or a page gone since the tick began
        if ns_ / 1e9 >= w.until or not self._lease_valid(ns_) or self.channels.moved_since(self.serial):
            return True
        # before a plan's open wait, which stays the last one (work_elapsed counts the union)
        self._clock_without(self._operator_row["time"], t, now_ns)
        a.end_operator_wait(now_ns / 1e9)
        self._start_since = None  # the person's press: a start waiting meanwhile has its time from here
        if self._start_retry is not None:
            self._start_retry["since_ns"] = int(now_ns)
        self._operator_row_end(t, "resumed")
        self._lift_back_begin(t)
        return False

    # --- a slow program (docs/plans/2026-12-17-short-stall-hold.md) ----------------------------------------------------
    SLOW_HOLDS_MAX = 10  # this many times slow in a row within the window: the computer is too slow (provisional)
    SLOW_HOLDS_WINDOW_S = 60.0
    SLOW_HOLD_S = 10.0  # standing this long without going on ends the mission

    SLOW_PROGRESS_M, SLOW_PROGRESS_LIFT_M = 0.05, 0.01  # driven, or the forks moved, this far over them: slow, but getting there

    def _slow_count(self, now_ns: int) -> None:
        """One more stand for slowness, with how far the mission was at it."""
        times = self._slow_times
        times.append(int(now_ns))
        while times[0] <= now_ns - self.SLOW_HOLDS_WINDOW_S * 1e9:
            times.popleft()
        self._slow_at = {ns: v for ns, v in self._slow_at.items() if ns >= times[0]}
        self._slow_at[int(now_ns)] = (self.core.commands.mission_id, self.core.ms.phase, self.odom_travel, self._slow_lift())

    def _slow_lift(self) -> float:
        return 0.0 if self.host.state is None else float(lift_of(self, self.host.state))

    def _slow_stuck(self) -> bool:
        """``SLOW_HOLDS_MAX`` stands within the window and the mission no further over the last so many: in the phase of the first
        of them still, and neither driven nor lifted on since (``SLOW_PROGRESS_M``, ``SLOW_PROGRESS_LIFT_M``). A truck that goes on after each is slow and arrives (the
        lead, 2026-12-24: an end is for want of progress, not for a count)."""
        times = self._slow_times
        if len(times) < self.SLOW_HOLDS_MAX:
            return False
        if self.core.stands_blocked(self._t(times[-1])):
            return False  # something in its way holds it, not the computer (the truck 2026-12-28: ended 85 s into such a stand)
        was = self._slow_at.get(times[-self.SLOW_HOLDS_MAX])
        return was is None or was[:2] == (self.core.commands.mission_id, self.core.ms.phase) \
            and self.odom_travel - was[2] < self.SLOW_PROGRESS_M \
            and abs(self._slow_lift() - was[3]) < self.SLOW_PROGRESS_LIFT_M

    def _slow_told(self, now_ns: int, t: float) -> None:
        """Slow again and again and no further: told, and gone on -- no person makes the computer faster (the lead, 2026-12-28; the truck
        called four times in one insertion, and each press lasted 10-15 s)."""
        if self._slow_stuck():
            self.warn(t, "computer_too_slow", {"count": len(self._slow_times), "window_s": self.SLOW_HOLDS_WINDOW_S,
                                               "phase": self.core.ms.phase}, key=float(t))
            self._slow_times.clear()

    def _slow_start(self, now_ns: int, t: float) -> str | None:
        """The starts were slow SLOW_STARTS times in a row, or one was late: the reason the mission ends for, or None -- the
        driving truck stands from this tick and goes on by itself; before the ARM nothing moves and it is only told."""
        times, permit = self._slow_times, self.permit.state
        if self.kept_for_person:
            self.slow_starts = 0  # nothing is counted against a truck that stands for a person: a STOP is read every tick
            return None
        if self._slow_hold is not None and (self._may_stand() or self.permit.rearming):
            self.slow_starts = 0
            self._slow_hold_open(now_ns, t, len(times), "loop_slow")  # it stands already: for newer evidence, and no longer
            return None
        self._slow_count(now_ns)
        self.slow_starts = 0
        n = len(times)
        self.warn(t, "loop_slow", {"count": n, "window_s": self.SLOW_HOLDS_WINDOW_S, "phase": self.core.ms.phase}, key=float(t))
        if permit == ra.OFF:
            times.pop()
            return None
        if not self._may_stand(ra.READY, ra.DRIVING) and not self.permit.rearming:
            return "loop_slow"
        self._slow_told(now_ns, t)
        if self.link.a.operator_wait is not None or permit != ra.DRIVING:
            return None  # it stands already: goes on after the operator's own loss only, or has not begun to move
        self._slow_hold_open(now_ns, t, n, "loop_slow")
        return None

    def _may_stand(self, *states) -> bool:
        """The mission runs in one of the permit's ``states`` (driving), with no stop or release under way: a passing
        trouble stands the truck, armed."""
        return self.permit.state in (states or (ra.DRIVING,)) and self.core.commands.status == "running" and not self._s10_stopping \
            and not self.closing and self.core.end_release_due is None

    # --- the board let go for want of commands (the user, 2026-12-24) --------------------------------------------------
    REARM_IN_TIME_S = 0.5  # no late start for so long before the new ARM

    def _keep_for_person(self, now_ns: int, why: str) -> bool:
        """What did not pass by itself in time (the lead, 2026-12-24): the truck disarms and stands with its mission and its
        load until the operator asks to go on, as after a lost page, but without a limit. The run's own end stays."""
        if why not in KEPT_FOR or not (self.permit.state == ra.DRIVING or self.permit.rearming) \
                or not self._may_rearm(now_ns):
            return False
        a, w = self.link.a, self.link.a.operator_wait
        if w is None or w.until != math.inf or why == "moved_in_silence":  # moved: what was asked or seen before is over
            holder = w.client_id if w is not None else None if a.lease is None else a.lease.client_id
            if holder is None:
                return False
            now = now_ns / 1e9
            a.operator_wait = OperatorWait(holder, now, math.inf, now, why)
            if self.permit.state != ra.REARMING:
                if self._cause is None:
                    self._cause = (int(now_ns), why)  # the instant this end was judged at, later than the tick's start
                self._mark_stop()
                self._bind_permit(now_ns)
                self.permit.let_go(now_ns, why)
                self._let_go_seen(now_ns, self._t(now_ns))
            if self._slow_hold is not None:  # its ten seconds are over: this wait stands the truck from here
                self._slow_hold_end(now_ns, self._t(now_ns), "kept")
            self._slow_times.clear()  # the next slow time after the person's look is a first one
            self.warn(self._t(now_ns), "kept_for_person", {"why": why, "phase": self.core.ms.phase}, key=float(self._t(now_ns)))
        if self.real_layer is not None:
            self.real_layer.end_taken()  # late as it may be: its deadlines start anew from the next result
        return True

    def _carry(self, sample) -> None:
        """The STATEs were gone for a while and came back, the board the same: its wheel counts went on, so the odometry does too
        (``RealOdometry.carry_gaps``). Only as far as the truck rolls by itself: at the session's top speed until the host
        misses the STATEs, the board's last command ends and it has rolled out. More than that somebody else moved it: a
        person asks to go on, on a pose of a scan after it."""
        gap_s, moved = self.odometry.carried
        c = self.host.cfg
        v = self.max_speed_mps * self.params.turn_factor
        limit = v * (c.state_max_age_s + TICK_S + c.cap_ms / 1000 + ROLL_OUT_S) + DUTY_FALL_S2_PER_M * v * v + COUNTS_STILL_M
        self.samples.clear()  # no speed and no stand across it
        self.samples.append(sample)
        self._end_still()
        self.stand_since_ns = None
        row = {"gap_s": gap_s, "moved_m": moved, "limit_m": limit}
        if self._carried is None or moved - limit > self._carried["moved_m"] - self._carried["limit_m"]:
            self._carried = row
        self.warn(self._t(int(sample.host_ns)), "silence_carried", {**row, "phase": self.core.ms.phase}, key=int(sample.state.mcu_time_us))

    @property
    def kept_for_person(self) -> bool:
        w = self.link.a.operator_wait
        return w is not None and w.until == math.inf

    @staticmethod
    def _stops_board(s) -> bool:
        """A fault or an emergency stop a person clears; the board's own want of commands is none."""
        return bool(int(s.fault_flags) & ~int(FaultFlag.COMMAND_TIMEOUT) & int(FW_STOP_FAULTS)) or s.mode in (Mode.FAULT, Mode.ESTOP)

    WHEELS_STAND_TRIES = 3  # stands at one place before a person is called (the lead, 2026-12-29: to begin with)
    WHEELS_STAND_PLACE_M = 0.02  # driven on by less than this, it is the same place

    def _wheels_stand_why(self, now_ns: int, t: float) -> str:
        """Both wheels stand under their request: counted at this place, and the reason the permit goes by. A mission that
        may not arm anew ends as a dead wheel does."""
        if self.permit.state not in (ra.READY, ra.DRIVING, ra.REARMING) or not self._may_rearm(now_ns):
            return "watch:watch_wheel"
        mid, w = self.core.commands.mission_id, self._wheels_stood
        if w is None or w["mission_id"] != mid or abs(self.odom_travel - w["travel"]) >= self.WHEELS_STAND_PLACE_M:
            w = self._wheels_stood = {"mission_id": mid, "n": 0, "travel": self.odom_travel}
        w["n"] += 1
        self._emit({"t": WHEELS_STAND, "ns": int(now_ns), "time": float(t), "n": w["n"], "phase": self.core.ms.phase,
                    "travel_m": self.odom_travel})
        return WHEELS_STAND

    def _keep_wheels_stand(self, now_ns: int) -> bool:
        """The last try at this place: the truck stands for a person, who may go on once it is looked at. Just before a gear
        change the next leg, the other way, is tried first, once."""
        w = self._wheels_stood
        if w["n"] < self.WHEELS_STAND_TRIES:
            return False
        if not w.get("next_leg") and self.core.stand_release_open(self.core.ms.phase):
            stood_ = getattr(self.core.hooks.cusp_monitor(), "wheels_stood", None)
            w["next_leg"] = stood_ is not None and bool(stood_())
            if w["next_leg"]:
                return False
        if not self._keep_for_person(now_ns, WHEELS_STAND):
            return False
        self._wheels_stood = None
        return True

    def _may_rearm(self, now_ns: int) -> bool:
        """The authority lost now is the program's or the link's own doing: the running mission stands and arms anew by itself.
        Not after a STOP, a fault of the board or a new boot. Before the first move is proven it starts again from its first
        ARM instead (``_starts_over``). C's move to read goes on too; it still ends with its lease (``_operator_may_wait``)."""
        a, s = self.link.a, self.host.state
        permit, cmds = self.permit, self.core.commands
        if s is None or self._stops_board(s) or self._stop_fault_for == cmds.mission_id:
            return False
        if cmds.status != "running" or a.mode != "AUTO" or self._s10_stopping or self.closing or self.fatal_source is not None \
                or self.core.end_release_due is not None or getattr(self.transport, "lost", None) is not None \
                or (self._let_go is not None and self._let_go["boot"] != int(s.boot_id)) \
                or not self.host.authorized and str(getattr(self.host, "revoked_why", None) or "").startswith(REVOKED_FOR_GOOD):
            return False
        if permit.state == ra.ARMING and not permit.rearming and self.host.revoked_why in ARM_REFUSED:
            return False  # the board's own no to the start's ARM, not a moment lost
        w = self._let_go
        # the board armed by anyone since: more often than this loop asked
        return not permit.rearming or w is None or 0 <= int(s.arm_gen) - w["gen"] <= w["asks"]

    def _starts_over(self) -> bool:
        """Lost in the first ARM's exchange, or before B's or C's first move was proven: the checks made for that ARM and
        that move are of a stand before the loss, so the start is made anew (docs/plans/2026-12-26-late-at-the-start.md)."""
        fz, mid = self.frozen, self.core.commands.mission_id
        return (self.permit.lost_in == ra.ARMING or self._first_drive_open()
                or fz is not None and fz.kind in ("B", "C") and self._first_drive is None and self._moved_for != mid)

    def _start_over(self, now_ns: int) -> None:
        """The board disarmed, the truck standing: the mission waits for its first ARM again, as before it was asked. What the
        first try had seen move counts still: the operator's look is held to its own stand (``_d5_disturbed``)."""
        t, mid = self._t(now_ns), self.core.commands.mission_id
        if any(f is not None and f.get("violated") is not None for f in (self._first_drive, self._fd_pending)):
            self.permit.latch(now_ns, "stop_ended")  # as ``_first_drive_end`` says it
            return
        self.permit.back_to_start(now_ns)
        self.adopted_for = self._first_drive = self._fd_pending = self._moved_for = self._let_go = self._d5_armed_for = None
        if self.imu_watch is not None:
            self.imu_watch.disarm()
        # the stand is that start's wait from here, with its own checks and one limit from its first loss on
        self._slow_hold_end(now_ns, t, "start_over")
        self._lift_back = None
        if self._start_since is None or self._start_since["mission_id"] != mid:
            self._start_since = {"mission_id": mid, "ns": int(now_ns)}
        self._start_failed(now_ns, t, "let_go")
        self._start_retry["since_ns"] = min(self._start_retry["since_ns"], self._start_since["ns"])

    def _tilted_in_start(self, now_ns: int) -> str | None:
        """What the tilt watch saw up to a loss in the start: the start made again takes a baseline of its own."""
        if self.imu_watch is None or self._bypassed("imu"):
            return None
        self._pull_imu()
        why = self.imu_watch.judge(now_ns)
        return why if why in ("watch_imu_moved", "watch_tilt") else None  # late samples are the loss itself

    def _let_go_seen(self, now_ns: int, t: float) -> None:
        """Opens the mission's stand as the permit goes to REARMING, and ends it for good on what a person clears."""
        permit = self.permit
        if not permit.rearming:
            self._let_go = None
            return
        if self._let_go is None:
            start, unanswered = self._starts_over(), permit.lost_in == ra.ARMING and self._arm_from is not None
            boot, gen = self._arm_from if unanswered else (int(self.host.state.boot_id), int(self.host.state.arm_gen))
            # an ARM out and not seen through: its own generation, named already or not, is the one more
            out = permit.arm_written or getattr(self.transport, "partial_frame", None) is not None
            self._let_go = {"boot": boot, "gen": gen, "why": None, "start": start, "asks": int(unanswered and out)}
            # nor does a late cycle of the board in the same tick hide it (Codex 2026-12-30)
            tilted = self._tilted_in_start(now_ns) if start or permit.events[-1].reason == BOARD_LATE else None
            if tilted is not None:
                permit.latch(now_ns, f"watch:{tilted}")
                return
            self._insert_moving = False  # its next moving frame is a resume, whatever the board was told in between
            times = self._slow_times
            if self._slow_hold is None:  # one stand, one count
                self._slow_count(now_ns)
            self.warn(t, "board_let_go", {"why": permit.events[-1].reason, "phase": self.core.ms.phase}, key=float(t))
            if self.link.a.operator_wait is None:
                self._slow_hold_open(now_ns, t, len(times), WHEELS_STAND if permit.events[-1].reason == WHEELS_STAND
                                     else "new_scans" if permit.events[-1].reason in SCANS_AWAY else "board_let_go")
                self._slow_told(now_ns, t)
        elif not self._may_rearm(now_ns):
            self.permit.latch(now_ns, "authorization_revoked")

    def _rearm_tick(self, now_ns: int) -> None:
        """Standing in REARMING: the new ARM once the ticks are in time again, the operator holds the truck, and it stands
        with everything a first ARM asks for."""
        permit, w = self.permit, self._let_go
        if permit.state != ra.REARMING or w is None or not self._may_rearm(now_ns):  # a cancel or a pause of this very tick
            return
        why, base = permit.rearm_refusal(now_ns), None
        if why is None and self._slow_times and now_ns - max(self._slow_times[-1], (self._slow_hold or {}).get("slow_ns", 0)) \
                < self.REARM_IN_TIME_S * 1e9:
            why = "tick_late"
        if why is None and (not self._lease_valid(now_ns) or self.link.a.operator_wait is not None and not self.link.a.operator_wait.resume):
            why = OPERATOR_LOST
        if why is None and self.real_layer is not None:
            why = self.real_layer.watchdog(self._t(now_ns))  # a late map takes the ARM back at its first byte
        if why is None and self._stale_read:
            why = "wait:slam_stale"  # this tick's pose was read closed: it takes the ARM back the same way
        why = why or self._pre_arm_refusal(now_ns)
        if why is None and self.imu_watch is not None and not self._bypassed("imu"):
            base, why = self.imu_watch.baseline(self.still_since_ns)
            if self._imu_go_without(now_ns, why):
                why = None
        if why is None and w["start"]:
            self._start_over(now_ns)
        elif why is None:
            a = self.link.a
            self._arm_binding, self._kept = (None if a.lease is None else a.lease.lease_id, a.control_gen), set()
            self._arm_from = (int(self.host.state.boot_id), int(self.host.state.arm_gen))
            why = permit.rearm(now_ns)
            if why is None:
                w["asks"] += 1
                if base is not None:
                    self._imu_watch_arm(now_ns, base)
        if why != w["why"]:
            w["why"] = why
            self._emit({"t": "rearm", "ns": int(now_ns), "asks": w["asks"], "waits_for": why})

    def _own_late(self, now_ns: int, ns: int) -> bool:
        """This tick took so long that nothing of it may move the truck (over ``LATE_TICK_S``, or its STATE, young as the tick
        began, is past its age by now), and the truck may stand for it: the wait's zero goes out, the next tick opens the slow
        hold on a STATE of its own. Later than ``LATE_HOLD_S`` the board has run out of its command: ① as before."""
        spent = (ns - now_ns) / 1e9
        return OWN_LATE_S < spent <= LATE_HOLD_S and self._may_stand(ra.READY, ra.DRIVING) and self.host.health(now_ns).fresh \
            and (spent > LATE_TICK_S or not self.host.health(ns).fresh)

    LAYER_HOLD_AFTER_S = 1.0  # a map late this long is no passing wait any more

    def _layer_late(self, now_ns: int, t: float, layer_stop) -> str | None:
        """The obstacle map is late for longer than a passing wait (docs/plans/2026-12-18-layer-compute-late.md): the
        wheels stand already; the driving mission goes onto the slow hold, so it goes on as after one. The layer's own
        end (``overdue_end_s``) is asked before this; before the ARM nothing moves and nothing is opened."""
        if layer_stop != "layer_overdue" or self._slow_hold is not None or self.link.a.operator_wait is not None \
                or not self._may_stand():
            return None
        since = getattr(self.real_layer, "overdue_since", None)
        if since is None:
            return None
        if self._late_lift is None or self._late_lift[0] != since:  # a wait of its own: the height it began at
            self._late_lift = (since, self._measured_lift())
        if t - since <= self.LAYER_HOLD_AFTER_S:
            return None
        times = self._slow_times
        self._slow_count(now_ns)
        self._slow_told(now_ns, t)
        self._slow_hold_open(now_ns, t, len(times), "layer_overdue")
        return None

    LAYER_WAIT_SHOWN_S = 1.0

    def _layer_wait_view(self, now_ns: int) -> dict | None:
        """Waiting for the obstacle map: since when, how long at most, and whether its scans still come."""
        lay = self.real_layer
        since = getattr(lay, "overdue_since", None)
        if since is None or self._t(now_ns) - since < self.LAYER_WAIT_SHOWN_S:
            return None
        newest = max(lay.last_beam_s.values(), default=None)
        return {"since_s": self._t(now_ns) - since, "limit_s": lay.overdue_end_s,
                "scans": newest is not None and self._t(now_ns) - newest < 1.0}

    def _slow_hold_open(self, now_ns: int, t: float, n: int, why: str) -> None:
        again = self._slow_hold is not None
        self._slow_hold = {"t": "slow_hold", "event": "again" if again else "start",
                           "time": self._slow_hold["time"] if again else float(t),
                           "ns": self._slow_hold["ns"] if again else int(now_ns), "slow_ns": int(now_ns), "in_window": n,
                           "phase": self.core.ms.phase, "mission_id": self.core.commands.mission_id, "why_held": why}
        self._emit(dict(self._slow_hold))
        if not again:
            self._lift_back_open(t, now_ns)

    def _slow_hold_end(self, now_ns: int, t: float, why: str) -> None:
        row, self._slow_hold = self._slow_hold, None
        if row is not None:
            self._clock_without(row["time"], t, now_ns)
            self._emit({**row, "event": "end", "start_s": row["time"], "time": float(t), "length_s": float(t) - row["time"],
                        "why": why})

    def _slow_hold_view(self, now_ns: int) -> dict | None:
        h = self._slow_hold
        return None if h is None else {"since_s": self._t(now_ns) - h["time"], "limit_s": None if self._awaits_scans() else self.SLOW_HOLD_S,
                                       "rearming": self.permit.rearming,
                                       "why": "new_scans" if self._scans_silent(self._t(now_ns)) else
                                       "new_pose" if self._awaits_scans() else h["why_held"],
                                       "in_window": h["in_window"]}

    def _slow_hold_tick(self, now_ns: int, t: float, layer_stop) -> bool:
        """True while the truck stands for the slow ticks, as ``_operator_wait_tick``: hold frames, nothing of the
        mission. It ends by itself once the truck stands and the pose and the map are of scans after them."""
        h = self._slow_hold
        if h is None:
            return False
        self._cusp_withhold(now_ns)
        self._lift_sank(t)
        if not (self.link.a.stop_confirmed and not self.permit.rearming and layer_stop is None and not self._stale_read
                and (self.real_layer is None or not self.real_layer.installing())
                and self._ready(now_ns, "drive") is None
                and self._evidence_after(h["slow_ns"])
                and int(self.clock()) - h["ns"] < self.SLOW_HOLD_S * 1e9):  # the decision's own instant
            return True
        self._slow_hold_end(now_ns, t, "resumed")
        self._lift_back_begin(t)
        return False

    def _lift_back_open(self, t: float, now_ns: int) -> None:
        """The height held from here on, kept for the raise after the hold."""
        if self._lift_back is None:
            late, since = self._late_lift, getattr(self.real_layer, "overdue_since", None)
            # the truck may stand for a late map already: the height of that wait's first tick, whichever wait opens
            height = late[1] if late is not None and since is not None and late[0] == since else self._measured_lift()
            if self._lift_was is not None and self.core.ms.phase not in LOWERING and (height is None or self._lift_was > height):
                height = self._lift_was  # it sank within the late tick itself
            self._lift_back = {"height_m": height, "sank_m": 0.0, "since": None, "key": float(t),
                               "raised_s": 0.0, "slam_s": 0.0}
        elif self._lift_back["since"] is not None:  # held again during the raise: its time is closed here
            self._lift_back_clock(self._lift_back, t)
            self._clock_without(self._lift_back["since"], t, now_ns)
            self._lift_back.update(sank_m=0.0, key=float(t), since=None)  # one limit for one height, however often held

    @staticmethod
    def _lift_back_clock(back: dict, t: float) -> float:
        """The raise's time since the last tick, on its own clock or, when that tick held the lift for the SLAM
        (``held``, set after its output), on the SLAM's -- each with the limit of the stages' own."""
        step = t - max(back.get("t", 0.0), back["since"])
        back["t"] = float(t)
        back["slam_s" if back.get("held") else "raised_s"] += step
        return step

    def _lift_back_begin(self, t: float) -> None:
        """At the resume: the raise of forks that sank begins, or is not needed (or not this stage's)."""
        back, lift, ms = self._lift_back, self._measured_lift(), self.core.ms
        if ms.phase in LOWERING and lift is not None:
            ms.lift_command = min(float(ms.lift_command), float(lift))  # on down from where they are, never up first
        if back is not None and back["sank_m"] > WAIT_LIFT_RISE_M and ms.phase not in NO_LIFT_BACK:
            back["since"] = float(t)
        else:
            self._lift_back = None

    def _clock_without(self, since: float, t: float, now_ns: int) -> None:
        """The work clock without [since, t]; a cusp stand counts from here."""
        cmds = self.core.commands
        open_ = bool(cmds.waits) and cmds.waits[-1][1] is None
        cmds.waits.insert(len(cmds.waits) - int(open_), [float(since), float(t)])
        if self._cusp_wait is not None:
            self._cusp_wait["sent_ns"], self._cusp_wait["since_ns"] = int(now_ns), None

    def _lift_sank(self, t: float) -> None:
        """The holds keep the height measured now, so forks that creep down stay down: told once over 5 mm, and raised
        again at the resume (lead 2026-12-17). Not in the lowering, whose own stop settles a little further."""
        back, lift = self._lift_back, self._measured_lift()
        if back is None or lift is None or back["height_m"] is None or self.core.ms.phase in LOWERING:
            return
        back["sank_m"] = max(back["sank_m"], back["height_m"] - float(lift))
        if back["sank_m"] > WAIT_LIFT_RISE_M:
            self.warn(t, "operator_wait_lift_sank", {"sank_m": back["sank_m"], "height_m": back["height_m"],
                                                     "phase": self.core.ms.phase}, key=back["key"])

    def _raised_withdraw_lift(self, now_ns: int, t: float) -> bool:
        """Raised drop 4: forks that sank below the drop height while the truck stands in the withdraw (its planning,
        any wait) go back up before the next moving frame, as after a hold (``_lift_back_tick``) -- not while a wait
        holds the lift too, and not again once they did not come up. True: it begins."""
        core, lift = self.core, self._measured_lift()
        if core.ms.phase != "withdraw" or self._lift_back is not None or lift is None or not core._raised_drop_real():  # noqa: SLF001
            return False
        goal = float(core._raised_plan().drop_command_m)  # noqa: SLF001
        if (goal - float(lift) > core.LIFT_REACH_M and self._withdraw_lift_low != float(core.ms.phase_started)
                and core.commands.status == "running" and self._ready(now_ns, "drive") is None and self._wheels_stand()):
            self._lift_back = {"height_m": goal, "sank_m": goal - float(lift), "since": float(t), "key": float(t),
                               "raised_s": 0.0, "slam_s": 0.0}
            return True
        return False

    def _wheels_stand(self) -> bool:
        """``raise_stand`` without its restart on a skipped tick."""
        since = -1 if self._wheel_mcu_until is None else self._wheel_mcu_until
        after = [x for x in self.samples if x.state.mcu_time_us > since]
        return bool(self.speed.valid and after and counts_still(after, self.params))

    def _from_stand(self, direction: int) -> bool:
        """``MissionCore.from_stand``: ``FromStand`` for this tick's asked direction. It begins at the wheels' measured
        stand (``_wheels_stand``) with no command in effect and no output that may still act."""
        if not self.samples:
            return False
        state = self.core.state
        commanded = float(state.get("command_speed", 0.0))
        standing = commanded == 0.0 and not state.get("outstanding_motion") and self._wheels_stand()
        return self.from_stand.ok(int(direction), newest=self.samples[-1].state, standing=standing,
                                  arm_gen=int(self.samples[-1].state.arm_gen), commanded_mps=commanded)

    def _lift_back_tick(self, now_ns: int, t: float) -> bool:
        """After a resume, forks that sank go back to the height held before: True while the wheels still stand for it
        (a zero-wheel DRIVE at the core's own lift target). Not reached in the core's reach limit: told, and on."""
        back = self._lift_back
        if back is None or back["since"] is None:
            return False
        lift = self._measured_lift()
        reached = lift is not None and back["height_m"] - float(lift) <= self.core.LIFT_REACH_M
        step = self._lift_back_clock(back, t)
        if self.core.withdraw_guard is not None:  # the guard's own limit does not count the raise
            self.core.withdraw_guard["since"] += step
        if (not reached and back["raised_s"] < self.core.LIFT_REACH_LIMIT_S
                and back["slam_s"] <= self.core.LIFT_STALE_LIMIT_S):
            self._wait_reason = None  # what held before the loss is not asked here: it would hold the forks too
            return True
        if not reached:
            self.warn(t, "operator_wait_lift_not_restored", {
                "lift_m": lift, "height_m": back["height_m"], "phase": self.core.ms.phase}, key=back["since"])
            self._withdraw_lift_low = float(self.core.ms.phase_started)
        self._clock_without(back["since"], t, now_ns)
        self._lift_back = None
        return False

    def _send_refusal(self, now_ns: int, send_ns: int, elapsed: float) -> str | None:
        """Read on the clock just before the first write (design 3): the tick's own time, the measurement, the
        readiness evidence (a scan or a SLAM answer that aged during the tick) and the lease -- any is ①."""
        if self._rec.branch != "s10" and self._own_late(now_ns, send_ns):
            self._sent_late = True  # nothing but the wait's zero goes out
        elif elapsed > LATE_TICK_S:
            return "tick_late"
        elif not self.host.health(send_ns).fresh:
            self._emit({"t": "cause", "ns": int(send_ns), "why": "measurement_stale", "where": "send"})
            self._cause = (int(send_ns), "measurement_stale")
            return "measurement_stale"
        why = self._ready(send_ns, "drive")
        if why is not None and ra.latches(why):
            return f"send:{why}"
        if not self._lease_valid(send_ns) and (self._rec.branch == "s10" or not self._operator_waits()):
            return "lease_expired"
        return None

    def _wait_reason_now(self, now_ns, out) -> str | None:
        hold = self.core.state.pop("motion_hold", None)  # this tick's, consumed whichever reason is returned
        self._snapshot_only = hold in (None, "snapshot_installing") and getattr(self, "_wait_reason", None) is None
        why = self._ready(now_ns, "drive")
        if why is not None and ra.latches(why):
            self._emergency(now_ns, why)
            return "latched"
        if self.link.a.operator_wait is not None or not self._lease_valid(now_ns):
            self._cusp_withhold(now_ns)  # (``_send_refusal`` passed: the lost lease is waited for)
            return OPERATOR_LOST
        if self._slow_hold is not None:
            self._cusp_withhold(now_ns)
            return LOOP_SLOW
        if why is not None:
            self._cusp_withhold(now_ns)  # a readiness wait holds the truck: no cusp release on it
            return why
        if hold is not None:
            end_ = ((getattr(self, "_end_hold_now", False) and getattr(self.core, "end_hold_t", None) is not None)
                    or (getattr(self, "_end_stall_kept", False) and self._end_stall_new()))
            if not end_:  # 8.1: an end hold's wait (or the end watch's own stop) keeps the end watch's stop
                self._withdraw_stall_this_tick()  # PR-b 4+0 (Codex PR-b round 19 P2-3): the obstacle side's zero
            return f"hold:{hold}"  # an unconfirmed output beyond what is allowed: wheels 0 now, its queue dropped
        return getattr(self, "_wait_reason", None)

    def _roll_on(self, now_ns: int, requested_speed: float) -> None:
        """After a wait of a tick or two for the snapshot of a new SLAM correction alone, this tick's speed slew starts
        from the speed the truck still has (at most the one commanded before), not from the wait's zero frame: the wait
        never stood it (mock day 2026-12-17: a correction every 0.1-0.3 s halved the speed). Only for a motion this
        tick's permission left standing, the same way, on a STATE of this tick; the permission was asked at no less
        than the measured speed's own bound, and what is applied stays the written zero."""
        if self._rolling is None or now_ns - self._rolling[1] > ROLL_ON_S * 1e9:
            return
        before, v = self._rolling[0], float(self.speed.signed_mps)
        if requested_speed * before > 0.0 and v * before > 0.0 and self.speed.valid and self._hold_sample()[0] is not None:
            self.core.state["command_speed"] = math.copysign(min(abs(v), abs(before)), before)

    def _wait_frame(self, now_ns: int, rec: TickRecord | None) -> None:
        self._mark_stop()  # 5d (7.1 6)
        if self.timed_lift is not None:
            self.timed_lift.let_go()
        if self.core.ms.phase == "raise_pick":
            self._raise_reset = True  # 17-a (Codex impl r1 P2-2): a wait at the send restarts the wheel stand
        port = self.port
        if self._lift_before is not None:
            # the output holds: this tick's lift ramp step is undone, whichever stage chose the wait (round 7 P2-2)
            self.core.ms.lift_command = self._lift_before
        if self._wait_frames_tick >= 1:
            if rec is not None:
                rec.notes.append("wait_frame_skipped:once_per_tick")  # 6a (round 10 P2-1)
            return
        if self._measured_lift() is None or self._measured_steering() is None:
            self._emergency(now_ns, "wait_measurement")
            return
        # 6a (design 2, rounds 10-15): this tick's measurement, never the wait's first target -- the frame holds the
        # axes where they are now; without a fresh sample no frame this tick
        sample, why = self._hold_sample(self._hold_age_s())
        if sample is None:
            if why == "no_measurement":
                self._emergency(now_ns, "wait_measurement")
            else:
                self._skip_hold(now_ns, rec, why)
            return
        q, lift, acq = sample
        self._wait_frames_tick += 1
        # its own time counts from its making: a late one keeps the board armed until the next tick (it runs out at 100 ms)
        until = max(now_ns, int(self.clock())) + int(DRIVE_LIFE_S * 1e9)
        first = self.waiting is None
        if first:
            self.waiting = (q, lift)  # the wait's mark (its first measurement), not a target any more
            r = port.control_stop(steering_rad=q, lift_m=lift, now_ns=now_ns, expires_ns=until)
        else:
            r = port.hold_frame(steering_rad=q, lift_m=lift, now_ns=now_ns, expires_ns=until)
        if r.kind != "queued":
            self._emergency(now_ns, f"wait:{r.reason}")
            return
        if self._snapshot_only and rec is not None and rec.reason == SNAPSHOT_WAIT:
            # the wait's only cause so far (``_roll_on``); a tick of any other end leaves None
            self._snapshot_wait = (float(self.core.state.get("command_speed", 0.0)), int(now_ns)) if first \
                else self._rolling
        self._hold_why = None if rec is None else rec.reason  # bundle 5a: the hold's cause in its frame_queued row
        self._book(now_ns, r.seq, 0.0, 0.0, (q,), lift, False, "hold", steer=(q,))
        self._hold_why = None
        self._hold_acq[int(r.seq) & 0xFFFF] = acq
        if self._cusp_wait is not None:
            self._cusp_wait["seqs"].add(int(r.seq) & 0xFFFF)  # PR-a 3: a zero frame of the cusp stand
        if rec is not None:
            rec.seqs.append(r.seq)

    def _auto_drive(self, now_ns: int, command_, steer, rec: TickRecord) -> None:
        port, permit = self.port, self.permit
        self._c_first_region_ahead()
        # the newest decision only: every unsent older DRIVE (a held moving frame, the wait's hold) is dropped before
        # this one is queued -- a tick that decided to stop never lets an older moving frame out first (Codex PR 5
        # design round 6 P1-1). The wait itself (its target) ends only when this DRIVE is written -- refused at its
        # first byte, the wait goes on at the same target (4c round 5 P1-4).
        self.host.drop_drives("superseded")
        partial = getattr(self.transport, "partial_frame", None)
        partial_seq = None if partial is None else int(partial.seq) & 0xFFFF
        for f in [f for f in self.book.frames if f.written_ns is None and f.seq != partial_seq]:
            self.book.discarded(f.seq)  # never written, now never will be: it cannot act (a half-written one may)
        drive = command_.drive
        speed = float(drive.speed_mps)
        cap_ = self._speed_cap()  # 5c-2 (6, 7b): 0.06 m/s while slam is bypassed or a start was declared
        if abs(speed) > cap_:  # the rear-axle command cap (design 2.5 4)
            drive = self._redrive(math.copysign(cap_, speed), drive, steer)
            speed = float(drive.speed_mps)
        may = self.book.may_act(now_ns)
        if speed != 0.0 and may.get(-1 if speed > 0 else 1, 0.0) > 0.0:
            drive = self._redrive(0.0, drive, steer)  # the turn waits for the other way to settle
            speed = 0.0
        if speed == 0.0:
            self._mark_stop()  # 5d (7.1 6): a zero DRIVE is this tick's stop
        elif self.wheel_start is not None and float(command_.requested_speed) * speed > 0.0:
            # (a request of zero or of the other way: this DRIVE is the slew's way down, never a start -- Codex r1 P1)
            start_ = self._start_speed(now_ns, speed)
            if start_ != speed:
                drive = self._redrive(start_, drive, steer)
                speed = float(drive.speed_mps)
                self._start_raised_ns = int(now_ns)
        lift = float(self.core.ms.lift_command)
        press = self._timed_lift_frame(self._t(now_ns))
        if press is not None and speed != 0.0:
            drive = self._redrive(0.0, drive, steer)
            speed = 0.0
            self._mark_stop()
        if getattr(self, "_steer_frame_ns", None) == int(now_ns) and self._measured_lift() is not None:
            # section 8 (Codex r4 P1): a standing steer's frame holds the lift where it stands (no ramp step goes out)
            if self._lift_before is not None:
                self.core.ms.lift_command = self._lift_before
            lift = float(self._measured_lift())
        sent, mode = lift, "target"
        if self.timed_lift is not None and self.timed_lift.active and self._measured_lift() is not None:
            # a cut lift follows no target: the frame carries the height it has, or the press and its duty; the book
            # gets the height it goes to (the withdraw guard's evidence), never the duty
            lift = sent = float(self._measured_lift())
            if press is not None and press[0] != "hold":
                mode, sent = press
                lift = float(self.core.lift_goal_m)
        want_ = float(np.asarray(steer, dtype=float)[0])
        angle_ = self._steer_sent(now_ns, want_, speed)
        self._pushed = angle_ - want_  # (the slew goes on from the angle without it: ``steer``)
        slow_ = speed if speed == 0.0 else self._c_insert_speed(speed, (angle_,))
        if slow_ != speed:
            drive = self._redrive(slow_, drive, steer)
            speed = float(drive.speed_mps)
        if self._pushed != 0.0:
            drive = dataclasses.replace(drive, steering_rad=(angle_,))
        cmd = port.make_command(now_ns, now_ns + int(DRIVE_LIFE_S * 1e9), drive, steer, sent, mode)
        r = port.command(cmd, now_ns)
        if r.kind != "queued":
            self._emergency(now_ns, f"port:{r.kind}:{r.reason}")
            return
        movable = speed != 0.0 or mode != "target" or (self._measured_lift() is None
                                   or abs(lift - self._measured_lift()) > port.lift_still_m)
        self._book(now_ns, r.seq, speed, float(drive.curvature_inv_m),
                   tuple(float(v) for v in np.asarray(drive.steering_rad)), lift, movable, "drive", steer=steer)
        if mode in ("raise", "lower"):
            self._press_seqs.add(int(r.seq) & 0xFFFF)
        permit.drove(now_ns)
        rec.seqs.append(r.seq)

    # a start keeps this share of the permission's limit: the limit falls as the truck nears what it stops for, and a
    # start sent at the whole of it was over it at the next tick (``residual_over_allowed``) -- cut and begun again
    # until the wheel that turns had gone ahead (Codex 2026-12-22 P1; over 36 restarts in B's last 9 cm, model: 9 -> 8
    # ended early, 12 at the supervised 0.06; docs/validation/2026-12-22-low-speed-start/README.md)
    START_CAP_SHARE = 0.85
    # docs/plans/2026-12-31-cusp-ends.md 4: the permission walks the stop of the speed it is asked for, and the start's is
    # not asked for before it is sent. One cut for it is begun again at the share of the limit that cut it: at the same
    # speed it was cut every other tick, until the wheels' watch called a person
    START_CUT_S = 1.0

    def _start_speed(self, now_ns: int, speed: float) -> float:
        """The DRIVE's speed while the wheels are not both turning yet: at least the start's, within the permission's
        own limit of this tick and the approved cap. A supervised mission's own 0.06 m/s (``_speed_cap``) does not hold
        it (lead 2026-12-22, for the start alone): held there, one wheel rolled up to 75 mm before the other turned.
        It does where the write check judges the room at the speed the truck may still have, and would refuse the
        pieces after a 0.09 m/s one (Codex 2026-12-22, two P1): in C's insertion (``insert_yaw_bound`` inside the
        pallet), and in B while the sweep at the start's speed and its reading's width does not fit from here
        (``b_sweep_bound``: a relook's way back from B's stand)."""
        tracker = self.core.trackers.get(self.core.ms.phase)
        left = getattr(tracker, "leg_remaining_m", None)
        cap, kind = self.max_speed_mps, self.core.mission_kind
        if (kind == "C" and self.core.ms.phase == "insert") or (
                kind == "B" and self.frozen is not None and self.frozen.kind == "B" and (self._b_softer() or self._b_sweep_at(
                    self.wheel_start.cfg.start_mps + self.B_PREVIEW_SPEED_SLACK_MPS) is not None)):
            cap = self._speed_cap()
        limit = None if self.core.obstacle is None else self.core.obstacle.get("permission_cap")
        if limit is not None and limit[0] == self._t(now_ns):
            cap = min(cap, self.START_CAP_SHARE * float(limit[1]))
        cut = self.core.cut_limit
        if (cut is not None and cut[0] is not None and cut[2] > 0.0 and cut[1] * speed > 0.0
                and 0.0 <= self._t(now_ns) - cut[0] <= self.START_CUT_S):
            cap = min(cap, self.START_CAP_SHARE * cut[2])
        return self.wheel_start.command(speed, left_m=None if left is None else float(left()), cap_mps=cap)

    def _redrive(self, speed: float, drive, steer):
        """The tick's DRIVE at another speed, on the steering it already slewed: re-finalized so the wheels, the sent
        q and the record agree -- ``command()`` alone would draw a q past the command range back in while the
        wheels stayed on the held curvature (Codex transport round 31 P2)."""
        from forklift_core.plant.real_vehicle import DriveRefusal

        held = np.asarray(steer, dtype=float)
        d = self.kin.command(float(speed), float(drive.curvature_inv_m))
        return self.kin.stopped(held) if isinstance(d, DriveRefusal) else self.kin.finalize(d, held)

    def _book(self, now_ns, seq, speed, kappa, steering, lift, movable, kind, *, steer=None) -> None:
        s = self.host.state
        seq = int(seq) & 0xFFFF
        a = self.link.a
        # the authority it was decided under: a later lease or control generation never writes it (round 2 P1-2)
        self._binding[seq] = (None if a.lease is None else a.lease.lease_id, a.control_gen)
        self._frame_mission[seq] = self.core.commands.mission_id
        self._frame_motion[seq] = (kind, float(speed), float(lift))  # PR-b 1: the withdraw guard's end (round 7)
        if steer is not None:
            self._steer_of[seq] = np.asarray(steer, dtype=float).copy()
        if movable and s is not None:
            # its MCU deadline is at most the echo (this STATE's MCU time) plus the host's validity cap
            until = int(s.mcu_time_us) + int(self.host.cfg.cap_ms) * 1000
            self._until_before = (seq, self._motion_mcu_until, self._wheel_mcu_until)
            self._motion_mcu_until = until if self._motion_mcu_until is None else max(self._motion_mcu_until, until)
            if float(speed) != 0.0:
                self._wheel_mcu_until = until if self._wheel_mcu_until is None else max(self._wheel_mcu_until, until)
        for old in [k for k in self._binding if k not in {f.seq for f in self.book.frames} and k != seq]:
            self._binding.pop(old, None)
            self._steer_of.pop(old, None)
            self._hold_acq.pop(old, None)
            self._frame_mission.pop(old, None)
            self._frame_motion.pop(old, None)
            self._press_seqs.discard(old)
        self._press_seqs.discard(seq)
        queued = {"t": "frame_queued", "seq": seq, "purpose": kind, "speed_mps": float(speed), "lift_m": float(lift),
                  "decided_ns": int(now_ns), "expires_ns": int(now_ns + int(DRIVE_LIFE_S * 1e9)),
                  "boot": None if s is None else s.boot_id, "arm_gen": None if s is None else s.arm_gen,
                  "echo_mcu_time_us": None if s is None else int(s.mcu_time_us)}
        pf_ = getattr(self, "_presteer_frame", None)
        if pf_ is not None and pf_[0] == int(now_ns):
            queued["presteer"] = {"leg": pf_[1], "step": pf_[2], "stage_s": pf_[3]}  # docs/plans/2026-12-19-cusp-presteer.md
            if pf_[2] == "steer" and "seqs" in (self.core.backoff_steer or {}):
                self.core.backoff_steer["seqs"].append(seq)
        af_ = getattr(self, "_presteer_after", None)
        if (af_ is not None and not af_.get("moved") and "presteer" not in queued and kind == "drive"
                and float(speed) != 0.0):
            # Codex r7 P2, r8 P2: the steered leg's moves until one is written (a stage frame's own mark is kept)
            queued["presteer"] = {"leg": af_["leg"], "step": "move", "stage_s": af_["stage_s"]}
        if self._link_play() is not None:
            queued.update(steer_rad=round(float(steering[0]), 6), kappa_inv_m=round(float(kappa), 6))
            if kind == "drive" and self._pushed != 0.0:
                queued["steer_push_rad"] = round(float(self._pushed), 6)
        raised_ = kind == "drive" and self._start_raised_ns == int(now_ns)
        if raised_:
            queued["wheel_start"] = True  # the wheels' start speed, not the mission's
        if kind == "drive" and getattr(self.core, "swing_less_now", False) and float(speed) != 0.0 and not raised_:
            queued["swing_less"] = True  # docs/plans/2026-12-18-swing-creep.md: it sends less for the swing's half
        if kind == "hold":
            # bundle 5a (Codex impl r3 P2): which wait held it (e.g. layer:layer_overdue), so a record tells the
            # layer's own stop from a later one
            queued["why"] = getattr(self, "_hold_why", None)
        self._emit(queued)
        asks = True
        if self._link_play() is not None:
            asked = getattr(self.core, "steer_asked", None)
            asks = asked is not None and asked["t"] == self._t(now_ns) and (asked["moves"] or self._pushed != 0.0)
        self.book.queued(Frame(int(seq) & 0xFFFF, None if s is None else s.boot_id, None if s is None else s.arm_gen,
                               now_ns + int(DRIVE_LIFE_S * 1e9), float(speed), float(kappa), tuple(steering),
                               float(lift), bool(movable), kind, queued_ns=int(now_ns), asks_steer=asks))

    def _transmit(self, now_ns: int, *, escalate: bool = True) -> None:
        """Every queued frame through the send boundary (design 2.5 5, 5, 8). The transport calls ``gate(frame, write)``
        for each frame's first byte and again before it continues a frame it started; the write happens inside it.
        A DISARM always passes. Any other frame (ARM, the host's zero, a loop DRIVE, S10's stop) is judged under the
        channels' lock just before its write (Codex 4c impl round 4 P1-3): no emergency event since this tick's batch,
        the arbiter not STOPPED, the tick's time, its own expiry, the measurement, readiness, the lease by its expiry
        rule and the authority it was decided under. Once any of those fails, no other frame of this call moves
        (round 4 P1-1); a failure of the authority or the evidence is ① in this very tick, its DISARM written first
        (the latch drops the queue); a new wait reason, or 30 ms passed, turns a normal moving DRIVE into ③. The
        permit's own transmits (``escalate=False``) never come back to ①."""
        a, permit = self.link.a, self.permit
        refused, alarm, waits = [], [], []
        after: list = []  # refusal bundle 2: warnings judged at the gate, emitted after the transmit, outside the lock
        # a frame judged again next time notes its residual again; a frame part-written keeps the residual noted at
        # its first bytes, so a value back within tolerance at its continuation does not lose it (Codex impl r1 P2-2)
        pf_ = getattr(self.transport, "partial_frame", None)
        keep_ = None if pf_ is None else (self.core.commands.mission_id, int(pf_.seq) & 0xFFFF)
        self._start_figs = {k: v for k, v in self._start_figs.items() if k == keep_}
        authority = (ra.ARMING, ra.READY, ra.DRIVING, ra.STOP_PENDING)
        can_escalate = escalate and not self._in_transmit

        def escalate_now(reason: str) -> None:
            if can_escalate and permit.state in authority:
                rec_ = getattr(self, "_rec", None)
                if rec_ is not None:
                    rec_.branch, rec_.reason = "emergency", f"first_byte:{reason}"
                self._in_transmit = True
                try:
                    self._emergency(now_ns, f"first_byte:{reason}")
                finally:
                    self._in_transmit = False

        stuck = self._cut_stuck_write(now_ns)
        if stuck:
            alarm.append(stuck)
            permit.link_reset(now_ns)
            escalate_now(stuck)  # the DISARM queued (and the queue dropped) before anything else is sent
        motion = motion_allowed(self.transport) and not self.closing  # 6a: after a resync; closing: DISARM only

        def judge(frame) -> tuple:
            """(reason, class) for a non-DISARM frame now; class: alarm | wait | drop. The readiness evidence is read
            first (its ages at ``ns0``); everything timed is then read on the clock after it, and a read that took
            more than EVIDENCE_READ_MAX_S refuses (round 5 P1-3)."""
            self._judged_ns = None
            self._gate_at = (None, None)
            self._gate_figs = None  # refusal bundle 2: the figures of this frame's refusal (not_at_plan_start)
            judge.fin = None  # the final check's inputs, set only once every earlier judgement passed (P4b-2b)
            if self.fatal_source is not None:
                return f"source_fatal:{self.fatal_source}", "alarm"  # 6a-2b (design 10.5): at every send
            if permit.state not in authority:
                return f"permit_{permit.state.lower()}", "drop"  # a latch or a DISARM under way: no motion (P1-1)
            if a.mode == "STOPPED":
                return "stopped", "alarm"
            # every timed judgement at ``ns``, the latest instant the write may happen: the evidence's ages too (a
            # scan judged young at the read's start may be over its limit at the write, round 6 P1-1)
            ns0 = int(self.clock())
            ns = ns0 + int(EVIDENCE_READ_MAX_S * 1e9)
            self._gate_at = (ns0, ns)  # 6a-2b (design 10.7): the gate event's instants
            seq = int(frame.seq) & 0xFFFF
            booked = next((f for f in self.book.frames if f.seq == seq), None)
            # an ARM this tick is too late to ask (over LATE_TICK_S, or its STATE aged past its limit in the tick alone):
            # nothing was sent, so the start is tried again by the next tick, on evidence judged as this one began
            late_arm_ = frame.kind == "ARM" and frame is not getattr(self.transport, "partial_frame", None) and (
                (ns - now_ns) / 1e9 > LATE_TICK_S or not self.host.health(ns).fresh and self.host.health(now_ns).fresh)
            why = self._ready(now_ns if late_arm_ else ns, "drive", observed_ns=ns0)
            imu_trip = None
            if self.imu_watch is not None and not self._bypassed("imu"):
                # the IMU read and judged inside the same budget, at the write's latest instant (design 4)
                self._pull_imu()  # the samples taken so far; their age judged at the write's latest instant
                if self.fatal_source is not None:
                    return f"source_fatal:{self.fatal_source}", "alarm"  # 6a-2b: SourceFatal at the gate's read
                imu_trip = self.imu_watch.judge(ns)
            if imu_trip is not None and not (late_arm_ and self._own_gap(imu_trip, now_ns)):
                why_imu = self._imu_trip_reason(imu_trip, now_ns, "send:")
                if why_imu == "imu_late" and frame.kind == "ARM" and frame is not getattr(self.transport, "partial_frame", None):
                    return "arm_imu_late", "cancel" if self.permit.rearming else "retry"  # nothing sent: asked again
                return why_imu, "alarm"
            if int(self.clock()) > ns:
                if frame.kind == "ARM" and frame is not getattr(self.transport, "partial_frame", None) \
                        and (why is None or why == SLAM_OLD or not ra.latches(why)):
                    return "arm_evidence_slow", "cancel" if self.permit.rearming else "retry"  # nothing sent: asked again
                return "evidence_slow", "alarm"
            if (self.imu_backlog or self.imu_gen_unknown) and self.imu_watch is not None \
                    and not self._bypassed("imu") and self.imu_off is None and why is None:
                # 6a-2b (design 10.8): only after SourceFatal, the watch's trips and every alarm before it -- the read
                # stopped at its cap, so the newest samples were not judged, or the source's generation could not be
                # asked (PR 7 design 5): this frame waits
                why = "wait:imu_backlog" if self.imu_backlog else "wait:imu_generation"
            if booked is not None and booked.kind in ("drive", "hold") and self._own_late(now_ns, ns):
                self._sent_late = True  # a moving one waits below ("tick_late"), the wait's zero goes out
            elif late_arm_:
                pass  # tried again (below)
            elif (ns - now_ns) / 1e9 > LATE_TICK_S:
                return "tick_late", "alarm"  # a late tick is ① whatever else its frame (design 3)
            elif not self.host.health(ns).fresh:
                return "measurement_stale", "alarm"
            if self.real_layer is not None:
                # the layer's watchdog at the write too (Codex 5a impl P1-1): a deadline passed since the decision
                lw = self.real_layer.watchdog(self._t(ns))
                if lw in LAYER_ENDS:
                    return f"send:{lw}", "alarm"
                if lw is not None and why is None:
                    why = f"wait:{lw}"
                elif self.real_layer.installing() and why is None:
                    why = "wait:snapshot_installing"
            if why is not None and why.startswith("wait:"):
                # a wait first seen at the write (the zero hold still goes out): no cusp release is taken on it, the
                # settle counts again from here (Codex follow-up round 4 P2)
                self._cusp_withhold(now_ns)
            if self.real_layer is not None and (not getattr(self.core.options, "obstacle_act", False)
                                                or self.core.obstacle.get("layer") is not self.real_layer):
                return "send:obstacle_layer_off", "alarm"  # design 3 at the write too (Codex 5a impl round 5 P1)
            rearm_ = permit.rearming
            if rearm_ and frame.kind == "ARM" and not self._may_rearm(now_ns):
                return "authorization_revoked", "alarm"
            if self.operating:
                # U3b-1 (plan 2.2, 2.4): the run's deadline and stop at the write itself (a DISARM is never judged
                # here); the start before every ARM sent, its retries included, whatever the start_pose bypass
                if self.run_deadline_ns is not None and ns >= int(self.run_deadline_ns):
                    return "run_deadline", "alarm"
                if self.run_stopping is not None and self.run_stopping():
                    return "run_stopping", "alarm"
                if frame.kind == "ARM" and self._rear_now is None:
                    return "not_at_start", "alarm"
                if frame.kind == "ARM" and rearm_:
                    pass  # under way: where it stands is no start
                elif frame.kind == "ARM" and self._mission_start()[0] in ("A", "stale"):
                    self._note_start(frame, "arm")  # refusal bundle 2 (plan 1.1 #4): A's residual is a warning
                elif frame.kind == "ARM" and self._mission_start_unknown(self._rear_now):
                    return "not_at_start", "alarm"
                elif frame.kind == "ARM":
                    self._note_start(frame, "arm")  # review 18: B / C's residual is a warning
                if frame.kind == "ARM" and self._d5_confirm_required() and self._d5_disturbed():
                    return "operator_start_moved", "alarm"  # U3b-2: at every ARM written, until the first one
            again_ = None  # (REARMING asks again by itself) an ARM's passing failure, told only after every alarm below (row 10)
            r_ = self._start_retry
            if frame.kind == "ARM" and r_ is not None and ns - r_["since_ns"] > START_RETRY_S * 1e9 \
                    and frame is not getattr(self.transport, "partial_frame", None):
                again_ = r_["why"]  # asked in time, its first byte past the limit: the next tick ends the mission
            elif frame.kind == "ARM" and why == SLAM_OLD:
                again_, why = "arm_slam_stale", None
            elif frame.kind == "ARM" and why is not None and not ra.latches(why):
                again_ = f"arm_wait:{why}"  # no new ARM while a wait holds
            elif frame.kind == "ARM" and why is None:
                # lead #623 decision 1 (7c-2b, Codex design check P1): a start needs this round's real processed
                # fresh at the ARM's write itself, whatever is bypassed (slam, f1, operator_start)
                sl_ = self.evidence.slam(ns)
                if sl_.pose_reply_ns is None or ns - sl_.pose_reply_ns > ra.SLAM_MAX_AGE_S * 1e9:
                    again_ = "arm_slam_stale"
            if late_arm_ and again_ is None:
                again_ = "arm_tick_late"
            if why is not None and ra.latches(why):
                return f"send:{why}", "alarm"
            lost_ = self._lease_refusal(booked, ns)
            if lost_ is not None:
                return lost_
            bound = self._binding.get(seq)
            echo_ = getattr(frame, "echo", None)
            arming_ = frame.kind == "ARM" or (frame.kind == "DRIVE" and echo_ is not None and bound is None)
            if arming_:
                bound = self._arm_binding  # 6a: the ARM's own binding, kept through the exchange
            if bound is not None and bound != (None if a.lease is None else a.lease.lease_id, a.control_gen):
                # (a frame from before the operator was lost, still queued: never sent, no end by itself)
                return "authority_changed", "drop" if a.operator_wait is not None else "alarm"
            if again_ is not None:
                return again_, "cancel" if rearm_ else "retry"
            if arming_ and self.delay_bound is not None:
                # 6a (design 2, rounds 12-13, premise review; impl round 1 P2-1): an ARM or zero carries its original
                # echo -- written only within the MCU's echo window from that STATE's acquisition, whether it came
                # back by a late judgement or a 0-byte EAGAIN; a retry without the echo's delay bound is given up
                rx_b = self._sample_delay.get((int(echo_[0]), int(echo_[1]))) if echo_ is not None else None
                retry_ = seq in self._kept
                self._kept.add(seq)
                if rx_b is None or rx_b[1] is None:
                    if retry_:
                        return "arm_echo_unknown", "cancel"
                    rx_b = None
                window_ms = int(self.host.cfg.cap_ms) if frame.kind == "ARM" else min(
                    int(self.host.cfg.zero_valid_ms), int(self.host.cfg.cap_ms))
                if getattr(self.delay_bound, "raw_of", None) is not None:
                    # hostclock v3 (Codex impl round 1 P2): the board counts the window in MCU ms -- the zero's
                    # actual validity (the MONOTONIC zero_valid_ms converted) -- so its end on MONOTONIC is the
                    # lower bound of that MCU length
                    if frame.kind != "ARM":
                        window_ms = min(mcu_span_ms(int(self.host.cfg.zero_valid_ms) * 1_000_000),
                                        int(self.host.cfg.cap_ms))
                    window_ns = mono_floor_ns(window_ms)
                else:
                    window_ns = window_ms * 1_000_000
                if rx_b is not None and ns > int(rx_b[0]) - int(round(rx_b[1] * 1e9)) + window_ns \
                        - int(WRITE_ALLOWANCE_S * 1e9):
                    return "arm_echo_expired", "cancel"
            # every alarm first: an old frame's expiry never hides one (round 7 P2-1)
            expires = getattr(frame, "expires_ns", None)
            if expires is not None and ns >= int(expires):
                if arming_ and frame.kind == "DRIVE":
                    return "zero_expired", "cancel"  # 6a impl round 2 P2-3: the arming zero ran out at the gate
                return "expired", "drop"  # an old frame left in the queue: dropped, no alarm by itself
            continuing_ = frame is getattr(self.transport, "partial_frame", None)
            if arming_ and frame.kind == "DRIVE" and continuing_ and expires is not None \
                    and int(expires) - int(self.host.cfg.zero_valid_ms) * 1_000_000 < int(now_ns):
                return "zero_carried", "drop"  # 6a impl round 1 P1-1: a half arming zero is not finished next tick
            if booked is not None and booked.kind == "drive" and self._stop_decided and continuing_:
                # 5d (7.1 6), 6a premise review P1-1: this tick stops -- no older normal DRIVE (a lift- or steering-only
                # one too) is finished first
                return "stop_decided", "wait"
            if booked is not None and booked.kind in HOLDING_KINDS:
                # 6a (design 2, rounds 11-14 and premise review): a position-holding frame goes out only in the tick
                # that made it, its sample still within the age bound at the write
                if why not in (None, SNAPSHOT_WAIT) or (ns - now_ns) / 1e9 > SLOW_TICK_S:
                    self._snapshot_wait = None  # ``_roll_on``: another cause came up since the hold was made
                if int(booked.queued_ns) != int(now_ns):
                    return "hold_carried", "drop"
                acq = self._hold_acq.get(seq)
                if acq is None or ns - int(acq) > int((self._hold_age_s() if booked.kind == "hold" else HOLD_SAMPLE_MAX_AGE_S) * 1e9):
                    return "hold_sample_old", "drop"
            if (booked is not None and booked.kind == "drive" and float(booked.speed_mps) != 0.0
                    and self.core.mission_kind == "B" and self.frozen is not None and self.frozen.kind == "B"):
                why_b = self._b_sweep_refusal(booked)  # 10b-2: first piece and continuations alike
                if why_b is not None:
                    return self._b_over_speed(booked, why_b)
            if (booked is not None and booked.kind == "drive" and float(booked.speed_mps) != 0.0
                    and self.core.mission_kind == "C" and self.core.ms.phase == "insert"
                    and self.frozen is not None and self.frozen.kind == "C" and self._record_refusal() is None):
                got_c = self._c_insert_write_refusal(booked)  # 10b-3b-2 items 2, 3 and 8: first piece and every one
                if got_c is not None:
                    return got_c
            if (booked is not None and booked.kind == "drive" and float(booked.speed_mps) != 0.0
                    and self._moved_for != self.core.commands.mission_id):
                # 5c-2 (6, 6): at the first byte and a continuation alike. Refusal bundle 2 (plan 1.1 #5, 1.2): A's
                # residual from the tape is a warning, the drift since the adopted plan's start is refused
                if self._mission_start()[0] in ("A", "stale"):
                    self._note_start(frame, "first_drive")
                    got_ps = self._plan_start_refusal()
                    if got_ps is not None:
                        return got_ps
                    if not continuing_ and self._view_unsent():
                        # plan 4 (Codex impl r2 P2-2): the adopted path goes on the channel before the first moving
                        # DRIVE's first byte -- a status that failed to go out holds it (publish order only: the
                        # console's arrival is not waited for)
                        return "case_a_view_unsent", "wait"
                elif self._mission_start_unknown(self._rear_now):
                    return "not_at_start", "alarm"
                else:
                    self._note_start(frame, "first_drive")  # review 18: B / C's residual is a warning
            if self.operating and booked is not None and (
                    booked.kind in HOLDING_KINDS or (booked.kind == "drive" and float(booked.speed_mps) == 0.0)):
                # Codex U3b-1 round 1 P2-1: a zero or a hold going out (its continuation included) ends the insert's
                # motion now -- a moving frame judged after it in the same transmit is a resume; if no byte of it goes
                # out (a 0-byte EAGAIN), the transmit's end puts the motion back (round 2 P2-2)
                self._insert_moving = False
                self._zero_judged = True
            if (self.operating and booked is not None and booked.kind == "drive" and float(booked.speed_mps) != 0.0
                    and self.core.ms.phase == "insert" and not self._insert_moving
                    and rca.remaining_s(self.run_deadline_ns, ns) < self.insert_time_min_s):
                # U3b-1 (plan 2.2): a resume inside the insert -- the first moving frame after a zero one, judged until
                # one is written whole (a zero DRIVE between does not end the wait) -- needs the margin left
                return "run_time_short:resume", "wait"
            if (booked is not None and booked.kind == "drive" and float(booked.speed_mps) != 0.0
                    and self.core.ms.phase == "insert" and not self._insert_moving):
                why_l = self._raised_insert_lift_refusal()  # 17-a (Codex plan r2 P1-4): the height before it moves
                if why_l is not None:
                    return why_l, "wait"
            if booked is not None and booked.kind == "drive":
                # a normal DRIVE (moving or a small lift step alike, round 6 P1-3): a wait reason that came up since the
                # decision, or 30 ms spent (round 4 P1-4)
                late_ = (ns - now_ns) / 1e9 > SLOW_TICK_S
                self._snapshot_only = self._snapshot_only and not late_  # told or not behind the snapshot's wait
                if why is not None:
                    return why, "wait"
                if late_:
                    return "tick_late" if self._sent_late else "tick_slow", "wait"
            # 5d (7.1 6), 6a (design 2, rounds 9-16): the write bound read last, on every frame but DISARM -- the
            # instant the evidence was judged at (ns) for every frame, and the decision's own evidence instant
            # (decision + W) for every DRIVE, each held A ahead (the read-to-write latency); a continuation refused here
            # is link_stuck by the gate's rule. The value compared is the one passed to the write (judged_ns).
            limit = ns - int(WRITE_ALLOWANCE_S * 1e9)
            decided = None
            if booked is not None:
                decided = int(booked.queued_ns)
            elif frame.kind == "DRIVE" and expires is not None:
                decided = int(expires) - int(self.host.cfg.zero_valid_ms) * 1_000_000  # the host's zero (its queueing)
            if decided is not None:
                late_hold = booked is not None and booked.kind == "hold" and self._may_stand(ra.READY, ra.DRIVING)
                limit = min(limit, decided + int(((LATE_HOLD_S if late_hold else WRITE_MARGIN_S) - WRITE_ALLOWANCE_S) * 1e9))
            judge.fin = (frame, limit, decided, expires, arming_, booked, seq, ns)
            return final_check(judge.fin)

        def final_check(fin, again: bool = False) -> tuple:
            """The gate's last read before the write (``judge()``'s end, split off for P4b-2b: design 22nd edition §2
            ``_final_check``): the clock read now, the run's stop and deadline, then the write bound. ``again`` (after
            a verify hook passed the piece): the lease and the frame's own expiry are judged on this fresh instant
            too, since the hook's time may have passed either -- the first call keeps the judgement it always had."""
            frame, limit, decided, expires, arming_, booked, seq, ns = fin
            judged = int(self.clock())
            self._judged_ns = judged
            if self.operating and ((self.run_stopping is not None and self.run_stopping())
                                   or (self.run_deadline_ns is not None and judged >= int(self.run_deadline_ns))):
                # Codex U3b-1 round 1 P2-2: the stop and the deadline again at the last read before the write
                return ("run_stopping" if self.run_stopping is not None and self.run_stopping() else "run_deadline"), \
                    "alarm"
            if again:
                lost_ = self._lease_refusal(booked, max(judged, ns))
                if lost_ is not None:
                    return lost_
                if expires is not None and judged >= int(expires):
                    return ("zero_expired", "cancel") if arming_ and frame.kind == "DRIVE" else ("expired", "drop")
            if judged > limit:
                if frame.kind == "DRIVE" and booked is None and decided is not None \
                        and judged > decided + int((WRITE_MARGIN_S - WRITE_ALLOWANCE_S) * 1e9):
                    return "zero_late", "cancel"  # 6a impl round 1 P2-2: past its own bound, the exchange is given up
                if frame.kind == "ARM" or (frame.kind == "DRIVE" and booked is None):
                    self._kept.add(seq)
                    return "write_late", "keep"  # 0 bytes out: back to the queue head, judged again (6a design 2)
                if booked is not None and booked.kind in HOLDING_KINDS:
                    return "write_late", "drop"  # no new wait frame for it this tick; S10's stop -> its DISARM
                return "write_late", "wait"
            return None, None

        def gate(frame, write) -> bool:
            gate.keep = False
            if frame.kind == "DISARM":
                hg = self.handover
                if hg is not None and not hg.opened and not getattr(self.permit, "explicit_disarm", False):
                    # hub-started, never armed: a DISARM queued before the board's STOPPING arrived waits at the queue
                    # head while the board brakes (Codex PR-1a r2 P1-2) -- judged at the write, not at the queueing; a
                    # half-written one is abandoned (the transport's poison), its episode's retry asks again (r3 P1)
                    if hg.disarm_hold(int(self.clock())) is not None:
                        gate.keep = True
                        return False
                write()
                return True
            if frame.kind == "CLEAR_FAULTS":
                write()  # it moves nothing, and a board that holds no fault takes none
                return True
            continuing = frame is getattr(self.transport, "partial_frame", None)
            self._gate_at, self._judged_ns = (None, None), None
            verify, hooked = None, False  # P4b-2b: set on every path (Codex P4b-2b-1 round 1 P1)
            if not motion or alarm:
                verdict = ("device_block" if not motion else "after_alarm", "drop")
                ok = False
            else:
                verdict = None
                own = getattr(self.transport, "ownership", None)
                guard_of = getattr(self.transport, "_guard_args", None)
                chooser_error = None
                try:
                    gargs = None if guard_of is None else guard_of(frame)
                except Exception as exc:  # the executor's hook chooser failed: refused (Codex round 1 P2)
                    gargs, chooser_error = None, f"verify_error:{type(exc).__name__}"
                if gargs is not None and own is not None:
                    extra_ = self._record_kwargs(frame)
                    if extra_:
                        gargs = (gargs[0], {**gargs[1], **extra_}, *gargs[2:])  # P4b-2 §2 item 9
                verify = gargs[2] if gargs is not None and len(gargs) > 2 else None
                hooked = verify is not None or chooser_error is not None
                if own is None:
                    gargs = None  # no claim: outside the guard as before (a verify hook then refuses, below)
                guard = None

                def check() -> bool:
                    nonlocal verdict
                    verdict = judge(frame)
                    if guard is not None:
                        # P4b §1-3: read under the record's lock (taken first), judged after the gate's own checks
                        booked_ = next((b for b in self.book.frames if b.seq == (int(frame.seq) & 0xFFFF)), None)
                        reason_ = guard.reason
                        if reason_ not in ("ok", "busy", "not_owner") and self._record_landing(guard.record):
                            reason_ = "busy"  # our own write landed after the poll (round 1 P2-1)
                        verdict = _ranked(verdict, reason_, kind=frame.kind,
                                          booked_kind=None if booked_ is None else booked_.kind,
                                          booked_speed=None if booked_ is None else booked_.speed_mps,
                                          continuing=continuing)
                    if verdict[0] is None and verify is not None:
                        # P4b-2b (design 22nd edition §2): asked only once the gate and the guard passed this piece,
                        # inside the same record lock; a refusal is an alarm, a pass is judged again on a fresh clock
                        if guard is None:
                            verdict = ("send:verify_without_claim", "alarm")  # never written unchecked
                        else:
                            try:
                                why_ = verify(guard)
                            except Exception as exc:  # a broken hook refuses (fail closed)
                                why_ = f"verify_error:{type(exc).__name__}"
                            verdict = (str(why_), "alarm") if why_ is not None else final_check(judge.fin, True)
                    if verdict[0] is None:
                        # 10b-2 (plan decision 2): a B/C mission's ARM and first moving DRIVE (every piece), after
                        # the gate's own verdict passed; with or without a claim
                        # the latest permitted byte time: the verdict's cutoff plus the write allowance (round 3)
                        got_ = self._recognition_write_check(frame, judge.fin[1] + int(WRITE_ALLOWANCE_S * 1e9))
                        if got_ is not None:
                            verdict = got_
                        elif self._rec_checked:
                            # round 1 P1-3: the hook took time -- the stop, deadline, lease and expiry on a fresh
                            # clock, as after the P4 verify
                            verdict = final_check(judge.fin, True)
                    return verdict[0] is None

                # 6a (design 6 ②): the write carries the clock value the judgement compared (keyword only)
                if chooser_error is not None:
                    ok, verdict = False, (chooser_error, "alarm")  # nothing judged or written
                elif gargs is None:
                    ok = send_boundary(self.channels, self.serial, lambda: write(judged_ns=self._judged_ns),
                                       check=check)
                else:
                    # the record's lock, then the channels' lock (send_boundary): never the other way round
                    with contextlib.ExitStack() as stack:
                        try:
                            guard = stack.enter_context(own.send_guard(gargs[0], **gargs[1]))
                        except Exception as exc:  # the guard refused its own entry (a beside name, its lock's open)
                            hooked, guard = True, None  # refused before a byte, ahead of link_stuck (round 2 P2)
                            ok, verdict = False, (f"guard_error:{type(exc).__name__}", "alarm")
                        else:
                            ok = send_boundary(self.channels, self.serial, lambda: write(judged_ns=self._judged_ns),
                                               check=check)
                if not ok and (verdict is None or verdict[0] is None or self.channels.moved_since(self.serial)):
                    # a STOP, DISARM or (re)connect since the batch (round 4 P2-3), also one taken during the check --
                    # whatever else the check found (round 7 P2-1)
                    found = verdict
                    verdict = ("emergency_event", "alarm")
                    if (self.channels.moved_since(self.serial) and not self.channels.ended_since(self.serial)
                            and self._booked_kind(frame) != "stop" and self._operator_waits()):
                        # only a connection changed: nothing goes out, the next tick's head opens the wait (or goes
                        # on) -- an alarm the check found by itself stays that alarm, under its own name
                        alarmed_ = found is not None and found[0] is not None and found[1] == "alarm"
                        verdict = found if alarmed_ else (OPERATOR_LOST, "drop")
                    if verdict[1] == "drop":
                        self._mark_stop()
                        self._withdraw_stall_this_tick()
                        self._raise_reset = True
                        if self._lift_before is not None:
                            self.core.ms.lift_command = self._lift_before
            ns0_, ns_ = getattr(self, "_gate_at", (None, None))
            if not ok and verdict is not None and verdict[1] == "alarm":
                self._cause = (int(ns_ if ns_ is not None else self.clock()), str(verdict[0]))  # round 5
            row_g = {"t": "gate", "seq": int(frame.seq) & 0xFFFF, "kind": frame.kind, "continuing": continuing,
                     "ns0": ns0_, "ns": ns_, "judged_ns": self._judged_ns,
                     "verdict": "pass" if ok else f"{verdict[0]}:{verdict[1]}"}  # 6a-2b (design 10.7)
            if not ok and verdict is not None and verdict[0] == "not_at_plan_start" and self._gate_figs:
                row_g["figures"] = dict(self._gate_figs)  # refusal bundle 2 (plan 1.2): on the refusing frame's row
                after.append(("not_at_plan_start", dict(self._gate_figs)))
            self._emit(row_g)
            if not ok:
                refused.append((frame.kind, frame.seq))
                why, cls = verdict
                if continuing:
                    if why == OWNER_LOST or (hooked and cls == "alarm") or why == "b_sweep_bound" \
                            or str(why).startswith("rec_write:") or str(why).endswith("slam:hold_too_long"):
                        # P4b §1-3 ⓑ first: the run's reason (Codex P4b-1 round 1 P2-3); a verify refusal likewise
                        # (P4b-2b, design §2), ahead of link_stuck
                        alarm.append(why)
                    alarm.append("link_stuck")  # a half frame not finished: the transport abandons it (link reset)
                    rec_c = getattr(self, "_rec", None)
                    if rec_c is not None:
                        rec_c.notes.append(f"continuation_refused:{why}")  # 6a-2b (design 10.3)
                elif cls == "keep":
                    refused.pop()  # 6a: an ARM or the host's zero stays queued (0 bytes out), judged again
                    gate.keep = True  # the transport leaves the queue as it is (no drop of the zero)
                elif cls == "cancel":
                    refused.pop()
                    self._cancel_arm = why  # given up after the transport sent it back (6a design 2)
                elif cls == "retry":
                    refused.pop()
                    self._cancel_arm = self._withdraw_arm = why  # the same, and the start tried again (row 10)
                elif cls == "alarm":
                    alarm.append(why)
                elif cls == "wait":
                    waits.append(why)
                before_ = self._until_before
                if not continuing and cls in ("alarm", "wait") and before_ is not None \
                        and before_[0] == int(frame.seq) & 0xFFFF:
                    # no byte of it went out: the MCU never acts on it, and the stand it was asked from is not over
                    # (UBAI 2026-12-23: one late first DRIVE ended B, ``rec_write:stop_changed``; 2026-12-30: one let go
                    # of as an alarm, the start over half a second later)
                    self._motion_mcu_until, self._wheel_mcu_until = before_[1:]
            return ok

        clearing = self._clear_sent is not None and self._clear_sent[0] == int(now_ns)  # it would drop the clear just queued
        if self.real_layer is not None and not self.closing and not clearing and permit.anchor_disarm(now_ns):
            pass  # an anchor DISARM queued (design 1.1): written with this send
        self._cancel_arm = self._withdraw_arm = None
        moving_before, self._zero_judged, zero_out = self._insert_moving, False, False
        for kind, seq, written_ns in self.transport.transmit(self.host, now_ns, gate):
            self._written_all.append((str(kind), int(seq) & 0xFFFF))  # every frame written whole (C2a / C2b)
            sf_ = self._start_figs.pop((self.core.commands.mission_id, int(seq) & 0xFFFF), None)
            if sf_ is not None:
                after.append(sf_)  # refusal bundle 2 (plan 1.1), review 18: the frame went out whole
            if kind == "DRIVE":
                self._written_now.append(int(seq) & 0xFFFF)  # the record's DRIVEs (a DISARM is not one)
                cw_ = self._cusp_wait
                if cw_ is not None and cw_["sent_ns"] is None and (int(seq) & 0xFFFF) in cw_["seqs"]:
                    cw_["sent_ns"] = int(written_ns)  # PR-a 3: the stand counts from the first zero frame written
                m_ = self._frame_motion.get(int(seq) & 0xFFFF)
                if (self.core.withdraw_guard is not None and m_ is not None and m_[0] == "drive"
                        and self.core.withdraw_guard_moves(m_[1], m_[2], self._measured_lift())):
                    # PR-b 1 (Codex PR-b round 7 P1): the first DRIVE that moves the checked stage went out
                    self.core.withdraw_guard_written(int(written_ns), int(seq) & 0xFFFF)
            permit.written(kind, seq, written_ns)
            if kind == "ARM":
                self._d5_armed_for = self.core.commands.mission_id  # U3b-2: the eyes' span ends at the ARM written
                self._d5_used_span = None  # its notes end there too (Codex U3c round 6 P3)
            if self.closing and kind == "DISARM" and self.host.state is not None:
                self.closing_disarms.append((self.host.state.boot_id, int(seq) & 0xFFFF, int(written_ns)))
            self._emit({"t": "frame_written", "kind": kind, "seq": int(seq) & 0xFFFF, "written_ns": int(written_ns),
                        # a DISARM: the permit's ask it answers (round 6 P2-2)
                        "asked_ns": getattr(permit, "_disarm_asked_ns", None) if kind == "DISARM" else None,
                        "judged_ns": getattr(self.transport, "judged", {}).get(int(seq) & 0xFFFF),
                        "first_byte_ns": getattr(self.transport, "first_byte_ns", {}).get(int(seq) & 0xFFFF),
                        "last_write_ns": getattr(self.transport, "last_write_ns", {}).get(int(seq) & 0xFFFF),
                        "data": (getattr(self.transport, "written_data", {}).get(int(seq) & 0xFFFF) or b"").hex()})
            if self.delay_bound is not None:
                # the round trip's write is the first byte's (6a-2a impl round 1 P1-3): a write that returned late does
                # not shrink the bound of a STATE measured after the bytes went out
                first_ = getattr(self.transport, "first_byte_ns", {}).get(int(seq) & 0xFFFF)
                if first_ is None and getattr(self.delay_bound, "raw_of", None) is None:
                    first_ = written_ns  # a transport without first-byte stamps (tests' fakes), as before
                if first_ is not None:
                    # on the RAW clock (v3, Codex host-clock v2 P2) the write completion is no round-trip start: it
                    # comes after the first byte and would shorten the bound
                    self.delay_bound.written(seq, first_)
                pair = permit.session_pair()  # after the permit took the write: the second DISARM's seq is known
                if pair is not None:
                    self.delay_bound.expect_step(*pair)
            if kind == "DRIVE":
                self.book.written(seq, written_ns)
                fb_ = next((f for f in self.book.frames if f.seq == (int(seq) & 0xFFFF)), None)
                if fb_ is not None and fb_.kind == "drive" and float(fb_.speed_mps) != 0.0:
                    self._moved_for = self.core.commands.mission_id  # 5c-2 (6, 6): the start check ends
                    if getattr(self, "_presteer_after", None) is not None:
                        self._presteer_after["moved"] = True  # cusp presteer: the steered leg's first move went out
                if fb_ is not None and fb_.kind == "drive":
                    # U3b-1: the insert moves from its first moving frame written whole until a zero one is
                    self._insert_moving = self.core.ms.phase == "insert" and float(fb_.speed_mps) != 0.0
                elif fb_ is not None and fb_.kind in HOLDING_KINDS:
                    self._insert_moving = False  # a position hold written: the next moving frame is a resume
                if fb_ is not None and (fb_.kind in HOLDING_KINDS
                                        or (fb_.kind == "drive" and float(fb_.speed_mps) == 0.0)):
                    zero_out = True
                    fd_ = self._first_drive
                    if fd_ is not None and not fd_["proven"] and fd_["mission_id"] == self.core.commands.mission_id:
                        if not fd_["superseded"]:
                            fd_["superseded_ns"] = int(written_ns)
                        fd_["superseded"] = True  # 10b-2: a stop went out before the STATE proof
                booked = next((f for f in self.book.frames if f.seq == (int(seq) & 0xFFFF)), None)
                if booked is not None and self.timed_lift is not None:
                    self.timed_lift.wrote(booked.seq in self._press_seqs)
                if booked is not None and booked.kind == "drive":
                    self.waiting = None  # a normal DRIVE out: the wait is over
                    self._axis_drive(booked, self.steering_command)
                    self._table_stand_written(booked.seq)
                elif booked is not None and booked.kind in HOLDING_KINDS:
                    self._axis_start(booked)  # 6a: the axis watch over the holding span (design 2)
                steer = self._steer_of.get(int(seq) & 0xFFFF)
                if steer is not None:
                    self.steering_command = steer.copy()  # the next slew starts from what was written (P2-5)
        self._first_drive_started()  # 10b-2: the first moving frame's first byte out starts its watch
        t_w = self._t(now_ns)
        for kind_w, val_w in after:
            if kind_w == "start_off_tape":
                self._warn_start(t_w, val_w[0], val_w[1], gap=val_w[2])
            else:
                self.warn(t_w, kind_w, val_w)
        if self._zero_judged and not zero_out and not self._partial_is_zero():
            self._insert_moving = moving_before  # no byte of the judged zero went out: the motion never stopped
        if self._cancel_arm is not None:
            self.host.cancel_arm(now_ns, self._cancel_arm)  # the permit latches arm_failed / revoked on its tick
            if self._withdraw_arm is not None and permit.withdraw_arm(now_ns, self._withdraw_arm):
                self.adopted_for = None  # asked again by the same path, every start check with it
                if self.imu_watch is not None:
                    self.imu_watch.disarm()
                self._start_failed(now_ns, self._t(now_ns), self._withdraw_arm)
            self._cancel_arm = self._withdraw_arm = None
        lost_ = getattr(self.transport, "lost", None)
        if lost_ is not None and not self._lost_seen:
            # 6a-2a impl round 2 P2-1: the frames finished before the loss are booked above; the loss itself is ①
            # in this tick (the runner ends the run on it)
            self._lost_seen = True
            rec_ = getattr(self, "_rec", None)
            if rec_ is not None:
                rec_.branch, rec_.reason = "emergency", str(lost_.get("reason", "device_lost"))
            self._in_transmit = True
            try:
                self._emergency(now_ns, str(lost_.get("reason", "device_lost")))
            finally:
                self._in_transmit = False
        rec_ = getattr(self, "_rec", None)
        if rec_ is not None and refused:
            gone_ = {int(q) & 0xFFFF for _, q in refused}
            rec_.seqs = [q for q in rec_.seqs if (int(q) & 0xFFFF) not in gone_]  # the record keeps written seqs only
        owner_lost = OWNER_LOST in alarm  # P4b §1-3 ⓑ: S10's own discard never hides it (round 1 P2-3)
        for kind, seq in refused:
            if kind == "DRIVE":
                self.book.discarded(seq)
                if not owner_lost:
                    permit.stop_discarded(now_ns, seq)
                self.steering_command = None  # an unwritten candidate is never the next slew's start
        if "link_stuck" in alarm and not stuck:
            permit.link_reset(now_ns)
        if alarm and not stuck:
            escalate_now(OWNER_LOST if owner_lost else alarm[0])
        elif waits and can_escalate and permit.state in (ra.READY, ra.DRIVING):
            # ③ in place of the normal candidate: the wait frame (a new generation drops the old queue), once
            self._withdraw_stall_this_tick()  # PR-b 4+0 (Codex PR-b round 21 P2): this tick's output became the wait
            rec = getattr(self, "_rec", None)
            if rec is not None:
                rec.branch, rec.reason = "wait", waits[0]
                self._snapshot_only = self._snapshot_only and set(waits) == {SNAPSHOT_WAIT}
                gone = {int(q) & 0xFFFF for k_, q in refused}
                rec.seqs = [q for q in rec.seqs if (int(q) & 0xFFFF) not in gone]
            self._in_transmit = True
            try:
                self._wait_frame(now_ns, rec)
            finally:
                self._in_transmit = False
            self._transmit(now_ns)  # a hold frame never turns into a wait again; its own failure is still ①


__all__ = ["RealLoop", "RealSession", "TickRecord", "motion_allowed", "real_host"]
