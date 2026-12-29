"""The arbiter (M-b, plan docs/plans/2026-10-16-m-b-arbiter.md; design docs/design/2026-10-13-operator-console.md
sections 4-5; contract docs/interfaces/2026-10-13-operator-console-contract-draft.md sections 1-6).

Pure: every entry point takes the vehicle's monotonic time ``now_mono`` and the tokens and lease ids come from an
injected ``token_source`` -- the module never reads a clock or a random source itself (contract section 9, 1).

What it owns: the control lease, the four generations, the order a reliable request is handled in, the mode and
the stop kind, arming and the dead-man switch, which source drives (mission or operator) and the source-independent
movement ban. What it does not: the mission's progress (``forklift_core.mission``) and the actuator's own expiry.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field, replace
from typing import Callable

from forklift_core.localization.slam_pose import StopDetector
from forklift_core.mission.commands import ACTIVE, FINAL, Cancel, HoldOff, HoldOn, Resume, Submit

from .generations import PENDING, RequestBook, RequestLedger

# P4b-2b-3 (docs/design/2026-12-04-p4b-executor-wiring.md §2 item 10): a real request answered later -- the loop
# returns (DEFERRED, {"defer_key": key}) and calls settle_deferred(key, reason) when its work finished
DEFERRED = "__deferred__"
from .ledger import FrameLedger, TickLedger
from .teleop_drive import TeleopDrive, TeleopLift, TeleopLimits
from .teleop_policy import Policy, teleop_policy
from .validate import problem

MODES = ("PAUSED", "AUTO", "TELEOP", "STOPPED")
LEASED = ("rearm", "mode_request", "arm", "disarm", "mission_submit", "mission_pause", "mission_resume",
          "mission_cancel", "recovery", "session_end", "sim_reset", "relocalize_pick", "relocalize_retry",
          "relocalize_place", "relocalize_place_confirm",  # F1: the operator's placed pose and its confirmation
          "escape_approve")  # the S6 bridge's wall escape (docs/design/2026-11-12-standing-direction-rule.md 4.2)
RELIABLE = LEASED + ("stop", "lease_request", "lease_release", "targets_request", "pick_request")
# docs/design/2026-11-19-real-safety-wiring.md 5 (5c-1): the real truck's console requests, leased and reliable only
# with ArbiterConfig.real_requests (off: not reliable -- no answer, as before), answered by ``real_request``
REAL_LEASED = ("pallet_register", "operator_start", "operator_answer", "check_bypass",
               "relocalize_confirm", "relocalize_declare",  # the last two: 5c-2 (real safety wiring design 6)
               "recognize",  # 10b plan 3.1: a still observation; it moves nothing, so no drive-refusal set holds it
               "place",  # docs/plans/2026-12-17-map-placement.md 4: the pallet or its drop put on the survey map
               "start_place")  # docs/plans/2026-12-25-operating-start-place.md: where on the map the truck stands
# docs/plans/2026-11-27-bench-console.md 3.1 (B1): the bench session's requests, leased and reliable only with
# ArbiterConfig.bench_requests (off: not reliable -- no answer, nothing sent), answered by ``bench_request``
BENCH_LEASED = ("bench_run", "bench_stop", "bench_disarm", "clear_faults")
# docs/plans/2026-12-03-real-survey-map.md 2.1: the teleop bridge's survey requests, leased and reliable only with
# ArbiterConfig.survey_requests (off: not reliable -- no answer, nothing recorded), answered by ``survey_request``
SURVEY_LEASED = ("survey_start", "survey_mark", "survey_end")
# ArbiterConfig.parts_requests (teleop degraded parts plan 2.4, 2.7; off: not reliable), answered by ``parts_request``:
# an operator's off per part (steering, lift, the two MTs) and the open-loop duty cap -- no confirmation step
PARTS_LEASED = ("parts_set", "duty_cap_set")
# ArbiterConfig.fault_clear_requests (the teleop bridge, lead 2026-12-08; off: not reliable), answered by
# ``fault_clear_request``: the board's CLEAR_FAULTS from the teleop screen, without taking the bridge down
FAULT_CLEAR_LEASED = ("fault_clear",)
# ArbiterConfig.goto_requests (drive-to-spot plan D5; off: not reliable -- no answer): the page's goto_set is leased;
# the goto client's localize and status reports are not (it reports before it holds the lease) -- ``goto_request``
# judges who sent them. ``goto_watch`` (the pressing page's keep-alive) is a latest-value message.
GOTO_LEASED = ("goto_set", "goto_place")  # goto_place: the operator shows where the truck stands on the map (D8)
GOTO_UNLEASED = ("goto_localize", "goto_status")
GOTO_COMMAND_MAX_AGE_S = 0.30  # plan D5: a goto lease's commands live this long (the operator's own stay as set)
PARTS = ("steering", "lift", "mt_left", "mt_right", "lidar")  # lidar: hardware-day review item 20, host side at once
# B-P2c (start relocalization plan 1.2 step 4): while the start is unknown nothing may move the truck or replace the
# session's scene; mode_request is refused for AUTO and TELEOP (its other targets do not move the truck)
RELOC_REFUSED = ("arm", "mission_submit", "mission_resume", "recovery", "sim_reset")
# docs/plans/2026-11-02-unconfirmed-runner.md 2.3: while the position is not confirmed nothing that moves the truck by
# the map opens (and no AUTO); once ended the controls stay locked too -- STOP and the session end stay open
POSE_REFUSED = ("mission_submit", "mission_resume", "pick_request", "recovery", "sim_reset")
POSE_ENDED_REFUSED = POSE_REFUSED + ("rearm", "arm", "mode_request")
# docs/plans/2026-11-08-f1-vehicle-block.md 2.1: an operator-placed start (start_reloc.autonomy_block) latches a refusal
# of what drives the truck by the map, and AUTO; teleop, arming, STOP, the session's end and a scene reset stay open
START_REFUSED = ("mission_submit", "mission_resume", "pick_request", "recovery")
START_BLOCK_REASON = "operator_placed_start"
# PR 7 design 6.1, 2 / 7: the real path's start gate (the manual-only latch, read each judgement) refuses these -- the
# field recovery report is left open so a locked session can still report a manual recovery
START_GATE_REFUSED = tuple(k for k in START_REFUSED if k != "recovery")
# the mission states AUTO stays in (B5); recovering: the truck backs out of a pocket on its own (persistent console D4)
AUTO_STATUSES = ("accepted", "preparing", "running", "resuming", "cancelling", "recovering")


@dataclass(frozen=True)
class ArbiterConfig:
    """Every number is provisional until the H3 bench measurements (design 5.4); none is a constant here."""

    command_max_age_s: float = 0.30
    lease_timeout_s: float = 1.0
    grace_s: float = 10.0
    video_max_age_s: float = 0.5
    camera_latency_bound_s: float = 0.15
    request_capacity: int = 4096
    # Persistent console plan D7 (stage 4c): reliable requests carry the connection's token and a seq, judged by the
    # request ledger (a live runtime); without it the request-id store of M-b (the unit tests, the fake vehicle).
    request_tokens: bool = False
    frame_window_s: float = 5.0
    feedback_max_age_s: float = 0.1
    not_stopped_s: float = 10.0  # the mission's E3 limit: not standing by then is a fault (B5)
    tick_s: float = 1 / 120  # the control cycle the stop detector counts in
    teleop_limits: TeleopLimits = field(default_factory=TeleopLimits)
    # Persistent console plan D14 (main condition 2): the lift's travel the manual target is clipped to -- the
    # runner reads the model's (dls08_measured fork_lift: 0.28 m); without one, the autonomous lift target 0.20 m.
    lift_limit_m: float = 0.20
    decel_mps2: float = 1.5  # the stopping model's (config/obstacle_layer.yaml), the slew's braking
    # Design 2026-11-19-real-assembly 7: what AUTO does when the lease is lost -- "continue" (the simulation's user
    # decision, design 2), "stop" (lead decision 2026-11-19: STOPPED, a rearm needed) or "wait" (the real truck, lead
    # decision 2026-12-17: armed and standing for at most ``operator_wait_s``, where ``operator_may_wait`` allows; else
    # "stop"). The first ``grace_s`` of it nobody else takes the lease; one who does later ends the wait
    auto_lease_loss: str = "continue"
    operator_wait_s: float = 300.0  # the lead, 2026-12-28 (10 s before): the truck's Wi-Fi was gone for 10 s and the mission with it
    # docs/design/2026-11-19-real-loop.md 2.1 (the real truck; off: as before): the stand judged from the loop's own
    # evidence (``Arbiter.stop_evidence``) inside the one observe(); a DISARM taken whatever its control generation
    external_stop: bool = False
    disarm_ignores_control_gen: bool = False
    # 5c-1 (real safety wiring design 5): the real console requests and recovery go to ``real_request``; off: as before
    real_requests: bool = False
    # the bench console (plan 2026-11-27 3.1): the bench requests go to ``bench_request``; off: as before
    bench_requests: bool = False
    # the teleop bridge's survey (real survey plan 2.1): the survey requests go to ``survey_request``; off: as before
    survey_requests: bool = False
    # the teleop bridge's DEGRADE session (teleop degraded parts plan 2.7): parts_set / duty_cap_set go to
    # ``parts_request``; off: as before
    parts_requests: bool = False
    # the teleop bridge (lead 2026-12-08): fault_clear goes to ``fault_clear_request``; off: as before
    fault_clear_requests: bool = False
    # drive to a spot (docs/plans/2026-12-22-drive-to-spot.md D5): the goto requests and handover; off: as before
    goto_requests: bool = False
    # Teleop degraded parts (docs/plans/2026-12-04-teleop-degraded-parts.md 2.3; the bridge's DEGRADE only): a fresh
    # feedback whose speed is not measured is feedback -- never a confirmed stand, no no_feedback preempt, no
    # not_stopped fault -- and the entry and the rearm take the ``speed_unmeasured`` waiver. Off: as before.
    speed_unmeasured_ok: bool = False
    # Teleop console (e) design 2 (docs/plans/2026-12-07-teleop-video-mode.md): the vehicle's half of the one video
    # switch -- off: every video command is refused ``video_off`` (no preempt: nothing drove on video). The real
    # bridge sets it from its camera's delay bound; the default keeps the Isaac consoles as before.
    video_enabled: bool = True

    def __post_init__(self):
        if not isinstance(self.video_enabled, bool):
            raise ValueError("video_enabled must be a bool")
        if self.auto_lease_loss not in ("continue", "stop", "wait"):
            raise ValueError("auto_lease_loss must be 'continue', 'stop' or 'wait'")
        for name in ("command_max_age_s", "lease_timeout_s", "grace_s", "video_max_age_s", "camera_latency_bound_s",
                     "operator_wait_s", "feedback_max_age_s", "not_stopped_s", "tick_s", "decel_mps2", "frame_window_s", "lift_limit_m"):
            value = getattr(self, name)
            if not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
                raise ValueError(f"{name} must be a positive finite number (a NaN or inf would disable its expiry)")
        if self.lease_timeout_s < self.command_max_age_s:
            raise ValueError("lease_timeout_s must be at least command_max_age_s (design 5.4)")


@dataclass(frozen=True)
class Feedback:
    """What the vehicle measured this cycle, with when (vehicle monotonic time). None where it cannot measure."""

    stamp_mono: float
    rear_axle_speed_mps: float | None
    yaw_rate_radps: float = 0.0
    lift_m: float | None = None  # plan D14: the measured lift
    steering_rad: float | None = None  # plan D14: the larger measured steering angle (absolute)
    # The odometry position (x, y) in its own frame, m (main 2026-10-19): the stand waiver's creep is the distance
    # from where the last stand was confirmed, gaps in the feedback included. None: the speeds are integrated, and a
    # gap leaves the travel unknown until a confirmed stand.
    odom_xy: tuple[float, float] | None = None
    # Teleop degraded parts (plan 2.3): False when the vehicle cannot measure its speed now (rear_axle_speed_mps None);
    # only an arbiter with ``speed_unmeasured_ok`` takes such a sample as feedback.
    speed_measured: bool = True


@dataclass
class Output:
    mode: str
    stop_kind: str
    source: str  # auto / teleop / core_stop / zero
    speed_mps: float
    curvature_inv_m: float
    policy: Policy
    control_gen: int
    armed: bool
    reason: str | None = None
    permit: tuple | None = None  # (limit, reason) of the teleoperated drive's arc bundle
    lift_target_m: float | None = None  # plan D14: the lift target the arbiter sets (None: not the arbiter's)


@dataclass
class Lease:
    client_id: str
    lease_id: str
    renewed_mono: float  # the send time of the tick its last valid reply named (the grant time before any)


@dataclass(frozen=True)
class OperatorWait:
    """AUTO without its operator (``auto_lease_loss="wait"``, docs/plans/2026-12-17-operator-loss-pause.md): the truck
    stands armed until the same operator is back -- the lease taken again and a tick sent since answered -- or resumes, or
    stops at ``until``. Kept for a person (``until`` inf) it goes on by the press alone."""
    client_id: str
    since: float  # the first loss
    until: float  # fixed by the first loss: a later one gives no more time
    lost_at: float  # the newest loss: what goes on must rest on evidence from after it
    reason: str
    losses: int = 1
    resume: bool = False  # the operator asked to go on


class Arbiter:
    def __init__(self, session_epoch: int, config: ArbiterConfig, token_source: Callable[[], str],
                 mission=None) -> None:
        self.session_epoch = int(session_epoch)
        self.config = config
        self._token = token_source
        self.ticks = TickLedger(max(config.command_max_age_s, config.lease_timeout_s), token_source)
        self.frames = FrameLedger(config.frame_window_s)
        self.video_off_refused = 0  # teleop console (e) design 7: video commands refused video_off (recorded only)
        self.requests = RequestBook(config.request_capacity)
        self.ledger = RequestLedger()  # persistent console plan D7: used when config.request_tokens
        self._ledger_key: tuple | None = None  # the request being run's (token, seq), kept by a pending one
        self._cycle_mono = 0.0  # the cycle's time, for a pending request confirmed in it
        self.clients: dict[str, bool] = {}  # connected client -> its connection may control (contract 10)
        self.conns: dict[str, str | None] = {}  # connected client -> its current connection
        self.pacing_ok = True  # the live runner's pacing (M-c plan C2): TELEOP drives only while it holds
        self.lease: Lease | None = None
        self.reserved: tuple[str, float] | None = None  # (client_id, until) during the reconnection grace
        # the lease given up for the autonomous survey's explorer (plan 2026-10-27 A-v6 PR-4b): a lease_release that
        # says handoff "explore" ([자동 탐사]) sets it, any grant or other loss clears it -- a dropped page or a plain
        # release never hands the truck over
        self.handoff: str | None = None
        # what the explorer said of its position when it gave the lease back (``explore_end`` on its lease_release):
        # shown on the survey card until the next handover, decides nothing
        self.explore_end: dict | None = None
        self.explore_pose: str | None = None  # how the explorer that took the handover places the truck (match / odom)
        self.handoff_from: tuple | None = None  # (client, connection) that handed it over: it alone takes it back
        # the handover the lease was taken on, or None: "explore", or "goto" (drive to a spot, plan D5: its commands'
        # shorter age). And the bridge's hooks for the drive to a spot -- goto_request(kind, msg, now, client_id) ->
        # (reason, fields), goto_handoff_ok() (a goal is pending), goto_taker_ok(client_id) (the bridge's own goto
        # client), goto_watch(client_id, msg, now)
        self.lease_handoff: str | None = None
        self.goto_request = None
        self.goto_handoff_ok = None
        self.goto_refused = None  # (client_id, now) told of a refused handover: was it for the truck's place alone
        self.goto_taker_ok = None
        self.goto_watch = None
        self.mode = "PAUSED"
        self.control_gen = 0
        self.arm_gen = 0
        self.armed = False
        self.preempt_latch: str | None = None  # why a safety preempt holds until the truck is seen standing
        self.events: list[dict] = []  # every boundary with its time and reason, for the record
        self.mission = mission  # the mission lifecycle (MissionCommands): its hold and the requests it judges
        self.detector = StopDetector(tick_s=config.tick_s)
        self.feedback_ok = False
        self.stop_confirmed = False
        self.stopping_since: float | None = None
        self.last_applied = 0.0  # the speed applied last cycle (the stop detector's command input)
        self.last_safety: dict | None = None  # the mission's safety state from the last step
        self.pending: list[dict] = []  # mission requests waiting for this cycle's lifecycle verdict (B3)
        self.deferred: dict = {}  # P4b-2b-3: key -> the real requests waiting for the loop's work (any cycles)
        self.session_request: str | None = None  # "end" / "reset": the runner leaves its loop (console plan D7/D9)
        self.sim_reset_allowed = False  # a simulation back end resets its scene on request (welcome sim_reset)
        # Design 2026-11-19-real-assembly 7 (the real executor sets them; None: the simulation's rearm as before):
        # rearm_refusal(now) -> reason or None, judged before the rearm's ACK and mode change; on_rearmed(now,
        # control_gen), called where a rearm really moves STOPPED -> PAUSED (a replayed ACK never calls it)
        self.rearm_refusal = None
        # 5c-1: (kind, msg, now) -> (refusal reason or None, reply fields), set by the real loop (real_requests on)
        self.real_request = None
        self.real_rejected = None  # 5c-1: (kind, reason) of every refusal of a real request (real_status's last)
        # the bench console (plan 2026-11-27 3.1): (kind, msg, now) -> (refusal reason or None, reply fields)
        self.bench_request = None
        # the real survey (plan 2026-12-03 2.1): (kind, msg, now) -> (refusal reason or None, reply fields)
        self.survey_request = None
        self.parts_request = None
        self.fault_clear_request = None
        # 10b-1 (Codex round 1 P1-1): (msg) -> refusal reason or None, a submit judged at receipt (recognition on)
        self.submit_admit = None
        self.internal_replies: list = []  # the loop's own submits' answers (c-relook), taken by the loop
        # (now) -> None, called at mission_context's start: after the cycle's console requests, before the mission's
        # are queued (c-relook: the loop's own submit judged after a person's request of the same cycle)
        self.before_context = None
        self.on_rearmed = None
        # docs/design/2026-11-19-real-loop.md 2.1 (the real executor; None: unused): stop_evidence(now) -> (fresh,
        # standing) read inside observe() when config.external_stop; on_disarm(now) told of every DISARM taken
        self.stop_evidence = None
        self.on_disarm = None
        # (now) -> whether the board says its drives are off (the real executor; None: not known): a truck pushed by
        # hand then is no stop that failed (plan 2026-12-17-register-on-forks)
        self.unpowered, self._pushed = None, False
        self.next_pick_allowed = False  # CT-2: the runner answers pick_request (welcome capabilities.next_pick)
        # the wall escape's approval handler ``(msg, now_mono) -> reason | None``, injected by the S6 bridge only;
        # None: escape_approve is unsupported (Isaac, every other back end -- standing-direction-rule design 4.2)
        self.escape = None
        # B-P2c: the start relocalization (a StartRelocalizer) while the start is unknown; None: localized or none
        self.reloc = None
        # the unconfirmed position check's view this tick ({status, drive_ready, reason}); None: no check
        self.pose: dict | None = None
        self._pose_end: str | None = None  # end_pose's reason: a latch the next view cannot lift
        # the vehicle-side F1 block ({reason, source, since_mono}); None: no block. Set once, never cleared in the epoch
        self.start_block: dict | None = None
        # () -> dict | None: a start gate read at each judgement (the real loop's manual-only latch, PR 7 design 6.1, 2)
        self.start_gate = None
        self.stops = 0  # every STOP taken (B-P2c: the relocalization drops the attempt a new one interrupts)
        self.provisional_auto = False
        self._context_gen = 0
        self._handling_conn: str | None = None
        self.outbox: list[dict] = []  # replies settled outside handle (mission requests), sent by resolve
        self.teleop: dict | None = None  # the operator's latest accepted command with its absolute deadline (B10)
        self.teleop_seq = -1  # the last accepted seq within this arm generation
        self.last_teleop_reject: str | None = None
        self.lease_lost: tuple | None = None  # (whose the last lease was that went, why): given up is not lost
        self.operator_wait: OperatorWait | None = None  # auto_lease_loss "wait": the lost operator is waited for
        self.operator_may_wait = lambda lease: False  # the real loop's: may the loss of this lease be waited for
        self.stopped_for: str | None = None  # the last stop's reason
        self.drive = TeleopDrive(config.teleop_limits, config.decel_mps2, config.tick_s)
        self.lift = TeleopLift(config.teleop_limits, limit_m=config.lift_limit_m, dt=config.tick_s)  # plan D14
        self.lift_m: float | None = None  # this cycle's measured lift and steering (None: not measured)
        # Main session 2026-10-19 (D14): a lower-only TELEOP may be entered without a confirmed stand (forks pressing a
        # pallet shake the truck past the stop detector) while the truck is still enough -- the last second's
        # speeds, to judge that; the drive then waits for a confirmed stand.
        self._recent_speeds: list = []  # (stamp, speed) of the last second's fresh feedback
        self._stand_unconfirmed = False
        self.speed_unmeasured = False  # this cycle's feedback is fresh but its speed is not measured (plan 2.3)
        self._creep_m = 0.0  # the net measured travel since the stop detector last confirmed a stand (inf: unknown)
        self._stand_xy = None  # the odometry position at that stand
        self.steering_rad: float | None = None
        self._drive_fresh = False  # TELEOP just entered: the output curvature starts from the measured one

    # --- connections and the lease ------------------------------------------------------------------------------
    def connect(self, client_id: str, now_mono: float, *, control: bool = True, conn_id: str | None = None,
                token: int | None = None) -> dict:
        """A client's connection; with ``conn_id`` it becomes that client's current connection (M-c plan C2); with
        ``token`` (issued for it, persistent console plan D7) its requests are judged by the ledger."""
        self._expire(now_mono)
        previous = self.conns.get(client_id)
        if (conn_id is not None and client_id in self.clients and previous != conn_id and self.lease is not None
                and self.lease.client_id == client_id):
            # A new connection of the lease holder replaces the old one: the lease goes (a new lease_id must be
            # asked for, contract 2) and a teleop stops and disarms -- nothing carries over (Codex M-c round 2 P1).
            self._lose_lease(now_mono, "reconnected", reserve=True)
        self.clients[client_id] = bool(control)
        self.conns[client_id] = conn_id
        welcome = {"t": "welcome", "api": "console/1", "session_epoch": self.session_epoch}
        if token is not None:
            if self.ledger.register(token, client_id, conn_id, now_mono):
                welcome["request_token"] = token
            else:  # no room for another connection's results: its requests are refused stale
                self.events.append({"t": now_mono, "event": "token_refused", "client_id": client_id})
        return welcome

    def disconnect(self, client_id: str, now_mono: float, conn_id: str | None = None) -> None:
        """A connection closed. An earlier connection of the same client closing late changes nothing (Codex M-c
        plan review P1: it removed the new one and that one's STOP went unanswered)."""
        self._expire(now_mono)
        if conn_id is not None and self.conns.get(client_id) != conn_id:
            return
        token = self.ledger.token_of(client_id, conn_id)
        if token is not None:
            self.ledger.retire(token)  # its results stay out their window; then it goes (Codex 4c review P2-1)
        self.clients.pop(client_id, None)
        self.conns.pop(client_id, None)
        if self.lease is not None and self.lease.client_id == client_id:
            self._lose_lease(now_mono, "disconnected", reserve=True)

    def _boundary(self, now_mono: float, reason: str) -> None:
        self.control_gen += 1
        self.events.append({"t": now_mono, "event": "control_gen", "control_gen": self.control_gen,
                            "reason": reason})

    def _disarm(self, now_mono: float, reason: str) -> None:
        self.teleop = None  # a disarm drops the operator's command with it
        if self.armed:
            self.armed = False
            self.events.append({"t": now_mono, "event": "disarm", "reason": reason})

    def _lose_lease(self, now_mono: float, reason: str, *, reserve: bool) -> None:
        """Expiry, a lost connection or a release: the lease goes and the control generation moves. The mode
        decides the rest -- AUTO keeps working (user decision, design 2), TELEOP stops on a safety preempt."""
        lost, holder = self.lease, self.lease.client_id
        self.lease, self.lease_lost = None, (holder, reason)
        self.lease_handoff = None
        self.reserved = (holder, now_mono + self.config.grace_s) if reserve else None
        self.handoff = None
        if self.mode == "TELEOP":
            self.preempt_latch = reason
            self._set_mode("PAUSED", now_mono, reason)
        elif (self.mode == "AUTO" and self.config.auto_lease_loss == "wait" and reserve
              and self.operator_may_wait(lost)):
            w = self.operator_wait
            self.operator_wait = (
                OperatorWait(holder, now_mono, now_mono + self.config.operator_wait_s, now_mono, reason) if w is None
                else replace(w, lost_at=now_mono, reason=reason, losses=w.losses + 1, resume=False))
            self._boundary(now_mono, reason)
        elif self.mode == "AUTO" and self.config.auto_lease_loss in ("stop", "wait"):
            self.stop(now_mono, reason)  # the real truck: STOPPED, one boundary (design 2026-11-19-real-assembly 7)
        else:
            self._boundary(now_mono, reason)

    def end_operator_wait(self, now_mono: float) -> None:
        """The real loop goes on: the operator resumed and the pose, the map and the readiness are newer than the loss."""
        self.operator_wait = None
        self.events.append({"t": now_mono, "event": "operator_wait_end"})

    def _expire(self, now_mono: float) -> None:
        if self.operator_wait is not None and now_mono >= self.operator_wait.until:
            self.stop(now_mono, "operator_lost")  # first: no lease or resume of this instant saves it
        if self.lease is not None and now_mono > self.lease.renewed_mono + self.config.lease_timeout_s:
            self._lose_lease(now_mono, "lease_expired", reserve=True)
        if self.reserved is not None and now_mono > self.reserved[1]:
            self.reserved = None
        self.ticks.prune(now_mono)

    def _set_mode(self, mode: str, now_mono: float, reason: str) -> None:
        """Every mode change is a control boundary (B2) and disarms (design 5.1); leaving TELEOP hands the mission
        back (held -> paused, B5)."""
        if mode not in MODES:
            raise ValueError(mode)
        if mode == self.mode:
            return
        if mode != "TELEOP":
            self._stand_unconfirmed = False
        self.operator_wait = None  # it belongs to AUTO
        self.events.append({"t": now_mono, "event": "mode", "from": self.mode, "to": mode, "reason": reason})
        self.mode = mode
        self._drive_fresh = mode == "TELEOP"
        self._disarm(now_mono, reason)
        self._boundary(now_mono, reason)

    # --- reliable requests (contract section 1, the handling order) ---------------------------------------------
    def handle(self, client_id: str, msg: dict, now_mono: float, conn_id: str | None = None) -> dict | None:
        """One message from a client. Reliable requests are answered (ack or reject); latest-value messages
        (teleop, echo, input_state) are not. A mission request may be answered later (``resolve``). With
        ``conn_id``, only the client's current connection counts -- except a STOP, which only narrows."""
        self._expire(now_mono)
        if problem(msg) is not None:
            kind = msg.get("t") if isinstance(msg, dict) else None
            if kind in self._reliable():
                request_id = msg.get("request_id")
                return self._reply(kind, request_id if isinstance(request_id, str) else None, "invalid")
            self.last_teleop_reject = "invalid" if kind == "teleop" else self.last_teleop_reject
            return None
        kind = msg.get("t")
        if client_id not in self.clients:
            if kind == "stop":
                self.stop(now_mono, f"stop:{msg.get('source', 'console')}")  # a STOP only narrows: it always acts
            return None  # not connected: nothing else it says counts, and there is no one to answer
        if conn_id is not None and self.conns.get(client_id) != conn_id and kind != "stop":
            return None
        self._handling_conn = conn_id  # a mission request answers the connection that asked (Codex M-c r3 P2)
        if kind not in self._reliable():
            return self._latest_value(client_id, kind, msg, now_mono)
        request_id = msg.get("request_id")
        if not isinstance(request_id, str) or not request_id:
            return self._reply(kind, request_id, "invalid")
        if kind == "stop":
            # 0. STOP before the store and every generation check, every time (never stored).
            if not self.clients[client_id]:
                return self._reply(kind, request_id, "unsupported")
            self.stop(now_mono, f"stop:{msg.get('source', 'console')}")
            return self._reply(kind, request_id)
        if self.config.real_requests and kind in REAL_LEASED + ("recovery",) and "request_token" not in msg:
            return self._reply(kind, request_id, "token_required")  # 5c-1: through the ledger only, not stored
        if self.config.bench_requests and kind in BENCH_LEASED and "request_token" not in msg:
            return self._reply(kind, request_id, "token_required")  # one run per request: the ledger only
        if self.config.survey_requests and kind in SURVEY_LEASED and "request_token" not in msg:
            return self._reply(kind, request_id, "token_required")  # one mark per request: the ledger only
        if self.config.parts_requests and kind in PARTS_LEASED and "request_token" not in msg:
            return self._reply(kind, request_id, "token_required")
        if self.config.fault_clear_requests and kind in FAULT_CLEAR_LEASED and "request_token" not in msg:
            return self._reply(kind, request_id, "token_required")
        if self.config.request_tokens or "request_token" in msg:
            return self._handle_ledger(client_id, kind, msg, now_mono, conn_id)
        # 1. Handled before: its original answer, without running it again or checking generations.
        stored = self.requests.get(client_id, request_id)
        if stored is not None:
            return None if stored == PENDING else stored
        # 2. New: refused busy (not stored) when the store is full, else checked, run and stored.
        if self.requests.full():
            return self._reply(kind, request_id, "busy")
        result = self._run(client_id, kind, msg, now_mono)
        self.requests.put(client_id, request_id, result if result is not None else PENDING)
        return result

    def _handle_ledger(self, client_id, kind, msg, now_mono, conn_id):
        """Persistent console plan D7: admitted by the connection's token and seq before it runs; a forgotten request
        (its result purged) is stale, never run again."""
        request_id, token, seq = msg["request_id"], msg.get("request_token"), msg.get("request_seq")
        if not (isinstance(token, int) and isinstance(seq, int)) or isinstance(token, bool) or isinstance(seq, bool):
            return self._reply(kind, request_id, "invalid")
        if msg.get("session_epoch") != self.session_epoch:
            # Before the ledger, unstored: an older run's request (its tokens may be numbered like these) must not take
            # a key a request of this run will use (Codex 4c review P2-2).
            return self._reply(kind, request_id, "stale_epoch")
        conn = conn_id if conn_id is not None else self.conns.get(client_id)
        verdict, stored = self.ledger.admit(token, client_id, conn, seq)
        if verdict == "stored":
            return None if stored == PENDING else stored
        if verdict in ("stale", "busy"):
            return self._reply(kind, request_id, verdict)  # not stored: a stale or busy request did not run
        self._ledger_key = (token, seq)
        try:
            result = self._run(client_id, kind, msg, now_mono)
        finally:
            self._ledger_key = None
        self.ledger.put(token, seq, result if result is not None else PENDING, now_mono)
        return result

    def _reliable(self) -> tuple:
        return (RELIABLE + (REAL_LEASED if self.config.real_requests else ())
                + (BENCH_LEASED if self.config.bench_requests else ())
                + (SURVEY_LEASED if self.config.survey_requests else ())
                + (PARTS_LEASED if self.config.parts_requests else ())
                + (FAULT_CLEAR_LEASED if self.config.fault_clear_requests else ())
                + (GOTO_LEASED + GOTO_UNLEASED if self.config.goto_requests else ()))

    def _leased(self) -> tuple:
        return (LEASED + (REAL_LEASED if self.config.real_requests else ())
                + (BENCH_LEASED if self.config.bench_requests else ())
                + (SURVEY_LEASED if self.config.survey_requests else ())
                + (PARTS_LEASED if self.config.parts_requests else ())
                + (FAULT_CLEAR_LEASED if self.config.fault_clear_requests else ())
                + (GOTO_LEASED if self.config.goto_requests else ()))

    def _real(self, kind, request_id, msg, now_mono, client_id=None):
        """5c-1: the payload checked here (real_requests only -- the shared validate is unchanged), then the loop."""
        if not _real_payload_ok(kind, msg):
            return self._reply(kind, request_id, "invalid")
        if self.real_request is None:
            return self._reply(kind, request_id, "unsupported")
        reason, fields = self.real_request(kind, msg, now_mono)
        if reason == DEFERRED and client_id is not None:
            # P4b-2b-3: stored PENDING (a resend gets nothing yet), answered by settle_deferred where it was admitted
            self.deferred.setdefault((fields or {})["defer_key"], []).append(
                {"client_id": client_id, "conn_id": self._handling_conn, "request_id": request_id, "kind": kind,
                 "ledger_key": self._ledger_key})
            return None
        reply = self._reply(kind, request_id, reason)
        reply.update(fields or {})  # not unpacked into _reply: the reasons stay readable by the console's scan
        return reply

    def _bench(self, kind, request_id, msg, now_mono):
        """The bench console (plan 2026-11-27 3.1): the tool judges the payload and runs it."""
        if self.bench_request is None:
            return self._reply(kind, request_id, "unsupported")
        reason, fields = self.bench_request(kind, msg, now_mono)
        reply = self._reply(kind, request_id, reason)
        reply.update(fields or {})
        return reply

    def _survey(self, kind, request_id, msg, now_mono):
        """The real survey (plan 2026-12-03 2.1): the bridge's recorder answers; its view goes in the reply."""
        if self.survey_request is None:
            return self._reply(kind, request_id, "unsupported")
        reason, fields = self.survey_request(kind, msg, now_mono)
        reply = self._reply(kind, request_id, reason)
        reply.update(fields or {})
        return reply

    def _parts(self, kind, request_id, msg, now_mono):
        """Teleop degraded parts (plan 2.4, 2.7): the payload checked here, then the bridge applies it."""
        if kind == "parts_set":
            ok = msg.get("part") in PARTS and isinstance(msg.get("off"), bool)
        else:
            v = msg.get("value")
            ok = isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)
        if not ok:
            return self._reply(kind, request_id, "invalid")
        if self.parts_request is None:
            return self._reply(kind, request_id, "unsupported")
        reason, fields = self.parts_request(kind, msg, now_mono)
        reply = self._reply(kind, request_id, reason)
        reply.update(fields or {})
        return reply

    def _on_parts_set(self, client_id, request_id, msg, now_mono):
        return self._parts("parts_set", request_id, msg, now_mono)

    def _on_duty_cap_set(self, client_id, request_id, msg, now_mono):
        return self._parts("duty_cap_set", request_id, msg, now_mono)

    def _on_fault_clear(self, client_id, request_id, msg, now_mono):
        """The board's CLEAR_FAULTS from the teleop screen (lead 2026-12-08): the bridge decides and queues it."""
        if self.fault_clear_request is None:
            return self._reply("fault_clear", request_id, "unsupported")
        reason, fields = self.fault_clear_request(msg, now_mono)
        reply = self._reply("fault_clear", request_id, reason)
        reply.update(fields or {})
        return reply

    def _goto(self, kind, client_id, request_id, msg, now_mono):
        """Drive to a spot (plan D5): the bridge's goto session judges the payload and the sender."""
        if self.goto_request is None:
            return self._reply(kind, request_id, "unsupported")
        reason, fields = self.goto_request(kind, msg, now_mono, client_id)
        reply = self._reply(kind, request_id, reason)
        reply.update(fields or {})
        return reply

    def _on_goto_set(self, client_id, request_id, msg, now_mono):
        return self._goto("goto_set", client_id, request_id, msg, now_mono)

    def _on_goto_place(self, client_id, request_id, msg, now_mono):
        return self._goto("goto_place", client_id, request_id, msg, now_mono)

    def _on_goto_localize(self, client_id, request_id, msg, now_mono):
        return self._goto("goto_localize", client_id, request_id, msg, now_mono)

    def _on_goto_status(self, client_id, request_id, msg, now_mono):
        return self._goto("goto_status", client_id, request_id, msg, now_mono)

    def _on_survey_start(self, client_id, request_id, msg, now_mono):
        return self._survey("survey_start", request_id, msg, now_mono)

    def _on_survey_mark(self, client_id, request_id, msg, now_mono):
        return self._survey("survey_mark", request_id, msg, now_mono)

    def _on_survey_end(self, client_id, request_id, msg, now_mono):
        return self._survey("survey_end", request_id, msg, now_mono)

    def _on_bench_run(self, client_id, request_id, msg, now_mono):
        return self._bench("bench_run", request_id, msg, now_mono)

    def _on_bench_stop(self, client_id, request_id, msg, now_mono):
        return self._bench("bench_stop", request_id, msg, now_mono)

    def _on_bench_disarm(self, client_id, request_id, msg, now_mono):
        return self._bench("bench_disarm", request_id, msg, now_mono)

    def _on_clear_faults(self, client_id, request_id, msg, now_mono):
        return self._bench("clear_faults", request_id, msg, now_mono)

    def _on_pallet_register(self, client_id, request_id, msg, now_mono):
        return self._real("pallet_register", request_id, msg, now_mono)

    def _on_place(self, client_id, request_id, msg, now_mono):
        return self._real("place", request_id, msg, now_mono)

    def _on_recognize(self, client_id, request_id, msg, now_mono):
        return self._real("recognize", request_id, msg, now_mono)

    def _on_operator_start(self, client_id, request_id, msg, now_mono):
        return self._real("operator_start", request_id, msg, now_mono)

    def _on_operator_answer(self, client_id, request_id, msg, now_mono):
        return self._real("operator_answer", request_id, msg, now_mono)

    def _on_check_bypass(self, client_id, request_id, msg, now_mono):
        return self._real("check_bypass", request_id, msg, now_mono)

    def _on_start_place(self, client_id, request_id, msg, now_mono):
        return self._real("start_place", request_id, msg, now_mono)

    def _on_relocalize_confirm(self, client_id, request_id, msg, now_mono):
        return self._real("relocalize_confirm", request_id, msg, now_mono)  # 5c-2 (design 6, 5)

    def _on_relocalize_declare(self, client_id, request_id, msg, now_mono):
        return self._real("relocalize_declare", request_id, msg, now_mono)

    def _reply(self, kind: str, request_id, reason: str | None = None, **fields) -> dict:
        if (reason is not None and self.config.real_requests and self.real_rejected is not None
                and kind in REAL_LEASED + ("recovery",)):
            self.real_rejected(kind, reason)
        reply = {"t": "ack" if reason is None else "reject", "of": kind, "request_id": request_id}
        if reason is not None:
            reply["reason"] = reason
        reply.update(fields)
        return reply

    def request_problem(self, client_id: str, msg: dict, conn_id: str | None = None) -> str | None:
        """The checks a request meets before it runs -- answered before or stale (the ledger), a lease release's lease,
        the generation checks ``_run`` gives it (epoch, lease, control generation; a closing session) -- without
        running it: the S6 link asks it before a held request holds the motion (teleop degraded parts, Codex
        impl review round 8 P1-3). None: they pass."""
        # handle()'s own door first: the shape, the client's current connection (an old socket's request is
        # ignored), a request id, an observe-only client (round 10 P1-2)
        if problem(msg) is not None:
            return "invalid"
        kind = msg.get("t")
        if client_id not in self.clients:
            return "not_connected"
        if conn_id is not None and self.conns.get(client_id) != conn_id:
            return "old_connection"
        request_id = msg.get("request_id")
        if not isinstance(request_id, str) or not request_id:
            return "invalid"
        if not self.clients[client_id]:
            return "unsupported"
        # answered before (a resend gets its stored answer, never runs again) or stale (round 9 P1-2)
        if self.config.request_tokens or "request_token" in msg:
            token, seq = msg.get("request_token"), msg.get("request_seq")
            if not (isinstance(token, int) and isinstance(seq, int)) or isinstance(token, bool) \
                    or isinstance(seq, bool):
                return "invalid"
            conn = conn_id if conn_id is not None else self.conns.get(client_id)
            verdict, _ = self.ledger.admit(token, client_id, conn, seq)
            if verdict != "run":
                return verdict
        elif self.requests.get(client_id, request_id) is not None:
            return "stored"
        if kind == "lease_release" and (self.lease is None or self.lease.client_id != client_id
                                        or msg.get("lease_id") != self.lease.lease_id):
            return "no_lease"  # its handler's own check (round 9 P1-1)
        found = self._generation_problem(
            client_id, msg, lease=kind in self._leased(),
            control=not (kind == "disarm" and self.config.disarm_ignores_control_gen))
        if found is None and kind in self._leased() and self.session_request is not None:
            return "session_ending"
        return found

    def _generation_problem(self, client_id: str, msg: dict, *, lease: bool, control: bool = True) -> str | None:
        if msg.get("session_epoch") != self.session_epoch:
            return "stale_epoch"
        if not lease:
            return None
        if self.lease is None or self.lease.client_id != client_id:
            return "no_lease"
        if msg.get("lease_id") != self.lease.lease_id:
            return "stale_lease"
        if control and msg.get("control_gen") != self.control_gen:
            return "stale_control"
        return None

    def _run(self, client_id: str, kind: str, msg: dict, now_mono: float) -> dict | None:
        request_id = msg["request_id"]
        if not self.clients[client_id]:
            return self._reply(kind, request_id, "unsupported")  # an observe-only connection (contract 10)
        problem = self._generation_problem(  # a real truck's DISARM: stopping is the safe way, any generation
            client_id, msg, lease=kind in self._leased(),
            control=not (kind == "disarm" and self.config.disarm_ignores_control_gen))
        if problem is not None:
            return self._reply(kind, request_id, problem)
        if kind in self._leased() and self.session_request is not None:
            return self._reply(kind, request_id, "session_ending")  # the session closes (console plan D7)
        refused = self._state_refusal(kind, request_id, msg)
        if refused is not None:
            return refused
        handler = getattr(self, f"_on_{kind}")
        return handler(client_id, request_id, msg, now_mono)

    def _state_refusal(self, kind: str, request_id, msg: dict) -> dict | None:
        """The truck's own state refusals of a request after its generation checks (a console's or the loop's own)."""
        if self.reloc is not None and (kind in RELOC_REFUSED
                                       or (kind == "mode_request" and msg.get("to") in ("AUTO", "TELEOP"))):
            return self._reply(kind, request_id, "relocalizing")
        if self.start_block is not None and (kind in START_REFUSED
                                             or (kind == "mode_request" and msg.get("to") == "AUTO")):
            return self._reply(kind, request_id, "operator_placed_start")
        if self._gate() is not None and (kind in START_GATE_REFUSED
                                         or (kind == "mode_request" and msg.get("to") == "AUTO")):
            return self._reply(kind, request_id, "operator_placed_start")
        pose = (self._pose_view() or {}).get("status")
        if pose is not None and pose.startswith("ended:") and kind in POSE_ENDED_REFUSED:
            return self._reply(kind, request_id, "pose_ended")
        if pose is not None and pose != "confirmed" and (kind in POSE_REFUSED
                                                         or (kind == "mode_request" and msg.get("to") == "AUTO")):
            return self._reply(kind, request_id, "pose_unconfirmed")
        return None

    # --- the loop's own requests (docs/design/2026-12-22-c-relook-mission-path.md 2.4) ----------------------------
    def internal_rearm(self, now_mono: float) -> str | None:
        """C's relook: the loop rearms a latch its B's own clean end left, through the console's rearm checks (the
        real truck's conditions, the stand). None: PAUSED now; else the refusal."""
        return self._on_rearm(None, None, {}, now_mono).get("reason")

    def internal_submit(self, request_id: str, pallet_id, destination_id, targets_revision, register_serial,
                        now_mono: float) -> str | None:
        """C's relook: the loop's own submit, through the console's checks after the lease (the state refusals,
        PAUSED, the stand, the loop's admission) and the same queue -- mission_context, the lifecycle, resolve. None:
        queued (its answer in ``internal_replies``); else the refusal."""
        msg = {"pallet_id": pallet_id, "destination_id": destination_id, "targets_revision": targets_revision,
               "register_serial": register_serial}
        refused = self._state_refusal("mission_submit", request_id, msg)
        if refused is None:
            refused = self._on_mission_submit(None, request_id, msg, now_mono)
        if refused is not None:
            return refused.get("reason") or "invalid"
        self.pending[-1]["internal"] = True
        return None

    def _on_lease_request(self, client_id, request_id, msg, now_mono):
        if self.lease is not None:
            if self.lease.client_id == client_id:
                return self._reply("lease_request", request_id, "invalid")  # it holds one already
            return self._reply("lease_request", request_id, "no_lease")
        if self.reserved is not None and self.reserved[0] != client_id:
            return self._reply("lease_request", request_id, "lease_reserved")
        if msg.get("handoff") == "explore" and self.handoff != "explore":
            # the explorer asks only on a handover; checked here, at the grant, not where it read the state: a page
            # that took the lease back and released it plainly meanwhile handed nothing over (Codex PR-4b r2 P1)
            return self._reply("lease_request", request_id, "no_handoff")
        goto = msg.get("handoff") == "goto" and self.config.goto_requests
        if goto and not (self.handoff == "goto" and self.goto_taker_ok is not None and self.goto_taker_ok(client_id)):
            # plan D5: only the bridge's own goto client takes the goto handover, and only while it stands
            return self._reply("lease_request", request_id, "no_handoff")
        if not goto and self.handoff == "goto" and (client_id, self.conns.get(client_id)) != self.handoff_from:
            # while the truck is being handed to the goto client only the page that handed it takes it back plainly;
            # anyone else waits (a STOP ends the handover) (Codex BC r1 P1-2)
            return self._reply("lease_request", request_id, "goto_handoff")
        w = self.operator_wait
        if w is not None and w.until != math.inf and w.client_id != client_id:
            if msg.get("back") is True:  # a page back on its own, nobody at it asked for the truck: it ends no other's mission
                return self._reply("lease_request", request_id, "lease_reserved")
            self.stop(now_mono, "operator_lost")  # another screen has the truck now: the lost one's mission is over
        self.reserved = None
        self.handoff = None
        self.lease_handoff = "goto" if goto else "explore" if msg.get("handoff") == "explore" else None
        if self.lease_handoff == "explore":
            self.explore_pose = msg.get("explore_pose") if msg.get("explore_pose") in ("match", "odom") else None
        self.lease = Lease(client_id, self._token(), now_mono)
        self.events.append({"t": now_mono, "event": "lease", "client_id": client_id})
        return self._reply("lease_request", request_id, lease_id=self.lease.lease_id,
                           lease_timeout_s=self.config.lease_timeout_s, control_gen=self.control_gen)

    def _on_lease_release(self, client_id, request_id, msg, now_mono):
        if self.lease is None or self.lease.client_id != client_id or msg.get("lease_id") != self.lease.lease_id:
            return self._reply("lease_release", request_id, "no_lease")
        goto = msg.get("handoff") == "goto" and self.config.goto_requests
        if goto and not (self.goto_handoff_ok is not None and self.goto_handoff_ok(client_id)):
            # plan D5: a goto handover the goal does not allow (no goal, no client, a STOP since) keeps the lease
            # where it is -- never a plain release that opens the truck to anyone (Codex BC r3 P1-1)
            place = self.goto_refused is not None and self.goto_refused(client_id, now_mono)  # that alone: it may be asked again
            return self._reply("lease_release", request_id, "goto_not_ready", detail="place" if place else None)
        if msg.get("handoff") == "explore" and self.mode == "STOPPED":
            return self._reply("lease_release", request_id, "stopped_locked")  # as the goto's: rearmed first
        explorer = self.lease_handoff == "explore"
        self._lose_lease(now_mono, "lease_released", reserve=False)
        if msg.get("handoff") == "explore":
            self.handoff, self.explore_end, self.explore_pose = "explore", None, None
        elif goto:
            self.handoff = "goto"
            self.handoff_from = (client_id, self.conns.get(client_id))  # that connection, not a new one of its id
        said = msg.get("explore_end") if explorer else None  # the explorer's alone; the page's own release changes none
        if isinstance(said, dict) and isinstance(said.get("uncertain"), bool):
            path = said.get("path_since_match_m")
            good = isinstance(path, (int, float)) and not isinstance(path, bool) and abs(path) < 1e6
            self.explore_end = {"uncertain": said["uncertain"], "path_since_match_m": float(path) if good else None}
            self.events.append({"t": now_mono, "event": "explore_end", **self.explore_end})
        return self._reply("lease_release", request_id)

    def _on_targets_request(self, client_id, request_id, msg, now_mono):
        return self._reply("targets_request", request_id)  # the runner sends the list itself

    def _on_pick_request(self, client_id, request_id, msg, now_mono):
        """CT-2 D3 (docs/plans/2026-10-24-ct2-next-pick.md): acked here, the recommendation computed by the runner
        and sent as a separate ``pick`` -- never while a mission is on (its plan would be stale by its end)."""
        if not self.next_pick_allowed:
            return self._reply("pick_request", request_id, "unsupported")
        if self.mission is not None and self.mission.status in ACTIVE:
            return self._reply("pick_request", request_id, "mission_active")
        return self._reply("pick_request", request_id)

    def _on_escape_approve(self, client_id, request_id, msg, now_mono):
        """The operator's approval of the bridge's wall-escape offer (standing-direction-rule design 4.2): the
        arbiter checks the armed TELEOP, no latch and the arm generation; the bridge judges the offer."""
        if self.escape is None:
            return self._reply("escape_approve", request_id, "unsupported")
        if self.mode != "TELEOP":
            return self._reply("escape_approve", request_id, "not_teleop")
        if not self.armed:
            return self._reply("escape_approve", request_id, "not_armed")
        if self.preempt_latch is not None:
            return self._reply("escape_approve", request_id, "latched")
        if msg["arm_gen"] != self.arm_gen:
            return self._reply("escape_approve", request_id, "stale_arm")
        why = self.escape(msg, now_mono)
        self.events.append({"t": now_mono, "event": "escape_approve", "offer_id": msg["offer_id"],
                            "accepted": why is None, "reason": why})
        return self._reply("escape_approve", request_id, why)

    def _on_session_end(self, client_id, request_id, msg, now_mono):
        return self._session_request("session_end", request_id, now_mono)

    def _on_sim_reset(self, client_id, request_id, msg, now_mono):
        if not self.sim_reset_allowed:  # a simulation's own (welcome capabilities.sim_reset)
            return self._reply("sim_reset", request_id, "unsupported")
        return self._session_request("sim_reset", request_id, now_mono)

    def _session_request(self, kind, request_id, now_mono):
        """End the session or reset the scene (persistent console plan D7/D9): the lease holder's, standing, with no
        mission on; the runner leaves its loop at the end of the tick."""
        refused = self._needs_stand(kind, request_id)
        if refused is not None:
            return refused
        if self.mission is not None and self.mission.status in ACTIVE:
            return self._reply(kind, request_id, "mission_active")
        self.session_request = "end" if kind == "session_end" else "reset"
        self.events.append({"t": now_mono, "event": "session_request", "request": self.session_request})
        # The controls close now, not at the runner's next tick (Codex stage 4a P2): out of AUTO/TELEOP, disarmed,
        # a new control generation (a command or request made before it is stale).
        if self.mode in ("AUTO", "TELEOP"):
            self._set_mode("PAUSED", now_mono, "session_request")
        else:
            self._disarm(now_mono, "session_request")
            self._boundary(now_mono, "session_request")
        return self._reply(kind, request_id, control_gen=self.control_gen)

    def _on_recovery(self, client_id, request_id, msg, now_mono):
        if self.config.real_requests:
            return self._real("recovery", request_id, msg, now_mono, client_id=client_id)  # 5c-1: the field recovery's "done"
        return self._reply("recovery", request_id, "unsupported")  # plan section 1: not this slice

    def _gate(self):
        return None if self.start_gate is None else self.start_gate()

    def block_start(self, source, now_mono: float) -> None:
        """The vehicle-side F1 block (docs/plans/2026-11-08-f1-vehicle-block.md 2.2), set by the live runtime as it takes
        the relocalized start over: the first call holds -- nothing in the epoch lifts or replaces it."""
        if self.start_block is not None:
            return
        self.start_block = {"reason": START_BLOCK_REASON, "source": source, "since_mono": now_mono}
        self.events.append({"t": now_mono, "event": "start_block", "reason": START_BLOCK_REASON, "source": source})

    def _on_relocalize_pick(self, client_id, request_id, msg, now_mono):
        """B-P2c (plan 1.2 step 7): the operator's candidate of the generation shown; applied here, so the answer is
        the applied result (never an acknowledgement of a queued wish -- Codex B-P2c design P2)."""
        if self.reloc is None:
            return self._reply("relocalize_pick", request_id, "not_relocalizing")
        ok, why = self.reloc.pick(msg["generation"], msg["candidate"])
        if not ok:
            return self._reply("relocalize_pick", request_id, why)
        self.events.append({"t": now_mono, "event": "relocalize_pick", "generation": msg["generation"],
                            "candidate": msg["candidate"]})
        return self._reply("relocalize_pick", request_id)

    def _on_relocalize_retry(self, client_id, request_id, msg, now_mono):
        """B-P2c: the attempts again from a new scan, with a new generation and session deadline."""
        if self.reloc is None:
            return self._reply("relocalize_retry", request_id, "not_relocalizing")
        ok, why = self.reloc.retry(msg["generation"])
        if not ok:
            return self._reply("relocalize_retry", request_id, why)
        self.events.append({"t": now_mono, "event": "relocalize_retry", "generation": msg["generation"]})
        return self._reply("relocalize_retry", request_id, generation=self.reloc.generation)

    def _on_relocalize_place(self, client_id, request_id, msg, now_mono):
        """F1 (plan 2026-10-31-operator-placed-start 1.2): the operator's placed base pose; the phase runs its local
        re-match while the state is ``placing``. Applied here, so the answer is the applied result."""
        if self.reloc is None:
            return self._reply("relocalize_place", request_id, "not_relocalizing")
        ok, why = self.reloc.place(msg["generation"], tuple(msg["pose"]))
        if not ok:
            return self._reply("relocalize_place", request_id, why)
        self.events.append({"t": now_mono, "event": "relocalize_place", "generation": msg["generation"],
                            "pose": list(msg["pose"]), "places": self.reloc.places})
        return self._reply("relocalize_place", request_id, places=self.reloc.places)

    def _on_relocalize_place_confirm(self, client_id, request_id, msg, now_mono):
        """F1: the operator confirms the preview shown (its generation and preview id): the estimate."""
        if self.reloc is None:
            return self._reply("relocalize_place_confirm", request_id, "not_relocalizing")
        ok, why = self.reloc.confirm_place(msg["generation"], msg["preview_id"])
        if not ok:
            return self._reply("relocalize_place_confirm", request_id, why)
        self.events.append({"t": now_mono, "event": "relocalize_place_confirm", "generation": msg["generation"],
                            "preview_id": msg["preview_id"]})
        return self._reply("relocalize_place_confirm", request_id)

    # --- stops ---------------------------------------------------------------------------------------------------
    def command_max_age_s(self) -> float:
        """The command age this lease's teleop commands are held to: the goto handover's shorter one (plan D5)."""
        if self.lease_handoff == "goto":
            return min(GOTO_COMMAND_MAX_AGE_S, self.config.command_max_age_s)
        return self.config.command_max_age_s

    def stop(self, now_mono: float, reason: str) -> None:
        """A safety preempt stop from any mode: STOPPED until a rearm, disarmed, a control boundary. A repeated
        STOP while stopped is a boundary too -- a rearm made after the first STOP must not run after the second
        (Codex M-b plan review P1)."""
        self.stops += 1
        self.operator_wait, self.stopped_for = None, reason
        self.handoff = None  # a STOP ends a pending handover, the goto client's (plan D5) and the explorer's
        taker = self.lease_handoff if self.lease is not None else None
        if self.mode == "STOPPED":
            self._disarm(now_mono, reason)
            self._boundary(now_mono, reason)
        else:
            self._set_mode("STOPPED", now_mono, reason)
        if taker is not None:
            # ... and the goto client's or the explorer's lease goes: it cannot re-arm, the page takes the truck back (no
            # reserve). An explorer kept its own while a match or a stand went on (Codex hub-explore merge r1 P2)
            self._lose_lease(now_mono, f"{taker}_stopped:{reason}", reserve=False)

    def _pose_view(self) -> dict | None:
        if self._pose_end is not None:
            return {"status": f"ended:{self._pose_end}", "drive_ready": False, "reason": "pose_ended"}
        return self.pose

    def end_pose(self, now_mono: float, reason: str) -> None:
        """The unconfirmed position check ended (plan 2.3): a stop and a control boundary, and the controls locked."""
        if self._pose_end is None:
            self._pose_end = reason
        self.pose = self._pose_view()
        self.events.append({"t": now_mono, "event": "pose_ended", "reason": reason})
        self.stop(now_mono, reason)

    # --- latest-value messages -------------------------------------------------------------------------------------
    def _latest_value(self, client_id: str, kind: str, msg: dict, now_mono: float) -> None:
        if not self.clients.get(client_id):
            return None  # an observe-only connection: dropped without an answer (contract 10)
        if kind == "echo":
            self._renew(client_id, msg)
        elif kind == "teleop":
            reason = self._teleop(client_id, msg, now_mono)
            if reason is not None:
                self.last_teleop_reject = reason
        elif kind == "goto_watch":
            if (self.config.goto_requests and self.goto_watch is not None
                    and msg.get("session_epoch") == self.session_epoch):
                self.goto_watch(client_id, msg, now_mono)
        elif kind == "input_state":
            if self.lease is not None and self.lease.client_id == client_id and \
                    msg.get("session_epoch") == self.session_epoch and msg.get("lease_id") == self.lease.lease_id:
                self._disarm(now_mono, f"input_state:{msg.get('state', 'lost')}")
        return None

    def _teleop(self, client_id: str, msg: dict, now_mono: float) -> str | None:
        """One teleoperation command, checked in the plan's order (B10); None when accepted. Never answered: a
        dropped command shows as ``last_teleop_reject`` in the state."""
        if msg.get("session_epoch") != self.session_epoch:
            return "stale_epoch"
        if self.lease is None or self.lease.client_id != client_id or msg.get("lease_id") != self.lease.lease_id:
            return "stale_lease"
        if msg.get("control_gen") != self.control_gen:
            return "stale_control"
        if msg.get("arm_gen") != self.arm_gen:
            return "stale_arm"
        seq = msg.get("seq")
        if not isinstance(seq, int) or seq <= self.teleop_seq:
            return "stale_seq"
        echo = msg.get("echo") or {}
        sent = self.ticks.sent_mono(echo.get("state_seq"), echo.get("token"))
        if sent is None:
            return "bad_echo"
        deadline = sent + self.command_max_age_s()
        if now_mono > deadline:
            return "expired"
        mode = msg.get("mode")
        if mode not in ("direct", "video"):
            return "invalid"
        if mode == "video" and not self.config.video_enabled:
            self.video_off_refused += 1
            return "video_off"  # design 2: the page was told so too; the last accepted command's deadline still runs
        if mode == "video":
            frame_id = (msg.get("frame_echo") or {}).get("frame_id")
            acquired = self.frames.acquired_mono(frame_id)
            # Unknown, not finite or from the future is stale too (Codex M-b review P1: a future time kept a frame
            # young for a second). Where the source also knows when its pixels' scene was current (the Isaac
            # runner), that age is checked too -- the stricter of the two holds (M-c evidence, Codex M-c round 20).
            pixel = self.frames.pixel_mono(frame_id)
            if acquired is None or not math.isfinite(acquired) or acquired > now_mono or \
                    now_mono - acquired + self.config.camera_latency_bound_s > self.config.video_max_age_s or \
                    (pixel is not None and (not math.isfinite(pixel) or pixel > now_mono
                                            or now_mono - pixel > self.config.video_max_age_s)):
                self._preempt(now_mono, "stale_video")  # design 5.3: a stale picture stops and disarms
                return "stale_video"
            deadline = min(deadline, acquired + self.config.video_max_age_s - self.config.camera_latency_bound_s)
            if pixel is not None:
                deadline = min(deadline, pixel + self.config.video_max_age_s)
        if self.mode != "TELEOP" or not self.armed:
            return "not_armed"
        self.teleop_seq = seq
        self.lease.renewed_mono = max(self.lease.renewed_mono, sent)  # its echo renews the lease too
        self.teleop = {"deadline": deadline, "mode": mode, "deadman": msg.get("deadman") is True,
                       "speed_ratio": _ratio(msg.get("speed_ratio")), "curvature_ratio": _ratio(msg.get("curvature_ratio")),
                       "lift_dir": int(msg.get("lift_dir") or 0), "expiry": "stale_video" if mode == "video" and
                       deadline < sent + self.command_max_age_s() else "expired",
                       # diagnostics only, never a decision input (R2-3 (b)): when it came and what the console said
                       # of its own page -- its send gap and whether it was visible and focused
                       "rx_mono": now_mono, "client": _client(msg.get("client")),
                       # teleop degraded parts (plan 2.8): the console's own report of its drive input -- every key or
                       # stick back at rest (True), still held (False), unknown (None); the bridge's latch reads it
                       "drive_input_released": msg.get("drive_input_released")
                       if isinstance(msg.get("drive_input_released"), bool) else None,
                       # the real truck's R1/L1 lift (hardware-day review item 6): both lift controls up (True), one
                       # held (False), unknown (None); a press counts only after a True
                       "lift_input_released": msg.get("lift_input_released")
                       if isinstance(msg.get("lift_input_released"), bool) else None}
        return None

    def _check_deadline(self, now_mono: float) -> None:
        """B10: the operator command's absolute deadline -- a stop with no packet arriving at all."""
        if self.teleop is not None and now_mono > self.teleop["deadline"]:
            self._preempt(now_mono, self.teleop["expiry"])

    def gate(self, now_mono: float) -> bool:
        """Before every physics step (M-c plan C2), a capture's inner steps included: the lease and the command
        deadline are checked; True when this step's wheels must be zero (STOPPED or a preempt latched). STOPs
        queued meanwhile are handed in by the caller through ``handle`` first -- a STOP only narrows."""
        self._expire(now_mono)
        self._check_deadline(now_mono)
        return self.mode == "STOPPED" or self.preempt_latch is not None

    def _preempt(self, now_mono: float, reason: str) -> None:
        """A teleoperation safety preempt: disarmed, latched until standing, a control boundary (B2, B10)."""
        self._disarm(now_mono, reason)
        self.preempt_latch = reason
        self._boundary(now_mono, reason)

    def video_expired(self, now_mono: float) -> None:
        """Teleop console (e) design 4: the vehicle's own expiry ran out a command the video deadline cut -- the same
        stale_video preempt as a stale picture (disarmed, latched until a stand); kept if already taken."""
        if self.preempt_latch != "stale_video":
            self._preempt(now_mono, "stale_video")

    def register_frame(self, frame_id: int, acquired_mono: float, pixel_mono: float | None = None) -> None:
        """A camera shot as the runner received it from the driver or renderer (vehicle time); `pixel_mono`, when
        the source knows it, is when the scene in its pixels was current (-inf: it could not tell)."""
        self.frames.register(frame_id, acquired_mono, pixel_mono)

    def _on_arm(self, client_id, request_id, msg, now_mono):
        if self.mode != "TELEOP" or self.preempt_latch is not None:
            return self._reply("arm", request_id, "invalid")
        self.arm_gen += 1
        self.armed = True
        self.teleop, self.teleop_seq = None, -1
        self.events.append({"t": now_mono, "event": "arm", "arm_gen": self.arm_gen})
        return self._reply("arm", request_id, arm_gen=self.arm_gen)

    def _on_disarm(self, client_id, request_id, msg, now_mono):
        self._disarm(now_mono, "disarm")
        if self.config.bench_requests:
            # the bench console (plan 2026-11-27 3.1, Codex B1 design round 2 P1-1): a start request taken before
            # this DISARM but handled after it carries the old generation and is refused stale
            self._boundary(now_mono, "disarm")
        if self.on_disarm is not None:
            self.on_disarm(now_mono)  # the real executor's emergency DISARM (AUTO has no `armed` to drop)
        return self._reply("disarm", request_id)

    def _renew(self, client_id: str, msg: dict) -> bool:
        """A valid reply from the lease holder renews the lease from the time its tick was sent."""
        lease = self.lease
        if lease is None or lease.client_id != client_id or msg.get("session_epoch") != self.session_epoch:
            return False
        if msg.get("lease_id") != lease.lease_id:
            return False
        echo = msg.get("echo") or {}
        sent = self.ticks.sent_mono(echo.get("state_seq"), echo.get("token"))
        if sent is None:
            return False
        w = self.operator_wait
        if w is not None and w.until != math.inf and not w.resume and w.client_id == client_id and sent > lease.renewed_mono:
            # the lost operator is back: it holds the lease and answers what was sent since -- the lease alone may be the
            # last thing a dying link brought. The loop goes on once the truck stands and its evidence is newer than the loss
            self.operator_wait = replace(w, resume=True)
            self.events.append({"t": sent, "event": "operator_back"})
        lease.renewed_mono = max(lease.renewed_mono, sent)
        return True

    def tick(self, now_mono: float) -> dict:
        """A ``tick`` message: a fresh token remembered as sent now (contract section 4)."""
        self._expire(now_mono)
        state_seq, token = self.ticks.issue(now_mono)
        return {"t": "tick", "session_epoch": self.session_epoch, "state_seq": state_seq, "token": token}

    # --- the cycle (B3): observe, handle, mission_context, the mission's tick, resolve, step ----------------------
    def observe(self, now_mono: float, feedback: Feedback | None) -> None:
        """First in the cycle: this cycle's feedback, the stop detector (once a cycle), the expiries, the latch and
        the stop failure -- so every transition this cycle judges uses this cycle's stop confirmation."""
        self._expire(now_mono)
        self._check_deadline(now_mono)
        fresh = _valid_feedback(feedback, now_mono, self.config.feedback_max_age_s)
        external = self.config.external_stop and self.stop_evidence is not None
        if external:
            ev_fresh, ev_standing = self.stop_evidence(now_mono)
            fresh = bool(fresh and ev_fresh)  # the loop's unique samples decide freshness too
        unmeasured = (not fresh and not external and self.config.speed_unmeasured_ok
                      and _unmeasured_feedback(feedback, now_mono, self.config.feedback_max_age_s))
        self.speed_unmeasured = unmeasured
        self.feedback_ok = fresh or unmeasured
        self.lift_m = _finite(getattr(feedback, "lift_m", None)) if self.feedback_ok else None
        if fresh:
            samples = self._recent_speeds + [(now_mono, float(feedback.rear_axle_speed_mps))]
            # keep the newest sample at or before the window's start (its speed covers the start) and every later one
            cut = now_mono - STILL_WINDOW_S
            first = max((k for k, (s, _) in enumerate(samples) if s <= cut), default=0)
            self._recent_speeds = samples[first:]
        else:
            self._recent_speeds = []
        self.steering_rad = _finite(getattr(feedback, "steering_rad", None)) if self.feedback_ok else None
        if unmeasured:
            # plan 2.3: nothing to judge a stand on; a returning measurement starts the stop history anew
            self._creep_m = math.inf
            self.detector = StopDetector(tick_s=self.config.tick_s)
            self.stop_confirmed = False
        elif fresh:
            if external:
                self.stop_confirmed = bool(ev_standing)  # unique samples, outputs settled: the loop's (design 2.1)
            else:
                self.stop_confirmed = self.detector.update(commanded_speed=self.last_applied,
                                                           speed=float(feedback.rear_axle_speed_mps),
                                                           yaw_rate=float(feedback.yaw_rate_radps))
            self._update_creep(_odom_xy(feedback))
        else:
            self._creep_m = math.inf  # what moved now is not measured (an odometry position may still tell later)
            # A gap breaks the detector's history: standing must be seen again from fresh measurements (Codex
            # M-b2 P1 -- the zero-command count ran on across the gap and released the latch 8 ms after it).
            self.detector = StopDetector(tick_s=self.config.tick_s)
            self.stop_confirmed = False
            if self.mode == "TELEOP" and self.preempt_latch is None:
                self._disarm(now_mono, "no_feedback")
                self.preempt_latch = "no_feedback"
                self._boundary(now_mono, "no_feedback")  # a safety preempt is a control boundary (B2)
        waived = self.stand_waiver()
        if self.preempt_latch is not None and (self.stop_confirmed or waived is not None):
            # Still in a lower-only state the latch goes too (Codex re-review P2): the lowering must stay in reach;
            # the drive then waits for a confirmed stand as after an unconfirmed entry.
            self.events.append({"t": now_mono, "event": "latch_released", "reason": self.preempt_latch,
                                **({} if self.stop_confirmed else {"stand_waiver": waived})})
            self.preempt_latch = None
            if not self.stop_confirmed and self.mode == "TELEOP" and waived == "lower_only":
                self._stand_unconfirmed = True
                self.events.append({"t": now_mono, "event": "stand_unconfirmed", "reason": "latch_lower_only"})
        must_stand = self.mode in ("PAUSED", "STOPPED") or self.preempt_latch is not None
        # A still truck in a lower-only state is not a stop that failed (Codex review of 8f4a799 P2): faulting it
        # would lock out the lowering that ends the rocking.
        if must_stand and not self.stop_confirmed and not unmeasured:
            if self.stopping_since is None:
                self.stopping_since = now_mono
            elif (now_mono - self.stopping_since >= self.config.not_stopped_s and self.mode != "STOPPED"
                  and waived is None):  # the time counts on while waived; the fault waits for the waiver to end
                if self.unpowered is not None and self.unpowered(now_mono):
                    if not self._pushed:
                        self._pushed = True
                        self.events.append({"t": now_mono, "event": "moved_unpowered", "since": self.stopping_since})
                else:
                    self.stop(now_mono, "not_stopped")  # a fault: the stop did not happen (B5)
        else:
            self.stopping_since, self._pushed = None, False

    def mission_stop_kind(self) -> str:
        """The stop the mission is given (B5 table, third column): it runs only in AUTO."""
        if self.mode == "STOPPED" or self.preempt_latch is not None:
            return "preempt"
        if self.mode == "AUTO":
            return "none"
        return "controlled"

    def mission_context(self, now_mono: float) -> str:
        """After the messages: queue the mission requests still valid (a boundary since they arrived refuses them
        stale_control) and return the stop kind to give the mission. ``none`` replaces ``controlled`` only when a
        queued submit or resume can be taken by the lifecycle as it stands (B5)."""
        if self.before_context is not None:
            self.before_context(now_mono)
        status = self.mission.status if self.mission is not None else "idle"
        self.provisional_auto = False
        self._context_gen = self.control_gen
        self._cycle_mono = now_mono
        if self.config.request_tokens or self.config.real_requests:
            # once a cycle; bounded by the ledger's own limits (D7); the real requests always use it (5c-1 r2 P2-4)
            self.ledger.purge(now_mono)
        if self.mission is not None:
            # The hold follows the cycle's final mode, once, in the mission's own time (Codex M-b review P2/P2:
            # queuing at each transition replayed TELEOP-then-STOP in the wrong order and the vehicle clock).
            if self.mode == "TELEOP" and status in ("accepted", "preparing", "running", "paused", "resuming"):
                self.mission.queue(HoldOn())
            elif self.mode != "TELEOP" and status == "held":
                self.mission.queue(HoldOff())
                status = "paused"  # what the lifecycle will be when the same tick's resume is judged (P2)
        for p in self.pending:
            if p["queued"]:
                continue
            if self.session_request is not None:  # the session closes: nothing more is started
                self._settle(p, self._reply(p["kind"], p["request_id"], "session_ending"))
                continue
            if p["control_gen"] != self.control_gen:
                self._settle(p, self._reply(p["kind"], p["request_id"], "stale_control"))
                continue
            command = p["command"]
            if self.mode == "PAUSED" and self.preempt_latch is None and (
                    (command.kind == "submit" and (status == "idle" or status in FINAL))
                    or (command.kind == "resume" and status == "paused")):
                self.provisional_auto = True
            self.mission.queue(command)
            p["queued"] = True
        self.pending = [p for p in self.pending if not p.get("settled")]
        stop_kind = self.mission_stop_kind()
        return "none" if self.provisional_auto and stop_kind == "controlled" else stop_kind

    def resolve(self, now_mono: float, records: list[dict]) -> list[dict]:
        """After the mission's tick: answer the queued requests from the lifecycle's records, then keep AUTO only
        while the mission is in a state AUTO stays in (its state after the tick -- a resume accepted at the tick's
        start can be refused by the same tick's checks). Returns the replies made."""
        self._cycle_mono = now_mono
        by_id = {r.get("request_id"): r for r in records if r.get("request_id") is not None}
        took_auto = False
        for p in self.pending:
            if p.get("settled"):
                continue  # 6a impl round 1 P2-3: answered already (a begin that raised before it dropped them)
            rec = by_id.get(p["request_id"])
            if rec is None:
                reply = self._reply(p["kind"], p["request_id"], "invalid")
            elif rec["accepted"]:
                reply = self._reply(p["kind"], p["request_id"], mission_id=rec.get("mission_id"))
                took_auto |= p["kind"] in ("mission_submit", "mission_resume")
            else:
                reply = self._reply(p["kind"], p["request_id"], rec["reason"])
                if rec.get("detail") is not None:  # the lifecycle's detail goes with it (a re-pick's blockers)
                    reply["detail"] = rec["detail"]
            self._settle(p, reply)
        self.pending = []
        status = self.mission.status if self.mission is not None else "idle"
        if (took_auto and self.provisional_auto and status in AUTO_STATUSES and self.mode == "PAUSED"
                and self.control_gen == self._context_gen):
            # Only with no boundary since mission_context: a STOP at a physics step inside the mission's tick
            # (the gate) is not undone by the submit it overtook (Codex M-c round 2 P1).
            if self.start_block is not None:  # unreachable past the two refusals; a new path ends the session here
                raise RuntimeError(f"AUTO entry with an operator_placed start: {self.start_block}")
            gate = self._gate()
            if gate is not None:  # the same expression as the request check and the Context (6.1, 2)
                raise RuntimeError(f"AUTO entry with the start gate closed: {gate}")
            self._set_mode("AUTO", now_mono, "mission")
        elif self.mode == "AUTO" and status not in AUTO_STATUSES:
            last = self.mission.log[-1] if self.mission is not None and self.mission.log else {}
            self._set_mode("PAUSED", now_mono, f"mission:{last.get('reason') or status}")
        self.provisional_auto = False
        replies, self.outbox = self.outbox, []
        return replies

    def settle_deferred(self, key, answer: str | None = None, **fields) -> int:
        """P4b-2b-3: every request waiting on ``key`` answered (sent with the next resolve's replies); how many.
        ``answer`` is the reason (None: done) -- its own name, so the console's reason scan follows it to the loop."""
        waiting = self.deferred.pop(key, [])
        for p in waiting:
            reply = self._reply(p["kind"], p["request_id"], answer)
            reply.update(fields)
            self._settle(p, reply)
        return len(waiting)

    def _settle(self, p: dict, reply: dict) -> None:
        p["settled"] = True
        if p.get("internal"):  # the loop's own (c-relook): no client, no ledger
            self.internal_replies.append(reply)
            return
        if p.get("ledger_key") is not None:  # confirmed where it was admitted, whatever connection is current now
            self.ledger.put(*p["ledger_key"], reply, self._cycle_mono)
        else:
            self.requests.put(p["client_id"], p["request_id"], reply)
        self.outbox.append(dict(reply, client_id=p["client_id"], conn_id=p.get("conn_id")))

    def step(self, now_mono: float, safety: dict | None, candidate: tuple[float, float],
             drive: dict | None = None) -> Output:
        """The output (B11): the policy, the source and the speed. ``candidate`` is the core's (speed, curvature);
        ``drive`` what the teleoperated chain needs this cycle -- ``measured_mps``, ``measured_kappa``,
        ``steering_error_rad`` and ``permit(curvatures, direction, check_speed)`` (B8). Without it TELEOP is 0."""
        self.last_safety = safety
        self._expire(now_mono)
        self._check_deadline(now_mono)  # the mission's tick may have run long since observe (Codex M-c P1)
        policy = self._policy(safety)
        speed, curvature, permit = 0.0, float(candidate[1]), None
        if self.mode == "STOPPED" or self.preempt_latch is not None:
            source, stop_kind = "zero", "preempt"
        elif self.mode == "AUTO":
            source, stop_kind = "auto", "none"
            speed = float(candidate[0])
        elif self.mode == "PAUSED":
            # The core's paused tick brakes on its slew; never faster than what was applied (B11).
            source, stop_kind = "core_stop", "controlled"
            speed = max(-abs(self.last_applied), min(abs(self.last_applied), float(candidate[0])))
        else:  # TELEOP
            source, stop_kind = "teleop", "none"
            curvature = self.drive.kappa
            if drive is not None and self._drive_fresh:
                self.drive.kappa = float(drive["measured_kappa"])  # the operator starts from the steering as it is
                self._drive_fresh = False
            if drive is not None:
                speed, curvature, permit = self.drive.step(
                    self.teleop, armed=self.armed, drive_allowed=policy.drive_allowed, loaded=policy.loaded,
                    preempt=False, last_applied_mps=self.last_applied, measured_mps=drive["measured_mps"],
                    measured_kappa=drive["measured_kappa"], steering_error_rad=drive["steering_error_rad"],
                    permit=drive["permit"], mode=policy.drive_mode, steering_rad=self.steering_rad,
                    creep_floor_mps=float(drive.get("creep_floor_mps") or 0.0))
        # Plan D14: the manual lift -- TELEOP owns the target; leaving it hands the last one over once.
        lift_target = self.lift.step(
            self.mode == "TELEOP" and self.preempt_latch is None, self.teleop, armed=self.armed,
            dirs=policy.lift_dirs, measured=self.lift_m,
            start_from=None if drive is None else drive.get("lift_command_m"),
            loaded=bool(((safety or {}).get("load") or {}).get("loaded")))
        if self._stand_unconfirmed and speed != 0.0:
            self._stand_unconfirmed = False  # the first wheel speed, given on a confirmed tick (_policy)
        self.last_applied = speed
        return Output(self.mode, stop_kind, source, speed, curvature, policy, self.control_gen, self.armed,
                      self.preempt_latch, permit, lift_target)

    def _policy(self, safety) -> Policy:
        policy = teleop_policy(safety, feedback_ok=self.feedback_ok, standing=self.stop_confirmed,
                               lift_m=self.lift_m, steering_rad=self.steering_rad, still=self._still_enough(),
                               pose=self._pose_view())
        if self._stand_unconfirmed and policy.drive_allowed and not self.stop_confirmed:
            # Entered unconfirmed: the drive opens only on a tick the detector confirms the stand (main 2026-10-19);
            # the waiver ends at the first wheel speed (step), not at a confirmed tick that gave none (Codex).
            return Policy(False, reason="stand_unconfirmed", loaded=policy.loaded, lift_dirs=policy.lift_dirs,
                          lift_allowed=policy.lift_allowed, drive_mode=policy.drive_mode)
        if policy.teleop_allowed and not self.pacing_ok:
            # M-c: no real time, no hands on -- the lift too (plan D14).
            return Policy(False, False, "pacing", loaded=policy.loaded)
        return policy

    # --- mode and mission requests (B5) --------------------------------------------------------------------------
    def _update_creep(self, xy) -> None:
        """The net travel since the last confirmed stand (main 2026-10-19): the odometry positions' distance when
        both ends have one -- a feedback gap's travel included -- else the integrated speeds, unknown (inf) across a
        gap longer than the feedback age limit (rocking and creep cannot be told apart there)."""
        if self.stop_confirmed:
            self._creep_m, self._stand_xy = 0.0, xy
            return
        if self._stand_xy is not None:
            # Measured from positions: a distance, no sign -- a speed integral cannot go on from it (Codex round 5:
            # a reverse after the positions stopped shrank the creep), so without a position now it is unknown. An
            # odometry frame re-initialised under the same arbiter would need its stand position reset with it.
            self._creep_m = (math.inf if xy is None
                             else math.hypot(xy[0] - self._stand_xy[0], xy[1] - self._stand_xy[1]))
            return
        samples = self._recent_speeds
        dt = samples[-1][0] - samples[-2][0] if len(samples) >= 2 else 0.0
        self._creep_m = math.inf if dt > self.config.feedback_max_age_s else self._creep_m + dt * samples[-1][1]

    def _still_enough(self) -> bool:
        """Main 2026-10-19: the truck is not rolling -- its speed now at most STILL_SPEED_MPS and its net travel over
        the last second (each measured speed held back to the sample before it) at most STILL_TRAVEL_M, measured
        over the whole second without a gap longer than the feedback age limit (Codex review of 8f4a799 P2)."""
        samples = self._recent_speeds
        if len(samples) < 2:
            return False
        start = samples[-1][0] - STILL_WINDOW_S
        if samples[0][0] > start or abs(samples[-1][1]) > STILL_SPEED_MPS:
            return False
        pairs = list(zip(samples, samples[1:]))
        if any(t1 - t0 > self.config.feedback_max_age_s for (t0, _), (t1, _) in pairs):
            return False
        travel = sum(v1 * (t1 - max(t0, start)) for (t0, _), (t1, v1) in pairs if t1 > start)
        return abs(travel) <= STILL_TRAVEL_M

    def stand_waiver(self) -> str | None:
        """``lower_only`` when a request that waits for a confirmed stand (TELEOP entry, rearm) is taken without one:
        the policy only lowers (no wheel speed), the truck is still and the stop detector has not confirmed (main
        session 2026-10-19). The state carries it so the console can offer the entry. ``speed_unmeasured`` (teleop
        degraded parts, plan 2.3): the speed is not measured, so no stand can be confirmed at all."""
        if self.speed_unmeasured and self.feedback_ok:
            return "speed_unmeasured"
        if not self.feedback_ok or self.stop_confirmed or not self._still_enough():
            return None
        if abs(self._creep_m) > STILL_CREEP_M:
            return None  # a slow creep passes every second's bound (Codex re-review P2)
        policy = self._policy(self.last_safety)
        return "lower_only" if not policy.drive_allowed and policy.lift_dirs == frozenset({-1}) else None

    def _needs_stand(self, kind: str, request_id) -> dict | None:
        if not self.feedback_ok:
            return self._reply(kind, request_id, "no_feedback:rear_axle_speed")
        if not self.stop_confirmed:
            return self._reply(kind, request_id, "not_stopped")
        return None

    def _near_active(self) -> bool:
        return bool(((self.last_safety or {}).get("near") or {}).get("active"))

    def release_stop(self, now_mono: float, reason: str) -> bool:
        """The bench console (plan 2026-11-27 3.1): once the tool has confirmed a bench stop on the board itself (no
        stop detector runs there), STOPPED -> PAUSED with one boundary, so the screen does not stay STOPPED. Only with
        ``bench_requests``; True when it moved."""
        if not self.config.bench_requests or self.mode != "STOPPED":
            return False
        self._set_mode("PAUSED", now_mono, reason)
        return True

    def _on_rearm(self, client_id, request_id, msg, now_mono):
        if self.mode != "STOPPED":
            return self._reply("rearm", request_id, "invalid")
        if self.rearm_refusal is not None:
            why = self.rearm_refusal(now_mono)  # the real truck's conditions, before the ACK and the mode change
            if why is not None:  # one reason on the screen, the real truck's condition in the detail
                return self._reply("rearm", request_id, "real_rearm_refused", detail=str(why))
        waived = self.stand_waiver()
        refused = None if waived else self._needs_stand("rearm", request_id)
        if refused is not None:
            return refused
        self._set_mode("PAUSED", now_mono, "rearm")
        if self.on_rearmed is not None:
            self.on_rearmed(now_mono, self.control_gen)
        if waived == "speed_unmeasured":
            self.events.append({"t": now_mono, "event": "stand_unmeasured", "reason": "rearm"})
        elif waived:
            self.events.append({"t": now_mono, "event": "stand_unconfirmed", "reason": "rearm_lower_only"})
        return self._reply("rearm", request_id, control_gen=self.control_gen)

    def _to_paused(self, kind, request_id, now_mono):
        if self.mode == "STOPPED":
            return self._reply(kind, request_id, "stopped_locked")
        if self.mode == "AUTO" and self._near_active():
            return self._reply(kind, request_id, "near_tracking_active")
        self._set_mode("PAUSED", now_mono, kind)
        return self._reply(kind, request_id, control_gen=self.control_gen)

    def _on_mode_request(self, client_id, request_id, msg, now_mono):
        to = msg.get("to")
        if to == "PAUSED":
            return self._to_paused("mode_request", request_id, now_mono)
        if to != "TELEOP":
            return self._reply("mode_request", request_id, "invalid")
        if self.mode == "STOPPED":
            return self._reply("mode_request", request_id, "stopped_locked")
        if self.mode != "PAUSED":
            return self._reply("mode_request", request_id, "invalid")  # no AUTO -> TELEOP: PAUSED first
        policy = self._policy(self.last_safety)
        waived = self.stand_waiver()
        unconfirmed = waived is not None
        refused = None if unconfirmed else self._needs_stand("mode_request", request_id)
        if refused is not None:
            return refused
        if not policy.teleop_allowed:
            return self._reply("mode_request", request_id, "state_forbids_teleop", detail=policy.reason)
        self._set_mode("TELEOP", now_mono, "mode_request")  # the hold follows in mission_context
        if waived == "speed_unmeasured":
            # plan 2.3: no measured speed (DEGRADE) -- entered without the lower-only drive hold
            self.events.append({"t": now_mono, "event": "stand_unmeasured", "reason": "mode_request"})
        elif unconfirmed:
            # Main 2026-10-19: lower only (the drive refused, its command held at 0), the truck still enough but not
            # confirmed standing; the drive waits for the stop detector's confirmation (in _policy).
            self._stand_unconfirmed = True
            self.events.append({"t": now_mono, "event": "stand_unconfirmed", "reason": "lower_only"})
        return self._reply("mode_request", request_id, control_gen=self.control_gen)

    def _mission_request(self, client_id, request_id, kind, command):
        if self.mission is None:
            return self._reply(kind, request_id, "unsupported")
        if any(p["request_id"] == request_id and not p.get("settled") for p in self.pending):
            # real HIL 6a design 5: resolve answers by request id, so a second unsettled request with the same id
            # (another seq) would take the first one's result -- refused before it is queued
            return self._reply(kind, request_id, "duplicate_request")
        self.pending.append({"client_id": client_id, "conn_id": self._handling_conn, "request_id": request_id,
                             "kind": kind, "command": command, "control_gen": self.control_gen, "queued": False,
                             "ledger_key": self._ledger_key})  # its result goes where it was admitted (D7)
        return None  # answered by resolve, this cycle

    def _on_mission_submit(self, client_id, request_id, msg, now_mono):
        if self.mode != "PAUSED":
            return self._reply("mission_submit", request_id, "stopped_locked" if self.mode == "STOPPED" else "invalid")
        refused = self._needs_stand("mission_submit", request_id)
        if refused is not None:
            return refused
        if self.submit_admit is not None:
            admit = self.submit_admit(msg)
            if admit is not None:
                return self._reply("mission_submit", request_id, admit)
        return self._mission_request(client_id, request_id, "mission_submit", Submit(
            msg.get("pallet_id"), msg.get("destination_id"), msg.get("targets_revision"), request_id=request_id,
            register_serial=msg.get("register_serial")))  # 10b plan 3.4: the registration the console showed

    def _on_mission_resume(self, client_id, request_id, msg, now_mono):
        waiting = self.mode == "AUTO" and self.operator_wait is not None
        if self.mode != "PAUSED" and not waiting:
            return self._reply("mission_resume", request_id, "stopped_locked" if self.mode == "STOPPED" else "invalid")
        if self.mission is not None and msg.get("mission_id") != self.mission.mission_id:
            return self._reply("mission_resume", request_id, "unknown_mission")
        if waiting:
            mine = (round(self.operator_wait.since * 1e9),)
            if msg.get("wait_id") not in (mine if self.operator_wait.reason == "moved_in_silence" else (None, *mine)):
                return self._reply("mission_resume", request_id, "stale_wait")  # pressed for the wait before this one
            # the mission never paused: the real loop goes on once the truck stands and its evidence is newer than
            # the loss, so one press is enough
            self.operator_wait = replace(self.operator_wait, resume=True)
            return self._reply("mission_resume", request_id)
        refused = self._needs_stand("mission_resume", request_id)
        if refused is not None:
            return refused
        return self._mission_request(client_id, request_id, "mission_resume", Resume(request_id=request_id))

    def _on_mission_pause(self, client_id, request_id, msg, now_mono):
        if self.mode != "AUTO":
            return self._reply("mission_pause", request_id, "stopped_locked" if self.mode == "STOPPED" else "invalid")
        if self.mission is not None and msg.get("mission_id") != self.mission.mission_id:
            return self._reply("mission_pause", request_id, "unknown_mission")
        return self._to_paused("mission_pause", request_id, now_mono)

    def _on_mission_cancel(self, client_id, request_id, msg, now_mono):
        if self.mode not in ("PAUSED", "AUTO"):
            return self._reply("mission_cancel", request_id, "stopped_locked" if self.mode == "STOPPED" else "invalid")
        return self._mission_request(client_id, request_id, "mission_cancel",
                                     Cancel(msg.get("mission_id"), request_id=request_id))


def _client(value) -> dict | None:
    """The console's report of its own page in a teleop (R2-3 (b)): kept for the record, cleaned field by field --
    a wrong type reads as None, unknown fields are dropped. Never used for a decision."""
    if not isinstance(value, dict):
        return None
    vis = value.get("vis")
    focus = value.get("focus")
    gap = value.get("gap_ms")
    ok_gap = isinstance(gap, (int, float)) and not isinstance(gap, bool) and math.isfinite(gap) and 0 <= gap <= 1e6
    return {"vis": vis if vis in ("visible", "hidden") else None,
            "focus": focus if isinstance(focus, bool) else None,
            "gap_ms": float(gap) if ok_gap else None}


def _ratio(value) -> float:
    """A -1..1 ratio; anything else is 0 (never a larger command)."""
    try:
        v = float(value)
    except (TypeError, ValueError):
        return 0.0
    return max(-1.0, min(1.0, v)) if v == v else 0.0


STILL_WINDOW_S = 1.0  # main 2026-10-19: the lower-only entry's stillness is judged over the last second
STILL_SPEED_MPS = 0.10  # ... no faster than this now
STILL_TRAVEL_M = 0.02  # ... and no further than this over the window (the net, integrated speed)
STILL_CREEP_M = 0.05  # ... nor this far, net, since the last confirmed stand (Codex re-review: a creep is no rocking)


def _odom_xy(feedback) -> tuple[float, float] | None:
    xy = getattr(feedback, "odom_xy", None)
    if xy is None:
        return None
    try:
        x, y = float(xy[0]), float(xy[1])
    except (TypeError, ValueError, IndexError):
        return None
    return (x, y) if math.isfinite(x) and math.isfinite(y) else None


def _finite(value) -> float | None:
    return float(value) if isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value) \
        else None


def _valid_feedback(feedback, now_mono: float, max_age_s: float) -> bool:
    """Measured, finite and from the recent past (not the future): anything else is no feedback (NaN is unknown)."""
    if feedback is None or feedback.rear_axle_speed_mps is None:
        return False
    values = (feedback.stamp_mono, feedback.rear_axle_speed_mps, feedback.yaw_rate_radps)
    if not all(isinstance(v, (int, float)) and math.isfinite(v) for v in values):
        return False
    return 0.0 <= now_mono - feedback.stamp_mono <= max_age_s


def _unmeasured_feedback(feedback, now_mono: float, max_age_s: float) -> bool:
    """Plan 2.3: a fresh sample that says its speed is not measured (finite stamp and yaw rate, recent past)."""
    if feedback is None or getattr(feedback, "speed_measured", True) or feedback.rear_axle_speed_mps is not None:
        return False
    values = (feedback.stamp_mono, feedback.yaw_rate_radps)
    if not all(isinstance(v, (int, float)) and math.isfinite(v) for v in values):
        return False
    return 0.0 <= now_mono - feedback.stamp_mono <= max_age_s


def _real_payload_ok(kind: str, msg: dict) -> bool:
    """5c-1 (real safety wiring design 5): the real requests' own fields."""
    def is_int(v):
        return isinstance(v, int) and not isinstance(v, bool)

    if kind == "pallet_register":
        # 10b plan 3.2: the form is told by which key is there -- A has ``pose`` alone, B/C ``candidate_id`` alone (a
        # string the worker made); both keys (one null too) or neither is invalid
        if not (isinstance(msg.get("pallet_id"), str) and msg["pallet_id"]):
            return False
        if ("pose" in msg) == ("candidate_id" in msg):
            return False
        if "candidate_id" in msg:
            return isinstance(msg["candidate_id"], str) and bool(msg["candidate_id"])
        pose = msg.get("pose")
        try:
            return (isinstance(msg.get("pallet_id"), str) and bool(msg["pallet_id"]) and isinstance(pose, list)
                    and len(pose) == 3 and all(isinstance(v, (int, float)) and not isinstance(v, bool)
                                               and math.isfinite(v) for v in pose))
        except OverflowError:
            return False  # an integer too large for a float is not a pose (5c-1 r2 P3-2)
    if kind == "place" and "forks" in msg:  # plan 2026-12-17-register-on-forks: the pallet on the forks, its pose the truck's
        depth = msg["forks"].get("depth_m") if isinstance(msg["forks"], dict) else None
        return (msg.get("item") == "pallet" and "pose" not in msg and "gaps" not in msg
                and isinstance(msg.get("id"), str) and bool(msg["id"])
                and all(isinstance(msg[k], str) and bool(msg[k]) for k in ("kind", "support") if k in msg)
                and isinstance(depth, (int, float)) and not isinstance(depth, bool) and 0.0 < depth <= 1.0)
    if kind == "place" and "gaps" in msg:  # plan 2026-12-17-gap-correction: the side gaps taped before the pockets
        g = msg["gaps"] if isinstance(msg["gaps"], dict) else {}
        num = {k: v for k, v in g.items() if isinstance(v, (int, float)) and not isinstance(v, bool)}
        return (msg.get("item") == "pallet" and "pose" not in msg and isinstance(msg.get("id"), str) and bool(msg["id"])
                and all(isinstance(msg[k], str) and bool(msg[k]) for k in ("kind", "support") if k in msg)
                and set(num) == set(g) and set(g) in ({"left_m", "right_m"}, {"left_m", "right_m", "face_left_m", "face_right_m"})
                and all(abs(g[k]) <= 0.3 for k in ("left_m", "right_m"))
                and all(0.0 < g[k] <= 1.0 for k in ("face_left_m", "face_right_m") if k in g))
    if kind == "place":  # map placement plan 4: ``pose`` null takes the item off the map
        pose, size = msg.get("pose", False), msg.get("support_m", [1.0, 1.0])
        if msg.get("item") == "support" and (pose is not None or "surface_m" in msg or "support_m" in msg):
            return False  # a support an earlier job left there: taken off the map, nothing else
        return (msg.get("item") in ("pallet", "drop", "support") and isinstance(msg.get("id"), str) and bool(msg["id"])
                and all(isinstance(msg[k], str) and bool(msg[k]) for k in ("kind", "support") if k in msg)
                and ("surface_m" not in msg or (  # D9: what the pallet stands on, m above the floor
                    isinstance(msg["surface_m"], (int, float)) and not isinstance(msg["surface_m"], bool)
                    and 0.0 <= msg["surface_m"] < 100.0))
                and isinstance(size, list) and len(size) == 2 and all(  # raised drop 2: the support's depth and width (m)
                    isinstance(v, (int, float)) and not isinstance(v, bool) and 0.1 <= v <= 3.0 for v in size)
                and (pose is None or (isinstance(pose, list) and len(pose) == 3 and all(
                    isinstance(v, (int, float)) and not isinstance(v, bool) and abs(v) < 1e6 for v in pose))))
    if kind == "operator_start":
        return True  # the session epoch is checked with the generations
    if kind == "operator_answer":
        return (isinstance(msg.get("kind"), str) and is_int(msg.get("serial"))
                and msg.get("verdict") in ("confirm", "reject",
                                           "lift_down", "lift_up"))  # raised drop 4: a step, the question asked again
    if kind == "check_bypass":
        return isinstance(msg.get("check"), str) and isinstance(msg.get("on"), bool)
    if kind == "recovery":
        return is_int(msg.get("recovery_id")) and msg.get("action") == "done"
    if kind in ("relocalize_confirm", "relocalize_declare"):
        return is_int(msg.get("generation"))  # 5c-2 (design 6, 5)
    if kind == "start_place":
        pose = msg.get("pose")
        try:
            return (isinstance(msg.get("id"), str) and isinstance(pose, list) and len(pose) == 3
                    and all(isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) for v in pose))
        except OverflowError:
            return False
    if kind == "recognize":  # 10b plan 3.1
        return msg.get("stage") in ("B", "C") and isinstance(msg.get("pallet_id"), str) and bool(msg["pallet_id"])
    return False
