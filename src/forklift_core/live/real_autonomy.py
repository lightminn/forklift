"""The real truck's autonomy executor parts (docs/design/2026-11-19-real-assembly.md, 4b): the AUTO permit state the
final DRIVE and the watches read. No device is opened here; the 50 Hz loop that drives it is 4c.

States (design 7): OFF -> ARMING -> READY -> DRIVING, the S10 control stop STOP_PENDING -> DISARMING, and LATCHED; REARMING
once the board let go by itself for want of commands (user 2026-12-24): the mission stands and ARMING follows by itself.
The AUTO request is one new mission submit; the MCU ARM is asked once, after the core adopted the plan. Every latch
runs the same order: unsent candidates dropped, DISARM queued and a transmit tried, the arbiter STOPPED, then the
mission collected -- a collection failure cannot undo the first three. A latch is left only where the arbiter really
moves STOPPED -> PAUSED on a rearm the real conditions passed.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

from forklift_core.mcu_link.messages import FaultFlag, Mode, RejectReason, StateFlag

OFF, ARMING, READY, DRIVING, STOP_PENDING, DISARMING, LATCHED, REARMING = (
    "OFF", "ARMING", "READY", "DRIVING", "STOP_PENDING", "DISARMING", "LATCHED", "REARMING")
STOP_ACK_S = 0.100  # the control stop's frame confirmed by a STATE naming its seq within this (design 7, provisional)
STOP_QUEUE_S = 0.040  # and written within this of its queueing (4c design 4 4: the queue dwell)
DISARM_RETRY_S = 0.100  # an unanswered DISARM asked again (4c design 4 7)
DISARM_DEADLINE_S = 0.500  # then the arbiter STOPPED and the DISARM recorded unconfirmed (4c design 4 7)


@dataclass
class PermitEvent:
    t_ns: int
    event: str
    reason: str | None = None
    detail: dict = field(default_factory=dict)


# the operator's own DISARM requests (the console's disarm): never held by the hub's hand-over gate (plan 2026-12-10
# console-hub 3, Codex PR-1a r2 P1)
OPERATOR_DISARMS = frozenset({"console_disarm"})


class AutoPermit:
    """One AUTO permit for the real truck (design 7). ``host``: the ``McuLinkHost``; ``port``: the ``RealPlantPort``.

    Evidence the executor supplies (4c wires it to the transmitter and new STATEs):
    - ``outstanding(now_ns) -> ("settled", t_ns) | ("pending", None) | ("unknown", None)``: every earlier command,
      a zero-wheel lift and a frame still in the transmitter included, settled since ``t_ns`` (4b: until 4c tracks the
      whole transmit path, "unknown" refuses);
    - ``stop_since(now_ns) -> (t_ns, boot_id) | None``: the truck seen standing on new samples since ``t_ns``.
    Callbacks bound once (``bind``): ``transmit()``, ``arbiter_stop(reason)`` -- the arbiter STOPPED, skipping a
    second boundary in the same tick --, ``collect(reason)`` -- the running mission ended and collected."""

    def __init__(self, host, port, *, outstanding, stop_since, stop_ack_s: float = STOP_ACK_S, rng=None) -> None:
        self.host, self.port = host, port
        self.outstanding, self.stop_since = outstanding, stop_since
        self.stop_ack_ns = int(stop_ack_s * 1e9)
        self.state = OFF
        self.reason: str | None = None
        self.events: list[PermitEvent] = []
        self._transmit = self._arbiter_stop = self._collect = None
        self._collected = True  # nothing to collect before a mission runs
        self._stop: dict | None = None  # the control stop: seq, boot/arm generation, written time
        self._disarm_asked_ns: int | None = None
        self._disarm_written_ns: int | None = None  # the newest DISARM's write (the transmitter's ``written``)
        self._disarm_seq: int | None = None  # and its seq: the MCU records it in last_rx_seq when it processed it
        self._disarm_first_ns: int | None = None  # the unanswered DISARM episode's first ask (retries keep it)
        self.lift_estimated = None  # () -> the lift's height comes from the drive time now: its sensor's fault is known
        self.disarm_unconfirmed = False  # past DISARM_DEADLINE_S with no answer: no rearm, no recovery done
        self.last_latch_ns: int | None = None  # #23 C3: the newest latch's first call (every latch cause passes here)
        self._arm_written = False  # the asked ARM went out whole (``written``)
        self.may_rearm = None  # () -> the running mission may stand and arm anew after an authority lost by itself
        self._rearm_to: str | None = None  # the state the authority was lost in; kept until the new ARM is answered
        self.session_started = False
        import random

        self._rng = rng or random.SystemRandom()
        self._session: dict | None = None  # the session check: the two DISARMs' seqs and the boot
        # the console hub's hand-over gate (plan 2026-12-10-console-hub 3; RealLoop.set_handover): the session's first
        # DISARM waits while the board still says ARMED or STOPPING -- a DISARM then could cut the last brake short
        self.handover = None
        self._session_held = False
        self.explicit_disarm = False  # an operator DISARM episode under way: the hand-over hold never applies to it

    def bind(self, *, transmit, arbiter_stop, collect) -> None:
        self._transmit, self._arbiter_stop, self._collect = transmit, arbiter_stop, collect

    # --- what the rest reads ------------------------------------------------------------------------------------
    @property
    def armed(self) -> bool:
        """The watches' input (design 7; the arbiter drops ``armed`` on entering AUTO). After a latch it stays on
        until a DISARMED is seen -- with no STATE at all (a lost link) too: unknown is not disarmed."""
        if self.state in (ARMING, READY, DRIVING, STOP_PENDING, DISARMING):
            return True
        if self.state not in (LATCHED, REARMING):
            return False
        if self._disarm_written_ns is None and self._disarm_asked_ns is not None:
            return True  # the latch's DISARM not written yet
        return not self._disarmed_after_write_any()

    def drive_allowed(self) -> bool:
        """A mission DRIVE may be submitted (and only then)."""
        return self.state in (READY, DRIVING) and self.host.ready

    def _note(self, now_ns: int, event: str, reason: str | None = None, **detail) -> None:
        self.events.append(PermitEvent(int(now_ns), event, reason, detail))

    # --- the session's start (design 13: always from the stopped side) -------------------------------------------
    def start_session(self, now_ns: int) -> None:
        """The executor's first act: a DISARM, whatever the last executor left. ``session_started`` only after the
        session check (Codex 4b round 5, the teleop bridge's): a fresh DISARMED naming exactly the first DISARM's
        seq, then a second DISARM written a random distance of 1024 to 64512 seqs on, answered exactly on the same
        boot -- an earlier executor's late STATEs cannot match both (about 2^-32). Hub-started: held while the
        hand-over gate holds the DISARM (``tick`` starts it then)."""
        hold = None if self.handover is None else self.handover.disarm_hold(now_ns)
        if hold is not None:
            if not self._session_held:
                self._note(now_ns, "session_disarm_held", hold)
            self._session_held = True
            return
        self._session_held = False
        self.port.new_control_generation()
        self._host_disarm(now_ns)
        self._asked_disarm(now_ns)
        self._session = {"stage": "first", "first": None, "boot": None}
        self._try(self._transmit)
        self._note(now_ns, "session_disarm")

    def restart_session(self, now_ns: int) -> None:
        """An MCU reboot under this executor (real safety wiring 5a, Codex impl round 2 P2-4): the new boot's session
        check from the start -- no ARM until it passes; the caller restarts the delay bound's check with it."""
        if self.state not in (OFF, LATCHED):
            raise RuntimeError(f"restart_session in {self.state}")
        self.session_started = False
        self.start_session(now_ns)

    # --- arming ---------------------------------------------------------------------------------------------------
    def adopted(self, now_ns: int, *, pre_arm_refusal: str | None) -> bool:
        """The core adopted the submitted mission's plan and the caller checked the lease and generation again: the
        control generation moves, the queue goes, and the MCU ARM is asked once. ``pre_arm_refusal``: the pre-ARM
        checks' first failure (design 6). Returns whether the ARM was asked; a refusal latches (the full order)."""
        self._collected = False  # a mission runs from here: any latch collects it, once
        if not self.session_started:
            pre_arm_refusal = pre_arm_refusal or "session_not_started"
        if self.state != OFF:
            self.latch(now_ns, f"adopted_in_{self.state.lower()}")
            return False
        if pre_arm_refusal is not None:
            self.latch(now_ns, f"pre_arm:{pre_arm_refusal}")
            return False
        self.port.new_control_generation()
        blocked = self.host.request_arm(now_ns)
        if blocked is not None:
            self.latch(now_ns, f"arm_blocked:{getattr(blocked, 'reason', blocked)}")
            return False
        self.state, self._arm_written = ARMING, False
        self._note(now_ns, "arm_requested")
        return True

    @property
    def arm_written(self) -> bool:
        """This adoption's ARM went out whole (row 10)."""
        return self._arm_written

    def hold_mission(self) -> None:
        """A mission whose start is tried again before its ARM: this permit's to collect at any latch, as from
        ``adopted`` on."""
        if self.state == OFF:
            self._collected = False

    @property
    def rearming(self) -> bool:
        """The board let go by itself and the mission waits for the new ARM, or for its answer."""
        return self._rearm_to is not None

    def let_go(self, now_ns: int, reason: str) -> None:
        """The board stopped for want of commands, or is about to: the same DISARM as a latch's, but the arbiter and the
        mission stay (user 2026-12-24)."""
        self._rearm_to = self._rearm_to or self.state
        self.state, self._stop = REARMING, None
        self._stop_decided(reason)
        self._note(now_ns, "let_go", reason)
        self.port.new_control_generation()
        self._host_disarm(now_ns)
        self._asked_disarm(now_ns, reason)
        self._try(self._transmit)

    def rearm(self, now_ns: int) -> str | None:
        """The new ARM asked, or why the host does not take it now."""
        self.port.new_control_generation()
        blocked = self.host.request_arm(now_ns)
        if blocked is not None:
            return str(getattr(blocked, "reason", blocked))
        self.state, self._arm_written = ARMING, False
        self._note(now_ns, "rearm_asked")
        return None

    @property
    def lost_in(self) -> str | None:
        """The state the authority was lost in, while ``rearming``."""
        return self._rearm_to

    def back_to_start(self, now_ns: int) -> None:
        """Let go before the first move, and the board disarmed since (``rearm_refusal``): the mission starts again from
        its first ARM, every start check with it. It stays this permit's to collect."""
        if self.state == REARMING:
            self.state, self._rearm_to = OFF, None
            self._note(now_ns, "back_to_start")

    def withdraw_arm(self, now_ns: int, reason: str) -> bool:
        """The asked ARM is taken back before any of its bytes went out (plan 2026-12-17-start-retry): the caller
        dropped the host's exchange, the MCU never heard of it, so nothing is to be disarmed and the permit is off. The
        mission stays this permit's to collect at any latch. False, and nothing changes, when the ARM was written or is
        not being asked."""
        if self.state != ARMING or self._arm_written:
            return False
        self.state = OFF
        self._note(now_ns, "arm_withdrawn", reason)
        return True

    def drove(self, now_ns: int) -> None:
        """The first mission DRIVE went into the queue."""
        if self.state == READY:
            self.state = DRIVING
            self._note(now_ns, "driving")

    def mission_ended(self, now_ns: int, reason: str) -> None:
        """Any mission end other than S10's control stop (cancel, pause -- S10-A stops there --, failure, the first
        frame's wait running out) leaves the MCU authority through the common latch (design 13)."""
        if self.state in (ARMING, READY, DRIVING, REARMING):
            self.latch(now_ns, f"mission_end:{reason}")
        else:
            self._collected = True  # ended without an AUTO authority: nothing left to collect here

    def tick(self, now_ns: int) -> None:
        """Each loop cycle after the host's STATEs and ``host.tick``."""
        host = self.host
        if self._session_held and self.handover.disarm_hold(now_ns) is None:
            self.start_session(now_ns)  # the hand-over's hold ended: the session check starts now
        s, rx = host.state, host.state_rx_ns
        sess = self._session
        if self._disarm_first_ns is not None and self._disarmed_after_write(now_ns):
            self._disarm_first_ns = None  # answered (the episode ends; a later DISARM starts its own)
            self.explicit_disarm = False
            if self.disarm_unconfirmed:
                self.disarm_unconfirmed = False  # a late answer clears the mark (4c design 8)
                self._note(now_ns, "disarm_confirmed_late")
        if not self.session_started and sess is not None and self._disarmed_after_write(now_ns):
            if sess["stage"] == "first":
                sess.update(stage="second", first=self._disarm_seq, boot=s.boot_id)
                host.skip_seq(self._rng.randint(1024, 64512))
                self._host_disarm(now_ns)
                self._asked_disarm(now_ns)
                self._try(self._transmit)
            elif sess["stage"] == "second" and s.boot_id == sess["boot"] \
                    and ((self._disarm_seq - sess["first"]) & 0xFFFF) >= 1024:
                self.session_started = True
                self._session = None
                self._note(now_ns, "session_ready")
        if self.state == ARMING:
            if host.ready:
                self.state, self._rearm_to = self._rearm_to or READY, None
                self._note(now_ns, "ready")
            elif not host.arming and not host.authorized:
                self._lost(now_ns, "arm_failed", True)
        elif self.state in (READY, DRIVING):
            if not host.authorized:
                self._lost(now_ns, "authorization_revoked", True)
        elif self.state == STOP_PENDING:
            self._stop_pending(now_ns, s, rx)
        elif self.state == DISARMING:
            if self._disarmed_after_write(now_ns):
                self.state = LATCHED
                self._note(now_ns, "disarmed")
        self._disarm_retry(now_ns)

    def _lost(self, now_ns: int, reason: str, may: bool) -> None:
        if may and self.may_rearm is not None and self.may_rearm():
            self.let_go(now_ns, reason)
        else:
            self.latch(now_ns, reason)

    def on_state(self, state, rx_ns: int) -> None:
        """Every STATE the host accepted, in order (a batch read at once included): while S10's stop is pending, a
        reject of its boot and arm generation received after it was queued is kept (it DISARMs, whatever a later
        sample says), and the confirmation is taken from the STATE that shows it, not only the batch's last."""
        stop = self._stop
        if self.state != STOP_PENDING or stop is None or rx_ns <= stop["since_ns"] \
                or (state.boot_id, state.arm_gen) != stop["boot_gen"]:
            return
        if state.reject_reason != RejectReason.NONE:
            stop.setdefault("rejected", state.reject_reason.name.lower())
            return
        w = stop["written_ns"]
        if w is not None and rx_ns > w and int(state.last_rx_seq) == stop["seq"] \
                and state.flags & StateFlag.COMMAND_FRESH and rx_ns - w <= self.stop_ack_ns:
            stop.setdefault("confirmed_rx", int(rx_ns))

    def _stop_pending(self, now_ns: int, s, rx) -> None:
        """S10's control stop (4c design 4 3-4), judged conservatively: written within STOP_QUEUE_S of its queueing;
        then a fresh STATE of the same boot and arm generation received after the write -- any reject reason there
        DISARMs at once (seq or not); naming exactly the stop's seq with COMMAND_FRESH within STOP_ACK_S of the write
        confirms it; past that, or the authority gone, DISARM."""
        host, stop = self.host, self._stop
        w = stop["written_ns"]
        # every failure DISARMs at once; the order only names the first that holds
        if stop.get("rejected") is not None:  # any reject since it was queued, before or after its write
            self._disarm(now_ns, f"control_stop_rejected:{stop['rejected']}")
            return
        queue_ns = int(STOP_QUEUE_S * 1e9)
        if w is not None and w - stop["since_ns"] > queue_ns:  # written after its queue dwell: no confirmation counts
            self._disarm(now_ns, "control_stop_late_write")
            return
        if not host.authorized:
            self._disarm(now_ns, "control_stop_unauthorized")
            return
        if w is None:
            if now_ns - stop["since_ns"] > queue_ns:
                self._disarm(now_ns, "control_stop_unwritten")
            return
        if stop.get("confirmed_rx") is not None and host.health(now_ns).fresh:
            self._note(now_ns, "control_stop_confirmed", seq=stop["seq"])
            self._disarm(now_ns, "s10_stopped")
            return
        if now_ns - w > self.stop_ack_ns:
            self._disarm(now_ns, "control_stop_unconfirmed")

    def stop_discarded(self, now_ns: int, seq: int) -> None:
        """The sender dropped a frame before its first byte: S10's stop frame among them DISARMs at once."""
        if self.state == STOP_PENDING and self._stop is not None and (int(seq) & 0xFFFF) == self._stop["seq"]:
            self._disarm(now_ns, "control_stop_discarded")

    def session_pair(self):
        """The session check's two DISARM seqs once the second is written (the delay bound's expected step), or None."""
        sess = self._session
        if sess is None or sess.get("stage") != "second" or self._disarm_seq is None or self._disarm_written_ns is None:
            return None
        return int(sess["first"]), int(self._disarm_seq)

    ANCHOR_DISARM_S = 1.0  # while off: a DISARM this often keeps the delay bound's anchors young (safety design 1.1)

    def anchor_disarm(self, now_ns: int) -> bool:
        """A DISARM for the delay bound's anchors (real safety wiring design 1.1): only with the session started, off or
        latched, no DISARM episode awaited, and not during S10's stop confirmation; one per ANCHOR_DISARM_S. Not an
        episode: no retry, no deadline (an answered or unanswered one changes no state). True when one was asked."""
        if not self.session_started or self.state not in (OFF, LATCHED, REARMING) or self._disarm_first_ns is not None:
            return False
        last = getattr(self, "_anchor_ns", None)
        if last is not None and now_ns - last < int(self.ANCHOR_DISARM_S * 1e9):
            return False
        self._anchor_ns = int(now_ns)
        self._host_disarm(now_ns)
        return True

    def link_reset(self, now_ns: int) -> None:
        """The link was closed and reopened (a stuck write abandoned): an unanswered DISARM is asked again at once on
        the new link -- its episode's first ask, and so its deadline, kept."""
        if self._disarm_first_ns is not None and self._disarm_written_ns is None \
                and not self._disarmed_after_write(now_ns):
            # only a DISARM that never got out whole: one already written keeps its seq awaited (round 5 P2)
            self._host_disarm(now_ns)
            self._asked_disarm(now_ns)
            self._note(now_ns, "disarm_relink")

    def _asked_disarm(self, now_ns: int, reason: str | None = None) -> None:
        """A DISARM was just queued: its write and seq are awaited afresh; the episode's first ask is kept. With a
        stop's ``reason``: the seq of the DISARM that stop queued or reused is noted (6a-2b round 7: the record ties a
        stop decision to its own DISARM)."""
        if reason is not None:
            seq_ = getattr(self.host, "queued_disarm_seq", lambda: None)()
            self._note(now_ns, "disarm_asked", reason, seq=seq_)
        self._disarm_asked_ns, self._disarm_written_ns, self._disarm_seq = int(now_ns), None, None
        if self._disarm_first_ns is None:
            self._disarm_first_ns = int(now_ns)

    def _disarm_retry(self, now_ns: int) -> None:
        """An unanswered DISARM (4c design 4 7): asked again every DISARM_RETRY_S (the tick's send writes it); past
        DISARM_DEADLINE_S from the first ask the arbiter goes STOPPED and the DISARM is marked unconfirmed -- once, not
        a new latch each tick. A retry changes the awaited seq only."""
        first = self._disarm_first_ns
        if first is None or self._disarmed_after_write(now_ns):
            return
        if now_ns - self._disarm_asked_ns >= int(DISARM_RETRY_S * 1e9):
            self._host_disarm(now_ns)
            self._asked_disarm(now_ns)
            self._note(now_ns, "disarm_retry")
        # (REARMING: the mission's stand has its own end)
        if not self.disarm_unconfirmed and self.state != REARMING and now_ns - first >= int(DISARM_DEADLINE_S * 1e9):
            self.disarm_unconfirmed = True
            self._note(now_ns, "disarm_unconfirmed")
            self._try(self._arbiter_stop, "disarm_unconfirmed")

    # --- stops ------------------------------------------------------------------------------------------------------
    def _host_disarm(self, now_ns: int, explicit: bool = False) -> None:
        """Every DISARM this permit asks goes through here. Hub-started (plan 2026-12-10-console-hub 3, Codex PR-1a r1
        P1-2): until the hand-over gate opened -- before this run could arm -- no DISARM is queued while the board
        still says ARMED or STOPPING (the closed console's brake runs to its end); the episode's retry asks again.
        ``explicit``: the operator's own DISARM (``OPERATOR_DISARMS``) is never held -- nor its episode's retries, nor
        its frame at the send gate (Codex PR-1a r2 P1)."""
        if explicit:
            self.explicit_disarm = True
        gate = self.handover
        if gate is not None and not gate.opened and not self.explicit_disarm:
            hold = gate.disarm_hold(now_ns)
            if hold is not None:
                if getattr(self, "_disarm_hold_noted", None) != hold:
                    self._disarm_hold_noted = hold
                    self._note(now_ns, "disarm_held_handover", hold)
                return
        self.host.request_disarm(now_ns)

    @staticmethod
    def _try(fn, *args):
        if fn is None:
            return None
        try:
            fn(*args)
        except Exception as exc:  # noqa: BLE001 -- the next step still runs; the caller sees it after
            return exc
        return None

    def latch(self, now_ns: int, reason: str) -> None:
        """Any latch reason (design 7). The permit closes first, then (1) the queue and the intent dropped, (2) a
        DISARM queued and a transmit tried, (3) the arbiter STOPPED, (4) the running mission collected -- each runs
        whatever the one before raised, and the first error is raised after all four. A latch while latched retries
        the DISARM only; the mission is collected once."""
        first = self.state != LATCHED
        if first:
            self.reason = reason
            self.last_latch_ns = int(now_ns)
            self._stop_decided(reason)
        self.state = LATCHED
        self._stop = self._rearm_to = None
        self._note(now_ns, "latched", reason, first=first)
        errors = [self._try(self.port.new_control_generation),
                  self._try(self._host_disarm, now_ns, reason in OPERATOR_DISARMS)]
        self._asked_disarm(now_ns, reason)
        errors.append(self._try(self._transmit))
        if first:
            errors.append(self._try(self._arbiter_stop, reason))
        if not self._collected:
            self._collected = True
            errors.append(self._try(self._collect, reason))
        error = next((e for e in errors if e is not None), None)
        if error is not None:
            raise error

    def control_stop(self, now_ns: int, seq: int) -> None:
        """S10's end (design 7): the caller made the stop frame (wheels 0, the measured lift) on a new generation and
        queued it as ``seq``; ``stop_written(seq, written_ns)`` tells when the transmitter finished writing it. It is
        confirmed by a STATE received after that write, naming exactly that u16 seq, of the same boot and arm
        generation, within STOP_ACK_S of the write -- then DISARM. The normal recovery lock does not drop it."""
        s = self.host.state
        self._stop = {"seq": int(seq) & 0xFFFF, "since_ns": int(now_ns), "written_ns": None,
                      "boot_gen": None if s is None else (s.boot_id, s.arm_gen)}
        self._collected = True  # S10's end is collected by the core's own terminate (no common latch)
        self.state = STOP_PENDING
        self._note(now_ns, "control_stop", seq=self._stop["seq"])

    def written(self, kind: str, seq: int, written_ns: int) -> None:
        """The transmitter wrote a whole frame (every frame, in order): a DISARM's write time, the stop frame's."""
        if kind == "DISARM":
            self._disarm_written_ns, self._disarm_seq = int(written_ns), int(seq) & 0xFFFF
            st = self.host.state  # the boot it was written to (5c-1 r4 P2-2: another boot's DISARMED is no answer)
            self.disarm_boot = None if st is None else int(st.boot_id)
        elif kind == "ARM":
            self._arm_written = True
        elif self._stop is not None and (int(seq) & 0xFFFF) == self._stop["seq"]:
            self._stop["written_ns"] = int(written_ns)

    def stop_written(self, seq: int, written_ns: int) -> None:
        self.written("DRIVE", seq, written_ns)

    def _disarmed_after_write_any(self) -> bool:
        """A DISARMED received after the newest DISARM's write that names exactly that DISARM's seq (the MCU records the
        seq of the frame it processed: a sample made before it -- this executor's or an earlier one's, whatever its
        seq -- does not; nothing else is sent while a DISARM is awaited, and a retry renews the seq awaited)."""
        host, w, q = self.host, self._disarm_written_ns, self._disarm_seq
        s, rx = host.state, host.state_rx_ns
        return (w is not None and q is not None and s is not None and rx is not None and rx > w
                and s.mode == Mode.DISARMED and (int(s.last_rx_seq) & 0xFFFF) == q)

    def _disarmed_after_write(self, now_ns: int) -> bool:
        """A fresh DISARMED received after the newest DISARM was written (a cached one, or one before the write,
        is not the answer)."""
        return self._disarmed_after_write_any() and self.host.health(now_ns).fresh

    def _stop_decided(self, reason: str) -> None:
        """Real HIL 6a (impl round 4 P2-1): the instant a stop is decided, before anything is queued or sent -- the
        loop's ``on_stop`` (its clock) records it."""
        hook = getattr(self, "on_stop", None)
        if hook is not None:
            try:
                hook(reason)
            except Exception:  # noqa: BLE001 -- a record never holds the stop
                pass

    def _disarm(self, now_ns: int, reason: str) -> None:
        # the state first: a send this triggers sees no authority and no pending stop (round 5 P1-1, P2)
        if self.state not in (DISARMING, LATCHED):
            self._stop_decided(reason)
        self.reason = self.reason or reason
        self.state = DISARMING
        self._stop = None
        self.port.new_control_generation()
        self._host_disarm(now_ns)
        self._asked_disarm(now_ns, reason)
        self._note(now_ns, "disarm", reason)
        self._try(self._transmit)

    # --- rearm --------------------------------------------------------------------------------------------------
    def rearm_refusal(self, now_ns: int) -> str | None:
        """The real conditions a rearm passes before its ACK (design 7; the arbiter's ``rearm_refusal``): a fresh
        DISARMED with no faults, every earlier command settled (unknown refuses), and a stop seen on this boot since
        they settled."""
        if self.state not in (LATCHED, OFF, REARMING):
            return f"permit_{self.state.lower()}"
        if self.disarm_unconfirmed or self._disarm_first_ns is not None:
            return "disarm_unconfirmed"  # until a DISARMED names the newest DISARM (4c design 4 7)
        host = self.host
        s = host.state
        if s is None or not host.health(now_ns).fresh:
            return "state_stale"
        if s.mode != Mode.DISARMED:
            return f"mcu_{s.mode.name.lower()}"
        known = int(FaultFlag.COMMAND_TIMEOUT)
        if self.lift_estimated is not None and self.lift_estimated():
            known |= int(FaultFlag.LIFT_SENSOR_INVALID)  # the board cuts that one axis alone at the next ARM
        if int(s.fault_flags) & ~known:
            return "mcu_faults"  # a command's expiry (cleared by the next ARM) is no fault for a rearm (4c design 8)
        if self.port.older_nonzero_may_act(now_ns):
            return "old_command_may_act"
        kind, settled_ns = self.outstanding(now_ns)
        if kind != "settled":
            return f"outstanding_{kind}"
        stop = self.stop_since(now_ns)
        if stop is None:
            return "stop_unconfirmed"
        if stop[1] != s.boot_id or stop[0] < settled_ns:
            return "stop_before_settled"
        return None

    def cancel_session(self) -> None:
        """The run is closing (6a-2b design 10.6): a session check under way sends no second DISARM, and one the
        hand-over still held never starts (the closing's own latch DISARMs)."""
        self._session = None
        self._session_held = False

    def arbiter_callbacks(self):
        """The arbiter's ``rearm_refusal`` and ``on_rearmed`` for this permit: the arbiter passes monotonic **seconds**,
        the permit works in ns (6a-2b design 10.1: wired straight, a stale STATE's age came out hugely negative and
        passed the freshness check)."""
        def refusal(now_s):
            now_ns = int(round(float(now_s) * 1e9))
            why = self.rearm_refusal(now_ns)
            if why is not None:  # in the run's record too, in the word the console shows (lead 2026-12-18)
                self._note(now_ns, "rearm_refused", why)
            return why

        return (refusal,
                lambda now_s, control_gen: self.rearmed(int(round(float(now_s) * 1e9)), control_gen))

    def rearmed(self, now_ns: int, control_gen: int) -> None:
        """The arbiter's ``on_rearmed``: the latch goes with the arbiter's STOPPED -> PAUSED, nowhere else; the old
        reason stays in the events only."""
        if self.state == LATCHED:
            self.state = OFF
            self._note(now_ns, "rearmed", self.reason, control_gen=int(control_gen))
            self.reason = None


# --- options (design 2026-11-19-real-assembly 3) ------------------------------------------------------------------
REAL_DT = 1 / 50
# the names the core reads with a default (getattr), each set explicitly on the real truck: on only what S10-A uses
FEATURES_OFF = {
    "near_tracking": None, "near_tracking_stop_at": None, "bottom_deck_check": "off", "pickup_prior": False,
    "occupied_dumps": False, "low_clearance_guard": "off", "escape_start_release": "off", "start_band_release": "off",
    "return_start_backoff_m": 0.0, "return_start_backoff_boxed": False, "restart_confirm_scans": 0,
    "near_end_stand": "off", "near_capture_lower": "off", "cusp_replan_retry": "off", "adoption_zone": None,
    "adoption_zone_check": "off", "return_stall_budget": 2, "return_cusp_replans": 0, "permit_stop_replan": "off",
    "observe_start_backoff": "off", "near_recapture_gap_m": None, "near_observe_arrival": "off",
    "near_capture_refit": "off", "near_capture_redraw": "off", "near_capture_expected": "off",
    "far_capture_expected": "off", "inject_round1_degenerate": False, "exit_prefix_exempt": "off",
    "escape_presteer": "off", "docking_degenerate_continue": False, "d7_reapproach_hold": "off",
    "d7_docking": None, "dwells": None, "safety_stops": None, "near_inject": None, "repeat_captures": 0,
    "repeat_at_attempt": None, "extra_views": False, "goal_creep_band": "off", "steer_play_learn": "off",
    # the full transport mission (transport plan PR-a 2): read directly by the core past the lift -- no return
    # turnaround; the return stall budget is the core's own STALL_REPLANS (2), an int as its comparison needs
    "return_turnaround": False,
}
S10A_STAGES = ("approach", "insert", "extract", "transport", "withdraw", "return_home")  # what plan_transport plans
REQUIRED_ON = {"real_vehicle": True, "grid_planning": True, "obstacle_act": True, "pocket_check": True}
# the full transport mission (docs/plans/2026-12-03-real-full-pipeline.md, transport plan PR-a 1): S10's stop at the
# carry height off. Refused unless the caller allows it -- the HIL run only, until PR-c opens it on the operating CLI
FULL_TRANSPORT_REFUSAL = "real_full_transport_before_pr_c"


def real_options(*, kinematics, planner_config, travel_config, scenario, speeds: dict, mission_stages,
                 stop_at_lift: bool = True, **extra):
    """The real truck's options, every one named (design 3): dt 1/50, the S10-A switches on, the rest off.
    ``stop_at_lift`` False: the full transport mission (S10's stop at the carry height off) -- the one place it is
    set."""
    from types import SimpleNamespace

    return SimpleNamespace(dt=REAL_DT, kinematics=kinematics, planner_config=planner_config,
                           travel_config=travel_config, scenario=scenario, speeds=dict(speeds),
                           mission_stages=tuple(mission_stages), observation_waypoints=[], pickup_bounds=None,
                           observe_bounds=None, pickup_zone=None, return_to_pose=None, home_rear=None,
                           s10_stop_at_lift=stop_at_lift, **REQUIRED_ON, **FEATURES_OFF, **extra)


def real_option_refusal(options, *, tracker_curvature_inv_m, preview_curvature_inv_m, max_speed_mps: float,
                        full_transport_allowed: bool = False) -> list[str]:
    """Why these options may not run on the real truck (empty: they may). The curvature caps are the ones actually
    handed over -- the planner's and the travel planner's ``curvature_limit_inv_m`` read from their configs, the
    tracker's setting and the preview's -- and must be positive, equal (``room`` below) and inside the steering map's symmetric range
    min(-kmin, kmax). ``max_speed_mps``: S10-A's approved rear-axle cap; every phase speed finite and within it.
    ``full_transport_allowed``: whether S10's stop at the carry height may be off (the HIL run, transport plan PR-a)."""
    import math

    def finite_pos(v):
        return isinstance(v, (int, float)) and math.isfinite(v) and v > 0

    out = []
    if getattr(options, "dt", None) != REAL_DT:
        out.append("dt_not_1_50")
    for name, value in REQUIRED_ON.items():
        if getattr(options, name, None) is not value:
            out.append(f"{name}_not_{value}")
    stop_at_lift = getattr(options, "s10_stop_at_lift", None)
    if not isinstance(stop_at_lift, bool):
        out.append("s10_stop_at_lift_not_bool")
    elif not stop_at_lift and not full_transport_allowed:
        out.append(FULL_TRANSPORT_REFUSAL)
    elif not stop_at_lift and getattr(options, "insert_end_here", False) and not getattr(options, "extract_handoff",
                                                                                         False):
        # PR-c2 tripwire (Ay-11): an early insert end (P5b-2) must hand the extract over before the pallet is carried
        out.append("full_transport_needs_extract_handoff")
    if getattr(options, "near_tracking", None) is not None:
        out.append("near_tracking_on")
    if getattr(options, "bottom_deck_check", "off") != "off":
        out.append("bottom_deck_check_on")
    kin = getattr(options, "kinematics", None)
    caps = {"planner": getattr(getattr(options, "planner_config", None), "curvature_limit_inv_m", None),
            "travel": getattr(getattr(options, "travel_config", None), "curvature_limit_inv_m", None),
            "tracker": tracker_curvature_inv_m, "preview": preview_curvature_inv_m}
    for name, v in sorted(caps.items()):
        if not finite_pos(v):
            out.append(f"curvature_invalid:{name}")
    if kin is None:
        out.append("kinematics_missing")
    elif all(finite_pos(v) for v in caps.values()):
        low, high = kin.cfg.auto_command_curvature_range  # AUTO's command range (a cap on the map's end latches the MCU)
        cap = min(-float(low), float(high))
        plans = {float(v) for name, v in caps.items() if name != "tracker"}
        tracker = float(caps["tracker"])
        # with the measured play table the plan keeps to what the wheels surely reach and the tracker has the rest of
        # AUTO's range (docs/plans/2026-12-22-operating-link-play.md 2a); without one all four are one
        room = getattr(getattr(kin, "play", None), "everywhere", False) and tracker >= max(plans)
        if len(plans) != 1 or (tracker not in plans and not room):
            out.append("curvature_caps_differ:" + ",".join(f"{k}={float(v):g}" for k, v in sorted(caps.items())))
        if any(float(v) > cap + 1e-9 for v in caps.values()):
            out.append(f"curvature_beyond_steering:{cap:g}")
    if not finite_pos(max_speed_mps):
        out.append("max_speed_invalid")
    else:
        speeds = dict(getattr(options, "speeds", None) or {})
        if tuple(getattr(options, "mission_stages", ()) or ()) != S10A_STAGES:
            out.append("mission_stages_not_s10a")
        for stage in S10A_STAGES:
            if stage not in speeds:
                out.append(f"speed_missing:{stage}")
        straight = getattr(options, "approach_straight_speed_mps", None)
        if straight is not None:
            speeds["approach_straight"] = straight
        for name, v in sorted(speeds.items()):
            if not (isinstance(v, (int, float)) and math.isfinite(v) and 0 < abs(float(v)) <= max_speed_mps + 1e-9):
                out.append(f"speed_over_cap:{name}")
    return out


# --- S10-A settings (design 2) -------------------------------------------------------------------------------------
@dataclass(frozen=True)
class S10AConfig:
    map_id: str | None
    start_rear: tuple  # the taped start (map x, y, yaw at the rear axle)
    bounds: tuple  # the test field (x_min, x_max, y_min, y_max)
    pallet_id: str
    pallet_kind: str
    pallet_depth_m: float | None
    pallet_width_m: float | None
    destination_id: str
    destination: tuple | None  # the planning destination; None: placed on the console's map (map placement D7)
    wait_pose: tuple
    max_speed_mps: float
    check_pallet_pose: tuple | None  # a reference pallet pose the assembly plans once to; None as destination's
    # 17-a: the top of what the pallet stands on and of what it is put on (m above the floor, 0 = the floor), as the
    # file gives them (None: absent; anything not a finite number >= 0 is refused by s10a_refusal)
    pallet_surface_m: object = None
    destination_surface_m: object = None


def load_s10a(path) -> S10AConfig:
    import yaml

    with open(path) as f:
        d = yaml.safe_load(f)
    return s10a_from_mapping(d)


def s10a_from_mapping(d) -> S10AConfig:
    """``load_s10a`` on an already parsed mapping (U3e-2: the operating run and its judgement parse the bytes they
    hash)."""
    return S10AConfig(map_id=d.get("map_id"), start_rear=tuple(d["start_rear"]), bounds=tuple(d["bounds"]),
                      pallet_id=str(d["pallet"]["id"]), pallet_kind=str(d["pallet"]["kind"]),
                      pallet_depth_m=d["pallet"].get("depth_m"), pallet_width_m=d["pallet"].get("width_m"),
                      destination_id=str(d["destination"]["id"]),
                      destination=None if d["destination"]["pose"] is None else tuple(d["destination"]["pose"]),
                      wait_pose=tuple(d["wait_pose"]), max_speed_mps=float(d["max_speed_mps"]),
                      check_pallet_pose=None if d.get("check_pallet_pose") is None else tuple(d["check_pallet_pose"]),
                      pallet_surface_m=d["pallet"].get("surface_m"),
                      destination_surface_m=d["destination"].get("surface_m"))


def surface_value(v) -> float | None:
    """17-a: a support height as a float, or None when it is not a finite number at or above the floor."""
    if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(float(v)) or float(v) < 0.0:
        return None
    return float(v)


def s10a_refusal(cfg: S10AConfig, loaded_map_id: str | None) -> list[str]:
    """Structural problems of the S10-A settings (the dry assembly's exit 2)."""
    out = []
    if not cfg.map_id:
        out.append("map_id_unset")
    elif loaded_map_id != cfg.map_id:
        out.append(f"map_id_mismatch:{loaded_map_id}")
    for name in ("pallet_depth_m", "pallet_width_m"):
        if getattr(cfg, name) is None:
            out.append(f"{name}_unset")
    for name in ("pallet_surface_m", "destination_surface_m"):  # 17-a: measured inputs, no default
        v = getattr(cfg, name)
        if v is None:
            out.append(f"{name}_unset")
        elif surface_value(v) is None:
            out.append(f"{name}_invalid")
    x0, x1, y0, y1 = (float(v) for v in cfg.bounds)
    if not (x0 < x1 and y0 < y1):
        out.append("bounds_invalid")
    for name, pose in (("start_rear", cfg.start_rear), ("destination", cfg.destination), ("wait_pose", cfg.wait_pose)):
        if pose is not None and not (x0 <= float(pose[0]) <= x1 and y0 <= float(pose[1]) <= y1):
            out.append(f"{name}_outside_bounds")
    return out


# --- readiness (design 6) ------------------------------------------------------------------------------------------
# a reply that computed a pose, at most this old; the wheels and the gyro carry it on meanwhile. The truck, 2026-12-28: a
# reply is 0.28 s old as it comes and the next one 0.28 s off, so 0.56 s (p50) to 1.0 s (p99) old when it is replaced; at
# 0.5 s the truck stood 44 % of its driving ticks, at 1.0 s it stands 2 % (the lead's choice)
SLAM_MAX_AGE_S = 1.0
SLAM_SAME_CORRECTION = 1e-6  # m and rad: a correction this near the applied one is the same one (rounding alone)
# the same while the truck stands (m, rad): three steps of slam_toolbox's 10 mm search. Seen on a still truck: 10 mm and
# 0.4 deg on the desk's A2M12 (2026-12-07 records through slam_toolbox), 22 x 14 mm and 0.13 deg on the model (2026-12-17)
SLAM_STAND_CORRECTION = (0.03, math.radians(0.5))
HOLD_MAX_M = 1.5  # the travel a mission's hold may cover before it is no longer trusted (provisional)
# the installed snapshot's newest scan, from its first beam (lead 2026-12-24, docs/validation/2026-12-24-layer-budget-020.md):
# past the revolution and the budget the stop counts on, the stop takes the rest of the age too (``RealLayer.limit``), so
# this only ends driving on a map no longer renewed: 99 of 100 maps of a round slowed to the truck computer were younger
SCAN_MAX_AGE_S = 0.60


@dataclass(frozen=True)
class SlamView:
    mode: str  # tracking | holding | warming_up | lost ...
    pose_reply_ns: int | None  # the newest reply that computed a new pose (a "skipped" reply does not count)
    hold_travel_m: float = 0.0
    # the owner of the hold, compared with Evidence.mission_gen: the real run passes mission ids on both sides (the
    # mission the hold began in, 6a-2b round 1-2; a pause moves the control generation within a mission), the rigs
    # the generation -- any hashable value, the same kind on both sides
    hold_mission_gen: object = None
    hold_limit_m: float = HOLD_MAX_M  # transport plan PR-a 5: the hold's limit now (the loop's hold_limit_now)


@dataclass(frozen=True)
class SnapshotView:
    installed_correction: tuple | None  # the correction the installed layer snapshot was made for
    applied_correction: tuple  # the correction applied now
    newest_scan_ns: int | None  # the installed result's newest scan acquisition (not the snapshot's re-projection)
    installing: bool = False  # a new result asked after a correction change, not yet installed
    installed_generation: int | None = None  # the correction generations (a release counts one): equal values of
    applied_generation: int | None = None  # two generations are two corrections
    layer_wait: str | None = None  # the layer watchdog's wait ("layer_overdue"): a scan late within its end is a
    # wait, not a stale-scan latch (Codex 5a impl P2-7); past the end the loop latches on the watchdog itself
    carried: bool = False  # the installed snapshot is an earlier correction's and still answers (``RealLayer.carried``)


@dataclass(frozen=True)
class MeasurementView:
    steering_ok: bool
    lift_ok: bool
    lift_origin_ok: bool  # the lift reading has a valid origin and range, not just a finite value
    counts_ok: bool  # the wheel counts' fault bit clear


@dataclass
class Evidence:
    """What readiness reads (design 6), each a callable of now_ns the executor supplies (4c wires them to new
    STATEs, the host's events, the SLAM link and the layer); every time is on the host's monotonic clock."""

    worker_ok: object
    layer_ok: object
    baseline_ok: object
    link_reason: object  # None, or why the link is not fit: freshness, build, clock rate (the common MCU checks)
    measurement: object  # -> MeasurementView
    odometry_continuous: object
    slam: object  # -> SlamView
    snapshot: object  # -> SnapshotView
    operator_start_ok: object  # this session's, this lease's physical check for the next submit
    core_refusal: object  # real_auto_refusal on the core's safety state
    mission_gen: object = None  # -> the running mission's generation (a hold must be this mission's)
    # the operating REAL run's IMU did not qualify (unlock U3a, plan 2.7: C7) -> True; None elsewhere
    imu_unqualified: object = None


# the readiness checks the operator may bypass for the session (real safety wiring design 5, 5c-1); everything else
# in auto_ready_refusal (worker, layer missing, baseline, core, link) is not bypassable
READY_BYPASSABLE = ("measurement", "odometry", "slam", "layer_timing", "operator_start", "snapshot")


def auto_ready_refusal(now_ns: int, stage: str, ev: Evidence, bypass=frozenset(), slam_wait=None) -> str | None:
    """The first unmet readiness condition (design 6), or None. ``stage``: "submit" (a submit and the adoption) or
    "drive" (arming and driving). Every latch reason comes before a wait: a reason starting "wait:" (a snapshot
    being installed after a correction change) closes the output without a latch (``latches``).

    ``slam_wait`` (refusal bundle 1, plan 2.4): a callable the loop passes while driving; when it answers true a stale
    SLAM answer is ``wait:slam_stale`` instead of the ``slam:stale`` latch -- ranked behind the hold's ownership and
    travel and the snapshot's latch reasons, so an independent latch still wins."""
    if stage not in ("submit", "drive"):
        raise ValueError(stage)
    if not ev.worker_ok(now_ns):
        return "worker:dead"
    if not ev.layer_ok(now_ns):
        return "layer:missing"
    if not ev.baseline_ok(now_ns):
        return "baseline:missing"
    why = ev.core_refusal(now_ns)
    if why is not None:
        return f"core:{why}"
    why = ev.link_reason(now_ns)
    if why is not None:
        return f"link:{why}"
    if ev.imu_unqualified is not None and "imu" not in bypass and ev.imu_unqualified(now_ns):
        return "imu:unqualified"  # submit and arm alike (plan 2.7); the session's imu bypass opens both
    if "measurement" not in bypass:
        m = ev.measurement(now_ns)
        for name in ("steering_ok", "lift_ok", "lift_origin_ok", "counts_ok"):
            if not getattr(m, name):
                return f"measurement:{name[:-3]}"
    if "odometry" not in bypass and not ev.odometry_continuous(now_ns):
        return "odometry:cut"
    stale_wait = False
    if "slam" not in bypass:
        sl = ev.slam(now_ns)
        allowed = ("tracking",) if stage == "submit" else ("tracking", "holding")
        if sl.mode not in allowed:
            return f"slam:mode_{sl.mode}"
        if sl.pose_reply_ns is None or now_ns - sl.pose_reply_ns > SLAM_MAX_AGE_S * 1e9:
            if not (stage == "drive" and sl.pose_reply_ns is not None and slam_wait is not None and slam_wait()):
                return "slam:stale"
            stale_wait = True
        if sl.mode == "holding":
            if ev.mission_gen is None or sl.hold_mission_gen is None or sl.hold_mission_gen != ev.mission_gen(now_ns):
                return "slam:hold_not_this_missions"
            if sl.hold_travel_m > sl.hold_limit_m:
                return "slam:hold_too_long"
    sn = ev.snapshot(now_ns)
    timing = "layer_timing" not in bypass
    layer_wait = getattr(sn, "layer_wait", None) if timing else None
    if timing and (sn.newest_scan_ns is None or now_ns - sn.newest_scan_ns > SCAN_MAX_AGE_S * 1e9) \
            and layer_wait is None:
        return "snapshot:scan_stale"
    if stage == "submit" and "operator_start" not in bypass and not ev.operator_start_ok(now_ns):
        return "operator_start:unconfirmed"
    if stale_wait:
        return "wait:slam_stale"
    if layer_wait is not None:
        return f"wait:{layer_wait}"
    # the correction generation's match is what the snapshot bypass skips; an install still waited for (another
    # mission, path, exemption, load) stays a wait (5c-1 r2 P2-3: the view's ``installing`` ignores the correction then)
    if sn.installing:
        return "wait:snapshot_installing"
    if sn.carried:
        return None
    # the values always match (5c-1 r6 P2-3: another correction's grid with this correction's pose mixes frames); the
    # snapshot bypass skips only the generation number
    if sn.installed_correction is None or tuple(sn.installed_correction) != tuple(sn.applied_correction):
        return "wait:snapshot_installing"
    if "snapshot" not in bypass and (sn.installed_generation is None
                                     or sn.installed_generation != sn.applied_generation):
        return "wait:snapshot_installing"
    return None


def latches(reason: str | None) -> bool:
    """A readiness refusal that latches the AUTO permit (a "wait:" one only closes the output)."""
    return reason is not None and not reason.startswith("wait:")


__all__ = ["S10A_STAGES", "ARMING", "AutoPermit", "Evidence", "MeasurementView", "SlamView", "SnapshotView", "latches", "FEATURES_OFF", "FULL_TRANSPORT_REFUSAL", "REAL_DT", "REQUIRED_ON", "S10AConfig", "auto_ready_refusal",
           "load_s10a", "real_option_refusal", "real_options", "s10a_refusal", "DISARMING", "DRIVING", "LATCHED", "OFF", "READY", "REARMING", "STOP_ACK_S", "STOP_PENDING"]
