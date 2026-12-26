"""The real truck's cusp watch (docs/plans/2026-12-03-real-full-pipeline.md, transport plan PR-a 3).

The core's ``cusp_tick`` calls its monitor every following tick. The Isaac monitor (``control.cusp_stall``) asks the
obstacle layer for ownership and candidate checks the real layer does not have, and ends a stall through ``end`` -- a
reason the core raises as an exception, which on the real loop is the emergency DISARM. This monitor keeps the core's
contract (``tick`` -> ``TickResult``, ``latch``, ``holds_observe``, ``handed``, ``shift_time``) and only judges a
**cusp stall**: the current gear leg ends at a real cusp (not the final goal), at most ``CUSP_NEAR_M`` is left to it,
and either the tracker failed or the progress stayed under ``STALL_PROGRESS_M`` for ``STALL_WINDOW_S``
(a stand the obstacle side holds at zero is not counted: ``note_obstacle``). A stall is
held at zero (``braking``, steering held) and published as ``stop``; the loop then stands, counts the stand on frames
actually sent and ends the mission as ``cusp_off_tolerance`` (PR-b replaces that end with a replan). ``end`` and
``force_replan`` are never set.

Transport plan PR-b 4+0 (``replan_phases``, the real transport core's): in those phases the order is **off path**
anywhere on the leg (``off_path``, at once) -> the cusp branches above -> the **final gear leg's end window**
(``END_WINDOW_M``: a stall there is ``end_stall``, taken by the core's endpoint branch -- warn and arrive) -> **other
stalls** (``stalled``). A stall here is judged on commanded travel, as the goal creep: over at least ``STALL_WINDOW_S``
of applied drive speed (``note_request``: the confirmed applied speed and the raw odometry travel; a zero speed, an
obstacle stand or a skipped follow restarts the window), at least ``STALL_COMMANDED_M`` asked and under ``STALL_RATIO``
of it travelled on the odometry (a SLAM correction moving the control pose is no motion). A held stop that goes off
the path is replaced by an ``off_path`` stop. The loop stands ``off_path``, the cusp
stops and ``stalled`` out and asks the core for a replan from the measured pose. Without ``replan_phases`` the monitor is exactly PR-a's."""

from __future__ import annotations

import math
from collections import deque
from dataclasses import replace

from forklift_core.control.cusp_stall import TickResult, cusp_tolerances

CUSP_NEAR_M = 0.05  # the watch's reach before a cusp: wider than the tracker's 8 mm brake window (a 2 cm stall too)
STALL_WINDOW_S = 2.0
STALL_PROGRESS_M = 0.01
END_WINDOW_M = 0.05  # PR-b 4+0: the final gear leg's end window (its stall is the endpoint branch's)
STALL_COMMANDED_M = 0.02  # PR-b 4+0: the least commanded travel a stall is judged on
STALL_RATIO = 0.25  # ... and the share of it that counts as no progress (the goal creep's)
MID_GAP_S = 0.1  # a longer gap between monitor ticks (follow skipped) restarts the window
SWING_RUN_M = 0.03  # docs/plans/2026-12-18-swing-creep.md: 3 cm confirmed (2 s at the 0.015 m/s floor), across waits
# 8.1 (docs/plans/2026-12-08-real-leg-end-creep.md): a hold decided by the leg end's slack (``note_obstacle(...,
# end_hold=True)``) is not the obstacle side's. Near a cusp, or inside a replan phase's final end window, END_HOLD_S
# from the first such hold without STALL_PROGRESS_M of progress is a stop (``end_hold`` in its record); a short DRIVE
# between holds does not restart it, 1 cm of progress, a new leg or END_HOLD_S without any end hold does
END_HOLD_S = 5.0
# docs/plans/2026-12-26-stand-at-a-legs-end.md: wheels that have not turned for STOOD_S within the cusp's acceptance of the
# leg's end stop there (``stood``) as soon as the core has found the next leg drivable from there. Just outside it, where
# rolling on would bring the truck in, wheels that are turning as the stall window ends may go on for ROLL_MORE_S more;
# wheels held fast stop with the window as before
STOOD_S = 0.5
STAND_LOOK_S = 0.2  # of such a stand: the core begins to look whether the next leg goes from here
STOOD_M = 0.0005  # of odometry travel in that time
TURNING_MPS, TURNED_S = 0.002, 0.25  # a tick this fast is a turning wheel; it counts as turning this long after it
STOOD_ROLLED_M = 0.01  # a leg not driven this far yet is starting, not ending
ROLL_MORE_S = 3.0


def swing_hooks(core_of, on: bool) -> dict:
    """docs/plans/2026-12-18-swing-creep.md: the monitor's two calls into the mission core (``core_of()``), as the run
    and the loop rig both wire them -- none with the option off, so the monitor asks nothing (Codex impl round 3 P1-1)."""
    if not on:
        return {}
    return {"swing_release": lambda now_s, phase, tracker, by="stall_watch", since_s=None:
            core_of().swing_creep_release(now_s, phase, tracker, by, since_s),
            "swing_cancel": lambda: core_of().swing_creep_cancel()}


class RealCuspMonitor:
    latch = None  # no Isaac latch: the core's latch reads stay off

    def __init__(self, replan_phases=(), window_phases=(), window_open=None, swing_release=None,
                 swing_cancel=None, stood_open=None, stood_checked=None) -> None:
        self.stop: dict | None = None  # the stall being held (reason, errors), None when none
        self.records: list = []
        self._key = None
        self._progress: deque = deque()
        self._mid: deque = deque()  # PR-b 4+0: the mid-leg window (``stalled``)
        self._mid_last: float | None = None
        self._obstacle_owned = False
        self._end_hold = False  # 8.1: the last tick's hold was the leg end slack's
        self._end = None  # 8.1: the end-hold watch (since, progress there, last end hold)
        self._written = 0.0
        self._odom = 0.0
        self._ticks = 0  # monitor ticks so far (a stop's own tick: ``_stop_tick``)
        self._stop_tick = None
        self.replan_phases = tuple(replan_phases)
        # 2026-12-18 (approach stop replan, Codex plan r1 P2-3): phases whose cusp window restarts on a known wait and
        # whose same-tick ``no_progress`` is withdrawn, as a replan phase's, with PR-a's stop order kept (no off-path
        # or end-stall ordering): the real A approach, whose cusp stop is replanned before the D5 lead
        self.window_phases = tuple(p for p in window_phases if p not in self.replan_phases)
        # ... and only while ``window_open()`` says so (Codex impl r2 P2: the core's approach_waits_known -- an A past
        # its D5 lead or with the option off keeps PR-a's window); None: always
        self.window_open = window_open
        # docs/plans/2026-12-18-swing-creep.md (lead 2026-12-18): ``swing_release(now_s, phase, tracker)`` -- True when the
        # core gave a leg whose creep it halved its creep back instead of the stall about to stop (once a leg);
        # ``swing_cancel()`` withdraws a release taken on a tick whose output the loop turned into a wait (Codex impl
        # round 1 P2-3, as the stall it stood for)
        self.swing_release = swing_release
        self.swing_cancel = swing_cancel
        self._swing_released_tick = None
        self._swing_run = None  # the no-motion run across the loop's waits: {"sent", "odom0", "last", "since"}
        self._obstacle_waiting = False
        # ``stood_open(phase)``: the core lets a stand short of a gear change in ``phase`` go on from there; None: no
        # ``stood`` stop and the one stall window
        self.stood_open = stood_open
        # ``stood_checked()``: the core has found the next leg drivable from where the truck stands (``standing``): only
        # then is the leg given up for it, the wheels being asked to roll on until then
        self.stood_checked = stood_checked
        self._at_cusp = False  # the last tick's leg ended at a gear change
        self._stand: deque = deque()  # (time, odometry travel) of a stand within the acceptance
        self._leg_odom = 0.0  # the odometry travel as the leg began
        self._last = None  # (time, odometry travel) of the last tick
        self._turned_s = None  # the last tick that found the wheels turning
        self._more_since = None  # ROLL_MORE_S runs from here, over any wait in between, until 1 cm of progress

    def note_request(self, speed_mps: float, odom_travel_m: float, held: bool = False) -> None:
        """PR-b 4+0: once per loop tick before ``follow`` -- the confirmed applied drive speed (OutputBook's
        ``slam["applied_speed"]``) and the raw odometry path length. A zero speed restarts the stall window at once.
        ``held``: this tick is an independent wait the loop already knows (a readiness wait, the obstacle side) -- in a
        replan phase it restarts the cusp window too (Codex PR-b round 23 P2)."""
        self._written = 0.0 if held else abs(float(speed_mps))
        self._odom = float(odom_travel_m)
        if self._written <= 0.0:
            self._clear_mid()
        if held:
            self._stand.clear()
            if self._replan_key():
                self._progress.clear()

    def _replan_key(self) -> bool:
        return self._key is not None and self._windowed(self._key[0])

    def _windowed(self, phase) -> bool:
        if phase in self.replan_phases:
            return True
        return phase in self.window_phases and (self.window_open is None or bool(self.window_open()))

    def _clear_mid(self) -> None:
        self._mid.clear()
        self._mid_last = None

    def note_obstacle(self, owned: bool, end_hold: bool = False, waiting: bool = False) -> None:
        """The loop's last tick: the obstacle side held the truck at zero (the permission's zero limit, its hold, or a
        layer stop). That stop is the layer's, not a cusp stall (the Isaac monitor's ownership branch): the progress
        window restarts after it (Codex PR-a independent round 1 P2-2). A tracker failure is still a stall.
        ``end_hold`` (8.1): the hold was decided by the leg end's slack -- not owned, watched by END_HOLD_S."""
        self._obstacle_owned = bool(owned)
        self._obstacle_waiting = bool(owned) and bool(waiting)  # only the layer's snapshot / scan wait (swing run)
        self._end_hold = bool(end_hold)

    def note_stand(self) -> None:
        """docs/plans/2026-12-19-cusp-presteer.md 6: the loop's cusp presteer stage stands this leg (a tick that starts
        with the stage installed) -- the stand is not a stall: the progress and mid windows, the end watch and the last
        tick's end-hold mark (a leg switch's ``reset`` keeps it) start again after it."""
        self._progress.clear()
        self._stand.clear()
        self._clear_mid()
        self._end = None
        self._end_hold = False

    @property
    def obstacle_owned(self) -> bool:
        """The last tick's obstacle-side stand (``note_obstacle``): a release is not asked or taken on it."""
        return self._obstacle_owned

    def withdraw_new_stall(self) -> None:
        """PR-b 4+0 (Codex PR-b round 18 P2-4): the loop turned this tick's output into a wait it found after
        ``follow`` (the first-byte gate) -- a ``stalled`` / ``end_stall`` stop decided on this very tick is not
        confirmed (its record marked ``withdrawn``) and the window starts over; so is a cusp ``no_progress`` of a
        replan phase (Codex PR-b round 23 P2). A stop of an earlier monitor tick or of another reason stays. With or
        without a stall, the open windows restart (the cusp one in a replan phase): the wait's tick is no motion
        (Codex PR-b round 24 P2)."""
        stop = self.stop
        reasons = ("stalled", "end_stall") + (("no_progress",) if stop is not None
                                              and self._windowed(stop["phase"]) else ())
        if self._swing_released_tick == self._ticks and self.swing_cancel is not None:
            self.swing_cancel()  # a halved leg's release on this very tick goes with it (Codex impl round 1 P2-3)
            self._swing_released_tick = None
        if stop is not None and stop["reason"] in reasons and self._stop_tick == self._ticks:
            self.stop = None
            if self.records and self.records[-1].get("t") == stop["t"]:
                self.records[-1]["withdrawn"] = True
            self._progress.clear()
        self._clear_mid()
        self._stand.clear()
        if self._replan_key():
            self._progress.clear()

    def _swing_watch(self, now_s: float, phase: str, tracker) -> None:
        """docs/plans/2026-12-18-swing-creep.md (Codex impl rounds 1-2): the stall window restarts on every wait the
        loop makes (a snapshot wait every fifth tick), so a halved leg whose wheels do not start may never be judged
        there. This run sums the confirmed applied drive across those waits (a waiting tick adds nothing and keeps it;
        an obstacle's stand, a pause, a new leg start it over) against the raw odometry travel: 3 cm sent with under a
        quarter of it travelled asks the core (``no_motion``); a release restarts the stall window once -- the creep
        gets a whole window of its own -- and the run starts over either way, as it does when the wheels moved."""
        if ((self._obstacle_owned and not self._obstacle_waiting)
                or float(tracker.leg_remaining_m()) <= CUSP_NEAR_M + 1e-9):
            self._swing_run = None  # an obstacle's stand; the leg's last 5 cm, never halved (the core's own bound)
            return
        run = self._swing_run
        if run is None:
            run = self._swing_run = {"sent": 0.0, "odom0": self._odom, "last": now_s, "since": now_s}
        if self._written > 0.0:
            run["sent"] += self._written * min(max(now_s - run["last"], 0.0), MID_GAP_S)
        run["last"] = now_s
        if run["sent"] < SWING_RUN_M - 1e-12:
            return
        moved = abs(self._odom - run["odom0"])
        self._swing_run = None
        if moved < STALL_RATIO * run["sent"] and self.swing_release(now_s, phase, tracker, "no_motion", run["since"]):
            self._swing_released_tick = self._ticks
            self._clear_mid()

    def released_this_tick(self) -> bool:
        """A halved leg's release taken on this very monitor tick (``withdraw_new_stall`` would cancel it)."""
        return self._swing_released_tick is not None and self._swing_released_tick == self._ticks

    def new_end_stall(self) -> bool:
        """8.1 (Codex impl round 1 P2-1): a stop of the end-hold watch, or of wheels seen standing (``stood``), decided on
        this very tick -- its own zero request is not an obstacle's wait that withdraws it."""
        stop = self.stop
        return stop is not None and bool(stop.get("end_hold") or stop.get("stood")) and self._stop_tick == self._ticks

    # --- the core's contract ----------------------------------------------------------------------------------------
    def holds_observe(self) -> bool:
        return False

    def handed(self, phase: str):
        return None

    def shift_time(self, length_s: float) -> None:
        """A mission pause ended: the progress window's times move by it (no stall is judged across a pause)."""
        self._progress = deque((t + float(length_s), p) for t, p in self._progress)
        self._clear_mid()  # no stall judged across a pause
        self._stand.clear()
        self._swing_run = None
        self._end = None

    def reset(self) -> None:
        self.stop, self._key = None, None
        self._swing_run = None
        self._end = None
        self._more_since = None
        self._progress.clear()
        self._stand.clear()
        self._clear_mid()

    def tick(self, now_s, phase, tracker, raw, tracking, **_) -> TickResult:
        self._ticks += 1
        if self._last is not None and float(now_s) > self._last[0] and (
                self._odom - self._last[1] >= TURNING_MPS * (float(now_s) - self._last[0])):
            self._turned_s = float(now_s)
        self._last = (float(now_s), self._odom)
        key = (phase, id(tracker), int(tracker.leg_index))
        if key != self._key:
            self.reset()
            self._key, self._leg_odom = key, self._odom
        replans = phase in self.replan_phases
        if replans and self.swing_release is not None:
            self._swing_watch(float(now_s), phase, tracker)
        off_ = replans and (getattr(raw, "off_path", False) or raw.failure == "cross_track")
        if (self.stop is not None and replans and not off_ and raw.status == "arrived"
                and self.stop["reason"] == "end_stall"):
            self.stop = None  # a held end stall gives way to a normal arrival (Codex PR-b round 18 P2-3)
        if self.stop is not None and not (off_ and self.stop["reason"] != "off_path"):
            return TickResult(replace(tracking, status="braking", speed_mps=0.0), hold=True)
        poses = tracker.path_arrays()[0]
        at_cusp = self._at_cusp = int(tracker.leg_end_index) != len(poses) - 1
        remaining = float(tracker.leg_remaining_m())
        if off_:
            # PR-b 0(a): off the path anywhere on the leg, before the cusp branches (the core's command would require
            # on the failed tracker) -- and over a held stop of another reason (Codex PR-b round 16 P1-2)
            return self._stop("off_path", now_s, phase, tracker, remaining, raw, tracking)
        if replans and raw.status == "arrived":
            self._clear_mid()  # a normal arrival passes before any stall (Codex PR-b round 17 P2-3)
            return TickResult(tracking)
        if (self._stood(float(now_s), phase, tracker, raw, at_cusp, remaining, replans)
                and (not at_cusp or self.stood_checked is None or self.stood_checked())):
            return self._stop("no_progress" if at_cusp else "end_stall", now_s, phase, tracker, remaining, raw, tracking,
                              stood=True)
        end_reason = self._end_watch(now_s, raw, at_cusp, remaining, replans)
        if end_reason == "no_progress" and getattr(raw, "cusp_pending", False) and raw.status != "failed":
            end_reason = None  # the tracker's cusp judgement first: its own stop below (Codex 8.1 impl r1 P2-4)
        if end_reason is not None:
            return self._stop(end_reason, now_s, phase, tracker, remaining, raw, tracking, end_hold=True)
        if replans and not (at_cusp and remaining <= CUSP_NEAR_M):
            self._progress.clear()
            reason = "end_stall" if (not at_cusp and remaining <= END_WINDOW_M) else "stalled"
            return self._mid_tick(reason, now_s, phase, tracker, remaining, raw, tracking)
        self._clear_mid()
        if at_cusp and getattr(raw, "cusp_pending", False) and raw.status != "failed":
            # a cusp heading miss the tracker holds for judgement (the real core's real_cusp_release_rad): published
            # at once under its own reason, the only stop the loop may release to the next leg (real cusp continue)
            return self._stop("cusp_pending", now_s, phase, tracker, remaining, raw, tracking)
        # an end hold (8.1) restarts this window as an obstacle's stand did before: only the end watch judges it
        if not at_cusp or remaining > CUSP_NEAR_M or ((self._obstacle_owned or self._end_hold)
                                                      and raw.status != "failed"):
            self._progress.clear()
            return TickResult(tracking)
        now_s = float(now_s)
        self._progress.append((now_s, float(raw.progress_m)))
        # the window's old end is the newest sample at least STALL_WINDOW_S old (the ticks are wake-up times and never
        # land on the boundary exactly: Codex transport round 23 P1)
        while len(self._progress) > 1 and now_s - self._progress[1][0] >= STALL_WINDOW_S - 1e-9:
            self._progress.popleft()
        reason = None
        if raw.status == "failed":
            reason = "failed"
        elif (len(self._progress) > 1 and now_s - self._progress[0][0] >= STALL_WINDOW_S - 1e-9
              and self._progress[-1][1] - self._progress[0][1] < STALL_PROGRESS_M):
            reason = None if self._rolls_in(now_s, phase, tracker, raw, remaining) else "no_progress"
        if reason is None:
            return TickResult(tracking)
        return self._stop(reason, now_s, phase, tracker, remaining, raw, tracking)

    @property
    def standing(self) -> bool:
        """The last tick found the wheels standing STAND_LOOK_S within the acceptance of a gear change's end, and no stop
        is held: the core looks meanwhile whether the next leg goes from here."""
        return (self.stop is None and self._at_cusp and bool(self._stand)
                and self._stand[-1][0] - self._stand[0][0] >= STAND_LOOK_S - 1e-9)

    def standing_on(self, phase, tracker) -> bool:
        """``standing``, on the leg ``tracker`` is on now: it may have reached that leg's end since, or be another one."""
        return self.standing and self._key == (phase, id(tracker), int(tracker.leg_index))

    def _stood(self, now_s, phase, tracker, raw, at_cusp, remaining, replans) -> bool:
        """The wheels have not turned for STOOD_S with the truck within the cusp's acceptance of the leg's end: it goes on
        from here (the core's checks from there first) without waiting for the stall window. Not on a wait nor before an
        obstacle, nor on a leg that has not begun; the leg end's short holds count, for the wheels are what is seen."""
        within = False
        if self._more_since is not None and float(raw.progress_m) - self._more_since[1] >= STALL_PROGRESS_M:
            self._more_since = None
        if (self.stood_open is not None and (at_cusp or replans) and raw.status != "failed"
                and not getattr(raw, "cusp_pending", False) and not self._obstacle_owned and self.stood_open(phase)
                and self._odom - self._leg_odom >= STOOD_ROLLED_M):
            bound_m, bound_rad = cusp_tolerances(tracker.config)
            within = (remaining <= bound_m and raw.position_error_m <= bound_m and abs(raw.yaw_error_rad) <= bound_rad)
        if not within or self._turned_s == now_s or self._stand and (now_s - self._stand[-1][0] > MID_GAP_S
                                          or self._odom - self._stand[0][1] >= STOOD_M):
            self._stand.clear()
        if within:
            self._stand.append((now_s, self._odom))
        return within and now_s - self._stand[0][0] >= STOOD_S - 1e-9

    def _rolls_in(self, now_s, phase, tracker, raw, remaining) -> bool:
        """The stall window ended on wheels that are turning, and only the way left puts the truck outside the acceptance:
        let them go on, ROLL_MORE_S at most."""
        if self.stood_open is None or not self.stood_open(phase):
            return False
        bound_m, bound_rad = cusp_tolerances(tracker.config)
        aside_m = math.sqrt(max(0.0, raw.position_error_m ** 2 - remaining ** 2))
        if not (raw.position_error_m > bound_m >= aside_m and abs(raw.yaw_error_rad) <= bound_rad
                and self._turned_s is not None and now_s - self._turned_s <= TURNED_S):
            return False
        if self._more_since is None:
            self._more_since = (now_s, float(raw.progress_m))
        return now_s - self._more_since[0] < ROLL_MORE_S

    def _end_watch(self, now_s, raw, at_cusp, remaining, replans):
        """8.1: the end-hold watch's stop reason (``no_progress`` at a cusp, ``end_stall`` in the final end window) or
        None."""
        if not ((at_cusp and remaining <= CUSP_NEAR_M) or (replans and not at_cusp and remaining <= END_WINDOW_M)):
            self._end = None
            return None
        now_s, p, e = float(now_s), float(raw.progress_m), self._end
        if e is not None and (p - e["p"] >= STALL_PROGRESS_M or now_s - e["last"] > END_HOLD_S
                              or (self._obstacle_owned and not self._end_hold)):  # an obstacle's stand is its own
            e = self._end = None
        if self._end_hold:
            if e is None:
                e = self._end = {"since": now_s, "p": p, "last": now_s}
            e["last"] = now_s
        if e is not None and now_s - e["since"] >= END_HOLD_S - 1e-9:
            return "no_progress" if at_cusp else "end_stall"
        return None

    def _mid_tick(self, reason, now_s, phase, tracker, remaining, raw, tracking) -> TickResult:
        """PR-b 0(c) / 0(b): the window of (time, commanded travel since the last tick, odometry travel) over applied
        drive speed, not held by the obstacle side; anything else restarts it. Trimmed from the old end only while the
        rest still spans STALL_WINDOW_S and holds STALL_COMMANDED_M (Codex PR-b round 16 P2-4)."""
        now_s = float(now_s)
        if self._written <= 0.0 or self._obstacle_owned or self._end_hold:
            self._clear_mid()
            return TickResult(tracking)
        if self._mid_last is not None and now_s - self._mid_last > MID_GAP_S:
            self._clear_mid()
        step = 0.0 if self._mid_last is None else self._written * (now_s - self._mid_last)
        self._mid_last = now_s
        self._mid.append((now_s, step, self._odom))
        commanded = sum(c for _, c, _ in list(self._mid)[1:])  # asked after the window's oldest sample
        while (len(self._mid) > 2 and now_s - self._mid[1][0] >= STALL_WINDOW_S - 1e-9
               and commanded - self._mid[1][1] >= STALL_COMMANDED_M - 1e-12):
            self._mid.popleft()
            commanded -= self._mid[0][1]
        moved = abs(self._mid[-1][2] - self._mid[0][2])
        if (now_s - self._mid[0][0] >= STALL_WINDOW_S - 1e-9 and commanded >= STALL_COMMANDED_M - 1e-12
                and moved < STALL_RATIO * commanded):
            if self.swing_release is not None and self.swing_release(now_s, phase, tracker, "stall_watch",
                                                                     self._mid[0][0]):
                # the halved creep's leg goes back to its creep first: no stop, a whole window again (the same stall
                # after it stops as before)
                self._swing_released_tick = self._ticks
                self._clear_mid()
                return TickResult(tracking)
            if reason == "end_stall" and self._rolls_in(now_s, phase, tracker, raw, remaining):
                return TickResult(tracking)
            return self._stop(reason, now_s, phase, tracker, remaining, raw, tracking)
        return TickResult(tracking)

    def _stop(self, reason, now_s, phase, tracker, remaining, raw, tracking, end_hold=False, stood=False) -> TickResult:
        self.stop = {"reason": reason, "phase": phase, "leg": int(tracker.leg_index), "t": float(now_s),
                     "remaining_m": remaining, "failure": raw.failure,
                     "position_error_m": float(raw.position_error_m), "yaw_error_rad": float(raw.yaw_error_rad),
                     "end_hold": bool(end_hold), "stood": bool(stood)}
        self.records.append(dict(self.stop))
        self._stop_tick = self._ticks
        return TickResult(replace(tracking, status="braking", speed_mps=0.0), hold=True)


__all__ = ["CUSP_NEAR_M", "END_HOLD_S", "END_WINDOW_M", "MID_GAP_S", "ROLL_MORE_S", "STOOD_S", "STALL_COMMANDED_M", "STALL_RATIO", "STALL_PROGRESS_M", "STALL_WINDOW_S", "RealCuspMonitor"]
