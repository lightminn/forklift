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
``force_replan`` are never set."""

from __future__ import annotations

from collections import deque
from dataclasses import replace

from forklift_core.control.cusp_stall import TickResult

CUSP_NEAR_M = 0.05  # the watch's reach before a cusp: wider than the tracker's 8 mm brake window (a 2 cm stall too)
STALL_WINDOW_S = 2.0
STALL_PROGRESS_M = 0.01


class RealCuspMonitor:
    latch = None  # no Isaac latch: the core's latch reads stay off

    def __init__(self) -> None:
        self.stop: dict | None = None  # the stall being held (reason, errors), None when none
        self.records: list = []
        self._key = None
        self._progress: deque = deque()
        self._obstacle_owned = False

    def note_obstacle(self, owned: bool) -> None:
        """The loop's last tick: the obstacle side held the truck at zero (the permission's zero limit, its hold, or a
        layer stop). That stop is the layer's, not a cusp stall (the Isaac monitor's ownership branch): the progress
        window restarts after it (Codex PR-a independent round 1 P2-2). A tracker failure is still a stall."""
        self._obstacle_owned = bool(owned)

    @property
    def obstacle_owned(self) -> bool:
        """The last tick's obstacle-side stand (``note_obstacle``): a release is not asked or taken on it."""
        return self._obstacle_owned

    # --- the core's contract ----------------------------------------------------------------------------------------
    def holds_observe(self) -> bool:
        return False

    def handed(self, phase: str):
        return None

    def shift_time(self, length_s: float) -> None:
        """A mission pause ended: the progress window's times move by it (no stall is judged across a pause)."""
        self._progress = deque((t + float(length_s), p) for t, p in self._progress)

    def reset(self) -> None:
        self.stop, self._key = None, None
        self._progress.clear()

    def tick(self, now_s, phase, tracker, raw, tracking, **_) -> TickResult:
        key = (phase, id(tracker), int(tracker.leg_index))
        if key != self._key:
            self.reset()
            self._key = key
        if self.stop is not None:
            return TickResult(replace(tracking, status="braking", speed_mps=0.0), hold=True)
        poses = tracker.path_arrays()[0]
        at_cusp = int(tracker.leg_end_index) != len(poses) - 1
        remaining = float(tracker.leg_remaining_m())
        if at_cusp and getattr(raw, "cusp_pending", False) and raw.status != "failed":
            # a cusp heading miss the tracker holds for judgement (the real core's real_cusp_release_rad): published
            # at once under its own reason, the only stop the loop may release to the next leg (real cusp continue)
            return self._stop("cusp_pending", now_s, phase, tracker, remaining, raw, tracking)
        if not at_cusp or remaining > CUSP_NEAR_M or (self._obstacle_owned and raw.status != "failed"):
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
            reason = "no_progress"
        if reason is None:
            return TickResult(tracking)
        return self._stop(reason, now_s, phase, tracker, remaining, raw, tracking)

    def _stop(self, reason, now_s, phase, tracker, remaining, raw, tracking) -> TickResult:
        self.stop = {"reason": reason, "phase": phase, "leg": int(tracker.leg_index), "t": float(now_s),
                     "remaining_m": remaining, "failure": raw.failure,
                     "position_error_m": float(raw.position_error_m), "yaw_error_rad": float(raw.yaw_error_rad)}
        self.records.append(dict(self.stop))
        return TickResult(replace(tracking, status="braking", speed_mps=0.0), hold=True)


__all__ = ["CUSP_NEAR_M", "STALL_PROGRESS_M", "STALL_WINDOW_S", "RealCuspMonitor"]
