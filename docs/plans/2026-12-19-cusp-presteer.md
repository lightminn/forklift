# Cusp presteer: stand and steer before a transport / return leg drives off (`real_cusp_presteer`)

Lead assignment 2026-12-19: build the stand-and-steer rule now, **off by default**. Turning it on is the lead's
decision after the mock days below. Scope: the five Codex points of the 2026-12-18 swing creep review
(`docs/plans/2026-12-18-swing-creep.md`, "미룬 것"), all of them.

## Why

Mock day 30124's failed return (and 29995's cusp stops) came from the S legs: the leg after a cusp drives off at the
creep while the steering still points the other way. With the snapshot waits slowing the steering slew to
0.06–0.11 rad/s, the truck rolls 5–9 cm under opposite steering and loses heading. #1019 halves that creep while the
steering swings; it does not remove the roll. Standing still while the steering swings does.

## Rule

Option `real_cusp_presteer` (`--cusp-presteer off|on`, default off; `RunPaths.cusp_presteer`; real loop only; the
head row records it). On, in `transport` and `return_home`:

0. **Order inside the tick** (Codex plan r1 P2-6): first the existing stage is checked (phase, tracker object,
   mission and, for a cusp stage, leg index; a stale stage is noted `ended` and cleared), then a new leg is judged,
   then `_backoff_steer` runs. A leg whose tracker a blocked backoff stage was installed for counts as judged (the
   blocked stage owns its start; after its timeout no cusp stage follows on that leg). The tracker is held by object
   (compared with `is`), not by `id`, as #1019's leg key does.
1. **When it is judged** (Codex point 4, plan r1 P2-2/P2-3). Once per leg key `(mission_id, phase, tracker, leg_index)`,
   on the first loop tick where all hold: `tracking.status == "tracking"`; `abs(requested_speed) >= 1e-3` m/s with the
   sign of the new leg's direction (`tracker.leg_ahead()[1]`) -- the leg-switch tick returns a residual speed like
   1.7e-18 with the old leg's straight target, and is never it; the leg index is the same as on the previous tick;
   no `dwell_hold`, `safety_hold` or `cusp_hold`; the same gate as the blocked stage (no arrival wait, plan wait, pause,
   stale read or play gate wait; permit READY or DRIVING); and the play compensation is not about to steer to a
   temporary target -- `play.active and (not play.contact_known or play.outside_auto(q))` defers the judgement (both are
   read-only; `presteer_target()` changes state and is not called here). Every leg counts: the first leg of the stage,
   a leg after a cusp, the first leg of a replanned path.
2. **Whether it stands**: the steering error at that tick -- every angle the wheel may hold (`play.wheel_range` with the
   play compensation on) against `steering.angle(curvature)` of the tracker's request -- above `creep_threshold_rad`
   (0.05). Otherwise nothing is installed and the leg goes on as today.
3. **The stand** reuses the blocked escape's standing steer (`RealLoop._backoff_steer`, Codex point 1): the stage goes
   into `core.backoff_steer` with `kind: "cusp"`, the tracker object, `leg`, `kappa_inv_m`, `since_s`, `max_s`,
   `done_rad`, `noted`, `outcome`. The same procedure then runs:
   `stop` (wait frames until no motion frame is outstanding and the encoders are still) → `hand` (while the wait's axis
   watch is on, a zero-wheel DRIVE at the held steering ends it; again after any return to wait) → `steer` (zero-wheel
   DRIVEs toward the target, the lift held at its measurement, no permission asked) → the end.
   **The target follows the tracker** (plan r1 P2-5): on every tick with a valid request (as in 1, without the
   once-per-leg part) `kappa_inv_m` becomes that request's curvature -- a SLAM correction while standing can flip it
   (16 mm lateral: -0.3616 to +0.3616); `since_s` stays the install's. A tick without a valid request keeps the last.
   While the play compensation steers to a temporary target (the deferral condition of 1), the stage neither steers
   nor ends `steered`.
4. **The end**: every angle the wheel may hold within `done_rad` = `creep_threshold_rad` (0.05) of the current target.
   Below 0.05 the core does not creep (`speed_chain`); #1019 halves only when the compensated error is above it.
5. **Time limit** (Codex point 3, plan r1 P2-7): `CUSP_PRESTEER_MAX_S = 10.0` s of work time from the install
   (`work_elapsed` leaves out only registered waits and pauses: the snapshot output waits that slow the slew count, so
   this is not 10 s of steering). The outcome is decided once: at the limit `outcome = "timeout"` and the warning;
   from then on no steering and no `steered`, only the hand-over grace (`BACKOFF_HAND_GRACE_S`, 5 s) while the axis
   watch is on, then the stage is cleared and the leg goes on as today. Never a stop.
6. **The cusp monitor** (Codex point 2, plan r1 P2-4): after a tick whose frame was this stage's (`stop` / `hand` /
   `steer`) or a deferral tick, the next tick calls `monitor.note_stand()`: it clears the cusp progress window, the mid
   window, the end watch (`_end`) and the end-hold mark (`_end_hold`, which a leg switch's `reset()` does not clear),
   so neither a short middle leg's `no_progress` nor a short last leg's `end_stall` / arrival starts from the stand.
   The swing creep's no-motion run sees no command and is untouched. The monitor's release (`_cusp_obstacle`) is not
   changed.

Blocked escape first: a blocked backoff stage installed while a cusp stage runs replaces it -- the cusp stage is noted
`ended` before the slot is written (core.py blocked install, and the mission-end reset); a cusp stage is never
installed over a blocked one.

## Records (Codex point 5)

- Warning `cusp_presteer` (key `(phase, id(tracker), leg, status)`, one per status per stage): `install`
  (`error_rad`, `target_rad`, `wheel_rad`, `leg`), `steered` (`elapsed_s`, `wheel_rad`, `target_rad`), `timeout`
  (`elapsed_s`, `wheel_rad`, `target_rad`), `ended` (`why`: leg / tracker / phase / mission / blocked / mission_end).
  `core.backoff_steer_note` branches on `kind` before it reads a field (plan r1 P1: the blocked stage's `count` and
  `noted` are not a cusp stage's); the cusp stage's intermediate statuses (`stop_wait`, `hand_over`, `steer`) are not
  warned, only counted into `stand_s`. The blocked stage keeps its own `backoff_steer` warnings unchanged.
- Mission result `cusp_presteer`: `{legs, steered, timeouts, ended, stand_s}` (only with the option on).
- Console text for the warning (realpanel WARN_TEXT).

Off: no stage is ever installed, `_backoff_steer` runs on `.get` defaults equal to today's constants, no result key
and no head-row change beyond `cusp_presteer: "off"` -- the frames are byte-identical. The Isaac runner does not run
the real loop, so no replay gate is needed; the affected tests by import grep and the HIL are.

## Tests (first)

- `tests/unit/live/test_real_loop_cusp_presteer.py` on the real-loop rig (plan r1 P2-8: `transport_cusp(yaw_c=0.0)`, a
  normal cusp, with the steering error put in by the rig's measured angle; a three-leg `CuspPath` where a short middle
  leg is needed; the measured angle held fixed where the steering must not converge):
  1. on, the leg after a cusp with the wheel 0.4 rad from its target: wait frames until still, zero-wheel steering
     DRIVEs, `install` then `steered`, then the first moving DRIVE; no `cusp_stall`.
  2. the axis watch on at the stage's start: a zero-wheel DRIVE at the held steering first, steering only after the
     watch ended (the blocked tests' 657–680 case).
  3. a short middle leg (next cusp 4 cm away) and a short last leg (4 cm), each standing 6 s after the previous leg's
     last tick had an end hold: no `no_progress`, no `end_stall`, no arrival while standing.
  4. the measured angle held fixed: `timeout` at 10 s work time, no `steered` after it, the leg drives; no stop.
  5. the leg-switch tick's residual speed (1.7e-18 with the old straight target) does not judge the leg; the first
     valid request does.
  6. the play compensation on with the contact side unknown: the judgement waits for the play presteer and the stage
     does not end `steered` on its temporary target.
  7. the request's curvature flips while standing (a lateral pose step): the stage steers to the new target and ends
     `steered` against it.
  8. error under 0.05: nothing installed.
  9. off: frames byte-identical to bebcd919c's for the same deterministic rig runs (a cusp transport and the blocked
     backoff case), compared with the base tree's frames, not with an option-less run of this tree.
  10. a blocked backoff stage installed during a cusp stage replaces it: the cusp stage `ended` (`blocked`), the blocked
      warnings unchanged; after a blocked stage's timeout no cusp stage on that leg.
- HIL `tests/integration/test_real_run_hil_transport_cusp_presteer.py`: full transport with the option on, judged on a
  leg **after an actual cusp** (`stage_of_frames`): zero-wheel steering DRIVEs written on it, then moving DRIVEs; at
  least one `steered`, no `timeout`; no cusp `no_progress`, no `end_stall` arrival, no `stalled` replan, no emergency;
  mission done.

## Mock days (lead's check)

Option on, compared with the same placement off. 30124's stand cannot run on main (RAISED_DROP is off), and the
comparison is about the floor return's short S legs, so its first carry goes to the same place on the floor (lead
2026-12-19) -- with the second drop at 5.0 instead of 5.2 that is 29995's placement (w4: (4.0, -1.5, -90 deg) and
(5.0, -1.5, -90 deg) on the floor). So one placement, play 0.0585 + compensation 0.045, swing creep on (main's
default): presteer off and on, twice each, against 29995 (swing off, presteer off) and 30136 (swing on). One run each
cannot tell the rule from run-to-run differences (30136's note).

w4 finished both carries both times, so it cannot show a failure going away. Added (lead 2026-12-19): w7's short return
S legs -- first carry (3.6, 0, 0) -> (5.0, -1.5, -90 deg) (5.0 instead of 5.2: 5.2's drop search is the console's
open failure, ws1 30127), second carry the pallet at (4.0, -1.5, -90 deg) -> (3.6, 0, 0); presteer off once, on once.
Six runs, each alone, in this order: w7 off, w7 on, then w4's four.
Read: cusp stops, heading loss at each stop, replans, `cusp_presteer` installs / steered / timeouts and stand time,
truth heading error at the leg ends.

## Self-review

(filled after the Codex round)
- Codex plan round 1: P1 x1 (the shared slot's warning path reads the blocked stage's `count` / `noted` -> KeyError,
  emergency: the note branches on `kind`), P2 x7 (the leg-switch tick's residual speed; the play presteer decided after
  the judge point; the previous leg's end watch survives a leg switch; a fixed target can flip while standing; the
  order against a blocked stage and its timeout; timeout and steered both possible; tests that could pass without the
  rule). All taken in above.
