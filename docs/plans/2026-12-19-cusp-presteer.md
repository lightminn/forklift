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
   stale read or play gate wait; permit READY or DRIVING). No deferral for the play compensation and no call of
   `presteer_target()` / `outside_auto()` here (plan r2 P2-2: `outside_auto` sets `_settled`): with the contact side
   unknown `wheel_range` spans the whole play, so the error is above 0.05 and the stage is installed -- inside it the
   core's own standing presteer learns the side first (`_real_play_target` runs it on a `standing_steer_t` tick, as
   for the blocked stage, Codex blocked r5), and the stage cannot end on the motor angle meanwhile (the play's range).
   Every leg counts: the first leg of the stage, a leg after a cusp, the first leg of a replanned path.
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
   (16 mm lateral: -0.3616 to +0.3616); `since_s` stays the install's. The limit is checked before success (r4 P2-4). A tick without a valid request keeps the last.
   While the core's play presteer turns the motor to its temporary target the wheel range stays wide, so the stage
   does not end `steered` on it.
4. **The end**: every angle the wheel may hold within `done_rad` = `creep_threshold_rad` (0.05) of the current target.
   Below 0.05 the core does not creep (`speed_chain`); #1019 halves only when the compensated error is above it.
   The stage ends on the tick it is within (as the blocked stage): the first DRIVE after it is the leg's normal one.
   **Not kept to the first move** (plan r2 P2-4 tried it, dropped after Codex rounds 4-6): holding the stage until the
   first moving DRIVE is written raised six P2s in three rounds (the axis watch of a later wait, a dropped or held
   first move, a timeout after a finished re-steer, the blocked replan's hand-over loop). What it guarded -- the
   request's curvature flipping by a SLAM correction between `steered` and the first move -- leaves that leg where the
   option off leaves every leg (it drives off with the error, the creep and #1019's half), never worse than off.
5. **Time limit** (Codex point 3, plan r1 P2-7): `CUSP_PRESTEER_MAX_S = 10.0` s of work time from the install
   (`work_elapsed` leaves out only registered waits and pauses: the snapshot output waits that slow the slew count, so
   this is not 10 s of steering). The outcome is decided once: at the limit `outcome = "timeout"` and the warning;
   from then on no steering and no `steered`, only the hand-over grace (`BACKOFF_HAND_GRACE_S`, 5 s) while the axis
   watch is on, then the stage is cleared and the leg goes on as today. Never a stop.
6. **The cusp monitor** (Codex point 2, plan r1 P2-4, r2 P2-3): on every tick that starts with a cusp stage in the
   slot (installed on an earlier tick, whatever this tick's frame: a stage frame, a play segment wait, another hold)
   the loop calls `monitor.note_stand()` before `note_request`: it clears the cusp progress window, the mid window,
   the end watch (`_end`) and the end-hold mark (`_end_hold`, which a leg switch's `reset()` does not clear), so neither
   a short middle leg's `no_progress` nor a short last leg's `end_stall` / arrival starts from the stand. The stage is
   bounded by its 10 s limit (plus the 5 s hand-over grace), so the watch is back after at most 15 s of work time. No
   permission is asked during a stage frame, so no end hold of the new leg is wiped. Before the install (the first
   valid request not come yet, e.g. a play segment wait) the monitor works as today -- not changed by the option.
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

Frame record (plan r2 P2-5): with the option on, a frame the stage made carries `presteer: {"leg", "step"}`
(`stop` / `hand` / `steer`) in its `frame_queued` row, so the HIL ties steering DRIVEs to the leg after a cusp.

Not changed (plan r2 P1-1, answered): the wait's axis watch at a new leg's first DRIVE when no stage is installed
(error under 0.05) is the loop's as today -- the option adds no wait there. Inside a stage the existing `hand` step
ends the watch before any steering and before `steered` (the stage's own `stop` frames start one).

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
  6. the play compensation on with the contact side unknown: the stage is installed, the core's standing presteer runs
     inside it, and the stage does not end `steered` before the side is known.
  7. the request's curvature flips while standing (a lateral pose step): the stage steers to the new target and ends
     `steered` against it; and after `steered` the first moving DRIVE replaced by a wait with the target flipped: the
     stage steers again before the truck moves.
  8. error under 0.05: nothing installed.
  9. off: frames byte-identical to bebcd919c's for the same deterministic rig runs (a cusp transport and the blocked
     backoff case), compared with the base tree's frames, not with an option-less run of this tree.
  10. a blocked backoff stage installed during a cusp stage replaces it: the cusp stage `ended` (`blocked`), the blocked
      warnings unchanged; after a blocked stage's timeout no cusp stage on that leg.
- HIL `tests/integration/test_real_run_hil_transport_cusp_presteer.py`: full transport with the option on, judged on a
  leg **after an actual cusp** (`stage_of_frames`): zero-wheel steering DRIVEs written on it, then moving DRIVEs; at
  least one `steered`, no `timeout`; no cusp `no_progress`, no `end_stall` arrival, no `stalled` replan, no emergency;
  mission done. The steering DRIVEs are found by `frame_queued`'s `presteer.leg >= 1` and their `frame_written`.
- The stage helper of the unit tests keeps the ending tick's frames apart (plan r2 P2-6): the stage's own frames have
  zero wheels, the ending tick may drive.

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

### Result (2026-12-19) and decision

The first six runs (`test_runs/mdp`, ws1 30286-30296) were made without `MOCK_KIND` on a day registered with the
bundled pallet: the world and the judgement simulated a 0.6 x 0.8 m pallet that the planner, keeping the registered
0.295 x 0.455 m one clear, never knew (w7's first drop read `collision`, `truck_to_it_after_m` 0; #1031 now reads the
kind from the day). They also shared one day folder, so only w7 off and on ran. The runs below are the ones with the
sizes matching (`test_runs/mdq`, r = f26f0215d, ws1 30297-30301, a day folder per run); every one finished both
carries, `collision: false`.

| run | cusp stops (replans) | heading at the stops | ended | stages / steered / timeouts | stood |
|---|---|---|---|---|---|
| w7 off | 3 (3) | 0.051, 0.083, 0.015 rad | 1759 s | -- | -- |
| w4 off 1 | 1 (0) | 0.040 rad | 1564 s | -- | -- |
| w4 off 2 | 0 | -- | 1567 s | -- | -- |
| w4 on 1 | 2 (2) | 0.052, 0.046 rad | 1894 s | 17 / 17 / 0 | 12.4 s |
| w4 on 2 | 0 | -- | 1813 s | 15 / 15 / 0 | 11.0 s |

The stages work as written (each steered within a second, no timeout), but they took no cusp stop away (off 1 and 0,
on 2 and 0, within run-to-run differences) and both runs on ended about 290 s (18 %) later, of which standing is 11-12 s;
the rest was not looked into. Decision (lead 2026-12-19): `real_cusp_presteer` stays off. The open round-10 P2 (a
residual steering error with frequent snapshot waits holds the truck) is to be settled only if it is ever turned on.

With the sizes matching, w4 off ended its cusps with 0-1 stops; 30124's failed floor return (0.6 x 0.8 m world on the
same bundled registration) may have had the size mismatch in it too. Noted only, not followed up.

## Self-review

(filled after the Codex round)
- Codex plan round 1: P1 x1 (the shared slot's warning path reads the blocked stage's `count` / `noted` -> KeyError,
  emergency: the note branches on `kind`), P2 x7 (the leg-switch tick's residual speed; the play presteer decided after
  the judge point; the previous leg's end watch survives a leg switch; a fixed target can flip while standing; the
  order against a blocked stage and its timeout; timeout and steered both possible; tests that could pass without the
  rule). All taken in above.
- Codex plan round 2: P1 x1 (the axis watch when no stage is installed: answered as unchanged by the option, the
  stage's own steps hand over), P2 x5 taken in: no deferral and no `outside_auto` call at the judgement (the stage
  takes the play presteer inside it), `note_stand` on every tick with a stage in the slot (play segment waits inside
  it), the slot kept to the first move with a re-check while standing, the `presteer` frame field for the HIL, the
  unit helper's ending tick. Left as today (not changed by the option): a play segment wait before the first valid
  request of a short leg.
- Codex plan round 3 (against the plan and the first implementation a4a5ee261): P1 x1, P2 x6, taken in:
  past the limit a stage whose own wait started an axis watch sends the hand-over frame (wheels 0 at the held
  steering) until the watch ends, never a normal DRIVE while it is on (P1); with the play compensation on and the
  contact side unknown the stage is installed whatever the error and never ends `steered` before the side is known
  (P2-2); the leg switch is read from the tracker and leg before this tick's `follow` (P2-3); a `steered` stage ends at
  the first moving DRIVE written for the leg, not at the first tick not standing (P2-4); `note_stand` only while the
  stage steers (outcome open or a re-steer), so a steered stage waiting for its permission keeps the leg's end hold
  (P2-5); the first `steered` is provisional and noted at the first move, a re-steer that runs out is `timeout` (P2-6);
  the HIL takes `purpose: drive` steer frames of a leg whose stage ended `steered` (P2-7).
- Codex rounds 4-6 on the implementation: r4 P1 x1 / P2 x4 (the hand-over after steered, a dropped first move, a stale
  blocked stage before the judgement, the limit before a late success, the HIL tied by the stage's install time
  `stage_s`); r5 P2 x1 (the mock_ops env line unquoted); r6 P2 x4, all from keeping the stage to the first move --
  that part is dropped (section 4), the others taken in.
- Codex round 7: P1 (a wait after `steered`, before the leg's first move, whose axis watch is on when the permission
  allows the move: the move would trip it) -- the loop keeps the steered leg (`_presteer_after`, tracker, leg,
  mission, the stage's install time) until its first moving DRIVE is written; on such a tick, after the permission,
  the frame is the hand-over (wheels 0 at the held steering) and the next tick drives. The permission is asked first,
  so an occupied cell holds as before (no hold / hand alternation). P2 (the HIL's move from a replaced path) -- a moving
  DRIVE of that leg is marked `presteer.step: move` with the stage's install time, and the HIL ties by it.
- Codex round 8: P1 (a wait after the first move, the steering still on its way) -- the hand-over is kept for the
  whole steered leg, not only before its first move; P2 -- a stage frame keeps its own mark, `move` only on the
  leg's moves until one is written.
- Codex round 9: P2 (the leg-wide hand-over spent every resume from a short snapshot wait, losing its roll-on; with a
  wait every other tick the truck never moved) -- the hand-over only where this tick's motor steering (through the
  play compensation when on) is more than half the watch's tolerance (0.01 rad) from the watch's start: the trip it
  prevents; a snapshot wait mid-drive keeps its steering and rolls on as before.
- Codex round 10 (the last round, lead 2026-12-19: P1 only, P2 with the decision to turn it on after the mock days):
  P1 (outside the AUTO angles the frame's steering settles in first, so the trip check read the wrong target) -- the
  check follows the core's `_real_play_target`: the contact side unknown counts as a trip, a wheel outside the AUTO
  angles (with the settled band, read without touching `_settled`) goes through `settle_target`, then `motor_target`.
  P2 left open: a residual steering error above 0.01 rad with a snapshot wait every other tick hands over on every
  allowed tick, so the steering is held and the truck does not move (off moved 19.5 mm in 4 s). To be settled before
  the option is turned on.
