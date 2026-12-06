# Refusal bundle 4: insert end, tracking, lift (2026-12-07)

Lead assignment 2026-12-07, from the pipeline's confirmed table (`refusal_decisions_final.md`, lead 2026-12-05, Codex
cross-checked) and the user's 2026-12-05 rule: an accuracy or evidence shortfall is a warning (one screen line, one
record line, no new confirmation step) and the scenario goes on. A physical collision judgement and the basic
protections still stop.

Scope:
- Real truck only (`options.real_vehicle`). Every new hook call, sensor read and record key sits behind it. The per-mission
  state clears at the mission's end. The simulation and the recorded runs keep their behaviour (runs29 29/29).
- Warnings go through the loop's `warn(t, kind, values, key)` (`hooks.warn`, PR-b 1), with the numbers in the row.

## The physical guard these conversions rely on

On A, the collision judgement around the pallet is the **active D5 pocket check** (`pocket_check.limit`):
- the truck's fork and body boxes must stay inside the insertion volume V, in voxels certified free;
- a box that meets a seen obstacle stops (`pocket_obstacle`);
- a box that leaves V stops (`outside_v` / `leaves` in its `last_fail`): the forks would meet the pallet.

On C, the guard is the loop's transition fit check (`c_transition_check`: `insert_start_misaligned`, `insert_yaw_bound`,
`past_forward_limit`) and its per-write checks. Under the operator's D5 bypass, A has neither, so nothing below relaxes
a stop under that bypass.

## 1. Insert end `insert_end:pose_out_of_range` (A)

Today `core._real_insert_end` ends A with `recovery_required / insert_end:pose_out_of_range` when the stand at the insert
end is outside the insert tracker's tolerance. C already warns.

After: with an active D5 check (not the bypass), A takes C's form:
- `insert_end_off_target` {along_m, across_m, yaw_rad} goes in the mission state with a warning, and the lift goes on;
- the standing pose is still judged by the check right after (item 4's split): a box out of V or an obstacle stops;
- the lift operator check is the "pallet came up" judgement;
- a shallow lift is the P5b 19th edition's lead-approved warning, with no tilt detection as a stated operating risk (the
  pipeline's suggestion of an operator confirmation for a short depth is left out: it would be a new confirmation step).

Under the bypass, A keeps today's stop.

## 2. Tracking `endpoint_heading` at a final leg end (approach, insert)

Today a real-truck final leg end outside its heading tolerance fails the tracker, and `command()` ends with
`Tracking failed in <phase>`. Already handled elsewhere:
- PR-b's endpoint branch warns at the transport core's final goals (transport, return_home, withdraw);
- the real cusp monitor owns every cusp miss (`_cusp_stand`, the stop replan).

After, on the real truck, for A and C (B's approach end has its own `b_off_path` end and stays as it is), a final
`endpoint_heading` that is not `off_path` in **approach** or **insert** is handled like PR-b's endpoint branch:
1. wheels 0 from the tick it is seen (`endpoint_stop_t`);
2. a 1 s stand on the loop's measured stand (`still_since`);
3. `endpoint_off_tolerance` {phase, position, yaw, failure};
4. the arrival where it stands.

The arrival leads to the physical guard:
- approach -> C's transition check (fit at the measured stand), or A's insert under the active D5 check, whose
  out-of-V or obstacle answer holds and then ends the run as today (`pocket_stop`);
- insert -> `_real_insert_end` (item 1).

A under the D5 bypass keeps today's stop.

Out of this bundle:
- approach cusps: the cusp monitor's, and so its owner's;
- extract: full transport only, the transport core's;
- `cross_track`: its own bundle.

## 3. Lift reach: the raise's target residual

Today `_operator_reached("lifted")` asks |lift - lift_target_m| <= `LIFT_REACH_M` (5 mm); a lift that does not get
there within `LIFT_REACH_LIMIT_S` (10 s) ends with `Lift did not reach its position`.

After, for the raise only (`settled` and `withdrawn` keep their 12 mm and standing conditions, the lower keeps target 0
-- the lead's "not a blanket 5 mm relaxation"):
- **Residual stand.** A raise has stopped short of the target or gone past it when all of these hold:
  - the measured lift stands still: within `LIFT_STILL_M` = 2 mm over the last `LIFT_STILL_S` = 1 s of work time;
  - it is above the floor band (> 0.012 m);
  - it is more than 5 mm from the target.

  The core then takes that height as `accepted_m`, gives a `lift_target_residual` warning {measured_m, target_m,
  residual_m}, and opens the operator check in **residual mode**.
- **The mode is in the request's key** (`_operator_key`: the mode and the accepted height in mm). Its precondition is
  the same stand: within 5 mm of `accepted_m`, still standing (2 mm over 1 s), above the floor band.
  - `operator_watch` and the lift tick judge the same mode and the same precondition.
  - A move breaks the stand and drops the request and its answer (`dropped:precondition`).
  - A lift that comes within 5 mm of the target turns to the normal mode, which is a new key: the old serial and its
    answer are dropped.
- **Freshness.** The lift reading's freshness is the loop's STATE protection: a stale STATE stops the run before the
  core reads it.
- **Unchanged:**
  - the lift command stays at `lift_target_m` (the actuator keeps its own target);
  - the operator's reject still ends the mission;
  - the 10 s limit stays for a lift that never leaves the floor band or never stands still (a real stall or a fault);
  - S10 records the measured lift after a valid confirmation.
- **Out of this bundle: the loaded wait.** `loaded_lift_band` opens only on a new loaded-state mission, never inside
  the same mission's lift -> extract. That path is the transport core's, so it goes to the pipeline: a residual lift
  carried into a loaded restart waits against target - sag +- 10 mm there.

## 4. Pocket: collision vs evidence

The D5 check's answers split three ways:
- **collision**: `pocket_obstacle`, `pocket_invalid:*`, `pocket_check_refused:*`. These stop as today.
- **evidence short**: `pocket_unverified`, `depth_stale`, and the still-frame wait (`pocket_settle`).
  - `depth_stale` is answered before any box is judged, and `pocket_unverified` explains only the first failing box.
    So neither says by itself that the geometry is clear.
- **no check at all**: the first frame never taken (`pocket_first_frame*`). This stays a stop: there is nothing to judge
  a collision with.

**Retry.** The existing hold is the retry: wheels 0 and up to 5 s of work time (`zero_since`, the `pocket_stop` timer),
with the depth feed taking every new frame as today (a 30 fps feed gives many).

**Fallback.** When that 5 s ends on an evidence-short reason, the mission enters `pocket_fallback` instead of
`pocket_stop`, and records a `pocket_evidence_short` warning {phase, reason, frames_read, held_s}. In the fallback:
- **The check stays installed and fed:** depth, the obstacle latch, the forget on a generation or correction change.
- **Each direction's answer** in `_pocket_query` and at the insert end is:
  - the normal answer when it is > 0 (capped at 0.06 m/s);
  - 0 with `pocket_obstacle` when the obstacle latch is set;
  - otherwise a **geometry-only answer** from a new `PocketCheck.geometry_limit(now_s, rear, curvature, direction,
    speed, lift)`.
- **`geometry_limit`** walks the whole stop arc for that direction at the fallback speed (0.06 m/s), as `limit` does.
  - Each sample checks **every** box with `MemoryBox.inside_volume(box, region)`: the voxels it overlaps inside the
    region are all in V, and it leaves the grid only where `contained` allows it.
  - Certification and freshness are not asked.
  - It returns `(0.06, "pocket_fallback")` when the whole arc passes, else `(0.0, "pocket_outside_v")` with the box,
    the arc position and the pose.
  - The answer is a return value, never the shared `last_fail`.
- **Every direction** the motion may take is judged so (the per-direction query stays). A standing truck whose possible
  motion spans both directions can restart only when both arcs pass the geometry.
- **The still-frame wait** (`await_still_frame`) is released.
- **The cap.** The loop's `_speed_cap` applies 0.06 m/s while `pocket_fallback` holds, and the residual-output hold is
  unchanged.
- **Out-of-V or obstacle in the fallback:** the answer is 0, and the same 5 s `zero_since` timer then ends the run as
  `pocket_stop` with that reason (the timer restarts at the fallback's entry).
- **A forget** (generation or correction change) ends the fallback. Its evidence-short hold must run its 5 s again
  before the fallback comes back.
- **At the insert end:** the same split. An evidence-short stand holds; once the 5 s pass, the standing pose's geometry
  answer at speed 0 (the sample at the pose) decides: inside V and no obstacle lifts with the warning, otherwise the
  end stops as today.

`pocket_fallback` is per mission. It is independent of the session's `d5_pocket` toggle and clears at the mission's
end. `geometry_limit` is a new method, so the simulation's calls, answers and records are unchanged. C is unchanged
(its check is already the bypass form on its c_region).

### A's approach end into the insert (order)

The accepted arrival changes nothing in the existing order:
1. the transition into the insert sets `await_still_frame` as today;
2. no output is written until the still frame or the fallback releases it;
3. the first non-zero DRIVE passes `_pocket_query` -- normal (certified) or fallback (geometry over the whole arc) --
   for every possible direction.

So an approach end that points the forks out of V is held at 0 by the geometry, and its 5 s timer ends the run.

## Order with the pipeline

Until PR-c1 merges, it owns:
- the real loop's cycle order;
- `_control_and_output`'s C1 stop;
- `_transmit`'s `_written_all`;
- core `_direction_limits`' `limit_basis`.

This bundle touches other places:
- core: `_real_insert_end`, `command()`'s tracking end, the endpoint branch, the lift operator gate, the pocket hold
  and `_pocket_query`;
- `sim/isaac/pocket_check.py`: the new `geometry_limit` (the existing methods untouched);
- `insertion_clearance.py`: the new `inside_volume`;
- the loop: `_speed_cap`.

The pipeline confirmed none of these overlap (2026-12-07). The merge goes after PR-c1's.

## Tests (first)

Unit, on the real loop rig and core rigs, with a stub depth check (the default HIL assembly has no D5 depth source):
- A insert end off target with an active check: warning, then lift;
- the same with the check reporting out-of-V: stop;
- the same under the bypass: today's stop.
- A and C approach final heading miss: stand, warning, arrival; under the bypass: stop; B unchanged.
- lift stopped short:
  - warning, then the residual-mode check opens at the accepted height;
  - a drift off it drops the request and its answer;
  - reaching the target is a new (normal) key;
  - a lift that never left the floor band, or never stood still: 10 s end.
- pocket, on a real `PocketCheck` where it matters (the real frame key path), not only a stub:
  - an evidence short hold of 5 s enters the fallback: 0.06 cap, warning;
  - `depth_stale` with a box out of V on the arc: 0 then `pocket_stop`;
  - a later box on the arc out of V while the first is only uncertified: 0;
  - an obstacle after the fallback: stop;
  - a standing truck with both directions possible: restarts only when both arcs pass;
  - a forget ends the fallback;
  - the insert end: inside V lifts with the warning, out of V stops;
  - the fallback clears at the mission end.
- The simulation path: unchanged (no new keys).

## Gates

- ws1 targeted tests;
- runs29 replay gate (`SETUP_INPUTS=recorded`);
- the operating HIL;
- Codex plan and implementation review to "New P1/P2: none";
- full ws1 pytest on the final tree.

## Self-review

| Review | Findings | Taken |
|---|---|---|
| Codex plan round 1 | **P1:** the automatic switch to the bypass object removes the collision check around the pallet (the bypass answers clear, the depth feed stops, the region's cells are free); A has no fork-engagement guard of C's kind, so relaxing the approach-end heading and the insert-end pose under the bypass could insert or lift in contact; `pocket_unverified` mixes evidence and out-of-V. **P2:** approach cusps are the cusp monitor's; `accept_endpoint` would have to re-judge the pose and wait for the grid; a lift accepted at 13 mm can drift and stay inside +-5 mm, and the command keeps the target; `frames_read` counts duplicates, and 1-2 frames then silence never closes the retry; operator bypass vs automatic fallback lifetime and tests. **P3:** replay boundary, clearing per mission. | The fallback keeps the check installed and fed, and relaxes only an evidence-short answer (no box out of V, no obstacle) to the 0.06 cap. The A conversions apply only with an active D5 check (under the bypass the stops stay). Cusps and extract are out of scope, so `accept_endpoint` is gone. The lift precondition keeps the floor band and fresh readings, the command stays at the target, and a move reopens the check. The retry counts new frames only, capped at 5 s total. The no-first-frame case stays a stop. State is per mission and cleared. |
| Codex plan round 2 | **P1:** `last_fail` explains only the first failing box and the first failing sample, is shared across directions, and ignores `need_recent`; `depth_stale` returns before any box is judged, so relaxing it skips the geometry. **P2:** A's approach end: the order of the still-frame wait, the zero timer and the retry; relaxing only the requested direction keeps a standing truck (both directions possible) stopped; `frames_new` needs the real frame key and acquisition-time counting; the lift request must be bound to its mode and stand (a 194 mm acceptance and 196 mm both inside 5 mm), and `operator_watch` must judge the same; the loaded wait opens only on a new loaded mission. **P3:** keep the simulation's returns, diagnostics and call order. | A new `geometry_limit` judges every box over the whole stop arc for each direction, independent of freshness, as a return value; the fallback relaxes only when it passes; `depth_stale` never relaxes by itself. The retry is the existing 5 s hold (no new-frame count). Every possible direction is judged the same way. The approach-end order is written out. The residual mode is in the request key, with the same precondition in `operator_watch`. The loaded wait is left to the pipeline. The simulation never calls the new methods. |
| Pipeline 2026-12-07 | (a) the approach end feeds the insert alignment, so it should not be wider than the pocket/D5 allowance; (b) an insert end short of depth should get a warning plus an operator confirmation (2026-10-08 tipping at 7-8 mm short); the loaded wait should compare accepted +- 10 mm with no second sag and say that it turns the inside-free gate off. | (a) The acceptance hands the stand to the physical guard (D5 out-of-V or C's fit) rather than widening a tolerance. (b) Kept as a warning per the lead-approved P5b 19th edition (shallow lift = warning, no tilt detection stated). The pipeline's view is recorded here; it is the lead's call if they want the confirmation. Loaded wait taken as written. |
