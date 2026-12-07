# Refusal bundle 4: lift residual and C's final heading (2026-12-07)

Lead assignment 2026-12-07, from the pipeline's confirmed table (`refusal_decisions_final.md`, lead 2026-12-05, Codex
cross-checked) and the user's 2026-12-05 rule: an accuracy or evidence shortfall is a warning (one screen line, one
record line, no new confirmation step) and the scenario goes on. A physical collision judgement and the basic
protections still stop.

**Scope as decided (user 2026-12-07, via the lead).** Until the real D5 depth check is connected, A's approach-end
heading miss and insert-end pose miss (`insert_end:pose_out_of_range`) **keep their stops**. This PR is:
- item 2 for **C only** (its approach and insert final heading miss warns and arrives where it stands);
- item 3 (the raise's target residual).

Items 1 (A's insert end) and 4 (pocket evidence fallback) wait for the real D5 check and are kept below as the design
record only. The lead was told on 2026-12-07 that connecting real D5 is not a small wiring change: the operating run
has no depth source (7e-2b, on hold), and the real-rule check stops 94.9 cm before the insert end even at 0 mm error
(`docs/plans/2026-11-26-7e-depth-pocket-check.md` 6.5).

Scope rules:
- Real truck only (`options.real_vehicle`). Every new hook call, sensor read and record key sits behind it. The
  per-mission state clears at the mission's end. The simulation and the recorded runs keep their behaviour (runs29
  29/29).
- Warnings go through the loop's `warn(t, kind, values, key)` (`hooks.warn`, PR-b 1), with the numbers in the row.

## What the real truck has today

The operating run builds no depth source, so D5 runs under its bypass (`BypassPocketCheck`, 0.06 m/s insert cap) and
A has no physical fork judgement around the pallet. C has one: the loop's transition fit check (`c_transition_check`:
`insert_start_misaligned`, `insert_yaw_bound`, `past_forward_limit`) and its per-write checks. That is why only C's
heading miss is relaxed here.

## 2. Tracking `endpoint_heading` at C's final leg ends (approach, insert)

Today a real-truck final leg end outside its heading tolerance fails the tracker, and `command()` ends with
`Tracking failed in <phase>`. Already handled elsewhere:
- PR-b's endpoint branch warns at the transport core's final goals (transport, return_home, withdraw);
- the real cusp monitor owns every cusp miss (`_cusp_stand`, the stop replan).

After, on the real truck, for a **C** mission with SLAM (`core._real_c_endpoint()`), a final `endpoint_heading` that
is not `off_path` and not at a cusp latches that phase (`_c_end_miss`: mission, generation, phase, phase start); only
then does approach or insert join the endpoint branch's phases. A plain stall at the path end without that miss stays
the tracker's, as today (Codex r4 P1). Once latched:
1. wheels 0 from the tick it is seen (`endpoint_stop_t`);
2. a 1 s stand on the loop's measured stand (`still_since`);
3. `endpoint_off_tolerance` {phase, position, yaw, failure};
4. the arrival where it stands.

The arrival leads to C's own physical guard:
- approach -> the transition check (fit at the measured stand);
- insert -> `_real_insert_end`: the off-target pose is the warning `insert_end_off_target` (as before), and then the
  settled stand is **judged again before the lift** (Codex r4 P1): the loop's new `c_insert_end_check(t)` runs
  `fit_check` at the stand (no envelope) against the registered face and, with a measured trial's usable depth, the
  reach. A refusal ends `recovery_required / insert_end:insert_fit_bound` (`insert_yaw_bound`, `past_forward_limit`);
  the verdict is `c_mission.insert_end_fit`. This applies to every C insert end, missed or not. The lift operator
  check stays the "pallet came up" judgement.

Unchanged: A (both ends stop as today), B (its approach end has its own `b_off_path` end), the simulation.

Out of this bundle: approach cusps (the cusp monitor's), extract (the transport core's), `cross_track` (its own bundle).

## 3. Lift reach: the raise's target residual

Today `_operator_reached("lifted")` asks |lift - lift_target_m| <= `LIFT_REACH_M` (5 mm); a lift that does not get
there within `LIFT_REACH_LIMIT_S` (10 s) ends with `Lift did not reach its position`.

After, on the real truck, for the raise only (`settled` and `withdrawn` keep their 12 mm and standing conditions, the
lower keeps target 0 -- the lead's "not a blanket 5 mm relaxation"):
- **The reading.** A new optional hook `lift_sample()` gives the loop's newest STATE: (lift m, receipt s on the
  loop's clock, its delay bound s, fresh, low, high), fresh when its acquisition age (receipt age + delay bound) is
  within `state_max_age_s` (the loop's `lift_sample()`, as `_c_height_note`); low and high are the extremes of every
  STATE received within `LIFT_SAMPLE_GAP_S` up to it (the MCU sends at 100 Hz, the loop reads at 50 Hz, so one read
  carries several STATEs; Codex r5 P2-1). A reading without a receipt or a delay bound (no hook, a loop without the
  delay estimator) is never a residual stand: the target mode only, whose freshness is then the receipt age alone
  (Codex r6 P2). The floor band is judged on the whole stand's lowest reading (Codex r6 P3).
- **Residual stand** (observed, not inferred; Codex r4 P2-2). A raise has stopped short of the target or gone past it
  when all of these hold:
  - distinct fresh STATEs by receipt, none more than `LIFT_SAMPLE_GAP_S` = 0.1 s after the one before (a gap breaks
    the stand), all within `LIFT_RESIDUAL_STILL_M` = 2 mm, from the oldest one's receipt to the newest one's earliest
    acquisition (receipt less delay bound) at least `LIFT_RESIDUAL_STILL_S` = 1 s (own names: the raised stages'
    `LIFT_STILL_S` = 0.2 s is a different rule, Codex r4 P2-1);
  - the lift is above the floor band (> `LIFT_FLOOR_BAND_M` = 0.012 m);
  - it is more than 5 mm from the target.

  The core takes that height as the accepted height, gives a `lift_target_residual` warning {measured_m, target_m,
  residual_m} once per accepted mm, and opens the operator check in **residual mode**.
- **The mode is in the request's key** (`_operator_key("lifted", t)`: the mode and the accepted height in mm). The
  stand is keyed by (mission, generation, phase, phase start) and memoized per tick.
  - `operator_watch` and the lift gate judge the same mode; `operator_watch` drops the request on a key mismatch, not
    only on a broken precondition.
  - A move breaks the stand and drops the request and its answer (`dropped:precondition`).
  - A lift that comes within 5 mm of the target turns to the normal mode, which is a new key: the old serial and its
    answer are dropped.
  - A stale STATE breaks the stand (no fresh samples), so an open residual request is dropped before its answer is
    used.
- **On a confirmation in residual mode** the accepted height is recorded for the mission (`state["lift_accepted"]`,
  a mission record key with `lift_target_residual`) and **bound to the load** (`cargo.lift_accepted`: mission,
  pallet, measured height), cleared whenever the forks hold no load or an unknown one (the transition table's
  `load == "none"`, a field recovery, a failed pallet check; Codex r5 P2-2), and copied into the mission's session
  result (Codex r5 P2-3). `core.lift_accepted_m`
  reads the cargo's (Codex r4 P2-3); the pipeline's loaded-wait fix reads it (below).
- **Unchanged:**
  - the lift command stays at `lift_target_m` (the actuator keeps its own target);
  - the operator's reject still ends the mission;
  - the 10 s limit stays for a lift that never leaves the floor band or never stands still (a real stall or a fault);
  - S10 records the measured lift after a valid confirmation;
  - without the `lift_sample` hook (simulation, older rigs) nothing changes.
- **Out of this bundle: the loaded wait.** `loaded_lift_band` opens only on a new loaded-state mission. The pipeline
  takes it after this merges: compare against `lift_accepted_m` +- 10 mm with no second sag, and say that an accepted
  height more than 10 mm from the carry height turns the inside-free gate off.

## Deferred until the real D5 check (design record, not in this PR)

Kept for the follow-up. Codex plan round 3 left two P1s on these (below), and the user's decision keeps A's stops
until a real physical judgement exists.

### 1. Insert end `insert_end:pose_out_of_range` (A)

Today `core._real_insert_end` ends A with `recovery_required / insert_end:pose_out_of_range` when the stand at the insert
end is outside the insert tracker's tolerance. C already warns.

After: with an active D5 check (not the bypass), A takes C's form:
- `insert_end_off_target` {along_m, across_m, yaw_rad} goes in the mission state with a warning, and the lift goes on;
- the standing pose is still judged by the check right after (item 4's split): a box out of V or an obstacle stops;
- the lift operator check is the "pallet came up" judgement;
- a shallow lift is the P5b 19th edition's lead-approved warning, with no tilt detection as a stated operating risk (the
  pipeline's suggestion of an operator confirmation for a short depth is left out: it would be a new confirmation step).

Under the bypass, A keeps today's stop.

### 4. Pocket: collision vs evidence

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

#### A's approach end into the insert (order)

The accepted arrival changes nothing in the existing order:
1. the transition into the insert sets `await_still_frame` as today;
2. no output is written until the still frame or the fallback releases it;
3. the first non-zero DRIVE passes `_pocket_query` -- normal (certified) or fallback (geometry over the whole arc) --
   for every possible direction.

So an approach end that points the forks out of V is held at 0 by the geometry, and its 5 s timer ends the run.

## Order with the pipeline

PR-c1 (#781) merged on 2026-12-07; this branch has main merged after it. The pipeline confirmed that the endpoint
branch and the lift gate do not overlap its work, and it takes the loaded wait after this merges.

## Tests (first)

Unit, on the core and real loop rigs:
- lift (`tests/unit/mission/test_core_lift_residual.py`): stopped short and gone past (warning, residual-mode check at
  the accepted height); the floor band and a never-still lift keep the 10 s limit; a move drops the request; reaching
  the target is a new key; stale samples never stand and drop an open request; the watch tick drops; the warning is
  once; no sample hook, the lower and the simulation are unchanged.
- lift, observed stand: an unobserved gap is not a stand; a reading without a delay bound or without the hook never
  stands; the accepted height rides with the load and goes when the forks are empty; the records are mission keys and
  the raised stages' `LIFT_STILL_S` stays 0.2 s.
- C endpoint (`tests/unit/live/test_real_loop_c_endpoint.py`): C's approach end off heading arrives and reaches the
  transition with an `endpoint_off_tolerance` warning; C's insert end off heading lifts with `insert_end_off_target`;
  a stand moved 8 cm sideways (the odometry pose, not a patched answer) is refused at the transition
  (`insert_start_misaligned`, no insert, no exemption) and at the insert end (`insert_end:insert_fit_bound`, no
  lift); a fitting insert end records its judgement.
- A's ends still stop (existing tests unchanged).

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
| Codex plan round 3 | **P1:** the fallback's geometry arc uses the measured steering, not the steering the next DRIVE will send; the insert end judged at speed 0 on one pose loses the 20 mm forward reach the zero-speed limit keeps, and nothing shows the accepted stand can be lifted without interference (V is built for lowered forks). **P2:** the lift reading can expire between the tick's start and the gate (use the STATE's receipt and distinct fresh samples; `operator_watch` must drop on a key mismatch); the 5 s timer counts grid and residual output holds too, and `pocket_settle` hides a latched collision; the real check needs `frame_key`, which `_feed_depth` does not pass. **P3:** `inside_volume` can reuse `contained()`'s geometry. | The lift P2s are taken: `lift_sample` with receipt and freshness, distinct fresh samples over 1 s, `operator_watch` drops on a key mismatch. The P1s and the pocket P2s concern items 1 and 4, which are deferred (next row). |
| User decision 2026-12-07 (via the lead) | Codex (keep A's stops under the bypass) and the user's 2026-12-05 rule (warn and go) disagreed on A. The user: keep A's approach-end heading and insert-end pose stops until real D5 is connected, hurry the connection; this PR carries only the lift residual and C's endpoint heading. | Scope narrowed to items 2 (C only) and 3. Items 1 and 4 moved to the deferred section. The lead was told that real D5 needs the 7e-2b source and a new evidence model (7e plan 6.5), not only `frame_key`. |
| Codex implementation round 4 | **P1:** C's endpoint phases also accepted a plain stall at the path end (status tracking, nothing left), not only the heading miss; at the insert end the warning led to the lift with no fit judged at the stand (the insert pieces' checks never run on a standing truck). **P2:** the new `LIFT_STILL_S` shadowed the raised stages' 0.2 s; the stand counted tick time, so two fresh STATEs 1 s apart made a stand, and without the hook every read was new; `lift_accepted_m` and the records outlived the mission. **P3:** the C test changed only `slam_rear`, not the pose the fit reads. | C's branch latches on the final heading miss only; `c_insert_end_check` judges every C insert end's stand before the lift. Own constant names; the stand is observed STATEs by receipt with a 0.1 s gap limit and the delay bound, no receipt never stands; the acceptance rides with the load (`cargo.lift_accepted`) and the records are mission keys. Tests move the odometry pose. |
| Codex implementation round 5 | No P1 (the C latch, both C fit checks and the frames confirmed). **P2:** the stand looked at each read's newest STATE only, so a move between two STATEs of one read went unseen; a field recovery or a failed pallet check left the accepted height; the session result did not carry it; the start digest lists the three new keys. **P3:** a loop without the delay estimator gave delay 0; the 10 s reach limit restarts with each residual stand and move. | The hook gives the extremes of every STATE in the last 0.1 s and the stand range uses them; `recovered()`, `invalidate()` and the late-withdraw cancel drop the acceptance; the session result copies `lift_target_residual` and `lift_accepted`; no delay estimator is delay None. Not changed: the digest -- a mission key it lists is compared between a run's own missions (U21), where a key absent at both starts compares equal, as when `stop_replans` became one (PR-b); the 10 s limit -- a residual stand opens the operator's check, and a raise that stops and moves again is the operator's to judge on the screen (no new confirmation step). |
| Codex implementation round 6 | No P1; the digest P2 withdrawn (U21 compares a run's own starts; no runs29 path reads the digest). **P2:** without a delay bound the reading was not fresh, so the target height no longer opened the check (A and C S10 rigs). **P3:** `restore_field_recovery` left the accepted height; the floor band was judged on the newest reading only. | A missing bound leaves delay None and freshness on the receipt age; the restore clears the acceptance; the floor band takes the stand's lowest reading. |
