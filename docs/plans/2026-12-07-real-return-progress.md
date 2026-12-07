# Real transport: a return that stalls after a cusp is not ended by a progress judgement (#23)

Status: final (2026-12-07; v1 + Codex plan rounds 1-5, converged + agy unwritten-premises review, see 7), lead decisions
in 6. Branch `feat/real-return-progress` from main ad91a8c8.

## 1. What happens (records)

The synthetic HIL full transport on the layer file's value
(`tests/integration/test_real_run_hil_transport.py::test_the_layer_files_inside_free_value_runs_the_full_transport`)
delivers the pallet (lower, withdraw, settle, `withdrawn` taken) and then ends in the return:

| run | tree | return end | stop_replan before it | holds in last 200 ticks |
|---|---|---|---|---|
| ws1 25688 | PR-c2 9813a273 | `obstacle_no_progress in return_home` 410.5 s | 363.6 s, leg 3, no_progress, 36 mm / 0.062 rad, new path 7.32 m | 1 |
| ws1 25691 | main 43af4c41 | `obstacle_no_progress in return_home` 392.6 s | 345.5 s, leg 3, no_progress, 35 mm / 0.060 rad, 7.32 m | 4 |
| ws1 25693 | PR-c2 merged 4b017ccd | `obstacle_no_progress in return_home` 419.7 s | 385.9 s, leg 3, no_progress, 38 mm / 0.066 rad, 6.83 m | -- |
| ws1 25657 | PR-c2 9813a273 | `Tracking timeout in return_home` 423.3 s | none (cusp released by (가) at 313.9 s, 15.5 mm / 0.057 rad) | 1 |

The records are kept on ws1: `test_runs/keep_hil_layer_return_25688` and `test_runs/keep_hil_layer_return_main_25691`
(md5 checked). The return in 25688, per 10 s of core time (rear-axle distance from the tick rows; `hold:*` and wait
ticks out of 500):

| core s | 230-270 | 270-280 | 280-330 | 330-340 | 340-350 | 350-370 | 370-390 | 390-410 |
|---|---|---|---|---|---|---|---|---|
| m / 10 s | 0.39-0.57 | 0.34 | 0.17-0.25 | 0.39 | 0.60 | 0.20-0.34 | 0.28-0.38 | 0.52-0.55 |
| hold / wait ticks | 2-36 | 91 | 122-182 | 52 | 0 | 25-58 hold, 90-162 cusp | 59-86 | 17-19 |

So the return crawls (2-6 cm/s): permission holds take up to 36 % of the ticks for 50 s, the cusp stand and the stop
replan take most of 350-370 s, and even the hold-free windows run at 4-6 cm/s. Why the free running is that slow is
not settled by this plan (follow-up 8.1); this plan stops a progress judgement from ending the run over it.

## 2. Why

1. **The progress watch outlives the path it measured.** `obstacle_no_progress` (`mission/core.py`, in the obstacle
   tick) keeps `obstacle["progress"] = {phase, best_m, since_s}` from `trackers[phase].remaining_to_goal_m()` and ends
   the mission when 60 s of work time pass without `remaining < best_m - 1.0`. It resets on a phase change, on a
   non-acting tick, and where a site clears it explicitly (plan D7d: the obstacle replans, the stall replan, the return
   cusp replan, the reapproach, the stands). `_stop_replan_finish` (PR-b 4) installs a new path and tracker for the
   rest of the stage and does **not** clear it, so the 6.8-7.3 m replanned path is judged against the old path's
   near-zero best: the truck cannot get 1 m below it before the old `since_s` is 60 s old -- 34-47 s after the
   replan in the three runs. The real core's other mid-phase installs (`_live_leg_finish`, `_release_finish`) do not
   clear it either. Reproduced in the real-loop rig (`tests/unit/live/test_real_loop_stop_replan.py::return_cusp(0.15)`,
   real core options): before the stop replan the watch is `{best_m 1.415, since_s 62.48}`; three ticks after the new
   tracker is installed (remaining 0.59 m) it is still `{best_m 1.415, since_s 62.48}`.
2. **Progress judgements end the mission.** Both `obstacle_no_progress` and `Tracking timeout` (`follow`: work time in
   the phase >= `tracking_limit`, 3x the path's nominal time + 10 s, at least 30 s) are `hooks.require` failures ->
   `RealRequireFailed` -> latched DISARM -> the run ends. The user's principle for the real truck (2026-12-05,
   [[real-checks-bypassable]]): accuracy and progress shortfalls warn, record and carry on; only the protections that
   stop the truck stay.

## 3. Changes (real transport core only)

Everything in C1 and C2 is under `core.real_transport_core()` (set only by `real_run.core_options`); the Isaac runner
and the replay gate's records take the old path unchanged. C3 is in the operating run's end (`real_run`, `real_loop`)
and the console.

**C1 -- one baseline per path.** On the real core the watch remembers the tracker object it measured (a core attribute
holding a reference to the object, compared with `is`; a held reference keeps the object alive, so its identity cannot
be reused while it is compared -- not `id()` of a dropped object, and not inside the `obstacle` dict, which is recorded).
Where the watch is evaluated (the obstacle tick inside `permission()`, as today) a tracker other than the remembered
one starts a new baseline: best = its remaining, since = that tick's time. The baseline is therefore taken at the
first evaluated tick after the install, not at the install itself (an install tick may skip the evaluation, e.g. a
plan wait; Codex r2 P3). This covers `_stop_replan_finish`, `_live_leg_finish`, `_release_finish` and any later install
without a per-site clear. A cusp inside one path changes the leg, not the tracker object, so it keeps the baseline; a
backoff or escape micro-path is its own tracker and restarts it (with C2 a restart can only delay a warning, it never
ends anything). Off the real core: unchanged, per-site clears, the same `require` and hook calls in the same order
(runs29).

**C2 -- no progress is a warning, not an end.** On the real core, in `transport` and `return_home` only (lead 6.2):
- `obstacle_no_progress` -> a `progress_stalled` warning (phase, leg, best_m, remaining_m, since_s, stalled_s, the
  tracker's position/yaw error) and the watch restarted from now, so it warns again only after another 60 s of work
  time without 1 m. Its key is (phase, since_s of the baseline it judged), so each warning is its own record row.
  **No replan is asked from the warning**: a stop replan's grid wait (10 s, then `grid_wait_timeout:stop_replan`) would
  become a new end, and its first submit spends the mission's shared `real_stop_replans` that a later measured cusp stop
  needs (Codex r1 P2-1/P2-2). Replans stay where they are today (the cusp monitor's measured stop after its 5 s
  stand). A tick that skips the evaluation (zero requested speed, a plan wait) does not count as evaluated, but the
  work clock it runs on (`commands.work_elapsed`) counts every second that is not an explicit pause or wait, as today.
- `Tracking timeout` -> a `tracking_slow` warning (phase, elapsed, limit, remaining_m), no end. `phase_started` is not
  moved (it feeds the console's phase time and other judgements). The k-th warning comes when
  `work_elapsed(phase_started, t) >= k x tracking_limit(t)` (k = 1, 2, ...; the work clock, so the open cusp stand and
  the plan waits do not count, as for the end it replaces). The core keeps `(phase_started, k)`: a site that restarts
  the tracking clock (any install that sets `ms.phase_started`, e.g. a replan) restarts k at 1, and the warning key is
  (phase, phase_started, k), so a warning after a restart is not deduplicated against one before it (Codex r2 P2-4).
  A warning and a cusp or stop judgement in the same tick: the warning is only a row; the cusp stop proceeds as today.
- Unchanged and still ending or stopping: every permission hold and its own stop (`hold:*`, path blocked, permit
  stop), the emergency paths, sensor silence, the run deadline, the operator's STOP and every phase other than these
  two. `obstacle_blocked` / `obstacle_replan_limit` stay as ends (lead 6.3). They are reached only through
  `blocked_replan`, called by the shared `resume_step` (a mission resumed after a pause) and directly by the Isaac
  runner's drive loop; the real loop treats `paused` / `resuming` as unsupported (`_unsupported`: DISARM and collect),
  so they never bound the real truck's unattended return (agy 7, Codex r3 P3).
- The backstop is the run deadline (`--duration-s`, default the run budget + 60 s, PR-c2 D3). A truck that stalls
  while loaded in `transport` therefore stays armed, under every stopping protection above and the operator's STOP,
  until the deadline at most; that is the lead's 6.2 scope (agy 3), stated here as the accepted exposure.

**C3 -- the console's handoff for a return the run deadline ended.** The teleop-assisted finish (lead 2026-12-07)
today names `obstacle_no_progress in return_home` and the Tracking timeout after obstacle holds. With C2 those no
longer end a return on the real core; the equivalent end is the run deadline reached in `return_home` after its
`withdrawn` answer. The operating `real_final` today carries `reason: "deadline"`, `verdict: "not_done"` and a
`last_result` that may be empty (the mission is still active), so the console cannot tell this end (Codex r1 P2-3).
- **One end snapshot, read where a clean deadline is found** (Codex r2 P2-1, r3 P2-1/P2-2, r4 P2-1..3). The handoff
  is offered only for the clean case: the run's own deadline found by `RealRun.stop_reason` at a tick start, with no
  latch during this mission. Every other way the end can be fixed -- the send boundary refusing the deadline
  (`judge()` or `final_check()`: a deadline first found there is excluded from the handoff), a `link_stuck` or any other alarm, a permit latch of any
  cause -- goes through `RealAutonomy.latch()`, and any latch withholds the handoff (the field recovery, the
  conservative side), so those paths need no snapshot of their own.
  - `RealAutonomy.latch()` records, on its first call per latch (`first`), `last_latch_ns` -- the one common point of
    every latch, the permit's direct `authorization_revoked` / `arm_failed` included. The normal closing
    (`begin_closing()`) also latches, but only after `stop_reason` has frozen the snapshot, so it cannot change it
    (Codex r5 P3).
  - When `stop_reason` returns `deadline` or the stop flag (`signal`) it calls `RealLoop.note_end(cause, now_ns)`, which
    reads the core **now** (after every earlier tick has run, so a cancel taken or a home arrival in the last tick is
    already visible): `end_snapshot = {cause, time_s, mission_id, phase, status, withdrawn, latched_in_mission,
    emergency_queued}` -- `mission_id` / `status` from `core.commands`, `phase` from `core.ms` (None without an active
    mission); `withdrawn` true only if `core.operator_checks` hold an `event: "confirm"` of `kind: "withdrawn"` for that
    `mission_id`; `latched_in_mission` true if `last_latch_ns`, converted to core seconds by the loop's own `_t(ns)` (the
    commands log's `t` is seconds from `start_ns`, the latch a monotonic ns; Codex r5 P3), is at or after this
    mission's acceptance (the commands log's accepted `submit` row for that id; an earlier mission's end latch, e.g. B's before C on the full transport,
    does not count); `emergency_queued` = the loop's `_emergency_pending()` (a STOP or DISARM in the channels not yet
    taken).
- **Priority** (Codex r2 P2-3): a STOP or DISARM still queued when the deadline is found does not change the cause but
  is recorded (`emergency_queued`) and withholds the handoff -- the operator acted at the end, so the end goes to the
  field recovery.
- `final_verdict` carries `end_snapshot` and a new `closing` (the closing's result: `confirmed` when the DISARM
  confirmation came within its second, else `disarm_unconfirmed` / `link_lost`; Codex r2 P2-2), and
  `stall_warnings` = how many `progress_stalled` / `tracking_slow` warnings this mission raised in `return_home` (the
  evidence the return was stalling, agy 4), counted by the loop as each passes `warn()`'s dedup (a per (mission,
  kind, phase) counter, since the status's warning list keeps only the last 8 rows of all kinds; Codex r3 P3). The
  insert record in `final_verdict` gains its `mission_id`.
- `returnHandoffText` offers the teleop finish when all hold: `reason == "deadline"`, `end_snapshot.cause ==
  "deadline"`, `!end_snapshot.latched_in_mission`, `end_snapshot.phase == "return_home"`, `end_snapshot.status ==
  "running"` (not `cancelling` after a cancel was taken and before its stop confirmed, nor any other; Codex r3 P2-3), `end_snapshot.withdrawn`, `!end_snapshot.emergency_queued`,
  `closing == "confirmed"`, `record_complete === true`, `claim_released === true`, `insert_record.state == "closed"`
  and `insert_record.mission_id == end_snapshot.mission_id`, and both cargo states unapproved (row 4b, the same frame
  as today). On a day with a 4b approval the same end gets the field-recovery text, as the two old reasons do today
  (agy 4). Any other combination -> the field recovery or nothing, as now. The two old reasons keep their rule
  (records made before the change, and the Isaac/non-real path).
Adopted by the lead (6.1).

## 4. Tests (first, each failing on main)

- core unit (C1): on the real core, a stop replan that installs a longer path mid-return restarts the watch -- the new
  `best_m` is the new tracker's remaining and `since_s` the first evaluated tick after the install -- and no warning or
  end comes at the old `since_s` + 60 s; a cusp inside one path keeps the baseline; off the real core, an equivalent
  tracker swap built directly (the stop replan itself needs the real core) behaves as today.
- core unit (C2): real core, 60 s of work time without 1 m in `return_home` -> one `progress_stalled`, no require
  failure, no replan asked, `real_stop_replans` unspent; a second warning only after another 60 s, and both reach the
  loop's record (distinct keys); the same in `transport`; `approach` keeps the old end; off the real core the old end.
- core unit (C2): real core `Tracking timeout` in `return_home` -> `tracking_slow` at limit and again at 2 x limit (work
  clock), `phase_started` unchanged, no end; no warning while the cusp stand or a plan wait holds the work clock; after
  a replan that sets `phase_started`, the first warning comes at the new limit and is recorded (not deduplicated); a
  warning tick that is also a cusp stop tick still stops.
- loop/run (C3): `stop_reason`'s deadline with a running `return_home` after `withdrawn` -> the snapshot as listed,
  `latched_in_mission` false; the deadline refused at the send boundary (`judge()`'s early check, and `final_check()`
  after a verify hook, the existing expiry rig in `test_real_loop_verify_hook.py`) -> the latch sets `last_latch_ns`,
  the next `stop_reason` snapshots `latched_in_mission` true; a partial DRIVE continuation that latches `link_stuck` ->
  the same; the permit's direct `authorization_revoked`, a rearm and a later mission's return reaching the deadline ->
  `latched_in_mission` false for that later mission, true for one that latched itself; B's end latch then C's return
  deadline -> false, using the real commands log (not a hand-made acceptance time); the normal deadline, the
  closing's latch and `final_verdict` in one test -> the snapshot unchanged by the closing latch; a STOP queued in the channels at the deadline -> `emergency_queued`; SIGTERM -> `signal`; a cancel
  taken in the return's last tick before the deadline -> `cancelling`; a home arrival in the last tick -> phase
  `home_settle`.
- console + verdict (C3), Python `final_verdict` then JS `returnHandoffText`, operating mode: the deadline end in
  `return_home` after `withdrawn` with every condition -> teleop; each one missing or wrong -> no teleop: STOP/SIGTERM
  (`signal`), `emergency_queued`, `latched_in_mission`, status `cancelling`, phase `transport`, no `withdrawn`, `closing` `disarm_unconfirmed`, record incomplete,
  device not released, insert record open or of another mission, a 4b approval -> field recovery; the two old reasons
  read as before.
- console warnings (agy 10, Codex r3 P3): the status carries the loop's per-kind counts for the active mission; before
  rendering, `runWarningRows` keeps the latest row of each of the two new kinds (the DOM renders every row it is given)
  and shows its values with the mission's count of that kind; the old end reasons stay in `results.js` and
  `tests/unit/mission/test_failures.py`.
- HIL (ws1, 3 runs), the layer-file transport (agy 5): the test keeps asserting completion (exit 0, `mission_done`, the
  record closed `withdrawn`), and additionally that the record has no `obstacle_no_progress` or `Tracking timeout`
  require. It is the completion regression, not C1's proof (C2 alone could warn on the stale baseline and still
  finish; Codex r3 P3): C1's proof is the core unit test above (the new `best_m` / `since_s` after a real stop replan
  and no warning at the old expiry), and the HIL record is also checked for no `progress_stalled` of the same mission and
  phase within 60 s after a successful stop replan's install (`stop_replans[].taken_s`, not the request's `time_s`;
  Codex r4 P3); a run with no stop replan is the completion regression only. The run is given `--duration-s`
  that a completed delivery fits (the recorded completes took 463 s) and the test's waits outlast it (Codex r1 P2-4).
  If a run still ends on the deadline, that is a finding to diagnose (8.1), not a pass. The deadline handoff itself is
  proven by the loop/run and console tests above, not by HIL. The test's hold-count branch goes.

## 5. Verification before merge

Codex plan review to convergence (plus the independent reviews the plan rule asks), implementation review, the
changed files' tests on ws1 while iterating, one full pytest on the final tree, the runs29 replay gate (mission core
changed; the real-core-only paths must replay 29/29), no Isaac smoke (no default-on Isaac path changes).

## 6. Lead decisions (2026-12-07)

1. C3 adopted: a return that reaches the run deadline (after `withdrawn`, insert record closed) is offered the
   teleop-assisted finish, in the same frame as the `withdraw_blocked` and 4b-unapproved returns.
2. C2 limited to `transport` and `return_home`; `approach` and `insert` keep today's ends (near the pallet).
3. `obstacle_blocked` and `obstacle_replan_limit` stay as ends (they cut a replan loop).

## 7. Review record

- Codex plan round 1 (new thread): P2-1 a warning that asks a stop replan opens a new end (grid wait) and spends the
  shared budget -> no replan from the warning. P2-2 asking from `permission()` cannot guarantee a stop that tick ->
  gone with P2-1. P2-3 the operating `real_final` cannot tell a deadline in the return -> the end snapshot. P2-4 the
  HIL wait SIGTERMs before the deadline and the helper maps every unfinished end to `deadline_before_done` -> run
  length and waits. P3s taken: the diagnosis's numbers are not provable from the summary rows (the C2 warning now
  records best/since), object identity instead of `id()`, warnings with their own time and keys, `phase_started`
  untouched, keep the old reasons in the registries.
- Codex plan round 2 (same thread): P2-1 the deadline can be found first at the send boundary, which ends the mission in
  that tick -> `note_end` at both discovery points, first wins. P2-2 the device can be released with the closing DISARM
  unconfirmed -> `closing == "confirmed"` and the insert record's mission id. P2-3 a console STOP queued just before the
  deadline is not seen by the cause -> `emergency_queued` withholds the handoff. P2-4 the tracking warning's time and key
  ignored the work clock and the clock restarts -> work-clock multiples, k restarts with `phase_started`, key with it.
  P3 the baseline is taken at the first evaluated tick -> wording and test expectation.
- Codex plan round 3 (same thread): P2-1 `judge()` refuses the deadline before `final_check()` -> P2-2 and the latch
  may take `link_stuck` for a continuation whose final check saw the deadline -> the snapshot is frozen where the
  latch records its first cause (`_emergency`), from a tick-start state, with the reason the latch took. P2-3 a
  cancelled return still in `return_home` as `cancelling` -> status in the snapshot, handoff only `running`. P3s: HIL is
  the completion regression, C1's proof is the unit test; per-kind counters and latest row per kind; blocked_replan's
  callers (shared resume_step + Isaac; the real loop does not support resuming).
- Codex plan round 4 (same thread): P2-1 the send boundary sets `_cause` before `_emergency`, so a snapshot there
  never fires; P2-2 a tick-start state misses a cancel or home arrival taken in the same tick; P2-3 the permit latches
  directly too (`authorization_revoked`), outside `_emergency` -> C3 rebuilt: the snapshot only at `stop_reason`, read
  from the core then; every latch (one common point, `RealAutonomy.latch()`, `last_latch_ns`) during the mission
  withholds the handoff. P3 HIL's 60 s check from `taken_s`.
- Codex plan round 5 (same thread): New P1/P2: none. P3s taken: compare the latch and the acceptance on one clock
  (`_t(ns)`), the normal closing also latches (after the snapshot; tested in one pass), drop the "10 ms" figure.
- agy unwritten-premises review (Claude Opus via agy, independent of Codex): 1, 6, 9 already answered by v2. 3 a
  loaded stall in `transport` stays armed until the deadline -> stated as the accepted exposure of lead 6.2. 4 the
  handoff lost the stall evidence and the mission match -> `stall_warnings`, the insert record's mission id, the 4b
  approved-day text. 5 C2 could hide a real tracking defect in HIL -> HIL keeps asserting completion, the deadline
  handoff is proven by fault-injected loop/run tests, the crawl goes to 8.1 (data in 1). 7 "Isaac-only" was wrong ->
  `blocked_replan`'s only caller is the operator-resume path, written so. 8 identity -> held reference, micro-path
  rule. 10 warning keys and repeats -> console test. (2 the stopping-protection list is the code's, unchanged.)
- Raw-data recompute (Claude, from the kept record 25688): the per-10 s table in 1; it confirms the stall is not one
  missing watch reset alone but a slow return under holds, which is why C1 alone is not the whole change.

## 8. Follow-ups (not in this PR)

1. Why the hold-free return runs at 4-6 cm/s in the synthetic HIL (25688 340-350 s, 390-410 s): the speed the
   permission gives near the layer's obstacles against the path's cruise speed.
2. The older cusp items (return_home 6 cm / 0.105 rad etc.), as queued.
