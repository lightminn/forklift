# Real loop: replan a transport / return blocked by an occupied cell (8.1 follow-up)

Date: 2026-12-07. Owner: 실차-전체-파이프라인. Lead decision 2026-12-07 (after the 8.1 interim report).

## 1. Why

The synthetic HIL full transport (`tests/integration/test_real_run_hil_transport.py::test_the_layer_files_inside_free_value_runs_the_full_transport`)
ended on the run's deadline in 2 of 14 runs on 2026-12-07 (ws1 job 25880, records lost; `test_runs/keep_81_b3`, record
kept); the 12 others completed in 437-632 s. In `keep_81_b3` the return stands at rear pose (1.90, 0.36, 0.21) on leg 2
from 391 s to the 900 s deadline: 25 285 of 33 955 return ticks are `hold:occupied`, the truck creeping a few
millimetres when the hold lifts for a tick. No plan is asked in that time (no `plan_wait` after 224 s).

- The Isaac runner asks `core.blocked_replan()` once the truck has stood on an occupied hold for 120 ticks (1 s at
  120 Hz) or a replan is forced (`sim/isaac/run_transport.py:11439`).
- The real loop never calls it. Its only replan is `core.stop_replan` for the cusp monitor's held stops
  (`cusp_pending`, `off_path`, `stalled`; `real_stop_replans` 2 per mission).
- Before #23 the 60 s `obstacle_no_progress` watch ended such a stand. #23 C2 turned that end into the
  `progress_stalled` warning (user principle: protections stop the truck, progress judgements do not end the mission),
  so the truck now stands until the run's deadline.

Lead decision: whatever put the occupied cell there (the 8.1 diagnosis on `diag/81-occupied-dump` is still running), the
real loop needs the blocked replan. On site a person or an object blocking the path is common, and standing on an
occupied hold until the deadline is the worst outcome of the "try to the end" principle. Conditions: the replan after
N s blocked (start with the Isaac runner's 1 s); its own per-mission limit; with the limit spent, a warning and the
existing teleop-assisted finish guidance. runs29 and HIL are required. If 8.1 finds stale cells (the picked pallet's
old place), clearing them after the lift is a separate change.

## 2. Design

Only on the real transport core (`real_transport_core()`), in `transport` and `return_home` (`STOP_REPLAN_PHASES`). The
Isaac runner and every off-core path keep `blocked_replan` as now.

D1 Trigger. `permission()` already counts `obstacle["blocked_ticks"]`: grid planning, acting, in observe / transport /
return_home, `allowed == 0` for `occupied` (or an occupied prefix of the next leg), the stop detector standing. On the
real core, when that count reaches `ticks_for(BLOCKED_REPLAN_S, dt)` with `BLOCKED_REPLAN_S = 1.0`, the core opens a
blocked need through the stop-need path (D2). Nothing is opened while a stop need is open, a plan is pending, a grid need
is open, the cusp monitor holds a latch, or the retry time of D4 has not come.

D2 One need path, two kinds. `stop_need` gets `kind`: `"stop"` (today's, from `stop_replan`) or `"blocked"`. The blocked
need is asked, submitted and taken by the same code (`_stop_need_tick`, `_stop_replan_submit`, `_stop_replan_finish`):
a plan from the measured pose to the stage's final goal on the applied correction's grid (the return planner around the
put-down pallet for `return_home`). Its rows go to `state["blocked_replans"]` (the stop rows stay in
`state["stop_replans"]`), and its count is `blocked_replans_used` against the option `real_blocked_replans`, charged at
the first submit as the stop count is. `real_run.core_options` sets `real_blocked_replans = 5`; the off-core default is
0 (never opened).

D3 Answers.
- A path that differs from the current one (`same_path` false, the Isaac rule: within 1 cm / 0.02 rad and the length
  within 2 cm is the same) is installed as the stop replan installs it (new tracker, `phase_started`, docking re-armed in
  transport, `_refresh_for_new_leg`). #23 C1 restarts the progress watch on the new tracker.
- The same path, or no path (`invalid_start`, `no_path`, ...): nothing is installed; the need closes with that status;
  the next blocked need may open `BLOCKED_RETRY_S = 5.0` s of work time later if the truck still stands blocked.
  A same path is charged like any answer (it is the bound that keeps a planner / permission disagreement from asking
  forever).
- The grid wait's limit (`GRID_WAIT_S`, 10 s from the need's first tick) does not end the mission for a blocked need: the
  need closes `timeout` (charged if it was submitted) and the truck stands. A stop need keeps its
  `grid_wait_timeout:stop_replan` end.

D4 Ownership. A blocked need is dropped like a stop need when the mission, the phase or the tracker changes. A held
stop that arrives while a blocked need is open takes over: the blocked need is dropped (`superseded`, not charged if
not yet submitted) and the stop need opens, so `stop_replan` never returns False (the mission's end) only because a
blocked need was open.

D5 Limit spent. When `blocked_replans_used == real_blocked_replans` and the truck stands blocked again for
`BLOCKED_REPLAN_S`, the loop warns `obstacle_replans_spent` once per (mission, phase) with phase, leg, pose, the last
answer's status and the blocked side (path or stop volume). Nothing ends: the hold stands under the permission (as now),
the run's deadline or the operator's stop ends it. The console row says what to do: in `return_home` after the
withdrawn confirmation, stop the run and finish the return by teleop (the #23 C3 handoff then reads the snapshot); in
`transport`, the field recovery.

D6 Warnings and record. `obstacle_replan` (asked: phase, leg, pose, count; answered: status, installed, length) through
`hooks.warn` with key (mission, phase, count); `obstacle_replans_spent` above. The mission result carries
`blocked_replans` beside `stop_replans` (`real_loop` collection, as PR-b 4+0). Console `WARN_TEXT` gets both kinds.

D7 Not in this change: the Isaac runner's backoff and escape after a failed replan, clearing stale cells, changing the
permission or the planner clearance.

## 3. Tests (written first)

Unit, `tests/unit/mission/test_core_real_blocked_replan.py` (core rig of `test_core_permission` / the stop replan rig):
- a 1 s occupied stand in return_home opens a blocked need; 0.98 s does not; off the real core nothing opens;
- a different path is installed (new tracker, `phase_started`, row `success`, count 1);
- the same path and no path install nothing, close the need, and the next opens only after 5 s of standing;
- the grid wait's limit closes a blocked need `timeout` without ending the mission; a stop need still ends;
- the sixth stand after 5 charged answers opens nothing and warns `obstacle_replans_spent` once;
- a held stop while a blocked need is open takes over and `stop_replan` returns True.

Loop, `tests/unit/live/test_real_loop_blocked_replan.py` (the stop-replan loop rig): an occupied cell on the return leg
ahead -> one `obstacle_replan` warning, a plan asked through the worker, the detour installed and the return completes;
with the cell's planner world blocked too (no path), five asks then `obstacle_replans_spent`, no end before the deadline.

HIL: the layer-file full transport keeps requiring completion; the run's rows must show a blocked need asked whenever a
return stood on `hold:occupied` for more than 1 s.

Console: `WARN_TEXT` rows for both kinds (node test beside `test_realpanel_return_deadline.py`).

## 4. Verification

- Affected tests on ws1 (lead rule 2026-12-07): the new and changed test files, the files importing core / real_loop /
  real_run, `tests/integration/test_real_run_hil*.py`, `test_real_loop*.py`.
- runs29 replay gate (mission core changed; the change is off on the Isaac path, the gate shows it).
- HIL layer-file full transport repeated with kept records (`--basetemp` on a kept folder) until a blocked return occurs
  or 8 runs pass; report the blocked needs seen.

## 5. Review

Criterion (user 2026-12-07): P1/P2 only for what changes the truck's behaviour or a test verdict; records and docs P3.
Plan review 1-2 rounds, PR review 1-3.
