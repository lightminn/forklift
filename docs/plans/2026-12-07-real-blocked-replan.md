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

D1 Trigger (Codex plan r1 P2-1, r2 P2-1). A real-core accumulator of the time the permission holds the output at zero
for an occupied cell, kept apart from `blocked_ticks` (which stays the Isaac runner's): keyed by (mission, phase, tracker
identity, leg direction); each `permission()` tick with `acting`, `allowed == 0` for `occupied` (or an occupied prefix
of the next leg) and the permission acting on the wheels (`obstacle_hold`) adds the tick's work time, standing or not
(a single moving DRIVE frame between holds restarts the stop detector's 0.2 s, so "standing" is not asked here). A tick
without the hold adds nothing and does not reset it. It resets on a new key, on 2.0 s of work time without the hold, or
on 0.10 m of odometry travel since its start. At `BLOCKED_REPLAN_S = 1.0` s accumulated, the hold present on that tick,
the core opens a blocked need (D2); from that tick the need's plan wait holds the wheels at zero, and the ask, the
submit and the adoption keep the stop need's stand conditions (`_stop_standing`, `_job_invalid` "moving"). Not while a
stop need, a pending plan or a grid need is open, the real cusp monitor holds a stop (`RealCuspMonitor.stop`; it goes
first), the SLAM tracker is holding or a release is pending (D3a), or the retry time of D3 has not come. During a plan
wait only `permission_watch()` runs, so nothing accumulates there; after the wait the next `permission()` decides.

Scope (Codex r2 P2-2): the final goal hold -- `follow()` holds the SLAM tracker within 0.5 m plus the braking distance of
the stage's final goal -- is outside the blocked replan. An occupied cell there blocks the goal's own approach, where a
plan to the same goal has no room to detour, and a blocked need never releases the SLAM hold (D3a). On the first second
of an occupied hold inside that hold, the loop warns `obstacle_at_goal` once per (mission, phase) and the truck stands
under the permission, with the same end guidance as D5. The second counted there is the core's held time or, where the
permission does not act (the delivery straight, `permission_acting()` False), the loop's C1 final cap at zero for
`occupied` on the current path (Codex r3 P2): one warning, no plan asked.

D2 One need path, two kinds. `stop_need` gets `kind`: `"stop"` (today's, from `stop_replan`) or `"blocked"`. The blocked
need is asked and submitted by the same code (`_stop_need_tick`, `_stop_replan_submit`): a plan from the measured pose to
the stage's final goal on the applied correction's grid (the return planner around the put-down pallet for
`return_home`), with `retry_on=()` for a blocked need (no clearance-0 retry: the clearance is what keeps the detour off
the cell that stopped the truck; Codex r1 P2-4). Amended 2026-12-11 (lead, `docs/plans/2026-12-11-real-blocked-escape.md`
D5): no clearance-0 retry on the path *apart from its start backoff* -- a return_home invalid start may back straight off
up to `real_blocked_backoff_m`, that straight checked for contact only, its end and the rest at the planner clearance. Its rows go to `state["blocked_replans"]` (stop rows stay in
`state["stop_replans"]`); its count `blocked_replans_used` against `real_blocked_replans`, charged at the first submit.
`real_run.core_options` sets `real_blocked_replans = 5`; the off-core default 0 never opens one.

D3 Answers and closing (Codex r1 P2-2).
- A path that differs from the current one is installed as the stop replan installs it (new tracker, `phase_started`,
  docking re-armed in transport, `_refresh_for_new_leg`); #23 C1 restarts the progress watch on it. "Differs" is the
  Isaac rule (every new pose within 1 cm of the current path's remainder, headings within 0.02 rad, lengths within
  2 cm is the same path), moved into a pure function in `forklift_core` that the core calls directly (not a hook: the
  real hooks have none; Codex r1 P2-4). The Isaac runner keeps its own copy, untouched.
- Every other end closes the blocked need through one closing step that also drops its pending job and its grid need
  and ends the work clock's wait it opened: the same path (`same_path`), no path (`invalid_start`, `no_path`, ...),
  the grid wait's limit (`GRID_WAIT_S`, 10 s from the need's first tick, checked on every wait branch the need passes:
  `release_gate`, `_grid_try`, `adopt=False`; `timeout`), three adoption drops (`moving`, `drift`, `slam_mode`,
  counted on the need, not in the stop replan's drop limit; `dropped`). None of these ends the mission; the truck stands
  under the permission. Charged once if it was submitted.
- A `correction` drop (the SLAM correction or the grid generation changed while the worker planned; the bridge answers
  processed scans while the truck stands) is asked again on the newest grid inside the same need, as the stop need is
  today (`stop_need["asked"] = False`, not charged again), and counts neither as an answer nor as a drop (Codex r2
  P2-3); the need's `GRID_WAIT_S` from its first tick bounds those re-asks, then it closes `timeout` as above.
- After any close the next blocked need may open only after `BLOCKED_RETRY_S = 5.0` s of work time and a fresh 1 s of
  accumulated hold (so a need that timed out before its submit does not reopen at once).
- `planning_wait_moving` (a real motion in the wait ends the run) and a stop need's own ends stay as they are.

D3a SLAM (Codex r1 P2-3). A blocked need never releases the SLAM hold itself: it opens only with the tracker not holding
and no release pending (D1), and the stop need's release branch (`core.py` ~7452) serves `kind == "stop"` only. So a
blocked need that closes without a path leaves the truck on its own tracker exactly as before the need (the tracking
mode's corrections apply as they do without a need). A correction change while a plan is out is handled in D3.

D4 Ownership. A blocked need is dropped like a stop need when the mission, the phase or the tracker changes. A held
stop that arrives while a blocked need is open takes over: the blocked need closes `superseded` (charged only if
submitted) and the stop need opens, so `stop_replan` never returns False (the mission's end) because a blocked need
was open.

D5 Limit spent (Codex r1 P2-5). When `blocked_replans_used == real_blocked_replans` and D1 reaches 1 s again, the loop
warns `obstacle_replans_spent` once per (mission, phase) with phase, leg, pose and the last answer's status. Nothing
ends: the hold stands under the permission, and the run ends on its deadline or the operator's stop as now. The console
row states what the end will offer and does not tell the operator to stop the run: in `return_home` after the withdrawn
confirmation, the run's deadline leads to the #23 C3 teleop-finish offer (C3 judges a clean deadline only; a stop flag
is `signal` and gets the field recovery, unchanged); in `transport`, the field recovery.

D6 Warnings and record. `obstacle_replan` (asked: phase, leg, pose, count; answered: status, installed, length) through
`hooks.warn` with key (mission, phase, count); `obstacle_replans_spent` and `obstacle_at_goal` above. The mission result carries
`blocked_replans` beside `stop_replans` (`real_loop` collection, as PR-b 4+0). Console `WARN_TEXT` gets the three kinds.

D7 Not in this change: the Isaac runner's backoff and escape after a failed replan, clearing stale cells, changing the
permission or the planner clearance.

## 3. Tests (written first)

Unit, `tests/unit/mission/test_core_real_blocked_replan.py` (core rig of `test_core_permission` / the stop replan rig):
- 1 s of accumulated occupied hold in return_home opens a blocked need, also when single ticks release it in between;
  0.98 s does not; 2 s without the hold or 0.10 m of travel resets it; off the real core nothing opens;
- no blocked need while the SLAM tracker holds, a release is pending, or the cusp monitor holds a stop;
- a different path is installed (new tracker, `phase_started`, row `success`, count 1);
- the same path and no path install nothing, close the need with its job, grid need and wait, the work clock runs
  again, and the next opens only after 5 s and a fresh 1 s of hold;
- the grid wait's limit closes a blocked need `timeout` on each wait branch without ending the mission; a stop need
  still ends; three adoption drops close it `dropped` and leave the stop replan's drop count untouched;
- a blocked need never calls the release; a correction change while it is out is asked again on the newer grid
  inside the need, not charged; repeated corrections end only in the need's 10 s `timeout`, never in the budget;
- the accumulator counts held time while the stop detector drops between single moving frames;
- inside the final goal hold an occupied hold warns `obstacle_at_goal` once and opens no need; on the delivery
  straight the C1 cap at zero for `occupied` warns it too (loop test);
- a blocked plan is submitted with `retry_on=()`; the same-path function is the real core's own (a real-assembly rig
  adopts an answer without an injected hook);
- the sixth stand after 5 charged answers opens nothing and warns `obstacle_replans_spent` once;
- a held stop while a blocked need is open takes over and `stop_replan` returns True.

Loop, `tests/unit/live/test_real_loop_blocked_replan.py` (the stop-replan loop rig): an occupied cell on the return leg
ahead -> one `obstacle_replan` warning, a plan asked through the worker, the detour installed and the return completes;
with the cell's planner world blocked too (no path), five asks then `obstacle_replans_spent`, no end before the deadline.

HIL: the layer-file full transport keeps requiring completion (a return left standing on an occupied hold until the
deadline fails it, as today); the story line prints the `obstacle_replan` / `obstacle_replans_spent` warnings so a
blocked return that recovered is visible. The trigger itself is proven by the unit tests above on the core's own
accumulator, not reconstructed from tick rows (they carry neither the tracker nor the stand).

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

Plan review record (Codex, fresh thread from round 1):
- r1 P2 x5 -> D1 accumulator, D3 one closing step and own drop count, D3a no SLAM release, pure same-path function and
  `retry_on=()`, D5 guidance after C3.
- r2 P2 x3 -> held output time (not standing), the final goal hold out of scope with `obstacle_at_goal`, correction drops
  asked again inside the need.
- r3 P2 x1 -> the goal warning also counts the C1 cap on the delivery straight. No P1 in any round; the implementation
  review checks this last change.
