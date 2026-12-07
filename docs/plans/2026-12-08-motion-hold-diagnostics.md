# Real core motion-hold diagnostics (8.1 follow-up 2)

Lead decision 2026-12-08 after PR #822: record what holds a real-core return before fixing it. The cause of the 8.1
`hold:measured_over_allowed` stall is not settled; this plan adds the record only. The fix is a later change, chosen
from what the record shows. The trigger of the blocked replan is not widened.

## Evidence so far

HIL `test_real_run_hil_transport.py::test_the_layer_files_inside_free_value_runs_the_full_transport`, kept run f4
(ws1 `test_runs/keep_81_f4`, tree 2b34c434): return_home leg 3, 4.48 m to the goal, the tracking error 0.038 m /
0.066 rad (the real cusp release takes 0.03 m), about 520 s without progress until the run deadline. 26108 return
ticks were `wait hold:measured_over_allowed`, none `occupied`. Until 379 s the truck crept a few mm between holds;
395-594 s it held without a break. `cap_zero` rows are written only on the C1 stretches (the permission not acting),
so the return's hold left no values: not the motion, the layer's answer, the path check, the end slack or the
tracker's cusp state.

`_motion_covered` holds when the layer's allowed speed for the asked direction is below the possible motion
(measured bound, command in effect, outstanding outputs). The U3e-1b note at `POCKET_END_SLACK_M` describes the same
shape in the pocket stages (a standing reading's error width 0.021 m/s above the end creep 0.02 m/s held the truck
11 mm short). `_end_slack` already gives the current leg's end (a cusp included) 0.008 m. Whether the return stall is
that, a residual output or command that does not decay, the path check's `path_left` or the tracker never declaring
the cusp, is what the record must tell.

A second shape: one unkept run where the blocked replan asked five times and every answer kept the truck on its
path. The `obstacle_replan` warnings are in run.jsonl with their status, but not the cells that blocked or whether
the planning grid saw them.

## D1 Core: the hold's values (real core only)

`DrivePermission.allowed_speed` keeps, on every call, `self.last_answer`: the branch that returned (`no_snapshot`,
`sensor_silent`, `evidence_stale`, `stop_arc`, `against_path_arc`, `slack_end`, `clear_end`, `path`), the stop arc's
`verified_m` / `blocked` / `limit`, the path's `verified_m`, `reached_end`, `blocked`, `first_unknown_m`,
`path_left`, the `left_` the slack branch used, `path_limit` and the value returned. A plain attribute set inside the
call: no new call, no new argument; its value is read only by the real core. `RealObstacleLayer.limit`'s early
returns (`snapshot_installing`, `scan_stale`, the watchdog) leave a `last_answer` naming that return (Codex plan r1
P2-1: an early return has no arc).

`MissionCore._direction_limits`, real-vehicle branch, only when called from `permission()` (a new keyword
`diag=True`; `permission_watch` and the pocket query do not record, Codex P3) and the real core is on:

- each `limit_fn` question of this call is appended to a per-call list as `{"role", "direction", "asked_mps",
  "kw", "allowed", "why", "answer"}` -- `role` one of `driving`, `residual`, `measured_output`, `measured_reading`,
  `opposite_output`, `opposite_reading` (`_motion_covered` names its two questions), `kw` the keywords given, `answer`
  the layer's `last_answer` read right after that question (Codex P2-1: each question its own arc and branch). The
  record says which question set the hold (`decided_by`, its index).
- on `hold` it stores `state["motion_hold_diag"]` (a dict for this tick) with `why`, `basis`, `direction`, `speed`
  (signed, bound, directions, valid, age_s), `commanded`, `outstanding`, `motion`, `residual`, `questions`,
  `decided_by`, `measured_kw` / `end_kw` as given (no second `_end_slack` call, P2-5).
- the tracker part (Codex plan r2 P2-1: one `update()`'s values together): `RearAxlePathTracker.update()` keeps
  `self.last_endpoint = {"leg", "remaining_m", "window_m", "at_endpoint"}` for the leg it judged (an attribute set,
  read only by the real core); the follow step keeps, real core only, `_raw_tracking = {"t", "tracker",
  **last_endpoint, "leg_after", status, cusp_pending, failure, position / yaw error}` from the `TrackingCommand`
  before `_real_cusp_decide` or the cusp monitor change it. The row carries it when its `t` is this tick's and its
  tracker is the phase's, else `None` (no update this tick). `remaining_to_goal_m()` too (pure).
- missing values are `None`: `path_check` before the first install, no `last_answer` yet (P2-2).

## D2 Real loop: one row per hold change, bounded

`RealLoop`: when the tick's permission left `motion_hold_diag`, the loop adds the cusp monitor it already holds this
tick (`stop` present, its reason) -- no `hooks.cusp_monitor()` call from the core (P2-2) -- and emits
`{"t": "motion_hold", "time", "phase", "mission_id", ...diag, "sent", "written"}` after the send, as `cap_zero`
does. Rate (P2-5): a row on entry to a hold; then at most one row per second of tick time while holds continue, a
row carrying the current values and, for the ticks since the last row (Codex plan r2 P2-3: the same why and basis
can hide a change of bottleneck), `ticks` (held / released) and `by_limit`: held ticks counted per (deciding
question's role, its answer's branch), up to 8 keys with one representative `answer` each (the first seen), the rest
counted under `other`; a re-entry within that second is counted, not a row. Worst case 1 row/s plus one entry row,
so about 60 rows a minute of stall; the first cause of a continuous hold is the entry row. Timing on the core's tick
time, no `work_elapsed` call. Default on.

## D3 Blocked replan rows: what the planner was given

`_blocked_due` (asking): the row keeps `cells_xy` -- the world centres of the cells behind this tick's occupied
hold (Codex plan r2 P2-2): where the permission's own path-blocked stop set it (`path_blocked_ticks`, no question
decided) the `check_now.blocked_cells`, otherwise the deciding question's winning check (its stop arc or its path,
from `last_answer`), up to 20; the installed snapshot's origin and resolution -- with the snapshot's correction
(`obstacle["applied"]`) and `version`. Each `_stop_replan_submit` of a blocked need (P2-4): the payload's
`occupancy` (the planning grid the worker plans on) is looked up at those centres with `OccupancyGrid.cell_of`,
each `occupied`, `free` (unknown counts free for the planner) or `out_of_grid`, or `no_occupancy` when the payload
carries none (the test rig's jobs); recorded with the job id and the
correction at submit (`correction_changed` true when it differs from the ask's, the lookup then marked not
comparable). A need closed before any submit records `not_submitted`. The loop emits each closed row once as
`{"t": "blocked_replan", ...}` (the `obstacle_replan` warnings stay). This tells whether the blocking cells were
occupied in that job's input; a `same_path` with them occupied points at the comparison or the planner's collision
check instead, read separately.

## What does not change

Isaac and every off-core path: no new hook or layer call, no new argument (the replay gate's recorded boundary).
No behaviour: the hold, the limits and the replan are unchanged; only rows and a state key are added.

## Tests

- `tests/unit/live/test_real_loop_motion_hold_diag.py` (rig): a measured hold writes one `motion_hold` row with
  the fields above, its deciding question named; the hold continuing writes the next row 1 s later with `changes`;
  alternating reasons every tick write at most one row per second; an early layer return records its branch with no
  arc; the C1 stretch keeps its `cap_zero` and its own motion hold (the permission asked there) records too; with the
  real core off nothing is recorded and `last_answer` is not read.
- `test_drive_permission` style unit test: `last_answer` names each branch; the tracker's `last_endpoint` at a cusp.
- the 1 s row's `by_limit` counts a bottleneck change under the same why and basis.
- the blocked replan's same_path close emits a `blocked_replan` row with `cells_xy` and per submit `occupancy`
  states and job id; a need timed out before submitting records `not_submitted`.
- affected: `test_hook_contract.py`, `test_real_loop*.py`, `test_real_run_hil*.py`; runs29 replay gate.

## Then

HIL repeats of the transport test, one at a time with kept records, until a stall is caught; read its rows; decide
the fix with the lead.

## Self-review

- Codex plan r1 (thread 01a2518a): no P1, P2 x5 -- (1) `last_estop` may belong to another question and an early
  return has no arc → a per-question `last_answer`; (2) `hooks.cusp_monitor()` is a real hook call and some values
  may not exist yet → the loop adds the monitor it holds, None for missing; (3) (d) needs the leg's remaining length,
  the brake window and this tick's raw tracker answer → added; (4) the end-of-need grid cannot rebuild the planner's
  input (no scan id in the key, timeout before submit, resubmits) → the occupancy of each submitted job; (5) a 5 s
  period does not bound alternating holds → 1 row/s with change counts. P3: scope to `permission()`; noted in tests.
- Codex plan r2 (same thread): r1 P2-1/2 resolved, replay safe as planned (the attribute set happens inside the real
  service object; the proxy records `limit`'s arguments and answer only). Three P2 left, applied without a third plan
  round (plan reviews 1-2): (1) the tracker values of one `update()` together, with `at_endpoint` from the tracker
  itself, `None` without an update this tick; (2) cells from the path-blocked branch's `check_now` or the deciding
  answer's winning check, `no_occupancy` beside `not_submitted`; (3) per-interval counts per (role, branch) with a
  representative answer, and a test for the same why and basis with a changed bottleneck.
- Codex impl r1 (same thread, tree 600efcb3): no P1, three P2 -- (1) D3 read the arc cells only for `stop_arc`, so
  `against_path_arc` / `stop_arc_only` recorded none → every arc branch takes `arc_cells`; (2) one `by_limit` key
  could hold ticks of different causes → `last_answer` names the term that limited it (`limited_by`: `arc`,
  `end_ahead` / `path_left` under the slack, `creep_floor` / `stopping` at a clear end, `path_left`), and the key is
  (role, branch, limited_by, source) where `source` says which possible-motion input (bound, command, output) the
  asked speed equals, each slot with its asked speed, answer and the three inputs; (3) a submit on another
  correction now records `not_comparable`. P3 left: the loop calls the cusp monitor hook again (it returns the same
  reference); a closed row in the tick the mission is collected stays only in the mission result.
- Codex impl r2 (same thread, 9006cecd): r1 P2-1 and P2-3 resolved; P2-2 left in part -- one source can hide
  whether the bound alone also stays over the allowed speed once the output is gone → the key also carries `over`,
  the inputs above the deciding question's allowed speed (what has to go for the hold to release).
- Codex impl r3 (same thread, af5f2f50): no new P1/P2. P3: `over` names the inputs over that question's allowed
  speed, not what must go for a release (without an output the next question may be the slack's) → the docstring
  says so.
