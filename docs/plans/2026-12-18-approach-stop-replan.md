# The real truck's approach replanned after a held stop (2026-12-18)

Lead request 2026-12-18: ws1 30116 (17-a2 HIL, second pick's approach to the stand at (4.0, -1.5, -90 deg)) backed up 2.5 m
and stopped on leg 2's reversal 4.3 cm / 3.3 deg out; the stop replan (PR-b 4+0, #1009 counts) covers transport and
return_home only, so the mission ended. On day 2 a pallet too close to enter (cases C, D) is common, and its approach
begins with a reverse.

## What

1. `MissionCore.stop_replan` also takes an **approach** stop when all of these hold (else it returns False and the
   mission ends as now):
   - the option `real_approach_stop_replan` (set in `real_run.core_options` only: the real truck's operating and HIL
     runs; Isaac and every recorded runner leave it unset, so they run as before);
   - an **A** mission (known pallet: map placement or a fork registration); B never inserts and C's approach was
     accepted on its own hold, both out of scope;
   - the stop is **before the D5 lead**: the approach tracker's remaining distance is more than
     `alignment_straight_m + KNOWN_FRAME_LEAD_M` (1.0 m), the pocket check not built, no first-frame stand begun, no near
     capture done or second near pending (`state["near_capture"]`). A stop on the alignment straight or in its lead ends
     as now;
   - the same counts as transport / return_home: `real_stop_replans` (2) within `STOP_PLACE_M` (0.30 m) and
     `STOP_REPLANS_STAGE` (6) in the stage, counted per phase.
2. The plan (worker job `leg`, new kind `approach`, `pallet_mission.plan_approach_leg`): plan_transport's own approach
   from the measured rear -- the search to the **approach line's start** on the unloaded footprint, clearance
   `min(clearance, approach_gap_m / 2)`, the target pallet's rectangle (`pocket["planning_pickup"]`) as an obstacle, the
   mission's shared grid, the scene's bounds (the real preparation plans with no pickup bounds) -- then the straight from
   that start to the installed approach end, checked as plan_transport checks it (props + pallet, the docking grid
   without the target's own cells). The line is always the lead retry's: `alignment_straight_m + KNOWN_FRAME_LEAD_M +
   0.01` (1.01 m) back from the end on the end's heading (`MissionCore.approach_line`), so the search cannot end with a
   reverse inside the D5 lead. No clearance-0 retry; the other-pallet second try (60 s) applies as to a transport's.
3. Taken only when the new path's last pose equals the old approach end (1 mm, 1 mrad) and no reverse ends within
   `alignment_straight_m + KNOWN_FRAME_LEAD_M` of the end (`reverse_within_end`). Judged in `job_hold` before the wait
   is kept or ended (as the withdraw's recheck): a refused answer counts as no path, is asked again on a newer grid
   inside the same wait and limit, then the need times out and the mission ends as today
   (`grid_wait_timeout:stop_replan`).
4. Installed as a transport stop replan is: `paths["approach"]`, its record, a new tracker with the approach tracker's
   config, `phase_started`, the permission's leg refresh. No `arm_docking` (transport only). The insert and extract paths,
   the pickup, the pocket and near-capture state are untouched (all still ahead).
5. The cusp monitor (`RealCuspMonitor(window_phases=("approach",))`, real_run and the rig): in the approach the cusp
   window restarts on a known wait and a same-tick `no_progress` is withdrawn, as in a replan phase, so a wait is not
   taken for a stall and charged. `REAL_REPLAN_PHASES` stays transport / return_home: the approach keeps PR-a's stop order
   (no off-path / end-stall ordering, so a stop at the approach end is not "warned and arrived").
6. Left as they are: the blocked replan and `--swing-creep` (transport / return_home only: `STOP_REPLAN_PHASES` keeps its
   meaning; the approach is added through its own check), the cusp release (return_home only), arrival tolerances,
   `cross_track_off` / `mid_leg_stall` (not produced in the approach).
7. Console words: `cusp_off_tolerance` and `grid_wait_timeout:stop_replan` say what to do -- with no load on the forks,
   look round, release the stop and press [시작] with the same pallet, which plans from where the truck stands; with a
   load, the field decides whether to put it down. `grid_wait_timeout:stop_replan` no longer says the grid never came.

## Tests

- unit (`tests/unit/live/test_real_loop_approach_stop_replan.py`, the stop-replan rig): an A approach cusp miss before
  the lead is replanned and the mission completes (D5 first frame and pocket check after it); the 30116 shape (a cusp
  `no_progress` on the second leg) likewise; with the option off and inside the lead it ends `cusp_off_tolerance` as
  before; the gate is closed for B, C, a first-frame stand, a built pocket check, a done near capture or a pending
  second near; an answer whose end moved or that reverses inside the lead is refused every time and the need times
  out; per-phase counts (two at a place, 0.30 m, six in the stage, transport's untouched).
- unit (`tests/unit/planning/test_plan_approach_leg.py`): from 4.3 cm / 0.058 rad off the approach the leg ends on the
  same end, forward and on the line over the lead; an obstacle on the line is refused.
- unit (`tests/unit/live/test_real_cusp.py`): the window phase's wait restart and same-tick withdraw.
- unit (`tests/unit/console/test_results_reasons.py`): the two texts say what to do.
- HIL: `test_real_run_operating_floor_drop_cusp.py` -- the pallet carried to (4.0, -1.5, -90 deg) on the floor and back
  (ws1 30116's second pick, without its stand: since #1022 the body may not pass over a stand and no way to a -90 deg
  stand there is found; lead 2026-12-18 -- the approach turning back is checked, not the stand): both carries complete. Evidence of an approach replan only from `mission_result.stop_replans` rows
  with `phase == "approach"` and `status == "success"`; a run with none shows only that the scene finishes.
- off: byte-identical Isaac -- runs29 gate (one gate with #1019); affected tests by import grep.

## Self-review

- Codex plan round 1 (2026-12-18; P1 1, P2 6, P3 2):
  - P1 a replanned approach that begins with a reverse is not announced (the 5 s reverse notice is the first ARM's
    only). Not changed here: a transport / return stop replan (#1009) installs a reversing path the same way, the truck
    has just stood 5 s plus the planning, and the rear obstacle check stays. Put to the lead as a choice (announce every
    stop replan's reverse with a 5 s hold, or leave as transport).
    Lead decision 2026-12-18: no notice wait (as transport / return), no separate PR; a stop replan's way that starts in
    reverse is shown in one console line (`stop_replan_reverse`: phase, reverse length; the latest of this mission),
    with no wait or confirmation -- for every stop replan (approach, transport, return), not the blocked replan, which
    has its own rows.
  - P2-2 the "last forward zero-curvature run" read of the straight can over-read a search that ends straight: dropped;
    the line is always the lead retry's 1.01 m (written in 2).
  - P2-3 the approach's cusp window did not restart on waits nor withdraw a same-tick `no_progress`: `window_phases`
    (5).
  - P2-4 the other-pallet second try extends the limit to 60 s: kept, as a transport's (written in 2).
  - P2-5 the refusal was judged after the wait ended: moved into `job_hold` before the keep-wait decision (3).
  - P2-6 / P2-7 tests did not exercise a real second-leg stall, the counts or the planner: the 30116-shape test, the
    counts test, the planner tests and the gate test added; the HIL evidence is the `success` row only.
  - P3-8 console words: only the two codes an approach stop can end with, the load case named. P3-9 bounds and retry:
    written as implemented (no pickup bounds, as the real preparation).
- Codex implementation round 2 (2026-12-18; no new P1, P2 1, P3 4):
  - P2 the approach window (`window_phases`) applied to B, C, the option off and the D5 lead too: bound to the core's
    `approach_replan_open()` through `window_open` (real_run and the rig); closed, the approach keeps PR-a's window.
  - P3 the console's real code carries the `real:exception:RealRequireFailed:` prefix: its own entry, tested; the
    reverse line is shown only while the mission is in the stage it started in; the counts test checks 0.30 m exactly;
    the planner test checks the whole last 1.01 m on the line. The 30116-shape unit test still injects the stop (the
    monitor's own `no_progress` is tested in test_real_cusp.py): the HIL is the end-to-end check.
  - On the reverse notice Codex keeps its view that the stand before a replan is not a notice (the way was not known
    then); the lead took the no-wait line knowing it.

