# Real core leg-end creep and end-hold watch (8.1)

Lead request 2026-12-08: after the hardware-day HIL, diagnose the stop-trajectory flicker (`hold:measured_over_allowed`)
and then fix it in two directions together — a cap on the command near a leg end (the cause) and a finite-time
recovery (the safety net for a 520 s stall) — with fields in the record that tell the cause apart on the real truck.
The motion-hold record of `2026-12-08-motion-hold-diagnostics.md` is the evidence base.

## 1. Diagnosis (HIL records, ws1 `keep_mh_1..6`, `pstop_bt_174316`)

- All 204 `measured_over_allowed` rows were decided by the measured question's leg-end slack answer
  (`_motion_covered` asked at `path_end_slack_m` 0.008 m): `asked_mps == speed.bound` in every one, the command
  and unexpired outputs below it. `path_left` and `end_ahead` differ by −0.6..+1.8 mm.
- The frames show the cycle: hold → a zero DRIVE written → the 0.006 m/s-per-tick ramp → the follower's end profile
  → hold again 6–9 ticks later, at every leg end (the last ~4 cm).
- Why: the follower's end profile (the driving question, `clear_end` / `path_left`) knows nothing of the reading's
  width (0.015–0.028 m/s, median 0.020), while the hold asks the measured bound `|v| + width` at the end distance
  plus 8 mm. The slack allows about 0.016 m/s at the end itself: about the standing width.
- So a truck at the leg end lengthwise but not arrived (a cusp needs ≤ 8 mm left **and** ≤ 30 mm position error)
  is held standing with nothing to move it. `keep_81_f4` (return_home, 0.038 m / 0.066 rad off at a cusp, 520 s
  held) has that shape; its record lacks the fields to prove it. One `keep_mh_1` tick (338.139 s: speed 0.08 mm/s,
  bound 17.90 > allowed 16.56 mm/s, 0.5 mm left, 35.4 mm off, `at_endpoint` false) meets it.
- Codex diagnosis rounds 1–2: the mechanism is supported. The two distances together decided some ticks (with
  `path_left` alone 99 of 204 would have passed), so the cap asks the nearer one as the hold does.

## 2. Change (real transport core only; the simulation's calls are as recorded)

1. **Cap on the new command near a leg end** (`MissionCore._leg_end_cap`, in `permission()` after
   `_direction_limits`): in `MEASURED_ASK_PHASES` with the measured question's end keywords, no hold this tick, and
   the leg end within `LEG_END_REACH_M` 0.15 m. The cap is the layer's slack answer for the asked way at the end
   distance `LEG_END_LOOK_S` 0.1 s of the larger of the request and the measured speed ahead (the measured speed
   trails a slowing command), less the reading's width (the largest over `LEG_END_WIDTH_S` 0.5 s), and at least
   `LEG_END_FLOOR_MPS` 0.01 m/s. When it is below the permission's limit it becomes the limit (`why`
   `leg_end_cap`), which the loop applies after the slew as the permission cap. Outputs and the reading are still
   judged by the hold as before; the cap never makes a zero.
2. **End-hold watch** (`RealCuspMonitor`, `END_HOLD_S` 5 s): the core marks a hold decided by the slack
   (`end_hold_t`); the loop passes it as `note_obstacle(False, end_hold=True)` and does not withdraw the monitor's
   stop on that hold's wait. Near a cusp (≤ 5 cm) or inside a replan phase's final end window, 5 s from the first
   such hold without 1 cm of progress is a stop (`no_progress` at a cusp, `end_stall` at the final end) with
   `end_hold` in its record. A short DRIVE between holds does not restart the watch; 1 cm of progress, a new leg,
   an obstacle's stand or 5 s without an end hold does. The old 2 s cusp window and the mid-leg window treat an end
   hold as they treated it before (as the obstacle side's), so only this watch judges it. From the stop on, the
   existing path runs: the loop's 5 s measured stand, the warning (`end_hold` true), then the stop replan in
   `transport` / `return_home` within the mission's budget, else the mission ends as before; `end_stall` is the
   endpoint branch's warn-and-arrive, its 1 s stand counted from the stop (a truck held there has stood longer).
   A hold is the slack's only where the stop arc alone lets the asked speed through (`arc_limit ≥ asked_mps`).
   The stop's own zero request is asked both ways without the slack (`direction_unsure`); that hold does not withdraw
   the stop unless the permission met an obstacle (a blocked arc or path, stale evidence) or the layer stopped. A
   tracker's `cusp_pending` on the watch's last tick is the cusp's own stop, not `no_progress`.
3. **Record:** each `motion_hold` row gains `leg_end` (end distance, the reading's width over 0.5 s, whether the slack
   decided the hold); the stop's `cusp_stall` row and its warning carry `end_hold`. With the tracker's own leg-end
   values already in the row (`at_endpoint`, `cusp_pending`, `remaining_m`, the errors), a stall on the real truck
   tells width, distance and arrival apart.

## 3. Limits

- The constants (look-ahead 0.1 s, width window 0.5 s, floor 0.01 m/s, watch 5 s) are HIL-based operating values,
  not measured on the truck. If the truck's drive does not move at 0.01 m/s, the last millimetres are the hold's as
  before (the floor keeps the cap from stopping the truck itself).
- The watch covers cusps and the final end window of the replan phases; elsewhere an end hold is held as before.
- The replan from a stop has its own budget (`real_stop_replans`); a spent budget ends the mission as other stops do.

## 4. Tests

- `tests/unit/live/test_real_leg_end_creep.py`: the cap's value on real `DrivePermission` parts, its floor, no cap
  far from the end or in the simulation, the width window, the end-hold mark and its record, an obstacle hold not
  marked.
- `tests/unit/live/test_real_cusp.py`: the watch's 5 s, holds between short creeps, 1 cm restarts, the final end window,
  an obstacle's stand and a new leg drop it.
- `tests/unit/live/test_real_loop_stop_replan.py`: a transport held by the slack 3 cm short of a cusp is stopped after
  the watch, warned with `end_hold`, replanned and completes, its zero request answered `direction_unsure` as the real
  core does (without the loop change it holds to the test's limit); a return held at its final end stands a second
  from the watch's stop before the arrival.
- `tests/unit/live/test_real_leg_end_record.py` (with #857): the record fields, and a hold the arc alone refuses.
- HIL: the transport story (`test_real_run_hil_transport.py`) with the measured_over_allowed hold count against
  `keep_mh_*`.

## 5. Self-review

- Codex diagnosis rounds 1–2 (2026-12-08): P2s answered in 1 (the bound decided every row; the frame cycle; the
  slack at the end vs the standing width; the two distances). Round 2's advice is the shape of 2.1–2.2: cap the new
  output only and keep the hold on outputs and the reading; time the end hold apart from the obstacle stand, not
  reset by a short DRIVE; a distance floor or a lengthwise-only arrival was not taken (they widen the stop budget
  past the end or pass a 38 mm-off pose to the next leg).
- Codex implementation round 1 (2026-12-08), four P2, no P1: (1) the stop's own zero request withdrew it every 5 s --
  kept unless the permission met an obstacle; (2) the slack's lower limit hid an arc that refused the reading by
  itself -- the arc's limit is checked (in #857); (3) the final end stall arrived on the stop's own tick -- its 1 s
  stand now counts from the stop. Codex also asked for the permission before the arrival; where the permission acts a
  standing truck's zero request asks none, before 8.1 as now, and the arrival moves no wheel, so that part is not
  taken; (4) `cusp_pending` on the watch's last tick is judged as the cusp's.
- Codex implementation round 2 (2026-12-08), two P2, no P1: (1) an occupied cell at the end of an arc (or path) that
  still lets the asked speed through counted as obstacle evidence and withdrew the end watch's stop -- evidence now
  needs the blocked limit under the speed asked; (2) a final transport end stall arrived (and lowered) a second after
  the stop while the delivery straight's C1 cap kept refusing an occupied cell -- the arrival's stand restarts at each
  such refusal since the stop. `return_home` keeps its zero request unasked (Codex found no case for it).
- Codex implementation round 3 (2026-12-08, the last), two P2, no P1: (1) an occupied refusal one way under the other
  way's `direction_unsure` reason did not restart the arrival's stand -- the loop now marks a C1 zero cap by the traced
  evidence, not the reason's string; (2) not taken, a limit: an obstacle arriving on exactly the tick the stand's second
  ends is not asked before that tick's arrival (the loop decides arrivals before the tick's permission, as for every
  arrival before 8.1); the lowering that follows moves no wheel and the next drive asks the permission. Review closed
  at three rounds (lead's rule).
