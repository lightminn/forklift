# A's approach-end heading miss and insert-end pose error: warn and go on (2026-12-07)

User decision 2026-12-07 (via the lead), option (b) of the A fork fit review
(`docs/plans/2026-12-07-a-fork-fit.md`, kept as the design record for the later fit judgement): **A's approach-end
heading miss and insert-end pose error are warned and recorded and the mission goes on, with no fit judgement.** The
0.06 m/s insert cap, the D5 bypass (the operator-confirmed region) and the bystander STOP stay as they are. The fork
to pallet contact risk is an operating risk, stated below. The fit judgement comes back as option (a) after the pocket
walls are taped on the hardware day (9-2 item 11a). Small PR, before the hardware day. Built on refusal bundle 4
(`2026-12-07-refusal-bundle-4.md`, PR #784), whose C endpoint latch it extends to A.

## Changes

1. **Approach and insert final ends (A and C).** `_real_c_endpoint` becomes `_real_latched_endpoint`: the real truck,
   kind A or C, SLAM on, phase approach or insert. The latch `_c_end_miss` becomes `_end_miss` (same key: mission,
   generation, phase, phase start; same condition: the final `endpoint_heading` miss, not off the path, not at a
   cusp). A latched end holds at wheels 0, stands 1 s, warns `endpoint_off_tolerance` and arrives where it stands, as
   C's. B is unchanged (its approach-only end has its own handoff).
2. **A's approach end** then goes on as a normal arrival: the insert begins from that stand (no transition check; A
   has none today).
3. **A's insert end.** `_real_insert_end`: a settled pose outside the tracker's tolerance, which ended A
   `recovery_required / insert_end:pose_out_of_range`, is now the warning `insert_end_off_target` {along, across, yaw}
   -- one screen line (`hooks.warn`) and one record line (`state["a_mission"]`, a mission key, copied to the session
   result) -- and the lift goes on. The settle wait, the D5 (bypass) check at the stand, the lift and its operator
   check are unchanged. C keeps its own form (warning, then `c_insert_end_check`).
4. **Unchanged:** the simulation (no real vehicle: no latch, `pose_out_of_range` never reached), B, the insert's own
   tracking while moving (cross track, off path, the stall budget), the 0.06 m/s cap, the D5 bypass.

## Operating risk (stated, not hidden)

With no fit judgement, A may drive its forks into a pallet whose pockets it misses: the approach end can be off
heading by more than 20 mrad and the insert end off by more than the tracker's 8 mm. What limits the harm is the
0.06 m/s insert cap, the operator watching with the bystander STOP, and the lift's operator check (the pallet must come
up for the operator to confirm). The records (`endpoint_off_tolerance`, `insert_end_off_target`) are what the hardware
day reads to decide where to fix next.

## Follow-ups kept from the A fit review (Codex plan round 1)

- The face for a fit judgement must use the planner's own pallet depth (the S10 setup's, not the bundled spec's).
- A map-fixed pallet does not cancel SLAM error; a fit pass would be a nominal fit on the map pose.
- Ends-only checks miss contact mid-insert; option (a) needs C's per-write envelope checks for A too.

## Tests (first)

- core (`tests/unit/mission/test_core_real_loop_gates.py`): A's insert end off target -- sideways, past the goal, and
  the 3 cm residual motion -- lifts with `insert_end_off_target` (record and one warn row); the settle-back case is
  unchanged; the simulation insert end is as before.
- loop (`tests/unit/live/test_real_loop_a_endpoint.py`, the S10 rig): A's approach end off heading warns
  `endpoint_off_tolerance` and inserts; A's insert end off heading lifts with `insert_end_off_target`; with no miss,
  no warning; B's end unchanged (existing B tests).
- mission keys: `a_mission` in `MISSION_KEYS["state"]`; the session result carries it.

## Gates

ws1 targeted tests; runs29 replay gate (the mission core changes); full ws1 pytest with the operating HIL on the final
tree; Codex implementation review to "New P1/P2: none".

## Self-review

| Review | Findings | Taken |
|---|---|---|
| Codex A fit plan round 1 | See `2026-12-07-a-fork-fit.md`: with the nominal fit (m_eff 45 mm, estimated walls) a heading miss past 20 mrad is refused at any offset, so the fit plan would not add attempts; three P1s for a real fit judgement. | User decision (b): warn and go on now, fit judgement after the walls are taped; the P1s are the follow-ups above. |
| Codex implementation round 1 | No P1/P2. **P3:** while the insert waits at the approach end (`run_time_short:insert`) the same stand's `endpoint_off_tolerance` record was appended every tick (one screen row); a latched end was still bound to the stall replan budget (`len(stall_replans) < 2`), so a spent budget turned the miss back into `Tracking failed`. | One record per stand (same phase and stand start); a latched A / C end is warned whatever the budget. Tests for both. |
