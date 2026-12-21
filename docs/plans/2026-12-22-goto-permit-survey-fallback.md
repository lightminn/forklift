# Drive to a spot (a): the strict permit reads the survey map for the band the LiDAR cannot see

Lead decision 2026-12-22 (after PR-D/E #1052): (c) the HIL goal moves into the open and the turned goal stays as an
`xfail(strict=False)` record; (a) follows at once as its own PR, before any real-truck goto; (b) (advisory for the
last approach) is not done.

## 1. The problem, measured

While the goto client holds the lease the bridge's permit is strict: every cell a stop arc sweeps must be freshly FREE
on the live scan. The forward 180° A2 never sees a strip beside and behind the truck's own outline, so the last
0.1-0.3 m of an approach is refused on `unknown` with the stop arc at 0 m:

- 8 laptop/ws1 HIL runs of the goto drive (hilB-G, hilO1-2, ws1 30919): 352 `permit_blocked`/`stalled` records with
  `blocked: unknown`; 296 forward, 56 reverse.
- The first refused cell's distance from the outline (`outline_m`): 0.0 (296), 0.023-0.038 (28), 0.103 (28). None
  further out.
- Outcome: the truck stops 0.17-0.86 m short whenever its last correction needs such a cell (ws1 30919 turned goal
  0.17 m, hilO2 goal (3.0, 0.4) 0.86 m after an overshoot that needed backing). Raising the reverse cost (PR-D/E)
  changes nothing when backing is the only way.

## 2. What changes (scope fixed by the lead; v2 after Codex design round 1)

Only while the goto client holds the lease, checked at the permit call itself (the arbiter's lease, not only the
`goto_strict` flag of the last `_goto_step`), and only for the cells the strict permit judges:

1. **Which cells.** A cell of the permit's snapshot whose state is UNKNOWN and that overlaps the truck's present
   body outline (`own_footprint` at the permit's pose) grown by `band_m`. Overlap uses the rule `shape_cells`
   uses: rectangles grown per axis, so a cell centre up to `band_m` + half a cell from a side (0.125 m) and about
   0.177 m at a corner. The cells wholly inside the outline are exempt today and stay so.
2. **Never substituted FREE**:
   - a cell the LiDAR saw OCCUPIED in any snapshot the layer worker produced since the goto took the lease, dilated
     by one cell. Keys are odometry-frame cells, gathered in the worker for every snapshot it makes, not only the ones
     `_answer` reads (Codex r2 P1-3). They survive a `coast` new layer, because the odometry frame is kept. A real
     continuity break (encoder restart, the hold's `moved`, a DEGRADE odometry reason) cannot carry them, so it turns
     the FREE fallback off for the rest of that goal. A survey FREE never releases an obstacle that was seen and then
     hidden in the blind strip, or that aged out after 0.35 s;
   - a cell whose error margin (5) exceeds `margin_max_m`;
   - a cell whose grown square (cell square + margin) reaches outside the survey zone or the map array (Codex P1-4).
3. **What a candidate becomes.** Take every survey cell overlapping the live cell's square in map coordinates, grown
   by its margin:
   - any occupied: OCCUPIED. This only adds a block and has no margin cap. The block record says so (`map_cells` > 0
     among its blocked cells), and the goto client's reverse avoidance treats a backing block on map-substituted
     cells as it treats `unknown` (Codex r3 P2-1);
   - all free and none of rule 2 applies: FREE, with `free_stamp` = the snapshot's stamp. The real live cells the arc
     also sweeps keep their own stamps, so the permit's age check still holds through them;
   - otherwise it stays UNKNOWN and the permit refuses as today.

   A FREE, OCCUPIED or RETAINED cell of the live snapshot is never touched.
4. **The frame and the fix** (Codex P1-1).
   - `T_map<-layer = corr ∘ T_wheel<-rear(now) ∘ inverse(T_layer<-rear(now))`. Both poses are this cycle's rear
     axle: `wheel_pose.view()` and the permit's pose, updated from the same STATE.
   - `corr` reaches the bridge as a **fix**, sent after every standing look in a `goto_status` the client awaits the
     ack of before its next drive command: `{look_id, status, corr, restarts, driven_m}`.
   - A refused look sends a fix with status `refused` and no `corr`, which turns the FREE fallback off until the next
     accepted look.
   - The bridge keeps only the lease holder's latest fix. FREE needs all of:
     - the fix accepted;
     - `wheel_pose.view()` not None;
     - `wheel_pose.restarts == fix.restarts`;
     - the path since the fix (the bridge's `wheel_pose` `driven_m` minus the fix's) at most `path_max_m`;
     - no scan hold in progress, and no `coast` since the fix. A hold means a wheel's counts stood while it was
       driven, so where the truck is is unknown; a `coast` ends a hold without confirming motion. Either one voids the
       fix until the next accepted look (Codex r3 P1-1). The OCCUPIED memory is kept through both.
5. **The error margin per cell** (Codex P1-2, r2): `m = m0 + θ0·(s + r) + b·s²/2 + b·s·r`, with:
   - `s` = path since the fix;
   - `r` = the distance from the rear axle to the cell square's farthest corner;
   - `b` = 0.028 m⁻¹, the encoder curvature bias the drive-to-spot measurement runs with (plan
     2026-12-22-drive-to-spot.md);
   - `m0` = 0.05 m and `θ0` = 1.5°, both simulation values: the HIL scores the truth against the belief at every
     accepted look, as a position and as a heading, and requires both bounds.
   - **On the real truck the FREE fallback is off while `m0` or `θ0` is `measured: false`** (Codex r2 new P1-1).
     The strict permit then stays as it is today, and only the OCCUPIED substitution, which adds blocks, runs. The
     model and HIL runs enable it through an explicit model settings file. The real values come from the survey day's
     standing looks.
   - `margin_max_m` = 0.15 and `path_max_m` = 1.5. At s = 0, r = 1.21 m: m = 0.082. At s = 0.5, r = 0.5: m = 0.087.
     At s = 1.0, r = 1.21: m = 0.156, so a far cell is refused after 1 m.
6. **Settings** (`config/real/goto_permit_fallback.yaml`, its own file: the obstacle-layer file is hashed by survey
   bundles):
   - `band_m: 0.10`. Basis: the 352 `unknown` records of eight HIL runs list up to 20 refused cells each, and every
     listed cell lies within 0.103 m of both the checked outline (front 1.29 m) and the body outline (front 0.94 m).
     The cells sit beside and behind the rear axle and, reversing, at the body's front face;
   - `m0`, `b`, `margin_max_m`, `path_max_m`, each with its basis;
   - `enabled: true`. `false` gives today's strict permit exactly.
7. **Seen.** Per permit answer the counts substituted FREE, OCCUPIED, and refused by rule 2:
   - a record row `permit_fallback` when they change;
   - the state's `goto.permit_fallback`;
   - a page warning line while FREE > 0 ("지도 값으로 판단한 칸 N").
8. **Cost** (Codex P2-2). The substitution is computed once per cycle, not per permit call. The substituted
   snapshot object is reused while the source snapshot and the substituted cells and values are unchanged, so the
   bundle's install cache keys as before. The HIL reads `loop_slow` (must be none) and the cycle maximum.
9. **Off again.** `set_strict(False)`, a lost lease, or a fix that no longer holds stops the fallback at that
   permit call.

The permission core (`drive_permission.py`) is not changed.

## 3. Tests (written first)

- Unit `tests/unit/tools/test_bridge_scan_fallback.py`:
  - every rule of 2-5 on a fixed source snapshot, with different origins and resolutions, a 90° turn, an asymmetric
    obstacle, the zone edge and a cell corner overlap;
  - the `DriveMap.data[y, x]` vs `GridSnapshot.state[x, y]` order;
  - an OCCUPIED that ages out to UNKNOWN while the survey says FREE stays blocked;
  - a fix changed mid-drive, a refused look, an encoder restart and then a new accepted look;
  - the margin cap on its own: a test settings file with a lowered `margin_max_m` lets a near cell through and
    refuses a far one within `path_max_m` (Codex r2 new P2-1); the path cap separately;
  - the real truck with `measured: false` and an accepted fix: no FREE, OCCUPIED still substituted;
  - a `coast` new layer keeps the memory; a continuity break turns FREE off for the goal;
  - a refused look (`no_scans`, `no_mount`, a refused match) and an unacknowledged fix leave FREE off;
  - the same snapshot turned on → off → on with another fix;
  - the counts.
- Integration (bridge, wall clock):
  - after the goto ends (release, STOP, lease expiry, child death) the first manual command and a next goto entry
    are judged exactly as by an `enabled: false` twin with the same drive map, strict switch and STATE/scan history;
  - the warning reaches the state.
- HIL:
  - `test_goto_drive_hil[turned]` loses its `xfail` and passes twice in a row on ws1. Each run must show:
    - `released > 0`. `released` counts only cycles that sent the MCU a nonzero speed in a direction whose answer
      used FREE substitutions, after every direction asked that cycle and the final steering check passed. For each
      such cycle the bridge evaluates the source snapshot once, with a separate permit bundle (never the live one's
      cache) at the same pose, curvature and check speed; `released` counts the cycles where that answer is `unknown` /
      0 (Codex r2 P2-4, r3 P2-2);
    - movement in that direction after it;
    - no `loop_slow` in **any** attempt: a `loop_slow` attempt fails the run instead of being retried (Codex r2
      new P2-2);
    - every accepted look within `m0` and `θ0` of the truth;
  - a survey obstacle in the band at the final pose shows `UNKNOWN → OCCUPIED` substitutions > 0 and its block holds;
  - `[open]` and the explore handoff still pass.
- The replay gate (runs29) before merge, at the lead's request.

## 4. Not in scope

- Cells behind the truck farther than `band_m`.
- Objects that entered the band after the survey and that the LiDAR never saw. The survey map is taken as true there,
  as the lead's rule accepts.
- The planner side (it already plans on the survey map).

## 5. Self-review and review rounds

- Design, Codex (one thread), three rounds: 8 → 6 → 3 P1/P2. All of round 3 went into this plan: a hold or coast
  voids the fix, `map_cells` on blocks, `released` measured against the source snapshot, and the cycles that count.
- Implementation, where it differs from section 3:
  - The OCCUPIED memory (`SeenMemory`) covers the layer's whole hall in the odometry frame. The published snapshots
    are windows that move with the truck, so each window is placed by its own origin.
  - The survey-obstacle case (UNKNOWN → OCCUPIED, block held, `map_cells`) is tested on the scan permit, not in the
    HIL.
  - "Unchanged after the screen takes the truck back" is shown in two places. On the scan permit, an
    `enabled: false` twin with the same history gives the same answers once strict is off. The HIL also checks that
    the fallback state is gone after the goto.
  - A fix the session cannot read turns FREE off, as a refused look does.
- Implementation review: section 6 lists the rounds.
