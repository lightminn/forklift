# Drive to a spot (a): the strict permit reads the survey map for a band round the truck

Lead decision 2026-12-22 (after PR-D/E #1052): (c) the HIL goal moves into the open and the turned goal stays as an
`xfail(strict=False)` record; (a) follows at once as its own PR, before any real-truck goto; (b) (advisory for the
last approach) is not done.

## 1. The problem, measured

While the goto client holds the lease the bridge's permit is strict: every cell a stop arc sweeps must be freshly FREE
on the live scan. Next to the truck there are always cells no beam cleared: directions with no return (a far wall), and
the edge the pose error takes off what was cleared. On the 2026-12-21 survey drive the strict permit would not have let
the truck start at any of its stands (section 2.6). On the HIL the last 0.1-0.3 m of an approach is refused on
`unknown` with the stop arc at 0 m:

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

1. **Which cells.** A cell of the permit's snapshot whose state is UNKNOWN and that overlaps the outline the permit
   checks at the truck's present pose (front 1.29 m: the fork tips) grown by `band_m`. Overlap uses the rule
   `shape_cells` uses: rectangles grown per axis, so a cell centre up to `band_m` + half a cell from a side (0.175 m).
   The cells wholly inside the body are exempt today and stay so. (Until 2026-12-22 the band was drawn round the body
   alone, front 0.94 m, and left out the cells beside the forks that the permit does check.)
2. **Never substituted FREE**:
   - a cell the LiDAR saw OCCUPIED in any snapshot the layer worker produced since the drive map was put on,
     **whoever drove then** (implementation round 2 P1-2: an operator passes an obstacle, it slips into the blind
     strip, then the goto takes the truck), dilated by one cell. Keys are odometry-frame cells, gathered in the worker
     for every snapshot it makes, not only the ones `_answer` reads (Codex r2 P1-3). They survive a `coast` new
     layer, because the odometry frame is kept. A real continuity break (encoder restart, a DEGRADE odometry
     reason) cannot carry them, so it turns the FREE fallback off for the rest of that goal. A
     survey FREE never releases an obstacle that was seen and then hidden in the blind strip, or that aged out after
     0.35 s. A mark goes away in two ways only: fresh FREE evidence newer than the mark, on the strict permit's rule,
     or `memory_path_m` = 5.0 m of driving since it was last seen. The 5 m is an estimate on the long side, not a
     measurement: with the curvature bias `b` the odometry is b·s²/2 = 0.35 m aside after 5 m, about the truck's half
     width, so an older mark no longer says which cell it is about;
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
     ack of before its next drive command: `{look_id, status, corr, restarts, driven_m, stamp_s, ambiguous, stats}`.
     Only an ack within 10 s counts. A busy bridge or no answer is asked again until then, standing; `invalid` or a
     lost lease ends it at once. Without an ack the goal ends `failed` / `fix_not_sent`.
   - `ambiguous`: the start look holds at another place of the map too (implementation round 2 P1-1). The client
     keeps every such place and matches each again at every later look, until one is left. A place the scans fit but
     the matcher refused for how far or how surely (`bound`, `not_unique`, `ambiguous`) counts too (round 3 P1-2).
     Until one is left FREE is off, the page says so, and no arrival is said: a goal reached ends `failed` /
     `place_ambiguous`. The truck still drives on the first place; choosing one on the map is a follow-up PR, and no
     goto runs on the real truck before it (lead 2026-12-22).
   - A refused look sends a fix with status `refused` and no `corr`, which turns the FREE fallback off until the next
     accepted look.
   - The bridge keeps only the lease holder's latest fix. FREE needs all of:
     - the fix accepted;
     - `wheel_pose.view()` not None;
     - `wheel_pose.restarts == fix.restarts`, and no restart since the goto began (one wheel's dropout too);
     - the path since the fix (the bridge's `wheel_pose` `driven_m` minus the fix's) at most `path_max_m`;
     - no scan hold longer than the permit's evidence age (`evidence_max_age_s`, 0.55 s) and no `coast` since the
       fix. A `coast` ends a hold without confirming motion; a long hold leaves no scan placed on what the wheels say.
       Either one voids the fix until the next accepted look (Codex r3 P1-1). The OCCUPIED memory is kept through
       both. **A shorter hold that ends with the wheels counting (`moved`) changes nothing**: at every start the duty
       is on for a STATE or two before the wheels turn, the layer keeps its frame through it, and so does the fix. The
       first version took `moved` for a continuity break and turned FREE off for the whole goal at its first start
       (HIL ws1 30932 `[turned]` and the laptop's repeat of it: `off: continuity` 20 ms after the first command).
5. **The error margin per cell** (Codex P1-2, r2): `m = m0 + θ0·(s + r) + b·s²/2 + b·s·r`, with:
   - `s` = path since the fix;
   - `r` = the distance from the rear axle to the cell square's farthest corner;
   - `b` = 0.028 m⁻¹, the encoder curvature bias the drive-to-spot measurement runs with (plan
     2026-12-22-drive-to-spot.md);
   - `m0`, `θ0` and `margin_max_m` in two sets, the **model**'s and the **real** truck's:

   | | m0 | θ0 | margin_max | rests on |
   |---|---|---|---|---|
   | model | 0.05 m | 1.5° | 0.19 m | the HIL scores every accepted look against the truth, position and heading |
   | real | 0.08 m | 2.0° | 0.24 m | the 2026-12-21 practice survey (below), an estimate |

   - **FREE is on for the real truck with these estimates** (lead decision 2026-12-22, replacing the "off while
     `measured: false`" of design round 2). The user's rule for the real truck is that an accuracy not yet measured
     warns and records, and never refuses. With FREE off the truck stays 0.17-0.86 m short, which is the very fault
     this PR is for. What stands in for the measurement: a larger bound only asks for a larger free survey around
     each cell; a cell seen OCCUPIED is never freed; survey-unknown stays blocked; no FREE without an accepted look,
     after a hold, a coast or a break, or past the caps. The page adds "맞춤 오차는 추정값", and the record carries
     the values with their sources (row `goto_permit_fallback`).
   - **The real values** (`tools/look_scatter.py`, 6 stands of the 2026-12-21 practice survey, 64 looks of 3 scans,
     all accepted):
     - looks of one stand lie within 0.029 m / 0.25° of their mean;
     - the stands' means lie within 0.063 m / 0.24° of the survey graph's pose carried on by the encoders, which
       holds the odometry's own error too;
     - the map was built from these same scans, so a bias common to both does not show, and nothing here is an
       independent reference. `m0` is 0.063 + 0.0155 (that stand's own scatter) rounded up. `θ0` is 0.25 + 0.24 plus
       1.5° for the LiDAR's 180° mounting angle, which was set by eye.
     - The goto's own looks keep their scans and numbers in `goto_drive.json` and the record, so the scatter gathers
       from ordinary drives; no extra measurement is asked of anyone.
   - **The cap must let the band through**: at the band's farthest corner (r = 1.59 m) after the client's whole look
     spacing, 1.0 m plus 0.1 m to stop, the margin is 0.240 m on the real bounds and 0.187 m on the model's. A unit
     test holds the settings file to it: every band cell freed over that distance.

     The rule itself is unchanged: the whole square grown by the margin must be free in the survey, so a larger cap
     lets a less certain cell through only where the survey is free that much further around it.
6. **Settings** (`config/real/goto_permit_fallback.yaml`, its own file: the obstacle-layer file is hashed by survey
   bundles):
   - `band_m: 0.15` round the checked outline (lead 2026-12-22). Basis: the 2026-12-21 survey's own scans, STATEs, map
     and zone through the bridge's permit code, the loose steering link and the real settings
     (`tools/hwday/goto_start_replay.py`; 414 moments, 0.5 s apart). A start one way counts only when the other way
     allows the encoders' speed error of that moment too (0.052 m/s straight, 0.057 turned right, 0.060 left, with the
     oldest STATE the bridge still reads), as the bridge wants it (section 6). The look is taken as new and exact.
     With the whole outline inside the zone, five stands and 86 moments moving; turned is forward / reverse:

     | band | stands that start at every steering, both ways | moving, straight | turned right | turned left |
     |---|---|---|---|---|
     | no map | 0 of 5 | 0 % | 0 / 0 % | 0 / 0 % |
     | 0.10 | 2 of 5 | 91 % | 23 / 43 % | 14 / 43 % |
     | 0.12 | 3 of 5 | 91 % | 71 / 81 % | 57 / 80 % |
     | **0.15** | 5 of 5 | 91 % | 91 / 91 % | 91 / 91 % |

     (One moment of 112 at the second stand, the truck just setting off, does not start.) The sixth stand lay 0.16 m
     outside the survey's zone: the goto client does not start there at all. Round the body alone (0.10) three of the
     six stands had no start, by an earlier and kinder script.

     At 0.10 the turned HIL goal in the sparse view stood for good on one cell 0.298 m behind the axle, 3 mm past the
     band. 0.15 is what the HIL then arrived with. Limits of this record: one room, driven out and back once; two of the
     stands hold 277 of the 323 standing moments; steering at three places, not swept; the band was chosen on the same
     data it is checked on. The replay runs again on every new survey (truck-day order sheet), and the stands are a unit
     test (`tests/unit/tools/test_goto_start_replay.py`).
     **Risk: a person or a thing that came behind the truck after the survey, in a direction with no return, is not
     known to the permit.** What stands against it: the reverse speed stays inside what the permit allows over the known
     cells; anything the LiDAR saw OCCUPIED within the last 5 m of driving is not freed; the page counts the cells judged
     on the map while there are any; the first goto on the truck has one person watching behind (truck-day order sheet);
   - `m0`, `b`, `margin_max_m`, `path_max_m`, each with its basis;
   - `enabled: true`. `false` gives today's strict permit exactly.
7. **Seen.** Per permit answer the counts substituted FREE, OCCUPIED, and refused by rule 2:
   - a record row `permit_fallback` when they change;
   - the state's `goto.permit_fallback`;
   - a page warning line while FREE > 0 ("지금 라이다 값이 없는 차 옆 N칸을 지도 값으로 판단 중");
   - the state's `goto.held` {side, blocked} once a cell on one side has kept the truck standing for 2 s, and the page's
     top line ("뒤쪽이 막혀 출발하지 못하고 있습니다"): the side in the way need not be the side asked for;
   - a record row `goto_memory_aged` when a remembered obstacle past the 5 m limit lies on or beside a freed cell, each
     mark once, with where it lies and how much driving ago it was seen.
8. **Cost** (Codex P2-2). The substitution is computed once per cycle, not per permit call. The substituted
   snapshot object is reused while the source snapshot and the substituted cells and values are unchanged, so the
   bundle's install cache keys as before. The HIL reads `loop_slow` (must be none) and the cycle maximum.
9. **Off again.** `set_strict(False)`, a lost lease, or a fix that no longer holds stops the fallback at that
   permit call.

The permission core (`drive_permission.py`) decides as before; with the compiled kernel it prepares an arc's checks
over arrays instead of one by one, bit for bit the same (`tests/unit/control/test_permission_checks_flat.py`), because
that preparation was most of an install's time (section 6, cost).

## 3. Tests (written first)

- Unit `tests/unit/tools/test_bridge_scan_fallback.py`:
  - every rule of 2-5 on a fixed source snapshot, with different origins and resolutions, a 90° turn, an asymmetric
    obstacle, the zone edge and a cell corner overlap;
  - the `DriveMap.data[y, x]` vs `GridSnapshot.state[x, y]` order;
  - an OCCUPIED that ages out to UNKNOWN while the survey says FREE stays blocked;
  - a fix changed mid-drive, a refused look, an encoder restart and then a new accepted look;
  - the margin cap on its own: a test settings file with a lowered `margin_max_m` lets a near cell through and
    refuses a far one within `path_max_m` (Codex r2 new P2-1); the path cap separately;
  - the real settings file: every band cell freed from the look to 1.1 m past it, `estimated` said;
  - a `coast` new layer keeps the memory; a continuity break turns FREE off for the goal;
  - a refused look (`no_scans`, `no_mount`, a refused match) and an unacknowledged fix leave FREE off;
  - the same snapshot turned on → off → on with another fix;
  - the counts.
- Integration (bridge, wall clock):
  - after the goto ends (release, STOP, lease expiry, child death) the first manual command and a next goto entry
    are judged exactly as by an `enabled: false` twin with the same drive map, strict switch and STATE/scan history;
  - the warning reaches the state.
- HIL:
  - `test_goto_drive_hil[turned]` loses its `xfail` and passes twice in a row on ws1, as does the same goal on the real
    truck's bounds (`[turned-real-bounds]`). Each run must show:
    - `released > 0`. `released` counts only cycles that sent the MCU a nonzero speed in a direction whose answer
      used FREE substitutions, after every direction asked that cycle and the final steering check passed. For each
      such cycle the source snapshot is asked the same question anew, with a permit bundle of its own, at the same
      pose, curvature and check speed -- after the run, from the questions kept (asked inside the cycle it cost 3 ms
      a cycle and slowed the loop it measured); `released` counts the cycles where that answer is `unknown` /
      0 (Codex r2 P2-4, r3 P2-2);
    - movement in that direction after it;
    - no `loop_slow` stop and no MCU fault stop, with no second attempt; the cycles over 40 ms are only counted;
    - every accepted look within the `m0` and `θ0` in use, by the truth;
  - a survey obstacle in the band at the final pose shows `UNKNOWN → OCCUPIED` substitutions > 0 and its block holds;
  - `[open]` and the explore handoff still pass.
- The replay gate (runs29) before merge, at the lead's request.

## 4. Not in scope

- Cells farther out than `band_m`.
- The no-return policy (`config/real/lidar.yaml` `no_return`: a marked beam clears 1.5 m) on the bridge. A follow-up
  candidate: replayed on the same record with the older 0.10 band round the body, it raised the standing starts from 63
  % to 94 % forward and 100 % back (one side asked at a time). It needs the marked scans on the bridge's intake.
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

## 6. Implementation review

**Round 1** (Codex, 4 P1 + 6 P2), all taken:

| finding | change |
|---|---|
| P1 a rejected (`busy`) fix left the old one in force | `send_fix` repeats until the bridge has it; else the goal ends |
| P1 one wheel's dropout did not end FREE | a restart of the wheel pose during the goto turns FREE off for it |
| P1 the OCCUPIED memory forgot what lay outside the hall | the memory lies around where the goto began; past it nothing is freed |
| P1 settings such as `"false"` or a bare number were accepted | strict types, refused at load |
| P2 a new fix took effect one answer late | the substitution is recomputed when the fix arrives |
| P2 the source bundle of `released` was not advanced | advanced and installed with the live one |
| P2 `released` > 0 did not show movement | the HIL measures the true displacement after each release |
| P2 the first answer after strict off could differ from the disabled twin | the installed arcs are dropped at the switch, in both |
| P2 a survey cell only touching the grown square was missed | closed on both sides |
| P2 the HIL's look bounds were constants | read from the settings in use |

Found beside them: the bundle's key held an `id()` that a later snapshot could reuse (now a counter), and a look
taken before a coast but answered after it cleared the coast (now judged by the look's own stamp). The `released`
check asks the permit a second time, so it runs in the HIL only.

**Cost, on against off** (`tools/hwday/goto_permit_cost.py`, laptop, numba, the memory full; the STATE, the scans, the
substitution and both directions' answers of one cycle, a cycle each 20 ms with the layer worker beside it, 300 cycles
a line, three runs):

| | arcs | p50 ms | p99 ms | max ms |
|---|---|---|---|---|
| off | 3 | 2.0-2.1 | 4.5-5.2 | 5.3-6.7 |
| off | 11 | 1.8-2.0 | 9.2-11.2 | 9.5-15.9 |
| on | 3 | 2.7-2.8 | 4.7-5.1 | 5.3-6.3 |
| on | 11 | 2.6-2.8 | 6.9-7.7 | 7.4, 8.1, 12.1 |

The lead's target is a longest cycle within 10 ms on the laptop: two of the three runs meet it, the third has one
cycle at 12.1 ms (the same run with the fallback off: 15.9). Reduced by: the survey read through running sums instead
of a loop over the cells (2-4 ms before), the installs' checks over arrays (22 arcs 9.8 -> 3.6 ms). Nothing was moved to
a worker or spread over cycles, so no answer is ever late. On the Jetson
(2026-12-22, commit 564f89b54, three runs, no motor and no port): with the map on and 11 arcs p50 4.5-4.7, p99
16.2-16.5, longest 16.7-19.4 ms; the third longest cycle of a second 16.1-16.2 ms against the limit of 25. With the map
off the first run of each had one cycle of 59.5-59.8 ms. The likely cause is a full garbage collection: the bridge
freezes the start-up's objects before its first cycle (`freeze_startup`) and this script did not (one full collection is
29 ms on the laptop, the first permit answer 1.5 ms). The script freezes now; the next truck day's run shows whether
that was it.

**Round 2** (Codex, 2 P1 + 5 P2), all taken:

| finding | change |
|---|---|
| P1-1 two alike places: the first accepted seed frees the cells of the wrong one | `localize` tries every seed; the other places are kept and matched again at each look; `ambiguous` keeps FREE off |
| P1-2 what was seen before the goto took the truck was not remembered | one memory for the drive-map session, whoever drives, with a path range |
| P2 `invalid` counted as a delivery | only an ack does |
| P2 an ack after the deadline counted | late, so not delivered |
| P2 `released` compared arcs kept from an older pose | the source bundle starts anew at each question |
| P2 the HIL's truth was stamped when read | each tick at its own CLOCK_MONOTONIC |
| P2 the HIL read a fault stop from the cycle's last STATE only | from every STATE the host took |

**Found by the HIL** (ws1 30932 on 145037ae8: `[open]` and `[turned-real-bounds]` passed, `[turned]` stood 0.21 m off;
the laptop repeated it), both of them faults the real truck would have met too:

- the stand before a start (`moved`) turned FREE off for the whole goal: section 2.4;
- the arrival was judged at a leg's end only. In three runs the truck drove over the goal within 5 mm and 0.1 deg by
  its own odometry, followed the rest of its path past it to back in again, and stood 0.2 m on, 0.35 m before a block,
  with 0.02 m/s allowed: too little to start. `GoalPass` now ends a leg at its nearest to the goal inside 0.10 m (the
  heading too when one was given), and the standing look there judges the arrival.

After both, on the laptop: `[turned]` 0.011 m and `[turned-real-bounds]` 0.013 m off by the truth, 198 and 223 cycles
driven on the survey's FREE alone, 0.85 m and 0.89 m moved in them, no cycle over 40 ms (longest 19.7 and 14.9 ms).

Both collision cases are tests that fail on the code before the fix (145037ae8, run with the same test files) and
pass after: `test_what_was_seen_behind_before_the_goto_took_the_truck_is_not_freed` (before: 0.085 m/s allowed over the
cell), `test_a_look_that_holds_at_two_places_frees_nothing_until_one_is_left` and, on the client's side,
`test_a_look_that_holds_at_two_alike_places_says_so_until_one_is_left`.

**Round 3** (Codex on 7fc681995, 3 P1 + 3 P2):

| finding | change |
|---|---|
| P1-1 counts lost on one wheel for 80 ms turned the frame 0.7 deg, and FREE stayed on | replaced by round 5's rule |
| P1-2 the true place, 0.04 deg past the matcher's bound, was dropped and the wrong one stood alone | a place the scans fit stays a rival whatever the bound says |
| P1-3 5 m of driving forgets a mark although the truck came back to the same spot | a limit reproduced and accepted by the lead (2026-12-22), on the premise that a person watches the real truck drive; each time it matters the record says so (`goto_memory_aged`) |
| P2-1 an arrival was said while two places held | `failed` / `place_ambiguous` |
| P2-2 `at_goal` legs reset the fail count: no end | `GOAL_STANDS_MAX` = 3 stands the look denies end the goal, `failed` / `goal_missed` |
| P2-3 a pass 9.5-10 cm aside was missed | the nearest point is kept once inside 0.10 m, and going away ends the leg past it too |

The lead's question on the stand at the nearest point is answered by
`test_a_stand_at_the_goal_the_look_puts_short_of_it_is_driven_on_from` (0.25 m short at the look: driven on, two
starts, arrived) and `test_stands_at_the_goal_that_every_look_denies_end_the_goal` (three stands, then the reason).

**The LiDAR's view.** For a few hours of 2026-12-22 this plan said that the real LiDAR sees the front half round only.
That was wrong and rested on nothing: `yaw_deg: 180` in `config/real/lidar.yaml` is how it is mounted. The 2026-12-21
practice survey (2462 scans, truck frame, 0 deg ahead, left +) has returns on 78 % of the beams ahead and 65 % behind.
Two directions returned little: straight behind (+155..-150 deg, 0-13 % of the beams in most 5 deg bins) and front left
(+30..+65 deg, 22-65 %). They are places with no return and not the truck hiding them: they change with where the truck
stands, except -165..-160 deg, empty at every place. A beam with no return leaves its cells unknown on the bridge:
`ScanFeed` turns every range that is not finite into NaN, the raw topic's +inf too. (A table here that said the truck
starts without the map had put the +inf in after `ScanFeed`; it was wrong and is gone.)

**The HIL** runs in two views, `round` and `measured`, where those two directions return nothing. All three goals must
arrive in both (lead 2026-12-22: `round` twice on ws1, `measured` once). Laptop, band 0.15 (debugging only, the verdict
is ws1's), no stop, longest cycle 15.5 ms:

| goal | `round`, off by the truth | `measured` |
|---|---|---|
| open | 0.096 m | 0.106 m |
| turned | 0.019 m | 0.013 m |
| turned, real bounds | 0.015 m | 0.015 m |

It reads the truck's own layer file as it is; until 2026-12-22 it turned `inside_free_observed` on, which the truck has
off. (On the survey record the two gave the same starts, by the earlier script.) What still differs from the truck:

- the scans have no range noise and no motion within a turn, come 20 ms old (the truck's 85 ms) and see only the room's
  boxes; the scan code is the test's own (`MOUNT`, `UNSEEN_DEG`, `TruthFeed`), the LiDAR's place `lidar.yaml`'s;
- the steering link is the loose model of `config/real/steer_link.yaml`, not the truck's play;
- two of the three goals run on the model's look bounds, `turned-real-bounds` on the truck's;
- the scan clock is not the link's RAW one, and the wheel acceleration is the permit's default;
- the bridge and the client run on the laptop's or ws1's CPU (the permit's cost on the Jetson: above).

One earlier laptop round had three COMMAND_TIMEOUT stops with cycles of 60-80 ms while Codex's reproductions ran on the
same laptop. It is not counted; on ws1 the same would stop the merge.

**Round 4** (Codex on 71222661c, 2 P1 + 4 P2):

| finding | change |
|---|---|
| P1-1 both wheels' counts gone from the start were taken for no movement; one wheel short driving on and the other backing gave half the heading error | replaced by round 5's rule |
| P1-2 the true place's match just short of the information asked (`degenerate`) was dropped, and the wrong place's free cells opened | `degenerate` keeps a place a rival, as `bound` does |
| P2-1 the array checks rounded otherwise for a NaN or a float32 ramp | such input goes one by one, as before |
| P2-2 the running sums stayed when the map's cells were changed in place | the drive map holds its own cells, closed to writing |
| P2-3 an older fix after a newer one was taken with nothing lost since | it is not taken, and FREE stays off until a newer one |
| P2-4 when the first place fails, a rival that fits alone is not taken up | left to the follow-up PR where the operator picks between places: until then the goal ends (`lost`), the truck standing |

**Round 5** (Codex on c1b45af3e, 2 P1 + 3 P2):

| finding | change |
|---|---|
| P1-1 counts coming back in steps, P1-2 a loss carried through a change of direction: both beat the estimate of what a wheel rolled uncounted | no estimate any more: counts that stand at speed, or come back faster than the axle can gain, turn FREE off (`counts_lost`) until a look taken after it |
| P2-1 the HIL did not show the truck standing after its end | under 2 mm over 1 s or more from the end the page saw |
| P2-2 the HIL's touch check looked at points 5 cm apart | the exact overlap of the body and each box |
| P2-3 the HIL did not show the screen taking the truck back | the page takes the lease again after the end |

**Round 6** (Codex on 8151a74c4, 2 P1 + 4 P2):

| finding | change |
|---|---|
| P1-1 one wheel's counts gone from rest and back in small steps: 26 mm short, 2.9 deg, nothing noticed | one wheel is held against the other (round 7's rule below); the coming-back speed is also held against the time since the stand |
| P1-2 with `--no-degrade` no count was checked | the check runs in both |
| P2-1..3 the start replay left out the steering link, used one fixed speed error and took the whole map for the zone | the link, each moment's own error with the oldest STATE and scan times, the survey's zone; the table above is the new one |
| P2-4 the HIL took an edge just met for no touch | it is a touch |
| P3 the page could name a side while the truck only turned its wheels | only while a speed is asked for |

**Round 7** (Codex on 564f89b54, 1 P1 + 4 P2):

| finding | change |
|---|---|
| P1-1 counts back in part (25 mm short, 2.7 deg), or 4.5 mm lost six times under one fix, passed a check that looked only while the wheel stood | what a wheel rolls less than the other wheel and the steering link's band explain is summed all the time, and paid back only by driving inside the band; over 8 mm (0.9 deg) is `counts_lost` |
| P2-1, 2 the replay's turned cases took the link's middle curvature and the recorded steering's speed error | the bridge's own curvature at the motor angle, and each steering's own error |
| P2-3 the replay's oldest STATE was already stale on the bridge's clock, and the permit was asked 20 ms earlier | the RAW clock's budget, the longest wait still read, both asked at that time |
| P2-4 the replay held the rear axle against the zone | the whole outline, as the goto client does |

**Round 8** (Codex on 19ad98424, 1 P1, no P2; the lead's standard for it: only what makes the truck hit something or
unable to move). Closed with it.

| finding | outcome |
|---|---|
| P1-1 both rear encoders counting short by the same share, all the time (half: 1.48 m backed is read as 0.74 m), leave the wheels in proportion: nothing notices, and backing where the LiDAR has no return the map's free cells can lead onto a surveyed post | a limit accepted by the lead (2026-12-22), on the premise that a person watches the real truck drive: two separate sensors have to fail alike, no record shows it, and a look every 1 m places the truck again. A wrong gear ratio or wheel radius looks the same: the first 1 m on the truck is taped, and over 0.15 m off it goes no further |
| P3 the start replay picks the link's branch by the sign of the target curvature, the client by the way the motor has to turn | noted, not changed |
| P3 the replay's `stands_with_a_start` counts a stand that starts at one steering one way; the table of section 2 is "at every steering, both ways" | noted, not changed: the table was counted from the cases themselves |

The numbers under the count rule, from the truck's records of 2026-12-21 (five files, 380,000 STATEs): a stand under duty
began under 0.02 m/s and came back under 0.005 m/s; in the survey and the S8 drive one wheel never fell 8 mm short, once
fires on a brisk start and five times where the wheels stood under duty past 0.55 s. In the two steering tests (48 m,
the loose link worked hard) it fires 17 times, where one wheel rolled by itself; steady turns stay in the band. A
fire costs the map's free cells until the next look, nothing else. What it can miss: under 8 mm of one wheel, and both
wheels' counts lost alike and slowly (forward only, inside m0).

**Why a standing truck is asked both ways**: at rest the encoders' speed has an error band that holds both signs, so the
direction rule (`real_teleop.direction_limits`, the operating core's too) wants the other direction to allow that error
speed, or it holds at 0. That is a real protection and stays. It is what held the turned goal in the sparse view: 0.051
m/s allowed ahead, 0.019 behind, the error about 0.03. An earlier stall with 0.085 m/s allowed backward looks like the same
rule and was not checked; it has not come back at 0.15.

**A `loop_slow` stop, once, cause not established** (laptop, 2026-12-22: three gaps over 40 ms, longest 48.1 ms). The
check behind `released` cost 3 ms a cycle then and was moved out of the cycle; no stop came since, which does not show
that it was the cause.

**Two laptop HIL stops on 295af32c4 were the laptop's load** (2026-12-22: `turned-measured` ended `speed_invalid` with a
57.6 ms cycle, `turned-real-bounds-round` on COMMAND_TIMEOUT with 77.4 ms). The two cases, before (8151a74c4) and after
(295af32c4):

| | 8151a74c4 | 295af32c4 |
|---|---|---|
| quiet | 2 of 2 arrive, longest cycle 19.5-39.7 ms | 4 of 4 arrive, 14.0-21.1 ms |
| the same load on both (12 busy processes, 0.7 s of every 5) | 1 of 4 arrives, 46-60 ms | 1 of 4 arrives, 52-67 ms |

What ran at the two moments was other sessions' whole-tree searches; that they were the cause is their times
overlapping, no more. Too few runs to tell a small difference between the commits.

**What the tests do not do**: the test that a mark is forgotten after 5 m raises the driven distance only; the truck
does not really drive that far in it.

**The memory's cost does not grow as it fills** (laptop, p50 / p99 ms): adding a snapshot 0.36 / 0.43 empty and
0.36 / 0.39 with 248,000 marks after 2,000 scans over 40 m; reading its window 0.055 / 0.07 both. It is a fixed array;
the adding runs in the layer worker, the reading in the cycle.

## After the first real drives (2026-12-22, goto_run1-6)

**Unseen floor no longer holds a goto** (`unseen_blocks: false` in `config/real/goto_permit_fallback.yaml`; the lead's
decision from the user's: the survey found the place free, a person watches beside the truck with STOP). The truck stops
for what the LiDAR sees or saw before (`perception.seen_obstacles`) and, while the look's fix holds, for the survey map's
walls on cells the LiDAR does not see. Everything above about opening the band's cells on the map applies only with
`unseen_blocks: true`, which stays as it was and is still tested.

What the drives showed, and what changed:

| on the truck | change |
|---|---|
| looks refused in a wide room (8 m of range: too few points) | a goto looks at 14 m, near starts within 0.06 m; the survey's own setting stays at 8 m |
| a look took over 30 s | the map is fitted once; compiled nearest-point search (`localization/near_numba.py`) |
| commands of 0.04-0.06 m/s stood the truck | a command to move is at least 0.09 m/s |
| one refused look ended a goal | up to three looks from one stand |
| runs 5 and 6: `counts_lost` at a start, both wheels breaking loose together | a goto past unseen floor is judged by one wheel falling short of the other alone |
| run 5: five scans refused as `turning_fast`, then no evidence | scans are placed at any motion in such a goto |
| both encoders still for 0.5 s at a slow start taken for a fault | 1.5 s while a goto drives, 0.5 s by hand as before |
| a map wall drawn under the truck held it | cells of the map under the outline, or crossed by its side, do not hold; ahead of the tips they do |

Replayed on the records of runs 1, 2, 3, 5 and 6: no refusal while going in 4637 permit answers. The replay carries the scans of the
last look, so an obstacle first seen while driving is not tested by it.

**A limit the lead accepted** (2026-12-22): both rear encoders stopping together for less than 1.5 s while the truck rolls
are not noticed during a goto.
