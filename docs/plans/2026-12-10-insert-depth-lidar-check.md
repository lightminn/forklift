# Insertion depth check by one LiDAR scan before the lift (2026-12-10)

Lead decision 2026-12-10 (option (a) of the 실차-전체-파이프라인 report, after the real-defects split runs of
`docs/plans/2026-12-10-sim-real-defects.md`). Status: plan, Codex review 1 taken in; stage A (observe only) first -- first result: scan-to-scan ICP, not the map.

## 1. Why

- S3 of the real-defects split runs (ws1 job 26764, riib `line_2_m` seed 39, wheel slip + 1 % radius + plant wheel
  spin, no steering play) ended `Excessive body tilt in lift` on the first pallet; the defect-free run of the same
  scene and seed (`gyro_v5_c_prelim/cb/cb_line_2_s39_gyro`) completed.
- A wheel spin (125.0-126.5 s, kind `moving`) fell inside `insert`: the body slowed from 0.057 to 0.012 m/s and stood
  at x 0.81 m while the encoders went on counting the commanded rotation. The insertion ended on odometry, short of
  its target, and the lift tipped the pallet (the same side as the 2026-10-08 tilt at 292 mm).
- Neither the speed control nor the stall checks reacted: they read the encoders, which were turning. A traction
  loss on the plant side is not visible to an encoder-only check.
- The real truck has the same exposure on a slippery floor.

## 2. What was ruled out (checked 2026-12-10)

- **The camera.** `config/isaac_perception_camera.yaml` mounts it 0.75 m ahead of `base_link`, 0.27 m up (the real
  D435i also sits on the mast above the forks). At S3's insertion end the camera is at x 1.56 m, past the pallet
  front face at x 1.51 m and above the pallet, so the face is out of view. Real-truck near recognition is also
  unproven: the offline D435i check found the pallet 0/60 within 1 m (#594, the face-scale cap), and #817-#846 were
  speed, recording and evaluation work, not a fix of that cap.
- **SLAM as it runs now during the hold.** In S3's 8 s of insertion SLAM processed one scan (119.2 s); every other
  scan was answered `skipped`, so through the spin the SLAM and held estimates stayed 0.015 m apart. The cause is not
  the hold: `slam_link.KeyframeGate` sends a scan to slam_toolbox only after 0.5 s and 0.447 m (or 0.5 rad) of
  odometry travel since the last processed one, and an insertion is about 0.36 m. That gate exists for a reason:
  processing every 10 Hz scan ruined the map (job 754: 0.146 against 0.062 m).
- **Comparing continuously during the insertion** (the lead's optional extension): in mapping mode every scan sent
  becomes a graph node, so one every 0.1 m brings job 754's damage back. Not done in mapping mode; to be looked at
  again for localization mode (4, step 0b), where a scan adds no node.
- **Slowing the last stretch.** The simulated spin does not depend on speed, so it shows nothing there; it may help on
  a real floor, but it is not a check.

## 3. Design (revised after Codex plan review 1)

The premise is not shown yet: that one scan at the insertion end measures the along-entry-axis travel to 0.03 m. The
Isaac scan plane is 1.05 m up (`config/isaac_slam_lidar.yaml`; the real 1.05 m in `config/real/lidar.yaml` is an
unmeasured setting), above a floor EPAL 6 (0.144 m), so the pallet itself is not in the scan; what constrains the
entry axis is whatever wall, rack or marker faces it, and racks or tall loads can bias a match. S3's 0.015 m
held-vs-SLAM offset is a correction kept through skipped scans, not an error bound (Codex review 1 P2). So the plan
runs in two stages and nothing moves the truck before stage A has numbers.

### Stage A -- observe only (no change to the truck's motion, no change to the SLAM graph)

- At every insertion end (and, for the error distribution, along the whole insertion), match the current scan against
  the map the run already holds (the latest `/map` grid the runner received) around the held pose, off the SLAM
  graph: a small correlative search (along-axis +-0.15 m, lateral +-0.05 m, yaw +-0.03 rad), not a slam_toolbox
  node -- a forced keyframe would change the graph, the next keyframe and the release jumps (Codex review 1 P2).
- Report per check: the along-axis estimate, its information (the match score's curvature along the entry axis; a
  scene where only walls parallel to the axis are seen has none), the signed error against the truth, and both forks'
  actual depth.
- First offline, on runs already recorded (S3 `s3b_line_2_s39` and the defect-free `cb_line_2_s39_gyro` family keep
  `slam_log.npz` scans and the bridge's maps): no new Isaac time. Then, if it holds up, as a runner record option.
- Real truck: stage A's result makes the SLAM replies unnecessary for this check -- the real loop already takes raw
  scans through `ScanFeed`, and stage B matches two of them (review 2 P3). The localization replies stay as they are.
- Pass for stage A: in the recorded scenes, at insertion ends, an along-axis signed error whose spread is well under
  the 0.03-0.04 m to be caught, with the information measure telling the scenes where it is not.

### Stage A, first result (S3 only, 2026-12-10)

Run offline on S3's own records (ws1 `test_runs/sim_defects_1210/s3b_line_2_s39`: `run/slam_log.npz` scans and truth
laser poses, `run/slam_records.json`, `bridge/maps.npz`), reference = the scan at insert start (118.41 s). The actual
odometry loss over the spin, from the truth: **0.047 m** (not 0.0855).

| Method | error vs truth, normal insertion | error at the end (after the spin) | caught of 0.047 m |
|---|---|---|---|
| held estimate (odometry) | +0.000 → +0.004 m | +0.047 m | -- |
| local match against SLAM's map (0.05 m grid, off the graph) | +0.000 → +0.014 m, steps of 0.005 | +0.017 m | 0.030 m |
| scan-to-scan ICP (`scan_match.match_scans`), insert-start scan → current, odometry as the guess | ≤ 0.0001 m | 0.0000 m | 0.047 m |
| the same with Gaussian range noise σ 0.01 / 0.03 m added to both scans | ≤ 0.0012 / ≤ 0.0030 m | 0.0002 / 0.0019 m | ≈ 0.047 m |

ICP accepted every scan (information 68-84, median residual ≤ 0.014 m with σ 0.03). The along-axis width of the map
match at 97 % of its best score was 0.075 m in every scan -- the map, not the scan, limits it.

So the check should not use the map: **match the scan at the insertion end to the scan taken at the insertion start**
(both raw LiDAR, no SLAM graph, no forced keyframe; the same on the real truck), and compare that travel with the
odometry's. It measures the travel since the insertion start, where the near tracker / capture already placed the
truck; the capture's pallet-position limit above still holds.

Widened the same day to five recorded defect-free insertions on ws1 (`a2b2_isaac_1da815c0/normal_aisle_rack_level_s0-2`,
`a2b2_isaac_1da815c0/normal_conveyor_raised_s0`, `a2bctl_feac5fee/floor_conveyor_s0`; one insertion each, 0.413-0.415 m),
range noise σ 0.03 m added, insertion start → end:

| Scene | held − truth | ICP − truth | ICP accepted | ICP − truth along the insertion | with the guess +0.05 / +0.085 / +0.12 m |
|---|---|---|---|---|---|
| aisle rack ×3 | ≤ 0.0003 m | −0.0016 … −0.0033 m | yes (information 159-167) | ≤ 0.0051 m | −0.0021 … −0.0037 m, accepted |
| conveyor ×2 | ≤ 0.0004 m | −0.0003 m | **no, `degenerate`** (information 43-47 < 50) | -- | −0.0003 … −0.0014 m, still `degenerate` |

So no false shortfall in racks (all within 0.005 m, against a 0.03 m tolerance), and the match comes back to the
truth from a guess up to 0.12 m too deep -- the case of a spin that over-counts. In the conveyor scenes the general
check (smallest eigenvalue of the normal matrix) refuses the match although its along-axis value is right: some other
direction is weakly seen there. Stage B should judge the information along the entry axis (the normal matrix's
forward component), not the smallest eigenvalue, or the conveyor insertions all end `unmeasured`.

Limits of this result: one scene (line_2, a hall), one insertion, simulated scans (no multipath, no moving people,
noise added as independent Gaussian). Still open: the real truck's recorded scans when a hardware day gives an insertion
(real A2M12 noise, reflections, people), and the along-axis information measure for the conveyor case.

Rerun under the bench-measured noise (lead 2026-12-10; `a2_bench`, sigma 3 mm + 0.5 % r cut at max(0.02, 3 sigma),
drawn on both scans; ws1 job 27021, the same six insertions, insertion start -> end, the odometry guess and +0.085 m):

| Scene | ICP − truth (σ 0.03 / bench) | along the insertion, max abs (bench) | forward-axis information (bench) | general check |
|---|---|---|---|---|
| S3 line_2 (spin, held − truth +0.047 m) | −0.0037 / −0.0041 m | 0.0093 m | 391 | accepted |
| aisle rack ×3 | −0.0016 … −0.0033 / −0.0001 … −0.0026 m | ≤ 0.0033 m | 531-545 | accepted |
| conveyor ×2 | −0.0003 / +0.0003 … −0.0024 m | -- | 416-425 | `degenerate` (36-39) |

So the check holds under the bench noise: no shortfall over 0.005 m against the 0.03 m tolerance, the S3 over-count
(0.047 m) seen within 0.005 m, the +0.085 m guess pulled back to the same answer; and the forward-axis information that
stage B judges is 390-545 in every insertion, the conveyor ones included, where the general check still refuses.

### Stage B -- correct (rewritten after stage A and Codex plan review 2)

- **Scans and their times (review 2 P2, review 3 P2).** `P0` is a scan whose whole beam-time window (first to last
  beam, with the real truck's stamp uncertainty, `sensors/lidar_cfg.py`) lies inside the standstill right before the
  insertion's first forward command, and the depth at `P0` is computed from that scan's own pose -- not the
  transition's (a scan from the approach's motion would count the approach twice); the end scan is the first whose acquisition started after the stop is confirmed (real C already
  confirms the stop before its transition; the plain path-end latch does not, so the loop waits for it). Each is
  paired with the odometry at its acquisition time. If `P0` was missed, the check is `unmeasured` for that insertion
  -- never re-taken mid-drive (a spin before it would drop out).
- **Static support, judged after the match, plus a leave-one-face-out test (review 2 P1, review 3 P1 and P2).** The
  match runs on the unmasked scans (masking the end scan by odometry first can delete the very face the error is in:
  with the guess 120 mm deep the front wall's 181 points all fell out). At the matched pose the endpoints near the map's
  occupied cells are counted as static support (map: Isaac the run's latest `/map`; real truck the survey bundle grid
  the executor already loads, `live/real_run.py` -- the real bridge's `/map` subscription ends after start). Map
  proximity alone does not clear a moved face: on a 0.05 m grid dilated one cell a face moved 40 mm keeps all its
  points and gave a 40 mm false shortfall at 100 % inliers, zero residual and axis information 181 -- past the
  carriage limit at the nominal 330 mm. So the scan's line faces (the matcher's own line fits) are each left out in
  turn and the match redone: if the shortfall disappears, or the entry-axis information falls below the threshold,
  with any single face out, the verdict is `unmeasured` (no re-drive).
- **Measurement.** `scan_match.match_scans(P0_static, end_static, initial = odometry travel)`; its own acceptance
  (inliers, residual, cycle) must pass, except that a `degenerate` refusal alone is re-judged below.
- **Information along the pallet entry axis, other directions freed (review 2 P1, review 3 P2).** From the matcher's
  Jacobian in the pallet entry frame: project the entry-axis column off the span of the lateral and yaw columns (by
  SVD, so a rank-deficient lateral / yaw part -- one wall square to the axis, which measures the axis exactly but not
  lateral motion -- still works) and take the remaining squared norm. A Schur complement `H_aa - H_ao H_oo^-1 H_oa`
  needs `H_oo` invertible, which that wall is not. The forward component alone gave 100.5 on a diagonal wall whose
  axis information was 0 once lateral motion was freed. The threshold is set from stage A's recorded insertions
  (rack and conveyor) before coding; a new small function beside `match_scans`, its acceptance unchanged for its other
  users.
- **Remaining depth (review 2 P1).** `remaining = target depth - (depth at P0 + matched travel)`, the depth at `P0`
  signed (the default path starts the fork tips 100 mm before the face; real C already records the insertion-start
  depth in `mission/cargo.py`). Example: target 330 mm, matched travel 383 mm, depth at `P0` -100 mm → 283 mm in,
  47 mm left. Never the previous `short`.
- **Candidates.** Only an insertion that ended at its path end; a stop by the near tracker's carriage-edge clearance or
  any pocket or obstacle protection is not re-driven (review 1 P1).
- **Re-drive.** `remaining + 0.005 m > 0.02 m`, i.e. whenever `ok` below cannot be confirmed (aligned with `ok` after Codex B1 review P2, so no insertion ends unconfirmed between 15 and 20 mm; a trigger value; stage A's matched travel was within 0.005 m in every recorded
  insertion -- six insertions do not settle a false-alarm rate, so the value is provisional and recorded): a new short
  insert segment of `remaining` less a stopping allowance, capped by the insertion rule and the carriage limit,
  installed through the existing insert path and its protections (pocket, obstacle, real C forward limit) -- not a
  re-call of the latched tracker. Before installing it, the segment is checked against the same forward limit the
  real C protection applies (computed there from the held odometry plus stopping distance and yaw allowance): if that
  limit leaves no drivable segment, no re-drive is installed and the verdict is `short` (a re-drive the protection
  would stop turns today's lift into a `past_forward_limit` alarm -- review 3 P2). Then the same check again from `P0`. At most two re-drives.
- **Verdicts (review 2 P2, review 3 P2).** `ok`: the final remaining depth's upper bound (remaining + its
  uncertainty) at most 0.02 m, after zero, one or two re-drives -- a confirmed depth after a second re-drive is a
  success. `short`: a shortfall confirmed after two re-drives, the cap reached, or no drivable segment under the
  forward limit: warning + record, then lift, the mission not counted a success. `unmeasured` (no `P0`, no end scan, the
  match refused, too little axis information): warning + record, lift as today (lead rule 2026-12-05), not counted a
  success. A bridge or link failure keeps its current path; existing refusals stay; the body tilt check stays the
  stopping protection.
- **Where (review 2 P2).** The mission core holds the decision and the state change (both loops call `core.arrive()`);
  the loops supply the scans and run the match. The real loop takes the scan from its existing `ScanFeed` intake and
  runs the match as a deadline-bound task while the truck stands -- not inside the control tick (synthetic 400-point
  matches took 25-41 ms; the real tick waits from 30 ms and goes to the emergency path past 60 ms). Option
  `insert_depth_check`, default `off`; runner `--insert-depth-check off|on`, registered in the near-field contract.
- **Record.** Per insertion: `P0` and end scan stamps and their odometry, depth at `P0`, matched travel, static point
  counts, `I_axis`, remaining depth, each re-drive, the verdict.

**Implementation split (2026-12-10, lead: implement on the entry-axis rule, Codex 1-3).** B1: the core alone
(`localization/insert_depth.py`, `localization/scan_faces.py`), no wiring and no option -- `axis_information`;
`match_insertion` (a `degenerate` refusal re-judged on the entry axis; from the odometry's travel and from it +-0.1 m,
at least two converging and all agreeing within 0.01 m); `measure_insertion` (that, then each line face of the end
scan and of `P0` left out in turn -- a `P0` face with the end points that match it at the full pose -- the value
standing only if every one stays measured and agrees within 0.01 m; a scan with no line face is `unmeasured`; applied
to every measurement, an `ok` included); `remaining_depth`, `is_candidate`, `decide`. Values: `AXIS_MIN` 200 (half
the smallest of stage A's recorded insertions, 391 under the bench noise); trigger 0.02 m; match uncertainty
0.005 m; two re-drives. The static-support count against the map is left to the wiring stage (it needs the map; it
is recorded, the leave-one-face-out test being what clears a moved face). The faces use the 5-beam range median and
the 6 cm split (the spin guard, held on its record branch `feat/spin-guard`, found that 3 cm breaks walls under the
bench noise). B2: mission core + Isaac runner (`--insert-depth-check off|on`, near-field contract), Isaac S3 and one
`aisle_rack` run. B3: the real loop.

Codex B1 review 1 (all taken in the code): (P2) an `ok` needs the same face check -- a face moved 40 mm towards the
truck read 360 mm as 400 mm, a 40 mm shortfall called `ok`; (P2) end faces alone let a re-drive rest on one `P0`
face seen at the end only as unlabelled pieces -- `P0` faces go out too, and no faces means unmeasured; (P2) one
guess can stay on its own wrong correspondence in a repeated structure -- three guesses that must agree (a period
beyond +-0.1 m stays outside this test; the spins seen so far are within 0.12 m); (P2) `decide` re-drove from 15 mm
while this plan said 20 -- the plan aligned to the code (above); (P3) two tests that did not exercise what they named
(the degenerate re-judge now on a lone wall the matcher refuses).

B1 on stage A's recorded insertions (the six insertions, no noise and three bench-noise draws, insertion start ->
end; ws1 jobs 27078-27081). With every face left out, all 24 were refused (`one_face`) though each match was within
0.004 m of the truth: one face ahead 10.6-13.3 m long (hall wall, rack front, conveyor) carried nearly all the
entry-axis information, 21-25 without it. With only faces up to `OBJECT_M` = 3 m left out (longer ones are structure,
the spin guard's written assumption): **22 / 24 measured, error -0.0037 ... +0.0025 m**, the S3 over-count (0.047 m)
measured in every draw; floor_conveyor under two of the three noise draws `unmeasured` (`one_face`, a short face),
the safe side (lift as today).

Codex B1 review 2 (taken in): (P2) the 3 m rule on merged surfaces let a short thing in line with a long wall merge
into it and never go out -- each line piece before merging is now a unit too (a piece moved 40 mm towards the truck
read 374 mm for 360 mm without the pieces); (P2) a leave-out within the 10 mm agreement bound could still flip the
verdict (378 mm driven, full match 387 mm, the moved face out 378 mm -> ok) -- the depth reached is now the lowest of
the full match and every leave-out; leave-outs use half the axis bar (they corroborate, as the spin guard's did).
Tried and dropped: discs sized to 3 m centred on the axis-facing points (covers a thing under the face split in line
with a wall) -- 10 / 18 recorded insertions measured under the bench noise at 2-6 s of CPU each (ws1 job 27103).
Written limit: a short thing shifted under the 6 cm face split, in line with a wall and touching it, is in no unit
of its own. Final rule on the recorded insertions (job 27112): **22 / 24 measured, error -0.0076 ... +0.0012 m** (the
lowest-of rule reads up to 8 mm short: a full insertion still `ok`, 8 + 5 mm under the 20 mm trigger), floor_conveyor
under two noise draws `unmeasured`; CPU 0.5-2.4 s per check on ws1 (the real loop runs it standing still, not in the
control tick; the Jetson's time is measured with the loop wiring, B3).

Codex B1 review 3 (the last of this PR, taken in without a fourth review; B1 is not wired to the truck, B2 gets its
own rounds): (P2) two faces of one object moving together each kept the other's false axis when left out alone
(faces at 1.5 and 2.3 m in a corridor along the axis, 360 mm read 320 / 400 mm) -- from each unit, the nearest
others are added while the group fits in `OBJECT_M`, and each group goes out as well; (P2) the lowest match alone
turned a 10 mm remainder, ok on the full match, into a 12 mm re-drive -- `measure_insertion` also returns the
highest match and `decide` judges both ends: when they decide differently the check is unmeasured (lifts as today),
a re-drive both agree on takes the least remaining. With groups on the recorded insertions (ws1 job 27115):
**20 / 24 measured, error -0.0083 ... +0.0012 m**, conveyor_raised under two noise draws and floor_conveyor under
two `unmeasured`; CPU 0.5-2.9 s per check on ws1.

Time limit (lead 2026-12-10): one check took 0.5-2.9 s of CPU on ws1; the Jetson is estimated at 3-4x (up to about
10 s, not measured). `measure_insertion` stops at `TIME_LIMIT_S` = 15 s (checked before each leave-out) and returns
`unmeasured` / `time_limit` -- the caller warns and the insertion lifts as today. The Jetson's time is measured on
the hardware day: the 24 recorded P0 / end scan pairs replayed through `measure_insertion` on the Jetson, a row in
the order sheet with the SLAM window timing tool (`tools/hwday/jetson_slam_window.sh`) or, if that is not merged
first, with B3.

**Limit to keep in view (lead 2026-12-10):** the reference for depth is the pallet front face as located in the map
frame at the accepted capture. Any error in that capture's pallet position goes straight into the check; it corrects
the truck's travel since the capture, not the capture.

### Stage B2a -- observe only in Isaac (lead 2026-12-10, after Codex B2 design review 1)

The first B2 design (re-drive in Isaac at once) drew two P1 and five P2 from Codex: the remaining depth measured from
the insert path's length reads a normal insertion short when the approach stopped up to 30 mm past its goal, and the
re-drive then passes the 346 mm carriage limit; a re-drive installed mid-phase has no obstacle limit during the
insert (D5 only) nor the raised 3D sweep; `P0` could follow the first forward command; laser motion is not rear-axle
motion (mount yaw, a 1 deg pitch moves a 1.05 m sensor ~18 mm); the hold meets the phase timeout and the near hold;
the near-field contract refuses a non-default value and S4 refuses a changed path revision; `slam_log` holds the
ranges before noise. Lead decision: observe first, few runs, then B2b (the re-drive) straight after on what they show.

- **Option.** `--insert-depth-check off|observe` (default `off`), core `options.insert_depth_check`. `observe` does not
  change the motion, the path, the timers or the verdicts: instrumentation, so `RUN_SPECIFIC_ARGUMENTS` in the
  near-field contract. Every new call is behind `getattr(args, "insert_depth_check", "off") != "off"` (replay gate).
  Needs the SLAM feedback (`--slam-feedback`, the noisy scan): refused at start without it, and refused in a live
  session (the match runs synchronously at the arrival tick, 0.5-2.9 s on ws1; a live loop must not stop serving STOP
  and SLAM replies for that -- Codex B2a review P2-5; batch only, the real loop's B3 runs it off the control tick).
- **Scans.** The runner hands the core each scan the SLAM link is sent (`sent`, the noisy ranges, as docking and the
  stage A records used), at that point in the scan capture, with its stamp, the odometry rear at its acquisition and
  the truth pose and pitch (Isaac's simulated IMU; recorded, and the real truck's gyro pitch is B3's).
- **P0.** At the transition into `insert`: the last scan acquired at or before that tick, if within one scan period
  (the configured scan rate's) of it, else `unmeasured` (`no_p0`). Its own odometry rear is `rear_P0` in odometry; in the map frame the
  control rear at the transition less the odometry's motion from the scan to the transition.
- **End scan (Codex B2a review P2-1).** The last scan acquired at or before the insert arrival tick, within one scan
  period -- before the lift's ramp starts on that tick (a later standing scan already sees forks and pallet move). An
  Isaac scan is cast at one pose, so the truck need not stand: the odometry's motion from the end scan to the arrival
  tick is added to the matched travel (one scan period of odometry). The forks' measured depth
  (`state["insertion_measured"]`) is taken at the same tick. Nothing waits.
- **Axis and motion.** The entry axis is the planned insert goal's heading, expressed in `P0`'s laser frame (the
  rear's yaw at `P0` plus the mount yaw). The matched laser travel is turned into rear-axle travel with the matched
  yaw (the laser sits ahead of the rear axle) -- for every match, not only the full one: B1's `InsertMeasure` gains
  the poses of the full match and of each leave-out (`trial_poses`), each turned into rear travel along the axis, and
  their lowest and highest are the two ends `decide` judges (Codex B2a review P2-3). The truth's rear travel is
  projected on the same axis. A pitch or roll change between the two scans over 0.15 deg: `unmeasured`
  (`tilt`) -- at 1.05 m, 0.15 deg moves the laser origin 2.7 mm, inside the 5 mm match uncertainty; 0.5 deg (9 mm)
  could turn a 20 mm shortfall into `ok` (Codex B2a review P2-2). The rate of such refusals is a result of the runs.
- **Remaining depth (Codex P1-1).** `remaining = signed distance along the goal heading from rear_P0 to the planned
  insert goal - matched rear travel` -- not the path length; an approach that stopped past its goal starts nearer.
  The plan's earlier `L` form is withdrawn.
- **Verdict (observe).** `decide(remaining, remaining_least, redrives=0, drivable_m=inf)`: `ok`, `would_redrive`
  (with the segment it would drive), `unmeasured`. The arrival's reason is recorded and `is_candidate` decides: a
  protection's stop (near carriage-edge clearance `insert_end`, any pocket or obstacle stop) records its depth with
  `not_candidate`, never `would_redrive` (Codex B2a review P2-4). A warning for `would_redrive` and `unmeasured`
  (`insert_depth_would_redrive` / `insert_depth_unmeasured`). Nothing else changes.
- **Record.** `state["insert_depth"]` per insertion: both scans' stamps, numbers, odometry, truth poses and pitch,
  `rear_P0` in the map, the goal, `matched_m`, `highest_m`, axis information, reason, CPU time, remaining depth and
  least remaining, the verdict -- and the truth: the truth rear travel P0 -> end and the forks' measured depth
  (`state["insertion_measured"]`), so each run gives the measurement error and the true shortfall.
- **Runs (few).** Without defects: three Riibotics scenes (false alarms); with the spin on: the S3 setting, one or two
  seeds (does it see the real shortfall). Then B2b: the trigger and the goal-distance rule set from them; the
  re-drive kept inside the planned insert segment (never past its goal, lateral offset within the insert tolerance)
  so the first insert's checks cover it -- re-reviewed by Codex then. B3 (real loop) also starts with observe.
- **First runs (snapshot e0727d971, ws1 27161-27165; runs under `test_runs/insert_depth_b2a/`).**

  | Run | verdict | remaining / least (mm) | rear travel - truth (mm) | forks in (mm) | CPU s |
  |---|---|---|---|---|---|
  | line_2 seed 39, no defects | ok | 6.8 / 5.3 | +1.9 | 320 | 8.1 |
  | aisle_rack seed 0, no defects | ok | 11.4 / 8.2 | -1.6 | 320 | 3.6 |
  | conveyor seed 0, no defects | ok | 8.3 / 7.9 | +0.2 | 320 | 2.4 |
  | S3 setting seed 40 (spin, slip, radius 1 %) | unmeasured (`one_face`) | -- | -- | 283 (tipped at lift) | 3.1 |
  | S3 setting seed 39 | tracking failed in observe, before any insertion | | | | |

  Seed 40 is the shortfall B is for: the encoders counted 0.410 m, the truck drove 0.393 m, the forks stopped 17 mm
  short of the centre and the pallet tipped. The check refused it. Its two recorded clean scans measure 0.3927 m
  (truth 0.3928); with the run's 0.02 m range noise the faces split into 45-51 parts and some 7-11-point leave-outs
  ended `not_converged` -- not a disagreement: a second run from the end pose lands within 0.07 mm, the pairings
  flipping in a cycle longer than two (the matcher only settles a two-cycle). Fix: a `not_converged` match is taken as
  settled when a second run from its end pose ends within 2 mm / 0.2 mrad (the matcher's own cycle bounds as a full gap)
  with its inlier fraction and median residual inside `match_scans`' bounds; still moving, refused as before
  (`SETTLE_M`, `SETTLE_RAD`). Offline on seed 40's scans, 8 of 8 noise draws are then measured, lowest 0.3901-0.3925 m
  (remaining about 25 mm: `would_redrive` at the 20 mm trigger); before the fix 2 of 6. CPU 8-10 s a check on the laptop
  (45-47 leave-outs under noise) -- within the 15 s limit here, over it on a Jetson 3-4x slower: B3's concern, timed
  on the hardware day.
- **Reruns with the settled rule (snapshot 2d94e8c6c, ws1 27168-27170, the S3 setting).** Seed 42: the encoders
  counted 0.410 m, the truck drove 0.324 m, the forks went 136 mm in and the pallet slipped at the lift; the check read
  `would_redrive`, 91 mm remaining, rear travel within 2.3 mm of the truth -- the shortfall B is for, now seen. Seed
  40: `ok` at 13 mm to the planned goal, yet the forks stopped 0.39 m before the pallet face: at P0 the SLAM estimate
  was 0.6 m ahead of the truth along the approach (rear axle x 0.11 m estimated, -0.50 m true; seed 42's agree), the
  start spin's over-count the online slam_toolbox did not take back (its +-0.25 m search window: the SLAM window plan's
  PR-2). A wrong goal in the world is outside this check, which measures the travel to the planned goal. Seed 41:
  tracking failed in observe, before any insertion (as seed 39). CPU 7.6-8.2 s a check on ws1.
- **For B2b.** The clean runs stop 7-11 mm before the planned goal (least 5-8 mm); the real shortfall leaves about 25
  mm. The trigger stays as it is: `decide` takes `ok` when the remaining depth plus the 5 mm match uncertainty is
  within `TRIGGER_M` 20 mm, i.e. a raw remaining depth of 15 mm (Codex B2a impl review P3: an earlier draft here lowered
  `TRIGGER_M` itself to 15 mm, which would have made the clean aisle_rack run's two ends disagree -- unmeasured). The
  clean runs sit 3.6 mm under that raw 15 mm, the shortfall about 10 mm over it; a needless re-drive drives at most
  the centimetre left to the planned goal, never past it. The distance is the signed one along the goal heading from
  `rear_P0` to the planned goal, as observed here.
- **Codex B2a impl review 1 (P2 x2, applied).** An error in the observation path (the hook, the match, the runner's
  scan store) is the check's: the row is `unmeasured` with `error: <type>` and the insertion lifts as with the check
  off. `--insert-depth-check observe` is refused with `--record-boundary` (the replay restores only watched state, not
  the scan store the physics step fills). P3 noted: in Isaac no `warn` hook is wired, so the warning is the
  `INSERT_DEPTH` line only; the row holds the matched numbers and stamps, not each scan's odometry, truth pose and tilt.

### Stage B2c -- the check's cost (lead 2026-12-11: about 2 s on ws1)

The B2a runs took 2.4-8.2 s of CPU a check on ws1; a Jetson 3-4x slower would pass the 15 s limit and leave the real
check unmeasured most of the time. The profile of seed 40's check (9.0 s on the laptop, 48 matches): the brute-force
nearest-neighbour search 5.2 s, the reference normals recomputed in every match and information row 3.6 s. Change,
the check's own matches only: `match_scans` and `_information_rows` take the reference's normals and a
nearest-neighbour query precomputed (unset, both as before, so every other caller is unchanged); the check builds each
reference once -- P0, and each P0 leave-out, with a `scipy.spatial.cKDTree` query and its own normals from the tree's
k = 6 nearest (the brute force's covariance and eigenvector; Codex B2c review 1 P2: reusing the full scan's normals at
a leave-out's remaining points kept a moved face's pull and moved a synthetic least remaining across 15 mm). Without
scipy (not a declared dependency; the Jetson's extras do not name it), the brute force as before (Codex review 1 P2).
Nothing checked changes (no fewer leave-outs, no fewer points). On seed 40's scans with the run's noise, five draws:
the same verdicts and the same lowest and highest match to 0.01 mm; 0.14-0.19 s a check against 8.1-10.9 s. The first
check in a process also pays scipy's import (about 2 s on the laptop, once). Codex review 2-3: the 30-point floor is checked on
both sides again (P2, applied); a row whose sixth and seventh neighbours tie exactly -- the A2M12 driver quantises
ranges to 0.25 mm, and Codex's quantised scan flipped a verdict at the 15 mm boundary -- takes the full sort's six, so
its normal is the brute force's (P2, applied: the tree asks for seven and only tied rows are re-sorted; 48 quantised
720-slot rings in the test, two with a tie the tree resolved differently).

### Stage B2b -- the re-drive in Isaac (lead 2026-12-10/11: straight after B2a)

**Why.** B2a's seed 42: the encoders counted 0.410 m of a 0.43 m insert, the truck drove 0.324 m, the forks went 136
mm in and the pallet slipped off at the lift. The check read `would_redrive`, 91 mm remaining, its travel within 2.3 mm
of the truth. What a re-drive can give there: the forks to about 227 mm, not to the centre -- seed 42's planned goal
was itself about 90 mm short in the world (at P0 the SLAM estimate was 0.6 m ahead, as seed 40's: the SLAM window
plan's PR-2). B2b closes the gap to the planned goal; a goal wrong in the world stays PR-2's.

**Rule.**
- `--insert-depth-check redrive` (batch, `--slam-feedback`, not `--live`, not with `--record-boundary`, as `observe`;
  default `off`; no launcher default changes). Refused with `--near-tracking` (its S4 verdict keys on each tick's path
  revision and the corrections' paths, which a re-drive would add outside its contract), with `--pocket-check` (D5's
  certified volume is the first goal's depth and stop margin: a re-drive would sit in `pocket_unverified` until
  `pocket_stop`) and with a raised job (`lift_plan` set: its 2 mm sweep is of the first insert path only). All three
  are opt-in in the Riibotics launcher (EXTRA_ARGS), none default.
- At the first entry to `insert` the check keeps the P0 scan, the odometry at P0 and the planned goal as installed
  (the adopted straight's end); every arrival in that insertion is measured from them.
- At an insert arrival whose reason is the path's end, the observation as in B2a. From the second check on, the
  match's guess is the previous check's matched laser transform (P0 laser -> previous end scan's laser) composed with
  the odometry's laser motion from the previous end scan to the new one (Codex B2b plan review 1-2 P2: seed 42's
  encoders were already 86 mm over at the first arrival, near the +-0.1 m guess band; adding to the rear travel since
  the previous arrival would also drop the motion between that scan and that arrival and the laser's lever arm). Then
  `decide(remaining, redrives=n, drivable_m=..., stopping_allowance_m=MATCH_UNCERTAINTY_M,
  remaining_least_m=remaining_least)`: both ends must agree (as now); a re-drive is `remaining_least - 5 mm` long
  (`TRIGGER_M` 20 mm with the 5 mm uncertainty: a raw 15 mm triggers; `MAX_REDRIVES` 2), never longer than
  `drivable_m` = the signed distance from `rear_P0` to the planned goal minus the travel at this arrival under the
  highest match (`rear_travel_highest_m + after_end_scan_m`, the travel at the arrival, not at the end scan; Codex
  review 2 P2) -- a re-drive never asks for more travel from P0 than the insert was planned for. Over-insertion bound (Codex B2b plan review P1): the planned goal is the
  insertion rule's depth, 16 mm before the carriage limit, and the re-drive stops 5 mm short of the goal under the
  highest match -- 21 mm for the two matches' common error plus the follower's overshoot. B2a measured the common error
  at 2.3 mm (seed 42) and under 2 mm (clean runs), and the follower stopped 7-11 mm before the end in every clean run.
  There is no second forward guard in the control (near tracking and D5 refused; the truth is not used to steer).
  The verdict side is closed instead (Codex review 2 P1): while a re-drive runs, the batch insert's 3D check adds
  `body_contacts()` (carriage and body) to the fork contact it already fails on, and each check's row records the
  truth `carriage_face_gap_m` from `insertion_measured()`. The real loop's own C forward limit (`past_forward_limit`) stays for B3.
- `redrive`: in that same tick the wheels are commanded zero and the arrival returns before `transition("lift")`. The
  truck stays in `insert` (P0, the SLAM hold and the observation history stay). The new straight -- prepared before
  anything is replaced: `straight_from_pose` from the truck's pose to the line from the truck's projection on the
  original insert line to that point plus `segment` along the goal heading (the lateral and heading boxes measured
  against the original line, so `off_line` can refuse; Codex review 2 P2), lateral box 0.05 m, the near re-draw's heading box, minimum length 10 mm -- and a new follower with the insert
  follower's config replace the insert path in `paths`, `trackers` and the paths record and display hook (as the
  return cusp replan does; the original plan and each re-drive kept in the record); then `n += 1` and `phase_started =
  t`. The straight runs past the planned goal in the estimate frame (the frame the odometry over-counted in) and to it
  in the world. Outside the box (`straight_from_pose` refuses): `short` with reason `off_line`, warned, the lift as
  today. A protection that ends the run while the re-drive waits takes precedence as everywhere.
- The next arrival is checked again the same way (`n` re-drives so far). `ok` lifts; after the second re-drive a
  remaining over the trigger is `short`, warned, and lifts (the lead's 12-05 rule: warn and go on, stop only for
  protection); `unmeasured` and `not_candidate` lift as in B2a.
- After the lift, if a re-drive ran: `extract` is re-made as the straight from the truck's projection on the original
  insert line back to the original extracted point (the same end; longer by the re-drives) and its swept loaded
  footprint -- the nominal one lengthened forward by the last check's remaining depth under the lowest match plus the
  5 mm uncertainty, where a shallow load leaves the pallet (Codex B2b plan review 3 P2) -- is checked from the truck's
  pose at the lift as the planner checks `extract` (the docking grid or the props, the planner's clearance for it). Not clear: the run ends `extract_connection` before any reverse (Codex review 2 P2: the forward re-drive was
  unloaded and the old extract's start was checked from the planned goal only).
- Records: each check's row in `state["insert_depth"]` with `redrive_index`, the matched travel and, for a re-drive,
  its segment and straight.

**Not in it.** The real loop (B3, observe first). A wrong goal in the world (PR-2). Near tracking, D5, raised jobs.

**Runs and how they are judged.** The clean Riibotics scenes of B2a (line_2 seed 39, aisle_rack, conveyor: no
re-drive expected -- the clean runs stop 3.6 mm under the raw trigger) and the S3 setting seeds 40-45. Each run: every
check's remaining to the planned goal against the truth, both forks' `beyond_centre_m`, the carriage clearance, fork
contact, the lift and any slip; the batch's success stays the delivery verdict -- `short` and `unmeasured` are warned
and counted in the B2b table, not in the delivery denominator. Replay gate with the option off; Codex review of the
implementation.

**Codex review of this plan (3 rounds).** Round 1: P1 the re-drive's forward bound; P2 the install sequence and stored
P0 and goal, D5 and raised jobs, near tracking's S4 verdict, short straights and the extract's start, `ok` not proving
support depth. Round 2: P1 no independent forward bound (the verdict side closed with `body_contacts()` and the truth
carriage gap recorded); P2 the straight's line from the projection, the travel at the arrival, the guess from the
previous laser transform, the extract connection. Round 3: P2 a shallow load's pallet protrudes (applied: the
footprint lengthened by the measured remaining); P2 the docking grid clears the occupancy in a band around the pallet
estimate, so an obstacle inside that band is not in the connection's check -- not taken here: it is the planner's own
`extract` check today, every extract has it, and the connection is at most the two re-drives along the line the truck
has just driven in on; left for the real loop's obstacle work.

**Codex implementation review 1 (P1 x1, P2 x3, applied).** P1: an arrival after a re-drive that measured nothing
(no end scan, tilt, a failed match) skipped the extract re-make; now every arrival after a re-drive re-makes it, the
pallet's protrusion from that check's remaining depth or else the last measured one (taken before the re-drive, an
upper bound). P2: the install tick's wheels are a step 0 (the endpoint stop's path), not the braking slew from the
last command; redrive is refused with `--grid-planning`, `--layout factory` and `--new-obstacles` (the extract
connection is checked as the planner's extract on props in a scene run -- the band-cleared docking grid, the factory's
pickup bounds and runtime-added boxes are not that). P3 noted: the second check's guess takes the composed transform's
axis component, as the first check's does. Review 2 (P1, applied): a failing INSERT_DEPTH line or warning after a
re-drive was installed dropped it and lifted on the old extract; the record no longer changes the decision, and an
error after a driven re-drive still re-makes the extract.
Review 3: no new P1/P2.

**Isaac results (ws1, 2026-12-11; snapshots `idb2b_aad5c8104` for the clean runs, `idb2b_8e1f8b027` for S3 -- the later
commit differs only when the record line fails).** `--insert-depth-check redrive`, riib `line_2_m` with the S3 defects
(wheel spin, slip, radius 1 %) unless clean.

| Run | outcome | checks (verdict, remaining mm) | forks in, truth (mm) | carriage gap (mm) |
|---|---|---|---|---|
| clean line_2 seed 39 | complete | ok 8 | 320 | 26 |
| clean aisle_rack seed 0 | complete | ok 10 | 320 | -- |
| clean conveyor seed 0 | complete | ok 9 | 320 | -- |
| S3 seed 42 | tilt in lift | redrive 52 (segment 47) -> ok 13 | 264 (36 short of centre) | 81 |
| S3 seed 43 | tilt in lift | redrive 23 (segment 17) -> ok 14 | 292 (8 short) | 53 |
| S3 seeds 40, 44 | tracking failed in observe (before any insertion) | | | |
| S3 seed 41 | near capture: perception found no pallet | | | |
| S3 seed 45 | bottom deck refused | | | |

- Clean runs: no re-drive, unchanged from the check off (the check costs 0.08 s per check after B2c).
- Both re-drives did what B2b is for: the truck closed the gap to the planned goal (truth travel 0.367 -> 0.406 m in
  seed 42, 0.393 -> 0.402 m in seed 43) and the second check read 13-14 mm, as the clean runs' 8-10 mm.
- Both still tipped the pallet at the lift (pallet tilt 0.150 rad), because the **planned goal itself was short in the
  world**: the forks reached 264 and 292 mm against the clean runs' 320 mm while the check read the goal reached.
  The SLAM error at the insert's end was small (along 0.2 and 31 mm): the pallet's pose went into the map while the
  estimate was off (the start spin, the SLAM window plan's case), and the goal stays where it was put. The check
  measures travel from P0 to the planned goal, so a goal wrong in the world is outside it; the SLAM window plan's PR-2
  is the fix being tested for it (S3 seeds 40-45 at 0.8 with redrive).
- Correction (2026-12-11): a line here said the two scans also see the pallet's entry face. They do not for a floor
  pallet -- the laser plane is at 1.05 m, the pallet 0.144 m high; the scans match the surroundings. A shortfall made
  before P0 is the camera's to see (C3, `--near-recapture-gap-m`); see the SLAM window plan section 5.

## 3b. Spin guard -- the same two-scan match against the encoders (lead approved 2026-12-10)

**Why.** Learner run b117all3 (ws1 26806): a start spin counted 0.46 m on the encoders while the truck moved 0.03 m
(t 1.4-3.0 s). slam_toolbox searches only `correlation_search_space_dimension: 0.5` (+-0.25 m) around the odometry
prior and `distance_variance_penalty: 0.5` pulls toward it, so it took back about 0.25 m and left 0.19 m; the whole map
then stayed shifted by about 0.18 m, the world-defined tour passed that much closer to pallet P-1, the permit held it
and the replan found its start invalid at 13 m. The area ahead was not degenerate: the insert-start scan matched every
later scan within 1 mm of the truth, forward information 370-390 with lateral and yaw freed.

**Design (revised after Codex review 4: the guard moves SLAM's search, never the odometry).** Correcting the odometry
split it (the bridge reads the sent pose, the controller, the C forward limit and the obstacle placement read
`RealLoop.odom_pose` / `odom_history`) or, applied to the shared state, doubled the SLAM correction already in force
(review 4 P1 x2). So the encoders' odometry stays as it is everywhere; the guard only gives slam_toolbox a better prior:
- each scan sent to SLAM carries two poses: `odom_from_base` (raw, as today: the bridge computes `map_from_odom =
  pose o odom_from_base^-1` from it, so the correction reaches every reader through the existing path, hold / release
  included) and `prior_from_base` = raw + the guard's accumulated along-axis offset, which the bridge publishes as the
  `odom -> base_link` TF slam_toolbox searches around. Without a guard flag the two are equal (today's behaviour);
- the split itself fits slam_toolbox's reply contract (review 5 P3: it looks the TF up at the scan's stamp and
  publishes `/pose` at that stamp; the bridge composes it with the raw pose's inverse). But slam_toolbox does **not**
  filter a wrong prior: it matches sequentially against recent scans and puts the result into the graph without a
  response gate, in mapping and in localization (review 5 P1, Mapper.cpp 2.8.5). So a false flag does reach the pose;
  the guard's own acceptance must keep it out. Leave-one-out therefore drops whole bearing sectors, not faces: the scan is cut
  into four 90-degree sectors about the travel axis (ahead, left, behind, right); one object -- a door, a box, a face
  cut by an occlusion -- sits in one sector. The travel-axis information must come from at least two sectors, each
  giving at least a quarter of it, and the match redone with each sector left out must give the same travel within
  0.02 m. (Implementation note: segments cut at 1 m gaps, as first written after review 6, made a closed room one
  segment, so a normal drive could never pass; a sector holds one object either way.) A single moving structure that
  alone carries the travel axis is then never enough (review 4 P1, review 6 P1: the occluded box moved 80 mm with the
  truck, matched 0.22 m with axis information 112 -- `one_structure`). What stays: where one structure is all the
  scan has along the axis, the guard says `unmeasured`; no LiDAR rule can tell a spin from that structure moving,
  only another sensor could.
  Isaac step 5 compares, on the same input, the published pose and the graph with the raw and with the shifted prior
  in a weakly supported and in a repeated-structure stretch;
- reference and cadence: the reference scan is held until the raw rear-axle travel since it reaches 0.3 m (or
  0.5 rad with a net travel that fixes a direction); the check then runs on the next scan sent to SLAM, so a flag acts
  before that scan's SLAM input (review 4 P2), and the sending cadence is untouched. Pairs of consecutive sent scans
  would not do on the truck: the real bridge takes a scan about every 98 ms, and a 0.46 m spin over 1.6 s puts only
  about 26 mm into one pair (review 5 P2);
- capture: the match is run from two guesses, the odometry step and zero travel along the axis; when both are
  accepted and their travel along the axis differs by more than 0.02 m the pair is `unmeasured` and the prior is not
  changed (review 6 P1: a fixed structure repeating every 0.46 m gave 469 mm from the odometry and 0 mm from zero,
  both accepted, and the lower residual would have taken 0.46 m off a normal drive); when only one is accepted it is
  used -- the matcher pairs points only within 0.3 m (`scan_match` correspondence
  limit), so from a 0.46 m odometry guess alone a scene with only a front wall returns `no_overlap` (review 5 P2);
  `over = odometry rear-axle travel - matched rear-axle travel` along the odometry's direction, the LiDAR mount applied;
  `over > 0.05 m` adds the shortfall to the offset;
- a reversal (the odometry going back against the reference's direction) makes that scan the new reference, so the
  next pair is one direction: in b117all3 the spins came as the truck began to reverse, and holding the straddling pair
  threw three of them away (0.10, 0.37, 0.10 m) at the real cadence;
- held (no offset change, no flag) when the pair cannot fix a direction: net rear-axle travel under 0.1 m or a turn
  above 0.2 rad/s during either scan's beam window (a 98 ms real
  revolution deforms a 5 m return by about 0.1 m at 0.2 rad/s, review 4 P2); not measurable (too few points,
  refused, too little travel-axis information): no offset change, warning + record. Never a stop;
- acceptance as in 3 (a lone `degenerate` re-judged on the travel-axis information, lateral and yaw freed).
**Moved into the Isaac bridge (Codex impl review 1, 2026-12-10).** A prior corrected late -- after SLAM had
processed the flagged scan and absorbed part of the error -- is counted twice: slam_toolbox starts each search from
its last corrected pose plus the prior's change (review 1 P1). So the guard runs where the scans SLAM processes are
known, in the bridge: each scan the keyframe gate passes to slam_toolbox is checked against the previous one it passed
(or the first scan going back, after a reversal inside the pair), before it is published, and the offset takes that
pair's over-count. The prior's change between two processed scans is then exactly what the match found wrong with
that pair -- nothing SLAM absorbed is counted again. Scans SLAM does not process go with the current prior. The start-up
scans go raw (the guard starts on the first processed scan after them). The check is synchronous; an ok from the
odometry guess costs one match (no zero guess, no leave-out: nothing changes). Leave-one-out drops surfaces (line
segments merged when collinear), not bearing sectors: a door across two sectors is one surface (review 1 P1), an
occluded face's two pieces are one. The laser mount is the bridge's own `laser_xyz_yaw`. Launch: `SPIN_GUARD=on` for
`deploy/console/slam_survey.sbatch` -> the container's `SLAM_SPIN_GUARD` -> the bridge's `spin_guard` parameter; the
runner and the link are unchanged. Record: `bridge/spin_guard.json` and a summary in `bridge_status.json`.

**Codex impl review 2 (2026-12-10), taken in.** (P1) ROS 2 reads `on` / `off` as booleans: the launcher keeps
`SPIN_GUARD=on|off` and hands the bridge `spin_guard:=true|false`, a boolean parameter. (P1) One object's two faces
each passed a leave-out (a diamond box across a corridor moving 0.08 m with the truck: over 0.37); the leave-out units
are now each surface, each run of points without a 0.2 m gap whose extent is at most 3 m (an object of any number of
faces goes out whole -- the assumption, written down: what moves with the truck is at most 3 m across), and in longer
runs (a room's walls joined at corners) each two surfaces meeting in beam order; only surface points corroborate (an
object of short faces on no surface stayed in every leave-out). (P2) The check precedes a scan with a 1 s reply limit
(`SLAM_LIVE_REPLY_DEADLINE_S`): each scan is thinned to at most 400 points by beam stride (a match took 1.1 s at 1600
points on one core, 0.03 s at 400; the information bars stay in whole-scan units, the sum times the stride), and past
0.5 s the check stops before its next match (`unmeasured` / `budget`, the scan goes out with the offset it had). A
processed scan's reply took at most 0.112 s in 26811, so 0.5 s plus one more match stays under 1 s. Each event
records `check_s`.

**Codex impl review 3 (2026-12-10, the last round), taken in without a further round.** (P1) An open frame 1.9 m
across whose faces are 0.43 m apart in the scan was two runs, each leaving the other face in: a short run's unit is
now every point within 3 m of its centroid (an object at most 3 m across lies inside that disc whatever splits it).
(P2) A last match ending past the budget still committed: the budget is checked again before an `over` is returned.
Both are unit tests (Codex's frame and a clock that puts the last match past the budget); the replay below is
unchanged by them (b117 5 / 0, S3b 0 / 0, six defect-free runs 0 false; check max 0.45 s on one core).

**Offline replay of the bridge-side guard (2026-12-10, after reviews 2-3: consecutive scans SLAM processed, one core,
budget 0.5 s, `idc_a/replay.py` kf; truth only grades: an `over` is real when the odometry over-counted the pair by
more than 0.025 m).**

| Run | Defects | Checks | Flags real / false | Offset error after a flag (max) | Held / not measured | Over-counts > 0.05 not flagged | Check time p50 / max (s) |
|---|---|---|---|---|---|---|---|
| learner b117all3 (26806) | play, slip, radius, spin, A2 | 60 | 5 / 0 | 2 mm | 4 / 0 | none | 0.029 / 0.48 |
| S3b (26764) | slip, radius, spin, A2 | 74 | 0 / 0 | -- | 30 / 13 | 7 (5 `one_structure`: 0.37, 0.33, 0.10, 0.10, 0.25; start 0.45 `too_few_points`; 0.105 held turning) | 0.029 / 0.20 |
| aisle_rack s0 / s1 / s2 | none | 126 / 122 / 127 | 0 / 0 | -- | 21 / 15, 15 / 12, 16 / 13 | -- | max 0.29 / 0.11 / 0.25 |
| conveyor raised s0, floor conveyor s0 | none | 58, 85 | 0 / 0 | -- | 6 / 36, 23 / 46 | -- | max 0.14 / 0.35 |
| survey_1209a (whole) | none | 232 | 0 / 0 | -- | 4 / 7 | -- | 0.047 / 0.13 |

No false flag; on defect-free runs the largest over-count left is 4 mm. The cost of review 2's units is S3b: its five
spins were caught before (5 / 0) and are now `one_structure` -- one compact object carries the travel axis there, and
the geometry alone cannot tell that object moving from the truck spinning, so no correction is made. b117's start
spin, the one that ended its tour, is still caught. The real-truck cadence (every scan processed, 98 ms apart) does
not fit consecutive pairs (about 26 mm each, review 5 P2); its rule is step 6's to settle.

**Real truck (lead condition 1).** The guard sits where both live and replayed scans become bridge scans --
`RealSlamSource._prepare` (live `ScanFeed` and the replay run both pass there; review 4 P2: a guard on `ScanFeed`
alone is bypassed by the replay) -- and runs off the control tick as a deadline-bound task. Its result is a candidate
bound to the scan id and committed (reference moved, offset changed) only when that scan is actually written to the
bridge; a scan replaced in the waiting slot or withdrawn on a link generation change commits nothing (review 5 P2).
The task's deadline sits inside the 250 ms freshness from first beam to reply: late, the scan goes with the current
prior and the late result is dropped. Start and reseed: the seven start scans go with the prior equal to the raw pose
(L4 scores scans 5-7's `/pose`); after `ready` the offset starts at 0 with a fresh reference and from then on every
scan carries the accumulated offset, flag or not -- never set back to equal, which would jump the prior backwards
(review 5 P2). A new instance (seed) starts the same way. `slam_real_scan` carries
`prior_from_base`; `real_bridge_core` / `real_slam_bridge.publish` publish it as the TF and keep computing the
correction from `odom_from_base`. Validation needs encoders that over-count on the same time axis as the scans: the
HIL model gets the spin defect `plant/sim_defects` already has for Isaac (review 4 P2: `--replay` takes its `STATE`
from the HIL model, so a recorded spin cannot be replayed from scans alone), and the HIL comparison with the guard on
and off reads the sent prior, the correction, the control pose, the C forward limit and the hold release.

**Alternative kept as such.** Widening `correlation_search_space_dimension` to 1.0 m is one line, but slam_toolbox's
search grows about four times and a spin over 0.5 m is still left; it would also not correct the executor's pose
between keyframes.

**Isaac with the guard on (2026-12-10, snapshot sg_6848f26a7).** 26861 (26806's settings: play 0.117, slip, radius 1 %,
spin, A2 range noise, learner on, the old tour) and 26862 (clean4's settings): the guard never moved the prior.
26861: 22 ok, 77 unmeasured (70 `few_inliers`), no spin caught (all five spins unmeasured); the tour stopped at 31.9 m
(steering saturation on the 0.29 tour, 3.4), map world max 0.183 m against 26806's 0.217. 26862: 687 ok, 52
unmeasured, no flag; world max 0.118 against clean4's 0.077 with the offset never moved (run spread, one baseline).

Cause: the replays above read the run log's scans, which are the noise-free ranges (`ranges_from_hits` of the true
distances); slam_toolbox and the bridge get the layer's A2-spec noisy scan (1 % of the range to 3 m, 2 % to 5 m,
2.5 % beyond, read as 2 sigma). The same run's log replayed noise-free catches 12 with no false flag (job 26939);
replayed with the A2 noise drawn onto it (job 26961) it gives inlier 0.05: 69 `few_inliers`, nothing caught -- the
live result; inlier 0.10: 82 ok, 14 `one_structure`, nothing caught; 0.15: 11 `large_residual`, nothing caught. A
wider inlier alone does not do it: the segment and leave-out checks also read the noisy points. The real A2 has this
noise, so the replays' coverage claims above hold for noise-free scans only. Next (lead's decision): the replay with
noise as the standard input, then a de-noised match input (e.g. cell-averaged points) with the inlier and the gap
read against the A2 sigma, before another Isaac run.

**Noise sweep (2026-12-10, ws1 26962; offline, the guard unchanged but for the knobs named).** The run logs' noise-free
scans with noise drawn on: `a2` = the simulation's A2 spec model, `meas` = 3 mm + 0.2 % of the range (the standing
A2M12's robust per-beam spread on the bench recordings of 11-17 and 12-07: 0-1 m 0-1.5 mm, 1-3 m 1-11 mm, 3-5 m 5-8 mm,
5-8 m 36 mm over only 24 beams; the spec model gives 3, 6-12, 32-39, 65 mm). Spins caught / false flags:

| Noise, match range, cell, inlier | sg_b117all (12 caught noise-free) | b117all3 (5) | clean4, sg_clean false |
|---|---|---|---|
| none, 8, -, 0.05 | 12 / 0 | 5 / 0 | 0, 0 |
| a2, 8, -, 0.05 (live) | 0 / 0 | 0 / 0 | 0, 0 |
| a2, near 4 or 5 m, cell 0.1 or 0.15, inlier 0.05 or 0.08 (7 variants) | 0 / 0 | 0 / 0 | 0, 0 |
| meas, 8, -, 0.05 | 7 / 0 | 3 / 0 | 0, 0 |
| meas, 8, cell 0.1, 0.05 | 2 / 0 | 1 / 0 | 0, 0 |

Under the spec model nothing passes: nearer points leave too few (`degenerate`, `too_few_points`), cell averaging
thins them the same way, a wider inlier hands the miss to `one_structure`. Under the measured-like noise the guard as
it is catches the large spins (0.42, 0.31, 0.33 m; misses one 0.44 m start spin and the 0.32 m one it misses
noise-free too) with no false flag. The spec model is per beam and independent at +-2 sigma; the bench says the
real per-beam spread is 4-6 times smaller at 3-5 m (far range unmeasured: order sheet row 9a).

**Bench-noise layer (lead 2026-12-10, option A; `a2_bench`, 30ca15904).** sigma = 3 mm + 0.5 % of the range, cut at
max(0.02, 3 sigma), covering every bench bin's median at its far edge (35.5 mm at 6.5 m against the 5-6.5 m bin's
35.6 mm); the grid bound at the farthest true range a measurement can come from, max(d + 0.02, (d + 0.009) / 0.985).
The spec model stays the stress layer; no default changes. Codex review 1 (new thread): the bin medians recomputed
independently (0.00 / 2.97 / 3.71 / 5.93 / 11.86 / 35.58 mm); the bound and the defaults right. Taken as limits, not
code: (P2) the far bin is 24 beams of one capture at 5.15-5.28 m and nothing was measured beyond 5.28 m -- a pass on
this layer is provisional until the hall recording (order sheet row 9a) re-fits it; (P2) per-beam independent Gaussian
noise leaves out the real scan's time correlation (smaller frame-to-frame differences: 14.8 mm robust over ten
revolutions on a beam whose whole-capture MAD is 35.6 mm) and its surface switches (a beam jumping between 0.9 m and
5.2 m), so the pass speaks for this synthetic input only and the real check stays the truck's own scans; (P2) the
layer change also moves the occupancy bound (195 -> 85 mm at 5 m) and the planning memory's disk (301 -> 191 mm), so
the Isaac comparison runs both sides on `a2_bench` -- the guard off and on, 26861's settings otherwise -- not against
the spec-layer 26806; and the 0.2 % `meas` sweep row does not carry over (the 0.5 % replay is its own).

**Time box (lead 2026-12-10) -- not met; the guard is held.** Pass bar: under the bench noise at least half of the
spins over 0.2 m caught and no false flag in the defect-free records. The replay set has five such spins (sg_b117all
2.9 s 0.416 m, 60.1 s 0.308 m, 195.2 s 0.32 m; learn_b117all3 3.0 s 0.435 m, 60.2 s 0.332 m). The noise-tolerant
segmentation (5-beam range median, split over 6 cm; d38ff011a) was the best of the variants swept (ws1 27020):

| Noise (seed) | large spins caught | false flags (clean, clean4) |
|---|---|---|
| none | 5 / 5 (19 flags in all, 0.32 m at 195.2 s now caught) | 0 |
| bench (1) | 3 / 5 | 0 |
| bench (2) | 0 / 5 | 0 |
| bench (3) | 0 / 5 | 0 |
| A2 spec (1) | 0 / 5 (most matches `few_inliers`) | 0 |

Across the three bench seeds 3 / 15. Every miss is `unmeasured` (`one_structure`, once `not_converged`): the match
is right, the leave-outs find no second structure -- the guard never corrected wrongly. The unchanged guard caught
1 / 5 per seed. So, as the time box set out, the guard stays in the code switched off (`SPIN_GUARD` default `off`, the
bridge parameter default false) with this record, and the start-spin case goes to the simpler fallback: a wider
slam_toolbox search window just after the start and after a replan or recovery (lead's plan, 2026-12-10). The
segmentation change stays with the guard (it only feeds the guard's corroboration and gains noise-free catches).

## 4. Steps

1. Stage A offline: a tool reading a run's `slam_log.npz` scans, the bridge's kept maps and the truth, giving the
   along-axis estimate, information and signed error per insertion end and along insertions; run on S3 and the
   defect-free family. The actual loss in S3 is the integral of the speed shortfall over the spin, not
   0.057 x 1.5 = 0.0855 m (Codex review 1 P3) -- recompute it from the truth.
2. Report the numbers to the lead; decide stage B on them.
3. Stage B (lead approved the rewrite 2026-12-10): tests first (forward-axis information on synthetic scans --
   a corridor along the axis has none, a single wall square to the axis has it with lateral unobserved; a face moved
   40 mm caught by leave-one-face-out; the remaining-depth arithmetic with the depth at `P0`; the candidate rule; the
   verdicts `ok` / `short` / `unmeasured` and the one lift rule for `short` and `unmeasured`; no re-drive when the
   forward limit leaves no segment), the core option and runner argument default `off`, near-field contract entry; Isaac S3 again
   (seed 39, the same defects) and one defect-free `aisle_rack` run with it on. Success includes the actual fork depth,
   carriage clearance and forbidden contacts, not only a finished lift.
5. Spin guard (core and offline replay done at the commit that carries this line): tests first (synthetic spin: identical scans, odometry 0.46 m on -> offset 0.43 and prior moved,
   raw odometry untouched; lateral-only error -> no flag; the held cases -- under 0.1 m, mixed direction, turning --
   no offset change; too few points -> warning); the offline replay redone on the original scan times with the final
   rules (the 0.3 m reference, the two guesses, leave-one-segment-out, the held cases, rear-axle travel) on the same
   eight runs plus a synthetic door moved with both faces; a capture test with a real travel of 30 mm under a 0.46 m
   odometry guess, and a scene where neither guess captures (warning, no flag); a fixed structure repeating at the
   odometry step's length with a normal drive (the two guesses disagree -> `unmeasured`, prior unchanged); an object
   whose returns are cut by a 0.5 m occlusion moved 80 mm while the truck drives normally (one segment, under two
   segments of axis information -> no flag);
   the core class; the Isaac link sends the prior as the TF; runner option `--spin-guard off|on` (default off,
   near-field contract entry); Isaac: learner b117all with spin on (26806's settings) with the guard, and one
   defect-free survey with it on (no flag expected).
6. Spin guard on the real truck: `prior_from_base` through `RealSlamSource._prepare` -> `slam_real_scan` ->
   `real_bridge_core` / `real_slam_bridge` (TF from the prior, correction from the raw); the HIL model's spin defect;
   HIL with the guard on and off (sent prior, correction, control pose, C limit, hold release); default off until that
   HIL comparison and a teleop check on the truck (order sheet row ⑩'s recording gives the first real scans).
7. Real truck: the order sheet row ⑩ (`2026-12-09-truck-day-order-sheet.md`) records an insertion's LiDAR with two
   tape readings; the matched travel against the tape is stage A's real value.
4. Default on is a separate PR under the replay-gate rule (runs29, HIL).

## 5. Self-review

- Codex adversarial review 1 (5d4e697ca): P1 re-driving by `short` over-inserts; P1 a carriage-protection stop must
  not be re-driven; P2 one-scan along-axis information unproven (scan plane above the pallet, racks); P2 a forced
  keyframe changes the graph, the next keyframe and release jumps; P2 the real truck already gets fresh replies (0b);
  P2 warn-and-lift only for missing evidence; P3 the S3 loss to be integrated. All taken into 3-4 (stage A first,
  off the graph; stage B rules).
- Codex plan review 6 (dea17d843, the spin guard's third and last round): P1 0.3 m segments are not objects (an
  occluded object counted twice) -> segments at 1 m gaps and the axis information from at least two segments; P1 the
  lower residual of two disagreeing guesses turns a repeated structure into a spin -> disagreement is `unmeasured`.
  Both behaviour changes, taken; the plan review ends here (lead: 1-3 rounds), the Isaac comparison of step 5 decides.
- Codex plan review 5 (168cfc910, the spin guard's second round): P1 slam_toolbox takes a wrong prior into the graph
  (-> leave-one-segment-out, Isaac raw vs shifted prior comparison); P2 consecutive real scans too close (-> 0.3 m
  reference); P2 commit at the actual send, 250 ms deadline; P2 start scans raw, offset kept after `ready`; P2 capture
  from 0.46 m (-> two guesses). Taken into 3b and step 5.
- Codex plan review 4 (9c49e9fd7, the spin guard's first round): P1 correcting the sent odometry splits it from the
  controller / C limit / obstacle placement, P1 correcting the shared odometry doubles SLAM's correction, P1 two faces
  moving together survive leave-one-out (-> the guard only moves SLAM's prior; the correction stays raw-based); P2 a
  separate 0.3 m cadence does not precede the keyframe (-> checked on the sent scans), P2 motion during a scan and
  undetermined direction (-> held cases, rear-axle travel), P2 the replay bypasses `ScanFeed` and cannot over-count
  (-> `RealSlamSource._prepare`, HIL spin defect). Taken into 3b and steps 5-6; the offline table is to be redone
  with the final rules (step 5).
- Codex plan review 3 (88538d700, the last planned round): P1 a face moved 40 mm passes a one-cell map mask (→ static
  support judged after the match plus leave-one-face-out, else `unmeasured`); P2 masking by odometry first deletes
  the face the error is in (→ match unmasked; real mask from the survey bundle grid); P2 Schur complement needs an
  invertible lateral / yaw block (→ SVD projection); P2 `0.02 + uncertainty` widened success (→ upper bound ≤ 0.02),
  `short` lift made one rule; P2 `P0` inside the standstill, its own pose; P2 the real C forward limit checked before
  installing a re-drive. Taken into 3. Before coding stage B: stage A redone with stage B's own rules (S3 and the
  guesses 50 / 85 / 120 mm, the leave-one-face-out test, the synthetic moved-face and single-wall cases as unit
  tests), and the independent review (agy).
- Codex plan review 2 (f30523d71): P1 remaining depth missed the depth at `P0`; P1 forward-component information is
  fooled by a diagonal wall and a moved face (Schur complement on the entry axis, static points only); P2 20 mm is a
  trigger, verdicts defined apart; P2 `P0` / end scan timing; P2 core decides, loops supply scans and run the match
  off the tick, re-drive as a new segment; P2 row 10 needs `mkdir` and a check of both stops' scans; P3 wording. All
  taken into 3 and the order sheet.
- Recomputation from S3's raw data: done in stage A (the 0.047 m loss from the truth). Independent review (agy) for
  unstated premises: before coding stage B.
