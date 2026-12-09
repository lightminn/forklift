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
- Real truck (step 0b, answered by the review): in localization on the survey bundle the bridge answers every scan
  the executor sends with a `/pose`, insertion included (`real_bridge_core`, `real_slam_source` scan selection, a
  reply older than 250 ms dropped). So the truck needs no forced scan: the check reads the fresh replies it already
  gets after the stop. What is open is how often a fresh reply arrives after the stop, and the same along-axis
  information question.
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

### Stage B -- correct (rewritten after stage A; Codex review 2 pending)

- **Measurement.** At the first tick of `insert` the runner keeps the raw LiDAR scan (`P0`) and the odometry pose. At
  the insertion's stop it takes the current scan and matches it to `P0` with `scan_match.match_scans`, odometry's
  travel as the initial guess. No SLAM graph, no forced keyframe, no map; the same two scans on the real truck. The
  same matcher already runs elsewhere, so no new matching code.
- **Information along the entry axis, not the smallest eigenvalue.** The match is used when its normal matrix's
  information along the laser's forward axis is enough (to be set from stage A: rack 159-167, conveyor 43-47 overall;
  the forward component itself is to be read out first) and its inlier fraction and median residual pass the
  existing limits. A small new function next to `match_scans` gives the forward-axis information from the same
  normal matrix; `match_scans`' own acceptance is unchanged for its other users.
- **Shortfall.** `short = odometry travel - matched travel` along the forward axis, both since `P0`. The capture's
  pallet position is not touched: this corrects only the travel since the insertion start.
- **Candidates.** Only an insertion that ended at its path end. One stopped by the near tracker's carriage-edge
  clearance, or by any pocket or obstacle protection, is not re-driven (Codex review 1 P1).
- **Re-drive.** `short > 0.02 m` (stage A: the matched travel was within 0.005 m in every recorded insertion, so
  0.02 m is four times that and under the 0.047 m S3 lost): the target depth is recomputed from the matched travel
  (remaining = insertion target - matched travel since `P0`, never the previous `short` again -- Codex review 1 P1),
  less a stopping allowance, capped by the insertion rule and the carriage limit. The re-drive goes through the
  existing insert path and its protections (pocket, obstacle, the real truck's C forward limit); then the same match
  once more from `P0`. At most two re-drives.
- **Missing evidence.** No scan, a match not accepted, or too little forward-axis information: warning + record, then
  lift as today (lead rule 2026-12-05). A bridge or link failure keeps its current path; existing refusals stay.
  Evaluation counts a mission whose depth was not confirmed, or that used both re-drives, as not a success (Codex
  review 1 P2). The body tilt check stays the stopping protection.
- **Record.** Per insertion: `P0` and end scan stamps, odometry and matched travel, the forward-axis information,
  `short`, each re-drive, the outcome (`ok` / `corrected` / `unmeasured` / `capped` / `not_candidate`).
- **Where.** In the mission core next to the insert completion (both the Isaac runner and the real loop call it), the
  scan handed in by each loop: Isaac's simulated LiDAR scan, the real `ScanFeed`. Option `insert_depth_check`, default
  `off`; runner `--insert-depth-check off|on`, registered in the near-field contract.

**Limit to keep in view (lead 2026-12-10):** the reference for depth is the pallet front face as located in the map
frame at the accepted capture. Any error in that capture's pallet position goes straight into the check; it corrects
the truck's travel since the capture, not the capture.

## 4. Steps

1. Stage A offline: a tool reading a run's `slam_log.npz` scans, the bridge's kept maps and the truth, giving the
   along-axis estimate, information and signed error per insertion end and along insertions; run on S3 and the
   defect-free family. The actual loss in S3 is the integral of the speed shortfall over the spin, not
   0.057 x 1.5 = 0.0855 m (Codex review 1 P3) -- recompute it from the truth.
2. Report the numbers to the lead; decide stage B on them.
3. Stage B (lead approved the rewrite 2026-12-10): tests first (forward-axis information on synthetic scans --
   a corridor along the axis has none; the remaining-depth arithmetic; the candidate rule; warn-and-lift only on
   missing evidence), the core option and runner argument default `off`, near-field contract entry; Isaac S3 again
   (seed 39, the same defects) and one defect-free `aisle_rack` run with it on. Success includes the actual fork depth,
   carriage clearance and forbidden contacts, not only a finished lift.
5. Real truck: the order sheet row ⑩ (`2026-12-09-truck-day-order-sheet.md`) records an insertion's LiDAR with two
   tape readings; the matched travel against the tape is stage A's real value.
4. Default on is a separate PR under the replay-gate rule (runs29, HIL).

## 5. Self-review

- Codex adversarial review 1 (5d4e697ca): P1 re-driving by `short` over-inserts; P1 a carriage-protection stop must
  not be re-driven; P2 one-scan along-axis information unproven (scan plane above the pallet, racks); P2 a forced
  keyframe changes the graph, the next keyframe and release jumps; P2 the real truck already gets fresh replies (0b);
  P2 warn-and-lift only for missing evidence; P3 the S3 loss to be integrated. All taken into 3-4 (stage A first,
  off the graph; stage B rules).
- Still to do before stage B: recomputation from S3's raw data (stage A step 1 does it), and an independent review
  (agy) for unstated premises.
