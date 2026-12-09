# Insertion depth check by one LiDAR scan before the lift (2026-12-10)

Lead decision 2026-12-10 (option (a) of the 실차-전체-파이프라인 report, after the real-defects split runs of
`docs/plans/2026-12-10-sim-real-defects.md`). Status: plan, Codex review 1 taken in; stage A (observe only) first.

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

### Stage B -- correct (only after stage A, and its design reviewed again)

- Only an insertion that ended at its path end (`arrived` on the path) is a candidate. One ended by the carriage-edge
  clearance of the near tracker, or by any pocket or obstacle protection, is not re-driven (Codex review 1 P1).
- Each check recomputes the **remaining depth** at the scan's stamp: target fork-tip depth minus the fork-tip depth
  from the matched pose, after subtracting the held-vs-matched offset already present at the accepted capture (what
  the check corrects is the travel since the capture). A re-drive is the remaining depth less the stopping distance
  and the measurement's uncertainty, capped by the insertion rule and the carriage limit, never the previous `short`
  again (Codex review 1 P1: reusing it over-inserts).
- Every re-drive command goes through the existing insert protections (pocket, obstacle, the real truck's C forward
  limit); after the re-stop the existing pre-lift checks run again.
- Warn and lift applies only to missing evidence of this optional check (no fresh match, no information along the
  axis). A bridge or link failure keeps its current path (Isaac closes the bridge; real `fatal_source`), and the
  existing refusals stay. A mission whose remaining depth was not confirmed, or that used both re-drives, is not
  counted a success in evaluation (Codex review 1 P2).
- The body tilt check stays as the stopping protection. Note: Isaac judges the pallet's own tilt each physics step,
  the real truck's IMU watches the body (`config/real/safety_watch.yaml`).

**Limit to keep in view (lead 2026-12-10):** the reference for depth is the pallet front face as located in the map
frame at the accepted capture. Any error in that capture's pallet position goes straight into the check; it corrects
the truck's travel since the capture, not the capture.

## 4. Steps

1. Stage A offline: a tool reading a run's `slam_log.npz` scans, the bridge's kept maps and the truth, giving the
   along-axis estimate, information and signed error per insertion end and along insertions; run on S3 and the
   defect-free family. The actual loss in S3 is the integral of the speed shortfall over the spin, not
   0.057 x 1.5 = 0.0855 m (Codex review 1 P3) -- recompute it from the truth.
2. Report the numbers to the lead; decide stage B on them.
3. Stage B (if decided): tests first (remaining-depth arithmetic, the candidate rule, warn-and-lift only on missing
   evidence), runner option default `off`, near-field contract entry, Isaac S3 again plus the defect-free settings;
   success there includes the actual fork depth, carriage clearance and forbidden contacts, not only a finished lift.
4. Default on is a separate PR under the replay-gate rule (runs29, HIL).

## 5. Self-review

- Codex adversarial review 1 (5d4e697ca): P1 re-driving by `short` over-inserts; P1 a carriage-protection stop must
  not be re-driven; P2 one-scan along-axis information unproven (scan plane above the pallet, racks); P2 a forced
  keyframe changes the graph, the next keyframe and release jumps; P2 the real truck already gets fresh replies (0b);
  P2 warn-and-lift only for missing evidence; P3 the S3 loss to be integrated. All taken into 3-4 (stage A first,
  off the graph; stage B rules).
- Still to do before stage B: recomputation from S3's raw data (stage A step 1 does it), and an independent review
  (agy) for unstated premises.
