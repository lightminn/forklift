# Insertion depth check by one LiDAR scan before the lift (2026-12-10)

Lead decision 2026-12-10 (option (a) of the 실차-전체-파이프라인 report, after the real-defects split runs of
`docs/plans/2026-12-10-sim-real-defects.md`). Status: plan, not reviewed yet.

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

## 3. Design

- At the end of `insert`, before `lift`, the runner asks the bridge for **one forced keyframe**: the current scan is
  sent to slam_toolbox whatever the gate says (one extra graph node in mapping mode). Its `/pose` is **not applied**:
  the hold stays, and the estimate the mission steers on is unchanged.
- From that reply: the along-track difference `short = (held estimate - SLAM estimate) . pallet entry axis`, in the
  map frame. Positive `short` means the forks are that much less deep than odometry says.
- `short > tolerance` (proposed 0.03 m: above the 0.015 m held-vs-SLAM offset seen while nothing slipped, below the
  0.04-0.085 m S3 lost): drive in by `short`, capped by the remaining room to the carriage limit (the insertion rule
  `min(depth x 0.6, carriage limit - 16 mm)` is not changed, only its odometry is corrected), then check once more
  the same way. At most two corrections; after that, lift with a warning.
- No reply, a `failed` reply, a reply past a deadline, or a correction that cannot be driven: **warning + record,
  then lift** (lead rule 2026-12-05: accuracy problems warn and go on; only the stopping protections stop). The body
  tilt check stays as it is, the stopping protection.
- Recorded per insertion: the forced scan's id and stamp, held and SLAM estimates, `short`, the corrections driven,
  and the outcome (`ok`, `corrected`, `unmeasured`, `capped`).

**Limit to keep in view (lead 2026-12-10):** the reference for depth is the pallet front face as located in the map
frame at the accepted capture. Any error in that capture's pallet position goes straight into the check; it corrects
the truck's travel since the capture, not the capture.

## 4. Steps

0. Facts first.
   - a. Simulation: how the runner and `isaac_slam_bridge` can force one keyframe (a flag on the scan frame or a
     request), and that one extra node leaves the survey map checks (world, coverage) as they were.
   - b. Real truck: `real_slam_bridge` runs localization on the survey bundle (one scan in flight, the executor
     choosing the scans). Find which scans it sends during `insert`; if it already answers with fresh poses there,
     the check needs no forced scan on the truck, and a continuous comparison costs no graph node.
1. Tests first: a unit test of the decision (`short` → drive in by it / warn and lift / cap) on fixed numbers, and a
   runner-level test that the forced reply is never applied to the held estimate.
2. Runner option, default `off`; registered in the near-field contract (`near_tracking.py`) like every new runner
   argument.
3. Isaac: S3 again (seed 39, the same defects) with the check on, and the defect-free `cb_line_2_s39_gyro` settings
   with it on, to show it changes nothing there.
4. Turning it on by default is a separate PR, under the replay-gate rule for runner and mission-core changes (runs29,
   HIL).

## 5. Self-review

Not reviewed yet. Before implementation: Codex adversarial review, a recomputation from S3's raw `slam_records.json`,
and one review by a reviewer who has not seen this plan (agy) for unstated premises.
