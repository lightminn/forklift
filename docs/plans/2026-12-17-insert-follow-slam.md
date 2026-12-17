# The registered pallet's insert follows the SLAM to its end

Lead 2026-12-17, from mock day run 29597: with the steering play of the real truck (half 0.0585 rad, the wheels standing while the motor
turned, 2026-12-08) and no compensation entry, the truck went into the pallet 5.3 deg and 17 cm (fork tips) off and believed itself straight.

## 1. What happened

The SLAM correction is held from 1.46 m before the insert's end (``late_approach_hold``: the D5 straight + 0.20 m), and from there the pose
is the wheels' way and the **motor** angle. The wheels stood at -0.052 rad with the motor at 0. On the real truck nothing else looks at the
alignment there: D5 runs under its bypass (its error budget is null) and near tracking is off.

Until the hold the robot's yaw was within 0.22 deg of the truth; when the hold was released the correction jumped 2.4 deg and the error was
0.02 deg. The SLAM knew.

## 2. Choice, by calculation

``docs/validation/2026-12-17-insert-drift/play_var.py``: the real ``RearAxlePathTracker`` on a plant with that play (it gives run 29597's
-5.33 deg back as -5.36), the bundled pallet (42 face, forks 19.0 cm apart, margin 4.5 cm a side; insert run 0.28 m), 54 starts x 2, driven at a constant speed, an end ``failed`` by the
follower taken as the leg's end. Largest
true side of the fork tips in the pocket, median / max mm (over 45 mm of 108):

| SLAM error | held at the insert | followed, lookahead 0.28 | followed, 0.60 in the insert |
|---|---|---|---|
| as recorded on the mock days (side sd 4.5 mm, yaw 0.08 deg) | 11 / 49 (1) | 7 / 25 (0) | 11 / 32 (0) |
| x 2 | 19 / 75 (13) | 12 / 36 (0) | 13 / 40 (0) |
| x 3 | 26 / 92 (25) | 17 / 49 (4) | 11 / 51 (1) |
| + 20 mm side for good | 19 / 61 (9) | 20 / 42 (0) | 18 / 44 (0) |
| + 30 mm side for good | 25 / 68 (9) | 29 / 50 (2) | 25 / 55 (7) |
| leaning 10 mm, 0.25 deg for ~3 s | 44 / 100 (54) | 34 / 98 (29) | 28 / 80 (26) |
| a jump of 30 mm in the pocket | 11 / 49 (1) | 54 / 70 (101) | 19 / 33 (0) |

Followed with the insert's lookahead 0.60 m: the play is steered out, the steering moves as little as today (0.04 rad median), and a jump
does not swing the forks. A hold keeps whatever single error the SLAM had as it began. The real LiDAR's moving error is not known: a lean
of 10 mm for seconds is already too much for any of the three (the camera's re-measurement before the insert is 실차-인식's).

Receiving the SLAM slowly instead (``play_slow.py``, a low-pass of 1-5 s on the applied correction) is no better: leaning 10 mm for 3 s, 26 of
108 over the margin followed, 25-46 slowly; with the gyro for the heading 10-15. It waits for the gyro's day-1 record.

The held truck's A2M12 (``stand_icp.py``, three standing records of 2026-11-17 and 2026-12-07, 175 s each, ICP to the record's own first 60
scans): one stays within 0.3 mm and 0.02 deg over 3 s means; in the other two the match leans 5-7 mm for tens of seconds. Against a map of
the whole record all stay within about 0.6 mm, so the lean comes from what the first minute's map lacks, not from the LiDAR's noise; what
differed in the room is not identified. A standing lean of that size is inside the 45 mm margin. Moving is not measured.

**The gyro for the heading is decided by the SLAM's lean, not by its drift.** ``gyro_drift.py``: with the SLAM received over 4 s behind it, a
gyro off by up to 0.04 deg/s (0.8 deg over the insert) does not change the table. It helps where the SLAM leans for seconds (26 -> 10 of
108) and is no better otherwise (the recorded error: median 22 mm against 11, none over the margin either way). Day 1's slow straights
with the camera's IMU record give that lean: ``moving_slam.py TELEOP IMU`` prints the gyro's turn against the scans' from stand to stand, the
matching's lean while rolling, and the table again with that lean. Its rule, set before the record: on only if at least 5 of 108 fewer
starts go over 45 mm and the gyro is within 0.04 deg/s; else it stays off. On made-up records it found 8-9 mm of a 10 mm lean, 0.018 of a
0.02 deg/s drift, and 0.2 mm with neither.

## 3. What changes

Option ``known_insert_follow`` (``core_options``: on; ``--insert-follow-slam off``: as before; a recorded run or Isaac without it: as before)
and only where ``late_approach_hold()`` holds (an A mission on the operator's map pose), the truck is real **and** ``d5_bypassed``.
``MissionCore.docking_follows_slam()`` says it, alone; ``real_status.insert_follow`` tells the console before there is a mission.

1. **No hold** at the approach's end window (``_goal_hold_due``), nor at the transition to ``insert``. The hold begins at the transition to
   ``lift``, the truck standing: the lift, the extract, its release and the replan after it are as before.
2. **Lookahead 0.60 m** for the insert's follower alone.
   Along the way in the insert drives by the wheels, on one correction for its whole length: the middle one, along the way in, of the
   answers taken in the docking's window before it (one the jump check drops has no say). ``insert_follow_pose`` gives the follower, and the drive permission's distance to the
   path's end, the SLAM's side and heading and the odometry's depth; the permission's obstacle checks keep the map pose. The play does not touch the way driven, and a correction leaning along
   the pallet is seen by neither check below. The map pose itself (the margin, the records, the lift's hold) stays the SLAM's.
3. **Jump check** in the approach's last straight (the D5 straight + 0.20 m), a raised pick's stand-and-lift
   and the insert: a correction that moves the truck's pose more than
   20 mm or 1.0 deg at once is not applied, at a stand either; the wheels are held at 0 and the next processed answer decides -- near it:
   applied; near the applied one: dropped; neither: it is the new candidate. A skipped answer decides nothing. 3.0 s of standing
   without a decision end the mission (``insert_slam_jump``); a silent SLAM's seconds are not counted, the stale wait has its own end. Recorded steps between scans: at most 13 mm, 0.33 deg.
4. **SLAM late or gone**: the rule of the approach (#969, ``slam:stale`` stands and waits) holds in the insert too, since it is tracking.
5. **Forks outside the margin**: the forks' side off the registered pallet's axis at the tips and where their line crosses the entry face, by
   the *received* correction, against the pallet's own margin (``fork_trial.nominal_result``'s ``m_eff``: 45 mm for the bundled pallet;
   unknown: no limit, one warning). The wheels stand from the first answer over it; the third in a row ends the mission
   (``insert_side_margin``). Judged at the approach's end and through a raised pick's stand, **before** the transition to ``insert`` -- from that transition on the cargo is
   constrained and any end is a field recovery -- and on every answer in the insert. ``:before``: the cargo is free, the pallet and the drop
   stay placed, the screen says back off and start again; ``:inside``: the field recovery, a person takes the forks out. Backing out and
   trying again by itself (twice at most) is the next PR.
6. **The end beside the path**: with no hold the last centimetres are not frozen, and the follower calls ``arrived`` only within 8 mm: at its
   end with a larger miss it stood for ever. It now gets the end stall's second and goes on with ``endpoint_off_tolerance`` -- the margin
   of 5 decides whether the forks may go in.
7. **Records**: every processed answer on the approach and the insert (received and applied correction, odometry and rear pose) as
   ``docking_slam`` rows, held or followed; the gyro's raw samples of both as ``imu_gyro`` rows. Gyro, odometry and SLAM are compared offline,
   on the day-1 record: the camera's mounting and the gyro's bias are not calibrated, so no online check (lead: a warning at most).

Not changed: B, C, observed pallets, a run with D5 on, the put-down's hold and the withdraw (0.55 m held from a put-down the truck stands at).

## 4. Tests

Unit: ``test_real_loop_insert_follow.py``, ``test_slam_pose_jump.py``, ``test_imu_source_owner.py``, ``test_real_run.py``. The HIL
transports (D5 bypassed) run through it. On the mock day's model (ws1), where the corrections move as a real SLAM's do: the play with no entry
(29597's, to the mission's end), the play with its entry, no play -- each to the lift at least, the true side of the tips against 45 mm. Replay
gate (mission core changed).

## 5. Review

Codex on the plan (2026-12-17): P1 the end beside the path never ends (3.6), P1 a jump entering through the stand's kept-back correction or a
skipped answer (3.3), P1 the margin judged after the transition leaves a field recovery although nothing entered (3.5); P2 each correction
re-installs the layer's grid and the permit may wait for it (seen on the mock runs), P2 the margin is 45 mm on the widest leg and not 46. All
taken. No defect found in the hold beginning at ``lift``, the stale wait in the insert or the 0.60 m lookahead.

Codex on the implementation (2026-12-17, six found on the rig): P1 corrections leaning along the pallet drove the forks 22 mm deeper, P1 one
gone and back used the path up 40 mm before its end (both: 3.2's depth by the wheels); P2 the jump's 3 s ran through a silent SLAM -- they
are counted only while answers come now, and an answer that agrees is taken whenever it comes; P2 the answers counted against one mission
ended the next one at its first -- bound to the mission; P2 a raised pick's stand had no jump or side check -- it has, up to the insert;
P2 the table counted over 46 mm -- over 45 now (26 of 108 at the leaning 10 mm, the other columns by one to three).

Codex, the second round (four, all found again on the rig, with the real obstacle layer where it matters): P1 the depth was set by the one
answer in hand as the insert began (19 mm gone with the next: 19 mm short), P1 a 60 mm jump confirmed at the approach's end and gone in the
insert left it 68 mm short (both: the window's middle answer sets the depth); P2 the drive permission measured the path's end by the map
pose -- a correction 20 mm along the way in stood the truck there until the field recovery (the follower's pose for that distance); P2 each
end of a silence added up to 0.1 s to the jump's seconds (a gap adds none).

Codex, the third round (three, on the rig): P1 answers the jump check had dropped still voted on the depth and, more than half of them, put
the forks 52 mm deeper; P2 the last answer before the window had a vote (both: the tracker keeps the answers it took while it watched); P2
gaps under 0.1 s still counted (a tick the jump was not judged at adds nothing, however short).

## 6. The mock day without this change

Run 29601 (play +-0.0585, the compensation entry 0.045, the hold as before), once on the model: ``mission_done`` in 910 s. Fork tips' side
at the insert's end 35 mm, yaw 0.75 deg; SLAM error in the insert at most 21 mm / 1.34 deg, in the transport 21 mm / 0.77 deg; put down at
(3.993, -0.231, -90.65 deg), 7 mm / 0.49 deg off; return at most 20 mm / 0.59 deg; end (0.002, -0.003, 1.63 deg), inside the return's
2.7 deg warning. With the entry 0.0585 (29600): tips 8 mm, 0.01 deg. Without an entry (29597): 172 mm, -5.33 deg.

## 7. The first mock day with it: too slow, and what changed

Run 29627 (play +-0.0585, no compensation entry) ended in the approach after 57 s of driving, 0.2 m or so before its end: ``Tracking timeout
in approach``. No fork-tip figure came of it. Every correction makes the obstacle layer's snapshot again, which takes about one tick; that
tick's frame is a zero, and the speed slew began again from 0.006 m/s. 305 of 3123 ticks did so, one every 0.1-0.3 s: 0.030 m/s on average
instead of the cap's 0.060. Before this change the corrections, and the saw-tooth with them, ended about 1 m before the pallet.

1. **The slew goes on from the speed the truck still has** (``real_loop._roll_on``) after such a wait of at most 70 ms: the measured speed, at
   most the one commanded before it. Only when the snapshot was the wait's only cause in every tick of it, for a motion this tick's permission
   let through, the same way, on a STATE of this tick. The zero frame still goes out, and the permission is asked as before: its stopping
   distance is taken at the largest of the asked speed, the command and the measured speed's own bound, so the resumed speed is inside it.
   Any other cause or a longer wait starts from zero as before.
2. **The approach and the insert past their time limit go on while the truck does** (lead, 2026-12-17), as the transport and the return
   already did: a ``tracking_slow`` warning at each multiple of the limit, and the end only when the whole stretch since the last one brought
   it less than 5 cm nearer. The limit is ``max(30, 3 x path time + 10)`` s at the plan's own 0.12 m/s, so 57 s for this 1.9 m; at the
   supervised cap of 0.06 m/s the path alone takes 32 s. ``obstacle_no_progress`` (60 s without a metre) stays as it is.

Codex on 1, first round (all taken): P1 the speed was put back before the tick's request was known, so a stop asked in that tick sent a
moving frame nobody had permitted; P2 a second cause told behind the first did not void it; P2 a missing STATE left an older, faster reading.

Second round (all taken): P2 the first byte's own lateness was not seen behind the snapshot's wait; P2 the way gone was read from the
follower's progress, which never falls: a truck gone back, or one that began part of the way along, got one more stretch -- now the net way
along the path from its poses (``here_to_goal_m``); P2 exactly 5 cm counted as less.

Third round (both taken): P2 another cause told at the hold's own first byte did not void the resume; P2 on a curve the net way read longer
when the truck had been further on before.

Run 29704 (the same play, no entry, operating only on 29627's map) drove at 0.060 m/s to the insert's end and stood there: 1.1 mm of the way
left, 9.7 mm off it by the map pose. The follower arrives within 8 mm of the end point only, and its last creep of 0.010 m/s was not let out:
standing, the encoders' speed bound is 0.017 m/s either way, over the 0.0169 the permission gives so near the end. Five seconds later
``pocket_stop in insert`` left a field recovery. True pose there (2.324, 0.005, 0.96 deg), so the tips about 27 mm off the axis.

3. **The end beside the path (3.6) begins 8 mm before it**, not at its very end: from there nothing drives the side in, and a truck on the
   path is called arrived at the same distance. The wheels go to zero, the second's stand follows, ``endpoint_off_tolerance`` is told and the
   margin of 45 mm decides, as before. The way left there is recorded
   (``way_left_m``): in the insert it is depth the forks fall short by, out of the 16 mm reserve.

Codex on 3 (taken): P2 the way left was the nearest there had been, so a truck a correction moved 40 mm back still ended there.

### The judging run (29706: play +-0.0585, no entry, operating only, once on the model)

The insert passed: at the lift the fork tips stood 32.2 mm beside the pallet's axis and 25.6 mm at its face, true pose (margin 45 mm). Runs to
the lift: no play 6 mm (29628), the entry 0.0585 24 mm (29629); without this change 172 mm, 6's table.

The mission then ended in the transport, ``cusp_off_tolerance``, at the third miss of its first cusp, as 29597 (the same play and no entry,
without this change) had:

| run | first miss | second | third |
|---|---|---|---|
| 29706, with this change | 25.2 cm, -11.2 deg | 3.6 cm, -4.8 deg | 5.6 cm, -6.0 deg |
| 29597, without | 8.4 cm, -7.1 deg | 16.6 cm, -9.5 deg | 1.7 cm, -3.4 deg |
| 29601, without, entry 0.045 | 5.3 cm, -2.8 deg | none, put down | |

The play left uncompensated is judged the main cause: it keeps the curvature the truck can reach under the planner's limit. On 29706's first
arc the truck turned 0.264 /m (true pose) where the steering read 0.358 and the plan may ask 0.362; the limit less the play is 0.269. In the
last replan the turn it fell short by (0.105 rad) is the heading it missed the cusp by. The map pose was within 0.14 deg at each stop. What
the follower, the steering's reversal in the play and the end rule add was not separated, nor was this change's resumed speed, which runs in
the transport too; the same end without it says it is not needed for it. The planned curvature is not lowered for this (lead): the play is
measured on day 1 and compensated.

### The compensation stops before the pallet

With the entry exactly the play the tips stood 24 mm off (29629), without this change 8 mm (29600). Once each:

| entry | without this change | with it |
|---|---|---|
| none | 172 mm (29597) | 32 mm (29706) |
| 0.045 | 35 mm (29601) | 5 mm (29709) |
| 0.0585, exact | 8 mm (29600) | 24 mm (29629) |
| no play, none | 0 mm (29586) | 6 mm (29628) |
| no play, 0.045 | not run | 8 mm (29710) |

It is not the SLAM: in 29629's insert it was 3 mm and 0.04-0.24 deg off, and the truck itself had the tips 30 mm off. The wheels stood at
+0.026 rad for five seconds while the motor went from +0.04 to -0.04: no half was added (the lowest steering sent, -0.055 rad, never
reached the -0.0585 that puts those wheels straight). The compensation leaves the pocket phases out (its plan's D4: from 1.0 m before the
approach's end, and the insert). Held, hardly any steering is asked there; followed, the steering goes through the bare play. So it is not
corrected twice either. Once each: the whole 16 mm between the two runs is not shown to be this change's.

``play_comp.py``, 108 starts, the recorded SLAM error, the mock days' insert run of 0.43 m, tips median / 90 % / max mm:

| compensation in the docking straight and the insert | play 0.0585 | no play |
|---|---|---|
| off, as now | 15 / 27 / 36 (20 at 24 or more) | 3 / 7 / 11 |
| on, the entry 0.0585 | 3 / 7 / 12 | |
| on, the entry 0.045 | 4 / 10 / 15 | 7 / 13 / 16 |

On the bundled pallet's 0.28 m 11 / 24 / 32 off and 4 / 8 / 12 on. With the SLAM leaning 10 mm for seconds 25 / 48 / 70 (18 over 45 mm) off and
15 / 32 / 55 (2) on. The lookahead has a part in it while the compensation is off: 0.28 m gives 9 / 18 / 27 on the recorded error, and
33 / 63 / 98 on the leaning one, which is what 0.60 m was taken for.

A contact side lost at the insert's start, the bare target from there and no search turn (lead): 8 / 23 / 33 with the entry 0.0585, 13 / 22 /
28 with 0.045, no truck over 45 mm on the recorded error; it is found again by itself in hardly any (1 of 108; 29-39 of 108 on the leaning
error), and those end no farther out than the rest.

It is left on there since the change after this one (Codex agrees with the cause and the direction). Its bounds: the approach's docking straight and
the insert alone, the present exclusions kept (near, escape, replan); the side is found before the insert, where a standing turn is as
free as anywhere on the approach; not known in the pocket, it is warned and the insert goes on without the compensation, as now (lead).

### The runs to the end (29709, 29710)

Play 0.0585, the entry 0.045, this change: complete in 884 s. Tips 5 mm off at the lift, the pallet put down 2.0 cm and 0.4 deg off, one cusp in the
transport 6.4 cm / 3.1 deg short and replanned. The return ended 25.9 cm / 17.5 deg beside the wait pose, warned (endpoint_off_tolerance) and
taken. Its wheels stood at the limit for most of its way, at 0.218 rad where the plan may ask 0.2326: the entry is 0.0135 short of the play.
29601, the same truck without this change, missed a cusp of its return by 7.9 cm, was planned again there and ended within the tolerance.
That does not clear this change by itself (its resumed speed runs in the return too); a calculation without it misses as far, the plan using
the whole steering (docs/validation/2026-12-17-curvature-room, with the next change).

No play, the entry 0.045 all the same (29710): complete in 672 s, tips 8 mm off, the pallet put down 3.1 cm and 1.4 deg off, the return's end
1.7 cm and 0.3 deg off. Either way wrong by that much, 0.045 is usable on a day the play could not be measured.
