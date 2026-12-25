# C reads from near: one move forward, sure of the place before the openings, straight in when lined up

Status: approved in outline (lead, 2026-12-23); `--c-relook on` only, the default run is unchanged.

## 1. What happened on the truck

2026-12-23, the small pallet, 15 frames a look: at 0.52 m and 0.66 m (lens to face) every look was sure (8 of 8). At
0.83 m two looks gave 3 of 8 and 0 of 8. B ends its way with the lens at about 0.85 m, so C reads where the camera is
not sure, and the relook moves *back* from there (forward 0.10 m was always refused by the stopping reach). Whether
0.70-0.75 m is sure is not known; it will be measured standing (0.70, 0.75, 0.80 m). Until then the target is 0.68 m.
The tips stand 374 mm ahead of the lens (the tape's 28 cm depth agrees with 28.8 cm from this value, not with 331).

## 2. The stopping reach of a straight move (PR 1)

The check asks that no point of the truck can reach the pallet's outline while it stops. The reach was one number for
every direction: the stopping way `s` times `1 + r k` (`r` the farthest corner from the rear axle, `k` the largest
curvature the steering may take meanwhile). `s r k` is how far the tips swing *sideways*; it was counted as going
forward. With the operating values (0.52 s, 0.30 m/s2, the stop's margin in it, 0.12 m/s; k = 0.819 1/m with the
steering table; half width 0.36 m) `s` = 136 mm: one number for all directions gives 286 mm, the outline really comes
forward about 168 mm.

`b_approach.stop_shape_clear(poses, footprint, hull, s, k)` / `stop_shape_inside`: whatever the steering and the direction
do on the way, the heading stays within `s k`, the rear axle within `s` along and `s^2 k / 2` across; the outline at every
heading of that range, at the largest of each, is off the hull and inside the area. Same speed, delay, deceleration, margin
and steering range: only the shape is the true one.

It is used for C's relook move alone, at the places that judge it: `_relook_forward`, the plan's adoption
(`stop_shape` of the submit) and the send check of every DRIVE (`_b_sweep_at`). B's own way keeps its rule.

## 3. How far forward (PR 1)

One move, forward, to the lens at 0.68 m from the face; as far as the rules allow when that is not all of it.

- The outline it keeps off: B's range rectangle, unless this stand's own look saw the pallet (a `c_result`, whatever its
  votes), then that reading's outline with its registration's own error, and at least 0.10 m and 5 deg of it: with few
  votes the spread says little, and a reading 0.10 m too far still leaves every stop off the pallet at 0.68 m (the tips
  0.31 m before the face). Another pallet seen too: B's rectangle, for which of them is the pallet is not known. Kept in odom, made anew by every
  look, put in the map by the correction of now wherever it is asked (the plan, the adoption, every send), as the truck is.
- Nothing at the blades' height in the forks' way there, by the frames of every look from this stand (`blade_way`), read or not. The
  move is held on one correction from its start, so it ends where that was judged.
- Nothing seen: B's place -- its own read from afar, or where a person put the pallet on the map (one press) -- with 0.10 m and 5 deg of it as above (lead 2026-12-25). B's rectangle, which this
  used before, stands 0.2 m and more before the face and ended the move at 0.72 m or farther, where the camera is not
  known to read. Wrong by 0.12 m along, the read still leaves the tips 0.19 m before the face. The stopping check is the
  same. B's rectangle stays once a look since B saw another pallet too.
- Nothing seen, and the depth ahead (`blade_way.nearest_ahead`; lead 2026-12-25): a place on the map may be farther off than
  any read, so the tips also keep 0.15 m to the nearest surface 2.5 to 15 cm over the floor within the blades' width, a
  pallet or not, by the frames of the look that read nothing. In three frames every 10 x 8 cm of that lane, 0.45 m from the
  tips, must have a depth in half of its pixels. Else no move, forward or back: two looks more from the stand, then the
  person with `ahead_unseen`. On the truck's frames of 12-21 to 12-23 the surface came out 2 to 3 cm before the read face
  (10 sets), and the lane was seen in every one of the 39 sets.
- The tips no nearer the face than 0.10 m, and the outline than the stop error and the fork margin, as B's end.
- Less than 0.03 m to gain: the lens is at its place already: the old 0.10 m back, once, if the same checks let it. The way ahead is not free: the
  person, with the reason.
- At most two moves forward, the 5 s, the authority, STOP and the lease as before.
- Nothing read and no nearer stand left, whatever ended the way there (2026-12-25; the person was called at once): two looks more from that stand, then the 0.10 m back and one look, then the
  person. Openings seen blocked are not looked at again for that: the person, as before.

## 4. Sure of the place, and the openings (PR 1)

Two questions that were one: where the pallet is, and whether its openings are free. Only in a run with the relook on
(`Frozen.openings_apart`, from the first C): the option off decides as before.

- *The place* is sure when 2/3 of the frames agree inside the spread limits and nothing but the openings speaks against
  the read. `b_openings_unverified`, `opening_unobserved`, `lane_unobserved` and `opening_blocked` no longer take a frame's
  vote for the place away.
- *The openings*: free / not seen in most votes (`openings_unseen`, a warning) / seen blocked in most frames.

| from far, a way forward left | as near as it goes |
|---|---|
| place unsure, openings not seen or seen blocked: warn, record, go near, look again (`look_for`) | place unsure: read, with `unsure: place` and today's warnings; the person registers |
| | not seen: read, with `unsure: openings`; the look before the insert (`blade_way`) still asks |
| | seen blocked: the person at once, `opening_blocked`; another look from the same place may not see it again |

## 5. Straight in when lined up (PR 2)

C's plan always drives to the start of a 0.50 m straight before the pallet: from 0.31 m it backs 0.43 m first, even when
the truck stands in line. When the truck, going straight ahead from where it stands, enters with at least 20 mm on the
narrow side to the insertion depth (`fork_trial.insert_gap_m` of the measured pose at zero budget, both blades), its way is
its own line: `target_pickup` of the plan alone is the pallet's centre put on the truck's axis with the truck's heading, and
the straight starts at the stand (`MissionCore._c_straight_in`, `RealLoop._c_line_up`). The registered pose
(`known_pickup`), the pallet's outline and the obstacles stay as registered. Everything after it is as today: the approach
gap, the stand, the transition check, `blade_way`, the insert, the lift.

- The checks the insert is asked before and at every DRIVE are asked first, where it begins and at its end: `fit_check` with
  the recognition's own error and the stop from the insert's speed as the encoders may read it (0.03 m/s over, 0.028 at
  most in the HIL's inserts) with the wheels straight, and the reach past a measured
  usable depth. Not passed: the plan of today, not a truck stopped with its forks before the pallet. With the recognition's
  10 mm and 1.5 deg this asks for more than the 20 mm where the angle and the offset add up on the same side.
- Less than 0.02 m before the approach's end, or 0.50 m and more: the plan of today.
- Planned and failed, whatever the stage: the plan of today, once, with all its own retries.
- A run that carries on only where the load will lie on its nominal seat (`2026-12-23-c-load-pose.md`): after the insert
  its outline and its place at the drop are reckoned as if it lay square and centred on the forks (`_pallet_at`),
  and straight in it lies as far aside and as turned as it was taken. The real truck's C only records that.
- Only with the relook on (`--c-relook on`).

## 6. The test bench

The HIL's lens is put 374 mm behind the tips as on the truck, and its camera is sure only inside 0.70 m
(`fake_recognition`: `c_read_max_m`, votes and reasons past it). Done when, with the table on, one run goes B, C from
0.85 m, forward, C from near, straight in, lift; and the same with 11 deg of B error, with 57/13 mm and 0.6 deg (today's
offsets), and with nothing read at all (one or two moves, then the person; nothing past the rules).

## 7. Reviews

Codex, design round 1 (2026-12-23): P1 4, P2 4, all taken in.

| point | where |
|---|---|
| varying steering and reversing go past the constant arcs | 2: the box of heading, along and across |
| a few votes may not replace B's rectangle by their own spread | 3: at least 0.10 m and 5 deg |
| every frame blocked read as nothing and moved again near | 4: the vote for the place apart; blocked near ends it |
| 20 mm at the start does not pass the send check of the insert | 5 |
| half width and stop model were not the run's | 2, 3: the run's own values |
| the vote changed with the option off | 4: `openings_apart` |
| the target put on the truck's axis must not move the registered pallet | 5 (PR 2) |
| 11 deg cannot be done in one hold | 6: with the relocalization and the C again |

Codex, PR 1 round 1 (2026-12-23): P1 4, P2 2, all taken in: another pallet seen keeps B's rectangle; the look's own low
returns are in the way; a candidate the register refuses moves nothing; the outline follows the correction of now; seen
blocked with no way nearer ends at once; the step back is checked before it is planned.

Round 2: P1 2, taken in: the first look's low returns are kept when the loop looks again from the same stand; the move
is held from its start.

Round 3: P1 1, taken in: the looks from the same stand before the registered one count at C's adoption too.

HIL 1169617: something 0.12 m behind the tail kept the truck from going forward (`straight_collision`). Straight
ahead the tail only passes where the body stood: the way is now judged from the rear axle on, and straight back without
the clearance at the front. Ahead and beside keep it, and the drive permission still judges the whole outline.

Codex, PR 2 round 1: no P1, P2 3, taken in: the envelope from the speed the encoders may read; the truck and the pallet
under one correction; a straight way that failed is not tried again in the same mission.

Round 2: P1 1, taken in: the blades' way of a straight one is looked over under the correction it was planned with.

Round 3: no new P1/P2.
