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
forward. With the operating values (0.12 m/s, 0.30 s, 0.5 m/s2, 0.05 m margin) `s` = 100 mm, and:

| largest curvature | one number for all directions | how far the outline really comes forward |
|---|---|---|
| 0.48 1/m | 165 mm | 116 mm |
| 0.90 1/m | 221 mm | 128 mm |
| 1.43 1/m (with the steering table) | 293 mm | 138 mm |

`b_approach.stop_shape_clear(rear, footprint, hull, area, s, k)`: the outline at every arc of curvature -k..k and
length 0..s, both ways, is off the hull and inside the area. Same speed, same delay, same deceleration, same margin, same
steering range: only the shape is the true one. Separation is asked along one axis of the hull for all samples at once
(stricter than pose by pose, and cheap: one matrix product a tick). Samples 17 x 9 x 2; what they miss is second order
(under 0.2 mm), 1 mm is kept for it.

It is used for C's relook move alone, at all four places that judge it: `_relook_forward_why`, the plan's adoption, the
send check of every DRIVE (`_b_sweep_at`) and the area. B's own way keeps its rule.

## 3. How far forward (PR 1)

One move, forward, to the lens at 0.68 m from the face; as far as the rules allow when that is not all of it.

- The outline it keeps off: B's range rectangle, unless this stand's own look saw the pallet (a `c_result` with
  no rival, whatever its votes), then that reading's outline with its own error (`c_region.pose_rect` of a registration, grown to
  what a reading at this distance has been off: 32 mm at 0.83 m) and the wheels' error of the move. Bound to the
  observation, the stand and the camera token; anything newer drops it.
- With B's rectangle (0.27 m before the face) and the tips 0.48 m before it, 0.21 - 0.138 = 0.07 m are left: the lens
  comes to 0.78 m. A second move goes on from there on what that look saw. With a reading's outline the 0.17 m to 0.68 m
  are free.
- The tips no nearer the face than 0.10 m, the lens rule 0.68 m instead of 0.70 m less the stop error.
- Less than 0.03 m to gain: no move. The lens is at the target already: the old 0.10 m back, once. The way ahead is not
  free: the person, with the reason.
- At most two moves, the 5 s, the authority, STOP and the lease as before.

## 4. Sure of the place, and the openings (PR 2)

Two questions that were one: where the pallet is, and whether its openings are free.

- *The place* is sure when 10 of 15 frames agree inside the spread limits and nothing but the openings speaks against the
  read. `b_openings_unverified` (B did not see through them from afar) stays a warning and no longer takes a frame's
  vote away: today it makes every C read unconfirmed, near ones too.
- *The openings*: free / not seen (`opening_unobserved`, `lane_unobserved`) / seen blocked (`registration_blocked` in most frames).

| from far (lens past 0.70 m) | from near |
|---|---|
| place unsure, or openings not seen, or seen blocked: warn, record, go near, look again | place unsure: today's warnings, the person registers |
| | not seen: `openings_unseen` warned and recorded, goes on; the look before the insert (`blade_way`) still asks |
| | seen blocked: stops (`opening_blocked`, as today) |

When no move is possible the far look counts as today.

## 5. Straight in when lined up (PR 3)

C's plan always drives to the start of a 0.50 m straight before the pallet: from 0.31 m it backs 0.43 m first, even when
the truck stands in line. When the truck, going straight ahead from where it stands, enters with at least
20 mm on the narrow side to the insertion depth (`fork_trial.insert_gap_m` of the measured pose at zero budget, both blades),
its way is its own line: the target's pose is the pallet's centre put on the truck's axis with the truck's heading, and the
straight starts at the stand. Everything after it is as today (the approach gap, the stand, the transition check, `blade_way`,
the insert, the lift). The pallet's own outline stays the obstacle. The offset is kept (`c_mission.straight_in`: side,
angle, room) and the drop's place takes it into account no more than today. Not lined up, or no such plan: the plan of today.

## 6. The test bench

The HIL's lens is put 374 mm behind the tips as on the truck, and its camera is sure only inside 0.70 m
(`fake_recognition`: `c_read_max_m`, votes and reasons past it). Done when, with the table on, one run goes B, C from
0.85 m, forward, C from near, straight in, lift; and the same with 11 deg of B error, with 57/13 mm and 0.6 deg (today's
offsets), and with nothing read at all (one or two moves, then the person; nothing past the rules).

## 7. Reviews
