# C starts from the stand it was read from (2026-12-23)

On the operating run C's mission never started: `approach:invalid_start`, from every stand C is read at (HIL, seen
while #1108 was made). This plan lets it start, and lets B reach a turned pallet. The goal behind it is the user's:
go to a far or turned pallet and lift it.

## Why it did not start

`c_region` is the pallet's outline under the pose's error, grown by the grid's spread (0.594 m with the operating run's
error table). It was made for the insert: the part of the obstacle grid where the pallet's own returns may lie, cleared
so that the forks can go in. C's approach used the same rectangle as the pallet itself -- the thing the truck must not
touch. Its near edge is 0.63-0.83 m before the face; B leaves the fork tips about 0.56 m before it. So the truck stood
inside the "pallet".

The unit tests did not see it: the rig's error table gives a spread of 0.22 m and its pallet is 1.75 m away.

## What changes

| | before | now |
|---|---|---|
| cleared from the grid at the insert | `c_region` | the same |
| what the approach must not touch | `c_region` | `approach_rect`: the outline under the pose's error, nearer by what the camera reads the face too far |
| the approach's grid | raw, nothing cleared | the same |
| gap before the face at the insert's start | from `c_region` | from `approach_rect`: its near edge + the planner's clearance + the stop arc |

Things beside, before and behind the pallet are still in the approach's grid and still stop it.

`approach_rect` uses the camera's error by distance (`READ_FAR_M`), not the +-25 mm of C's own term: at 1.0 m the camera
read the face up to 37 mm farther than the tape. Numbers and their limits:
`docs/validation/2026-12-23-c-start-from-stand/README.md`.

## Two faults of B on the way to a turned pallet

Found when the HIL's pallet was turned 25 deg.

1. **The way found was refused.** The search kept 0.10 m from the range rectangle; the adoption asks for the stop's reach
   (0.286 m) and ended the mission `b_fork_clearance`. `b_approach.search_hull` now gives the search the same distance.
   The adoption and the transmit gate are unchanged.
2. **A truck on its path was ended `b_off_path`.** The check took the nearest segment of the whole path. A way that backs
   up and comes on passes the same ground again, turned otherwise; 4 cm after the start the nearest segment was two legs
   ahead and 12.7 deg off, the truck 0.1 mm and 0.24 deg from its own leg. The check now looks at the leg being driven
   (`_b_deviation`). The limits (0.10 m, 5 deg) are unchanged. The same fault could also pass a truck turned as another
   leg is.

## B follows the SLAM up to its last straight

B held one SLAM correction from its start, and a hold ends the mission after 1.5 m. The way to the turned pallet is
9-10 m in the HIL's room. The lead agreed (2026-12-23) that B follows the SLAM as A does since 2026-12-17, and holds only
for its last 0.70 m (`late_approach_hold`, `B_HOLD_M`). The 1.5 m limit is unchanged. On the truck the wheels' place was
0.55 m and 9 deg off after 8 m, so a longer hold is worse.

Close beside another pallet (`other_pallet_close`) a way of at most 1.5 m, one hold's, keeps one correction from its start, as before:
a passing wrong correction just before the hold can turn a fork into that pallet (reviewer's figures: a 30 mm one uses up
27 mm). A longer way beside a pallet follows the SLAM and has that risk; the plan's warning says so.

What it needs beside the rule:

- **C looks for the pallet where the map has it.** B's face is kept in the odometry of the reading. C's window about it
  is +-0.10 m; after a long way the wheels' drift alone puts it outside. At B's end the face is put into the odometry of
  then (`settle_odom`), from its place in the map. The pallets B saw beside it go with it.
- **B's own plans on the way** (a stop's replan) keep those pallets where they stood beside the target in the map.
- **The truck's place does not jump when the hold begins**: the correction applied on that tick stays, and newer ones wait
  for the hold's end. Tested with the wheels drifting all the way.
- **A long way is accepted within a control tick.** The checks of the whole way measured every pose by itself: for 950
  poses 183 ms on a slow UBAI node, now 0.5 ms with the same answers. On the HIL the tick was 60 ms, the truck was
  stopped `loop_slow` before it moved, and the operator had to arm it again.

## Not changed

- A load as tall as the LiDAR (1.05 m) is in the raw grid and may refuse the approach. The console then says that no
  approach path was found, with the code; it does not say that the stand is blocked.
- C still has to read the pallet at B's stand. The truck's sure reads so far are at 0.46-0.64 m; at 1.0 m it had 0-2 of 30.
