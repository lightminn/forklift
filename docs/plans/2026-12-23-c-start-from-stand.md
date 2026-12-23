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

## Next, in its own pull request

B holds one SLAM correction from its start, and a hold ends the mission after 1.5 m. The way to the turned pallet is
9-10 m in the HIL's room. The lead agreed (2026-12-23) that B follows the SLAM up to its last straight, as A does since
2026-12-17. The turned pallet's HIL through to the lift belongs there.

## Not changed

- A load as tall as the LiDAR (1.05 m) is in the raw grid and may refuse the approach. The console then says that no
  approach path was found, with the code; it does not say that the stand is blocked.
- C still has to read the pallet at B's stand. The truck's sure reads so far are at 0.46-0.64 m; at 1.0 m it had 0-2 of 30.
