# An aisle too narrow for the last straight: a shorter one to the same stop

Lead, 2026-12-29. In the mock an aisle of 2.45 m kept the truck standing 23 min: the way was replanned while it drove, and every
answer was `approach:invalid_goal`.

## Why

The approach ends with 0.30 m straight on to the stop before the pallet. The stop puts the tail 2.04 m from the pallet's face, so
with that straight and the planner's 0.10 m the aisle must be 2.44 m wide, however well the truck could turn in. Where the
truck backs off first (`invalid_start`), shorter straights (0.15 and 0.05 m, `BACK_OFF_STRAIGHTS_M`) were tried already.

## What is changed

`plan_approach`: where nothing can end at the usual straight's beginning (`invalid_goal`), the same two shorter straights to the
same stop are searched. The stop, its distance to the pallet and every clearance are as they were. Where the usual straight has a
place, it alone is searched and the answer is the same byte for byte (`test_where_the_usual_straight_has_a_place_it_is_searched_alone`).
No rule is added; one refusal is taken away.

Planning alone (0.35 kappa, the measured chassis): 2.44, 2.40 and 2.35 m have a way with 0.15 m; from 2.32 m down the search mostly
finds none, and under 2.18 m the stop itself has no room.

## From a stop on the way

A mission's first plan has one more try where nothing else has a way: the marks of a wall 5 cm nearer, the permission's own room kept
(`_to_begin`, docs/plans/2026-12-29-leaves-a-wall.md). A plan from a stop did not have it. In aisles of 2.45 and 2.50 m the way the
truck was on had been found by that try, so from its first stop on every plan was `no_path` or `invalid_start` in 0.1 to 0.3 s, and
it stood. The stop's plan of the operating run's approach now has it too (`begins`).

The requests kept from the mock, planned again both ways:

| run | from a stop, as it was | with the last try |
|---|---|---|
| 2.45 m, 2 | 45 of 45 no way | 45 of 45 a way, 1.1 s (the first 3.3 s) |
| 2.45 m, 1 | 14 of 14 no way, then 26 out of time | 14 of 14 a way, 1.2 to 3.0 s; the 26 still out of time |

The 26 came after the 14: the truck stood at the same place all along, and would have gone on from the first.

In a narrow aisle's own mode (`spot_turns`) the marks are the LiDAR's points themselves, so nothing in them reaches 5 cm too far. There
the last try looks at 4 cm in place of the 6 (`AISLE_LESS_M`), at a mission's beginning as well as from a stop. 4 cm is what the
permission asks beside a creeping truck: its envelope of 1 cm, and the 2 to 3 cm by which the steering's play can turn the truck
aside while it stops (`arc_extra_m`, 22 to 31 mm in the records). The usual 5 cm nearer had left 1 cm: ways the permission then
refused at the wall, with no other way asked for from the stop. The permission itself is unchanged, and still holds every tick.

26 requests that found no way from such a stop in the mock (2.45 and 2.50 m), planned again: 25 have a way in 0.5 to 1.3 s, 1 runs out
of time as before.

Codex, second review: a shorter straight whose half of the time ended is told beside the answer (`BApproach.short_late`), so that the 4 cm
try is still made and the longer second search is asked for; a small straight move to look anew keeps the usual last try. Left as it is: a
last straight of 5 cm after a gear change, with something 61 mm before its goal, may stand short of the goal and only warn
(`obstacle_at_goal`, an older rule).

## In the mock

UBAI 1190034, 1190086 and 1190479 ("mended": with the bench put right), 2026-12-30, the truck's errors in it (easier than the truck all the same). "Forks": the narrowest room between a
fork and the pallet's legs going in; "walls": between the truck and anything standing; "off" and "turned": beside and against the pallet's
middle line where the forks begin to go in.

| aisle, seed | end | time s | forks mm | walls m | off mm | turned deg |
|---|---|---|---|---|---|---|
| 2.60, 0 | complete | 467 | 33.6 | 0.165 | 5.7 | 0.04 |
| 2.60, 0 (again) | complete | 587 | 35.2 | 0.167 | 10.2 | 0.40 |
| 2.60, 1 | complete | 373 | 42.5 | 0.160 | 1.9 | 0.10 |
| 2.60, 2 | complete | 419 | 34.7 | 0.176 | 6.3 | 0.04 |
| 2.50, 0 | complete | 1140, 311 of it the bench's | 30.7 | 0.150 | 10.5 | 0.12 |
| 2.50, 3 | complete | 644 | 34.1 | 0.142 | 2.4 | 0.11 |
| 2.50, 3 (again) | complete | 1239, 312 of it the bench's | 26.5 | 0.138 | 9.9 | 0.24 |
| 2.50, 6 | complete | 665 | 42.9 | 0.142 | 10.0 | 0.28 |
| 2.50, 6 (again) | complete | 686 | 32.2 | 0.146 | 9.3 | 0.27 |
| 2.50, 0 (mended) | complete | 677 | 42.8 | 0.150 | 1.4 | 0.02 |
| 2.50, 3 (mended) | complete | 537 | 34.7 | 0.145 | 7.8 | 0.07 |
| 2.45, 1 (twice), 2 | the approach ended at a gear change (`cusp_off_tolerance`) | | | 0.137 | | |
| 2.40, 0 | no way found in time (`approach:expansion_limit`), asked again until the scene's end | | | | | |
| open floor, there and back and there, 0 and 1 | complete, six carries of six | 145 to 161 | 16.2 to 38.6 | 2.79 | 5.2 to 19.5 | up to 1.33 |

Nothing was touched. The bench's 311 s: its stand-in camera read the whole of the model's log at the first look and held the run's own
process for a second, the lease ran out in it, and its page did not ask for the lease again, as the real page does; both are mended. With that
the two seeds end after 537 and 677 s, their longest stand 18 s.

- Down to 2.50 m the runs finish; at 2.45 m and under they do not yet. The page's note for the operating run (`CAMERA_AISLE_M`) goes from
  2.2 to 2.5 m by it. It is a note with a button to the other way of moving, not a refusal.
- Every run that finished had room for the usual 0.30 m, so what a last straight of 0.15 or 0.05 m does to the offset and the angle at the
  pallet is **not measured yet**: the one run that drove a 0.15 m straight (2.45 m, 2) ended before it read the pallet. What ends the runs at
  2.45 m is next (docs/plans/2026-12-30-pallet-way-replanned.md, its own change).
- 6 to 11 min for one carry at 2.50 m: the way there has many gear changes, and the truck stands to steer at each. Not touched here.
