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

(results)
