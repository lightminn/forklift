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

## In the mock

(results)
