# No way in from where the pallet was read

## What happened

HIL `start_by_a_wall`, seed 73 (93a42f95e, 2026-12-31). The first way took 45 s to find (0.6 s in an earlier run from the same start)
and was a way back of 1.14 m, to read the pallet from there. It was read from 3.4 m, in line. The mission that goes in then found no
way: `prepare:known:approach:invalid_start`, its goal refused as well at every clearance. It ended before it moved, and the truck
stood 1470 s, to the run's end, with nobody told.

The approach waits for a way and asks again (`_stays_for_a_way`, 2026-12-29). The mission that goes in after the look did not: its
end was one nobody goes on from.

## Now

Such an end (`prepare:known:approach:…`, `prepare:known:insert:…`, before the truck moved) is taken as something seen in the pocket is:
the approach once more from here, the pallet read anew at its stand. After two of them the person is told, with the reason. Only for a
start that goes on by itself; so too with another pallet named in the way. The person's press begins the count anew. A STOP, a cancel or a lost lease end it as before. No rule is added that stops the truck.

Why the first way was not found in that run is not known: the map of that moment was not kept.

## Checks

- The scene tests go on past such an end, as past `blade_way_blocked`.
- Unit: `test_with_no_way_in_from_where_it_read_the_pallet_it_comes_up_again` (both reasons), `…time_after_time_the_person_is_told`;
  both failed before.
