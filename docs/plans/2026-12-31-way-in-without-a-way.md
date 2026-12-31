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

## Where the first way's time goes

The same scene on 16 seeds: 3 slow first ways (26.6-45.9 s) on main 31dbab3ea, 4 (44.9-46.0 s) on 04bd475a6. A later 16 that kept the
planner's inputs had none of these, only two of 8.4 and 8.6 s, which found the way forward. Those two were searched again; **the inputs
of a 26-46 s one were not kept, so that it is the same cause is likely, not shown**.

In the two kept ones the wall stands 0.30 m beside the truck and its nearest marked cells 4-7 cm. The truck stands 2-3 mm off the
pallet's line. At the planner's clearance and the permission's the start or the goal is refused at once; nearly all the time goes
into the one try after it that has room to start, 13 searches of the retry ladder. The search ends on the line exactly, so it has to
steer those millimetres away beside the wall. In a slow one that try would fail as well, and going straight back to read is what is
left.

Where the planner's own clearance (10 cm) has no way, a start within 1 cm and 0.6 degrees of the line now goes straight on, checked
as before at the clearance asked for (`approach_line`). The millimetres are let out evenly on the way, so that it ends on the
stand itself: a stop's replan is taken only where it ends where the way under way does (Codex). Another pallet is judged on this way
alone, not on where the usual last straight would have begun behind the truck (Codex).
The two kept searches again, on the laptop with the plain Python kernels: 32 s before, under 0.1 s after (8.4-8.6 s in the run).
Whether the 26-46 s ones are gone is for the 16 seeds to say. Any other start is searched as before.

## Checks

- Unit: `test_in_line_with_the_pallet_beside_a_wall_it_goes_straight_on`, `test_farther_off_its_line_the_way_is_searched_as_before`.
- The scene tests go on past such an end, as past `blade_way_blocked`.
- Unit: `test_with_no_way_in_from_where_it_read_the_pallet_it_comes_up_again` (both reasons), `…time_after_time_the_person_is_told`;
  both failed before.
