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

## Where the first way's time went

The same scene on 16 seeds: 3 slow first ways (26.6-45.9 s) on main 31dbab3ea, 4 (44.9-46.0 s) on 04bd475a6. The planner's inputs of
two of 45 s and two of 8.5 s were kept and searched again. In all four the truck stands 0.30 m beside the wall, marked nearer.

**45 s.** A few marks lie 4 cm beside the truck, so that its start is refused at the permission's clearance (6 cm). That was taken for
standing too near to the pallet: the way was searched from a metre farther back, where the marks are in the way all the same, for
the whole 45 s. Then it went back to read the pallet, once more from there, and from 4.5 m the camera had nothing to read (seed 76:
the person was told, the run stood to its end). The last try, 1 cm nearer the marks than they reach, which the mission's beginning
has for just this, came after the reading and was never asked for.

Now:

- Back first is for a start the pallet's own outline shuts in. For a wall beside the truck the search from farther back is the last of
  all tries, not the third: past a mark right beside the fork tips there may be no other way (Codex).
- The beginning's own clearance is tried before going back to read.
- Where that has no way either, back to read is still tried, for the wall is seen anew from there, but no farther than 3.4 m from the
  pallet's face (`READ_BACK_FAR_M`: read from there, not from 4.5 m, in the mock runs; a figure of the mock's camera; 1.2 m since
  2027-01-01, the last section).

**8 s.** The start is free, but the truck stands 2-3 mm off the pallet's line. The search ends on the line exactly and has to steer those
millimetres away beside the wall. Where the planner's own clearance (10 cm) has no way, a start within 1 cm and 0.6 degrees of the line
now goes straight on, checked as before at the clearance asked for (`approach_line`). The millimetres are let out evenly on the way, so
that it ends on the stand itself: a stop's replan is taken only where it ends where the way under way does (Codex). Another pallet is
judged on this way alone, not on where the usual last straight would have begun behind the truck (Codex).

The four again, and one of 32.5 s from the same runs, on the laptop: all under 0.1 s, all straight on. Any other start is searched as before.

## Checks

- HIL `start_by_a_wall`, seeds 71-78 and 81-88 (mock, not the truck; no contact in any):

| | finished | first ways over 5 s | median | longest |
|---|---|---|---|---|
| main 31dbab3ea | 15 of 16 | 3 (26.6-45.9 s) | 198 s | 274 s, one never |
| e8c5aa000 | 16 of 16 | 0 | 178 s | 202 s |

  The code after it (af5257bc7) differs only where no other try has a way.
- HIL on af5257bc7 (mock): the 45 operating scenes 42 of 45, no contact. Not finished: the aisles of 2.30 m (on main as well) and
  2.35 m. `person_who_stays` finished, but the page called the person twice: the truck had gone 13 cm back to read, and the way on was
  shut by the one who still stood there. Eight seeds each on fb6977647 and main 4cd8b0c7a: no call on either, 0.22-0.23 and 0.21-0.23 m
  to the person, 265-278 and 261-277 s.
- Aisles of 2.40 and 2.45 m, five new seeds each: 9 of 10, the tenth (the mock board gone at 6 s) finished when run again, in 404 s.
- The aisle of 2.35 m is at its limit on both: 0 of 5 in 30 min here, 2 of 5 on main (e349d19a5 and 4cd8b0c7a; 1063 and 1189 s). Too few
  runs to say it is worse, and left at that (lead 2026-12-31: such an aisle is for the round tool).
- Units: all but one, whose start is now in line with the pallet so that no search is made; changed to look at both ways, passes.
- Unit: `test_a_wall_marked_beside_the_start_is_no_pallet_too_near`, `test_shut_in_by_a_wall_it_goes_back_to_read_no_farther_than_it_reads`,
  `test_in_line_with_the_pallet_beside_a_wall_it_goes_straight_on`, `test_farther_off_its_line_the_way_is_searched_as_before`.
- The scene tests go on past such an end, as past `blade_way_blocked`.
- Unit: `test_with_no_way_in_from_where_it_read_the_pallet_it_comes_up_again` (both reasons), `…time_after_time_the_person_is_told`;
  both failed before.

## The camera's own reading distance (2027-01-01)

3.4 m was the mock's. What the truck's camera reads, from the depth recorded standing on 12-21 to 12-28 and read again with the
present reader (docs/validation/2026-12-29-whole-pallet-reads.md, section 8; the places read, and in how many of them two thirds of
the frames agreed):

| lens to the pallet's face | read | two thirds agreed |
|---|---|---|
| 0.48-0.8 m | 57 | 57 |
| 0.8-1.0 m | 49 | 48 |
| 1.0-1.25 m | 12 | 10 |
| 1.25-1.5 m | 4 | 2 |
| 1.5-1.8 m | 5 | 1 |

Beyond 1.8 m nothing was recorded standing. Of 93 looks on 12-28 the reader of that day had 49 (36 of 37 at 0.65-0.8 m, 13 of 56 at
0.85-1.2 m); the present one has all 93. No distance was taped.

That is the near look's reader (C, the whole shape). From where the truck backed off to it reads with the other one (B, one frame at a
time), taken where two of ten frames agree. The same standing frames read by B, 35 of the 93 of 12-28 (every so many, as far as a minute
each went) and the six of 12-29; "off" is from where C has the pallet:

| lens to the pallet's face | looks | read by B | frames of ten, least and median | off, median and most |
|---|---|---|---|---|
| 0.6-0.8 m | 17 | 17 | 7, 10 | 1 and 4 mm |
| 0.8-1.0 m | 19 | 19 | 3, 7 | 5 and 9 mm |
| 1.0-1.27 m | 5 | 5 | 5, 6 | 5 and 16 mm |

On 12-30 the round tool drove: no standing look of the operating run was recorded. Farther than 1.27 m B was not tried.

So `READ_BACK_FAR_M` is 1.2 m. With no room to go back within it:

- the way back and in at once is tried first, as before;
- where the map has no way in either, it still goes back, farther than it reads, because the wall is seen anew from there (`read_far`);
- not read where it backed off to, it comes up to the pallet's place on the map again and looks from there, twice; the third time the
  person is told. Before, the person was called the first time.

Codex (once): `read_far` was asked at the last of the clearances only; 7 cm beside a wall the start is free at that one and nothing goes
back, where it did before. Now at each, with a test.

HIL `start_by_a_wall` (mock, on 269a4aac5, before that fix; seeds 71-78 and 81-88): 16 of 16 finished, no contact, nobody called, median
185 s, longest 266 s (seed 78: a way home with five changes of direction, asked for again once). The mock's camera reads farther than the truck's, so none of them was left unread: that is in the unit tests alone.
