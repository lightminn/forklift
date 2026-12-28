# Lining up again before the forks reach a leg

## What happened

The operating mode's scenarios on main `08563a150` (mock, with the errors of the truck's records) all finished, but in 2 of 13
insertions a blade went through a leg of the pallet, both with the pallet turned 30 degrees (by 13.2 and 3.9 mm). The runs were
counted as complete: until 2026-12-29 the judge did not look at the legs. A 55 mm blade has 46.25 mm to either side in its 147.5 mm
opening.

The camera reads the deck all the way in and nothing used it. On the truck's seven ways in of 2026-12-28 the camera's side at the
tips and its own angle, taken 12 to 3 cm before the face and carried straight on, told where the insert ended to 2.6 mm (rms).

## What it does now

- While the forks go in, the median of the last three reads is carried straight on to the insert's end: the room left beside the
  blades there (`ends_gap_m` in every `deck_track` row, and on the page's line of the insert).
- With the tips 10 to 2 cm before the face and less than 12 mm foreseen (34 mm off the middle), the way in ends there. The
  joined start backs off, has the pallet read anew and lines up again by itself. Nothing is asked of the person.
- After two such returns the next approach has its last straight 30 cm longer, where there is room for it; else the usual one.
- With no word of the camera it goes in as before. `~/hwday_looks/goes_in_aside` on the truck turns the return off; the row is still
  recorded.
- A camera that has read nothing for 2.5 s is no word of it: the reads carried on by the wheels alone end nothing.
- "Before the face" is the map's distance or the camera's to the nearer blade, whichever is less.
- The way back starts once that insert's record is closed; a write that failed is asked for again (30 s, then the person).
- The longer straight is this job's own: the next pallet's first way is the usual one. Its search has half of the time there is.
- Ending before the face leaves no field recovery behind: the cargo is as it was before the insert, and the insert's record is
  closed as withdrawn (a record still being written is closed as soon as it is).

## The rule

| | |
|---|---|
| Danger | A blade runs into a leg and pushes or lifts the pallet by it (2 of 13 insertions in the mock) |
| Already there | The line-up before the insert asks 12 mm from one look 24 cm out; the way after it is steered by the map and the gyro, and nothing looks again |
| Value | 12 mm: the line-up's own (lead, 2026-12-29). 10 cm: from there the foreseeing catches nine of ten touching ways, from the stand half (mock). 2 cm: meant to have the stop from 0.06 m/s end before the face; not measured on the truck |
| Over it for a moment | One read cannot do it alone: it is the median of three. Three reads that agree and are wrong cost one return |
| It lasts | It lines up again, without a limit, from farther off from the third time on. It never calls the person and never ends the start |
| Lost | See the results: returns that were not needed, and their time |
| Tests | `test_real_loop_one_press.py` (short and lasting, no word of the camera, the file, in the pocket), `test_b_approach.py` (the longer straight and its fallback), `test_real_loop_withdrawn_close.py`, `test_real_recognition_feed.py` |

30 cm is not a measured value: a little over a third of the usual 0.80 m straight, for the steering's play to settle.

## Results

Pending: the same nine scenes with the return on and off, and with 12, 16 and 20 mm asked at the line-up.
