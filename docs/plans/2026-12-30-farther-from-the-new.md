# Farther from what is not on the map

Lead, 2026-12-29: a person on the way is stood before from 45 cm; a wall must not be taken for one, and a thing that stays (a chair)
must not hold the truck for ever.

## What it does

`live/new_things.py`, asked after the drive permission's own answer (`RealLayer.limit`): when the way, or the stop's own arc, is blocked
by marks more than 45 cm from anything on the registered map, the stop is planned 22 cm sooner. The forks' tips then stand 47 to 48 cm
before a person instead of 22 to 23 (mock). Nothing is asked where the way is clear, so passing beside a person is as before.

Once the truck stands there, a clock runs. What is still within 50 cm of the same place after 10 s is taken for a thing: the permission's
own answer holds from then on (as slow, and as near, as before). Gone from the way for 5 s, it is forgotten.

Off: the file `~/hwday_looks/near_the_new` on the truck (read once a second). The record has `new_thing` rows (`stands`, `goes_on`).

| | |
|---|---|
| Harm prevented | the forks' tips stopping 22 cm before a person's legs |
| Already there | the permission's stop, 5 cm of margin and the marks' growth: the 22 cm |
| Values | 45 cm: the lead's. 10 s: the lead's, no measurement. 45 cm off the map: a mark's growth of some 26 cm, a cell, the map's error |
| Back in time | the person goes, the truck goes on by itself |
| Lasting | after 10 s as before: goes up slowly, or round it |
| Lost | on the truck's eight runs of 2026-12-28 (see below): no stand. Each new thing left on the way: 10 s |
| Tests | `test_new_things.py`: a gap of one scan and of 4 s, 6 s; seen from afar; somebody walking; a chair |

Not covered: somebody standing within 45 cm of a wall of the map is stopped before as the wall is.

## Would it have stood before a wall on the truck?

The scans of the eight runs of 2026-12-28 on the registered map, laid on it with each scan's own SLAM correction: points on the way the
truck then drove, within its stopping distance and 45 cm more, by their distance from the map's nearest wall.

| | |
|---|---|
| scans taken moving | 15958 |
| with 2 or more points on the way, 10 cm or more off the map | 0 |
| the same with the way widened by 10 cm on each side | 0 |
| widened by 30 cm on each side | 1 scan |
| the check: a point put 30 cm before the truck | found in 2632 of 2637 |

