# The round tool, quicker (2026-12-29)

The truck's two rounds of 2026-12-29 (22:11 and 22:15, a platform of 3 cm, no stop) took 213 and 193 s. Asked for: under 100 s
with the same places. Speeds kept (lead): 0.18 m/s for the drive to line up, 0.10 m/s into the pallet, 0.20 m/s over the map.

## What changed

| what | before | now | why this value |
|---|---|---|---|
| the stand 13 cm before the face, to look once more | always | the look is taken rolling from the deck's reads; it stands there only with no read or under 12 mm of room. `~/hwday_looks/near_stand`: as before | simulation below |
| the ramp of the round's own legs | 0.10 m/s² | 0.30 m/s² | 139 starts on the truck: the wheels break loose at 0.09 m/s asked for, after 0.6 s against 0.14 s, with the same top current |
| waiting after the wheels stand | 0.8 s (0.5 s after the drive to line up) | none; the 0.4 s in which both counts have to stand stay | |
| nothing near to touch: the shift to look from nearer, on over the platform but for the last 10 cm, off a platform, the blades out of the pallet | 0.10 m/s | 0.20 m/s | the drive over the map's speed |
| out of the pallet and on to where a turn is clear | two legs | one | |
| a way in that closed with the forks as deep as they go | back out and in again (28 s for 2 cm) | done | it stands and touches nothing |

`Leg.ahead` counts 0.12 s of lag: from 0.23 m/s the truck rolled 11 cm on, from 0.10 m/s 2.7 cm (one sample).

## The simulation

`tools/pallet_align_sim.py`, cases `fast_*_{stand,held}_0.18`, 11 conditions of 200 runs each, the same seeds. It ends a run at the
first touch and knows no forces. "off" conditions have a steering table wrong by up to 1.5°.

| 2200 runs | in the pallet | touched | ways in left | median time, table right |
|---|---|---|---|---|
| with the near stand | 1991 | 55 | 838 | 77 s |
| without | 2021 | 38 | 849 | 70 s |

Without it is worse in one condition by more than 2 runs (+1°: 185 to 182) and better by 31 at +1.5°. The record of 2026-12-27 said the
opposite; the rules for backing out and lining up have changed since.

Not taken: lining up straight from the far look, or from farther off (48 cases of 60 runs): no faster and no fewer touches.
Lining up at 0.25 or 0.30 m/s: 1 to 3 s, not worth it.

## The time to expect

From the truck's record, leg by leg, with only what changed taken off. Not measured.
A leg of `m` metres at `v`: `m/v` + ramps + break loose + the standing after it; with the old values this gives 11.0 s for the 0.82 m
onto the platform (10.9 measured), 4.3 for 0.15 m (4.2) and 6.8 for 0.40 m (6.4 to 6.6).

| stage | round 1, measured | expected | round 2, measured | expected |
|---|---|---|---|---|
| ready, programs starting | 7 | 7 | 6 | 6 |
| to the pallet over the map | 26 | 26 | 7 | 7 |
| forks up to the platform's height by the camera | - | - | 40 | another change |
| lined up and in | 109 | 65 | 59 | 46 |
| lift, off the platform, down to the carrying height | 5 | 5 | 19 | 16 |
| over the map with the pallet | 22 | 22 | 24 | 24 |
| put down and out | 33 | 21 | 18 | 11 |
| over the map home | 12 (cut short) | 12 | 21 | 21 |
| all | 213 | about 158 | 193 | about 131 and the forks' way up |

Under 100 s is not reached by this. What is left, by the same record: 45 to 60 s over the map, of which 3 s stand before each of the
three legs, 2 to 4 s after each until the place is said, and 12 to 15 s roll at 0.20 m/s; 16 to 22 s for a drive to line up; and the
first round lined up twice.
