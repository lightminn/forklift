# Farther from what is not on the map

Lead, 2026-12-29: a person on the way is stood before from 45 cm; a wall must not be taken for one, and a thing that stays (a chair)
must not hold the truck for ever.

## What it does

`live/new_things.py`, asked after the drive permission's own answer (`RealLayer.limit`): when the way, or the stop's own arc, is blocked
by marks more than 45 cm from anything on the registered map, the stop is planned 22 cm sooner. The forks' tips then stand 47 to 48 cm
before a person instead of 22 to 23 (mock). Nothing is asked where the way is clear, so passing beside a person is as before.

Once the truck stands there (3 cm), a clock runs for every thing that blocks the way from where it stands. What is still within 50 cm of the
same place after 10 s is taken for a thing: the permission's own answer holds from then on (as slow, and as near, as before). Two things
that block it by turns are both remembered, so the clock does not begin anew with every turn. When nothing of the kind has been on the
way for 5 s, all are forgotten.

Not asked while the forks go in: five seconds before a blocked way end an insert, and its last centimetres are at 0.06 m/s to the
pallet itself. There a person is stopped before from 22 cm, as before. Not asked either when only the stop itself is judged.

Off: the file `~/hwday_looks/near_the_new` on the truck (read once a second). The record has `new_thing` rows (`stands`, `goes_on`).

| | |
|---|---|
| Harm prevented | the forks' tips stopping 22 cm before a person's legs |
| Already there | the permission's stop, 5 cm of margin and the marks' growth: the 22 cm |
| Values | 45 cm: the lead's. 10 s: the lead's, no measurement. 45 cm off the map: a mark's growth of some 26 cm, a cell, the map's error |
| Back in time | the person goes, the truck goes on by itself |
| Lasting | after 10 s of standing as before: goes up slowly, or round it |
| Lost | on the truck's eight runs of 2026-12-28 (see below): no stand. Each new thing left on the way: 10 s |
| Tests | `test_new_things.py`: a gap of one scan and of 4 s, 6 s; seen from afar; somebody walking; a chair; gone up to it; a speed too low to turn the wheels; two by turns; the insert |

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


## Mock, with and without

The operating mode's scenes with the errors of the truck's records, seed 0, the same code but for the rule. The mock is easier than the truck.

| scene | nearest to the person, off / on (m) | s, off / on |
|---|---|---|
| a person on the way, leaves after 12 s | 0.22 / 0.43 | 157 / 154 |
| a person on the way, stays 120 s | 0.22 / 0.22 | 260 / 266 |
| a person beside the way of the carry, 12 s | 0.62 / 0.71 | 157 / 163 |
| the same, stays 120 s | 0.49 / 0.47 | 288 / 293 |
| a chair not on the map by the way of the carry | 0.32 / 0.32 from it | 169 / 166 |

The one who stays is stood before from farther for ten seconds, then gone up to as near as before. Off again 0.5 to 2.4 s after the person
left, with and without. 14 jobs of 15 ended complete either way, nobody called in them; the one that did not is the chair standing where the
last straight to the pallet begins, which has no way in, with or without. (Without the rule on the code of before the second review.)

Again on the code of after it, with that chair moved to where it can be gone round: six scenes of six complete, nobody called.

| scene | nearest to the person or chair (m) | s | the longest stand before a person, off again after (s) |
|---|---|---|---|
| a person on the way, leaves after 12 s | 0.46 | 155 | 6.4, 0.5 |
| a person on the way, stays 120 s | 0.23, gone up to after ten seconds as before | 265 | 107.6, 0.5 |
| a person beside the way of the carry, 12 s | 0.71 | 161 | 8.3, 2.5 |
| the same, stays 120 s | 0.45 | 279 | 55.3, 3.4 |
| a chair on the way | 0.36 | 266 | - |
| a chair by the way of the carry | 0.31 | 184 | - |

The widening of the known marks was scipy's; the Jetson has none, so the rule would have failed there. It is numpy's now, the same cells.

## Review (Codex, two rounds)

| Found | Done |
|---|---|
| P1: a stop of 5 s ends an insert, and the rule could make one | not asked in the insert |
| P1: a very low allowed speed (1.6 cm/s) keeps the wheels at rest and the clock never began | the clock runs by the truck standing |
| P2: two marks by turns begin it anew for ever | each is remembered while the truck stands |
| P2: the longer stop also judged the stop alone, so an easing of the speed became a hard stop | the permission's own answer there |
| P3: the record's `arc_limit`, `path_limit` stay the permission's | left; `new_thing` says it |
| second round, P1: a speed of 0.016 m/s allowed at a stand is under what standing encoders may say; that stand counted as the truck's own and ended an approach after 5 s | under 0.03 m/s it is a stand before what is there, which is waited for |
| second round, P2: SLAM corrections of 3.2 cm to and fro at a stand began the ten seconds anew for ever | the stand is told by the wheels |
| second round, P2: an error in the rule (no answer of the permission yet, the off file unreadable) voided the permission | its answer stays; one `error` row |
| second round, not measured: its time on a loaded Jetson | 1.3 ms for 30 askings on the laptop; the first drive's cycle times tell |
