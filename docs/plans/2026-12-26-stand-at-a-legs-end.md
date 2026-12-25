# A truck standing 1-3 cm before a leg's end goes on at once

Asked by the lead (2026-12-26): in a job the truck stands for 24 s (normal speed) to 46 s (helpers slowed 4.5 times) at gear
changes and final ends it has not quite reached. The rule "within 3 cm the next leg starts from where it stands" exists; the
time goes into finding out that the truck stands.

## 1. What the record shows

Two camera jobs of the operating mock with the helpers slowed (UBAI 1176741), 24 stops 0.0-3.0 cm before a leg's end:

| stop | how it goes on | time from the wheels' stand |
| --- | --- | --- |
| within the acceptance (3 cm, 0.05 rad) | released to the next leg | 2 s window + about 0.5 s settle, 1.1-2.3 s after the stop is called |
| final end | 1 s stand, a warning, arrived | 2 s window + about 1.3 s |
| outside it (3.0, 3.0, 3.5, 3.7 cm) | release refused, 5 s stand, a new way | 2 s + 5.4 s + the search (5 s, once 88 s) |

In the 2 s window the wheels had not turned at all for the first 0.5-1.5 s in 22 of the 24, and in about half of them they were
just beginning to turn (0.1-3 mm in 0.5 s) when the window ended: at the 1-2 cm/s asked at a leg's end the board's wheel loop
takes that long to break the wheel loose. Two of the refusals were 3.0 cm off with 2.8-2.9 cm of it along the way: rolling on
would have brought them in, and the window cut them off as they began.

## 2. Change

1. **Standing within the acceptance** (`RealCuspMonitor._stood`): the odometry has not moved 0.5 mm for 0.5 s, the leg's end is
   within 3 cm, position and heading within the cusp's own acceptance, and the leg has been driven at least 1 cm: the stop is
   called at once, marked `stood`. At a gear change `_cusp_stand` then asks the core on the same tick, without the 0.5 s settle
   (the wheels have already stood for it); the core's checks are unchanged (errors, the next leg from here, other pallets, the
   obstacle layer). A final end takes the existing `end_stall` way: 1 s stand, the warning, arrived.
2. **Just outside it, only for the way left** (across at most 3 cm, heading within 0.05 rad): the stall window is 5 s instead
   of 2 s, so that the wheels get the time they need to turn. Nothing new is commanded: the leg simply goes on being driven at
   the leg end's own speeds and its own end check.
3. **A refused release** is replanned at once; the rest of the 5 s stand changed nothing. With no replan left it stands out the
   5 s and ends as before.

Not judged as a stand: a wait of the loop's own, a stop before an obstacle, a leg that has not begun, a cusp the tracker holds
for judgement, and a phase in which the core does not let a stand go on (`stand_release_open`: there the 2 s window stays).

## 3. What the margins protect

The 3 cm and 0.05 rad are not changed. They keep the next leg close to the way that was checked; that leg is checked again from
where the truck stands before it starts. The 2 s window kept a slow but moving truck from being called stalled: the new test
asks for the wheels themselves (0.5 mm of odometry), which such a truck passes in 0.05 s at 1 cm/s. Cost: a truck that would have
rolled the last 1-3 cm after a second now goes on from there; at a final end it stops that much short, as it did after 2 s.

## 4. Review record
