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
   obstacle layer). A final end takes the existing
   `end_stall` way: a second's stand from the stop, the warning, arrived.
2. **Just outside it, only for the way left** (across at most 3 cm, heading within 0.05 rad): wheels that are turning as the
   2 s window ends (2 mm/s within the last 0.25 s) go on, for at most 3 s more. Nothing new is commanded: the leg simply goes on
   being driven at the leg end's own speeds and its own end check. Wheels held fast stop with the window, as before.
3. **A refused release** is replanned at once; the rest of the 5 s stand changed nothing. With no replan left it stands out the
   5 s and ends as before.

Not judged as a stand: a wait of the loop's own, a stop before an obstacle, a leg that has not begun, a cusp the tracker holds
for judgement, and a phase in which the core does not let a stand go on (`stand_release_open`: there the 2 s window stays).

### 2.1 What the first form did, and the change made since

Measured on three camera jobs with the helpers slowed (UBAI 1177273), against main 89b446bd7: the stands at leg ends took 65 s a
job instead of 52 s. The `no_progress` stands were 3.9 s each instead of 4.2 s, and 38 instead of 17: the stop after 0.5 s cut
off wheels that would have broken loose by themselves in 0.5-1.5 s, and the core's check of the next leg (12 steps a tick) and
the wheels' new start then took 2-3 s.

So the check now runs first. From 0.2 s of such a stand on (`RealCuspMonitor.standing`) the core checks the next leg from where
the truck stands, a share a tick (`MissionCore._stand_steps`), while the leg is still being driven. Only once that check has
passed and the wheels have stood 0.5 s is the stop called, and the release takes the finished check over. Wheels that break
loose first simply finish the leg. A check that fails or does not end changes nothing: the 2 s window and the replan as before.
A final end has no next leg and needs no check.

## 3. What the margins protect

The 3 cm and 0.05 rad are not changed. They keep the next leg close to the way that was checked; that leg is checked again from
where the truck stands before it starts. The 2 s window kept a slow but moving truck from being called stalled: the new test
asks for the wheels themselves: no tick at 2 mm/s or more and under 0.5 mm in half a second. Cost: a truck that would have
rolled the last 1-3 cm after a second now goes on from there; at a final end it stops that much short, as it did after 2 s.

## 4. Review record

Codex, once (2026-12-26): P1 2, P2 2, each reproduced by a failing test and fixed.

- P1: at a final end the second's stand was counted from before a stop that an occupied cell had withdrawn; the load was lowered
  0.56 s after the last refusal. A `stood` stop's second starts at the stop, as the end-hold watch's does.
- P1: a `stood` stop held by the leg end's slack was withdrawn by its own zero request, again and again (23 times in 12 s), and
  kept the end-hold watch from ending it. It is now kept like that watch's stop.
- P2: wheels that had begun to turn on the last 20 ms were called standing. A tick at 2 mm/s or more starts the half second over.
- P2: a 5 s window (the first version of 2.) pushed wheels held fast for 5 s, and longer with waits in between. Only turning
  wheels go on now, 3 s in all whatever waits fall in between.

Found by the operating mock after that (three camera jobs, helpers slowed, side by side with main): the wheels stood on one
tick and finished the leg on the next; the core then looked at the leg after the new one, and where the new one was the last it
raised "no further leg to start", which ended the third job's approach. The check now runs only while the tracker is on the very
leg the monitor saw the wheels stand on (`standing_on`).

Codex, second look (only what changed after the first):
- Taken: the B's own bound (`_b_way_off`) compared the whole predicted way with the whole next leg in one tick, 21 ms for a 2 m
  leg and 73-83 ms for 5 m on its machine; that now runs while the truck is still asked to roll. It is computed at once
  (`path_deviations`, the same values).
- Not taken: a finished check is used within 5 mm / 5 mrad of where it was made (`STAND_MOVED`), so a pallet exactly at the
  edge of touching can change the answer. The tolerance is main's, and the pose itself is known no better than that.
