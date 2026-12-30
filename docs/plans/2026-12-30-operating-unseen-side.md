# The operating run and the moves before a pallet keep off a platform's unseen side

Date: 2026-12-30. Status: implemented, run in the mock, not run on the truck.

## Why

#1366 gave the map drive a rule for a platform that was only seen from some sides: it may go on up to 0.8 m past a side nobody saw
(`survey/platform_scan.kept_off`), less where the truck stands. The ways of an operating mission and the last metres of the pallet
tool kept off the measured size alone. They use the same function now. No new value of the truck or of the room.

## What it does

- A drawn platform's unseen sides (`unseen` in the map's platform file) give a second, larger box, `Support.past`, for the legs
  that are searched (to the pallet, with it, home). The straights into and out of a pallet keep the measured size.
- The side of the job's own platform that its pallet is entered from is never made larger.
- A platform whose size holds the room already (`kept_off: true`, while a scan goes on) gets nothing added.
- The way round the measured size is found first, as before. Only if it passes the larger box is a second way looked for, for at
  most `PAST_S`. Found: it is driven. Not found: the way at hand is driven at once.
- Going on past the larger box is recorded (`platform_unseen_side`; `past` in the plan's note) and shown as one line. Nothing asks,
  nothing refuses, nothing is confirmed.
- The pallet tool (`tools/hwday/pallet_go.py`) does the same for lining up and for its short straight moves: where the larger box
  leaves less than `ROOM_M` of a straight, the measured size decides.

## The time limit: 2 s

The same 200 random missions (327 searched legs) of the bundled pallet, 8 x 5 m, a 0.8 m platform with 1-3 sides unseen, planned with
four limits on UBAI nodes:

| limit there | legs that went past an unseen side and got a way clear of it | missions lost |
|---|---|---|
| 30 s | 134 | - |
| 2 s | 132 (99 %) | 0 |
| 1 s | 127 (95 %) | 0 |
| 0.67 s | 126 (94 %) | 0 |

The same standard plan took 0.21-0.45 s on the laptop, 0.22-0.59 s on these nodes (by their load) and 0.60-0.83 s on the Jetson
(2026-12-28), so the Jetson is taken as 2-3 times slower: 2 s there is 0.67-1 s in the table. A longer limit adds standing time to
every leg that has no such way, for few more found. Lining up before a pallet took 0.06 s at most on the laptop (1,368 cases).

The 2 s are the whole of it: nothing that the search's shorter tries took is given back.

## One operating mission onto the board of 2026-12-29 (HIL)

`tests/integration/test_real_run_operating_raised_drop.py`: from the floor beside it onto the board and home, its far end not seen, and
the same board with all sides seen. One run each.

| | far end unseen | all seen |
|---|---|---|
| result | complete | complete |
| time | 272 s | 280 s |
| driven | 10.6 m | 11.0 m |
| stood, all of it | 27.8 s | 23.4 s |
| stood until the pallet was down | 3.6 s | 1.9 s |
| longest plan | 1.4 s | 0.3 s |
| went on past the unseen side | no | - |

In both the way home stopped again and again (14 and 12 times, 1.7 s each) for floor the permission had not seen behind the truck. It
does so with and without an unseen side; why has not been looked into. The five older scenes of the file pass.

## Codex (once, read-only)

Seven findings of weight, all checked in the code and taken; it did not refute the approach.

| | finding | done |
|---|---|---|
| P1 | A way kept from before was taken again although the platform, measured anew, now lies in it: its name stood in the old note as `past` | what is touched by the measured size always sends it back to the search; only `close` and `at_start` count as "was found beside it" |
| P2 | The search gave its shorter tries' time back, so 2 s became 2.7 s | the limit is fixed |
| P2 | Beside the unseen side the room was not made smaller where the truck stands, as #1366 does | worked out at the start of each way, the same for the search and the check; the supports themselves do not change with the truck |
| P2 | Picked off and put down on the same platform from two sides: the second side was made larger | both stay open |
| P2 | `can_aim` alone had no second look by the measured size: the pallet tool ended with `rounds` | asked again by the measured size when no aim has the room |
| P2 | Lining up in a narrow place could take 2.5 s | the tries share the 2 s |
| P3 | The new fields appeared in records without a platform | left out when empty |

Not taken: the short straight of a B approach goes without a search, so nothing is said there (it moves away from no platform); the
line about backing off from a pallet comes before this one on the screen (the operating panel lists both).

Not in this change (there before): a second hard look ends the pallet tool, and `shift` calls itself again after `stood`.
