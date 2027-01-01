# Where no place on the map holds, the operator says where the truck is

2027-01-01. `goto.fit_round`, `tools/goto_drive.py` (`look_told`), both pages of the console. Adds no stop: it opens a way out of one.

## Why

2026-12-30 22:19: the truck looked for its place for four minutes, every look refused. The page said to leave the truck standing. A place shown on
the map was held to the same 0.6 of the look on the walls, so the operator's word could not help either.

## What is done

1. The truck looks by itself first, as before: a place that holds in full, shown or elsewhere, is taken as it was.
2. Refused three times in a row (`BEST_AFTER`), or at once where one place alone holds and only the encoders speak against it, the page draws the best place so far faintly and asks whether the truck is there:
   [여기가 맞습니다], or [지도에서 직접 놓기] to put it down by a press and a drag.
3. A place the operator gave is put right within 0.5 m and 20 deg to where most of the look lies on the walls, and taken with 0.3 of it there.
4. With less they are asked once more. [여기가 맞습니다] then takes it as it was put.
5. Further looks from that stand keep it until one holds by itself. Once the truck has gone 5 cm from where they said so the rules are the usual
   ones, counted from there.
6. A press on the drawn guess that comes after a look has held in full changes nothing. With no place tried at all the last one known is drawn.

A round that waits for the place goes on by itself once told; one that had ended says so and has [이어 가기].

What stops the truck before what the LiDAR sees is untouched. Where it sees nothing the map's walls are judged from this place as from any other
(Codex): told wrongly, they are off by as much. The old page takes a place the same way and has [여기가 맞습니다] too.

| | |
|---|---|
| the harm the rule is against | (the question under 0.3) a slip of the hand taken for the truck's place |
| what sees to it besides | the live scan stops the truck before what stands there; the place is drawn before [이동] |
| where the values come from | 0.5 m, 20 deg: the lead's, about what a person is off by. 0.3: no measurement, provisional. The right place of 22:19 has 0.48 |
| over it for a moment | the next look, every 2 to 3 s, may hold by itself |
| over it for good | one question, then taken |
| what it costs | one press |
| tests | `test_where_the_operator_says_it_is_...` (four offsets), `test_where_hardly_a_wall_fits_...`, the two pages' rules |

## The scans of 22:19

The first and the last stand's look, the place given 30 cm and 10 deg off it in eight ways each: 16 of 16 taken, each 0 cm and 0.0 deg from the place that
fits best there, 0.48 to 0.49 on the walls. By the map made five minutes later that place is 6 cm off.

The place drawn is of where the truck stood then: once it has moved (2 cm or 0.01 rad) it is drawn no more, nor is the question about it asked, and
the next stand's looks bring their own. At once means only where no other place of the map fits three quarters as well, as for a place taken without asking.

## A search the truck moves away from

What a look finds is thrown away when the truck moved since its scans. So the search of the whole map, which takes seconds, ends once the wheels have
driven 2 cm or begun anew; a turn that goes back is left for the look's end to judge. Such a look counts for nothing, and the next stand is looked
from at once, a goal's with all its tries.

## Why the truck does not take that place by itself

At 22:19 one place alone held, 0.48 to 0.50 of the look on the walls, 19 cm from where the encoders had carried the truck. Past 10 cm from there
the rule asks 0.6 of what is within 8 m to fit; it was 0.55. The encoders were out, by 25 cm. Between standing looks of 2026-12-28 to 30 they were
out by up to 42 cm after 6 to 25 m, and 54 of 55 ways lie within 10 cm + 4 cm for each metre, so that much was tried in place of the 10 cm.

Recorded looks with the encoders put out by 0 to 10 cm + 5 cm per metre, ways of 1 to 10 m; wrong: more than 10 cm or 2 deg off:

| scans | rule | right | wrong | asked | refused |
|---|---|---|---|---|---|
| as recorded (596) | 10 cm | 593 | 0 | 1 | 2 |
| as recorded (596) | with 4 cm per metre | 593 | 0 | 1 | 2 |
| one to three sectors of 30 to 80 deg moved by up to 4 m (1,192) | 10 cm | 717 | 23 | 0 | 452 |
| the same | with 4 cm per metre | 779 | 38 | 0 | 375 |

A second draw with three spoiled scans each, ways of 3 to 10 m: of 144 places taken by the longer distance alone 116 were right and 28 wrong, 10 to 16 cm
off. How well the walls within 8 m, within 5 m or anywhere fit does not tell them apart. Set where no wrong one is left on two of the days and read on the third, each let wrong ones of
2026-12-29 through (8 m: 9 of 16). So the rule stays at 10 cm, and such a place is drawn for a person at the first look instead of the third.

Not on the truck yet.

## Run to the end with the real programs (mock truck)

Console, `goto_drive.py` and the round tool, the pallet on the forks, boxes set down along the walls so that half of a look fits the
map, one bad wheel reading. What `page.js` sends for the button was sent: the lease, the place, the lease back. UBAI, `a17ecc116`.

| place lost | share of the look on the walls | drawn place off the truth | pressed at | presses | end |
|---|---|---|---|---|---|
| 0.5 m into the loaded drive | 53 % | 3 cm, 0.2 deg | 5.9 s | 1 | the same goal, set down, home |
| just after the lift | 31 % | 8 cm, 0.1 deg | 6.3 s | 1 | the same goal, set down, home |

Found on the way: lost just after the goal was set, the round tool kept the lease for the 135 s it waits for the way, and the person was
refused it for 127 s. `pallet_go.answer` now gives the lease back while the goto client has no place or is begun again, and keeps the
goal; the look ahead at the drop (`drop_ahead`) had the same wait and ended the stage after it. A person is waited for up to 300 s
(`PLACE_S`) once the drive is under way. No such wait was found in `pallet_put.py`, `insert_run.py`, `platform_scan.py` or `real_loop.py`.

| rule | `PLACE_S`: no place for 300 s ends the stage |
|---|---|
| danger it stops | none by itself: the truck stands. It ends a run nobody attends |
| what does so already | the 120 s (`WAIT_S`) it replaces while under way |
| ground for the value | none measured; the same as `WAY_S` |
| over for a moment | goes on by itself when the client finds its place |
| lasting | the stage ends, the truck stands, the pallet where it is |
| what it costs | nothing against before: longer than the old wait |
| tests | `test_no_answer_comes_from_a_client_that_is_lost_or_begun_again_...`, `test_a_loaded_truck_that_no_place_holds_for_...` |

Not tried on the real truck.
