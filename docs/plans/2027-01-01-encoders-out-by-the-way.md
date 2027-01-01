# The encoders may be out by more the farther they carried the truck

2027-01-01. `tools/goto_drive.py` (`look_low`, `LOW_SHIFT_PER_M`). Loosens one rule of `2026-12-30-place-with-less-in-view.md`; adds no stop.

## What happened

2026-12-30 22:19: a goal ended as lost after 6.3 m, and the truck stood there four minutes, a look every 3 s, all refused. Played
through the code of 2027-01-01 (`f656457b4`) they are refused still. 0.48 to 0.50 of each look lies on the walls, at one place alone, and
that place is 19 cm from where the encoders carried the truck to since the last full look. Past 10 cm the rule asks 0.6 of what is seen
within 8 m to lie on the walls; here it is 0.55.

The map made five minutes later, which has the room as it then was, holds the same looks with 0.88 to 0.89. By it:

| from the session's first stand to the last | off the later map |
|---|---|
| the place refused | 6 cm |
| the encoders' place | 25 cm |

So the match was right and the encoders were out.

## How far they are out

Between two standing looks accepted in full (0.6 and more), 2026-12-28 to 30, ways of 0.5 m and more (55):

| way | ways | off, median | 95 % | largest |
|---|---|---|---|---|
| 0.5 to 1.5 m | 17 | 3 cm | 10 cm | 29 cm (turned 32 deg off as well: once) |
| 1.5 to 3 m | 14 | 2 cm | 4 cm | 5 cm |
| 3 to 6 m | 10 | 3 cm | 4 cm | 4 cm |
| over 6 m (to 25 m) | 14 | 30 cm | 39 cm | 42 cm |

Past the 10 cm that are allowed anyway, the long ways need up to 3.8 cm for each metre. Within 10 cm + 4 cm for each metre: all but the one
turned 32 deg. Every way over 6 m had turned by 80 deg or more in all, none of the shorter ones did; whether it is the turning or the length cannot be
told apart here.

## The rule

A look with 0.4 to 0.6 on the walls may lie 10 cm + 4 cm per metre from the encoders' place before the near walls have to hold it as a full
look does. The metres count from the last look or match taken in full, standing or on the way (`live_from`), and from that place; a client
started again on the same console is given both (`keep_here`, `resume_here`; Codex). At 22:19 the last match was at 1.8 m, so 4.5 m. All else is as it was: one place alone in the
matcher and on the whole map, within what the encoders may be out by at all (0.15 m + 0.1 m per metre, at most 0.6 m), the way bounded from the last
full look.

The case the 10 cm were made for (Codex q106: a bare room with screens, 22 cm off after 0.9 m) has 14 cm now, and is refused still.

| | |
|---|---|
| the harm the rule is against | a goal said reached, or driven on from, a place the truck is not at |
| what sees to it besides | the one-place search, the whole map's search, the bound on the encoders; on the way the next match |
| where the value comes from | the table above; 55 ways of one truck in two rooms |
| over it for a moment | the next look from the same stand, 3 at each stand of a goal |
| over it for good | refused as before: the goal ends as lost, a look every 2 s after |
| what it costs | 2026-12-30 22:19: four minutes, until the session was ended |
| tests | `test_the_encoders_may_be_out_by_more_the_farther_they_carried_it` (six cases), `test_where_the_near_walls_do_not_hold_it_...` |

