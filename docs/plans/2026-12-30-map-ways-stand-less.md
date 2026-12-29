# The ways over the map stand less (2026-12-30)

Goal (user, through the lead): a round of the pallet under 100 s. Second of three steps: the ways over the map. First the
standing before and after each, the speed in a PR of its own.

## What the truck did (2026-12-29, 21:51 to 22:20, twelve goals)

| part | s | why |
|---|---|---|
| before a goal | 0.7 | half a second of standing begun anew though the truck stood since long, then three new scans |
| before three of twelve goals | 3.3 to 4.5 more | the whole map asked again after 1 m rolled "without a match", though the matches on the way had gone on |
| at the end of a goal | 2.2 to 3.9 | of it 1.3 to 3.2 s for the search for a rival about the place the encoders alone give, at 85 starts |

The same scans matched about the followed place alone take 0.1 to 0.4 s.

## The change

- A stand counts from when it began, not from when a look asks for it. The look takes the newest scans of the stand that no
  look before it took; scans from before the stand never count. Wheels turned by 3 mm begin another stand, as does half a
  second with no new state; scans more than a second older than the newest state are not taken (the LiDAR was away): new
  ones are waited for, up to 3 s as before.
- The quick match about the followed place, which a goal's first look has used since 2026-12-25, is also the first one asked
  on arriving. All its conditions stay (found by the whole map before, no rival, no doubt, the match within the encoders'
  bound). What it refuses is searched for as before, with the same scans. It now also looks from the bound about the encoders'
  place, at 10 starts where the long search takes 85.
- "Rolled 1 m without a match" counts from the last match, on the way or standing, not from the last standing one alone. A look
  because the truck may have been moved by somebody is as before.

`~/hwday_looks/long_stands` puts all three back, read at every look.

No stopping rule is added or tightened.

## A room that repeats itself (Codex, one round, 2026-12-30)

As first written the quick match asked about the followed place alone. In a room repeating every 0.70 m, the truth 0.545 m from
the encoders' place and 0.554 m from the followed one (the bound 0.55 m), it took the next repeat as the only place: the truck
would have arrived 0.55 m off. Hence the ten starts about the encoders' place. In 64 constructed cases of two repeating rooms
(the encoders 0.53 to 1.0 m, the followed place 1 or 10 cm beside them) it took none that the long search refuses, in a third
of its time.

## What the encoders' search would have said on the truck

Thirteen legs with matches on the way (2026-12-28 and 29): the matches stood 0.5 to 6 cm off the encoders after up to 3.4 m
(25 to 29 cm after 13 to 15 m, where the bound sends it to the wide search). It never found a rival, and the end look moved the
belief by 2 cm at most.

## Results (the mock is easier than the truck)

(to fill)
