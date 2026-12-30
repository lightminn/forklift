# The place is taken with less of the look on the walls, where the encoders and the map agree

2026-12-30. `tools/goto_drive.py` (`look_low`), `survey/standing_match.py` (`look(floor=)`).

## What happened

In the narrow aisle and on the way out of it the truck stood for want of its place, over and over: 100 of 118 looks of one session
were refused, most as `few_inliers` (less than 0.6 of the look within 5 cm of the map's walls). Taking the pallet out took 544 s,
278 s of them the carry.

The place was right all along. Matched again from the records, each of those looks comes to rest within 1 to 6 cm of where the truck
believed it was (16 cm in one session begun by hand). What was missing was the share: 0.44 to 0.59.

| where the misfit lies (a look with 0.52 to 0.61) | |
|---|---|
| walls up to 6 m off | 0.87 to 1.00 of the points fit |
| 8 m and more | 0.2 to 0.5 fit |
| one side (raised seats) | whole sectors meet something 0.8 to 1.0 m nearer, or 4 m farther, than the map |

So the near walls hold the truck and the far side of the room is not what the map has: another step of the seats is met. (That it is
the seats is what the shape of it says; nobody looked.)

## Why not a lower threshold for all looks

`min_inlier_fraction` 0.5 (put on the truck that evening) lets the aisle's looks pass and still refuses those at 0.44 to 0.49 on the way
to the platform. It also counts as rivals only places with 0.5: a place at 0.55 half a metre off was taken where the truth had 0.49
(below, one of 12 with the look spoiled on purpose).

## The rule

The ordinary look and the whole map are asked first, at 0.6 as ever. Only when neither is accepted, the look is asked once more round the
belief and round the encoders' own place, with `LOW_SHARE` = 0.4. It is taken when

- the truck was placed before, from one place, and nobody showed it another since; given up as lost, only while it still stands where it
  was then (5 cm of the wheels);
- it lies no farther than the encoders may be out by since the last look accepted **in full** (`low_from`), so one such place after
  the other cannot walk off;
- the belief and the match both lie within what the encoders may be out by since (0.15 m + 0.1 m per metre, at most 0.6 m);
- farther than 10 cm (`LOW_SHIFT_M`) from the encoders' place only where what is seen within 8 m lies on the walls as a whole look has to
  (0.6). In the looks whose far side alone had changed it was 0.8 to 1.0, and they moved the place by 6 cm at most; in one session begun by hand
  it was 0.52 to 0.65 with the place 10 to 17 cm off, and nobody knows where that truck stood;
- the matcher finds no second place there with 0.4 either, however much more the first has, and it settles as ever: not
  `degenerate`, not `not_converged`, from its starts to one place;
- no place of the whole map's search has 0.75 (`LOW_RIVAL`) of its share. A place the encoders cannot have come to does not count when
  the console drove the truck there, as `keep_place` has had it since 2026-12-23; pushed by hand, it counts, and a search that ran out of
  time then says nothing for it. A place the operator ruled out does not count.

It is an accepted look then: the path since it counts anew. The report says `place_kept` / `less_on_the_walls` with the share. No
new stop: what this refuses was refused before.

Leaving one wall out of the count was the other thought. It needs a rule for which wall is wrong, and a wrong place also has "one wall that
does not fit"; the encoders say the same thing without it.

## Counted on the records

Every look asked from places as far off as the encoders may be after 1 m and after 5 m, three each; right: within 10 cm and 2 deg of
the place the look settles at from the belief. "Spoiled": one to three sectors of 30 to 80 deg moved by -1 to +4 m.

| looks | asked | share asked for | right | wrong | refused |
|---|---|---|---|---|---|
| as recorded, 2026-12-30 (39) | 234 | 0.6 | 18 | 0 | 216 |
| as recorded, 2026-12-30 (39) | 234 | 0.5 | 95 | 0 | 139 |
| as recorded, 2026-12-30 (39) | 234 | 0.4 | 229 | 0 | 5 |
| spoiled, 2026-12-22, 29, 30 (48) | 288 | 0.6 | 127 | 0 | 161 |
| spoiled, 2026-12-22, 29, 30 (48) | 288 | 0.5 | 168 | 1 | 119 |
| spoiled, 2026-12-22, 29, 30 (48) | 288 | 0.4 | 208 | 0 | 80 |

## Review (Codex q105, 2026-12-30)

| | found | done |
|---|---|---|
| P1 | about the encoders' place a second place counted only with 0.75 of the first's share: the truck's own bay (0.402) was let go beside the next one's (0.560) | with 0.4 asked, any second place speaks against it |
| P1 | each such look was a new reference: 12, 23, 32 cm off from one stand, a screen moved on in between | bounded from the last look accepted in full as well |
| P2 | a map search that ran out of time counted as "no other place" | then only for a truck the console drove there |
| P2 | places the operator had ruled out still spoke against it | left out |
| P2 | after three refused looks the place was lost for good though the truck had not moved | asked while it still stands there |

Codex q106 on these: both P1s closed, and one more. In a bare room of 6 x 6 m with screens before three of its walls, 0.45 of the look fits 22 cm off the
encoders' place, one place alone, and a goal there was said reached with no leg driven (refused before the change). Taken: the rule of 10 cm and the near
walls above. Two P2s left as they are: rivals about the belief that the operator had ruled out still refuse a look with too little on the walls, and a goal
ended as lost stays ended though the place is found again (whoever asked asks again).

31 looks of two sessions of 2026-12-30 (each under 0.62 at its place, asked from the belief and the encoders' place both off): all 62 are taken at the
right place after these as before them. "Right" is where the matcher itself settles from the place believed on the truck, nobody measured it on the floor.
