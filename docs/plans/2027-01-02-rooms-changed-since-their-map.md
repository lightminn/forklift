# Rounds in rooms changed since their map was made, and the bar for a place weakly held

2027-01-02. `tests/integration/test_round_on_surveyed_map_hil.py`, `tools/goto_drive.py` (`KEPT_SHARE`).

## The mock's rooms were too clean

The mock's map was drawn from the room itself. On the truck a map comes from a survey, and the room goes on changing. Ninety standing
looks of 2026-12-29 and 30, each laid on the map it was driven on (reckoned on ws1; numbers only, no map here):

| | truck | mock until now |
|---|---|---|
| points within 5 cm of the map's walls | 0.71 to 0.94 a session | 1.0 |
| beams that met something the map has not, in floor it has as free | up to 0.12 | 0 |
| such things a look | up to 9, half of them under 0.2 to 0.4 m wide | 0 |
| points more than 8 m off within 5 cm | 0.55 to 0.87 | 1.0 |

So two rounds are added for each mixed room. `as_mapped`: the map is counted from the scans of a survey driven on paper, blurred as the
truck's own matches are. `changed`: besides, four to nine things came since, less what stands in the round's own way (three are left at the least), and up to two went, and the map is bent a little as a whole (`BENT`).
The mock is then at 0.75 to 0.84 within 5 cm, and 0.57 to 0.71 past 8 m.

## What it showed

| rooms 120 to 179, bundle 892d6ec41 | done | touched | median | longest |
|---|---|---|---|---|
| drawn map | 59 of 60 | 0 | 175 s | 271 s (of those done) |
| `as_mapped` | 60 of 60 | 0 | 170 s | 243 s |
| `changed` | 59 of 60 | 0 | 180 s | 715 s |

The one not done stood before the pallet at the right place for five minutes, then a person was called. Its look was refused as `degenerate`
(the room held it in one direction with 37 to 41 where 50 is asked), with 0.73 of it on the walls. `keep_place` keeps the encoders'
place in just this case, but asked for 0.8.

Run again with the bar below for `degenerate` alone, rooms 120 to 239: 116 of 120 done, 0 touched. Two of the four stood for want of their place as well,
one of them refused as `wide_cycle` (the match going to and fro between two poses) with 0.76 on the walls. The other had 0.65 and `large_residual`, once in all.
Two were held twice by a thing on the map (docs/plans/2027-01-02-held-twice-by-what-the-map-has.md).

## The bar

Counted in 120 changed rooms (120 to 239), 300 places each, asked from as far off as the encoders may be after 1 m and after 4 m (the belief within 0.8 of the
bound in place and 0.6 in heading); wrong: more than 10 cm or 2 deg from the truth (the truth on the bent map). Of 72000 looks those refused, and come to rest
within the encoders' reach:

| refused as | share on the walls | looks | wrong | farthest off |
|---|---|---|---|---|
| `degenerate` | 0.7 and more | 719 | 3 | 12 cm |
| `wide_cycle` | 0.7 and more | 152 | 0 | 6 cm |
| `not_converged` | 0.7 and more | 34 | 0 | 5 cm |
| `not_unique` | 0.7 and more | 25 | 0 | 3 cm |
| `degenerate` | 0.6 to 0.7 | 519 | 11 | 63 cm |
| `few_inliers` | 0.5 to 0.6 | 442 | 45 | 85 cm |

In a smaller count before it (14400 looks) none of the 13916 accepted in full was wrong. The truck's own room had 0.61 to 0.66 at the places beside the
true one (2026-12-22). So `KEPT_SHARE` is 0.7 (0.8 before), and the four reasons that say how the match settled, not how much lies on the walls, are
one (`UNSURE`). Everything else `keep_place` asks stays: one place known before, the fit within what the encoders may be out by, the whole map asked first. It is
no new reference, as before.

## Review (Codex q139)

| | found | done |
|---|---|---|
| P1 | a place clearly better, nearer than the encoders' bound and weakly held too, was let go beside the belief's with 0.73 | the better one is kept. The place 63 cm out was such a one |
| P2 | `look_low` and then `keep_place`, both moving the same way: 21 cm from the last full look where 15 are allowed | left: as before this change; the next full look sets it right, and a refusal here would stand the truck |
| P2 | the round's own way is cleared of some of the things that came | said above |

Second look (Codex q140):

| | found | done |
|---|---|---|
| P1 | a place the operator had ruled out could be kept as the belief's own | left out of the places compared |
| P1 | a better place come to from the encoders' place alone was still let go | every place the look was asked from is compared |
| P2 | the page said "few walls in view" for all four reasons, and when the better place was taken | it says the place is near where the wheels came to, not quite on the walls |

## The place drawn for a person

Found on the way, in a scene that had passed before (`test_a_loaded_truck_that_no_place_holds_for_goes_on_once_a_person_says_it_is_there`): the wheels' place
lost and half of the walls hidden, the page asked whether the truck stood 8 m off and turned round, 0.38 of the look on the walls. Where it had last been seen
held 0.50, but that answer was left out of those compared, as was the one from the encoders' place. Which of them was drawn hung on what the map's search came to. Every
place the look was asked from is compared now.

Run again eight times each, one of the eight lost 0.5 m into the drive still drew a place 5.7 m off: 0.342 of the look on the walls there, 0.337 where the truck
was. Of places about as good (`SHOWN_AS_GOOD`, 0.9 of the best, the rule between the operator's places already) the one nearest to where the truck was last taken to
be is drawn.

## Last round of checks (mock)

| | done | touched | median | longest |
|---|---|---|---|---|
| `changed`, rooms 120 to 239 | 118 of 120 | 0 | 179 s | 498 s |

None stood for want of its place (122, 125 and 153 had). The two others were held again and again on the way home by a thing on the map and by one that was not.
