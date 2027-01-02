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

## The bar

Counted in 120 changed rooms (120 to 239), 60 places each, asked from as far off as the encoders may be after 1 m and after 4 m; wrong: more than 10 cm
or 2 deg from the truth (the truth on the bent map).

| refused as `degenerate`, share on the walls | looks | wrong | farthest off |
|---|---|---|---|
| 0.8 and more | 43 | 0 | 7 cm |
| 0.7 to 0.8 | 135 | 0 | 10 cm |
| under 0.7 | 109 | 4 | 63 cm |

Of 13916 looks accepted in full none was wrong. The truck's own room had 0.61 to 0.66 at the places beside the true one (2026-12-22). So
`KEPT_SHARE` is 0.7. Everything else `keep_place` asks stays: one place known before, the fit within what the encoders may be out by, the whole map
asked first. It is no new reference, as before.

## Review (Codex q139)

| | found | done |
|---|---|---|
| P1 | a place clearly better, nearer than the encoders' bound and weakly held too, was let go beside the belief's with 0.73 | the better one is kept. In the count it was there in 1 of the 135 (6 cm on) and in 3 of the 109, the one 63 cm out among them |
| P2 | `look_low` and then `keep_place`, both moving the same way: 21 cm from the last full look where 15 are allowed | left: as before this change; the next full look sets it right, and a refusal here would stand the truck |
| P2 | the round's own way is cleared of some of the things that came | said above |
