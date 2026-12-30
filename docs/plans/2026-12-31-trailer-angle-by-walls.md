# A trailer's pallet is driven to along its walls

2026-12-31. `survey/goto.py` (`along_walls`), `live/goto_session.py` (`beside`), `tools/goto_drive.py` (`snap_for`), `tools/hwday/pallet_go.py`.

## What happened

Mock, 2026-12-31: a pallet in a trailer marked 3 deg off. The way ends on the marked line, up to 2.8 m before the pallet; there, at the
trailer's door, that line is 15 cm to the side and about 7 cm are free. The truck went forward to the same spot eleven times, for 6 to 8 minutes.

A mark is that much off on the truck too. Of nine goals of 2026-12-29 and 30 whose records hold both the marked angle and the first one the camera read,
five differ by 2.1 to 4.4 deg, four by 0.2 to 1.3 (one reading each, itself good to 1-7 deg; the map's heading carries the LiDAR's 1.2 deg of those days).

## The change

- The client reads the heading of the side walls from its own map: the longest line of marks near where each wall is said to be (`--beside`), within
  7 deg of the mark, 1 m long at least. One wall is enough; two that differ by more than 1.5 deg say nothing. A shelf before the wall and the wall are
  read as two parallel lines, not as one slanted one.
- Within 5 deg of the mark the goal is turned to it about the middle of the pallet's face. Farther off, or with no wall, the mark is used as it is.
- Only for want of room: where the straight way in as marked keeps 10 cm or more to the marks of the map and to the walls where they were said to stand (what
  the usual ways keep), or turning gives it no more, the mark stays. A pallet beside the trailer's middle line, marked 3 deg off toward it, comes in with more room than one marked straight.
- Where the turned place has no way, the marked one is looked for in the last quarter of the time.
- Only the drive to the front of a pallet to be picked, not the way home and not the put. The forks go in by the camera's angle as before, so a pallet that stands crooked to the wall is still taken as it stands.
- The page says how far it was turned, from half a degree on. Nothing stops and nothing is asked.
- `~/hwday_looks/marked_angle` turns it off.

Made-up walls, one to three rows of marks, 1 cm of scatter, 540 cases: 0.05 deg off as a rule, 0.9 at most, none without an answer. On the truck's map of
2026-12-30 the aisle's two short walls are found from marks of -69 to -63 deg, all giving -64.6 to -65.0; as marked the way in has 11 to 17 cm there, so it
is not turned. The place by the platform has no wall within 1.2 m. 10 to 16 ms on the laptop.

## Mock

Marks 3 deg and 3 cm off, the same 34 rounds; `94d3351d1` decides in each of them as the last commit does: marked to the right it turns, to the left it stays.

| | Before (main) | Turned always | Turned for want of room |
|---|---|---|---|
| Finished, of 34 | 27 | 28 | 31 |
| Passed, of 34 | 25 | 26 | 29 |
| Out of the trailer, finished of 12 | 9 | 9 | 12 |
| Longest of those 12 | 462 s, not finished | 508 s, not finished | 214 s |
| Touched | 0 | 0 | 0 |

Another 32: marks without error, trailers of 1.15 to 1.45 m, and one side wall only. 30 finished and passed, none touched; the twelve with one wall took 148 to 178 s. The same
twelve with the switch `marked_angle` there (off, as before): 9 finished, two stood at the door for 442 and 450 s, the third did not know its place on the way with the load.

Not helped, and not touched by this: rounds that put INTO a trailer, five failures of 34 and two of 32, the two with marks without error. The pallet stands beside its
neighbour's place there, 7 to 12 cm from the wall to the truck when all is straight. In the three looked at the bridge's permit holds the truck beside the wall, on the
way out or in, and every new try is held at the same place. Two things use up the room: the pallet sits up to 2.8 deg crooked on the forks after a pick marked 3 deg off
and the truck goes in at that angle, and the wheels' frame, in which the permit keeps what was seen, moves by 2 to 3 cm in a round. Next.

## Review (Codex q108: one P1, three P2, all taken)

- The way home after a put in the trailer was turned too: it went onto the middle line of the pallet put down, 1.2 m from the place asked for. The walls now go with
  a pick's goal only, and a goal beside the middle line keeps its distance from it.
- A shelf 10 cm before the wall and the wall behind it were read as one wall slanted by 3 deg.
- A place moved by the map was judged by the marked angle, 0.51 m aside for 0.36, and the round ended before it began. It is judged by the turned goal now.
- In the mock with one wall the other was gone from the room as well. Taking it from the map alone left the truck without its place (`not_localized`), so the room
  has one wall again, and a goto of over 200 s fails the round.

Again on the rule of the room (q109: one P1, two P2, all taken):

- A wall the map has not was no want of room: a goal that touched it stayed as marked. The walls now count where the operator said them.
- 30 cm past the spot was looked at too, where the truck does not come: one mark there turned the answer round.
- The limits, 10 cm and 1 cm more, were in no test.
