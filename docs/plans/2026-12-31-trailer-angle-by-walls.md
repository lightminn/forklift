# A trailer's pallet is driven to along its walls

2026-12-31. `survey/goto.py` (`along_walls`), `live/goto_session.py` (`beside`), `tools/goto_drive.py` (`snap_for`), `tools/hwday/pallet_go.py`.

## What happened

Mock, 2026-12-31: a pallet in a trailer marked 3 deg off. The way ends on the marked line, up to 2.8 m before the pallet; there, at the
trailer's door, that line is 15 cm to the side and about 7 cm are free. The truck went forward to the same spot eleven times, for 6 to 8 minutes.

A mark is that much off on the truck too. Of nine goals of 2026-12-29 and 30 whose records hold both the marked angle and the first one the camera read,
five differ by 2.1 to 4.4 deg, four by 0.2 to 1.3 (one reading each, itself good to 1-7 deg; the map's heading carries the LiDAR's 1.2 deg of those days).

## The change

- The client reads the heading of the side walls from its own map: the longest line of marks near where each wall is said to be (`--beside`), within
  7 deg of the mark, 1 m long at least. One wall is enough; two that differ by more than 1.5 deg say nothing.
- Within 5 deg of the mark the goal is turned to it about the middle of the pallet's face. Farther off, or with no wall, the mark is used as it is.
- Only the drive to the front. The forks go in by the camera's angle as before, so a pallet that stands crooked to the wall is still taken as it stands.
- The page says how far it was turned, from half a degree on. Nothing stops and nothing is asked.
- `~/hwday_looks/marked_angle` turns it off.

Made-up walls, one to three rows of marks, 1 cm of scatter, 540 cases: 0.05 deg off as a rule, 0.9 at most, none without an answer. On the map of 2026-12-30 no
wall stands within 1.2 m of the pallet that was marked, and the mark stays. 10 to 16 ms on the laptop.
