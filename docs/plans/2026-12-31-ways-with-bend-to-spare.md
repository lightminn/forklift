# Ways over the map keep some of the bend for the tracker

2026-12-31. `survey/goto.py` (`bend_to_spare`), `tools/goto_drive.py`.

## What happened

Truck, 2026-12-30, 22:55: brought to an aisle's pallet it stood 12 cm to the left of the place and 2 deg short, and lining up took 92 s (97 s in
the run before, 11 cm). The way had been planned again from the truck's place: three strokes, all of it at the bend the steering surely reaches
(0.300 /m). It followed that way within 5 cm. At the last gear change it stood 5 cm to the right of it; from there the last arc of 1.44 m was at
the full bend already, and what the tracker had more than that was too little to come back within it.

In a simple model of the drive (the steering's play, slew and gain, four trucks from three starts) a way at 0.30 ended 0.4 to 46 cm off and the tracker gave
up 3 of 12; at 0.26 it ended 0.2 to 4.9 cm off and gave up none. 0.22 was no better and the ways longer; a straight last 0.3 or 0.5 m did nothing.

## The change

A leg's way is looked for as before. Where there is one, it is looked for once more with 0.87 of the bend (0.26 /m on this truck), for at most
two seconds, and that way is driven when it is much the same one: off in the same direction, no more gear changes, at most 15 % longer. Between walls the
usual search takes less room when it finds no way else; the second does not. So no place that was reached becomes "no way", and no way gets one more gear
change or comes nearer to a wall than the search asks. `~/hwday_looks/full_bend` turns it off. The report's `searches` name the bend of the way driven.

The day's 24 goals of 2026-12-30 planned again from the look before each, on the laptop:

| | all the bend | bend to spare |
|---|---|---|
| ways found | 18 | 18 |
| gear changes in all | 26 | 26 |
| length in all | 126.0 m | 129.4 m |
| ways of at most 0.262 /m | 0 | 15 |
| searching, a goal as a rule | 0.7 s | 1.4 s |
| the longest search | 6.0 s | 9.2 s |

(The other six were refused both ways alike: they are planned here without what the round's own tool gives beside the goal.)

The table is of the first form of the choice (gear changes alone). With the one above, 17 of the goals planned again: 12 found both ways, 16 gear changes both ways.

## Review (Codex q107: no P1, four P2, all taken)

- Between walls 2.10 m apart the second way came 1.5 cm off a wall where the first kept 8.8: the second search went on to take less room.
- In an open room, with the same one gear change, the second way was 11.0 m for 3.75 m and set off backwards: only gear changes were compared.
- Tests that count the searches of a leg failed, and a new one hung on how fast the machine is.

## Mock

To be filled: how far off it arrives, "no way", and the time, the same rounds with and without.
