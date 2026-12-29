# The insert steered by the camera: its side by the middle of the deck, the heading the map's

The switch `~/hwday_looks/insert_steer` stays off; turning it on on the truck is the user's to decide, with the table below.

## Why

Until now the switch steered by where the camera has the forks' tips and by the camera's own turn of the pallet. On the truck's seven
ways in of 2026-12-28 that turn was off by up to a degree and more, and which of the camera and the map had it right is not known. A degree
is 7 mm at the tips a quarter of a metre out and about 20 mm at the axle.

The middle of the deck, 14.75 cm behind the face, is read where it is whatever the turn. On those seven ways in, against the map: 0.7 to
1.4 mm from one read to the next, all of one way in 2.5 mm off (one sigma), 7 mm at most. The truck itself turned less than 0.13 degrees
after the face by its wheels and, in the two ways in recorded with it, its gyro.

## What it does now

- `pallet_align.DeckSide`: each read's middle of the deck, the axle put behind it along the map's heading and brought on by the wheels; the
  median of the last seven, none before three.
- `DeckLook.seen` gives that side and the map's heading. The insert's follower and `docking_end` take it as before.
- With the tips more than 20 cm in the deck is not read any more (the two ways in that went on: none for 4.1 s). The wheels carry the last
  place on over the last 7 cm.
- `DeckLook.newest`, by which a way in about to end at a leg is left (`2026-12-29-lines-up-again.md`), is as it was. With the switch on
  the insert is steered by the camera and is not left.

## When the reads stop: `docking_end`

Reads with the forks outside the pocket's margin end the insert at the fifth, or at the third if none comes for a second and they are
still outside by the last ones and the map's heading of now (Codex: a heading that came back was not asked). It asks the median of the
last seven, so with seven had four of them have to be wrong; with the first three wrong it begins too. One or two and then none: it goes
on. Tested each way (`test_the_camera_outside_and_then_silent`). Only an insert that follows the SLAM is judged by it; the operating
mode's holds the SLAM's correction.

## Review (Codex, one round)

P2: the above. P2: `newest`'s side was not asserted any more: it is. Signs, frames and the switch off: nothing found.

## Results

Twelve scenes a set (a pallet turned 30 degrees to either side, one 20 cm aside; seeds 3-6), with the errors of the truck's records; the mock
is easier than the truck. Every run of every set complete, nobody called, no leg touched. The room is the least a blade had to a leg on the
way in and out again.

| set | room, least / middle (mm) |
|---|---|
| neither | 16.1 / 31.1 |
| back and lined up again (`goes_in_aside`) | 16.7 / 38.6 |
| this | 28.9 / 39.5 |
| both | 30.9 / 37.5 |
| the gyro's heading | 8.9 / 36.7 |
| the gyro's heading, and lined up again (as on main) | 26.2 / 36.2 |
| all three | 35.7 / 38.9 |
| all three, the camera 5 mm to one side of the forks | 31.1 / 37.4 |
| all three, 5 mm to the other | 30.9 / 39.1 |

The camera aside by 5 mm in every way in is supposed: the records cannot tell it. The switch stays off until the user says otherwise.
