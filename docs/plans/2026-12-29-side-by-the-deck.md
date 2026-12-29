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

Reads with the forks outside the pocket's margin end the insert at the fifth, or at the third if none comes for a second. It stays: a
median of seven has to have four wrong reads for it, the forks would have to stand 4.5 cm beside the middle, and the truck stands from the
first of them, so nothing it would do by itself could bring them in again. One or two and then none: it goes on. Tested both ways
(`test_the_camera_outside_and_then_silent`).

## Results

Pending: `w_side` and `w_both` against `w_off` and `w_on`, twelve scenes, and with the camera 5 mm aside of the forks in every way in
(supposed: the records cannot tell it).
