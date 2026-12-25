# How far off a wall free ground begins: the scan's own speed (lead 2026-12-25)

A LiDAR turn takes 0.1 s and is placed at the pose of its first beam. The layer counts how far the truck may have gone
meanwhile, always at 0.34 m/s (1.7 times the operating speed), standing or not. That was the largest part of the 26 cm.

Now each scan carries its own: what the wheels read over the window the scan is placed by, with the encoders' error width
(`odom_entry`), or a speed commanded in it when that is more, 10 % over. The turning rate likewise, and never below what the steering
angle gives. Any reading missing in that window, or a
speed over the bound: the 0.34 m/s as before. It can only take away from the table, never add.

A flat wall 0.6 m beside the truck, the operating settings (a window of 0.176 s), calculated:

| truck | free ground begins, mean (most) | marks reach |
|---|---|---|
| before, always | 25.8 cm (28.2) | 17.3 cm |
| standing | 14.6 (17.0) | 12.3 |
| 0.06 m/s | 15.8 (18.2) | 12.3 |
| 0.20 m/s straight | 20.8 (23.2) | 17.3 |
| 0.20 m/s on a 3.3 m curve | 20.8 (23.2) | 17.3 |

**For the drive permission only.** The planner's marks and the ground it takes for seen (`OccupancyGrid`, `unseen`) keep the
table: a way planned standing is driven moving, and would be held by marks it had not counted. C's ways too (`c_raw`'s third part).
An older mark is taken away by a newer scan that saw the place empty, with that scan's own error, in both grids alike.

A replayed record keeps the table: its scans were not taken by the wheels of the run that replays it.

## How it is known that no mark gets too small

- A scan taken at some speed gives the same grid, cell for cell, as a table made for that speed.
- Beam after beam from a truck driving and turning, every place the wall was really hit stays marked, for nine wall places
  across a cell. Told that the truck stood, the same test loses the wall, so it can tell.
- The real layer's settings run in no recorded mission, so the pillar return on the ws1 mock is the check for them.
