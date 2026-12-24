# A hit is marked around its own point

The real truck's obstacle map marks, for each LiDAR hit, every cell the thing hit may lie in: a disk as wide as the hit's
error (odometry since the scan, the truck's motion in the scan, the range error; about 0.11 m at 0.9 m). The disk was drawn
around **any point of the hit's 5 cm cell**, so a mark reached up to one cell further than the error allows. The hit's own
point is known. On the real layer (`exact_marks`) the disk is drawn around it.

No protection goes: every cell whose square comes within the error of the hit is still marked, and the permission keeps its
own margin (0.05 m) and envelope (0.01 m) off the marks as before. The simulation's layers keep the old drawing, on which
their records were judged.

At the stand of 2026-12-25 beside a pillar (scans simulated off the truck, the real layer's settings):

| marks | how far beyond the pillar's face | a way back 0.10 m off the marks |
|---|---|---|
| before | 0.20 m | none |
| now | 0.15 m | found, 14.2 m, the permission passes it to the end |

The time of one map is the same (235-254 ms both, a laptop).

What is left of the 0.15 m: odometry 0.026, the truck's motion during a scan at the run's speed cap 0.026, the range
error 0.02, the heading error 0.036 at 0.9 m, and the part of a cell touched. The motion term counts for a truck at rest too;
it is left so, as the speed at each beam is not carried with the scan.
