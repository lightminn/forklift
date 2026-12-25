# A search at a stand is not lost to a place that keeps changing (lead 2026-12-26)

A camera job's mock day with the computing slowed 4.5 times stood 175 s at a gear change on its second way home.

What the record shows: the wheels did not turn (the odometry did not move). The first search ran out of its time after
9.5 s. From then on the SLAM's applied place went between two values 31 mm apart, twelve times. The last search was asked
1.9 s before its answer was taken. An answer found with another place than the one now applied is thrown away and asked for
again. The record had no row for a search thrown away, so that it was these is read from the code and the changes, not from
a row. A standing truck ignores changes up to 30 mm / 0.5 deg; these were 1 mm more. The other five runs of that night had
one to three such changes each and none that came again and again. On the desk the real LiDAR's place scattered by 10 mm and
0.4 deg.

1. While a way is searched for at a stand, a change of place within 60 mm / 1 deg waits until the search is over
   (`SLAM_SEARCH_CORRECTION`); a larger one still asks again. What waited comes in with the next reply or as the truck
   starts, whichever is first.
2. The way is judged again before the truck starts, as after any change of place: the drive permission walks the first 3 m
   of the way ahead on the obstacle map with the new place and at its own clearance, and the stopping arc from where the
   truck stands. The rest is judged as it is driven. What it blocks is searched round in the order there is (the clearance
   asked for, the permission's, the near marks), and the way in hand is kept until another is found.
3. A carry's or a return's way that is thrown away for a change of place goes along with the next request. The worker looks at
   it from the new place, at the same clearances and marks, and searches only where it does not do or begins more than
   0.10 m / 2 deg off. So whatever else keeps changing the place, the second request is a look and not a search. The lead
   asked for this at the third; at the second it needs no count. An approach is searched anew.
4. The run's record has a `plan_job` row as each search is asked and as it ends: the times, the status, why it was thrown
   away, and `again` for a way looked at again.

Not changed: the stand's own 30 mm / 0.5 deg when nothing is searched for, the tracker's limits, the simulation's runs.
