# A search at a stand is not lost to a place that keeps changing (lead 2026-12-26)

A camera job's mock day with the computing slowed 4.5 times stood 175 s at a gear change on its second way home.

What the record shows: the wheels did not turn (the odometry did not move). The first search ran out of its time after
9.5 s. From then on the SLAM's applied place went between two values 31 mm apart, twelve times. The last search was asked
1.9 s before its answer was taken. An answer found with another place than the one now applied is thrown away and asked for
again. The record had no row for a search thrown away, so that it was these is read from the code and the changes, not from
a row. A standing truck ignores changes up to 30 mm / 0.5 deg; these were 1 mm more. The other five runs of that night had
one to three such changes each and none that came again and again. On the desk the real LiDAR's place scattered by 10 mm and
0.4 deg.

1. A carry's or a return's way that is thrown away for a change of place goes along with the next request. The worker looks
   at it from the new place, on the new obstacle map, at the clearances and marks the search itself would use, and searches
   only where it does not do. So whatever keeps changing the place, the second request is a look and not a search. The lead
   asked for this at the third request; at the second it needs no count.
2. It is searched anew where the way begins more than 0.10 m / 2 deg off, or where less than 0.50 m is left of its first
   stretch in one gear: there is no room to come back onto it, or the truck is past it already.
3. A first plan whose place changed is made again however often that happens. Two such changes ended the job at its start
   (`prepare:correction`). No run showed it. The simulation keeps its count.
4. The run's record has a `plan_job` row as each search is asked and as it ends: the times, the status, why it was thrown
   away, and `again` for a way looked at again.

Once a way is taken, nothing new is needed for a place that changes before the truck starts. The drive permission walks the
first 3 m of the way on the obstacle map at its own clearance, and the stopping arc from where the truck stands, before any
wheel turns; the rest as it is driven. What it blocks is searched round in the order there is, and the way in hand is kept
until another is found.

An approach is searched anew as before. Not changed: the stand's 30 mm / 0.5 deg, the tracker's limits.

Review (Codex, one round, on a first version that let a standing truck ignore changes up to 60 mm while it searched). Both
findings taken in: that width let a way home be taken whose end the truck had already passed (it stopped 43 mm off instead
of backing up to it), so the width was taken out again and rule 2 has its second half; and the rows were told twice over the
adoption of a first plan.
