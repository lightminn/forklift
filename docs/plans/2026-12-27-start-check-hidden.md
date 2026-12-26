# The place check at the start: what stands before a wall says nothing against the place

Asked by the lead (2026-12-27): a new box near the truck kept the start check under 80 % for good, and nobody could start.

**What it was.** After the place is found, the bridge asks that 80 % of the scan's points lie within 0.10 m of a wall of the map
(`start_check_fraction`). A point on something the map does not know counts as a miss, wherever the truck is. Two boxes near
the truck are enough.

**What it is.** The count is as before, and says yes at 80 %. Where it does not, a second one is taken: a point that ended before
the map's first wall along its own beam (by more than two cells) was cut short and is left out, never more than half of the
scan. At **93 %** of the rest the walls in sight fit, and something new hides the others. A point past a wall, or on a beam with
no wall on the map, stays a miss. With such a start (lead 2026-12-27):

- the place is known by more than its scans (a person picked it, or it is within 1 m and 20 degrees of where the truck was left
  last, `start_place.known`): it is taken;
- else the page says "새 물건이 벽을 가려 확실하지 않습니다" and asks as before whether the truck stands where the map shows it. One press
  (the declaration, whose seed is a person's word) and it is taken. Before, that press was refused too, and the run was over.

The hello carries `known`; the bridge's refusal carries `walls_hidden`, the state `start_walls_hidden`. The first shift check
(0.10 m, 3 degrees) holds under both.

**Why not by the scans alone.** Codex built a room whose new things made one end look like the other: a place 5 m off had 0.998 of
the walls in sight (0.64 by the old count). Not seen on the two real maps.

**Evidence.** Two real maps of 2026-12-22, scans of the truck's drives at their settled places, with 0, 2 or 4 made-up boxes
0.4 to 1.5 m from the laser. A wrong place is one the map-wide search offered more than 0.3 m or 10 degrees off, or a random
place settled by the scan match.

| boxes | right places passed, before | with the second count | wrong places passed, before | with it |
|---|---|---|---|---|
| 0 | 20 of 20 | 20 | 0 of 768 | 0 |
| 2 | 13 of 20 | 16 | 0 of 785 | 0 |
| 4 | 2 of 20 | 16 | 0 of 787 | 0 |

With the hidden points left out, three wrong places reached 0.89 to 0.90 (0.9 to 1.3 m along a wall, same heading) and the next
0.70: 0.90 to 0.96 pass none, 0.93 is the middle. The rights that still fail are scans with few points left on walls.

**Limits.** Two rooms, made-up boxes, no real scan with new boxes yet: the next truck day's start checks tell.
