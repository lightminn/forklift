# The place check at the start: what stands before a wall says nothing against the place

Asked by the lead (2026-12-27): a new box near the truck kept the start check under 80 % for good, and nobody could start.

**What it was.** After the place is found, the bridge asks that 80 % of the scan's points lie within 0.10 m of a wall of the map
(`start_check_fraction`). A point on something the map does not know counts as a miss, wherever the truck is. Two boxes near
the truck are enough.

**What it is.** A point that ended before the map's first wall along its own beam (by more than two cells) was cut short: it
is left out of the count, never more than half of the scan. That share says yes at **93 %**; under it the count is as before
(80 %). A point past a wall, or on a beam with no wall on the map, stays a miss. Where neither says yes the page shows the
candidates and the person picks, as before. The first shift check (0.10 m, 3 degrees) is unchanged.

**Evidence.** Two real maps of 2026-12-22, scans of the truck's drives at their settled places, with 0, 2 or 4 made-up boxes
0.4 to 1.5 m from the laser. A wrong place is one the map-wide search offered more than 0.3 m or 10 degrees off, or a random
place settled by the scan match.

| boxes | right places passed, before | now | wrong places passed, before | now |
|---|---|---|---|---|
| 0 | 20 of 20 | 20 | 0 of 768 | 0 |
| 2 | 13 of 20 | 16 | 0 of 785 | 0 |
| 4 | 2 of 20 | 16 | 0 of 787 | 0 |

With the hidden points left out, three wrong places reached 0.89 to 0.90 (0.9 to 1.3 m along a wall, same heading) and the next
0.70: 0.90 to 0.96 pass none, 0.93 is the middle. The rights that still fail are scans with few points left on walls.

**Limits.** Two rooms, made-up boxes, no real scan with new boxes yet: the next truck day's start checks tell (the candidates'
page stays for the ones that fail).
