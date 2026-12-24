# The way back beside a pillar

Lead 2026-12-25, after a mock of the operating run (13.5 m room, two jobs) stood 20 minutes at a pillar's corner on its
way back from the second job: the way was drawn 4 cm beside the pillar where the drive permission's marks reach 15-20 cm,
five ways round were asked in the whole mission and none after that, and the page said nothing.

## 1. A way is looked for at the permission's own clearance before none

A leg is planned 0.10 m off the marks and, with no way there, at 0. The permission keeps its margin and envelope
(0.05 + 0.01 m) off the same marks, so a way at 0 is drawn where the truck is then stopped. Between the two the leg is
now planned at the permission's clearance (`real_permit_clearance_m`, read from the layer's own settings; the real core
only). A blocked replan, which never fell to 0, gets this second try as well. Only a way that is found is taken; else
everything is as before, the way at 0 included. A search that ran out of time is not repeated. In a stop replan, which ends
the mission at its limit, this try has half of the time left; the other half stays for the way at 0.

From the stand of that mock, replayed off the truck with the real layer's settings:

| clearance | result | permission along the way |
|---|---|---|
| 0.10 m | no way | |
| 0.05-0.07 m | a way in 1.6-6 s, 14-18 m | passes to the end in 3 of 4 |
| 0 | a way of 9.2 m | stops it at the start |

## 2. The tries are one stand's

Five blocked replans were the mission's. They are counted anew once the truck is 0.30 m from where the first of them was
asked. After five at one stand it warns as before and goes on asking after 10 s, 20 s, then every 30 s, until a way is
found, the obstacle goes, or a person ends the run. A try that ran out of its ten seconds is followed, once a stand, by one
with sixty: the search above took up to 6 s on a laptop.

## 3. The page says why the truck stands

`blocked_wait` covered only the phases that end after a minute. The transport and the return are told too, without a
limit, with the number of ways looked for. The new page's card says it, and says as much for a covered LiDAR and while
another way is being computed.

## 4. Not here

- The marks' width (cell rounding 5 cm, the scan-motion part of a standing truck 5 cm): its own change.
- Short moves where no way is found at the stand, shared with the explorer (#1186).
