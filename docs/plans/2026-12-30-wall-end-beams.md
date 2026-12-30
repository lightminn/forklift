# The ground beside the end of a wall in sight

Lead 2026-12-30: "원인을 고치는 쪽으로 해 주세요. '작은 조각은 지나간다'는 규칙은 만들지 않습니다."

## What happened (mock, `start_by_a_wall`)

The truck starts 0.30 m beside a wall that ends near its left fork tip. In four runs (seeds 72, 74 twice, 76) it stood about 25 minutes
until the scene's time was over, held by 1 to 10 cells never seen free at the left fork tip (map x 0.80-1.00, y 0.25-0.40).

- The beams just past the wall's end come back from nothing (18.6 and 19.5 degrees at the stand reproduced).
- A beam without a value is cleared for 2 m where the registered map has nothing that near (2026-12-24, 2026-12-28).
- The map's wall is a cell or two longer than the wall: its cells, one more cell of growth, and how far off the truck's place is. So the map
  "has a wall" at 1.8-1.9 m on those beams, and they stayed shut, while the beam next to them (20.4 degrees) came back from that very wall at 1.90 m.
- With the free space shrunk by the error of the place, the wedge they leave covers the fork tip's cells. Standing, nothing changes.

## The change

`MapView.beside_seen`, asked in `RealLayer._open_far` for the beams the map would shut: where everything mapped nearer than the 2 m lies
within `END_M` = 0.20 m of a return of the same scan, the beam went past the edge of a thing in sight. It is cleared up to 0.1 m
short of the first mapped cell on it, not through it. The rest is as before: a sector side that is covered stays shut, and a mapped thing nothing comes back from shuts its beams.
The map is asked by whole degrees first and then by each beam: a beam whose degree meets something mapped and which itself only brushes
past it stays shut.

No cell is passed unseen, and no distance to people or things is smaller.

## Why 0.20 m

A cell and its growth, 0.10 m, and the error of the truck's place, 0.075 m. Against the truck's records of 2026-12-28 and 12-29
(13 runs, every fifth scan; the registered map is not on the laptop, so the "map" of a run is the cells hit at least 10 times in at
least two of the others): 1621 beams without a value were shut by something mapped. How far that thing was from the nearest return:

| m | <= 0.10 | 0.10-0.20 | 0.20-0.25 | 0.25-0.30 | 0.30-0.40 | 0.40-0.50 | 0.50-0.75 | 0.75-1.0 | 1.0-2.0 |
|---|---|---|---|---|---|---|---|---|---|
| beams | 7 | 8 | 6 | 2 | 4 | 44 | 239 | 33 | 1278 |

Edges are the group up to about 0.3 m (23 beams, 15 of them within 0.20 m); things that do not answer begin at 0.4 m, with 4 beams in
between. 0.20 is taken narrow, inside the first group: 8 of its 23 stay shut.

## Before and after

| | before | after |
|---|---|---|
| Poses beside the wall (laptop, 123) held within 0.4 m | 8 | 0 |
| Truck's sampled scans in which a beam opens | 0 | 7 (15 beams), in 2 of 13 runs |

On the truck, those places and the 8 scans either side of each (95 scans): 71 and 34 different cells become free, in the two
runs, all before the truck at x -3.15 to -2.30, y 0.00 to 0.50 (map, m).

**Did something stand there?** 60 and 34 of them were hit in some scan of some run of the two days. So each scan of the 13 runs was asked
of each cell whether its beam that way ended in it or went past it and came back from farther off (`p`):

| | 71 cells (14:46) | 34 cells (16:07) |
|---|---|---|
| Cells never gone past in some run | 0 in each of the 13 runs | 0 in each of the 13 runs |
| Beams that ended in the cells / went past them, every third scan of the other runs | 2,504 / 1.93 million | 1,394 / 0.76 million |
| Freed at a scan, the cell's last answer before it and first after it both "gone past" | 100 of 100 | 47 of 47 |
| ... how long before / after, median (longest), s | 0.3 (1.7) / 0.5 (7.3) | 0.1 (16.1) / 0.2 (4.4) |

Nothing that always stands there was cleared: what was hit there at other times comes and goes. The 12 cells of one scan (14:46) hit
in two scans 2.8 s later had been gone past in between: that thing came in later. There are no camera frames of that run.

These counts stand on cells of other runs in place of the registered map, which is only on the truck
(`/home/zetin/map_bundles/261224-1_s1b2`, map id ce7fada7182c...). They are to be made again with it once the truck is on.

## Things that do not answer (lead's question)

`tests/unit/live/test_map_view.py`:

- a glass door in the wall's line, and something black at the wall's end, both on the map: their own cells and what is past them are not cleared.
- a black post 10 cm wide wholly within the 0.20 m: cleared as far as the post, not it. (The first version cleared 2 m through it.)
- a person's leg beside the wall, not on the map: one beam of it that comes back marks it. If nothing comes back, its cells are cleared,
  as in any direction the map has nothing in since 2026-12-24. The change adds these few beams to that: what is not on the map and
  sends nothing back cannot be told from open floor by this LiDAR.

## What the page says

`blocked_wait` had said "앞을 아직 보지 못해 기다리는 중 N s". It now names the side the held cells lie on: "라이다에 왼쪽 앞이 안 보여
기다리는 중 N s · 보이면 이어서 갑니다"; for something in the way, "오른쪽 앞이 막혀 ...". A stop whose cells are not named says
"가는 길이 막혀 ..." and no side.

## Review (Codex, once, 2026-12-30)

Three findings, all taken, each with a test that failed before:

1. P1: a beam whose degree meets something mapped and which itself meets nothing was cleared the full 2 m; behind a glass pane this freed
   two of the pane's own cells. It now stays shut. On the truck's 16:07 run this took the freed cell-scans from 284 to 47; the 8 poses
   beside the wall still start.
2. P2: the side on the page came only from the limit's own answer. The core's stand for a path that stays occupied had none and the page
   said "ahead" with the thing behind on the right. The core now names the places of every stop it makes.
3. P2: those places are of the map in use, the truck's pose was of the newest correction. Both are now of the map in use.

Not taken: cost per scan (0.05 ms at a wall's end, 1.5 ms ringed by a thick wall, measured on the laptop); the rules it lists that end or
stall a run after a short disturbance are older than this change and are kept on the list.

## Mock results

Run on one tree holding this change and the three others of the same day (slow wheels, the way home by a wall, the late board), against
main before them. The two differ by all four, and by the mock's wheels having been fitted to the truck in between (#1383): the numbers say
the four together do no harm, not what this one alone gives.

| scenes | before: passed / rounds finished / median time | with the four |
|---|---|---|
| 45 scenes, seed 71 | 36/45, 38 of 47, 248 s | 41/45, 43 of 47, 193 s |
| 45 scenes, seed 72 | 21/45, 22 of 46, 229 s | 40/45, 42 of 47, 188 s |
| 45 scenes, seed 73 | -- | 41/45, 43 of 47, 189 s |
| 12 homes and drops by a wall, turned at the wall's end (h3o) | -- | 12/12, 12 of 12, 226 s |
| the same 12 on the last tree (h4o) | -- | 12/12, 12 of 12, 212 s |

The replay gate (ws1 37660, 29 recorded runs) is 29/29 on the same tree. Of the 13 that failed, 12 are aisles of 2.45 m and narrower,
known not to work; the other is the 2.60 m aisle of seed 72, ended for a turning place missed by 2-3 cm (`cusp_off_tolerance`), a matter
of its own.
