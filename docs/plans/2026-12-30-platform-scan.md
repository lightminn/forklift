# A platform measured by driving round it

User, 2026-12-29: drawing a platform by hand stays; the depth camera should also be able to look at it from all sides and draw it.
Builds on `docs/plans/2026-12-29-platform-by-camera.md` (one look from where the truck stands).

## What happens at a press

1. The person presses [차가 돌면서 재기] and touches the platform on the map once (a picked one needs no touch). No other question.
2. Until something is seen, a square of 1.2 m round that point is kept off by the drive over the map: the LiDAR passes over a low board.
3. The truck looks from where it stands if the point is in view, else it drives to the nearest stand that sees it
   (`survey/platform_scan.py stands`). Each look's cells are put onto the map and fitted to the earlier ones (`perception/platform_map.py`).
   The wheels are first seen to count, as before a round (`pallet_ready.py wheels`), and a place on the map not there for a moment is waited for.
4. What is seen replaces the square, 0.8 m more kept off past every side not seen yet (a board of 1.7 m seen from 2 m off goes on for 0.67 m).
   The next stand is one that sees such a side. A piece of the top seen by itself with no floor seen before it keeps the side towards it not
   seen. Where the point touched is on none of what was seen and was not seen as floor either, that is another platform: it is kept off with
   the square, and the truck goes on to a stand that sees the point. What is kept off is told with the drive itself when the map drive has not
   read it from the map within 4 s.
5. It ends when every side was seen, or no stand is left. A stand without a way, or whose drive broke off, is left out and the next is
   tried; broken off with the platform in view, it looks from there. One without a way is tried once more when the truck has moved 0.3 m.
6. The platform is kept on the map as up to three rectangles (the board of 2026-12-29 has two widths). A side never seen is kept as
   `unseen` and drawn dashed: "점선 쪽은 더 길 수 있음". A way over the map keeps
   0.8 m more off past it, as the scan does (less where the truck itself stands): the long board above was measured from 1.02 to 1.24 m of its 1.7 m.
   So is the far edge one look from the front did not reach, whose depth is a guess. Pulling that edge, or typing the size, makes it the person's.

Stopped or failed on the way: what was seen until then is kept; when nothing was, or one drawn before was measured anew and a side is not seen
yet, what was drawn there before stands again. A map that could not be written is said.

## Who does what

- `tools/hwday/platform_scan.py`: drives and looks. It writes nothing on the map; it says what is to be kept off and what it saw (`PLATFORM` lines).
- `tools/hub_round.py scan_start`, `console_hub.py platform_scan`: starts it as a round is started, puts its lines onto the map
  (`live/site_platforms.py swap`: one writing for all its rectangles). The pallet round's own record is not touched.
- `tools/hwday/pallet_cam.py`: answers with the cells it sees (`cells`), 5 cm each with the share of them that is board.
- The page: `platforms.js`, `page.js`, `pagemap.js`.

It is refused while a pallet is on the forks, a lift broken off half way too (the pallet hides the floor before the lens) and while a round runs.

## Limits

- The height is that of the look nearest to the platform, the first one's: the lowest level surface within 0.35 m of the point touched that has 15 % of what is seen there (a pallet
  on the platform is higher). On the truck's own looks at the board of 30 mm it read 29 to 35 mm from the 11 stands before it and 19 to 25 from
  three farther ones, also where its sides are out of the picture; on bare floor none, but for one point 1.3 m off at the picture's edge.
  Until 2026-12-30 the first look asked for the front and both sides, and a long board or one on its corner was seen from nowhere (HIL). A platform lower than about 2 cm is not told from the floor.
- Something else as high as the platform and touching it is taken for a part of it.
- The drive's own way there is the usual one: how near it passes is the map drive's clearance to a drawn platform.

## On the truck's own frames (2026-12-29, seven looks)

Put onto each other within 15 mm. Two rectangles, 0.83 x 0.96 m and 0.32 x 0.43 m, all sides seen; the width reads 3 to 4 cm more
than the 0.79 m of one look from the front. 0.02 to 0.06 s a look and 0.03 to 0.08 s a fit on the laptop; on the Jetson not measured.

## When a side counts as seen (2026-12-30, after the first merge)

One look could end the scan with a wrong shape and no side open: a board of 0.8 x 1.2 m on its corner came out as three steps. What was wrong, and what holds now
(`platform_map.py`):

- The heading was the one that puts the rim's cells into the fewest lines. By the cells' middles the map's own rows are the straightest lines, and
  the edge of the picture counted as an edge too. Now a cell counts as the square it is, and only the rim with floor right beside it gives the heading.
- Half a side seen made it seen. Now no stretch of 0.20 m (to within one strip of 4 cm) may be missing besides: the step of a board of two widths hid there.
- Any cell less than half on the top counted as floor behind an end. The truck's camera draws a far edge as a slope of about 0.3 m, 1.6 m or more before the lens, half way
  down at about 0.95 m (wide part) and 1.24 to 1.30 m (narrow part) from the front, whichever stand it is seen from. Now only a cell with less than 25 % on the top is floor that shows an end.
- A side not seen ended where the camera's rows first lay more than two cells apart, by chance. Now it goes on as far as two thirds of its width of top were seen in line with it, and stays dashed. The sides beside that
  piece count as seen only where the floor was seen there too.

A side not seen is gone to where there is a stand, as before; else it stays dashed and the scan ends. Nothing is refused or asked anew.
The truck no longer goes to a stand it has looked from already (0.15 m, 10 deg), and a later look that spoils the shape does not take the earlier one away.

On the truck's frames of 2026-12-29 (seven stands, all 0.8 to 1.0 m before the front; no look from the sides or from behind exists):

| | before | now |
|---|---|---|
| one look | six say the back is not seen; one says all is seen and draws the narrow part 0.24 m deep | all seven say the back is not seen, 0.87 to 0.95 m deep |
| all seven together | 0.83 x 0.96 and 0.32 x 0.43 m, all seen | 0.83 x 0.96 and 0.32 x 0.44 m, all seen |

Half way down the slope of its end the narrow part is about 0.3 m deep: the one look had it 0.08 m short. The board was not measured by hand that day.

On drawn platforms, driven stand to stand without the drive (0.5 to 1.9 m long, any heading, 3 to 9 cm high, the truck's place 1.2 cm and 0.5 deg off).
"Wrong": more than 40 cm2 missing or too much, 5 cm along the edges not counted. The second camera draws edges as soft as the truck's:

| | sharp camera, 800: before | now | soft camera, 320: before | now |
|---|---|---|---|---|
| ended after one look; of these wrong | 60; 13 | 31; 1 | 15; 10 | 2; 0 |
| wrong at the end | 81 | 40 | 136 | 112 |
| missing at the end, mean | 34 cm2 | 4 cm2 | 88 cm2 | 16 cm2 |
| too much at the end, mean | 31 cm2 | 4 cm2 | 95 cm2 | 63 cm2 |
| looks, mean | 2.82 | 2.81 | 3.26 | 3.47 |
| from stand to stand, mean (nine of ten under) | 3.6 (7.9) m | 4.2 (8.5) m | 5.1 (10.7) m | 6.5 (12.3) m |

A wall or a pallet that hides the floor behind a side from every stand keeps that side dashed, after up to three more stands.
The board of 1.7 m seen once or twice from its front comes out 1.29 to 1.31 m long each time (0.76 to 1.10 m before), its back dashed.

Reviewed once by Codex: no P1, three P2 (the sides beside an extension, a second look from the same stand, the strip at 0.20 m), all taken but the last.

## In the mock

One run each on the mock truck, three of three (UBAI 1190370, 2026-12-30, b0fd317be). The mock is easier than the truck: the camera is drawn, one pass each.
"Whole time": from the touch on the map to the drawing kept. "Short", "over": the area missing and the area drawn too much, but for 5 cm along the edges.

| case | whole time | looks | drawn as | overlap with the real one | short, over | nearest to it | not seen |
|---|---|---|---|---|---|---|---|
| two boards of different widths | 100 s | 3 | 0.89 x 0.40 and 1.30 x 0.44 m | 0.93 | 0, 0 | 0.39 m | - |
| behind the truck, on its corner, 0.8 x 1.2 m | 103 s | 3 | 1.17 x 0.81 m | 0.95 | 0, 0 | 0.46 m | - |
| 1.7 x 0.8 m between two walls | 40 s | 2 | 1.24 x 0.80 m | 0.73 | 0.32 m2, 0 | 0.64 m | back (guessed as far as seen) |

The overlap is the shared area over the area of both. In the last one it finds no way to the two long sides nor to the back and ends with what it saw.
Before (1190200) that took 276 s: the map drive had moved the back's stand 2.6 m to where the platform is not in view, and 217 s went by on the
way there. A stand moved to where it does not serve is now left out (`moved_away`).
With the rules above, three runs of each, nine of nine (UBAI 1192462, 2026-12-30, cd1f89759), first look to the end:

| case | time | looks | overlap | not seen |
|---|---|---|---|---|
| two boards of different widths | 79 to 82 s | 3 | 0.94 to 0.94 | - |
| behind the truck, on its corner | 46 s | 2 | 0.96 to 0.96 | - |
| 1.7 x 0.8 m between two walls | 19 to 21 s | 1 | 0.72 to 0.74 | its far end |

The person can end the scan at any time and what was seen stays.
