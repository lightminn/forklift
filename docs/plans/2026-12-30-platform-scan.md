# A platform measured by driving round it

User, 2026-12-29: drawing a platform by hand stays; the depth camera should also be able to look at it from all sides and draw it.
Builds on `docs/plans/2026-12-29-platform-by-camera.md` (one look from where the truck stands).

## What happens at a press

1. The person presses [차가 돌면서 재기] and touches the platform on the map once (a picked one needs no touch). No other question.
2. Until something is seen, a square of 1.2 m round that point is kept off by the drive over the map: the LiDAR passes over a low board.
3. The truck looks from where it stands if the point is in view, else it drives to the nearest stand that sees it
   (`survey/platform_scan.py stands`). Each look's cells are put onto the map and fitted to the earlier ones (`perception/platform_map.py`).
4. What is seen replaces the square, 0.4 m more kept off past every side not seen yet. The next stand is one that sees such a side.
5. It ends when every side was seen, or no stand is left. A stand without a way, or whose drive broke off, is left out and the next is
   tried; broken off with the platform in view, it looks from there.
6. The platform is kept on the map as up to three rectangles (the board of 2026-12-29 has two widths). A side never seen is kept as
   `unseen` and drawn dashed: "점선은 추정". Pulling that edge, or typing the size, makes it the person's.

Stopped or failed on the way: what was seen until then is kept; when nothing was, what was drawn there before stands again.

## Who does what

- `tools/hwday/platform_scan.py`: drives and looks. It writes nothing on the map; it says what is to be kept off and what it saw (`PLATFORM` lines).
- `tools/hub_round.py scan_start`, `console_hub.py platform_scan`: starts it as a round is started, puts its lines onto the map
  (`live/site_platforms.py swap`: one writing for all its rectangles). The pallet round's own record is not touched.
- `tools/hwday/pallet_cam.py`: answers with the cells it sees (`cells`), 5 cm each with the share of them that is board.
- The page: `platforms.js`, `page.js`, `pagemap.js`.

It is refused while a pallet is on the forks (the pallet hides the floor before the lens) and while a round runs.

## Limits

- The height is the first look's: the lowest level surface within 0.35 m of the point touched that has 15 % of what is seen there (a pallet
  on the platform is higher). On the truck's own looks at the board of 30 mm it read 29 to 35 mm from the 11 stands before it and 19 to 25 from
  three farther ones, also where its sides are out of the picture; on bare floor none, but for one point 1.3 m off at the picture's edge.
  Until 2026-12-30 the first look asked for the front and both sides, and a long board or one on its corner was seen from nowhere (HIL). A platform lower than about 2 cm is not told from the floor.
- Something else as high as the platform and touching it is taken for a part of it.
- The drive's own way there is the usual one: how near it passes is the map drive's clearance to a drawn platform.

## On the truck's own frames (2026-12-29, seven looks)

Put onto each other within 15 mm. Two rectangles, 0.83 x 0.96 m and 0.32 x 0.43 m, all sides seen; the width reads 3 to 4 cm more
than the 0.79 m of one look from the front. 0.02 to 0.06 s a look and 0.03 to 0.08 s a fit on the laptop; on the Jetson not measured.

## In the mock

(results)
