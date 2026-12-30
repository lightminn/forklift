# Between walls the truck did not leave its place: the arcs prepared once

Truck, 2026-12-30 22:13-22:17, commit `7009e231e`, trailer built for it (inner width about 1.15 m), record
`teleop_20261230_221024_11227`.

## What happened

The round's first goal was asked, the truck turned its wheels to 0.35-0.5 rad and stood. The board stopped it with
`COMMAND_TIMEOUT` 39 times in 200 s; each time it was armed again and stopped again.

| Arcs in one install | Installs | Median (ms) | Whole decision of the cycle (ms) |
|---|---|---|---|
| 5 | 88 | 4.2 | 17 |
| 9 | 24 | 10.3 | 23 |
| 12 | 795 | 25.0 | 39 |
| 14 | 868 | 29.1 | 43 |

- A goal between walls has its arcs sampled at 5 mm instead of 2 cm. All goals of a round with walls at either place are such goals,
  the first one over the open floor too.
- The arcs span the measured and the asked curvature. Wheels turned far while the truck stands make 12-15 of them instead of 5.
- Every scan brings a new grid and installs them all again: 2447 of 2736 installs were for a new scan, 289 for the same one.
- Two or three cycles of 45-69 ms on end leave the board without a command that is still valid.
- An arc also cost more there (2.0 ms) than where the truck began (0.8 ms). Why is not known.

On the truck the lead set `NARROW_STEP_M` to 0.01 for the rest of the day (about 22:19). What the bridge's own records say of it:

| Session | Spacing | Cycles | Over 35 ms | Longest | Times the board had no valid command |
|---|---|---|---|---|---|
| 22:10 | 5 mm | 24637 | 10.5 % | 69 ms | 39 |
| 22:28 | 1 cm | 37296 | 1.3 % | 58 ms | 3 |
| 22:41 | 1 cm | 109590 | 0.6 % | 57 ms | 1 |

The sessions drove different ways, so this is no measure of the spacing alone. The coarser one made the late cycles rare and did not end them:
three of the four times left came after a cycle of 53-58 ms.

## The change

Offline only about 15 % of an arc's time was the compiled walk over the grid. The rest prepares the arc: its poses, their resampling,
the checks between the samples, the margins, the key of the truck's own outline.

- `BundlePermit` keeps each arc's preparation while the pose, the direction, the lengths and the outline are the same to the bit: a
  truck that stands reads only the grid anew. An arc the steering adds is the only one prepared.
- What all arcs of one install share (the own outline's cells, the shadow band) is found once per install.
- What is asked of an arc later (its stop arc) is asked as before, from where the truck is then.

No distance, margin, limit or rule changes: the answers are the same to the bit
(`test_arcs_prepared_once_say_what_arcs_prepared_afresh_say`, in all three kernels).

Offline on a laptop, 16 arcs at 5 mm between two walls: 9.3 ms -> 3.0 ms for the cycle with a new scan. On the Jetson it is not measured.
A truck that rolls has a new pose at every scan and gets only the shared part.

## Review (Codex, once: no P1, four P2, all taken)

- The permission's config was no part of what the arcs were kept for. Nobody changes it under a bundle today.
- Two kernels compared side by side, and dumped calls, saw the kept arrays as a difference: nothing is kept while either is on.
- Two tests asked for numba where it is not installed.
- The marks 3 degrees off in the aisle's and the trailer's mock rounds were 0.05 degrees off: radians turned into radians twice, in
  the tests since 2026-12-27. The 3 cm aside were right. The rounds of `2026-12-27-scaled-aisle-trailer.md` said to be 3 degrees off
  were therefore run nearly straight; they are run again below.

## Mock: 5 mm against 1 cm

UBAI, whole rounds in the mock trailer, arcs prepared once in both. "Home" is a round that did all six stages.

| Rounds | Spacing | Passed | Home | Touched | Whole round, median |
|---|---|---|---|---|---|
| Trailer 1.35 and 1.45 m, marks nearly straight | 5 mm | 34 of 36 | 34 | 0 | 170 s |
| The same | 1 cm | 34 of 36 | 34 | 0 | 170 s |
| The trailer of 2026-12-30 (1.2 m long), marks 3 deg off | 5 mm | 16 of 16 | 16 | 0 | 162 s |

The same two rounds fail at both spacings. The spacing stays 5 mm.

Marks really 3 deg off, trailer and aisle, 34 rounds: 25 passed with main's permission and 25 with this one (joined with two other branches), and the same
nine fail: pallets put up to 42 cm from the mark, and ways not found for minutes. They were hidden by the marks' mistake above and are not of this change;
work on them goes on apart.

ws1 replay gate at `930582b3b`: 29 of 29.
