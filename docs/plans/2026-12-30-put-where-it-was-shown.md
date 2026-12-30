# A pallet is put down where it was shown (2026-12-30)

Asked by the lead: beside a platform the round put the pallet 8 cm (mock) and 20 cm (the truck, 2026-12-29 22:17) from the place marked.

## Why it moved

Not because anything would touch: the loaded truck at the place asked for stood 12.5 cm from the board (16.5 cm in the mock's scene).
`survey/goto.py snap_goal` asks a goal for the room every way keeps (0.10 m, and 0.05 m a platform is planned larger by), and for 0.10 m
more, because the search does not close on a goal at the very edge of its clearance; and it looks for the next spot on rings 0.10 m apart.
By the ways' own room the truck's goal had to move by 6 cm, the mock's by 2.

## The change

- The goal of a truck with a pallet on the forks (it tells its outline), with no line to keep, is first planned to the nearest spot, by steps of 2 cm, that keeps the ways' own room and 2 cm more. Once;
  where no way is found the rings follow as before.
- `straight_to`: such a goal is planned to 0.2 to 0.9 m before it on its own line, where there is 0.05 m more, and come to straight; the shortest
  of those ways. The search alone ran out its 3 s in 4 of 10 cases tried and went 6.7 m for 4.8 in others; so it takes 0.05 s. The drive's own
  legs plan by it too.
- The page says it as the place is marked, "플랫폼이 가까워 여기서 8 cm 옮겨 놓습니다". Nothing is to be confirmed.

The room every way keeps from walls and platforms is as before. What gets less is how far the truck stands from them at the goal: 31 to 20 cm
beside that board. And the way there is longer, the last 0.9 m past the board's corner being straight: from 14 starts 4.4 m for 4.0 in the
mean, with 29 gear changes for 21.

| goal beside the board of 2026-12-29 | moved before | now | from the board, now |
|---|---|---|---|
| the truck's | 20 cm | 8 cm | 20 cm |
| 4 cm farther off | 20 cm | 4 cm | 20 cm |
| 23 cm farther off | 0 | 0 | 36 cm |

Every other goal is as before. Tried on all goals with a heading, it took the first stand of a platform scan 10 cm nearer, where one look said
that all sides were seen and drew three rectangles for one board (`test_platform_scan_hil.py[behind_the_truck]`): the scan's own weakness, left for later.

## Results (the mock is easier than the truck)

As it is merged (c61c2c932), 88 tests: the board's rounds, the platform rounds, the map drive's, the scan's and the put's. 87 passed, 1 skipped,
nothing touched. Beside main (4d7eb4819):

| medians | put beside the board (2) before | now | put onto it (2) before | now |
|---|---|---|---|---|
| aside | 8.1 cm | 0.8 cm | 3.2 cm | 3.6 cm |
| along | 7.6 cm | 0.5 cm | 0.7 cm | 0.5 cm |
| turned | 2.2 deg | 2.0 deg | 0.8 deg | 0.9 deg |
| the loaded drive | 20.5 s | 20.0 s | 18.9 s | 18.9 s |
| the whole round | 128 s | 127 s | 105 s | 104 s |

(The columns of the put onto the board are of 64b5a3841, the commit before it was narrowed to loaded goals; so are the round's 79 tests, 79 passed: a round
127.7 s before and 128.1 s then in the median of 63, put down 1.5 and 1.6 cm aside, at most 8.3 and 5.1. What was narrowed since is what
other goals do: as before the change.)

Codex once: one P1, the page's note threw an error as a drop was marked (fixed, looked at on the page), and two P2, both taken: the last straight led
again through where the truck had been held, and a near spot not come to took its time from the others.
