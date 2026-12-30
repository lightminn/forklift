# The steering is set while a look is reckoned (2026-12-30)

Goal (user, through the lead): a round of the pallet under 100 s. Third of three steps: the looks and the steering made standing.

## What the truck did (2026-12-29)

- A look at the pallet took 2.1 to 2.7 s: 8 frames in 0.5 s, then the rest of their reckoning on three processes, 0.25 s a frame
  on a laptop and about three times that on the truck.
- Before every way straight in the steering was set standing, past the straight angle and back from the left (the play pushed
  out): 1.4 to 1.7 s, after the look's answer.

## The change

- `pallet_cam.py` says when a look's frames are taken (`taken.json`). From then on the truck need not stand as it is: where the
  wheels say that a way straight in follows (the last read a sure one, within 0.80 m, before the face, its room beside the blades as the gate asks),
  `pallet_go.py` sets the steering meanwhile. The way in then begins with the answer. If another step follows after all, the
  steering is set for that one as ever. What the wheels turn as the steering is set is carried on in the pose, as before.
- A look from farther than 0.80 m, after which the truck is only aimed and looks once more, takes 6 frames for 8: one turn of the
  reading processes less, about 0.8 s on the truck. On the 89 looks of three recordings of 2026-12-29 (15 read the pallet) six
  frames read the same 15; against all eight the angle was 0.2 deg off in the middle and 1.1 deg at most, the place 2 mm at most.
  Nearer looks keep all frames: their angle is what goes in. A look of six frames that finds the pallet nearer than the wheels
  said is taken once more with all: three of six that see an opening shut are no majority, five of eight are.
- Only after a sure read, so not in a program's first look: after a rough one, 5 cm and 3 deg off, 11 of 67 looks led straight in, after a sure one 144 of 161 (mock). A steering
  set in vain cost 1.8 s where a bend followed.
- `~/hwday_looks/looks_then_steers` puts these back.
- A steering that stands straight yet is not set anew: not for the second piece of a way in, nor for backing off a platform with the pallet
  (the next program: `pallet_go.py clear` takes it from the way in's note where neither a wheel nor, by the board's states, the motor has turned since). On the
  truck that was 3.2 s before it backed off the platform (22:17). After any way back, a bend or a drive it is set as ever. Simulation, 260
  runs with the truck's own scatter: 6 touches with it, 8 without.
- A camera program begun again while it is asked (it says so in `camera.json`) is asked once more at once; the look ended after 120 s before.

No stopping rule is added. A look that fails is taken again with the steering already set; a lost lease ends both as before. A steering
set is not set again for the next look or the way in while the motor and its play stand as they were left.

The camera's reads on the way in begin with it now, not 1.5 s before. Three of them (0.4 s and one reading) are due before the tips are
13 cm off the face. On the truck the ways in from afar began at 26 to 35 cm; aimed, they begin at about 15 cm, where these reads are
not asked for. One begun at 18 to 22 cm may stand there once more to look.

## What was tried for the line-up and left out

The longest part of "맞추고 넣기" is the drive out to line up: 18, 18 and 24 s on the truck's two rounds of 2026-12-29, 27 to 29 s in the mock.

- Those three do not come again: put to today's `pallet_align.Loop`, the poses the truck stood at lead to a bent way on (`aim`, #1361), not to
  a drive. A fourth, after a rough read, still does.
- Backing off on a bend before the bent way on: 11 of 41 such drives of the last mock runs would need no more than that by geometry, but 312
  simulated runs with the truck's scatter took 49.5 s with it and 49.4 s without. Left out.
- Standing farther off after a rough read (0.74 and 0.78 m for 0.68): 49.6 and 50.5 s. Left out.

The mock still drives out where its rough read is 3 deg and more off; the truck's was 1.5.

## Results (the mock is easier than the truck)

The mock's camera now takes a look's time as the truck's did (frames at 15 a second, then 0.6 s for each three).

The same 47 rounds (UBAI, 2026-12-30) on the same mock camera, 6c7df123c beside a control that differs in nothing but these things switched
off; 47 of 47 passed in both, nothing was touched in either:

| seconds, medians | off | on |
|---|---|---|
| a whole round, link not cut (36) | 145.6 | 137.2 |
| of it "맞추고 넣기" | 41.6 | 39.3 |
| a round that picks off a platform (6) | 150.6 | 143.3 |
| of it "맞추고 넣기" / backing off the platform | 33.1 / 10.8 | 26.9 / 9.3 |
| the board of 2026-12-29, off it to the floor (2) | 149.2 | 142.5 |
| the board of 2026-12-29, from the floor onto it (2) | 121.5 | 119.0 |
| a round with the board's link cut (10) | 199.6 | 192.2 |

Put down 1.7 / 1.8 cm aside and 0.5 / 0.5 deg turned in the median. (Beside main's own runs these look slower, 128 s: main's mock camera answers
at once, this one as late as the truck's.)

All of the round's HIL: 79 of 79. The ways in, the map ways and the put: 90 of 93. Two of the three failed because an end by the board's link is
exit 4 since #1364 and those tests did not know it: they are fitted. The third is `test_on_the_mock_days_wheels`, 7 and more drives to line
up for 3 allowed: the drive over the map ends 12 cm and 5 deg off by its own account with that wheel model, before this change too. Open.
