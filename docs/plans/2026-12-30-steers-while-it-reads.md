# The steering is set while a look is reckoned (2026-12-30)

Goal (user, through the lead): a round of the pallet under 100 s. Third of three steps: the looks and the steering made standing.

## What the truck did (2026-12-29)

- A look at the pallet took 2.1 to 2.7 s: 8 frames in 0.5 s, then the rest of their reckoning on three processes, 0.25 s a frame
  on a laptop and about three times that on the truck.
- Before every way straight in the steering was set standing, past the straight angle and back from the left (the play pushed
  out): 1.4 to 1.7 s, after the look's answer.

## The change

- `pallet_cam.py` says when a look's frames are taken (`taken.json`). From then on the truck need not stand as it is: where the
  wheels say that a way straight in follows (within 0.80 m, before the face, its room beside the blades as the gate asks),
  `pallet_go.py` sets the steering meanwhile. The way in then begins with the answer. If another step follows after all, the
  steering is set for that one as ever. What the wheels turn as the steering is set is carried on in the pose, as before.
- A look from farther than 0.80 m, after which the truck is only aimed and looks once more, takes 6 frames for 8: one turn of the
  reading processes less, about 0.8 s on the truck. On the 89 looks of three recordings of 2026-12-29 (15 read the pallet) six
  frames read the same 15; against all eight the angle was 0.2 deg off in the middle and 1.1 deg at most, the place 2 mm at most.
  Nearer looks keep all frames: their angle is what goes in. A look of six frames that finds the pallet nearer than the wheels
  said is taken once more with all: three of six that see an opening shut are no majority, five of eight are.
- `~/hwday_looks/looks_then_steers` puts both back.

No stopping rule is added. A look that fails is taken again with the steering already set; a lost lease ends both as before. A steering
set is not set again for the next look or the way in while the motor and its play stand as they were left.

The camera's reads on the way in begin with it now, not 1.5 s before. Three of them (0.4 s and one reading) are due before the tips are
13 cm off the face. On the truck the ways in from afar began at 26 to 35 cm; aimed, they begin at about 15 cm, where these reads are
not asked for. One begun at 18 to 22 cm may stand there once more to look.

## Results (the mock is easier than the truck)

The mock's camera now takes a look's time as the truck's did (frames at 15 a second, then 0.6 s for each three).

(to fill)
