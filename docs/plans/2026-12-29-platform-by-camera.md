# The platform seen by the camera: put down where it is, and put on the map by one button

2026-12-29. On the truck day the round tool put the pallet 9 cm to the left and 5 cm short of the platform's middle, twice.
The records say why: the platform on the map was drawn 10 cm short of the real one and 4° off it.

## What the camera gives

`perception/platform_outline.py` reads a low board (1.4 to 25 cm) in the depth picture: its front edge's middle and heading, its
width, which edges are in the picture, and where its top ends. It levels itself by the floor, so the mount's 2° and the forks'
height do not matter. On the truck's own pictures (truck standing, front edge 0.8 to 1.0 m before the lens):

| | |
|---|---|
| the same stand read again | within 3 mm, 0.2° |
| six stands, on the map | front middle (2.34 to 2.37, 0.11 to 0.13), 10.6 to 11.0° |
| the drawn one | (2.26, 0.16), 14.5° |
| width / height read | 0.79 to 0.81 m / 29 to 31 mm |

The scatter on the map is mostly the truck's own place, which the map's match gives anew at each look (5 cm between two looks of one
stand). Putting down goes by the edge seen from where the truck stands, so that part drops out.

## Putting down

Before a platform the truck stands with the forks at the carrying height. There `pallet_put.py goto` asks `pallet_cam.py` once
(`ask.json` with `platform`: 5 frames, their middle depth), moves the drawn platform and the marked place together to where the edge
is, and goes on as before: `short`, the way in, the overhang.

- One side out of the picture: the other side and the drawn width.
- Not seen, no camera, no answer in 8 s, corner-on, fitting badly (misfit 0.09 or more; the truck's own looks at the board 0.048 to
  0.066, a 20 cm box against its front, which reads 21 cm nearer, 0.22 on a drawn picture), or more than 30 cm, 15° or 15 cm of width off the drawn one: the drawn place, as
  until now. Nothing stops and nobody is asked. Record: `platform_look` with `why` and `took_s`.
- On along the way in it is put right by how far the forks go. Aside and in heading the truck does not line up anew while the pallet is all
  on the platform: in the mock, 12 cm and 5° off the drawing, it ended 13 cm from the middle, 1 cm inside the edge.
- Only where the pallet would hang over the edge by more than 5 cm, for which a person would have been asked, it stands once more at the place seen.
  With no such place on the map it goes on from where it stands; hanging over by more than 5 cm a person is then asked, as before.

Time: 5 frames are 0.33 s and the reading 0.1 s on the laptop; on the Jetson not measured (`took_s`). It adds to each put on a platform.

## The button

On the platform screen (지도 위 이동, not the operating run): "카메라로 재어 넣기". The truck stands about 1 m before the platform; to have its far end
in the picture too the forks go up first (the lens at 0.59 m on the truck day). Nothing is driven and no lease is asked for.

- Page -> hub `platform_measure` -> `hub_round.Round.measure`: the round's camera, opened where none runs and kept a minute for a second
  press; 8 frames; the answer from the rear axle.
- The page puts it on the map from where the truck stands (`platforms.js measured`) and keeps it with `platform_put`, as a drawn one. A drawn
  one under it, or the picked one within 0.6 m, is measured anew, no second one is made; a picked one farther off is another platform and stays. A board with a step at its far end becomes two.
- With nothing drawn to compare with, only one whose front and both sides are in the picture is taken, and that fits (misfit under 0.09). On the
  truck's 24 looks: the nine before the board gave the board, the others nothing; without this rule a pallet standing by (0.45 m wide,
  88 mm high) was taken for a platform in three.
- Far end not seen: the depth it was drawn with, else as deep as wide, and the card says that it is to be measured.
- Not seen, camera not opened, truck moved meanwhile, truck's place unknown: said on the card with what to do; pressed again.
- A switch of the hub's mode lets the round's camera go first. Until now one kept after a broken round (10 min) was still open when the
  operating run wanted it.

Not yet seen on the truck: the page's button, and the camera's start time there.
