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

## Putting down (this change)

Before a platform the truck stands with the forks at the carrying height. There `pallet_put.py goto` asks `pallet_cam.py` once
(`ask.json` with `platform`: 5 frames, their middle depth), moves the drawn platform and the marked place together to where the edge
is, and goes on as before: `short`, the way in, the overhang.

- One side out of the picture: the other side and the drawn width.
- Not seen, no camera, no answer in 8 s, corner-on, or more than 30 cm, 15° or 15 cm of width off the drawn one: the drawn place, as
  until now. Nothing stops and nobody is asked. Record: `platform_look` with `why` and `took_s`.
- Only where the pallet would hang over the edge by more than 5 cm, for which a person would have been asked, it stands once more at the place seen.

Time: 5 frames are 0.33 s and the reading 0.1 s on the laptop; on the Jetson not measured (`took_s`). It adds to each put on a platform.

## The button (next)

The same reading from a stand, `parts` for its far end, put on the map by the hub's `platform_put`.
