# The round tool aims the forks at the pockets instead of lining the truck up

2026-12-30. The lead's order toward a round of 100 s: the drive to line up first (16 to 22 s each, twice in the first round of 2026-12-29).

## What the truck's records say

- The two first drives were made for 4 and 9 cm beside the pallet's line. The drive over the map had ended there and knew it: 2 to 4 cm and up
  to 2° off its goal, because its way ends in the bend it comes by (five of the seven arrivals over 40 mm were still steering).
- The second drive of the first round was made for 1 mm: 11 mm beside the blades with 12 asked for.
- A look tells well **where the truck's line meets the pallet**: from one sure look to the next within 10 mm (seven pairs), from the far look
  (1 m) to the sure one within 24 mm (seven pairs). **The angle** of the face changes by 0.2 to 1.5° from look to look.
- Bringing the truck 5 cm aside takes a drive back and on. Turning its line by the 1.5 to 3.6° that bring it into the pockets takes 20 to 30 cm of the way it
  goes on anyway. The blades have 45 mm each side; going in 2.4° off takes 12 of them.

## What it does now (`survey/pallet_align.py`, `tools/hwday/pallet_go.py`)

| when | before | now |
|---|---|---|
| after the far look, on to where it is read surely (0.3 m) | straight | bent so that the straight way in from its end has the most room; straight where it has 30 mm already |
| a sure look, under the 10 mm (12 near the face) that begin a way in, or under 20 mm where a bend gives 8 mm more | the drive to line up, or in | on to 15 cm before the face on a bend, straight back by 15 or 30 cm first where that is too near for it |
| twice aimed and still not enough, or no bend does | | the drive to line up, as before |

The bend is held to 0.84 of what the steering reaches, as the plans are. The way is checked against the drawn platforms along the bend. A thing seen on the
forks' way is gone round by a plan as before. `~/hwday_looks/always_line_up` brings the old behaviour back. The operating run is not touched.

The pallet then lies on the forks as much turned as the truck went in; the put down takes that from the last look already.

## In the simulation (`tools/pallet_align_sim.py`, `truck_*`)

The looks' scatter and the arrivals as in the records above, thirteen conditions of the steering link and the wheels. It knows no forces.

(results)

## On the mock truck

(results)

## Not known

- How near the truck's steering comes to a bend asked for standing. In the simulation it is 1.1 to 5.4° of the motor short and pushed on, as measured on 2026-12-21.
- A shorter way over the map's own end (a straight last piece) would bring it in nearer: simulated 21 to 19 s. Not made.
