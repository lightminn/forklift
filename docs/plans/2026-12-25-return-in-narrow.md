# The way back beside a pillar

Lead 2026-12-25, after a mock of the operating run (13.5 m room, two jobs) stood 20 minutes at a pillar's corner on its
way back from the second job: the way was drawn 4 cm beside the pillar where the drive permission's marks reach 15-20 cm,
five ways round were asked in the whole mission and none after that, and the page said nothing.

## 1. A way is looked for at the permission's own clearance before none

A leg is planned 0.10 m off the marks and, with no way there, at 0. The permission keeps its margin and envelope
(0.05 + 0.01 m) off the same marks, so a way at 0 is drawn where the truck is then stopped. Between the two the leg is
now planned at the permission's clearance (`real_permit_clearance_m`, read from the layer's own settings; the real core
only). A blocked replan, which never fell to 0, gets this second try as well. Only a way that is found is taken; else
everything is as before, the way at 0 included. A search that ran out of time is not repeated. In a stop replan, which ends
the mission at its limit, this try has half of the time left; the other half stays for the way at 0.

From the stand of that mock, replayed off the truck with the real layer's settings:

| clearance | result | permission along the way |
|---|---|---|
| 0.10 m | no way | |
| 0.05-0.07 m | a way in 1.6-6 s, 14-18 m | passes to the end in 3 of 4 |
| 0 | a way of 9.2 m | stops it at the start |

## 2. The tries are one stand's

Five blocked replans were the mission's. They are counted anew once the truck is 0.30 m from where the first of them was
asked. After five at one stand it warns as before and goes on asking after 10 s, 20 s, then every 30 s, until a way is
found, the obstacle goes, or a person ends the run. A try that ran out of its ten seconds is followed, once a stand, by one
with sixty: the search above took up to 6 s on a laptop.

## 3. The page says why the truck stands

`blocked_wait` covered only the phases that end after a minute. The transport and the return are told too, without a
limit, with the number of ways looked for. The new page's card says it, and says as much for a covered LiDAR and while
another way is being computed.

## 4. The marks stay as wide as they are

They reach 17 cm off a wall's face on average (up to 19.5), 5 cm of it because each hit is drawn for its whole cell. Drawn
around the hit's own point they reach 14 cm (up to 16.5). That was built, and given up. What the permission needs is FREE, and
FREE begins 24 cm off the face (up to 26.5) either way, as it is shrunk by the error a map may have at the end of its
use. The planner takes unknown for free, so its way came 5 cm nearer, into the strip the permission holds: the second job's
return of a mock stood five minutes 5 cm short of a cusp beside the pillar (ws1 32597), where the same mock with this change
alone went home (32585). (A LiDAR 0.18 s old beside a wall 0.60-0.65 m from the axle, the real layer's settings.)

## 5. The first plan too

A mission's first plan searched the carry and the way back at the planner's own 0.10 m alone, so a job was refused that its
own replans would have driven. A mock's second job ended so (`prepare:known:transport:invalid_goal`, ws1 32654). Replayed
off the truck from where it stood, with the real layer's marks and the truck's own curvature (0.30 1/m):

| grid | stage that fails at 0.10 m | with the try at 0.06 m |
|---|---|---|
| far hits grown as seen from 5 m | the pose before the put-down lies in the pillar's marks | the same |
| far hits grown as from near (the second whole plan) | the return, `no_path` | a way |

The refusal names the first grid's failure only, so it read as the put-down's. The plan took 63 s on a laptop before and 78 s
with the change, nearly all of it the return's search.

The carry, its last straight, the withdraw and the return are now each tried once more at the permission's 0.06 m when they
end with no way (not with their time). The approach and the insertion are as they were: they keep half the stopping gap
already. A plan that is found at the planner's own clearance is the same as before.

Known and left (Codex): on the grid with far hits grown a carry found at 0.06 m is taken before the whole plan on the near
marks is tried, and a first search that ended past its ladder's time but not by its status is followed by the second.

## 6. The way to the stand the camera reads from

5 left the approach out because it keeps half the stopping gap already. That holds for a job that goes in by the place on
the map (0.05 m, half of 0.10 m) and for the way in after the camera's read. It does not hold for the way to the stand the
camera reads the pallet from: its gap is 0.28 m or more, so it was searched at the planner's own 0.10 m alone, and a room
that let the truck carry and go home could still refuse the way to the pallet.

A search for that way that ends with no way (not with its time) is now made once more at the permission's clearance, the
first and the one replanned on the way (`plan_worker`, `b_approach.plan_approach`'s `permit_clearance_m`). It is asked
after both grids, the one with far hits grown and the near one, had no way at the planner's own: a 6 cm way round
outside the approach's area must not come before a 10 cm one inside it (Codex). The pallet itself is kept as far from as
before: its rectangle grows by what the clearance gives up. Along its own axis that is up to 1.7 cm less when the truck
stands turned 45 degrees to it, never under the 10 cm. The short straight to read the pallet (`relook_m`) keeps its own.
A way found at the planner's own clearance is the same as before.

## 7. Not here

- A truck held by unknown cells, or allowed less than its wheels turn at, asks for no way round: its own change.
- Short moves where no way is found at the stand, shared with the map drive (#1201).
