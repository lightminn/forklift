# Ways over ground nobody has seen empty (lead 2026-12-25)

The planner takes a cell that is neither marked nor seen empty for free. The drive permission does not: it needs FREE. So a
way was planned over such cells and the truck stood before them, and nothing asked for another way: only an occupied cell
did. The operating run's carry and way back now do both things the lead asked for.

## 1. Planned as the permission judges

A leg's way that crosses cells not seen empty is asked for once more with those cells as obstacles, at the permission's own
clearance (0.06 m), for at most 5 s or half of what the job has left. Found, it is taken; else the first one stays. Since
2026-12-26 it may be longer by 2 m or a fifth of the first way, the larger (lead): what is not seen yet is seen on the way
there, and a truck held before it asks again, then for a way of any length. Held, only the cells no plan could start
beside are left out of that search (clearance and half a cell), for the ones that hold the truck are the nearest. (Mock sgN drove 18.6 m home where 10.3 m was
found; the only one taken of 97 ways looked for ahead in the stored mock runs of 2026-12-25 and 26.) The limit is a rule
of thumb: with one pair of lengths stored, every limit below 8.3 m gives the same choices.

| limit on the way round | of the one way round found (10.3 → 18.6 m) |
|---|---|
| none (before) | taken, 18.6 m |
| 4 m or 40 % | the short one, 10.3 m |
| 2 m or 20 % (now) | the short one, 10.3 m |

What a short way over such cells costs, from the same runs: 14 were driven because no way round was found in 5 s; on 7 of
them the truck stood without getting on and searched again, 8 times in all, up to 26 s each. Those stands include the ones at a
leg's end that have nothing to do with the cells, so this is the most it can have been.

The cells
are the layer's own, after its rule that ground the map holds empty counts as seen (#1181), so an old map's open floor is no
obstacle. Not asked where it cannot help: the way crosses none, or the goal itself lies on such ground. Cells around the
truck where it stands do not count. The answer says `confirmed: {taken, why, wall_s, length_m}`.

## 2. Held before them, a short move and another look

One second held before cells not seen empty now asks for another way as an occupied cell does, with the same pauses
(`blocked_replans`, `why: unknown`). A covered LiDAR's stand is still waited out.

What holds a truck is judged from where it stands. A little off that place the LiDAR sees round the corner and the wheels
stand elsewhere, so mostly another answer comes. When the search finds no way, or the way the truck is held on, or a way was
already tried from this place, the answer starts with one short arc (`planning/short_move.py`, shared with the drive to a
spot, #1201): 0.4 m, then 0.2 m; the held gear straight, then away from the held turn, then the same turn, then the other
gear. With a pallet on the forks 0.2 m first, and back before on. No arc is made twice from one place in a stage. Its sweep must not
touch a mark and it ends as far off them as the plan from there has to keep. The way then goes on from its end; if none is found
there, back along it and on the way the truck had.

Of a need's time the first search has half, the one at the permission's clearance up to 0.7, the short move's the rest.
Before an occupied cell the short move comes from the second need at one place on: the first is a plan's own.

The approach to the camera's stand does the same since 2026-12-27 (`plan_worker._short_approach`): beside a pillar it had
asked for the same way every 30 s for 20 minutes, each answer `approach:invalid_start`, with a metre free ahead (mock
lkrep4). Its arc also keeps off the target and the pallets beside it. C's own last straight still waits.

The page says why it stands: "앞을 아직 다 보지 못해 서 있습니다", for how long, and that it moves a little and looks again.

## 3. What it is for

Mock stp2 (ws1 32663), the second job's way back beside a pillar: the permission's answer went between `unknown` and
`occupied` from second to second, the wheels held 4.6 deg off the planned straight; twenty needs, the last ones each
`invalid_start`, and the truck stood.

Mock unk1 (32693), the same job with this change: held beside the same pillar and home by itself: a
return of 403 s, its first 164 s with seven searches and one short move of 0.2 m. Four of its seven searches ran out with nothing done; since then a search that
finds nothing still makes the short move and goes on along the way the truck was held on.

## 4. Not here

- The cells not seen empty come from the newest scan alone: one hidden for a moment behind somebody walking by may send a way
  round them although the permission, which keeps several scans, would pass.
- FREE begins 24-26.5 cm off a wall: its parts are to be measured first.
- C's last straight before the pallet is not replanned: it waits.
- The straight before the pallet needs 27 cm from the truck's side to a pillar for the permission, 31 cm for the plan. Four
  carries at a pillar (mock, one run each, 2026-12-27): at 24 cm the second approach called a person, at 34 cm the fourth was
  held for 17 s and went on by a short move, at 44 cm none was held. The margins are not made less.
