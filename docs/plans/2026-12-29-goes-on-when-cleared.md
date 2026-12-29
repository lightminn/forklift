# Something stands before the pallet: said at once, and gone on with once it is cleared

Lead, 2026-12-29. Found by the mock's scene with a chair where the truck is to stand before the pallet (`chair_on_the_way`).

## What happened

The approach's first search says within 0.1 s that nothing can end there (`approach:invalid_goal`: the last straight before the
pallet has something in it). The planner then tried everything it has (finer grid, the permission's clearance, a start beside a wall),
which took 136 s, with "길을 찾고 있습니다" on the page; then the mission ended. The page did say to clear the way, but the operator had
to press [시작] again. The later legs already ask again for as long as it takes (#1323: `live_search`, the drop's own card); only the
start ended.

## What is changed

1. The planner names what stands in the last straight (`b_approach.shut_by`: the nearest map cells inside the unloaded outline and the
   clearance swept over the straight). Asked with `tells`, the worker answers with it right away and is asked again without, for all
   the searches as before.
2. The one press's approach does not end for want of a way (`MissionCore._stays_for_a_way`): the mission stays in its preparation, the
   truck still, not armed to drive. Every way tried and none, all are tried again 10 s later (the drop's own interval, #1323).
3. What stands there is looked for in the map once a second. Two looks on end without it (as `RELOOK_CLEAR` has it) and the search
   running on the older map is broken off and asked anew. Broken off once: shut again right after, the next one is let try everything,
   so a mark that comes and goes cannot keep the long searches from ending.
4. The page says it at once: "팔레트 앞이 막혀 있습니다 … 치우면 스스로 다시 갑니다. STOP 을 누르면 그만둡니다.", and the place is ringed on the
   map ("치울 것"). STOP, a cancel, the lease's end and the run's end stop it as before.

Nothing new decides when the truck may start: a way found, it is checked and driven under the permission of always, which holds before a
person. No rule of that kind is added (lead's order); the scene `chair_taken_away` has the one who cleared it stand before the truck.

## Not changed

- A start by hand without the one press, and the narrow aisle's fixed mode: they end as before.
- C, right before the pallet: nothing found from there ends in a move back and another look, or the person. Someone reaching in there
  may have pushed the pallet, so the look is needed anyway.
- A refusal that is not for want of a way (steering, envelope, a changed registration) ends or asks again as before.

## Tests

`test_real_loop_no_way_yet.py` (cleared after 3 s, 40 s and 300 s; missed by one look, by several; no place named; STOP),
`test_b_approach.py` (the place, the worker's early answer), `operate.test.mjs`, `operatepage.test.mjs`; the mock's `chair_taken_away`.

## Results

To be filled: the mock runs easier than the truck.
