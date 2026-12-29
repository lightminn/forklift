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
   running on the older map is broken off and asked anew. Each time it was there after all it takes twice as many looks, so a mark
   that comes and goes cannot keep the long searches from ending, and a real clearing is still seen;
   once every way was tried it is two again.
4. The page says it at once: "팔레트 앞이 막혀 있습니다 … 치우면 스스로 다시 갑니다. STOP 을 누르면 그만둡니다.", and the place is ringed on the
   map ("치울 것") until it is seen gone. STOP, a cancel and the lease's end stop it as before; the run's time ends it too (nothing has
   begun and the forks are empty), and the 120 s allowed with no ground gained do not run while it waits.

Nothing new decides when the truck may start: a way found, it is checked and driven under the permission of always, which holds before a
person. No rule of that kind is added (lead's order); the scene `chair_taken_away` has the one who cleared it stand before the truck.

## Not changed

- Another pallet in the way ends the mission as before, named: the LiDAR passes over a pallet, so its being taken away would never be
  seen and the wait would be for ever (Codex P1).
- A start by hand without the one press, and the narrow aisle's fixed mode: they end as before.
- C, right before the pallet: nothing found from there ends in a move back and another look, or the person. Someone reaching in there
  may have pushed the pallet, so the look is needed anyway.
- A refusal that is not for want of a way (steering, envelope, a changed registration) ends or asks again as before.

## Tests

`test_real_loop_no_way_yet.py` (cleared after 3 s and 150 s; marks that come and go; the run's end; another pallet; no place named; STOP),
`test_b_approach.py` (the place, the worker's early answer), `operate.test.mjs`, `operatepage.test.mjs`; the mock's `chair_taken_away`.

## Results

In the mock, with the errors of the truck's records (easier than the truck): a chair stands where the truck is to stand before the pallet;
somebody takes it away and then stands 0.8 m before the fork tips for 12 s.

| taken away | said after | off after the chair is gone / after the person is | runs complete | s |
|---|---|---|---|---|
| 20 s after the page said it, three runs | 0.2-0.3 s | 48-74 s / 37-62 s | 3 of 3 | 312-342 |
| 200 s after | 0.3 s | 51 s / 40 s | 1 of 1 | 538 |

It did not set off while the person stood there. Most of the time to setting off is the search for the way. Before this the mission ended there
and a person was to press again.

## Review

Codex, two rounds (P1 1, P2 4; then P2 3), all taken: the other pallet (above); answers in full no longer use up the two tries kept for inputs
that changed; `shut_by` goes by the search's own test (a cell it would pass no longer counts); seen gone, the page stops pointing at
it; of two things one is pointed at, not the room between; a search broken off for a clearing uses up no try; the count of looks goes back to
two; the 120 s stand still while it waits and are not begun anew. Listed for later, all older than this change: a lease lost while
preparing stops the mission, where one lost while driving is waited for 5 min; a SLAM silence of 5 s; a planning process that dies
once ends the preparation; `operator_start_moved` after 5 mm of odometry.
