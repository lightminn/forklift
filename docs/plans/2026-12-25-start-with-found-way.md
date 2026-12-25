# The start goes on with the way the map's check found (lead 2026-12-25)

A pallet and a drop placed on the map are checked at once: the whole route is planned on the survey map
(`placement_judge`) and drawn. [시작] then planned the same route again from nothing. With the planning slowed four times (the
Jetson's factor as estimated) that was 49 s for the check and 60 s after the press, 94 s and 57 s in the second job.

1. The check's answer carries the approach and the carry it found and the final straight they were planned with
   (`ways`). They stay with the judge; the page gets what it got.
2. A start of the same two spots sends them with its own request. The planner takes each in place of its search where the
   truck stands within 2 cm and 1 degree of where it was planned from and the way is clear on the marks of now, at the
   clearance and by the outline the search itself asks for. Everything else of the plan is made as ever: the
   straights into and out of the pallet, the put-down, the adoption's own checks.
3. An approach that is not clear any more, or whose final straight is not, is searched as before, and so is the carry.
   Nothing is refused for it. The same where another pallet has come within its error of the way since. An approach the
   check called `too_close` is not handed on: the start may find one without the late reverse.
4. The answer is adopted where the truck stands within 2 cm and 1 degree of where that way begins, as every plan is.

The plan's record says `found`: `taken`, or `blocked` where the approach was searched after all.

Only for a pallet entered by its place on the map. A job that reads the pallet with the camera first plans its own short
approach (30 s from the press in the slowed mock) and none of the check's legs fits it.

Review (Codex, one round): one P1 (a pallet come near the way) and three P2 (the start's allowance counted twice,
`too_close` handed on, a blocked longer straight) taken in above. Not taken: the check samples the way otherwise than the
search does, so a way 9 cm from a mark may pass one and not the other. It is the check `leg_still_clear` makes at every
later leg, and it does keep the search's clearance.
