# The way back is looked for on the way (lead 2026-12-25)

A job whose pallet was placed on the map planned everything before its start: to the pallet, the carry, the withdraw and the
way back. The way back alone could take a minute, with the truck standing, and refused the job when none was found from the
survey's far marks. It is planned again from where the truck stands anyway before it is driven.

## What it does

1. **Before the start** only the way to the pallet and the carry to the drop are searched (with the put-down and the
   straight out of the pallet). `plan_transport(search_return=False)`; its return is `not_searched`, and nothing follows it.
2. **While the truck goes and carries** the plan worker looks for the way back, as it does for the carry since #1195. It
   starts in the approach once the carry has been looked for, or when the carry is driven, not from the insert to the
   carry: the truck soon stands for that one. Each way found is kept beside the other. Not found, it is
   looked for again every 5 s on the grid of then. A plan the truck waits for goes first: the search is dropped and asked again.
   When the withdraw's end has moved more than 2 cm or 1 deg (the pallet was put down elsewhere), it is asked anew from there.
3. **Not found when the pallet goes down**: it is put down all the same. The page says "돌아가는 길을 아직 못 찾았습니다 · 팔레트는
   내려놓고, 그 자리에서 계속 찾습니다", and the return's own search goes on there every second, without end, as before.
4. **When the return begins**, its request takes the way found if it still holds: clear on the grid of now, from within 2 cm and 1 deg
   of its start. Along its own heading it may be up to 10 cm: a truck stops a few centimetres short of or past the place
   reckoned, so the way is cut there, or a straight of that much leads to it (the carry's too). On the first mock it stood
   2.1 cm past, and the way was thrown away. It is judged as it was found: where only the drive permission's 0.06 m or the near marks had a
   way, at those, for the searches before that one were gone through already. Where it no longer holds so, it is judged as each
   later search would (`2026-12-24-carry-ahead.md`). Else it is searched as before.

The job's result has `return_ahead`: when asked, how long it took, how many tries, and whether it was `taken` or why not.

## What this gives up

A drop from which there is no way back is found out after the start. The truck then stands beside the pallet it put down and
says so.

## Review (Codex, once: no P1, four P2, all fixed)

A search still going on from where the truck does not stand is ended, not waited for. A way found on the near marks, or
confirmed at the permission's clearance, is looked at again there. A way that another pallet has come near to since is
searched anew, for round it a way may be found.
